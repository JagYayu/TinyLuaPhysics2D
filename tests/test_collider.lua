-- Collider core: independent IDs, binding, local transforms, mass/drag and multiple colliders.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local BodyType = TLP2D.Body.Type
local FC = M.FrictionCombine
local INVALID = 0 / 0

local function freshMaterials()
	M.reset(false)
	M.register('DenseA', 3, 0.1, 0.5, 0.4, FC.Average, 1, 2)
	M.register('DenseB', 2, 0.1, 0.5, 0.4, FC.Average, 5, 10)
	M.register('NoDrag', 1, 0.1, 0.5, 0.4, FC.Average, 0, 0)
end

local function ids(iter, w)
	local out = {}
	for id in iter(w) do out[#out + 1] = id end
	return out
end

local function addCollider(w, bodyID, shape, data, material, localX, localY, localRot)
	local id = W.createCollider(w)
	if bodyID then W.setColliderBody(w, id, bodyID, localX, localY, localRot) end
	if shape == Shape.Type.Circle then W.setColliderShapeCircle(w, id, data)
	elseif shape == Shape.Type.Rectangle then W.setColliderShapeRectangle(w, id, data[1], data[2])
	elseif shape == Shape.Type.Polygon then W.setColliderShapePolygon(w, id, data) end
	if material then W.setColliderMaterial(w, id, material) end
	return id
end

T.suite('Collider identity and binding')
T.test('body, collider and trigger ID spaces are independent and monotonic', function()
	local w = W.create()
	local b1 = W.createStaticBody(w)
	local b2 = W.createDynamicBody(w)
	local c1 = W.createCollider(w)
	local c2 = W.createCollider(w)
	local t1 = W.createTrigger(w)
	local t2 = W.createTrigger(w)
	T.assertEqual(b1, 1); T.assertEqual(b2, 2)
	T.assertEqual(c1, 1); T.assertEqual(c2, 2)
	T.assertEqual(t1, 1); T.assertEqual(t2, 2)
	W.destroyCollider(w, c1)
	W.destroyTrigger(w, t1)
	W.destroyBody(w, b1)
	T.assertEqual(W.createCollider(w), 3, 'destroyed collider IDs are never reused')
	T.assertEqual(W.createTrigger(w), 3, 'destroyed trigger IDs are never reused')
	T.assertEqual(W.createDynamicBody(w), 3, 'destroyed body IDs are never reused')
	T.assertEqual(#ids(W.iterateBodyIDs, w), 2)
	T.assertEqual(#ids(W.iterateColliderIDs, w), 2)
	T.assertEqual(#ids(W.iterateTriggerIDs, w), 2)
	T.assertTrue(W.containsCollider(w, c2) and not W.containsCollider(w, c1))
	T.assertTrue(W.containsTrigger(w, t2) and not W.containsTrigger(w, t1))
	T.assertFalse(W.containsCollider(w, 0))
	W.destroy(w)
end)

T.test('unbound colliders validate optional arguments and attach/rebind/detach', function()
	freshMaterials()
	local w = W.create()
	local b1 = W.createDynamicBody(w)
	local b2 = W.createDynamicBody(w)
	W.setBodyPosition(w, b1, 10, 20)
	W.setBodyPosition(w, b2, -5, 3)
	W.setBodyRotation(w, b2, math.pi / 2)
	local c = W.createCollider(w)
	T.assertNil(W.getColliderBody(w, c))
	T.assertEqual(W.getColliderShape(w, c), Shape.Type.None)
	T.assertNear(W.getColliderAABB(w, c), 0, 0)
	T.assertEqual(W.getColliderShapeData(w, c), 0)
	T.assertEqual(#W.getColliderVertices(w, c), 0)
	T.assertEqual(W.getColliderMaterial(w, c), M.getID('Wood'))
	T.assertError(function() W.setColliderBody(w, c, 0) end, 'bodyID')
	T.assertError(function() W.setColliderBody(w, c, 1.5) end, 'bodyID')
	T.assertError(function() W.setColliderBody(w, c, 999) end, 'not found')
	T.assertError(function() W.setColliderBody(w, c, b1, INVALID) end, 'localX')
	T.assertError(function() W.setColliderBody(w, c, b1, 0, math.huge) end, 'localY')
	T.assertError(function() W.setColliderBody(w, c, b1, 0, 0, INVALID) end, 'localRotation')
	T.assertNil(W.getColliderBody(w, c), 'failed binding leaves the collider unbound')
	W.setColliderShapeCircle(w, c, 0.5)
	W.setColliderMaterial(w, c, 'DenseA')
	T.assertEqual(W.getColliderShape(w, c), Shape.Type.Circle)
	T.assertEqual(W.getColliderRadius(w, c), 0.5)
	W.setColliderBody(w, c, b1, 2, -1, 0)
	T.assertEqual(W.getColliderBody(w, c), b1)
	local lx, ly = W.getColliderLocalPosition(w, c)
	T.assertEqual(lx, 2); T.assertEqual(ly, -1)
	local minX, minY, maxX, maxY = W.getColliderAABB(w, c)
	T.assertNear(minX, 11.5, 1e-12); T.assertNear(minY, 18.5, 1e-12)
	T.assertNear(maxX, 12.5, 1e-12); T.assertNear(maxY, 19.5, 1e-12)
	-- Rebind without local arguments keeps the existing local transform.
	W.setColliderBody(w, c, b2)
	T.assertEqual(W.getColliderBody(w, c), b2)
	T.assertEqual(W.getColliderLocalPosition(w, c), 2)
	T.assertEqual(select(2, W.getColliderLocalPosition(w, c)), -1)
	-- Body rotation pi/2 maps local (2,-1) to world offset (1,2) from (-5,3) => (-4,5).
	local bminX, bminY, bmaxX, bmaxY = W.getColliderAABB(w, c)
	T.assertNear(bminX, -4.5, 1e-12); T.assertNear(bminY, 4.5, 1e-12)
	T.assertNear(bmaxX, -3.5, 1e-12); T.assertNear(bmaxY, 5.5, 1e-12)
	-- Detach: bounds become zero, local transform is kept for future binding.
	W.setColliderBody(w, c, nil)
	T.assertNil(W.getColliderBody(w, c))
	T.assertNear(W.getColliderAABB(w, c), 0, 0)
	T.assertEqual(select(2, W.getColliderLocalPosition(w, c)), -1)
	T.assertEqual(W.getColliderLocalRotation(w, c), 0)
	W.setColliderBody(w, c, b1, nil, 4, 0.25)
	local lx2, ly2 = W.getColliderLocalPosition(w, c)
	T.assertEqual(lx2, 2, 'omitted localX keeps the old value'); T.assertEqual(ly2, 4)
	T.assertEqual(W.getColliderLocalRotation(w, c), 0.25)
	local mass = W.getBodyMass(w, b1)
	T.assertTrue(mass > 0, 'bound shaped collider gives mass')
	T.assertEqual(W.getBodyMass(w, b2), 0, 'former body no longer owns collider mass')
	W.destroy(w)
end)

T.test('shape, local transform and AABB validation with defensive copies', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	W.setBodyPosition(w, b, 5, 6)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	W.setColliderShapeRectangle(w, c, 4, 2)
	local minX, minY, maxX, maxY = W.getColliderAABB(w, c)
	T.assertNear(minX, 3, 1e-12); T.assertNear(minY, 5, 1e-12)
	T.assertNear(maxX, 7, 1e-12); T.assertNear(maxY, 7, 1e-12)
	T.assertEqual(W.getColliderRadius(w, c), 0)
	local data = W.getColliderShapeData(w, c)
	T.assertDeepEqual(data, { 4, 2 })
	data[1] = 999
	T.assertDeepEqual(W.getColliderShapeData(w, c), { 4, 2 }, 'getColliderShapeData returns a copy')
	local verts = W.getColliderVertices(w, c)
	T.assertEqual(#verts, 4)
	verts[1][1] = 12345
	T.assertTrue(W.getColliderVertices(w, c)[1][1] < 100, 'getColliderVertices returns copies')
	-- Body rotation rotates both the local offset and the shape.
	W.setBodyRotation(w, b, math.pi / 2)
	W.setBodyPosition(w, b, 0, 0)
	W.setColliderLocalPosition(w, c, 2, 0)
	local ax, ay, bx, by = W.getColliderAABB(w, c)
	T.assertNear(ax, -1, 1e-12); T.assertNear(ay, 0, 1e-12)
	T.assertNear(bx, 1, 1e-12); T.assertNear(by, 4, 1e-12)
	-- Polygon winding is normalized to CCW and localRotation is applied.
	local poly = W.createCollider(w)
	W.setColliderBody(w, poly, b, 0, 0, math.pi / 2)
	W.setColliderShapePolygon(w, poly, { { -1, 0 }, { 0, 1 }, { 1, 0 } }) -- clockwise input
	local pv = W.getColliderVertices(w, poly)
	T.assertEqual(#pv, 3)
	-- body rotation + local rotation = pi; normalized CCW triangle maps to these vertices
	local expected = { { -1, 0 }, { 0, -1 }, { 1, 0 } }
	for i = 1, 3 do
		local found = false
		for j = 1, 3 do
			if math.abs(pv[i][1] - expected[j][1]) < 1e-9 and math.abs(pv[i][2] - expected[j][2]) < 1e-9 then found = true end
		end
		T.assertTrue(found, 'transformed polygon vertex ' .. i)
	end
	-- Invalid inputs never mutate the existing shape.
	T.assertError(function() W.setColliderShapeCircle(w, c, 0) end, 'radius')
	T.assertError(function() W.setColliderShapeCircle(w, c, INVALID) end, 'radius')
	T.assertError(function() W.setColliderShapeRectangle(w, c, 0, 1) end, 'width')
	T.assertError(function() W.setColliderShapeRectangle(w, c, 1, -1) end, 'height')
	T.assertError(function() W.setColliderShapePolygon(w, c, { { 0, 0 }, { 1, 0 } }) end, 'vertices')
	T.assertError(function() W.setColliderShapePolygon(w, c, { { 0, 0 }, { 2, 0 }, { 2, 2 }, { 0.5, 0.5 }, { 0, 2 } }) end, 'convex')
	T.assertError(function() W.setColliderShape(w, c, 99, 1) end, 'shape')
	T.assertError(function() W.setColliderLocalPosition(w, c, INVALID, 0) end, 'x')
	T.assertError(function() W.setColliderLocalRotation(w, c, math.huge) end, 'rotation')
	T.assertEqual(W.getColliderShape(w, c), Shape.Type.Rectangle)
	T.assertDeepEqual(W.getColliderShapeData(w, c), { 4, 2 })
	W.setColliderShape(w, c, Shape.Type.None, 0)
	T.assertEqual(W.getColliderShape(w, c), Shape.Type.None)
	T.assertError(function() W.getColliderShape(w, c + 99) end, 'not found')
	W.destroy(w)
end)

T.suite('Collider mass and drag derivation')
T.test('multiple colliders sum mass and inertia using density, area and parallel axis', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	local c1 = addCollider(w, b, Shape.Type.Rectangle, { 2, 4 }, 'DenseA', 0, 0, 0)
	local c2 = addCollider(w, b, Shape.Type.Circle, 1, 'DenseB', 3, 4, 0)
	local mass, invMass = W.getBodyMass(w, b)
	local rectMass = 3 * 8
	local circMass = 2 * math.pi
	T.assertNear(mass, rectMass + circMass, 1e-9)
	T.assertNear(invMass, 1 / (rectMass + circMass), 1e-12)
	local angularMass, invAngularMass = W.getBodyAngularMass(w, b)
	local rectInertia = rectMass * (4 + 16) / 12
	local circInertia = 0.5 * circMass * 1 + circMass * (9 + 16)
	T.assertNear(angularMass, rectInertia + circInertia, 1e-9)
	T.assertNear(invAngularMass, 1 / (rectInertia + circInertia), 1e-12)
	-- Area-weighted drag: (8 * a + pi * b) / (8 + pi).
	local dt = 0.5
	W.setGravity(w, 0, 0)
	W.setBodyVelocity(w, b, 10, 0)
	W.setBodyAngularVelocity(w, b, 4)
	W.step(w, dt)
	local vx = W.getBodyVelocity(w, b)
	local expectedDrag = (8 * 1 + math.pi * 5) / (8 + math.pi)
	T.assertNear(vx, 10 * math.exp(-expectedDrag * dt), 1e-9, 'linear drag is area weighted')
	local expectedAngularDrag = (8 * 2 + math.pi * 10) / (8 + math.pi)
	T.assertNear(W.getBodyAngularVelocity(w, b), 4 * math.exp(-expectedAngularDrag * dt), 1e-9, 'angular drag is area weighted')
	-- Changes to binding, local offset, material and shape invalidate the cached mass.
	local massBefore = W.getBodyMass(w, b)
	W.setColliderLocalPosition(w, c2, 0, 0)
	local angularMass2 = W.getBodyAngularMass(w, b)
	T.assertNear(angularMass2, rectInertia + 0.5 * circMass * 1, 1e-9, 'moving a collider updates inertia')
	T.assertNear(W.getBodyMass(w, b), massBefore, 1e-9)
	W.setColliderMaterial(w, c1, 'DenseB')
	T.assertNear(W.getBodyMass(w, b), 2 * 8 + circMass, 1e-9, 'material change updates mass immediately')
	W.setColliderShapeRectangle(w, c1, 1, 2)
	T.assertNear(W.getBodyMass(w, b), 2 * 2 + circMass, 1e-9, 'shape change updates mass immediately')
	W.setColliderBody(w, c2, nil)
	T.assertNear(W.getBodyMass(w, b), 4, 1e-9, 'detaching a collider removes its mass')
	local b2 = W.createDynamicBody(w)
	W.setColliderBody(w, c2, b2, 0, 0, 0)
	T.assertNear(W.getBodyMass(w, b2), circMass, 1e-9, 'rebinding gives mass to the new body')
	W.destroyCollider(w, c1)
	T.assertEqual(W.getBodyMass(w, b), 0, 'destroying the last shaped collider yields zero mass')
	W.destroy(w)
end)

T.test('polygon collider inertia respects local rotation and offset', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	-- Unit right triangle with legs 2, density 3: area 2, mass 6, inertia about its centroid = m*(a^2+b^2)/18 = 6*8/18 = 8/3.
	-- Inertia about origin (centroid at (2/3, 2/3)): 8/3 + 6 * (8/9) = 8.
	local c = addCollider(w, b, Shape.Type.Polygon, { { 0, 0 }, { 2, 0 }, { 0, 2 } }, 'DenseA', 0, 0, 0)
	T.assertNear(W.getBodyMass(w, b), 6, 1e-9)
	T.assertNear(select(1, W.getBodyAngularMass(w, b)), 8, 1e-9)
	W.setColliderLocalPosition(w, c, 1, 0)
	-- Parallel axis shift d=(1,0) from origin: I = 8 + 2*m*(d . centroid) + m*|d|^2 = 8 + 8 + 6 = 22.
	T.assertNear(select(1, W.getBodyAngularMass(w, b)), 22, 1e-9)
	W.setColliderLocalRotation(w, c, math.pi / 2)
	local rotated = select(1, W.getBodyAngularMass(w, b))
	-- Rotating the triangle about the body origin changes the perpendicular distance from the body origin.
	T.assertTrue(math.abs(rotated - (8 + 6)) > 1e-6, 'local rotation changes polygon inertia')
	W.setColliderMaterial(w, c, 'NoDrag')
	W.setGravity(w, 0, 0)
	W.setBodyVelocity(w, b, 5, 0)
	W.step(w, 1)
	T.assertNear(W.getBodyVelocity(w, b), 5, 1e-12, 'zero drag keeps linear velocity')
	W.destroy(w)
end)

T.test('non-dynamic bodies and shapeless colliders have zero mass and drag', function()
	freshMaterials()
	local w = W.create()
	local s = W.createStaticBody(w)
	local k = W.createKinematicBody(w)
	addCollider(w, s, Shape.Type.Rectangle, { 4, 4 }, 'DenseA')
	addCollider(w, k, Shape.Type.Rectangle, { 4, 4 }, 'DenseA')
	for _, id in ipairs({ s, k }) do
		T.assertEqual(W.getBodyMass(w, id), 0)
		T.assertEqual(select(2, W.getBodyMass(w, id)), 0)
		T.assertEqual(W.getBodyAngularMass(w, id), 0)
	end
	W.setBodyVelocity(w, k, 3, 4)
	W.setBodyAngularVelocity(w, k, 2)
	W.step(w, 0.5)
	local vx, vy = W.getBodyVelocity(w, k)
	T.assertNear(vx, 3, 1e-12); T.assertNear(vy, 4, 1e-12)
	T.assertNear(W.getBodyAngularVelocity(w, k), 2, 1e-12)
	local d = W.createDynamicBody(w)
	T.assertEqual(W.getBodyMass(w, d), 0)
	W.setColliderShapeCircle(w, addCollider(w, d, Shape.Type.None, nil, 'DenseA'), 1)
	T.assertTrue(W.getBodyMass(w, d) > 0)
	W.destroy(w)
end)

T.suite('Multiple colliders per body')
T.test('colliders on the same body never collide with each other', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	addCollider(w, b, Shape.Type.Rectangle, { 2, 2 }, 'DenseA', 0, 0, 0)
	addCollider(w, b, Shape.Type.Rectangle, { 2, 2 }, 'DenseB', 0, 0, 0)
	addCollider(w, b, Shape.Type.Circle, 1, 'DenseA', 0, 0, 0)
	W.setGravity(w, 0, 0)
	for _ = 1, 10 do W.step(w, 1 / 60) end
	T.assertEqual(W.getContactCount(w), 0, 'overlapping colliders on one body produce no contacts')
	W.destroy(w)
end)

T.test('one body collides through each of its colliders with independent contacts', function()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local floor = W.createStaticBody(w)
	W.setBodyPosition(w, floor, 0, 0)
	addCollider(w, floor, Shape.Type.Rectangle, { 40, 2 }, 'NoDrag', 0, 0, 0)
	local b = W.createDynamicBody(w)
	W.setBodyPosition(w, b, 0, 2)
	local c1 = addCollider(w, b, Shape.Type.Rectangle, { 2, 2 }, 'DenseA', -3, 0, 0)
	local c2 = addCollider(w, b, Shape.Type.Circle, 1, 'DenseB', 3, 0, 0)
	W.setGravity(w, 0, -10)
	for _ = 1, 180 do W.step(w, 1 / 60) end
	local _, y = W.getBodyPosition(w, b)
	T.assertBetween(y, 1.97, 2.05, 'body rests on floor with two separate support points')
	local contacts = W.getContacts(w)
	T.assertEqual(#contacts, 2, 'one contact per collider pair')
	local seen = {}
	for i = 1, #contacts do
		local ct = contacts[i]
		local ka, kb = ct.colliderID1, ct.colliderID2
		T.assertTrue(ka < kb, 'collider IDs canonical ascending')
		T.assertEqual(ct.bodyID1, 1, 'lower collider ID belongs to the static floor')
		T.assertEqual(ct.bodyID2, b)
		T.assertTrue(ct.points[1].featureID ~= 0)
		T.assertTrue(ct.pointCount == 2 or ct.pointCount == 1)
		local key = ct.colliderID1 .. ':' .. ct.colliderID2
		T.assertNil(seen[key], 'each collider pair appears once')
		seen[key] = true
	end
	local sawC1, sawC2 = false, false
	for key in pairs(seen) do
		if key == '1:' .. c1 then sawC1 = true end
		if key == '1:' .. c2 then sawC2 = true end
	end
	T.assertTrue(sawC1 and sawC2, 'contacts cover both colliders')
	-- Removing one collider leaves the other supporting the body.
	W.destroyCollider(w, c1)
	T.assertEqual(W.getContactCount(w), 1, 'unrelated supporting contact survives')
	T.assertEqual(W.getContacts(w)[1].colliderID2, c2)
	for _ = 1, 120 do W.step(w, 1 / 60) end
	contacts = W.getContacts(w)
	T.assertTrue(#contacts >= 1, 'remaining collider still collides')
	for i = 1, #contacts do
		T.assertEqual(contacts[i].bodyID1, 1)
		T.assertEqual(contacts[i].bodyID2, b)
	end
	local mass = W.getBodyMass(w, b)
	T.assertNear(mass, 2 * math.pi, 1e-9, 'mass only includes the remaining circle collider')
	W.destroy(w)
end)

T.test('destroying a body removes its colliders and triggers; next IDs stay monotonic', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	local c1 = addCollider(w, b, Shape.Type.Circle, 1, 'Wood')
	local c2 = addCollider(w, b, Shape.Type.Rectangle, { 1, 1 }, 'Steel')
	local t1 = W.createTrigger(w)
	W.setTriggerBody(w, t1, b, 0, 0, 0)
	W.setTriggerShapeCircle(w, t1, 1)
	local other = W.createDynamicBody(w)
	local stay = addCollider(w, other, Shape.Type.Circle, 1, 'Wood')
	T.assertEqual(#ids(W.iterateColliderIDs, w), 3)
	W.destroyBody(w, b)
	T.assertFalse(W.hasBody(w, b))
	T.assertFalse(W.containsCollider(w, c1) or W.containsCollider(w, c2))
	T.assertFalse(W.containsTrigger(w, t1))
	T.assertTrue(W.containsCollider(w, stay))
	T.assertEqual(#ids(W.iterateColliderIDs, w), 1)
	local nb = W.createDynamicBody(w)
	T.assertEqual(nb, 3)
	T.assertEqual(W.createCollider(w), 4)
	T.assertEqual(W.createTrigger(w), 2)
	T.assertError(function() W.getColliderShape(w, c1) end, 'not found')
	T.assertError(function() W.getTriggerShape(w, t1) end, 'not found')
	T.assertError(function() W.destroyBody(w, b) end, 'does not exist')
	T.assertError(function() W.destroyCollider(w, c1) end, 'not found')
	T.assertError(function() W.destroyTrigger(w, t1) end, 'not found')
	W.destroy(w)
end)

return true
