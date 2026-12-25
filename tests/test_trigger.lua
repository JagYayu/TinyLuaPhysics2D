-- Trigger core: independent sensor entities, binding, shapes, layers and isolation from simulation.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local FC = M.FrictionCombine
local INVALID = 0 / 0

local function freshMaterials()
	M.reset(false)
	M.register('TriggerTestFloor', 1, 0, 0.4, 0.3, FC.Average, 0, 0)
	M.register('TriggerTestBody', 1, 0, 0.4, 0.3, FC.Average, 0, 0)
end

local function addBox(w, bodyType, x, y, width, height, material)
	local b
	if bodyType == 'static' then b = W.createStaticBody(w)
	elseif bodyType == 'dynamic' then b = W.createDynamicBody(w)
	else b = W.createKinematicBody(w) end
	W.setBodyPosition(w, b, x, y)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	W.setColliderShapeRectangle(w, c, width, height)
	W.setColliderMaterial(w, c, material)
	return b, c
end

T.suite('Trigger data and binding')
T.test('trigger lifecycle, validation and shape accessors', function()
	freshMaterials()
	local w = W.create()
	local t = W.createTrigger(w)
	T.assertTrue(W.containsTrigger(w, t))
	T.assertNil(W.getTriggerBody(w, t))
	T.assertEqual(W.getTriggerShape(w, t), Shape.Type.None)
	T.assertEqual(W.getTriggerShapeData(w, t), 0)
	T.assertNear(W.getTriggerAABB(w, t), 0, 0)
	T.assertEqual(#W.getTriggerVertices(w, t), 0)
	T.assertEqual(W.getTriggerLayerMask(w, t), 4294967295)
	T.assertNil(W.getTriggerLayer(w, t))
	T.assertTrue(W.getTriggerSerializable(w, t))
	T.assertEqual(W.getTriggerMaterial, nil, 'triggers have no material API')
	T.assertEqual(W.setTriggerMaterial, nil, 'triggers have no material API')
	T.assertError(function() W.createTrigger(w + 77) end, 'world')
	T.assertError(function() W.getTriggerShape(w, t + 77) end, 'triggerID')
	T.assertError(function() W.setTriggerShapeCircle(w, t, 0) end, 'radius')
	T.assertError(function() W.setTriggerShapeCircle(w, t, INVALID) end, 'radius')
	T.assertError(function() W.setTriggerShapeRectangle(w, t, 0, 1) end, 'width')
	T.assertError(function() W.setTriggerShapeRectangle(w, t, 1, 0) end, 'height')
	T.assertError(function() W.setTriggerShapePolygon(w, t, { { 0, 0 }, { 1, 0 } }) end, 'vertices')
	T.assertError(function() W.setTriggerShapePolygon(w, t, { { 0, 0 }, { 2, 0 }, { 2, 2 }, { 0.5, 0.5 }, { 0, 2 } }) end, 'convex')
	T.assertError(function() W.setTriggerShape(w, t, 42, 1) end, 'shape')
	T.assertError(function() W.setTriggerLocalPosition(w, t, INVALID, 0) end, 'x')
	T.assertError(function() W.setTriggerLocalRotation(w, t, math.huge) end, 'rotation')
	W.setTriggerShapeRectangle(w, t, 3, 1.5)
	T.assertEqual(W.getTriggerShape(w, t), Shape.Type.Rectangle)
	local data = W.getTriggerShapeData(w, t)
	T.assertDeepEqual(data, { 3, 1.5 })
	data[1] = 99
	T.assertDeepEqual(W.getTriggerShapeData(w, t), { 3, 1.5 }, 'trigger shape data is copied')
	W.setTriggerShapePolygon(w, t, { { -1, 0 }, { 0, 1 }, { 1, 0 } }) -- clockwise input
	local stored = W.getTriggerShapeData(w, t)
	T.assertEqual(#stored, 3)
	local signedArea = 0
	for i = 1, 3 do
		local j = i == 3 and 1 or i + 1
		signedArea = signedArea + stored[i][1] * stored[j][2] - stored[j][1] * stored[i][2]
	end
	T.assertTrue(signedArea > 0, 'trigger polygon is normalized to CCW')
	W.setTriggerShape(w, t, Shape.Type.None, 0)
	T.assertEqual(W.getTriggerShape(w, t), Shape.Type.None)
	W.destroyTrigger(w, t)
	T.assertFalse(W.containsTrigger(w, t))
	T.assertError(function() W.destroyTrigger(w, t) end, 'not found')
	T.assertError(function() W.getTriggerLayerMask(w, t) end, 'not found')
	T.assertError(function() W.containsTrigger(w + 5, 1) end, 'world')
	W.destroy(w)
end)

T.test('trigger binding, local transform composition and detachment', function()
	freshMaterials()
	local w = W.create()
	local b1 = W.createDynamicBody(w)
	local b2 = W.createDynamicBody(w)
	W.setBodyPosition(w, b1, 10, 0)
	W.setBodyRotation(w, b1, math.pi / 2)
	W.setBodyPosition(w, b2, -4, 2)
	local t = W.createTrigger(w)
	T.assertError(function() W.setTriggerBody(w, t, 0) end, 'bodyID')
	T.assertError(function() W.setTriggerBody(w, t, 2.5) end, 'bodyID')
	T.assertError(function() W.setTriggerBody(w, t, 999) end, 'not found')
	T.assertError(function() W.setTriggerBody(w, t, b1, INVALID) end, 'localX')
	T.assertError(function() W.setTriggerBody(w, t, b1, 0, math.huge) end, 'localY')
	T.assertError(function() W.setTriggerBody(w, t, b1, 0, 0, INVALID) end, 'localRotation')
	T.assertNil(W.getTriggerBody(w, t), 'failed binding leaves the trigger unbound')
	W.setTriggerShapeRectangle(w, t, 2, 1)
	-- body rotation pi/2 maps local offset (3,0) to world (10,3); combined rotation pi/2 + pi/2 = pi leaves a 2x1 rect axis aligned.
	W.setTriggerBody(w, t, b1, 3, 0, math.pi / 2)
	local minX, minY, maxX, maxY = W.getTriggerAABB(w, t)
	T.assertNear(minX, 9, 1e-12); T.assertNear(minY, 2.5, 1e-12)
	T.assertNear(maxX, 11, 1e-12); T.assertNear(maxY, 3.5, 1e-12)
	local verts = W.getTriggerVertices(w, t)
	T.assertEqual(#verts, 4)
	local firstX, firstY = verts[1][1], verts[1][2]
	verts[1][1] = 1000
	T.assertEqual(W.getTriggerVertices(w, t)[1][1], firstX, 'trigger vertices are copies')
	T.assertEqual(W.getTriggerVertices(w, t)[1][2], firstY)
	-- Rebind keeping the local transform, then change local rotation.
	W.setTriggerBody(w, t, b2)
	T.assertEqual(W.getTriggerBody(w, t), b2)
	local lx, ly = W.getTriggerLocalPosition(w, t)
	T.assertEqual(lx, 3); T.assertEqual(ly, 0)
	T.assertNear(W.getTriggerLocalRotation(w, t), math.pi / 2, 1e-12)
	-- b2 at (-4,2) rotation 0, local (3,0), rect local rotated pi/2 => 1 wide, 2 high.
	local ax, ay, bx, by = W.getTriggerAABB(w, t)
	T.assertNear(ax, -1.5, 1e-12); T.assertNear(ay, 1, 1e-12)
	T.assertNear(bx, -0.5, 1e-12); T.assertNear(by, 3, 1e-12)
	W.setTriggerLocalPosition(w, t, 0, 1)
	T.assertEqual(select(2, W.getTriggerLocalPosition(w, t)), 1)
	W.setTriggerLocalRotation(w, t, 0)
	T.assertEqual(W.getTriggerLocalRotation(w, t), 0)
	local cx, cy, dx, dy = W.getTriggerAABB(w, t)
	T.assertNear(cx, -5, 1e-12); T.assertNear(cy, 2.5, 1e-12)
	T.assertNear(dx, -3, 1e-12); T.assertNear(dy, 3.5, 1e-12)
	-- Detach: bounds are zeroed and the local transform is kept.
	W.setTriggerBody(w, t, nil)
	T.assertNil(W.getTriggerBody(w, t))
	T.assertNear(W.getTriggerAABB(w, t), 0, 0)
	T.assertEqual(select(2, W.getTriggerLocalPosition(w, t)), 1)
	-- Rebinding with replacement arguments.
	W.setTriggerBody(w, t, b1, nil, 2, 0.5)
	local ex, ey = W.getTriggerLocalPosition(w, t)
	T.assertEqual(ex, 0, 'omitted localX keeps the old value'); T.assertEqual(ey, 2)
	T.assertEqual(W.getTriggerLocalRotation(w, t), 0.5)
	W.destroy(w)
end)

T.test('destroying a collider does not affect triggers on the same body', function()
	freshMaterials()
	local w = W.create()
	local b = W.createDynamicBody(w)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	W.setColliderShapeCircle(w, c, 1)
	local t = W.createTrigger(w)
	W.setTriggerBody(w, t, b, 0, 0, 0)
	W.setTriggerShapeCircle(w, t, 2)
	W.destroyCollider(w, c)
	T.assertTrue(W.containsTrigger(w, t))
	T.assertEqual(W.getTriggerBody(w, t), b)
	local c2 = W.createCollider(w)
	W.setColliderBody(w, c2, b, 0, 0, 0)
	W.destroyTrigger(w, t)
	T.assertTrue(W.containsCollider(w, c2), 'destroying a trigger does not remove colliders')
	T.assertTrue(W.hasBody(w, b))
	W.destroyBody(w, b)
	T.assertFalse(W.containsCollider(w, c2))
	T.assertFalse(W.containsTrigger(w, t))
	T.assertError(function() W.getTriggerBody(w, t) end, 'not found')
	W.destroy(w)
end)

T.suite('Trigger simulation isolation')
T.test('triggers add no mass, drag, contacts or collision response', function()
	freshMaterials()
	local function run(withTrigger)
		local w = W.create()
		W.setGravity(w, 0, -10)
		W.setSleepingEnabled(w, false)
		local floor, floorC = addBox(w, 'static', 0, 0, 20, 2, 'TriggerTestFloor')
		local box, boxC = addBox(w, 'dynamic', 0, 2.2, 2, 2, 'TriggerTestBody')
		if withTrigger then
			-- Overlapping dynamic box and floor triggers attached to bodies and one free trigger.
			local t1 = W.createTrigger(w)
			W.setTriggerBody(w, t1, box, 0, 0, 0)
			W.setTriggerShapeRectangle(w, t1, 1, 1)
			local t2 = W.createTrigger(w)
			W.setTriggerBody(w, t2, floor, 0, 2, 0)
			W.setTriggerShapePolygon(w, t2, { { -2, -1 }, { 2, -1 }, { 0, 1 } })
			local t3 = W.createTrigger(w)
			W.setTriggerShapeCircle(w, t3, 3)
		end
		local mass, invMass = W.getBodyMass(w, box)
		local angularMass = W.getBodyAngularMass(w, box)
		for _ = 1, 120 do W.step(w, 1 / 60) end
		local x, y = W.getBodyPosition(w, box)
		local vx, vy = W.getBodyVelocity(w, box)
		local contacts = W.getContacts(w)
		for i = 1, #contacts do
			T.assertTrue(contacts[i].colliderID1 ~= nil and contacts[i].colliderID2 ~= nil)
		end
		return { x = x, y = y, vx = vx, vy = vy, mass = mass, invMass = invMass, angularMass = angularMass,
			contacts = #contacts, boxC = boxC, floorC = floorC }
	end
	local plain = run(false)
	local withTriggers = run(true)
	T.assertEqual(withTriggers.mass, plain.mass, 'trigger does not change mass')
	T.assertEqual(withTriggers.invMass, plain.invMass)
	T.assertEqual(withTriggers.angularMass, plain.angularMass)
	T.assertEqual(withTriggers.contacts, plain.contacts, 'trigger does not create collider contacts')
	T.assertNear(withTriggers.x, plain.x, 1e-12, 'trigger does not affect x')
	T.assertNear(withTriggers.y, plain.y, 1e-12, 'trigger does not affect y')
	T.assertNear(withTriggers.vx, plain.vx, 1e-12, 'trigger does not affect vx')
	T.assertNear(withTriggers.vy, plain.vy, 1e-12, 'trigger does not affect vy')
	T.assertTrue(withTriggers.contacts >= 1)
end)

T.test('triggers move rigidly with their body and ignore gravity and forces', function()
	freshMaterials()
	local w = W.create()
	local body = W.createDynamicBody(w)
	W.setBodyPosition(w, body, 2, 3)
	local t = W.createTrigger(w)
	W.setTriggerBody(w, t, body, 1, 0, 0)
	W.setTriggerShapeCircle(w, t, 0.5)
	W.setGravity(w, 0, -10)
	for _ = 1, 60 do W.step(w, 1 / 60) end
	-- The trigger is kinematic geometry: it has no velocity/gravity of its own and simply follows the body.
	local bx, by = W.getBodyPosition(w, body)
	local tx, ty = W.getTriggerLocalPosition(w, t)
	local cx, cy = bx + tx, by + ty
	local minX, minY, maxX, maxY = W.getTriggerAABB(w, t)
	T.assertNear((minX + maxX) * 0.5, cx, 1e-12)
	T.assertNear((minY + maxY) * 0.5, cy, 1e-12)
	T.assertNear(maxX - minX, 1, 1e-12)
	T.assertNear(maxY - minY, 1, 1e-12)
	T.assertEqual(W.getTriggerBody(w, t), body)
	W.destroy(w)
end)

return true
