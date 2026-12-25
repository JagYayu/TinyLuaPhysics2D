-- Collision math, Material registry, and Shape helpers.

local T = ...

local function box(cx, cy, hx, hy)
	return { { cx - hx, cy - hy }, { cx + hx, cy - hy }, { cx + hx, cy + hy }, { cx - hx, cy + hy } }
end

local function assertUnit(x, y, msg)
	T.assertNear(x * x + y * y, 1, 1e-9, msg or 'normal must be unit length')
end

T.suite('Collision AABB and circles')
T.test('checkAABB uses strict overlap (touching is not a collision)', function()
	T.assertTrue(TLP2D.Collision.checkAABB({ 0, 0, 2, 2 }, { 1, 1, 3, 3 }))
	T.assertTrue(TLP2D.Collision.checkAABB({ 0, 0, 4, 4 }, { 1, 1, 2, 2 }))
	T.assertFalse(TLP2D.Collision.checkAABB({ 0, 0, 2, 2 }, { 2, 0, 4, 2 }))
	T.assertFalse(TLP2D.Collision.checkAABB({ 0, 0, 2, 2 }, { 0, 2, 2, 4 }))
	T.assertFalse(TLP2D.Collision.checkAABB({ 0, 0, 2, 2 }, { 3, 3, 4, 4 }))
end)

T.test('circle check and intersection', function()
	T.assertTrue(TLP2D.Collision.checkCircleWithCircle(0, 0, 1, 1.5, 0, 1))
	T.assertFalse(TLP2D.Collision.checkCircleWithCircle(0, 0, 1, 2, 0, 1))
	T.assertFalse(TLP2D.Collision.checkCircleWithCircle(0, 0, 1, 2.001, 0, 1))
	T.assertFalse(TLP2D.Collision.checkCircleWithCircle(0, 0, 0, 0, 0, 0))
	T.assertFalse(TLP2D.Collision.checkCircleWithCircle(0, 0, 0/0, 0, 0, 1))
	local depth, nx, ny = TLP2D.Collision.intersectCircleWithCircle(0, 0, 1, 1.5, 0, 1)
	T.assertNear(depth, 0.5, 1e-12)
	T.assertNear(nx, 1, 1e-12); T.assertNear(ny, 0, 1e-12)
	assertUnit(nx, ny)
	depth, nx, ny = TLP2D.Collision.intersectCircleWithCircle(0, 0, 1, 0, 2, 1)
	T.assertNil(depth, 'touching circles must not intersect')
	T.assertNear(nx, 0, 0); T.assertNear(ny, 0, 0)
	depth, nx, ny = TLP2D.Collision.intersectCircleWithCircle(0, 0, 1, 0, 0, 2)
	T.assertNear(depth, 3, 1e-12)
	T.assertNear(nx, 1, 1e-12); T.assertNear(ny, 0, 1e-12)
	depth = TLP2D.Collision.intersectCircleWithCircle(0, 0, 1, 0/0, 0, 1)
	T.assertNil(depth)
	depth = TLP2D.Collision.intersectCircleWithCircle(0, 0, -1, -1, 0, 1)
	T.assertNil(depth)
end)

T.suite('Collision polygons')
T.test('polygon check and SAT intersection orientation', function()
	local a = box(0, 0, 1, 1)
	local b = box(1, 0, 1, 1)
	T.assertTrue(TLP2D.Collision.checkPolygonWithPolygon(a, b))
	T.assertFalse(TLP2D.Collision.checkPolygonWithPolygon(a, box(2, 0, 1, 1)), 'touching polygons do not collide')
	T.assertFalse(TLP2D.Collision.checkPolygonWithPolygon(a, box(5, 0, 1, 1)))
	T.assertFalse(TLP2D.Collision.checkPolygonWithPolygon({}, b))
	T.assertFalse(TLP2D.Collision.checkPolygonWithPolygon({ { 0, 0 }, { 1, 0 } }, b))
	T.assertFalse(TLP2D.Collision.checkPolygonWithPolygon({ { 0, 0 }, { 1, 0 }, { 2, 0 } }, b))

	local depth, nx, ny = TLP2D.Collision.intersectPolygonWithPolygon(0, 0, a, 1, 0, b)
	T.assertNear(depth, 1, 1e-9)
	T.assertNear(nx, 1, 1e-9); T.assertNear(ny, 0, 1e-9)
	assertUnit(nx, ny)
	local depthBack, nxBack, nyBack = TLP2D.Collision.intersectPolygonWithPolygon(1, 0, b, 0, 0, a)
	T.assertNear(depthBack, 1, 1e-9)
	T.assertNear(nxBack, -1, 1e-9); T.assertNear(nyBack, 0, 1e-9)

	depth, nx, ny = TLP2D.Collision.intersectPolygonWithPolygon(0, 0, a, 0, 1, box(0, 1, 1, 1))
	T.assertNear(depth, 1, 1e-9)
	T.assertNear(nx, 0, 1e-9); T.assertNear(ny, 1, 1e-9)

	-- CW input needs no special handling: vertices are world-space geometry.
	local cw = { { -1, -1 }, { -1, 1 }, { 1, 1 }, { 1, -1 } }
	local hit, hitDepth, hx, hy = TLP2D.Collision.checkPolygonWithPolygon(cw, a)
	T.assertTrue(hit)
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithPolygon(0, 0, cw, 1, 0, b)
	T.assertNear(depth, 1, 1e-9)
	T.assertNear(nx, 1, 1e-9); T.assertNear(ny, 0, 1e-9)

	-- Coincident polygon centers use body positions as deterministic tie-break.
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithPolygon(-1, 0, a, 1, 0, a)
	T.assertNear(depth, 2, 1e-9)
	T.assertNear(nx, 1, 1e-9); T.assertNear(ny, 0, 1e-9)
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithPolygon(1, 0, a, -1, 0, a)
	T.assertNear(nx, -1, 1e-9); T.assertNear(ny, 0, 1e-9)

	-- Invalid geometry fails safe.
	T.assertNil(TLP2D.Collision.intersectPolygonWithPolygon(0, 0, {}, 0, 0, b))
	T.assertNil(TLP2D.Collision.intersectPolygonWithPolygon(0, 0, a, 0, 0, { { 0, 0 }, { 1, 0 }, { 2, 0 } }))
	T.assertNil(TLP2D.Collision.intersectPolygonWithPolygon(0, 0, { { 0, 0 }, { 1, 0/0 }, { 1, 1 } }, 0, 0, b))
end)

T.test('polygon versus circle intersection and containment', function()
	local square = box(0, 0, 1, 1)
	local depth, nx, ny = TLP2D.Collision.intersectPolygonWithCircle(square, 0, 2, 1.5)
	T.assertNear(depth, 0.5, 1e-9)
	T.assertNear(nx, 0, 1e-9); T.assertNear(ny, 1, 1e-9)
	assertUnit(nx, ny)
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithCircle(square, 2, 0, 1.5)
	T.assertNear(depth, 0.5, 1e-9)
	T.assertNear(nx, 1, 1e-9); T.assertNear(ny, 0, 1e-9)
	-- Outside touching is not a collision.
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0, 2, 1))
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0, 3, 1))
	-- Circle center inside: push-out normal goes from circle toward closest boundary.
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithCircle(square, 0, 0.5, 1)
	T.assertNear(depth, 1.5, 1e-9)
	T.assertNear(nx, 0, 1e-9); T.assertNear(ny, 1, 1e-9)
	depth, nx, ny = TLP2D.Collision.intersectPolygonWithCircle(square, -0.5, 0, 1)
	T.assertNear(depth, 1.5, 1e-9)
	T.assertNear(nx, -1, 1e-9); T.assertNear(ny, 0, 1e-9)
	-- Malformed polygon / radius fails safe.
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle({}, 0, 0, 1))
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0, 0, 0))
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0, 0, -1))
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0/0, 0, 1))
	T.assertNil(TLP2D.Collision.intersectPolygonWithCircle(square, 0, 0, 0/0))
end)

T.suite('Collision contacts')
T.test('circle contacts are fresh and on the surface', function()
	local contact = TLP2D.Collision.contactCircleWithCircle(0, 0, 1, 2, 0)
	T.assertEqual(contact.count, 1)
	T.assertNear(contact.list[1][1], 1, 1e-12)
	T.assertNear(contact.list[1][2], 0, 1e-12)
	contact.list[1][1] = 999
	local second = TLP2D.Collision.contactCircleWithCircle(0, 0, 1, 2, 0)
	T.assertNear(second.list[1][1], 1, 1e-12)
	local concentric = TLP2D.Collision.contactCircleWithCircle(0, 0, 2, 0, 0)
	T.assertEqual(concentric.count, 1)
	T.assertNear(concentric.list[1][1], 2, 1e-12)
end)

T.test('polygon-circle contacts use closest boundary point and fresh tables', function()
	local square = box(0, 0, 1, 1)
	local contact = TLP2D.Collision.contactPolygonWithCircle(square, 0, 2)
	T.assertEqual(contact.count, 1)
	T.assertNear(contact.list[1][1], 0, 1e-12)
	T.assertNear(contact.list[1][2], 1, 1e-12)
	contact.list[1][2] = -999
	local second = TLP2D.Collision.contactPolygonWithCircle(square, 0, 2)
	T.assertNear(second.list[1][2], 1, 1e-12)
	local empty = TLP2D.Collision.contactPolygonWithCircle({}, 0, 0)
	T.assertEqual(empty.count, 0)
	T.assertNotNil(empty.list)
end)

T.test('polygon-polygon contacts lie in overlap and respect normal', function()
	local a = box(0, 0, 1, 1)
	local b = box(0.5, 0, 1, 1)
	local contact = TLP2D.Collision.contactPolygonWithPolygon(a, b)
	T.assertEqual(contact.count, 2)
	for i = 1, contact.count do
		local p = contact.list[i]
		T.assertTrue(p[1] >= -0.5 - 1e-9 and p[1] <= 1 + 1e-9, 'contact x inside overlap')
		T.assertTrue(p[2] >= -1 - 1e-9 and p[2] <= 1 + 1e-9, 'contact y inside overlap')
	end
	local ys = { contact.list[1][2], contact.list[2][2] }
	if ys[1] > ys[2] then ys[1], ys[2] = ys[2], ys[1] end
	T.assertNear(ys[1], -1, 1e-9)
	T.assertNear(ys[2], 1, 1e-9)
	contact.list[1][1] = 777
	local second = TLP2D.Collision.contactPolygonWithPolygon(a, b)
	T.assertNotEqual(second.list[1][1], 777)

	-- Small polygon fully inside a bigger one still yields two contacts.
	local small = box(0, 0, 0.25, 0.25)
	local inner = TLP2D.Collision.contactPolygonWithPolygon(a, small)
	T.assertEqual(inner.count, 2)
	for i = 1, inner.count do
		T.assertNear(math.abs(inner.list[i][1]), 0.25, 1e-9)
	end

	-- Separated and invalid polygons yield zero contacts.
	T.assertEqual(TLP2D.Collision.contactPolygonWithPolygon(a, box(5, 0, 1, 1)).count, 0)
	T.assertEqual(TLP2D.Collision.contactPolygonWithPolygon(a, {}).count, 0)
	T.assertEqual(TLP2D.Collision.contactPolygonWithPolygon({}, {}).count, 0)
end)

T.suite('Material registry')
T.test('default materials and getters', function()
	T.assertEqual(TLP2D.Material.count(), 8)
	T.assertEqual(TLP2D.Material.contains('Wood'), true)
	T.assertEqual(TLP2D.Material.contains('Nope'), false)
	T.assertEqual(TLP2D.Material.getName(TLP2D.Material.getID('Rubber')), 'Rubber')
	T.assertNear(TLP2D.Material.getDensity('Glass'), 2.5, 1e-12)
	T.assertNear(TLP2D.Material.getRestitution('Rubber'), 0.8, 1e-12)
	T.assertNear(TLP2D.Material.getStaticFriction('Rubber'), 0.9, 1e-12)
	T.assertNear(TLP2D.Material.getDynamicFriction('Rubber'), 0.75, 1e-12)
	T.assertEqual(TLP2D.Material.getFrictionCombine('Rubber'), TLP2D.Material.FrictionCombine.Average)
	T.assertNear(TLP2D.Material.getLinearDrag('Wood'), 0.25, 1e-12)
	T.assertNear(TLP2D.Material.getAngularDrag('Wood'), 0.08, 1e-12)
	local count, firstName = 0, nil
	for id, data in TLP2D.Material.iterate() do
		count = count + 1
		if count == 1 then firstName = data.name end
		T.assertEqual(data.id, id)
		data.name = 'Mutated'
		data.density = 999
	end
	T.assertEqual(count, 8)
	T.assertEqual(firstName, 'Glass')
	T.assertEqual(TLP2D.Material.getName('Glass'), 'Glass', 'iterate must yield defensive copies')
	T.assertNear(TLP2D.Material.getDensity('Wood'), 0.6, 1e-12)
end)

T.test('getDefaultMaterial returns a defensive copy', function()
	local default = TLP2D.Material.getDefaultMaterial()
	T.assertEqual(default.name, 'Wood')
	default.name = 'Hacked'
	default.density = 999
	local again = TLP2D.Material.getDefaultMaterial()
	T.assertEqual(again.name, 'Wood')
	T.assertNear(again.density, 0.6, 1e-12)
	T.assertEqual(TLP2D.Material.getName('Wood'), 'Wood')
end)

T.test('register custom material and reject duplicates/invalid params', function()
	local id = TLP2D.Material.register('Custom', 3.0, 0.25, 0.5, 0.4, TLP2D.Material.FrictionCombine.Multiply, 0.1, 0.2)
	T.assertEqual(id, 9)
	T.assertTrue(TLP2D.Material.contains('Custom'))
	T.assertTrue(TLP2D.Material.contains(id))
	T.assertEqual(TLP2D.Material.getName(id), 'Custom')
	T.assertEqual(TLP2D.Material.getID('Custom'), id)
	T.assertNear(TLP2D.Material.getDensity(id), 3.0, 1e-12)
	T.assertNear(TLP2D.Material.getLinearDrag('Custom'), 0.1, 1e-12)
	T.assertNear(TLP2D.Material.getAngularDrag('Custom'), 0.2, 1e-12)
	T.assertEqual(TLP2D.Material.count(), 9)
	T.assertError(function() TLP2D.Material.register('Custom', 1, 0.1, 0.1, 0.1, 1, 0, 0) end, 'already exists')
	T.assertEqual(TLP2D.Material.count(), 9)
	T.assertError(function() TLP2D.Material.register(nil, 1, 0.1, 0.1, 0.1, 1, 0, 0) end, 'string expected')
	T.assertError(function() TLP2D.Material.register({}, 1, 0.1, 0.1, 0.1, 1, 0, 0) end, 'string expected')
	T.assertError(function() TLP2D.Material.register('Bad1', 0, 0.1, 0.1, 0.1, 1, 0, 0) end, 'density')
	T.assertError(function() TLP2D.Material.register('Bad2', 1, 1.1, 0.1, 0.1, 1, 0, 0) end, 'restitution')
	T.assertError(function() TLP2D.Material.register('Bad3', 1, 0.1, -0.1, 0.1, 1, 0, 0) end, 'staticFriction')
	T.assertError(function() TLP2D.Material.register('Bad4', 1, 0.1, 0.1, 2, 1, 0, 0) end, 'dynamicFriction')
	T.assertError(function() TLP2D.Material.register('Bad5', 1, 0.1, 0.1, 0.1, 99, 0, 0) end, 'frictionCombine')
	T.assertError(function() TLP2D.Material.register('Bad6', 1, 0.1, 0.1, 0.1, 1, -1, 0) end, 'linearDrag')
	T.assertError(function() TLP2D.Material.register('Bad7', 1, 0.1, 0.1, 0.1, 1, 0, -1) end, 'angularDrag')
	T.assertError(function() TLP2D.Material.register('Bad8', 0/0, 0.1, 0.1, 0.1, 1, 0, 0) end, 'density')
	T.assertError(function() TLP2D.Material.register('Bad9', math.huge, 0.1, 0.1, 0.1, 1, 0, 0) end, 'density')
	T.assertError(function() TLP2D.Material.register('Bad10', 1, 0.1, 0/0, 0.1, 1, 0, 0) end, 'staticFriction')
	T.assertEqual(TLP2D.Material.count(), 9, 'failed registrations must not add materials')
	local nextID = TLP2D.Material.register('Custom2', 1, 0, 0, 0, TLP2D.Material.FrictionCombine.Average, 0, 0)
	T.assertEqual(nextID, 10, 'failed registrations must not consume IDs')
end)

T.test('setDefaultMaterial validates and syncs Collider.DefaultMaterial', function()
	local originalDefault = TLP2D.Material.getDefaultMaterial()
	T.assertEqual(TLP2D.Material.setDefaultMaterial('Rubber'), TLP2D.Material.getID('Rubber'))
	T.assertEqual(TLP2D.Material.getDefaultMaterial().name, 'Rubber')
	T.assertEqual(TLP2D.Collider.DefaultMaterial, TLP2D.Material.getID('Rubber'))
	T.assertError(function() TLP2D.Material.setDefaultMaterial('Missing') end, 'Missing')
	T.assertError(function() TLP2D.Material.setDefaultMaterial({}) end)
	T.assertEqual(TLP2D.Material.getDefaultMaterial().name, 'Rubber')
	T.assertEqual(TLP2D.Material.setDefaultMaterial(originalDefault.id), originalDefault.id)
	T.assertEqual(TLP2D.Material.getDefaultMaterial().name, 'Wood')
	T.assertError(function() TLP2D.Material.getID(originalDefault) end, 'does not exist')
end)

T.test('getter errors mention the invalid material safely', function()
	local err = T.assertError(function() TLP2D.Material.getDensity('MissingMaterial') end, 'MissingMaterial')
	T.assertTrue(string.find(err, 'does not exist', 1, true) ~= nil)
	T.assertError(function() TLP2D.Material.getName({}) end, 'does not exist')
	T.assertError(function() TLP2D.Material.getID(0/0) end, 'does not exist')
end)

T.test('reset restores defaults and clears custom materials', function()
	local customID = TLP2D.Material.register('Temporary', 1, 0.2, 0.2, 0.2, TLP2D.Material.FrictionCombine.Average, 0, 0)
	TLP2D.Material.setDefaultMaterial('Temporary')
	TLP2D.Material.reset()
	T.assertEqual(TLP2D.Material.count(), 8)
	T.assertFalse(TLP2D.Material.contains('Temporary'))
	T.assertFalse(TLP2D.Material.contains(customID))
	T.assertEqual(TLP2D.Material.getDefaultMaterial().name, 'Wood')
	T.assertEqual(TLP2D.Collider.DefaultMaterial, TLP2D.Material.getID('Wood'))
	T.assertEqual(TLP2D.Material.getID('Wood'), 8)
end)

T.suite('Shape')
T.test('predefinePolygon validates, normalizes winding, and returns defensive copies', function()
	TLP2D.Shape.reset()
	local cw = { { 0, 0 }, { 0, 2 }, { 2, 0 } }
	local id = TLP2D.Shape.predefinePolygon('Tri', cw)
	T.assertEqual(id, 1)
	local vertices = TLP2D.Shape.getPredefinedPolygonVertices(id)
	T.assertEqual(#vertices, 3)
	-- Normalized to counter-clockwise winding (positive signed area).
	local area2 = 0
	for i = 1, #vertices do
		local a = vertices[i]
		local b = vertices[i == #vertices and 1 or i + 1]
		area2 = area2 + a[1] * b[2] - a[2] * b[1]
	end
	T.assertTrue(area2 > 0)
	T.assertNear(area2, 4, 1e-12)
	vertices[1][1] = 999
	vertices[1] = nil
	local again = TLP2D.Shape.getPredefinedPolygonVertices(id)
	T.assertEqual(#again, 3)
	T.assertTrue(again[1][1] ~= 999)
	T.assertEqual(cw[1][1], 0, 'caller input must not be mutated')
	T.assertEqual(#TLP2D.Shape.getPredefinedPolygonVertices(1), 3)
	T.assertError(function() TLP2D.Shape.predefinePolygon('Tri', { { 0, 0 }, { 1, 0 }, { 0, 1 } }) end, 'already exists')
	T.assertError(function() TLP2D.Shape.predefinePolygon(1, { { 0, 0 }, { 1, 0 }, { 0, 1 } }) end, 'string expected')
	local secondID = TLP2D.Shape.predefinePolygon('Tri2', { { 0, 0 }, { 1, 0 }, { 0, 1 } })
	T.assertEqual(secondID, 2, 'rejected names must not consume polygon IDs')
	T.assertError(function() TLP2D.Shape.getPredefinedPolygonVertices('Missing') end, 'does not exist')
end)

T.test('predefinePolygon rejects malformed, degenerate, and non-convex polygons', function()
	TLP2D.Shape.reset()
	T.assertError(function() TLP2D.Shape.predefinePolygon(nil, {}) end, 'string expected')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', 'nope') end, 'table expected')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 1, 0 } }) end, 'at least 3')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 1, 0 }, { 2, 0 } }) end, 'zero area')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 0, 0 }, { 2, 0 }, { 0, 2 } }) end, 'duplicate')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 0, 0/0 }, { 2, 0 } }) end, 'finite')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 0, 2 }, { 2, 2 }, { 2, 0 }, { 0.5, 0.5 } }) end, 'convex')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 2, 2 }, { 0, 2 }, { 2, 0 } }) end)
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, 'x', { 2, 0 } }) end, 'vertex')
	T.assertError(function() TLP2D.Shape.predefinePolygon('Bad', { { 0, 0 }, { 2 }, { 0, 2 } }) end, 'two finite numbers')
	T.assertError(function() TLP2D.Shape.getPredefinedPolygonVertices(1) end, 'does not exist')
end)

T.test('collinear boundary vertices are allowed and shape reset clears polygons', function()
	TLP2D.Shape.reset()
	local vertices = { { 0, 0 }, { 1, 0 }, { 2, 0 }, { 2, 1 }, { 0, 1 } }
	local id = TLP2D.Shape.predefinePolygon('Collinear', vertices)
	T.assertEqual(id, 1)
	local normalized = TLP2D.Shape.getPredefinedPolygonVertices(id)
	T.assertEqual(#normalized, 5)
	TLP2D.Shape.reset()
	T.assertError(function() TLP2D.Shape.getPredefinedPolygonVertices(id) end, 'does not exist')
	local newID = TLP2D.Shape.predefinePolygon('Fresh', { { 0, 0 }, { 1, 0 }, { 0, 1 } })
	T.assertEqual(newID, 1)
end)

return true
