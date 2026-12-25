-- Core utilities: initialization, Vector, Utils.

local T = ...

T.suite('Initialization')
T.test('module table exposes version and modules', function()
	T.assertEqual(type(TLP2D), 'table')
T.assertEqual(TLP2D.version, '1.0.0')
	for _, name in ipairs({ 'Vector', 'Utils', 'DynAABBTree', 'SpatialHashMap', 'Collision', 'Material', 'Shape', 'Layer', 'Body', 'Collider', 'Trigger', 'Serializer', 'World' }) do
		T.assertEqual(type(TLP2D[name]), 'table', 'module ' .. name)
	end
	T.assertEqual(TLP2D.Object, true)
	T.assertTrue(TLP2D.Serializer.type == 'Default' or TLP2D.Serializer.type == 'LJBuffer')
	T.assertEqual(TLP2D.Body.Type.Static, 1)
	T.assertEqual(TLP2D.Body.Type.Kinematic, 2)
	T.assertEqual(TLP2D.Body.Type.Dynamic, 3)
	T.assertEqual(TLP2D.Shape.Type.None, 0)
	T.assertEqual(TLP2D.Shape.Type.Circle, 1)
	T.assertEqual(TLP2D.Shape.Type.Rectangle, 2)
	T.assertEqual(TLP2D.Shape.Type.Polygon, 3)
end)

T.test('material defaults and enum values', function()
	T.assertEqual(TLP2D.Material.count(), 8)
	T.assertEqual(TLP2D.Material.FrictionCombine.Average, 1)
	T.assertEqual(TLP2D.Material.FrictionCombine.Minimum, 2)
	T.assertEqual(TLP2D.Material.FrictionCombine.Maximum, 3)
	T.assertEqual(TLP2D.Material.FrictionCombine.Multiply, 4)
	T.assertEqual(TLP2D.Material.getName('Wood'), 'Wood')
	T.assertEqual(TLP2D.Material.getID('Wood'), TLP2D.Collider.DefaultMaterial)
	T.assertNear(TLP2D.Material.getDensity('Wood'), 0.6, 1e-12)
end)

T.test('legacy APIs, aliases and Body defaults have been removed', function()
	local World = TLP2D.World
	local Body = TLP2D.Body
	local SpatialHashMap = TLP2D.SpatialHashMap
	T.assertNil(World.applyGravity, 'World.applyGravity was removed')
	T.assertNil(World.getIterations, 'World.getIterations was removed')
	T.assertNil(World.setIterations, 'World.setIterations was removed')
	T.assertNil(World.getBodyShapeData, 'World.getBodyShapeData alias was removed')
	T.assertNil(World.DefaultIterations, 'World.DefaultIterations was removed')
	T.assertNil(World.DefaultGridSize, 'World.DefaultGridSize was removed')
	T.assertNil(World.getSolverIterations, 'World.getSolverIterations alias was removed')
	T.assertNil(World.setSolverIterations, 'World.setSolverIterations alias was removed')
	T.assertNil(World.DefaultSolverIterations, 'World.DefaultSolverIterations was removed')
	T.assertEqual(World.DefaultVelocityIterations, 8)
	T.assertEqual(type(World.getVelocityIterations), 'function')
	T.assertEqual(type(World.setVelocityIterations), 'function')
	T.assertEqual(type(World.createCollider), 'function')
	T.assertEqual(type(World.createTrigger), 'function')
	T.assertEqual(type(World.setBodyPosition), 'function')
	T.assertEqual(type(TLP2D.Collider), 'table')
	T.assertEqual(type(TLP2D.Trigger), 'table')
	T.assertEqual(type(TLP2D.Layer), 'table')
	T.assertEqual(type(Collider or TLP2D.Collider), 'table')
	for _, name in ipairs({
		'DefaultID', 'DefaultType', 'DefaultPositionX', 'DefaultPositionY',
		'DefaultLinearVelocityX', 'DefaultLinearVelocityY', 'DefaultRotation',
		'DefaultAngularVelocity', 'DefaultShape', 'DefaultShapeData',
	}) do
		T.assertNil(Body[name], 'legacy Body.' .. name .. ' was removed')
	end
	T.assertNil(Body.DefaultMaterial, 'Body.DefaultMaterial moved to Collider.DefaultMaterial')
	T.assertEqual(type(TLP2D.Collider.DefaultMaterial), 'number')
	T.assertEqual(TLP2D.Collider.DefaultMaterial, TLP2D.Material.getID('Wood'))
	T.assertEqual(SpatialHashMap.DefaultGridSize, 50)
	T.assertEqual(SpatialHashMap.DefaultMaximumCells, 100000)
	if TLP2D.Object then
		local WorldObject = TLP2D.WorldObject
		T.assertNil(WorldObject.applyGravity, 'WorldObject.applyGravity was removed')
		T.assertNil(WorldObject.getIterations, 'WorldObject.getIterations was removed')
		T.assertNil(WorldObject.setIterations, 'WorldObject.setIterations was removed')
		T.assertNil(WorldObject.getSolverIterations, 'WorldObject.getSolverIterations alias was removed')
		T.assertNil(WorldObject.setSolverIterations, 'WorldObject.setSolverIterations alias was removed')
		T.assertNotNil(TLP2D.ColliderObject)
		T.assertNotNil(TLP2D.TriggerObject)
		T.assertEqual(type(WorldObject.setBroadphase), 'function')
		T.assertEqual(type(WorldObject.getBroadphase), 'function')
		T.assertEqual(type(WorldObject.setSpatialHashMapMaximumCells), 'function')
		T.assertEqual(type(WorldObject.getSpatialHashMapMaximumCells), 'function')
	end
end)

T.suite('Vector')
T.test('arithmetic helpers', function()
	T.assertNear(TLP2D.Vector.cross(1, 0, 0, 1), 1)
	T.assertNear(TLP2D.Vector.cross(0, 1, 1, 0), -1)
	T.assertNear(TLP2D.Vector.dot(2, 3, 4, -1), 5)
	T.assertNear(TLP2D.Vector.distance(0, 0, 3, 4), 5)
	T.assertNear(TLP2D.Vector.squareDistance(0, 0, 3, 4), 25)
	T.assertNear(TLP2D.Vector.magnitude(5, 12), 13)
	T.assertNear(TLP2D.Vector.squareMagnitude(5, 12), 169)
end)

T.test('normalize returns unit vectors and stable zero fallback', function()
	local x, y = TLP2D.Vector.normalize(3, 4)
	T.assertNear(x, 0.6, 1e-12)
	T.assertNear(y, 0.8, 1e-12)
	x, y = TLP2D.Vector.normalize(-3, -4)
	T.assertNear(x, -0.6, 1e-12)
	T.assertNear(y, -0.8, 1e-12)
	x, y = TLP2D.Vector.normalize(0, 0)
	T.assertNear(x, 1, 1e-12)
	T.assertNear(y, 0, 1e-12)
end)

T.test('normalize avoids overflow for huge values', function()
	local x, y = TLP2D.Vector.normalize(1e308, 1e308)
	T.assertFinite(x)
	T.assertFinite(y)
	T.assertNear(x, math.sqrt(0.5), 1e-9)
	T.assertNear(y, math.sqrt(0.5), 1e-9)
	x, y = TLP2D.Vector.normalize(1e-320, 0)
	T.assertNear(x, 1, 1e-12)
	T.assertNear(y, 0, 1e-12)
end)

T.test('normalize fallback is normalized live and invalid fallback falls back to 1,0', function()
	local saved = TLP2D.Vector.normalizeFallback
	TLP2D.Vector.normalizeFallback = { 0, 5 }
	local x, y = TLP2D.Vector.normalize(0, 0)
	T.assertNear(x, 0, 1e-12)
	T.assertNear(y, 1, 1e-12)
	TLP2D.Vector.normalizeFallback = { 0, 0 }
	x, y = TLP2D.Vector.normalize(0, 0)
	T.assertNear(x, 1, 1e-12)
	T.assertNear(y, 0, 1e-12)
	TLP2D.Vector.normalizeFallback = { 'bad', 1 }
	x, y = TLP2D.Vector.normalize(0, 0)
	T.assertNear(x, 1, 1e-12)
	T.assertNear(y, 0, 1e-12)
	TLP2D.Vector.normalizeFallback = saved
end)

T.test('normalize rejects non-finite coordinates via fallback', function()
	local x, y = TLP2D.Vector.normalize(0/0, 1)
	T.assertNear(x, 1, 1e-12)
	T.assertNear(y, 0, 1e-12)
	x, y = TLP2D.Vector.normalize(math.huge, 1)
	T.assertNear(x, 1, 1e-12)
end)

T.test('findClosestPointToSegment handles interior, endpoints, and degenerate segment', function()
	local px, py, d2 = TLP2D.Vector.findClosestPointToSegment(5, 5, 0, 0, 10, 0)
	T.assertNear(px, 5, 1e-12)
	T.assertNear(py, 0, 1e-12)
	T.assertNear(d2, 25, 1e-12)
	px, py, d2 = TLP2D.Vector.findClosestPointToSegment(-5, 0, 0, 0, 10, 0)
	T.assertNear(px, 0, 1e-12)
	T.assertNear(d2, 25, 1e-12)
	px, py, d2 = TLP2D.Vector.findClosestPointToSegment(15, 3, 0, 0, 10, 0)
	T.assertNear(px, 10, 1e-12)
	T.assertNear(py, 0, 1e-12)
	T.assertNear(d2, 34, 1e-12)
	px, py, d2 = TLP2D.Vector.findClosestPointToSegment(3, 4, 7, 8, 7, 8)
	T.assertNear(px, 7, 1e-12)
	T.assertNear(py, 8, 1e-12)
	T.assertNear(d2, 32, 1e-12)
	T.assertFinite(px)
	T.assertFinite(py)
	T.assertFinite(d2)
end)

T.suite('Utils')
T.test('clamp', function()
	T.assertEqual(TLP2D.Utils.clamp(0, -1, 10), 0)
	T.assertEqual(TLP2D.Utils.clamp(0, 5, 10), 5)
	T.assertEqual(TLP2D.Utils.clamp(0, 11, 10), 10)
end)

T.test('emptyTable ignores writes and emptyFunction returns nil', function()
	TLP2D.Utils.emptyTable.foo = 123
	T.assertNil(TLP2D.Utils.emptyTable.foo)
	T.assertNil(TLP2D.Utils.emptyFunction())
end)

T.test('listFastRemoveFirst removes and returns index', function()
	local list = { 'a', 'b', 'c', 'b' }
	T.assertEqual(TLP2D.Utils.listFastRemoveFirst(list, 'b'), 2)
	T.assertEqual(#list, 3)
	local found = false
	for _, value in ipairs(list) do if value == 'b' then found = true end end
	T.assertTrue(found)
	T.assertNil(TLP2D.Utils.listFastRemoveFirst(list, 'missing'))
	T.assertEqual(#list, 3)
end)

T.test('copyArray copies nested arrays, preserves sharing and handles cycles', function()
	local nested = { 1, 2, 3 }
	local original = { nested, 4, false, 'x' }
	local shallow = TLP2D.Utils.copyArray(original)
	T.assertNotEqual(shallow, original)
	T.assertEqual(shallow[1], nested)
	T.assertEqual(shallow[4], 'x')
	T.assertEqual(shallow[3], false)
	local deep = TLP2D.Utils.copyArray({ nested, 4, false, 'x' }, 1)
	T.assertNotEqual(deep[1], nested)
	T.assertDeepEqual(deep[1], { 1, 2, 3 })
	deep[1][1] = 99
	T.assertEqual(nested[1], 1)

	local shared = { 7 }
	local sharedCopy = TLP2D.Utils.copyArray({ shared, shared }, 1)
	T.assertEqual(sharedCopy[1], sharedCopy[2])
	T.assertNotEqual(sharedCopy[1], shared)

	local cyclic = {}
	cyclic[1] = cyclic
	cyclic[2] = { cyclic }
	local cyclicCopy = TLP2D.Utils.copyArray(cyclic, 5)
	T.assertEqual(cyclicCopy[1], cyclicCopy)
	T.assertEqual(cyclicCopy[2][1], cyclicCopy)

	T.assertError(function() TLP2D.Utils.copyArray('nope') end, 'table expected')
	T.assertError(function() TLP2D.Utils.copyArray({}, -1) end, 'non-negative')
	T.assertError(function() TLP2D.Utils.copyArray({}, 0/0) end, 'non-negative')
end)

T.test('copyArray keeps non-table values at depth 0 and lower nested depth', function()
	local source = { { 1, { 2 } }, 'keep', 3 }
	local copy = TLP2D.Utils.copyArray(source, 1)
	T.assertDeepEqual(copy, { { 1, { 2 } }, 'keep', 3 })
	copy[1][1] = 50
	T.assertEqual(source[1][1], 1)
	T.assertEqual(copy[1][2], source[1][2])
	T.assertDeepEqual(copy[2], 'keep')
	T.assertEqual(copy[3], 3)
end)

T.test('serializeNumberArray round-trips numbers and nested arrays', function()
	local value = { 1, -2.5, 1e-9, { 3, { 4, -0.125 } }, 1/3 }
	local buffer = TLP2D.Utils.serializeNumberArray(value)
	T.assertEqual(type(buffer), 'string')
	local restored = TLP2D.Utils.deserializeNumberArray(buffer)
	T.assertEqual(#restored, 5)
	T.assertNear(restored[1], 1, 0)
	T.assertNear(restored[2], -2.5, 0)
	T.assertNear(restored[3], 1e-9, 0)
	T.assertNear(restored[4][1], 3, 0)
	T.assertNear(restored[4][2][1], 4, 0)
	T.assertNear(restored[4][2][2], -0.125, 0)
	T.assertNear(restored[5], 1/3, 1e-16)
	T.assertEqual(TLP2D.Utils.deserializeNumberArray(buffer)[1], 1)
end)

T.test('serializeNumberArray rejects invalid values', function()
	T.assertError(function() TLP2D.Utils.serializeNumberArray('x') end, 'table expected')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ 1, 0/0 }) end, 'non-finite')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ 1, math.huge }) end, 'non-finite')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ 1, hello = 2 }) end, 'non-array key')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ 1, [3] = 2 }) end, 'sparse')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ true }) end, 'unsupported type')
	T.assertError(function() TLP2D.Utils.serializeNumberArray({ { 'x' } }) end, 'unsupported type')
end)

T.test('deserializeNumberArray rejects malformed or unsafe input', function()
	T.assertError(function() TLP2D.Utils.deserializeNumberArray(123) end, 'string expected')
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('') end)
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{1,') end)
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{1,2}x') end, 'trailing')
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('os.execute("echo pwned")') end)
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{true}') end, 'unsupported type')
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{1,0/0}') end)
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{1,2,3') end)
	T.assertError(function() TLP2D.Utils.deserializeNumberArray('{"x"}') end)
end)

T.test('public modules do not export private underscored members or internal helpers', function()
	local moduleNames = {
		'Vector', 'Utils', 'DynAABBTree', 'SpatialHashMap', 'Collision', 'Material',
		'Shape', 'Layer', 'Body', 'Collider', 'Trigger', 'Serializer', 'World', 'WorldObject', 'BodyObject',
		'ColliderObject', 'TriggerObject',
	}
	for _, name in ipairs(moduleNames) do
		local mod = TLP2D[name]
		T.assertType(mod, 'table', name .. ' module')
		for key in pairs(mod) do
			if type(key) == 'string' then
				T.assertFalse(string.sub(key, 1, 1) == '_', name .. ' must not export private member ' .. key)
				T.assertFalse(string.sub(key, 1, 6) == 'TLP2D_', name .. ' must not export internal helper ' .. key)
			end
		end
	end
end)

return true
