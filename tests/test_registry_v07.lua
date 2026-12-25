-- Material and Shape registry serialization tests (v0.8 API).

local T = ...

local Material = TLP2D.Material
local Shape = TLP2D.Shape
local World = TLP2D.World
local FC = Material.FrictionCombine

local function countMaterials()
	local n = 0
	for _ in Material.iterate() do n = n + 1 end
	return n
end

local function assertMaterialEquals(actual, expected, label)
	T.assertEqual(actual.id, expected.id, label .. ' id')
	T.assertEqual(actual.name, expected.name, label .. ' name')
	T.assertNear(actual.density, expected.density, 1e-12, label .. ' density')
	T.assertNear(actual.restitution, expected.restitution, 1e-12, label .. ' restitution')
	T.assertNear(actual.staticFriction, expected.staticFriction, 1e-12, label .. ' staticFriction')
	T.assertNear(actual.dynamicFriction, expected.dynamicFriction, 1e-12, label .. ' dynamicFriction')
	T.assertEqual(actual.frictionCombine, expected.frictionCombine, label .. ' frictionCombine')
	T.assertNear(actual.linearDrag, expected.linearDrag, 1e-12, label .. ' linearDrag')
	T.assertNear(actual.angularDrag, expected.angularDrag, 1e-12, label .. ' angularDrag')
end

local function registerCeramic(density)
	return Material.register('Ceramic', density or 1.7, 0.25, 0.7, 0.4, FC.Multiply, 0.2, 0.1)
end

local function makeCeramicSnapshot()
	Material.reset()
	local id = registerCeramic(1.7)
	Material.setDefaultMaterial('Ceramic')
	return Material.serialize(), id
end

T.suite('RegistrySerialization')

T.test('Material serialize/deserialize round trip, idempotence and default preservation', function()
	Material.reset(true)
	T.assertNil(Material.getDefaultMaterial())
	T.assertEqual(TLP2D.Collider.DefaultMaterial, 0)
	T.assertEqual(Material.count(), 0)
	local emptyBuffer = Material.serialize()
	T.assertType(emptyBuffer, 'string')
	T.assertTrue(string.find(emptyBuffer, 'defaultMaterial', 1, true) ~= nil)
	Material.deserialize(emptyBuffer)
	T.assertEqual(Material.count(), 0)
	T.assertNil(Material.getDefaultMaterial())
	-- Snapshot with all built-ins plus a custom material.
	Material.reset()
	local ceramicID = registerCeramic(1.7)
	T.assertEqual(ceramicID, 9)
	Material.setDefaultMaterial('Ceramic')
	local sourceDefault = Material.getDefaultMaterial()
	local buffer = Material.serialize()
	T.assertType(buffer, 'string')
	T.assertTrue(string.find(buffer, 'Ceramic', 1, true) ~= nil)
	T.assertTrue(string.find(buffer, 'defaultMaterial', 1, true) ~= nil)
	-- Target already has a default (Wood): merge keeps target default.
	Material.reset()
	local woodID = Material.getID('Wood')
	Material.deserialize(buffer)
	T.assertEqual(Material.count(), 9)
	T.assertTrue(Material.contains('Ceramic'))
	local merged = Material.getDefaultMaterial()
	T.assertEqual(merged.name, 'Wood')
	T.assertEqual(merged.id, woodID)
	T.assertEqual(TLP2D.Collider.DefaultMaterial, woodID)
	local ceramic = Material.getDefaultMaterial()
	T.assertNotEqual(ceramic.name, 'Ceramic')
	local ceramicRecord = {
		id = ceramicID, name = 'Ceramic', density = 1.7, restitution = 0.25,
		staticFriction = 0.7, dynamicFriction = 0.4, frictionCombine = FC.Multiply,
		linearDrag = 0.2, angularDrag = 0.1,
	}
	local found
	for _, record in Material.iterate() do
		if record.name == 'Ceramic' then found = record end
	end
	T.assertTrue(found ~= nil, 'Ceramic present after merge')
	assertMaterialEquals(found, ceramicRecord, 'merged Ceramic')
	T.assertNear(Material.getDensity('Ceramic'), 1.7, 1e-12)
	T.assertEqual(Material.getFrictionCombine(ceramicID), FC.Multiply)
	-- Identical second merge is idempotent.
	Material.deserialize(buffer)
	T.assertEqual(Material.count(), 9)
	T.assertEqual(Material.getDefaultMaterial().name, 'Wood')
	-- New colliders still receive the default Wood material.
	local w = World.create()
	local c = World.createCollider(w)
	T.assertEqual(World.getColliderMaterial(w, c), woodID)
	World.setColliderShapeCircle(w, c, 1)
	World.destroy(w)
	Material.reset()
	T.assertEqual(sourceDefault.name, 'Ceramic')
end)

T.test('Material merge adopts snapshot default only when no default exists', function()
	local buffer, ceramicID = makeCeramicSnapshot()
	Material.reset(true)
	T.assertEqual(Material.count(), 0)
	T.assertNil(Material.getDefaultMaterial())
	T.assertEqual(TLP2D.Collider.DefaultMaterial, 0)
	Material.deserialize(buffer)
	T.assertEqual(Material.count(), 9)
	local default = Material.getDefaultMaterial()
	T.assertEqual(default.name, 'Ceramic')
	T.assertEqual(default.id, ceramicID)
	T.assertEqual(TLP2D.Collider.DefaultMaterial, ceramicID)
	-- The adopted default is immediately usable in simulation.
	local w = World.create()
	local c = World.createCollider(w)
	T.assertEqual(World.getColliderMaterial(w, c), ceramicID)
	World.setColliderShapeCircle(w, c, 1)
	World.setGridSize(w, 10)
	World.step(w, 1 / 60)
	World.destroy(w)
	-- Idempotent second load keeps adopted default and count.
	Material.deserialize(buffer)
	T.assertEqual(Material.count(), 9)
	T.assertEqual(Material.getDefaultMaterial().name, 'Ceramic')
	Material.reset()
	T.assertEqual(Material.getDefaultMaterial().name, 'Wood')
end)

T.test('Material deserialize rejects conflicts and malformed data atomically', function()
	local buffer = makeCeramicSnapshot()
	-- Same id and name, different properties.
	Material.reset()
	registerCeramic(3.0)
	local before = Material.serialize()
	T.assertError(function() Material.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Material.serialize(), before, 'registry unchanged after property conflict')
	T.assertEqual(Material.getDensity('Ceramic'), 3.0)
	T.assertEqual(Material.getDefaultMaterial().name, 'Wood')
	-- Same id, different name.
	Material.reset()
	Material.register('Other', 1.7, 0.25, 0.7, 0.4, FC.Multiply, 0.2, 0.1)
	local before2 = Material.serialize()
	T.assertError(function() Material.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Material.serialize(), before2, 'registry unchanged after id conflict')
	-- Same name, different id: Ceramic gets id 10 in the target.
	Material.reset()
	Material.register('Filler', 1, 0.1, 0.1, 0.1, FC.Average, 0, 0) -- id 9
	registerCeramic(1.7) -- id 10
	local before3 = Material.serialize()
	T.assertError(function() Material.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Material.serialize(), before3, 'registry unchanged after name conflict')
	T.assertEqual(Material.getID('Ceramic'), 10)
	-- Structural validation failures all abort without mutation.
	local before4 = Material.serialize()
	T.assertError(function() Material.deserialize(nil) end, 'string')
	T.assertError(function() Material.deserialize({}) end, 'string')
	T.assertError(function() Material.deserialize('{version=1,materials={') end, 'malformed')
	T.assertError(function() Material.deserialize('42') end, 'envelope')
	T.assertError(function() Material.deserialize('{version=2,materials={},defaultMaterial=false}') end, 'version')
	T.assertError(function() Material.deserialize('{version=1,materials={},defaultMaterial=false,extra=1}') end, 'unknown')
	T.assertError(function() Material.deserialize('{version=1,materials={a=1},defaultMaterial=false}') end, 'array')
	local recordA = '{id=1,name="A",density=1,restitution=0.1,staticFriction=0.1,dynamicFriction=0.1,frictionCombine=1,linearDrag=0,angularDrag=0}'
	local recordADuplicate = '{id=1,name="B",density=1,restitution=0.1,staticFriction=0.1,dynamicFriction=0.1,frictionCombine=1,linearDrag=0,angularDrag=0}'
	T.assertError(function() Material.deserialize('{version=1,materials={' .. recordA .. ',' .. recordADuplicate .. '},defaultMaterial=false}') end, 'duplicate')
	local badDensity = '{version=1,materials={{id=1,name="A",density=0,restitution=0.1,staticFriction=0.1,dynamicFriction=0.1,frictionCombine=1,linearDrag=0,angularDrag=0}},defaultMaterial=false}'
	T.assertError(function() Material.deserialize(badDensity) end, 'invalid')
	local unknownDefault = '{version=1,materials={' .. recordA .. '},defaultMaterial="Missing"}'
	T.assertError(function() Material.deserialize(unknownDefault) end, 'defaultMaterial')
	T.assertEqual(Material.serialize(), before4, 'registry unchanged after malformed inputs')
	Material.reset()
end)

T.test('Shape serialize/deserialize round trip, idempotence and ID preservation', function()
	Shape.reset()
	local triangle = { { -1, -1 }, { 1, -1 }, { 0, 1 } }
	local quad = { { -2, -2 }, { 2, -2 }, { 2, 2 }, { -2, 2 } }
	T.assertEqual(Shape.predefinePolygon('TriA', triangle), 1)
	T.assertEqual(Shape.predefinePolygon('QuadB', quad), 2)
	local buffer = Shape.serialize()
	T.assertType(buffer, 'string')
	T.assertTrue(string.find(buffer, 'TriA', 1, true) ~= nil)
	T.assertTrue(string.find(buffer, 'QuadB', 1, true) ~= nil)
	Shape.reset()
	Shape.deserialize(buffer)
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices('TriA'), triangle)
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices(1), triangle)
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices('QuadB'), quad)
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices(2), quad)
	-- ID counter continues after the largest imported polygon id.
	T.assertEqual(Shape.predefinePolygon('TriC', { { 0, 0 }, { 1, 0 }, { 0, 1 } }), 3)
	Shape.deserialize(buffer) -- idempotent merge of existing identical polygons
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices('TriA'), triangle)
	T.assertEqual(Shape.predefinePolygon('TriD', { { 0, 0 }, { 2, 0 }, { 0, 2 } }), 4)
	local nextBuffer = Shape.serialize()
	T.assertTrue(string.find(nextBuffer, 'TriC', 1, true) ~= nil)
	T.assertTrue(string.find(nextBuffer, 'TriD', 1, true) ~= nil)
	-- Empty registry round trip.
	Shape.reset()
	local emptyBuffer = Shape.serialize()
	Shape.deserialize(emptyBuffer)
	T.assertEqual(Shape.predefinePolygon('First', triangle), 1)
	Shape.reset()
end)

T.test('Shape deserialize rejects conflicts and malformed data atomically', function()
	Shape.reset()
	local triangle = { { -1, -1 }, { 1, -1 }, { 0, 1 } }
	Shape.predefinePolygon('TriA', triangle)
	local buffer = Shape.serialize()
	local square = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } }
	-- Same id and name, different vertices.
	Shape.reset()
	Shape.predefinePolygon('TriA', square)
	local before = Shape.serialize()
	T.assertError(function() Shape.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Shape.serialize(), before, 'registry unchanged after vertex conflict')
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices('TriA'), square)
	T.assertEqual(Shape.predefinePolygon('Extra', square), 2, 'failed merge does not advance ids')
	-- Same id, different name.
	Shape.reset()
	Shape.predefinePolygon('Other', square)
	local before2 = Shape.serialize()
	T.assertError(function() Shape.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Shape.serialize(), before2, 'registry unchanged after id conflict')
	-- Same name, different id.
	Shape.reset()
	Shape.predefinePolygon('Filler', square)
	Shape.predefinePolygon('TriA', square)
	local before3 = Shape.serialize()
	T.assertError(function() Shape.deserialize(buffer) end, 'conflicts')
	T.assertEqual(Shape.serialize(), before3, 'registry unchanged after name conflict')
	T.assertEqual(Shape.predefinePolygon('Next', square), 3)
	-- Structural validation failures all abort without mutation.
	Shape.reset()
	local keep = Shape.predefinePolygon('Keep', triangle)
	local before4 = Shape.serialize()
	T.assertError(function() Shape.deserialize(nil) end, 'string')
	T.assertError(function() Shape.deserialize({}) end, 'string')
	T.assertError(function() Shape.deserialize('{version=1,polygons={') end, 'malformed')
	T.assertError(function() Shape.deserialize('42') end, 'envelope')
	T.assertError(function() Shape.deserialize('{version=2,polygons={}}') end, 'version')
	T.assertError(function() Shape.deserialize('{version=1,polygons={},extra=1}') end, 'unknown')
	T.assertError(function() Shape.deserialize('{version=1,polygons={a=1}}') end, 'array')
	local record = '{id=2,name="B",vertices={{0,0},{1,0},{0,1}}}'
	local duplicate = '{id=2,name="C",vertices={{0,0},{2,0},{0,2}}}'
	T.assertError(function() Shape.deserialize('{version=1,polygons={' .. record .. ',' .. duplicate .. '}}') end, 'duplicate')
	T.assertError(function() Shape.deserialize('{version=1,polygons={{id=2,name="Bad",vertices={{0,0},{1,0},{2,0}}}} }') end, 'invalid')
	T.assertEqual(Shape.serialize(), before4, 'registry unchanged after malformed inputs')
	T.assertDeepEqual(Shape.getPredefinedPolygonVertices('Keep'), Shape.getPredefinedPolygonVertices(keep))
	Shape.reset()
end)

return true
