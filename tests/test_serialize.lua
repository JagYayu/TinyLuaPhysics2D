-- Serialization v2 round trips, validation, and atomic restore (collider/trigger API).

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material
local Serializer = TLP2D.Serializer
local Shape = TLP2D.Shape
local FC = Material.FrictionCombine

local function freshMaterials()
	Material.reset(false)
	Material.register('Serialite', 1.7, 0.25, 0.7, 0.4, FC.Multiply, 0.2, 0.1)
end

freshMaterials()

local function copyShapeData(value)
	if type(value) ~= 'table' then return value end
	local copy = {}
	for i = 1, #value do
		if type(value[i]) == 'table' then copy[i] = { value[i][1], value[i][2] }
		else copy[i] = value[i] end
	end
	return copy
end

local function captureCollider(w, id)
	local mask = World.getColliderLayerMask(w, id)
	if type(mask) == 'table' then
		local copy = {}
		copy[0] = mask[0]
		for i = 1, #mask do copy[i] = mask[i]; copy[mask[i]] = true end
		mask = copy
	end
	local localX, localY = World.getColliderLocalPosition(w, id)
	local minX, minY, maxX, maxY = World.getColliderAABB(w, id)
	return {
		body = World.getColliderBody(w, id),
		localX = localX, localY = localY,
		localRotation = World.getColliderLocalRotation(w, id),
		shape = World.getColliderShape(w, id),
		shapeData = copyShapeData(World.getColliderShapeData(w, id)),
		material = World.getColliderMaterial(w, id),
		layerMask = mask,
		minX = minX, minY = minY, maxX = maxX, maxY = maxY,
	}
end

local function captureTrigger(w, id)
	local localX, localY = World.getTriggerLocalPosition(w, id)
	local minX, minY, maxX, maxY = World.getTriggerAABB(w, id)
	return {
		body = World.getTriggerBody(w, id),
		localX = localX, localY = localY,
		localRotation = World.getTriggerLocalRotation(w, id),
		shape = World.getTriggerShape(w, id),
		shapeData = copyShapeData(World.getTriggerShapeData(w, id)),
		layerMask = World.getTriggerLayerMask(w, id),
		minX = minX, minY = minY, maxX = maxX, maxY = maxY,
	}
end

local function captureBody(w, id)
	local x, y = World.getBodyPosition(w, id)
	local vx, vy = World.getBodyVelocity(w, id)
	local mass, invMass = World.getBodyMass(w, id)
	local angularMass, invAngularMass = World.getBodyAngularMass(w, id)
	local minX, minY, maxX, maxY = World.getBodyAABB(w, id)
	return {
		type = World.getBodyType(w, id),
		x = x, y = y, vx = vx, vy = vy,
		rotation = World.getBodyRotation(w, id),
		angularVelocity = World.getBodyAngularVelocity(w, id),
		ccd = World.getBodyCCD(w, id),
		awake = World.isBodyAwake(w, id),
		mass = mass, invMass = invMass,
		angularMass = angularMass, invAngularMass = invAngularMass,
		minX = minX, minY = minY, maxX = maxX, maxY = maxY,
	}
end

local function assertCollidersMatch(w1, w2, id, label)
	local a = captureCollider(w1, id)
	local b = captureCollider(w2, id)
	local prefix = label .. ' collider ' .. id .. ' '
	T.assertEqual(b.body, a.body, prefix .. 'body')
	T.assertNear(b.localX, a.localX, 1e-12, prefix .. 'localX')
	T.assertNear(b.localY, a.localY, 1e-12, prefix .. 'localY')
	T.assertNear(b.localRotation, a.localRotation, 1e-12, prefix .. 'localRotation')
	T.assertEqual(b.shape, a.shape, prefix .. 'shape')
	T.assertEqual(type(b.shapeData), type(a.shapeData), prefix .. 'shapeData type')
	if type(a.shapeData) == 'table' then
		T.assertDeepEqual(b.shapeData, a.shapeData, prefix .. 'shapeData')
	else
		T.assertNear(b.shapeData, a.shapeData, 0, prefix .. 'shapeData')
	end
	T.assertEqual(b.material, a.material, prefix .. 'material')
	T.assertEqual(b.layerMask, a.layerMask, prefix .. 'layerMask')
	T.assertNear(b.minX, a.minX, 1e-9, prefix .. 'minX')
	T.assertNear(b.minY, a.minY, 1e-9, prefix .. 'minY')
	T.assertNear(b.maxX, a.maxX, 1e-9, prefix .. 'maxX')
	T.assertNear(b.maxY, a.maxY, 1e-9, prefix .. 'maxY')
end

local function assertTriggersMatch(w1, w2, id, label)
	local a = captureTrigger(w1, id)
	local b = captureTrigger(w2, id)
	local prefix = label .. ' trigger ' .. id .. ' '
	T.assertEqual(b.body, a.body, prefix .. 'body')
	T.assertNear(b.localX, a.localX, 1e-12, prefix .. 'localX')
	T.assertNear(b.localY, a.localY, 1e-12, prefix .. 'localY')
	T.assertNear(b.localRotation, a.localRotation, 1e-12, prefix .. 'localRotation')
	T.assertEqual(b.shape, a.shape, prefix .. 'shape')
	T.assertEqual(type(b.shapeData), type(a.shapeData), prefix .. 'shapeData type')
	if type(a.shapeData) == 'table' then
		T.assertDeepEqual(b.shapeData, a.shapeData, prefix .. 'shapeData')
	else
		T.assertNear(b.shapeData, a.shapeData, 0, prefix .. 'shapeData')
	end
	T.assertEqual(b.layerMask, a.layerMask, prefix .. 'layerMask')
	T.assertNear(b.minX, a.minX, 1e-9, prefix .. 'minX')
	T.assertNear(b.minY, a.minY, 1e-9, prefix .. 'minY')
	T.assertNear(b.maxX, a.maxX, 1e-9, prefix .. 'maxX')
	T.assertNear(b.maxY, a.maxY, 1e-9, prefix .. 'maxY')
end

local function assertBodiesMatch(w1, w2, id, label)
	local a = captureBody(w1, id)
	local b = captureBody(w2, id)
	local prefix = label .. ' body ' .. id .. ' '
	T.assertEqual(b.type, a.type, prefix .. 'type')
	T.assertNear(b.x, a.x, 1e-12, prefix .. 'x')
	T.assertNear(b.y, a.y, 1e-12, prefix .. 'y')
	T.assertNear(b.vx, a.vx, 1e-12, prefix .. 'vx')
	T.assertNear(b.vy, a.vy, 1e-12, prefix .. 'vy')
	T.assertNear(b.rotation, a.rotation, 1e-12, prefix .. 'rotation')
	T.assertNear(b.angularVelocity, a.angularVelocity, 1e-12, prefix .. 'angularVelocity')
	T.assertEqual(b.ccd, a.ccd, prefix .. 'ccd')
	T.assertEqual(b.awake, a.awake, prefix .. 'awake')
	T.assertNear(b.mass, a.mass, 1e-9, prefix .. 'mass')
	T.assertNear(b.invMass, a.invMass, 1e-12, prefix .. 'invMass')
	T.assertNear(b.angularMass, a.angularMass, 1e-9, prefix .. 'angularMass')
	T.assertNear(b.invAngularMass, a.invAngularMass, 1e-12, prefix .. 'invAngularMass')
	T.assertNear(b.minX, a.minX, 1e-9, prefix .. 'minX')
	T.assertNear(b.minY, a.minY, 1e-9, prefix .. 'minY')
	T.assertNear(b.maxX, a.maxX, 1e-9, prefix .. 'maxX')
	T.assertNear(b.maxY, a.maxY, 1e-9, prefix .. 'maxY')
end

local function addCollider(w, bodyID, shape, data, material, localX, localY, localRot)
	local id = World.createCollider(w)
	if bodyID then World.setColliderBody(w, id, bodyID, localX, localY, localRot) end
	if shape == Shape.Type.Circle then World.setColliderShapeCircle(w, id, data)
	elseif shape == Shape.Type.Rectangle then World.setColliderShapeRectangle(w, id, data[1], data[2])
	elseif shape == Shape.Type.Polygon then World.setColliderShapePolygon(w, id, data) end
	if material ~= nil then World.setColliderMaterial(w, id, material) end
	return id
end

local function buildSampleWorld()
	freshMaterials()
	local w = World.create({ gridSize = 9, maximumCells = 2048 })
	local opts = World.getFixedStep(w) -- baseline default exists
	T.assertFinite(opts)
	World.setVelocityIterations(w, 6)
	World.setPositionIterations(w, 3)
	World.setPositionCorrection(w, 0.6)
	World.setPenetrationSlop(w, 0.01)
	World.setRestitutionThreshold(w, 0.3)
	World.setSubSteps(w, 2)
	World.setFixedStep(w, 1 / 120, 5)
	World.setGravity(w, 0, -9.8)
	World.setSleepSettings(w, 0.07, 0.08, 0.6)
	World.setSleepingEnabled(w, true)
	World.setBoundary(w, -40, -40, 40, 40)
	World.setBroadphase(w, 'tree')
	World.setGridSize(w, 8)
	World.setSpatialHashMapMaximumCells(w, 1024)
	local floor = World.createStaticBody(w)
	World.setBodyPosition(w, floor, 0, -10)
	local fc = addCollider(w, floor, Shape.Type.Rectangle, { 30, 2 }, 'Steel', 1, 0.5, 0.1)
	local sc = addCollider(w, floor, Shape.Type.Circle, 1.5, 'Serialite', 5, 0, 0)
	local kin = World.createKinematicBody(w)
	World.setBodyPosition(w, kin, 5, 2)
	World.setBodyVelocity(w, kin, -1, 2)
	World.setBodyAngularVelocity(w, kin, 1.25)
	World.setBodyRotation(w, kin, 0.35)
	World.setBodyCCD(w, kin, true)
	local kc = addCollider(w, kin, Shape.Type.Circle, 1.25, 'Serialite', -1, 0.5, 0.4)
	local poly = World.createDynamicBody(w)
	World.setBodyPosition(w, poly, -3, 4)
	World.setBodyVelocity(w, poly, 2, -3)
	World.setBodyAngularVelocity(w, poly, -0.75)
	World.setBodyRotation(w, poly, -0.5)
	local pc = addCollider(w, poly, Shape.Type.Polygon, { { -1, -1 }, { 2, -1 }, { -0.5, 1.5 } }, 'Serialite', 0.25, -0.5, 0.2)
	World.setColliderLayerMask(w, pc, 3)
	local multi = World.createDynamicBody(w)
	World.setBodyPosition(w, multi, 3, 6)
	World.setBodyVelocity(w, multi, 1, -2)
	World.setBodyAngularVelocity(w, multi, 0.25)
	local mc1 = addCollider(w, multi, Shape.Type.Rectangle, { 2, 1 }, 'Wood', 1.5, 0, 0)
	local mc2 = addCollider(w, multi, Shape.Type.Circle, 0.75, 'Rubber', -1, 0.5, 0)
	World.setColliderLayerMask(w, mc2, 5)
	local empty = World.createStaticBody(w)
	World.setBodyPosition(w, empty, -9, 9)
	World.createCollider(w) -- unbound collider with no shape
	-- Non-serializable / skipped IDs: destroy the last collider and create a new one.
	local extraCol = World.createCollider(w)
	World.destroyCollider(w, extraCol)
	local t1 = World.createTrigger(w)
	World.setTriggerBody(w, t1, floor, 0, 1, 0)
	World.setTriggerShapeRectangle(w, t1, 4, 2)
	World.setTriggerLayerMask(w, t1, 4)
	local t2 = World.createTrigger(w)
	World.setTriggerBody(w, t2, multi, -2, 0, 0.3)
	World.setTriggerShapeCircle(w, t2, 0.8)
	local t3 = World.createTrigger(w)
	World.setTriggerShapePolygon(w, t3, { { 0, 0 }, { 2, 0 }, { 1, 1 } })
	World.setTriggerLayerMask(w, t3, 9)
	local extraTrig = World.createTrigger(w)
	World.setTriggerShapeCircle(w, extraTrig, 1)
	World.destroyTrigger(w, extraTrig)
	-- Put bodies to sleep state diversity: run a few fixed steps so the dynamic polygon moves and the multi body is awake.
	for _ = 1, 3 do World.step(w, 1 / 120) end
	local ids = { floor = floor, kin = kin, poly = poly, multi = multi, empty = empty }
	local cols = { fc = fc, sc = sc, kc = kc, pc = pc, mc1 = mc1, mc2 = mc2 }
	local trigs = { t1 = t1, t2 = t2, t3 = t3 }
	return w, ids, cols, trigs
end

local function countIterator(iter, ...)
	local n = 0
	for _ in iter(...) do n = n + 1 end
	return n
end

T.suite('Round trips')
T.test('world snapshot preserves bodies, colliders, triggers, materials and settings', function()
	local w1, ids, cols, trigs = buildSampleWorld()
	local buffer = World.serialize(w1)
	T.assertType(buffer, 'string')
	T.assertTrue(#buffer > 0)
	T.assertEqual(World.getBroadphase(w1), 'tree')
	T.assertEqual(World.getGridSize(w1), 8)
	T.assertEqual(World.getSpatialHashMapMaximumCells(w1), 1024)

	local w2 = World.create({ gridSize = 13, maximumCells = 33 })
	World.setBroadphase(w2, 'hash')
	World.setVelocityIterations(w2, 12)
	World.setSubSteps(w2, 1)
	World.setFixedStep(w2, 1 / 60, 3)
	World.setGravity(w2, 1, -2)
	World.setSleepSettings(w2, 0.04, 0.06, 0.4)
	World.setSleepingEnabled(w2, false)
	World.setPositionIterations(w2, 2)
	World.setPositionCorrection(w2, 0.7)
	World.setPenetrationSlop(w2, 0.02)
	World.setRestitutionThreshold(w2, 0.35)
	World.setBoundary(w2, 0, 0, 1, 1)
	for _ = 1, 4 do World.createDynamicBody(w2) end
	World.deserialize(w2, buffer)

	T.assertEqual(World.getBroadphase(w2), 'tree')
	T.assertEqual(World.getGridSize(w2), 8)
	T.assertEqual(World.getSpatialHashMapMaximumCells(w2), 1024)
	T.assertEqual(World.getVelocityIterations(w2), 6)
	T.assertEqual(World.getPositionIterations(w2), 3)
	T.assertNear(World.getPositionCorrection(w2), 0.6, 1e-12)
	T.assertNear(World.getPenetrationSlop(w2), 0.01, 1e-12)
	T.assertNear(World.getRestitutionThreshold(w2), 0.3, 1e-12)
	T.assertEqual(World.getSubSteps(w2), 2)
	local fixed, maxSubSteps, accumulator = World.getFixedStep(w2)
	T.assertNear(fixed, 1 / 120, 1e-12)
	T.assertEqual(maxSubSteps, 5)
	local sfixed, smax, sacc = World.getFixedStep(w1)
	T.assertNear(accumulator, sacc, 1e-12, 'accumulator restored')
	local gx, gy = World.getGravity(w2)
	T.assertNear(gx, 0, 0); T.assertNear(gy, -9.8, 1e-12)
	local lin, ang, tm = World.getSleepSettings(w2)
	T.assertNear(lin, 0.07, 1e-12); T.assertNear(ang, 0.08, 1e-12); T.assertNear(tm, 0.6, 1e-12)
	T.assertTrue(World.getSleepingEnabled(w2))
	local bx, by, bx2, by2 = World.getBoundary(w2)
	T.assertNear(bx, -40, 0); T.assertNear(by, -40, 0); T.assertNear(bx2, 40, 0); T.assertNear(by2, 40, 0)
	T.assertEqual(countIterator(World.iterateBodyIDs, w2), 5)
	T.assertEqual(countIterator(World.iterateColliderIDs, w2), 7)
	T.assertEqual(countIterator(World.iterateTriggerIDs, w2), 3)
	for _, id in pairs(ids) do
		T.assertTrue(World.hasBody(w2, id))
		assertBodiesMatch(w1, w2, id, 'full round trip')
	end
	for _, id in pairs(cols) do
		T.assertTrue(World.containsCollider(w2, id))
		assertCollidersMatch(w1, w2, id, 'full round trip')
	end
	for _, id in pairs(trigs) do
		T.assertTrue(World.containsTrigger(w2, id))
		assertTriggersMatch(w1, w2, id, 'full round trip')
	end
	T.assertFalse(World.hasBody(w2, 4) and not World.hasBody(w1, 4), 'target-only bodies removed')
	T.assertEqual(World.getContactCount(w2), 0, 'deserialization starts without cached contacts')
	-- Fresh IDs continue independently after the restored latest counters.
	T.assertEqual(World.createDynamicBody(w2), World.createDynamicBody(w1) + 0, 'next body ID matches source')
	T.assertEqual(World.createCollider(w2), World.createCollider(w1), 'next collider ID matches source')
	T.assertEqual(World.createTrigger(w2), World.createTrigger(w1), 'next trigger ID matches source')
	-- Second round trip.
	local buffer2 = World.serialize(w2)
	local w3 = World.create()
	World.deserialize(w3, buffer2)
	for _, id in pairs(ids) do assertBodiesMatch(w1, w3, id, 'second round trip') end
	for _, id in pairs(cols) do assertCollidersMatch(w1, w3, id, 'second round trip') end
	for _, id in pairs(trigs) do assertTriggersMatch(w1, w3, id, 'second round trip') end
	World.destroy(w1); World.destroy(w2); World.destroy(w3)
end)

T.test('empty snapshots reset entity lists and latest counters independently', function()
	local emptyWorld = World.create()
	local emptyBuffer = World.serialize(emptyWorld)
	World.createCollider(emptyWorld)
	World.createTrigger(emptyWorld)
	local target = World.create()
	local b = World.createDynamicBody(target)
	local c = World.createCollider(target)
	local t = World.createTrigger(target)
	local c2 = World.createCollider(target)
	World.deserialize(target, emptyBuffer)
	T.assertEqual(countIterator(World.iterateBodyIDs, target), 0)
	T.assertEqual(countIterator(World.iterateColliderIDs, target), 0)
	T.assertEqual(countIterator(World.iterateTriggerIDs, target), 0)
	T.assertFalse(World.hasBody(target, b))
	T.assertFalse(World.containsCollider(target, c) or World.containsCollider(target, c2))
	T.assertFalse(World.containsTrigger(target, t))
	T.assertEqual(World.createDynamicBody(target), 1, 'empty snapshot resets body IDs')
	T.assertEqual(World.createCollider(target), 1, 'empty snapshot resets collider IDs')
	T.assertEqual(World.createTrigger(target), 1, 'empty snapshot resets trigger IDs')
	World.destroy(emptyWorld); World.destroy(target)
end)

T.test('serializer module exposes only type and rejects removed direct API', function()
	T.assertType(Serializer.type, 'string')
	T.assertTrue(Serializer.type == 'Default' or Serializer.type == 'LJBuffer')
	T.assertNil(Serializer.serialize)
	T.assertNil(Serializer.deserialize)
	T.assertNil(Serializer.deserializeBodiesData)
	local w = World.create()
	World.createDynamicBody(w)
	T.assertError(function() World.serialize(w + 9999) end, 'world')
	T.assertError(function() World.deserialize(w + 9999, '') end, 'world')
	World.destroy(w)
end)

T.suite('Validation and atomicity')
T.test('malformed input raises without modifying the target world', function()
	local w = World.create()
	World.setVelocityIterations(w, 6)
	World.setGridSize(w, 7)
	World.setBoundary(w, -5, -5, 5, 5)
	local a = World.createDynamicBody(w)
	local c = addCollider(w, a, Shape.Type.Circle, 1, 'Wood')
	World.setBodyPosition(w, a, 2, 3)
	World.setBodyVelocity(w, a, 4, 5)
	local before = captureBody(w, a)
	local beforeC = captureCollider(w, c)
	local badInputs = { nil, 123, true, {}, function() end, '', 'garbage', 'return 1',
		'os.execute("echo pwned")', '1 + 1', '{version=2}', '42' }
	for i = 1, #badInputs do
		local input = badInputs[i]
		local ok
		if input == nil then
			ok = pcall(World.deserialize, w)
		else
			ok = pcall(World.deserialize, w, input)
		end
		T.assertFalse(ok, 'invalid input #' .. i .. ' must fail')
	end
	T.assertError(function() World.deserialize(w, {}) end, 'string')
	T.assertError(function() World.deserialize(w) end, 'string')
	T.assertEqual(World.getVelocityIterations(w), 6)
	T.assertEqual(World.getGridSize(w), 7)
	T.assertNear(World.getBoundary(w), -5, 0)
	T.assertTrue(World.hasBody(w, a) and World.containsCollider(w, c))
	local after = captureBody(w, a)
	T.assertEqual(after.x, before.x); T.assertEqual(after.y, before.y)
	T.assertEqual(after.vx, before.vx); T.assertEqual(after.vy, before.vy)
	T.assertDeepEqual(captureCollider(w, c), beforeC)
	T.assertEqual(World.getContactCount(w), 0)
	World.destroy(w)
end)

T.test('Default format rejects semantically invalid snapshots atomically', function()
	if Serializer.type ~= 'Default' then return end
	local src = World.create()
	local floor = World.createStaticBody(src)
	addCollider(src, floor, Shape.Type.Rectangle, { 20, 2 }, 'Wood')
	local box = World.createDynamicBody(src)
	addCollider(src, box, Shape.Type.Rectangle, { 2, 2 }, 'Wood')
	World.setBodyPosition(src, floor, 0, 0)
	World.setBodyPosition(src, box, 0, 1.95)
	local far = World.createDynamicBody(src)
	addCollider(src, far, Shape.Type.Circle, 1, 'Wood')
	World.setBodyPosition(src, far, 10, 10)
	for _ = 1, 3 do World.step(src, 1 / 60) end
	local good = World.serialize(src)
	T.assertEqual(string.sub(good, 1, 1), '{')
	local target = World.create()
	World.setVelocityIterations(target, 5)
	World.setBoundary(target, -1, -1, 1, 1)
	local keep = World.createDynamicBody(target)
	addCollider(target, keep, Shape.Type.Circle, 1, 'Steel')
	World.setBodyPosition(target, keep, 1.25, -2.5)
	local before = captureBody(target, keep)
	local function badPayload(name, payload, expected)
		local ok, err = pcall(World.deserialize, target, payload)
		T.assertFalse(ok, 'case should fail: ' .. name)
		if expected then T.assertTrue(string.find(tostring(err), expected, 1, true) ~= nil, name .. ': ' .. tostring(err)) end
		T.assertEqual(World.getVelocityIterations(target), 5, 'iterations untouched: ' .. name)
		T.assertNear(World.getBoundary(target), -1, 0, 'boundary untouched: ' .. name)
		T.assertTrue(World.hasBody(target, keep), 'body kept: ' .. name)
		local now = captureBody(target, keep)
		T.assertEqual(now.x, before.x); T.assertEqual(now.y, before.y)
		T.assertEqual(now.vx, before.vx); T.assertEqual(now.vy, before.vy)
	end
	badPayload('syntax error', '{version=2,latestBodyID=0', 'malformed serialized data')
	badPayload('non-table envelope', '42', 'envelope')
	local v1 = string.gsub(good, '%["version"%]=3', '["version"]=1', 1)
	T.assertNotEqual(v1, good)
	badPayload('version 1 rejected', v1, 'unsupported serialized data version 1')
	local noVersion = string.gsub(good, '%["version"%]=3,', '', 1)
	T.assertNotEqual(noVersion, good)
	badPayload('missing version', noVersion, 'unsupported serialized data version nil')
	local unknownExpr = string.gsub(good, '%["x"%]=0', '["x"]=0+1', 1)
	T.assertNotEqual(unknownExpr, good)
	badPayload('unknown expression', unknownExpr, 'malformed serialized data')
	local negativeLatest = string.gsub(good, '%["latestBodyID"%]=3', '["latestBodyID"]=-1', 1)
	T.assertNotEqual(negativeLatest, good)
	badPayload('negative latest body ID', negativeLatest, 'latestBodyID')
	local tooSmall = string.gsub(good, '%["latestBodyID"%]=3', '["latestBodyID"]=2', 1)
	T.assertNotEqual(tooSmall, good)
	badPayload('latest smaller than max body id', tooSmall, 'latestBodyID')
	local badBodyType = string.gsub(good, '%["bodyType"%]=3', '["bodyType"]=9', 1)
	T.assertNotEqual(badBodyType, good)
	badPayload('invalid body type', badBodyType, 'bodyType')
	local badStringState = string.gsub(good, '%["vx"%]=0', '["vx"]="abc"', 1)
	T.assertNotEqual(badStringState, good)
	badPayload('string state field', badStringState, 'x')
	local missingMaterial = string.gsub(good, '%["material"%]="Wood"', '["material"]="NoSuchMaterial"', 1)
	T.assertNotEqual(missingMaterial, good)
	badPayload('missing material', missingMaterial, 'NoSuchMaterial')
	local badRadius = string.gsub(good, '%["shapeData"%]=1', '["shapeData"]=0', 1)
	T.assertNotEqual(badRadius, good)
	badPayload('invalid shape data', badRadius, 'shapeData')
	local badVersionEnvelope = string.gsub(good, '%["triggers"%]={}', '["triggers"]="x"', 1)
	T.assertNotEqual(badVersionEnvelope, good)
	badPayload('triggers not an array', badVersionEnvelope, 'triggers')
	World.destroy(src); World.destroy(target)
end)

T.test('snapshots store materials by name and resolve current registration', function()
	freshMaterials()
	local w = World.create()
	local a = World.createDynamicBody(w)
	local c = addCollider(w, a, Shape.Type.Circle, 1, 'Serialite')
	local buffer = World.serialize(w)
	if Serializer.type == 'Default' then
		T.assertTrue(string.find(buffer, 'Serialite', 1, true) ~= nil, 'material name is recorded')
	end
	Material.reset(false)
	Material.register('Serialite', 5, 0.1, 0.2, 0.2, FC.Average, 0, 0)
	local target = World.create()
	World.deserialize(target, buffer)
	T.assertTrue(World.hasBody(target, 1))
	T.assertEqual(World.getColliderMaterial(target, 1), Material.getID('Serialite'))
	local mass = World.getBodyMass(target, 1)
	T.assertNear(mass, math.pi * 1 * 5, 1e-9)
	World.destroy(w); World.destroy(target)
	freshMaterials()
end)

T.test('missing custom materials make deserialization fail atomically', function()
	freshMaterials()
	local w1 = World.create()
	local a = World.createDynamicBody(w1)
	local c = addCollider(w1, a, Shape.Type.Circle, 1, 'Serialite')
	local c2 = addCollider(w1, a, Shape.Type.Rectangle, { 1, 2 }, 'Serialite')
	local buffer = World.serialize(w1)
	local target = World.create()
	World.setVelocityIterations(target, 7)
	local keep = World.createDynamicBody(target)
	addCollider(target, keep, Shape.Type.Circle, 2, 'Wood')
	World.setBodyPosition(target, keep, 4, 5)
	Material.reset(true)
	Material.register('Wood', 1, 0, 0, 0, FC.Average, 0, 0)
	local ok, err = pcall(World.deserialize, target, buffer)
	T.assertFalse(ok)
	T.assertTrue(string.find(tostring(err), 'Serialite', 1, true) ~= nil, tostring(err))
	T.assertEqual(World.getVelocityIterations(target), 7)
	T.assertTrue(World.hasBody(target, keep))
	T.assertTrue(World.containsCollider(target, 1))
	T.assertEqual(World.getColliderShape(target, 1), Shape.Type.Circle)
	T.assertError(function() World.getColliderShapeData(target, 2) end, 'not found')
	local x, y = World.getBodyPosition(target, keep)
	T.assertNear(x, 4, 0); T.assertNear(y, 5, 0)
	freshMaterials()
	World.destroy(w1); World.destroy(target)
end)

T.test('restore updates the broadphase so restored bodies collide immediately', function()
	freshMaterials()
	local source = World.create()
	World.setGravity(source, 0, -10)
	local floor = World.createStaticBody(source)
	addCollider(source, floor, Shape.Type.Rectangle, { 20, 2 }, 'Steel')
	World.setBodyPosition(source, floor, 0, 0)
	local buffer = World.serialize(source)
	local target = World.create()
	World.setVelocityIterations(target, 1)
	World.deserialize(target, buffer)
	local ball = World.createDynamicBody(target)
	addCollider(target, ball, Shape.Type.Circle, 1, 'Wood')
	World.setBodyPosition(target, ball, 0, 4)
	World.setBodyVelocity(target, ball, 0, -4)
	local beforeX, beforeY = World.getBodyPosition(target, ball)
	for _ = 1, 180 do World.step(target, 1 / 60) end
	local afterX, afterY = World.getBodyPosition(target, ball)
	T.assertTrue(afterY >= 1.9 and afterY <= 2.15, 'restored static body collides with the new dynamic circle')
	T.assertTrue(World.getContactCount(target) >= 1)
	local vx, vy = World.getBodyVelocity(target, ball)
	T.assertFinite(vx); T.assertFinite(vy)
	World.destroy(source); World.destroy(target)
end)

T.test('restore resets contacts and sleeping bodies keep their sleep state', function()
	freshMaterials()
	local source = World.create()
	World.setGravity(source, 0, -10)
	World.setSleepSettings(source, 0.05, 0.05, 0.05)
	local floor = World.createStaticBody(source)
	addCollider(source, floor, Shape.Type.Rectangle, { 20, 2 }, 'Wood')
	local box = World.createDynamicBody(source)
	addCollider(source, box, Shape.Type.Rectangle, { 2, 2 }, 'Wood')
	World.setBodyPosition(source, box, 0, 2)
	for _ = 1, 240 do
		World.step(source, 1 / 60)
		if not World.isBodyAwake(source, box) then break end
	end
	T.assertFalse(World.isBodyAwake(source, box), 'source body fell asleep')
	T.assertTrue(World.getContactCount(source) >= 1)
	local buffer = World.serialize(source)
	local target = World.create()
	World.deserialize(target, buffer)
	T.assertFalse(World.isBodyAwake(target, box), 'sleep state is restored')
	T.assertEqual(World.getContactCount(target), 0, 'contacts are not serialized')
	local x, y = World.getBodyPosition(target, box)
	World.step(target, 1 / 60)
	T.assertEqual(World.getContactCount(target), 0, 'sleeping restored body does not generate contacts until woken')
	local x2, y2 = World.getBodyPosition(target, box)
	T.assertEqual(x2, x); T.assertEqual(y2, y)
	World.wakeBody(target, box)
	for _ = 1, 120 do World.step(target, 1 / 60) end
	T.assertTrue(World.getContactCount(target) >= 1, 'woken body rebuilds contacts')
	local _, finalY = World.getBodyPosition(target, box)
	T.assertBetween(finalY, 1.9, 2.1)
	World.destroy(source); World.destroy(target)
end)

T.test('serializable toggles control which entities are written', function()
	freshMaterials()
	local w = World.create()
	local b1 = World.createDynamicBody(w)
	local b2 = World.createDynamicBody(w)
	local c1 = addCollider(w, b1, Shape.Type.Circle, 1, 'Wood')
	local c2 = addCollider(w, b2, Shape.Type.Circle, 1, 'Wood')
	local t1 = World.createTrigger(w)
	World.setTriggerBody(w, t1, b1, 0, 0, 0)
	World.setTriggerShapeCircle(w, t1, 1)
	local t2 = World.createTrigger(w)
	World.setTriggerBody(w, t2, b2, 0, 0, 0)
	World.setTriggerShapeCircle(w, t2, 1)
	T.assertTrue(World.getBodySerializable(w, b1) and World.getBodySerializable(w, b2))
	T.assertTrue(World.getColliderSerializable(w, c1) and World.getTriggerSerializable(w, t1))
	World.setBodySerializable(w, b1, false)
	World.setColliderSerializable(w, c1, false)
	World.setTriggerSerializable(w, t1, false)
	T.assertFalse(World.getBodySerializable(w, b1))
	T.assertFalse(World.getColliderSerializable(w, c1))
	T.assertFalse(World.getTriggerSerializable(w, t1))
	T.assertError(function() World.setBodySerializable(w, b1, 1) end, 'boolean')
	local buffer = World.serialize(w)
	local target = World.create()
	World.deserialize(target, buffer)
	T.assertFalse(World.hasBody(target, b1))
	T.assertTrue(World.hasBody(target, b2))
	T.assertFalse(World.containsCollider(target, c1))
	T.assertTrue(World.containsCollider(target, c2))
	T.assertFalse(World.containsTrigger(target, t1))
	T.assertTrue(World.containsTrigger(target, t2))
	-- latest counters still include excluded IDs so new IDs stay unique.
	T.assertEqual(World.createDynamicBody(target), 3)
	World.destroy(w); World.destroy(target)
end)

return true
