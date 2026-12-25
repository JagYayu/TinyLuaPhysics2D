-- WorldFlags partial serialization, counters, sleep state and hybrid masks (v0.8 API).

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material
local Shape = TLP2D.Shape
local Serializer = TLP2D.Serializer
local Flags = Serializer.WorldFlags
local FC = Material.FrictionCombine

Material.reset(false)
Material.register('Serialite', 1.7, 0.25, 0.7, 0.4, FC.Multiply, 0.2, 0.1)

local function hasFlag(flags, bit)
	return math.floor(flags / bit) % 2 == 1
end

local function copyShapeData(value)
	if type(value) ~= 'table' then return value end
	local copy = {}
	for i = 1, #value do
		if type(value[i]) == 'table' then copy[i] = { value[i][1], value[i][2] }
		else copy[i] = value[i] end
	end
	return copy
end

local function copyMask(mask)
	if type(mask) ~= 'table' then return mask end
	local copy = { [0] = mask[0] }
	for i = 1, #mask do copy[i] = mask[i]; copy[mask[i]] = true end
	return copy
end

local function countKeys(tbl)
	local n = 0
	for _ in pairs(tbl) do n = n + 1 end
	return n
end

local function captureWorld(w)
	local bx, by, bx2, by2 = World.getBoundary(w)
	local fixed, maxSubSteps, accumulator = World.getFixedStep(w)
	local lin, ang, time = World.getSleepSettings(w)
	local gx, gy = World.getGravity(w)
	local boundary = {}
	if bx ~= nil then boundary = { bx, by, bx2, by2 } end
	local state = {
		settings = {
			iterations = World.getVelocityIterations(w),
			positionIterations = World.getPositionIterations(w),
			positionCorrection = World.getPositionCorrection(w),
			penetrationSlop = World.getPenetrationSlop(w),
			restitutionThreshold = World.getRestitutionThreshold(w),
			subSteps = World.getSubSteps(w),
			fixedStep = fixed, maxSubSteps = maxSubSteps, accumulator = accumulator,
			gravityX = gx, gravityY = gy,
			sleepingEnabled = World.getSleepingEnabled(w),
			sleepLinear = lin, sleepAngular = ang, sleepTime = time,
			boundary = boundary,
			gridSize = World.getGridSize(w),
			maximumCells = World.getSpatialHashMapMaximumCells(w),
			broadphase = World.getBroadphase(w),
		},
		bodies = {}, colliders = {}, triggers = {},
	}
	for _, id in World.iterateBodyIDs(w) do
		local x, y = World.getBodyPosition(w, id)
		local vx, vy = World.getBodyVelocity(w, id)
		state.bodies[id] = {
			type = World.getBodyType(w, id), x = x, y = y, vx = vx, vy = vy,
			rotation = World.getBodyRotation(w, id),
			angularVelocity = World.getBodyAngularVelocity(w, id),
			ccd = World.getBodyCCD(w, id), awake = World.isBodyAwake(w, id),
			serializable = World.getBodySerializable(w, id),
		}
	end
	for _, id in World.iterateColliderIDs(w) do
		local lx, ly = World.getColliderLocalPosition(w, id)
		state.colliders[id] = {
			body = World.getColliderBody(w, id),
			localX = lx, localY = ly, localRotation = World.getColliderLocalRotation(w, id),
			shape = World.getColliderShape(w, id),
			shapeData = copyShapeData(World.getColliderShapeData(w, id)),
			material = World.getColliderMaterial(w, id),
			layerMask = copyMask(World.getColliderLayerMask(w, id)),
			serializable = World.getColliderSerializable(w, id),
		}
	end
	for _, id in World.iterateTriggerIDs(w) do
		local lx, ly = World.getTriggerLocalPosition(w, id)
		state.triggers[id] = {
			body = World.getTriggerBody(w, id),
			localX = lx, localY = ly, localRotation = World.getTriggerLocalRotation(w, id),
			shape = World.getTriggerShape(w, id),
			shapeData = copyShapeData(World.getTriggerShapeData(w, id)),
			layerMask = copyMask(World.getTriggerLayerMask(w, id)),
			serializable = World.getTriggerSerializable(w, id),
		}
	end
	return state
end

local function assertSettingsMatch(actual, expected, label)
	local a, e = actual.settings, expected.settings
	T.assertEqual(a.iterations, e.iterations, label .. ' velocityIterations')
	T.assertEqual(a.positionIterations, e.positionIterations, label .. ' positionIterations')
	T.assertNear(a.positionCorrection, e.positionCorrection, 1e-12, label .. ' positionCorrection')
	T.assertNear(a.penetrationSlop, e.penetrationSlop, 1e-12, label .. ' penetrationSlop')
	T.assertNear(a.restitutionThreshold, e.restitutionThreshold, 1e-12, label .. ' restitutionThreshold')
	T.assertEqual(a.subSteps, e.subSteps, label .. ' subSteps')
	T.assertNear(a.fixedStep, e.fixedStep, 1e-12, label .. ' fixedStep')
	T.assertEqual(a.maxSubSteps, e.maxSubSteps, label .. ' maxSubSteps')
	T.assertNear(a.accumulator, e.accumulator, 1e-12, label .. ' accumulator')
	T.assertNear(a.gravityX, e.gravityX, 1e-12, label .. ' gravityX')
	T.assertNear(a.gravityY, e.gravityY, 1e-12, label .. ' gravityY')
	T.assertEqual(a.sleepingEnabled, e.sleepingEnabled, label .. ' sleepingEnabled')
	T.assertNear(a.sleepLinear, e.sleepLinear, 1e-12, label .. ' sleepLinear')
	T.assertNear(a.sleepAngular, e.sleepAngular, 1e-12, label .. ' sleepAngular')
	T.assertNear(a.sleepTime, e.sleepTime, 1e-12, label .. ' sleepTime')
	T.assertDeepEqual(a.boundary, e.boundary, label .. ' boundary')
	T.assertNear(a.gridSize, e.gridSize, 1e-12, label .. ' gridSize')
	T.assertEqual(a.maximumCells, e.maximumCells, label .. ' maximumCells')
	T.assertEqual(a.broadphase, e.broadphase, label .. ' broadphase')
end

local function assertBodiesMatch(actualBody, expectedBody, label)
	T.assertEqual(actualBody.type, expectedBody.type, label .. ' type')
	T.assertNear(actualBody.x, expectedBody.x, 1e-12, label .. ' x')
	T.assertNear(actualBody.y, expectedBody.y, 1e-12, label .. ' y')
	T.assertNear(actualBody.vx, expectedBody.vx, 1e-12, label .. ' vx')
	T.assertNear(actualBody.vy, expectedBody.vy, 1e-12, label .. ' vy')
	T.assertNear(actualBody.rotation, expectedBody.rotation, 1e-12, label .. ' rotation')
	T.assertNear(actualBody.angularVelocity, expectedBody.angularVelocity, 1e-12, label .. ' angularVelocity')
	T.assertEqual(actualBody.ccd, expectedBody.ccd, label .. ' ccd')
	T.assertEqual(actualBody.awake, expectedBody.awake, label .. ' awake')
	T.assertEqual(actualBody.serializable, expectedBody.serializable, label .. ' serializable')
end

local function assertCollidersMatch(actualCol, expectedCol, label)
	T.assertEqual(actualCol.body, expectedCol.body, label .. ' body')
	T.assertNear(actualCol.localX, expectedCol.localX, 1e-12, label .. ' localX')
	T.assertNear(actualCol.localY, expectedCol.localY, 1e-12, label .. ' localY')
	T.assertNear(actualCol.localRotation, expectedCol.localRotation, 1e-12, label .. ' localRotation')
	T.assertEqual(actualCol.shape, expectedCol.shape, label .. ' shape')
	T.assertDeepEqual(actualCol.shapeData, expectedCol.shapeData, label .. ' shapeData')
	T.assertEqual(actualCol.material, expectedCol.material, label .. ' material')
	T.assertDeepEqual(actualCol.layerMask, expectedCol.layerMask, label .. ' layerMask')
	T.assertEqual(actualCol.serializable, expectedCol.serializable, label .. ' serializable')
end

local function assertTriggersMatch(actualTr, expectedTr, label)
	T.assertEqual(actualTr.body, expectedTr.body, label .. ' body')
	T.assertNear(actualTr.localX, expectedTr.localX, 1e-12, label .. ' localX')
	T.assertNear(actualTr.localY, expectedTr.localY, 1e-12, label .. ' localY')
	T.assertNear(actualTr.localRotation, expectedTr.localRotation, 1e-12, label .. ' localRotation')
	T.assertEqual(actualTr.shape, expectedTr.shape, label .. ' shape')
	T.assertDeepEqual(actualTr.shapeData, expectedTr.shapeData, label .. ' shapeData')
	T.assertDeepEqual(actualTr.layerMask, expectedTr.layerMask, label .. ' layerMask')
	T.assertEqual(actualTr.serializable, expectedTr.serializable, label .. ' serializable')
end

local function assertWorldMatches(w, expected, label)
	local actual = captureWorld(w)
	assertSettingsMatch(actual, expected, label)
	T.assertEqual(countKeys(actual.bodies), countKeys(expected.bodies), label .. ' body count')
	for id, body in pairs(expected.bodies) do
		T.assertTrue(actual.bodies[id] ~= nil, label .. ' missing body ' .. id)
		assertBodiesMatch(actual.bodies[id], body, label .. ' body ' .. id)
	end
	T.assertEqual(countKeys(actual.colliders), countKeys(expected.colliders), label .. ' collider count')
	for id, collider in pairs(expected.colliders) do
		T.assertTrue(actual.colliders[id] ~= nil, label .. ' missing collider ' .. id)
		assertCollidersMatch(actual.colliders[id], collider, label .. ' collider ' .. id)
	end
	T.assertEqual(countKeys(actual.triggers), countKeys(expected.triggers), label .. ' trigger count')
	for id, trigger in pairs(expected.triggers) do
		T.assertTrue(actual.triggers[id] ~= nil, label .. ' missing trigger ' .. id)
		assertTriggersMatch(actual.triggers[id], trigger, label .. ' trigger ' .. id)
	end
end

local function compositeExpected(source, target, flags, label)
	local expected = { settings = hasFlag(flags, 1) and source.settings or target.settings, bodies = {}, colliders = {}, triggers = {} }
	local bodySource = hasFlag(flags, 2) and source.bodies or target.bodies
	local colliderSource = hasFlag(flags, 4) and source.colliders or target.colliders
	local triggerSource = hasFlag(flags, 8) and source.triggers or target.triggers
	for id, v in pairs(bodySource) do expected.bodies[id] = v end
	for id, v in pairs(colliderSource) do expected.colliders[id] = v end
	for id, v in pairs(triggerSource) do expected.triggers[id] = v end
	return expected
end

local function addCollider(w, bodyID, shape, data, material, lx, ly, lr, mask)
	local id = World.createCollider(w)
	if bodyID then World.setColliderBody(w, id, bodyID, lx or 0, ly or 0, lr or 0) end
	if shape == Shape.Type.Circle then World.setColliderShapeCircle(w, id, data)
	elseif shape == Shape.Type.Rectangle then World.setColliderShapeRectangle(w, id, data[1], data[2])
	elseif shape == Shape.Type.Polygon then World.setColliderShapePolygon(w, id, data) end
	if material ~= nil then World.setColliderMaterial(w, id, material) end
	if mask ~= nil then World.setColliderLayerMask(w, id, mask) end
	return id
end

local function addTrigger(w, bodyID, shape, data, lx, ly, lr, mask)
	local id = World.createTrigger(w)
	if bodyID then World.setTriggerBody(w, id, bodyID, lx or 0, ly or 0, lr or 0) end
	if shape == Shape.Type.Circle then World.setTriggerShapeCircle(w, id, data)
	elseif shape == Shape.Type.Rectangle then World.setTriggerShapeRectangle(w, id, data[1], data[2])
	elseif shape == Shape.Type.Polygon then World.setTriggerShapePolygon(w, id, data) end
	if mask ~= nil then World.setTriggerLayerMask(w, id, mask) end
	return id
end

local function makeBody(w, kind, x, y, vx, vy, rot, av, ccd)
	local factory = 'createStaticBody'
	if kind == 'dynamic' then factory = 'createDynamicBody'
	elseif kind == 'kinematic' then factory = 'createKinematicBody' end
	local id = World[factory](w)
	World.setBodyPosition(w, id, x, y)
	World.setBodyVelocity(w, id, vx, vy)
	World.setBodyRotation(w, id, rot)
	World.setBodyAngularVelocity(w, id, av)
	if ccd then World.setBodyCCD(w, id, true) end
	return id
end

local function buildWorld(kind)
	local source = kind == 'source'
	local w = World.create()
	if source then
		World.setVelocityIterations(w, 7)
		World.setPositionIterations(w, 3)
		World.setPositionCorrection(w, 0.55)
		World.setPenetrationSlop(w, 0.012)
		World.setRestitutionThreshold(w, 0.33)
		World.setSubSteps(w, 2)
		World.setFixedStep(w, 1 / 120, 4)
		World.tick(w, 0.004) -- accumulate a fraction without running a physics step
		World.setGravity(w, 1.5, -4.5)
		World.setSleepingEnabled(w, true)
		World.setSleepSettings(w, 0.07, 0.08, 0.6)
		World.setBoundary(w, -50, -60, 50, 60)
		World.setGridSize(w, 11)
		World.setSpatialHashMapMaximumCells(w, 2048)
		World.setBroadphase(w, 'tree')
	else
		World.setVelocityIterations(w, 3)
		World.setPositionIterations(w, 2)
		World.setPositionCorrection(w, 0.3)
		World.setPenetrationSlop(w, 0.02)
		World.setRestitutionThreshold(w, 0.6)
		World.setSubSteps(w, 1)
		World.setFixedStep(w, 1 / 60, 2)
		World.setGravity(w, -1, 2)
		World.setSleepingEnabled(w, true)
		World.setSleepSettings(w, 0.04, 0.05, 0.4)
		World.setBoundary(w, -10, -20, 10, 20)
		World.setGridSize(w, 4)
		World.setSpatialHashMapMaximumCells(w, 128)
		World.setBroadphase(w, 'hash')
	end
	if source then
		local b1 = makeBody(w, 'static', -3, -7, 0, 0, 0.1, 0, false)
		local b2 = makeBody(w, 'dynamic', 2, 4, 0.75, -0.5, 0.25, -0.4, true)
		local b3 = makeBody(w, 'kinematic', 6, 1, -1, 2, -0.35, 0.8, true)
		local b4 = makeBody(w, 'static', -8, 6, 0, 0, 0.6, 0, false)
		addCollider(w, b1, Shape.Type.Rectangle, { 32, 2 }, 'Wood', 0.5, 0.25, 0.05, 3)
		addCollider(w, b2, Shape.Type.Circle, 1.2, 'Steel', 0.25, -0.5, 0.1, { [0] = 1, 'Sensor', 'Other', Sensor = true, Other = true })
		addCollider(w, b2, Shape.Type.Rectangle, { 2, 1 }, 'Rubber', -0.5, 0.25, -0.2, 5)
		addCollider(w, b3, Shape.Type.Polygon, { { -1, -1 }, { 2, -1 }, { -0.5, 1.5 } }, 'Serialite', 0.2, -0.3, 0.4, 4294967295)
		addCollider(w, b4, Shape.Type.Circle, 0.75, 'Glass', 0, 0.5, 0, 2)
		addCollider(w, nil, nil, nil, nil, 1, 2, 0.3, 7)
		addTrigger(w, b1, Shape.Type.Rectangle, { 4, 2 }, 2, 0.5, 0.1, 4)
		addTrigger(w, b2, Shape.Type.Circle, 0.8, -0.5, 0.25, 0.2, { [0] = 2, 'Sensor', Sensor = true })
		addTrigger(w, nil, Shape.Type.Polygon, { { 0, 0 }, { 2, 0 }, { 1, 1 } }, 0, 0, 0, 9)
		addTrigger(w, b4, Shape.Type.Circle, 1.5, 0.3, -0.2, 0.1, 1)
	else
		local b1 = makeBody(w, 'static', -1, -4, 0, 0, -0.2, 0, false)
		local b2 = makeBody(w, 'dynamic', -3, 2, -0.25, 1, -0.4, 0.2, false)
		local b3 = makeBody(w, 'kinematic', 1, 1, 2, -1, 0.5, -0.3, false)
		local b4 = makeBody(w, 'dynamic', 4, 5, 0, 0, 0, 0, false)
		addCollider(w, b1, Shape.Type.Circle, 0.5, 'Rubber', 0, 0, 0, 1)
		addCollider(w, b2, Shape.Type.Rectangle, { 1, 3 }, 'Plastic', 0.1, 0.2, 0.3, 2)
		addCollider(w, b2, Shape.Type.Circle, 0.6, 'Wood', 0, 0, 0, { [0] = 2, 'Other', Other = true })
		addCollider(w, b3, Shape.Type.Circle, 0.9, 'Steel', 0, 0, 0, 3)
		addCollider(w, b4, Shape.Type.Polygon, { { -0.5, -0.5 }, { 1, -0.5 }, { 0, 1 } }, 'Wood', 0, 0, 0, 4)
		addCollider(w, nil, nil, nil, nil, -1, -1, 0, 5)
		addTrigger(w, b1, Shape.Type.Circle, 0.4, 0, 0, 0, 1)
		addTrigger(w, b2, Shape.Type.Rectangle, { 1, 1 }, 0.1, 0.2, 0.3, 2)
		addTrigger(w, b3, Shape.Type.Circle, 0.5, 0, 0, 0, 3)
		addTrigger(w, b4, Shape.Type.Rectangle, { 2, 2 }, 0.2, 0.1, 0.4, 4)
	end
	return w
end

T.suite('WorldFlags')
T.test('WorldFlags constants and flag validation', function()
	T.assertDeepEqual(Flags, { World = 1, Bodies = 2, Colliders = 4, Triggers = 8, Joints = 16, All = 31 })
	local w = World.create()
	local good = World.serialize(w)
	local badValues = { -1, 32, 33, 63, 1.5, 0 / 0, math.huge, -math.huge, '1', true, {}, function() end }
	for i = 1, #badValues do
		local value = badValues[i]
		T.assertError(function() World.serialize(w, value) end, 'flags')
		T.assertError(function() World.deserialize(w, good, value) end, 'flags')
	end
	for flags = 0, 31 do
		local buffer = World.serialize(w, flags)
		T.assertType(buffer, 'string')
		T.assertTrue(#buffer > 0)
	end
	World.destroy(w)
end)

T.test('all flag combinations select matching sections with save flags and restore flags', function()
	local sourceWorld = buildWorld('source')
	local sourceState = captureWorld(sourceWorld)
	local fullBuffer = World.serialize(sourceWorld, 31)
	for flags = 0, 31 do
		local label = 'flags=' .. flags
		-- Save with flags, restore with the default (all saved sections).
		local partialBuffer = World.serialize(sourceWorld, flags)
		local targetSaved = buildWorld('target')
		local targetSavedBase = captureWorld(targetSaved)
		World.deserialize(targetSaved, partialBuffer)
		assertWorldMatches(targetSaved, compositeExpected(sourceState, targetSavedBase, flags), label .. ' save')
		T.assertEqual(World.createDynamicBody(targetSaved), 5, label .. ' next body id')
		T.assertEqual(World.createCollider(targetSaved), 7, label .. ' next collider id')
		T.assertEqual(World.createTrigger(targetSaved), 5, label .. ' next trigger id')
		World.destroy(targetSaved)
		-- Save everything, restore only the selected sections explicitly.
		local targetRestored = buildWorld('target')
		local targetRestoredBase = captureWorld(targetRestored)
		World.deserialize(targetRestored, fullBuffer, flags)
		assertWorldMatches(targetRestored, compositeExpected(sourceState, targetRestoredBase, flags), label .. ' restore')
		World.destroy(targetRestored)
	end
	World.destroy(sourceWorld)
end)

T.test('default format literal omits unselected sections and rejects flag mismatches', function()
	if Serializer.type ~= 'Default' then return end
	local source = buildWorld('source')
	local full = World.serialize(source, 31)
	T.assertTrue(string.find(full, '["flags"]=31', 1, true) ~= nil, 'flags recorded')
	local partial = World.serialize(source, Flags.World + Flags.Bodies)
	T.assertTrue(string.find(partial, '["flags"]=3', 1, true) ~= nil)
	T.assertTrue(string.find(partial, '["world"]', 1, true) ~= nil)
	T.assertTrue(string.find(partial, '["bodies"]', 1, true) ~= nil)
	T.assertNil(string.find(partial, '["colliders"]', 1, true), 'colliders omitted')
	T.assertNil(string.find(partial, '["triggers"]', 1, true), 'triggers omitted')
	local zero = World.serialize(source, 0)
	T.assertTrue(string.find(zero, '["flags"]=0', 1, true) ~= nil)
	T.assertNil(string.find(zero, '["world"]', 1, true))
	T.assertNil(string.find(zero, '["bodies"]', 1, true))
	local target = buildWorld('target')
	local before = captureWorld(target)
	local badFlag = string.gsub(full, '%["flags"%]=31', '["flags"]=32', 1)
	T.assertNotEqual(badFlag, full)
	T.assertError(function() World.deserialize(target, badFlag) end, 'flags')
	local mismatched = string.gsub(full, '%["flags"%]=31', '["flags"]=2', 1)
	T.assertNotEqual(mismatched, full)
	T.assertError(function() World.deserialize(target, mismatched) end, 'flag')
	assertWorldMatches(target, before, 'atomic invalid flags')
	-- Requesting a section that was not saved is rejected atomically.
	local bodiesOnly = World.serialize(source, Flags.Bodies)
	T.assertError(function() World.deserialize(target, bodiesOnly, Flags.Bodies + Flags.World) end, 'flags')
	assertWorldMatches(target, before, 'atomic missing requested flag')
	World.destroy(source); World.destroy(target)
end)

T.test('partial restores update counters from own records without importing skipped entities', function()
	Material.reset(false)
	Material.register('Serialite', 1.7, 0.25, 0.7, 0.4, FC.Multiply, 0.2, 0.1)
	local source = World.create()
	World.setVelocityIterations(source, 5)
	World.setBoundary(source, -7, -8, 9, 10)
	World.setGravity(source, 0.5, -2.5)
	local sb1 = makeBody(source, 'dynamic', 1, 0, 0, 0, 0, 0, false)
	local sb2 = makeBody(source, 'dynamic', 2, 0, 0, 0, 0, 0, false)
	local sb3 = makeBody(source, 'dynamic', 3, 0, 0, 0, 0, 0, false)
	local sc1 = addCollider(source, sb1, Shape.Type.Circle, 1, 'Wood')
	local sc2 = addCollider(source, sb2, Shape.Type.Circle, 1, 'Wood')
	local sc3 = addCollider(source, sb3, Shape.Type.Circle, 1, 'Wood')
	local st1 = addTrigger(source, sb1, Shape.Type.Circle, 1)
	local st2 = addTrigger(source, sb1, Shape.Type.Rectangle, { 1, 1 })
	World.setBodySerializable(source, sb3, false)
	World.setColliderSerializable(source, sc3, false)
	World.setTriggerSerializable(source, st2, false)
	T.assertEqual(World.serialize(source, Flags.World), World.serialize(source, Flags.World))
	-- Bodies only, empty target with different settings: own record max ID updates latest.
	local target = World.create()
	World.setVelocityIterations(target, 2)
	World.setBoundary(target, -1, -1, 1, 1)
	World.setGravity(target, 9, 9)
	World.setGridSize(target, 3)
	local baseSettings = captureWorld(target).settings
	World.deserialize(target, World.serialize(source, Flags.Bodies))
	T.assertEqual(World.getVelocityIterations(target), 2, 'world settings preserved without World flag')
	T.assertNear(select(2, World.getGravity(target)), 9, 0, 'gravity preserved')
	T.assertEqual(World.getGridSize(target), 3, 'grid preserved')
	T.assertTrue(World.hasBody(target, sb1) and World.hasBody(target, sb2))
	T.assertFalse(World.hasBody(target, sb3), 'non-serializable body omitted')
	T.assertEqual(World.createDynamicBody(target), 3, 'next body id follows own records, not source latest 3 -> 2+1')
	-- World only on a target with higher existing IDs clamps latest counts safely.
	local target2 = World.create()
	for i = 1, 5 do makeBody(target2, 'static', i, 0, 0, 0, 0, 0, false) end
	local target2Before = captureWorld(target2)
	World.deserialize(target2, World.serialize(source, Flags.World))
	local target2After = captureWorld(target2)
	T.assertEqual(World.getVelocityIterations(target2), 5)
	T.assertNear(select(2, World.getGravity(target2)), -2.5, 0)
	T.assertEqual(countKeys(target2After.bodies), 5, 'bodies preserved without Bodies flag')
	for id = 1, 5 do assertBodiesMatch(target2After.bodies[id], target2Before.bodies[id], 'preserved body ' .. id) end
	T.assertEqual(World.createDynamicBody(target2), 6, 'latest body id never drops below preserved bodies')
	-- Colliders only with existing target bodies and a higher target collider counter.
	local target3 = World.create()
	World.setVelocityIterations(target3, 4)
	local tb1 = makeBody(target3, 'dynamic', 10, 10, 0, 0, 0, 0, false)
	local tb2 = makeBody(target3, 'dynamic', 11, 11, 0, 0, 0, 0, false)
	for _ = 1, 4 do local id = World.createCollider(target3); World.destroyCollider(target3, id) end
	World.deserialize(target3, World.serialize(source, Flags.Colliders))
	T.assertTrue(World.containsCollider(target3, sc1) and World.containsCollider(target3, sc2))
	T.assertFalse(World.containsCollider(target3, sc3))
	T.assertEqual(World.getColliderBody(target3, sc1), tb1)
	T.assertEqual(World.getColliderBody(target3, sc2), tb2)
	local x, y = World.getBodyPosition(target3, tb1)
	T.assertNear(x, 10, 0); T.assertNear(y, 10, 0)
	T.assertEqual(World.getVelocityIterations(target3), 4)
	T.assertEqual(World.createCollider(target3), 5, 'latest collider counter keeps target max')
	-- Triggers only restores just serializable triggers and validates body references.
	local target4 = World.create()
	local tb = makeBody(target4, 'dynamic', 0, 0, 0, 0, 0, 0, false)
	World.deserialize(target4, World.serialize(source, Flags.Triggers))
	T.assertTrue(World.containsTrigger(target4, st1))
	T.assertFalse(World.containsTrigger(target4, st2))
	T.assertEqual(World.getTriggerBody(target4, st1), tb)
	T.assertEqual(World.createTrigger(target4), 2)
	-- Selecting bodies that remove a body referenced by preserved colliders fails atomically.
	local conflictTarget = buildWorld('target')
	local baseBefore = captureWorld(conflictTarget)
	local ok, err = pcall(World.deserialize, conflictTarget, World.serialize(source, Flags.World + Flags.Bodies))
	T.assertFalse(ok, 'preserved colliders cannot reference removed bodies')
	T.assertTrue(string.find(tostring(err), 'references body', 1, true) ~= nil, tostring(err))
	assertWorldMatches(conflictTarget, baseBefore, 'atomic body/collider mismatch')
	T.assertEqual(World.getVelocityIterations(conflictTarget), 3, 'settings rolled back')
	World.destroy(source); World.destroy(target); World.destroy(target2); World.destroy(target3); World.destroy(target4); World.destroy(conflictTarget)
end)

T.test('sleep state and hybrid layer masks survive partial and full restores', function()
	local source = World.create()
	World.setGravity(source, 0, -10)
	World.setSleepSettings(source, 0.05, 0.05, 0.05)
	local floor = makeBody(source, 'static', 0, 0, 0, 0, 0, 0, false)
	local fc = addCollider(source, floor, Shape.Type.Rectangle, { 20, 2 }, 'Wood')
	local box = makeBody(source, 'dynamic', 0, 2, 0, 0, 0, 0, false)
	local bc = addCollider(source, box, Shape.Type.Rectangle, { 2, 2 }, 'Wood', 0, 0, 0, { [0] = 5, 'Sensor', 'Other', Sensor = true, Other = true })
	local trigger = addTrigger(source, floor, Shape.Type.Circle, 1.5, 0, 2, 0, { [0] = 2, 'Sensor', Sensor = true })
	for _ = 1, 240 do
		World.step(source, 1 / 60)
		if not World.isBodyAwake(source, box) then break end
	end
	T.assertFalse(World.isBodyAwake(source, box), 'box fell asleep')
	local buffer = World.serialize(source, 15)
	-- Bodies-only restore keeps the sleeping state and target settings.
	local target = World.create()
	World.setGravity(target, 3, 4)
	World.setGridSize(target, 6)
	World.deserialize(target, World.serialize(source, Flags.Bodies))
	T.assertFalse(World.isBodyAwake(target, box), 'sleep state restored from bodies section')
	local x, y = World.getBodyPosition(target, box)
	for _ = 1, 10 do World.step(target, 1 / 60) end
	T.assertFalse(World.isBodyAwake(target, box), 'restored sleeping body stays asleep without contacts')
	local x2, y2 = World.getBodyPosition(target, box)
	T.assertEqual(x2, x); T.assertEqual(y2, y)
	local gx, gy = World.getGravity(target)
	T.assertNear(gx, 3, 0); T.assertNear(gy, 4, 0, 'gravity preserved by Bodies-only restore')
	World.wakeBody(target, box)
	World.step(target, 1 / 60)
	local _, y3 = World.getBodyPosition(target, box)
	T.assertTrue(y3 > y2, 'woken restored body responds to target gravity')
	-- Full restore keeps hybrid masks on collider and trigger and remains functional.
	local full = World.create()
	World.deserialize(full, buffer)
	local restoredMask = World.getColliderLayerMask(full, bc)
	T.assertEqual(type(restoredMask), 'table')
	T.assertEqual(restoredMask[0], 5)
	T.assertEqual(restoredMask[1], 'Sensor'); T.assertEqual(restoredMask[2], 'Other')
	T.assertTrue(restoredMask.Sensor and restoredMask.Other)
	local triggerMask = World.getTriggerLayerMask(full, trigger)
	T.assertEqual(type(triggerMask), 'table')
	T.assertEqual(triggerMask[0], 2); T.assertEqual(triggerMask[1], 'Sensor'); T.assertTrue(triggerMask.Sensor)
	T.assertFalse(World.isBodyAwake(full, box), 'full restore preserves sleep')
	T.assertEqual(World.getContactCount(full), 0)
	World.wakeBody(full, box)
	for _ = 1, 120 do World.step(full, 1 / 60) end
	T.assertTrue(World.getContactCount(full) >= 1, 'restored collider rebuilds contacts')
	local _, finalY = World.getBodyPosition(full, box)
	T.assertBetween(finalY, 1.9, 2.12)
	World.destroy(source); World.destroy(target); World.destroy(full)
end)

T.test('world flags survive an OO wrapper deserialize', function()
	local source = buildWorld('source')
	local buffer = World.serialize(source, Flags.World + Flags.Bodies)
	local wo = TLP2D.WorldObject.new()
	wo:deserialize(buffer)
	T.assertEqual(wo:getVelocityIterations(), 7)
	T.assertEqual(wo:getBodyCount(), 4)
	T.assertEqual(wo:getColliderCount(), 0)
	T.assertEqual(wo:getTriggerCount(), 0)
	T.assertError(function() wo:deserialize(buffer, Flags.World + Flags.Colliders) end, 'flags')
	wo:delete(); World.destroy(source)
end)

return true
