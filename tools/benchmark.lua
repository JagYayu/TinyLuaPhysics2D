-- Reproducible benchmark suite for TinyLuaPhysics2D 0.11.0.
-- Executed by tools/benchmark.py under each Lua runtime. Returns a
-- markdown report string; times use os.clock() and are only comparable
-- between cases measured in the same runtime on the same machine.

local runtimeName = ...
local World = TLP2D.World
local Material = TLP2D.Material
local FC = Material.FrictionCombine

Material.register('BenchFriction', 1, 0, 0.8, 0.6, FC.Average, 0, 0)
Material.register('BenchCCD', 1, 1, 0, 0, FC.Average, 0, 0)

local DT = 1 / 60
local function ms(seconds) return seconds * 1000 end
local function fmt(value, digits)
	return string.format('%.' .. tostring(digits or 3) .. 'f', value)
end

local function isFinite(value)
	return type(value) == 'number' and value == value and value ~= math.huge and value ~= -math.huge
end

local function collectGarbage()
	if collectgarbage then collectgarbage('collect') end
end

local function createBody(w, bodyType, x, y, ccd)
	local body
	if bodyType == 'static' then
		body = World.createStaticBody(w)
	elseif bodyType == 'kinematic' then
		body = World.createKinematicBody(w)
	else
		body = World.createDynamicBody(w)
	end
	World.setBodyPosition(w, body, x, y)
	if ccd then World.setBodyCCD(w, body, true) end
	return body
end

local function attachShape(w, body, shape, data, material, localX, localY, localRotation)
	local collider = World.createCollider(w)
	World.setColliderBody(w, collider, body, localX or 0, localY or 0, localRotation or 0)
	if shape == 'circle' then
		World.setColliderShapeCircle(w, collider, data)
	elseif shape == 'rectangle' then
		World.setColliderShapeRectangle(w, collider, data[1], data[2])
	elseif shape == 'polygon' then
		World.setColliderShapePolygon(w, collider, data)
	end
	if material then World.setColliderMaterial(w, collider, material) end
	return collider
end

local function buildStack(boxCount, iterations, sleeping)
	local w = World.create()
	World.setVelocityIterations(w, iterations)
	World.setSleepingEnabled(w, sleeping)
	World.setGravity(w, 0, -10)
	local floor = createBody(w, 'static', 0, 0, false)
	attachShape(w, floor, 'rectangle', { 40, 2 }, 'BenchFriction')
	local boxes = {}
	for i = 1, boxCount do
		local box = createBody(w, 'dynamic', 0, 2 + (i - 1) * 2, false)
		attachShape(w, box, 'rectangle', { 2, 2 }, 'BenchFriction')
		boxes[i] = box
	end
	return w, boxes
end

local function boxMetrics(w, boxes)
	local maxDrift, maxTilt, maxSpeed = 0, 0, 0
	local finite = true
	for i = 1, #boxes do
		local id = boxes[i]
		local x, y = World.getBodyPosition(w, id)
		local vx, vy = World.getBodyVelocity(w, id)
		local rotation = World.getBodyRotation(w, id)
		if not (isFinite(x) and isFinite(y) and isFinite(vx) and isFinite(vy) and isFinite(rotation)) then
			finite = false
		end
		local drift = math.abs(x)
		if drift > maxDrift then maxDrift = drift end
		local tilt = math.abs(rotation)
		if tilt > maxTilt then maxTilt = tilt end
		local speed = math.sqrt(vx * vx + vy * vy)
		if speed > maxSpeed then maxSpeed = speed end
	end
	return maxDrift, maxTilt, maxSpeed, finite
end

local function maxContactDepth(w)
	local maxDepth = 0
	local contacts = World.getContacts(w)
	for c = 1, #contacts do
		local contact = contacts[c]
		for p = 1, contact.pointCount do
			local depth = contact.points[p].depth
			if depth == depth and depth > maxDepth then maxDepth = depth end
		end
	end
	return maxDepth, #contacts
end

local function allAsleep(w, boxes)
	for i = 1, #boxes do
		if World.isBodyAwake(w, boxes[i]) then return false end
	end
	return true
end

local function countAwake(w, boxes)
	local awake = 0
	for i = 1, #boxes do
		if World.isBodyAwake(w, boxes[i]) then awake = awake + 1 end
	end
	return awake
end


local function attachCacheBox(w, body, width, height)
	local collider = World.createCollider(w)
	World.setColliderShapeRectangle(w, collider, width, height)
	World.setColliderMaterial(w, collider, 'BenchCCD')
	World.setColliderBody(w, collider, body, 0, 0, 0)
	return collider
end

local function addStaticField(w, count)
	local field = createBody(w, 'static', 0, -50, false)
	for i = 1, count do
		local f = World.createCollider(w)
		World.setColliderShapeRectangle(w, f, 0.4, 0.4)
		World.setColliderMaterial(w, f, 'BenchCCD')
		World.setColliderBody(w, f, field, ((i - 1) % 200) * 0.5 - 50, math.floor((i - 1) / 200) * 0.5, 0)
	end
end

local function buildSleeperWorld(nSleep, nStatics)
	local w = World.create()
	World.setFixedStep(w, nil)
	World.setSubSteps(w, 1)
	World.setGravity(w, 0, 0)
	World.setVelocityIterations(w, 8)
	World.setPositionIterations(w, 4)
	World.setSleepingEnabled(w, true)
	local floor = createBody(w, 'static', 0, -1, false)
	attachCacheBox(w, floor, 20000, 2)
	if nStatics and nStatics > 0 then addStaticField(w, nStatics) end
	local sleepers = {}
	for i = 1, nSleep do
		local b = createBody(w, 'dynamic', ((i - 1) % 100) * 0.6 - 30, math.floor((i - 1) / 100) * 0.6 + 0.24, false)
		attachCacheBox(w, b, 0.5, 0.5)
		sleepers[i] = b
	end
	for _ = 1, 3 do World.step(w, DT) end
	for i = 1, #sleepers do World.sleepBody(w, sleepers[i]) end
	for _ = 1, 5 do World.step(w, DT) end
	return w, sleepers
end

local function addAwakeBoxes(w, awake, count)
	for i = 1, count do
		local idx = #awake + i
		local b = createBody(w, 'dynamic', 40 + (idx - 1) * 1.2, 0.3, false)
		attachCacheBox(w, b, 0.5, 0.5)
		World.setBodyVelocity(w, b, 1, 0)
		awake[#awake + 1] = b
	end
end

local function activeCacheRow(label, w, sleepers, awake, steps, sleepingCount)
	for i = 1, #sleepers do
		if World.isBodyAwake(w, sleepers[i]) then World.sleepBody(w, sleepers[i]) end
	end
	collectGarbage()
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local sleepersAwake = 0
	for i = 1, #sleepers do
		if World.isBodyAwake(w, sleepers[i]) then sleepersAwake = sleepersAwake + 1 end
	end
	local finite = sleepersAwake == 0
	for i = 1, #awake do
		local x, y = World.getBodyPosition(w, awake[i])
		if not (isFinite(x) and isFinite(y)) then finite = false end
	end
	local total = 0
	for _ in World.iterateBodyIDs(w) do total = total + 1 end
	return {
		label = label, total = total, sleeping = sleepingCount, awake = #awake,
		sleepersAwake = sleepersAwake, msPerStep = ms(elapsed) / steps, finite = finite,
	}
end

local function runActiveCacheSuite()
	local rows = {}
	local w1, s1 = buildSleeperWorld(1000, 0)
	rows[#rows + 1] = activeCacheRow('all sleeping 1k', w1, s1, {}, 300, 1000)
	World.destroy(w1)
	local w, sleepers = buildSleeperWorld(10000, 10000)
	rows[#rows + 1] = activeCacheRow('all sleeping 10k + 10k static', w, sleepers, {}, 200, 10000)
	local awake = {}
	addAwakeBoxes(w, awake, 20)
	rows[#rows + 1] = activeCacheRow('10k sleeping + 20 awake', w, sleepers, awake, 120, 10000)
	addAwakeBoxes(w, awake, 80)
	rows[#rows + 1] = activeCacheRow('10k sleeping + 100 awake', w, sleepers, awake, 120, 10000)
	addAwakeBoxes(w, awake, 200)
	rows[#rows + 1] = activeCacheRow('10k sleeping + 300 awake', w, sleepers, awake, 60, 10000)
	World.destroy(w)
	return rows
end

local function runStackStability(boxCount, iterations)
	local w, boxes = buildStack(boxCount, iterations, true)
	local started = os.clock()
	local settle = 0
	for step = 1, 600 do
		World.step(w, DT)
		if allAsleep(w, boxes) then
			settle = step
			break
		end
	end
	local totalMs = ms(os.clock() - started)
	local awake = countAwake(w, boxes)
	World.destroy(w)

	-- Second deterministic run to measure drift/tilt without adding metric
	-- overhead to the timed run.
	local w2, boxes2 = buildStack(boxCount, iterations, true)
	local maxDrift, maxTilt, maxSpeed, finite = 0, 0, 0, true
	local limit = settle > 0 and settle or 600
	for step = 1, limit do
		World.step(w2, DT)
		local drift, tilt, speed, ok = boxMetrics(w2, boxes2)
		if drift > maxDrift then maxDrift = drift end
		if tilt > maxTilt then maxTilt = tilt end
		if speed > maxSpeed then maxSpeed = speed end
		if not ok then finite = false end
	end
	local maxPen = maxContactDepth(w2)
	World.destroy(w2)
	return {
		boxes = boxCount, iterations = iterations, settle = settle,
		totalMs = totalMs, maxDrift = maxDrift, maxTilt = maxTilt,
		maxSpeed = maxSpeed, maxPen = maxPen, awake = awake, finite = finite,
	}
end

local function runStackThroughput(boxCount, iterations)
	local steps = 300
	local w, boxes = buildStack(boxCount, iterations, false)
	for _ = 1, 2 do World.step(w, DT) end
	collectGarbage()
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local maxDrift, maxTilt, maxSpeed, finite = boxMetrics(w, boxes)
	local maxPen, contactCount = maxContactDepth(w)
	World.destroy(w)
	return {
		boxes = boxCount, iterations = iterations,
		msPerStep = ms(elapsed) / steps,
		drift = maxDrift, tilt = maxTilt, speed = maxSpeed,
		maxPen = maxPen, contacts = contactCount, finite = finite,
	}
end

local function runCrowd()
	local w = World.create()
	World.setGridSize(w, 2)
	World.setGravity(w, 0, -10)
	World.setBoundary(w, -20, -22, 20, 20)
	local floor = createBody(w, 'static', 0, -21, false)
	attachShape(w, floor, 'rectangle', { 60, 2 }, 'Wood')
	local bodies = {}
	for row = 0, 7 do
		for column = 0, 14 do
			local id = createBody(w, 'dynamic', -7 + column, -6 + row, false)
			attachShape(w, id, 'circle', 0.4, 'Wood')
			bodies[#bodies + 1] = id
		end
	end
	for row = 0, 4 do
		for column = 0, 7 do
			local id = createBody(w, 'dynamic', -3.5 + column, 4 + row, false)
			attachShape(w, id, 'rectangle', { 0.8, 0.8 }, 'Wood')
			bodies[#bodies + 1] = id
		end
	end
	local totalBodies = #bodies
	local activeSeconds = 0
	local stepsRun = 0
	local settle = 0
	while stepsRun < 1800 do
		local started = os.clock()
		for _ = 1, 60 do World.step(w, DT) end
		activeSeconds = activeSeconds + (os.clock() - started)
		stepsRun = stepsRun + 60
		if allAsleep(w, bodies) then
			settle = stepsRun
			break
		end
	end
	local awake = countAwake(w, bodies)
	local maxPen, contactCount = maxContactDepth(w)
	local maxSpeed, finite = 0, true
	for i = 1, #bodies do
		local id = bodies[i]
		local vx, vy = World.getBodyVelocity(w, id)
		if not (isFinite(vx) and isFinite(vy)) then finite = false end
		local speed = math.sqrt(vx * vx + vy * vy)
		if speed > maxSpeed then maxSpeed = speed end
	end
	-- Overhead of advancing an already settled (mostly sleeping) world.
	collectGarbage()
	local restarted = os.clock()
	for _ = 1, 300 do World.step(w, DT) end
	local restMsPerStep = ms(os.clock() - restarted) / 300
	local awakeAfter = countAwake(w, bodies)
	World.destroy(w)
	return {
		bodies = totalBodies, settle = settle, stepsRun = stepsRun,
		activeMs = ms(activeSeconds), activeMsPerStep = ms(activeSeconds) / stepsRun,
		awake = awake, awakeAfter = awakeAfter, contacts = contactCount,
		maxPen = maxPen, maxSpeed = maxSpeed, restMsPerStep = restMsPerStep,
		finite = finite,
	}
end

local function runBroadphase()
	local modes = { 'hybrid', 'hash', 'tree' }
	local results = {}
	local steps = 302
	for m = 1, #modes do
		local mode = modes[m]
		local w, boxes = buildStack(10, 8, false)
		World.setBroadphase(w, mode)
		for _ = 1, 2 do World.step(w, DT) end
		collectGarbage()
		local started = os.clock()
		for _ = 1, steps do World.step(w, DT) end
		local elapsed = os.clock() - started
		local maxDrift, maxTilt, maxSpeed, finite = boxMetrics(w, boxes)
		local maxPen, contactCount = maxContactDepth(w)
		World.destroy(w)
		results[#results + 1] = {
			mode = mode, msPerStep = ms(elapsed) / steps, drift = maxDrift,
			tilt = maxTilt, maxPen = maxPen, contacts = contactCount, finite = finite,
		}
	end
	return results
end

local function runSerialization()
	local bodyCount, rounds = 300, 10
	local w = World.create()
	for i = 1, bodyCount do
		local id = createBody(w, 'dynamic', (i % 20) * 2, math.floor(i / 20) * 2, false)
		local shape = i % 3
		if shape == 0 then
			attachShape(w, id, 'circle', 0.5, (i % 2 == 0) and 'BenchFriction' or 'Steel')
		elseif shape == 1 then
			attachShape(w, id, 'rectangle', { 1, 1 }, (i % 2 == 0) and 'BenchFriction' or 'Steel')
		else
			attachShape(w, id, 'polygon', { { 0, 0 }, { 1, 0 }, { 0, 1 } }, (i % 2 == 0) and 'BenchFriction' or 'Steel')
		end
		World.setBodyVelocity(w, id, (i % 5) - 2, 0)
	end
	collectGarbage()
	local started = os.clock()
	local buffer = ''
	for _ = 1, rounds do buffer = World.serialize(w) end
	local serializeMs = ms(os.clock() - started) / rounds
	local target = World.create()
	started = os.clock()
	for _ = 1, rounds do World.deserialize(target, buffer) end
	local deserializeMs = ms(os.clock() - started) / rounds
	local restored = 0
	for _, id in World.iterateBodyIDs(target) do restored = restored + 1 end
	local bytes = #buffer
	World.destroy(w); World.destroy(target)
	return {
		bodies = bodyCount, restored = restored, rounds = rounds,
		bytes = bytes, serializeMs = serializeMs, deserializeMs = deserializeMs,
	}
end

local function runCCD(ccdCount)
	local w = World.create()
	World.setSleepingEnabled(w, false)
	World.setGravity(w, 0, 0)
	local wallLeft = createBody(w, 'static', -4, 0, false)
	attachShape(w, wallLeft, 'rectangle', { 0.2, 12 }, 'BenchCCD')
	local wallRight = createBody(w, 'static', 4, 0, false)
	attachShape(w, wallRight, 'rectangle', { 0.2, 12 }, 'BenchCCD')
	local bodies = {}
	for i = 1, 8 do
		local startX = (i % 2 == 0) and 3 or -3
		local body = createBody(w, 'dynamic', startX, -5.25 + (i - 1) * 1.5, i <= ccdCount)
		attachShape(w, body, 'circle', 0.3, 'BenchCCD')
		World.setBodyVelocity(w, body, startX > 0 and -180 or 180, 0)
		bodies[i] = body
	end
	for _ = 1, 2 do World.step(w, DT) end
	collectGarbage()
	local steps = 300
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local maxSpeed, finite, escaped = 0, true, 0
	for i = 1, #bodies do
		local vx, vy = World.getBodyVelocity(w, bodies[i])
		if not (isFinite(vx) and isFinite(vy)) then finite = false end
		local speed = math.sqrt(vx * vx + vy * vy)
		if speed > maxSpeed then maxSpeed = speed end
		local x, y = World.getBodyPosition(w, bodies[i])
		if not (isFinite(x) and isFinite(y)) then finite = false end
		if math.abs(x) > 4.2 then escaped = escaped + 1 end
	end
	local contacts = World.getContactCount(w)
	World.destroy(w)
	return {
		ccd = ccdCount, ccdBodies = ccdCount, totalBodies = #bodies,
		msPerStep = ms(elapsed) / steps, contacts = contacts,
		maxSpeed = maxSpeed, finite = finite, escaped = escaped,
	}
end

local function runEvents(active)
	local oldColliderBegin = TLP2D.Event.colliderBegin
	local oldCollider = TLP2D.Event.collider
	local oldColliderEnd = TLP2D.Event.colliderEnd
	local oldTriggerBegin = TLP2D.Event.triggerBegin
	local oldTrigger = TLP2D.Event.trigger
	local oldTriggerEnd = TLP2D.Event.triggerEnd
	local counts = { collider = 0, trigger = 0 }
	if active then
		TLP2D.Event.colliderBegin = function() counts.collider = counts.collider + 1 end
		TLP2D.Event.collider = function() counts.collider = counts.collider + 1 end
		TLP2D.Event.colliderEnd = function() counts.collider = counts.collider + 1 end
		TLP2D.Event.triggerBegin = function() counts.trigger = counts.trigger + 1 end
		TLP2D.Event.trigger = function() counts.trigger = counts.trigger + 1 end
		TLP2D.Event.triggerEnd = function() counts.trigger = counts.trigger + 1 end
	end
	local w = World.create()
	World.setSleepingEnabled(w, false)
	World.setGravity(w, 0, -10)
	World.setBoundary(w, -12, -12, 12, 12)
	World.setGridSize(w, 2)
	local floor = createBody(w, 'static', 0, -7, false)
	attachShape(w, floor, 'rectangle', { 30, 2 }, 'BenchFriction')
	local sensorCount = 4
	for i = 1, sensorCount do
		local sensorBody = createBody(w, 'static', 0, 5 - i * 2, false)
		local trigger = World.createTrigger(w)
		World.setTriggerBody(w, trigger, sensorBody)
		World.setTriggerShapeRectangle(w, trigger, 18, 0.4)
	end
	local bodies = {}
	for i = 1, 36 do
		local column = (i - 1) % 9
		local row = math.floor((i - 1) / 9)
		local id = createBody(w, 'dynamic', -4 + column, 7 + row * 0.9, false)
		attachShape(w, id, 'circle', 0.35, 'Wood')
		bodies[i] = id
	end
	for _ = 1, 2 do World.step(w, DT) end
	counts.collider, counts.trigger = 0, 0
	collectGarbage()
	local steps = 300
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local contacts = World.getContactCount(w)
	local finite = true
	for i = 1, #bodies do
		local x, y = World.getBodyPosition(w, bodies[i])
		if not (isFinite(x) and isFinite(y)) then finite = false end
	end
	World.destroy(w)
	TLP2D.Event.colliderBegin = oldColliderBegin
	TLP2D.Event.collider = oldCollider
	TLP2D.Event.colliderEnd = oldColliderEnd
	TLP2D.Event.triggerBegin = oldTriggerBegin
	TLP2D.Event.trigger = oldTrigger
	TLP2D.Event.triggerEnd = oldTriggerEnd
	return {
		active = active, sensors = sensorCount,
		msPerStep = ms(elapsed) / steps,
		colliderCallbacks = counts.collider, triggerCallbacks = counts.trigger,
		contacts = contacts, finite = finite,
	}
end

local function runLayerMask(hybrid)
	local w = World.create()
	World.setSleepingEnabled(w, false)
	World.setGravity(w, 0, -10)
	World.setBoundary(w, -15, -15, 15, 15)
	World.setGridSize(w, 2)
	local function makeMask()
		if hybrid then
			return { 'BenchLayer33', BenchLayer33 = true }
		end
		return 1
	end
	local floor = createBody(w, 'static', 0, -8, false)
	local floorCollider = attachShape(w, floor, 'rectangle', { 40, 2 }, 'BenchFriction')
	World.setColliderLayerMask(w, floorCollider, makeMask())
	local bodies = {}
	for row = 0, 5 do
		for column = 0, 11 do
			local id = createBody(w, 'dynamic', -5.5 + column, -2 + row * 0.95, false)
			local collider = attachShape(w, id, 'circle', 0.4, 'BenchFriction')
			World.setColliderLayerMask(w, collider, makeMask())
			bodies[#bodies + 1] = id
		end
	end
	for _ = 1, 2 do World.step(w, DT) end
	collectGarbage()
	local steps = 300
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local maxPen, contactCount = maxContactDepth(w)
	local finite = true
	for i = 1, #bodies do
		local x, y = World.getBodyPosition(w, bodies[i])
		if not (isFinite(x) and isFinite(y)) then finite = false end
	end
	World.destroy(w)
	return {
		hybrid = hybrid, msPerStep = ms(elapsed) / steps,
		contacts = contactCount, maxPen = maxPen, finite = finite,
	}
end

local function runJoints()
	local w = World.create()
	World.setSleepingEnabled(w, false)
	World.setGravity(w, 0, -10)
	local floor = createBody(w, 'static', 0, 0, false)
	attachShape(w, floor, 'rectangle', { 40, 2 }, 'BenchFriction')
	local distanceJoints, revoluteCount, prismaticCount = {}, 0, 0
	for i = 1, 12 do
		local x = -11 + (i - 1) * 2
		local body = createBody(w, 'dynamic', x, 13, false)
		attachShape(w, body, 'circle', 0.25, 'BenchFriction')
		World.setBodyVelocity(w, body, 1, 0)
		local joint = World.createJoint(w, TLP2D.Joint.Type.Distance, body, nil, {
			anchor1X = x, anchor1Y = 13, anchor2X = x, anchor2Y = 15, length = 2,
		})
		distanceJoints[#distanceJoints + 1] = joint
	end
	for i = 1, 4 do
		local x = -6 + (i - 1) * 4
		local body = createBody(w, 'dynamic', x, 7, false)
		attachShape(w, body, 'rectangle', { 1.2, 0.4 }, 'BenchFriction')
		World.createJoint(w, TLP2D.Joint.Type.Revolute, body, nil, {
			anchor1X = x, anchor1Y = 7, anchor2X = x, anchor2Y = 7,
			enableMotor = true, motorSpeed = 2, maxMotorTorque = 5,
		})
		revoluteCount = revoluteCount + 1
	end
	for i = 1, 4 do
		local x = -6 + (i - 1) * 4
		local body = createBody(w, 'dynamic', x, 3, false)
		attachShape(w, body, 'rectangle', { 0.8, 0.8 }, 'BenchFriction')
		World.createJoint(w, TLP2D.Joint.Type.Prismatic, body, nil, {
			anchor1X = x, anchor1Y = 3, anchor2X = x, anchor2Y = 3,
			axisX = 1, axisY = 0, enableLimit = true, lowerTranslation = -2, upperTranslation = 2,
			enableMotor = true, motorSpeed = 1, maxMotorForce = 10,
		})
		prismaticCount = prismaticCount + 1
	end
	for _ = 1, 2 do World.step(w, DT) end
	collectGarbage()
	local steps = 302
	local started = os.clock()
	for _ = 1, steps do World.step(w, DT) end
	local elapsed = os.clock() - started
	local jointCount = 0
	for _ in World.iterateJointIDs(w) do jointCount = jointCount + 1 end
	local maxLengthError, finite = 0, true
	for i = 1, #distanceJoints do
		local ax, ay = World.getJointAnchor1(w, distanceJoints[i])
		local bx, by = World.getJointAnchor2(w, distanceJoints[i])
		local distance = math.sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay))
		if distance ~= distance or distance == math.huge then finite = false end
		local errorValue = math.abs(distance - 2)
		if errorValue > maxLengthError then maxLengthError = errorValue end
	end
	local maxSpeed = 0
	for _, id in World.iterateBodyIDs(w) do
		if World.getBodyType(w, id) == TLP2D.Body.Type.Dynamic then
			local vx, vy = World.getBodyVelocity(w, id)
			local ax, ay = World.getBodyAngularVelocity(w, id), 0
			if not isFinite(vx) or not isFinite(vy) or not isFinite(ax) then finite = false end
			local speed = math.sqrt(vx * vx + vy * vy)
			if speed > maxSpeed then maxSpeed = speed end
		end
	end
	local maxPen, contacts = maxContactDepth(w)
	World.destroy(w)
	return {
		joints = jointCount, distanceJoints = #distanceJoints, revolute = revoluteCount,
		prismatic = prismaticCount, msPerStep = ms(elapsed) / steps,
		maxLengthError = maxLengthError, maxSpeed = maxSpeed, maxPen = maxPen,
		contacts = contacts, finite = finite,
	}
end

local report = {}
local function add(line) report[#report + 1] = line end
add('### Runtime `' .. tostring(runtimeName) .. '` — TLP2D ' .. tostring(TLP2D.version) .. ', serializer `' .. tostring(TLP2D.Serializer.type) .. '`')
add('')
add('Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.')
add('')
add('| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |')
add('|---:|---:|---:|---:|---:|---:|---:|---:|:---:|')
local boxCounts = { 2, 5, 10 }
local iterationCounts = { 1, 4, 8, 12 }
for b = 1, #boxCounts do
	for it = 1, #iterationCounts do
		local r = runStackStability(boxCounts[b], iterationCounts[it])
		add(string.format('| %d | %d | %s | %s | %s | %s | %s | %d | %s |',
			r.boxes, r.iterations, r.settle > 0 and tostring(r.settle) or '>600',
			fmt(r.totalMs, 2), fmt(r.maxDrift, 5), fmt(r.maxTilt, 5),
			fmt(r.maxPen, 5), r.awake, r.finite and 'yes' or 'NO'))
	end
end
add('')
add('Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.')
add('')
add('| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |')
add('|---:|---:|---:|---:|---:|---:|---:|:---:|')
for b = 1, #boxCounts do
	for it = 1, #iterationCounts do
		local r = runStackThroughput(boxCounts[b], iterationCounts[it])
		add(string.format('| %d | %d | %s | %s | %s | %s | %d | %s |',
			r.boxes, r.iterations, fmt(r.msPerStep, 4), fmt(r.drift, 5),
			fmt(r.tilt, 5), fmt(r.maxPen, 5), r.contacts, r.finite and 'yes' or 'NO'))
	end
end
add('')
local crowd = runCrowd()
add('Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).')
add('')
add('| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |')
add('|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|')
add(string.format('| %d | %s | %s | %s | %d | %d | %s | %s | %s | %d | %s |',
	crowd.bodies, crowd.settle > 0 and tostring(crowd.settle) or ('>' .. tostring(crowd.stepsRun)),
	fmt(crowd.activeMs, 2), fmt(crowd.activeMsPerStep, 4), crowd.awake,
	crowd.contacts, fmt(crowd.maxPen, 5), fmt(crowd.maxSpeed, 5),
	fmt(crowd.restMsPerStep, 4), crowd.awakeAfter, crowd.finite and 'yes' or 'NO'))
add('')
local broadphase = runBroadphase()
add('Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.')
add('')
add('| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |')
add('|---|---:|---:|---:|---:|---:|:---:|')
for i = 1, #broadphase do
	local r = broadphase[i]
	add(string.format('| %s | %s | %s | %s | %s | %d | %s |',
		r.mode, fmt(r.msPerStep, 4), fmt(r.drift, 5), fmt(r.tilt, 5),
		fmt(r.maxPen, 5), r.contacts, r.finite and 'yes' or 'NO'))
end
add('')
local serialization = runSerialization()
add('Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).')
add('')
add('| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |')
add('|:---|---:|---:|---:|---:|')
add(string.format('| %s | %d | %d | %s | %s |',
	tostring(TLP2D.Serializer.type), serialization.restored, serialization.bytes,
	fmt(serialization.serializeMs, 3), fmt(serialization.deserializeMs, 3)))
add('')
add('CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.')
add('')
add('| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |')
add('|---:|---:|---:|---:|---:|---:|:---:|')
for _, count in ipairs({ 0, 4, 8 }) do
	local r = runCCD(count)
	add(string.format('| %d | %d | %s | %d | %d | %s | %s |',
		r.ccdBodies, r.totalBodies, fmt(r.msPerStep, 4), r.escaped, r.contacts,
		fmt(r.maxSpeed, 3), r.finite and 'yes' or 'NO'))
end
add('')
local eventsDefault = runEvents(false)
local eventsActive = runEvents(true)
add('Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.')
add('')
add('| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |')
add('|---|---:|---:|---:|---:|---:|:---:|')
local eventRows = { eventsDefault, eventsActive }
for i = 1, #eventRows do
	local r = eventRows[i]
	add(string.format('| %s | %d | %s | %s | %s | %d | %s |',
		r.active and 'enabled (counting)' or 'disabled (no-op defaults)', r.sensors,
		fmt(r.msPerStep, 4), tostring(r.colliderCallbacks), tostring(r.triggerCallbacks),
		r.contacts, r.finite and 'yes' or 'NO'))
end
add('')
TLP2D.Layer.reset()
local layerFast = runLayerMask(false)
for i = 1, 33 do TLP2D.Layer.register('BenchLayer' .. tostring(i)) end
local layerHybrid = runLayerMask(true)
add('Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.')
add('')
add('| Mask path | ms/step | Active contacts | Final max depth | Finite |')
add('|---|---:|---:|---:|:---:|')
local layerRows = { layerFast, layerHybrid }
for i = 1, #layerRows do
	local r = layerRows[i]
	add(string.format('| %s | %s | %d | %s | %s |',
		r.hybrid and 'hybrid' or 'integer', fmt(r.msPerStep, 4), r.contacts,
		fmt(r.maxPen, 5), r.finite and 'yes' or 'NO'))
end
add('')
local jointResult = runJoints()
add('Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.')
add('')
add('| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |')
add('|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|')
add(string.format('| %d | %d | %d | %d | %s | %s | %s | %s | %d | %s |',
	jointResult.distanceJoints, jointResult.revolute, jointResult.prismatic, jointResult.joints,
	fmt(jointResult.msPerStep, 4), fmt(jointResult.maxLengthError, 6),
	fmt(jointResult.maxSpeed, 3), fmt(jointResult.maxPen, 5), jointResult.contacts,
	jointResult.finite and 'yes' or 'NO'))
add('')
local activeCacheRows = runActiveCacheSuite()
add('Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.')
add('')
add('| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |')
add('|---|---:|---:|---:|---:|---:|:---:|')
for i = 1, #activeCacheRows do
	local r = activeCacheRows[i]
	add(string.format('| %s | %d | %d | %d | %d | %s | %s |',
		r.label, r.total, r.sleeping, r.awake, r.sleepersAwake, fmt(r.msPerStep, 4), r.finite and 'yes' or 'NO'))
end
add('')
return table.concat(report, '\n')
