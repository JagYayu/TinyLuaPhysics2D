-- Sleeping, wake propagation and islands.

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material
local FC = Material.FrictionCombine

Material.register('SleepBlock', 1, 0, 0.8, 0.6, FC.Average, 0, 0)
Material.register('SleepMotion', 1, 0, 0, 0, FC.Average, 0, 0)

local DT = 1 / 60

local function near(actual, expected, tol, msg)
	T.assertNear(actual, expected, tol or 1e-9, msg)
end

local function newStackWorld(gravity)
	local w = World.create()
	World.setSubSteps(w, 1)
	if gravity then World.setGravity(w, 0, gravity) end
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SleepBlock')
	return w, floor
end

local function addBox(w, y, material)
	local id = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, id, 2, 2)
	World.setBodyMaterial(w, id, material or 'SleepBlock')
	World.setBodyPosition(w, id, 0, y)
	return id
end

local function addStack(w, count)
	local boxes = {}
	for i = 1, count do
		boxes[i] = addBox(w, 2 + (i - 1) * 2)
	end
	return boxes
end

local function sleepStack(w, boxes, maxSteps)
	for step = 1, maxSteps or 600 do
		World.step(w, DT)
		local allAsleep = true
		for i = 1, #boxes do
			if World.isBodyAwake(w, boxes[i]) then allAsleep = false break end
		end
		if allAsleep then return step end
	end
	return nil
end

T.suite('Sleeping bodies')
T.test('a dropped box comes to rest, sleeps and keeps its contact', function()
	local w, floor = newStackWorld(-10)
	local box = addBox(w, 2)
	local sleptAt
	for step = 1, 400 do
		World.step(w, DT)
		if not World.isBodyAwake(w, box) then
			sleptAt = step
			break
		end
	end
	T.assertNotNil(sleptAt, 'box eventually sleeps')
	local _, _, sleepTime = World.getSleepSettings(w)
	T.assertTrue(sleptAt >= sleepTime / DT - 1e-9, 'sleep requires the body to stay slow for the full time threshold')
	T.assertTrue(sleptAt < 300, 'box sleeps promptly after settling')
	T.assertFalse(World.isBodyAwake(w, box))
	T.assertTrue(World.isBodyAwake(w, floor), 'static bodies always report awake')
	local x, y = World.getBodyPosition(w, box)
	near(x, 0, 1e-4)
	T.assertTrue(y >= 2 - 0.02 and y <= 2 + 0.02, 'resting height accounts for the penetration slop')
	T.assertEqual(World.getBodyVelocity(w, box), 0)
	T.assertEqual(World.getBodyAngularVelocity(w, box), 0)
	T.assertEqual(World.getContactCount(w), 1)
	local sleepingPointCount = World.getContacts(w)[1].pointCount
	-- One extra step must keep the sleeping body frozen and the cached contact
	-- in place, but mark it as not being solved.
	World.step(w, DT)
	T.assertFalse(World.isBodyAwake(w, box))
	near(select(2, World.getBodyPosition(w, box)), y, 1e-12, 'sleeping body does not integrate')
	T.assertEqual(World.getContactCount(w), 1, 'sleeping contacts stay cached')
	T.assertFalse(World.getContacts(w)[1].solve, 'sleeping contact is skipped by the solver')
	T.assertEqual(World.getContacts(w)[1].pointCount, sleepingPointCount)
	for _ = 1, 60 do World.step(w, DT) end
	T.assertFalse(World.isBodyAwake(w, box))
	near(select(2, World.getBodyPosition(w, box)), y, 1e-12)
	T.assertEqual(World.getBodyVelocity(w, box), 0)
	World.destroy(w)
end)

T.test('sleepBody and wakeBody manage awake state and clear velocities', function()
	local w = World.create()
	World.setGravity(w, 0, 0)
	local body = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, body, 1)
	World.setBodyMaterial(w, body, 'SleepMotion')
	World.setBodyVelocity(w, body, 5, 3)
	World.setBodyAngularVelocity(w, body, 2)
	World.sleepBody(w, body)
	T.assertFalse(World.isBodyAwake(w, body))
	T.assertEqual(World.getBodyVelocity(w, body), 0)
	T.assertEqual(World.getBodyAngularVelocity(w, body), 0)
	World.step(w, 0.5)
	near(select(1, World.getBodyPosition(w, body)), 0, 0)
	World.wakeBody(w, body)
	T.assertTrue(World.isBodyAwake(w, body))
	World.setBodyVelocity(w, body, 1, 0)
	World.step(w, 0.5)
	near(select(1, World.getBodyPosition(w, body)), 0.5, 1e-12)
	-- Position, rotation, velocity and spin setters wake a sleeping dynamic body.
	World.sleepBody(w, body)
	T.assertFalse(World.isBodyAwake(w, body))
	World.setBodyPosition(w, body, 3, 4)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.setBodyPosition(w, body, 3, 4)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.setBodyRotation(w, body, 0.25)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.setBodyAngularVelocity(w, body, 1)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.changeBodyVelocity(w, body, 0, 1)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.changeBodyAngularVelocity(w, body, 0.5)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.changeBodyPosition(w, body, 1, 0)
	T.assertTrue(World.isBodyAwake(w, body))
	World.sleepBody(w, body)
	World.changeBodyRotation(w, body, 0.1)
	T.assertTrue(World.isBodyAwake(w, body))
	-- Non-dynamic bodies are never marked asleep and sleepBody is a no-op.
	local kinematic = World.createKinematicBody(w)
	World.setBodyShapeCircle(w, kinematic, 1)
	World.setBodyMaterial(w, kinematic, 'SleepMotion')
	World.setBodyVelocity(w, kinematic, 3, 0)
	T.assertTrue(World.isBodyAwake(w, kinematic))
	World.sleepBody(w, kinematic)
	T.assertTrue(World.isBodyAwake(w, kinematic))
	near(select(1, World.getBodyVelocity(w, kinematic)), 3, 0)
	local static = World.createStaticBody(w)
	World.setBodyShapeCircle(w, static, 1)
	World.setBodyMaterial(w, static, 'SleepMotion')
	T.assertTrue(World.isBodyAwake(w, static))
	World.sleepBody(w, static)
	T.assertTrue(World.isBodyAwake(w, static))
	-- Waking a non-dynamic body wakes every dynamic sleeper (useful when a static shape is moved by an external system).
	World.sleepBody(w, body)
	T.assertFalse(World.isBodyAwake(w, body))
	World.wakeBody(w, static)
	T.assertTrue(World.isBodyAwake(w, body))
	World.destroy(w)
end)

T.test('sleepingEnabled false wakes bodies and prevents sleeping', function()
	local w = World.create()
	World.setGravity(w, 0, 0)
	World.setSleepSettings(w, 0.05, 0.05, 0.05)
	local body = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, body, 1)
	World.setBodyMaterial(w, body, 'SleepMotion')
	for _ = 1, 20 do World.step(w, DT) end
	T.assertFalse(World.isBodyAwake(w, body), 'idle dynamic body falls asleep with custom settings')
	T.assertTrue(World.getSleepingEnabled(w))
	World.setSleepingEnabled(w, false)
	T.assertFalse(World.getSleepingEnabled(w))
	T.assertTrue(World.isBodyAwake(w, body), 'disabling sleep wakes sleepers')
	for _ = 1, 120 do World.step(w, DT) end
	T.assertTrue(World.isBodyAwake(w, body), 'no body sleeps while sleeping is disabled')
	World.setSleepingEnabled(w, true)
	for _ = 1, 20 do World.step(w, DT) end
	T.assertFalse(World.isBodyAwake(w, body), 're-enabling sleep lets idle bodies sleep')
	-- sleepBody still works while automatic sleeping is disabled; the next disable call wakes it.
	World.setSleepingEnabled(w, false)
	World.sleepBody(w, body)
	T.assertFalse(World.isBodyAwake(w, body))
	World.step(w, 0.5)
	T.assertFalse(World.isBodyAwake(w, body))
	World.setSleepingEnabled(w, false)
	T.assertTrue(World.isBodyAwake(w, body))
	World.destroy(w)
end)

T.test('sleep settings control velocity thresholds and timing', function()
	local w = World.create()
	World.setGravity(w, 0, 0)
	World.setSleepSettings(w, 0, 0, 0)
	local linear, angular, time = World.getSleepSettings(w)
	T.assertEqual(linear, 0); T.assertEqual(angular, 0); T.assertEqual(time, 0)
	local idle = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, idle, 1)
	World.setBodyMaterial(w, idle, 'SleepMotion')
	World.step(w, DT)
	T.assertFalse(World.isBodyAwake(w, idle), 'zero thresholds sleep an exactly still body in one step')
	-- Changing sleep settings wakes sleepers.
	World.setSleepSettings(w, 0.05, 0.05, 0.1)
	T.assertTrue(World.isBodyAwake(w, idle))
	World.sleepBody(w, idle)
	T.assertFalse(World.isBodyAwake(w, idle))
	World.setSleepSettings(w, 0.05, 0.05, 0.1)
	T.assertTrue(World.isBodyAwake(w, idle))
	local moving = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, moving, 1)
	World.setBodyMaterial(w, moving, 'SleepMotion')
	World.setBodyVelocity(w, moving, 0.04, 0)
	for _ = 1, 10 do World.step(w, DT) end
	T.assertFalse(World.isBodyAwake(w, moving), 'linear speed below threshold allows sleeping')
	World.setSleepingEnabled(w, true)
	World.sleepBody(w, moving)
	World.setBodyVelocity(w, moving, 0.2, 0)
	for _ = 1, 10 do World.step(w, DT) end
	T.assertTrue(World.isBodyAwake(w, moving), 'linear speed above threshold keeps the body awake')
	World.destroy(w)
end)

T.test('short time thresholds sleep idle bodies sooner', function()
	local function stepsToSleep(linear, angular, timeThreshold)
		local w = World.create()
		World.setGravity(w, 0, 0)
		World.setSleepSettings(w, linear, angular, timeThreshold)
		local body = World.createDynamicBody(w)
		World.setBodyShapeCircle(w, body, 1)
		World.setBodyMaterial(w, body, 'SleepMotion')
		for step = 1, 200 do
			World.step(w, DT)
			if not World.isBodyAwake(w, body) then
				World.destroy(w)
				return step
			end
		end
		World.destroy(w)
		return nil
	end
	local short = stepsToSleep(0.05, 0.05, 0.05)
	local long = stepsToSleep(0.05, 0.05, 0.3)
	T.assertNotNil(short); T.assertNotNil(long)
	T.assertTrue(short <= 5, '0.05s threshold sleeps within a few 60Hz steps')
	T.assertTrue(short >= 3, 'respects the configured time threshold')
	T.assertTrue(long > short + 10, 'longer threshold delays sleep')
	T.assertTrue(long >= 18, '0.3s threshold requires at least 18 steps at 60Hz')
end)

T.suite('Islands and kinematic wake-up')
T.test('waking one box wakes its resting island in both directions', function()
	local w, floor = newStackWorld(-10)
	local boxes = addStack(w, 2)
	local sleptAt = sleepStack(w, boxes, 600)
	T.assertNotNil(sleptAt, 'stack settles and sleeps')
	T.assertEqual(World.getContactCount(w), 2, 'floor-box and box-box contacts are cached')
	-- Wake the bottom box; the sleeping top box must wake through its island contact.
	World.wakeBody(w, boxes[1])
	T.assertTrue(World.isBodyAwake(w, boxes[1]))
	T.assertFalse(World.isBodyAwake(w, boxes[2]), 'wakeBody only touches the selected body directly')
	World.step(w, DT)
	T.assertTrue(World.isBodyAwake(w, boxes[1]))
	T.assertTrue(World.isBodyAwake(w, boxes[2]), 'island contact wakes the sleeping member')
	-- Let it settle again, then wake only the top box and verify the wake travels down.
	T.assertNotNil(sleepStack(w, boxes, 600))
	World.wakeBody(w, boxes[2])
	T.assertTrue(World.isBodyAwake(w, boxes[2]))
	T.assertFalse(World.isBodyAwake(w, boxes[1]))
	World.step(w, DT)
	T.assertTrue(World.isBodyAwake(w, boxes[1]), 'wake propagates through the cached contact from the top')
	T.assertTrue(World.isBodyAwake(w, boxes[2]))
	World.destroy(w)
end)

T.test('an island stays awake while one member is moving', function()
	local w, floor = newStackWorld(-10)
	local boxes = addStack(w, 2)
	T.assertNotNil(sleepStack(w, boxes, 600))
	World.wakeBody(w, boxes[1])
	World.setBodyVelocity(w, boxes[1], 4, 0)
	T.assertTrue(World.isBodyAwake(w, boxes[1]))
	World.step(w, DT)
	T.assertTrue(World.isBodyAwake(w, boxes[2]), 'island wakes as soon as the bottom box moves')
	for _ = 1, 5 do
		World.step(w, DT)
		local vx = select(1, World.getBodyVelocity(w, boxes[1]))
		T.assertTrue(math.abs(vx) > 0.05, 'bottom box is still sliding')
		T.assertTrue(World.isBodyAwake(w, boxes[2]), 'top box cannot sleep while its island moves')
	end
	-- Once friction stops the stack, the whole island eventually sleeps again.
	T.assertNotNil(sleepStack(w, boxes, 900))
	T.assertFalse(World.isBodyAwake(w, boxes[1]))
	T.assertFalse(World.isBodyAwake(w, boxes[2]))
	World.destroy(w)
end)

T.test('a moving kinematic body wakes a sleeping dynamic body on contact', function()
	local w, floor = newStackWorld(-10)
	local box = addBox(w, 2)
	local kinematic = World.createKinematicBody(w)
	World.setBodyShapeRectangle(w, kinematic, 2, 2)
	World.setBodyMaterial(w, kinematic, 'SleepBlock')
	World.setBodyPosition(w, kinematic, -20, 2)
	World.setBodyVelocity(w, kinematic, 4, 0)
	-- The kinematic body is far away, so the box still falls asleep normally.
	local sleptAt = sleepStack(w, { box }, 300)
	T.assertNotNil(sleptAt, 'box sleeps before the kinematic body arrives')
	T.assertTrue(World.isBodyAwake(w, kinematic), 'kinematic bodies always report awake')
	local sleepingX, sleepingY = World.getBodyPosition(w, box)
	local woke = false
	local wokeAt
	for step = 1, 600 do
		World.step(w, DT)
		if World.isBodyAwake(w, box) then
			woke = true
			wokeAt = step
			break
		end
		near(select(2, World.getBodyPosition(w, box)), sleepingY, 1e-12, 'box stays asleep until contacted')
	end
	T.assertTrue(woke, 'moving kinematic body wakes the sleeping box')
	T.assertTrue(wokeAt > 1, 'wake happens when the shapes meet, not before')
	local boxVX, boxVY = World.getBodyVelocity(w, box)
	T.assertTrue(boxVX > 0, 'impulse transfers horizontal velocity to the box')
	T.assertFinite(boxVY)
	local kx = select(1, World.getBodyPosition(w, kinematic))
	T.assertTrue(kx > -20, 'kinematic body advances under its prescribed velocity')
	World.destroy(w)
end)

T.test('islands split when a supporting contact is removed', function()
	local w, floor = newStackWorld(-10)
	local boxes = addStack(w, 2)
	T.assertNotNil(sleepStack(w, boxes, 600))
	-- Moving a sleeping body wakes its connected contact island before contacts
	-- are reset, so both boxes wake; after separation they settle and sleep.
	World.setBodyPosition(w, boxes[2], 4, 10)
	World.setBodyVelocity(w, boxes[2], 0, 0)
	T.assertTrue(World.isBodyAwake(w, boxes[1]), 'connected island wakes before the contact is reset')
	World.step(w, DT)
	T.assertEqual(World.getContactCount(w), 1, 'the old box-box contact is pruned; the bottom box keeps its floor contact')
	T.assertTrue(World.isBodyAwake(w, boxes[1]), 'bottom box is awake after its island was woken')
	T.assertTrue(World.isBodyAwake(w, boxes[2]), 'moved top box wakes up')
	near(select(2, World.getBodyPosition(w, boxes[2])), 10, 0.01, 'gravity moves the awakened box during the step')
	T.assertNotNil(sleepStack(w, { boxes[2] }, 900), 'detached top box falls and sleeps independently')
	T.assertFalse(World.isBodyAwake(w, boxes[1]))
	T.assertEqual(World.getContactCount(w), 2, 'both boxes rest on the floor separately')
	local x1, y1 = World.getBodyPosition(w, boxes[1])
	near(x1, 0, 1e-3); T.assertTrue(y1 > 1.9 and y1 < 2.1)
	World.destroy(w)
end)

T.test('a stack resting directly on the world boundary sleeps', function()
	-- Boundary planes participate in the velocity solve; without that support a
	-- two-circle stack on the boundary kept the gravity delta velocity forever
	-- and could never satisfy the sleep threshold.
	local w = World.create()
	World.setGravity(w, 0, -10)
	World.setBoundary(w, -20, -20, 20, 20)
	local bottom = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, bottom, 0.4)
	World.setBodyMaterial(w, bottom, 'SleepBlock')
	World.setBodyPosition(w, bottom, 0, -19.6)
	local top = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, top, 0.4)
	World.setBodyMaterial(w, top, 'SleepBlock')
	World.setBodyPosition(w, top, 0, -18.8)
	local sleptAt
	for step = 1, 200 do
		World.step(w, DT)
		if not World.isBodyAwake(w, bottom) and not World.isBodyAwake(w, top) then
			sleptAt = step
			break
		end
	end
	T.assertNotNil(sleptAt, 'boundary-supported stack eventually sleeps')
	local _, _, sleepTime = World.getSleepSettings(w)
	T.assertTrue(sleptAt >= sleepTime / DT - 1e-9 and sleptAt < 200, 'sleeps only after the configured time and promptly')
	T.assertEqual(World.getContactCount(w), 1, 'the circle-circle contact stays cached')
	local bx, by = World.getBodyPosition(w, bottom)
	local tx, ty = World.getBodyPosition(w, top)
	near(bx, 0, 1e-6); near(tx, 0, 1e-6)
	T.assertTrue(by >= -19.61 and by <= -19.59, 'bottom circle rests at the boundary with small slop')
	T.assertTrue(ty >= -18.82 and ty <= -18.79, 'top circle rests on the bottom circle')
	T.assertEqual(World.getBodyVelocity(w, bottom), 0)
	T.assertEqual(World.getBodyVelocity(w, top), 0)
	World.destroy(w)
end)

return true
