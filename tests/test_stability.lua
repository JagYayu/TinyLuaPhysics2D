-- High-gravity resting stability, persistent-contact restitution and the NecroDancer playground scene.

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material
local FC = Material.FrictionCombine

Material.register('StabilityBouncy', 1, 0.5, 0, 0, FC.Average, 0, 0)

local WORLD_SIZE = 5000
local HWZ = WORLD_SIZE * 0.5
local HIGH_GRAVITY = 0.981 * 60
local BAR_WIDTHS = { 500, 400, 300, 200 }
local BAR_Y = { HWZ * 0.6, HWZ * 0.5, HWZ * 0.4, HWZ * 0.3 }
local REST_Y = { 1700, 1600, 1500, 1400 }

local function near(actual, expected, tol, msg)
	T.assertNear(actual, expected, tol or 1e-9, msg)
end

local function findContact(w, id1, id2)
	if id1 > id2 then id1, id2 = id2, id1 end
	for _, contact in ipairs(World.getContacts(w)) do
		if contact.bodyID1 == id1 and contact.bodyID2 == id2 then
			return contact
		end
	end
	return nil
end

local function addPlaygroundStatics(w)
	local top = World.createStaticBody(w)
	World.setBodyPosition(w, top, 0, HWZ * 0.75)
	World.setBodyShapeRectangle(w, top, HWZ * 1.5, HWZ * 0.1)
	local right = World.createStaticBody(w)
	World.setBodyPosition(w, right, HWZ * 0.6, 0)
	World.setBodyShapeRectangle(w, right, HWZ * 0.75, HWZ * 0.05)
	World.setBodyRotation(w, right, math.pi / -8)
	local left = World.createStaticBody(w)
	World.setBodyPosition(w, left, HWZ * -0.4, HWZ * -0.6)
	World.setBodyShapeRectangle(w, left, HWZ * 1.25, HWZ * 0.05)
	World.setBodyRotation(w, left, math.pi / 8)
	return top, right, left
end

local function addPlaygroundBars(w)
	local bars = {}
	for i = 1, 4 do
		local body = World.createDynamicBody(w)
		World.setBodyPosition(w, body, 0, BAR_Y[i])
		World.setBodyShapeRectangle(w, body, BAR_WIDTHS[i], 100)
		World.setBodyMaterial(w, body, 'Wood')
		bars[i] = body
	end
	return bars
end

local function newPlayground(sleeping)
	local w = World.create()
	World.setFixedStep(w, 1 / 60, 8)
	World.setGravity(w, 0, HIGH_GRAVITY)
	World.setBoundary(w, -HWZ, -HWZ, HWZ, HWZ)
	if sleeping == false then
		World.setSleepingEnabled(w, false)
	end
	local top, right, left = addPlaygroundStatics(w)
	local bars = addPlaygroundBars(w)
	return w, bars, top, right, left
end

local function checkPlaygroundRest(w, bars)
	for i = 1, 4 do
		local x, y = World.getBodyPosition(w, bars[i])
		local vx, vy = World.getBodyVelocity(w, bars[i])
		near(y, REST_Y[i], 0.2, 'bar ' .. i .. ' resting height')
		T.assertTrue(math.abs(x) < 20, 'bar ' .. i .. ' horizontal drift too large: ' .. tostring(x))
		near(vx, 0, 0.05, 'bar ' .. i .. ' residual vx')
		near(vy, 0, 0.05, 'bar ' .. i .. ' residual vy')
	end
	-- Verify the four supporting contacts keep two-point manifolds.
	local contacts = 0
	for _, contact in ipairs(World.getContacts(w)) do
		contacts = contacts + 1
		T.assertTrue(contact.pointCount >= 1)
	end
	T.assertTrue(contacts >= 4, 'expected at least four active contacts, got ' .. tostring(contacts))
end

T.suite('Resting contacts and high-gravity stack stability')

T.test('playground Hanoi stack settles and sleeps under high gravity', function()
	local w, bars, top = newPlayground(true)
	for step = 1, 900 do
		World.step(w, 1 / 60)
	end
	for i = 1, 4 do
		T.assertEqual(World.isBodyAwake(w, bars[i]), false, 'bar ' .. i .. ' should be asleep')
	end
	checkPlaygroundRest(w, bars)
	-- The stack support chain is floor->bar1->bar2->bar3->bar4, each with 2 points.
	local chain = { { top, bars[1] }, { bars[1], bars[2] }, { bars[2], bars[3] }, { bars[3], bars[4] } }
	for _, pair in ipairs(chain) do
		local contact = findContact(w, pair[1], pair[2])
		T.assertNotNil(contact, 'missing support contact')
		T.assertEqual(contact.pointCount, 2)
	end
	World.destroy(w)
end)

T.test('playground stack stays stable with sleeping disabled', function()
	local w, bars, top = newPlayground(false)
	local flips = { 0, 0, 0, 0 }
	local prevVx = { 0, 0, 0, 0 }
	for step = 1, 900 do
		World.step(w, 1 / 60)
		for i = 1, 4 do
			local vx = World.getBodyVelocity(w, bars[i])
			if step > 360 and prevVx[i] * vx < 0 and math.abs(vx) > 0.01 then
				flips[i] = flips[i] + 1
			end
			prevVx[i] = vx
		end
	end
	for i = 1, 4 do
		T.assertTrue(flips[i] <= 5, 'bar ' .. i .. ' horizontal twitch flips: ' .. tostring(flips[i]))
		T.assertTrue(World.isBodyAwake(w, bars[i]))
	end
	checkPlaygroundRest(w, bars)
	local chain = { { top, bars[1] }, { bars[1], bars[2] }, { bars[2], bars[3] }, { bars[3], bars[4] } }
	for _, pair in ipairs(chain) do
		local contact = findContact(w, pair[1], pair[2])
		T.assertNotNil(contact, 'missing support contact')
		T.assertEqual(contact.pointCount, 2)
	end
	World.destroy(w)
end)

T.test('playground stack settles in hybrid, hash and tree broadphases', function()
	for _, mode in ipairs({ 'hybrid', 'hash', 'tree' }) do
		local w, bars = newPlayground(true)
		World.setBroadphase(w, mode)
		for step = 1, 900 do
			World.step(w, 1 / 60)
		end
		for i = 1, 4 do
			T.assertEqual(World.isBodyAwake(w, bars[i]), false, mode .. ': bar ' .. i .. ' should be asleep')
		end
		checkPlaygroundRest(w, bars)
		World.destroy(w)
	end
end)

T.test('single high-gravity box sleeps and stays still without sleeping', function()
	local function single(material, sleeping)
		local w = World.create()
		World.setFixedStep(w, 1 / 60, 8)
		World.setGravity(w, 0, HIGH_GRAVITY)
		if sleeping == false then World.setSleepingEnabled(w, false) end
		local floorID = World.createStaticBody(w)
		World.setBodyShapeRectangle(w, floorID, 2000, 100)
		World.setBodyMaterial(w, floorID, material)
		local box = World.createDynamicBody(w)
		World.setBodyPosition(w, box, 0, -120)
		World.setBodyShapeRectangle(w, box, 500, 100)
		World.setBodyMaterial(w, box, material)
		local asleepAt = 0
		local maxVy = 0
		for step = 1, 600 do
			World.step(w, 1 / 60)
			local _, vy = World.getBodyVelocity(w, box)
			if step > 180 and math.abs(vy) > maxVy then maxVy = math.abs(vy) end
			if sleeping ~= false and not World.isBodyAwake(w, box) and asleepAt == 0 then asleepAt = step end
		end
		local x, y = World.getBodyPosition(w, box)
		local vx, vy = World.getBodyVelocity(w, box)
		World.destroy(w)
		return asleepAt, maxVy, x, y, vx, vy
	end
	local asleepAt, maxVy, x, y, vx, vy = single('Wood', true)
	T.assertTrue(asleepAt > 0 and asleepAt < 250, 'Wood box should sleep quickly, got ' .. tostring(asleepAt))
	near(maxVy, 0, 0.05, 'Wood box high-gravity residual vy')
	near(x, 0, 0.01); near(y, -100, 0.05); near(vx, 0, 0.05); near(vy, 0, 0.05)
	local _, maxVyOff, xOff, yOff, vxOff, vyOff = single('Wood', false)
	near(maxVyOff, 0, 0.05, 'Wood box without sleeping residual vy')
	near(xOff, 0, 0.01); near(yOff, -100, 0.05); near(vxOff, 0, 0.05); near(vyOff, 0, 0.05)
	local rubberAsleep, _, rx, ry = single('Rubber', true)
	T.assertTrue(rubberAsleep > 0 and rubberAsleep < 600, 'Rubber box should settle and sleep, got ' .. tostring(rubberAsleep))
	near(rx, 0, 0.01); near(ry, -100, 0.05)
end)

T.test('restitution applies to fresh impacts but not to sustained resting contacts', function()
	local w = World.create()
	World.setFixedStep(w, 1 / 60, 8)
	World.setGravity(w, 0, -10)
	local floorID = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floorID, 200, 2)
	World.setBodyMaterial(w, floorID, 'StabilityBouncy')
	local ball = World.createDynamicBody(w)
	World.setBodyPosition(w, ball, 0, 3)
	World.setBodyShapeCircle(w, ball, 0.5)
	World.setBodyMaterial(w, ball, 'StabilityBouncy')
	local bounces = 0
	local prevVy = 0
	local firstImpactVy, firstReboundVy = 0, 0
	local asleepAt = 0
	for step = 1, 600 do
		World.step(w, 1 / 60)
		local _, vy = World.getBodyVelocity(w, ball)
		if prevVy < -0.5 and vy > 0.5 then
			bounces = bounces + 1
			if bounces == 1 then firstImpactVy, firstReboundVy = prevVy, vy end
		end
		prevVy = vy
		if not World.isBodyAwake(w, ball) and asleepAt == 0 then asleepAt = step end
	end
	T.assertTrue(bounces >= 2 and bounces <= 5, 'expected a few fresh-impact bounces, got ' .. tostring(bounces))
	T.assertTrue(firstReboundVy > 0.5 and firstReboundVy < -firstImpactVy)
	T.assertTrue(asleepAt > 0, 'bouncing ball should eventually sleep')
	World.destroy(w)

	-- A resting body under the same high gravity keeps its contact and must sleep.
	local w2 = World.create()
	World.setFixedStep(w2, 1 / 60, 8)
	World.setGravity(w2, 0, HIGH_GRAVITY)
	local floor2 = World.createStaticBody(w2)
	World.setBodyShapeRectangle(w2, floor2, 2000, 100)
	World.setBodyMaterial(w2, floor2, 'StabilityBouncy')
	local box2 = World.createDynamicBody(w2)
	World.setBodyPosition(w2, box2, 0, -120)
	World.setBodyShapeRectangle(w2, box2, 500, 100)
	World.setBodyMaterial(w2, box2, 'StabilityBouncy')
	local slept = 0
	for step = 1, 600 do
		World.step(w2, 1 / 60)
		if not World.isBodyAwake(w2, box2) and slept == 0 then slept = step end
	end
	T.assertTrue(slept > 0, 'bouncy-material resting box should sleep')
	near(select(2, World.getBodyPosition(w2, box2)), -100, 0.05)
	World.destroy(w2)
end)

T.test('high solver iterations keep the playground stack resting', function()
	local w, bars = newPlayground(true)
	World.setSolverIterations(w, 32)
	for step = 1, 600 do
		World.step(w, 1 / 60)
	end
	for i = 1, 4 do
		T.assertEqual(World.isBodyAwake(w, bars[i]), false, 'high-iteration bar ' .. i .. ' should be asleep')
	end
	checkPlaygroundRest(w, bars)
	World.destroy(w)

	local w2, bars2 = newPlayground(false)
	World.setSolverIterations(w2, 32)
	local flips = { 0, 0, 0, 0 }
	local prevVx = { 0, 0, 0, 0 }
	for step = 1, 600 do
		World.step(w2, 1 / 60)
		for i = 1, 4 do
			local vx = World.getBodyVelocity(w2, bars2[i])
			if step > 360 and prevVx[i] * vx < 0 and math.abs(vx) > 0.01 then
				flips[i] = flips[i] + 1
			end
			prevVx[i] = vx
		end
	end
	for i = 1, 4 do
		T.assertTrue(flips[i] <= 5, 'high-iteration bar ' .. i .. ' twitch flips: ' .. tostring(flips[i]))
	end
	checkPlaygroundRest(w2, bars2)
	World.destroy(w2)
end)

T.test('WorldObject playground flow settles under tick with frame delta', function()
	local w = TLP2D.WorldObject.new()
	w:setFixedStep(1 / 60, 8)
	w:setGravity(0, HIGH_GRAVITY)
	w:setBoundary(-HWZ, -HWZ, HWZ, HWZ)
	local top = w:newStaticBody()
	top:setPosition(0, HWZ * 0.75); top:setShapeRectangle(HWZ * 1.5, HWZ * 0.1)
	local right = w:newStaticBody()
	right:setPosition(HWZ * 0.6, 0); right:setShapeRectangle(HWZ * 0.75, HWZ * 0.05); right:setRotation(math.pi / -8)
	local left = w:newStaticBody()
	left:setPosition(HWZ * -0.4, HWZ * -0.6); left:setShapeRectangle(HWZ * 1.25, HWZ * 0.05); left:setRotation(math.pi / 8)
	local bars = {}
	for i = 1, 4 do
		local body = w:newDynamicBody()
		body:setPosition(0, BAR_Y[i])
		body:setShapeRectangle(BAR_WIDTHS[i], 100)
		body:setMaterial('Wood')
		bars[i] = body
	end
	for frame = 1, 900 do
		w:tick(1 / 60)
	end
	for i = 1, 4 do
		T.assertEqual(bars[i]:isAwake(), false, 'OO bar ' .. i .. ' should be asleep')
		local x, y = bars[i]:getPosition()
		near(y, REST_Y[i], 0.2, 'OO bar ' .. i .. ' resting height')
		T.assertTrue(math.abs(x) < 20, 'OO bar ' .. i .. ' horizontal drift too large')
	end
	local worldID = w:getID()
	local floorContact = findContact(worldID, top:getID(), bars[1]:getID())
	T.assertNotNil(floorContact)
	T.assertEqual(floorContact.pointCount, 2)
	w:delete()
end)

return true
