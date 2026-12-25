-- Hybrid broadphase: DynAABBTree + SpatialHashMap cooperation and selectable backends.

local T = ...

local W = TLP2D.World
local Material = TLP2D.Material
local MODES = { 'hybrid', 'hash', 'tree' }

local function addBody(w, bodyType, x, y)
	local id
	if bodyType == 'static' then
		id = W.createStaticBody(w)
	elseif bodyType == 'kinematic' then
		id = W.createKinematicBody(w)
	else
		id = W.createDynamicBody(w)
	end
	W.setBodyPosition(w, id, x, y)
	return id
end

local function addBox(w, bodyType, x, y, width, height, material, vx, vy)
	local id = addBody(w, bodyType, x, y)
	W.setBodyShapeRectangle(w, id, width, height)
	W.setBodyMaterial(w, id, material or 'Wood')
	if vx or vy then W.setBodyVelocity(w, id, vx or 0, vy or 0) end
	return id
end

local function addCircle(w, bodyType, x, y, radius, material, vx, vy)
	local id = addBody(w, bodyType, x, y)
	W.setBodyShapeCircle(w, id, radius)
	W.setBodyMaterial(w, id, material or 'Rubber')
	if vx or vy then W.setBodyVelocity(w, id, vx or 0, vy or 0) end
	return id
end

local function newWorld(mode, options, sleepingEnabled)
	Material.reset(false)
	local w = W.create(options or { gridSize = 10 })
	if mode then W.setBroadphase(w, mode) end
	W.setSleepingEnabled(w, sleepingEnabled == true)
	return w
end

local function bodyCount(w)
	local count = 0
	for _ in W.iterateBodyIDs(w) do count = count + 1 end
	return count
end

T.suite('Broadphase modes')
T.test('default mode is hybrid and mode selection validates input', function()
	local w = newWorld(nil)
	T.assertEqual(W.getBroadphase(w), 'hybrid')
	for _, mode in ipairs(MODES) do
		W.setBroadphase(w, mode)
		T.assertEqual(W.getBroadphase(w), mode)
	end
	for _, bad in ipairs({ 'x', '', 'HASH', false, 0, 2, {} }) do
		T.assertError(function() W.setBroadphase(w, bad) end, "'mode'")
	end
	T.assertError(function() W.setBroadphase(w, nil) end, "'mode'")
	T.assertEqual(W.getBroadphase(w), 'tree', 'rejected mode changes leave the mode unchanged')
	T.assertError(function() W.setBroadphase(w + 9999, 'hash') end, 'world')
	W.destroy(w)
end)

T.test('a falling box collides with the static floor in every backend', function()
	for _, mode in ipairs(MODES) do
		local w = newWorld(mode)
		addBox(w, 'static', 0, 0, 40, 2, 'Steel')
		local box = addBox(w, 'dynamic', 0, 8, 2, 2, 'Wood')
		W.setGravity(w, 0, -10)
		for _ = 1, 180 do W.step(w, 1 / 60) end
		local x, y = W.getBodyPosition(w, box)
		local vx, vy = W.getBodyVelocity(w, box)
		T.assertNear(x, 0, 0.05, mode .. ': box stays centered on the floor')
		T.assertBetween(y, 1.98, 2.05, mode .. ': box rests on the floor')
		T.assertTrue(math.abs(vx) < 0.05 and math.abs(vy) < 0.05, mode .. ': box comes to rest')
		T.assertTrue(W.getContactCount(w) >= 1, mode .. ': floor contact is reported')
		W.destroy(w)
	end
end)

T.test('hybrid, hash and tree broadphases produce equivalent physics', function()
	local results = {}
	for _, mode in ipairs(MODES) do
		local w = newWorld(mode)
		addBox(w, 'static', 0, 0, 40, 2, 'Steel')
		addBox(w, 'dynamic', 0, 2.1, 2.2, 2.2, 'Wood')
		addBox(w, 'dynamic', 0, 4.35, 2.2, 2.2, 'Wood')
		addCircle(w, 'dynamic', 3.5, 7, 0.75, 'Rubber')
		local slider = addBox(w, 'dynamic', -6, 1.2, 1.2, 1.2, 'Plastic')
		W.setBodyVelocity(w, slider, 3, 0)
		local kin = addBox(w, 'kinematic', 8, 3, 2, 2, 'Steel')
		W.setBodyVelocity(w, kin, 0, -2)
		W.setGravity(w, 0, -10)
		for _ = 1, 150 do W.step(w, 1 / 60) end
		local state = { contacts = W.getContactCount(w) }
		for id = 1, 6 do
			local x, y = W.getBodyPosition(w, id)
			local vx, vy = W.getBodyVelocity(w, id)
			local rot = W.getBodyRotation(w, id)
			state[#state + 1] = { x = x, y = y, vx = vx, vy = vy, rot = rot }
		end
		results[mode] = state
		-- Exercise sleeping in each backend too: the stack must settle and sleep.
		T.assertTrue(W.getContactCount(w) >= 3, mode .. ': stack and floor contacts exist')
		W.setSleepingEnabled(w, true)
		for _ = 1, 360 do W.step(w, 1 / 60) end
		T.assertFalse(W.isBodyAwake(w, 2), mode .. ': lower box falls asleep')
		T.assertFalse(W.isBodyAwake(w, 3), mode .. ': upper box falls asleep')
		W.destroy(w)
	end
	for _, mode in ipairs({ 'hash', 'tree' }) do
		local a = results.hybrid
		local b = results[mode]
		T.assertEqual(#a, 6)
		T.assertEqual(a.contacts, b.contacts, mode .. ': same active contact count as hybrid')
		for i = 1, 6 do
			T.assertNear(a[i].x, b[i].x, 1e-9, mode .. ': x matches hybrid for body ' .. i)
			T.assertNear(a[i].y, b[i].y, 1e-9, mode .. ': y matches hybrid for body ' .. i)
			T.assertNear(a[i].vx, b[i].vx, 1e-9, mode .. ': vx matches hybrid for body ' .. i)
			T.assertNear(a[i].vy, b[i].vy, 1e-9, mode .. ': vy matches hybrid for body ' .. i)
			T.assertNear(a[i].rot, b[i].rot, 1e-9, mode .. ': rotation matches hybrid for body ' .. i)
		end
	end
end)

T.test('switching modes re-buckets bodies and preserves live contacts', function()
	local w = newWorld('hybrid')
	addBox(w, 'static', 0, 0, 30, 2, 'Steel')
	local box = addBox(w, 'dynamic', 0, 3, 2, 2, 'Wood')
	W.setGravity(w, 0, -10)
	for _ = 1, 120 do W.step(w, 1 / 60) end
	local contactsBefore = W.getContactCount(w)
	T.assertTrue(contactsBefore >= 1)
	local snapshot = W.getContacts(w)[1]
	T.assertNear(snapshot.normalY, 1, 1e-6)
	T.assertEqual(snapshot.pointCount, 2)
	for _, mode in ipairs({ 'tree', 'hash', 'hybrid', 'tree', 'hash' }) do
		W.setBroadphase(w, mode)
		T.assertEqual(W.getBroadphase(w), mode)
		T.assertEqual(W.getContactCount(w), contactsBefore, mode .. ': cached contacts survive the switch')
		local after = W.getContacts(w)[1]
		T.assertEqual(after.pointCount, snapshot.pointCount)
		for p = 1, 2 do
			T.assertEqual(after.points[p].featureID, snapshot.points[p].featureID, mode .. ': feature IDs survive the switch')
			T.assertTrue(after.points[p].normalImpulse > 0, mode .. ': warm-start impulses survive the switch')
		end
		for _ = 1, 20 do W.step(w, 1 / 60) end
		T.assertEqual(W.getContactCount(w), contactsBefore, mode .. ': contact stays active after switching')
		local _, y = W.getBodyPosition(w, box)
		T.assertBetween(y, 1.98, 2.05, mode .. ': box stays supported after switching')
	end
	W.destroy(w)
end)

T.test('switching modes does not wake sleeping bodies or alter their contacts', function()
	local w = newWorld('hybrid', nil, true)
	addBox(w, 'static', 0, 0, 30, 2, 'Steel')
	local box = addBox(w, 'dynamic', 0, 2.1, 2, 2, 'Wood')
	W.setGravity(w, 0, -10)
	for _ = 1, 240 do W.step(w, 1 / 60) end
	T.assertFalse(W.isBodyAwake(w, box), 'box sleeps before mode switching')
	local _, yBefore = W.getBodyPosition(w, box)
	local contactsBefore = W.getContactCount(w)
	T.assertTrue(contactsBefore >= 1)
	for _, mode in ipairs({ 'tree', 'hash', 'hybrid' }) do
		W.setBroadphase(w, mode)
		T.assertFalse(W.isBodyAwake(w, box), mode .. ': mode switch must not wake the sleeping body')
		for _ = 1, 10 do W.step(w, 1 / 60) end
		T.assertFalse(W.isBodyAwake(w, box), mode .. ': body stays asleep')
		T.assertEqual(W.getContactCount(w), contactsBefore, mode .. ': sleeping contact is retained')
		local _, y = W.getBodyPosition(w, box)
		T.assertEqual(y, yBefore, mode .. ': sleeping body does not move')
	end
	W.destroy(w)
end)

T.test('moving kinematic bodies push dynamic bodies in every backend', function()
	for _, mode in ipairs(MODES) do
		local w = newWorld(mode, { gridSize = 5 })
		local kin = addBox(w, 'kinematic', 0, 0, 2, 2, 'Steel')
		W.setBodyVelocity(w, kin, 6, 0)
		local ball = addCircle(w, 'dynamic', 2, 0, 0.5, 'Rubber')
		W.setGravity(w, 0, 0)
		for _ = 1, 40 do W.step(w, 1 / 60) end
		local bx = W.getBodyPosition(w, ball)
		local vx = W.getBodyVelocity(w, ball)
		T.assertTrue(bx > 2.2, mode .. ': circle is pushed by the kinematic box, x=' .. tostring(bx))
		T.assertTrue(vx > 0.5, mode .. ': circle receives velocity from the kinematic box, vx=' .. tostring(vx))
		W.destroy(w)
	end
end)

T.test('moving kinematic bodies wake sleeping dynamic bodies in every backend', function()
	for _, mode in ipairs(MODES) do
		local w = newWorld(mode, nil, true)
		addBox(w, 'static', 0, 0, 30, 2, 'Steel')
		local box = addBox(w, 'dynamic', 0, 2.1, 2, 2, 'Wood')
		W.setGravity(w, 0, -10)
		for _ = 1, 240 do W.step(w, 1 / 60) end
		T.assertFalse(W.isBodyAwake(w, box), mode .. ': box sleeps before impact')
		local kin = addBox(w, 'kinematic', 3, 2, 2, 2, 'Steel')
		W.setBodyVelocity(w, kin, -4, 0)
		local woke = false
		for _ = 1, 80 do
			W.step(w, 1 / 60)
			if W.isBodyAwake(w, box) then woke = true end
		end
		local x = W.getBodyPosition(w, box)
		T.assertTrue(x < -0.1, mode .. ': sleeping box is pushed by the kinematic body, x=' .. tostring(x))
		T.assertTrue(woke, mode .. ': impact wakes the sleeping box at some point')
		W.destroy(w)
	end
end)

T.test('deserialize restores source broadphase, grid and maximumCells by default', function()
	local src = newWorld('hash')
	addBox(src, 'static', 0, 0, 40, 2, 'Steel')
	addBox(src, 'dynamic', 0, 2.1, 2, 2, 'Wood')
	addBox(src, 'dynamic', 0, 4.3, 2, 2, 'Wood')
	W.setGravity(src, 0, -10)
	for _ = 1, 90 do W.step(src, 1 / 60) end
	local buffer = W.serialize(src)
	for _, mode in ipairs(MODES) do
		local target = W.create({ gridSize = 7, maximumCells = 33 })
		W.setBroadphase(target, mode)
		local dummyIDs = {}
		for i = 1, 4 do
			dummyIDs[i] = addCircle(target, 'dynamic', 0, i, 1, 'Rubber')
		end
		W.deserialize(target, buffer)
		T.assertEqual(W.getBroadphase(target), W.getBroadphase(src))
		T.assertEqual(W.getGridSize(target), W.getGridSize(src))
		T.assertEqual(W.getSpatialHashMapMaximumCells(target), W.getSpatialHashMapMaximumCells(src))
		T.assertEqual(bodyCount(target), 3)
		T.assertFalse(W.hasBody(target, dummyIDs[4]), 'extra old target body 4 is removed')
		T.assertEqual(W.getBodyShape(target, 1), TLP2D.Shape.Type.Rectangle, 'restored body 1 replaces the old dummy')
		T.assertTrue(W.hasBody(target, 1), 'restored IDs reuse the ID space')
		T.assertEqual(W.getContactCount(target), 0, 'deserialized bodies start without contacts')
		T.assertEqual(W.getSolverIterations(target), W.getSolverIterations(src))
		W.setGravity(target, 0, -10)
		for _ = 1, 60 do
			W.step(src, 1 / 60)
			W.step(target, 1 / 60)
		end
		local _, y = W.getBodyPosition(target, 3)
		T.assertBetween(y, 3.9, 4.1, mode .. ': restored stack stays supported')
		T.assertTrue(W.getContactCount(target) >= 2, mode .. ': restored world generates contacts')
		for id = 1, 3 do
			local sx, sy = W.getBodyPosition(src, id)
			local tx, ty = W.getBodyPosition(target, id)
			T.assertNear(tx, sx, 0.01, mode .. ': restored body x matches source body ' .. id)
			T.assertNear(ty, sy, 0.01, mode .. ': restored body y matches source body ' .. id)
		end
		W.destroy(target)
	end
	W.destroy(src)
end)

T.test('clearBodies and destroyBody recycle broadphase elements safely in every backend', function()
	for _, mode in ipairs(MODES) do
		local w = newWorld(mode)
		W.setGravity(w, 0, -10)
		addBox(w, 'static', 0, 0, 30, 2, 'Steel')
		local box = addBox(w, 'dynamic', 0, 6, 2, 2, 'Wood')
		for _ = 1, 120 do W.step(w, 1 / 60) end
		T.assertTrue(W.getContactCount(w) >= 1, mode .. ': initial floor contact')
		W.clearBodies(w)
		T.assertEqual(bodyCount(w), 0)
		T.assertEqual(W.getContactCount(w), 0)
		addBox(w, 'static', 0, 0, 30, 2, 'Steel')
		local box2 = addBox(w, 'dynamic', 0, 6, 2, 2, 'Wood')
		T.assertTrue(box2 > box, mode .. ': body IDs remain monotonic after clearBodies')
		for _ = 1, 120 do W.step(w, 1 / 60) end
		local _, y = W.getBodyPosition(w, box2)
		T.assertBetween(y, 1.98, 2.05, mode .. ': new box collides after clearBodies')
		T.assertTrue(W.getContactCount(w) >= 1, mode .. ': contact exists after clearBodies')
		W.destroyBody(w, box2)
		T.assertEqual(bodyCount(w), 1)
		T.assertEqual(W.getContactCount(w), 0, mode .. ': removing a body drops its contacts')
		local box3 = addBox(w, 'dynamic', 2, 6, 2, 2, 'Wood')
		T.assertTrue(box3 > box2, mode .. ': body IDs remain monotonic after destroyBody')
		for _ = 1, 120 do W.step(w, 1 / 60) end
		local _, y3 = W.getBodyPosition(w, box3)
		T.assertBetween(y3, 1.98, 2.05, mode .. ': recreated box collides')
		W.destroy(w)
	end
end)

T.test('multiple worlds can run different broadphase modes independently', function()
	local worlds = {}
	for i, mode in ipairs(MODES) do
		local w = newWorld(mode, { gridSize = 8, maximumCells = 500 })
		addBox(w, 'static', 0, 0, 20, 2, 'Steel')
		addBox(w, 'dynamic', i - 2, 5, 1, 1, 'Plastic')
		W.setGravity(w, 0, -10)
		worlds[i] = w
	end
	for _ = 1, 120 do
		for i = 1, 3 do W.step(worlds[i], 1 / 60) end
	end
	for i, mode in ipairs(MODES) do
		local w = worlds[i]
		T.assertEqual(W.getBroadphase(w), mode)
		T.assertEqual(W.getGridSize(w), 8)
		T.assertEqual(W.getSpatialHashMapMaximumCells(w), 500)
		T.assertEqual(bodyCount(w), 2)
		T.assertTrue(W.getContactCount(w) >= 1, mode .. ': independent world collides')
		W.destroy(w)
	end
end)
