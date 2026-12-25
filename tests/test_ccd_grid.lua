-- v0.14.0 regression: rotated CCD square on a Grid corner must not wedge with growing speed.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material

local function setup(w)
	M.reset(false)
	M.register('GridCcdStatic', 1, 0, 0.6, 0.5, M.FrictionCombine.Average, 0, 0)
	M.register('GridCcdBody', 1, 0, 0.6, 0.5, M.FrictionCombine.Average, 0, 0)
	W.setFixedStep(w, nil)
	W.setGravity(w, 0, -9.81)
	W.setSleepingEnabled(w, false)
end

local function addGrid(w, cells, rows, cols)
	local b = W.createStaticBody(w)
	local c = W.createCollider(w)
	W.setColliderShapeGrid(w, c, 2, 2, rows, cols, cells)
	W.setColliderMaterial(w, c, 'GridCcdStatic')
	W.setColliderBody(w, c, b)
	return c, b
end

T.suite('Grid corner CCD regression')
T.test('45-degree square does not wedge with growing speed on a concave grid corner', function()
	local w = W.create()
	setup(w)
	addGrid(w, { true, false, true, true }, 2, 2)
	-- Floor catches the box if it rolls off the single pillar corner.
	local fb = W.createStaticBody(w)
	W.setBodyPosition(w, fb, 0, -6)
	local fc = W.createCollider(w)
	W.setColliderShapeRectangle(w, fc, 40, 1)
	W.setColliderMaterial(w, fc, 'GridCcdStatic')
	W.setColliderBody(w, fc, fb)
	local b = W.createDynamicBody(w)
	W.setBodyPosition(w, b, 0, 4)
	W.setBodyRotation(w, b, math.pi / 4)
	local c = W.createCollider(w)
	W.setColliderShapeRectangle(w, c, 1, 1)
	W.setColliderMaterial(w, c, 'GridCcdBody')
	W.setColliderBody(w, c, b)
	W.setBodyCCD(w, b, true)
	local peakSpeed, stuckSteps, maxStuckSteps = 0, 0, 0
	local prevX, prevY = W.getBodyPosition(w, b)
	for _ = 1, 900 do
		W.step(w, 1 / 60)
		local x, y = W.getBodyPosition(w, b)
		local vx, vy = W.getBodyVelocity(w, b)
		local speed = math.sqrt(vx * vx + vy * vy)
		if speed > peakSpeed then peakSpeed = speed end
		local moved = math.sqrt((x - prevX) * (x - prevX) + (y - prevY) * (y - prevY))
		if speed > 1 and moved < 1e-4 then
			stuckSteps = stuckSteps + 1
			if stuckSteps > maxStuckSteps then maxStuckSteps = stuckSteps end
		else
			stuckSteps = 0
		end
		prevX, prevY = x, y
		T.assertTrue(x == x and y == y and speed == speed and speed < 80, 'finite bounded state at step ' .. tostring(_))
	end
	local x, y = W.getBodyPosition(w, b)
	T.assertTrue(x > -10 and x < 10 and y > -7 and y < 8, 'box stays in the catch area')
	T.assertTrue(maxStuckSteps < 20, 'box was not held in place with growing speed for long, got ' .. tostring(maxStuckSteps))
	T.assertTrue(peakSpeed < 60, 'peak speed remains physical, got ' .. tostring(peakSpeed))
	local vx, vy = W.getBodyVelocity(w, b)
	T.assertTrue(math.sqrt(vx * vx + vy * vy) < 1.5, 'box comes to rest after landing, speed=' .. tostring(math.sqrt(vx * vx + vy * vy)))
	W.destroy(w)
end)

T.test('CCD square still stops at a flat Grid top surface', function()
	local w = W.create()
	setup(w)
	addGrid(w, { true, true, true, true }, 2, 2)
	local b = W.createDynamicBody(w)
	W.setBodyPosition(w, b, 0, 6)
	W.setBodyRotation(w, b, math.pi / 4)
	local c = W.createCollider(w)
	W.setColliderShapeRectangle(w, c, 1, 1)
	W.setColliderMaterial(w, c, 'GridCcdBody')
	W.setColliderBody(w, c, b)
	W.setBodyCCD(w, b, true)
	W.setBodyVelocity(w, b, 0, -20)
	for _ = 1, 300 do W.step(w, 1 / 60) end
	local x, y = W.getBodyPosition(w, b)
	local vx, vy = W.getBodyVelocity(w, b)
	T.assertTrue(y > 1.3 and y < 3.5, 'rotated box rests on grid top, y=' .. tostring(y))
	T.assertTrue(math.abs(vx) + math.abs(vy) < 1.5, 'rotated box slows to rest on grid')
	W.destroy(w)
end)

T.test('high-speed box does not tunnel through a thin solid Grid row with CCD', function()
	local w = W.create()
	setup(w)
	local gridBody = W.createStaticBody(w)
	W.setBodyPosition(w, gridBody, 0, -2)
	local gc = W.createCollider(w)
	W.setColliderShapeGrid(w, gc, 4, 0.4, 1, 4, { true, true, true, true })
	W.setColliderMaterial(w, gc, 'GridCcdStatic')
	W.setColliderBody(w, gc, gridBody)
	local b = W.createDynamicBody(w)
	W.setBodyPosition(w, b, 0, 5)
	local c = W.createCollider(w)
	W.setColliderShapeRectangle(w, c, 0.8, 0.8)
	W.setColliderMaterial(w, c, 'GridCcdBody')
	W.setColliderBody(w, c, b)
	W.setBodyCCD(w, b, true)
	W.setBodyVelocity(w, b, 0, -80)
	W.step(w, 1 / 60)
	local x, y = W.getBodyPosition(w, b)
	T.assertTrue(y > -1.6, 'CCD stops fast box above thin grid, y=' .. tostring(y))
	W.destroy(w)
end)
