-- Built-in scenes.
local Presets = {}
Presets.Stack = {
	name = "Stack",
	description = "Five boxes resting on a static floor.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		for i = 1, 5 do
			local box = app:makeBody(T.Body.Type.Dynamic, 0, 2 + (i - 1) * 2.0, 0)
			app:attachCollider(box, T.Shape.Type.Rectangle, { 2, 2 }, "Wood", 0, 0, 0, nil)
		end
	end,
}
Presets.Pyramid = {
	name = "Pyramid",
	description = "Fifteen boxes stacked into a five-row pyramid.",
	camera = { x = 0, y = 5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 2 }, "Stone", 0, 0, 0, "World")
		for row = 0, 4 do
			local count = 5 - row
			local size = 1.4
			local spacing = 1.45
			local startX = -((count - 1) * spacing) * 0.5
			for col = 0, count - 1 do
				local box = app:makeBody(T.Body.Type.Dynamic, startX + col * spacing, 1 + size * 0.5 + row * spacing, 0)
				app:attachCollider(box, T.Shape.Type.Rectangle, { size, size }, col % 2 == 0 and "Wood" or "Plastic", 0, 0, 0, nil)
			end
		end
	end,
}
Presets.Pile = {
	name = "Pile",
	description = "Mixed circles and boxes falling over ramps inside a boundary.",
	camera = { x = 0, y = 2, zoom = 34 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 8192, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -8, 12, 16 } },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, -7, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 2 }, "Stone", 0, 0, 0, "World")
		local ramp1 = app:makeBody(T.Body.Type.Static, -2, 1, 0.22)
		app:attachCollider(ramp1, T.Shape.Type.Rectangle, { 9, 0.8 }, "Stone", 0, 0, 0, "World")
		local ramp2 = app:makeBody(T.Body.Type.Static, 5, 3, -0.15)
		app:attachCollider(ramp2, T.Shape.Type.Rectangle, { 5, 0.8 }, "Stone", 0, 0, 0, "World")
		local circles = {
			{ -5, 10, 0.9, "Rubber" }, { -2.5, 12, 0.6, "Glass" }, { 0, 9, 0.75, "Rubber" },
			{ 2, 13, 0.55, "Ice" }, { 5, 10, 0.85, "Glass" }, { -6, 14, 0.65, "Plastic" },
		}
		for i = 1, #circles do
			local c = circles[i]
			local body = app:makeBody(T.Body.Type.Dynamic, c[1], c[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, c[3], c[4], 0, 0, 0, nil)
		end
		local boxes = {
			{ -3, 14, 1.6, 1.0, "Wood", 0.1 }, { 1, 16, 1.2, 1.2, "Plastic", -0.2 },
			{ 3.5, 15, 1.4, 0.9, "Wood", 0.3 }, { -1, 11, 1.0, 1.0, "Stone", 0.0 },
		}
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[6])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[4] }, b[5], 0, 0, 0, nil)
		end
	end,
}
Presets.Bounce = {
	name = "Bounce",
	description = "High-restitution balls and boxes bouncing inside walls.",
	camera = { x = 0, y = 7, zoom = 32 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -3, 12, 18 }, restitutionThreshold = 0.5 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 18, 2 }, "Stone", 0, 0, 0, "World")
		local leftWall = app:makeBody(T.Body.Type.Static, -9, 8, 0)
		app:attachCollider(leftWall, T.Shape.Type.Rectangle, { 1, 16 }, "Stone", 0, 0, 0, "World")
		local rightWall = app:makeBody(T.Body.Type.Static, 9, 8, 0)
		app:attachCollider(rightWall, T.Shape.Type.Rectangle, { 1, 16 }, "Stone", 0, 0, 0, "World")
		local balls = {
			{ -5, 6, 0.75 }, { -2, 9.5, 0.65 }, { 1, 12, 0.85 }, { 4.5, 7.5, 0.7 }, { 6.5, 13, 0.55 },
		}
		for i = 1, #balls do
			local b = balls[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, b[3], "Bouncy", 0, 0, 0, nil)
		end
		local boxes = { { -6, 12, 1.2, "Rubber", 0.2 }, { 3, 10, 1.3, "Bouncy", -0.1 }, { 0, 15, 1.1, "Rubber", 0.4 } }
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[5])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[3] }, b[4], 0, 0, 0, nil)
		end
	end,
}
Presets.Joints = {
	name = "Joints",
	description = "Distance, revolute motor, prismatic slider and weld joints.",
	camera = { x = 0, y = 4.8, zoom = 38 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		local ceiling = app:makeBody(T.Body.Type.Static, 0, 8.5, 0)
		app:attachCollider(ceiling, T.Shape.Type.Rectangle, { 16, 0.5 }, "Stone", 0, 0, 0, "World")
		local bob = app:makeBody(T.Body.Type.Dynamic, -5, 6.5, 0)
		app:attachCollider(bob, T.Shape.Type.Circle, 0.6, "Rubber", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Distance, nil, bob, { anchor1X = -5, anchor1Y = 8.25, anchor2X = -5, anchor2Y = 6.5, length = 1.75 })
		local wheel = app:makeBody(T.Body.Type.Dynamic, -1.5, 5.2, 0)
		app:attachCollider(wheel, T.Shape.Type.Rectangle, { 1.6, 0.45 }, "Wood", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Revolute, nil, wheel, { anchor1X = -1.5, anchor1Y = 5.2, anchor2X = -1.5, anchor2Y = 5.2, enableMotor = true, motorSpeed = 2, maxMotorTorque = 25 })
		local slider = app:makeBody(T.Body.Type.Dynamic, 2, 5.5, 0)
		app:attachCollider(slider, T.Shape.Type.Rectangle, { 0.9, 0.9 }, "Plastic", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Prismatic, nil, slider, { anchor1X = 2, anchor1Y = 5.5, anchor2X = 2, anchor2Y = 5.5, axisX = 1, axisY = 0, enableLimit = true, lowerTranslation = -2, upperTranslation = 2, enableMotor = true, motorSpeed = 0.8, maxMotorForce = 25 })
		local weldA = app:makeBody(T.Body.Type.Dynamic, 5.2, 6.5, 0)
		app:attachCollider(weldA, T.Shape.Type.Rectangle, { 1, 1 }, "Wood", 0, 0, 0, nil)
		local weldB = app:makeBody(T.Body.Type.Dynamic, 6.4, 6.5, 0)
		app:attachCollider(weldB, T.Shape.Type.Rectangle, { 1, 1 }, "Plastic", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Weld, weldA, weldB, { anchor1X = 5.8, anchor1Y = 6.5, anchor2X = 5.8, anchor2Y = 6.5 })
	end,
}
Presets.Sensors = {
	name = "Sensors",
	description = "Triggers with layer masks detect falling Player and Enemy bodies.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		local floorCol = app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		-- Trigger masks include only Player (bit 4) or Enemy (bit 8).
		local sensor = app:attachTrigger(floor, T.Shape.Type.Rectangle, { 12, 3 }, 0, 4.5, 0, "Sensor")
		W.setTriggerLayerMask(w, sensor, 4 + 8)
		local playerZone = app:attachTrigger(floor, T.Shape.Type.Rectangle, { 4, 2 }, -6, 3, 0, "Trigger")
		W.setTriggerLayerMask(w, playerZone, 4)
		local playerMask = 2 + 4
		local enemyMask = 2 + 8
		local function setMaskFor(id, mask)
			W.setColliderLayerMask(w, id, mask)
		end
		local box = app:makeBody(T.Body.Type.Dynamic, 0, 8, 0)
		local boxCol = app:attachCollider(box, T.Shape.Type.Rectangle, { 1.6, 1.6 }, "Wood", 0, 0, 0, "Player")
		setMaskFor(boxCol, playerMask)
		local circle = app:makeBody(T.Body.Type.Dynamic, 4, 10, 0)
		local circleCol = app:attachCollider(circle, T.Shape.Type.Circle, 0.8, "Rubber", 0, 0, 0, "Enemy")
		setMaskFor(circleCol, enemyMask)
		local box2 = app:makeBody(T.Body.Type.Dynamic, -6, 7, 0)
		local box2Col = app:attachCollider(box2, T.Shape.Type.Rectangle, { 1.2, 1.2 }, "Plastic", 0, 0, 0, "Player")
		setMaskFor(box2Col, playerMask)
		-- Layer field display uses exact layer masks; this collider shows World (bit 2).
		local _ = floorCol
	end,
}
Presets.CCD = {
	name = "CCD",
	description = "Fast projectiles: CCD enabled on the left, disabled on the right.",
	camera = { x = 0, y = 7.5, zoom = 32 },
	settings = { gravityX = 0, gravityY = 0, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, fixedStep = 1 / 60, maxSubSteps = 8, sleepingEnabled = false, boundary = { -12, -2, 12, 17 } },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 0.5 }, "Stone", 0, 0, 0, "World")
		local divider = app:makeBody(T.Body.Type.Static, 0, 7, 0)
		app:attachCollider(divider, T.Shape.Type.Rectangle, { 0.3, 10 }, "Stone", 0, 0, 0, "World")
		local left = app:makeBody(T.Body.Type.Dynamic, -4, 14, 0)
		app:attachCollider(left, T.Shape.Type.Circle, 0.2, "Lead", 0, 0, 0, nil)
		W.setBodyCCD(w, left, true)
		W.setBodyVelocity(w, left, 0, -60)
		local right = app:makeBody(T.Body.Type.Dynamic, 4, 14, 0)
		app:attachCollider(right, T.Shape.Type.Circle, 0.2, "Lead", 0, 0, 0, nil)
		W.setBodyVelocity(w, right, 0, -60)
	end,
}
Presets.Grid = {
	name = "Grid",
	description = "A solid-cell grid platform with holes and falling shapes.",
	camera = { x = 0, y = 6.5, zoom = 38 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 36, 2 }, "Stone", 0, 0, 0, "World")
		local platform = app:makeBody(T.Body.Type.Static, 0, 5, 0)
		app:attachCollider(platform, T.Shape.Type.Grid, { width = 12, height = 6, rows = 3, cols = 6, cells = {
			true, true, false, true, true, false,
			true, false, false, true, false, true,
			true, true, true, true, true, true,
		} }, "Stone", 0, 0, 0, "World")
		local circles = {
			{ -4, 11, 0.5, "Rubber" }, { -1, 12.5, 0.4, "Wood" }, { 2, 11.5, 0.55, "Plastic" }, { 4, 13.5, 0.45, "Glass" },
		}
		for i = 1, #circles do
			local c = circles[i]
			local body = app:makeBody(T.Body.Type.Dynamic, c[1], c[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, c[3], c[4], 0, 0, 0, nil)
		end
		local boxes = {
			{ -3, 14.5, 1.0, 1.0, "Wood", 0.1 }, { 1, 15, 1.1, 1.1, "Stone", -0.2 }, { 3.5, 16, 0.8, 0.8, "Plastic", 0.25 },
		}
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[6])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[4] }, b[5], 0, 0, 0, nil)
		end
	end,
}
Presets.Raycast = {
	name = "Raycast",
	description = "Raycast sensors: a kinematic probe sweeps rays across obstacles, a grid and a trigger.",
	camera = { x = 0, y = 5.5, zoom = 38 },
	mounts = { "ray_sensors" },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4, fixedStep = 1 / 60, maxSubSteps = 8, sleepingEnabled = true, boundary = { -14, -2, 14, 13 } },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 36, 2 }, "Stone", 0, 0, 0, "World")
		local pillar = app:makeBody(T.Body.Type.Static, -5, 3.6, 0)
		app:attachCollider(pillar, T.Shape.Type.Circle, 1.2, "Stone", 0, 0, 0, "World")
		local tilted = app:makeBody(T.Body.Type.Static, 0, 3.2, 0.22)
		app:attachCollider(tilted, T.Shape.Type.Rectangle, { 3.6, 1.3 }, "Stone", 0, 0, 0, "World")
		local grid = app:makeBody(T.Body.Type.Static, 6, 4.5, 0)
		app:attachCollider(grid, T.Shape.Type.Grid, { width = 5, height = 3, rows = 3, cols = 5, cells = {
			true, false, true, true, false,
			true, true, true, false, true,
			true, true, true, true, true,
		} }, "Stone", 0, 0, 0, "World")
		local probe = app:makeBody(T.Body.Type.Kinematic, -8, 7, 0)
		app:attachCollider(probe, T.Shape.Type.Circle, 0.35, "Rubber", 0, 0, 0, "Default")
		local target = app:makeBody(T.Body.Type.Dynamic, 9.5, 3, 0)
		app:attachCollider(target, T.Shape.Type.Circle, 0.5, "Bouncy", 0, 0, 0, "Default")
		local sensorBody = app:makeBody(T.Body.Type.Static, 8, 7.5, 0)
		app:attachTrigger(sensorBody, T.Shape.Type.Rectangle, { 3, 2.4 }, 0, 0, 0, "Trigger")
	end,
}
Presets.Performance = {
	name = "Performance",
	description = "240 dynamic circles and boxes rolling over a dense field of 10,000 static bodies.",
	camera = { x = 0, y = 6, zoom = 30 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 8192, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4, subSteps = 1, fixedStep = 1 / 60, maxSubSteps = 4, sleepingEnabled = true, quietEvents = true },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local size = 0.48
		for row = 0, 99 do
			local y = -row * 0.5
			for col = 0, 99 do
				local x = (col - 49.5) * 0.5
				local body = app:makeBody(T.Body.Type.Static, x, y, 0)
				app:attachCollider(body, T.Shape.Type.Rectangle, { size, size }, "Stone", 0, 0, 0, "World")
			end
		end
		local circleMaterials = { "Rubber", "Glass", "Bouncy", "Wood" }
		for row = 0, 11 do
			for col = 0, 9 do
				local i = row * 10 + col + 1
				local x = -10 + col * 0.95
				local y = 2 + row * 0.9
				local radius = 0.3 + (row % 3) * 0.03
				local body = app:makeBody(T.Body.Type.Dynamic, x, y, 0)
				app:attachCollider(body, T.Shape.Type.Circle, radius, circleMaterials[(row + col) % #circleMaterials + 1], 0, 0, 0, nil)
				W.setBodyVelocity(w, body, ((i % 7) - 3) * 0.25, 0)
				W.setBodyAngularVelocity(w, body, ((i % 5) - 2) * 0.3)
			end
		end
		local boxMaterials = { "Wood", "Plastic", "Bouncy", "Stone" }
		for row = 0, 9 do
			for col = 0, 11 do
				local i = row * 12 + col + 1
				local x = 1 + col * 0.95
				local y = 2 + row * 0.95
				local boxSize = 0.55 + ((row + col) % 3) * 0.08
				local body = app:makeBody(T.Body.Type.Dynamic, x, y, ((i % 5) - 2) * 0.08)
				app:attachCollider(body, T.Shape.Type.Rectangle, { boxSize, boxSize }, boxMaterials[(row * 2 + col) % #boxMaterials + 1], 0, 0, 0, nil)
				W.setBodyVelocity(w, body, ((i % 5) - 2) * 0.2, 0)
				W.setBodyAngularVelocity(w, body, ((i % 7) - 3) * 0.2)
			end
		end
	end,
}

return Presets
