-- The isolated runner supplies BUILD and starts with a disposable save identity.
local function check()
	assert(love.filesystem.getIdentity():match("^TLP2D%-tlp%-check%-"))
	love.filesystem.setIdentity("TLP2D-render-" .. BUILD)
	require("savedir").isolated = true
	local App = require("playground")
	local Render = require("render")
	local UI = require("ui")
	local g = love.graphics
	-- The normal minimum follows desktop DPI. Force two distinct pixel sizes
	-- for this isolated test, including on 200% and higher DPI desktops.
	local mode = { resizable = true, minwidth = 1100, minheight = 680 }
	assert(love.window.updateMode(1440, 900, mode))
	local app = App.new({ disableProfile = true, engine = BUILD, engineExplicit = true })
	app.running = false
	app:storeActiveSession()
	app:draw()
	local T, w = app.T, app.worldID
	local W = T.World
	W.clearBodies(w)
	app:clearOverlaps()
	local function box(kind, x, y)
		local b = app:makeBody(kind, x, y, 0)
		return b, app:attachCollider(b, T.Shape.Type.Rectangle, { 0.84, 0.84 }, "Stone")
	end
	-- Both sides of the static span have overlapping foreground/background
	-- geometry. The cache must never sort the entire scene by body type.
	local back = box(T.Body.Type.Kinematic, -1.3, 0)
	local body, collider
	for i = 1, 400 do
		local b, c = box(T.Body.Type.Static, (i - 1) % 20 - 9.5, math.floor((i - 1) / 20) - 9.5)
		if i == 211 then body, collider = b, c end
	end
	local front = box(T.Body.Type.Dynamic, 1.1, 0)
	local sensor = app:attachTrigger(back, T.Shape.Type.Circle, 1.2)
	app.camera.x, app.camera.y = 0, 0
	local v = app.layout.viewport
	app.camera.zoom = math.min(v.w, v.h) / (25 * UI.scale)
	app:refreshLists()
	app:refreshStats()

	local width, height = g.getDimensions()
	local target = g.newCanvas(width, height, { dpiscale = 1 })
	local reference = setmetatable({ colliderLayer = false, markerLayer = false }, { __index = app })
	local function render(owner, read)
		g.push("all")
		g.setCanvas(target)
		g.clear(0, 0, 0, 0)
		Render.drawViewport(owner, owner == app)
		assert(g.getCanvas() == target, "lost outer drawing target")
		g.pop()
		if read then
			local data = target:newImageData(1, 1, v.x, v.y, v.w, v.h)
			local pixels = data:getString()
			data:release()
			return pixels
		end
	end
	local cases, peak = 0, 0
	local function compare(expected, actual, label)
		assert(#expected == #actual and #actual == v.w * v.h * 4)
		if expected == actual then return end
		-- Two alpha blends can differ slightly due to 8-bit rounding.
		local maxDelta, changed = 0, 0
		for i = 1, #actual do
			local delta = math.abs(expected:byte(i) - actual:byte(i))
			if delta > maxDelta then maxDelta = delta end
			if delta > 4 then changed = changed + 1 end
		end
		peak = math.max(peak, maxDelta)
		assert(changed == 0, string.format("%s: %d channel mismatches, max %d", label, changed, maxDelta))
	end
	local function validate(label, expectedBoxes, expectedBodies, firstBoxes, firstBodies)
		local expected = render(reference, true)
		compare(expected, render(app, true), label .. " first")
		if firstBoxes then
			assert(app.renderStats.cachedColliders == firstBoxes and app.renderStats.cachedBodies == firstBodies,
				label .. " first counts " .. app.renderStats.cachedColliders .. "/" .. app.renderStats.cachedBodies)
		end
		compare(expected, render(app, true), label .. " rebuild")
		compare(expected, render(app, true), label .. " warm")
		local stats = app.renderStats
		assert(stats.collidersDrawn == reference.renderStats.collidersDrawn and stats.bodiesDrawn == reference.renderStats.bodiesDrawn)
		assert(stats.cachedColliders == expectedBoxes and stats.cachedBodies == expectedBodies,
			string.format("%s cached %d/%d out of %d/%d", label, stats.cachedColliders, stats.cachedBodies,
				stats.collidersDrawn, stats.bodiesDrawn))
		cases = cases + 1
	end

	validate("ordered", 400, 400)
	W.setBodyPosition(w, front, 3.1, 0.4)
	W.setBodyRotation(w, front, 0.55)
	validate("dynamic moved", 400, 400, 400, 400)
	W.setBodyPosition(w, body, 0.3, 0.9)
	validate("static moved", 400, 400, 0, 0)
	W.setColliderLocalPosition(w, collider, -0.25, 0.3)
	validate("offset", 400, 400)
	app:select("body", body)
	validate("selected", 400, 400)
	app:select("collider", collider)
	validate("handles", 400, 400)
	app:select(nil, nil)
	app.overlaps.trigger.test = { colliderID = collider, triggerID = sensor }
	validate("sensor", 400, 400)
	app.overlaps.trigger.test = nil
	app.camera.x, app.camera.y = 0.215, -0.3
	app.camera.zoom = app.camera.zoom * 0.94
	validate("pan and zoom", 400, 400)
	local function pan(x, y)
		local cx, cy = v.x + math.floor(v.w / 2), v.y + math.floor(v.h / 2)
		assert(app:mousepressed(cx, cy, 2))
		app:mousemoved(cx + x, cy + y, x, y)
		app:mousereleased(cx + x, cy + y, 2)
	end
	pan(7, -6)
	validate("drag", 400, 400, 400, 400)
	pan(-18, 17)
	validate("reverse drag", 400, 400, 400, 400)
	pan(0.5, 0)
	validate("fractional pan", 400, 400, 0, 0)
	-- Draw a marker straddling the viewport. A crop at capture time would
	-- leave a blank strip after dragging it into view.
	local edge = Render.screenToWorld(app, v.x - 2, v.y)
	W.setBodyPosition(w, body, edge, -4)
	validate("viewport edge", 400, 400, 0, 0)
	pan(16, 0)
	validate("exposed margin", 400, 400, 400, 400)
	local shift = math.ceil(app.camera.zoom * UI.scale * 2)
	pan(-16 - shift, 0)
	validate("one box left the view", 399, 399, 0, 0)
	pan(shift, 0)
	W.setBodyPosition(w, body, 0.3, 0.9)
	validate("return to center", 400, 400, 0, 0)
	assert(app:selectTheme("dark"))
	validate("dark", 400, 400, 0, 0)
	app.debug.aabb, app.debug.velocities = true, true
	W.setBodyVelocity(w, body, 5, 3)
	validate("debug", 400, 0)
	app.debug.aabb, app.debug.velocities = false, false
	local snapshot = W.serialize(w)
	W.setBodyRotation(w, body, 0.6)
	validate("rotation breaks span", 0, 400)
	W.setColliderShapeCircle(w, collider, 0.4)
	validate("shape changed", 0, 400)
	W.deserialize(w, snapshot)
	validate("restore", 400, 400)
	-- The same pixel bounds can still describe a different shape.
	W.setColliderShapeCircle(w, collider, 0.42)
	validate("same bounds", 0, 400)
	W.deserialize(w, snapshot)
	validate("restore matching IDs", 400, 400)
	-- Failing once per layer must leave a usable direct renderer, without
	-- retrying a failed allocation on every frame.
	Render.releaseLayers(app)
	local allocate, attempts = g.newCanvas, 0
	g.newCanvas = function()
		attempts = attempts + 1
		error("simulated allocation failure")
	end
	local ok, err = pcall(validate, "allocation failure", 0, 0)
	g.newCanvas = allocate
	assert(ok, err)
	assert(attempts == 2 and not app.markerLayer.canvas and not app.colliderLayer.canvas)

	target:release()
	assert(love.window.updateMode(1100, 680, mode))
	app:draw()
	v = app.layout.viewport
	target = g.newCanvas(g.getWidth(), g.getHeight(), { dpiscale = 1 })
	app.camera.zoom = math.min(v.w, v.h) / (25 * UI.scale)
	assert(width == 1440 and height == 900 and app.layout.width == 1100 and app.layout.height == 680)
	validate("resized", 400, 400)
	Render.releaseLayers(app)
	validate("mode reset", 400, 400)
	-- A pan beyond the texture edges must fall back even if the same
	-- objects remain visible at a low zoom.
	app.camera.zoom = math.min(v.w, v.h) / (150 * UI.scale)
	validate("wide view", 400, 400)
	pan(0, v.y + 1)
	validate("outside texture", 400, 400, 0, 0)
	app:loadPreset("Stack")
	render(app)
	assert(app.markerLayer.canvas == nil and app.colliderLayer.canvas == nil)
	app:loadPreset("Performance")
	app.running = false
	app.camera.x, app.camera.y = 0, -20
	app.camera.zoom = math.min(v.w / 52, v.h / 65) / UI.scale
	validate("dense scene", 10000, 10000, 0, 0)
	pan(1, -1)
	validate("dense drag", 10000, 10000, 10000, 10000)
	app:shutdown()
	assert(not app.markerLayer.canvas and not app.colliderLayer.canvas)
	target:release()
	print(string.format("render OK %s cases=%d max-channel-delta=%d", BUILD, cases, peak))
end

function love.load()
	local ok, trace = xpcall(check, debug.traceback)
	if not ok then print(trace) end
	love.event.quit(ok and 0 or 1)
end

function love.errorhandler(msg)
	print(debug.traceback(msg))
	return function() return 1 end
end
