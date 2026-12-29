-- Loaded only by tools/test_playground.py in an isolated copy.
local function check()
	assert(love.filesystem.getIdentity():match("^TLP2D%-tlp%-check%-"))
	love.filesystem.setIdentity("TLP2D-regression-" .. BUILD)
	local FS = require("savedir")
	FS.isolated = true
	local App = require("playground")
	local function fresh()
		local app = App.new({ disableProfile = true, engine = BUILD, engineExplicit = true })
		app.running = false
		app:storeActiveSession()
		return app, app.T, app.T.World, app.worldID
	end
	local app, T, W, w = fresh()
	local b = app.bodyList[2]
	local c = W.getBodyColliderIDs(w, b)[1]
	local root = FS.getRoot()
	local function slot(ext) return app:slotFile(2, ext) end
	assert(app:saveSlot(2))
	local original = {}
	for _, ext in ipairs(require("slotstore").extensions) do original[ext] = assert(FS.read(root, slot(ext))) end
	local function unchanged()
		for ext, bytes in pairs(original) do assert(FS.read(root, slot(ext)) == bytes, "modified " .. ext) end
	end
	W.setBodySerializable(w, b, false)
	assert(not app:saveSlot(2))
	unchanged()
	W.createJoint(w, T.Joint.Type.Distance, b, nil, {anchor2X=0, anchor2Y=0})
	assert(app:loadSlot(2), "valid load from scene containing excluded body")
	W.setColliderSerializable(w, c, false)
	assert(FS.write(root, slot(".world"), "bad"))
	assert(not app:loadSlot(2) and W.containsCollider(w, c) and not W.getColliderSerializable(w, c))
	assert(FS.write(root, slot(".world"), original[".world"]))
	W.setColliderSerializable(w, c, true)
	app:setObjectName("body", b, "changed name")
	local exists = FS.exists
	FS.exists = function(r, file)
		if file == slot(".names") then return nil, "simulated permission error" end
		return exists(r, file)
	end
	assert(not app:saveSlot(2))
	assert(not app:loadSlot(2) and app.names.body[b] == "changed name")
	FS.exists = exists
	unchanged()
	local write = FS.write
	for _, target in ipairs(require("slotstore").extensions) do
		local injected = false
		FS.write = function(r, name, bytes)
			if name == slot(target) and not injected then injected = true; return nil, "simulated write failure" end
			return write(r, name, bytes)
		end
		local ok = app:saveSlot(2)
		FS.write = write
		assert(injected and not ok)
		unchanged()
	end
	-- Simulate a process ending between two file commits.
	FS.write = function(r, name, bytes)
		if name == slot(".userdata") then error("simulated interruption") end
		return write(r, name, bytes)
	end
	assert(not app:saveSlot(2))
	FS.write = write
	assert(FS.exists(root, slot(".txn")))
	assert(app:hasSlot(2) and not FS.exists(root, slot(".txn")))
	unchanged()
	app.saveFlags = { world = true }
	assert(app:loadSlot(2) and app.names.body[b] == "changed name")
	app.saveFlags = { world=true, bodies=true, colliders=true, triggers=true, joints=true }
	app:loadPreset("Pile")
	w = app.worldID
	assert(app:loadSlot(2) and app.currentPreset == "Stack" and #app.dynamicBodyList == 5)
	assert(app:openScriptEditor("custom_draw"))
	app:scriptInsertText("-- edit")
	local edited = app:scriptEditorSource()
	assert(app:openScriptEditor("custom_draw") and app.scriptEditor.dirty and edited == app:scriptEditorSource())
	local extra = app:makeBody(T.Body.Type.Dynamic, 0, 20, 0)
	local other = BUILD == "standard" and "minified" or "standard"
	W.setBodySerializable(w, extra, false)
	assert(not app:setEngine(other) and app.worldID == w and W.hasBody(w,extra))
	assert(app.scriptEditor.dirty and app:scriptEditorSource() == edited)
	W.setBodySerializable(w, extra, true)
	assert(app:setEngine(other) and app.T.World.hasBody(app.worldID, extra))
	assert(#app.bodyList == 7 and app.scriptEditor.dirty)
	app, T, W, w = fresh()
	local scripts = require("scripts")
	local large = string.rep(" ",scripts.MAX_FILE_SIZE + 1)
	assert(FS.write(FS.getRoot(), scripts.fileName("too_large"), large))
	assert(not scripts.read("too_large") and not app:mountScript("too_large"))
	assert(not scripts.newRuntime(app,app.session,"too_large",large))
	local logger = assert(scripts.newRuntime(app,app.session,"testlog",""))
	local now = app.now
	app.now = function() return 10 end
	for _ = 1, scripts.MAX_LOGS_PER_SECOND+3 do logger.env.log("test") end
	assert(logger.droppedLogs == 3 and #app.eventLog <= 300)
	app.now = function() return 11 end
	logger.env.log("next")
	assert(logger.droppedLogs == 3 and app.eventLog[#app.eventLog].text:find("next",1,true))
	app.now = now
	local name = "A" .. string.rep("球", 18)
	app:setObjectName("body", b, name)
	assert(app.names.body[b] == name)
	app.presetNameInput = "test scene"
	local success, id = app:saveCurrentAsPreset()
	assert(success and app:applyCustomPreset(id))
	assert(app:setEngine(other) and app.names.body[b] == name)
	assert(app:duplicateSession())
	assert(app:createSession(id, "copy", true))
	app = fresh()
	local profile = app:collectProfile()
	profile.sessions[1].running = false
	profile.sessions[2] = { name="Extra", preset="Stack", running=false, timeScale=0.25 }
	assert(app:applyProfileState(profile))
	assert(not app.sessions[1].running and not app.sessions[2].running and app.sessions[2].timeScale == 0.25)
	-- Restoring an older slot in one session must not erase later material
	-- definitions used in a different session.
	app, T, W, w = fresh()
	assert(app:saveSlot(3))
	local M = T.Material
	M.register("OtherWorld",9,0,0,0,M.FrictionCombine.Average,0,0)
	local first = app.bodyList[2]
	local linked = W.getBodyColliderIDs(w, first)[1]
	W.setColliderMaterial(w,linked,"OtherWorld")
	local mass = W.getBodyMass(w,first)
	assert(app:createSession("Stack","other world",true))
	assert(app:loadSlot(3))
	assert(W.getBodyMass(w,first) == mass)
	W.step(w,1/60)
	local Layers = require("layers")
	app, T, W, w = fresh()
	W.clearBodies(w)
	W.setGravity(w,0,0)
	Layers.resetMatrix()
	local a = app:makeBody(T.Body.Type.Static,0,0,0)
	local otherBody = app:makeBody(T.Body.Type.Dynamic,1,0,0)
	app:attachCollider(a,T.Shape.Type.Circle,1,"Wood",0,0,0,"Player")
	app:attachCollider(otherBody,T.Shape.Type.Circle,1,"Wood",0,0,0,"Enemy")
	app:toggleLayerMatrix("Player","Enemy")
	W.step(w,1/60)
	assert(not Layers.collides("Player","Enemy") and W.getContactCount(w) == 0)
	app:resetLayerMatrix()
	W.step(w,1/60)
	assert(W.getContactCount(w) == 1)
	local reference
	for _, fps in ipairs({60,30,120,240}) do
		app, T, W, w = fresh()
		W.clearBodies(w)
		b = app:makeBody(T.Body.Type.Dynamic,0,0,0)
		app:attachCollider(b,T.Shape.Type.Rectangle,{1,1},"Wood")
		W.setGravity(w,0,0)
		W.setFixedStep(w,1/60)
		app.running = true
		local src = "function update(dt) world.applyForce(" .. b .. ",1,0) end"
		local runtime = assert(require("scripts").newRuntime(app,app.session,"constant",src))
		app.scriptRuntimes.constant, app.scriptMounts[1] = runtime, "constant"
		for i = 1,fps do app:update(1/fps) end
		local vx = W.getBodyVelocity(w,b)
		assert(runtime.calls == 60 and runtime.errors == 0 and vx > 1)
		reference = reference or vx
		assert(math.abs(vx-reference) < 1e-8, "frame-dependent force")
	end
	local clock = {time=0, now=function(self) return self.time end}
	for _,interval in ipairs({0,100}) do
		clock.time=0
		local monitor = require("performance").new(clock)
		assert(monitor:setSampleMs(interval))
		for i=1,100 do
			monitor:beginFrame()
			monitor:addEngine(1,1024)
			clock.time = i/100
			monitor:finishFrame(10,i % 2 == 1 and 3072 or 1024)
		end
		assert(#monitor.samples == (interval == 0 and 100 or 10))
		assert(math.abs(monitor.totalTime-1)<1e-8 and monitor.totalEngineAllocMB==100)
		assert(math.abs(monitor.samples[1].fps-100)<1e-8)
		local summary = monitor:summary()
		assert(summary.gcEvents == 50 and summary.reclaimedMB == 100 and summary.peakMemoryMB == 3)
		assert(math.abs(summary.fps - 100) < 1e-8)
	end
	local ui = require("ui")
	app:setLanguage("zh_cn")
	local message = require("i18n").t("Holding %s on Body #%d (release to stop).","force",3)
	assert(message:find("#3",1,true) and not message:find("%",1,true))
	local mode = { resizable = true, minwidth = 1100, minheight = 680 }
	assert(love.window.updateMode(1100, 680, mode))
	ui.setGlobalScale(1.5)
	ui.setTypography({uiScale=1.5,fontScale=1})
	app:draw()
	assert(app.layout.width == 1100 and app.layout.height == 680)
	assert(app.layout.viewport.w >= 250 and app.layout.viewport.h > 0)
	local scale = math.min(require("dpi").scale, 2)
	assert(love.window.updateMode(math.floor(1100 * scale + 0.5), math.floor(680 * scale + 0.5), mode))
	app, T, W, w = fresh()
	app:loadPreset("Performance")
	w = app.worldID
	assert(#app.bodyList == 10240 and #app.colliderList == 10240)
	app.running = false
	local function measure(label, run, prepare)
		if prepare then prepare() end
		run()
		local times, delta = {}, 0
		for i = 1, 20 do
			if prepare then prepare() end
			local before = collectgarbage("count")
			local start = love.timer.getTime()
			run()
			times[i] = (love.timer.getTime() - start) * 1000
			delta = delta + collectgarbage("count") - before
		end
		table.sort(times)
		print(string.format("10240 bodies, %s median %.3f ms p95 %.3f ms net %.1f KiB/call", label,
			(times[10] + times[11]) * 0.5, times[19], delta / 20))
	end
	measure("list refresh", function() app:refreshLists() end)
	measure("physics step", function() W.step(w, 1/60) end)
	measure("paused update", function() app:update(1/60) end)
	local function draw(useLayers)
		app:draw(useLayers)
		love.graphics.flushBatch()
	end
	draw()
	local viewport = app.layout.viewport
	print(string.format("window %dx%d viewport %dx%d UI scale %.3f",
		app.layout.width, app.layout.height, viewport.w, viewport.h, ui.scale))
	for _, share in ipairs({0.01,0.10,1}) do
		app.camera.x, app.camera.y = 0,-20
		local zoom = math.sqrt(viewport.w*viewport.h / (2500*share)) / ui.scale
		if share == 1 then zoom = math.min(viewport.w/52,viewport.h/65) / ui.scale end
		app.camera.zoom = zoom
		draw()
		-- Adjust for the 1-unit culling margin on each side of the viewport.
		if share < 1 then
			for _ = 1,3 do
				app.camera.zoom = app.camera.zoom * math.sqrt(app.renderStats.collidersDrawn / (10240*share))
				draw()
			end
		end
		assert(math.abs(app.renderStats.collidersDrawn/10240 - share) <= math.max(0.005,share*0.15))
		if share == 1 then
			measure("draw direct " .. app.renderStats.collidersDrawn, function() draw(false) end)
			assert(app.renderStats.cachedColliders == 0 and app.renderStats.cachedBodies == 0)
			draw()
		end
		measure("draw " .. app.renderStats.collidersDrawn, draw)
	end
	assert(app.renderStats.cachedColliders == 10000 and app.renderStats.cachedBodies == 10000)
	-- Keep the physics tick outside the draw-only timer, then time both together.
	app.running = true
	local function update() app:update(1 / 60) end
	measure("draw while running", draw, update)
	measure("update and draw", function()
		update()
		draw()
	end)
	assert(app.stats.lastSteps > 0)
	assert(app.renderStats.cachedColliders == 10000 and app.renderStats.cachedBodies == 10000)
	app.running = false
	local x, y = viewport.x + math.floor(viewport.w / 2), viewport.y + math.floor(viewport.h / 2)
	assert(app:mousepressed(x, y, 2))
	local tick = 0
	measure("draw during mouse drag", function()
		local offset = tick % 5
		tick = tick + 1
		app:mousemoved(x + tick % 5, y, tick % 5 - offset, 0)
		draw()
	end)
	assert(app.renderStats.cachedColliders == 10000 and app.renderStats.cachedBodies == 10000)
	app:mousereleased(x + tick % 5, y, 2)
	measure("draw during fractional pan", function()
		app.camera.x = app.camera.x + 0.02
		draw()
	end)
	assert(app.renderStats.cachedColliders == 0 and app.renderStats.cachedBodies == 0)
	app:shutdown()
	print("regression OK " .. BUILD)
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
