-- Scripted real-LOVE self test: drives the editor through UI clicks, fields, presets,
-- events, serialization and viewport interactions.
local Render = require("render")
local Layout = require("layout")

local SelfTest = {}
SelfTest.__index = SelfTest

local function writeLog(name, text)
	print(text)
	pcall(love.filesystem.write, name, text .. "\n")
	if io and io.open then
		local ok, source = pcall(love.filesystem.getSource)
		if ok and type(source) == "string" and source:sub(-1) ~= ".love" then
			pcall(function()
				local f = io.open(source .. "/" .. name, "w")
				if f then f:write(text .. "\n"); f:close() end
			end)
		end
	end
end

function SelfTest.new(app, engineName)
	local self = setmetatable({}, SelfTest)
	self.app = app
	self.engineName = engineName or "standard"
	self.checks = 0
	self.waitFrames = 2
	self.done = false
	app.running = false
	self.co = coroutine.create(function() return self:run() end)
	return self
end

function SelfTest:check(condition, message)
	self.checks = self.checks + 1
	if not condition then
		error("selftest check failed: " .. tostring(message), 2)
	end
end

function SelfTest:finish(success, errorInfo)
	if self.done then return end
	self.done = true
	local text
	if success then
		text = string.format("selftest OK checks=%d engine=%s version=%s", self.checks, tostring(self.app.engineName), tostring(self.app.T.version))
	else
		text = "selftest FAILED: " .. tostring(errorInfo)
	end
	writeLog("selftest.log", text)
	love.event.quit(success and 0 or 1)
end

function SelfTest:update(dt)
	if self.done then return end
	local ok, err = pcall(self.app.update, self.app, dt)
	if not ok then
		self:finish(false, "app:update error: " .. tostring(err))
		return
	end
	if self.waitFrames > 0 then
		self.waitFrames = self.waitFrames - 1
		if self.waitFrames > 0 then return end
	end
	local resumed, result = coroutine.resume(self.co)
	if not resumed then
		local trace = tostring(result)
		if debug and debug.traceback then
			local tbOk, tb = pcall(debug.traceback, self.co, tostring(result))
			if tbOk and tb then trace = tb end
		end
		self:finish(false, trace)
		return
	end
	if coroutine.status(self.co) == "dead" then
		if result == true then self:finish(true) else self:finish(false, result or "selftest returned false") end
	elseif result == "frame" then
		self.waitFrames = 1
	end
end

function SelfTest:run()
	local app = self.app
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			local hit = app.ui.hits[i]
			if hit.name == name then return hit end
		end
		return nil
	end
	local function clickHit(name)
		local hit = findHit(name)
		check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "'")
		local function visibleRect(item)
			local rx1, ry1, rx2, ry2 = item.x, item.y, item.x + item.w, item.y + item.h
			if item.clip then
				rx1 = math.max(rx1, item.clip.x)
				ry1 = math.max(ry1, item.clip.y)
				rx2 = math.min(rx2, item.clip.x + item.clip.w)
				ry2 = math.min(ry2, item.clip.y + item.clip.h)
			end
			return rx1, ry1, rx2, ry2
		end
		-- Scroll the owning panel when DPI-scaled content pushes a hit outside its clip.
		for _ = 1, 12 do
			local vx1, vy1, vx2, vy2 = visibleRect(hit)
			if vx2 > vx1 + 1 and vy2 > vy1 + 1 then break end
			if not hit.clip then break end
			local width, height = love.graphics.getDimensions()
			local layout = Layout.compute(width, height)
			local delta = 0
			local clip = hit.clip
			if hit.y + hit.h > clip.y + clip.h then
				delta = hit.y + hit.h - (clip.y + clip.h) + 4
			elseif hit.y < clip.y then
				delta = hit.y - clip.y - 4
			end
			if math.abs(clip.x - math.floor(layout.left.x)) <= 2 then
				app.leftScroll = math.max(0, math.min(app.leftScrollMax or 0, app.leftScroll + delta))
			elseif math.abs(clip.x - math.floor(layout.right.x)) <= 2 then
				app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, app.rightScroll + delta))
			else break end
			yieldFrame()
			hit = findHit(name)
			check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "' after scroll")
		end
		local x1, y1, x2, y2 = visibleRect(hit)
		check(x2 > x1 + 1 and y2 > y1 + 1, "UI hit '" .. tostring(name) .. "' is not visible")
		local cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
		local actual = app.ui:hitAt(cx, cy)
		check(actual == hit, "UI hit '" .. tostring(name) .. "' is obscured")
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		return hit
	end
	local function setFieldViaUI(name, value)
		clickHit(name)
		check(app.ui.activeField ~= nil, "field did not activate: " .. tostring(name))
		while app.ui.activeField and #app.ui.activeField.text > 0 do app:keypressed("backspace") end
		check(app.ui.activeField ~= nil, "field lost focus while editing: " .. tostring(name))
		if value ~= nil and value ~= "" then app:textinput(tostring(value)) end
		app:keypressed("return")
		check(app.ui.activeField == nil, "field did not commit: " .. tostring(name))
	end
	local T = app.T
	local W = T.World
	local w = app.worldID
	local function syncWorld()
		T = app.T
		W = T.World
		w = app.worldID
	end
	-- Initial state.
	check(app.engineName == self.engineName, "engine build from options")
	check(type(T.version) == "string", "engine version")
	check(T.Object == true, "OO module available")
	check(T.Event ~= nil and type(T.Event.colliderBegin) == "function", "event module")
	check(T.Serializer.WorldFlags ~= nil and T.Serializer.WorldFlags.Triggers == 8, "WorldFlags")
	check(app.currentPreset == "Stack", "initial preset is Stack")
	check(#app.bodyList == 6 and #app.colliderList == 6 and #app.triggerList == 0, "Stack initial counts")
	check(T.Material.count() == 10, "materials registered")
	check(T.Layer.getCount() == 8, "layers registered")
	check(#app.predefinedShapeNames == 3, "predefined shapes registered")
	check(T.Collider.DefaultMaterial == T.Material.getID("Wood"), "default collider material is Wood")
	check(app.T.Body.DefaultMaterial == nil, "legacy Body.DefaultMaterial removed")

	-- Top toolbar.
	clickHit("run")
	check(app.running == true, "Run button starts simulation")
	clickHit("run")
	check(app.running == false, "Pause button pauses simulation")
	clickHit("time_scale")
	check(math.abs(app.timeScale - 2) < 1e-9, "time scale cycles 1 -> 2")
	clickHit("time_scale"); clickHit("time_scale"); clickHit("time_scale")
	check(app.timeScale == 1, "time scale cycles back to 1")
	clickHit("tool_rotate")
	check(app.tool == "rotate", "Rotate tool button")
	clickHit("tool_move")
	check(app.tool == "move", "Move tool button")

	-- Preset buttons and reset.
	clickHit("preset_Pyramid")
	yieldFrame()
	check(app.currentPreset == "Pyramid", "preset button loads Pyramid")
	check(#app.bodyList == 16 and #app.colliderList == 16, "Pyramid counts")
	clickHit("reset")
	yieldFrame()
	check(app.currentPreset == "Pyramid" and #app.bodyList == 16, "Reset reloads current preset")
	clickHit("preset_Stack")
	yieldFrame()
	syncWorld()
	check(app.currentPreset == "Stack" and #app.bodyList == 6, "preset button returns to Stack")

	-- Create dynamic body and edit it through the Inspector.
	clickHit("create_dynamic")
	check(#app.bodyList == 7, "Create Dynamic Body button adds body")
	check(app.selection.kind == "body", "new body selected")
	local bodyID = app.selection.id
	check(#app.colliderList == 7, "new body has default collider")
	yieldFrame()
	setFieldViaUI("body_x", "3.25")
	setFieldViaUI("body_y", "6.5")
	setFieldViaUI("body_rotation", "0.5")
	setFieldViaUI("body_vx", "1.5")
	setFieldViaUI("body_vy", "-2.5")
	setFieldViaUI("body_angularVelocity", "0.25")
	local px, py = W.getBodyPosition(w, bodyID)
	check(math.abs(px - 3.25) < 1e-9 and math.abs(py - 6.5) < 1e-9, "body position fields")
	check(math.abs(W.getBodyRotation(w, bodyID) - 0.5) < 1e-9, "body rotation field")
	local vx, vy = W.getBodyVelocity(w, bodyID)
	check(math.abs(vx - 1.5) < 1e-9 and math.abs(vy + 2.5) < 1e-9, "body velocity fields")
	check(math.abs(W.getBodyAngularVelocity(w, bodyID) - 0.25) < 1e-9, "body angular velocity field")
	-- Field click regression: double-clicking an active field must not lose focus or crash;
	-- switching fields commits the previous value and keeps each field's own text.
	yieldFrame()
	clickHit("body_x")
	check(app.ui.activeField ~= nil and app.ui.activeField.id == "body_x", "body_x field activates")
	local activeHit = findHit("body_x")
	check(activeHit ~= nil and activeHit.isField == true, "field hits carry isField")
	app:textinput("7")
	local hitCX, hitCY = activeHit.x + activeHit.w * 0.5, activeHit.y + activeHit.h * 0.5
	app:mousepressed(hitCX, hitCY, 1)
	check(app.ui.activeField ~= nil and app.ui.activeField.id == "body_x", "second click keeps field active")
	check(app.ui.activeField.text == "3.257", "second click preserves field text")
	clickHit("body_y")
	check(app.ui.activeField ~= nil and app.ui.activeField.id == "body_y", "clicking another field moves focus")
	check(app.ui.activeField.text == "6.5", "new field keeps its own text")
	local committedX = W.getBodyPosition(w, bodyID)
	check(math.abs(committedX - 3.257) < 1e-9, "previous field commits when focus moves")
	app:keypressed("escape")
	check(app.ui.activeField == nil, "escape cancels active field")
	local cancelY = select(2, W.getBodyPosition(w, bodyID))
	check(math.abs(cancelY - 6.5) < 1e-9, "escape keeps committed value")
	yieldFrame()
	clickHit("body_x")
	app:textinput("1")
	clickHit("CCD continuous collision")
	check(app.ui.activeField == nil, "clicking a button commits active field")
	check(W.getBodyCCD(w, bodyID) == true, "button click after field edit still runs")
	local buttonCommitX = W.getBodyPosition(w, bodyID)
	check(math.abs(buttonCommitX - 3.2571) < 1e-9, "field edit commits before button action")
	clickHit("CCD continuous collision")
	setFieldViaUI("body_x", "3.25")
	clickHit("CCD continuous collision")
	check(W.getBodyCCD(w, bodyID) == true, "CCD toggle on via UI")
	clickHit("CCD continuous collision")
	check(W.getBodyCCD(w, bodyID) == false, "CCD toggle off via UI")
	clickHit("Serializable")
	check(W.getBodySerializable(w, bodyID) == false, "body Serializable toggle off")
	clickHit("Serializable")
	check(W.getBodySerializable(w, bodyID) == true, "body Serializable toggle on")
	clickHit("sleep_body")
	check(W.isBodyAwake(w, bodyID) == false, "Sleep button puts body to sleep")
	clickHit("wake_body")
	check(W.isBodyAwake(w, bodyID) == true, "Wake button wakes body")
	clickHit("inspector_add_collider")
	yieldFrame()
	check(#app.colliderList == 8, "Add Collider button adds collider")
	check(app.selection.kind == "collider", "new collider selected")
	local colID = app.selection.id

	-- Collider inspector: binding, material, layer, hybrid mask, shapes and fields.
	setFieldViaUI("collider_body", tostring(bodyID))
	check(W.getColliderBody(w, colID) == bodyID, "collider Body ID field binds body")
	setFieldViaUI("collider_lx", "0.5")
	setFieldViaUI("collider_ly", "0.25")
	setFieldViaUI("collider_lr", "0.2")
	local lx, ly = W.getColliderLocalPosition(w, colID)
	check(math.abs(lx - 0.5) < 1e-9 and math.abs(ly - 0.25) < 1e-9, "collider local position fields")
	check(math.abs(W.getColliderLocalRotation(w, colID) - 0.2) < 1e-9, "collider local rotation field")
	setFieldViaUI("collider_material", "Steel")
	check(T.Material.getName(W.getColliderMaterial(w, colID)) == "Steel", "collider material field")
	setFieldViaUI("collider_layer", "Player")
	check(W.getColliderLayer(w, colID) == 3, "collider layer field")
	local initialMask = W.getColliderLayerMask(w, colID)
	check(type(initialMask) == "number", "initial layer mask is integer")
	clickHit("Hybrid mask table")
	yieldFrame()
	local hybridMask = W.getColliderLayerMask(w, colID)
	check(type(hybridMask) == "table", "hybrid layer mask enabled via UI")
	local enemyID = 4 -- registered layer 'Enemy' (Default=1, World=2, Player=3, Enemy=4)
	local enemyBefore = app:isLayerEnabledInMask(hybridMask, enemyID)
	clickHit("Enemy")
	yieldFrame()
	local hybridMask2 = W.getColliderLayerMask(w, colID)
	check(app:isLayerEnabledInMask(hybridMask2, enemyID) == not enemyBefore, "hybrid layer bit toggled via UI")
	clickHit("Hybrid mask table")
	yieldFrame()
	local intMask = W.getColliderLayerMask(w, colID)
	check(type(intMask) == "number", "hybrid layer mask disabled via UI")
	setFieldViaUI("collider_mask", "3")
	check(W.getColliderLayerMask(w, colID) == 3, "integer layer mask field")
	clickHit("shape_circle")
	yieldFrame()
	check(W.getColliderShape(w, colID) == T.Shape.Type.Circle, "Circle shape button")
	setFieldViaUI("collider_radius", "0.75")
	check(math.abs(W.getColliderShapeData(w, colID) - 0.75) < 1e-9, "collider radius field")
	clickHit("shape_rect")
	yieldFrame()
	check(W.getColliderShape(w, colID) == T.Shape.Type.Rectangle, "Rect shape button")
	setFieldViaUI("collider_width", "1.8")
	setFieldViaUI("collider_height", "0.6")
	local rectData = W.getColliderShapeData(w, colID)
	check(math.abs(rectData[1] - 1.8) < 1e-9 and math.abs(rectData[2] - 0.6) < 1e-9, "collider width/height fields")
	clickHit("shape_poly")
	yieldFrame()
	check(W.getColliderShape(w, colID) == T.Shape.Type.Polygon and #W.getColliderShapeData(w, colID) == 3, "Poly shape button")
	clickHit("predef_collider_Diamond")
	yieldFrame()
	check(#W.getColliderShapeData(w, colID) == 4, "predefined Diamond polygon button")
	setFieldViaUI("collider_polygon", "0.5,0 2,0 2,1 0,1")
	local polyData = W.getColliderShapeData(w, colID)
	check(#polyData == 4 and math.abs(polyData[2][1] - 2) < 1e-9, "collider polygon vertices field")
	clickHit("shape_none")
	yieldFrame()
	check(W.getColliderShape(w, colID) == T.Shape.Type.None, "None shape button")
	clickHit("shape_rect")
	yieldFrame()
	app:keypressed("delete")
	yieldFrame()
	syncWorld()
	check(#app.colliderList == 7, "Delete key removes selected collider")
	check(W.hasBody(w, bodyID), "body still exists after deleting its extra collider")

	-- Unbound collider and trigger creation + inspector binding.
	clickHit("create_collider")
	check(#app.colliderList == 8 and app.selection.kind == "collider", "Create Collider button")
	local unboundCol = app.selection.id
	check(W.getColliderBody(w, unboundCol) == nil, "new collider is unbound")
	yieldFrame()
	setFieldViaUI("collider_body", tostring(bodyID))
	check(W.getColliderBody(w, unboundCol) == bodyID, "unbound collider bound via field")
	clickHit("create_trigger")
	yieldFrame()
	check(#app.triggerList == 1 and app.selection.kind == "trigger", "Create Trigger button")
	local trigID = app.selection.id
	check(W.getTriggerBody(w, trigID) == nil, "new trigger is unbound")
	setFieldViaUI("trigger_body", tostring(bodyID))
	check(W.getTriggerBody(w, trigID) == bodyID, "trigger Body ID field binds body")
	setFieldViaUI("trigger_lx", "0.25")
	setFieldViaUI("trigger_ly", "0.75")
	local tlx, tly = W.getTriggerLocalPosition(w, trigID)
	check(math.abs(tlx - 0.25) < 1e-9 and math.abs(tly - 0.75) < 1e-9, "trigger local position fields")
	clickHit("shape_rect")
	yieldFrame()
	check(W.getTriggerShape(w, trigID) == T.Shape.Type.Rectangle, "trigger Rect shape button")
	setFieldViaUI("trigger_width", "2.5")
	setFieldViaUI("trigger_height", "1.5")
	local trigData = W.getTriggerShapeData(w, trigID)
	check(math.abs(trigData[1] - 2.5) < 1e-9 and math.abs(trigData[2] - 1.5) < 1e-9, "trigger width/height fields")
	clickHit("Serializable")
	check(W.getTriggerSerializable(w, trigID) == false, "trigger Serializable toggle off")
	clickHit("Serializable")
	check(W.getTriggerSerializable(w, trigID) == true, "trigger Serializable toggle on")
	clickHit("shape_circle")
	yieldFrame()
	setFieldViaUI("trigger_radius", "1.25")
	check(math.abs(W.getTriggerShapeData(w, trigID) - 1.25) < 1e-9, "trigger radius field")

	-- Left object list selection.
	clickHit("object_body_" .. bodyID)
	yieldFrame()
	check(app.selection.kind == "body" and app.selection.id == bodyID, "body selected from left list")
	clickHit("object_collider_" .. unboundCol)
	yieldFrame()
	check(app.selection.kind == "collider" and app.selection.id == unboundCol, "collider selected from left list")
	clickHit("object_trigger_" .. trigID)
	yieldFrame()
	check(app.selection.kind == "trigger" and app.selection.id == trigID, "trigger selected from left list")

	-- All presets: counts, settings and rendering with overlays.
	local expectations = {
		Stack = { 6, 6, 0 }, Pyramid = { 16, 16, 0 }, Pile = { 13, 13, 0 },
		Bounce = { 11, 11, 0 }, Sensors = { 4, 4, 2 }, CCD = { 4, 4, 0 },
	}
	for _, name in ipairs(app.presetOrder) do
		app:loadPreset(name)
		syncWorld()
		local expected = expectations[name]
		check(#app.bodyList == expected[1], "preset " .. name .. " bodies (expected " .. expected[1] .. ", got " .. #app.bodyList .. ")")
		check(#app.colliderList == expected[2], "preset " .. name .. " colliders")
		check(#app.triggerList == expected[3], "preset " .. name .. " triggers")
		if name == "Pile" or name == "Bounce" or name == "CCD" then
			check(W.getBoundary(w) ~= nil, "preset " .. name .. " boundary")
		end
		if name == "CCD" then
			check(W.getSleepingEnabled(w) == false, "CCD preset disables sleeping")
			local foundCCD = false
			for _, id in ipairs(app.bodyList) do if W.getBodyCCD(w, id) then foundCCD = true end end
			check(foundCCD, "CCD preset enables CCD on a body")
		end
		for key in pairs(app.debug) do app.debug[key] = true end
		if name == "Sensors" then app:select("trigger", 1)
		elseif #app.bodyList > 1 then app:select("body", app.bodyList[2]) end
		for _ = 1, 12 do app:stepOnce() end
		yieldFrame()
	end
	for key in pairs(app.debug) do app.debug[key] = false end
	app.debug.grid, app.debug.contacts, app.debug.triggers, app.debug.sleep = true, true, true, true

	-- Collision events, contacts and sleeping on Stack.
	app:loadPreset("Stack")
	syncWorld()
	for _ = 1, 240 do app:stepOnce() end
	yieldFrame()
	check(app.eventCounts.colliderBegin > 0, "colliderBegin events fired")
	check(app.eventCounts.collider > 0, "collider stay events fired")
	local asleep = 0
	for _, id in ipairs(app.bodyList) do
		if W.getBodyType(w, id) == T.Body.Type.Dynamic and not W.isBodyAwake(w, id) then asleep = asleep + 1 end
	end
	check(asleep > 0, "resting bodies fall asleep")
	check(W.getContactCount(w) > 0, "resting contacts exist")
	check(next(app.overlaps.collider) ~= nil, "collider overlaps tracked for rendering")
	local contactList = W.getContacts(w)
	check(#contactList > 0 and contactList[1].points and #contactList[1].points > 0, "contact snapshots contain points")

	-- Trigger events and active trigger overlaps on Sensors.
	app:loadPreset("Sensors")
	syncWorld()
	for _ = 1, 200 do app:stepOnce() end
	check(app.eventCounts.triggerBegin >= 3, "triggerBegin events fired")
	check(app.eventCounts.trigger > 0, "trigger stay events fired")
	check(app.eventCounts.triggerEnd >= 1, "triggerEnd events fired after falling through")
	local kin = W.createKinematicBody(w)
	W.setBodyPosition(w, kin, 2, 4.5)
	local kc = W.createCollider(w)
	W.setColliderBody(w, kc, kin, 0, 0, 0)
	W.setColliderShapeRectangle(w, kc, 1, 1)
	W.setColliderMaterial(w, kc, "Wood")
	W.setColliderLayer(w, kc, "Player")
	W.setColliderLayerMask(w, kc, 6)
	local beginBefore = app.eventCounts.triggerBegin
	app:stepOnce()
	check(app.eventCounts.triggerBegin >= beginBefore + 1, "triggerBegin for newly overlapping kinematic collider")
	local overlapCount = 0
	for _ in pairs(app.overlaps.trigger) do overlapCount = overlapCount + 1 end
	check(overlapCount >= 1, "active trigger overlap tracked")
	W.setBodyPosition(w, kin, 20, 20)
	local endBefore = app.eventCounts.triggerEnd
	app:stepOnce()
	check(app.eventCounts.triggerEnd >= endBefore + 1, "triggerEnd after leaving sensor")
	local bodiesBeforeDelete = #app.bodyList
	app:select("body", kin)
	app:keypressed("delete")
	yieldFrame()
	syncWorld()
	check(#app.bodyList == bodiesBeforeDelete - 1, "Delete key destroys selected body")
	check(not W.containsCollider(w, kc), "destroying body cascades to its collider")

	-- World tab fields, toggles and buttons.
	app:loadPreset("Stack")
	syncWorld()
	yieldFrame()
	clickHit("tab_world")
	yieldFrame()
	check(app.rightTab == "world", "World tab button")
	setFieldViaUI("world_gx", "1.5")
	setFieldViaUI("world_gy", "-12")
	local gx, gy = W.getGravity(w)
	check(math.abs(gx - 1.5) < 1e-9 and math.abs(gy + 12) < 1e-9, "gravity fields")
	setFieldViaUI("world_iterations", "10")
	check(W.getVelocityIterations(w) == 10, "velocity iterations field")
	setFieldViaUI("world_subSteps", "2")
	check(W.getSubSteps(w) == 2, "sub steps field")
	setFieldViaUI("world_positionIterations", "6")
	check(W.getPositionIterations(w) == 6, "position iterations field")
	setFieldViaUI("world_positionCorrection", "0.6")
	check(math.abs(W.getPositionCorrection(w) - 0.6) < 1e-9, "position correction field")
	setFieldViaUI("world_penetrationSlop", "0.01")
	check(math.abs(W.getPenetrationSlop(w) - 0.01) < 1e-9, "penetration slop field")
	setFieldViaUI("world_restitutionThreshold", "0.4")
	check(math.abs(W.getRestitutionThreshold(w) - 0.4) < 1e-9, "restitution threshold field")
	setFieldViaUI("world_fixedDt", "0.02")
	local fixed, maxSub = W.getFixedStep(w)
	check(math.abs(fixed - 0.02) < 1e-9 and maxSub == 8, "fixed dt field preserves max substeps")
	setFieldViaUI("world_maxSubSteps", "5")
	fixed, maxSub = W.getFixedStep(w)
	check(math.abs(fixed - 0.02) < 1e-9 and maxSub == 5, "max substeps field")
	clickHit("Fixed timestep enabled")
	check(W.getFixedStep(w) == nil, "fixed timestep toggle disables stepping")
	clickHit("Fixed timestep enabled")
	fixed = W.getFixedStep(w)
	check(math.abs(fixed - 1 / 60) < 1e-9, "fixed timestep toggle re-enables with default dt")
	yieldFrame()
	setFieldViaUI("world_sleepLin", "0.08")
	setFieldViaUI("world_sleepAngular", "0.07")
	setFieldViaUI("world_sleepTime", "0.4")
	local lin, ang, sleepTime = W.getSleepSettings(w)
	check(math.abs(lin - 0.08) < 1e-9 and math.abs(ang - 0.07) < 1e-9 and math.abs(sleepTime - 0.4) < 1e-9, "sleep settings fields")
	clickHit("Sleeping enabled")
	check(W.getSleepingEnabled(w) == false, "Sleeping toggle off")
	clickHit("Sleeping enabled")
	check(W.getSleepingEnabled(w) == true, "Sleeping toggle on")
	setFieldViaUI("world_boundaryMinX", "-8")
	setFieldViaUI("world_boundaryMinY", "-6")
	setFieldViaUI("world_boundaryMaxX", "8")
	setFieldViaUI("world_boundaryMaxY", "10")
	local minX, minY, maxX, maxY = W.getBoundary(w)
	check(minX == -8 and minY == -6 and maxX == 8 and maxY == 10, "boundary fields")
	clickHit("clear_boundary")
	check(W.getBoundary(w) == nil, "Clear boundary button")
	local mode0 = W.getBroadphase(w)
	clickHit("cycle_broadphase")
	local mode1 = W.getBroadphase(w)
	check(mode0 ~= mode1, "Broadphase cycle changes mode")
	clickHit("cycle_broadphase"); clickHit("cycle_broadphase")
	check(W.getBroadphase(w) == mode0, "Broadphase cycles back to original mode")
	setFieldViaUI("world_gridSize", "4")
	check(math.abs(W.getGridSize(w) - 4) < 1e-9, "grid size field")
	setFieldViaUI("world_maximumCells", "2048")
	check(W.getSpatialHashMapMaximumCells(w) == 2048, "maximum cells field")
	clickHit("world_sleep_all")
	local awakeCount = 0
	for _, id in ipairs(app.bodyList) do if W.isBodyAwake(w, id) then awakeCount = awakeCount + 1 end end
	check(awakeCount <= 1, "Sleep all sleeps dynamic bodies")
	clickHit("world_wake_all")
	awakeCount = 0
	for _, id in ipairs(app.bodyList) do if W.isBodyAwake(w, id) then awakeCount = awakeCount + 1 end end
	check(awakeCount == #app.bodyList, "Wake all wakes all bodies")
	yieldFrame()

	-- Debug tab toggles and counters.
	clickHit("tab_debug")
	yieldFrame()
	check(app.rightTab == "debug", "Debug tab button")
	local gridBefore = app.debug.grid
	clickHit("Grid")
	check(app.debug.grid == not gridBefore, "Grid debug toggle")
	clickHit("Grid")
	check(app.debug.grid == gridBefore, "Grid debug toggle restored")
	clickHit("Feature IDs")
	check(app.debug.featureIDs == true, "Feature IDs debug toggle")
	clickHit("CCD sweeps")
	check(app.debug.ccd == true, "CCD debug toggle")
	clickHit("Contact normals")
	check(app.debug.normals == true, "Normals debug toggle")
	clickHit("reset_event_counters")
	for key, value in pairs(app.eventCounts) do check(value == 0, "event counter reset: " .. key) end
	yieldFrame()

	-- Save tab, registries and snapshot save/load.
	local slot = 1
	local extensions = { ".world", ".material", ".shape", ".layer", ".meta" }
	for _, ext in ipairs(extensions) do love.filesystem.remove(app:slotFile(slot, ext)) end
	T.Material.register("TestMat", 3.1, 0.2, 0.5, 0.4, T.Material.FrictionCombine.Average, 0.15, 0.05)
	T.Material.setDefaultMaterial("TestMat")
	T.Shape.predefinePolygon("TestQuad", { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } })
	table.insert(app.predefinedShapeNames, "TestQuad")
	T.Layer.register("TestLayer")
	app:loadPreset("Stack")
	syncWorld()
	W.setGravity(w, 0, -9.5)
	local marker = app:makeBody(T.Body.Type.Dynamic, 2.5, 7.5, 0.25)
	local markerCol = app:attachCollider(marker, T.Shape.Type.Circle, 0.65, "TestMat", 0, 0, 0, nil)
	app:refreshLists()
	local expectedBodies, expectedColliders = #app.bodyList, #app.colliderList
	yieldFrame()
	clickHit("tab_save")
	yieldFrame()
	check(app.rightTab == "save", "Save tab button")
	clickHit("save_slot_1")
	yieldFrame()
	check(app:hasSlot(1), "Save slot button writes world file")
	check(love.filesystem.getInfo(app:slotFile(1, ".material")) ~= nil, "Save slot writes material registry")
	app:loadPreset("Pile")
	syncWorld()
	yieldFrame()
	clickHit("load_slot_1")
	yieldFrame()
	syncWorld()
	check(#app.bodyList == expectedBodies, "Load slot restores body count")
	check(#app.colliderList == expectedColliders, "Load slot restores collider count")
	check(T.Material.getDefaultMaterial() ~= nil and T.Material.getDefaultMaterial().name == "TestMat", "material registry and default restored")
	check(T.Collider.DefaultMaterial == T.Material.getID("TestMat"), "collider default material synced on registry load")
	local quadOk, quadVerts = pcall(T.Shape.getPredefinedPolygonVertices, "TestQuad")
	check(quadOk and #quadVerts == 4, "custom predefined shape restored")
	check(T.Layer.contains("TestLayer") and T.Layer.getCount() == 9, "custom layer restored")
	local mx, my = W.getBodyPosition(w, marker)
	check(math.abs(mx - 2.5) < 1e-9 and math.abs(my - 7.5) < 1e-9, "marker body position restored")
	check(math.abs(W.getBodyRotation(w, marker) - 0.25) < 1e-9, "marker body rotation restored")
	check(T.Material.getName(W.getColliderMaterial(w, markerCol)) == "TestMat", "collider material restored by name")
	local savedGx, savedGy = W.getGravity(w)
	check(math.abs(savedGy + 9.5) < 1e-9, "world gravity setting restored")
	check(app.selection.kind == nil, "selection cleared after load")
	clickHit("Triggers")
	check(app.saveFlags.triggers == false, "WorldFlags Triggers toggle off")
	clickHit("Triggers")
	check(app.saveFlags.triggers == true, "WorldFlags Triggers toggle on")
	for _, ext in ipairs(extensions) do love.filesystem.remove(app:slotFile(slot, ext)) end
	T.Material.setDefaultMaterial("Wood")
	check(not app:hasSlot(slot), "slot files cleaned up")

	-- Viewport picking, drag moving, rotate tool, pan and camera conversion.
	app:loadPreset("Stack")
	syncWorld()
	app:setTool("move")
	app:select(nil, nil)
	yieldFrame()
	local width, height = love.graphics.getDimensions()
	local viewport = Layout.compute(width, height).viewport
	local floorX, floorY = Render.worldToScreen(app, 6, 0)
	check(app.ui:inRect(viewport.x, viewport.y, viewport.w, viewport.h, floorX, floorY), "floor point is inside viewport")
	app:mousepressed(floorX, floorY, 1)
	check(app.selection.kind == "collider", "viewport click selects collider")
	check(app.drag ~= nil and app.drag.mode == "move", "move drag started")
	local draggedBody = app.drag.bodyID
	local bx, by = W.getBodyPosition(w, draggedBody)
	local targetX, targetY = Render.worldToScreen(app, 6.5, 0.5)
	app:mousemoved(targetX, targetY, targetX - floorX, targetY - floorY)
	local nx, ny = W.getBodyPosition(w, draggedBody)
	check(math.abs(nx - (bx + 0.5)) < 1e-6 and math.abs(ny - (by + 0.5)) < 1e-6, "drag moves body by world-space delta")
	app:mousereleased(targetX, targetY, 1)
	check(app.drag == nil, "move drag released")
	app:setTool("rotate")
	local grabX, grabY = Render.worldToScreen(app, 0.5, 10)
	app:mousepressed(grabX, grabY, 1)
	check(app.drag ~= nil and app.drag.mode == "rotate", "rotate drag started")
	local rotBody = app.drag.bodyID
	local beforeRotation = W.getBodyRotation(w, rotBody)
	local moveX, moveY = Render.worldToScreen(app, 0, 10.5)
	app:mousemoved(moveX, moveY, moveX - grabX, moveY - grabY)
	local afterRotation = W.getBodyRotation(w, rotBody)
	check(math.abs(afterRotation - beforeRotation) > 1.0, "rotate drag rotates body")
	app:mousereleased(moveX, moveY, 1)
	check(app.drag == nil, "rotate drag released")
	app:setTool("move")
	local camX, camY = app.camera.x, app.camera.y
	local cx, cy = viewport.x + viewport.w * 0.5, viewport.y + viewport.h * 0.5
	app:mousepressed(cx, cy, 2)
	check(app.pan ~= nil, "RMB pan started")
	app:mousemoved(cx + 40, cy - 30, 40, -30)
	check(app.camera.x < camX and app.camera.y < camY, "pan moves camera opposite to drag")
	app:mousereleased(cx + 40, cy - 30, 2)
	check(app.pan == nil, "RMB pan released")
	local roundX, roundY = Render.screenToWorld(app, cx, cy)
	local backX, backY = Render.worldToScreen(app, roundX, roundY)
	check(math.abs(backX - cx) < 1e-6 and math.abs(backY - cy) < 1e-6, "camera coordinate roundtrip")

	-- Engine build switch and back.
	local versionBefore = T.version
	local originalEngine = self.engineName
	local otherEngine = originalEngine == "standard" and "minified" or "standard"
	check(app:setEngine(otherEngine) == true, "switch engine build")
	check(app.engineName == otherEngine, "engineName follows the active build")
	syncWorld()
	check(app.T.version == versionBefore, "switched engine version matches")
	check(T.Material.count() == 10 and T.Layer.getCount() == 8, "switched engine registries initialized")
	check(#app.bodyList > 0, "switched engine loads current preset")
	yieldFrame()
	check(app:setEngine(originalEngine) == true, "switch back to original engine")
	check(app.engineName == originalEngine, "engineName returns to original build")
	syncWorld()
	check(#app.bodyList > 0, "original engine reloads preset")
	yieldFrame()
	check(T.version == versionBefore, "original engine version matches")
	return true
end

return SelfTest
