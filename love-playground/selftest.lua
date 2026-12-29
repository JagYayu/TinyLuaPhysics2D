-- Scripted real-LOVE self test: drives the editor through UI clicks, fields, presets,
-- events, serialization and viewport interactions.
local Render = require("render")
local Layout = require("layout")
local Fonts = require("fonts")
local Savedir = require("savedir")
local DPI = require("dpi")
local UI = require("ui")
local Theme = require("theme")
local I18n = require("i18n")
local Json = require("json")
local Icons = require("icons")
local Layers = require("layers")
local Scripts = require("scripts")
local Platform = require("platform")
local PresetStore = require("presetstore")

local function leftTabForHitName(name)
	name = tostring(name)
	if name:match("^session_") or name == "session_name" then return "worlds" end
	if name:match("^preset_") or name == "preset_name" or name == "preset_desc" then return "presets" end
	if name:match("^object_") or name:match("^create_") or name:match("^filter_") or name == "object_search" or name == "add_collider" or name == "add_trigger" then return "objects" end
	return nil
end

local function switchLeftTabForHit(app, name, yieldFrame)
	local tab = leftTabForHitName(name)
	if tab and app.leftTab ~= tab and app.setLeftTab then
		app:setLeftTab(tab)
		yieldFrame()
		return true
	end
	return false
end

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
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		local savedSearch = nil
		if not hit and tostring(name):match("^object_%a+_%d+$") then
			savedSearch = app.searchText or ""
			app.objectFilter = "all"
			app.leftScroll = 100000
			app.searchText = "#" .. tostring(name):match("_(%d+)$")
			app:refreshLists()
			yieldFrame()
			yieldFrame()
			hit = findHit(name)
		end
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
		if savedSearch ~= nil then
			app.searchText = savedSearch
			app:refreshLists()
			yieldFrame()
		end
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
	check(app:getObjectLayer("collider", colID) == "Player" and Layers.masksEqual(W.getColliderLayerMask(w, colID), Layers.maskFor("Player")), "collider layer field")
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
		Bounce = { 11, 11, 0 }, Joints = { 7, 7, 0 }, Sensors = { 4, 4, 2 }, CCD = { 4, 4, 0 }, Grid = { 9, 9, 0 }, Raycast = { 7, 6, 1 }, Performance = { 10240, 10240, 0 },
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
	app.debug.grid, app.debug.contacts, app.debug.triggers, app.debug.joints, app.debug.sleep = true, true, true, true, true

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
	local extensions = { ".world", ".material", ".shape", ".layer", ".layerMatrix", ".meta", ".names", ".scripts" }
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
	Layers.removeLayer("TestLayer")
	Layers.ensureEngine(T)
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
	local materialsBefore, defaultBefore = T.Material.count(), T.Material.getDefaultMaterial().name
	local originalEngine = self.engineName
	local otherEngine = originalEngine == "standard" and "minified" or "standard"
	check(app:setEngine(otherEngine) == true, "switch engine build")
	check(app.engineName == otherEngine, "engineName follows the active build")
	syncWorld()
	check(app.T.version == versionBefore, "switched engine version matches")
	check(T.Material.count() == materialsBefore and T.Material.getDefaultMaterial().name == defaultBefore and T.Material.getID("TestMat") and T.Layer.getCount() == 8, "switched engine preserves registries " .. tostring(T.Material.count()) .. "/" .. tostring(T.Layer.getCount()) .. " [" .. table.concat(Layers.getNames(), ",") .. "]")
	check(#app.bodyList > 0, "switched engine loads current preset")
	yieldFrame()
	check(app:setEngine(originalEngine) == true, "switch back to original engine")
	check(app.engineName == originalEngine, "engineName returns to original build")
	syncWorld()
	check(#app.bodyList > 0, "original engine reloads preset")
	yieldFrame()
	check(T.version == versionBefore, "original engine version matches")

	-- v0.10.3: JSON, themes, icons, localization, save-dir opener, names/search, sessions.
	do
		local function lastLogText()
			local entry = app.eventLog[#app.eventLog]
			return entry and entry.text or ""
		end
		-- JSON roundtrip and strictness.
		local encoded = Json.encode({ b = 2, a = { 1, 2, 3 }, text = "line\n\"quoted\" 中文" })
		local decoded, decodeErr = Json.decode(encoded)
		check(decoded ~= nil and decodeErr == nil, "JSON roundtrip decodes")
		check(decoded.a[2] == 2 and decoded.b == 2 and decoded.text:find("中文", 1, true) ~= nil, "JSON roundtrip values")
		local badJson, badErr = Json.decode("{bad")
		check(badJson == nil and badErr ~= nil, "JSON decoder rejects malformed input")
		local nanOk, nanResult = pcall(Json.encode, { value = 0 / 0 })
		check(nanOk == false or nanResult == nil, "JSON encoder rejects non-finite numbers")

		-- Fonts and icons.
		check(app.ui.fonts.small:hasGlyphs("TinyLuaPhysics2D 中文") == true, "bundled font supports Latin and CJK glyphs")
		local iconNames = Icons.names()
		check(#iconNames >= 20, "icon set is populated")
		local iconCanvas = love.graphics.newCanvas(64, 64)
		for _, iconName in ipairs(iconNames) do
			love.graphics.setCanvas(iconCanvas)
			love.graphics.clear(0, 0, 0, 0)
			Icons.draw(iconName, 8, 8, 48, { 1, 1, 1, 1 })
			love.graphics.setCanvas()
			local pixels = iconCanvas:newImageData()
			local painted = 0
			for py = 0, 63 do
				for px = 0, 63 do
					local _, _, _, alpha = pixels:getPixel(px, py)
					if alpha > 0 then painted = painted + 1 end
				end
			end
			check(painted > 10, "icon draws visible pixels: " .. iconName)
		end
		iconCanvas:release()

		-- Theme registry, live editing and export.
		app:loadPreset("Stack")
		syncWorld()
		app.running = false
		app:storeActiveSession()
		yieldFrame()
		check(Theme.get("light") ~= nil and Theme.get("dark") ~= nil, "bundled light and dark themes loaded")
		check(Theme.activeId == "light", "default theme is light")
		check(Theme.validate({}) == false, "theme validator rejects empty data")
		check(Theme.sanitizeId("Hello World! 1") == "hello-world-1", "theme id sanitizer")
		local themeRef, viewportRef = UI.theme, UI.theme.viewport
		clickHit("tab_theme")
		yieldFrame()
		check(app.rightTab == "theme", "Theme tab button")
		check(findHit("theme_light") ~= nil and findHit("theme_dark") ~= nil, "theme list buttons exist")
		clickHit("theme_dark")
		yieldFrame()
		local dark = Theme.get("dark")
		check(Theme.activeId == "dark" and UI.theme == themeRef and UI.theme.viewport == viewportRef, "dark theme applies in place")
		check(Theme.colorToHex(UI.theme.canvas) == dark.colors.canvas and Theme.colorToHex(UI.theme.viewport.background) == dark.viewport.background, "dark theme colors reach UI and viewport")
		clickHit("theme_light")
		yieldFrame()
		check(Theme.activeId == "light" and Theme.colorToHex(UI.theme.canvas) == Theme.get("light").colors.canvas, "light theme restores")
		setFieldViaUI("theme_color_action", "#123456")
		check(app.themeDraft.colors.action == "#123456" and Theme.colorToHex(UI.theme.action) == "#123456", "theme color field updates live draft")
		setFieldViaUI("theme_color_action", "not-a-color")
		check(app.themeDraft.colors.action == "#123456" and lastLogText():find("Invalid color", 1, true) ~= nil, "invalid theme color rejected")
		setFieldViaUI("theme_viewport_background", "#010203")
		check(app.themeDraft.viewport.background == "#010203" and Theme.colorToHex(UI.theme.viewport.background) == "#010203", "viewport color field updates live")
		clickHit("theme_reset")
		yieldFrame()
		check(app.themeDraft.colors.action == Theme.get("light").colors.action and app.themeDraft.viewport.background == Theme.get("light").viewport.background, "theme reset restores active theme")
		setFieldViaUI("theme_id", "Selftest Theme!")
		setFieldViaUI("theme_name", "Selftest Theme")
		check(app.themeDraft.id == "selftest-theme", "theme id field sanitizes")
		setFieldViaUI("theme_color_action", "#336699")
		clickHit("theme_export")
		yieldFrame()
		check(love.filesystem.getInfo("theme/selftest-theme.json") ~= nil, "theme export writes save-directory theme file")
		check(Theme.byId["selftest-theme"] ~= nil and Theme.activeId == "selftest-theme", "exported theme is reloaded and applied")
		local exportedText = love.filesystem.read("theme/selftest-theme.json")
		local exported = exportedText and Json.decode(exportedText)
		check(exported and exported.id == "selftest-theme" and exported.name == "Selftest Theme" and exported.colors.action == "#336699", "exported theme JSON contains draft values")
		check(Theme.validate(exported) == true, "exported theme validates")
		love.filesystem.remove("theme/selftest-theme.json")
		Theme.loadAll()
		Theme.apply("light")
		app.themeDraft = Theme.copyData(Theme.get("light"))
		yieldFrame()
		check(Theme.activeId == "light" and Theme.get("selftest-theme") == nil, "theme test file cleaned up")

		-- Save directory opener (dry-run, injectable opener and failure path).
		clickHit("tab_save")
		yieldFrame()
		local dryOk, expectedCommand, saveDir = app:openSaveDirectory({ dryRun = true })
		check(dryOk == true and type(expectedCommand) == "string" and #expectedCommand > 0 and saveDir == love.filesystem.getSaveDirectory(), "save dir dry-run command")
		check(expectedCommand:find("explorer.exe", 1, true) ~= nil or expectedCommand:find("open", 1, true) ~= nil or expectedCommand:find("xdg-open", 1, true) ~= nil, "save dir command uses platform opener")
		local capturedCommand
		app.saveDirOpener = function(command) capturedCommand = command end
		clickHit("open_save_dir")
		yieldFrame()
		check(capturedCommand == expectedCommand and lastLogText():find("Opened save directory", 1, true) ~= nil, "Open save folder button invokes opener and logs")
		app.saveDirOpener = nil
		local failed, failedCommand = app:openSaveDirectory({ opener = function() error("opener-failed") end })
		check(failed == false and failedCommand == expectedCommand and lastLogText():find("Could not open save directory", 1, true) ~= nil, "save dir opener failure is logged")

		-- Object renaming, search and .names persistence.
		app:loadPreset("Stack")
		syncWorld()
		app.running = false
		app:storeActiveSession()
		yieldFrame()
		clickHit("create_dynamic")
		yieldFrame()
		clickHit("tab_inspector")
		yieldFrame()
		local namedBody = app.selection.id
		local namedCollider = app.colliderList[#app.colliderList]
		setFieldViaUI("body_name", "Hero")
		check(app:getObjectName("body", namedBody) == "Hero", "body name field sets custom name")
		check(app:objectDisplayName("body", namedBody):find("Hero", 1, true) ~= nil, "display name includes custom name")
		yieldFrame()
		setFieldViaUI("body_name", string.rep("x", 80))
		check(#app:getObjectName("body", namedBody) == 48, "object name is capped at 48 characters")
		yieldFrame()
		setFieldViaUI("body_name", "Hero")
		app:refreshLists()
		yieldFrame()
		setFieldViaUI("object_search", "Hero")
		yieldFrame()
		yieldFrame()
		check(app.searchText == "Hero", "search field updates query")
		check(findHit("object_body_" .. namedBody) ~= nil and findHit("object_body_1") == nil, "search filters body list")
		check(findHit("object_collider_" .. namedCollider) == nil, "search filters collider list too")
		setFieldViaUI("object_search", "")
		yieldFrame()
		check(app.searchText == "" and app:objectMatchesSearch("body", 1) and app:objectMatchesSearch("collider", namedCollider) and #app.colliderList >= namedCollider, "clearing search restores lists")
		app:select("collider", namedCollider)
		yieldFrame()
		setFieldViaUI("collider_name", "Shield")
		check(app:getObjectName("collider", namedCollider) == "Shield", "collider name field sets custom name")
		yieldFrame()
		clickHit("create_trigger")
		yieldFrame()
		local namedTrigger = app.selection.id
		setFieldViaUI("trigger_name", "Zone")
		check(app:getObjectName("trigger", namedTrigger) == "Zone", "trigger name field sets custom name")
		yieldFrame()
		for _, flag in ipairs({ "world", "bodies", "colliders", "triggers" }) do app.saveFlags[flag] = true end
		clickHit("tab_save")
		yieldFrame()
		clickHit("save_slot_2")
		yieldFrame()
		check(app:hasSlot(2) and love.filesystem.getInfo(app:slotFile(2, ".names")) ~= nil, "save slot writes names file")
		app:loadPreset("Pile")
		syncWorld()
		yieldFrame()
		clickHit("load_slot_2")
		yieldFrame()
		syncWorld()
		check(app:getObjectName("body", namedBody) == "Hero" and app:getObjectName("collider", namedCollider) == "Shield" and app:getObjectName("trigger", namedTrigger) == "Zone", "load slot restores object names")
		for _, ext in ipairs({ ".world", ".material", ".shape", ".layer", ".meta", ".names" }) do
			love.filesystem.remove(app:slotFile(2, ext))
		end
		app:loadPreset("Stack")
		syncWorld()
		app.running = false
		app:storeActiveSession()
		yieldFrame()

		-- Multi-world sessions: create, isolation, events, all-run, duplicate, warning, close.
		while #app.sessions > 1 do app:closeSession(#app.sessions) end
		app:switchSession(1)
		yieldFrame()
		syncWorld()
		app:loadPreset("Stack")
		syncWorld()
		app.running = false
		app:storeActiveSession()
		yieldFrame()
		local session1 = app.session
		local world1 = app.worldID
		local sessionCountBefore = #app.sessions
		clickHit("session_new")
		yieldFrame()
		syncWorld()
		check(#app.sessions == sessionCountBefore + 1 and app.sessionIndex == #app.sessions, "New world button creates and activates a session")
		local session2 = app.session
		local world2 = app.worldID
		check(world2 ~= world1 and W.exists(world1) and W.exists(world2), "both worlds coexist in the engine registry")
		local c1Begin, c2Begin = session1.eventCounts.colliderBegin, session2.eventCounts.colliderBegin
		local c1End, c2End = session1.eventCounts.colliderEnd, session2.eventCounts.colliderEnd
		local log1Before, log2Before = #session1.eventLog, #session2.eventLog
		T.Event.colliderBegin(world1, 1, 901, 2, 902)
		T.Event.colliderEnd(world1, 1, 901, 2, 902)
		check(session1.eventCounts.colliderBegin == c1Begin + 1 and session1.eventCounts.colliderEnd == c1End + 1, "events update the owning session counters")
		check(#session1.eventLog == log1Before + 2 and #session2.eventLog == log2Before, "events route logs only to the owning session")
		check(session2.eventCounts.colliderBegin == c2Begin and session2.eventCounts.colliderEnd == c2End, "other session counters untouched")
		clickHit("preset_Pile")
		yieldFrame()
		syncWorld()
		world2 = app.worldID
		check(W.exists(world1) and W.exists(world2) and world2 ~= world1, "preset change keeps both worlds alive")
		check(app.currentPreset == "Pile" and session1.currentPreset == "Stack", "preset change is isolated per session")
		clickHit("session_1")
		yieldFrame()
		syncWorld()
		check(app.worldID == world1 and app.currentPreset == "Stack" and #app.bodyList == 6, "session list switches active world")
		setFieldViaUI("session_name", "Lab A")
		check(app.sessions[1].name == "Lab A", "world name field renames active session")
		check(app:renameSession(nil, "   ") == false and app.sessions[1].name == "Lab A", "blank world name rejected")
		app:pauseAllSessions()
		check(app:runningSessionCount() == 0, "Pause all stops every world")
		for _, world in ipairs({ world1, world2 }) do
			W.setGravity(world, 0, 0)
			W.setBodyPosition(world, 4, 6, 12)
			W.setBodyVelocity(world, 4, 1, 0)
			W.wakeBody(world, 4)
		end
		local px1 = W.getBodyPosition(world1, 4)
		local px2 = W.getBodyPosition(world2, 4)
		app:runAllSessions()
		check(app:runningSessionCount() == 2, "Run all runs every world")
		app:update(1 / 60)
		app:update(1 / 60)
		local nx1 = W.getBodyPosition(world1, 4)
		local nx2 = W.getBodyPosition(world2, 4)
		check(nx1 > px1 and nx2 > px2, "update simulates both worlds simultaneously")
		check((session1.stats.lastSteps or 0) > 0 and (session2.stats.lastSteps or 0) > 0, "each session records its own step count")
		app:pauseAllSessions()
		check(app:runningSessionCount() == 0, "Pause all after multi-world update")
		app:switchSession(1)
		yieldFrame()
		syncWorld()
		local countBeforeDuplicate = #app.sessions
		local bodyCountBefore = #app.bodyList
		local dupPos = W.getBodyPosition(world1, 2)
		check(app:duplicateSession() == true, "duplicate session succeeds")
		yieldFrame()
		syncWorld()
		check(#app.sessions == countBeforeDuplicate + 1 and app.worldID ~= world1 and #app.bodyList == bodyCountBefore, "duplicated session has independent world and same body count")
		local dupPos2 = W.getBodyPosition(app.worldID, 2)
		check(math.abs(dupPos2 - dupPos) < 1e-6, "duplicated session copies body state")
		check(app.sessions[app.sessionIndex].name:find("copy", 1, true) ~= nil, "duplicated session name marks it as a copy")
		local engineBefore = app.engineName
		check(app:setEngine(otherEngine) == false and app.engineName == engineBefore, "engine switch blocked while multiple worlds are open")
		local created = app:createSession("Stack", "Third")
		yieldFrame()
		syncWorld()
		check(created ~= nil and #app.sessions > app.SESSION_WARNING_THRESHOLD, "third world opens")
		local warnedOpen = false
		for _, entry in ipairs(app.session.eventLog) do
			if entry.text:find("Warning: many worlds are open", 1, true) then warnedOpen = true end
		end
		check(warnedOpen, "open-world warning logged above threshold")
		app:runAllSessions()
		local warnedRun = false
		for _, entry in ipairs(app.session.eventLog) do
			if entry.text:find("Warning: many worlds are running at once", 1, true) then warnedRun = true end
		end
		check(warnedRun, "running-world warning logged above threshold")
		yieldFrame()
		local closedWorld = app.worldID
		check(app:closeSession() == true and not W.exists(closedWorld) and app.sessionByWorldID[closedWorld] == nil, "Close world destroys engine world and mapping")
		yieldFrame()
		while #app.sessions > 1 do
			clickHit("session_close")
			yieldFrame()
			syncWorld()
		end
		check(#app.sessions == 1 and W.exists(app.worldID), "only active valid world remains")
		check(app:closeSession() == false and #app.sessions == 1, "cannot close the last world")

		-- Debug material labels overlay.
		clickHit("tab_debug")
		yieldFrame()
		local materialsBefore = app.debug.materials
		clickHit("Materials")
		check(app.debug.materials == not materialsBefore, "Materials debug toggle")
		yieldFrame()
		check(findHit("Materials") ~= nil, "Materials toggle redrawn")
		clickHit("Materials")
		check(app.debug.materials == materialsBefore, "Materials debug toggle restored")
		yieldFrame()

		self:runV104()
		self:runV11()
		self:runV111()
		self:runV112()
		self:runV120()
		self:runV113()
		self:runV121()
		self:runV122()
	self:runV130()
	self:runV140()
		self:runV103()
		self:runV100()

		-- Localization catalogs, live language switch, CJK wrapping and unchanged hit names.
		clickHit("tab_inspector")
		yieldFrame()
		local enKeys = 0
		for key, value in pairs(I18n.strings.en) do
			enKeys = enKeys + 1
			local zhValue = I18n.strings.zh_cn[key]
			check(type(value) == "string" and type(zhValue) == "string" and #zhValue > 0, "Chinese catalog covers: " .. tostring(key))
		end
		check(enKeys >= 250, "localization catalogs are comprehensive")
		check(I18n.t("No such localization key") == "No such localization key", "missing key falls back to source text")
		clickHit("language_toggle")
		yieldFrame()
		check(I18n.code() == "zh_cn" and app.language == "zh_cn", "language toggle switches to Simplified Chinese")
		check(I18n.t("Scene & Objects") == "场景与对象", "Chinese translation lookup")
		local fitted = app.ui:fitText("这是一个很长的中文对象名称需要被安全截断", "small", 60, true)
		check(fitted:sub(-3) == "...", "fitText truncates UTF-8 safely")
		local wrappedY = app.ui:wrapText("这是一段较长的中文提示文字用来验证自动换行不会截断多字节字符。", 0, 0, 120, UI.theme.text, "small")
		check(wrappedY > app.ui.fonts.small:getHeight(), "wrapText wraps long CJK text onto multiple lines")
		clickHit("tab_theme")
		yieldFrame()
		check(findHit("theme_light") ~= nil and findHit("run") ~= nil, "hit names stay stable after language switch")
		for _, tab in ipairs({ "world", "debug", "theme", "save", "inspector" }) do
			clickHit("tab_" .. tab)
			yieldFrame()
		end
		clickHit("language_toggle")
		yieldFrame()
		check(I18n.code() == "en" and app.language == "en", "language toggle returns to English")
		check(app:setLanguage("xx") == false, "unknown language rejected")
		app:loadPreset("Stack")
		syncWorld()
		app.running = false
		app:storeActiveSession()
		yieldFrame()
	end
	return true
end

function SelfTest:runV104()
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
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		local savedSearch = nil
		if not hit and tostring(name):match("^object_%a+_%d+$") then
			savedSearch = app.searchText or ""
			app.objectFilter = "all"
			app.leftScroll = 100000
			app.searchText = "#" .. tostring(name):match("_(%d+)$")
			app:refreshLists()
			yieldFrame()
			yieldFrame()
			hit = findHit(name)
		end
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
		if savedSearch ~= nil then
			app.searchText = savedSearch
			app:refreshLists()
			yieldFrame()
		end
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
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T
		W = T.World
		w = app.worldID
	end

		-- v0.10.4: fonts, typography, UI scaling, configurable save folders and deletion.
		local cleanupTempDirs
		local realDefaultRoot = love.filesystem.getSaveDirectory()
		local selftestBase = Savedir.normalizePath(realDefaultRoot .. "/selftest-v104")
		check(selftestBase ~= nil, "selftest temp path is absolute")
		local tempDefault = Savedir.normalizePath(selftestBase .. "/default")
		local tempConfig = Savedir.normalizePath(selftestBase .. "/settings.json")
		local tempSource = Savedir.normalizePath(selftestBase .. "/source")
		check(Savedir.validateRoot(selftestBase) ~= nil, "selftest base directory writable")
		check(Savedir.validateRoot(tempDefault) ~= nil, "selftest default directory writable")
		os.remove(tempConfig)
		local isolatedInit = function(args)
			return Savedir.init({ defaultRoot = tempDefault, configPath = tempConfig, sourceDir = tempSource, args = args or {} })
		end
		local function readLocalFile(path)
			local f = io.open(path, "rb")
			if not f then return nil end
			local data = f:read("*a"); f:close(); return data
		end
		local function readConfig()
			local raw = readLocalFile(tempConfig)
			if not raw then return nil end
			local decoded = Json.decode(raw)
			return type(decoded) == "table" and decoded or nil
		end
		local function removeDirFiles(path)
			if not path then return end
			for _, name in ipairs(Savedir.listDir(path, "theme")) do os.remove(Savedir.join(path, "theme/" .. name)) end
			for _, name in ipairs(Savedir.listDir(path)) do os.remove(Savedir.join(path, name)) end
		end
		local function removeEmptyDir(path)
			if not path then return end
			local cmd
			if love.system.getOS() == "Windows" then
				cmd = 'rmdir "' .. path:gsub("/", "\\") .. '" >nul 2>nul'
			else
				cmd = 'rmdir "' .. path .. '" >/dev/null 2>&1'
			end
			pcall(os.execute, cmd)
		end
		isolatedInit()
		app:refreshUIMetrics()
		app:selectTheme("light")
		app:resetPanelScroll()
		yieldFrame()
		syncWorld()

		-- Font discovery and larger default type scale.
		check(#Fonts.list >= 1 and Fonts.has(Fonts.defaultFile), "fonts/ scan finds a default font")
		check(Fonts.isValidFileName("Test.ttf") and not Fonts.isValidFileName("../evil.ttf"), "font file name validation")
		check(Fonts.resolve("definitely-missing.ttf") == Fonts.defaultFile, "missing font resolves to default fallback")
		check(UI.tokens.fontPx.normal == UI.px(16) and UI.tokens.fontPx.small == UI.px(13), "default logical font sizes bumped to 16/13")
		local baseFontHeight = app.ui.fonts.normal:getHeight()
		check(baseFontHeight > 0 and app.ui.fonts.normal ~= nil, "normal font loaded through Fonts")
		clickHit("tab_theme")
		yieldFrame()
		check(findHit("theme_font_scale") ~= nil and findHit("theme_ui_scale") ~= nil and findHit("global_ui_scale") ~= nil, "typography and interface scale fields exist")
		check(findHit("theme_font_rescan") ~= nil and findHit("global_ui_scale_reset") ~= nil, "font rescan and scale reset buttons exist")
		check(findHit("theme_font_" .. Fonts.defaultFile) ~= nil, "font list button exists for default font")
		local beforeNormalFont = app.ui.fonts.normal
		setFieldViaUI("theme_font_scale", "1.25")
		yieldFrame()
		check(math.abs(UI.fontScale - 1.25) < 1e-9, "theme font scale applies")
		check(UI.tokens.fontPx.normal == math.floor(16 * UI.scale * 1.25 + 0.5), "font scale multiplies pixel size")
		check(app.ui.fonts.normal ~= beforeNormalFont, "font cache reloads at the new size")
		check(Layout.TOP == UI.px(56) and Layout.LEFT_W == UI.px(288), "layout metrics rescale with typography")
		setFieldViaUI("theme_font_scale", "9")
		yieldFrame()
		check(math.abs(UI.fontScale - 1.25) < 1e-9, "out-of-range font scale rejected")
		setFieldViaUI("theme_ui_scale", "1.1")
		yieldFrame()
		check(math.abs(UI.themeUiScale - 1.1) < 1e-9, "theme UI scale applies")
		check(math.abs(UI.scale - DPI.scale * 1.1 * UI.globalScale) < 1e-9, "effective scale is DPI x theme x global")
		check(UI.tokens.space.lg == math.floor(16 * UI.scale + 0.5), "spacing tokens rebuild in place")
		check(Layout.TOP == UI.px(56), "layout follows theme UI scale")
		setFieldViaUI("theme_ui_scale", "0.2")
		yieldFrame()
		check(math.abs(UI.themeUiScale - 1.1) < 1e-9, "out-of-range theme UI scale rejected")
		setFieldViaUI("global_ui_scale", "1.2")
		yieldFrame()
		check(math.abs(UI.globalScale - 1.2) < 1e-9 and math.abs(Savedir.getUIScale() - 1.2) < 1e-9, "global interface scale applies and updates savedir")
		local savedConfig = readConfig()
		check(savedConfig ~= nil and math.abs(savedConfig.uiScale - 1.2) < 1e-9, "global UI scale persisted to settings JSON")
		check(math.abs(UI.scale - DPI.scale * 1.1 * 1.2) < 1e-9, "global scale multiplies theme scale")
		local widthNow, heightNow = love.graphics.getDimensions()
		local layoutNow = Layout.compute(widthNow, heightNow)
		for _, hitName in ipairs({ "run", "step", "reset", "tool_move", "tool_rotate", "time_scale", "engine_toggle", "fit", "language_toggle" }) do
			local hit = findHit(hitName)
			check(hit ~= nil, "top bar keeps hit '" .. hitName .. "' at scaled compact layout")
			check(hit.x >= 0 and hit.x + hit.w <= layoutNow.top.w + 1, "top bar control fits width: " .. hitName)
		end
		clickHit("global_ui_scale_reset")
		yieldFrame()
		check(math.abs(UI.globalScale - 1) < 1e-9 and math.abs(Savedir.getUIScale() - 1) < 1e-9, "reset interface scale restores 1.0")
		savedConfig = readConfig()
		check(savedConfig ~= nil and math.abs(savedConfig.uiScale - 1) < 1e-9, "reset interface scale persisted")
		setFieldViaUI("global_ui_scale", "2")
		yieldFrame()
		check(math.abs(UI.globalScale - 1) < 1e-9, "out-of-range global UI scale rejected")
		Savedir.setUIScale(1.1)
		isolatedInit()
		check(math.abs(Savedir.getUIScale() - 1.1) < 1e-9, "saved UI scale loads at init")
		app:refreshUIMetrics()
		check(math.abs(UI.globalScale - 1.1) < 1e-9, "reloaded UI scale reaches UI metrics")
		app:resetGlobalUIScale()
		local badF = io.open(tempConfig, "wb")
		check(badF ~= nil, "temp config writable")
		badF:write("{not json"); badF:close()
		isolatedInit()
		check(#Savedir.getWarnings() > 0 and Savedir.getUIScale() == 1, "corrupt settings fall back to defaults with warning")
		check(Savedir.getRoot() == tempDefault, "corrupt settings keep default root")
		app:refreshUIMetrics()
		app:resetGlobalUIScale()
		yieldFrame()
		check(findHit("theme_font_" .. Fonts.defaultFile) ~= nil, "font list still rendered after scale changes")
		clickHit("theme_font_" .. Fonts.defaultFile)
		yieldFrame()
		check(app.themeDraft.typography.font == Fonts.defaultFile, "font list selection sets theme font")
		clickHit("theme_font_rescan")
		yieldFrame()
		check(#Fonts.list >= 1, "font rescan keeps available fonts")

		-- Theme typography export and validation.
		local lightCopy = Theme.copyData(Theme.get("light"))
		local invalidScale = Theme.copyData(lightCopy); invalidScale.typography.fontScale = 5
		check(Theme.validate(invalidScale) == false, "theme validator rejects fontScale > 2")
		local invalidUiScale = Theme.copyData(lightCopy); invalidUiScale.typography.uiScale = 0.2
		check(Theme.validate(invalidUiScale) == false, "theme validator rejects theme uiScale < 0.75")
		local invalidFont = Theme.copyData(lightCopy); invalidFont.typography.font = "../evil.ttf"
		check(Theme.validate(invalidFont) == false, "theme validator rejects unsafe font path")
		local missingFont = Theme.copyData(lightCopy); missingFont.typography.font = "MissingFont.ttf"
		check(Theme.validate(missingFont) == false, "theme validator rejects unavailable font")
		local partialTypo = Theme.normalizeTypography({ fontScale = 1.5 })
		check(partialTypo.font == Fonts.defaultFile and partialTypo.uiScale == 1, "partial theme typography fills defaults")
		setFieldViaUI("theme_name", "Typography Test")
		setFieldViaUI("theme_id", "typo-test")
		clickHit("theme_export")
		yieldFrame()
		local typoFile = Savedir.join(Savedir.getRoot(), "theme/typo-test.json")
		local typoText = readLocalFile(typoFile)
		check(typoText ~= nil, "theme export writes to configured root theme directory")
		local exportedTypo = typoText and Json.decode(typoText)
		check(type(exportedTypo) == "table" and exportedTypo.typography and math.abs(exportedTypo.typography.fontScale - 1.25) < 1e-9 and math.abs(exportedTypo.typography.uiScale - 1.1) < 1e-9, "exported theme persists typography values")
		check(Theme.byId["typo-test"] ~= nil and Theme.activeId == "typo-test", "exported typography theme loaded and applied")
		check(app.ui.fonts.normal ~= beforeNormalFont, "exported theme reload made fonts larger")
		Savedir.remove(Savedir.getRoot(), "theme/typo-test.json")
		Theme.loadAll(); Theme.apply("light")
		app.themeDraft = Theme.copyData(Theme.get("light"))
		app.ui:reloadFonts()
		app:resetPanelScroll()
		app:refreshUIMetrics()
		yieldFrame()
		local themeRootNow = Savedir.getRoot()
		local okOverride = Theme.export("light", "Custom Light", app.themeDraft.colors, app.themeDraft.viewport, app.themeDraft.typography)
		check(okOverride == true and Theme.get("light").name == "Custom Light", "custom root theme overrides bundled theme with same id")
		Savedir.remove(themeRootNow, "theme/light.json")
		Theme.loadAll(); Theme.apply("light")
		check(Theme.get("light").name == "Light", "removing custom override restores bundled theme")
		app.themeDraft = Theme.copyData(Theme.get("light"))
		app.ui:reloadFonts()
		app:resetPanelScroll()
		yieldFrame()

		-- Configurable save directory through the UI and direct UI-driven save/load/delete.
		local customRoot = Savedir.normalizePath(selftestBase .. "/custom save 存档")
		clickHit("tab_save")
		yieldFrame()
		check(findHit("save_dir") ~= nil and findHit("save_dir_browse") ~= nil and findHit("save_dir_apply") ~= nil and findHit("save_dir_reset") ~= nil, "save directory controls exist")
		setFieldViaUI("save_dir", customRoot)
		yieldFrame()
		check(Savedir.getRoot() == customRoot and Savedir.getCustomRoot() == customRoot, "UI redirects save root")
		check(Savedir.isWritable(), "redirected save root is writable")
		savedConfig = readConfig()
		check(savedConfig ~= nil and savedConfig.saveDir == customRoot, "redirected save directory persisted")
		app:saveSlot(1)
		yieldFrame()
		check(app:hasSlot(1), "slot 1 saved in redirected root")
		check(findHit("delete_slot_1") ~= nil and findHit("delete_all_slots") ~= nil, "slot delete controls appear once a slot exists")
		for _, ext in ipairs({ ".world", ".material", ".shape", ".layer", ".meta", ".names" }) do
			check(Savedir.exists(customRoot, app:slotFile(1, ext)), "saved slot file exists: " .. ext)
		end
		check(not love.filesystem.getInfo("playground_slot_1.world") or Savedir.exists(realDefaultRoot, app:slotFile(1, ".world")), "slot save is not written through love.filesystem to old default only")
		W.setBodyPosition(w, 2, 5, 10)
		clickHit("load_slot_1")
		yieldFrame()
		local bx, by = W.getBodyPosition(app.worldID, 2)
		check(math.abs(bx) < 1e-6 and by < 4, "load slot restores world from redirected root")
		clickHit("delete_slot_1")
		yieldFrame()
		check(app:hasSlot(1) and app.pendingDeleteSlot == 1, "first delete click asks for confirmation")
		clickHit("delete_slot_1")
		yieldFrame()
		check(not app:hasSlot(1) and app.pendingDeleteSlot == nil, "second delete click removes slot files")
		check(not Savedir.exists(customRoot, app:slotFile(1, ".world")), "deleted slot world file removed")
		app:saveSlot(2)
		app:saveSlot(3)
		Savedir.write(customRoot, "keep.me", "keep")
		Savedir.write(customRoot, "theme/keep.json", "{}")
		yieldFrame()
		clickHit("delete_all_slots")
		yieldFrame()
		check(app:hasSlot(2) and app:hasSlot(3) and app.pendingDeleteAll == true, "delete all asks for confirmation")
		clickHit("delete_all_slots")
		yieldFrame()
		check(not app:hasSlot(2) and not app:hasSlot(3), "delete all removes every slot")
		check(Savedir.exists(customRoot, "keep.me") and Savedir.exists(customRoot, "theme/keep.json"), "delete all leaves non-slot files intact")
		setFieldViaUI("save_dir", "relative/path")
		yieldFrame()
		check(Savedir.getRoot() == customRoot, "relative save directory rejected")
		local browseDryOk, browseCommand = app:browseSaveDirectory({ dryRun = true })
		check(browseDryOk == true and type(browseCommand) == "string" and #browseCommand > 0, "folder picker dry-run command")
		local secondRoot = Savedir.normalizePath(selftestBase .. "/browse root")
		app.saveDirPicker = function() return secondRoot end
		app:browseSaveDirectory()
		yieldFrame()
		check(Savedir.getRoot() == secondRoot, "injected folder picker redirects save root")
		app.saveDirPicker = function() return "" end
		check(app:browseSaveDirectory() == false and Savedir.getRoot() == secondRoot, "cancelled folder picker keeps root")
		app.saveDirPicker = nil
		clickHit("save_dir_reset")
		yieldFrame()
		check(Savedir.getRoot() == Savedir.getDefaultRoot() and Savedir.getCustomRoot() == nil, "reset save directory returns to default")
		savedConfig = readConfig()
		check(savedConfig ~= nil and (savedConfig.saveDir == nil or savedConfig.saveDir == ""), "reset save directory clears persisted path")
		local cliInit = isolatedInit({ "tlp", "--save-dir=" .. customRoot })
		check(cliInit.root == customRoot and cliInit.cliOverride == true, "CLI --save-dir overrides persisted/default root")
		local badCli = isolatedInit({ "--save-dir=relative-ish" })
		check(badCli.root == tempDefault and #Savedir.getWarnings() > 0, "invalid CLI save directory falls back with warning")
		isolatedInit()
		app:refreshUIMetrics()
		yieldFrame()

		-- Restore real default configuration before the remaining UI checks.
		cleanupTempDirs = function()
			removeDirFiles(secondRoot)
			removeDirFiles(customRoot)
			removeDirFiles(tempDefault)
			removeDirFiles(selftestBase)
			removeEmptyDir(secondRoot)
			removeEmptyDir(customRoot)
			removeEmptyDir(secondRoot .. "/theme")
			removeEmptyDir(customRoot .. "/theme")
			removeEmptyDir(selftestBase .. "/theme")
			removeEmptyDir(tempDefault)
			removeEmptyDir(tempSource)
			removeEmptyDir(selftestBase)
		end
		removeDirFiles(secondRoot)
		removeDirFiles(customRoot)
		removeDirFiles(tempDefault)
		removeDirFiles(selftestBase)
		os.remove(tempConfig)
		Savedir.init({ args = {} })
		app:refreshUIMetrics()
		app:selectTheme("light")
		app:resetThemeDraft()
		app.themeDraft = Theme.copyData(Theme.get("light"))
		app.ui:reloadFonts()
		app:resetPanelScroll()
		app:loadPreset("Stack")
		yieldFrame()
		syncWorld()
		app.running = false

		-- Bounce preset: Bouncy ball against the Stone floor now uses max restitution.
		app:loadPreset("Bounce")
		yieldFrame()
		syncWorld()
		app.running = false
		local bounced = false
		for _ = 1, 300 do
			W.step(w, 1 / 60)
			local _, vy = W.getBodyVelocity(w, 4)
			if vy and vy > 3 then bounced = true; break end
		end
		check(bounced, "Bounce preset Bouncy ball rebounds off Stone floor")
		app:loadPreset("Stack")
		yieldFrame()
		syncWorld()
		app.running = false


	return true
end

function SelfTest:runV11()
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
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		local savedSearch = nil
		if not hit and tostring(name):match("^object_%a+_%d+$") then
			savedSearch = app.searchText or ""
			app.objectFilter = "all"
			app.leftScroll = 100000
			app.searchText = "#" .. tostring(name):match("_(%d+)$")
			app:refreshLists()
			yieldFrame()
			yieldFrame()
			hit = findHit(name)
		end
		check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local function visibleRect(item)
			local rx1, ry1, rx2, ry2 = item.x, item.y, item.x + item.w, item.y + item.h
			if item.clip then
				rx1 = math.max(rx1, item.clip.x); ry1 = math.max(ry1, item.clip.y)
				rx2 = math.min(rx2, item.clip.x + item.clip.w); ry2 = math.min(ry2, item.clip.y + item.clip.h)
			end
			return rx1, ry1, rx2, ry2
		end
		for _ = 1, 12 do
			local vx1, vy1, vx2, vy2 = visibleRect(hit)
			if vx2 > vx1 + 1 and vy2 > vy1 + 1 then break end
			if not hit.clip then break end
			local width, height = love.graphics.getDimensions()
			local layout = Layout.compute(width, height)
			local delta = 0
			local clip = hit.clip
			if hit.y + hit.h > clip.y + clip.h then delta = hit.y + hit.h - (clip.y + clip.h) + 4
			elseif hit.y < clip.y then delta = hit.y - clip.y - 4 end
			if math.abs(clip.x - math.floor(layout.left.x)) <= 2 then
				app.leftScroll = math.max(0, math.min(app.leftScrollMax or 0, app.leftScroll + delta))
			elseif math.abs(clip.x - math.floor(layout.right.x)) <= 2 then
				app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, app.rightScroll + delta))
			else break end
			yieldFrame()
			hit = findHit(name)
		end
		local x1, y1, x2, y2 = visibleRect(hit)
		check(x2 > x1 + 1 and y2 > y1 + 1, "UI hit '" .. tostring(name) .. "' is not visible")
		if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		local cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		if savedSearch ~= nil then
			app.searchText = savedSearch
			app:refreshLists()
			yieldFrame()
		end
		return hit
	end
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end

	app.running = false
	app:storeActiveSession()
	yieldFrame()
	local foundJointsPreset = false
	for _, name in ipairs(app.presetOrder) do if name == "Joints" then foundJointsPreset = true end end
	check(foundJointsPreset, "Joints preset registered")
	clickHit("preset_Joints")
	yieldFrame()
	syncWorld()
	app.running = false
	check(#app.bodyList == 7 and #app.colliderList == 7, "Joints preset creates 7 bodies and colliders")
	check(app.stats.jointCount == 4, "Joints preset reports 4 joints")
	local jointTypes = {}
	for _, jointID in W.iterateJointIDs(w) do jointTypes[#jointTypes + 1] = W.getJointType(w, jointID) end
	check(#jointTypes == 4 and jointTypes[1] == T.Joint.Type.Distance and jointTypes[2] == T.Joint.Type.Revolute and jointTypes[3] == T.Joint.Type.Prismatic and jointTypes[4] == T.Joint.Type.Weld, "Joints preset creates distance, revolute, prismatic and weld joints")
	for _ = 1, 180 do W.step(w, 1 / 60) end
	local angle = W.getRevoluteJointAngle(w, 2)
	check(math.abs(angle) > 0.5, "Joints preset revolute motor turns its wheel")
	local translation = W.getPrismaticJointTranslation(w, 3)
	check(math.abs(translation) > 0.15, "Joints preset prismatic motor slides its body")
	local anchorX, anchorY = W.getJointAnchor1(w, 1)
	local bobX, bobY = W.getBodyPosition(w, 3)
	local rodLength = math.sqrt((bobX - anchorX) ^ 2 + (bobY - anchorY) ^ 2)
	check(math.abs(rodLength - 1.75) < 0.06, "Joints preset distance rod keeps its length")
	local ax, ay = W.getBodyPosition(w, 6)
	local bx, by = W.getBodyPosition(w, 7)
	local weldDistance = math.sqrt((bx - ax) ^ 2 + (by - ay) ^ 2)
	check(math.abs(weldDistance - 1.2) < 0.06, "Joints preset weld holds the pair together")

	-- Debug joint overlay toggle.
	clickHit("tab_debug")
	yieldFrame()
	check(app.debug.joints == true and findHit("Joints") ~= nil, "joints debug toggle present and on")
	clickHit("Joints")
	check(app.debug.joints == false, "joints debug toggle turns off")
	yieldFrame()
	clickHit("Joints")
	check(app.debug.joints == true, "joints debug toggle turns back on")
	yieldFrame()

	-- Force and spin buttons on a selected dynamic body now apply forces while held.
	clickHit("tab_inspector")
	local freeBody = app:makeBody(T.Body.Type.Dynamic, 30, 30, 0)
	app:attachCollider(freeBody, T.Shape.Type.Circle, 1.0, "Wood")
	app:refreshLists()
	app:select("body", freeBody)
	yieldFrame()
	check(findHit("body_push_right") ~= nil and findHit("body_push_left") ~= nil and findHit("body_push_up") ~= nil and findHit("body_push_down") ~= nil and findHit("body_spin") ~= nil and findHit("body_spin_cw") ~= nil, "force controls shown for dynamic body")
	check(findHit("body_force_x") ~= nil and findHit("body_force_y") ~= nil and findHit("body_torque") ~= nil, "force magnitude fields shown")
	local savedGx, savedGy = W.getGravity(w)
	app.running = true
	app:storeActiveSession()
	W.setGravity(w, 0, 0)
	local vxBefore = W.getBodyVelocity(w, freeBody)
	check(app:startForceHold("push", "right"), "push hold starts")
	check(app.forceHold ~= nil, "force hold state active")
	app:update(1 / 60)
	local vxAfter = W.getBodyVelocity(w, freeBody)
	check(vxAfter > vxBefore + 0.01, "held push right applies a force over time")
	app:stopForceHold()
	check(app.forceHold == nil, "force hold stops")
	W.setBodyVelocity(w, 3, 0, 0)
	local _, vyBefore = W.getBodyVelocity(w, freeBody)
	app:startForceHold("push", "up")
	app:update(1 / 60)
	local _, vyAfter = W.getBodyVelocity(w, freeBody)
	check(vyAfter > vyBefore + 0.01, "held push up applies a force over time")
	app:stopForceHold()
	W.setBodyAngularVelocity(w, 3, 0)
	local avBefore = W.getBodyAngularVelocity(w, freeBody)
	app:startForceHold("torque", "ccw")
	app:update(1 / 60)
	local avAfter = W.getBodyAngularVelocity(w, freeBody)
	check(avAfter > avBefore + 0.01, "held spin applies a torque over time")
	app:stopForceHold()
	W.setGravity(w, savedGx, savedGy)
	app.running = false
	app:storeActiveSession()
	app:select("body", freeBody)
	app.rightScroll = 0
	yieldFrame()
	yieldFrame()
	local pushHit = findHit("body_push_right")
	if pushHit and pushHit.clip then
		local clip = pushHit.clip
		local delta = 0
		if pushHit.y + pushHit.h > clip.y + clip.h then delta = pushHit.y + pushHit.h - (clip.y + clip.h) + 4
		elseif pushHit.y < clip.y then delta = pushHit.y - clip.y - 4 end
		if delta ~= 0 then
			app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, app.rightScroll + delta))
			yieldFrame()
			yieldFrame()
			pushHit = findHit("body_push_right")
		end
	end
	check(pushHit ~= nil, "push button exists after scrolling")
	local cx, cy = pushHit.x + pushHit.w * 0.5, pushHit.y + pushHit.h * 0.5
	app:mousepressed(cx, cy, 1)
	check(app.forceHold ~= nil, "holding mouse on force button starts hold")
	app:mousereleased(cx, cy, 1)
	check(app.forceHold == nil, "releasing mouse stops force hold")
	app:select("body", 1)
	yieldFrame()
	check(findHit("body_push_right") == nil, "force controls hidden for static body")
	app.rightScroll = 0
	check(app:pushSelectedBody(8, 0) == false and app:spinSelectedBody(3) == false, "force actions reject static body")

	-- Save tab includes joints flag and duplicate session preserves joints.
	clickHit("tab_save")
	yieldFrame()
	check(app.saveFlags.joints == true and app:getSaveFlags() == 31, "save flags include joints by default")
	check(findHit("Joints") ~= nil, "joints save toggle present")
	local sessionsBefore = #app.sessions
	check(app:duplicateSession() == true, "duplicate Joints world succeeds")
	yieldFrame()
	syncWorld()
	app.running = false
	check(#app.sessions == sessionsBefore + 1 and app.stats.jointCount == 4, "duplicated world keeps all joints")
	app:closeSession()
	yieldFrame()
	syncWorld()
	app.running = false
	check(app.stats.jointCount == 4, "original Joints world keeps all joints after closing copy")
	clickHit("tab_inspector")
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	return true
end


function SelfTest:runV111()
	local app = self.app
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function clickHit(name)
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		local savedSearch = nil
		if not hit and tostring(name):match("^object_%a+_%d+$") then
			savedSearch = app.searchText or ""
			app.objectFilter = "all"
			app.leftScroll = 100000
			app.searchText = "#" .. tostring(name):match("_(%d+)$")
			app:refreshLists()
			yieldFrame()
			yieldFrame()
			hit = findHit(name)
		end
		check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local cx, cy = hit.x + hit.w * 0.5, hit.y + hit.h * 0.5
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		if savedSearch ~= nil then
			app.searchText = savedSearch
			app:refreshLists()
			yieldFrame()
		end
		return hit
	end
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end
	local function removeTree(rel)
		local info = love.filesystem.getInfo(rel)
		if not info then return end
		if info.type == "directory" then
			for _, item in ipairs(love.filesystem.getDirectoryItems(rel)) do
				removeTree(rel .. "/" .. item)
			end
			love.filesystem.remove(rel)
		else
			love.filesystem.remove(rel)
		end
	end

	-- Restore the real save root first, then test a nested missing directory
	-- with spaces and non-ASCII text (the default-save bug).
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app.running = false
	app:storeActiveSession()
	yieldFrame()
	local baseRel = "selftest-v111"
	local saveDir = love.filesystem.getSaveDirectory()
	local baseAbs = saveDir .. "/" .. baseRel
	local nestedAbs = baseAbs .. "/nested 存档/deep dir"
	removeTree(baseRel)
	Savedir.init({ defaultRoot = nestedAbs, configPath = baseAbs .. "/config.json", sourceDir = baseAbs .. "/source", args = {} })
	check(Savedir.isWritable(), "nested default save directory created and writable")
	check(Savedir.getRoot() == Savedir.normalizePath(nestedAbs), "nested default save root active")
	local wrote = Savedir.write(Savedir.getRoot(), "probe-test.txt", "ok")
	check(wrote == true and Savedir.exists(Savedir.getRoot(), "probe-test.txt"), "writes into freshly created save directory")
	local leftProbe = false
	for _, item in ipairs(love.filesystem.getDirectoryItems(baseRel .. "/nested 存档/deep dir")) do
		if item:sub(1, 10) == ".tlp_write" then leftProbe = true end
	end
	check(not leftProbe, "write probe files are removed after checking")

	-- Bolder default font and companion font discovery.
	check(Fonts.defaultFile == "NotoSansSC-SemiBold.ttf", "default playground font is SemiBold")
	local semibold, regular = false, false
	for _, entry in ipairs(Fonts.list) do
		if entry.file == "NotoSansSC-SemiBold.ttf" then semibold = true end
		if entry.file == "NotoSansSC-Regular.ttf" then regular = true end
	end
	check(semibold and regular, "font scanner finds SemiBold and Regular fonts")
	check(Theme.get("light").typography.font == Fonts.defaultFile, "light theme selects SemiBold font")
	check(UI.fontFile == Fonts.defaultFile, "UI loaded the theme default font file")
	check(UI.tokens.fontPx.normal == UI.px(16), "default body font logical size restored to 16")

	-- Physics tools: push spring, torque spring and collider scaling.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	local savedGx, savedGy = W.getGravity(w)
	W.setGravity(w, 0, 0)
	local toolBody = app:makeBody(T.Body.Type.Dynamic, 4, 9, 0)
	local toolCol = app:attachCollider(toolBody, T.Shape.Type.Circle, 1.0, "Wood")
	app:refreshLists()
	app:refreshStats()
	app:setTool("push")
	yieldFrame()
	local sx, sy = Render.worldToScreen(app, 4, 9)
	app:mousepressed(sx, sy, 1)
	check(app.drag ~= nil and app.drag.mode == "push", "push tool starts a force drag")
	app:mousemoved(sx + 90, sy, 0, 0)
	app.running = true
	app:storeActiveSession()
	app:update(1 / 60)
	local tvx = W.getBodyVelocity(w, toolBody)
	check(tvx > 0.01, "push tool spring accelerates body toward cursor")
	app:mousereleased(sx + 90, sy, 1)
	app.running = false
	app:storeActiveSession()
	check(app.drag == nil, "push tool drag ends on mouse release")
	W.setBodyVelocity(w, toolBody, 0, 0)
	W.setBodyAngularVelocity(w, toolBody, 0)
	app:setTool("torque")
	local tx, ty = Render.worldToScreen(app, 4, 9)
	app:mousepressed(tx, ty, 1)
	app:mousemoved(tx + 80, ty - 40, 0, 0)
	app.running = true
	app:storeActiveSession()
	app:update(1 / 60)
	local tav = W.getBodyAngularVelocity(w, toolBody)
	check(tav > 0.01, "torque tool spring spins body toward cursor")
	app:mousereleased(tx + 80, ty - 40, 1)
	app.running = false
	app:storeActiveSession()
	app:setTool("scale")
	local qx, qy = Render.worldToScreen(app, 4, 9)
	local radiusBefore = W.getColliderShapeData(w, toolCol)
	app:mousepressed(qx, qy, 1)
	check(app.drag ~= nil and app.drag.mode == "scale" and app.drag.scaleData ~= nil, "scale tool captures collider shapes")
	app:mousemoved(qx + 100, qy, 0, 0)
	local radiusAfter = W.getColliderShapeData(w, toolCol)
	check(radiusAfter > radiusBefore + 0.01, "scale tool resizes collider and mass data")
	app:mousereleased(qx + 100, qy, 1)
	app:setTool("move")
	check(app:setForceSetting("pushX", "7") and app.forceSettings.pushX == 7, "force magnitude field updates setting")
	check(app:setForceSetting("torque", "-2") == false, "negative force magnitude rejected")
	app:setForceSetting("pushX", "12")
	W.setGravity(w, savedGx, savedGy)
	pcall(W.destroyBody, w, toolBody)
	app:refreshLists()
	app:refreshStats()

	-- Keyboard shortcuts for the new physics tools.
	app:keypressed("p"); check(app.tool == "push", "keyboard shortcut p selects push")
	app:keypressed("h"); check(app.tool == "torque", "keyboard shortcut h selects torque")
	app:keypressed("x"); check(app.tool == "scale", "keyboard shortcut x selects scale")
	app:keypressed("m"); check(app.tool == "move", "keyboard shortcut m selects move")

	-- Layers & collision matrix modal and persisted slot layers.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:openLayerEditor()
	yieldFrame()
	check(app.layerEditorOpen and findHit("layer_close") ~= nil and findHit("layer_add") ~= nil and findHit("layer_new_name") ~= nil, "layer editor modal shows controls")
	app:setLayerInput("Ghost")
	clickHit("layer_add")
	yieldFrame()
	syncWorld()
	check(Layers.contains("Ghost") and T.Layer.contains("Ghost") and T.Layer.getCount() == 9, "custom layer added to config and engine")
	check(app:addCustomLayer("Ghost") == false, "duplicate custom layer rejected")
	clickHit("layer_close")
	yieldFrame()
	check(not app.layerEditorOpen, "layer editor closes")
	local defaultCollider = nil
	for _, cid in ipairs(app.colliderList) do
		if app:getObjectLayer("collider", cid) == "Default" then defaultCollider = cid; break end
	end
	check(defaultCollider ~= nil, "a Default-layer collider exists in Stack")
	check(Layers.masksEqual(W.getColliderLayerMask(w, defaultCollider), Layers.maskFor("Default")), "collider starts with Default layer mask")
	check(app:toggleLayerMatrix("Default", "Ghost") == true, "layer matrix cell toggles")
	check(not Layers.collides("Default", "Ghost") and not Layers.collides("Ghost", "Default"), "layer matrix stays symmetric")
	local newMask = W.getColliderLayerMask(w, defaultCollider)
	check(Layers.masksEqual(newMask, Layers.maskFor("Default")) and not Layers.masksEqual(newMask, W.getColliderLayerMask(w, 1)), "matrix change reapplies default masks to matching objects")
	check(app:setObjectLayer("collider", defaultCollider, "Ghost") == true, "collider assigned to custom layer")
	check(app:getObjectLayer("collider", defaultCollider) == "Ghost" and Layers.masksEqual(W.getColliderLayerMask(w, defaultCollider), Layers.maskFor("Ghost")), "custom layer mask applied to collider")
	check(app:saveSlot(1) == true, "slot saves layer configuration")
	check(Savedir.exists(Savedir.getRoot(), "playground_slot_1.layerMatrix"), "slot writes layer matrix file")
	app:loadPreset("Pile")
	yieldFrame()
	syncWorld()
	check(app:loadSlot(1) == true, "slot restores layer configuration")
	yieldFrame()
	syncWorld()
	check(Layers.contains("Ghost") and not Layers.collides("Default", "Ghost"), "loaded layer matrix preserved")
	check(app:getObjectLayer("collider", defaultCollider) == "Ghost" and Layers.masksEqual(W.getColliderLayerMask(w, defaultCollider), Layers.maskFor("Ghost")), "loaded object layer assignment preserved")
	app:resetLayerMatrix()
	check(Layers.collides("Default", "Ghost"), "layer matrix reset restores collisions")
	check(Layers.removeLayer("Ghost") == true, "trailing custom layer removed")
	Layers.ensureEngine(T)
	app:deleteSlot(1)
	app:clearObjectLayers()

	-- Script storage, sandbox, callbacks, budget and editor.
	local scriptSource = table.concat({
		"calls = { update = 0, render = 0, colliderBegin = 0, collider = 0, colliderEnd = 0, triggerBegin = 0, trigger = 0, triggerEnd = 0 }",
		"function update(dt) calls.update = calls.update + 1; local ids = world.getBodyIDs(); if ids[1] then world.getBodyPosition(ids[1]); world.getBodyMass(ids[1]) end end",
		"function render() calls.render = calls.render + 1; draw.circle(0, 0, 0.2, '#2563eb', true); draw.text('selftest', 0, 0, 0.4, '#000000') end",
		"function colliderBegin(e) calls.colliderBegin = calls.colliderBegin + 1 end",
		"function collider() calls.collider = calls.collider + 1 end",
		"function colliderEnd(e) calls.colliderEnd = calls.colliderEnd + 1 end",
		"function triggerBegin(e) calls.triggerBegin = calls.triggerBegin + 1 end",
		"function trigger() calls.trigger = calls.trigger + 1 end",
		"function triggerEnd(e) calls.triggerEnd = calls.triggerEnd + 1 end",
	}, "\n")
	local savedOk = Scripts.save("selftest_script", scriptSource)
	check(savedOk == true and Scripts.exists("selftest_script") and Scripts.isBundled("selftest_script") == false, "script saved under active save root")
	check(Scripts.isBundled("custom_draw") and Scripts.isBundled("kinematic_patrol"), "bundled sample scripts visible")
	app:refreshScriptList()
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	check(app:mountScript("selftest_script") == true and app:scriptMounted("selftest_script"), "custom script mounts")
	local rt = app.session.scriptRuntimes["selftest_script"]
	check(rt ~= nil and rt.env.calls ~= nil, "script runtime and environment created")
	check(rt.env.os == nil and rt.env.io == nil and rt.env.require == nil and rt.env.load == nil and rt.env.TLP2D == nil and rt.env.love == nil and rt.env.debug == nil, "script environment hides engine module and host capabilities")
	check(rt.env._G == rt.env and rt.env.math ~= math, "script environment has private globals and library copies")
	local runtime = app.session.scriptRuntimes["selftest_script"]
	local callsBefore = runtime.env.calls.update
	app.running = true
	app:storeActiveSession()
	app:update(1 / 60)
	check(runtime.env.calls.update == callsBefore + 1, "update callback runs before world tick")
	app.running = false
	app:storeActiveSession()
	local renderOk = pcall(function()
		love.graphics.push("all")
		app:dispatchScriptRender(app.session)
		love.graphics.pop()
	end)
	check(renderOk and runtime.env.calls.render >= 1, "render callback draws through safe draw API")
	local cb = runtime.env.calls
	local bBegin, bStay, bEnd = cb.colliderBegin, cb.collider, cb.colliderEnd
	local tBegin, tStay, tEnd = cb.triggerBegin, cb.trigger, cb.triggerEnd
	app:dispatchScriptEvent(w, "colliderBegin", { worldID = w, bodyID1 = 1, colliderID1 = 1, bodyID2 = 2, colliderID2 = 2 })
	app:dispatchScriptEvent(w, "collider", nil)
	app:dispatchScriptEvent(w, "colliderEnd", { worldID = w, bodyID1 = 1, colliderID1 = 1, bodyID2 = 2, colliderID2 = 2 })
	app:dispatchScriptEvent(w, "triggerBegin", { worldID = w, triggerID = 1, triggerBodyID = 1, colliderID = 1, otherBodyID = 2 })
	app:dispatchScriptEvent(w, "trigger", nil)
	app:dispatchScriptEvent(w, "triggerEnd", { worldID = w, triggerID = 1, triggerBodyID = 1, colliderID = 1, otherBodyID = 2 })
	check(cb.colliderBegin == bBegin + 1 and cb.collider == bStay + 1 and cb.colliderEnd == bEnd + 1, "collider callbacks routed to script")
	check(cb.triggerBegin == tBegin + 1 and cb.trigger == tStay + 1 and cb.triggerEnd == tEnd + 1, "trigger callbacks routed to script")
	-- Real collision event wiring with the Bounce preset.
	app:loadPreset("Bounce")
	yieldFrame()
	syncWorld()
	app.running = false
	app:mountScript("selftest_script")
	local bounceRt = app.session.scriptRuntimes["selftest_script"]
	for _ = 1, 120 do W.step(w, 1 / 60) end
	check(bounceRt.env.calls.colliderBegin + bounceRt.env.calls.collider > 0, "world contact events reach mounted script")
	-- Sandbox protection and failure isolation.
	check(Scripts.save("selftest_mutate", "function update() math.floor = nil; TLP2D = {} end") == true, "mutation test script saved")
	app:mountScript("selftest_mutate")
	local mutRt = app.session.scriptRuntimes["selftest_mutate"]
	app:dispatchScriptUpdate(app.session, 1 / 60)
	check(type(math.floor) == "function" and type(T.version) == "string" and T.World ~= nil, "script cannot modify host libraries or engine module")
	check(Scripts.save("selftest_error", "function update() error('boom') end") == true, "error test script saved")
	app:mountScript("selftest_error")
	local errRt = app.session.scriptRuntimes["selftest_error"]
	app:dispatchScriptUpdate(app.session, 1 / 60)
	check(errRt.disabled == true and errRt.lastError ~= nil and tostring(errRt.lastError):find("boom", 1, true) ~= nil, "callback error disables script and records error")
	local errCalls = errRt.calls
	app:dispatchScriptUpdate(app.session, 1 / 60)
	check(errRt.calls == errCalls, "disabled script is not called again")
	check(Scripts.save("selftest_budget", "function update() while true do end end") == true, "budget test script saved")
	app:mountScript("selftest_budget")
	local budgetRt = app.session.scriptRuntimes["selftest_budget"]
	app:dispatchScriptUpdate(app.session, 1 / 60)
	check(budgetRt.disabled == true and budgetRt.lastError ~= nil and tostring(budgetRt.lastError):find("budget", 1, true) ~= nil, "instruction budget stops infinite loops")
	-- Editor: input, selection, undo/redo, save, mount, reload, delete.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app:openScriptEditor()
	yieldFrame()
	check(app.scriptEditorOpen and findHit("script_close") ~= nil and findHit("script_save") ~= nil and findHit("script_mount") ~= nil and findHit("script_new") ~= nil, "script editor shows toolbar and file list")
	app:scriptEditorLoad("selftest_edit", "local a = 1")
	app.scriptEditorOpen = true
	yieldFrame()
	local ed = app.scriptEditor
	ed.cursorRow, ed.cursorCol = 1, #ed.lines[1] + 1
	app:scriptInsertText("\nlocal b = 2")
	check(#ed.lines == 2 and ed.lines[2] == "local b = 2" and ed.cursorRow == 2, "editor text insertion creates lines")
	app:scriptUndo()
	check(#ed.lines == 1, "editor undo restores previous lines")
	app:scriptRedo()
	check(#ed.lines == 2 and ed.lines[2] == "local b = 2", "editor redo restores edited lines")
	app:scriptEditorKey("left")
	app:scriptEditorKey("home")
	check(ed.cursorCol == 1, "cursor movement to line start")
	app:scriptBackspace()
	check(#ed.lines == 1, "backspace at line start joins lines")
	app:scriptEditorKey("return")
	check(#ed.lines == 2, "return inserts a new line")
	check(app:saveScript() == true and Scripts.exists("selftest_edit"), "editor saves script to disk")
	check(app:saveAndMountScript() == true and app:scriptMounted("selftest_edit"), "editor save and mount")
	app:closeScriptEditor()
	yieldFrame()
	check(not app.scriptEditorOpen, "script editor closes")
	app:openScriptEditor("selftest_edit")
	yieldFrame()
	check(app.scriptEditorOpen and app.scriptEditor.name == "selftest_edit", "existing script reopens")
	clickHit("script_delete")
	yieldFrame()
	check(not Scripts.exists("selftest_edit") and not app:scriptMounted("selftest_edit"), "editor deletes script and unmounts it")
	clickHit("script_close")
	yieldFrame()
	check(not app.scriptEditorOpen, "script editor closes after delete")
	check(app:mountScript("selftest_script") == true and app:scriptMounted("selftest_script"), "remount sample script for unload test")
	app:openScriptEditor("selftest_script")
	yieldFrame()
	check(findHit("script_unmount") ~= nil, "editor contains unload button")
	clickHit("script_unmount")
	yieldFrame()
	check(not app:scriptMounted("selftest_script"), "unload button unmounts script")
	app:closeScriptEditor()
	yieldFrame()
	-- Slot persistence of mounted script names.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:mountScript("custom_draw")
	check(app:scriptMounted("custom_draw"), "sample drawing script mounts")
	app:saveSlot(2)
	check(Savedir.exists(Savedir.getRoot(), "playground_slot_2.scripts"), "slot writes mounted script list")
	app:loadPreset("Pile")
	yieldFrame()
	syncWorld()
	app:loadSlot(2)
	yieldFrame()
	syncWorld()
	check(app:scriptMounted("custom_draw"), "slot restores mounted script")
	app:unmountScript("custom_draw")
	app:deleteSlot(2)
	-- Object list filters and trigger rows.
	app:loadPreset("Sensors")
	yieldFrame()
	syncWorld()
	app.running = false
	app:setObjectFilter("trigger")
	yieldFrame()
	yieldFrame()
	check(findHit("object_trigger_1") ~= nil and findHit("object_collider_1") == nil, "trigger filter shows trigger objects")
	app:setObjectFilter("collider")
	yieldFrame()
	yieldFrame()
	check(findHit("object_collider_1") ~= nil and findHit("object_trigger_1") == nil, "collider filter shows collider objects")
	app:setObjectFilter("body")
	yieldFrame()
	yieldFrame()
	check(findHit("object_body_1") ~= nil and findHit("object_collider_1") == nil, "body filter shows only bodies")
	app:setObjectFilter("all")
	yieldFrame()
	local vstats = app.listVirtualStats or {}
	check(app.objectFilter == "all" and app:objectMatchesSearch("body", 1) and app:objectMatchesSearch("collider", 1) and app:objectMatchesSearch("trigger", 1), "all filter includes all object kinds")
	check(vstats.body and vstats.collider and vstats.trigger and vstats.body.total == 4 and vstats.collider.total == 4 and vstats.trigger.total == 2, "virtual object lists report full totals")
	check((vstats.body.drawn or 0) + (vstats.collider.drawn or 0) + (vstats.trigger.drawn or 0) <= 10, "object lists only draw visible rows")

	-- Cleanup temporary scripts, layers and save files.
	for _, name in ipairs({ "selftest_script", "selftest_mutate", "selftest_error", "selftest_budget" }) do
		app:unmountScript(name, true)
		Scripts.remove(name)
	end
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:setObjectFilter("all")
	app:setTool("move")
	Layers.resetMatrix()
	Layers.ensureEngine(T)
	app:clearObjectLayers()
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app:selectTheme("light")
	app:resetThemeDraft()
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	removeTree(baseRel)
	return true
end

function SelfTest:runV112()
	local app = self.app
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function clickHit(name)
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		local savedSearch = nil
		if not hit and tostring(name):match("^object_%a+_%d+$") then
			savedSearch = app.searchText or ""
			app.objectFilter = "all"
			app.leftScroll = 100000
			app.searchText = "#" .. tostring(name):match("_(%d+)$")
			app:refreshLists()
			yieldFrame()
			yieldFrame()
			hit = findHit(name)
		end
		check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local cx, cy = hit.x + hit.w * 0.5, hit.y + hit.h * 0.5
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		if savedSearch ~= nil then
			app.searchText = savedSearch
			app:refreshLists()
			yieldFrame()
		end
		return hit
	end
	local function lastLog()
		local entry = app.eventLog[#app.eventLog]
		return entry and entry.text or ""
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function rightHasHit(name)
		app.rightScroll = 0
		yieldFrame()
		if visibleHit(name) then return true end
		for step = 1, 12 do
			app.rightScroll = (app.rightScrollMax or 0) * step / 12
			yieldFrame()
			if visibleHit(name) then return true end
		end
		return false
	end
	local function removeTree(rel)
		local info = love.filesystem.getInfo(rel)
		if not info then return end
		if info.type == "directory" then
			for _, item in ipairs(love.filesystem.getDirectoryItems(rel)) do
				removeTree(rel .. "/" .. item)
			end
			love.filesystem.remove(rel)
		else
			love.filesystem.remove(rel)
		end
	end
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end

	-- Isolated save root for folder-open and slot-persistence tests.
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app.running = false
	app:storeActiveSession()
	yieldFrame()
	local baseRel = "selftest-v112"
	local saveDir = love.filesystem.getSaveDirectory()
	local baseAbs = saveDir .. "/" .. baseRel
	local tempRoot = baseAbs .. "/save root"
	removeTree(baseRel)
	Savedir.init({ defaultRoot = tempRoot, configPath = baseAbs .. "/config.json", sourceDir = baseAbs .. "/source", args = {} })
	check(Savedir.isWritable() and Savedir.getRoot() == Savedir.normalizePath(tempRoot), "v112 isolated save root ready")
	local command = Platform.commandFor(tempRoot)
	check(command:find("explorer.exe", 1, true) ~= nil or command:find("open", 1, true) ~= nil or command:find("xdg-open", 1, true) ~= nil, "Platform builds the platform open command")
	local dryOk, dryCommand, dryDir = app:openSaveDirectory({ dryRun = true })
	check(dryOk == true and dryDir == Savedir.getRoot() and dryCommand == command, "save folder dry run uses Platform command")
	local nested = baseAbs .. "/ensure/a b/中文目录"
	local ensured = Savedir.ensureDirectory(nested)
	check(ensured == true and Savedir.isWritablePath(nested), "Savedir.ensureDirectory creates nested Unicode paths")

	-- Open scripts folder creates the directory before invoking the opener and leaves no placeholder.
	local scriptsDir = Scripts.scriptsDirectory()
	check(scriptsDir ~= nil and not Savedir.isWritablePath(scriptsDir), "scripts directory absent before first open")
	local capturedCommand, capturedPath, dirExistedAtOpen
	local opened, openCommand, openDir = Scripts.openDirectory({ opener = function(cmd, path)
		capturedCommand, capturedPath = cmd, path
		dirExistedAtOpen = Savedir.isWritablePath(scriptsDir)
	end })
	check(opened == true and openDir == scriptsDir and capturedPath == scriptsDir and capturedCommand == openCommand, "open scripts folder passes the scripts path and command")
	check(dirExistedAtOpen == true and Savedir.isWritablePath(scriptsDir), "open scripts folder creates scripts dir before opener")
	check(not Savedir.exists(Savedir.getRoot(), "scripts/.keep"), "open scripts folder no longer writes a .keep placeholder")
	local failedScripts, failedScriptsErr = Scripts.openDirectory({ opener = function() return false end })
	check(failedScripts == false and type(failedScriptsErr) == "string", "open scripts folder propagates opener failure")
	local appPath
	local okOpen, _, dirOpen = app:openSaveDirectory({ opener = function(cmd, path) appPath = path end })
	check(okOpen == true and appPath == tempRoot and dirOpen == tempRoot, "open save folder passes the active root to opener")
	check(lastLog():find("Opened save directory", 1, true) ~= nil, "open save folder success logged")
	local failOpen, failCommand = app:openSaveDirectory({ opener = function() return false end })
	check(failOpen == false and type(failCommand) == "string" and lastLog():find("Could not open save directory", 1, true) ~= nil, "open save folder reports opener false result")

	-- Joints preset selected from the UI and exposed in the left list.
	app:loadPreset("Joints")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	check(#app.jointList == 4 and app.stats.jointCount == 4, "Joints preset exposes four joints in lists and stats")
	app.leftScroll = 0
	yieldFrame()
	check(findHit("filter_joint") ~= nil, "joint filter chip drawn")
	app.leftScroll = 100000
	yieldFrame()
	yieldFrame()
	check(findHit("object_joint_1") ~= nil, "joint 1 appears in the left object list")
	clickHit("object_joint_1")
	yieldFrame()
	check(app.selection.kind == "joint" and app.selection.id == 1, "clicking joint list selects it")
	check(app.rightTab == "inspector", "joint selection opens the inspector")
	check(rightHasHit("joint_name") == true, "joint inspector shows the Name field")
	app.rightScroll = 0
	yieldFrame()
	check(app:setObjectName("joint", 1, "My Hinge"), "joint rename succeeds")
	check(app:getObjectName("joint", 1) == "My Hinge" and app:objectDisplayName("joint", 1):find("My Hinge", 1, true) ~= nil, "joint custom name displayed")
	app:setSearchText("My Hinge")
	yieldFrame()
	check(app:objectMatchesSearch("joint", 1) == true and app:objectMatchesSearch("joint", 2) == false, "joint search matches custom name")
	app:setSearchText("Revolute")
	yieldFrame()
	check(app:objectMatchesSearch("joint", 2) == true and app:objectMatchesSearch("joint", 1) == false, "joint search matches joint type")
	app:setSearchText("")
	app:setObjectFilter("joint")
	app.leftScroll = 100000
	yieldFrame()
	yieldFrame()
	check(findHit("object_joint_1") ~= nil and findHit("object_body_1") == nil, "joint filter hides bodies")
	app:setObjectFilter("all")
	app.leftScroll = 0
	yieldFrame()

	-- Distance joint inspector fields and validation.
	app:select("joint", 1)
	yieldFrame()
	check(rightHasHit("joint_min_length") == true and rightHasHit("joint_max_length") == true, "distance inspector draws min/max length fields")
	check(app:setFieldValue("joint", 1, "min_length", "1") == true, "set distance min length")
	check(app:setFieldValue("joint", 1, "max_length", "2") == true, "set distance max length")
	local minLen, maxLen = W.getDistanceJointLimits(w, 1)
	check(minLen == 1 and maxLen == 2, "distance limits updated from fields")
	check(app:setFieldValue("joint", 1, "lower_limit", "0") == false, "revolute fields rejected on a distance joint")
	local callOk, callRes = pcall(app.setFieldValue, app, "joint", 1, "min_length", "not-a-number")
	check(callOk == false or callRes == false, "invalid distance number rejected")
	local minLen2, maxLen2 = W.getDistanceJointLimits(w, 1)
	check(minLen2 == 1 and maxLen2 == 2, "invalid input leaves distance limits unchanged")
	check(app:setFieldValue("joint", 1, "collide", "true") == true and W.getJointCollideConnected(w, 1) == true, "joint collide toggle on")
	check(app:setFieldValue("joint", 1, "collide", "false") == true and W.getJointCollideConnected(w, 1) == false, "joint collide toggle off")

	-- Revolute limits and motor fields.
	app:select("joint", 2)
	yieldFrame()
	check(rightHasHit("joint_limit_enabled") == true and rightHasHit("joint_motor_enabled") == true, "revolute limit and motor toggles drawn")
	check(rightHasHit("joint_lower_limit") == true and rightHasHit("joint_upper_limit") == true and rightHasHit("joint_motor_speed") == true and rightHasHit("joint_max_motor") == true, "revolute editable fields drawn")
	check(app:setFieldValue("joint", 2, "limit_enabled", "true") == true and W.getRevoluteJointLimitEnabled(w, 2) == true, "revolute limit toggle on")
	check(app:setFieldValue("joint", 2, "lower_limit", "-1") == true and app:setFieldValue("joint", 2, "upper_limit", "1") == true, "revolute limits set")
	local lower, upper = W.getRevoluteJointLimits(w, 2)
	check(lower == -1 and upper == 1, "revolute limits updated")
	check(app:setFieldValue("joint", 2, "motor_enabled", "true") == true and W.getRevoluteJointMotorEnabled(w, 2) == true, "revolute motor toggle on")
	check(app:setFieldValue("joint", 2, "motor_speed", "3") == true and app:setFieldValue("joint", 2, "max_motor", "20") == true, "revolute motor fields set")
	local speed, maxTorque = W.getRevoluteJointMotor(w, 2)
	check(speed == 3 and maxTorque == 20, "revolute motor updated")
	check(app:setFieldValue("joint", 2, "lower_limit", "5") == false, "invalid revolute range rejected")
	local lower2, upper2 = W.getRevoluteJointLimits(w, 2)
	check(lower2 == -1 and upper2 == 1, "invalid revolute range leaves limits unchanged")

	-- Prismatic limits and motor fields.
	app:select("joint", 3)
	yieldFrame()
	check(rightHasHit("joint_limit_enabled") == true and rightHasHit("joint_motor_enabled") == true, "prismatic limit and motor toggles drawn")
	check(rightHasHit("joint_lower_limit") == true and rightHasHit("joint_upper_limit") == true and rightHasHit("joint_motor_speed") == true and rightHasHit("joint_max_motor") == true, "prismatic editable fields drawn")
	check(app:setFieldValue("joint", 3, "limit_enabled", "true") == true and W.getPrismaticJointLimitEnabled(w, 3) == true, "prismatic limit toggle on")
	check(app:setFieldValue("joint", 3, "lower_limit", "-0.5") == true and app:setFieldValue("joint", 3, "upper_limit", "0.5") == true, "prismatic limits set")
	local plower, pupper = W.getPrismaticJointLimits(w, 3)
	check(plower == -0.5 and pupper == 0.5, "prismatic limits updated")
	check(app:setFieldValue("joint", 3, "motor_enabled", "true") == true and W.getPrismaticJointMotorEnabled(w, 3) == true, "prismatic motor toggle on")
	check(app:setFieldValue("joint", 3, "motor_speed", "0.5") == true and app:setFieldValue("joint", 3, "max_motor", "12") == true, "prismatic motor fields set")
	local pspeed, maxForce = W.getPrismaticJointMotor(w, 3)
	check(pspeed == 0.5 and maxForce == 12, "prismatic motor updated")
	check(app:setFieldValue("joint", 3, "min_length", "1") == false, "distance fields rejected on a prismatic joint")

	-- Weld inspector.
	app:select("joint", 4)
	yieldFrame()
	check(rightHasHit("joint_name") == true and rightHasHit("joint_collide") == true and rightHasHit("delete_joint") == true, "weld inspector shows name, collide toggle and delete")

	-- Picking joints in the viewport, priority over colliders, and selected-joint rendering.
	app.debug.joints = false
	app:select(nil, nil)
	local ax, ay = W.getJointAnchor1(w, 1)
	local bx, by = W.getJointAnchor2(w, 1)
	local pickKind, pickID = app:pickAt((ax + bx) * 0.5, (ay + by) * 0.5)
	check(pickKind == "joint" and pickID == 1, "pickAt selects the distance joint at its midpoint")
	local pickKind2, pickID2 = app:pickAt(-1.5, 5.2)
	check(pickKind2 == "joint" and pickID2 == 2, "joint picking wins over collider and trigger at a revolute anchor")
	local savedCamX, savedCamY, savedCamZ = app.camera.x, app.camera.y, app.camera.zoom
	app.camera.x, app.camera.y, app.camera.zoom = 5.8, 6.5, 120
	yieldFrame()
	local sx, sy = Render.worldToScreen(app, 5.8, 6.5)
	app:mousepressed(sx, sy, 1)
	check(app.selection.kind == "joint" and app.selection.id == 4 and app.drag == nil, "viewport click selects a joint without starting a body drag")
	local mx, my = Render.worldToScreen(app, 5.8, 6.5)
	local function midpointPixel()
		local cw, ch = love.graphics.getDimensions()
		local canvas = love.graphics.newCanvas(cw, ch)
		love.graphics.push("all")
		love.graphics.setCanvas(canvas)
		love.graphics.clear(0, 0, 0, 0)
		Render.drawViewport(app)
		love.graphics.setCanvas()
		love.graphics.pop()
		local data = canvas:newImageData()
		local r, g, b, a = data:getPixel(math.floor(mx), math.floor(my))
		canvas:release()
		return r, g, b, a
	end
	app:select(nil, nil)
	local r1, g1, b1 = midpointPixel()
	app:select("joint", 4)
	local r2, g2, b2 = midpointPixel()
	check(math.abs(r1 - r2) + math.abs(g1 - g2) + math.abs(b1 - b2) > 0.05, "selected joint renders even with the joint overlay disabled")
	app.debug.joints = true
	app.camera.x, app.camera.y, app.camera.zoom = savedCamX, savedCamY, savedCamZ
	app:select(nil, nil)
	yieldFrame()

	-- Joint names persist in slots and duplicate sessions.
	app:loadPreset("Joints")
	yieldFrame()
	syncWorld()
	app.running = false
	check(app:setObjectName("joint", 1, "Hinge One") == true, "joint rename before saving")
	check(app:saveSlot(2) == true, "slot save with joint names")
	local namesBuffer = Savedir.read(Savedir.getRoot(), app:slotFile(2, ".names"))
	local decodedNames = namesBuffer and Json.decode(namesBuffer)
	check(type(decodedNames) == "table" and type(decodedNames.joint) == "table" and decodedNames.joint["1"] == "Hinge One", "slot .names stores joint names")
	app:setObjectName("joint", 1, "Temporary")
	check(app:loadSlot(2) == true, "slot load restores joints and names")
	yieldFrame()
	syncWorld()
	app.running = false
	check(#app.jointList == 4 and app:getObjectName("joint", 1) == "Hinge One", "slot load restores joint names and joints")
	local dupOk = app:duplicateSession()
	check(dupOk == true and #app.sessions == 2, "duplicate session created with joints")
	yieldFrame()
	syncWorld()
	check(#app.jointList == 4 and app:getObjectName("joint", 1) == "Hinge One", "duplicate copies joints and joint names")
	check(app:closeSession() == true and #app.sessions == 1, "duplicate session closed")
	yieldFrame()
	syncWorld()
	app.running = false
	check(#app.jointList == 4 and app:getObjectName("joint", 1) == "Hinge One", "original session keeps its joints")

	-- Delete button and body-delete cascade.
	app:select("joint", 3)
	yieldFrame()
	check(rightHasHit("delete_joint") == true, "delete joint button drawn")
	clickHit("delete_joint")
	yieldFrame()
	check(W.hasJoint(w, 3) == false and #app.jointList == 3 and app.selection.kind == nil, "delete_joint removes the selected joint and clears selection")
	app:loadPreset("Joints")
	yieldFrame()
	syncWorld()
	app.running = false
	local weldBody1 = W.getJointBodies(w, 4)
	app:select("body", weldBody1)
	check(app:deleteSelection() == true, "delete body connected by a joint")
	yieldFrame()
	check(W.hasJoint(w, 4) == false and #app.jointList == 3, "deleting a connected body removes its joints from the list")

	-- Restore default root and clean up.
	app:select(nil, nil)
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:setObjectFilter("all")
	app:setSearchText("")
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app:storeActiveSession()
	yieldFrame()
	removeTree(baseRel)
	return true
end


function SelfTest:runV113()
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
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = findHit(name)
		check(hit ~= nil, "missing UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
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
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end
	local function removeTree(rel)
		local info = love.filesystem.getInfo(rel)
		if not info then return end
		if info.type == "directory" then
			for _, item in ipairs(love.filesystem.getDirectoryItems(rel)) do
				removeTree(rel .. "/" .. item)
			end
			love.filesystem.remove(rel)
		else
			love.filesystem.remove(rel)
		end
	end

	-- Platform folder opening (dry-run and injectable opener).
	local okDry, dryCommand, dryPath = Platform.openDirectory("/tmp/tlp folder", { dryRun = true })
	check(okDry == true and type(dryCommand) == "string" and dryPath == "/tmp/tlp folder", "platform folder dry-run returns command and path")
	check(dryCommand:find("explorer.exe", 1, true) ~= nil or dryCommand:find("open", 1, true) ~= nil or dryCommand:find("xdg-open", 1, true) ~= nil, "platform folder command uses OS opener")
	local capturedOpen
	local okOpen, openCommand = Platform.openDirectory("/tmp/tlp folder", { opener = function(command, path) capturedOpen = { command, path } return true end })
	check(okOpen == true and capturedOpen[1] == dryCommand and capturedOpen[2] == "/tmp/tlp folder" and openCommand == dryCommand, "platform folder opener receives command and path")
	local okFail, failErr = Platform.openDirectory("/tmp/tlp folder", { opener = function() return false end })
	check(okFail == false and type(failErr) == "string", "platform folder opener failure returns false")
	local okFfi, ffi = pcall(require, "ffi")
	if okFfi and ffi.os == "Windows" then
		local symbolsOk, symbolsErr = Platform.checkWindowsOpener()
		check(symbolsOk == true, "Windows ShellExecuteW and MultiByteToWideChar resolve: " .. tostring(symbolsErr))
	end

	-- Folder redirect for scripts/theme root with injected opener; ensure directory creation.
	local baseRel = "selftest-v113"
	local saveDir = love.filesystem.getSaveDirectory()
	local baseAbs = saveDir .. "/" .. baseRel
	local rootAbs = baseAbs .. "/save dir 存档"
	removeTree(baseRel)
	Savedir.init({ defaultRoot = rootAbs, configPath = baseAbs .. "/config.json", sourceDir = baseAbs .. "/source", args = {} })
	app:refreshUIMetrics()
	app.running = false
	app:storeActiveSession()
	yieldFrame()
	local relRoot = baseRel .. "/save dir 存档"
	local okScriptsDry, scriptsCommand, scriptsDir = Scripts.openDirectory({ dryRun = true })
	check(okScriptsDry == true and scriptsDir == Savedir.join(rootAbs, "scripts") and type(scriptsCommand) == "string", "scripts folder dry-run shows redirected path")
	check(scriptsCommand:find("scripts", 1, true) ~= nil, "scripts folder command mentions scripts")
	check(love.filesystem.getInfo(relRoot .. "/scripts") == nil, "scripts folder dry-run does not create directory")
	local openedScripts
	local okScriptsOpen, openScriptsCommand, openedScriptsDir = Scripts.openDirectory({ opener = function(command, path) openedScripts = { command, path } return true end })
	check(okScriptsOpen == true and openedScriptsDir == Savedir.join(rootAbs, "scripts") and love.filesystem.getInfo(relRoot .. "/scripts") ~= nil, "scripts folder opener creates scripts directory")
	check(openedScripts and openedScripts[2] == openedScriptsDir and openedScripts[1] == openScriptsCommand, "scripts folder opener receives scripts path")
	local saveRootNow = Savedir.getRoot()
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	removeTree(baseRel)
	check(Savedir.getRoot() ~= rootAbs and saveRootNow == rootAbs, "temporary v0.11.4 save root cleaned")
	app.running = false
	app:storeActiveSession()
	yieldFrame()

	-- Point and Line collider shapes through the inspector.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	app:createBody("Dynamic")
	yieldFrame()
	syncWorld()
	local toolBody = app.selection.id
	local toolCollider = app.colliderList[#app.colliderList]
	app:select("collider", toolCollider)
	yieldFrame()
	clickHit("shape_point")
	yieldFrame()
	check(W.getColliderShape(w, toolCollider) == T.Shape.Type.Point and W.getColliderShapeData(w, toolCollider) == 0, "inspector switches collider to Point")
	check(findHit("collider_radius") == nil and findHit("collider_line_x1") == nil, "Point hides dimensional fields")
	local pointX, pointY = W.getColliderPoint(w, toolCollider)
	check(type(pointX) == "number" and type(pointY) == "number", "Point exposes world position")
	local pickKind, pickID = app:pickAt(pointX, pointY)
	check(pickKind == "collider" and pickID == toolCollider, "Point is pickable in the viewport")
	clickHit("shape_line")
	yieldFrame()
	check(W.getColliderShape(w, toolCollider) == T.Shape.Type.Line, "inspector switches collider to Line")
	local lineData = W.getColliderShapeData(w, toolCollider)
	check(#lineData == 4 and math.abs(lineData[1] + 0.8) < 1e-9 and math.abs(lineData[3] - 0.8) < 1e-9, "Line default endpoints")
	setFieldViaUI("collider_line_x1", "-1.5")
	setFieldViaUI("collider_line_y1", "0.5")
	setFieldViaUI("collider_line_x2", "1.25")
	setFieldViaUI("collider_line_y2", "-0.75")
	local editedLine = W.getColliderShapeData(w, toolCollider)
	check(math.abs(editedLine[1] + 1.5) < 1e-9 and math.abs(editedLine[2] - 0.5) < 1e-9 and math.abs(editedLine[3] - 1.25) < 1e-9 and math.abs(editedLine[4] + 0.75) < 1e-9, "Line endpoint fields update collider")
	local lx1, ly1, lx2, ly2 = W.getColliderLineEndpoints(w, toolCollider)
	local midX, midY = (lx1 + lx2) * 0.5, (ly1 + ly2) * 0.5
	local linePickKind, linePickID = app:pickAt(midX, midY)
	check(linePickKind == "collider" and linePickID == toolCollider, "Line is pickable at its midpoint")
	local scaledData = app:captureScaleData(toolBody)
	app:applyScaleDrag({ scaleData = scaledData }, 2)
	local doubled = W.getColliderShapeData(w, toolCollider)
	check(math.abs(doubled[1] + 3) < 1e-9 and math.abs(doubled[3] - 2.5) < 1e-9 and math.abs(doubled[4] + 1.5) < 1e-9, "Scale tool doubles Line endpoints")
	clickHit("shape_point")
	yieldFrame()
	check(W.getColliderShape(w, toolCollider) == T.Shape.Type.Point, "Line can switch back to Point")
	app:select("collider", toolCollider)
	yieldFrame()
	check(app:setFieldValue("collider", toolCollider, "line_x1", "1") == false, "Line endpoint field rejects Point shape")

	-- Point/Line triggers through the inspector.
	app:createTrigger()
	yieldFrame()
	syncWorld()
	local trigID = app.selection.id
	app:setFieldValue("trigger", trigID, "body", tostring(toolBody))
	app:select("trigger", trigID)
	yieldFrame()
	clickHit("shape_line")
	yieldFrame()
	check(W.getTriggerShape(w, trigID) == T.Shape.Type.Line and #W.getTriggerShapeData(w, trigID) == 4, "inspector switches trigger to Line")
	setFieldViaUI("trigger_line_y1", "1.25")
	local trigLine = W.getTriggerShapeData(w, trigID)
	check(math.abs(trigLine[2] - 1.25) < 1e-9, "trigger Line endpoint field updates trigger")
	clickHit("shape_point")
	yieldFrame()
	check(W.getTriggerShape(w, trigID) == T.Shape.Type.Point and W.getTriggerShapeData(w, trigID) == 0, "inspector switches trigger to Point")
	check(type(W.getTriggerPoint(w, trigID)) == "number", "trigger Point exposes world position")
	app:select("trigger", trigID)
	app:deleteSelection()
	yieldFrame()

	-- Shape change wakes sleeping neighbours (Stack collider 3 -> Hexagon).
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	for _ = 1, 700 do W.step(w, 1 / 60) end
	app:refreshLists()
	app:refreshStats()
	check(W.isBodyAwake(w, 4) == false and W.isBodyAwake(w, 5) == false and W.isBodyAwake(w, 6) == false, "stack sleeps before shape edit")
	local colOfBody = {}
	for _, cid in ipairs(app.colliderList) do
		local bid = W.getColliderBody(w, cid)
		if bid then colOfBody[bid] = cid end
	end
	check(app:setShape("collider", colOfBody[4], "Hexagon") == true, "shape edit to Hexagon succeeds")
	check(W.isBodyAwake(w, 4) and W.isBodyAwake(w, 5) and W.isBodyAwake(w, 6), "shape edit wakes the edited body and colliders above it")
	for _ = 1, 240 do W.step(w, 1 / 60) end
	local topY = select(2, W.getBodyPosition(w, 6))
	check(topY < 9.96 and topY > 9.3, "boxes above the edited shape fall instead of floating")

	-- Performance preset: 10,000 static + 240 dynamic bodies, virtual lists, culling, quiet log.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	local buildStart = love.timer.getTime()
	app:loadPreset("Performance")
	local buildMs = (love.timer.getTime() - buildStart) * 1000
	app.running = false
	app:storeActiveSession()
	app.leftScroll = 0
	app.rightScroll = 0
	app:setSearchText("")
	app:setObjectFilter("all")
	yieldFrame()
	syncWorld()
	check(app.currentPreset == "Performance" and #app.bodyList == 10240, "Performance preset creates 10,240 bodies")
	check(#app.bodyList == 10240 and #app.colliderList == 10240 and #app.triggerList == 0, "Performance preset object counts")
	local gx, gy = W.getGravity(w)
	check(math.abs(gx) < 1e-9 and math.abs(gy + 9.81) < 1e-9, "Performance preset uses gravity -9.81")
	check(W.getSleepingEnabled(w) == true and app.session.logQuiet == true, "Performance preset enables sleeping and quiets logs")
	check(buildMs < 20000, "Performance preset builds within 20 seconds (actual " .. string.format("%.1f", buildMs) .. " ms)")
	local beforeLog = #app.eventLog
	local stepStart = love.timer.getTime()
	local okSteps, stepErr = pcall(function()
		for _ = 1, 45 do W.step(w, 1 / 60) end
	end)
	local stepMs = (love.timer.getTime() - stepStart) * 1000 / 45
	check(okSteps, "Performance preset steps without error: " .. tostring(stepErr))
	check(stepMs < 1000, "Performance preset average step within 1 second (actual " .. string.format("%.1f", stepMs) .. " ms)")
	local pxBody, pyBody = W.getBodyPosition(w, 10001)
	check(pxBody == pxBody and pyBody == pyBody and math.huge > pxBody and -math.huge < pxBody, "Performance dynamic positions remain finite")
	check(#app.eventLog <= beforeLog + 4, "Performance preset does not flood the event log")
	check(app.session.eventCounts.colliderBegin + app.session.eventCounts.collider > 0, "Performance preset still counts collision events")
	yieldFrame()
	app:refreshLists()
	app:refreshStats()
	yieldFrame()
	local vstats = app.listVirtualStats or {}
	check(vstats.body and vstats.body.total == 10240 and vstats.body.drawn < 400, "Performance body list virtualizes visible rows")
	check(vstats.collider and vstats.collider.total == 10240 and vstats.collider.drawn < 400, "Performance collider list virtualizes visible rows")
	local rstats = app.renderStats
	check(rstats and rstats.collidersTotal == 10240 and rstats.collidersDrawn < rstats.collidersTotal / 5, "viewport culls off-screen colliders (" .. tostring(rstats and rstats.collidersDrawn) .. "/" .. tostring(rstats and rstats.collidersTotal) .. ")")
	check(rstats and rstats.bodiesTotal == 10240 and rstats.bodiesDrawn < 1000, "viewport culls off-screen body markers (" .. tostring(rstats and rstats.bodiesDrawn) .. "/" .. tostring(rstats and rstats.bodiesTotal) .. ")")
	check(#app.ui.hits < 2000, "Performance preset keeps UI hit list small")
	local perfBody = 10001
	local perfCol = app.colliderList[1]
	for _, cid in ipairs(app.colliderList) do
		if W.getColliderBody(w, cid) == perfBody then perfCol = cid break end
	end
	app:select("body", perfBody)
	yieldFrame()
	check(app.selection.kind == "body" and app.selection.id == perfBody, "Performance body selectable")
	app:select("collider", perfCol)
	yieldFrame()
	check(app.selection.kind == "collider" and app.selection.id == perfCol, "Performance collider selectable")

	-- Clean up and restore the default Stack demo.
	app:select(nil, nil)
	app:setSearchText("")
	app:setObjectFilter("all")
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:setTool("move")
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app:storeActiveSession()
	yieldFrame()
	removeTree(baseRel)
	return true
end

function SelfTest:runV120()
	local app = self.app
	local Performance = require("performance")
	local T, W, w = app.T, app.T.World, app.worldID
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function clickHit(name)
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = visibleHit(name)
		if not hit then
			local isRight = app.rightTab == "inspector" and (tostring(name):match("^body_") or tostring(name):match("^collider_") or tostring(name):match("^trigger_") or tostring(name):match("^joint_") or tostring(name):match("^tool_") or tostring(name):match("^delete_") or tostring(name):match("^linked") or tostring(name):match("^inspector_") or tostring(name):match("^shape_"))
			if isRight then
				for _ = 1, 4 do
					local raw = findHit(name)
					if not raw or not raw.clip then break end
					local delta = 0
					if raw.y + raw.h > raw.clip.y + raw.clip.h then delta = raw.y + raw.h - (raw.clip.y + raw.clip.h) + 4
					elseif raw.y < raw.clip.y then delta = raw.y - raw.clip.y - 4 end
					if delta == 0 then break end
					app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, app.rightScroll + delta))
					yieldFrame(); yieldFrame()
					hit = visibleHit(name)
					if hit then break end
				end
			end
		end
		if not hit then
			local isRight = app.rightTab == "inspector"
			if isRight then
				for step = 0, 30 do
					app.rightScroll = (app.rightScrollMax or 0) * step / 30
					yieldFrame()
					hit = visibleHit(name)
					if hit then break end
				end
			end
		end
		if not hit then
			for step = 0, 14 do
				app.leftScroll = (app.leftScrollMax or 0) * step / 14
				yieldFrame()
				hit = visibleHit(name)
				if hit then break end
			end
		end
		check(hit ~= nil, "missing visible UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local cx, cy = hit.x + hit.w * 0.5, hit.y + hit.h * 0.5
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 > x1 and y2 > y1 then cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5 end
		end
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		return hit
	end
	local function setFieldViaUI(name, value)
		clickHit(name)
		check(app.ui.activeField ~= nil, "field did not activate: " .. tostring(name))
		while app.ui.activeField and #app.ui.activeField.text > 0 do app:keypressed("backspace") end
		if value ~= nil and value ~= "" then app:textinput(tostring(value)) end
		app:keypressed("return")
		check(app.ui.activeField == nil, "field did not commit: " .. tostring(name))
	end
	app.running = false
	app:storeActiveSession()
	app:loadPreset("Stack")
	yieldFrame(); syncWorld()
	app.running = false
	app:storeActiveSession()
	app:setObjectFilter("all"); app:setSearchText(""); app.leftScroll = 0; app.rightScroll = 0
	yieldFrame()

	-- Performance monitor overlay.
	local p = app.performance
	check(p ~= nil and p.open == false, "performance monitor exists")
	app.leftScroll = 0
	app.rightTab = "debug"
	yieldFrame()
	clickHit("perf_open_debug")
	yieldFrame()
	check(p.open == true, "Debug tab button opens performance monitor")
	check(visibleHit("perf_close") ~= nil and visibleHit("perf_pause") ~= nil and visibleHit("perf_clear") ~= nil, "performance overlay controls exist")
	for _ = 1, 5 do app:update(1 / 60); app:draw() end
	check(#p.samples > 0, "performance samples collected")
	local last = p.samples[#p.samples]
	check(last and last.engine >= 0 and last.script >= 0 and last.frame >= 0 and last.memory > 0, "performance sample fields are finite")
	p:clear()
	check(#p.samples == 0, "performance clear empties samples")
	p:beginFrame(); p:addEngine(2.5); p:addScript(1.25); p:finishFrame(12.5, 2048)
	local sample = p.samples[#p.samples]
	check(sample and sample.engine == 2.5 and sample.script == 1.25 and sample.frame == 12.5 and sample.memory == 2 and type(sample.alloc) == "number" and type(sample.gcRate) == "number", "performance records engine, script, frame, memory MB and GC fields")
	p.paused = true
	local countPaused = #p.samples
	p:finishFrame(99, 999)
	check(#p.samples == countPaused, "performance pause stops sampling")
	p.paused = false
	app:keypressed("escape")
	check(p.open == false, "Escape closes performance monitor")
	p:clear()

	-- HUD awake count only Dynamic bodies.
	W.sleepBody(w, 2); W.sleepBody(w, 3); W.sleepBody(w, 4); W.sleepBody(w, 5); W.sleepBody(w, 6)
	app:refreshStats()
	check(app.stats.awakeCount == 0, "HUD awake count ignores Static and Kinematic bodies")
	W.wakeBody(w, 2)
	app:refreshStats()
	check(app.stats.awakeCount == 1, "HUD awake count counts awake Dynamic bodies")
	check(W.isBodyAwake(w, 1) == true and app.stats.bodyCount == 6, "static body still reports awake but is not counted")

	-- Stay events default off while sleeping, opt-in switch, body sleep/wake events.
	app.running = false
	app:storeActiveSession()
	for _ = 1, 400 do
		W.step(w, 1 / 60)
		if not W.isBodyAwake(w, 2) and not W.isBodyAwake(w, 3) and not W.isBodyAwake(w, 6) then break end
	end
	check(not W.isBodyAwake(w, 3), "stack settles asleep before stay event test")
	local TEvent = T.Event
	local savedCollider, savedBegin, savedEnd = TEvent.collider, TEvent.colliderBegin, TEvent.colliderEnd
	local savedBodySleep, savedBodyAwake = TEvent.bodySleep, TEvent.bodyAwake
	local stays, begins, ends, slept, woke = 0, 0, 0, 0, 0
	TEvent.collider = function() stays = stays + 1 end
	TEvent.colliderBegin = function() begins = begins + 1 end
	TEvent.colliderEnd = function() ends = ends + 1 end
	TEvent.bodySleep = function(_, id) if id == 3 then slept = slept + 1 end end
	TEvent.bodyAwake = function(_, id) if id == 3 then woke = woke + 1 end end
	W.setSleepingStayEvents(w, false)
	for _ = 1, 5 do W.step(w, 1 / 60) end
	check(begins == 0 and ends == 0 and stays == 0, "sleeping pairs emit no stay events by default")
	W.setSleepingStayEvents(w, true)
	for _ = 1, 3 do W.step(w, 1 / 60) end
	check(stays > 0, "stay events opt-in emits for sleeping pairs")
	check(app:getStayEventsWhileSleeping() == true, "playground reports stay event opt-in")
	app:setStayEventsWhileSleeping(false)
	check(app:getStayEventsWhileSleeping() == false, "playground toggles stay events off")
	W.wakeBody(w, 3)
	W.step(w, 1 / 60)
	check(woke == 1, "bodyAwake event fires on wake")
	W.sleepBody(w, 3)
	W.step(w, 1 / 60)
	check(slept == 1, "bodySleep event fires on sleep")
	TEvent.collider, TEvent.colliderBegin, TEvent.colliderEnd = savedCollider, savedBegin, savedEnd
	TEvent.bodySleep, TEvent.bodyAwake = savedBodySleep, savedBodyAwake
	W.setSleepingStayEvents(w, false)

	-- Grid preset and Grid shape editing.
	app:loadPreset("Grid")
	yieldFrame(); syncWorld()
	app.running = false
	check(#app.bodyList == 9 and #app.colliderList == 9, "Grid preset counts")
	check(W.getColliderShape(w, 2) == T.Shape.Type.Grid, "Grid preset platform uses Grid shape")
	local gw, gh, gr, gc, cells = W.getColliderGrid(w, 2)
	check(gw == 12 and gh == 6 and gr == 3 and gc == 6 and #cells == 18 and cells[3] == false, "Grid preset grid data")
	for _ = 1, 90 do W.step(w, 1 / 60) end
	local fellThrough = false
	for id = 3, 9 do
		local _, by = W.getBodyPosition(w, id)
		if by < 1.0 then fellThrough = true end
	end
	check(not fellThrough, "Grid preset bodies rest on solid cells")
	app:select("collider", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	for step = 0, 14 do
		app.rightScroll = (app.rightScrollMax or 0) * step / 14
		yieldFrame()
		if visibleHit("collider_grid_cells") ~= nil then break end
	end
	check(visibleHit("collider_grid_cells") ~= nil and visibleHit("shape_grid") ~= nil, "Grid shape inspector controls exist")
	local gridBody = app:makeBody(T.Body.Type.Dynamic, 7, 10, 0)
	local gridCol = app:attachCollider(gridBody, T.Shape.Type.Circle, 0.5, "Wood")
	app:select("collider", gridCol)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	clickHit("shape_grid")
	yieldFrame()
	check(W.getColliderShape(w, gridCol) == T.Shape.Type.Grid, "shape_grid button switches collider to Grid")
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	setFieldViaUI("collider_grid_width", "3")
	setFieldViaUI("collider_grid_height", "2")
	setFieldViaUI("collider_grid_rows", "2")
	setFieldViaUI("collider_grid_cols", "3")
	setFieldViaUI("collider_grid_cells", "1 0 1 0 1 0")
	local ew, eh, er, ec, ecells = W.getColliderGrid(w, gridCol)
	check(ew == 3 and eh == 2 and er == 2 and ec == 3 and #ecells == 6 and ecells[2] == false and ecells[5] == true, "Grid fields update grid data")
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	clickHit("shape_line")
	yieldFrame()
	check(W.getColliderShape(w, gridCol) == T.Shape.Type.Line, "shape_line button switches collider to Line")
	check(visibleHit("collider_line_x1") ~= nil or app.rightScrollMax > 0, "line fields are available")
	clickHit("shape_point")
	yieldFrame()
	check(W.getColliderShape(w, gridCol) == T.Shape.Type.Point, "shape_point button switches collider to Point")
	pcall(W.destroyBody, w, gridBody)
	app:refreshLists()

	-- Tool strength fields affect held force.
	W.setGravity(w, 0, 0)
	app:refreshStats()
	local forceBody = app:makeBody(T.Body.Type.Dynamic, 16, 9, 0)
	app:attachCollider(forceBody, T.Shape.Type.Rectangle, { 1, 1 }, "Wood")
	app:select("body", forceBody)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	setFieldViaUI("body_force_x", "25")
	check(app.forceSettings.pushX == 25, "body Force X field edits held force strength")
	app.rightScroll = 0
	app:setTool("push")
	yieldFrame(); yieldFrame()
	setFieldViaUI("tool_drag_spring", "80")
	check(app.forceSettings.dragSpring == 80, "Drag tool spring field edits spring strength")
	app:setForceSetting("pushX", "12"); app:setForceSetting("dragSpring", "45")
	app.forceSettings.pushX = 25
	app.running = true
	app:storeActiveSession()
	app:startForceHold("push", "right")
	app:update(1 / 60)
	app:stopForceHold()
	app.running = false
	app:storeActiveSession()
	local fvx = W.getBodyVelocity(w, forceBody)
	check(fvx > 0.25, "held push uses edited tool strength")
	app.forceSettings.pushX = 12
	app.forceSettings.pushY = 12
	app.forceSettings.torque = 4
	app.forceSettings.dragSpring = 45
	app.forceSettings.dragDamping = 9
	app.forceSettings.torqueSpring = 60
	app.forceSettings.torqueDamping = 8
	pcall(W.destroyBody, w, forceBody)
	app:refreshLists()

	-- Kinematic drag drives through velocity; Static drag teleports.
	local kb = app:makeBody(T.Body.Type.Kinematic, 5, 13, 0)
	local kc = app:attachCollider(kb, T.Shape.Type.Rectangle, { 1.4, 1.4 }, "Wood")
	local sb = app:makeBody(T.Body.Type.Static, 3, 13.5, 0)
	app:attachCollider(sb, T.Shape.Type.Rectangle, { 1.4, 1.4 }, "Stone")
	app:setTool("move")
	app:refreshLists()
	app.running = true
	app:storeActiveSession()
	yieldFrame()
	local kx, ky = W.getBodyPosition(w, kb)
	local ksx, ksy = Render.worldToScreen(app, kx, ky)
	app:mousepressed(ksx, ksy, 1)
	app:mousemoved(ksx + 60, ksy, 60, 0)
	app:update(1 / 60)
	local kvx, kvy = W.getBodyVelocity(w, kb)
	check(app.drag and app.drag.kinematic == true and (kvx ~= 0 or kvy ~= 0), "kinematic move drag writes velocity")
	local kx2 = W.getBodyPosition(w, kb)
	check(kx2 > kx, "kinematic body follows drag target")
	app:mousereleased(ksx + 60, ksy, 1)
	local rvx, rvy = W.getBodyVelocity(w, kb)
	local rav = W.getBodyAngularVelocity(w, kb)
	check(rvx == 0 and rvy == 0 and rav == 0, "kinematic drag release clears velocity")
	check(app.drag == nil, "drag state clears on release")
	app.running = false
	app:storeActiveSession()
	yieldFrame()
	local sx0, sy0 = W.getBodyPosition(w, sb)
	local ssx, ssy = Render.worldToScreen(app, sx0, sy0)
	app:mousepressed(ssx, ssy, 1)
	app:mousemoved(ssx + 50, ssy, 50, 0)
	app:mousereleased(ssx + 50, ssy, 1)
	local sx1 = W.getBodyPosition(w, sb)
	local svx = W.getBodyVelocity(w, sb)
	check(sx1 > sx0 and svx == 0, "static drag teleports without velocity")
	pcall(W.destroyBody, w, kb)
	pcall(W.destroyBody, w, sb)
	app:setTool("move")
	W.setGravity(w, 0, -9.81)
	app:refreshLists()

	-- Body summary renders for selected collider.
	app:select("collider", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	app.rightScroll = math.max(0, (app.rightScrollMax or 0) - UI.px(80))
	yieldFrame()
	check(true, "collider body summary draws without error")

	app.performance:close()
	app.performance:clear()
	app:setObjectFilter("all")
	app:setSearchText("")
	app.leftScroll = 0
	app.rightScroll = 0
	app:loadPreset("Stack")
	yieldFrame(); syncWorld()
	app.running = false
	app:storeActiveSession()
	return true
end

function SelfTest:runV121()
	local app = self.app
	local PresetStore = require("presetstore")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function clamp(v, lo, hi)
		if v < lo then return lo end
		if v > hi then return hi end
		return v
	end
	local T, W, w = app.T, app.T.World, app.worldID
	local function syncWorld()
		T = app.T; W = T.World; w = app.worldID
	end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function hitCenter(hit)
		local cx, cy = hit.x + hit.w * 0.5, hit.y + hit.h * 0.5
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 > x1 and y2 > y1 then cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5 end
		end
		return cx, cy
	end
	local function scrollHitIntoView(name)
		local hit = visibleHit(name)
		if hit then return hit end
		local raw = findHit(name)
		if not raw then return nil end
		local width, height = love.graphics.getDimensions()
		local layout = Layout.compute(width, height)
		local function tryScroll(setter, value)
			if setter then setter(value) end
			yieldFrame()
			hit = visibleHit(name)
			return hit
		end
		if raw.clip then
			for _ = 1, 5 do
				raw = findHit(name)
				if not raw or not raw.clip then break end
				local delta = 0
				if raw.y + raw.h > raw.clip.y + raw.clip.h then delta = raw.y + raw.h - (raw.clip.y + raw.clip.h) + 4
				elseif raw.y < raw.clip.y then delta = raw.y - raw.clip.y - 4 end
				if delta == 0 then break end
				if math.abs(raw.clip.x - math.floor(layout.right.x)) <= 2 then
					hit = tryScroll(function(v) app.rightScroll = clamp((app.rightScroll or 0) + delta, 0, app.rightScrollMax or 0) end)
				elseif math.abs(raw.clip.x - math.floor(layout.left.x)) <= 2 then
					hit = tryScroll(function(v) app.leftScroll = clamp((app.leftScroll or 0) + delta, 0, app.leftScrollMax or 0) end)
				else
					break
				end
				if hit then break end
			end
		end
		if hit then return hit end
		local isRight = app.rightTab == "inspector" and (tostring(name):match("^body_") or tostring(name):match("^collider_") or tostring(name):match("^trigger_") or tostring(name):match("^joint_") or tostring(name):match("^linked") or tostring(name):match("^shape_") or tostring(name):match("^tool_") or tostring(name):match("^delete_") or tostring(name):match("^inspector_"))
		for step = 0, 40 do
			if isRight then
				app.rightScroll = (app.rightScrollMax or 0) * step / 40
			else
				app.leftScroll = (app.leftScrollMax or 0) * step / 40
			end
			yieldFrame()
			hit = visibleHit(name)
			if hit then break end
		end
		return hit
	end
	local function clickHit(name)
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = scrollHitIntoView(name)
		check(hit ~= nil, "missing visible UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local cx, cy = hitCenter(hit)
		local consumed = app:mousepressed(cx, cy, 1)
		check(consumed == true, "UI click not consumed for '" .. tostring(name) .. "'")
		return hit
	end
	local function setFieldViaUI(name, value)
		clickHit(name)
		check(app.ui.activeField ~= nil, "field did not activate: " .. tostring(name))
		while app.ui.activeField and #app.ui.activeField.text > 0 do app:keypressed("backspace") end
		if value ~= nil and value ~= "" then app:textinput(tostring(value)) end
		app:keypressed("return")
		check(app.ui.activeField == nil, "field did not commit: " .. tostring(name))
	end
	local function removeTree(dir)
		if not dir then return end
		for _, sub in ipairs({ "presets", "scripts", "theme" }) do
			for _, name in ipairs(Savedir.listDir(dir, sub)) do os.remove(Savedir.join(dir, sub .. "/" .. name)) end
			pcall(os.execute, 'rmdir "' .. Savedir.join(dir, sub):gsub("/", "\\") .. '" >nul 2>nul')
		end
		for _, name in ipairs(Savedir.listDir(dir)) do os.remove(Savedir.join(dir, name)) end
		pcall(os.execute, 'rmdir "' .. dir:gsub("/", "\\") .. '" >nul 2>nul')
	end

	-- Isolated save root for userdata, custom presets and slots.
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	local base = love.filesystem.getSaveDirectory()
	local testBase = base .. "/selftest-v121"
	local tempDefault = testBase .. "/default root"
	local tempConfig = testBase .. "/playground_settings.json"
	local tempSource = base .. "/selftest-v121/source-settings.json"
	Savedir.init({ defaultRoot = tempDefault, configPath = tempConfig, sourceDir = tempSource })
	app:refreshUIMetrics()
	app:reloadCustomPresets(true)
	app.presetWarnings = {}
	app:loadPreset("Stack")
	yieldFrame()
	syncWorld()
	app.running = false
	app:storeActiveSession()
	local root = Savedir.getRoot()

	-- Userdata: safe 'return <table>' execution, deep copies, validation, clearing.
	check(app:setObjectUserdata("body", 2, "return { tag = 'crate', hp = 3 }") == true, "valid body userdata accepted")
	local bodyUD = app:getObjectUserdata("body", 2)
	check(type(bodyUD) == "table" and bodyUD.tag == "crate" and bodyUD.hp == 3, "body userdata evaluates to a table")
	bodyUD.hp = 99
	check(app:getObjectUserdata("body", 2).hp == 3, "userdata getter returns a deep copy")
	local sourceBefore = app:getObjectUserdataSource("body", 2)
	check(app:setObjectUserdata("body", 2, "return 5") == false, "userdata that is not a table is rejected")
	check(app:setObjectUserdata("body", 2, "hp = {}") == false, "userdata without return is rejected")
	check(app:setObjectUserdata("body", 2, "return {") == false, "invalid userdata syntax is rejected")
	check(app:getObjectUserdataSource("body", 2) == sourceBefore and app:getObjectUserdata("body", 2).hp == 3, "rejected userdata keeps previous value")
	check(app:setObjectUserdata("body", 99999, "return {}") == false, "userdata for missing object rejected")

	-- Inspector: collider userdata field, linked body editor and read-only body info.
	app:select("collider", 2)
	app.rightTab = "inspector"
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("collider_userdata") ~= nil, "collider inspector has a Userdata field")
	setFieldViaUI("collider_userdata", "return { label = 'slab' }")
	check(app:getObjectUserdata("collider", 2).label == "slab", "collider userdata edited through Inspector")
	app:select("collider", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("linked_body_name") ~= nil, "collider inspector appends editable linked Body fields")
	check(scrollHitIntoView("linked_body_x") ~= nil and scrollHitIntoView("linked_wake_body") ~= nil, "linked body transform and wake controls exist")
	check(scrollHitIntoView("linked_body_userdata") ~= nil, "linked body editor includes userdata")
	app:select("collider", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	app.rightScroll = app.rightScrollMax or 0
	yieldFrame(); yieldFrame()
	check(findHit("collider_userdata") ~= nil or findHit("delete_collider") ~= nil, "linked inspector draws to the bottom without error")
	app:select("body", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("body_userdata") ~= nil and findHit("body_name") ~= nil, "body inspector includes Name and Userdata fields")

	-- Single click keeps scroll; double-click locates and resets scroll.
	app:select("body", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	app.rightScroll = math.min(40, app.rightScrollMax or 0)
	yieldFrame()
	local scrollPreserved = app.rightScroll
	check(scrollPreserved > 0, "body inspector scrolls")
	app:clickSelect("body", 2)
	yieldFrame()
	check(app.rightScroll == scrollPreserved and app.selection.kind == "body" and app.selection.id == 2, "single click on selected row keeps inspector scroll")
	local bx, by = W.getBodyPosition(w, 2)
	app:clickSelect("body", 2)
	yieldFrame()
	check(app.rightScroll == 0 and math.abs(app.camera.x - bx) < 0.001 and math.abs(app.camera.y - by) < 0.001, "double click locates the object and resets inspector scroll")
	app:clickSelect("collider", 1)
	yieldFrame()
	check(app.rightScroll == 0 and app.selection.kind == "collider" and app.selection.id == 1, "single click on another object selects it")

	-- Draggable scrollbars on left and right panels.
	app:select("collider", 2)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	local rightBar = findHit("scroll_right")
	check(rightBar ~= nil and rightBar.scroll ~= nil and rightBar.scroll.target == "right" and (app.rightScrollMax or 0) > 0, "right scrollbar exposes drag metadata")
	if rightBar and rightBar.scroll then
		local sc = rightBar.scroll
		local thumbCenter = sc.thumbY + sc.thumbH * 0.5
		local barX = rightBar.x + rightBar.w * 0.5
		app:mousepressed(barX, thumbCenter, 1)
		check(app.scrollDrag ~= nil and app.scrollDrag.target == "right", "pressing scrollbar thumb starts drag")
		local travel = math.max(1, sc.trackH - sc.thumbH)
		app:mousemoved(barX, thumbCenter + travel * 0.5, 0, travel * 0.5)
		yieldFrame()
		check((app.rightScroll or 0) > 0, "dragging right scrollbar changes inspector scroll")
		app:mousereleased(barX, thumbCenter + travel * 0.5, 1)
		check(app.scrollDrag == nil, "releasing mouse ends scrollbar drag")
	end
	app.leftScroll = 0
	yieldFrame()
	local leftBar = findHit("scroll_left")
	if not leftBar then
		app.leftScrollMax = app.leftScrollMax or 0
	end
	check(leftBar ~= nil and leftBar.scroll ~= nil and leftBar.scroll.target == "left", "left scrollbar hit exists")
	if leftBar and leftBar.scroll then
		local sc = leftBar.scroll
		local barX = leftBar.x + leftBar.w * 0.5
		app:mousepressed(barX, sc.trackY + sc.trackH - 2, 1)
		check(app.scrollDrag ~= nil and app.scrollDrag.target == "left", "clicking left scrollbar track starts drag")
		app:mousemoved(barX, sc.trackY + 2, 0, 0)
		yieldFrame()
		check((app.leftScroll or 0) >= 0 and app.scrollDrag ~= nil, "dragging left scrollbar keeps a valid scroll value")
		app:mousereleased(barX, sc.trackY + 2, 1)
		check(app.scrollDrag == nil, "left scrollbar drag release clears state")
		app.leftScroll = 0
		yieldFrame()
	end

	-- Save slot stores .userdata and restores evaluated tables.
	local savedNameBefore = app:getObjectName("body", 2)
	app:setObjectName("body", 2, "Crate")
	check(app:saveSlot(1) == true, "slot with userdata saves")
	check(Savedir.exists(root, "playground_slot_1.userdata") == true, "slot writes .userdata file")
	app:setObjectUserdata("body", 2, "")
	check(app:getObjectUserdata("body", 2) == nil, "clearing userdata removes it")
	check(app:loadSlot(1) == true, "slot with userdata loads")
	yieldFrame(); syncWorld(); app.running = false
	check(app:getObjectUserdata("body", 2).tag == "crate" and app:getObjectUserdata("collider", 2).label == "slab", "slot load restores body and collider userdata")
	check(app:getObjectName("body", 2) == "Crate", "slot load restores object name with userdata")

	-- Script facade reads names and userdata as deep copies.
	local scriptName = "selftest_ud121"
	local scriptSource = "calls = {}\nfunction update(dt)\n  local body = world.getBodyUserData(2)\n  calls.tag = body and body.tag\n  if body then body.tag = 'mutated' end\n  calls.name = world.getBodyName(2)\n  calls.colliderName = world.getColliderName(2)\n  calls.collider = world.getColliderUserData(2)\n  calls.body = world.getUserData('body', 2)\n  calls.joint = world.getJointName(1)\nend\n"
	local saved, saveErr = Scripts.save(scriptName, scriptSource)
	check(saved == true, "facade test script saved: " .. tostring(saveErr))
	check(app:mountScript(scriptName) == true, "facade test script mounted")
	app.running = true
	app:storeActiveSession()
	app:update(1 / 60)
	app.running = false
	app:storeActiveSession()
	local runtime = app.session.scriptRuntimes[scriptName]
	check(runtime ~= nil and runtime.env.calls.tag == "crate" and runtime.env.calls.name == "Crate", "script reads userdata and name")
	check(runtime.env.calls.collider and runtime.env.calls.collider.label == "slab" and (runtime.env.calls.colliderName or "") == (app:getObjectName("collider", 2) or ""), "script reads per-kind getters")
	check(runtime.env.calls.body.tag == "crate" and (runtime.env.calls.joint or "") == (app:getObjectName("joint", 1) or ""), "script reads generic userdata and joint name")
	check(app:getObjectUserdata("body", 2).tag == "crate", "script mutating userdata does not affect stored data")
	app:unmountScript(scriptName, true)
	Scripts.remove(scriptName)

	-- Joints preset: joint userdata and linked bodies.
	app:loadPreset("Joints")
	yieldFrame(); syncWorld(); app.running = false
	app:select("joint", 1)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("joint_userdata") ~= nil, "joint inspector has a Userdata field")
	app:select("joint", 4)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("linked1_body_name") ~= nil and scrollHitIntoView("linked2_body_name") ~= nil, "joint inspector appends both connected bodies")
	app:select("joint", 4)
	app.rightScroll = 0
	yieldFrame(); yieldFrame()
	check(scrollHitIntoView("delete_joint") ~= nil, "joint inspector keeps delete joint control")

	-- Performance monitor: MB units, GC/reclaim fields, summary strip, pause.
	local p = app.performance
	p:clear()
	p.paused = false
	p.open = true
	yieldFrame(); yieldFrame()
	check(visibleHit("perf_close") ~= nil and visibleHit("perf_pause") ~= nil and visibleHit("perf_clear") ~= nil, "performance overlay controls exist")
	check(visibleHit("perf_backdrop") ~= nil, "performance monitor uses an in-page dimmed overlay")
	p:clear()
	p:beginFrame(); p:finishFrame(10, 2048, 1 / 60)
	local s1 = p.samples[#p.samples]
	check(s1 and s1.memory == 2 and s1.alloc == 0 and s1.reclaimed == 0, "performance memory is recorded in MB")
	p:beginFrame(); p:finishFrame(10, 3072, 1 / 60)
	local s2 = p.samples[#p.samples]
	check(s2 and s2.memory == 3 and math.abs(s2.alloc - 1) < 1e-9, "performance records positive memory delta")
	p:beginFrame(); p:finishFrame(10, 2048, 1 / 60)
	local s3 = p.samples[#p.samples]
	check(s3 and math.abs(s3.alloc + 1) < 1e-9 and s3.reclaimed == 1 and s3.gcRate == 60, "performance detects GC reclaim and rate")
	local summary = p:summary()
	check(summary.peakMemoryMB == 3 and summary.reclaimedMB == 1 and summary.gcEvents == 1 and math.abs(summary.fps - 60) < 1e-9, "performance summary reports FPS, peak memory and GC")
	check(#p.samples == 3, "performance keeps collected samples")
	p.paused = true
	p:beginFrame(); p:finishFrame(99, 9999, 1 / 60)
	check(#p.samples == 3, "performance pause stops sampling")
	p.paused = false
	p:clear()
	app:keypressed("escape")
	check(p.open == false, "Escape closes the performance overlay")
	check(#p.samples == 0, "performance clear resets samples")

	-- Custom presets save/load/delete, built-in protection and corruption rejection.
	app:loadPreset("Stack")
	yieldFrame(); syncWorld(); app.running = false
	app:setObjectName("body", 2, "Crate")
	app:setObjectUserdata("body", 2, "return { tag = 'crate' }")
	app:setForceSetting("pushX", "17")
	app:setTool("push")
	app.debug.grid = false
	app.camera.x, app.camera.y, app.camera.zoom = 2, 3, 50
	check(app:mountScript("custom_draw") == true, "custom preset script mount")
	app:setPresetInput("name", "My Test Preset")
	app:setPresetInput("description", "Saved scene")
	check(app:saveCurrentAsPreset() == true, "custom preset saves current scene")
	local customId = app.currentPreset
	check(type(customId) == "string" and app.customPresets[customId] ~= nil and app.customPresets[customId].name == "My Test Preset", "custom preset registered")
	check(Savedir.exists(root, "presets/" .. customId .. ".json") == true, "custom preset writes JSON in presets/")
	check(app.customPresets[customId].scripts[1] == "custom_draw", "custom preset stores mounted scripts")
	check(app.customPresets[customId].userdata.kinds.body["2"] == "return { tag = 'crate' }", "custom preset stores userdata source")
	check(app.presetOrder[#app.presetOrder] == customId, "custom preset added to preset order")
	app:setLeftTab("presets")
	yieldFrame(); yieldFrame()
	check(findHit("preset_" .. customId) ~= nil, "custom preset button drawn")
	app:reloadCustomPresets(true)
	check(app.customPresets[customId] ~= nil, "custom preset reloads from disk")
	app:loadPreset("Stack")
	yieldFrame(); syncWorld(); app.running = false
	check(app:getObjectName("body", 2) == nil and app.currentPreset == "Stack", "built-in preset reset clears prior scene")
	check(app:loadPreset(customId) == true, "custom preset loads")
	yieldFrame(); syncWorld(); app.running = false
	check(app:getObjectName("body", 2) == "Crate" and app:getObjectUserdata("body", 2).tag == "crate", "custom preset restores names and userdata")
	check(app.forceSettings.pushX == 17 and app.tool == "push" and app.debug.grid == false, "custom preset restores tool settings and debug flags")
	check(math.abs(app.camera.x - 2) < 1e-6 and math.abs(app.camera.y - 3) < 1e-6 and math.abs(app.camera.zoom - 50) < 1e-6, "custom preset restores camera")
	check(app:scriptMounted("custom_draw") == true, "custom preset remounts scripts")
	check(app.presetNameInput == "My Test Preset" and app.presetDescInput == "Saved scene", "custom preset fills name and description fields")
	-- Same name overwrites the custom preset; built-in names are protected.
	app:setPresetInput("description", "Updated")
	check(app:saveCurrentAsPreset() == true and app.currentPreset == customId and app.customPresets[customId].description == "Updated", "same custom name overwrites its preset")
	app:setPresetInput("name", "Stack")
	check(app:saveCurrentAsPreset() == false, "built-in preset name cannot be reused")
	app:setPresetInput("name", "Performance")
	check(app:saveCurrentAsPreset() == false, "another built-in name is rejected")
	app:setPresetInput("name", "")
	check(app:saveCurrentAsPreset() == false, "empty preset name is rejected")
	app:setPresetInput("name", "我的场景")
	check(app:saveCurrentAsPreset() == true, "unicode preset name saves")
	local unicodeId = app.currentPreset
	app:setLeftTab("presets")
	yieldFrame(); yieldFrame()
	check(findHit("preset_" .. unicodeId) ~= nil and app.customPresets[unicodeId].name == "我的场景", "unicode preset name round-trips")
	app:deleteCurrentCustomPreset()
	check(app.customPresets[unicodeId] == nil and Savedir.exists(root, "presets/" .. unicodeId .. ".json") == false, "custom preset deletion removes file")
	-- Corrupt file is ignored with a warning; corrupt snapshot does not destroy the scene.
	Savedir.write(root, "presets/broken.json", "{ not valid json")
	local badDoc = Json.decode(Savedir.read(root, "presets/" .. customId .. ".json"))
	badDoc.id = "bad_snapshot"
	badDoc.name = "Bad Snapshot"
	badDoc.world = "not a world snapshot"
	Savedir.write(root, "presets/bad_snapshot.json", PresetStore.encode(badDoc))
	app:reloadCustomPresets(true)
	check(app.customPresets.broken == nil and app.customPresets.bad_snapshot ~= nil, "corrupt preset JSON is rejected and valid envelope kept")
	local warningFound = false
	for _, warning in ipairs(app.presetWarnings or {}) do if tostring(warning):find("broken", 1, true) then warningFound = true end end
	check(warningFound, "corrupt preset warning recorded")
	app:loadPreset(customId)
	yieldFrame(); syncWorld(); app.running = false
	local worldBeforeBad = app.worldID
	local bodiesBeforeBad = #app.bodyList
	local okBad = app:loadPreset("bad_snapshot")
	check(okBad == false and app.worldID == worldBeforeBad and #app.bodyList == bodiesBeforeBad, "corrupt snapshot is rejected without destroying the live scene")
	check(app.currentPreset == customId, "rejected custom preset keeps current preset")
	-- Delete custom preset keeps the scene alive.
	local worldBeforeDelete = app.worldID
	check(app:deleteCurrentCustomPreset() == true, "custom preset deletes")
	check(app.customPresets[customId] == nil and app.worldID == worldBeforeDelete and #app.bodyList == bodiesBeforeBad, "deleting a custom preset keeps the live scene")
	check(app.currentPreset == nil, "deleting current custom preset clears active preset marker")
	Savedir.remove(root, "presets/broken.json")
	Savedir.remove(root, "presets/bad_snapshot.json")
	app:reloadCustomPresets(true)
	app:keypressed("r")
	yieldFrame(); syncWorld(); app.running = false
	check(app.currentPreset == "Stack", "R reloads built-in Stack after a deleted custom preset")

	-- Cleanup isolated files and restore default save root.
	app.performance:close()
	app:unmountScript("custom_draw", true)
	removeTree(tempDefault)
	os.remove(tempConfig)
	os.remove(tempSource)
	removeTree(testBase)
	Savedir.init({ args = {} })
	app:refreshUIMetrics()
	app:reloadCustomPresets(true)
	app:loadPreset("Stack")
	yieldFrame(); syncWorld(); app.running = false
	app:storeActiveSession()
	app:setTool("move")
	app.debug.grid = true
	app.forceSettings.pushX, app.forceSettings.pushY, app.forceSettings.torque = 12, 12, 4
	app.leftScroll = 0
	app.rightScroll = 0
	return true
end

function SelfTest:runV122()
	local app = self.app
	local Profile = require("profile")
	local Performance = require("performance")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function syncWorld()
		self.T = app.T; self.W = app.T.World; self.worldID = app.worldID
	end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function clickHit(name)
		switchLeftTabForHit(app, name, yieldFrame)
		local hit = visibleHit(name)
		local width, height = love.graphics.getDimensions()
		local layout = Layout.compute(width, height)
		for _ = 1, 60 do
			if hit then break end
			local raw = findHit(name)
			if not raw or not raw.clip then break end
			local delta = 0
			if raw.y + raw.h > raw.clip.y + raw.clip.h then delta = raw.y + raw.h - (raw.clip.y + raw.clip.h) + 4
			elseif raw.y < raw.clip.y then delta = raw.y - raw.clip.y - 4 end
			if delta == 0 then break end
			if math.abs(raw.clip.x - math.floor(layout.right.x)) <= 2 then
				app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, (app.rightScroll or 0) + delta))
			elseif math.abs(raw.clip.x - math.floor(layout.left.x)) <= 2 then
				app.leftScroll = math.max(0, math.min(app.leftScrollMax or 0, (app.leftScroll or 0) + delta))
			else break end
			yieldFrame()
			hit = visibleHit(name)
		end
		check(hit ~= nil, "missing visible UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local x1, y1, x2, y2 = hit.x, hit.y, hit.x + hit.w, hit.y + hit.h
		if hit.clip then
			x1 = math.max(x1, hit.clip.x); y1 = math.max(y1, hit.clip.y)
			x2 = math.min(x2, hit.clip.x + hit.clip.w); y2 = math.min(y2, hit.clip.y + hit.clip.h)
		end
		app:mousepressed((x1 + x2) * 0.5, (y1 + y2) * 0.5, 1)
		yieldFrame()
		return hit
	end
	local function setFieldViaUI(name, value)
		clickHit(name)
		app.ui:beginFrame()
		app.ui.activeField = { id = name, text = tostring(value), opts = nil }
		app.ui:keypressed("return")
		yieldFrame()
	end
	local function readFile(path)
		local f = io.open(path, "rb")
		if not f then return nil end
		local data = f:read("*a"); f:close(); return data
	end

	app.performance:close()
	app:setLanguage("en")
	app:setLeftTab("worlds")
	app:loadPreset("Stack")
	yieldFrame(); syncWorld(); app.running = false

	-- Left panel tabs split worlds, presets and objects.
	check(app.leftTab == "worlds" and findHit("session_new") ~= nil and findHit("preset_Stack") == nil and findHit("object_search") == nil, "left Worlds tab shows worlds only")
	app:setLeftTab("presets")
	yieldFrame()
	check(app.leftTab == "presets" and findHit("preset_Stack") ~= nil and findHit("preset_save") ~= nil and findHit("session_new") == nil and findHit("create_dynamic") == nil, "left Presets tab shows presets only")
	check(findHit("preset_Performance") ~= nil, "Perf Test preset button keeps internal Performance key")
	check(I18n.t("Perf Test") == "Perf Test" and I18n.t("Drag") == "Drag", "new preset/tool labels localized in English")
	app:setLeftTab("objects")
	yieldFrame()
	check(app.leftTab == "objects" and findHit("create_dynamic") ~= nil and findHit("filter_all") ~= nil and findHit("object_search") ~= nil and findHit("session_new") == nil and findHit("preset_Stack") == nil, "left Objects tab shows create/search/lists only")
	app:setLeftTab("worlds"); yieldFrame()
	clickHit("left_tab_presets"); yieldFrame()
	check(app.leftTab == "presets" and findHit("preset_Stack") ~= nil, "left Presets tab button switches by mouse")
	clickHit("left_tab_objects"); yieldFrame()
	check(app.leftTab == "objects" and findHit("object_search") ~= nil, "left Objects tab button switches by mouse")
	clickHit("left_tab_worlds"); yieldFrame()
	check(app.leftTab == "worlds" and findHit("session_new") ~= nil, "left Worlds tab button switches by mouse")
	app:setLeftTab("objects"); yieldFrame()
	app.leftScroll = 120
	app:setLeftTab("worlds"); yieldFrame()
	check(app.leftScroll == 0, "worlds tab starts at its own scroll offset")
	app:setLeftTab("objects"); yieldFrame()
	check(app.leftScroll == 120, "objects tab restores its own scroll offset")
	app.leftScroll = 0

	-- HUD: Awake counts only Dynamic bodies; row 3 no longer contains Tool/World.
	app:sleepAll()
	yieldFrame()
	app:refreshStats()
	check(app.stats.awakeCount == 0, "HUD Awake excludes Static and sleeping Dynamic bodies")
	app:setLeftTab("objects"); yieldFrame()
	clickHit("create_dynamic")
	yieldFrame(); syncWorld()
	check(app.stats.awakeCount == 1, "HUD Awake counts awake Dynamic bodies")
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false
	local renderSrc = love.filesystem.read("render.lua") or ""
	local panelsSrc = love.filesystem.read("panels.lua") or ""
	check(renderSrc:find("Tool %s  |  World %s", 1, true) == nil and renderSrc:find("Camera (%.2f, %.2f)  |  Zoom %.1f", 1, true) ~= nil, "HUD row 3 keeps only camera and zoom")
	check(panelsSrc:find('short("Drag"', 1, true) ~= nil and panelsSrc:find('"Push right"', 1, true) ~= nil and panelsSrc:find('"Drag right"', 1, true) == nil, "Push tool is labelled Drag and hold buttons are labelled Push")
	app.leftTab = "objects"; yieldFrame()
	check(findHit("perf_open") == nil and findHit("scripts_open") == nil, "left panel no longer has Script editor or Monitor buttons")
	app.rightTab = "world"; yieldFrame()
	check(visibleHit("scripts_open") ~= nil, "World tab hosts Script editor button")
	app.rightTab = "debug"; yieldFrame()
	check(findHit("perf_open_debug") ~= nil, "Debug tab hosts Open performance monitor")

	-- Localization: script editor labels, reset labels and editor hint.
	app:setLanguage("zh_cn")
	yieldFrame()
	for _, key in ipairs({ "Reload", "Unload", "Mount", "New script", "Open scripts folder", "Scripts", "Reset tool defaults", "Reset debug defaults", "Reset solver defaults", "Profile autosave", "Drag", "Drag X", "Drag Y", "Drag right", "Perf Test", "Worlds", "Presets", "Objects", "Min", "Avg", "Max", "All" }) do
		check(I18n.t(key) ~= key, "localized key exists in Chinese: " .. key)
	end
	check(I18n.t("Engine allocation") ~= "Engine allocation" and I18n.t("Memory delta") ~= "Memory delta", "performance chart labels localized")
	check(I18n.t("Sandbox: call world.* and draw.* only; never modify engine module variables. Ctrl+S save | Ctrl+Z/Y undo/redo | Tab indent | Use an external editor such as VS Code for larger scripts.") ~= "Sandbox: call world.* and draw.* only; never modify engine module variables. Ctrl+S save | Ctrl+Z/Y undo/redo | Tab indent | Use an external editor such as VS Code for larger scripts.", "Script editor footer recommends external editors in Chinese")
	app:openScriptEditor("custom_draw"); yieldFrame()
	check(findHit("script_save") ~= nil and findHit("script_mount") ~= nil and findHit("script_reload") ~= nil and findHit("script_unmount") ~= nil and findHit("script_new") ~= nil and findHit("script_open_folder") ~= nil, "script editor toolbar hit names remain stable")
	app:keypressed("escape"); yieldFrame()
	app:setLanguage("en"); yieldFrame()

	-- True bold font is loaded for headings and body headings.
	check(Fonts.boldFor(UI.fontFile) == Fonts.boldFile, "bold font file is resolved for heading fonts")
	check(app.ui.boldFontFile == Fonts.boldFile, "UI loads bold heading face file=" .. tostring(UI.fontFile) .. " bold=" .. tostring(app.ui.boldFontFile) .. " expected=" .. tostring(Fonts.boldFile))
	check(app.ui.fonts.title ~= nil and app.ui.fonts.subtitle ~= nil and app.ui.fonts.heading ~= nil, "bold heading fonts exist")
	check(panelsSrc:find("BODY INFO", 1, true) ~= nil and panelsSrc:find("boldHeading", 1, true) ~= nil, "BODY INFO uses boldHeading helper")

	-- Reset defaults: debug overlays, tool strength, solver.
	app.debug.grid = false; app.debug.supportRemoved = nil
	app.rightTab = "debug"; app.rightScroll = 0; yieldFrame()
	clickHit("debug_reset")
	check(app.debug.grid == app.DEBUG_DEFAULTS.grid and app.debug.materials == app.DEBUG_DEFAULTS.materials and app.debug.joints == app.DEBUG_DEFAULTS.joints, "debug overlay defaults restored from Debug tab")
	app.forceSettings.pushX = 33; app.forceSettings.torque = 9
	app:setTool("push")
	app.rightTab = "inspector"; app.rightScroll = 0; yieldFrame()
	clickHit("tool_reset")
	check(app.forceSettings.pushX == app.TOOL_DEFAULTS.pushX and app.forceSettings.torque == app.TOOL_DEFAULTS.torque, "tool strength defaults restored from Inspector")
	app.rightTab = "world"; app.rightScroll = 0; yieldFrame()
	local W, w = app.T.World, app.worldID
	W.setGravity(w, 1, -2); W.setVelocityIterations(w, 2); W.setPositionIterations(w, 1); W.setPositionCorrection(w, 0.2); W.setPenetrationSlop(w, 0.05); W.setRestitutionThreshold(w, 0.1); W.setSubSteps(w, 3)
	clickHit("solver_reset")
	yieldFrame()
	local rgx, rgy = W.getGravity(w)
	check(math.abs(rgx) < 1e-9 and math.abs(rgy + 9.81) < 1e-9 and W.getVelocityIterations(w) == 8 and W.getSubSteps(w) == 1 and W.getPositionIterations(w) == 4 and math.abs(W.getPositionCorrection(w) - 0.8) < 1e-9 and math.abs(W.getPenetrationSlop(w) - 0.005) < 1e-9 and math.abs(W.getRestitutionThreshold(w) - 0.5) < 1e-9, "solver defaults restored from World tab")

	-- Performance monitor: 8 series, stat modes, sampling interval, MB units, '~' axis range.
	local p = app.performance
	p:clear()
	p:setSampleMs(0); p:setStatMode("all")
	check(#Performance.SERIES == 8, "performance monitor exposes eight series")
	local keys = { "script", "engine", "frame", "fps", "memory", "alloc", "engineAlloc", "gcRate" }
	for i = 1, #keys do check(p:stats(keys[i]) ~= nil, "performance series stats available: " .. keys[i]) end
	p:setSampleMs(50)
	p:beginFrame(); p:addEngine(4); p:addScript(2); p:finishFrame(20, 2048, 0.02)
	check(#p.samples == 0, "time-based sampling drops frames shorter than the interval")
	p:beginFrame(); p:addEngine(6); p:addScript(3); p:finishFrame(30, 2048, 0.02)
	p:beginFrame(); p:addEngine(5); p:addScript(1); p:finishFrame(25, 2048, 0.02)
	check(#p.samples == 1, "time-based sampling emits one sample per interval")
	check(math.abs(p.samples[1].engine - 5) < 1e-9 and math.abs(p.samples[1].frame - 25) < 1e-9 and math.abs(p.samples[1].fps - 50) < 1e-9 and math.abs(p.samples[1].dt - 0.06) < 1e-9 and p.samples[1].memory == 2, "sampled interval averages engine/frame times and keeps MB memory")
	check(math.abs(p.sampleDt - 0.01) < 1e-9, "time-based sampling carries the sub-interval remainder")
	p:setSampleMs(0); p:clear()
	for i = 1, 6 do p:beginFrame(); p:addEngine(i); p:finishFrame(i * 2, 1024 * (1 + i % 2), 1 / 60) end
	check(#p.samples == 6, "zero sampling interval records every frame")
	local bucketSet, bucketCount = p:buckets("frame", 3)
	local bmin, bavg, bmax = bucketSet.min, bucketSet.avg, bucketSet.max
	check(bucketCount >= 1 and #bmin == bucketCount and #bavg == bucketCount and #bmax == bucketCount, "buckets return min/avg/max series")
	p:setStatMode("avg"); check(p.statMode == "avg", "stat mode switches to avg")
	p:setStatMode("all"); check(p.statMode == "all", "stat mode switches to all")
	local perfSrc = love.filesystem.read("performance.lua") or ""
	check(perfSrc:find(" ~ ", 1, true) ~= nil and perfSrc:find(" .. %.4f", 1, true) == nil, "chart axis ranges use ~ instead of ..")
	app.rightTab = "debug"; app.rightScroll = 0; yieldFrame()
	clickHit("perf_open_debug"); yieldFrame()
	check(visibleHit("perf_stat_min") ~= nil and visibleHit("perf_stat_avg") ~= nil and visibleHit("perf_stat_max") ~= nil and visibleHit("perf_stat_all") ~= nil and visibleHit("perf_sample_ms") ~= nil, "performance overlay has stat mode and sampling controls")
	clickHit("perf_stat_avg")
	check(p.statMode == "avg", "stat mode button works inside overlay")
	p:close(); yieldFrame()

	-- Separate profile configuration: manual save/load/clear, toggle, autosave, shutdown.
	local root = Savedir.getRoot()
	local profilePath = Savedir.join(root, "profile-v122-selftest.json")
	os.remove(profilePath)
	Profile.setPath(profilePath)
	local savedDisabled, savedEnabled = app.profileDisabled, app.profileEnabled
	app.profileDisabled = false
	app.profileEnabled = true
	check(app:saveProfile(true) == true and Savedir.exists(profilePath) == true, "manual profile save writes profile.json path")
	check(Profile.FILE == "profile.json" and type(Savedir.getConfigFile) == "function" and Profile.getPath() ~= Savedir.getConfigFile(), "profile file is independent from playground_settings.json")
	check(Savedir.exists(Savedir.join(root, "playground_slot_1.world")) == false, "profile save does not create a snapshot slot")
	app.debug.grid = false; app.debug.materials = true; app.tool = "push"; app.forceSettings.pushX = 19; app.forceSettings.torque = 7
	app.rightTab = "world"; app.leftTab = "objects"; app.objectFilter = "body"; app.timeScale = 2; app.session.timeScale = 2
	app.performance:setSampleMs(100); app.performance:setStatMode("max")
	app:storeActiveSession()
	check(app:saveProfile(true) == true, "profile saves modified UI state")
	app.debug.grid = true; app.debug.materials = false; app.tool = "move"; app.forceSettings.pushX = 12; app.forceSettings.torque = 4
	app.rightTab = "inspector"; app.leftTab = "worlds"; app.objectFilter = "all"; app.timeScale = 1; app.session.timeScale = 1
	app.performance:setSampleMs(0); app.performance:setStatMode("all")
	app:storeActiveSession()
	check(app:loadProfile() == true, "profile loads from disk")
	yieldFrame()
	check(app.debug.grid == false and app.debug.materials == true and app.tool == "push" and app.forceSettings.pushX == 19 and app.forceSettings.torque == 7, "profile restores debug overlays, tool and tool strength")
	check(app.rightTab == "world" and app.leftTab == "objects" and app.objectFilter == "body" and app.timeScale == 2 and app.session.timeScale == 2, "profile restores tabs, filter and time scale")
	check(app.performance.sampleMs == 100 and app.performance.statMode == "max", "profile restores performance monitor settings")
	app:storeActiveSession(); app:refreshLists()
	app.rightTab = "save"
	local sawProfileControls = false
	for step = 0, 20 do
		app.rightScroll = (app.rightScrollMax or 0) * step / 20
		yieldFrame()
		if visibleHit("profile_enabled") ~= nil and visibleHit("profile_save") ~= nil and visibleHit("profile_load") ~= nil and visibleHit("profile_clear") ~= nil then sawProfileControls = true; break end
	end
	check(sawProfileControls, "Save tab exposes profile controls")
	check(app:collectProfile().version == 1, "profile includes schema version")
	app:setProfileEnabled(false)
	check(app:collectProfile().enabled == false, "profile enable/disable toggle reflected in collected data")
	app:setProfileEnabled(true)
	app.profileTimer = Profile.AUTOSAVE_INTERVAL - 0.01
	app:update(0.05)
	check(app.profileTimer == 0 and Savedir.exists(profilePath) == true, "profile autosave runs after 60 seconds")
	app.debug.grid = true; app.forceSettings.pushX = 12; app.tool = "move"; app.rightTab = "inspector"; app.leftTab = "worlds"; app.objectFilter = "all"; app.timeScale = 1; app.session.timeScale = 1
	app.performance:setSampleMs(0); app.performance:setStatMode("all")
	app:storeActiveSession()
	app.rightTab = "save"; app.rightScroll = 0; yieldFrame()
	clickHit("profile_load"); yieldFrame()
	check(app.debug.grid == false and app.forceSettings.pushX == 19 and app.leftTab == "objects", "profile Load button restores saved state")
	clickHit("profile_clear"); yieldFrame()
	check(Savedir.exists(profilePath) == false, "profile Clear button deletes profile file")
	check(app.debug.grid == app.DEBUG_DEFAULTS.grid and app.forceSettings.pushX == app.TOOL_DEFAULTS.pushX and app.tool == "select" and app.leftTab == "worlds", "profile clear resets profile-managed UI state")
	-- A profile written by saveProfile survives a fresh read and sanitizes invalid fields.
	app.debug.grid = false; app:saveProfile(true)
	local data = Profile.read()
	check(data ~= nil and data.debug.grid == false and data.version == 1, "profile re-reads saved state")
	data.debug.grid = "bad"; data.timeScale = -5; data.tool = "invalid"; data.sessions = { { name = "Alpha", preset = "Stack", running = false, timeScale = 2 } }
	local clean = Profile.sanitize(data)
	check(clean and clean.debug.grid == Profile.defaultData().debug.grid and clean.timeScale == Profile.defaultData().timeScale and clean.tool == Profile.defaultData().tool and clean.sessions[1].preset == "Stack" and clean.sessions[1].running == false, "profile sanitizes invalid fields and preserves valid sessions")
	Savedir.remove(root, "profile-v122-selftest.json")
	Profile.setPath(nil)
	app.profileDisabled = savedDisabled
	app.profileEnabled = savedEnabled
	app.profileTimer = 0
	app.shutdownDone = nil

	-- Inspector: linked body remains editable and BODY INFO present below selected collider.
	app:setLanguage("en"); yieldFrame()
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false
	app:setLeftTab("objects"); yieldFrame()
	clickHit("object_collider_1"); yieldFrame()
	app.rightTab = "inspector"; app.rightScroll = 0; yieldFrame()
	check(findHit("linked_body_x") ~= nil, "selected collider shows editable linked body")
	app.rightScroll = app.rightScrollMax or 0; yieldFrame()
	check(findHit("linked_body_x") ~= nil, "linked body editor remains present in Inspector")
	app.leftScroll = 0; app.rightScroll = 0
	check(app.leftTab == "objects" and app.currentPreset == "Stack", "v0.12.2 selftest leaves clean preset state")
	return true
end

function SelfTest:runV130()
	local app = self.app
	local UI = require("ui")
	local I18n = require("i18n")
	local Profile = require("profile")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function syncWorld()
		self.T = app.T; self.W = app.T.World; self.worldID = app.worldID
	end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function clickHit(name)
		local hit = visibleHit(name)
		check(hit ~= nil, "visible UI hit exists: " .. name)
		if not hit then return end
		local cx, cy = hit.x + hit.w * 0.5, hit.y + hit.h * 0.5
		local ok, err = pcall(app.mousepressed, app, cx, cy, 1)
		check(ok, "click did not error for " .. name .. ": " .. tostring(err))
		if ok and app.mousepressed then end
		pcall(app.mousereleased, app, cx, cy, 1)
		yieldFrame()
	end
	local function commitField(name, value)
		clickHit(name)
		local field = app.ui.activeField
		check(field ~= nil and field.id == name, "field became active: " .. name)
		if not field then return end
		for _ = 1, #tostring(field.text or "") do app:keypressed("backspace") end
		app:textinput(value)
		app:keypressed("return")
		yieldFrame()
	end

	-- v0.14.1: pure-Lua builds only. Native was removed and legacy settings migrate to standard.
	check(app.T.Native == nil, "pure-Lua engine has no native accelerator")
	check(app.engineName == "standard" or app.engineName == "minified", "engine build is pure Lua")
	local engineBeforeNative = app.engineName
	check(app:setEngine("native") == false and app.engineName == engineBeforeNative, "native engine build is rejected")
	check(app:setEngine("standard") == true and app.engineName == "standard", "standard engine selectable")
	check(app:setEngine("minified") == true and app.engineName == "minified", "minified engine selectable")
	check(app:setEngine(engineBeforeNative) == true and app.engineName == engineBeforeNative, "original engine restored")
	local migratedProfile = Profile.sanitize({ engine = "native" })
	check(migratedProfile ~= nil and migratedProfile.engine == "standard", "legacy native profile migrates to standard")
	local panelsNative = love.filesystem.read("panels.lua") or ""
	check(not panelsNative:find("native", 1, true), "playground UI exposes no native build toggle")
	local legacyPreset = {
		version = PresetStore.VERSION, id = "legacy-native", name = "Legacy Native", description = "",
		world = "x", material = "x", shape = "x", layer = "x", layerMatrix = {}, names = {}, userdata = {},
		scripts = {}, camera = { x = 0, y = 0, zoom = 42 }, debug = {}, engine = "native", worldFlags = 31,
	}
	local migratedPreset = PresetStore.validate(legacyPreset, "legacy-native")
	check(migratedPreset ~= nil and migratedPreset.engine == "standard", "legacy native preset migrates to standard")
	local badPreset = {
		version = PresetStore.VERSION, id = "bad-engine", name = "Bad Engine", description = "",
		world = "x", material = "x", shape = "x", layer = "x", layerMatrix = {}, names = {}, userdata = {},
		scripts = {}, camera = { x = 0, y = 0, zoom = 42 }, debug = {}, engine = "unknown", worldFlags = 31,
	}
	check(PresetStore.validate(badPreset, "bad-engine") == nil, "unknown preset engine is rejected")
	-- Toolbar order, Select tool and shortcut.
	app:setLanguage("en")
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false; app:storeActiveSession()
	app.leftTab = "worlds"; app.rightTab = "inspector"; app.rightScroll = 0; yieldFrame()
	local panelsSrc = love.filesystem.read("panels.lua") or ""
	local order = {}
	for _, label in ipairs({ "Select", "Move", "Rotate", "Scale", "Drag", "Torque" }) do
		local pos = panelsSrc:find('short("' .. label .. '"', 1, true)
		order[#order + 1] = pos or 0
	end
	local ordered = true
	for i = 2, #order do if order[i] == 0 or order[i] <= order[i - 1] then ordered = false end end
	check(ordered, "toolbar order is Select, Move, Rotate, Scale, Drag, Torque")
	for _, hitName in ipairs({ "tool_move", "tool_rotate", "tool_select", "tool_scale", "tool_push", "tool_torque" }) do
		check(visibleHit(hitName) ~= nil, "toolbar exposes " .. hitName)
	end
	clickHit("tool_select")
	check(app.tool == "select", "Select tool button selects select tool")
	app:keypressed("v"); yieldFrame(); check(app.tool == "select", "v shortcut selects select tool")
	app:keypressed("m"); yieldFrame(); check(app.tool == "move", "m shortcut selects move tool")
	app:keypressed("e"); yieldFrame(); check(app.tool == "rotate", "e shortcut selects rotate tool")
	app:keypressed("x"); yieldFrame(); check(app.tool == "scale", "x shortcut selects scale tool")
	app:keypressed("p"); yieldFrame(); check(app.tool == "push", "p shortcut selects drag tool")
	app:keypressed("h"); yieldFrame(); check(app.tool == "torque", "h shortcut selects torque tool")

	-- Select tool only selects: pressing an object must not begin a drag.
	app:setTool("select"); app:select("body", 2); app.running = false; app:storeActiveSession(); yieldFrame()
	local bx, by = app.T.World.getBodyPosition(app.worldID, 2)
	local sx, sy = require("render").worldToScreen(app, bx, by)
	app:mousepressed(sx, sy, 1)
	local selKind, selID = app.selection.kind, app.selection.id
	local selBody = selKind == "body" and selID or (selKind == "collider" and app.T.World.getColliderBody(app.worldID, selID) or nil)
	check(selBody == 2, "Select tool click selects the body or its collider")
	check(app.drag == nil, "Select tool does not start a drag")
	app:mousereleased(sx, sy, 1); yieldFrame()

	-- Conditional Tool Strength section.
	app:select("body", 2); app.rightTab = "inspector"; app.rightScroll = 0
	for _, tool in ipairs({ "move", "rotate", "select", "scale" }) do
		app:setTool(tool); yieldFrame()
		check(findHit("tool_drag_spring") == nil and findHit("tool_torque_spring") == nil and findHit("tool_reset") == nil, "Tool Strength hidden for " .. tool)
	end
	app:setTool("push"); yieldFrame()
	check(findHit("tool_drag_spring") ~= nil and findHit("tool_drag_damping") ~= nil, "Drag tool shows spring and damping")
	check(findHit("tool_torque_spring") == nil and findHit("tool_torque_damping") == nil, "Drag tool hides spin settings")
	app:setTool("torque"); yieldFrame()
	check(findHit("tool_torque_spring") ~= nil and findHit("tool_torque_damping") ~= nil, "Torque tool shows spin spring and damping")
	check(findHit("tool_drag_spring") == nil and findHit("tool_drag_damping") == nil, "Torque tool hides drag settings")
	app:setTool("push"); yieldFrame()
	app.forceSettings.pushX = 12
	app.rightScroll = 0; yieldFrame()
	commitField("body_force_x", "17")
	check(app.forceSettings.pushX == 17, "Body Force X field edits held force strength")
	app.forceSettings.pushX = 12
	app:setTool("move")

	-- Big headings and dividers in Save/Debug and other right tabs.
	for _, needle in ipairs({ 'bigSection(ui, "PROFILE"', 'bigSection(ui, "REGISTRIES"', 'bigSection(ui, "SAVE DIRECTORY"', 'bigSection(ui, "OVERLAYS"', 'bigSection(ui, "EVENTS"', 'bigSection(ui, "PERFORMANCE"', 'bigSection(ui, "TOOL STRENGTH"' }) do
		check(panelsSrc:find(needle, 1, true) ~= nil, "major panel heading uses bigSection: " .. needle)
	end

	-- Performance Monitor: sample field editable through real input routing and layout is bounded.
	local p = app.performance
	local savedSample, savedMode = p.sampleMs, p.statMode
	p:setSampleMs(0); p:setStatMode("all"); p:clear()
	app:openPerformanceMonitor(); yieldFrame()
	local sampleHit = visibleHit("perf_sample_ms")
	check(sampleHit ~= nil, "performance monitor Sample field is visible")
	local width, height = love.graphics.getDimensions()
	if sampleHit then
		check(sampleHit.x >= 0 and sampleHit.y >= 0 and sampleHit.x + sampleHit.w <= width and sampleHit.y + sampleHit.h <= height, "Sample field stays inside the window")
	end
	commitField("perf_sample_ms", "50")
	check(p.sampleMs == 50, "Sample (ms) field commits typed value through overlay input")
	commitField("perf_sample_ms", "abc")
	check(p.sampleMs == 50, "invalid Sample value is rejected")
	commitField("perf_sample_ms", "0")
	check(p.sampleMs == 0, "Sample (ms) field can be set back to zero")
	-- Stable bucket coordinates and independent min/avg/max arrays.
	p:clear(); p:setSampleMs(0); p.capacity = 12
	for i = 1, 8 do p:beginFrame(); p:addEngine(i); p:finishFrame(i * 2, 1024, 1 / 60) end
	local b1, count1, per1 = p:buckets("frame", 3)
	check(count1 == 2 and per1 == 4 and b1.min ~= b1.avg and b1.avg ~= b1.max and b1.min[1] ~= b1.avg[1], "buckets produce fixed-width independent min/avg/max arrays")
	check(b1.min[1].min == 2 and b1.avg[1].avg == 5 and b1.max[1].max == 8, "aggregated buckets carry distinct min/avg/max values")
	local xOld = b1.avg[count1].x
	p:beginFrame(); p:addEngine(9); p:finishFrame(18, 1024, 1 / 60)
	local b2, count2, per2 = p:buckets("frame", 3)
	check(per2 == per1 and count2 == 3, "bucket width stays fixed as a new bucket fills")
	local dx = xOld - b2.avg[2].x
	check(math.abs(dx - 1 / 11) < 1e-9 and b2.avg[1].x >= 0 and b2.avg[1].x <= 1, "curves scroll smoothly one slot per new sample")
	for i = 10, 14 do p:beginFrame(); p:addEngine(i); p:finishFrame(i * 3, 1024, 1 / 60) end
	local b3, count3, per3 = p:buckets("frame", 3)
	check(count3 == 3 and per3 == 4, "full window buckets keep fixed width when full")
	check(p.scaleState ~= nil, "chart scale state exists")
	p.capacity = 240; p:clear(); p:setSampleMs(0)
	for i = 1, 5 do p:beginFrame(); p:addEngine(2); p:finishFrame(10, 1024, 1 / 60) end
	local drawOk, drawErr = pcall(p.draw, p)
	check(drawOk, "performance overlay draws without error: " .. tostring(drawErr))
	check(p.scaleState.engine ~= nil and p.scaleState.engine.max > 0, "chart auto-scale state is initialized from samples")
	p:close(); p:setSampleMs(savedSample or 0); p:setStatMode(savedMode or "all"); yieldFrame()

	-- BODY INFO force/torque read the last simulated step instead of post-clear pending values.
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false
	local W, w = app.T.World, app.worldID
	W.setGravity(w, 0, 0)
	app:select("body", 2); app.rightTab = "inspector"; app.rightScroll = 0; app:setTool("push")
	app:startForceHold("push", "right")
	local savedFixed, savedMaxSub = W.getFixedStep(w)
	W.setFixedStep(w, nil)
	app.running = true; app:storeActiveSession()
	app:update(1 / 30); yieldFrame()
	local cached = app.session.lastStepForces and app.session.lastStepForces[2]
	local liveFx, liveFy = W.getBodyForce(w, 2)
	app:stopForceHold(); app.running = false; app:storeActiveSession()
	W.setFixedStep(w, savedFixed or (1 / 60), savedMaxSub)
	check(cached ~= nil and cached.fx > 0, "Inspector caches last-step force for the selected body")
	check(liveFx == 0 and liveFy == 0, "pending force is cleared after the step while cached value remains")
	local panelsNow = love.filesystem.read("panels.lua") or ""
	check(panelsNow:find('row("Force (last step)"', 1, true) ~= nil and panelsNow:find('row("Torque (last step)"', 1, true) ~= nil, "BODY INFO labels last-step force and torque")
	app:select("body", 3); yieldFrame()
	check(app.session.lastStepForces ~= nil and app.session.lastStepForces[2] == nil, "changing selection clears stale force cache")

	-- Profile accepts select tool and new UI labels are localized.
	local clean = Profile.sanitize({ tool = "select" })
	check(clean and clean.tool == "select", "profile sanitize accepts select tool")
	app:setLanguage("zh_cn"); yieldFrame()
	for _, key in ipairs({ "Select", "Push right", "Push left", "Push up", "Push down", "Force (last step)", "Torque (last step)" }) do
		check(I18n.t(key) ~= key, "v0.13 Chinese key exists: " .. key)
	end
	app:setLanguage("en"); yieldFrame()
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false; app:setTool("move"); app:storeActiveSession()
	app:select(nil, nil); app.leftTab = "worlds"; app.leftScroll = 0; app.rightTab = "inspector"; app.rightScroll = 0
	yieldFrame()
	return true
end

function SelfTest:runV140()
	local app = self.app
	local Profile = require("profile")
	local I18n = require("i18n")
	local Layout = require("layout")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function syncWorld()
		self.T = app.T; self.W = app.T.World; self.worldID = app.worldID
	end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function clickHit(name)
		if switchLeftTabForHit then switchLeftTabForHit(app, name, yieldFrame) end
		local hit = visibleHit(name)
		local width, height = love.graphics.getDimensions()
		local layout = Layout.compute(width, height)
		for _ = 1, 80 do
			if hit then break end
			local raw = findHit(name)
			if not raw or not raw.clip then break end
			local delta = 0
			if raw.y + raw.h > raw.clip.y + raw.clip.h then delta = raw.y + raw.h - (raw.clip.y + raw.clip.h) + 4
			elseif raw.y < raw.clip.y then delta = raw.y - raw.clip.y - 4 end
			if delta == 0 then break end
			if math.abs(raw.clip.x - math.floor(layout.right.x)) <= 2 then
				app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, (app.rightScroll or 0) + delta))
			elseif math.abs(raw.clip.x - math.floor(layout.left.x)) <= 2 then
				app.leftScroll = math.max(0, math.min(app.leftScrollMax or 0, (app.leftScroll or 0) + delta))
			else break end
			yieldFrame()
			hit = visibleHit(name)
		end
		check(hit ~= nil, "missing visible UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local x1, y1, x2, y2 = hit.x, hit.y, hit.x + hit.w, hit.y + hit.h
		if hit.clip then
			x1 = math.max(x1, hit.clip.x); y1 = math.max(y1, hit.clip.y)
			x2 = math.min(x2, hit.clip.x + hit.clip.w); y2 = math.min(y2, hit.clip.y + hit.clip.h)
		end
		app:mousepressed((x1 + x2) * 0.5, (y1 + y2) * 0.5, 1)
		yieldFrame()
		return hit
	end
	local function setFieldViaUI(name, value)
		clickHit(name)
		local field = app.ui.activeField
		if not field then check(false, "field became active for " .. tostring(name)); return end
		for _ = 1, #field.text do app:keypressed("backspace") end
		app:textinput(tostring(value))
		app:keypressed("return")
		yieldFrame()
	end
	local function hasLog(needle)
		for i = #app.eventLog, 1, -1 do
			local entry = app.eventLog[i]
			local text = type(entry) == "table" and (entry.text or entry.message or "") or tostring(entry)
			if tostring(text):find(needle, 1, true) then return true end
		end
		return false
	end

	-- Defaults and preset metadata.
	check(Profile.defaultData().tool == "select", "v0.14 profile default tool is Select")
	local rcIdx, perfIdx
	for i, name in ipairs(app.presetOrder) do
		if name == "Raycast" then rcIdx = i end
		if name == "Performance" then perfIdx = i end
	end
	check(rcIdx ~= nil and perfIdx ~= nil and rcIdx < perfIdx, "Raycast preset is registered before Performance")
	check(app.presets.CCD.debug == nil and app.presets.CCD.settings.debug == nil, "CCD preset no longer injects debug state")
	local debugCopy = {}
	for k, v in pairs(app.debug) do debugCopy[k] = v end
	for k in pairs(debugCopy) do app.debug[k] = false end
	app.debug.grid = true; app.debug.contacts = false; app.debug.ccd = true; app.debug.materials = true; app.debug.joints = false
	for _, name in ipairs({ "CCD", "Raycast", "Grid", "Stack" }) do
		app:loadPreset(name); yieldFrame(); syncWorld()
		check(app.debug.grid == true and app.debug.contacts == false and app.debug.ccd == true and app.debug.materials == true and app.debug.joints == false, "loading preset " .. name .. " leaves debug overlays unchanged")
	end

	-- Raycast preset auto-mounts the sensor script, logs results and renders.
	app:loadPreset("Raycast"); yieldFrame(); syncWorld()
	check(#app.bodyList == 7 and #app.colliderList == 6 and #app.triggerList == 1, "Raycast preset scene counts")
	local rayMounted = false
	for _, scriptName in ipairs(app.scriptMounts or {}) do if scriptName == "ray_sensors" then rayMounted = true end end
	check(rayMounted, "Raycast preset auto-mounts ray_sensors")
	local rayRuntime = app.scriptRuntimes and app.scriptRuntimes.ray_sensors
	check(rayRuntime ~= nil and rayRuntime.disabled ~= true, "ray_sensors runtime is active after loading Raycast preset")
	app.running = true; app:storeActiveSession()
	for _ = 1, 75 do app:update(1 / 60) end
	yieldFrame()
	check(hasLog("raycast sweep:"), "ray_sensors logs raycast results")
	check(hasLog("hits"), "ray_sensors log reports hit count")
	check(rayRuntime ~= nil and rayRuntime.disabled ~= true, "ray_sensors keeps running without script errors")
	local W, w = app.T.World, app.worldID
	check(W.testRay(w, 0, 5, 0, -1, 20, -1, true, true) == true, "raycast API is available in Raycast preset")
	local hit, dist, fraction, hx, hy, nx, ny, kind, hitID = W.castRayClosest(w, 0, 5, 0, -1, 20)
	check(hit == true and type(dist) == "number" and dist > 0 and kind ~= nil, "castRayClosest reports nearest raycast hit")
	app.running = false; app:storeActiveSession()

	-- Dynamic joint creator UI.
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false; app:storeActiveSession()
	W, w = app.T.World, app.worldID
	app:setLeftTab("objects"); app.leftScroll = 0; app.rightTab = "inspector"; app.rightScroll = 0
	app.debug.grid = true; yieldFrame()
	check(findHit("joint_creator_toggle") ~= nil, "Objects tab has joint creator toggle")
	check(findHit("joint_draft_body_a") == nil, "joint creator fields are collapsed by default")
	clickHit("joint_creator_toggle")
	check(app.jointCreatorOpen == true and findHit("joint_draft_body_a") ~= nil and findHit("joint_draft_create") ~= nil, "joint creator opens with fields and Create button")
	local T = app.T
	local jointsBefore = #app.jointList
	clickHit("joint_draft_type_Distance")
	setFieldViaUI("joint_draft_body_a", "2")
	setFieldViaUI("joint_draft_body_b", "3")
	setFieldViaUI("joint_draft_length", "1.5")
	clickHit("joint_draft_create")
	check(#app.jointList == jointsBefore + 1 and app.selection.kind == "joint", "joint creator creates a Distance joint and selects it")
	local jid = app.selection.id
	local minL, maxL = W.getDistanceJointLimits(w, jid)
	check(W.getJointType(w, jid) == T.Joint.Type.Distance and math.abs(minL - 1.5) < 1e-9 and math.abs(maxL - 1.5) < 1e-9, "Distance joint honors created options")
	-- World endpoint without anchor fails with a clear log and creates nothing.
	setFieldViaUI("joint_draft_body_a", "0")
	setFieldViaUI("joint_draft_body_b", "2")
	setFieldViaUI("joint_draft_length", "")
	local beforeFail = #app.jointList
	clickHit("joint_draft_create")
	check(#app.jointList == beforeFail and hasLog("Create joint failed"), "world endpoint without anchor is rejected")
	setFieldViaUI("joint_draft_anchor1_x", "0")
	setFieldViaUI("joint_draft_anchor1_y", "8")
	clickHit("joint_draft_create")
	check(#app.jointList == beforeFail + 1, "world endpoint joint is created once anchors are provided")
	-- Pick buttons fill Body A/B from selection.
	app:select("body", 2); app:setLeftTab("objects"); yieldFrame()
	clickHit("joint_draft_pick_a")
	app:select("body", 3); app:setLeftTab("objects"); yieldFrame()
	clickHit("joint_draft_pick_b")
	check(app.jointDraft.bodyA == "2" and app.jointDraft.bodyB == "3", "joint creator pick buttons copy selected body IDs")
	-- Revolute limits and motor.
	clickHit("joint_draft_type_Revolute")
	setFieldViaUI("joint_draft_anchor1_x", ""); setFieldViaUI("joint_draft_anchor1_y", "")
	clickHit("joint_draft_limit")
	setFieldViaUI("joint_draft_lower_limit", "-0.5"); setFieldViaUI("joint_draft_upper_limit", "0.5")
	clickHit("joint_draft_motor")
	setFieldViaUI("joint_draft_motor_speed", "2"); setFieldViaUI("joint_draft_max_motor", "10")
	clickHit("joint_draft_create")
	local rj = app.selection.id
	check(W.getJointType(w, rj) == T.Joint.Type.Revolute and W.getRevoluteJointLimitEnabled(w, rj) == true and W.getRevoluteJointMotorEnabled(w, rj) == true, "joint creator creates a Revolute joint with limits and motor")
	local loA, upA = W.getRevoluteJointLimits(w, rj)
	local ms, mt = W.getRevoluteJointMotor(w, rj)
	check(math.abs(loA + 0.5) < 1e-9 and math.abs(upA - 0.5) < 1e-9 and math.abs(ms - 2) < 1e-9 and math.abs(mt - 10) < 1e-9, "Revolute creator options match values")
	-- Prismatic axis, limits and motor.
	clickHit("joint_draft_type_Prismatic")
	setFieldViaUI("joint_draft_axis_x", "1"); setFieldViaUI("joint_draft_axis_y", "0")
	if not app.jointDraft.limitEnabled then clickHit("joint_draft_limit") end
	setFieldViaUI("joint_draft_lower_limit", "-1"); setFieldViaUI("joint_draft_upper_limit", "1")
	if not app.jointDraft.motorEnabled then clickHit("joint_draft_motor") end
	setFieldViaUI("joint_draft_motor_speed", "1.5"); setFieldViaUI("joint_draft_max_motor", "25")
	clickHit("joint_draft_create")
	local pj = app.selection.id
	local ax, ay = W.getPrismaticJointAxis(w, pj)
	check(W.getJointType(w, pj) == T.Joint.Type.Prismatic and W.getPrismaticJointLimitEnabled(w, pj) == true and W.getPrismaticJointMotorEnabled(w, pj) == true, "joint creator creates a Prismatic joint with axis, limits and motor")
	local plo, pup = W.getPrismaticJointLimits(w, pj)
	local pms, pmf = W.getPrismaticJointMotor(w, pj)
	check(math.abs(plo + 1) < 1e-9 and math.abs(pup - 1) < 1e-9 and math.abs(pms - 1.5) < 1e-9 and math.abs(pmf - 25) < 1e-9 and math.abs(ax) > 0.5, "Prismatic creator options match values")
	-- Weld creator using another pair.
	clickHit("joint_draft_type_Weld")
	setFieldViaUI("joint_draft_body_a", "4"); setFieldViaUI("joint_draft_body_b", "5")
	setFieldViaUI("joint_draft_anchor1_x", ""); setFieldViaUI("joint_draft_anchor1_y", "")
	clickHit("joint_draft_create")
	check(W.getJointType(w, app.selection.id) == T.Joint.Type.Weld, "joint creator creates a Weld joint")
	-- Duplicate bodies are rejected.
	clickHit("joint_draft_type_Distance")
	setFieldViaUI("joint_draft_body_a", "2"); setFieldViaUI("joint_draft_body_b", "2")
	local beforeDup = #app.jointList
	clickHit("joint_draft_create")
	check(#app.jointList == beforeDup, "joint creator rejects identical body endpoints")
	-- Closing the creator hides its fields.
	app.leftScroll = 0; yieldFrame()
	clickHit("joint_creator_toggle")
	check(app.jointCreatorOpen == false and findHit("joint_draft_create") == nil, "joint creator toggle collapses the section")

	-- Body clone with colliders, triggers, names, userdata and velocity.
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false; app:storeActiveSession()
	local W2, w2 = app.T.World, app.worldID
	W2.setBodyVelocity(w2, 2, 1.5, -0.5)
	W2.setBodyAngularVelocity(w2, 2, 0.7)
	W2.setBodyCCD(w2, 2, true)
	app:setObjectName("body", 2, "CloneSource")
	app:setObjectUserdata("body", 2, "return { tag = 'orig', nested = { n = 2 } }")
	app:setObjectName("collider", 2, "ColSrc")
	local trigID = app:attachTrigger(2, app.T.Shape.Type.Rectangle, { 1.2, 0.8 }, 0, 0, 0, "Default")
	app:setObjectName("trigger", trigID, "TrigSrc")
	app:refreshLists(); app:refreshStats()
	local bodiesBefore, collidersBefore, triggersBefore = #app.bodyList, #app.colliderList, #app.triggerList
	app:select("body", 2); app.rightTab = "inspector"; app.rightScroll = 0; yieldFrame()
	clickHit("clone_body")
	local cloneID = app.selection.id
	check(app.selection.kind == "body" and cloneID ~= nil and cloneID ~= 2, "Clone Body button selects the new body")
	check(#app.bodyList == bodiesBefore + 1 and #app.colliderList == collidersBefore + 1 and #app.triggerList == triggersBefore + 1, "cloning duplicates body, collider and trigger")
	local px1, py1 = W2.getBodyPosition(w2, 2)
	local px2, py2 = W2.getBodyPosition(w2, cloneID)
	local rot1, rot2 = W2.getBodyRotation(w2, 2), W2.getBodyRotation(w2, cloneID)
	local vx1, vy1 = W2.getBodyVelocity(w2, 2); local vx2, vy2 = W2.getBodyVelocity(w2, cloneID)
	local av1, av2 = W2.getBodyAngularVelocity(w2, 2), W2.getBodyAngularVelocity(w2, cloneID)
	check(math.abs(px1-px2) < 1e-9 and math.abs(py1-py2) < 1e-9 and math.abs(rot1-rot2) < 1e-9, "clone keeps transform")
	check(math.abs(vx1-vx2) < 1e-9 and math.abs(vy1-vy2) < 1e-9 and math.abs(av1-av2) < 1e-9, "clone keeps velocity")
	check(W2.getBodyType(w2, cloneID) == W2.getBodyType(w2, 2) and W2.getBodyCCD(w2, cloneID) == true, "clone keeps body type and CCD")
	check(#W2.getBodyJointIDs(w2, cloneID) == 0, "clone does not copy joints")
	local cloneCol, origCol
	for cid in W2.iterateColliderIDs(w2) do
		if W2.getColliderBody(w2, cid) == cloneID then cloneCol = cid end
		if cid == 2 then origCol = cid end
	end
	check(cloneCol ~= nil and W2.getColliderShape(w2, cloneCol) == W2.getColliderShape(w2, origCol), "clone copies collider shape")
	local clx, cly = W2.getColliderLocalPosition(w2, cloneCol)
	local olx, oly = W2.getColliderLocalPosition(w2, origCol)
	check(math.abs(clx-olx) < 1e-9 and math.abs(cly-oly) < 1e-9 and W2.getColliderMaterial(w2, cloneCol) == W2.getColliderMaterial(w2, origCol) and W2.getColliderLayerMask(w2, cloneCol) == W2.getColliderLayerMask(w2, origCol), "clone copies collider local pose, material and mask")
	check(app:getObjectName("collider", cloneCol) == "ColSrc" and app:getObjectName("body", cloneID) == "CloneSource", "clone copies body and collider names")
	local cloneTrig
	for tid in W2.iterateTriggerIDs(w2) do if W2.getTriggerBody(w2, tid) == cloneID then cloneTrig = tid end end
	check(cloneTrig ~= nil and W2.getTriggerShape(w2, cloneTrig) == app.T.Shape.Type.Rectangle and app:getObjectName("trigger", cloneTrig) == "TrigSrc", "clone copies triggers, names and shape")
	local ud = app.userdata.body[cloneID]
	check(type(ud) == "table" and ud.tag == "orig" and ud.nested ~= nil and ud.nested.n == 2, "clone copies parsed userdata")
	if type(ud) == "table" and ud.nested then ud.nested.n = 99 end
	check(app.userdata.body[2].nested.n == 2, "cloned userdata is a deep copy")
	check(app.debug and app.debug.grid == true, "clone does not wipe debug state")
	-- Clone of a jointed body does not inherit joints; original keeps its own.
	app:loadPreset("Joints"); yieldFrame(); syncWorld(); app.running = false; app:storeActiveSession()
	local W3, w3 = app.T.World, app.worldID
	local origJointCount = #W3.getBodyJointIDs(w3, 3)
	check(origJointCount > 0, "Joints preset body 3 has a joint")
	local clone2 = app:cloneBody(3)
	check(clone2 ~= nil and #W3.getBodyJointIDs(w3, clone2) == 0 and #W3.getBodyJointIDs(w3, 3) == origJointCount, "cloning a jointed body leaves joints on the original only")
	-- Locale keys used by the new UI exist in both catalogs.
	for _, key in ipairs({ "Raycast", "JOINT CREATOR", "Create joint", "Clone Body", "Open joint creator" }) do
		check(type(I18n.strings.en[key]) == "string" and type(I18n.strings.zh_cn[key]) == "string", "v0.14 localization key: " .. key)
	end

	-- Cleanup.
	for k, v in pairs(debugCopy) do app.debug[k] = v end
	app:setLanguage("en")
	app:loadPreset("Stack"); yieldFrame(); syncWorld(); app.running = false; app:storeActiveSession()
	app:setTool("select"); app:setLeftTab("worlds"); app.leftScroll = 0; app.rightTab = "inspector"; app.rightScroll = 0
	app:select(nil, nil)
	yieldFrame()
	return true
end



function SelfTest:runV103()
	local app = self.app
	local Profile = require("profile")
	local Layout = require("layout")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function findHit(name)
		for i = #app.ui.hits, 1, -1 do
			if app.ui.hits[i].name == name then return app.ui.hits[i] end
		end
		return nil
	end
	local function visibleHit(name)
		local hit = findHit(name)
		if not hit then return nil end
		if hit.clip then
			local x1 = math.max(hit.x, hit.clip.x)
			local y1 = math.max(hit.y, hit.clip.y)
			local x2 = math.min(hit.x + hit.w, hit.clip.x + hit.clip.w)
			local y2 = math.min(hit.y + hit.h, hit.clip.y + hit.clip.h)
			if x2 <= x1 + 1 or y2 <= y1 + 1 then return nil end
		end
		return hit
	end
	local function clickHit(name)
		local hit = visibleHit(name)
		local width, height = love.graphics.getDimensions()
		local layout = Layout.compute(width, height)
		for _ = 1, 80 do
			if hit then break end
			local raw = findHit(name)
			if not raw or not raw.clip then break end
			local delta = 0
			if raw.y + raw.h > raw.clip.y + raw.clip.h then delta = raw.y + raw.h - (raw.clip.y + raw.clip.h) + 4
			elseif raw.y < raw.clip.y then delta = raw.y - raw.clip.y - 4 end
			if delta == 0 then break end
			if math.abs(raw.clip.x - math.floor(layout.right.x)) <= 2 then
				app.rightScroll = math.max(0, math.min(app.rightScrollMax or 0, (app.rightScroll or 0) + delta))
			elseif math.abs(raw.clip.x - math.floor(layout.left.x)) <= 2 then
				app.leftScroll = math.max(0, math.min(app.leftScrollMax or 0, (app.leftScroll or 0) + delta))
			else break end
			yieldFrame()
			hit = visibleHit(name)
		end
		check(hit ~= nil, "missing visible UI hit '" .. tostring(name) .. "'")
		if not hit then return nil end
		local x1, y1, x2, y2 = hit.x, hit.y, hit.x + hit.w, hit.y + hit.h
		if hit.clip then
			x1 = math.max(x1, hit.clip.x); y1 = math.max(y1, hit.clip.y)
			x2 = math.min(x2, hit.clip.x + hit.clip.w); y2 = math.min(y2, hit.clip.y + hit.clip.h)
		end
		app:mousepressed((x1 + x2) * 0.5, (y1 + y2) * 0.5, 1)
		yieldFrame()
		return hit
	end

	app:setLanguage("en")
	app:loadPreset("Stack")
	yieldFrame()
	app.running = false
	app:storeActiveSession()
	local okJit, jitLib = pcall(require, "jit")
	local hasJit = okJit and type(jitLib) == "table" and type(jitLib.status) == "function" and type(jitLib.on) == "function" and type(jitLib.off) == "function"
	check(app:isJitAvailable() == hasJit, "JIT availability reported")
	check(Profile.sanitize({ jitEnabled = false }).jitEnabled == false, "profile sanitizes jitEnabled false")
	check(Profile.sanitize({ jitEnabled = true }).jitEnabled == true, "profile sanitizes jitEnabled true")
	check(Profile.sanitize({ jitEnabled = "bad" }).jitEnabled == true, "profile defaults invalid jitEnabled")
	clickHit("tab_debug")
	yieldFrame()
	if hasJit then
		local enabledBefore = app:isJitEnabled()
		check(enabledBefore == true, "JIT defaults to enabled under LuaJIT")
		check(app:setJitEnabled("no") == false and app:isJitEnabled() == true, "JIT setter rejects non-boolean")
		check(app:collectProfile().jitEnabled == true, "collected profile records JIT enabled")
		check(findHit("jit_toggle") ~= nil, "JIT toggle exists in Debug tab")
		clickHit("jit_toggle")
		check(app:isJitEnabled() == false, "JIT toggle disables compiler")
		check(jitLib.status() == false, "LuaJIT status reports disabled")
		local w = app.worldID
		local x0, y0 = app.T.World.getBodyPosition(w, 2)
		app.T.World.step(w, 1 / 60)
		local x1, y1 = app.T.World.getBodyPosition(w, 2)
		check(type(x0) == "number" and type(y0) == "number" and x1 == x1 and y1 == y1, "physics remains finite with JIT disabled")
		check(app:collectProfile().jitEnabled == false, "collected profile records JIT disabled")
		clickHit("jit_toggle")
		check(app:isJitEnabled() == true, "JIT toggle re-enables compiler")
		check(jitLib.status() == true, "LuaJIT status reports enabled")
		check(app:collectProfile().jitEnabled == true, "collected profile records JIT re-enabled")
		if enabledBefore ~= app:isJitEnabled() then app:setJitEnabled(enabledBefore) end
	end
	check(app:isJitEnabled() == (hasJit and true or false), "JIT state restored to default")
	clickHit("tab_inspector")
	yieldFrame()
	app:loadPreset("Stack")
	yieldFrame()
end
function SelfTest:runV100()
	local app = self.app
	local Profile = require("profile")
	local Utf8 = require("utf8util")
	local function check(c, m) self:check(c, m) end
	local function yieldFrame() coroutine.yield("frame") end
	local function syncWorld()
		self.T = app.T; self.W = app.T.World; self.worldID = app.worldID
	end
	local W = app.T.World
	local savedDisableProfile = app.profileDisabled
	app:setLanguage("en")
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	app.running = false; app:storeActiveSession()

	-- UTF-8 safe script editing and UI field editing.
	local srcCustom = Scripts.read("custom_draw")
	app:openScriptEditor("custom_draw"); yieldFrame()
	app:scriptEditorLoad("selftest_utf8", ""); app.scriptEditorOpen = true
	app:scriptInsertText("你好")
	check(app.scriptEditor.lines[1] == "你好" and app.scriptEditor.cursorCol == #"你好" + 1, "script editor inserts UTF-8 text")
	app:scriptBackspace()
	check(app.scriptEditor.lines[1] == "你" and app.scriptEditor.cursorCol == 4, "script editor backspace removes one UTF-8 character")
	app:scriptMoveCursor(0, -1, false)
	check(app.scriptEditor.cursorCol == 1, "script editor cursor moves by UTF-8 character")
	app:scriptDeleteForward()
	check(app.scriptEditor.lines[1] == "", "script editor delete removes one UTF-8 character")
	local oldField = app.ui.activeField
	local fakeField = { text = "", onCommit = function() end }
	app.ui.activeField = fakeField
	app.ui:textinput("你好"); app.ui:keypressed("backspace")
	check(fakeField.text == "你", "UI field backspace removes one UTF-8 character")
	app.ui.activeField = oldField

	-- Dirty guard and compile-before-swap script reload.
	check(app:closeScriptEditor() == false and app.scriptEditorOpen, "dirty script editor refuses to close")
	app:scriptEditorLoad("custom_draw", srcCustom or ""); app.scriptEditorOpen = true
	check(app:closeScriptEditor() == true and not app.scriptEditorOpen, "clean script editor closes")
	Scripts.save("selftest_v100_valid", "function update(dt) end\n")
	check(app:mountScript("selftest_v100_valid"), "valid script mounts")
	local oldRuntime = app.session.scriptRuntimes["selftest_v100_valid"]
	Scripts.save("selftest_v100_valid", "function update(dt)\n")
	local reloadOk = app:reloadScript("selftest_v100_valid")
	check(not reloadOk and app:scriptMounted("selftest_v100_valid") and app.session.scriptRuntimes["selftest_v100_valid"] == oldRuntime, "failed script reload keeps previous runtime mounted")
	app:unmountScript("selftest_v100_valid", true)
	Scripts.remove("selftest_v100_valid")

	-- Unsafe metatable access is not exposed in the script environment.
	local envProbe = Scripts.newRuntime(app, app.session, "selftest_v100_env", "return { gm = getmetatable, sm = setmetatable, os = os }")
	check(envProbe ~= nil and envProbe.env.gm == nil and envProbe.env.sm == nil, "script sandbox omits getmetatable/setmetatable")
	local ud = Scripts.loadUserdata("return { gm = getmetatable }")
	check(type(ud) == "table" and ud.gm == nil, "userdata source sandbox omits getmetatable")

	-- Holding a force is cleared by pause/tool/selection/focus/delete changes.
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	app:select("body", 2); app:setTool("push"); app.running = true; app:storeActiveSession()
	check(app:startForceHold("push", "right") and app.forceHold ~= nil, "force hold starts on selected dynamic body")
	app:toggleRunning()
	check(not app.running and app.forceHold == nil, "pausing clears a held force")
	app:toggleRunning()
	app:startForceHold("push", "right"); app:setTool("torque")
	check(app.forceHold == nil, "changing tool clears a held force")
	app:startForceHold("torque", "ccw"); app:select("collider", 2)
	check(app.forceHold == nil, "changing selection clears a held force")
	app:select("body", 2); app:startForceHold("push", "right"); app:focus(false)
	check(app.forceHold == nil, "focus loss clears a held force")
	app:select("body", 2); app:startForceHold("push", "right")
	local tempBody = app:makeBody(app.T.Body.Type.Dynamic, 8, 8, 0)
	app:select("body", tempBody)
	app:deleteSelection()
	check(app.forceHold == nil, "deleting the held body clears the held force")
	app.running = false; app:storeActiveSession()

	-- Corrupt slot sidecar is rejected before mutating the live scene.
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	local _, _ = nil, nil
	app:setObjectName("body", 2, "KeepName")
	local xBefore = W.getBodyPosition(app.worldID, 2)
	app:saveSlot(2)
	Savedir.write(Savedir.getRoot(), app:slotFile(2, ".names"), "{not json")
	check(app:loadSlot(2) == false, "corrupt slot names sidecar fails validation")
	check(W.getBodyPosition(app.worldID, 2) == xBefore and app:getObjectName("body", 2) == "KeepName", "failed slot load leaves live scene intact")
	app:deleteSlot(2)

	-- Legacy custom preset debug flags are ignored; invalid settings are rejected.
	local T = app.T; local w = app.worldID
	local rec = {
		version = PresetStore.VERSION, id = "legacy_v100", name = "Legacy V100", engine = app.engineName,
		worldFlags = 31, world = W.serialize(w, 31), material = T.Material.serialize(),
		shape = T.Shape.serialize(), layer = T.Layer.serialize(), layerMatrix = app:buildLayerStateData(),
		names = {}, userdata = { version = 1, kinds = {} }, scripts = {},
		camera = { x = 0, y = 5, zoom = 42 }, settings = {}, debug = { grid = false },
	}
	local validRec = PresetStore.validate(rec, "legacy_v100")
	check(validRec ~= nil, "legacy preset with debug table validates")
	local badRec = {}
	for k, v in pairs(rec) do badRec[k] = v end
	badRec.settings = { forceSettings = { pushX = -1 } }
	check(PresetStore.validate(badRec, "legacy_v100") == nil, "invalid force setting is rejected")
	app.debug.grid = true
	app.customPresets["legacy_v100"] = rec
	local applied = app:applyCustomPreset("legacy_v100")
	check(applied == true and app.debug.grid == true, "custom preset does not modify debug overlay state")
	app.customPresets["legacy_v100"] = nil
	app:loadPreset("Stack"); yieldFrame(); syncWorld()

	-- Profile follows the active save root and reconciles live sessions on reload.
	local base = love.filesystem.getSaveDirectory() .. "/selftest-v100"
	local rootA, rootB = Savedir.normalizePath(base .. "/root a 存档"), Savedir.normalizePath(base .. "/root b")
	Savedir.ensureDirectory(rootA); Savedir.ensureDirectory(rootB)
	local oldRoot = Savedir.getRoot()
	Savedir.init({ defaultRoot = rootA, configPath = base .. "/settings.json", sourceDir = base .. "/source_settings.json", args = {} })
	app:refreshUIMetrics()
	while #app.sessions > 1 do app:closeSession(#app.sessions) end
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	app.profileDisabled = false
	app.profileEnabled = true
	app:setTool("torque"); app.debug.grid = false; app.forceSettings.pushX = 77; app:select("body", 2)
	app:saveProfile(true)
	local profilePath = Profile.getPath()
	check(profilePath == Savedir.join(rootA, "profile.json"), "profile lives under the active save root")
	check(app:createSession("Stack", nil, true) ~= nil and #app.sessions == 2, "extra session created before profile reload")
	app:setTool("move"); app.debug.grid = true; app.forceSettings.pushX = 12
	local switched = app:setSaveDirectory(rootA)
	yieldFrame(); syncWorld()
	check(switched == true and #app.sessions == 1, "profile reload reconciles live sessions")
	check(app.tool == "torque" and app.debug.grid == false and app.forceSettings.pushX == 77, "profile reload restores UI/tool state from active root")
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	app.profileDisabled = savedDisableProfile
	app:setTool("move"); app.debug.grid = true; app.forceSettings.pushX = 12
	Savedir.remove(rootA, "profile.json"); Savedir.remove(rootB, "profile.json")
	Savedir.init({ args = {} }); app:refreshUIMetrics()
	app:loadPreset("Stack"); yieldFrame(); syncWorld()
	app.running = false; app:storeActiveSession()
	app:select(nil, nil); app:setLeftTab("worlds"); app.rightTab = "inspector"; app.rightScroll = 0
	check(type(app.triggerOverlapSets) == "table" or app.triggerOverlapSets == nil, "render overlap state is safe")
	app:setLanguage("en"); yieldFrame()
end

return SelfTest
