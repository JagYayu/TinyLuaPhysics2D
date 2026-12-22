-- Immediate-mode editor panels for the LOVE Physics Playground.
local Layout = require("layout")
local UI = require("ui")
local Icons = require("icons")
local I18n = require("i18n")
local Theme = require("theme")
local t = I18n.t

local Panels = {}
local theme = UI.theme
local tokens = UI.tokens
local space = tokens.space
local size = tokens.size
local radius = tokens.radius

local function trim(s)
	return (tostring(s):gsub("^%s+", ""):gsub("%s+$", ""))
end

local function clamp(v, lo, hi)
	if v < lo then return lo end
	if v > hi then return hi end
	return v
end

local function fmt(value)
	if type(value) ~= "number" then return tostring(value) end
	return string.format("%.4g", value)
end

local function shapeLabel(T, shape)
	if shape == T.Shape.Type.Circle then return t("Circle") end
	if shape == T.Shape.Type.Rectangle then return t("Rectangle") end
	if shape == T.Shape.Type.Polygon then return t("Polygon") end
	return t("None")
end

local function bodyTypeLabel(T, bodyType)
	if bodyType == T.Body.Type.Static then return t("Static") end
	if bodyType == T.Body.Type.Kinematic then return t("Kinematic") end
	return t("Dynamic")
end

local function formatVertices(vertices)
	local parts = {}
	for i = 1, #vertices do
		parts[#parts + 1] = string.format("%.6g,%.6g", vertices[i][1], vertices[i][2])
	end
	return table.concat(parts, " ")
end

local function formatMask(mask)
	if type(mask) == "number" then return string.format("%d", mask) end
	local parts = {}
	if mask[0] and mask[0] ~= 0 then parts[#parts + 1] = string.format("[0]=%d", mask[0]) end
	for i = 1, #mask do parts[#parts + 1] = tostring(mask[i]) end
	return table.concat(parts, ",")
end

local function section(ui, title, x, y)
	ui:print(title, x, y, theme.textMuted, "small")
	return y + ui.fonts.small:getHeight() + UI.px(4)
end

local function addField(ui, id, label, text, x, y, w, labelW, onCommit, opts)
	ui:fieldRow(label, id, tostring(text or ""), x, y, w, labelW, onCommit, opts)
	return y + size.field + UI.px(6)
end

local function addButton(ui, label, x, y, w, h, onClick, opts)
	ui:button(label, x, y, w, h, onClick, opts)
	return y + h + UI.px(6)
end

local function badge(ui, label, fg, bg, x, y)
	local font = ui.fonts.small
	local padX = UI.px(8)
	local h = font:getHeight() + UI.px(4)
	local w = font:getWidth(label) + padX * 2
	ui:rect(x, y, w, h, radius.pill, bg)
	ui:print(label, x + padX, y + math.floor((h - font:getHeight()) * 0.5), fg, "small")
	return w, h
end

local function bodyBadgeColors(T, bodyType)
	if bodyType == T.Body.Type.Static then return theme.textSecondary, theme.surfaceSunken end
	if bodyType == T.Body.Type.Kinematic then return theme.warning, theme.warningBg end
	return theme.actionText, theme.actionSubtle
end

local function shapeBadgeColors(shape, T)
	if shape == T.Shape.Type.None then return theme.textSecondary, theme.surfaceSunken end
	return theme.violetText, theme.violetBg
end

local function drawScrollbar(ui, x, y, w, h, scroll, maxScroll)
	if maxScroll <= 0 then return end
	ui:rect(x, y, w, h, w * 0.5, theme.border, 0.65)
	local ratio = h / (h + maxScroll)
	local thumbH = math.max(UI.px(28), math.floor(h * ratio))
	local thumbY = y + math.floor((h - thumbH) * (scroll / maxScroll))
	ui:rect(x, thumbY, w, thumbH, w * 0.5, theme.borderStrong)
end

local function drawTop(app, layout)
	local ui, T = app.ui, app.T
	local top = layout.top
	ui:rect(top.x, top.y, top.w, top.h, 0, theme.surface)
	ui:hline(top.x, top.y + top.h - 1, top.w, theme.border)
	local logoSize = UI.px(32)
	local logoX = top.x + space.lg
	local logoY = top.y + math.floor((top.h - logoSize) * 0.5)
	Icons.draw("logo", logoX, logoY, logoSize, theme.action)
	local titleX = logoX + logoSize + space.sm
	ui:print("TinyLuaPhysics2D", titleX, top.y + UI.px(8), theme.text, "title", true)
	local subtitle = t("Physics Playground  /  v%s  /  %s", tostring(T.version), app.engineName)
	local subtitleLimit = top.w >= UI.px(1240) and UI.px(236) or UI.px(160)
	ui:print(ui:fitText(subtitle, "small", subtitleLimit, true), titleX, top.y + UI.px(31), theme.textMuted, "small", true)

	local x = titleX + math.max(ui.fonts.title:getWidth("TinyLuaPhysics2D"), math.min(ui.fonts.small:getWidth(subtitle), subtitleLimit)) + space.lg
	local h = size.controlMd
	local y = top.y + math.floor((top.h - h) * 0.5)
	local function place(label, callback, opts, width)
		opts = opts or {}
		local w = width or ui:buttonWidth(label, opts)
		ui:button(label, x, y, w, h, callback, opts)
		x = x + w + UI.px(6)
		return w
	end
	local function separator()
		x = x + space.xs
		ui:vline(x, y + UI.px(5), h - UI.px(10), theme.border)
		x = x + space.sm
	end
	place(app.running and "Pause" or "Run", function() app:toggleRunning() end, { variant = "primary", name = "run", icon = app.running and "pause" or "play", padX = 10 })
	place("Step", function() app:stepOnce() end, { variant = "secondary", name = "step", icon = "step", padX = 8 })
	place("Reset", function() app:loadPreset(app.currentPreset) end, { variant = "ghost", name = "reset", icon = "reset", padX = 8 })
	separator()
	local moveW = ui:buttonWidth("Move", { icon = "move", padX = 8 })
	local rotateW = ui:buttonWidth("Rotate", { icon = "rotate", padX = 8 })
	local segPad = UI.px(2)
	local segGap = UI.px(2)
	ui:rect(x - segPad, y - segPad, moveW + rotateW + segGap + segPad * 2, h + segPad * 2, radius.md + segPad, theme.surfaceSunken)
	ui:button("Move", x, y, moveW, h, function() app:setTool("move") end, {
		variant = "segment", active = app.tool == "move", name = "tool_move", icon = "move", padX = 8,
	})
	x = x + moveW + segGap
	ui:button("Rotate", x, y, rotateW, h, function() app:setTool("rotate") end, {
		variant = "segment", active = app.tool == "rotate", name = "tool_rotate", icon = "rotate", padX = 8,
	})
	x = x + rotateW + UI.px(6)
	separator()
	place(t("Speed %sx", tostring(app.timeScale)), function() app:cycleTimeScale() end, { variant = "secondary", name = "time_scale", rawLabel = true, padX = 8 })
	place(t("Build: %s", app.engineName), function() app:setEngine(app.engineName == "standard" and "minified" or "standard") end, { variant = "secondary", name = "engine_toggle", rawLabel = true, padX = 8 })
	place("Fit", function() app:frameAll() end, { variant = "secondary", name = "fit", icon = "fit", padX = 8 })
	separator()
	place(I18n.shortLabel(), function() app:toggleLanguage() end, { variant = "secondary", name = "language_toggle", icon = "globe", rawLabel = true, padX = 6 })
end

local function drawLeft(app, layout)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local left = layout.left
	ui:rect(left.x, left.y, left.w, left.h, 0, theme.surface)
	ui:vline(left.x + left.w - 1, left.y, left.h, theme.border)
	ui:print("Scene & Objects", left.x + space.lg, left.y + math.floor((Layout.LEFT_HEADER - ui.fonts.title:getHeight()) * 0.5), theme.text, "title")
	ui:hline(left.x, left.y + Layout.LEFT_HEADER - 1, left.w, theme.border)
	local clipY = left.y + Layout.LEFT_HEADER
	local viewH = left.h - Layout.LEFT_HEADER
	ui:pushClip(left.x, clipY, left.w, viewH)
	local x = left.x + space.lg
	local scrollSpace = size.scrollbar + UI.px(6)
	local w = left.w - space.lg * 2 - scrollSpace
	local y = clipY + space.md - app.leftScroll
	local colGap = space.sm
	local half = math.floor((w - colGap) * 0.5)

	-- Worlds (sessions)
	y = section(ui, "WORLDS", x, y)
	local sessions = app.sessions or {}
	for i = 1, #sessions do
		local session = sessions[i]
		local active = i == app.sessionIndex
		local status = session.running and t("running") or t("paused")
		local label = string.format("%s  (%s)", session.name, status)
		ui:button(label, x, y, w, size.controlSm, function() app:switchSession(i) end, {
			variant = "list", active = active, small = true, name = "session_" .. tostring(i), rawLabel = true,
		})
		y = y + size.controlSm + UI.px(2)
	end
	y = y + UI.px(2)
	local gap = UI.px(6)
	local bw = math.floor((w - gap) * 0.5)
	ui:button("New world", x, y, bw, size.controlSm, function() app:createSession(app.currentPreset or "Stack") end, { variant = "subtle", small = true, name = "session_new", icon = "plus", iconSize = 12, padX = 6 })
	ui:button("Duplicate", x + bw + gap, y, bw, size.controlSm, function() app:duplicateSession() end, { variant = "subtle", small = true, name = "session_duplicate", icon = "copy", iconSize = 12, padX = 6 })
	y = y + size.controlSm + UI.px(4)
	local halfGap = UI.px(6)
	local qw = math.floor((w - halfGap) * 0.5)
	ui:button("Run all", x, y, qw, size.controlSm, function() app:runAllSessions() end, { variant = "secondary", small = true, name = "session_run_all", padX = 6 })
	ui:button("Pause all", x + qw + halfGap, y, qw, size.controlSm, function() app:pauseAllSessions() end, { variant = "secondary", small = true, name = "session_pause_all", padX = 6 })
	y = y + size.controlSm + UI.px(4)
	ui:button("Close world", x, y, w, size.controlSm, function() app:closeSession() end, { variant = "danger", small = true, name = "session_close", padX = 6 })
	y = y + size.controlSm + UI.px(4)
	y = addField(ui, "session_name", "World name", app.session and app.session.name or "", x, y, w, UI.px(86), function(text)
		app:renameSession(nil, text)
	end)
	if #sessions > (app.SESSION_WARNING_THRESHOLD or 2) then
		y = ui:wrapText("Warning: many worlds are open. Running several worlds at once can cause severe lag.", x, y, w, theme.warning, "small") + space.xs
	end
	y = y + space.xs

	y = section(ui, "PRESETS", x, y)
	for i = 1, #app.presetOrder do
		local name = app.presetOrder[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (half + colGap)
		local by = y + row * (size.controlSm + UI.px(4))
		ui:button(name, bx, by, half, size.controlSm, function() app:loadPreset(name) end, {
			variant = "segment", active = app.currentPreset == name, small = true, name = "preset_" .. name,
		})
	end
	local presetRows = math.ceil(#app.presetOrder / 2)
	y = y + presetRows * (size.controlSm + UI.px(4)) - UI.px(4) + space.md

	y = section(ui, "CREATE", x, y)
	local rows = {
		{ { "Static Body", function() app:createBody("Static") end, "create_static" }, { "Kinematic Body", function() app:createBody("Kinematic") end, "create_kinematic" } },
		{ { "Dynamic Body", function() app:createBody("Dynamic") end, "create_dynamic" }, { "Collider", function() app:createCollider() end, "create_collider" } },
		{ { "Trigger", function() app:createTrigger() end, "create_trigger" }, { "Add Collider", function() app:addColliderToSelectedBody() end, "add_collider" } },
	}
	local createStep = size.controlSm + UI.px(4)
	for r = 1, #rows do
		local row = rows[r]
		local ry = y + (r - 1) * createStep
		ui:button(row[1][1], x, ry, half, size.controlSm, row[1][2], { variant = "subtle", small = true, name = row[1][3], padX = 6 })
		ui:button(row[2][1], x + half + colGap, ry, half, size.controlSm, row[2][2], { variant = "subtle", small = true, name = row[2][3], padX = 6 })
	end
	y = y + #rows * createStep
	ui:button("Add Trigger", x, y, w, size.controlSm, function() app:addTriggerToSelectedBody() end, { variant = "subtle", small = true, name = "add_trigger" })
	y = y + size.controlSm + space.md

	ui:print("OBJECTS", x, y, theme.textMuted, "small")
	y = y + ui.fonts.small:getHeight() + UI.px(2)
	ui:print(t("%d bodies, %d colliders, %d triggers", #app.bodyList, #app.colliderList, #app.triggerList), x, y, theme.textSecondary, "small", true)
	y = y + ui.fonts.small:getHeight() + space.sm
	y = ui:field("Search objects", "object_search", app.searchText or "", x, y, w, function(text)
		app:setSearchText(text)
		end) + space.sm

	local function drawList(title, list, kind, kindLabel, namePrefix)
		local filtered = {}
		for i = 1, #list do
			local id = list[i]
			if app:objectMatchesSearch(kind, id) then filtered[#filtered + 1] = id end
		end
		local query = trim(app.searchText or "")
		local heading = query ~= "" and t("%s (%d/%d)", t(title), #filtered, #list) or t("%s (%d)", t(title), #list)
		y = section(ui, heading, x, y)
		if #list == 0 then
			y = ui:emptyState(t("No %s yet", t(kindLabel)), nil, x, y, w, { compact = true }) + space.sm
			return
		end
		if #filtered == 0 then
			y = ui:emptyState(t("No matching objects"), nil, x, y, w, { compact = true }) + space.sm
			return
		end
		for i = 1, #filtered do
			local id = filtered[i]
			local selected = app.selection.kind == kind and app.selection.id == id
			ui:button(app:objectDisplayName(kind, id), x, y, w, size.listRow, function() app:select(kind, id) end, {
				variant = "list", active = selected, small = true, name = namePrefix .. id, rawLabel = true,
			})
			y = y + size.listRow + UI.px(2)
		end
		y = y + space.sm
	end
	drawList("BODIES", app.bodyList, "body", "bodies", "object_body_")
	drawList("COLLIDERS", app.colliderList, "collider", "colliders", "object_collider_")
	drawList("TRIGGERS", app.triggerList, "trigger", "triggers", "object_trigger_")
	ui:popClip()
	local contentBottom = y + app.leftScroll
	app.leftScrollMax = math.max(0, contentBottom - (left.y + left.h) + UI.px(8))
	if app.leftScroll > app.leftScrollMax then app.leftScroll = app.leftScrollMax end
	drawScrollbar(ui, left.x + left.w - size.scrollbar - UI.px(4), clipY + UI.px(4), size.scrollbar, viewH - UI.px(8), app.leftScroll, app.leftScrollMax)
end

local function drawMaskEditor(app, kind, id, x, y, w)
	local ui, T = app.ui, app.T
	local mask = app:getMask(kind, id)
	y = addField(ui, kind .. "_mask", "Layer mask", formatMask(mask), x, y, w, UI.px(86), function(text)
		app:setFieldValue(kind, id, "mask", text)
	end, { mono = true })
	local hybrid = type(mask) == "table"
	local nextY = ui:toggle("Hybrid mask table", x, y, w, hybrid, function() app:toggleHybridMask(kind, id) end)
	y = nextY + UI.px(6)
	if hybrid then
		ui:print("Layer bits", x, y, theme.textMuted, "small")
		y = y + ui.fonts.small:getHeight() + UI.px(4)
		local names = T.Layer.getNames()
		local gap = space.sm
		local colW = math.floor((w - gap) * 0.5)
		for i = 1, #names do
			local col = (i - 1) % 2
			local row = math.floor((i - 1) / 2)
			local lx = x + col * (colW + gap)
			local ly = y + row * size.toggle
			local enabled = app:isLayerEnabledInMask(mask, i)
			ui:toggle(names[i], lx, ly, colW, enabled, function() app:toggleLayerMaskBit(kind, id, i) end, { small = true })
		end
		y = y + math.ceil(#names / 2) * size.toggle + UI.px(2)
	end
	return y + UI.px(2)
end

local function drawShapeSection(app, kind, id, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	y = section(ui, "SHAPE", x, y)
	local isCollider = kind == "collider"
	local shape = isCollider and W.getColliderShape(wid, id) or W.getTriggerShape(wid, id)
	local gap = UI.px(4)
	local bw = math.floor((w - gap * 3) / 4)
	local defs = { { "None", "none", "shape_none" }, { "Circle", "circle", "shape_circle" }, { "Rect", "rectangle", "shape_rect" }, { "Poly", "polygon", "shape_poly" } }
	for i = 1, #defs do
		local def = defs[i]
		local active = (def[2] == "none" and shape == T.Shape.Type.None) or (def[2] == "circle" and shape == T.Shape.Type.Circle) or (def[2] == "rectangle" and shape == T.Shape.Type.Rectangle) or (def[2] == "polygon" and shape == T.Shape.Type.Polygon)
		ui:button(def[1], x + (i - 1) * (bw + gap), y, bw, size.controlSm, function() app:setShape(kind, id, def[2]) end, {
			variant = "segment", active = active, small = true, name = def[3],
		})
	end
	y = y + size.controlSm + UI.px(6)
	local names = app.predefinedShapeNames or {}
	if #names > 0 then
		local pw = math.floor((w - gap * (#names - 1)) / #names)
		for i = 1, #names do
			local name = names[i]
			ui:button(name, x + (i - 1) * (pw + gap), y, pw, size.controlSm, function() app:setShape(kind, id, name) end, {
				variant = "subtle", small = true, name = "predef_" .. kind .. "_" .. name,
			})
		end
		y = y + size.controlSm + UI.px(6)
	end
	local data = isCollider and W.getColliderShapeData(wid, id) or W.getTriggerShapeData(wid, id)
	if shape == T.Shape.Type.Circle then
		y = addField(ui, kind .. "_radius", "Radius", fmt(data), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "radius", text) end)
	elseif shape == T.Shape.Type.Rectangle then
		y = addField(ui, kind .. "_width", "Width", fmt(data[1]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "width", text) end)
		y = addField(ui, kind .. "_height", "Height", fmt(data[2]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "height", text) end)
	elseif shape == T.Shape.Type.Polygon then
		y = addField(ui, kind .. "_polygon", "Vertices", formatVertices(data), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "polygon", text) end, { mono = true })
		y = ui:wrapText("x,y x,y ... (convex, CCW normalized)", x, y, w, theme.textMuted, "small") + UI.px(4)
	else
		y = ui:wrapText("No geometry. Pick a shape above to enable physics for this collider.", x, y, w, theme.textMuted, "small") + UI.px(4)
	end
	return y + UI.px(2)
end

local function drawInspector(app, layout, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local kind, id = app.selection.kind, app.selection.id
	local labelW = UI.px(104)
	if not kind then
		local emptyBottom = ui:emptyState(
			"Nothing selected",
			"Select an object in the viewport or in the scene list to inspect and edit its properties.",
			x, y, w, nil
		)
		y = emptyBottom + space.lg
		y = section(ui, "QUICK TIPS", x, y)
		y = ui:wrapText("Drag a collider or trigger in Move mode to move its body; switch to Rotate mode to rotate. Hold Shift while dragging to snap.", x, y, w, theme.textSecondary, "small")
		y = y + space.md
		y = section(ui, "SHORTCUTS", x, y)
		y = ui:wrapText("LMB select/drag  |  RMB/MMB pan  |  Wheel zoom", x, y, w, theme.textMuted, "small")
		y = ui:wrapText("Space run/pause  |  S step  |  R reload scene  |  Del delete", x, y, w, theme.textMuted, "small")
		y = ui:wrapText("M/E move/rotate tools  |  F frame all  |  G grid  |  Esc deselect", x, y, w, theme.textMuted, "small")
		return y
	end
	if kind == "body" then
		if not W.hasBody(wid, id) then app:select(nil, nil); return y end
		local bodyType = W.getBodyType(wid, id)
		local customName = app:getObjectName("body", id)
		local heading = customName and (customName .. "  (#" .. tostring(id) .. ")") or t("Body #%d", id)
		ui:print(ui:fitText(heading, "title", w - UI.px(92), true), x, y, theme.text, "title", true)
		local typeText = bodyTypeLabel(T, bodyType)
		local fg, bg = bodyBadgeColors(T, bodyType)
		local font = ui.fonts.small
		local bw = font:getWidth(typeText) + UI.px(16)
		badge(ui, typeText, fg, bg, x + w - bw, y + UI.px(2))
		y = y + ui.fonts.title:getHeight() + space.md
		y = addField(ui, "body_name", "Name", customName or "", x, y, w, labelW, function(text) app:setObjectName("body", id, text) end)
		y = y + space.xs
		y = section(ui, "TRANSFORM", x, y)
		local pxPos, pyPos = W.getBodyPosition(wid, id)
		local rotation = W.getBodyRotation(wid, id)
		y = addField(ui, "body_x", "Position X", fmt(pxPos), x, y, w, labelW, function(text) app:setFieldValue("body", id, "x", text) end)
		y = addField(ui, "body_y", "Position Y", fmt(pyPos), x, y, w, labelW, function(text) app:setFieldValue("body", id, "y", text) end)
		y = addField(ui, "body_rotation", "Rotation", fmt(rotation), x, y, w, labelW, function(text) app:setFieldValue("body", id, "rotation", text) end)
		y = y + space.sm
		y = section(ui, "DYNAMICS", x, y)
		local vx, vy = W.getBodyVelocity(wid, id)
		local angularVelocity = W.getBodyAngularVelocity(wid, id)
		y = addField(ui, "body_vx", "Velocity X", fmt(vx), x, y, w, labelW, function(text) app:setFieldValue("body", id, "vx", text) end)
		y = addField(ui, "body_vy", "Velocity Y", fmt(vy), x, y, w, labelW, function(text) app:setFieldValue("body", id, "vy", text) end)
		y = addField(ui, "body_angularVelocity", "Angular vel", fmt(angularVelocity), x, y, w, labelW, function(text) app:setFieldValue("body", id, "angularVelocity", text) end)
		if bodyType == T.Body.Type.Dynamic then
			local mass, inverseMass = W.getBodyMass(wid, id)
			local inertia, inverseInertia = W.getBodyAngularMass(wid, id)
			ui:print(t("mass %.4g (1/m %.4g)  inertia %.4g (1/I %.4g)", mass, inverseMass, inertia, inverseInertia), x, y, theme.textMuted, "small", true)
			y = y + ui.fonts.small:getHeight() + UI.px(4)
		end
		local awake = W.isBodyAwake(wid, id)
		if bodyType == T.Body.Type.Dynamic then
			local stateText = awake and t("State: Awake") or t("State: Sleeping")
			ui:print(stateText, x, y, awake and theme.success or theme.warning, "small", true)
		else
			ui:print("State: Prescribed motion", x, y, theme.textMuted, "small")
		end
		y = y + ui.fonts.small:getHeight() + UI.px(6)
		local btnW = math.floor((w - space.sm) * 0.5)
		ui:button("Wake", x, y, btnW, size.controlSm, function()
			local ok, err = pcall(W.wakeBody, wid, id)
			if not ok then app:addLog(tostring(err), theme.red) end
			app:refreshStats()
		end, { variant = "secondary", small = true, name = "wake_body" })
		ui:button("Sleep", x + btnW + space.sm, y, btnW, size.controlSm, function()
			local ok, err = pcall(W.sleepBody, wid, id)
			if not ok then app:addLog(tostring(err), theme.red) end
			app:refreshStats()
		end, { variant = "secondary", small = true, name = "sleep_body" })
		y = y + size.controlSm + space.md
		y = section(ui, "FLAGS", x, y)
		ui:toggle("CCD continuous collision", x, y, w, W.getBodyCCD(wid, id), function() app:setFieldValue("body", id, "ccd", tostring(not W.getBodyCCD(wid, id))) end)
		y = y + size.toggle + UI.px(2)
		ui:toggle("Serializable", x, y, w, W.getBodySerializable(wid, id), function() app:setFieldValue("body", id, "serializable", tostring(not W.getBodySerializable(wid, id))) end)
		y = y + size.toggle + space.md
		y = section(ui, "ACTIONS", x, y)
		y = addButton(ui, "Add Collider", x, y, w, size.controlSm, function() app:addColliderToSelectedBody() end, { variant = "secondary", small = true, name = "inspector_add_collider" })
		y = addButton(ui, "Add Trigger", x, y, w, size.controlSm, function() app:addTriggerToSelectedBody() end, { variant = "secondary", small = true, name = "inspector_add_trigger" })
		ui:button("Delete Body", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_body" })
		y = y + size.controlSm
		return y
	elseif kind == "collider" then
		if not W.containsCollider(wid, id) then app:select(nil, nil); return y end
		local shape = W.getColliderShape(wid, id)
		local customName = app:getObjectName("collider", id)
		local heading = customName and (customName .. "  (#" .. tostring(id) .. ")") or t("Collider #%d", id)
		ui:print(ui:fitText(heading, "title", w - UI.px(92), true), x, y, theme.text, "title", true)
		local shapeLabelText = shapeLabel(T, shape)
		local fg, bg = shapeBadgeColors(shape, T)
		local bw = ui.fonts.small:getWidth(shapeLabelText) + UI.px(16)
		badge(ui, shapeLabelText, fg, bg, x + w - bw, y + UI.px(2))
		y = y + ui.fonts.title:getHeight() + space.md
		y = addField(ui, "collider_name", "Name", customName or "", x, y, w, labelW, function(text) app:setObjectName("collider", id, text) end)
		y = y + space.xs
		y = section(ui, "BINDING", x, y)
		local bodyID = W.getColliderBody(wid, id)
		y = addField(ui, "collider_body", "Body ID", bodyID and tostring(bodyID) or "0", x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "body", text) end)
		local lx, ly = W.getColliderLocalPosition(wid, id)
		local lr = W.getColliderLocalRotation(wid, id)
		y = addField(ui, "collider_lx", "Local X", fmt(lx), x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "lx", text) end)
		y = addField(ui, "collider_ly", "Local Y", fmt(ly), x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "ly", text) end)
		y = addField(ui, "collider_lr", "Local rot", fmt(lr), x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "localRotation", text) end)
		local materialName = "?"
		local matOk, name = pcall(T.Material.getName, W.getColliderMaterial(wid, id))
		if matOk then materialName = name end
		y = addField(ui, "collider_material", "Material", materialName, x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "material", text) end)
		y = y + space.xs
		y = section(ui, "LAYERS", x, y)
		local layerID = W.getColliderLayer(wid, id)
		local layerName = ""
		if layerID then layerName = T.Layer.getNames()[layerID] or "" end
		y = addField(ui, "collider_layer", "Layer", layerName, x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "layer", text) end)
		y = drawMaskEditor(app, "collider", id, x, y, w)
		y = y + space.xs
		y = drawShapeSection(app, "collider", id, x, y, w)
		ui:toggle("Serializable", x, y + UI.px(2), w, W.getColliderSerializable(wid, id), function() app:setFieldValue("collider", id, "serializable", tostring(not W.getColliderSerializable(wid, id))) end)
		y = y + size.toggle + UI.px(6)
		ui:button("Delete Collider", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_collider" })
		y = y + size.controlSm
		return y
	elseif kind == "trigger" then
		if not W.containsTrigger(wid, id) then app:select(nil, nil); return y end
		local shape = W.getTriggerShape(wid, id)
		local customName = app:getObjectName("trigger", id)
		local heading = customName and (customName .. "  (#" .. tostring(id) .. ")") or t("Trigger #%d", id)
		ui:print(ui:fitText(heading, "title", w - UI.px(92), true), x, y, theme.text, "title", true)
		local shapeLabelText = shapeLabel(T, shape)
		local fg, bg = shapeBadgeColors(shape, T)
		local bw = ui.fonts.small:getWidth(shapeLabelText) + UI.px(16)
		badge(ui, shapeLabelText, fg, bg, x + w - bw, y + UI.px(2))
		y = y + ui.fonts.title:getHeight() + space.md
		y = addField(ui, "trigger_name", "Name", customName or "", x, y, w, labelW, function(text) app:setObjectName("trigger", id, text) end)
		y = y + space.xs
		y = section(ui, "BINDING", x, y)
		local bodyID = W.getTriggerBody(wid, id)
		y = addField(ui, "trigger_body", "Body ID", bodyID and tostring(bodyID) or "0", x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "body", text) end)
		local lx, ly = W.getTriggerLocalPosition(wid, id)
		local lr = W.getTriggerLocalRotation(wid, id)
		y = addField(ui, "trigger_lx", "Local X", fmt(lx), x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "lx", text) end)
		y = addField(ui, "trigger_ly", "Local Y", fmt(ly), x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "ly", text) end)
		y = addField(ui, "trigger_lr", "Local rot", fmt(lr), x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "localRotation", text) end)
		y = y + space.xs
		y = section(ui, "LAYERS", x, y)
		local layerID = W.getTriggerLayer(wid, id)
		local layerName = ""
		if layerID then layerName = T.Layer.getNames()[layerID] or "" end
		y = addField(ui, "trigger_layer", "Layer", layerName, x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "layer", text) end)
		y = drawMaskEditor(app, "trigger", id, x, y, w)
		y = y + space.xs
		y = drawShapeSection(app, "trigger", id, x, y, w)
		ui:toggle("Serializable", x, y + UI.px(2), w, W.getTriggerSerializable(wid, id), function() app:setFieldValue("trigger", id, "serializable", tostring(not W.getTriggerSerializable(wid, id))) end)
		y = y + size.toggle + UI.px(6)
		ui:button("Delete Trigger", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_trigger" })
		y = y + size.controlSm
		return y
	end
	return y
end

local function drawFieldPair(ui, x, y, w, gap, leftDef, rightDef)
	local colW = math.floor((w - gap) * 0.5)
	local bottomLeft = ui:field(leftDef.label, leftDef.id, leftDef.text, x, y, colW, leftDef.onCommit, leftDef.opts)
	local bottom = bottomLeft
	if rightDef then
		local bottomRight = ui:field(rightDef.label, rightDef.id, rightDef.text, x + colW + gap, y, colW, rightDef.onCommit, rightDef.opts)
		if bottomRight > bottom then bottom = bottomRight end
	end
	return bottom + UI.px(4)
end

local function drawWorldTab(app, layout, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local gap = UI.px(8)
	local function fieldDef(id, label, text, fieldName, opts)
		return { id = id, label = label, text = text, onCommit = function(value) app:setFieldValue("world", 0, fieldName, value) end, opts = opts }
	end
	local sectionGap = UI.px(4)
	y = section(ui, "SOLVER", x, y)
	local gx, gy = W.getGravity(wid)
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_gx", "Gravity X", fmt(gx), "gx"), fieldDef("world_gy", "Gravity Y", fmt(gy), "gy"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_iterations", "Velocity iters", tostring(W.getVelocityIterations(wid)), "iterations"), fieldDef("world_subSteps", "Sub steps", tostring(W.getSubSteps(wid)), "subSteps"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_positionIterations", "Position iters", tostring(W.getPositionIterations(wid)), "positionIterations"), fieldDef("world_positionCorrection", "Position corr", fmt(W.getPositionCorrection(wid)), "positionCorrection"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_penetrationSlop", "Penetration slop", fmt(W.getPenetrationSlop(wid)), "penetrationSlop"), fieldDef("world_restitutionThreshold", "Restitution thr", fmt(W.getRestitutionThreshold(wid)), "restitutionThreshold"))
	y = y + sectionGap
	y = section(ui, "FIXED TIMESTEP", x, y)
	local fixed, maxSubSteps, accumulator = W.getFixedStep(wid)
	local nextY = ui:toggle("Fixed timestep enabled", x, y, w, fixed ~= nil, function() app:toggleFixedStep() end)
	y = nextY + UI.px(4)
	if fixed then
		y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_fixedDt", "Fixed dt", fmt(fixed), "fixedDt"), fieldDef("world_maxSubSteps", "Max sub steps", tostring(maxSubSteps), "maxSubSteps"))
		ui:print(t("Accumulator: %s", fmt(accumulator)), x, y, theme.textMuted, "small", true)
		y = y + ui.fonts.small:getHeight() + UI.px(2)
	else
		y = ui:wrapText("Disabled: tick() advances directly by delta time * sub steps.", x, y, w, theme.textMuted, "small") + UI.px(2)
	end
	y = y + sectionGap
	y = section(ui, "SLEEPING", x, y)
	ui:toggle("Sleeping enabled", x, y, w, W.getSleepingEnabled(wid), function() app:toggleSleeping() end)
	y = y + size.toggle + UI.px(4)
	local lin, ang, time = W.getSleepSettings(wid)
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_sleepLin", "Linear velocity", fmt(lin), "sleepLin"), fieldDef("world_sleepAngular", "Angular velocity", fmt(ang), "sleepAngular"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_sleepTime", "Time threshold", fmt(time), "sleepTime"), nil)
	y = y + sectionGap
	y = section(ui, "BOUNDARY", x, y)
	local inputs = app.boundaryInputs
	local boundaryCommit = function(component)
		return function(value) app:setBoundaryField(component, value) end
	end
	y = drawFieldPair(ui, x, y, w, gap, { id = "world_boundaryMinX", label = "Min X", text = inputs.minX, onCommit = boundaryCommit("minX") }, { id = "world_boundaryMinY", label = "Min Y", text = inputs.minY, onCommit = boundaryCommit("minY") })
	y = drawFieldPair(ui, x, y, w, gap, { id = "world_boundaryMaxX", label = "Max X", text = inputs.maxX, onCommit = boundaryCommit("maxX") }, { id = "world_boundaryMaxY", label = "Max Y", text = inputs.maxY, onCommit = boundaryCommit("maxY") })
	ui:button("Clear boundary", x, y, w, size.controlSm, function() app:clearBoundary() end, { variant = "subtle", small = true, name = "clear_boundary" })
	y = y + size.controlSm + UI.px(4) + sectionGap
	y = section(ui, "BROADPHASE", x, y)
	ui:button(t("Mode: %s (click to cycle)", W.getBroadphase(wid)), x, y, w, size.controlSm, function() app:cycleBroadphase() end, { variant = "subtle", small = true, name = "cycle_broadphase", rawLabel = true })
	y = y + size.controlSm + UI.px(6)
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_gridSize", "Spatial grid size", fmt(W.getGridSize(wid)), "gridSize"), fieldDef("world_maximumCells", "Max hash cells", tostring(W.getSpatialHashMapMaximumCells(wid)), "maximumCells"))
	local bw = math.floor((w - UI.px(8)) * 0.5)
	ui:button("Wake all", x, y, bw, size.controlSm, function() app:wakeAll() end, { variant = "secondary", small = true, name = "world_wake_all" })
	ui:button("Sleep all", x + bw + UI.px(8), y, bw, size.controlSm, function() app:sleepAll() end, { variant = "secondary", small = true, name = "world_sleep_all" })
	y = y + size.controlSm
	return y
end

local function drawDebugTab(app, layout, x, y, w)
	local ui, W, wid = app.ui, app.T.World, app.worldID
	y = section(ui, "OVERLAYS", x, y)
	local toggles = {
		{ "grid", "Grid" }, { "aabb", "AABBs" },
		{ "contacts", "Contact points" }, { "normals", "Contact normals" },
		{ "featureIDs", "Feature IDs" }, { "triggers", "Triggers" },
		{ "sleep", "Sleep markers" }, { "ccd", "CCD sweeps" },
		{ "velocities", "Velocity arrows" }, { "materials", "Materials" },
	}
	local gap = UI.px(8)
	local colW = math.floor((w - gap) * 0.5)
	for i = 1, #toggles do
		local item = toggles[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (colW + gap)
		local by = y + row * (size.toggle + UI.px(2))
		ui:toggle(item[2], bx, by, colW, app.debug[item[1]], function() app:toggleDebug(item[1]) end, { small = true })
	end
	y = y + math.ceil(#toggles / 2) * (size.toggle + UI.px(2)) + UI.px(2)
	y = section(ui, "PERFORMANCE", x, y)
	local stats = app.stats
	local lineStep = ui.fonts.small:getHeight() + UI.px(4)
	ui:print(t("FPS %d   physics %.3f ms   last steps %d", stats.fps or 0, stats.physicsMs or 0, stats.lastSteps or 0), x, y, theme.text, "small", true)
	y = y + lineStep
	ui:print(t("Bodies %d   Colliders %d   Triggers %d", stats.bodyCount or 0, stats.colliderCount or 0, stats.triggerCount or 0), x, y, theme.text, "small", true)
	y = y + lineStep
	ui:print(t("Contacts %d   Awake bodies %d", stats.contactCount or 0, stats.awakeCount or 0), x, y, theme.text, "small", true)
	y = y + lineStep + UI.px(4)
	y = section(ui, "EVENT COUNTERS", x, y)
	local counts = app.eventCounts
	ui:print(t("Collider  begin %d   stay %d   end %d", counts.colliderBegin, counts.collider, counts.colliderEnd), x, y, theme.text, "small", true)
	y = y + lineStep
	ui:print(t("Trigger   begin %d   stay %d   end %d", counts.triggerBegin, counts.trigger, counts.triggerEnd), x, y, theme.text, "small", true)
	y = y + lineStep
	local function countPairs(t)
		local n = 0; for _ in pairs(t) do n = n + 1 end; return n
	end
	ui:print(t("Active overlaps: collider %d, trigger %d", countPairs(app.overlaps.collider), countPairs(app.overlaps.trigger)), x, y, theme.textMuted, "small", true)
	y = y + lineStep + UI.px(4)
	y = addButton(ui, "Reset event counters", x, y, w, size.controlSm, function()
		for k in pairs(app.eventCounts) do app.eventCounts[k] = 0 end
		app:addLog("Event counters reset", theme.muted)
	end, { variant = "secondary", small = true, name = "reset_event_counters" })
	local bw = math.floor((w - UI.px(8)) * 0.5)
	ui:button("Wake all", x, y, bw, size.controlSm, function() app:wakeAll() end, { variant = "secondary", small = true, name = "debug_wake_all" })
	ui:button("Sleep all", x + bw + UI.px(8), y, bw, size.controlSm, function() app:sleepAll() end, { variant = "secondary", small = true, name = "debug_sleep_all" })
	y = y + size.controlSm
	return y
end

local function drawSaveTab(app, layout, x, y, w)
	local ui, T = app.ui, app.T
	y = section(ui, "WORLD FLAGS", x, y)
	local gap = UI.px(8)
	local colW = math.floor((w - gap) * 0.5)
	local flags = { { "world", "World settings" }, { "bodies", "Bodies" }, { "colliders", "Colliders" }, { "triggers", "Triggers" } }
	for i = 1, #flags do
		local item = flags[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (colW + gap)
		local by = y + row * (size.toggle + UI.px(2))
		ui:toggle(item[2], bx, by, colW, app.saveFlags[item[1]], function() app.saveFlags[item[1]] = not app.saveFlags[item[1]] end, { small = true })
	end
	y = y + 2 * (size.toggle + UI.px(2)) + UI.px(2)
	y = section(ui, "SNAPSHOT SLOTS", x, y)
	for slot = 1, 3 do
		local exists = app:hasSlot(slot)
		local labelW = UI.px(48)
		local statusW = UI.px(52)
		local btnGap = UI.px(6)
		local btnW = math.floor((w - labelW - statusW - btnGap * 2) * 0.5)
		ui:print(t("Slot %d", slot), x, y + math.floor((size.controlSm - ui.fonts.small:getHeight()) * 0.5), theme.textMuted, "small", true)
		ui:button("Save", x + labelW, y, btnW, size.controlSm, function() app:saveSlot(slot) end, { variant = "secondary", small = true, name = "save_slot_" .. slot })
		ui:button("Load", x + labelW + btnW + btnGap, y, btnW, size.controlSm, function() app:loadSlot(slot) end, { variant = "secondary", small = true, disabled = not exists, name = "load_slot_" .. slot })
		ui:print(exists and t("saved") or t("empty"), x + w - statusW, y + math.floor((size.controlSm - ui.fonts.small:getHeight()) * 0.5), exists and theme.success or theme.textMuted, "small")
		y = y + size.controlSm + UI.px(6)
	end
	ui:print(t("Current flags: %d", app:getSaveFlags()), x, y, theme.textMuted, "small", true)
	y = y + ui.fonts.small:getHeight() + space.sm
	y = section(ui, "REGISTRIES", x, y)
	local defaultMaterial = T.Material.getDefaultMaterial()
	ui:print(ui:fitText(t("Materials: %d (default: %s)", T.Material.count(), defaultMaterial and defaultMaterial.name or t("(none)")), "small", w, true), x, y, theme.text, "small", true)
	y = y + ui.fonts.small:getHeight() + UI.px(2)
	local layerNames = T.Layer.getNames()
	y = ui:wrapText(t("Layers: %s", #layerNames > 0 and table.concat(layerNames, ", ") or t("(none)")), x, y, w, theme.textSecondary, "small")
	local shapeNames = app.predefinedShapeNames or {}
	y = ui:wrapText(t("Predefined shapes: %s", #shapeNames > 0 and table.concat(shapeNames, ", ") or t("(none)")), x, y, w, theme.textSecondary, "small")
	y = y + UI.px(2)
	y = section(ui, "FILES", x, y)
	y = ui:wrapText("Each slot writes world settings, entities and material/shape/layer registries into the LOVE save directory. Loading restores the registries and selected world sections.", x, y, w, theme.textMuted, "small")
	local saveDir = love.filesystem.getSaveDirectory()
	y = ui:wrapText(t("Save directory: %s", tostring(saveDir)), x, y, w, theme.textSecondary, "small")
	y = y + space.sm
	ui:button("Open save folder", x, y, w, size.controlSm, function() app:openSaveDirectory() end, { variant = "secondary", small = true, name = "open_save_dir", icon = "folder" })
	y = y + size.controlSm
	return y
end

local function drawThemeTab(app, layout, x, y, w)
	local ui = app.ui
	local draft = app.themeDraft
	y = section(ui, "THEMES", x, y)
	for i = 1, #Theme.list do
		local data = Theme.list[i]
		ui:button(t(data.name), x, y, w, size.controlSm, function() app:selectTheme(data.id) end, {
			variant = "list", active = Theme.activeId == data.id, small = true, name = "theme_" .. data.id, rawLabel = true,
		})
		y = y + size.controlSm + UI.px(2)
	end
	y = y + space.xs
	if #Theme.errors > 0 then
		y = ui:wrapText(t("Theme files with errors: %s", table.concat(Theme.errors, "; ")), x, y, w, theme.warning, "small") + space.xs
	end
	if not draft then return y end
	y = addField(ui, "theme_name", "Theme name", draft.name or "", x, y, w, UI.px(100), function(text) app:setThemeText("name", text) end)
	y = addField(ui, "theme_id", "Theme ID", draft.id or "", x, y, w, UI.px(100), function(text) app:setThemeText("id", text) end, { mono = true })
	y = ui:wrapText("Changes preview live. Export writes theme/<id>.json in the save directory.", x, y, w, theme.textMuted, "small") + space.xs
	local gap = UI.px(6)
	local half = math.floor((w - gap) * 0.5)
	ui:button("Export theme", x, y, half, size.controlSm, function() app:exportTheme() end, { variant = "secondary", small = true, name = "theme_export", icon = "save", padX = 6 })
	ui:button("Reset changes", x + half + gap, y, half, size.controlSm, function() app:resetThemeDraft() end, { variant = "ghost", small = true, name = "theme_reset", icon = "reset", padX = 6 })
	y = y + size.controlSm + space.md
	local function colorFields(title, scope, keys, prefix)
		y = section(ui, title, x, y)
		for k = 1, #keys do
			local key = keys[k]
			local value = draft[scope][key] or "#000000"
			ui:fieldRow(key, prefix .. key, value, x, y, w, UI.px(130), function(text) app:setThemeColor(scope, key, text) end, { mono = true })
			y = y + size.field + UI.px(6)
		end
		y = y + space.xs
	end
	colorFields("INTERFACE COLORS", "colors", Theme.COLOR_KEYS, "theme_color_")
	colorFields("VIEWPORT COLORS", "viewport", Theme.VIEWPORT_KEYS, "theme_viewport_")
	return y
end

local function drawRight(app, layout)
	local ui = app.ui
	local right = layout.right
	ui:rect(right.x, right.y, right.w, right.h, 0, theme.surface)
	ui:vline(right.x, right.y, right.h, theme.border)
	local tabs = { { "inspector", "Inspector" }, { "world", "World" }, { "debug", "Debug" }, { "theme", "Theme" }, { "save", "Save" } }
	local pad = space.lg
	local gap = UI.px(4)
	local tabW = math.floor((right.w - pad * 2 - gap * (#tabs - 1)) / #tabs)
	local tabY = right.y + UI.px(3)
	local tabH = Layout.RIGHT_HEADER - UI.px(4)
	for i = 1, #tabs do
		local tab = tabs[i]
		local tx = right.x + pad + (i - 1) * (tabW + gap)
		ui:button(tab[2], tx, tabY, tabW, tabH, function()
			app.rightTab = tab[1]
			app.rightScroll = 0
	end, { variant = "tab", active = app.rightTab == tab[1], name = "tab_" .. tab[1], padX = 4, small = true })
	end
	ui:hline(right.x, right.y + Layout.RIGHT_HEADER - 1, right.w, theme.border)
	local clipY = right.y + Layout.RIGHT_HEADER
	local viewH = right.h - Layout.RIGHT_HEADER
	ui:pushClip(right.x, clipY, right.w, viewH)
	local x = right.x + pad
	local w = right.w - pad * 2 - (size.scrollbar + UI.px(6))
	local y = clipY + space.md - app.rightScroll
	if app.rightTab == "inspector" then
		y = drawInspector(app, layout, x, y, w)
	elseif app.rightTab == "world" then
		y = drawWorldTab(app, layout, x, y, w)
	elseif app.rightTab == "debug" then
		y = drawDebugTab(app, layout, x, y, w)
	elseif app.rightTab == "theme" then
		y = drawThemeTab(app, layout, x, y, w)
	else
		y = drawSaveTab(app, layout, x, y, w)
	end
	ui:popClip()
	local contentBottom = y + app.rightScroll
	app.rightScrollMax = math.max(0, contentBottom - (right.y + right.h) + UI.px(10))
	if app.rightScroll > app.rightScrollMax then app.rightScroll = app.rightScrollMax end
	drawScrollbar(ui, right.x + right.w - size.scrollbar - UI.px(5), clipY + UI.px(4), size.scrollbar, viewH - UI.px(8), app.rightScroll, app.rightScrollMax)
end

local function drawLog(app, layout)
	local ui, T = app.ui, theme
	local b = layout.bottom
	ui:rect(b.x, b.y, b.w, b.h, 0, theme.logBackground)
	ui:hline(b.x, b.y, b.w, theme.border)
	local headerH = Layout.LOG_HEADER
	local titleX = b.x + space.lg
	local titleY = b.y + math.floor((headerH - ui.fonts.subtitle:getHeight()) * 0.5)
	ui:print("Event Log", titleX, titleY, theme.text, "subtitle")
	local clearLabel = "Clear log"
	local clearW = ui:buttonWidth(clearLabel, { small = true }) + UI.px(4)
	local clearH = UI.px(26)
	local clearX = b.x + b.w - space.lg - clearW
	local clearY = b.y + math.floor((headerH - clearH) * 0.5)
	ui:button(clearLabel, clearX, clearY, clearW, clearH, function() app:clearLog() end, { variant = "ghost", small = true, name = "clear_log" })
	local counts = app.eventCounts
	local summary = t("Collisions %d/%d/%d   Triggers %d/%d/%d", counts.colliderBegin, counts.collider, counts.colliderEnd, counts.triggerBegin, counts.trigger, counts.triggerEnd)
	local summaryX = titleX + ui.fonts.subtitle:getWidth(t("Event Log")) + space.lg
	local summaryMaxW = clearX - summaryX - space.sm
	if summaryMaxW > UI.px(60) then
		ui:print(ui:fitText(summary, "small", summaryMaxW, true), summaryX, b.y + math.floor((headerH - ui.fonts.small:getHeight()) * 0.5), theme.textMuted, "small", true)
	end
	ui:hline(b.x, b.y + headerH - 1, b.w, theme.border)
	local bodyY = b.y + headerH
	local bodyH = b.h - headerH
	ui:pushClip(b.x, bodyY, b.w, bodyH)
	local lineH = UI.px(20)
	local padX = space.lg
	local prefixW = UI.px(48)
	local maxLines = math.max(1, math.floor((bodyH - UI.px(8)) / lineH))
	local total = #app.eventLog
	local first = math.max(1, total - maxLines + 1)
	local ly = bodyY + UI.px(5)
	local function levelFor(entry)
		local color = entry.color
		if color == T.red then return "ERR", T.danger end
		if color == T.yellow then return "WARN", T.warning end
		if color == T.green then return "OK", T.success end
		if color == T.accent then return "INFO", T.actionText end
		return "LOG", T.textMuted
	end
	for i = first, total do
		local entry = app.eventLog[i]
		local label, color = levelFor(entry)
		local font = ui.fonts.small
		ui:print(label, b.x + padX, ly + math.floor((lineH - font:getHeight()) * 0.5) + UI.px(1), color, "small")
		local textX = b.x + padX + prefixW
		local maxW = b.w - (textX - b.x) - space.md
		ui:print(ui:fitText(entry.text, "mono", maxW), textX, ly + math.floor((lineH - ui.fonts.mono:getHeight()) * 0.5) + UI.px(1), theme.textSecondary, "mono")
		ly = ly + lineH
	end
	if total == 0 then
		local message = "No events yet. Start the simulation or interact with the scene to see collision and trigger events."
		ui:print(ui:fitText(message, "small", b.w - padX * 2), b.x + padX, bodyY + math.floor((bodyH - ui.fonts.small:getHeight()) * 0.5), theme.textMuted, "small")
	end
	ui:popClip()
end

function Panels.draw(app, layout)
	drawTop(app, layout)
	drawLeft(app, layout)
	drawRight(app, layout)
	drawLog(app, layout)
	app.ui:setColor(theme.text)
	app.ui:updateCursor()
end

return Panels
