-- Immediate-mode editor panels for the LOVE Physics Playground.
local Layout = require("layout")
local UI = require("ui")

local Panels = {}
local theme = UI.theme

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
	if shape == T.Shape.Type.Circle then return "Circle" end
	if shape == T.Shape.Type.Rectangle then return "Rectangle" end
	if shape == T.Shape.Type.Polygon then return "Polygon" end
	return "None"
end

local function bodyTypeLabel(T, bodyType)
	if bodyType == T.Body.Type.Static then return "Static" end
	if bodyType == T.Body.Type.Kinematic then return "Kinematic" end
	return "Dynamic"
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

local function wrapText(ui, text, x, y, width, color, fontName)
	local font = ui.fonts[fontName or "normal"]
	local lineHeight = font:getHeight() + 3
	for paragraph in (tostring(text) .. "\n"):gmatch("(.-)\n") do
		local line = ""
		for word in paragraph:gmatch("%S+") do
			local candidate = line == "" and word or (line .. " " .. word)
			if line ~= "" and font:getWidth(candidate) > width then
				ui:print(line, x, y, color, fontName)
				y = y + lineHeight
				line = word
			else
				line = candidate
			end
		end
		if line ~= "" then
			ui:print(line, x, y, color, fontName)
			y = y + lineHeight
		end
	end
	return y
end

local function section(ui, title, x, y)
	ui:print(title, x, y, theme.accent, "small")
	return y + 19
end

local function addField(ui, id, label, text, x, y, w, labelW, onCommit, opts)
	ui:fieldRow(label, id, tostring(text or ""), x, y, w, labelW, onCommit, opts)
	return y + 25
end

local function addButton(ui, label, x, y, w, h, onClick, opts)
	ui:button(label, x, y, w, h, onClick, opts)
	return y + h + 6
end

local function drawTop(app, layout)
	local ui, T = app.ui, app.T
	local top = layout.top
	love.graphics.setColor(theme.toolbar[1], theme.toolbar[2], theme.toolbar[3], 1)
	love.graphics.rectangle("fill", top.x, top.y, top.w, top.h)
	ui:setColor(theme.border)
	love.graphics.setLineWidth(1)
	love.graphics.line(top.x, top.y + top.h, top.x + top.w, top.y + top.h)
	ui:print("TinyLuaPhysics2D Playground", 12, 4, theme.text, "title")
	ui:print("v" .. tostring(T.version) .. "  |  build: " .. app.engineName, 14, 25, theme.muted, "small")
	local x, y, h, gap = 244, 9, 28, 6
	local function place(label, width, callback, opts)
		ui:button(label, x, y, width, h, callback, opts)
		x = x + width + gap
	end
	place(app.running and "Pause" or "Run", 62, function() app:toggleRunning() end, { active = app.running, name = "run" })
	place("Step", 50, function() app:stepOnce() end, { name = "step" })
	place("Reset", 56, function() app:loadPreset(app.currentPreset) end, { name = "reset" })
	place("Move", 58, function() app:setTool("move") end, { active = app.tool == "move", name = "tool_move" })
	place("Rotate", 65, function() app:setTool("rotate") end, { active = app.tool == "rotate", name = "tool_rotate" })
	place(tostring(app.timeScale) .. "x", 48, function() app:cycleTimeScale() end, { name = "time_scale" })
	place("Build: " .. app.engineName, 118, function() app:setEngine(app.engineName == "standard" and "minified" or "standard") end, { name = "engine_toggle" })
	place("Fit", 44, function() app:frameAll() end, { name = "fit" })
end

local function drawLeft(app, layout)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local left = layout.left
	love.graphics.setColor(theme.panel[1], theme.panel[2], theme.panel[3], 1)
	love.graphics.rectangle("fill", left.x, left.y, left.w, left.h)
	ui:setColor(theme.border)
	love.graphics.setLineWidth(1)
	love.graphics.line(left.x + left.w, left.y, left.x + left.w, left.y + left.h)
	ui:print("Scene & Objects", left.x + 12, left.y + 10, theme.text, "title")
	local clipY = left.y + 34
	ui:pushClip(left.x, clipY, left.w, left.h - 34)
	local x = left.x + 12
	local w = left.w - 24
	local y = left.y + 42 - app.leftScroll
	local gap = 8
	local half = (w - gap) * 0.5
	y = section(ui, "PRESETS", x, y)
	for i = 1, #app.presetOrder do
		local name = app.presetOrder[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (half + gap)
		local by = y + row * 28
		ui:button(name, bx, by, half, 24, function() app:loadPreset(name) end, {
			active = app.currentPreset == name, small = true, name = "preset_" .. name,
		})
	end
	y = y + math.ceil(#app.presetOrder / 2) * 28 + 2

	y = section(ui, "CREATE", x, y)
	local rows = {
		{ { "Static Body", function() app:createBody("Static") end, "create_static" }, { "Kinematic Body", function() app:createBody("Kinematic") end, "create_kinematic" } },
		{ { "Dynamic Body", function() app:createBody("Dynamic") end, "create_dynamic" }, { "Collider", function() app:createCollider() end, "create_collider" } },
		{ { "Trigger", function() app:createTrigger() end, "create_trigger" }, { "Add Collider", function() app:addColliderToSelectedBody() end, "add_collider" } },
	}
	for r = 1, #rows do
		local row = rows[r]
		local ry = y + (r - 1) * 28
		ui:button(row[1][1], x, ry, half, 24, row[1][2], { small = true, name = row[1][3] })
		ui:button(row[2][1], x + half + gap, ry, half, 24, row[2][2], { small = true, name = row[2][3] })
	end
	y = y + #rows * 28
	ui:button("Add Trigger", x, y, w, 24, function() app:addTriggerToSelectedBody() end, { small = true, name = "add_trigger" })
	y = y + 24 + 4

	local function drawList(title, list, kind, makeLabel, namePrefix)
		y = section(ui, title, x, y)
		if #list == 0 then
			ui:print("(none)", x, y, theme.dim, "small")
			y = y + 18
		else
			for i = 1, #list do
				local id = list[i]
				local selected = app.selection.kind == kind and app.selection.id == id
				ui:button(makeLabel(id), x, y, w, 20, function() app:select(kind, id) end, {
					active = selected, small = true, name = namePrefix .. id,
				})
				y = y + 22
			end
		end
		y = y + 4
	end

	ui:print("OBJECTS", x, y, theme.accent, "small")
	ui:print(string.format("%d bodies  %d colliders  %d triggers", #app.bodyList, #app.colliderList, #app.triggerList), x, y + 15, theme.muted, "small")
	y = y + 34
	drawList("BODIES", app.bodyList, "body", function(id)
		local bodyType = W.getBodyType(wid, id)
		local label = string.format("Body #%d  %s", id, bodyTypeLabel(T, bodyType))
		if bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(wid, id) then label = label .. "  [sleep]" end
		return label
	end, "object_body_")
	drawList("COLLIDERS", app.colliderList, "collider", function(id)
		local bodyID = W.getColliderBody(wid, id)
		return string.format("Collider #%d  B%s  %s", id, bodyID and tostring(bodyID) or "-", shapeLabel(T, W.getColliderShape(wid, id)))
	end, "object_collider_")
	drawList("TRIGGERS", app.triggerList, "trigger", function(id)
		local bodyID = W.getTriggerBody(wid, id)
		return string.format("Trigger #%d  B%s  %s", id, bodyID and tostring(bodyID) or "-", shapeLabel(T, W.getTriggerShape(wid, id)))
	end, "object_trigger_")
	ui:popClip()
	local contentBottom = y + app.leftScroll
	local viewHeight = left.h - 34
	app.leftScrollMax = math.max(0, contentBottom - (left.y + left.h) + 8)
	if app.leftScroll > app.leftScrollMax then app.leftScroll = app.leftScrollMax end
	if app.leftScrollMax > 0 then
		local trackX = left.x + left.w - 6
		local trackY = clipY + 2
		local trackH = viewHeight - 4
		local ratio = viewHeight / (viewHeight + app.leftScrollMax)
		local thumbH = math.max(24, trackH * ratio)
		local thumbY = trackY + (trackH - thumbH) * (app.leftScroll / app.leftScrollMax)
		ui:setColor(theme.border)
		love.graphics.rectangle("fill", trackX, trackY, 4, trackH, 2, 2)
		ui:setColor(theme.borderBright)
		love.graphics.rectangle("fill", trackX, thumbY, 4, thumbH, 2, 2)
	end
end

local function drawMaskEditor(app, kind, id, x, y, w)
	local ui, T = app.ui, app.T
	local mask = app:getMask(kind, id)
	y = addField(ui, kind .. "_mask", "Layer mask", formatMask(mask), x, y, w, 94, function(text)
		app:setFieldValue(kind, id, "mask", text)
	end, { mono = true })
	local hybrid = type(mask) == "table"
	local nextY = ui:toggle("Hybrid mask table", x, y, w, hybrid, function() app:toggleHybridMask(kind, id) end)
	y = nextY + 4
	if hybrid then
		ui:print("Layer bits", x, y, theme.muted, "small")
		y = y + 17
		local names = T.Layer.getNames()
		local gap = 8
		local colW = (w - gap) * 0.5
		for i = 1, #names do
			local col = (i - 1) % 2
			local row = math.floor((i - 1) / 2)
			local lx = x + col * (colW + gap)
			local ly = y + row * 22
			local enabled = app:isLayerEnabledInMask(mask, i)
			ui:toggle(names[i], lx, ly, colW, enabled, function() app:toggleLayerMaskBit(kind, id, i) end)
		end
		y = y + math.ceil(#names / 2) * 22 + 2
	end
	return y + 2
end

local function drawShapeSection(app, kind, id, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	y = section(ui, "SHAPE", x, y)
	local isCollider = kind == "collider"
	local shape = isCollider and W.getColliderShape(wid, id) or W.getTriggerShape(wid, id)
	local gap = 4
	local bw = (w - gap * 3) / 4
	local defs = { { "None", "none", "shape_none" }, { "Circle", "circle", "shape_circle" }, { "Rect", "rectangle", "shape_rect" }, { "Poly", "polygon", "shape_poly" } }
	for i = 1, #defs do
		local def = defs[i]
		local active = (def[2] == "none" and shape == T.Shape.Type.None) or (def[2] == "circle" and shape == T.Shape.Type.Circle) or (def[2] == "rectangle" and shape == T.Shape.Type.Rectangle) or (def[2] == "polygon" and shape == T.Shape.Type.Polygon)
		ui:button(def[1], x + (i - 1) * (bw + gap), y, bw, 24, function() app:setShape(kind, id, def[2]) end, { active = active, small = true, name = def[3] })
	end
	y = y + 28
	local names = app.predefinedShapeNames or {}
	if #names > 0 then
		local pw = (w - gap * (#names - 1)) / #names
		for i = 1, #names do
			local name = names[i]
			ui:button(name, x + (i - 1) * (pw + gap), y, pw, 22, function() app:setShape(kind, id, name) end, { small = true, name = "predef_" .. kind .. "_" .. name })
		end
		y = y + 26
	end
	local data = isCollider and W.getColliderShapeData(wid, id) or W.getTriggerShapeData(wid, id)
	if shape == T.Shape.Type.Circle then
		y = addField(ui, kind .. "_radius", "Radius", fmt(data), x, y, w, 94, function(text) app:setFieldValue(kind, id, "radius", text) end)
	elseif shape == T.Shape.Type.Rectangle then
		y = addField(ui, kind .. "_width", "Width", fmt(data[1]), x, y, w, 94, function(text) app:setFieldValue(kind, id, "width", text) end)
		y = addField(ui, kind .. "_height", "Height", fmt(data[2]), x, y, w, 94, function(text) app:setFieldValue(kind, id, "height", text) end)
	elseif shape == T.Shape.Type.Polygon then
		y = addField(ui, kind .. "_polygon", "Vertices", formatVertices(data), x, y, w, 94, function(text) app:setFieldValue(kind, id, "polygon", text) end, { mono = true })
		ui:print("x,y x,y ... (convex, CCW normalized)", x, y, theme.dim, "small")
		y = y + 18
	else
		ui:print("No geometry. Pick a shape above; bind a body to enable physics.", x, y, theme.dim, "small")
		y = y + 24
	end
	return y + 2
end

local function drawInspector(app, layout, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local kind, id = app.selection.kind, app.selection.id
	if not kind then
		ui:print("Nothing selected", x, y, theme.text, "title")
		y = y + 26
		y = wrapText(ui, "Select an object in the viewport or in the left object list. Drag a collider or trigger in Move mode to move its body; switch to Rotate mode to rotate bodies. Hold Shift to snap to a grid or 15 degree steps.", x, y, w, theme.muted, "normal")
		y = y + 8
		y = section(ui, "HINTS", x, y)
		y = wrapText(ui, "LMB select/drag, RMB/MMB pan, wheel zoom. Space run/pause, S single step, R reload scene, Del delete selection, M/E move/rotate tools, F frame all, G grid, Esc deselect.", x, y, w, theme.dim, "small")
		return y
	end
	if kind == "body" then
		if not W.hasBody(wid, id) then app:select(nil, nil); return y end
		local bodyType = W.getBodyType(wid, id)
		ui:print(string.format("Body #%d", id), x, y, theme.text, "title")
		ui:print(bodyTypeLabel(T, bodyType), x, y + 20, theme.muted, "small")
		y = y + 42
		y = section(ui, "TRANSFORM", x, y)
		local px, py = W.getBodyPosition(wid, id)
		local rotation = W.getBodyRotation(wid, id)
		y = addField(ui, "body_x", "Position X", fmt(px), x, y, w, 94, function(text) app:setFieldValue("body", id, "x", text) end)
		y = addField(ui, "body_y", "Position Y", fmt(py), x, y, w, 94, function(text) app:setFieldValue("body", id, "y", text) end)
		y = addField(ui, "body_rotation", "Rotation", fmt(rotation), x, y, w, 94, function(text) app:setFieldValue("body", id, "rotation", text) end)
		y = section(ui, "DYNAMICS", x, y)
		local vx, vy = W.getBodyVelocity(wid, id)
		local angularVelocity = W.getBodyAngularVelocity(wid, id)
		y = addField(ui, "body_vx", "Velocity X", fmt(vx), x, y, w, 94, function(text) app:setFieldValue("body", id, "vx", text) end)
		y = addField(ui, "body_vy", "Velocity Y", fmt(vy), x, y, w, 94, function(text) app:setFieldValue("body", id, "vy", text) end)
		y = addField(ui, "body_angularVelocity", "Angular vel", fmt(angularVelocity), x, y, w, 94, function(text) app:setFieldValue("body", id, "angularVelocity", text) end)
		if bodyType == T.Body.Type.Dynamic then
			local mass, inverseMass = W.getBodyMass(wid, id)
			local inertia, inverseInertia = W.getBodyAngularMass(wid, id)
			ui:print(string.format("mass %.4g (1/m %.4g)  inertia %.4g (1/I %.4g)", mass, inverseMass, inertia, inverseInertia), x, y, theme.muted, "small")
			y = y + 18
		end
		local awake = W.isBodyAwake(wid, id)
		ui:print("Awake: " .. tostring(awake), x, y, awake and theme.green or theme.yellow, "small")
		y = y + 18
		local bw = (w - 6) * 0.5
		ui:button("Wake", x, y, bw, 24, function()
			local ok, err = pcall(W.wakeBody, wid, id)
			if not ok then app:addLog(tostring(err), theme.red) end
			app:refreshStats()
		end, { small = true, name = "wake_body" })
		ui:button("Sleep", x + bw + 6, y, bw, 24, function()
			local ok, err = pcall(W.sleepBody, wid, id)
			if not ok then app:addLog(tostring(err), theme.red) end
			app:refreshStats()
		end, { small = true, name = "sleep_body" })
		y = y + 30
		y = section(ui, "FLAGS", x, y)
		ui:toggle("CCD continuous collision", x, y, w, W.getBodyCCD(wid, id), function() app:setFieldValue("body", id, "ccd", tostring(not W.getBodyCCD(wid, id))) end)
		y = y + 24
		ui:toggle("Serializable", x, y, w, W.getBodySerializable(wid, id), function() app:setFieldValue("body", id, "serializable", tostring(not W.getBodySerializable(wid, id))) end)
		y = y + 28
		y = section(ui, "ACTIONS", x, y)
		y = addButton(ui, "Add Collider", x, y, w, 24, function() app:addColliderToSelectedBody() end, { green = true, small = true, name = "inspector_add_collider" })
		y = addButton(ui, "Add Trigger", x, y, w, 24, function() app:addTriggerToSelectedBody() end, { small = true, name = "inspector_add_trigger" })
		ui:button("Delete Body", x, y, w, 26, function() app:deleteSelection() end, { danger = true, name = "delete_body" })
		y = y + 32
		return y
	elseif kind == "collider" then
		if not W.containsCollider(wid, id) then app:select(nil, nil); return y end
		ui:print(string.format("Collider #%d", id), x, y, theme.text, "title")
		ui:print(shapeLabel(T, W.getColliderShape(wid, id)), x, y + 20, theme.muted, "small")
		y = y + 42
		y = section(ui, "BINDING", x, y)
		local bodyID = W.getColliderBody(wid, id)
		y = addField(ui, "collider_body", "Body ID", bodyID and tostring(bodyID) or "0", x, y, w, 94, function(text) app:setFieldValue("collider", id, "body", text) end)
		local lx, ly = W.getColliderLocalPosition(wid, id)
		local lr = W.getColliderLocalRotation(wid, id)
		y = addField(ui, "collider_lx", "Local X", fmt(lx), x, y, w, 94, function(text) app:setFieldValue("collider", id, "lx", text) end)
		y = addField(ui, "collider_ly", "Local Y", fmt(ly), x, y, w, 94, function(text) app:setFieldValue("collider", id, "ly", text) end)
		y = addField(ui, "collider_lr", "Local rot", fmt(lr), x, y, w, 94, function(text) app:setFieldValue("collider", id, "localRotation", text) end)
		local materialName = "?"
		local matOk, name = pcall(T.Material.getName, W.getColliderMaterial(wid, id))
		if matOk then materialName = name end
		y = addField(ui, "collider_material", "Material", materialName, x, y, w, 94, function(text) app:setFieldValue("collider", id, "material", text) end)
		y = section(ui, "LAYERS", x, y)
		local layerID = W.getColliderLayer(wid, id)
		local layerName = ""
		if layerID then layerName = T.Layer.getNames()[layerID] or "" end
		y = addField(ui, "collider_layer", "Layer", layerName, x, y, w, 94, function(text) app:setFieldValue("collider", id, "layer", text) end)
		y = drawMaskEditor(app, "collider", id, x, y, w)
		y = drawShapeSection(app, "collider", id, x, y, w)
		ui:toggle("Serializable", x, y + 4, w, W.getColliderSerializable(wid, id), function() app:setFieldValue("collider", id, "serializable", tostring(not W.getColliderSerializable(wid, id))) end)
		y = y + 32
		ui:button("Delete Collider", x, y, w, 26, function() app:deleteSelection() end, { danger = true, name = "delete_collider" })
		y = y + 32
		return y
	elseif kind == "trigger" then
		if not W.containsTrigger(wid, id) then app:select(nil, nil); return y end
		ui:print(string.format("Trigger #%d", id), x, y, theme.text, "title")
		ui:print(shapeLabel(T, W.getTriggerShape(wid, id)), x, y + 20, theme.muted, "small")
		y = y + 42
		y = section(ui, "BINDING", x, y)
		local bodyID = W.getTriggerBody(wid, id)
		y = addField(ui, "trigger_body", "Body ID", bodyID and tostring(bodyID) or "0", x, y, w, 94, function(text) app:setFieldValue("trigger", id, "body", text) end)
		local lx, ly = W.getTriggerLocalPosition(wid, id)
		local lr = W.getTriggerLocalRotation(wid, id)
		y = addField(ui, "trigger_lx", "Local X", fmt(lx), x, y, w, 94, function(text) app:setFieldValue("trigger", id, "lx", text) end)
		y = addField(ui, "trigger_ly", "Local Y", fmt(ly), x, y, w, 94, function(text) app:setFieldValue("trigger", id, "ly", text) end)
		y = addField(ui, "trigger_lr", "Local rot", fmt(lr), x, y, w, 94, function(text) app:setFieldValue("trigger", id, "localRotation", text) end)
		y = section(ui, "LAYERS", x, y)
		local layerID = W.getTriggerLayer(wid, id)
		local layerName = ""
		if layerID then layerName = T.Layer.getNames()[layerID] or "" end
		y = addField(ui, "trigger_layer", "Layer", layerName, x, y, w, 94, function(text) app:setFieldValue("trigger", id, "layer", text) end)
		y = drawMaskEditor(app, "trigger", id, x, y, w)
		y = drawShapeSection(app, "trigger", id, x, y, w)
		ui:toggle("Serializable", x, y + 4, w, W.getTriggerSerializable(wid, id), function() app:setFieldValue("trigger", id, "serializable", tostring(not W.getTriggerSerializable(wid, id))) end)
		y = y + 32
		ui:button("Delete Trigger", x, y, w, 26, function() app:deleteSelection() end, { danger = true, name = "delete_trigger" })
		y = y + 32
		return y
	end
	return y
end

local function drawWorldTab(app, layout, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	y = section(ui, "SOLVER", x, y)
	local gx, gy = W.getGravity(wid)
	y = addField(ui, "world_gx", "Gravity X", fmt(gx), x, y, w, 116, function(text) app:setFieldValue("world", 0, "gx", text) end)
	y = addField(ui, "world_gy", "Gravity Y", fmt(gy), x, y, w, 116, function(text) app:setFieldValue("world", 0, "gy", text) end)
	y = addField(ui, "world_iterations", "Velocity iters", tostring(W.getVelocityIterations(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "iterations", text) end)
	y = addField(ui, "world_subSteps", "Sub steps", tostring(W.getSubSteps(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "subSteps", text) end)
	y = addField(ui, "world_positionIterations", "Position iters", tostring(W.getPositionIterations(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "positionIterations", text) end)
	y = addField(ui, "world_positionCorrection", "Position corr", fmt(W.getPositionCorrection(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "positionCorrection", text) end)
	y = addField(ui, "world_penetrationSlop", "Penetration slop", fmt(W.getPenetrationSlop(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "penetrationSlop", text) end)
	y = addField(ui, "world_restitutionThreshold", "Restitution thr", fmt(W.getRestitutionThreshold(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "restitutionThreshold", text) end)
	y = section(ui, "FIXED TIMESTEP", x, y)
	local fixed, maxSubSteps, accumulator = W.getFixedStep(wid)
	local nextY = ui:toggle("Fixed timestep enabled", x, y, w, fixed ~= nil, function() app:toggleFixedStep() end)
	y = nextY + 4
	if fixed then
		y = addField(ui, "world_fixedDt", "Fixed dt", fmt(fixed), x, y, w, 116, function(text) app:setFieldValue("world", 0, "fixedDt", text) end)
		y = addField(ui, "world_maxSubSteps", "Max sub steps", tostring(maxSubSteps), x, y, w, 116, function(text) app:setFieldValue("world", 0, "maxSubSteps", text) end)
		ui:print("Accumulator: " .. fmt(accumulator), x, y, theme.muted, "small")
		y = y + 20
	else
		ui:print("Disabled: tick() advances directly by delta time * sub steps.", x, y, theme.dim, "small")
		y = y + 22
	end
	y = section(ui, "SLEEPING", x, y)
	ui:toggle("Sleeping enabled", x, y, w, W.getSleepingEnabled(wid), function() app:toggleSleeping() end)
	y = y + 24
	local lin, ang, time = W.getSleepSettings(wid)
	y = addField(ui, "world_sleepLin", "Linear velocity", fmt(lin), x, y, w, 116, function(text) app:setFieldValue("world", 0, "sleepLin", text) end)
	y = addField(ui, "world_sleepAngular", "Angular velocity", fmt(ang), x, y, w, 116, function(text) app:setFieldValue("world", 0, "sleepAngular", text) end)
	y = addField(ui, "world_sleepTime", "Time threshold", fmt(time), x, y, w, 116, function(text) app:setFieldValue("world", 0, "sleepTime", text) end)
	y = section(ui, "BOUNDARY", x, y)
	local inputs = app.boundaryInputs
	y = addField(ui, "world_boundaryMinX", "Min X", inputs.minX, x, y, w, 116, function(text) app:setBoundaryField("minX", text) end)
	y = addField(ui, "world_boundaryMinY", "Min Y", inputs.minY, x, y, w, 116, function(text) app:setBoundaryField("minY", text) end)
	y = addField(ui, "world_boundaryMaxX", "Max X", inputs.maxX, x, y, w, 116, function(text) app:setBoundaryField("maxX", text) end)
	y = addField(ui, "world_boundaryMaxY", "Max Y", inputs.maxY, x, y, w, 116, function(text) app:setBoundaryField("maxY", text) end)
	y = addButton(ui, "Clear boundary", x, y, w, 24, function() app:clearBoundary() end, { small = true, name = "clear_boundary" })
	y = section(ui, "BROADPHASE", x, y)
	y = addButton(ui, "Mode: " .. W.getBroadphase(wid) .. " (click to cycle)", x, y, w, 24, function() app:cycleBroadphase() end, { small = true, name = "cycle_broadphase" })
	y = addField(ui, "world_gridSize", "Spatial grid size", fmt(W.getGridSize(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "gridSize", text) end)
	y = addField(ui, "world_maximumCells", "Max hash cells", tostring(W.getSpatialHashMapMaximumCells(wid)), x, y, w, 116, function(text) app:setFieldValue("world", 0, "maximumCells", text) end)
	local bw = (w - 6) * 0.5
	ui:button("Wake all", x, y + 4, bw, 24, function() app:wakeAll() end, { small = true, name = "world_wake_all" })
	ui:button("Sleep all", x + bw + 6, y + 4, bw, 24, function() app:sleepAll() end, { small = true, name = "world_sleep_all" })
	y = y + 34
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
		{ "velocities", "Velocity arrows" },
	}
	local gap = 8
	local colW = (w - gap) * 0.5
	for i = 1, #toggles do
		local item = toggles[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (colW + gap)
		local by = y + row * 23
		ui:toggle(item[2], bx, by, colW, app.debug[item[1]], function() app:toggleDebug(item[1]) end)
	end
	y = y + math.ceil(#toggles / 2) * 23 + 4
	y = section(ui, "PERFORMANCE", x, y)
	local stats = app.stats
	ui:print(string.format("FPS %d   physics %.3f ms   last steps %d", stats.fps or 0, stats.physicsMs or 0, stats.lastSteps or 0), x, y, theme.text, "small")
	y = y + 17
	ui:print(string.format("Bodies %d  Colliders %d  Triggers %d", stats.bodyCount or 0, stats.colliderCount or 0, stats.triggerCount or 0), x, y, theme.text, "small")
	y = y + 17
	ui:print(string.format("Contacts %d   Awake bodies %d", stats.contactCount or 0, stats.awakeCount or 0), x, y, theme.text, "small")
	y = y + 22
	y = section(ui, "EVENT COUNTERS", x, y)
	local counts = app.eventCounts
	ui:print(string.format("Collider  begin %d   stay %d   end %d", counts.colliderBegin, counts.collider, counts.colliderEnd), x, y, theme.text, "small")
	y = y + 17
	ui:print(string.format("Trigger   begin %d   stay %d   end %d", counts.triggerBegin, counts.trigger, counts.triggerEnd), x, y, theme.text, "small")
	y = y + 20
	ui:print(string.format("Active overlaps: collider %d, trigger %d", (function() local n = 0; for _ in pairs(app.overlaps.collider) do n = n + 1 end; return n end)(), (function() local n = 0; for _ in pairs(app.overlaps.trigger) do n = n + 1 end; return n end)()), x, y, theme.muted, "small")
	y = y + 24
	y = addButton(ui, "Reset event counters", x, y, w, 24, function()
		for k in pairs(app.eventCounts) do app.eventCounts[k] = 0 end
		app:addLog("Event counters reset", theme.muted)
	end, { small = true, name = "reset_event_counters" })
	local bw = (w - 6) * 0.5
	ui:button("Wake all", x, y, bw, 24, function() app:wakeAll() end, { small = true, name = "debug_wake_all" })
	ui:button("Sleep all", x + bw + 6, y, bw, 24, function() app:sleepAll() end, { small = true, name = "debug_sleep_all" })
	y = y + 32
	return y
end

local function drawSaveTab(app, layout, x, y, w)
	local ui, T = app.ui, app.T
	y = section(ui, "WORLD FLAGS", x, y)
	local gap = 8
	local colW = (w - gap) * 0.5
	local flags = { { "world", "World settings" }, { "bodies", "Bodies" }, { "colliders", "Colliders" }, { "triggers", "Triggers" } }
	for i = 1, #flags do
		local item = flags[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (colW + gap)
		local by = y + row * 23
		ui:toggle(item[2], bx, by, colW, app.saveFlags[item[1]], function() app.saveFlags[item[1]] = not app.saveFlags[item[1]] end)
	end
	y = y + 2 * 23 + 4
	y = section(ui, "SNAPSHOT SLOTS", x, y)
	for slot = 1, 3 do
		local exists = app:hasSlot(slot)
		local labelW = 54
		ui:print("Slot " .. slot, x, y + 4, theme.muted, "small")
		ui:button("Save", x + labelW, y, 78, 24, function() app:saveSlot(slot) end, { green = true, small = true, name = "save_slot_" .. slot })
		ui:button("Load", x + labelW + 84, y, 78, 24, function() app:loadSlot(slot) end, { small = true, disabled = not exists, name = "load_slot_" .. slot })
		ui:print(exists and "saved" or "empty", x + labelW + 170, y + 4, exists and theme.green or theme.dim, "small")
		y = y + 30
	end
	ui:print(string.format("Current flags: %d", app:getSaveFlags()), x, y, theme.muted, "small")
	y = y + 18
	y = section(ui, "REGISTRIES", x, y)
	local defaultMaterial = T.Material.getDefaultMaterial()
	ui:print(string.format("Materials: %d (default: %s)", T.Material.count(), defaultMaterial and defaultMaterial.name or "(none)"), x, y, theme.text, "small")
	y = y + 17
	local layerNames = T.Layer.getNames()
	y = wrapText(ui, "Layers: " .. (#layerNames > 0 and table.concat(layerNames, ", ") or "(none)"), x, y, w, theme.text, "small")
	local shapeNames = app.predefinedShapeNames or {}
	y = wrapText(ui, "Predefined shapes: " .. (#shapeNames > 0 and table.concat(shapeNames, ", ") or "(none)"), x, y, w, theme.text, "small")
	y = y + 4
	y = section(ui, "FILES", x, y)
	y = wrapText(ui, "Each slot writes world settings/entities plus material, shape and layer registries into the LOVE save directory. Loading resets and restores the registries, then restores the selected world sections.", x, y, w, theme.dim, "small")
	y = y + 4
	local saveDir = love.filesystem.getSaveDirectory()
	y = wrapText(ui, "Save directory: " .. tostring(saveDir), x, y, w, theme.muted, "small")
	y = y + 4
	return y
end

local function drawRight(app, layout)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local right = layout.right
	love.graphics.setColor(theme.panel[1], theme.panel[2], theme.panel[3], 1)
	love.graphics.rectangle("fill", right.x, right.y, right.w, right.h)
	ui:setColor(theme.border)
	love.graphics.setLineWidth(1)
	love.graphics.line(right.x, right.y, right.x, right.y + right.h)
	local tabs = { { "inspector", "Inspector" }, { "world", "World" }, { "debug", "Debug" }, { "save", "Save" } }
	local x0 = right.x + 12
	local gap = 4
	local tabW = (right.w - 24 - gap * 3) / 4
	for i = 1, #tabs do
		local tab = tabs[i]
		local tx = x0 + (i - 1) * (tabW + gap)
		ui:button(tab[2], tx, right.y + 9, tabW, 26, function()
			app.rightTab = tab[1]
			app.rightScroll = 0
		end, { active = app.rightTab == tab[1], small = true, name = "tab_" .. tab[1] })
	end
	local clipY = right.y + 42
	ui:pushClip(right.x, clipY, right.w, right.h - 42)
	local x = right.x + 12
	local w = right.w - 24
	local y = right.y + 50 - app.rightScroll
	if app.rightTab == "inspector" then
		y = drawInspector(app, layout, x, y, w)
	elseif app.rightTab == "world" then
		y = drawWorldTab(app, layout, x, y, w)
	elseif app.rightTab == "debug" then
		y = drawDebugTab(app, layout, x, y, w)
	else
		y = drawSaveTab(app, layout, x, y, w)
	end
	ui:popClip()
	local contentBottom = y + app.rightScroll
	local viewHeight = right.h - 42
	app.rightScrollMax = math.max(0, contentBottom - (right.y + right.h) + 10)
	if app.rightScroll > app.rightScrollMax then app.rightScroll = app.rightScrollMax end
	if app.rightScrollMax > 0 then
		local trackX = right.x + right.w - 6
		local trackY = clipY + 2
		local trackH = viewHeight - 4
		local ratio = viewHeight / (viewHeight + app.rightScrollMax)
		local thumbH = math.max(24, trackH * ratio)
		local thumbY = trackY + (trackH - thumbH) * (app.rightScroll / app.rightScrollMax)
		ui:setColor(theme.border)
		love.graphics.rectangle("fill", trackX, trackY, 4, trackH, 2, 2)
		ui:setColor(theme.borderBright)
		love.graphics.rectangle("fill", trackX, thumbY, 4, thumbH, 2, 2)
	end
end

local function drawLog(app, layout)
	local ui = app.ui
	local b = layout.bottom
	love.graphics.setColor(theme.panel[1], theme.panel[2], theme.panel[3], 1)
	love.graphics.rectangle("fill", b.x, b.y, b.w, b.h)
	ui:setColor(theme.border)
	love.graphics.setLineWidth(1)
	love.graphics.line(b.x, b.y, b.x + b.w, b.y)
	ui:print("Event Log", b.x + 12, b.y + 7, theme.text, "title")
	local clearX = b.x + b.w - 82
	ui:button("Clear log", clearX, b.y + 7, 72, 22, function() app.eventLog = {} end, { small = true, name = "clear_log" })
	local counts = app.eventCounts
	local summary = string.format("C %d/%d/%d   T %d/%d/%d", counts.colliderBegin, counts.collider, counts.colliderEnd, counts.triggerBegin, counts.trigger, counts.triggerEnd)
	ui:print(ui:fitText(summary, "small", clearX - (b.x + 102) - 6), b.x + 102, b.y + 11, theme.muted, "small")
	ui:pushClip(b.x, b.y + 34, b.w - 8, b.h - 38)
	local lineH = 16
	local maxLines = math.max(1, math.floor((b.h - 42) / lineH))
	local total = #app.eventLog
	local first = math.max(1, total - maxLines + 1)
	local ly = b.y + 36
	for i = first, total do
		local entry = app.eventLog[i]
		ui:print(ui:fitText(entry.text, "mono", b.w - 28), b.x + 12, ly, entry.color, "mono")
		ly = ly + lineH
	end
	if total == 0 then ui:print("No events yet.", b.x + 12, b.y + 38, theme.dim, "small") end
	ui:popClip()
end

function Panels.draw(app, layout)
	local ui = app.ui
	drawTop(app, layout)
	drawLeft(app, layout)
	drawRight(app, layout)
	drawLog(app, layout)
	ui:setColor(theme.text)
end

return Panels
