-- Immediate-mode editor panels for the LOVE Physics Playground.
local Layout = require("layout")
local UI = require("ui")
local Icons = require("icons")
local I18n = require("i18n")
local Theme = require("theme")
local Layers = require("layers")
local Fonts = require("fonts")
local Scripts = require("scripts")
local Savedir = require("savedir")
local Profile = require("profile")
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
	if shape == T.Shape.Type.Point then return t("Point") end
	if shape == T.Shape.Type.Line then return t("Line") end
	if shape == T.Shape.Type.Grid then return t("Grid") end
	return t("None")
end

local function bodyTypeLabel(T, bodyType)
	if bodyType == T.Body.Type.Static then return t("Static") end
	if bodyType == T.Body.Type.Kinematic then return t("Kinematic") end
	return t("Dynamic")
end

local function jointTypeLabel(T, jointType)
	local types = T and T.Joint and T.Joint.Type
	if not types then return tostring(jointType) end
	if jointType == types.Distance then return t("Distance") end
	if jointType == types.Revolute then return t("Revolute") end
	if jointType == types.Weld then return t("Weld") end
	if jointType == types.Prismatic then return t("Prismatic") end
	return tostring(jointType)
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

local function boldHeading(ui, title, x, y)
	ui:print(title, x, y, theme.text, "subtitle")
	return y + ui.fonts.subtitle:getHeight() + UI.px(6)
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

local function drawScrollbar(ui, x, y, w, h, scroll, maxScroll, opts)
	if maxScroll <= 0 then return end
	local dragging = opts and opts.target and opts.app and opts.app.scrollDrag and opts.app.scrollDrag.target == opts.target
	ui:rect(x, y, w, h, w * 0.5, theme.border, 0.65)
	local ratio = h / (h + maxScroll)
	local thumbH = math.max(UI.px(28), math.floor(h * ratio))
	local thumbY = y + math.floor((h - thumbH) * (scroll / maxScroll))
	ui:rect(x, thumbY, w, thumbH, w * 0.5, dragging and theme.action or theme.borderStrong)
	local hitW = math.max(w, UI.px(14))
	local hitX = x - math.floor((hitW - w) * 0.5)
	ui:addHit(hitX, y, hitW, h, nil, {
		name = opts and opts.name or "scrollbar",
		scroll = { target = opts and opts.target, trackY = y, trackH = h, thumbY = thumbY, thumbH = thumbH, maxScroll = maxScroll, scroll = scroll },
	})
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
	local title = "TinyLuaPhysics2D"
	local titleW = ui.fonts.title:getWidth(title)
	local subtitle = t("Physics Playground  /  v%s  /  %s", tostring(T.version), app.engineName)
	local subtitleText = ui:fitText(subtitle, "small", top.w, true)
	local subtitleW = ui.fonts.small:getWidth(subtitleText)
	local h = size.controlMd
	local y = top.y + math.floor((top.h - h) * 0.5)

	local function buildEntries(mode)
		local tight = mode == "tight"
		local compact = mode == "compact"
		local pad = tight and 4 or (compact and 7 or 8)
		local entries = {}
		local function button(label, callback, opts)
			entries[#entries + 1] = { button = true, label = label, callback = callback, opts = opts }
		end
		local function separator()
			if not compact and not tight then entries[#entries + 1] = { separator = true } end
		end
		local function optIcon(icon)
			return icon
		end
		local function short(label, compactLabel)
			if tight then return "" end
			if compact then return compactLabel or label end
			return label
		end
		button(app.running and "Pause" or "Run", function() app:toggleRunning() end, {
			variant = "primary", name = "run", icon = app.running and "pause" or "play", padX = tight and 4 or 10,
		})
		button(short("Step"), function() app:stepOnce() end, { variant = "secondary", name = "step", icon = optIcon("step"), padX = pad })
		button(short("Reset"), function() app:loadPreset(app.currentPreset) end, { variant = "ghost", name = "reset", icon = optIcon("reset"), padX = pad })
		separator()
		entries[#entries + 1] = {
			segment = true,
			items = {
				{ label = short("Select"), callback = function() app:setTool("select") end, opts = { variant = "segment", active = app.tool == "select", name = "tool_select", icon = "select", padX = pad } },
				{ label = short("Move"), callback = function() app:setTool("move") end, opts = { variant = "segment", active = app.tool == "move", name = "tool_move", icon = "move", padX = pad } },
				{ label = short("Rotate"), callback = function() app:setTool("rotate") end, opts = { variant = "segment", active = app.tool == "rotate", name = "tool_rotate", icon = "rotate", padX = pad } },
				{ label = short("Scale"), callback = function() app:setTool("scale") end, opts = { variant = "segment", active = app.tool == "scale", name = "tool_scale", icon = "cube", padX = pad } },
				{ label = short("Drag", "Drag"), callback = function() app:setTool("push") end, opts = { variant = "segment", active = app.tool == "push", name = "tool_push", icon = "bolt", padX = pad } },
				{ label = short("Torque"), callback = function() app:setTool("torque") end, opts = { variant = "segment", active = app.tool == "torque", name = "tool_torque", icon = "rotate", padX = pad } },
			},
		}
		separator()
		button(short(t("Speed %sx", tostring(app.timeScale)), t("%sx", tostring(app.timeScale))), function() app:cycleTimeScale() end, {
			variant = "secondary", name = "time_scale", rawLabel = true, icon = tight and "bolt" or nil, padX = pad,
		})
		button(short(t("Build: %s", app.engineName), app.engineName == "minified" and "min" or "standard"), function() app:setEngine(app.engineName == "standard" and "minified" or "standard") end, {
			variant = "secondary", name = "engine_toggle", rawLabel = true, icon = tight and "cube" or nil, padX = pad,
		})
		button(short("Fit"), function() app:frameAll() end, { variant = "secondary", name = "fit", icon = optIcon("fit"), padX = pad })
		separator()
		button(tight and "" or I18n.shortLabel(), function() app:toggleLanguage() end, {
			variant = "secondary", name = "language_toggle", icon = "globe", rawLabel = true, padX = pad,
		})
		return entries
	end

	local function entryWidth(entry)
		if entry.separator then return space.xs + UI.px(2) + space.sm end
		if entry.segment then
			local w = UI.px(2) * 2 + UI.px(2)
			for i = 1, #entry.items do
				w = w + ui:buttonWidth(entry.items[i].label, entry.items[i].opts)
				if i < #entry.items then w = w + UI.px(2) end
			end
			return w
		end
		return ui:buttonWidth(entry.label, entry.opts)
	end

	local function entriesWidth(entries)
		local total = 0
		for i = 1, #entries do
			total = total + entryWidth(entries[i])
			if i < #entries then total = total + UI.px(6) end
		end
		return total
	end

	local candidates = {
		{ mode = "normal", header = "full" },
		{ mode = "compact", header = "full" },
		{ mode = "compact", header = "title" },
		{ mode = "tight", header = "none" },
	}
	local chosen, entries, header
	for _, candidate in ipairs(candidates) do
		local candidateEntries = buildEntries(candidate.mode)
		local headerW = 0
		if candidate.header == "full" then
			headerW = math.max(titleW, subtitleW)
		elseif candidate.header == "title" then
			headerW = titleW
		end
		local startX = titleX + (headerW > 0 and (headerW + space.lg) or 0)
		if startX + entriesWidth(candidateEntries) <= top.w - space.lg then
			chosen, entries, header = candidate, candidateEntries, candidate.header
			break
		end
	end
	if not chosen then
		chosen = candidates[#candidates]
		entries = buildEntries(chosen.mode)
		header = chosen.header
	end
	if header ~= "none" then
		ui:print(title, titleX, top.y + UI.px(8), theme.text, "title", true)
		if header == "full" then
			ui:print(subtitleText, titleX, top.y + UI.px(31), theme.textMuted, "small", true)
		end
	end
	local headerWidth = 0
	if header == "full" then
		headerWidth = math.max(titleW, subtitleW)
	elseif header == "title" then
		headerWidth = titleW
	end
	local x = titleX + (headerWidth > 0 and (headerWidth + space.lg) or 0)
	local function placeEntry(entry)
		if entry.separator then
			x = x + space.xs
			ui:vline(x, y + UI.px(5), h - UI.px(10), theme.border)
			x = x + space.sm + UI.px(2)
			return
		end
		if entry.segment then
			local widths = {}
			for i = 1, #entry.items do widths[i] = ui:buttonWidth(entry.items[i].label, entry.items[i].opts) end
			local segPad = UI.px(2)
			local segGap = UI.px(2)
			local totalW = 0
			for i = 1, #entry.items do totalW = totalW + widths[i] + (i > 1 and segGap or 0) end
			ui:rect(x - segPad, y - segPad, totalW + segPad * 2, h + segPad * 2, radius.md + segPad, theme.surfaceSunken)
			for i = 1, #entry.items do
				local item = entry.items[i]
				ui:button(item.label, x, y, widths[i], h, item.callback, item.opts)
				x = x + widths[i] + segGap
			end
			x = x - segGap
			return
		end
		local w = ui:buttonWidth(entry.label, entry.opts)
		ui:button(entry.label, x, y, w, h, entry.callback, entry.opts)
		x = x + w
	end
	for i = 1, #entries do
		placeEntry(entries[i])
		if i < #entries and not (entries[i].segment or entries[i + 1].separator) then x = x + UI.px(6) end
		if entries[i].separator then
			-- separator width already advanced; make the following gap consistent
		end
	end
end

local function drawJointCreator(ui, app, x, y, w)
	local d = app.jointDraft or {}
	local labelW = UI.px(88)
	local half = math.floor((w - UI.px(4)) / 2)
	local gap = UI.px(4)
	y = section(ui, "JOINT CREATOR", x, y)
	ui:button(app.jointCreatorOpen and "Close joint creator" or "Open joint creator", x, y, w, size.controlSm, function() app:toggleJointCreator() end, { variant = "secondary", small = true, name = "joint_creator_toggle", padX = 4 })
	y = y + size.controlSm + UI.px(4)
	if not app.jointCreatorOpen then
		return y + space.xs
	end
	local types = { "Distance", "Revolute", "Weld", "Prismatic" }
	for i = 1, #types do
		local name = types[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		ui:button(name, x + col * (half + gap), y + row * (size.controlSm + UI.px(4)), half, size.controlSm, function()
			app:setJointDraftType(name)
		end, { variant = "segment", active = d.typeName == name, small = true, name = "joint_draft_type_" .. name, padX = 2 })
	end
	y = y + 2 * (size.controlSm + UI.px(4)) + space.xs
	y = addField(ui, "joint_draft_body_a", "Body A", d.bodyA or "", x, y, w, labelW, function(text) app:setJointDraftField("bodyA", text) end)
	y = addField(ui, "joint_draft_body_b", "Body B", d.bodyB or "", x, y, w, labelW, function(text) app:setJointDraftField("bodyB", text) end)
	ui:button("Use selection A", x, y, half, size.controlSm, function() app:pickJointDraftBody("A") end, { variant = "secondary", small = true, name = "joint_draft_pick_a", padX = 2 })
	ui:button("Use selection B", x + half + gap, y, half, size.controlSm, function() app:pickJointDraftBody("B") end, { variant = "secondary", small = true, name = "joint_draft_pick_b", padX = 2 })
	y = y + size.controlSm + UI.px(4)
	y = addField(ui, "joint_draft_anchor1_x", "Anchor 1 X", d.anchor1X or "", x, y, w, labelW, function(text) app:setJointDraftField("anchor1X", text) end)
	y = addField(ui, "joint_draft_anchor1_y", "Anchor 1 Y", d.anchor1Y or "", x, y, w, labelW, function(text) app:setJointDraftField("anchor1Y", text) end)
	y = addField(ui, "joint_draft_anchor2_x", "Anchor 2 X", d.anchor2X or "", x, y, w, labelW, function(text) app:setJointDraftField("anchor2X", text) end)
	y = addField(ui, "joint_draft_anchor2_y", "Anchor 2 Y", d.anchor2Y or "", x, y, w, labelW, function(text) app:setJointDraftField("anchor2Y", text) end)
	y = ui:toggle("Collide connected", x, y, w, d.collideConnected == true, function() app:toggleJointDraftField("collideConnected") end, { small = true, name = "joint_draft_collide" }) + space.xs
	if d.typeName == "Distance" then
		y = addField(ui, "joint_draft_length", "Length", d.length or "", x, y, w, labelW, function(text) app:setJointDraftField("length", text) end)
		y = addField(ui, "joint_draft_min_length", "Min length", d.minLength or "", x, y, w, labelW, function(text) app:setJointDraftField("minLength", text) end)
		y = addField(ui, "joint_draft_max_length", "Max length", d.maxLength or "", x, y, w, labelW, function(text) app:setJointDraftField("maxLength", text) end)
		y = ui:wrapText("Leave Length blank for the current anchor distance; fill Min/Max for a rope range.", x, y, w, theme.textMuted, "small") + space.xs
	elseif d.typeName == "Revolute" or d.typeName == "Prismatic" then
		if d.typeName == "Prismatic" then
			y = addField(ui, "joint_draft_axis_x", "Axis X", d.axisX or "1", x, y, w, labelW, function(text) app:setJointDraftField("axisX", text) end)
			y = addField(ui, "joint_draft_axis_y", "Axis Y", d.axisY or "0", x, y, w, labelW, function(text) app:setJointDraftField("axisY", text) end)
		end
		y = ui:toggle("Limit enabled", x, y, w, d.limitEnabled == true, function() app:toggleJointDraftField("limitEnabled") end, { small = true, name = "joint_draft_limit" }) + space.xs
		y = addField(ui, "joint_draft_lower_limit", "Lower limit", d.lowerLimit or "0", x, y, w, labelW, function(text) app:setJointDraftField("lowerLimit", text) end)
		y = addField(ui, "joint_draft_upper_limit", "Upper limit", d.upperLimit or "0", x, y, w, labelW, function(text) app:setJointDraftField("upperLimit", text) end)
		y = ui:toggle("Motor enabled", x, y, w, d.motorEnabled == true, function() app:toggleJointDraftField("motorEnabled") end, { small = true, name = "joint_draft_motor" }) + space.xs
		y = addField(ui, "joint_draft_motor_speed", "Motor speed", d.motorSpeed or "0", x, y, w, labelW, function(text) app:setJointDraftField("motorSpeed", text) end)
		local maxLabel = d.typeName == "Revolute" and "Max torque" or "Max force"
		y = addField(ui, "joint_draft_max_motor", maxLabel, d.maxMotor or "0", x, y, w, labelW, function(text) app:setJointDraftField("maxMotor", text) end)
	else
		y = ui:wrapText("A weld locks the relative position and angle of the two bodies.", x, y, w, theme.textMuted, "small") + space.xs
	end
	y = addButton(ui, "Create joint", x, y, w, size.controlSm, function() app:createJointFromDraft() end, { variant = "primary", small = true, name = "joint_draft_create" })
	y = ui:wrapText("Anchors are world coordinates. Leave blank to use body centers; world endpoints require anchors. 0 or blank body means World.", x, y, w, theme.textMuted, "small") + space.md
	return y
end

local function drawLeft(app, layout)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local left = layout.left
	ui:rect(left.x, left.y, left.w, left.h, 0, theme.surface)
	ui:vline(left.x + left.w - 1, left.y, left.h, theme.border)
	ui:print("Scene & Objects", left.x + space.lg, left.y + math.floor((Layout.LEFT_HEADER - ui.fonts.title:getHeight()) * 0.5), theme.text, "title")
	ui:hline(left.x, left.y + Layout.LEFT_HEADER - 1, left.w, theme.border)
	local activeTab = app.leftTab or "worlds"
	local tabs = {
		{ "worlds", "Worlds", "left_tab_worlds" },
		{ "presets", "Presets", "left_tab_presets" },
		{ "objects", "Objects", "left_tab_objects" },
	}
	local tabX = left.x + space.lg
	local tabGap = UI.px(4)
	local tabW = math.floor((left.w - space.lg * 2 - tabGap * (#tabs - 1)) / #tabs)
	local tabY = left.y + Layout.LEFT_HEADER + UI.px(4)
	local tabH = size.controlSm
	for i = 1, #tabs do
		local def = tabs[i]
		ui:button(def[2], tabX + (i - 1) * (tabW + tabGap), tabY, tabW, tabH, function() app:setLeftTab(def[1]) end, {
			variant = "tab", active = activeTab == def[1], small = true, name = def[3], padX = 2,
		})
	end
	local clipY = tabY + tabH + UI.px(6)
	local viewH = left.y + left.h - clipY
	ui:pushClip(left.x, clipY, left.w, viewH)
	local x = left.x + space.lg
	local scrollSpace = size.scrollbar + UI.px(6)
	local w = left.w - space.lg * 2 - scrollSpace
	local y = clipY + space.md - app.leftScroll
	local colGap = space.sm
	local half = math.floor((w - colGap) * 0.5)

	if activeTab == "worlds" then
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
		y = y + space.md
	elseif activeTab == "presets" then
		local customPresets = app.customPresets or {}
		for i = 1, #app.presetOrder do
			local name = app.presetOrder[i]
			local col = (i - 1) % 2
			local row = math.floor((i - 1) / 2)
			local bx = x + col * (half + colGap)
			local by = y + row * (size.controlSm + UI.px(4))
			local customRecord = customPresets[name]
			local label = customRecord and customRecord.name or (name == "Performance" and t("Perf Test") or name)
			ui:button(label, bx, by, half, size.controlSm, function() app:loadPreset(name) end, {
				variant = "segment", active = app.currentPreset == name, small = true, name = "preset_" .. name,
				rawLabel = customRecord ~= nil or name == "Performance",
			})
		end
		local presetRows = math.ceil(#app.presetOrder / 2)
		y = y + presetRows * (size.controlSm + UI.px(4)) - UI.px(4) + UI.px(2)
		y = addField(ui, "preset_name", "Preset name", app.presetNameInput or "", x, y, w, UI.px(86), function(text) app:setPresetInput("name", text) end)
		y = addField(ui, "preset_desc", "Preset description", app.presetDescInput or "", x, y, w, UI.px(86), function(text) app:setPresetInput("description", text) end)
		ui:button("Save preset", x, y, half, size.controlSm, function() app:saveCurrentAsPreset() end, {
			variant = "secondary", small = true, name = "preset_save", icon = "save", padX = 4,
		})
		local canDeletePreset = customPresets[app.currentPreset or ""] ~= nil
		ui:button("Delete preset", x + half + colGap, y, w - half - colGap, size.controlSm, function() app:deleteCurrentCustomPreset() end, {
			variant = "danger", small = true, name = "preset_delete", disabled = not canDeletePreset, padX = 4,
		})
		y = y + size.controlSm + space.md
		y = ui:wrapText("Presets are snapshots of the whole scene, registries, layers, scripts, names and userdata. Built-in presets cannot be overwritten or deleted; custom presets are stored in the active save folder.", x, y, w, theme.textMuted, "small") + space.md
	else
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
		y = drawJointCreator(ui, app, x, y, w)

		ui:print("OBJECTS", x, y, theme.textMuted, "small")
		y = y + ui.fonts.small:getHeight() + UI.px(2)
		ui:print(t("%d bodies, %d colliders, %d triggers, %d joints", #app.bodyList, #app.colliderList, #app.triggerList, #app.jointList), x, y, theme.textSecondary, "small", true)
		y = y + ui.fonts.small:getHeight() + space.sm
		y = ui:field("Search objects", "object_search", app.searchText or "", x, y, w, function(text)
			app:setSearchText(text)
		end) + space.xs
		local filterDefs = { { "all", "All", "filter_all" }, { "body", "Bodies", "filter_body" }, { "collider", "Colliders", "filter_collider" }, { "trigger", "Triggers", "filter_trigger" }, { "joint", "Joints", "filter_joint" } }
		local filterGap = UI.px(3)
		for i = 1, #filterDefs do
			local def = filterDefs[i]
			local row = i <= 3 and 0 or 1
			local col = i <= 3 and (i - 1) or (i - 4)
			local cols = row == 0 and 3 or 2
			local filterW = math.floor((w - filterGap * (cols - 1)) / cols)
			ui:button(def[2], x + col * (filterW + filterGap), y + row * (size.controlSm + UI.px(4)), filterW, size.controlSm, function() app:setObjectFilter(def[1]) end, {
				variant = "segment", active = (app.objectFilter or "all") == def[1], small = true, name = def[3], padX = 2,
			})
		end
		y = y + size.controlSm * 2 + UI.px(4) + space.sm

		local function drawList(title, list, kind, kindLabel, namePrefix)
			local query = trim(app.searchText or "")
			local filtered = list
			if query ~= "" then
				filtered = {}
				for i = 1, #list do
					local id = list[i]
					if app:objectMatchesSearch(kind, id) then filtered[#filtered + 1] = id end
				end
			end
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
			local rowStep = size.listRow + UI.px(2)
			local top, bottom = y, y + #filtered * rowStep
			local clipBottom = clipY + viewH
			local firstVisible, lastVisible = 1, 0
			if bottom >= clipY and top <= clipBottom then
				firstVisible = clamp(math.floor((clipY - top) / rowStep) + 1, 1, #filtered)
				lastVisible = clamp(math.ceil((clipBottom - top) / rowStep), 1, #filtered)
			end
			local drawn = 0
			for i = firstVisible, lastVisible do
				local id = filtered[i]
				local selected = app.selection.kind == kind and app.selection.id == id
				ui:button(app:objectDisplayName(kind, id), x, top + (i - 1) * rowStep, w, size.listRow, function() app:clickSelect(kind, id) end, {
					variant = "list", active = selected, small = true, name = namePrefix .. id, rawLabel = true,
				})
				drawn = drawn + 1
			end
			if not app.listVirtualStats then app.listVirtualStats = {} end
			app.listVirtualStats[kind] = { drawn = drawn, total = #filtered }
			y = bottom + space.sm
		end
		local filter = app.objectFilter or "all"
		if filter == "all" or filter == "body" then drawList("BODIES", app.bodyList, "body", "bodies", "object_body_") end
		if filter == "all" or filter == "collider" then drawList("COLLIDERS", app.colliderList, "collider", "colliders", "object_collider_") end
		if filter == "all" or filter == "trigger" then drawList("TRIGGERS", app.triggerList, "trigger", "triggers", "object_trigger_") end
		if filter == "all" or filter == "joint" then drawList("JOINTS", app.jointList, "joint", "joints", "object_joint_") end
	end
	ui:popClip()
	local contentBottom = y + app.leftScroll
	app.leftScrollMax = math.max(0, contentBottom - (left.y + left.h) + UI.px(8))
	if app.leftScroll > app.leftScrollMax then app.leftScroll = app.leftScrollMax end
	if app.leftScroll < 0 then app.leftScroll = 0 end
	app.leftScrollTabs = app.leftScrollTabs or {}
	app.leftScrollTabs[activeTab] = app.leftScroll
	drawScrollbar(ui, left.x + left.w - size.scrollbar - UI.px(4), clipY + UI.px(4), size.scrollbar, viewH - UI.px(8), app.leftScroll, app.leftScrollMax, { target = "left", name = "scroll_left", app = app })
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
	local bw = math.floor((w - gap * 2) / 3)
	local defs = {
		{ "None", "none", "shape_none" }, { "Circle", "circle", "shape_circle" }, { "Rect", "rectangle", "shape_rect" },
		{ "Poly", "polygon", "shape_poly" }, { "Point", "point", "shape_point" }, { "Line", "line", "shape_line" },
		{ "Grid", "grid", "shape_grid" },
	}
	for i = 1, #defs do
		local def = defs[i]
		local active = (def[2] == "none" and shape == T.Shape.Type.None) or (def[2] == "circle" and shape == T.Shape.Type.Circle) or (def[2] == "rectangle" and shape == T.Shape.Type.Rectangle) or (def[2] == "polygon" and shape == T.Shape.Type.Polygon) or (def[2] == "point" and shape == T.Shape.Type.Point) or (def[2] == "line" and shape == T.Shape.Type.Line) or (def[2] == "grid" and shape == T.Shape.Type.Grid)
		local bx = x + ((i - 1) % 3) * (bw + gap)
		local by = y + math.floor((i - 1) / 3) * (size.controlSm + UI.px(4))
		ui:button(def[1], bx, by, bw, size.controlSm, function() app:setShape(kind, id, def[2]) end, {
			variant = "segment", active = active, small = true, name = def[3],
		})
	end
	y = y + math.ceil(#defs / 3) * (size.controlSm + UI.px(4)) + UI.px(2)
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
	elseif shape == T.Shape.Type.Point then
		y = ui:wrapText("Point mass. It collides with circles and polygons, but never with another point or line.", x, y, w, theme.textMuted, "small") + UI.px(4)
	elseif shape == T.Shape.Type.Line then
		y = addField(ui, kind .. "_line_x1", "X1", fmt(data[1]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "line_x1", text) end)
		y = addField(ui, kind .. "_line_y1", "Y1", fmt(data[2]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "line_y1", text) end)
		y = addField(ui, kind .. "_line_x2", "X2", fmt(data[3]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "line_x2", text) end)
		y = addField(ui, kind .. "_line_y2", "Y2", fmt(data[4]), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "line_y2", text) end)
		y = ui:wrapText("Local-space endpoints. A line is a zero-width segment; it never collides with another line or a point.", x, y, w, theme.textMuted, "small") + UI.px(4)
	elseif shape == T.Shape.Type.Grid then
		local gw, gh, grows, gcols, gcells
		if isCollider then gw, gh, grows, gcols, gcells = W.getColliderGrid(wid, id) else gw, gh, grows, gcols, gcells = W.getTriggerGrid(wid, id) end
		local gridGap = UI.px(4)
		local cellW = math.floor((w - gridGap) / 2)
		local function gridField(label, fieldName, text, col)
			return ui:field(label, kind .. "_grid_" .. fieldName, text, x + col * (cellW + gridGap), y, cellW, function(value) app:setFieldValue(kind, id, "grid_" .. fieldName, value) end)
		end
		local bottomA = gridField("Width", "width", fmt(gw), 0)
		local bottomB = gridField("Height", "height", fmt(gh), 1)
		y = math.max(bottomA, bottomB) + UI.px(4)
		bottomA = gridField("Rows", "rows", tostring(grows), 0)
		bottomB = gridField("Cols", "cols", tostring(gcols), 1)
		y = math.max(bottomA, bottomB) + UI.px(4)
		local cellText = {}
		for i = 1, #gcells do cellText[i] = gcells[i] and "1" or "0" end
		y = addField(ui, kind .. "_grid_cells", "Cells", table.concat(cellText, " "), x, y, w, UI.px(86), function(text) app:setFieldValue(kind, id, "grid_cells", text) end, { mono = true })
		y = ui:wrapText("Row-major top to bottom. 1 = solid cell, 0 = empty cell. Width/Height are the whole grid; Rows/Cols evenly divide it.", x, y, w, theme.textMuted, "small") + UI.px(4)
	else
		y = ui:wrapText("No geometry. Pick a shape above to enable physics for this collider.", x, y, w, theme.textMuted, "small") + UI.px(4)
	end
	return y + UI.px(2)
end

local function formatIDList(list)
	if not list or #list == 0 then return "-" end
	local parts = {}
	for i = 1, #list do parts[i] = tostring(list[i]) end
	return table.concat(parts, ", ")
end

local function divider(ui, x, y, w)
	ui:hline(x, y, w, theme.border)
	return y + space.md
end

local function bigSection(ui, title, x, y, w)
	y = divider(ui, x, y, w)
	return boldHeading(ui, title, x, y)
end

local function drawBodySummary(app, bodyID, x, y, w, labelW)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	if not bodyID or bodyID == 0 or not W.hasBody(wid, bodyID) then return y end
	y = boldHeading(ui, t("BODY INFO"), x, y)
	local function row(label, value)
		ui:print(label, x, y, theme.textMuted, "small")
		ui:print(tostring(value), x + labelW, y, theme.text, "normal", true)
		y = y + size.field + UI.px(6)
	end
	local bodyType = W.getBodyType(wid, bodyID)
	local bodyName = app:getObjectName("body", bodyID)
	row("Body", bodyName and (bodyName .. " (#" .. tostring(bodyID) .. ")") or t("Body #%d", bodyID))
	row("Type", bodyTypeLabel(T, bodyType))
	local materials = {}
	local materialProps = {}
	local seen = {}
	for _, colliderID in ipairs(W.getBodyColliderIDs(wid, bodyID) or {}) do
		local materialID = W.getColliderMaterial(wid, colliderID)
		local ok, matName = pcall(T.Material.getName, materialID)
		if ok and matName and not seen[materialID] then
			seen[materialID] = true
			materials[#materials + 1] = matName
			local okProps, density, restitution, sf, df, fc, ld, ad = pcall(function()
				return T.Material.getDensity(materialID), T.Material.getRestitution(materialID),
					T.Material.getStaticFriction(materialID), T.Material.getDynamicFriction(materialID),
					T.Material.getFrictionCombine(materialID), T.Material.getLinearDrag(materialID),
					T.Material.getAngularDrag(materialID)
			end)
			if okProps then
				local combineName = tostring(fc)
				if T.Material.FrictionCombine then
					for key, value in pairs(T.Material.FrictionCombine) do
						if value == fc then combineName = key break end
					end
				end
				materialProps[#materialProps + 1] = string.format("%s: d %s, e %s, f %s/%s (%s), drag %s/%s",
					matName, fmt(density), fmt(restitution), fmt(sf), fmt(df), combineName, fmt(ld), fmt(ad))
			end
		end
	end
	row("Materials", #materials > 0 and table.concat(materials, ", ") or "-")
	if #materialProps > 0 then
		ui:print("Material props", x, y, theme.textMuted, "small")
		local bottom = ui:wrapText(table.concat(materialProps, "; "), x + labelW, y, w - labelW, theme.text, "small")
		y = math.max(y + size.field + UI.px(6), bottom + UI.px(6))
	end
	local mass, inverseMass = W.getBodyMass(wid, bodyID)
	local inertia, inverseInertia = W.getBodyAngularMass(wid, bodyID)
	row("Mass", t("%.4g (1/m %.4g)", mass, inverseMass))
	row("Angular mass", t("%.4g (1/I %.4g)", inertia, inverseInertia))
	row("Linear drag", fmt(W.getBodyLinearDrag(wid, bodyID)))
	row("Angular drag", fmt(W.getBodyAngularDrag(wid, bodyID)))
	row("Collider IDs", formatIDList(W.getBodyColliderIDs(wid, bodyID)))
	row("Trigger IDs", formatIDList(W.getBodyTriggerIDs(wid, bodyID)))
	row("Joint IDs", formatIDList(W.getBodyJointIDs(wid, bodyID)))
	local cached = app.session and app.session.lastStepForces and app.session.lastStepForces[bodyID]
	local fx, fy, torque
	if cached then
		fx, fy, torque = cached.fx, cached.fy, cached.torque
	else
		fx, fy = W.getBodyForce(wid, bodyID)
		torque = W.getBodyTorque(wid, bodyID)
	end
	row("Force (last step)", fmt(fx) .. ", " .. fmt(fy))
	row("Torque (last step)", fmt(torque))
	row("Sleep time", fmt(W.getBodySleepTime(wid, bodyID)))
	row("Awake", W.isBodyAwake(wid, bodyID) and t("yes") or t("no"))
	return y
end

local function drawBodyEditor(app, bodyID, x, y, w, labelW, prefix, includeUserdata)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	prefix = prefix or ""
	if not bodyID or bodyID == 0 or not W.hasBody(wid, bodyID) then return y end
	local bodyType = W.getBodyType(wid, bodyID)
	local customName = app:getObjectName("body", bodyID)
	y = addField(ui, prefix .. "body_name", "Name", customName or "", x, y, w, labelW, function(text) app:setObjectName("body", bodyID, text) end)
	if includeUserdata then
		y = addField(ui, prefix .. "body_userdata", "Userdata", app:getObjectUserdataSource("body", bodyID) or "", x, y, w, labelW, function(text) app:setObjectUserdata("body", bodyID, text) end, { mono = true })
	end
	y = y + space.xs
	y = section(ui, "TRANSFORM", x, y)
	local pxPos, pyPos = W.getBodyPosition(wid, bodyID)
	local rotation = W.getBodyRotation(wid, bodyID)
	y = addField(ui, prefix .. "body_x", "Position X", fmt(pxPos), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "x", text) end)
	y = addField(ui, prefix .. "body_y", "Position Y", fmt(pyPos), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "y", text) end)
	y = addField(ui, prefix .. "body_rotation", "Rotation", fmt(rotation), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "rotation", text) end)
	y = y + space.sm
	y = section(ui, "DYNAMICS", x, y)
	local vx, vy = W.getBodyVelocity(wid, bodyID)
	local angularVelocity = W.getBodyAngularVelocity(wid, bodyID)
	y = addField(ui, prefix .. "body_vx", "Velocity X", fmt(vx), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "vx", text) end)
	y = addField(ui, prefix .. "body_vy", "Velocity Y", fmt(vy), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "vy", text) end)
	y = addField(ui, prefix .. "body_angularVelocity", "Angular vel", fmt(angularVelocity), x, y, w, labelW, function(text) app:setFieldValue("body", bodyID, "angularVelocity", text) end)
	if bodyType == T.Body.Type.Dynamic then
		local mass, inverseMass = W.getBodyMass(wid, bodyID)
		local inertia, inverseInertia = W.getBodyAngularMass(wid, bodyID)
		ui:print(t("mass %.4g (1/m %.4g)  inertia %.4g (1/I %.4g)", mass, inverseMass, inertia, inverseInertia), x, y, theme.textMuted, "small", true)
		y = y + ui.fonts.small:getHeight() + UI.px(4)
	end
	local awake = W.isBodyAwake(wid, bodyID)
	if bodyType == T.Body.Type.Dynamic then
		local stateText = awake and t("State: Awake") or t("State: Sleeping")
		ui:print(stateText, x, y, awake and theme.success or theme.warning, "small", true)
	else
		ui:print("State: Prescribed motion", x, y, theme.textMuted, "small")
	end
	y = y + ui.fonts.small:getHeight() + UI.px(4)
	if bodyType == T.Body.Type.Static then
		y = ui:wrapText("Static body: never integrated and not affected by gravity or collisions. Move/Rotate teleport it directly; it still pushes Dynamic bodies out of its shape.", x, y, w, theme.textMuted, "small") + UI.px(6)
	elseif bodyType == T.Body.Type.Kinematic then
		y = ui:wrapText("Kinematic body: ignores gravity and collisions, but follows its velocity and angular velocity. Move/Rotate drive it through those velocities so it pushes Dynamic bodies.", x, y, w, theme.textMuted, "small") + UI.px(6)
	end
	y = y + UI.px(4)
	local btnW = math.floor((w - space.sm) * 0.5)
	ui:button("Wake", x, y, btnW, size.controlSm, function()
		local ok, err = pcall(W.wakeBody, wid, bodyID)
		if not ok then app:addLog(tostring(err), theme.red) end
		app:refreshStats()
	end, { variant = "secondary", small = true, name = prefix .. "wake_body" })
	ui:button("Sleep", x + btnW + space.sm, y, btnW, size.controlSm, function()
		local ok, err = pcall(W.sleepBody, wid, bodyID)
		if not ok then app:addLog(tostring(err), theme.red) end
		app:refreshStats()
	end, { variant = "secondary", small = true, name = prefix .. "sleep_body" })
	y = y + size.controlSm + space.md
	y = section(ui, "FLAGS", x, y)
	local ccdOpts = nil
	local serializableOpts = nil
	if prefix ~= "" then
		ccdOpts = { name = prefix .. "body_ccd" }
		serializableOpts = { name = prefix .. "body_serializable" }
	end
	ui:toggle("CCD continuous collision", x, y, w, W.getBodyCCD(wid, bodyID), function() app:setFieldValue("body", bodyID, "ccd", tostring(not W.getBodyCCD(wid, bodyID))) end, ccdOpts)
	y = y + size.toggle + UI.px(2)
	ui:toggle("Serializable", x, y, w, W.getBodySerializable(wid, bodyID), function() app:setFieldValue("body", bodyID, "serializable", tostring(not W.getBodySerializable(wid, bodyID))) end, serializableOpts)
	y = y + size.toggle + space.md
	return y
end

local function drawJointInspector(app, id, x, y, w, labelW)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	if not W.hasJoint(wid, id) then app:select(nil, nil); return y end
	local jointType = W.getJointType(wid, id)
	local typeText = jointTypeLabel(T, jointType)
	local customName = app:getObjectName("joint", id)
	local heading = customName and (customName .. "  (#" .. tostring(id) .. ")") or t("Joint #%d", id)
	ui:print(ui:fitText(heading, "title", w - UI.px(92), true), x, y, theme.text, "title", true)
	local font = ui.fonts.small
	local bw = font:getWidth(typeText) + UI.px(16)
	badge(ui, typeText, theme.violetText, theme.violetBg, x + w - bw, y + UI.px(2))
	y = y + ui.fonts.title:getHeight() + space.md
	y = addField(ui, "joint_name", "Name", customName or "", x, y, w, labelW, function(text) app:setObjectName("joint", id, text) end)
	y = addField(ui, "joint_userdata", "Userdata", app:getObjectUserdataSource("joint", id) or "", x, y, w, labelW, function(text) app:setObjectUserdata("joint", id, text) end, { mono = true })
	y = y + space.xs
	y = section(ui, "CONNECTION", x, y)
	local function readOnly(label, value)
		ui:print(label, x, y, theme.textMuted, "small")
		ui:print(value, x + labelW, y, theme.text, "normal", true)
		y = y + size.field + UI.px(6)
	end
	local body1, body2 = W.getJointBodies(wid, id)
	readOnly("Body 1", body1 and body1 ~= 0 and ("B" .. tostring(body1)) or t("World"))
	readOnly("Body 2", body2 and body2 ~= 0 and ("B" .. tostring(body2)) or t("World"))
	local a1x, a1y = W.getJointAnchor1(wid, id)
	local a2x, a2y = W.getJointAnchor2(wid, id)
	readOnly("Anchor 1", fmt(a1x) .. ", " .. fmt(a1y))
	readOnly("Anchor 2", fmt(a2x) .. ", " .. fmt(a2y))
	y = y + space.xs
	ui:toggle("Collide connected bodies", x, y, w, W.getJointCollideConnected(wid, id), function()
		app:setFieldValue("joint", id, "collide", tostring(not W.getJointCollideConnected(wid, id)))
	end, { name = "joint_collide" })
	y = y + size.toggle + space.sm

	if jointType == T.Joint.Type.Distance then
		y = section(ui, "LIMITS", x, y)
		local minLength, maxLength = W.getDistanceJointLimits(wid, id)
		y = addField(ui, "joint_min_length", "Min length", fmt(minLength), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "min_length", text) end)
		y = addField(ui, "joint_max_length", "Max length", fmt(maxLength), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "max_length", text) end)
	elseif jointType == T.Joint.Type.Revolute then
		readOnly("Reference angle", fmt(W.getRevoluteJointReferenceAngle(wid, id)))
		readOnly("Current angle", fmt(W.getRevoluteJointAngle(wid, id)))
		y = section(ui, "LIMITS", x, y)
		ui:toggle("Limit enabled", x, y, w, W.getRevoluteJointLimitEnabled(wid, id), function()
			app:setFieldValue("joint", id, "limit_enabled", tostring(not W.getRevoluteJointLimitEnabled(wid, id)))
		end, { name = "joint_limit_enabled" })
		y = y + size.toggle + UI.px(4)
		local lower, upper = W.getRevoluteJointLimits(wid, id)
		y = addField(ui, "joint_lower_limit", "Lower limit", fmt(lower), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "lower_limit", text) end)
		y = addField(ui, "joint_upper_limit", "Upper limit", fmt(upper), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "upper_limit", text) end)
		y = section(ui, "MOTOR", x, y)
		ui:toggle("Motor enabled", x, y, w, W.getRevoluteJointMotorEnabled(wid, id), function()
			app:setFieldValue("joint", id, "motor_enabled", tostring(not W.getRevoluteJointMotorEnabled(wid, id)))
		end, { name = "joint_motor_enabled" })
		y = y + size.toggle + UI.px(4)
		local speed, maxValue = W.getRevoluteJointMotor(wid, id)
		y = addField(ui, "joint_motor_speed", "Motor speed", fmt(speed), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "motor_speed", text) end)
		y = addField(ui, "joint_max_motor", "Max torque", fmt(maxValue), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "max_motor", text) end)
	elseif jointType == T.Joint.Type.Prismatic then
		local axisX, axisY = W.getPrismaticJointAxis(wid, id)
		readOnly("Axis", fmt(axisX) .. ", " .. fmt(axisY))
		readOnly("Translation", fmt(W.getPrismaticJointTranslation(wid, id)))
		y = section(ui, "LIMITS", x, y)
		ui:toggle("Limit enabled", x, y, w, W.getPrismaticJointLimitEnabled(wid, id), function()
			app:setFieldValue("joint", id, "limit_enabled", tostring(not W.getPrismaticJointLimitEnabled(wid, id)))
		end, { name = "joint_limit_enabled" })
		y = y + size.toggle + UI.px(4)
		local lower, upper = W.getPrismaticJointLimits(wid, id)
		y = addField(ui, "joint_lower_limit", "Lower limit", fmt(lower), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "lower_limit", text) end)
		y = addField(ui, "joint_upper_limit", "Upper limit", fmt(upper), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "upper_limit", text) end)
		y = section(ui, "MOTOR", x, y)
		ui:toggle("Motor enabled", x, y, w, W.getPrismaticJointMotorEnabled(wid, id), function()
			app:setFieldValue("joint", id, "motor_enabled", tostring(not W.getPrismaticJointMotorEnabled(wid, id)))
		end, { name = "joint_motor_enabled" })
		y = y + size.toggle + UI.px(4)
		local speed, maxValue = W.getPrismaticJointMotor(wid, id)
		y = addField(ui, "joint_motor_speed", "Motor speed", fmt(speed), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "motor_speed", text) end)
		y = addField(ui, "joint_max_motor", "Max force", fmt(maxValue), x, y, w, labelW, function(text) app:setFieldValue("joint", id, "max_motor", text) end)
	elseif jointType == T.Joint.Type.Weld then
		y = ui:wrapText("A weld locks the relative position and angle of the two bodies.", x, y, w, theme.textSecondary, "small") + space.sm
	end
	y = y + space.sm
	ui:button("Delete Joint", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_joint" })
	y = y + size.controlSm
	local bodies = {}
	if body1 and body1 ~= 0 and W.hasBody(wid, body1) then bodies[#bodies + 1] = body1 end
	if body2 and body2 ~= 0 and W.hasBody(wid, body2) and body2 ~= body1 then bodies[#bodies + 1] = body2 end
	for i = 1, #bodies do
		local bodyID = bodies[i]
		y = y + space.sm
		y = divider(ui, x, y, w)
		y = boldHeading(ui, t("Body #%d  %s", bodyID, bodyTypeLabel(T, W.getBodyType(wid, bodyID))), x, y)
		y = drawBodyEditor(app, bodyID, x, y, w, labelW, "linked" .. i .. "_", true)
	end
	for i = 1, #bodies do
		y = divider(ui, x, y, w)
		y = drawBodySummary(app, bodies[i], x, y, w, labelW)
	end
	return y
end

local function drawInspector(app, layout, x, y, w)
	local ui, T, W, wid = app.ui, app.T, app.T.World, app.worldID
	local kind, id = app.selection.kind, app.selection.id
	local labelW = UI.px(104)
	local toolCol = math.floor((w - UI.px(8)) * 0.5)
	local function toolField(idName, label, value, fieldName, col)
		return ui:field(label, idName, fmt(value), x + col * (toolCol + UI.px(8)), y, toolCol, function(text) app:setForceSetting(fieldName, text) end)
	end
	local fs = app.forceSettings or {}
	if app.tool == "push" or app.tool == "torque" then
		y = bigSection(ui, "TOOL STRENGTH", x, y, w)
		if app.tool == "push" then
			local bottomLeft = toolField("tool_drag_spring", "Drag spring", fs.dragSpring, "dragSpring", 0)
			local bottomRight = toolField("tool_drag_damping", "Drag damping", fs.dragDamping, "dragDamping", 1)
			y = math.max(bottomLeft, bottomRight) + UI.px(4)
		else
			local bottomLeft = toolField("tool_torque_spring", "Spin spring", fs.torqueSpring, "torqueSpring", 0)
			local bottomRight = toolField("tool_torque_damping", "Spin damping", fs.torqueDamping, "torqueDamping", 1)
			y = math.max(bottomLeft, bottomRight) + UI.px(4)
		end
		ui:button("Reset tool defaults", x, y, w, size.controlSm, function() app:resetToolDefaults() end, { variant = "subtle", small = true, name = "tool_reset" })
		y = y + size.controlSm + UI.px(4) + space.sm
	end
	if not kind then
		local emptyBottom = ui:emptyState(
			"Nothing selected",
			"Select an object in the viewport or in the scene list to inspect and edit its properties.",
			x, y, w, nil
		)
		y = emptyBottom + space.lg
		y = section(ui, "QUICK TIPS", x, y)
		y = ui:wrapText("Move drags a body; Rotate turns it; Select only selects; Scale resizes colliders. Hold Shift while dragging to snap.", x, y, w, theme.textSecondary, "small")
		y = y + space.md
		y = section(ui, "SHORTCUTS", x, y)
		y = ui:wrapText("LMB select/drag  |  RMB/MMB pan  |  Wheel zoom", x, y, w, theme.textMuted, "small")
		y = ui:wrapText("Space run/pause  |  S step  |  R reload scene  |  Del delete", x, y, w, theme.textMuted, "small")
		y = ui:wrapText("M/E/V/X/P/H tools  |  F frame all  |  G grid  |  Esc deselect", x, y, w, theme.textMuted, "small")
		return y
	end
	if kind == "joint" then return drawJointInspector(app, id, x, y, w, labelW) end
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
		y = drawBodyEditor(app, id, x, y, w, labelW, "", true)
		if bodyType == T.Body.Type.Dynamic then
			y = bigSection(ui, "FORCES", x, y, w)
			y = addField(ui, "body_force_x", "Force X", fmt(app.forceSettings.pushX), x, y, w, labelW, function(text) app:setForceSetting("pushX", text) end)
			y = addField(ui, "body_force_y", "Force Y", fmt(app.forceSettings.pushY), x, y, w, labelW, function(text) app:setForceSetting("pushY", text) end)
			y = addField(ui, "body_torque", "Torque", fmt(app.forceSettings.torque), x, y, w, labelW, function(text) app:setForceSetting("torque", text) end)
			local fgap = UI.px(4)
			local fw = math.floor((w - fgap * 2) / 3)
			ui:button("Push right", x, y, fw, size.controlSm, function() app:startForceHold("push", "right") end, { variant = "secondary", small = true, name = "body_push_right", padX = 4 })
			ui:button("Push left", x + fw + fgap, y, fw, size.controlSm, function() app:startForceHold("push", "left") end, { variant = "secondary", small = true, name = "body_push_left", padX = 4 })
			ui:button("Push up", x + (fw + fgap) * 2, y, fw, size.controlSm, function() app:startForceHold("push", "up") end, { variant = "secondary", small = true, name = "body_push_up", padX = 4 })
			y = y + size.controlSm + UI.px(4)
			ui:button("Push down", x, y, fw, size.controlSm, function() app:startForceHold("push", "down") end, { variant = "secondary", small = true, name = "body_push_down", padX = 4 })
			ui:button("Spin", x + fw + fgap, y, fw, size.controlSm, function() app:startForceHold("torque", "ccw") end, { variant = "secondary", small = true, name = "body_spin", padX = 4 })
			ui:button("Spin CW", x + (fw + fgap) * 2, y, fw, size.controlSm, function() app:startForceHold("torque", "cw") end, { variant = "secondary", small = true, name = "body_spin_cw", padX = 4 })
			y = y + size.controlSm + UI.px(4)
			y = ui:wrapText("Hold a Push button while simulating, or use the arrow keys and [ ] for force and torque. The Drag tool pulls the grabbed body toward the cursor with spring and damping; the Torque tool spins it; the Scale tool resizes colliders; Select only selects.", x, y, w, theme.textMuted, "small") + space.md
		end
		y = bigSection(ui, "ACTIONS", x, y, w)
		y = addButton(ui, "Add Collider", x, y, w, size.controlSm, function() app:addColliderToSelectedBody() end, { variant = "secondary", small = true, name = "inspector_add_collider" })
		y = addButton(ui, "Add Trigger", x, y, w, size.controlSm, function() app:addTriggerToSelectedBody() end, { variant = "secondary", small = true, name = "inspector_add_trigger" })
		y = addButton(ui, "Clone Body", x, y, w, size.controlSm, function() app:cloneBody(id) end, { variant = "secondary", small = true, name = "clone_body" })
		ui:button("Delete Body", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_body" })
		y = y + size.controlSm + space.sm
		y = divider(ui, x, y, w)
		y = drawBodySummary(app, id, x, y, w, labelW)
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
		y = addField(ui, "collider_userdata", "Userdata", app:getObjectUserdataSource("collider", id) or "", x, y, w, labelW, function(text) app:setObjectUserdata("collider", id, text) end, { mono = true })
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
		local layerName = app:getObjectLayer("collider", id) or ""
		y = addField(ui, "collider_layer", "Layer", layerName, x, y, w, UI.px(86), function(text) app:setFieldValue("collider", id, "layer", text) end)
		y = drawMaskEditor(app, "collider", id, x, y, w)
		y = y + space.xs
		y = drawShapeSection(app, "collider", id, x, y, w)
		ui:toggle("Serializable", x, y + UI.px(2), w, W.getColliderSerializable(wid, id), function() app:setFieldValue("collider", id, "serializable", tostring(not W.getColliderSerializable(wid, id))) end)
		y = y + size.toggle + UI.px(6)
		y = y + space.sm
		ui:button("Delete Collider", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_collider" })
		y = y + size.controlSm
		if bodyID and bodyID ~= 0 and W.hasBody(wid, bodyID) then
			y = y + space.sm
			y = divider(ui, x, y, w)
			y = boldHeading(ui, t("Body #%d  %s", bodyID, bodyTypeLabel(T, W.getBodyType(wid, bodyID))), x, y)
			y = drawBodyEditor(app, bodyID, x, y, w, labelW, "linked_", true)
			y = y + space.sm
			y = divider(ui, x, y, w)
			y = drawBodySummary(app, bodyID, x, y, w, labelW)
		end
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
		y = addField(ui, "trigger_userdata", "Userdata", app:getObjectUserdataSource("trigger", id) or "", x, y, w, labelW, function(text) app:setObjectUserdata("trigger", id, text) end, { mono = true })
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
		local layerName = app:getObjectLayer("trigger", id) or ""
		y = addField(ui, "trigger_layer", "Layer", layerName, x, y, w, UI.px(86), function(text) app:setFieldValue("trigger", id, "layer", text) end)
		y = drawMaskEditor(app, "trigger", id, x, y, w)
		y = y + space.xs
		y = drawShapeSection(app, "trigger", id, x, y, w)
		ui:toggle("Serializable", x, y + UI.px(2), w, W.getTriggerSerializable(wid, id), function() app:setFieldValue("trigger", id, "serializable", tostring(not W.getTriggerSerializable(wid, id))) end)
		y = y + size.toggle + UI.px(6)
		y = y + space.sm
		ui:button("Delete Trigger", x, y, w, size.controlSm, function() app:deleteSelection() end, { variant = "danger", small = true, name = "delete_trigger" })
		y = y + size.controlSm
		if bodyID and bodyID ~= 0 and W.hasBody(wid, bodyID) then
			y = y + space.sm
			y = divider(ui, x, y, w)
			y = boldHeading(ui, t("Body #%d  %s", bodyID, bodyTypeLabel(T, W.getBodyType(wid, bodyID))), x, y)
			y = drawBodyEditor(app, bodyID, x, y, w, labelW, "linked_", true)
			y = y + space.sm
			y = divider(ui, x, y, w)
			y = drawBodySummary(app, bodyID, x, y, w, labelW)
		end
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
	y = bigSection(ui, "SOLVER", x, y, w)
	local gx, gy = W.getGravity(wid)
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_gx", "Gravity X", fmt(gx), "gx"), fieldDef("world_gy", "Gravity Y", fmt(gy), "gy"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_iterations", "Velocity iters", tostring(W.getVelocityIterations(wid)), "iterations"), fieldDef("world_subSteps", "Sub steps", tostring(W.getSubSteps(wid)), "subSteps"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_positionIterations", "Position iters", tostring(W.getPositionIterations(wid)), "positionIterations"), fieldDef("world_positionCorrection", "Position corr", fmt(W.getPositionCorrection(wid)), "positionCorrection"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_penetrationSlop", "Penetration slop", fmt(W.getPenetrationSlop(wid)), "penetrationSlop"), fieldDef("world_restitutionThreshold", "Restitution thr", fmt(W.getRestitutionThreshold(wid)), "restitutionThreshold"))
	ui:button("Reset solver defaults", x, y, w, size.controlSm, function() app:resetSolverDefaults() end, { variant = "subtle", small = true, name = "solver_reset" })
	y = y + size.controlSm + UI.px(4) + sectionGap
	y = bigSection(ui, "SCRIPTS", x, y, w)
	local mountedCount = 0
	if app.scriptMounts then for _ in pairs(app.scriptMounts) do mountedCount = mountedCount + 1 end end
	ui:button(mountedCount > 0 and t("Script editor (%d)", mountedCount) or "Script editor", x, y, w, size.controlSm, function() app:openScriptEditor() end, { variant = "secondary", small = true, name = "scripts_open", rawLabel = true, icon = "save", padX = 6 })
	y = y + size.controlSm + UI.px(6) + sectionGap
	y = bigSection(ui, "LAYERS", x, y, w)
	ui:button("Layers & collision matrix", x, y, w, size.controlSm, function() app:openLayerEditor() end, { variant = "secondary", small = true, name = "layers_open", icon = "world", padX = 6 })
	y = y + size.controlSm + UI.px(6) + sectionGap
	y = bigSection(ui, "FIXED TIMESTEP", x, y, w)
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
	y = bigSection(ui, "SLEEPING", x, y, w)
	ui:toggle("Sleeping enabled", x, y, w, W.getSleepingEnabled(wid), function() app:toggleSleeping() end)
	y = y + size.toggle + UI.px(4)
	local lin, ang, time = W.getSleepSettings(wid)
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_sleepLin", "Linear velocity", fmt(lin), "sleepLin"), fieldDef("world_sleepAngular", "Angular velocity", fmt(ang), "sleepAngular"))
	y = drawFieldPair(ui, x, y, w, gap, fieldDef("world_sleepTime", "Time threshold", fmt(time), "sleepTime"), nil)
	y = y + sectionGap
	y = bigSection(ui, "BOUNDARY", x, y, w)
	local inputs = app.boundaryInputs
	local boundaryCommit = function(component)
		return function(value) app:setBoundaryField(component, value) end
	end
	y = drawFieldPair(ui, x, y, w, gap, { id = "world_boundaryMinX", label = "Min X", text = inputs.minX, onCommit = boundaryCommit("minX") }, { id = "world_boundaryMinY", label = "Min Y", text = inputs.minY, onCommit = boundaryCommit("minY") })
	y = drawFieldPair(ui, x, y, w, gap, { id = "world_boundaryMaxX", label = "Max X", text = inputs.maxX, onCommit = boundaryCommit("maxX") }, { id = "world_boundaryMaxY", label = "Max Y", text = inputs.maxY, onCommit = boundaryCommit("maxY") })
	ui:button("Clear boundary", x, y, w, size.controlSm, function() app:clearBoundary() end, { variant = "subtle", small = true, name = "clear_boundary" })
	y = y + size.controlSm + UI.px(4) + sectionGap
	y = bigSection(ui, "BROADPHASE", x, y, w)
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
	y = bigSection(ui, "OVERLAYS", x, y, w)
	local toggles = {
		{ "grid", "Grid" }, { "aabb", "AABBs" },
		{ "contacts", "Contact points" }, { "normals", "Contact normals" },
		{ "featureIDs", "Feature IDs" }, { "triggers", "Triggers" },
		{ "sleep", "Sleep markers" }, { "ccd", "CCD sweeps" },
		{ "velocities", "Velocity arrows" }, { "materials", "Materials" },
		{ "joints", "Joints" },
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
	y = bigSection(ui, "EVENTS", x, y, w)
	local stayEnabled = false
	if app.getStayEventsWhileSleeping then stayEnabled = app:getStayEventsWhileSleeping() == true end
	ui:toggle("Stay events while sleeping", x, y, w, stayEnabled, function()
		app:setStayEventsWhileSleeping(not app:getStayEventsWhileSleeping())
	end, { name = "stay_events_sleeping" })
	y = y + size.toggle + space.sm
	y = ui:wrapText("By default collider stay and trigger stay callbacks only fire for pairs containing an awake Dynamic body. Enable this to keep emitting them while both bodies sleep. This flag is stored in world snapshots with World.setSleepingStayEvents and affects event callbacks only, not physics. Begin/end and bodyAwake/bodySleep events are always emitted; scripts can poll sleeping bodies manually in update().", x, y, w, theme.textMuted, "small") + space.md
	y = bigSection(ui, "PERFORMANCE", x, y, w)
	local jitAvailable = app.isJitAvailable and app:isJitAvailable() == true
	if jitAvailable then
		ui:toggle("JIT compiler", x, y, w, app:isJitEnabled(), function()
			app:setJitEnabled(not app:isJitEnabled())
		end, { name = "jit_toggle" })
		y = y + size.toggle + space.sm
		y = ui:wrapText(t("Turns LuaJIT compilation on or off immediately and flushes compiled traces. Disable it to compare interpreter performance or diagnose JIT-specific issues."), x, y, w, theme.textMuted, "small") + space.md
	else
		ui:print(t("JIT compiler is not available in this runtime."), x, y, w, theme.textMuted, "small")
		y = y + ui.fonts.small:getHeight() + UI.px(6)
	end
	ui:button("Open performance monitor", x, y, w, size.controlSm, function() app:openPerformanceMonitor() end, { variant = "secondary", small = true, name = "perf_open_debug", icon = "bolt" })
	y = y + size.controlSm + UI.px(6)
	local stats = app.stats
	local lineStep = ui.fonts.small:getHeight() + UI.px(4)
	ui:print(t("FPS %d   physics %.3f ms   last steps %d", stats.fps or 0, stats.physicsMs or 0, stats.lastSteps or 0), x, y, theme.text, "small", true)
	y = y + lineStep
	ui:print(t("Bodies %d   Colliders %d   Triggers %d   Joints %d", stats.bodyCount or 0, stats.colliderCount or 0, stats.triggerCount or 0, stats.jointCount or 0), x, y, theme.text, "small", true)
	y = y + lineStep
	ui:print(t("Contacts %d   Awake bodies %d", stats.contactCount or 0, stats.awakeCount or 0), x, y, theme.text, "small", true)
	y = y + lineStep + UI.px(4)
	y = bigSection(ui, "EVENT COUNTERS", x, y, w)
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
	y = addButton(ui, "Reset debug defaults", x, y, w, size.controlSm, function()
		app:resetDebugDefaults()
	end, { variant = "secondary", small = true, name = "debug_reset" })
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
	y = bigSection(ui, "SAVE DIRECTORY", x, y, w)
	local root = Savedir.getRoot() or love.filesystem.getSaveDirectory()
	y = addField(ui, "save_dir", "Folder", root, x, y, w, UI.px(66), function(text) app:setSaveDirectory(text) end)
	local gap = UI.px(6)
	local third = math.floor((w - gap * 2) / 3)
	ui:button("Browse", x, y, third, size.controlSm, function() app:browseSaveDirectory() end, { variant = "secondary", small = true, name = "save_dir_browse", icon = "folder", padX = 4 })
	ui:button("Apply", x + third + gap, y, third, size.controlSm, function()
		if app.ui.activeField then app.ui:commitField() end
	end, { variant = "secondary", small = true, name = "save_dir_apply", padX = 6 })
	ui:button("Reset", x + (third + gap) * 2, y, third, size.controlSm, function() app:resetSaveDirectory() end, { variant = "secondary", small = true, name = "save_dir_reset", padX = 6 })
	y = y + size.controlSm + UI.px(6)
	ui:button("Open save folder", x, y, w, size.controlSm, function() app:openSaveDirectory() end, { variant = "secondary", small = true, name = "open_save_dir", icon = "folder" })
	y = y + size.controlSm + UI.px(4)
	local writable = Savedir.isWritable()
	ui:print(t("Writable: %s", writable and t("yes") or t("no")), x, y, writable and theme.success or theme.danger, "small", true)
	y = y + ui.fonts.small:getHeight() + UI.px(2)
	y = ui:wrapText("Save slots and exported themes are written to the active folder. The folder is remembered in playground_settings.json. Use --save-dir=<path> at launch to override it for one session.", x, y, w, theme.textMuted, "small") + space.sm
	local warnings = Savedir.warnings or {}
	if #warnings > 0 then
		y = ui:wrapText(t("Storage warnings: %s", table.concat(warnings, "; ")), x, y, w, theme.warning, "small") + space.sm
	end

	y = bigSection(ui, "WORLD FLAGS", x, y, w)
	local flagGap = UI.px(8)
	local colW = math.floor((w - flagGap) * 0.5)
	local flags = { { "world", "World settings" }, { "bodies", "Bodies" }, { "colliders", "Colliders" }, { "triggers", "Triggers" }, { "joints", "Joints" } }
	for i = 1, #flags do
		local item = flags[i]
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local bx = x + col * (colW + flagGap)
		local by = y + row * (size.toggle + UI.px(2))
		ui:toggle(item[2], bx, by, colW, app.saveFlags[item[1]], function() app.saveFlags[item[1]] = not app.saveFlags[item[1]] end, { small = true })
	end
	y = y + math.ceil(#flags / 2) * (size.toggle + UI.px(2)) + UI.px(2)

	y = bigSection(ui, "SNAPSHOT SLOTS", x, y, w)
	local anySaved = false
	for slot = 1, 3 do
		local exists = app:hasSlot(slot)
		if exists then anySaved = true end
		local labelW = UI.px(86)
		local btnGap = UI.px(4)
		local btnW = math.floor((w - labelW - btnGap * 2) / 3)
		local statusLabel = t("Slot %d", slot) .. " " .. (exists and t("saved") or t("empty"))
		ui:print(ui:fitText(statusLabel, "small", labelW - UI.px(4), true), x, y + math.floor((size.controlSm - ui.fonts.small:getHeight()) * 0.5), exists and theme.success or theme.textMuted, "small", true)
		ui:button("Save", x + labelW, y, btnW, size.controlSm, function() app:saveSlot(slot) end, { variant = "secondary", small = true, name = "save_slot_" .. slot, padX = 4 })
		ui:button("Load", x + labelW + btnW + btnGap, y, btnW, size.controlSm, function() app:loadSlot(slot) end, { variant = "secondary", small = true, disabled = not exists, name = "load_slot_" .. slot, padX = 4 })
		local confirming = app.pendingDeleteSlot == slot
		ui:button(confirming and t("Confirm") or t("Delete"), x + labelW + (btnW + btnGap) * 2, y, btnW, size.controlSm, function() app:requestDeleteSlot(slot) end, {
			variant = "danger", small = true, disabled = not exists, name = "delete_slot_" .. slot, rawLabel = true, padX = 4,
		})
		y = y + size.controlSm + UI.px(6)
	end
	local deleteAllLabel = app.pendingDeleteAll and t("Confirm: delete all saves") or t("Delete all saves")
	ui:button(deleteAllLabel, x, y, w, size.controlSm, function() app:requestDeleteAllSlots() end, {
		variant = "danger", small = true, disabled = not anySaved, name = "delete_all_slots", rawLabel = true,
	})
	y = y + size.controlSm + UI.px(6)
	ui:print(t("Current flags: %d", app:getSaveFlags()), x, y, theme.textMuted, "small", true)
	y = y + ui.fonts.small:getHeight() + space.sm

	y = bigSection(ui, "REGISTRIES", x, y, w)
	local defaultMaterial = T.Material.getDefaultMaterial()
	ui:print(ui:fitText(t("Materials: %d (default: %s)", T.Material.count(), defaultMaterial and defaultMaterial.name or t("(none)")), "small", w, true), x, y, theme.text, "small", true)
	y = y + ui.fonts.small:getHeight() + UI.px(2)
	local layerNames = T.Layer.getNames()
	y = ui:wrapText(t("Layers: %s", #layerNames > 0 and table.concat(layerNames, ", ") or t("(none)")), x, y, w, theme.textSecondary, "small")
	local shapeNames = app.predefinedShapeNames or {}
	y = ui:wrapText(t("Predefined shapes: %s", #shapeNames > 0 and table.concat(shapeNames, ", ") or t("(none)")), x, y, w, theme.textSecondary, "small")
	y = y + UI.px(2)

	y = bigSection(ui, "PROFILE", x, y, w)
	ui:toggle("Profile autosave", x, y, w, app.profileEnabled ~= false, function()
		app:setProfileEnabled(not app.profileEnabled)
	end, { name = "profile_enabled" })
	y = y + size.toggle + UI.px(4)
	local profileGap = UI.px(4)
	local profileW = math.floor((w - profileGap * 2) / 3)
	ui:button("Save", x, y, profileW, size.controlSm, function() app:saveProfile(true) end, { variant = "secondary", small = true, name = "profile_save", padX = 4 })
	ui:button("Load", x + profileW + profileGap, y, profileW, size.controlSm, function() app:loadProfile() end, { variant = "secondary", small = true, name = "profile_load", padX = 4 })
	ui:button("Clear", x + (profileW + profileGap) * 2, y, w - (profileW + profileGap) * 2, size.controlSm, function() app:clearProfile() end, { variant = "danger", small = true, name = "profile_clear", padX = 4 })
	y = y + size.controlSm + UI.px(4)
	y = ui:wrapText(t("Profile: %s. Saves debug overlays, active tool, worlds, speed, tool strength, theme font and interface selections. Autosaves every 60 seconds and on exit.", Profile.getPath()), x, y, w, theme.textMuted, "small") + space.sm

	y = bigSection(ui, "FILES", x, y, w)
	y = ui:wrapText("Each slot writes world settings, entities and material/shape/layer registries into the active save folder. Loading restores the registries and selected world sections.", x, y, w, theme.textMuted, "small")
	y = ui:wrapText(t("Save directory: %s", tostring(root)), x, y, w, theme.textSecondary, "small")
	y = y + space.sm
	return y
end

local function drawThemeTab(app, layout, x, y, w)
	local ui = app.ui
	local draft = app.themeDraft
	y = bigSection(ui, "THEMES", x, y, w)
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
	y = ui:wrapText("Changes preview live. Export writes theme/<id>.json in the active save folder.", x, y, w, theme.textMuted, "small") + space.xs
	local gap = UI.px(6)
	local half = math.floor((w - gap) * 0.5)
	ui:button("Export theme", x, y, half, size.controlSm, function() app:exportTheme() end, { variant = "secondary", small = true, name = "theme_export", icon = "save", padX = 6 })
	ui:button("Reset changes", x + half + gap, y, half, size.controlSm, function() app:resetThemeDraft() end, { variant = "ghost", small = true, name = "theme_reset", icon = "reset", padX = 6 })
	y = y + size.controlSm + space.md

	y = bigSection(ui, "TYPOGRAPHY", x, y, w)
	local typography = draft.typography or Theme.defaultTypography()
	for i = 1, #Fonts.list do
		local entry = Fonts.list[i]
		ui:button(Fonts.displayName(entry.file), x, y, w, size.controlSm, function() app:selectThemeFont(entry.file) end, {
			variant = "list", active = typography.font == entry.file, small = true, name = "theme_font_" .. entry.file, rawLabel = true, padX = 8,
		})
		y = y + size.controlSm + UI.px(2)
	end
	y = y + space.xs
	ui:button("Rescan fonts", x, y, w, size.controlSm, function() app:rescanFonts() end, { variant = "secondary", small = true, name = "theme_font_rescan", icon = "reset", padX = 6 })
	y = y + size.controlSm + UI.px(6)
	y = addField(ui, "theme_font_scale", "Font scale", fmt(typography.fontScale or 1), x, y, w, UI.px(110), function(text) app:setThemeMetric("fontScale", text) end)
	y = addField(ui, "theme_ui_scale", "Theme UI scale", fmt(typography.uiScale or 1), x, y, w, UI.px(110), function(text) app:setThemeMetric("uiScale", text) end)
	y = ui:wrapText(t("Font scale %.2f-%.2f, theme UI scale %.2f-%.2f. Fonts are scanned from fonts/.", Theme.FONT_SCALE_MIN, Theme.FONT_SCALE_MAX, Theme.UI_SCALE_MIN, Theme.UI_SCALE_MAX), x, y, w, theme.textMuted, "small") + space.sm

	y = bigSection(ui, "INTERFACE SCALE", x, y, w)
	y = addField(ui, "global_ui_scale", "UI scale", fmt(Savedir.getUIScale()), x, y, w, UI.px(110), function(text) app:setGlobalUIScale(text) end)
	ui:button("Reset UI scale", x, y, w, size.controlSm, function() app:resetGlobalUIScale() end, { variant = "secondary", small = true, name = "global_ui_scale_reset", padX = 6 })
	y = y + size.controlSm + UI.px(6)
	y = ui:wrapText(t("Overall interface scale %.2f-%.2f is saved in playground_settings.json and multiplies the theme scale.", Savedir.MIN_UI_SCALE, Savedir.MAX_UI_SCALE), x, y, w, theme.textMuted, "small") + space.md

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
	end, { variant = "tab", active = app.rightTab == tab[1], name = "tab_" .. tab[1], padX = 2, small = true })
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
	drawScrollbar(ui, right.x + right.w - size.scrollbar - UI.px(5), clipY + UI.px(4), size.scrollbar, viewH - UI.px(8), app.rightScroll, app.rightScrollMax, { target = "right", name = "scroll_right", app = app })
end

local function drawLayerEditor(app)
	local ui = app.ui
	local width, height = love.graphics.getDimensions()
	ui:rect(0, 0, width, height, 0, { 0, 0, 0, 0.45 })
	ui:addHit(0, 0, width, height, function() end, { name = "layer_backdrop" })
	local panelW = math.min(width - UI.px(40), UI.px(780))
	local panelH = math.min(height - UI.px(40), UI.px(650))
	local panelX = math.floor((width - panelW) * 0.5)
	local panelY = math.floor((height - panelH) * 0.5)
	ui:rect(panelX, panelY, panelW, panelH, radius.lg, theme.surface)
	ui:strokeRect(panelX, panelY, panelW, panelH, radius.lg, theme.borderStrong, tokens.borderWidth)
	local pad = space.lg
	local x = panelX + pad
	local y = panelY + pad
	local w = panelW - pad * 2
	local closeW = UI.px(62)
	ui:print(t("Layers & collision matrix"), x, y, theme.text, "title")
	ui:button("Close", panelX + panelW - pad - closeW, y - UI.px(4), closeW, size.controlSm, function() app:closeLayerEditor() end, { variant = "secondary", small = true, name = "layer_close", padX = 6 })
	y = y + ui.fonts.title:getHeight() + space.sm
	y = ui:wrapText("Each layer's default mask collides only with enabled columns. Toggling a cell updates both directions and refreshes objects whose mask still matches the layer default.", x, y, w, theme.textMuted, "small") + space.sm

	local names = Layers.getNames()
	local addW = UI.px(110)
	ui:fieldRow("Layer name", "layer_new_name", app.layerInput or "", x, y, w - addW - UI.px(6), UI.px(96), function(text) app:setLayerInput(text) end)
	ui:button("Add layer", x + w - addW, y, addW, size.field, function()
		if app:addCustomLayer(app.layerInput or "") then app.layerInput = "" end
	end, { variant = "secondary", small = true, name = "layer_add", padX = 4 })
	y = y + size.field + UI.px(6)
	local gap = UI.px(6)
	local half = math.floor((w - gap) * 0.5)
	ui:button("Apply matrix to all", x, y, half, size.controlSm, function() app:applyLayerMatrixAll() end, { variant = "secondary", small = true, name = "layer_apply", padX = 4 })
	ui:button("Reset matrix", x + half + gap, y, half, size.controlSm, function() app:resetLayerMatrix() end, { variant = "secondary", small = true, name = "layer_reset", padX = 4 })
	y = y + size.controlSm + UI.px(6)

	local clipY = y
	local viewH = panelY + panelH - pad - clipY
	ui:pushClip(x, clipY, w, viewH)
	local scroll = app.layerEditorScroll or 0
	local rowH = UI.px(24)
	local headerH = UI.px(30)
	local labelW = math.min(UI.px(150), math.floor(w * 0.26))
	local matrixW = math.max(UI.px(20), w - labelW)
	local cellW = math.floor(matrixW / math.max(1, #names))
	local drawY = clipY - scroll + UI.px(4)
	local maxColsShown = false
	for i = 1, #names do
		if cellW < UI.px(18) then maxColsShown = true end
		local cellX = x + labelW + (i - 1) * cellW
		ui:button(ui:fitText(names[i], "small", cellW - UI.px(2), true), cellX, drawY + UI.px(2), cellW - UI.px(2), headerH - UI.px(4), function() end, { variant = "ghost", small = true, name = "layer_col_" .. i, rawLabel = true, padX = 2 })
	end
	drawY = drawY + headerH
	for i = 1, #names do
		local a = names[i]
		ui:print(ui:fitText(a, "small", labelW - UI.px(6), true), x, drawY + math.floor((rowH - ui.fonts.small:getHeight()) * 0.5), theme.text, "small", true)
		for j = 1, #names do
			local b = names[j]
			local enabled = Layers.collides(a, b)
			local cellX = x + labelW + (j - 1) * cellW
			ui:button(enabled and "✓" or "·", cellX, drawY + UI.px(1), cellW - UI.px(2), rowH - UI.px(2), function() app:toggleLayerMatrix(a, b) end, {
				variant = "list", active = enabled, small = true, name = "layer_cell_" .. i .. "_" .. j, rawLabel = true, padX = 2,
			})
		end
		drawY = drawY + rowH
	end
	ui:popClip()
	local contentH = headerH + #names * rowH + UI.px(4)
	app.layerEditorScrollMax = math.max(0, contentH - viewH)
	if app.layerEditorScroll > app.layerEditorScrollMax then app.layerEditorScroll = app.layerEditorScrollMax end
	drawScrollbar(ui, x + w - UI.px(8), clipY + UI.px(4), UI.px(6), viewH - UI.px(8), app.layerEditorScroll or 0, app.layerEditorScrollMax, { target = "layerEditor", name = "layer_scrollbar", app = app })
	if maxColsShown then
		-- Still usable: cells remain clickable; layer names can be shortened for many layers.
	end
end

local function drawScriptEditor(app)
	local ui = app.ui
	local ed = app.scriptEditor
	local width, height = love.graphics.getDimensions()
	ui:rect(0, 0, width, height, 0, { 0, 0, 0, 0.48 })
	ui:addHit(0, 0, width, height, function() end, { name = "script_backdrop" })
	local panelW = math.min(width - UI.px(40), UI.px(1120))
	local panelH = math.min(height - UI.px(40), UI.px(720))
	local panelX = math.floor((width - panelW) * 0.5)
	local panelY = math.floor((height - panelH) * 0.5)
	ui:rect(panelX, panelY, panelW, panelH, radius.lg, theme.surface)
	ui:strokeRect(panelX, panelY, panelW, panelH, radius.lg, theme.borderStrong, tokens.borderWidth)
	local pad = space.lg
	local x = panelX + pad
	local y = panelY + pad
	local w = panelW - pad * 2

	ui:print(t("Script editor"), x, y, theme.text, "title")
	local closeW = UI.px(62)
	local closeX = panelX + panelW - pad - closeW
	ui:button("Close", closeX, y - UI.px(4), closeW, size.controlSm, function() app:closeScriptEditor() end, { variant = "secondary", small = true, name = "script_close", padX = 6 })
	y = y + ui.fonts.title:getHeight() + space.sm

	local function toolbar(buttons)
		local cx = x
		for _, def in ipairs(buttons) do
			local opts = { variant = def.variant or "secondary", small = true, name = def.name, padX = 5, icon = def.icon }
			local bw = ui:buttonWidth(def.label, opts)
			if cx + bw > x + w then cx = x; y = y + size.controlSm + UI.px(4) end
			ui:button(def.label, cx, y, bw, size.controlSm, def.callback, opts)
			cx = cx + bw + UI.px(4)
		end
		y = y + size.controlSm + space.sm
	end
	toolbar({
		{ label = "Save", name = "script_save", variant = "primary", icon = "save", callback = function() app:saveScript() end },
		{ label = "Mount", name = "script_mount", icon = "play", callback = function() app:saveAndMountScript() end },
		{ label = "Reload", name = "script_reload", icon = "reset", callback = function() app:reloadScript(ed.name) end },
		{ label = "Unload", name = "script_unmount", callback = function() app:unmountScript(ed.name) end },
		{ label = "Delete", name = "script_delete", variant = "danger", callback = function() app:deleteScriptFile() end },
		{ label = "New script", name = "script_new", icon = "plus", callback = function() app:newScript() end },
		{ label = "Open scripts folder", name = "script_open_folder", icon = "folder", callback = function()
			local ok, err = Scripts.openDirectory()
			app:addLog(ok and I18n.t("Opened scripts directory.") or I18n.t("Could not open scripts directory: %s", tostring(err)), ok and theme.muted or theme.red)
		end },
	})

	local listW = math.min(UI.px(190), math.floor(w * 0.24))
	local colGap = space.md
	local rightX = x + listW + colGap
	local rightW = w - listW - colGap
	local footerH = UI.px(54)
	local bodyBottom = panelY + panelH - pad - footerH
	local bodyH = math.max(size.field, bodyBottom - y)

	-- Script list column
	ui:print(t("SCRIPTS"), x, y, theme.textMuted, "small")
	local listTop = y + ui.fonts.small:getHeight() + UI.px(4)
	local scripts = app.scripts or {}
	ui:pushClip(x, listTop, listW, math.max(0, bodyBottom - listTop))
	local ly = listTop
	for _, rec in ipairs(scripts) do
		local mounted = app:scriptMounted(rec.name)
		local label = rec.name .. (mounted and ("  [" .. I18n.t("mounted") .. "]") or "")
		ui:button(label, x, ly, listW, size.listRow, function()
			if ed.dirty and ed.name ~= rec.name then
				app:addLog(I18n.t("Save or reload the current script before switching."), theme.yellow)
				return
			end
			app:openScriptEditor(rec.name)
		end, { variant = "list", active = ed.name == rec.name, small = true, name = "script_file_" .. rec.name, rawLabel = true })
		ly = ly + size.listRow + UI.px(2)
	end
	ui:popClip()

	-- Name field and code area
	local fieldLabelW = UI.px(58)
	ui:fieldRow("Name", "script_editor_name", ed.name or "", rightX, y, rightW, fieldLabelW, function(text) app:setScriptEditorName(text) end, { mono = true })
	local codeTop = y + size.field + UI.px(5)
	local codeH = math.max(UI.px(30), bodyBottom - codeTop)
	ui:rect(rightX, codeTop, rightW, codeH, radius.md, theme.surfaceSunken)
	ui:strokeRect(rightX, codeTop, rightW, codeH, radius.md, theme.borderStrong, tokens.borderWidth)
	local font = ui.fonts.mono
	local lineH = font:getHeight() + UI.px(2)
	local padX = UI.px(8)
	local padY = UI.px(6)
	local lineNumW = font:getWidth("0000") + UI.px(10)
	local codeX = rightX + padX + lineNumW
	local codeY = codeTop + padY
	local codeW = rightW - padX * 2 - lineNumW
	local rows = math.max(1, math.floor((codeH - padY * 2) / lineH))
	local lines = ed.lines
	local maxScroll = math.max(0, #lines - rows)
	ed.scroll = math.max(0, math.min(ed.scroll or 0, maxScroll))
	app.scriptEditorScrollMax = maxScroll
	ed.rect = { x = rightX, y = codeTop, w = rightW, h = codeH, codeX = codeX, codeY = codeY, codeW = codeW, codeH = codeH - padY * 2, lineH = lineH, rows = rows }
	local selAR, selAC, selCR, selCC = app:scriptSelectionRange()
	ui:pushClip(rightX, codeTop, rightW, codeH)
	for row = ed.scroll + 1, math.min(#lines, ed.scroll + rows) do
		local line = lines[row]
		local display = line:gsub("\t", "  ")
		local rowY = codeY + (row - 1 - ed.scroll) * lineH
		ui:print(string.format("%4d", row), rightX + padX, rowY, theme.textMuted, "mono", true)
		if selAR and row >= selAR and row <= selCR then
			local startCol = row == selAR and selAC or 1
			local endCol = row == selCR and selCC or (#line + 2)
			if endCol > startCol then
				local sx = codeX + font:getWidth(display:sub(1, math.max(0, startCol - 1)))
				local ex = codeX + font:getWidth(display:sub(1, math.max(0, endCol - 1)))
				ui:rect(sx, rowY, math.max(2, ex - sx), lineH, 0, theme.actionSubtle)
			end
		end
		ui:print(display, codeX, rowY, theme.text, "mono", true)
		if row == ed.cursorRow and ed.focus == "code" and not (ui.activeField) then
			local caretX = codeX + font:getWidth(display:sub(1, math.max(0, ed.cursorCol - 1)))
			ui:rect(caretX, rowY, math.max(1, UI.px(1)), lineH - UI.px(1), 0, theme.action)
		end
	end
	ui:popClip()
	if maxScroll > 0 then
		local sbW = UI.px(5)
		local trackH = codeH - padY * 2
		drawScrollbar(ui, rightX + rightW - sbW - UI.px(3), codeTop + padY, sbW, trackH, ed.scroll or 0, maxScroll, { target = "scriptEditor", name = "script_scrollbar", app = app })
	end

	-- Footer: status and guidance
	local statusY = panelY + panelH - pad - footerH + UI.px(2)
	local dirtyMark = ed.dirty and " *" or ""
	local runtime = app.session and app.session.scriptRuntimes and app.session.scriptRuntimes[ed.name]
	local mountText = runtime and (runtime.disabled and I18n.t("script stopped after an error") or I18n.t("mounted")) or I18n.t("not mounted")
	if runtime and (runtime.droppedLogs or 0) > 0 then
		mountText = mountText .. " · " .. I18n.t("%d log messages skipped", runtime.droppedLogs)
	end
	local status = I18n.t("Script %s%s  |  %s", ed.name or "", dirtyMark, mountText)
	ui:print(ui:fitText(status, "small", w, true), x, statusY, ed.dirty and theme.warning or theme.textSecondary, "small", true)
	if runtime and runtime.disabled and runtime.lastError then
		ui:print(ui:fitText(I18n.t("Error: %s", runtime.lastError), "small", w, true), x, statusY + ui.fonts.small:getHeight(), theme.red, "small", true)
	elseif ed.status and ed.status ~= "" then
		ui:print(ui:fitText(ed.status, "small", w, true), x, statusY + ui.fonts.small:getHeight(), theme.textMuted, "small", true)
	else
		ui:print(t("Sandbox: call world.* and draw.* only; never modify engine module variables. Ctrl+S save | Ctrl+Z/Y undo/redo | Tab indent | Use an external editor such as VS Code for larger scripts."), x, statusY + ui.fonts.small:getHeight(), theme.textMuted, "small", true)
	end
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
	if app.layerEditorOpen then drawLayerEditor(app) end
	if app.scriptEditorOpen then drawScriptEditor(app) end
	app.ui:setColor(theme.text)
	app.ui:updateCursor()
end

return Panels
