-- Design tokens and immediate-mode UI helpers for the LOVE Physics Playground.
-- All metrics are authored in logical pixels and converted to physical pixels by
-- the active DPI scale so text and vector shapes stay pixel-sharp at 100%-400%,
-- while hit rectangles and LOVE input coordinates remain in physical pixels.
local DPI = require("dpi")
local Icons = require("icons")
local I18n = require("i18n")
local Utf8 = require("utf8util")
local Fonts = require("fonts")
local function tr(text)
	if type(text) == "string" then return I18n.t(text) end
	return tostring(text)
end

local UI = {}
UI.__index = UI
UI.scale = DPI.scale
UI.globalScale = 1
UI.themeUiScale = 1
UI.fontScale = 1
UI.fontFile = Fonts.defaultFile
UI.fontCache = {}
UI.fontWarnings = {}

function UI.px(value)
	return math.floor(value * UI.scale + 0.5)
end

local function px(value)
	return UI.px(value)
end

-- Palette ramps generated with refactoring-ui's generate_palette.py (base colors
-- primary #2563eb, danger #dc2626, success #16a34a, warning #d97706, violet #7c3aed
-- and a cool neutral grey).
local function hex(value)
	local r = tonumber(value:sub(2, 3), 16) / 255
	local g = tonumber(value:sub(4, 5), 16) / 255
	local b = tonumber(value:sub(6, 7), 16) / 255
	return { r, g, b, 1 }
end

local function ramp(names, values)
	local out = {}
	for i = 1, #names do out[tonumber(names[i]) or names[i]] = hex(values[i]) end
	return out
end

local palette = {
	neutral = ramp({ "50", "100", "200", "300", "400", "500", "600", "700", "800", "900" }, {
		"#fafdff", "#f6fbfd", "#d3dee4", "#b1c0c8", "#919eac", "#707a8f", "#5c6479", "#494e62", "#35394c", "#222435",
	}),
	primary = ramp({ "50", "100", "200", "300", "400", "500", "600", "700", "800", "900" }, {
		"#f6fcff", "#ebf8ff", "#b4e5ff", "#7ecfff", "#4b9efb", "#2563eb", "#1246d5", "#052cb8", "#001994", "#000d6b",
	}),
	danger = ramp({ "50", "100", "200", "300", "400", "500", "600", "700" }, {
		"#fff9f6", "#fff1eb", "#ffcbb1", "#ffa477", "#ef724d", "#dc2626", "#c41818", "#aa0d0d",
	}),
	success = ramp({ "50", "100", "200", "300", "400", "500", "600", "700", "800" }, {
		"#f6fffc", "#ebfff9", "#9effe2", "#64edbf", "#32d385", "#16a34a", "#10963c", "#0a882f", "#047b22",
	}),
	warning = ramp({ "50", "100", "200", "300", "400", "500", "600", "700", "800" }, {
		"#fffef6", "#fffceb", "#fff3a8", "#ffd965", "#faaf28", "#d97706", "#c25a00", "#a54100", "#882c00",
	}),
	violet = ramp({ "50", "100", "200", "300", "400", "500", "600", "700" }, {
		"#fcf6ff", "#f9ebff", "#eabaff", "#d689ff", "#ae5cfc", "#7c3aed", "#581ddb", "#390ebb",
	}),
}

local function withAlpha(color, alpha)
	return { color[1], color[2], color[3], alpha }
end

-- Semantic token layer: components reference roles, never raw palette entries.
local colors = {
	canvas = palette.neutral[100],
	surface = hex("#ffffff"),
	surfaceSubtle = palette.neutral[50],
	surfaceSunken = palette.neutral[100],
	surfaceHover = palette.neutral[100],
	surfacePressed = palette.neutral[200],
	border = palette.neutral[200],
	borderStrong = palette.neutral[300],
	text = palette.neutral[900],
	textSecondary = palette.neutral[700],
	textMuted = palette.neutral[600],
	textDisabled = palette.neutral[600],
	textInverse = hex("#ffffff"),
	action = palette.primary[600],
	actionHover = palette.primary[700],
	actionPressed = palette.primary[800],
	actionSubtle = palette.primary[100],
	actionSubtleHover = palette.primary[200],
	actionText = palette.primary[700],
	focusRing = palette.primary[500],
	borderFocus = palette.primary[600],
	success = palette.success[800],
	successBg = palette.success[50],
	successBorder = palette.success[300],
	warning = palette.warning[700],
	warningBg = palette.warning[100],
	warningBorder = palette.warning[300],
	danger = palette.danger[600],
	dangerPressed = palette.danger[700],
	dangerText = palette.danger[700],
	dangerBg = palette.danger[50],
	dangerSoft = palette.danger[100],
	dangerBorder = palette.danger[300],
	violet = palette.violet[600],
	violetText = palette.violet[700],
	violetBg = palette.violet[100],
	disabledBg = palette.neutral[100],
	disabledBorder = palette.neutral[200],
	white = hex("#ffffff"),
	black = hex("#000000"),
}

-- Backward-compatible aliases used by the editor and event log.
colors.bg = colors.canvas
colors.panel = colors.surface
colors.panelAlt = colors.surfaceSunken
colors.toolbar = colors.surface
colors.borderBright = colors.borderStrong
colors.button = colors.surface
colors.buttonHover = colors.surfaceHover
colors.buttonActive = colors.action
colors.buttonDanger = colors.danger
colors.buttonGreen = colors.action
colors.buttonOrange = colors.warning
colors.muted = colors.textMuted
colors.dim = colors.textMuted
colors.accent = colors.actionText
colors.green = colors.success
colors.yellow = colors.warning
colors.red = colors.danger
colors.magenta = colors.violet
colors.field = colors.surfaceSubtle
colors.fieldActive = colors.surface
colors.logBackground = colors.surfaceSubtle

local viewport = {
	background = hex("#f3f8fb"),
	grid = hex("#d9e5ed"),
	axis = hex("#b7c8d4"),
	static = palette.neutral[700],
	kinematic = palette.warning[700],
	dynamic = palette.primary[600],
	sleeping = palette.neutral[500],
	trigger = palette.violet[600],
	triggerActive = palette.violet[700],
	selection = palette.primary[800],
	selectionHalo = palette.primary[500],
	selectionFill = palette.primary[100],
	overlap = palette.danger[600],
	boundary = palette.danger[600],
	contactActive = palette.primary[700],
	contactIdle = palette.neutral[500],
	normal = palette.success[800],
	aabb = palette.primary[500],
	triggerAabb = palette.violet[500],
	handleFill = hex("#ffffff"),
	handleBorder = palette.primary[700],
	hudSurface = hex("#ffffff"),
	hudBorder = palette.neutral[200],
	hudText = palette.neutral[900],
	hudSecondary = palette.neutral[700],
	hudMuted = palette.neutral[600],
	helpSurface = hex("#ffffff"),
	helpText = palette.neutral[600],
	shadow = hex("#0b1b33"),
}
colors.viewport = viewport
UI.theme = colors

function UI.applyTheme(data)
	UI.themeRevision = (UI.themeRevision or 0) + 1
	for _, key in ipairs({"canvas","surface","surfaceSubtle","surfaceSunken","surfaceHover","surfacePressed",
		"border","borderStrong","text","textSecondary","textMuted","textDisabled","textInverse",
		"action","actionHover","actionPressed","actionSubtle","actionSubtleHover","actionText",
		"focusRing","borderFocus","success","successBg","successBorder","warning","warningBg","warningBorder",
		"danger","dangerPressed","dangerText","dangerBg","dangerSoft","dangerBorder","violet","violetText","violetBg",
		"disabledBg","disabledBorder","white","black"}) do
		local value = data.colors[key]
		if value then colors[key] = hex(value) end
	end
	for _, key in ipairs({"background","grid","axis","static","kinematic","dynamic","sleeping",
		"trigger","triggerActive","selection","selectionHalo","selectionFill","overlap","boundary",
		"contactActive","contactIdle","normal","aabb","triggerAabb","handleFill","handleBorder",
		"hudSurface","hudBorder","hudText","hudSecondary","hudMuted","helpSurface","helpText","shadow"}) do
		local value = data.viewport[key]
		if value then viewport[key] = hex(value) end
	end
	colors.bg = colors.canvas
	colors.panel = colors.surface
	colors.panelAlt = colors.surfaceSunken
	colors.toolbar = colors.surface
	colors.borderBright = colors.borderStrong
	colors.button = colors.surface
	colors.buttonHover = colors.surfaceHover
	colors.buttonActive = colors.action
	colors.buttonDanger = colors.danger
	colors.buttonGreen = colors.action
	colors.buttonOrange = colors.warning
	colors.muted = colors.textMuted
	colors.dim = colors.textMuted
	colors.accent = colors.actionText
	colors.green = colors.success
	colors.yellow = colors.warning
	colors.red = colors.danger
	colors.magenta = colors.violet
	colors.field = colors.surfaceSubtle
	colors.fieldActive = colors.surface
	colors.logBackground = colors.surfaceSubtle
	colors.viewport = viewport

	local typography = type(data.typography) == "table" and data.typography or {}
	UI.setTypography(typography)
end

local space = {}
local size = {}
local radius = {}
local fontLogical = { small = 13, normal = 16, subtitle = 18, title = 20, heading = 22, mono = 13 }
local fontPx = {}
local shadow = {}
local tokens = {
	palette = palette,
	colors = colors,
	viewport = viewport,
	fontLogical = fontLogical,
	fontPx = fontPx,
	space = space,
	size = size,
	radius = radius,
	borderWidth = 1,
	focusWidth = 2,
	shadow = shadow,
}
UI.tokens = tokens

local BASE_SPACE = { none = 0, xxs = 2, xs = 4, sm = 8, md = 12, lg = 16, xl = 24, xxl = 32 }
local BASE_SIZE = {
	controlSm = 30, controlMd = 34, controlLg = 38, field = 30,
	toggle = 28, toggleSwitchW = 36, toggleSwitchH = 19, toggleKnob = 15,
	tab = 36, listRow = 30, scrollbar = 6, buttonPadX = 12, buttonPadXSmall = 8,
	fieldPadX = 8, panelPad = 16, compactPad = 12, sectionGap = 20, lineH = 20, handle = 7,
}
local BASE_RADIUS = { sm = 4, md = 6, lg = 10, pill = 999 }
local BASE_SHADOW = {
	sm = { { y = 1, grow = 1, alpha = 0.06 }, { y = 2, grow = 3, alpha = 0.04 } },
	md = { { y = 2, grow = 2, alpha = 0.07 }, { y = 6, grow = 8, alpha = 0.05 } },
}

local function replaceScaled(dst, base, scale)
	for key in pairs(dst) do dst[key] = nil end
	for key, value in pairs(base) do dst[key] = math.floor(value * scale + 0.5) end
end

function UI.rebuildMetrics()
	local layoutScale = UI.themeUiScale * UI.globalScale
	if layoutScale < 0.5 then layoutScale = 0.5 elseif layoutScale > 2.5 then layoutScale = 2.5 end
	UI.scale = math.min(DPI.scale * layoutScale, UI.windowLimit or math.huge)
	UI.layoutScale = layoutScale
	local fontScale = UI.fontScale
	if fontScale < 0.5 then fontScale = 0.5 elseif fontScale > 2.5 then fontScale = 2.5 end
	replaceScaled(space, BASE_SPACE, UI.scale)
	replaceScaled(size, BASE_SIZE, UI.scale)
	replaceScaled(radius, BASE_RADIUS, UI.scale)
	for name, value in pairs(fontLogical) do
		local pixels = math.floor(value * UI.scale * fontScale + 0.5)
		if pixels < 1 then pixels = 1 end
		fontPx[name] = pixels
	end
	for key in pairs(shadow) do shadow[key] = nil end
	for level, layers in pairs(BASE_SHADOW) do
		local built = {}
		for i = 1, #layers do
			local layer = layers[i]
			built[i] = { y = math.floor(layer.y * UI.scale + 0.5), grow = math.floor(layer.grow * UI.scale + 0.5), alpha = layer.alpha }
		end
		shadow[level] = built
	end
	tokens.borderWidth = math.max(1, math.floor(UI.scale + 0.5))
	tokens.focusWidth = math.max(2, math.floor(2 * UI.scale + 0.5))
	local layout = package.loaded["layout"]
	if layout and layout.setScale then layout.setScale(UI.scale) end
end

-- Preserve the requested settings. Restrict only effective metrics on a
-- small viewport, and restore them when the window grows.
function UI.fitWindow(width, height)
	local limit = math.max(0.5, math.min(width / 928, height / 480))
	if limit == UI.windowLimit then return false end
	local previous = UI.scale
	UI.windowLimit = limit
	UI.rebuildMetrics()
	return UI.scale ~= previous
end

function UI.setTypography(typography)
	typography = type(typography) == "table" and typography or {}
	UI.fontFile = type(typography.font) == "string" and typography.font ~= "" and typography.font or Fonts.defaultFile
	UI.fontScale = tonumber(typography.fontScale) or 1
	UI.themeUiScale = tonumber(typography.uiScale) or 1
	UI.rebuildMetrics()
end

function UI.setGlobalScale(scale)
	UI.globalScale = tonumber(scale) or 1
	UI.rebuildMetrics()
end

UI.rebuildMetrics()

function UI.new()
	local self = setmetatable({}, UI)
	self.hits = {}
	self.activeField = nil
	self.clip = nil
	self.clipStack = {}
	self.mouseX = 0
	self.mouseY = 0
	self.fonts = {}
	self:reloadFonts()
	self.cursors = {}
	self.cursorName = nil
	return self
end

function UI:reloadFonts()
	self.fonts = self.fonts or {}
	local warnings = {}
	local requested = UI.fontFile or Fonts.defaultFile
	local resolved = Fonts.has(requested) and requested or nil
	if not resolved then
		warnings[#warnings + 1] = "font not found: " .. tostring(requested) .. "; using default"
		resolved = Fonts.has(Fonts.defaultFile) and Fonts.defaultFile or nil
	end
	local boldResolved = Fonts.boldFor(resolved)
	local boldKeys = { subtitle = true, title = true, heading = true }
	for _, fontNameKey in ipairs({ "small", "normal", "subtitle", "title", "heading", "mono" }) do
		local sizePx = fontPx[fontNameKey]
		local fileForFace = (boldKeys[fontNameKey] and boldResolved) or resolved
		local cacheKey = tostring(fileForFace or "__love__") .. ":" .. tostring(sizePx)
		local font = UI.fontCache[cacheKey]
		if not font then
			local ok, loaded = false, nil
			if fileForFace then ok, loaded = pcall(love.graphics.newFont, Fonts.path(fileForFace), sizePx) end
			if ok and loaded then
				font = loaded
			else
				if fileForFace then warnings[#warnings + 1] = "could not load font '" .. fileForFace .. "'; falling back" end
				font = love.graphics.newFont(sizePx)
			end
			UI.fontCache[cacheKey] = font
		end
		self.fonts[fontNameKey] = font
	end
	self.boldFontFile = boldResolved
	self.fontFile = requested
	self.fontWarnings = warnings
	UI.fontWarnings = warnings
	return warnings
end

function UI:setColor(color, alpha)
	love.graphics.setColor(color[1], color[2], color[3], alpha or color[4] or 1)
end

function UI:beginFrame()
	self.hits = {}
	self.mouseX, self.mouseY = love.mouse.getPosition()
end

function UI:inRect(x, y, w, h, pxPos, pyPos)
	return pxPos >= x and pxPos <= x + w and pyPos >= y and pyPos <= y + h
end

function UI:pointVisible(x, y)
	if self.clip then
		local c = self.clip
		if not self:inRect(c.x, c.y, c.w, c.h, x, y) then return false end
	end
	return true
end

function UI:isHover(x, y, w, h)
	return self:inRect(x, y, w, h, self.mouseX, self.mouseY) and self:pointVisible(self.mouseX, self.mouseY)
end

function UI:addHit(x, y, w, h, onClick, opts)
	if w <= 0 or h <= 0 then return nil end
	local hit = { x = x, y = y, w = w, h = h, onClick = onClick, clip = self.clip, name = opts and opts.name or nil }
	if opts then
		if opts.cursor then hit.cursor = opts.cursor end
		if opts.isField then hit.isField = true end
		if opts.scroll then hit.scroll = opts.scroll end
	end
	self.hits[#self.hits + 1] = hit
	return hit
end

function UI:hitAt(x, y)
	for i = #self.hits, 1, -1 do
		local hit = self.hits[i]
		if self:inRect(hit.x, hit.y, hit.w, hit.h, x, y) then
			local clip = hit.clip
			if not clip or self:inRect(clip.x, clip.y, clip.w, clip.h, x, y) then
				return hit
			end
		end
	end
	return nil
end

function UI:updateCursor()
	local hit = self:hitAt(self.mouseX, self.mouseY)
	local name = "arrow"
	if hit then
		if hit.isField then name = "ibeam" elseif hit.onClick then name = "hand" end
	end
	if name == self.cursorName then return end
	local ok, cursor = pcall(function()
		if not self.cursors[name] then self.cursors[name] = love.mouse.getSystemCursor(name) end
		return self.cursors[name]
	end)
	if ok and cursor then
		pcall(love.mouse.setCursor, cursor)
		self.cursorName = name
	end
end

function UI:pushClip(x, y, w, h)
	self.clipStack[#self.clipStack + 1] = self.clip
	self.clip = { x = x, y = y, w = w, h = h }
	love.graphics.setScissor(math.floor(x), math.floor(y), math.floor(w), math.floor(h))
end

function UI:popClip()
	local count = #self.clipStack
	self.clip = self.clipStack[count]
	self.clipStack[count] = nil
	if self.clip then
		local c = self.clip
		love.graphics.setScissor(math.floor(c.x), math.floor(c.y), math.floor(c.w), math.floor(c.h))
	else
		love.graphics.setScissor()
	end
end

-- Primitive drawing helpers (all coordinates are physical pixels).
function UI:rect(x, y, w, h, radiusValue, color, alpha)
	self:setColor(color or colors.surface, alpha)
	love.graphics.rectangle("fill", math.floor(x), math.floor(y), math.max(0, w), math.max(0, h), radiusValue or 0, radiusValue or 0)
end

function UI:strokeRect(x, y, w, h, radiusValue, color, lineWidth, alpha)
	self:setColor(color or colors.border, alpha)
	love.graphics.setLineWidth(lineWidth or tokens.borderWidth)
	love.graphics.rectangle("line", math.floor(x), math.floor(y), math.max(0, w), math.max(0, h), radiusValue or 0, radiusValue or 0)
end

function UI:hline(x, y, w, color, lineWidth)
	self:setColor(color or colors.border)
	love.graphics.setLineWidth(lineWidth or tokens.borderWidth)
	love.graphics.line(math.floor(x), math.floor(y) + 0.5, math.floor(x + w), math.floor(y) + 0.5)
end

function UI:vline(x, y, h, color, lineWidth)
	self:setColor(color or colors.border)
	love.graphics.setLineWidth(lineWidth or tokens.borderWidth)
	love.graphics.line(math.floor(x) + 0.5, math.floor(y), math.floor(x) + 0.5, math.floor(y + h))
end

function UI:shadow(x, y, w, h, radiusValue, level)
	local layers = tokens.shadow[level or "md"]
	for i = 1, #layers do
		local layer = layers[i]
		self:setColor(viewport.shadow, layer.alpha)
		local grow = layer.grow
		love.graphics.rectangle("fill", math.floor(x - grow), math.floor(y - grow + layer.y), w + grow * 2, h + grow * 2, (radiusValue or radius.md) + grow, (radiusValue or radius.md) + grow)
	end
end

function UI:print(text, x, y, color, fontName, raw)
	local font = self.fonts[fontName or "normal"]
	love.graphics.setFont(font)
	self:setColor(color or colors.text)
	love.graphics.print(raw and tostring(text) or tr(text), math.floor(x), math.floor(y))
end

function UI:printCentered(text, x, y, w, h, color, fontName)
	local value = tr(text)
	local font = self.fonts[fontName or "normal"]
	local textWidth = font:getWidth(value)
	local fontHeight = font:getHeight()
	self:print(value, x + math.floor((w - textWidth) * 0.5), y + math.floor((h - fontHeight) * 0.5), color, fontName, true)
end

function UI:printRight(text, rightX, y, color, fontName)
	local value = tr(text)
	local font = self.fonts[fontName or "normal"]
	self:print(value, rightX - font:getWidth(value), y, color, fontName, true)
end

function UI:fitText(text, fontName, maxWidth, raw)
 	text = raw and tostring(text) or tr(text)
	local font = self.fonts[fontName or "normal"]
	if font:getWidth(text) <= maxWidth then return text end
	if maxWidth <= 0 then return "" end
	local suffix = "..."
	local limit = math.max(0, maxWidth - font:getWidth(suffix))
	local result = {}
	local length = 0
	for char in text:gmatch("[%z\1-\127\194-\244][\128-\191]*") do
		local nextText = table.concat(result, "", 1, length) .. char
		if font:getWidth(nextText) > limit then break end
		length = length + 1
		result[length] = char
	end
	return table.concat(result, "", 1, length) .. suffix
end

function UI:wrapText(text, x, y, width, color, fontName, lineHeight)
	local font = self.fonts[fontName or "normal"]
	local step = lineHeight or (font:getHeight() + px(3))
	local currentY = y
	local value = tr(text)
	local function emit(line)
		if line == nil or line == "" then return end
		self:print(self:fitText(line, fontName, width, true), x, currentY, color, fontName, true)
		currentY = currentY + step
	end
	local function emitLong(word)
		local line = ""
		for char in word:gmatch("[%z\1-\127\194-\244][\128-\191]*") do
			local candidate = line .. char
			if line ~= "" and font:getWidth(candidate) > width then
				emit(line)
				line = char
			else
				line = candidate
			end
		end
		return line
	end
	for paragraph in (value .. "\n"):gmatch("(.-)\n") do
		local line = ""
		for word in paragraph:gmatch("%S+") do
			if font:getWidth(word) > width then
				emit(line)
				line = emitLong(word)
			else
				local candidate = line == "" and word or (line .. " " .. word)
				if line ~= "" and font:getWidth(candidate) > width then
					emit(line)
					line = word
				else
					line = candidate
				end
			end
		end
		emit(line)
	end
	return currentY
end

function UI:buttonWidth(label, opts)
	opts = opts or {}
	local fontName = opts.small and "small" or "normal"
	local pad = opts.padX and UI.px(opts.padX) or (opts.small and size.buttonPadXSmall or size.buttonPadX)
 	local displayLabel = opts.rawLabel and tostring(label) or tr(label)
 	local width = self.fonts[fontName]:getWidth(displayLabel) + pad * 2
	if opts.icon then width = width + (opts.iconSize and UI.px(opts.iconSize) or px(14)) + px(6) end
	return width
end

function UI:button(label, x, y, w, h, onClick, opts)
	opts = opts or {}
	local hovered = not opts.disabled and self:isHover(x, y, w, h)
	local pressed = hovered and love.mouse.isDown and love.mouse.isDown(1) or false
	local variant = opts.variant
	if not variant then
		if opts.danger then variant = "danger"
		elseif opts.active then variant = "segment"
		elseif opts.primary or opts.green then variant = "primary"
		else variant = "secondary" end
	end
	local active = opts.active == true
	local r = opts.radius or radius.md
	local bg, border, borderW, textColor
	if opts.disabled then
		bg, border, borderW, textColor = colors.disabledBg, colors.disabledBorder, tokens.borderWidth, colors.textDisabled
	elseif variant == "primary" then
		bg = pressed and colors.actionPressed or (hovered and colors.actionHover or colors.action)
		border, borderW, textColor = bg, tokens.borderWidth, colors.textInverse
	elseif variant == "danger" then
		if hovered then bg, border, textColor = pressed and colors.dangerPressed or colors.danger, colors.danger, colors.textInverse
		else bg, border, textColor = colors.dangerBg, colors.dangerBorder, colors.dangerText end
		borderW = tokens.borderWidth
	elseif variant == "ghost" then
		bg = pressed and colors.surfacePressed or (hovered and colors.surfaceHover or nil)
		border, borderW, textColor = nil, 0, colors.textSecondary
	elseif variant == "subtle" then
		bg = pressed and colors.surfacePressed or (hovered and colors.surfaceHover or colors.surfaceSubtle)
		border, borderW, textColor = colors.border, tokens.borderWidth, colors.text
	elseif variant == "segment" then
		if active then
			bg = hovered and colors.actionSubtleHover or colors.surface
			border, borderW, textColor = colors.borderStrong, tokens.borderWidth, colors.actionText
		else
			bg = hovered and colors.surface or nil
			border, borderW, textColor = nil, 0, hovered and colors.text or colors.textSecondary
		end
	elseif variant == "tab" then
		bg = hovered and colors.surfaceHover or nil
		border, borderW, textColor = nil, 0, active and colors.actionText or (hovered and colors.text or colors.textSecondary)
	elseif variant == "list" then
		if active then
			bg = hovered and colors.actionSubtleHover or colors.actionSubtle
			border, borderW, textColor = nil, 0, colors.actionText
		else
			bg = pressed and colors.surfacePressed or (hovered and colors.surfaceHover or nil)
			border, borderW, textColor = nil, 0, colors.text
		end
	else -- secondary
		bg = pressed and colors.surfacePressed or (hovered and colors.surfaceHover or colors.surface)
		border, borderW, textColor = hovered and colors.borderStrong or colors.border, tokens.borderWidth, colors.text
	end
	if bg then self:rect(x, y, w, h, r, bg) end
	if border and borderW > 0 then self:strokeRect(x, y, w, h, r, border, borderW) end
	if active and (variant == "segment" or variant == "tab") then
		local barH = px(2)
		self:rect(x + px(8), y + h - barH, w - px(16), barH, barH * 0.5, colors.action)
	elseif active and variant == "list" then
		local barW = px(3)
		self:rect(x, y + px(4), barW, h - px(8), px(1.5), colors.action)
	end
	local fontName = opts.small and "small" or "normal"
	local padX = opts.padX and UI.px(opts.padX) or (opts.small and size.buttonPadXSmall or size.buttonPadX)
	local iconSize = opts.icon and (opts.iconSize and UI.px(opts.iconSize) or px(14)) or 0
	local iconGap = opts.icon and px(6) or 0
	local fitWidth = w - padX * 2 - iconSize - iconGap
	local labelText = self:fitText(label, fontName, fitWidth, opts.rawLabel)
	local aligned = variant == "list"
	local totalW = self.fonts[fontName]:getWidth(labelText) + iconSize + iconGap
	local textX = aligned and (x + padX) or (x + math.floor((w - totalW) * 0.5))
	if active and variant == "list" then textX = textX + px(4) end
	if opts.icon then
		Icons.draw(opts.icon, textX, y + math.floor((h - iconSize) * 0.5), iconSize, textColor)
		textX = textX + iconSize + iconGap
	end
	local font = self.fonts[fontName]
	self:print(labelText, textX, y + math.floor((h - font:getHeight()) * 0.5), textColor, fontName, true)
	if not opts.disabled and onClick then
		self:addHit(x, y, w, h, onClick, opts.name and opts or { name = label, cursor = "hand" })
	end
	return x + w
end

function UI:toggle(label, x, y, w, checked, onToggle, opts)
	opts = opts or {}
	local h = opts.height or size.toggle
	local hovered = not opts.disabled and self:isHover(x, y, w, h)
	local switchW, switchH = size.toggleSwitchW, size.toggleSwitchH
	local trackX, trackY = x, y + math.floor((h - switchH) * 0.5)
	local trackColor
	if opts.disabled then trackColor = colors.disabledBorder
	elseif checked then trackColor = hovered and colors.actionHover or colors.action
	else trackColor = hovered and colors.borderStrong or colors.borderStrong end
	self:rect(trackX, trackY, switchW, switchH, switchH * 0.5, trackColor)
	if checked then self:strokeRect(trackX, trackY, switchW, switchH, switchH * 0.5, colors.actionHover, tokens.borderWidth) end
	local knob = size.toggleKnob
	local knobX = checked and (trackX + switchW - knob - px(2)) or (trackX + px(2))
	local knobY = trackY + math.floor((switchH - knob) * 0.5)
	self:rect(knobX, knobY, knob, knob, knob * 0.5, colors.white)
	if not checked then self:strokeRect(knobX, knobY, knob, knob, knob * 0.5, colors.borderStrong, tokens.borderWidth) end
	local labelX = x + switchW + space.sm
	local fontName = opts.small and "small" or "normal"
	local textColor = opts.disabled and colors.textDisabled or colors.text
 	local labelText = self:fitText(label, fontName, w - switchW - space.sm, opts.rawLabel)
 	self:print(labelText, labelX, y + math.floor((h - self.fonts[fontName]:getHeight()) * 0.5), textColor, fontName, true)
	if not opts.disabled and onToggle then
		self:addHit(x, y, w, h, onToggle, { name = opts.name or label, cursor = "hand" })
	end
	return y + h
end

local function drawFieldBox(self, id, text, boxX, boxY, boxW, boxH, onCommit, opts)
	local active = self.activeField ~= nil and self.activeField.id == id
	local hovered = not opts.disabled and self:isHover(boxX, boxY, boxW, boxH)
	local fontName = opts.mono and "mono" or "normal"
	local font = self.fonts[fontName]
	if active then
		self:rect(boxX - px(3), boxY - px(3), boxW + px(6), boxH + px(6), radius.md + px(2), colors.focusRing, 0.22)
	end
	local bg
	if opts.disabled then bg = colors.disabledBg
	elseif active then bg = colors.surface
	elseif hovered then bg = colors.surface
	else bg = colors.surfaceSubtle end
	self:rect(boxX, boxY, boxW, boxH, radius.md, bg)
	if active then
		self:strokeRect(boxX, boxY, boxW, boxH, radius.md, colors.borderFocus, tokens.focusWidth)
	else
		self:strokeRect(boxX, boxY, boxW, boxH, radius.md, hovered and colors.borderStrong or colors.border, tokens.borderWidth)
	end
	local display = active and self.activeField.text or tostring(text or "")
	local padX = size.fieldPadX
	local maxW = math.max(0, boxW - padX * 2)
	if font:getWidth(display) > maxW then
		local count = #display
		while count > 0 and font:getWidth(display:sub(#display - count + 1)) > maxW do count = count - 1 end
		display = count > 0 and display:sub(#display - count + 1) or ""
	end
	local textY = boxY + math.floor((boxH - font:getHeight()) * 0.5)
	local textColor = opts.disabled and colors.textDisabled or colors.text
	self:print(display, boxX + padX, textY, textColor, fontName, true)
	if active and (math.floor(love.timer.getTime() * 2) % 2 == 0) then
		local cursorX = boxX + padX + font:getWidth(display) + px(1)
		if cursorX < boxX + boxW - px(3) then
			self:rect(cursorX, boxY + px(5), math.max(px(1), px(1)), boxH - px(10), 0, colors.action)
		end
	end
	if not opts.disabled then
		self:addHit(boxX, boxY, boxW, boxH, function()
			local previousText = active and self.activeField and self.activeField.text or nil
			if self.activeField and self.activeField.id ~= id then self:commitField() end
			if not (self.activeField and self.activeField.id == id) then
				self.activeField = { id = id, text = previousText or tostring(text or ""), onCommit = onCommit }
			end
		end, { isField = true, name = id, cursor = "ibeam" })
	end
	return active
end

function UI:fieldRow(label, id, text, x, y, w, labelW, onCommit, opts)
	opts = opts or {}
	local h = opts.height or size.field
	local boxX = x + labelW
	local boxW = w - labelW
	local labelFont = "small"
	local labelY = y + math.floor((h - self.fonts[labelFont]:getHeight()) * 0.5)
	local labelColor = opts.disabled and colors.textDisabled or colors.textMuted
	self:print(self:fitText(label, labelFont, labelW - space.xs), x, labelY, labelColor, labelFont, true)
	drawFieldBox(self, id, text, boxX, y, boxW, h, onCommit, opts)
	return y + h
end

function UI:field(label, id, text, x, y, w, onCommit, opts)
	opts = opts or {}
	local labelFont = "small"
	local labelColor = opts.disabled and colors.textDisabled or colors.textMuted
	self:print(self:fitText(label, labelFont, w), x, y, labelColor, labelFont, true)
	local boxY = y + self.fonts[labelFont]:getHeight() + px(3)
	local h = opts.height or size.field
	drawFieldBox(self, id, text, x, boxY, w, h, onCommit, opts)
	return boxY + h
end

function UI:emptyState(title, description, x, y, w, opts)
	opts = opts or {}
	local pad = opts.compact and space.md or space.lg
	if opts.compact then
		local h = px(34)
		self:rect(x, y, w, h, radius.md, colors.surfaceSunken)
		self:strokeRect(x, y, w, h, radius.md, colors.border, tokens.borderWidth)
		local font = self.fonts.small
 		self:print(self:fitText(title, "small", w - pad * 2), x + pad, y + math.floor((h - font:getHeight()) * 0.5), colors.textMuted, "small", true)
		return y + h
	end
	local iconSize = px(40)
	local iconX, iconY = x + pad, y + pad
	local textX = iconX + iconSize + space.md
	local textY = iconY + px(1)
	local textW = x + w - pad - textX
	local smallFont = self.fonts.small
	local lineStep = smallFont:getHeight() + px(3)
	local lineCount = 0
 	local textValue = tr(description or "")
	for paragraph in (textValue .. "\n"):gmatch("(.-)\n") do
		local line = ""
		for word in paragraph:gmatch("%S+") do
			local candidate = line == "" and word or (line .. " " .. word)
			if line ~= "" and smallFont:getWidth(candidate) > textW then
				lineCount = lineCount + 1
				line = word
			else
				line = candidate
			end
			if line ~= "" and smallFont:getWidth(line) > textW then
				lineCount = lineCount + 1
				line = ""
			end
		end
		if line ~= "" then lineCount = lineCount + 1 end
	end
	local afterTitle = textY + self.fonts.subtitle:getHeight() + px(2)
	local bottom = math.max(iconY + iconSize, afterTitle + lineCount * lineStep) + pad
	self:rect(x, y, w, bottom - y, radius.lg, colors.surfaceSubtle)
	self:rect(iconX, iconY, iconSize, iconSize, radius.md, colors.actionSubtle)
	Icons.draw("inbox", iconX + px(9), iconY + px(9), px(22), colors.action)
 	self:print(self:fitText(title, "subtitle", x + w - pad - textX), textX, textY, colors.text, "subtitle", true)
 	local descY = self:wrapText(textValue, textX, afterTitle, textW, colors.textMuted, "small")
	self:strokeRect(x, y, w, bottom - y, radius.lg, colors.border, tokens.borderWidth)
	return bottom
end

function UI:commitField()
	local field = self.activeField
	if not field then return end
	self.activeField = nil
	local ok, err = pcall(field.onCommit, field.text)
	if not ok then
		print("field commit error: " .. tostring(err))
	end
end

function UI:textinput(text)
	if not self.activeField then return end
	local value = self.activeField.text
	if #value + #text <= 200 then
		self.activeField.text = value .. text
	end
end

function UI:keypressed(key)
	if not self.activeField then return false end
	if key == "backspace" or key == "delete" then
		local text = self.activeField.text
		if #text > 0 then
			local start = Utf8.prevIndex(text, #text + 1)
			self.activeField.text = text:sub(1, start - 1)
		end
	elseif key == "escape" then
		self.activeField = nil
	elseif key == "return" or key == "kpenter" or key == "tab" then
		self:commitField()
	end
	return true
end

return UI
