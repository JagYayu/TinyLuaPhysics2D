-- Vector UI icon set drawn with LÖVE primitives (crisp at any DPI scale).
local Icons = {}

local function setColor(color)
	color = color or { 1, 1, 1, 1 }
	love.graphics.setColor(color[1], color[2], color[3], color[4] or 1)
end

local function stroke(width)
	love.graphics.setLineWidth(math.max(0.0001, width))
end

local function iconLogo(size, color)
	color = color or { 0.07, 0.27, 0.84, 1 }
	setColor(color)
	love.graphics.rectangle("fill", 0, 0, size, size, size * 0.24, size * 0.24)
	-- Motion arcs (top-left) echoing the original icon.
	setColor({ 1, 1, 1, 0.55 })
	stroke(size * 0.07)
	love.graphics.arc("line", "open", size * 0.16, size * 0.16, size * 0.25, math.pi * 0.95, math.pi * 1.55)
	love.graphics.arc("line", "open", size * 0.16, size * 0.16, size * 0.38, math.pi * 0.95, math.pi * 1.55)
	-- Blue physics ball with highlight.
	setColor({ 1, 1, 1, 0.96 })
	love.graphics.circle("fill", size * 0.54, size * 0.44, size * 0.2)
	setColor(color)
	love.graphics.circle("fill", size * 0.61, size * 0.37, size * 0.055)
	-- Stacked orange boxes + green foundation.
	setColor({ 0.98, 0.42, 0.25, 1 })
	love.graphics.rectangle("line", size * 0.47, size * 0.6, size * 0.28, size * 0.2, size * 0.04, size * 0.04)
	love.graphics.rectangle("line", size * 0.61, size * 0.57, size * 0.3, size * 0.24, size * 0.04, size * 0.04)
	setColor({ 0.24, 0.82, 0.55, 1 })
	love.graphics.rectangle("fill", size * 0.14, size * 0.86, size * 0.72, size * 0.075, size * 0.035, size * 0.035)
end

local function iconInbox(size, color)
	setColor(color)
	stroke(size * 0.07)
	love.graphics.rectangle("line", size * 0.14, size * 0.2, size * 0.72, size * 0.6, size * 0.12, size * 0.12)
	love.graphics.line(size * 0.14, size * 0.54, size * 0.34, size * 0.54, size * 0.41, size * 0.66, size * 0.59, size * 0.66, size * 0.66, size * 0.54, size * 0.86, size * 0.54)
end

local function iconPlay(size, color)
	setColor(color)
	love.graphics.polygon("fill", size * 0.3, size * 0.18, size * 0.82, size * 0.5, size * 0.3, size * 0.82)
end

local function iconPause(size, color)
	setColor(color)
	love.graphics.rectangle("fill", size * 0.26, size * 0.2, size * 0.17, size * 0.6, size * 0.05, size * 0.05)
	love.graphics.rectangle("fill", size * 0.57, size * 0.2, size * 0.17, size * 0.6, size * 0.05, size * 0.05)
end

local function arrowHead(x, y, angle, length, color, width)
	setColor(color)
	local w = (width or length * 0.55) * 0.5
	local cos, sin = math.cos(angle), math.sin(angle)
	love.graphics.polygon("fill", x + cos * length, y + sin * length,
		x - sin * w, y + cos * w,
		x + sin * w, y - cos * w)
end

local function iconStep(size, color)
	setColor(color)
	love.graphics.polygon("fill", size * 0.22, size * 0.22, size * 0.64, size * 0.5, size * 0.22, size * 0.78)
	love.graphics.rectangle("fill", size * 0.68, size * 0.22, size * 0.12, size * 0.56, size * 0.03, size * 0.03)
end

local function iconReset(size, color)
	setColor(color)
	stroke(size * 0.09)
	love.graphics.arc("line", "open", size * 0.5, size * 0.5, size * 0.28, -math.pi * 0.35, math.pi * 1.25)
	arrowHead(size * 0.5 + math.cos(-math.pi * 0.35) * size * 0.28, size * 0.5 + math.sin(-math.pi * 0.35) * size * 0.28, -math.pi * 0.35 + math.pi * 0.5, size * 0.2, color, size * 0.12)
end

local function iconMove(size, color)
	setColor(color)
	stroke(size * 0.07)
	love.graphics.line(size * 0.5, size * 0.18, size * 0.5, size * 0.82)
	love.graphics.line(size * 0.18, size * 0.5, size * 0.82, size * 0.5)
	arrowHead(size * 0.5, size * 0.17, -math.pi * 0.5, size * 0.13, color, size * 0.15)
	arrowHead(size * 0.5, size * 0.83, math.pi * 0.5, size * 0.13, color, size * 0.15)
	arrowHead(size * 0.17, size * 0.5, math.pi, size * 0.13, color, size * 0.15)
	arrowHead(size * 0.83, size * 0.5, 0, size * 0.13, color, size * 0.15)
end

local function iconRotate(size, color)
	setColor(color)
	stroke(size * 0.075)
	love.graphics.arc("line", "open", size * 0.5, size * 0.52, size * 0.28, -math.pi * 0.15, math.pi * 1.4)
	arrowHead(size * 0.5 + math.cos(-math.pi * 0.15) * size * 0.28, size * 0.52 + math.sin(-math.pi * 0.15) * size * 0.28, -math.pi * 0.15 + math.pi * 0.5, size * 0.17, color, size * 0.11)
end

local function iconFit(size, color)
	setColor(color)
	stroke(size * 0.075)
	love.graphics.rectangle("line", size * 0.16, size * 0.18, size * 0.68, size * 0.64, size * 0.08, size * 0.08)
	love.graphics.line(size * 0.34, size * 0.36, size * 0.66, size * 0.36, size * 0.66, size * 0.64, size * 0.34, size * 0.64, size * 0.34, size * 0.36)
end

local function iconSearch(size, color)
	setColor(color)
	stroke(size * 0.1)
	love.graphics.circle("line", size * 0.43, size * 0.43, size * 0.25)
	love.graphics.line(size * 0.62, size * 0.62, size * 0.86, size * 0.86)
end

local function iconFolder(size, color)
	setColor(color)
	stroke(size * 0.075)
	love.graphics.line(size * 0.14, size * 0.28, size * 0.42, size * 0.28, size * 0.52, size * 0.38, size * 0.86, size * 0.38, size * 0.86, size * 0.78, size * 0.14, size * 0.78, size * 0.14, size * 0.28)
end

local function iconPalette(size, color)
	setColor(color)
	stroke(size * 0.075)
	love.graphics.circle("line", size * 0.5, size * 0.5, size * 0.34)
	love.graphics.circle("fill", size * 0.38, size * 0.42, size * 0.06)
	love.graphics.circle("fill", size * 0.58, size * 0.34, size * 0.06)
	love.graphics.circle("fill", size * 0.68, size * 0.52, size * 0.06)
	love.graphics.circle("fill", size * 0.5, size * 0.66, size * 0.06)
end

local function iconGlobe(size, color)
	setColor(color)
	stroke(size * 0.075)
	love.graphics.circle("line", size * 0.5, size * 0.5, size * 0.35)
	love.graphics.ellipse("line", size * 0.5, size * 0.5, size * 0.16, size * 0.35)
	love.graphics.line(size * 0.17, size * 0.5, size * 0.83, size * 0.5)
	love.graphics.line(size * 0.24, size * 0.32, size * 0.76, size * 0.32)
	love.graphics.line(size * 0.24, size * 0.68, size * 0.76, size * 0.68)
end

local function iconWarning(size, color)
	setColor(color)
	love.graphics.polygon("line", size * 0.5, size * 0.13, size * 0.9, size * 0.84, size * 0.1, size * 0.84)
	love.graphics.line(size * 0.5, size * 0.37, size * 0.5, size * 0.56)
	love.graphics.circle("fill", size * 0.5, size * 0.7, size * 0.045)
end

local function iconPlus(size, color)
	setColor(color)
	stroke(size * 0.12)
	love.graphics.line(size * 0.5, size * 0.2, size * 0.5, size * 0.8)
	love.graphics.line(size * 0.2, size * 0.5, size * 0.8, size * 0.5)
end

local function iconClose(size, color)
	setColor(color)
	stroke(size * 0.12)
	love.graphics.line(size * 0.24, size * 0.24, size * 0.76, size * 0.76)
	love.graphics.line(size * 0.76, size * 0.24, size * 0.24, size * 0.76)
end

local function iconSelect(size, color)
	setColor(color)
	stroke(size * 0.08)
	love.graphics.polygon("line", size * 0.24, size * 0.14, size * 0.24, size * 0.78, size * 0.42, size * 0.62, size * 0.55, size * 0.88, size * 0.68, size * 0.82, size * 0.55, size * 0.57, size * 0.76, size * 0.57)
end

local function iconCopy(size, color)
	setColor(color)
	stroke(size * 0.08)
	love.graphics.rectangle("line", size * 0.14, size * 0.14, size * 0.5, size * 0.56, size * 0.08, size * 0.08)
	love.graphics.rectangle("line", size * 0.36, size * 0.34, size * 0.5, size * 0.54, size * 0.08, size * 0.08)
end

local function iconBolt(size, color)
	setColor(color)
	love.graphics.polygon("fill", size * 0.56, size * 0.1, size * 0.24, size * 0.54, size * 0.47, size * 0.54, size * 0.38, size * 0.9, size * 0.78, size * 0.42, size * 0.54, size * 0.42)
end

local function iconSave(size, color)
	setColor(color)
	stroke(size * 0.08)
	love.graphics.rectangle("line", size * 0.16, size * 0.16, size * 0.68, size * 0.68, size * 0.08, size * 0.08)
	love.graphics.rectangle("line", size * 0.32, size * 0.16, size * 0.36, size * 0.24, size * 0.03, size * 0.03)
	love.graphics.rectangle("line", size * 0.3, size * 0.54, size * 0.4, size * 0.3, size * 0.03, size * 0.03)
end

local function iconCheck(size, color)
	setColor(color)
	stroke(size * 0.12)
	love.graphics.line(size * 0.18, size * 0.54, size * 0.42, size * 0.76, size * 0.84, size * 0.26)
end

local function iconWorld(size, color)
	setColor(color)
	stroke(size * 0.08)
	love.graphics.circle("line", size * 0.5, size * 0.5, size * 0.34)
	love.graphics.circle("fill", size * 0.5, size * 0.5, size * 0.12)
	love.graphics.ellipse("line", size * 0.5, size * 0.5, size * 0.36, size * 0.14)
end

local function iconCube(size, color)
	setColor(color)
	stroke(size * 0.08)
	love.graphics.polygon("line", size * 0.5, size * 0.12, size * 0.86, size * 0.32, size * 0.86, size * 0.7, size * 0.5, size * 0.9, size * 0.14, size * 0.7, size * 0.14, size * 0.32)
	love.graphics.line(size * 0.14, size * 0.32, size * 0.5, size * 0.52, size * 0.86, size * 0.32)
	love.graphics.line(size * 0.5, size * 0.52, size * 0.5, size * 0.9)
end

local ICONS = {
	logo = iconLogo, inbox = iconInbox, play = iconPlay, pause = iconPause, step = iconStep,
	reset = iconReset, move = iconMove, rotate = iconRotate, select = iconSelect, fit = iconFit, search = iconSearch,
	folder = iconFolder, palette = iconPalette, globe = iconGlobe, warning = iconWarning,
	plus = iconPlus, close = iconClose, copy = iconCopy, bolt = iconBolt, save = iconSave,
	check = iconCheck, world = iconWorld, cube = iconCube,
}

function Icons.draw(name, x, y, size, color)
	local painter = ICONS[name]
	if not painter or size <= 0 then return end
	love.graphics.push("all")
	love.graphics.translate(x, y)
	love.graphics.scale(size, size)
	stroke(1 * 0.08)
	painter(1, color)
	love.graphics.pop()
end

function Icons.names()
	local names = {}
	for name in pairs(ICONS) do names[#names + 1] = name end
	table.sort(names)
	return names
end

return Icons
