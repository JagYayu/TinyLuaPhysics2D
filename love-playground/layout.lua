-- Shared editor layout metrics (logical pixels scaled by the active UI scale).
-- The effective scale (OS DPI x theme/global UI scale) is pushed by the UI
-- module whenever typography changes, so cached character metrics stay in sync.
local DPI = require("dpi")

local Layout = {}
Layout.DPI = DPI.scale

local BASE = {
	TOP = 56,
	LEFT_W = 288,
	RIGHT_W = 384,
	BOTTOM = 160,
	LEFT_HEADER = 48,
	RIGHT_HEADER = 48,
	LOG_HEADER = 40,
}

function Layout.setScale(scale)
	scale = tonumber(scale) or DPI.scale
	Layout.DPI = scale
	for key, value in pairs(BASE) do
		Layout[key] = math.floor(value * scale + 0.5)
	end
end
Layout.setScale(DPI.scale)

function Layout.compute(width, height)
	local topH = math.min(Layout.TOP, math.max(0, height - 1))
	local bottomH = math.min(Layout.BOTTOM, math.max(0, height - topH - 1))
	local side = math.min(1, math.max(0, width - 1) / (Layout.LEFT_W + Layout.RIGHT_W))
	local leftW, rightW = math.floor(Layout.LEFT_W * side), math.floor(Layout.RIGHT_W * side)
	local center = math.max(0, width - leftW - rightW)
	return {
		width = width, height = height,
		top = { x = 0, y = 0, w = width, h = topH },
		left = { x = 0, y = topH, w = leftW, h = math.max(0, height - topH) },
		right = { x = width - rightW, y = topH, w = rightW, h = math.max(0, height - topH) },
		bottom = { x = leftW, y = height - bottomH, w = center, h = bottomH },
		viewport = { x = leftW, y = topH, w = center, h = math.max(0, height - topH - bottomH) },
	}
end

return Layout
