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
	local top = { x = 0, y = 0, w = width, h = Layout.TOP }
	local left = { x = 0, y = Layout.TOP, w = Layout.LEFT_W, h = height - Layout.TOP }
	local right = { x = width - Layout.RIGHT_W, y = Layout.TOP, w = Layout.RIGHT_W, h = height - Layout.TOP }
	local bottom = {
		x = Layout.LEFT_W,
		y = height - Layout.BOTTOM,
		w = width - Layout.LEFT_W - Layout.RIGHT_W,
		h = Layout.BOTTOM,
	}
	local viewport = {
		x = Layout.LEFT_W,
		y = Layout.TOP,
		w = width - Layout.LEFT_W - Layout.RIGHT_W,
		h = height - Layout.TOP - Layout.BOTTOM,
	}
	return { top = top, left = left, right = right, bottom = bottom, viewport = viewport, width = width, height = height }
end

return Layout
