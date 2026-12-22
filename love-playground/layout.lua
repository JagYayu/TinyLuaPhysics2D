-- Shared editor layout metrics (logical pixels scaled by the active DPI factor).
local DPI = require("dpi")

local Layout = {}
local px = DPI.px

Layout.DPI = DPI.scale
Layout.TOP = px(56)
Layout.LEFT_W = px(288)
Layout.RIGHT_W = px(384)
Layout.BOTTOM = px(160)
Layout.LEFT_HEADER = px(48)
Layout.RIGHT_HEADER = px(48)
Layout.LOG_HEADER = px(40)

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
	return { top = top, left = left, right = right, bottom = bottom, viewport = viewport }
end

return Layout