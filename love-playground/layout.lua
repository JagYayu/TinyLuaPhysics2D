-- Shared editor layout metrics.
local Layout = {}
Layout.TOP = 46
Layout.LEFT_W = 272
Layout.RIGHT_W = 366
Layout.BOTTOM = 150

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
