-- Reuse one consecutive run of static items in an otherwise ordered draw pass.
-- Shapes and markers have separate layers so triggers and handles stay between
-- them. The caller compares actual draw inputs with the previous frame, even
-- when a script changes a world directly or an ID is reused after a restore.
local UI = require("ui")
local Layer = {}
Layer.__index = Layer

local MIN_ITEMS = 256
local MAX_PIXELS = 4096 * 2048

function Layer.new()
	return setmetatable({ items = {}, count = 0 }, Layer)
end

function Layer:release()
	if self.canvas then
		self.canvas:release()
		self.canvas = nil
	end
	self.valid, self.unavailable = false, false
	self.engine, self.world = nil, nil
end

local function rememberView(layer, app, v)
	local cam = app.camera
	layer.engine, layer.world = app.T, app.worldID
	layer.x, layer.y, layer.zoom = cam.x, cam.y, cam.zoom
	layer.left, layer.top, layer.width, layer.height = v.x, v.y, v.w, v.h
	layer.scale, layer.theme = UI.scale, UI.themeRevision
end

local function viewOffset(layer, app, v)
	local cam = app.camera
	if layer.engine ~= app.T or layer.world ~= app.worldID or layer.zoom ~= cam.zoom
		or layer.left ~= v.x or layer.top ~= v.y or layer.width ~= v.w or layer.height ~= v.h
		or layer.scale ~= UI.scale or layer.theme ~= UI.themeRevision then return end
	if layer.x == cam.x and layer.y == cam.y then return 0, 0 end
	if not layer.valid then return end
	-- Mouse drags move by whole pixels. Measure from the original capture
	-- so that rounding errors cannot accumulate over multiple frames.
	local zoom = cam.zoom * UI.scale
	local dx, dy = (layer.x - cam.x) * zoom, (cam.y - layer.y) * zoom
	local x, y = math.floor(dx + 0.5), math.floor(dy + 0.5)
	if math.abs(x - dx) > 1e-6 or math.abs(y - dy) > 1e-6 then return end
	if x > v.x or y > v.y or layer.screenWidth + x < v.x + v.w or layer.screenHeight + y < v.y + v.h then return end
	return x, y
end

local function longestRun(items, count)
	local first, length, start = 1, 0, 1
	for i = 1, count do
		if not items[i].fixed then
			start = i + 1
		elseif i - start + 1 > length then
			first, length = start, i - start + 1
		end
	end
	return first, length
end

local function capture(layer, app, paint, first, last)
	local g = love.graphics
	g.setCanvas(layer.canvas)
	-- Keep the margin around the viewport for drags. Clip only on composition.
	g.setScissor()
	g.clear(0, 0, 0, 0)
	g.origin()
	g.setBlendMode("alpha", "alphamultiply")
	paint(app, layer.items, first, last)
end

function Layer:draw(app, v, count, paint, enabled)
	local items = self.items
	for i = self.count, count + 1, -1 do items[i] = nil end
	self.count = count
	self.reused = 0
	local width, height = app.layout.width, app.layout.height
	if not enabled or count < MIN_ITEMS or v.w < 1 or v.h < 1 or width * height > MAX_PIXELS then
		self:release()
		return paint(app, items, 1, count)
	end
	local first, length = longestRun(items, count)
	if length < MIN_ITEMS then
		self:release()
		return paint(app, items, 1, count)
	end

	if width ~= self.screenWidth or height ~= self.screenHeight then
		self:release()
		self.screenWidth, self.screenHeight = width, height
	end
	local dx, dy = viewOffset(self, app, v)
	local stable = dx ~= nil and self.first == first and self.length == length
	self.first, self.length = first, length
	local last = first + length - 1
	if stable then
		for i = first, last do
			if not items[i].same then
				stable = false
				break
			end
		end
	end
	if not stable or self.unavailable then
		rememberView(self, app, v)
		self.valid = false
		return paint(app, items, 1, count)
	end

	local g = love.graphics
	if not self.canvas then
		-- Match the window projection. Translating into a smaller target changes
		-- edge coverage for subpixel lines even at the same zoom.
		local ok, canvas = pcall(g.newCanvas, width, height, { dpiscale = 1 })
		if not ok or not canvas then
			self.unavailable = true
			return paint(app, items, 1, count)
		end
		self.canvas = canvas
	end
	if not self.valid then
		g.push("all")
		local ok, err = pcall(capture, self, app, paint, first, last)
		g.pop()
		if not ok then error(err, 0) end
		self.valid = true
	else
		self.reused = length
	end

	paint(app, items, 1, first - 1)
	g.push("all")
	g.setColor(1, 1, 1, 1)
	-- Canvas RGB already includes coverage from the original alpha blend.
	g.setBlendMode("alpha", "premultiplied")
	g.draw(self.canvas, dx, dy)
	g.pop()
	paint(app, items, last + 1, count)
end

return Layer
