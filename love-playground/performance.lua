-- Performance monitor overlay: frame, engine, script callback and Lua memory history.
local UI = require("ui")
local I18n = require("i18n")
local t = I18n.t
local Performance = {}
Performance.__index = Performance

local SERIES = {
	{ key = "script", label = "Script callbacks", unit = "ms", minMax = 0.1 },
	{ key = "engine", label = "Engine physics", unit = "ms", minMax = 0.1 },
	{ key = "frame", label = "Frame total", unit = "ms", minMax = 1 },
	{ key = "memory", label = "Lua memory", unit = "KB", minMax = 64 },
}

function Performance.new(app)
	local self = setmetatable({}, Performance)
	self.app = app
	self.open = false
	self.paused = false
	self.capacity = 240
	self.samples = {}
	self.accumEngine = 0
	self.accumScript = 0
	self.frameStart = nil
	self.buttons = {}
	app.performance = self
	return self
end

function Performance:beginFrame()
	self.accumEngine = 0
	self.accumScript = 0
	self.frameStart = self.app:now()
end

function Performance:addEngine(ms)
	self.accumEngine = self.accumEngine + (tonumber(ms) or 0)
end

function Performance:addScript(ms)
	self.accumScript = self.accumScript + (tonumber(ms) or 0)
end

function Performance:finishFrame(frameMs, memoryKB)
	if self.paused then return end
	local samples = self.samples
	samples[#samples + 1] = {
		script = self.accumScript,
		engine = self.accumEngine,
		frame = frameMs or 0,
		memory = memoryKB or 0,
	}
	if #samples > self.capacity then table.remove(samples, 1) end
end

function Performance:stats(key)
	local samples = self.samples
	local n = #samples
	if n == 0 then return 0, 0, 0 end
	local sum, max = 0, 0
	for i = 1, n do
		local v = samples[i][key] or 0
		sum = sum + v
		if v > max then max = v end
	end
	return samples[n][key] or 0, sum / n, max
end

function Performance:toggle()
	self.open = not self.open
end

function Performance:close()
	self.open = false
end

function Performance:clear()
	for i = #self.samples, 1, -1 do self.samples[i] = nil end
end

function Performance:mousepressed(x, y, button)
	local ui = self.app.ui
	local hit = ui:hitAt(x, y)
	if hit then
		if button == 1 and hit.onClick then hit.onClick() end
		return true
	end
	return true
end

function Performance:keypressed(key)
	if key == "escape" then self:close(); return true end
	if key == "p" then self.paused = not self.paused; return true end
	return false
end

function Performance:draw()
	local app = self.app
	local ui, theme, tokens = app.ui, UI.theme, UI.tokens
	local width, height = love.graphics.getDimensions()
	local pad = UI.px(24)
	ui:rect(0, 0, width, height, 0, theme.canvas)
	ui:addHit(0, 0, width, height, function() end, { name = "perf_backdrop" })
	local contentX, contentY = pad, pad
	local contentW = width - pad * 2
	ui:print(t("Performance Monitor"), contentX, contentY, theme.text, "heading")
	local titleH = ui.fonts.heading:getHeight()
	local btnW = UI.px(96)
	local closeW = UI.px(84)
	local bx = contentX + contentW - closeW
	ui:button("Close", bx, contentY - UI.px(2), closeW, tokens.size.controlSm, function() self:close() end, { variant = "secondary", small = true, name = "perf_close" })
	bx = bx - btnW - UI.px(8)
	local pauseLabel = self.paused and "Resume" or "Pause"
	ui:button(pauseLabel, bx, contentY - UI.px(2), btnW, tokens.size.controlSm, function() self.paused = not self.paused end, { variant = "secondary", small = true, name = "perf_pause" })
	bx = bx - btnW - UI.px(8)
	ui:button("Clear", bx, contentY - UI.px(2), btnW, tokens.size.controlSm, function() self:clear() end, { variant = "subtle", small = true, name = "perf_clear" })
	local subY = contentY + titleH + UI.px(6)
	ui:wrapText(t("Samples: %d / %d   Engine, script callback and frame times are milliseconds; Lua memory is KB (collectgarbage count).", #self.samples, self.capacity), contentX, subY, contentW - UI.px(140), theme.textMuted, "small")
	local gridTop = subY + ui.fonts.small:getHeight() + UI.px(18)
	local gridBottom = height - pad
	local gapX, gapY = UI.px(16), UI.px(16)
	local cardW = math.floor((contentW - gapX) * 0.5)
	local cardH = math.floor((gridBottom - gridTop - gapY) * 0.5)
	for i, def in ipairs(SERIES) do
		local col = (i - 1) % 2
		local row = math.floor((i - 1) / 2)
		local cx = contentX + col * (cardW + gapX)
		local cy = gridTop + row * (cardH + gapY)
		ui:rect(cx, cy, cardW, cardH, tokens.radius.md, theme.surfaceSubtle)
		ui:strokeRect(cx, cy, cardW, cardH, tokens.radius.md, theme.border, tokens.borderWidth)
		ui:print(t(def.label), cx + UI.px(14), cy + UI.px(12), theme.text, "subtitle")
		local cur, avg, max = self:stats(def.key)
		local statText = string.format("%s %.3f  %s %.3f  %s %.3f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
		ui:print(ui:fitText(statText, "small", cardW - UI.px(28), true), cx + UI.px(14), cy + UI.px(12) + ui.fonts.subtitle:getHeight() + UI.px(4), theme.textMuted, "small", true)
		local chartX = cx + UI.px(14)
		local chartY = cy + UI.px(12) + ui.fonts.subtitle:getHeight() + ui.fonts.small:getHeight() + UI.px(20)
		local chartW = cardW - UI.px(28)
		local chartH = cy + cardH - chartY - UI.px(22)
		if chartH < UI.px(24) then chartH = UI.px(24) end
		ui:strokeRect(chartX, chartY, chartW, chartH, tokens.radius.sm, theme.border, UI.px(1))
		local scaleMax = math.max(max, def.minMax)
		local samples = self.samples
		local n = #samples
		if n > 1 then
			local prevX, prevY = nil, nil
			for si = 1, n do
				local sx = chartX + (si - 1) / (self.capacity - 1) * chartW
				local value = samples[si][def.key] or 0
				local sy = chartY + chartH - math.min(1, value / scaleMax) * chartH
				if prevX then
					love.graphics.setLineWidth(UI.px(1.5))
					love.graphics.setColor(theme.action[1], theme.action[2], theme.action[3], 0.95)
					love.graphics.line(prevX, prevY, sx, sy)
				end
				prevX, prevY = sx, sy
			end
		end
		ui:print(string.format("0 .. %.3f %s", scaleMax, def.unit), chartX, chartY + chartH + UI.px(4), theme.textMuted, "small", true)
	end
end

return Performance
