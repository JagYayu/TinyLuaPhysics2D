-- Performance monitor overlay: floating panel with frame, engine, script, memory and GC history.
local UI = require("ui")
local I18n = require("i18n")
local t = I18n.t
local Performance = {}
Performance.__index = Performance

local SERIES = {
	{ key = "script", label = "Script callbacks", unit = "ms", minMax = 0.1, signed = false },
	{ key = "engine", label = "Engine physics", unit = "ms", minMax = 0.1, signed = false },
	{ key = "frame", label = "Frame total", unit = "ms", minMax = 1, signed = false },
	{ key = "memory", label = "Lua memory", unit = "MB", minMax = 4, signed = false },
	{ key = "alloc", label = "Memory delta", unit = "MB/frame", minMax = 0.02, signed = true },
	{ key = "gcRate", label = "Reclaimed by GC", unit = "MB/s", minMax = 0.02, signed = false },
}
Performance.SERIES = SERIES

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
	self.previousMemoryMB = nil
	self.lastSampleTime = nil
	self.totalReclaimedMB = 0
	self.gcEvents = 0
	self.peakMemoryMB = 0
	self.totalTime = 0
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

function Performance:finishFrame(frameMs, memoryKB, dtSeconds)
	if self.paused then return end
	local now = self.app:now()
	local dt = tonumber(dtSeconds)
	if not dt then dt = self.lastSampleTime and (now - self.lastSampleTime) or (1 / 60) end
	if dt <= 0 then dt = 1 / 60 end
	if dt > 0.25 then dt = 0.25 end
	self.lastSampleTime = now
	local memoryMB = (tonumber(memoryKB) or 0) / 1024
	local alloc, reclaimed, gcRate = 0, 0, 0
	if self.previousMemoryMB then
		alloc = memoryMB - self.previousMemoryMB
		if alloc < 0 then
			reclaimed = -alloc
			self.totalReclaimedMB = self.totalReclaimedMB + reclaimed
			if reclaimed >= 0.001 then self.gcEvents = self.gcEvents + 1 end
			gcRate = reclaimed / dt
		end
	end
	self.previousMemoryMB = memoryMB
	if memoryMB > self.peakMemoryMB then self.peakMemoryMB = memoryMB end
	self.totalTime = self.totalTime + dt
	local samples = self.samples
	samples[#samples + 1] = {
		script = self.accumScript,
		engine = self.accumEngine,
		frame = frameMs or 0,
		memory = memoryMB,
		alloc = alloc,
		reclaimed = reclaimed,
		gcRate = gcRate,
		dt = dt,
	}
	if #samples > self.capacity then table.remove(samples, 1) end
end

function Performance:stats(key)
	local samples = self.samples
	local n = #samples
	if n == 0 then return 0, 0, 0, 0 end
	local sum, max, min = 0, 0, 0
	for i = 1, n do
		local v = samples[i][key] or 0
		sum = sum + v
		if v > max then max = v end
		if v < min then min = v end
	end
	return samples[n][key] or 0, sum / n, max, min
end

function Performance:summary()
	local _, avgFrame = self:stats("frame")
	local _, avgEngine = self:stats("engine")
	local fps = avgFrame > 0 and 1000 / avgFrame or 0
	local share = avgFrame > 0 and (avgEngine / avgFrame) * 100 or 0
	return {
		fps = fps,
		avgFrameMs = avgFrame,
		avgEngineMs = avgEngine,
		engineShare = share,
		peakMemoryMB = self.peakMemoryMB,
		reclaimedMB = self.totalReclaimedMB,
		gcEvents = self.gcEvents,
		samples = #self.samples,
		capacity = self.capacity,
		uptime = self.totalTime,
	}
end

function Performance:toggle()
	self.open = not self.open
end

function Performance:close()
	self.open = false
end

function Performance:clear()
	for i = #self.samples, 1, -1 do self.samples[i] = nil end
	self.previousMemoryMB = nil
	self.lastSampleTime = nil
	self.totalReclaimedMB = 0
	self.gcEvents = 0
	self.peakMemoryMB = 0
	self.totalTime = 0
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

local function drawChart(self, ui, theme, tokens, def, cx, cy, cardW, cardH)
	ui:rect(cx, cy, cardW, cardH, tokens.radius.md, theme.surface)
	ui:strokeRect(cx, cy, cardW, cardH, tokens.radius.md, theme.border, tokens.borderWidth)
	ui:print(t(def.label), cx + UI.px(14), cy + UI.px(12), theme.text, "subtitle")
	local cur, avg, max, min = self:stats(def.key)
	local statText
	if def.signed then
		statText = string.format("%s %+.4f  %s %+.4f  %s %.4f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	elseif def.unit == "MB" then
		statText = string.format("%s %.3f  %s %.3f  %s %.3f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	elseif def.unit == "MB/s" then
		statText = string.format("%s %.4f  %s %.4f  %s %.4f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	else
		statText = string.format("%s %.3f  %s %.3f  %s %.3f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	end
	ui:print(ui:fitText(statText, "small", cardW - UI.px(28), true), cx + UI.px(14), cy + UI.px(12) + ui.fonts.subtitle:getHeight() + UI.px(4), theme.textMuted, "small", true)
	local chartX = cx + UI.px(14)
	local chartY = cy + UI.px(12) + ui.fonts.subtitle:getHeight() + ui.fonts.small:getHeight() + UI.px(20)
	local chartW = cardW - UI.px(28)
	local chartH = cy + cardH - chartY - UI.px(22)
	if chartH < UI.px(24) then chartH = UI.px(24) end
	ui:strokeRect(chartX, chartY, chartW, chartH, tokens.radius.sm, theme.border, UI.px(1))
	local scaleMax
	if def.signed then
		scaleMax = math.max(math.abs(max), math.abs(min), def.minMax)
		local zeroY = chartY + chartH * 0.5
		love.graphics.setLineWidth(UI.px(1))
		love.graphics.setColor(theme.borderStrong[1], theme.borderStrong[2], theme.borderStrong[3], 0.6)
		love.graphics.line(chartX, zeroY, chartX + chartW, zeroY)
	else
		scaleMax = math.max(max, def.minMax)
	end
	local samples = self.samples
	local n = #samples
	if n > 1 then
		local prevX, prevY = nil, nil
		for si = 1, n do
			local sx = chartX + (si - 1) / (self.capacity - 1) * chartW
			local value = samples[si][def.key] or 0
			local sy
			if def.signed then
				local norm = math.max(-1, math.min(1, value / scaleMax))
				sy = chartY + chartH * 0.5 - norm * chartH * 0.5
			else
				sy = chartY + chartH - math.min(1, value / scaleMax) * chartH
			end
			if prevX then
				love.graphics.setLineWidth(UI.px(1.5))
				local lineColor = def.key == "gcRate" and theme.success or theme.action
				love.graphics.setColor(lineColor[1], lineColor[2], lineColor[3], 0.95)
				love.graphics.line(prevX, prevY, sx, sy)
			end
			prevX, prevY = sx, sy
		end
	end
	local axisText
	if def.signed then
		axisText = string.format("%+.4f .. %+.4f %s", -scaleMax, scaleMax, def.unit)
	else
		axisText = string.format("0 .. %.4g %s", scaleMax, def.unit)
	end
	ui:print(axisText, chartX, chartY + chartH + UI.px(4), theme.textMuted, "small", true)
end

function Performance:draw()
	local app = self.app
	local ui, theme, tokens = app.ui, UI.theme, UI.tokens
	local width, height = love.graphics.getDimensions()
	local panelW = math.min(UI.px(1180), width - UI.px(56))
	local panelH = math.min(UI.px(790), height - UI.px(56))
	local panelX = math.floor((width - panelW) * 0.5)
	local panelY = math.floor((height - panelH) * 0.5)
	-- Dim the editor behind the floating panel instead of replacing the page.
	love.graphics.push("all")
	love.graphics.setColor(0, 0, 0, 0.42)
	love.graphics.rectangle("fill", 0, 0, width, height)
	love.graphics.pop()
	ui:addHit(0, 0, width, height, function() end, { name = "perf_backdrop" })
	ui:rect(panelX + UI.px(4), panelY + UI.px(6), panelW, panelH, tokens.radius.md, { 0, 0, 0, 0.25 })
	ui:rect(panelX, panelY, panelW, panelH, tokens.radius.md, theme.surfaceSubtle)
	ui:strokeRect(panelX, panelY, panelW, panelH, tokens.radius.md, theme.borderStrong, tokens.borderWidth)
	local pad = UI.px(18)
	local contentX, contentY = panelX + pad, panelY + pad
	local contentW = panelW - pad * 2
	ui:print(t("Performance Monitor"), contentX, contentY, theme.text, "heading")
	local titleH = ui.fonts.heading:getHeight()
	local btnW = UI.px(86)
	local closeW = UI.px(78)
	local btnH = tokens.size.controlSm
	local bx = panelX + panelW - pad - closeW
	ui:button("Close", bx, contentY - UI.px(2), closeW, btnH, function() self:close() end, { variant = "secondary", small = true, name = "perf_close" })
	bx = bx - btnW - UI.px(8)
	local pauseLabel = self.paused and "Resume" or "Pause"
	ui:button(pauseLabel, bx, contentY - UI.px(2), btnW, btnH, function() self.paused = not self.paused end, { variant = "secondary", small = true, name = "perf_pause" })
	bx = bx - btnW - UI.px(8)
	ui:button("Clear", bx, contentY - UI.px(2), btnW, btnH, function() self:clear() end, { variant = "subtle", small = true, name = "perf_clear" })
	local subY = contentY + titleH + UI.px(4)
	ui:wrapText(t("Samples: %d / %d   Engine, script callback and frame times are milliseconds; memory and GC values are MB (collectgarbage count, no forced GC).", #self.samples, self.capacity), contentX, subY, contentW - UI.px(260), theme.textMuted, "small")
	if self.paused then
		ui:print(t("Paused"), panelX + panelW - pad - UI.px(250), subY, theme.warning, "small")
	end
	-- Summary strip.
	local sumY = subY + ui.fonts.small:getHeight() + UI.px(8)
	local summary = self:summary()
	local summaryText = string.format(
		"%s %.1f   %s %.3f ms   %s %.1f%%   %s %.2f MB   %s %.2f MB   %s %d   %s %.1f s",
		t("FPS"), summary.fps, t("Engine avg"), summary.avgEngineMs, t("Engine share"), summary.engineShare,
		t("Peak memory"), summary.peakMemoryMB, t("GC reclaimed"), summary.reclaimedMB, t("GC events"), summary.gcEvents,
		t("Uptime"), summary.uptime
	)
	ui:print(ui:fitText(summaryText, "small", contentW, true), contentX, sumY, theme.textSecondary, "small", true)
	local gridTop = sumY + ui.fonts.small:getHeight() + UI.px(12)
	local gridBottom = panelY + panelH - pad
	local cols, gapX, gapY = 3, UI.px(12), UI.px(12)
	local cardW = math.floor((contentW - gapX * (cols - 1)) / cols)
	local cardH = math.floor((gridBottom - gridTop - gapY) / 2)
	for i, def in ipairs(SERIES) do
		local col = (i - 1) % cols
		local row = math.floor((i - 1) / cols)
		local cx = contentX + col * (cardW + gapX)
		local cy = gridTop + row * (cardH + gapY)
		drawChart(self, ui, theme, tokens, def, cx, cy, cardW, cardH)
	end
	local hint = t("P pause/resume | Esc close | Memory delta is the signed change per frame; GC reclaimed is detected when Lua memory drops. No forced GC.")
	ui:print(ui:fitText(hint, "small", contentW, true), contentX, panelY + panelH - pad + UI.px(2), theme.textMuted, "small", true)
end

return Performance
