-- Performance monitor overlay: floating panel with frame, engine, script, FPS,
-- memory, GC and engine allocation history.
local UI = require("ui")
local I18n = require("i18n")
local t = I18n.t
local Performance = {}
Performance.__index = Performance

local SERIES = {
	{ key = "script", label = "Script callbacks", unit = "ms", minMax = 0.1, signed = false },
	{ key = "engine", label = "Engine physics", unit = "ms", minMax = 0.1, signed = false },
	{ key = "frame", label = "Frame total", unit = "ms", minMax = 1, signed = false },
	{ key = "fps", label = "FPS", unit = "fps", minMax = 1, signed = false },
	{ key = "memory", label = "Lua memory", unit = "MB", minMax = 4, signed = false },
	{ key = "alloc", label = "Memory delta", unit = "MB/frame", minMax = 0.02, signed = true },
	{ key = "engineAlloc", label = "Engine allocation", unit = "MB/frame", minMax = 0.02, signed = false },
	{ key = "gcRate", label = "Reclaimed by GC", unit = "MB/s", minMax = 0.02, signed = false },
}
Performance.SERIES = SERIES
Performance.STAT_MODES = { all = true, min = true, avg = true, max = true }
Performance.MAX_SAMPLE_MS = 60000

local function finiteNumber(value)
	return type(value) == "number" and value == value and value ~= math.huge and value ~= -math.huge
end

function Performance.new(app)
	local self = setmetatable({}, Performance)
	self.app = app
	self.open = false
	self.paused = false
	self.capacity = 240
	self.samples = {}
	self.accumEngine = 0
	self.accumScript = 0
	self.accumEngineAllocKB = 0
	self.sampleEngine = 0
	self.sampleScript = 0
	self.sampleEngineAllocKB = 0
	self.sampleFrame = 0
	self.sampleDt = 0
	self.sampleReclaimed = 0
	self.sampleFrames = 0
	self.frameStart = nil
	self.previousMemoryMB = nil
	self.samplePreviousMemoryMB = nil
	self.lastFrameTime = nil
	self.windowElapsed = 0
	self.totalReclaimedMB = 0
	self.totalEngineAllocMB = 0
	self.gcEvents = 0
	self.peakMemoryMB = 0
	self.totalTime = 0
	self.sampleMs = 0
	self.statMode = "all"
	self.buttons = {}
	self.scaleState = {}
	app.performance = self
	return self
end

function Performance:beginFrame()
	self.accumEngine = 0
	self.accumScript = 0
	self.accumEngineAllocKB = 0
	self.frameStart = self.app:now()
end

-- allocatedKB is optional: engine garbage allocation measured around the
-- physics tick (collectgarbage("count") before/after). Callers that only
-- measure time remain compatible.
function Performance:addEngine(ms, allocatedKB)
	self.accumEngine = self.accumEngine + (tonumber(ms) or 0)
	if allocatedKB then
		local kb = tonumber(allocatedKB) or 0
		if kb > 0 then self.accumEngineAllocKB = self.accumEngineAllocKB + kb end
	end
end

function Performance:addScript(ms)
	self.accumScript = self.accumScript + (tonumber(ms) or 0)
end

function Performance:setSampleMs(ms)
	if not finiteNumber(ms) or ms < 0 or ms > Performance.MAX_SAMPLE_MS then
		return false, "sample interval must be between 0 and " .. tostring(Performance.MAX_SAMPLE_MS) .. " ms"
	end
	self.sampleMs = ms
	return true
end

function Performance:setStatMode(mode)
	if not Performance.STAT_MODES[mode] then
		return false, "unknown stat mode " .. tostring(mode)
	end
	self.statMode = mode
	return true
end

function Performance:emitSample(now, frameMs, memoryKB, dt)
	local memoryMB = (tonumber(memoryKB) or 0) / 1024
	local alloc, reclaimed, gcRate = 0, 0, 0
	if self.samplePreviousMemoryMB then
		alloc = (memoryMB - self.samplePreviousMemoryMB) / math.max(1, self.sampleFrames)
	end
	reclaimed = self.sampleReclaimed
	if reclaimed > 0 and dt > 0 then gcRate = reclaimed / dt end
	self.samplePreviousMemoryMB = memoryMB
	local engineAllocMB = self.sampleEngineAllocKB / 1024
	local fps = dt > 0 and self.sampleFrames / dt or 0
	local samples = self.samples
	samples[#samples + 1] = {
		script = self.sampleScript,
		engine = self.sampleEngine,
		frame = frameMs,
		fps = fps,
		frames = self.sampleFrames,
		memory = memoryMB,
		alloc = alloc,
		engineAlloc = engineAllocMB,
		reclaimed = reclaimed,
		gcRate = gcRate,
		dt = dt,
	}
	if #samples > self.capacity then table.remove(samples, 1) end
	self.sampleEngine, self.sampleScript, self.sampleEngineAllocKB = 0, 0, 0
	self.sampleFrame, self.sampleDt, self.sampleReclaimed = 0, 0, 0
	self.sampleFrames = 0
	self.windowElapsed = 0
end

function Performance:finishFrame(frameMs, memoryKB, dtSeconds)
	if self.paused then return end
	local now = self.app:now()
	local dt = tonumber(dtSeconds)
	if not dt then dt = now - (self.lastFrameTime or self.frameStart or now) end
	self.lastFrameTime = now
	if dt <= 0 then dt = 1 / 60 end
	self.totalTime = self.totalTime + dt
	self.windowElapsed = self.windowElapsed + dt
	self.totalEngineAllocMB = self.totalEngineAllocMB + self.accumEngineAllocKB / 1024
	local memoryMB = (tonumber(memoryKB) or 0) / 1024
	local reclaimed = 0
	if self.previousMemoryMB then
		local delta = memoryMB - self.previousMemoryMB
		if delta < 0 then
			reclaimed = -delta
		end
	end
	-- Take peaks and count observed drops before averaging or skipping a frame.
	if memoryMB > self.peakMemoryMB then self.peakMemoryMB = memoryMB end
	if reclaimed >= 0.001 then
		self.gcEvents = self.gcEvents + 1
		self.totalReclaimedMB = self.totalReclaimedMB + reclaimed
	end
	if self.samplePreviousMemoryMB == nil then self.samplePreviousMemoryMB = memoryMB end
	self.previousMemoryMB = memoryMB
	self.sampleEngine = self.sampleEngine + self.accumEngine
	self.sampleScript = self.sampleScript + self.accumScript
	self.sampleEngineAllocKB = self.sampleEngineAllocKB + self.accumEngineAllocKB
	self.sampleFrame = self.sampleFrame + (tonumber(frameMs) or 0)
	self.sampleDt = self.sampleDt + dt
	self.sampleReclaimed = self.sampleReclaimed + reclaimed
	self.sampleFrames = self.sampleFrames + 1
	if self.sampleMs > 0 then
		-- Time-based sampling: emit one aggregated sample per interval. Times
		-- are averaged per frame so the graphs stay in ms/frame units, and
		-- the sub-interval remainder is carried so the cadence stays accurate.
		local interval = self.sampleMs / 1000
		if self.sampleDt + 1e-6 < interval then return end
		local frames = math.max(1, self.sampleFrames)
		local sampleDt = self.sampleDt
		local elapsed = self.windowElapsed
		self.sampleEngine = self.sampleEngine / frames
		self.sampleScript = self.sampleScript / frames
		self.sampleEngineAllocKB = self.sampleEngineAllocKB / frames
		local avgFrame = self.sampleFrame / frames
		self:emitSample(now, avgFrame, memoryKB, elapsed)
		self.sampleDt = math.max(0, sampleDt - math.floor((sampleDt + 1e-6) / interval) * interval)
		self.sampleFrames = 0
		return
	end
	local sampleDt = dt
	self:emitSample(now, tonumber(frameMs) or 0, memoryKB, sampleDt)
end

function Performance:stats(key)
	local samples = self.samples
	local n = #samples
	if n == 0 then return 0, 0, 0, 0 end
	local sum, max, min = 0, nil, nil
	for i = 1, n do
		local v = samples[i][key] or 0
		sum = sum + v
		if not max or v > max then max = v end
		if not min or v < min then min = v end
	end
	return samples[n][key] or 0, sum / n, max, min
end

-- Aggregate the displayed samples into a fixed number of buckets so the chart
-- can draw minimum, average and maximum curves (statMode "all") or one of them.
function Performance:buckets(key, count)
	count = math.max(1, count or 60)
	local out = { min = {}, avg = {}, max = {} }
	local n = #self.samples
	if n == 0 then return out, 0, 0 end
	-- Fixed bucket width (independent of n): samples scroll left one stable slot
	-- per emitted sample instead of being re-bucketed every frame (which made
	-- the whole curve jump/flicker).
	local per = math.max(1, math.ceil(self.capacity / count))
	if n < per then per = 1 end
	local countActual = math.ceil(n / per)
	local span = math.max(1, self.capacity - 1)
	for b = 1, countActual do
		local first = (b - 1) * per + 1
		local last = math.min(n, first + per - 1)
		local sum, mn, mx = 0, nil, nil
		for i = first, last do
			local v = self.samples[i][key] or 0
			sum = sum + v
			if not mn or v < mn then mn = v end
			if not mx or v > mx then mx = v end
		end
		local avg = sum / (last - first + 1)
		local x = 1 - (n - (first + last) * 0.5) / span
		out.min[b] = { x = x, min = mn, avg = avg, max = mx }
		out.avg[b] = { x = x, min = mn, avg = avg, max = mx }
		out.max[b] = { x = x, min = mn, avg = avg, max = mx }
	end
	return out, countActual, per
end

function Performance:summary()
	local frames, elapsed, frameMs, engineMs = 0, 0, 0, 0
	for i = 1, #self.samples do
		local sample = self.samples[i]
		local count = sample.frames or 1
		frames = frames + count
		elapsed = elapsed + (sample.dt or 0)
		frameMs = frameMs + sample.frame * count
		engineMs = engineMs + sample.engine * count
	end
	local avgFrame = frames > 0 and frameMs / frames or 0
	local avgEngine = frames > 0 and engineMs / frames or 0
	local fps = elapsed > 0 and frames / elapsed or 0
	local share = avgFrame > 0 and (avgEngine / avgFrame) * 100 or 0
	return {
		fps = fps,
		avgFrameMs = avgFrame,
		avgEngineMs = avgEngine,
		engineShare = share,
		peakMemoryMB = self.peakMemoryMB,
		reclaimedMB = self.totalReclaimedMB,
		gcEvents = self.gcEvents,
		engineAllocMB = self.totalEngineAllocMB,
		engineAllocRate = self.totalTime > 0 and (self.totalEngineAllocMB / self.totalTime) or 0,
		samples = #self.samples,
		capacity = self.capacity,
		uptime = self.totalTime,
		sampleMs = self.sampleMs,
		statMode = self.statMode,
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
	self.samplePreviousMemoryMB = nil
	self.lastFrameTime = nil
	self.windowElapsed = 0
	self.sampleEngine, self.sampleScript, self.sampleEngineAllocKB = 0, 0, 0
	self.sampleFrame, self.sampleDt, self.sampleReclaimed = 0, 0, 0
	self.sampleFrames = 0
	self.totalReclaimedMB = 0
	self.totalEngineAllocMB = 0
	self.gcEvents = 0
	self.peakMemoryMB = 0
	self.totalTime = 0
	self.scaleState = {}
end

function Performance:mousepressed(x, y, button)
	local ui = self.app.ui
	local hit = ui:hitAt(x, y)
	if ui.activeField and hit and not hit.isField then ui:commitField()
	elseif ui.activeField and not hit then ui:commitField() end
	if hit then
		if button == 1 then
			if hit.scroll then
				self.app:beginScrollDrag(hit.scroll, y)
				return true
			end
			if hit.onClick then hit.onClick() end
		end
		return true
	end
	return true
end

function Performance:keypressed(key)
	local ui = self.app.ui
	if ui and ui.activeField then return ui:keypressed(key) end
	if key == "escape" then self:close(); return true end
	if key == "p" then self.paused = not self.paused; return true end
	return false
end

local function statFormat(def, cur, avg, max)
	if def.signed then
		return string.format("%s %+.4f  %s %+.4f  %s %+.4f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	elseif def.unit == "MB" or def.unit == "MB/s" then
		return string.format("%s %.3f  %s %.3f  %s %.3f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	elseif def.unit == "fps" then
		return string.format("%s %.1f  %s %.1f  %s %.1f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	else
		return string.format("%s %.3f  %s %.3f  %s %.3f  %s", t("Now"), cur, t("Avg"), avg, t("Max"), max, def.unit)
	end
end

local function niceCeil(value)
	if not finiteNumber(value) or value <= 0 then return 1 end
	local exponent = math.floor(math.log(value, 10))
	local base = 10 ^ exponent
	local fraction = value / base
	local nice
	if fraction <= 1 then nice = 1
	elseif fraction <= 2 then nice = 2
	elseif fraction <= 5 then nice = 5
	else nice = 10 end
	return nice * base
end

local function drawChart(self, ui, theme, tokens, def, cx, cy, cardW, cardH)
	ui:rect(cx, cy, cardW, cardH, tokens.radius.md, theme.surface)
	ui:strokeRect(cx, cy, cardW, cardH, tokens.radius.md, theme.border, tokens.borderWidth)
	ui:print(t(def.label), cx + UI.px(14), cy + UI.px(10), theme.text, "subtitle")
	local cur, avg, max, min = self:stats(def.key)
	local statText = statFormat(def, cur, avg, max)
	ui:print(ui:fitText(statText, "small", cardW - UI.px(28), true), cx + UI.px(14), cy + UI.px(10) + ui.fonts.subtitle:getHeight() + UI.px(3), theme.textMuted, "small", true)
	local chartX = cx + UI.px(14)
	local chartY = cy + UI.px(10) + ui.fonts.subtitle:getHeight() + ui.fonts.small:getHeight() + UI.px(16)
	local chartW = cardW - UI.px(28)
	local chartH = cy + cardH - chartY - UI.px(22)
	if chartH < UI.px(16) then chartH = UI.px(16) end
	ui:strokeRect(chartX, chartY, chartW, chartH, tokens.radius.sm, theme.border, UI.px(1))
	local mode = self.statMode
	local buckets, bucketCount = self:buckets(def.key, 60)
	local targetMax = def.minMax or 0.1
	local signedAbs = 0
	for b = 1, bucketCount do
		local point = buckets.max[b]
		if def.signed then
			signedAbs = math.max(signedAbs, math.abs(point.min), math.abs(point.max))
		else
			targetMax = math.max(targetMax, point.max)
		end
	end
	if def.signed then targetMax = math.max(signedAbs, def.minMax or 0.02) end
	local target = niceCeil(targetMax)
	-- Stable auto-scale: expand immediately, shrink gradually (hysteresis) so
	-- the axis and curve do not flicker around transient spikes.
	local state = self.scaleState[def.key]
	local now = self.app:now()
	if not state or not finiteNumber(state.max) or state.max <= 0 then
		state = { max = target, lastTime = now }
		self.scaleState[def.key] = state
	else
		local dt = now - (state.lastTime or now)
		if dt < 0 or dt > 0.5 then dt = 0.5 end
		state.lastTime = now
		if target >= state.max then
			state.max = target
		else
			local decay = 0.15 * dt
			if decay > 0.6 then decay = 0.6 end
			local candidate = state.max + (target - state.max) * decay
			if candidate - target < target * 0.03 then candidate = target end
			state.max = candidate
		end
	end
	local scaleMax = state.max
	local function mapY(value)
		if def.signed then
			local norm = math.max(-1, math.min(1, value / scaleMax))
			return chartY + chartH * 0.5 - norm * chartH * 0.5
		end
		return chartY + chartH - math.max(0, math.min(1, value / scaleMax)) * chartH
	end
	if def.signed then
		love.graphics.setLineWidth(UI.px(1))
		local bs = theme.borderStrong
		love.graphics.setColor(bs[1], bs[2], bs[3], 0.6)
		love.graphics.line(chartX, chartY + chartH * 0.5, chartX + chartW, chartY + chartH * 0.5)
	end
	local lineColors = {
		min = theme.success,
		avg = theme.action,
		max = theme.warning,
	}
	local modes = mode == "all" and { "min", "avg", "max" } or { mode }
	local oldScissorX, oldScissorY, oldScissorW, oldScissorH = love.graphics.getScissor()
	love.graphics.setScissor(chartX, chartY, chartW, chartH)
	if bucketCount > 1 then
		for _, statName in ipairs(modes) do
			local lineColor = lineColors[statName] or theme.action
			love.graphics.setLineWidth(UI.px(statName == "avg" and 1.8 or 1.2))
			love.graphics.setColor(lineColor[1], lineColor[2], lineColor[3], statName == "avg" and 0.95 or 0.75)
			local prevX, prevY = nil, nil
			for b = 1, bucketCount do
				local point = buckets[statName][b]
				local sx = chartX + point.x * chartW
				local sy = mapY(point[statName])
				if prevX then love.graphics.line(prevX, prevY, sx, sy) end
				prevX, prevY = sx, sy
			end
		end
	end
	love.graphics.setScissor(oldScissorX, oldScissorY, oldScissorW, oldScissorH)
	local axisText
	if def.signed then
		axisText = string.format("%+.4f ~ %+.4f %s", -scaleMax, scaleMax, def.unit)
	else
		axisText = string.format("0 ~ %.4g %s", scaleMax, def.unit)
	end
	ui:print(axisText, chartX, chartY + chartH + UI.px(3), theme.textMuted, "small", true)
	-- Legend for the selected statistic(s).
	local legendX = cx + cardW - UI.px(14)
	local legendItems = mode == "all" and { "min", "avg", "max" } or { mode }
	for i = #legendItems, 1, -1 do
		local statName = legendItems[i]
		local label = t(string.upper(statName))
		local w = ui.fonts.small:getWidth(label)
		legendX = legendX - w
		ui:print(label, legendX, cy + UI.px(10), lineColors[statName] or theme.textMuted, "small", true)
		legendX = legendX - UI.px(10)
	end
end

function Performance:draw()
	local app = self.app
	local ui, theme, tokens = app.ui, UI.theme, UI.tokens
	local width, height = love.graphics.getDimensions()
	local panelW = math.min(UI.px(1220), width - UI.px(44))
	local panelH = math.min(UI.px(820), height - UI.px(44))
	local panelX = math.floor((width - panelW) * 0.5)
	local panelY = math.floor((height - panelH) * 0.5)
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
	-- Statistics selector and sampling-rate control.
	local ctrlY = subY + ui.fonts.small:getHeight() + UI.px(8)
	local modeLabels = { { "min", "Min" }, { "avg", "Avg" }, { "max", "Max" }, { "all", "All" } }
	local modeW = UI.px(54)
	local modeBtnX = contentX
	for i = 1, #modeLabels do
		local item = modeLabels[i]
		ui:button(item[2], modeBtnX, ctrlY, modeW, tokens.size.controlSm, function() self:setStatMode(item[1]) end, {
			variant = "segment", active = self.statMode == item[1], small = true, name = "perf_stat_" .. item[1], padX = 4,
		})
		modeBtnX = modeBtnX + modeW + UI.px(4)
	end
	local sampleLabelW = UI.px(104)
	local sampleFieldW = UI.px(96)
	local sampleW = sampleLabelW + sampleFieldW
	local sampleX = modeBtnX + UI.px(10)
	local sampleY = ctrlY + math.floor((tokens.size.controlSm - tokens.size.field) * 0.5)
	local controlsBottom = ctrlY + tokens.size.controlSm
	if sampleX + sampleW > contentX + contentW then
		sampleX = contentX
		sampleY = ctrlY + tokens.size.controlSm + UI.px(4)
		controlsBottom = sampleY + tokens.size.field
	else
		controlsBottom = math.max(controlsBottom, sampleY + tokens.size.field)
	end
	ui:fieldRow("Sample (ms)", "perf_sample_ms", string.format("%.1f", self.sampleMs), sampleX, sampleY, sampleW, sampleLabelW, function(text)
		if app.setPerformanceSampleMs then app:setPerformanceSampleMs(text) else
			local value = tonumber((tostring(text):gsub("^%s+", ""):gsub("%s+$", "")))
			if value then self:setSampleMs(value) end
		end
	end)
	local hintY = controlsBottom + UI.px(3)
	ui:print(t("0 = every frame"), contentX, hintY, theme.textMuted, "small")
	-- Summary strip.
	local sumY = hintY + ui.fonts.small:getHeight() + UI.px(6)
	local summary = self:summary()
	local summaryText = string.format(
		"%s %.1f   %s %.3f ms   %s %.1f%%   %s %.2f MB   %s %.2f MB   %s %d   %s %.3f MB/s",
		t("FPS"), summary.fps, t("Engine avg"), summary.avgEngineMs, t("Engine share"), summary.engineShare,
		t("Peak memory"), summary.peakMemoryMB, t("GC reclaimed"), summary.reclaimedMB, t("GC events"), summary.gcEvents,
		t("Engine alloc"), summary.engineAllocRate
	)
	ui:print(ui:fitText(summaryText, "small", contentW, true), contentX, sumY, theme.textSecondary, "small", true)
	local gridTop = sumY + ui.fonts.small:getHeight() + UI.px(6)
	local gridBottom = panelY + panelH - pad - ui.fonts.small:getHeight() - UI.px(4)
	local cols, gapX, gapY = 3, UI.px(10), UI.px(10)
	local rows = 3
	local cardW = math.floor((contentW - gapX * (cols - 1)) / cols)
	local cardH = math.floor((gridBottom - gridTop - gapY * (rows - 1)) / rows)
	for i, def in ipairs(SERIES) do
		local col = (i - 1) % cols
		local row = math.floor((i - 1) / cols)
		local cx = contentX + col * (cardW + gapX)
		local cy = gridTop + row * (cardH + gapY)
		drawChart(self, ui, theme, tokens, def, cx, cy, cardW, cardH)
	end
	local hint = t("P pause/resume | Esc close | Min/Avg/Max curves are bucket statistics; sample interval 0 records every frame. No forced GC.")
	ui:print(ui:fitText(hint, "small", contentW, true), contentX, panelY + panelH - pad - ui.fonts.small:getHeight() + UI.px(2), theme.textMuted, "small", true)
end

return Performance
