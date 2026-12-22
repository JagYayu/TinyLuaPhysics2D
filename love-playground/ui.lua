-- Minimal immediate-mode UI helpers for the LOVE Physics Playground.
local UI = {}
UI.__index = UI

local T = {
	bg = { 0.086, 0.102, 0.125, 1 },
	panel = { 0.125, 0.145, 0.176, 1 },
	panelAlt = { 0.153, 0.176, 0.212, 1 },
	toolbar = { 0.169, 0.200, 0.243, 1 },
	border = { 0.251, 0.298, 0.357, 1 },
	borderBright = { 0.365, 0.435, 0.525, 1 },
	button = { 0.200, 0.235, 0.286, 1 },
	buttonHover = { 0.275, 0.325, 0.396, 1 },
	buttonActive = { 0.200, 0.545, 0.690, 1 },
	buttonDanger = { 0.545, 0.235, 0.271, 1 },
	buttonGreen = { 0.220, 0.500, 0.345, 1 },
	buttonOrange = { 0.690, 0.455, 0.153, 1 },
	text = { 0.902, 0.933, 0.961, 1 },
	muted = { 0.600, 0.655, 0.725, 1 },
	dim = { 0.427, 0.478, 0.545, 1 },
	accent = { 0.271, 0.718, 0.820, 1 },
	green = { 0.494, 0.776, 0.600, 1 },
	yellow = { 0.973, 0.749, 0.302, 1 },
	red = { 0.878, 0.424, 0.459, 1 },
	magenta = { 0.788, 0.431, 0.824, 1 },
	field = { 0.094, 0.110, 0.133, 1 },
	fieldActive = { 0.114, 0.176, 0.216, 1 },
}
UI.theme = T

function UI.new()
	local self = setmetatable({}, UI)
	self.hits = {}
	self.activeField = nil
	self.clip = nil
	self.clipStack = {}
	self.mouseX = 0
	self.mouseY = 0
	self.fonts = {
		small = love.graphics.newFont(12),
		normal = love.graphics.newFont(14),
		title = love.graphics.newFont(16),
		mono = love.graphics.newFont(12),
	}
	return self
end

function UI:setColor(c)
	love.graphics.setColor(c[1], c[2], c[3], c[4] or 1)
end

function UI:beginFrame()
	self.hits = {}
	self.mouseX, self.mouseY = love.mouse.getPosition()
end

function UI:inRect(x, y, w, h, px, py)
	return px >= x and px <= x + w and py >= y and py <= y + h
end

function UI:addHit(x, y, w, h, onClick, opts)
	if w <= 0 or h <= 0 then return nil end
	local hit = { x = x, y = y, w = w, h = h, onClick = onClick, clip = self.clip, name = opts and opts.name or nil }
	if opts and opts.cursor then hit.cursor = opts.cursor end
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

function UI:pushClip(x, y, w, h)
	self.clipStack[#self.clipStack + 1] = self.clip
	self.clip = { x = x, y = y, w = w, h = h }
	love.graphics.setScissor(x, y, w, h)
end

function UI:popClip()
	local count = #self.clipStack
	self.clip = self.clipStack[count]
	self.clipStack[count] = nil
	if self.clip then
		local c = self.clip
		love.graphics.setScissor(c.x, c.y, c.w, c.h)
	else
		love.graphics.setScissor()
	end
end

function UI:print(text, x, y, color, fontName)
	local font = self.fonts[fontName or "normal"]
	love.graphics.setFont(font)
	self:setColor(color or T.text)
	love.graphics.print(tostring(text), x, y)
end

function UI:printCentered(text, x, y, w, h, color, fontName)
	local font = self.fonts[fontName or "normal"]
	local textWidth = font:getWidth(tostring(text))
	local fontHeight = font:getHeight()
	self:print(text, x + (w - textWidth) * 0.5, y + (h - fontHeight) * 0.5, color, fontName)
end

function UI:fitText(text, fontName, maxWidth)
	text = tostring(text)
	local font = self.fonts[fontName or "normal"]
	if font:getWidth(text) <= maxWidth then return text end
	local suffix = ".."
	local limit = math.max(0, maxWidth - font:getWidth(suffix))
	local count = #text
	while count > 0 and font:getWidth(text:sub(1, count)) > limit do count = count - 1 end
	return text:sub(1, count) .. suffix
end

function UI:button(label, x, y, w, h, onClick, opts)
	opts = opts or {}
	local hovered = not opts.disabled and self:inRect(x, y, w, h, self.mouseX, self.mouseY)
	local bg = opts.bg or T.button
	if opts.active then bg = opts.activeBg or T.buttonActive
	elseif opts.danger then bg = T.buttonDanger
	elseif opts.green then bg = T.buttonGreen
	elseif opts.orange then bg = T.buttonOrange
	elseif opts.disabled then bg = T.panelAlt end
	if hovered and not opts.disabled then
		bg = { math.min(1, bg[1] + 0.07), math.min(1, bg[2] + 0.07), math.min(1, bg[3] + 0.07), 1 }
	end
	self:setColor(bg)
	love.graphics.rectangle("fill", x, y, w, h, 3, 3)
	self:setColor(opts.active and T.accent or T.border)
	love.graphics.setLineWidth(1)
	love.graphics.rectangle("line", x, y, w, h, 3, 3)
	self:printCentered(label, x, y, w, h, opts.disabled and T.dim or T.text, opts.small and "small" or "normal")
	if not opts.disabled and onClick then
		self:addHit(x, y, w, h, onClick, opts.name and opts or { name = label })
	end
	return x + w
end

function UI:toggle(label, x, y, w, checked, onToggle)
	local h = 22
	local hovered = self:inRect(x, y, w, h, self.mouseX, self.mouseY)
	local boxSize = 14
	self:setColor(hovered and T.buttonHover or T.field)
	love.graphics.rectangle("fill", x, y + 4, boxSize, boxSize, 2, 2)
	self:setColor(checked and T.accent or T.borderBright)
	love.graphics.setLineWidth(1)
	love.graphics.rectangle("line", x, y + 4, boxSize, boxSize, 2, 2)
	if checked then
		love.graphics.setLineWidth(2)
		love.graphics.line(x + 3, y + 11, x + 6, y + 14, x + 12, y + 6)
	end
	self:print(label, x + 20, y + 2, T.text, "normal")
	self:addHit(x, y, w, h, onToggle, { name = label })
	return y + h
end

function UI:fieldRow(label, id, text, x, y, w, labelW, onCommit, opts)
	opts = opts or {}
	local h = opts.height or 22
	local boxX = x + labelW
	local boxW = w - labelW
	local active = self.activeField ~= nil and self.activeField.id == id
	self:print(self:fitText(label, "small", labelW - 6), x, y + 3, T.muted, "small")
	self:setColor(active and T.fieldActive or T.field)
	love.graphics.rectangle("fill", boxX, y, boxW, h, 2, 2)
	self:setColor(active and T.accent or T.border)
	love.graphics.setLineWidth(1)
	love.graphics.rectangle("line", boxX, y, boxW, h, 2, 2)
	local display
	if active then
		display = self.activeField.text
	else
		display = tostring(text or "")
	end
	local maxW = boxW - 8
	local font = self.fonts[opts.mono and "mono" or "normal"]
	if font:getWidth(display) > maxW then
		local count = #display
		while count > 0 and font:getWidth(display:sub(#display - count + 1)) > maxW do count = count - 1 end
		display = display:sub(#display - count + 1)
	elseif opts.mono then
		display = display
	end
	self:print(display, boxX + 4, y + 3, opts.disabled and T.dim or T.text, opts.mono and "mono" or "normal")
	if active and (math.floor(love.timer.getTime() * 2) % 2 == 0) then
		local cursorX = boxX + 4 + font:getWidth(display) + 1
		if cursorX < boxX + boxW - 2 then
			self:setColor(T.accent)
			love.graphics.rectangle("fill", cursorX, y + 4, 1, h - 8)
		end
	end
	if not opts.disabled then
		self:addHit(boxX, y, boxW, h, function()
			if self.activeField and self.activeField.id ~= id then self:commitField() end
			if not (self.activeField and self.activeField.id == id) then
				self.activeField = { id = id, text = active and self.activeField.text or tostring(text or ""), onCommit = onCommit }
			end
		end, { isField = true, name = id })
	end
	return y + h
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
	if #self.activeField.text < 200 then
		self.activeField.text = self.activeField.text .. text
	end
end

function UI:keypressed(key)
	if not self.activeField then return false end
	if key == "backspace" then
		local text = self.activeField.text
		if #text > 0 then self.activeField.text = text:sub(1, #text - 1) end
	elseif key == "escape" then
		self.activeField = nil
	elseif key == "return" or key == "kpenter" or key == "tab" then
		self:commitField()
	end
	return true
end

return UI
