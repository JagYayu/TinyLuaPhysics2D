-- UTF-8 safe caret and truncation helpers. Caret columns are byte positions
-- between characters (1 .. #text + 1), matching Lua string indexing.
local Utf8 = {}

local function isLead(b)
	return b ~= nil and (b < 128 or b >= 192)
end

function Utf8.prevIndex(text, col)
	if col <= 1 then return 1 end
	local i = math.min(col - 1, #text)
	while i > 1 do
		local b = text:byte(i)
		if isLead(b) then break end
		i = i - 1
	end
	return i
end

function Utf8.nextIndex(text, col)
	local len = #text
	if col > len then return len + 1 end
	local i = col + 1
	while i <= len do
		if isLead(text:byte(i)) then break end
		i = i + 1
	end
	return i
end

function Utf8.truncate(text, maxChars)
	text = tostring(text or "")
	local col, count, len = 1, 0, #text
	while col <= len and count < maxChars do
		col = Utf8.nextIndex(text, col)
		count = count + 1
	end
	return text:sub(1, col - 1)
end

function Utf8.charCount(text)
	local col, count, len = 1, 0, #text
	while col <= len do
		col = Utf8.nextIndex(text, col)
		count = count + 1
	end
	return count
end

return Utf8
