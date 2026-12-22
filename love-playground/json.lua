-- Minimal, dependency-free JSON encoder/decoder for playground metadata.
-- Supports objects, arrays, strings (including \uXXXX escapes), finite numbers,
-- booleans and null. Decoding never loads code and rejects trailing data.
local Json = {}
Json.null = setmetatable({}, { __tostring = function() return "null" end })

local function isArray(value)
	local count = 0
	local maxIndex = 0
	for key in pairs(value) do
		if type(key) ~= "number" or key < 1 or key ~= math.floor(key) then return false end
		count = count + 1
		if key > maxIndex then maxIndex = key end
	end
	return count == maxIndex
end

local function escapeString(text)
	local out = { '"' }
	for i = 1, #text do
		local byte = string.byte(text, i)
		local char = string.sub(text, i, i)
		if char == '"' then out[#out + 1] = '\\"'
		elseif char == "\\" then out[#out + 1] = "\\\\"
		elseif char == "\b" then out[#out + 1] = "\\b"
		elseif char == "\f" then out[#out + 1] = "\\f"
		elseif char == "\n" then out[#out + 1] = "\\n"
		elseif char == "\r" then out[#out + 1] = "\\r"
		elseif char == "\t" then out[#out + 1] = "\\t"
		elseif byte < 32 then out[#out + 1] = string.format("\\u%04x", byte)
		else out[#out + 1] = char end
	end
	out[#out + 1] = '"'
	return table.concat(out)
end

local function encodeNumber(value)
	if value ~= value or value == math.huge or value == -math.huge then
		error("cannot encode non-finite number", 0)
	end
	if value == 0 then return "0" end
	if value == math.floor(value) and math.abs(value) < 1e15 then
		return string.format("%d", value)
	end
	return string.format("%.17g", value):gsub(",", ".")
end

local function encodeValue(value, indent, level, seen)
	local valueType = type(value)
	if value == nil or value == Json.null then return "null"
	elseif valueType == "boolean" then return value and "true" or "false"
	elseif valueType == "number" then return encodeNumber(value)
	elseif valueType == "string" then return escapeString(value)
	elseif valueType ~= "table" then
		error("cannot encode " .. valueType .. " value", 0)
	end
	if seen[value] then error("cannot encode cyclic table", 0) end
	seen[value] = true
	local pretty = indent ~= nil
	local pad = pretty and string.rep(" ", (level + 1) * indent) or ""
	local closePad = pretty and string.rep(" ", level * indent) or ""
	local out = {}
	if isArray(value) then
		if #value == 0 then seen[value] = nil; return "[]" end
		out[#out + 1] = "["
		for i = 1, #value do
			local item = value[i]
			if item == nil then item = Json.null end
			out[#out + 1] = (pretty and ("\n" .. pad) or "") .. encodeValue(item, indent, level + 1, seen)
			if i < #value then out[#out + 1] = "," end
		end
		out[#out + 1] = (pretty and ("\n" .. closePad) or "") .. "]"
	else
		local keys = {}
		for key in pairs(value) do
			if type(key) ~= "string" then error("JSON object keys must be strings", 0) end
			keys[#keys + 1] = key
		end
		table.sort(keys)
		if #keys == 0 then seen[value] = nil; return "{}" end
		out[#out + 1] = "{"
		for i = 1, #keys do
			local key = keys[i]
			out[#out + 1] = (pretty and ("\n" .. pad) or "") .. escapeString(key) .. (pretty and ": " or ":") ..
				encodeValue(value[key], indent, level + 1, seen)
			if i < #keys then out[#out + 1] = "," end
		end
		out[#out + 1] = (pretty and ("\n" .. closePad) or "") .. "}"
	end
	seen[value] = nil
	return table.concat(out)
end

function Json.encode(value, opts)
	opts = opts or {}
	local indent = nil
	if opts.indent ~= nil then
		indent = math.floor(tonumber(opts.indent) or 2)
		if indent < 0 then indent = 0 end
		if indent > 8 then indent = 8 end
	end
	return encodeValue(value, indent, 0, {})
end

local function utf8Encode(code)
	if code < 0x80 then
		return string.char(code)
	elseif code < 0x800 then
		return string.char(0xC0 + math.floor(code / 0x40), 0x80 + (code % 0x40))
	elseif code < 0x10000 then
		return string.char(0xE0 + math.floor(code / 0x1000), 0x80 + (math.floor(code / 0x40) % 0x40), 0x80 + (code % 0x40))
	else
		return string.char(0xF0 + math.floor(code / 0x40000), 0x80 + (math.floor(code / 0x1000) % 0x40),
			0x80 + (math.floor(code / 0x40) % 0x40), 0x80 + (code % 0x40))
	end
end

function Json.decode(text)
	if type(text) ~= "string" then return nil, "JSON input must be a string" end
	local length = #text
	local pos = 1

	local function fail(message)
		error(string.format("JSON error at byte %d: %s", pos, message), 0)
	end
	local function skipSpace()
		while pos <= length do
			local byte = string.byte(text, pos)
			if byte == 32 or byte == 9 or byte == 10 or byte == 13 then pos = pos + 1 else break end
		end
	end
	local function parseString()
		if string.sub(text, pos, pos) ~= '"' then fail("expected string") end
		pos = pos + 1
		local out = {}
		while pos <= length do
			local byte = string.byte(text, pos)
			if byte == 34 then pos = pos + 1; return table.concat(out) end
			if byte == 92 then
				pos = pos + 1
				local esc = string.sub(text, pos, pos)
				if esc == '"' or esc == "\\" or esc == "/" then out[#out + 1] = esc; pos = pos + 1
				elseif esc == "b" then out[#out + 1] = "\b"; pos = pos + 1
				elseif esc == "f" then out[#out + 1] = "\f"; pos = pos + 1
				elseif esc == "n" then out[#out + 1] = "\n"; pos = pos + 1
				elseif esc == "r" then out[#out + 1] = "\r"; pos = pos + 1
				elseif esc == "t" then out[#out + 1] = "\t"; pos = pos + 1
				elseif esc == "u" then
					local hex = string.sub(text, pos + 1, pos + 4)
					if not hex:match("^%x%x%x%x$") then fail("invalid unicode escape") end
					local code = tonumber(hex, 16)
					pos = pos + 5
					if code >= 0xD800 and code <= 0xDBFF then
						if string.sub(text, pos, pos + 1) ~= "\\u" then fail("unpaired high surrogate") end
						local lowHex = string.sub(text, pos + 2, pos + 5)
						if not lowHex:match("^%x%x%x%x$") then fail("invalid low surrogate") end
						local low = tonumber(lowHex, 16)
						if low < 0xDC00 or low > 0xDFFF then fail("invalid low surrogate") end
						pos = pos + 6
						code = 0x10000 + (code - 0xD800) * 0x400 + (low - 0xDC00)
					elseif code >= 0xDC00 and code <= 0xDFFF then fail("unpaired low surrogate") end
					out[#out + 1] = utf8Encode(code)
				else fail("invalid escape") end
			elseif byte < 32 then
				fail("unescaped control character in string")
			else
				out[#out + 1] = string.sub(text, pos, pos)
				pos = pos + 1
			end
		end
		fail("unterminated string")
	end
	local parseValue
	local function parseNumber()
		local start = pos
		if string.sub(text, pos, pos) == "-" then pos = pos + 1 end
		if not string.sub(text, pos, pos):match("%d") then fail("invalid number") end
		if string.sub(text, pos, pos) == "0" then pos = pos + 1
		else
			while string.sub(text, pos, pos):match("%d") do pos = pos + 1 end
		end
		if string.sub(text, pos, pos) == "." then
			pos = pos + 1
			if not string.sub(text, pos, pos):match("%d") then fail("invalid number fraction") end
			while string.sub(text, pos, pos):match("%d") do pos = pos + 1 end
		end
		local exp = string.sub(text, pos, pos)
		if exp == "e" or exp == "E" then
			pos = pos + 1
			local sign = string.sub(text, pos, pos)
			if sign == "+" or sign == "-" then pos = pos + 1 end
			if not string.sub(text, pos, pos):match("%d") then fail("invalid number exponent") end
			while string.sub(text, pos, pos):match("%d") do pos = pos + 1 end
		end
		local number = tonumber(string.sub(text, start, pos - 1))
		if not number or number ~= number or number == math.huge or number == -math.huge then fail("number out of range") end
		return number
	end
	parseValue = function(depth)
		if depth > 64 then fail("nesting too deep") end
		skipSpace()
		local char = string.sub(text, pos, pos)
		if char == '"' then return parseString()
		elseif char == "{" then
			pos = pos + 1
			local object = {}
			skipSpace()
			if string.sub(text, pos, pos) == "}" then pos = pos + 1; return object end
			while true do
				skipSpace()
				local key = parseString()
				skipSpace()
				if string.sub(text, pos, pos) ~= ":" then fail("expected ':'") end
				pos = pos + 1
				object[key] = parseValue(depth + 1)
				skipSpace()
				local sep = string.sub(text, pos, pos)
				if sep == "}" then pos = pos + 1; return object end
				if sep ~= "," then fail("expected ',' or '}'") end
				pos = pos + 1
			end
		elseif char == "[" then
			pos = pos + 1
			local array = {}
			skipSpace()
			if string.sub(text, pos, pos) == "]" then pos = pos + 1; return array end
			while true do
				array[#array + 1] = parseValue(depth + 1)
				skipSpace()
				local sep = string.sub(text, pos, pos)
				if sep == "]" then pos = pos + 1; return array end
				if sep ~= "," then fail("expected ',' or ']'") end
				pos = pos + 1
			end
		elseif char == "-" or char:match("%d") then return parseNumber()
		elseif string.sub(text, pos, pos + 3) == "true" then pos = pos + 4; return true
		elseif string.sub(text, pos, pos + 4) == "false" then pos = pos + 5; return false
		elseif string.sub(text, pos, pos + 3) == "null" then pos = pos + 4; return Json.null
		end
		fail("unexpected value")
	end
	local ok, value = pcall(function()
		local result = parseValue(0)
		skipSpace()
		if pos <= length then fail("trailing data") end
		return result
	end)
	if not ok then return nil, tostring(value):gsub("^.-JSON error", "JSON error") end
	return value
end

return Json
