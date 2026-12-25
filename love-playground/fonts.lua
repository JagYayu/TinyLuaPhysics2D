-- Bundled font discovery for the Physics Playground.
-- Scans fonts/ (LOVE merges the source directory and the save directory) for
-- TrueType/OpenType files. The bundled Noto Sans SC is the default fallback.
local Fonts = {}
Fonts.list = {}
Fonts.byFile = {}
Fonts.warnings = {}
Fonts.defaultFile = "NotoSansSC-SemiBold.ttf"
Fonts.boldFile = "NotoSansSC-Bold.ttf"
local PREFERRED_FONT = Fonts.defaultFile

local function isFontFile(filename)
	local lower = tostring(filename):lower()
	return lower:match("%.ttf$") ~= nil or lower:match("%.otf$") ~= nil
end

function Fonts.displayName(file)
	return (tostring(file):gsub("%.[Tt][Tt][Ff]$", ""):gsub("%.[Oo][Tt][Ff]$", ""))
end

function Fonts.isValidFileName(file)
	return type(file) == "string" and file:match("^[%w_%-%.]+$") ~= nil
		and (file:lower():match("%.ttf$") ~= nil or file:lower():match("%.otf$") ~= nil)
end

function Fonts.path(file)
	return "fonts/" .. tostring(file)
end

function Fonts.has(file)
	return type(file) == "string" and Fonts.byFile[file] ~= nil
end

function Fonts.scan()
	local seen = {}
	local items = {}
	local ok, result = pcall(love.filesystem.getDirectoryItems, "fonts")
	if ok and type(result) == "table" then items = result end
	for _, filename in ipairs(items) do
		if isFontFile(filename) and not seen[filename] then
			local okInfo, info = pcall(love.filesystem.getInfo, Fonts.path(filename))
			if okInfo and info and info.type == "file" then
				seen[filename] = { file = filename, name = Fonts.displayName(filename) }
			end
		end
	end
	local list = {}
	for _, entry in pairs(seen) do list[#list + 1] = entry end
	table.sort(list, function(a, b) return a.file:lower() < b.file:lower() end)
	Fonts.list = list
	Fonts.byFile = seen
	Fonts.warnings = {}
	if not seen[Fonts.defaultFile] then
		if #list > 0 then
			Fonts.defaultFile = list[1].file
			Fonts.warnings[#Fonts.warnings + 1] = "bundled font missing; using " .. Fonts.defaultFile
		else
			Fonts.defaultFile = PREFERRED_FONT
			Fonts.warnings[#Fonts.warnings + 1] = "no font files found under fonts/"
		end
	end
	return Fonts.list
end

function Fonts.resolve(file)
	if Fonts.has(file) then return file end
	if Fonts.has(Fonts.defaultFile) then return Fonts.defaultFile end
	return nil
end

-- Returns a companion bold face for the selected font when one is bundled.
-- Custom fonts without a Bold sibling keep using the selected file so themes
-- can ship any font they like.
function Fonts.boldFor(file)
	if type(file) ~= "string" then return nil end
	local candidates = {}
	local semi = file:gsub("SemiBold", "Bold")
	if semi ~= file then candidates[#candidates + 1] = semi end
	local regular = file:gsub("Regular", "Bold")
	if regular ~= file then candidates[#candidates + 1] = regular end
	candidates[#candidates + 1] = Fonts.boldFile
	for _, candidate in ipairs(candidates) do
		if Fonts.has(candidate) then return candidate end
	end
	return nil
end

Fonts.scan()

return Fonts
