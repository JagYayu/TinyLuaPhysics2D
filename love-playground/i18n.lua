-- Bundled localization loader (English + Simplified Chinese).
-- Catalog keys are the English source strings; missing entries fall back to
-- English and then to the key itself.
local Json = require("json")

local I18n = {}
I18n.strings = { en = {}, zh_cn = {} }
I18n.language = "en"
I18n.languages = {
	{ code = "en", label = "English", short = "EN" },
	{ code = "zh_cn", label = "简体中文", short = "中文" },
}
I18n.errors = {}

local function loadCatalog(code)
	local path = "locale/" .. code .. ".json"
	local okRead, text = pcall(love.filesystem.read, path)
	if not okRead or not text then
		I18n.errors[#I18n.errors + 1] = path .. ": unable to read file"
		return {}
	end
	local data, err = Json.decode(text)
	if type(data) ~= "table" then
		I18n.errors[#I18n.errors + 1] = path .. ": " .. tostring(err or "catalog must be an object")
		return {}
	end
	local catalog = {}
	for key, value in pairs(data) do
		if type(key) == "string" and type(value) == "string" then catalog[key] = value end
	end
	return catalog
end

function I18n.loadAll()
	I18n.errors = {}
	for _, language in ipairs(I18n.languages) do
		I18n.strings[language.code] = loadCatalog(language.code)
	end
	if not I18n.strings[I18n.language] or next(I18n.strings[I18n.language]) == nil then
		I18n.language = "en"
	end
	return I18n.strings
end

function I18n.hasLanguage(code)
	for _, language in ipairs(I18n.languages) do
		if language.code == code then return true end
	end
	return false
end

function I18n.setLanguage(code)
	if not I18n.hasLanguage(code) then return false end
	I18n.language = code
	return true
end

function I18n.next()
	for i, language in ipairs(I18n.languages) do
		if language.code == I18n.language then
			local nextLanguage = I18n.languages[i % #I18n.languages + 1]
			I18n.language = nextLanguage.code
			return I18n.language
		end
	end
	I18n.language = "en"
	return I18n.language
end

function I18n.code()
	return I18n.language
end

function I18n.label(code)
	code = code or I18n.language
	for _, language in ipairs(I18n.languages) do
		if language.code == code then return language.label end
	end
	return code
end

function I18n.shortLabel(code)
	code = code or I18n.language
	for _, language in ipairs(I18n.languages) do
		if language.code == code then return language.short end
	end
	return tostring(code):upper()
end

function I18n.t(key, ...)
	key = tostring(key)
	local catalog = I18n.strings[I18n.language]
	local text = catalog and catalog[key]
	if text == nil then
		local english = I18n.strings.en
		text = english and english[key]
	end
	if text == nil then text = key end
	if select("#", ...) > 0 then
		local ok, formatted = pcall(string.format, text, ...)
		if ok then return formatted end
	end
	return text
end

return I18n
