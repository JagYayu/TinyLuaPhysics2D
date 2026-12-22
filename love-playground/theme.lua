-- Runtime UI theme registry. Loads every theme/*.json visible through
-- love.filesystem at startup (bundled source theme/ plus save-directory exports).
local Json = require("json")

local Theme = {}
Theme.list = {}
Theme.byId = {}
Theme.errors = {}
Theme.activeId = "light"

Theme.COLOR_KEYS = {
	"canvas", "surface", "surfaceSubtle", "surfaceSunken", "surfaceHover", "surfacePressed",
	"border", "borderStrong", "text", "textSecondary", "textMuted", "textDisabled", "textInverse",
	"action", "actionHover", "actionPressed", "actionSubtle", "actionSubtleHover", "actionText",
	"focusRing", "borderFocus",
	"success", "successBg", "successBorder",
	"warning", "warningBg", "warningBorder",
	"danger", "dangerPressed", "dangerText", "dangerBg", "dangerSoft", "dangerBorder",
	"violet", "violetText", "violetBg",
	"disabledBg", "disabledBorder", "white", "black",
}

Theme.VIEWPORT_KEYS = {
	"background", "grid", "axis", "static", "kinematic", "dynamic", "sleeping",
	"trigger", "triggerActive", "selection", "selectionHalo", "selectionFill",
	"overlap", "boundary", "contactActive", "contactIdle", "normal", "aabb",
	"triggerAabb", "handleFill", "handleBorder", "hudSurface", "hudBorder",
	"hudText", "hudSecondary", "hudMuted", "helpSurface", "helpText", "shadow",
}

function Theme.isHex(value)
	return type(value) == "string" and (value:match("^#%x%x%x%x%x%x$") ~= nil)
end

function Theme.hexToColor(value, fallback)
	if not Theme.isHex(value) then return fallback end
	return {
		tonumber(value:sub(2, 3), 16) / 255,
		tonumber(value:sub(4, 5), 16) / 255,
		tonumber(value:sub(6, 7), 16) / 255,
		1,
	}
end

function Theme.colorToHex(color)
	local function channel(v)
		v = tonumber(v) or 0
		if v < 0 then v = 0 elseif v > 1 then v = 1 end
		return string.format("%02x", math.floor(v * 255 + 0.5))
	end
	return "#" .. channel(color[1]) .. channel(color[2]) .. channel(color[3])
end

function Theme.copyData(data)
	local copy = { version = 1, id = data.id, name = data.name, colors = {}, viewport = {} }
	for _, key in ipairs(Theme.COLOR_KEYS) do copy.colors[key] = data.colors[key] end
	for _, key in ipairs(Theme.VIEWPORT_KEYS) do copy.viewport[key] = data.viewport[key] end
	return copy
end

function Theme.validate(data)
	if type(data) ~= "table" then return false, "theme must be a JSON object" end
	if data.version ~= 1 then return false, "unsupported theme version (expected 1)" end
	if type(data.id) ~= "string" or not data.id:match("^[%w_%-]+$") then return false, "theme id must use letters, digits, '-' or '_'" end
	if type(data.name) ~= "string" or data.name:match("^%s*$") or #data.name > 64 then return false, "theme name must be a non-empty string (max 64 chars)" end
	if type(data.colors) ~= "table" then return false, "theme colors must be an object" end
	if type(data.viewport) ~= "table" then return false, "theme viewport colors must be an object" end
	for _, key in ipairs(Theme.COLOR_KEYS) do
		if not Theme.isHex(data.colors[key]) then return false, "invalid or missing color '" .. key .. "'" end
	end
	for _, key in ipairs(Theme.VIEWPORT_KEYS) do
		if not Theme.isHex(data.viewport[key]) then return false, "invalid or missing viewport color '" .. key .. "'" end
	end
	return true
end

function Theme.sortList()
	local order = { light = 1, dark = 2 }
	table.sort(Theme.list, function(a, b)
		local oa, ob = order[a.id] or 99, order[b.id] or 99
		if oa ~= ob then return oa < ob end
		return a.id < b.id
	end)
end

function Theme.loadAll()
	Theme.list = {}
	Theme.byId = {}
	Theme.errors = {}
	local seen = {}
	local items = love.filesystem.getDirectoryItems("theme")
	table.sort(items)
	for _, filename in ipairs(items) do
		if filename:match("%.json$") then
			local okRead, text = pcall(love.filesystem.read, "theme/" .. filename)
			if okRead and text then
				local data, err = Json.decode(text)
				if not data then
					Theme.errors[#Theme.errors + 1] = filename .. ": " .. tostring(err)
				else
					local valid, verr = Theme.validate(data)
					if not valid then
						Theme.errors[#Theme.errors + 1] = filename .. ": " .. tostring(verr)
					elseif not seen[data.id] then
						seen[data.id] = true
						data.filename = filename
						Theme.list[#Theme.list + 1] = data
						Theme.byId[data.id] = data
					end
				end
			else
				Theme.errors[#Theme.errors + 1] = filename .. ": unable to read file"
			end
		end
	end
	Theme.sortList()
	if not Theme.byId[Theme.activeId] then
		Theme.activeId = Theme.list[1] and Theme.list[1].id or nil
	end
	return Theme.list
end

function Theme.get(id)
	return Theme.byId[id or Theme.activeId]
end

function Theme.apply(id)
	id = id or Theme.activeId
	local data = Theme.byId[id]
	if not data then return false, "unknown theme '" .. tostring(id) .. "'" end
	Theme.activeId = id
	local UI = require("ui")
	UI.applyTheme(data)
	return true
end

function Theme.sanitizeId(text)
	local id = tostring(text or ""):lower():gsub("[^%w_%-]+", "-"):gsub("^%-+", ""):gsub("%-+$", "")
	if id == "" then id = "custom-theme" end
	if #id > 48 then id = id:sub(1, 48) end
	return id
end

function Theme.export(id, name, colors, viewport)
	local data = { version = 1, id = id, name = name, colors = {}, viewport = {} }
	for _, key in ipairs(Theme.COLOR_KEYS) do data.colors[key] = colors[key] end
	for _, key in ipairs(Theme.VIEWPORT_KEYS) do data.viewport[key] = viewport[key] end
	local valid, err = Theme.validate(data)
	if not valid then return false, err end
	local filename = "theme/" .. data.id .. ".json"
	local encoded = Json.encode(data, { indent = 2 }) .. "\n"
	love.filesystem.createDirectory("theme")
	local ok, message = love.filesystem.write(filename, encoded)
	if not ok then return false, "failed to write " .. filename .. ": " .. tostring(message) end
	Theme.loadAll()
	local previous = Theme.activeId
	Theme.activeId = data.id
	Theme.apply(data.id)
	if not Theme.byId[data.id] then Theme.apply(previous) end
	return true, filename
end

return Theme
