-- Loads the TinyLuaPhysics2D build shipped in the repository's dist/ folder.
-- The playground keeps no bundled engine copy: it resolves ../dist relative to
-- love.filesystem.getSource() (or falls back to engine/<build>.lua when the
-- folder is distributed on its own).
local Engine = {}

local BUILDS = {
	standard = "TinyLuaPhysics2D.lua",
	minified = "TinyLuaPhysics2DMinified.lua",
}

local LABELS = { standard = "standard", minified = "minified" }

local function validate(result, label)
	if type(result) ~= "table" or type(result.version) ~= "string" then
		return nil, label .. " did not return a TLP2D module table"
	end
	return result
end

local function loadSourceFile(path)
	local chunk, err = loadfile(path)
	if not chunk then
		return nil, err
	end
	local ok, result = pcall(chunk)
	if not ok then
		return nil, result
	end
	return validate(result, path)
end

function Engine.load(name)
	name = name or "standard"
	local fileName = BUILDS[name]
	if not fileName then
		error("unknown engine build '" .. tostring(name) .. "' (use standard or minified)")
	end
	local tried = {}
	local okSource, source = pcall(love.filesystem.getSource)
	if okSource and type(source) == "string" and source:sub(-5) ~= ".love" then
		local separator = source:sub(-1):match("[/\\]") and "" or "/"
		local distPath = source .. separator .. "../dist/" .. fileName
		local result, err = loadSourceFile(distPath)
		if result then
			return result, LABELS[name]
		end
		tried[#tried + 1] = distPath .. " (" .. tostring(err) .. ")"
	end
	local fallbackPath = "engine/" .. name .. ".lua"
	local fallbackChunk, fallbackErr = love.filesystem.load(fallbackPath)
	if fallbackChunk then
		local ok, fallbackResult = pcall(fallbackChunk)
		if ok then
			local result, err = validate(fallbackResult, fallbackPath)
			if result then
				return result, LABELS[name]
			end
			tried[#tried + 1] = fallbackPath .. " (" .. tostring(err) .. ")"
		else
			tried[#tried + 1] = fallbackPath .. " (" .. tostring(fallbackResult) .. ")"
		end
	else
		tried[#tried + 1] = fallbackPath .. " (" .. tostring(fallbackErr) .. ")"
	end
	error(
		"cannot load TinyLuaPhysics2D "
			.. name
			.. " engine. Tried:\n  "
			.. table.concat(tried, "\n  ")
			.. "\nKeep love-playground next to dist/ in the repository, or add a self-contained copy at love-playground/engine/"
			.. name
			.. ".lua. Launch from the repository root with: love love-playground"
	)
end

return Engine
