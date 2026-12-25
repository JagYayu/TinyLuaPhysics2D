-- Custom preset storage: validated JSON documents under <save root>/presets/.
local Json = require("json")
local Savedir = require("savedir")
local PresetStore = {}

PresetStore.DIR = "presets"
PresetStore.VERSION = 1
PresetStore.MAX_NAME = 64
PresetStore.MAX_DESCRIPTION = 256
PresetStore.MAX_FILE_BYTES = 8 * 1024 * 1024

local function trim(s)
	return (tostring(s or ""):gsub("^%s+", ""):gsub("%s+$", ""))
end

local function validNumber(v)
	return type(v) == "number" and v == v and v ~= math.huge and v ~= -math.huge
end

local function validId(id)
	return type(id) == "string" and #id >= 1 and #id <= 48 and id:match("^[%w_%-]+$") ~= nil
end

function PresetStore.fileName(id)
	return PresetStore.DIR .. "/" .. id .. ".json"
end

function PresetStore.isValidId(id)
	return validId(id)
end

function PresetStore.normalizeName(value)
	return trim(value)
end

function PresetStore.normalizeDescription(value)
	return trim(value)
end

function PresetStore.nameKey(name)
	return PresetStore.normalizeName(name):lower()
end

function PresetStore.makeId(name, existingIds, builtinNames)
	local base = PresetStore.nameKey(name):gsub("[^%w_%-]+", "_"):gsub("_+", "_"):gsub("^_+", ""):gsub("_+$", "")
	if base == "" then base = "preset" end
	if #base > 40 then base = base:sub(1, 40):gsub("_+$", "") end
	local candidate = base
	local counter = 2
	while (builtinNames and builtinNames[candidate:lower()]) or (existingIds and existingIds[candidate]) do
		candidate = base .. "_" .. tostring(counter)
		counter = counter + 1
	end
	return candidate
end

-- Structural validation that does not need a physics engine instance.
function PresetStore.validate(data, expectedId, builtinNames)
	if type(data) ~= "table" then return nil, "preset document must be a JSON object" end
	if data.version ~= PresetStore.VERSION then return nil, "unsupported preset version" end
	local id = data.id
	if not validId(id) then return nil, "invalid preset id" end
	if expectedId and id ~= expectedId then return nil, "preset id does not match its file name" end
	if builtinNames and builtinNames[id:lower()] then return nil, "built-in presets cannot be overwritten" end
	local name = PresetStore.normalizeName(data.name)
	if name == "" then return nil, "preset name cannot be empty" end
	if #name > PresetStore.MAX_NAME then return nil, "preset name is too long" end
	if builtinNames and builtinNames[name:lower()] then return nil, "preset name matches a built-in preset" end
	local description = data.description
	if description ~= nil and type(description) ~= "string" then return nil, "preset description must be a string" end
	if description and #description > PresetStore.MAX_DESCRIPTION then return nil, "preset description is too long" end
	if type(data.world) ~= "string" or data.world == "" then return nil, "preset has no world snapshot" end
	if type(data.material) ~= "string" or type(data.shape) ~= "string" or type(data.layer) ~= "string" then
		return nil, "preset registries are missing"
	end
	if type(data.layerMatrix) ~= "table" then return nil, "preset layer data is missing" end
	if type(data.names) ~= "table" or type(data.userdata) ~= "table" then return nil, "preset metadata is missing" end
	if type(data.scripts) ~= "table" then return nil, "preset scripts are missing" end
	for i = 1, #data.scripts do
		if type(data.scripts[i]) ~= "string" or not data.scripts[i]:match("^[%w_%-]+$") then return nil, "invalid script name" end
	end
	local camera = data.camera
	if type(camera) ~= "table" or not validNumber(camera.x) or not validNumber(camera.y) or not validNumber(camera.zoom) or camera.zoom <= 0 then
		return nil, "invalid preset camera"
	end
	if data.debug ~= nil and type(data.debug) ~= "table" then return nil, "preset debug flags must be a table when present" end
	if data.settings ~= nil then
		if type(data.settings) ~= "table" then return nil, "preset settings must be a table" end
		local settings = data.settings
		if settings.quietEvents ~= nil and type(settings.quietEvents) ~= "boolean" then return nil, "preset quietEvents must be a boolean" end
		if settings.tool ~= nil and not ({ move = true, rotate = true, select = true, scale = true, push = true, torque = true })[settings.tool] then
			return nil, "preset tool is invalid"
		end
		if settings.forceSettings ~= nil then
			if type(settings.forceSettings) ~= "table" then return nil, "preset force settings must be a table" end
			local validKeys = { pushX = true, pushY = true, torque = true, dragSpring = true, dragDamping = true, torqueSpring = true, torqueDamping = true }
			for key, value in pairs(settings.forceSettings) do
				if not validKeys[key] then return nil, "unknown preset force setting: " .. tostring(key) end
				if type(value) ~= "number" or value ~= value or value == math.huge or value == -math.huge or value < 0 or value > 1000000 then
					return nil, "invalid preset force setting: " .. tostring(key)
				end
			end
		end
	end
	if data.engine == "native" then data.engine = "standard" end
	if data.engine ~= "standard" and data.engine ~= "minified" then return nil, "invalid preset engine" end
	if type(data.worldFlags) ~= "number" or data.worldFlags < 1 or data.worldFlags > 31 or data.worldFlags ~= math.floor(data.worldFlags) then
		return nil, "invalid preset world flags"
	end
	return data
end

function PresetStore.encode(data)
	return Json.encode(data, { indent = 2 }) .. "\n"
end

function PresetStore.loadAll(root, builtinNames, order)
	local docs = {}
	local warnings = {}
	local ids = {}
	if not root then return docs, warnings, ids end
	local entries = Savedir.listDir(root, PresetStore.DIR)
	for _, filename in ipairs(entries) do
		local id = filename:match("^(.*)%.json$")
		if id then
			if not validId(id) then
				warnings[#warnings + 1] = "ignored preset file with invalid name: " .. filename
			else
				local text, readErr = Savedir.read(root, PresetStore.fileName(id))
				if not text then
					warnings[#warnings + 1] = "could not read preset '" .. id .. "': " .. tostring(readErr)
				elseif #text > PresetStore.MAX_FILE_BYTES then
					warnings[#warnings + 1] = "ignored oversized preset file: " .. filename
				else
					local decoded, decodeErr = Json.decode(text)
					if not decoded then
						warnings[#warnings + 1] = "could not parse preset '" .. filename .. "': " .. tostring(decodeErr)
					else
						local ok, validErr = PresetStore.validate(decoded, id, builtinNames)
						if not ok then
							warnings[#warnings + 1] = "invalid preset '" .. filename .. "': " .. tostring(validErr)
						else
							decoded.name = PresetStore.normalizeName(decoded.name)
							decoded.description = decoded.description and PresetStore.normalizeDescription(decoded.description) or ""
							docs[id] = decoded
						end
					end
				end
			end
		end
	end
	for id in pairs(docs) do ids[#ids + 1] = id end
	table.sort(ids)
	return docs, warnings, ids
end

function PresetStore.save(root, data)
	local text = PresetStore.encode(data)
	return Savedir.write(root, PresetStore.fileName(data.id), text)
end

function PresetStore.remove(root, id)
	return Savedir.remove(root, PresetStore.fileName(id))
end

function PresetStore.directoryPath(root)
	return Savedir.join(root, PresetStore.DIR)
end

return PresetStore
