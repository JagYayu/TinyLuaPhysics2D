-- Layer definitions and symmetric collision matrix for the Playground.
-- Engine Layer IDs are assigned in registration order; layers after 32 use
-- the engine's hybrid named masks. The matrix defines each layer's default
-- collision mask; objects remember their assigned layer separately.
local Json = require("json")
local Savedir = require("savedir")

local Layers = {}
Layers.FILE = "layers.json"
Layers.DEFAULT_NAMES = { "Default", "World", "Player", "Enemy", "Sensor", "Platform", "Trigger", "Debris" }

local state = { config = nil }

local function trim(s) return (tostring(s or ""):gsub("^%s+", ""):gsub("%s+$", "")) end
local function validName(name)
	return type(name) == "string" and name ~= "" and #name <= 48 and not name:find("[%z\1-\31\127]")
end

local function newConfig()
	local cfg = { names = {}, matrix = {} }
	for _, name in ipairs(Layers.DEFAULT_NAMES) do cfg.names[#cfg.names + 1] = name end
	for _, a in ipairs(cfg.names) do
		cfg.matrix[a] = {}
		for _, b in ipairs(cfg.names) do cfg.matrix[a][b] = true end
	end
	return cfg
end

local function copyConfig(cfg)
	local out = { names = {}, matrix = {} }
	for i, name in ipairs(cfg.names) do out.names[i] = name end
	for _, a in ipairs(cfg.names) do
		out.matrix[a] = {}
		for _, b in ipairs(cfg.names) do out.matrix[a][b] = cfg.matrix[a][b] ~= false end
	end
	return out
end

local function normalize(data, options)
	options = options or {}
	if type(data) ~= "table" or type(data.names) ~= "table" then return nil, "layers must be a table with names and matrix" end
	local sourceNames = type(data.layers) == "table" and data.layers or data.names
	local names, seen = {}, {}
	for _, name in ipairs(sourceNames) do
		if not validName(name) then return nil, "invalid layer name" end
		if seen[name] then return nil, "duplicate layer name '" .. name .. "'" end
		seen[name] = true
		names[#names + 1] = name
	end
	if #names == 0 then return nil, "at least one layer is required" end
	if not options.allowCustomOnly then
		for _, required in ipairs(Layers.DEFAULT_NAMES) do
			if not seen[required] then return nil, "missing built-in layer '" .. required .. "'" end
		end
		-- Built-ins first in canonical order, then custom layers.
		local ordered = {}
		for _, required in ipairs(Layers.DEFAULT_NAMES) do ordered[#ordered + 1] = required end
		for _, name in ipairs(names) do
			local builtin = false
			for _, required in ipairs(Layers.DEFAULT_NAMES) do if name == required then builtin = true break end end
			if not builtin then ordered[#ordered + 1] = name end
		end
		names = ordered
	end
	local matrix = {}
	local raw = type(data.matrix) == "table" and data.matrix or {}
	for _, a in ipairs(names) do
		matrix[a] = {}
		for _, b in ipairs(names) do
			local row = raw[a]
			local value = nil
			if type(row) == "table" then value = row[b] end
			matrix[a][b] = value ~= false
		end
	end
	-- Symmetric requirement: a cell is enabled only if both directions allow it.
	for _, a in ipairs(names) do
		for _, b in ipairs(names) do
			if not (matrix[a][b] and matrix[b][a]) then
				matrix[a][b], matrix[b][a] = false, false
			else
				matrix[a][b], matrix[b][a] = true, true
			end
		end
	end
	return { names = names, matrix = matrix }
end

function Layers.newConfig() return copyConfig(newConfig()) end
function Layers.copy(config) return copyConfig(config or state.config or newConfig()) end
function Layers.get() if not state.config then state.config = newConfig() end return state.config end
function Layers.set(config)
	local normalized, err = normalize(config)
	if not normalized then return nil, err end
	state.config = normalized
	return state.config
end

function Layers.getNames()
	local cfg = Layers.get()
	local out = {}
	for i, n in ipairs(cfg.names) do out[i] = n end
	return out
end

function Layers.contains(name)
	for _, n in ipairs(Layers.get().names) do if n == name then return true end end
	return false
end

function Layers.collides(a, b)
	local m = Layers.get().matrix[a]
	return m ~= nil and m[b] == true
end

function Layers.addLayer(name)
	name = trim(name)
	if not validName(name) then return nil, "Layer name must be 1-48 characters", nil end
	local cfg = Layers.get()
	for _, n in ipairs(cfg.names) do
		if n == name then return nil, "Layer '" .. name .. "' already exists", nil end
	end
	if #cfg.names >= 64 then return nil, "Layer limit (64) reached", nil end
	cfg.names[#cfg.names + 1] = name
	cfg.matrix[name] = {}
	for _, other in ipairs(cfg.names) do
		cfg.matrix[name][other] = true
		cfg.matrix[other][name] = true
	end
	return name, nil, cfg
end

function Layers.toggle(config, a, b)
	if not config.matrix[a] or config.matrix[a][b] == nil then return false end
	local value = not config.matrix[a][b]
	config.matrix[a][b] = value
	config.matrix[b][a] = value
	return true
end

function Layers.resetMatrix()
	local cfg = Layers.get()
	for _, a in ipairs(cfg.names) do
		for _, b in ipairs(cfg.names) do cfg.matrix[a][b] = true end
	end
	return cfg
end

function Layers.removeLayer(name)
	local cfg = Layers.get()
	for _, required in ipairs(Layers.DEFAULT_NAMES) do
		if name == required then return nil, "Built-in layers cannot be removed" end
	end
	local index
	for i, n in ipairs(cfg.names) do if n == name then index = i break end end
	if not index then return nil, "layer not found" end
	-- Layer IDs are positional in the engine, so only trailing layers can be removed safely.
	if index ~= #cfg.names then return nil, "Only the most recently added layer can be removed" end
	cfg.names[index] = nil
	cfg.matrix[name] = nil
	for _, other in ipairs(cfg.names) do cfg.matrix[other][name] = nil end
	return true
end

-- Build the mask containing every layer that the given layer may contact.
function Layers.maskFor(name, config)
	config = config or Layers.get()
	local names = config.names
	local row = config.matrix[name]
	if not row then return nil end
	local bits = 0
	local namesHigh = {}
	for id, other in ipairs(names) do
		if row[other] then
			if id <= 32 then
				bits = bits + 2 ^ (id - 1)
			else
				namesHigh[#namesHigh + 1] = other
			end
		end
	end
	if #names > 32 then
		local mask = {}
		if bits ~= 0 then mask[0] = bits end
		for i, n in ipairs(namesHigh) do mask[i] = n; mask[n] = true end
		return mask
	end
	return bits
end

function Layers.maskForLayerID(layerID, config)
	config = config or Layers.get()
	local name = config.names[layerID]
	if not name then return nil end
	return Layers.maskFor(name, config)
end

local function maskList(mask)
	if type(mask) == "number" then return mask, nil end
	if type(mask) ~= "table" then return 0, nil end
	return mask[0] or 0, mask
end

function Layers.masksEqual(a, b)
	local bitsA, listA = maskList(a)
	local bitsB, listB = maskList(b)
	if bitsA ~= bitsB then return false end
	local countA = listA and #listA or 0
	local countB = listB and #listB or 0
	if countA ~= countB then return false end
	for i = 1, countA do
		if not listB or not listB[listA[i]] then return false end
	end
	return true
end

function Layers.maskHasLayer(mask, layerName, config)
	config = config or Layers.get()
	local layerID
	for i, n in ipairs(config.names) do if n == layerName then layerID = i break end end
	if not layerID then return false end
	local bits = type(mask) == "number" and mask or (type(mask) == "table" and (mask[0] or 0) or 0)
	if layerID <= 32 then
		return math.floor(bits / (2 ^ (layerID - 1))) % 2 == 1
	end
	return type(mask) == "table" and mask[layerName] == true
end

function Layers.load(root)
	state.config = newConfig()
	local warnings = {}
	if not root then return state.config, warnings end
	local buffer = Savedir.read(root, Layers.FILE)
	if not buffer then return state.config, warnings end
	local data, err = Json.decode(buffer)
	if type(data) ~= "table" then
		warnings[#warnings + 1] = "invalid layers file: " .. tostring(err or "bad JSON")
		return state.config, warnings
	end
	local normalized, nerr = normalize(data)
	if not normalized then
		warnings[#warnings + 1] = "invalid layers file: " .. tostring(nerr)
		return state.config, warnings
	end
	state.config = normalized
	return state.config, warnings
end

function Layers.serialize(config)
	local cfg = config or Layers.get()
	local data = { version = 1, names = {}, matrix = {} }
	for i, n in ipairs(cfg.names) do data.names[i] = n end
	for _, a in ipairs(cfg.names) do
		data.matrix[a] = {}
		for _, b in ipairs(cfg.names) do data.matrix[a][b] = cfg.matrix[a][b] == true end
	end
	return Json.encode(data, { indent = 2 }) .. "\n"
end

function Layers.save(root)
	if not root then return nil, "save directory unavailable" end
	return Savedir.write(root, Layers.FILE, Layers.serialize())
end

function Layers.ensureEngine(T)
	T.Layer.reset()
	for _, name in ipairs(Layers.getNames()) do T.Layer.register(name) end
end

function Layers.syncNamesFromEngine(T)
	local engineNames = T.Layer.getNames()
	local cfg = Layers.get()
	local map = {}
	for _, n in ipairs(engineNames) do map[n] = true end
	local newNames = {}
	for _, n in ipairs(engineNames) do newNames[#newNames + 1] = n end
	for _, n in ipairs(cfg.names) do
		if not map[n] then
			newNames[#newNames + 1] = n
			map[n] = true
		end
	end
	local matrix = {}
	for _, a in ipairs(newNames) do
		matrix[a] = {}
		for _, b in ipairs(newNames) do
			matrix[a][b] = (cfg.matrix[a] and cfg.matrix[a][b] ~= false) and (cfg.matrix[b] and cfg.matrix[b][a] ~= false)
			if a == b then matrix[a][b] = true end
		end
	end
	-- Symmetrize.
	for _, a in ipairs(newNames) do
		for _, b in ipairs(newNames) do
			if not (matrix[a][b] and matrix[b][a]) then matrix[a][b], matrix[b][a] = false, false end
		end
	end
	state.config = { names = newNames, matrix = matrix }
	return state.config
end

return Layers
