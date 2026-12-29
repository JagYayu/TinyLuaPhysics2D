-- Separate UI/run profile persistence for the Physics Playground.
-- The profile is independent of playground_settings.json and save slots; it
-- stores UI state, tool settings and session run state, never world snapshots.
local Json = require("json")
local Savedir = require("savedir")

local Utf8 = require("utf8util")
local Profile = {}
Profile.FILE = "profile.json"
Profile.VERSION = 1
Profile.AUTOSAVE_INTERVAL = 60

local state = { pathOverride = nil }

local function clone(value)
	if type(value) ~= "table" then return value end
	local out = {}
	for k, v in pairs(value) do out[k] = clone(v) end
	return out
end

local function deepEqual(a, b)
	if a == b then return true end
	if type(a) ~= "table" or type(b) ~= "table" then return false end
	for k, v in pairs(a) do if not deepEqual(v, b[k]) then return false end end
	for k in pairs(b) do if a[k] == nil then return false end end
	return true
end

function Profile.setPath(path)
	state.pathOverride = path
end

function Profile.getPath()
	if state.pathOverride and state.pathOverride ~= "" then return state.pathOverride end
	local root = Savedir.getRoot and Savedir.getRoot() or nil
	if not root or root == "" then
		root = (love and love.filesystem and love.filesystem.getSaveDirectory and love.filesystem.getSaveDirectory()) or nil
	end
	if not root then return "profile.json" end
	return Savedir.join(root, Profile.FILE)
end

local DEBUG_KEYS = { "grid", "aabb", "contacts", "normals", "featureIDs", "triggers", "joints", "sleep", "ccd", "velocities", "materials" }
local TOOL_KEYS = { "pushX", "pushY", "torque", "dragSpring", "dragDamping", "torqueSpring", "torqueDamping" }
local TOOL_IDS = { move = true, rotate = true, select = true, scale = true, push = true, torque = true }
local TAB_IDS = { inspector = true, world = true, debug = true, theme = true, save = true }
local LEFT_TABS = { worlds = true, presets = true, objects = true }
local FILTERS = { all = true, body = true, collider = true, trigger = true, joint = true }
local STAT_MODES = { all = true, min = true, avg = true, max = true }

function Profile.defaultData()
	return {
		version = Profile.VERSION,
		enabled = true,
		engine = "standard",
		language = "en",
		themeId = "light",
		font = nil,
		jitEnabled = true,
		tool = "select",
		rightTab = "inspector",
		leftTab = "worlds",
		objectFilter = "all",
		debug = { grid = true, aabb = false, contacts = true, normals = false, featureIDs = false, triggers = true, joints = true, sleep = true, ccd = false, velocities = false, materials = false },
		toolStrength = { pushX = 12, pushY = 12, torque = 4, dragSpring = 45, dragDamping = 9, torqueSpring = 60, torqueDamping = 8 },
		timeScale = 1,
		activeSessionName = nil,
		activeSessionIndex = 1,
		sessions = {},
		performance = { sampleMs = 0, statMode = "all", paused = false },
	}
end

local function finiteNumber(value)
	return type(value) == "number" and value == value and value ~= math.huge and value ~= -math.huge
end

function Profile.sanitize(data)
	local out = Profile.defaultData()
	if type(data) ~= "table" then return nil, "profile must be a JSON object" end
	if data.version ~= nil and data.version ~= Profile.VERSION then
		return nil, "unsupported profile version " .. tostring(data.version)
	end
	if type(data.enabled) == "boolean" then out.enabled = data.enabled end
	if data.engine == "standard" or data.engine == "minified" then out.engine = data.engine end
	if data.language == "en" or data.language == "zh_cn" then out.language = data.language end
	if type(data.themeId) == "string" and data.themeId ~= "" then out.themeId = data.themeId end
	if type(data.font) == "string" and data.font ~= "" then out.font = data.font end
	if type(data.jitEnabled) == "boolean" then out.jitEnabled = data.jitEnabled end
	if TOOL_IDS[data.tool] then out.tool = data.tool end
	if TAB_IDS[data.rightTab] then out.rightTab = data.rightTab end
	if LEFT_TABS[data.leftTab] then out.leftTab = data.leftTab end
	if FILTERS[data.objectFilter] then out.objectFilter = data.objectFilter end
	if type(data.debug) == "table" then
		for _, key in ipairs(DEBUG_KEYS) do
			if type(data.debug[key]) == "boolean" then out.debug[key] = data.debug[key] end
		end
	end
	if type(data.toolStrength) == "table" then
		for _, key in ipairs(TOOL_KEYS) do
			local value = data.toolStrength[key]
			if finiteNumber(value) and value >= 0 then out.toolStrength[key] = value end
		end
	end
	if finiteNumber(data.timeScale) and data.timeScale > 0 and data.timeScale <= 16 then out.timeScale = data.timeScale end
	if type(data.activeSessionName) == "string" and data.activeSessionName ~= "" then out.activeSessionName = Utf8.truncate(data.activeSessionName, 48) end
	if finiteNumber(data.activeSessionIndex) and data.activeSessionIndex >= 1 then out.activeSessionIndex = math.floor(data.activeSessionIndex) end
	if type(data.sessions) == "table" then
		for i, item in ipairs(data.sessions) do
			if i > 64 then break end
			if type(item) == "table" then
				local entry = { name = type(item.name) == "string" and Utf8.truncate(item.name, 48) or ("World " .. i), preset = type(item.preset) == "string" and Utf8.truncate(item.preset, 64) or "Stack", running = item.running ~= false, timeScale = 1 }
				if finiteNumber(item.timeScale) and item.timeScale > 0 and item.timeScale <= 16 then entry.timeScale = item.timeScale end
				out.sessions[#out.sessions + 1] = entry
			end
		end
	end
	if type(data.performance) == "table" then
		if finiteNumber(data.performance.sampleMs) and data.performance.sampleMs >= 0 and data.performance.sampleMs <= 60000 then out.performance.sampleMs = data.performance.sampleMs end
		if STAT_MODES[data.performance.statMode] then out.performance.statMode = data.performance.statMode end
		if type(data.performance.paused) == "boolean" then out.performance.paused = data.performance.paused end
	end
	return out
end

function Profile.read()
	local path = Profile.getPath()
	local file = io.open(path, "rb")
	if not file then return nil, nil end
	local text = file:read("*a")
	file:close()
	if type(text) ~= "string" or text == "" then return nil, "profile file is empty" end
	local ok, data = pcall(Json.decode, text)
	if not ok then return nil, tostring(data) end
	if type(data) ~= "table" then return nil, "profile must be a JSON object" end
	local clean, err = Profile.sanitize(data)
	if not clean then return nil, err end
	return clean
end

function Profile.encode(data)
	local clean, err = Profile.sanitize(data or {})
	if not clean then return nil, err end
	return Json.encode(clean, { indent = 2 }) .. "\n", clean
end

function Profile.save(data)
	local text, clean = Profile.encode(data)
	if not text then return nil, clean end
	local ok, err = Savedir.writeFileDirect(Profile.getPath(), text)
	if not ok then return nil, err or "could not write profile" end
	return true, clean, text
end

function Profile.clear()
	local path = Profile.getPath()
	local file = io.open(path, "rb")
	if not file then return true end
	file:close()
	local ok, err = os.remove(path)
	if not ok then return nil, tostring(err or "could not remove profile") end
	return true
end

Profile.clone = clone
Profile.deepEqual = deepEqual

return Profile
