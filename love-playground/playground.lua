-- TinyLuaPhysics2D Physics Playground: application state, presets, input and actions.
local Layout = require("layout")
local Render = require("render")
local UI = require("ui")
local Engine = require("engine")
local Panels = require("panels")
local Theme = require("theme")
local I18n = require("i18n")
local Json = require("json")
local Savedir = require("savedir")
local Fonts = require("fonts")
local Layers = require("layers")
local Scripts = require("scripts")
local Platform = require("platform")
local Performance = require("performance")
local PresetStore = require("presetstore")
local Profile = require("profile")
local Utf8 = require("utf8util")

local jitOk, jitLib = pcall(require, "jit")
if not jitOk or type(jitLib) ~= "table" or type(jitLib.status) ~= "function" or type(jitLib.on) ~= "function" or type(jitLib.off) ~= "function" then
	jitLib = nil
end

local App = {}
App.__index = App
App.SESSION_WARNING_THRESHOLD = 2
App.MAX_OBJECT_NAME = 48
App.DEBUG_DEFAULTS = {
	grid = true, aabb = false, contacts = true, normals = false,
	featureIDs = false, triggers = true, joints = true, sleep = true, ccd = false, velocities = false, materials = false,
}
App.TOOL_DEFAULTS = { pushX = 12, pushY = 12, torque = 4, dragSpring = 45, dragDamping = 9, torqueSpring = 60, torqueDamping = 8 }
App.SOLVER_DEFAULTS = {
	gravityX = 0, gravityY = -9.81, velocityIterations = 8, subSteps = 1,
	positionIterations = 4, positionCorrection = 0.8, penetrationSlop = 0.005, restitutionThreshold = 0.5,
	fixedStep = 1 / 60, maxSubSteps = 8, sleepingEnabled = true,
	sleepLinearThreshold = 0.05, sleepAngularThreshold = 0.05, sleepTimeThreshold = 0.5,
}

local function clamp(v, lo, hi)
	if v < lo then return lo end
	if v > hi then return hi end
	return v
end

local function trim(s)
	return (tostring(s):gsub("^%s+", ""):gsub("%s+$", ""))
end

local function copyPlainData(value, seen)
	if type(value) ~= "table" then return value end
	seen = seen or {}
	if seen[value] then return nil end
	seen[value] = true
	local out = {}
	for k, v in pairs(value) do out[copyPlainData(k, seen)] = copyPlainData(v, seen) end
	seen[value] = nil
	return out
end

local function parseNumber(text)
	local value = tonumber(trim(text))
	if value == nil or value ~= value or value == math.huge or value == -math.huge then return nil end
	return value
end

local function parseIntegerText(text)
	local t = trim(text)
	if t:sub(1, 2) == "0x" or t:sub(1, 2) == "0X" then
		local v = tonumber(t:sub(3), 16)
		if v then return math.floor(v) end
		return nil
	end
	local v = parseNumber(t)
	if v == nil or v ~= math.floor(v) then return nil end
	return v
end

local function parseVertices(text)
	local vertices = {}
	local cleaned = trim(text):gsub("[%(%)%[%]]", " ")
	-- Tokens must be 'x,y' pairs; commas are meaningful so split on whitespace/semicolon only.
	for token in cleaned:gmatch("[^%s;]+") do
		local sx, sy = token:match("^([^,]+),([^,]+)$")
		if not sx then return nil, "expected x,y pairs separated by spaces" end
		local x, y = parseNumber(sx), parseNumber(sy)
		if x == nil or y == nil then return nil, "invalid vertex coordinates in '" .. token .. "'" end
		vertices[#vertices + 1] = { x, y }
	end
	if #vertices < 3 then return nil, "at least 3 vertices required" end
	return vertices
end

local function formatVertices(vertices)
	local parts = {}
	for i = 1, #vertices do
		parts[#parts + 1] = string.format("%.6g,%.6g", vertices[i][1], vertices[i][2])
	end
	return table.concat(parts, " ")
end

local function bitSet(bits, bit)
	if bit <= 0 then return false end
	return math.floor(bits / bit) % 2 == 1
end

local function formatVectorTable(mask)
	if type(mask) == "number" then
		return string.format("%d", mask)
	end
	local parts = {}
	if mask[0] and mask[0] ~= 0 then parts[#parts + 1] = string.format("[0]=%d", mask[0]) end
	for i = 1, #mask do parts[#parts + 1] = tostring(mask[i]) end
	return table.concat(parts, ", ")
end

local function parseGridCells(text)
	local out = {}
	for token in tostring(text or ""):gmatch("[^%s,;]+") do
		local lower = token:lower()
		if lower == "1" or lower == "true" then out[#out + 1] = true
		elseif lower == "0" or lower == "false" or lower == "." then out[#out + 1] = false
		else return nil, "invalid cell '" .. token .. "'" end
	end
	if #out == 0 then return nil, "at least one cell is required" end
	return out
end

local function shapeLabel(T, shape)
	if shape == T.Shape.Type.Circle then return I18n.t("Circle") end
	if shape == T.Shape.Type.Rectangle then return I18n.t("Rectangle") end
	if shape == T.Shape.Type.Polygon then return I18n.t("Polygon") end
	if shape == T.Shape.Type.Point then return I18n.t("Point") end
	if shape == T.Shape.Type.Line then return I18n.t("Line") end
	if shape == T.Shape.Type.Grid then return I18n.t("Grid") end
	return I18n.t("None")
end

local function bodyTypeLabel(T, bodyType)
	if bodyType == T.Body.Type.Static then return I18n.t("Static") end
	if bodyType == T.Body.Type.Kinematic then return I18n.t("Kinematic") end
	return I18n.t("Dynamic")
end

local function jointTypeLabel(T, jointType)
	local types = T and T.Joint and T.Joint.Type
	if not types then return tostring(jointType) end
	if jointType == types.Distance then return I18n.t("Distance") end
	if jointType == types.Revolute then return I18n.t("Revolute") end
	if jointType == types.Weld then return I18n.t("Weld") end
	if jointType == types.Prismatic then return I18n.t("Prismatic") end
	return tostring(jointType)
end

local JOINT_DRAFT_TYPES = { "Distance", "Revolute", "Weld", "Prismatic" }

local function newJointDraft()
	return {
		typeName = "Distance",
		bodyA = "",
		bodyB = "",
		anchor1X = "", anchor1Y = "",
		anchor2X = "", anchor2Y = "",
		collideConnected = false,
		length = "", minLength = "", maxLength = "",
		limitEnabled = false, lowerLimit = "0", upperLimit = "0",
		motorEnabled = false, motorSpeed = "0", maxMotor = "0",
		axisX = "1", axisY = "0",
	}
end

function App.new(options)
	options = options or {}
	local self = setmetatable({}, App)
	self.engineName = options.engine or "standard"
	if self.engineName ~= "minified" then self.engineName = "standard" end
	self.debug = copyPlainData(App.DEBUG_DEFAULTS)
	self.tool = "select"
	self.rightTab = "inspector"
	self.leftTab = "worlds"
	self.leftScrollTabs = { worlds = 0, presets = 0, objects = 0 }
	self.forceSettings = copyPlainData(App.TOOL_DEFAULTS)
	self.jointDraft = newJointDraft()
	self.jointCreatorOpen = false
	self.mouseScreenX = nil
	self.mouseScreenY = nil
	self.forceHold = nil
	self.objectFilter = "all"
	self.scriptEditorOpen = false
	self.scriptEditor = {
		name = "", source = "", lines = { "" }, cursorRow = 1, cursorCol = 1, anchorRow = nil, anchorCol = nil,
		scroll = 0, dirty = false, focus = "code", status = "", undo = {}, redo = {},
	}
	self.saveFlags = { world = true, bodies = true, colliders = true, triggers = true, joints = true }
	self.presetNameInput = ""
	self.presetDescInput = ""
	self.lastSelectClick = nil
	self.lastSelectClickTime = -1
	self.scrollDrag = nil
	self.presetWarnings = {}
	self.drag = nil
	self.pan = nil

	-- Storage, profile, bundled themes and locale catalogs load once at startup.
	Savedir.init({ args = options.args })
	self.profileWarnings = {}
	self.profileLoaded = nil
	self.profileEnabled = true
	self.profileDisabled = options.disableProfile == true
	if not self.profileDisabled then
		local profileData, profileErr = Profile.read()
		if profileErr then self.profileWarnings[#self.profileWarnings + 1] = tostring(profileErr) end
		if profileData then
			self.profileLoaded = profileData
			self.profileEnabled = profileData.enabled ~= false
		end
	end
	local useProfile = not self.profileDisabled and self.profileEnabled and self.profileLoaded ~= nil
	if not options.engineExplicit and useProfile and (self.profileLoaded.engine == "standard" or self.profileLoaded.engine == "minified") then
		self.engineName = self.profileLoaded.engine
	end
	self.T = Engine.load(self.engineName)
	local _, layerWarnings = Layers.load(Savedir.getRoot())
	self.layerWarnings = layerWarnings or {}
	self.layerEditorOpen = false
	self.layerInput = ""
	I18n.loadAll()
	if useProfile and self.profileLoaded.language and I18n.setLanguage(self.profileLoaded.language) then
		self.language = self.profileLoaded.language
	end
	Theme.loadAll()
	UI.setGlobalScale(Savedir.getUIScale())
	local themeID = Theme.activeId or "light"
	if useProfile and self.profileLoaded.themeId and Theme.get(self.profileLoaded.themeId) then themeID = self.profileLoaded.themeId end
	Theme.apply(themeID)
	local activeTheme = Theme.get()
	self.themeDraft = activeTheme and Theme.copyData(activeTheme) or nil
	if useProfile and self.profileLoaded.font and Fonts.has(self.profileLoaded.font) and self.themeDraft and self.themeDraft.typography then
		self.themeDraft.typography.font = self.profileLoaded.font
		UI.applyTheme(self.themeDraft)
	end
	self.ui = UI.new()
	self.ui:reloadFonts()
	self.ui:beginFrame()

	-- Sessions: the App fields below mirror the active session.
	self.sessions = {}
	self.sessionByWorldID = {}
	self.sessionSerial = 0
	self.sessionIndex = 0
	self.session = nil
	self.leftScroll = 0
	self.rightScroll = 0
	self.leftScrollMax = 0
	self.rightScrollMax = 0
	self.searchText = ""
	self.lastPhysicsMs = 0
	self.customPresets = {}
	self:setupRegistries()
	self:installEvents()
	self:createSession("Stack", nil, true)
	self:reloadCustomPresets(true)
	for _, warning in ipairs(Savedir.warnings or {}) do
		self:addLog(I18n.t("Warning: %s", tostring(warning)), UI.theme.yellow)
	end
	for _, warning in ipairs(self.layerWarnings or {}) do
		self:addLog(I18n.t("Warning: %s", tostring(warning)), UI.theme.yellow)
	end
	Performance.new(self)
	if useProfile then self:applyProfileState(self.profileLoaded) end
	for _, warning in ipairs(self.profileWarnings or {}) do
		self:addLog(I18n.t("Profile warning: %s", tostring(warning)), UI.theme.yellow)
	end
	self:addLog(I18n.t("Playground ready. Space run/pause, S step, R reset, F frame view."), UI.theme.muted)
	return self
end

local function newEventCounts()
	return { colliderBegin = 0, collider = 0, colliderEnd = 0, triggerBegin = 0, trigger = 0, triggerEnd = 0 }
end

function App:newSessionState(presetName)
	self.sessionSerial = self.sessionSerial + 1
	local id = self.sessionSerial
	local customRecord = self.customPresets and self.customPresets[presetName]
	if not customRecord and not self.presets[presetName] then presetName = self.presetOrder[1] end
	local preset = self.presets[presetName]
	local cam = customRecord and customRecord.camera or (preset and preset.camera) or { x = 0, y = 4, zoom = 42 }
	return {
		id = id,
		name = I18n.t("World %d", id),
		currentPreset = presetName,
		worldID = nil,
		running = true,
		timeScale = 1,
		lastPhysicsMs = 0,
		spawnCounter = 0,
		leftScroll = 0, rightScroll = 0, leftScrollMax = 0, rightScrollMax = 0,
		searchText = "",
		leftTab = "worlds",
		leftScrollTabs = { worlds = 0, presets = 0, objects = 0 },
		camera = { x = cam.x, y = cam.y, zoom = cam.zoom },
		selection = { kind = nil, id = nil },
		eventLog = {},
		eventCounts = newEventCounts(),
		overlaps = { collider = {}, trigger = {} },
		stats = { fps = 0, physicsMs = 0, lastSteps = 0, bodyCount = 0, colliderCount = 0, triggerCount = 0, jointCount = 0, contactCount = 0, awakeCount = 0 },
		bodyList = {}, colliderList = {}, triggerList = {}, jointList = {},
		boundaryInputs = { minX = "", minY = "", maxX = "", maxY = "" },
		names = { body = {}, collider = {}, trigger = {}, joint = {} },
		userdata = { body = {}, collider = {}, trigger = {}, joint = {} },
		userdataSources = { body = {}, collider = {}, trigger = {}, joint = {} },
		objectLayers = { collider = {}, trigger = {} },
		scriptMounts = {},
		scriptRuntimes = {},
	}
end

function App:storeActiveSession()
	local s = self.session
	if not s then return end
	s.worldID = self.worldID
	s.currentPreset = self.currentPreset
	s.running = self.running
	s.timeScale = self.timeScale
	s.lastPhysicsMs = self.lastPhysicsMs or 0
	s.spawnCounter = self.spawnCounter or 0
	s.leftScroll = self.leftScroll or 0
	s.leftTab = self.leftTab or "worlds"
	s.leftScrollTabs = self.leftScrollTabs or { worlds = 0, presets = 0, objects = 0 }
	s.leftScrollTabs[s.leftTab] = s.leftScroll
	s.rightScroll = self.rightScroll or 0
	s.leftScrollMax = self.leftScrollMax or 0
	s.rightScrollMax = self.rightScrollMax or 0
	s.searchText = self.searchText or ""
	s.camera = self.camera
	s.selection = self.selection
	s.eventLog = self.eventLog
	s.eventCounts = self.eventCounts
	s.overlaps = self.overlaps
	s.stats = self.stats
	s.bodyList = self.bodyList
	s.colliderList = self.colliderList
	s.triggerList = self.triggerList
	s.jointList = self.jointList or {}
	s.boundaryInputs = self.boundaryInputs
	s.names = self.names
	s.userdata = self.userdata or s.userdata or { body = {}, collider = {}, trigger = {}, joint = {} }
	s.userdataSources = self.userdataSources or s.userdataSources or { body = {}, collider = {}, trigger = {}, joint = {} }
	s.objectLayers = self.objectLayers
	s.scriptMounts = self.scriptMounts
	s.scriptRuntimes = self.scriptRuntimes
	if s.worldID then self.sessionByWorldID[s.worldID] = s end
end

function App:activateSession(index)
	index = index or self.sessionIndex
	local s = self.sessions[index]
	if not s then return false end
	if self.session and self.session ~= s then self:storeActiveSession() end
	self.sessionIndex = index
	self.session = s
	self.worldID = s.worldID
	self.currentPreset = s.currentPreset
	self.running = s.running
	self.timeScale = s.timeScale
	self.lastPhysicsMs = s.lastPhysicsMs or 0
	self.spawnCounter = s.spawnCounter or 0
	self.leftScroll = s.leftScroll or 0
	self.leftTab = s.leftTab or "worlds"
	self.leftScrollTabs = s.leftScrollTabs or { worlds = 0, presets = 0, objects = 0 }
	if self.leftScrollTabs[self.leftTab] == nil then self.leftScrollTabs[self.leftTab] = self.leftScroll end
	self.leftScroll = self.leftScrollTabs[self.leftTab] or 0
	self.rightScroll = s.rightScroll or 0
	self.leftScrollMax = s.leftScrollMax or 0
	self.rightScrollMax = s.rightScrollMax or 0
	self.searchText = s.searchText or ""
	self.camera = s.camera
	self.selection = s.selection
	self.eventLog = s.eventLog
	self.eventCounts = s.eventCounts
	self.overlaps = s.overlaps
	self.stats = s.stats
	self.bodyList = s.bodyList
	self.colliderList = s.colliderList
	self.triggerList = s.triggerList
	self.jointList = s.jointList or {}
	self.boundaryInputs = s.boundaryInputs
	self.names = s.names
	self.names.joint = self.names.joint or {}
	self.userdata = s.userdata or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.userdataSources = s.userdataSources or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.objectLayers = s.objectLayers or { collider = {}, trigger = {} }
	self.scriptMounts = s.scriptMounts or {}
	self.scriptRuntimes = s.scriptRuntimes or {}
	s.lastStepForces = {}
	if s.worldID then self.sessionByWorldID[s.worldID] = s end
	self.drag, self.pan = nil, nil
	if self.forceHold then self:stopForceHold() end
	self:refreshLists()
	self:refreshStats()
	if self.ui then self.ui:beginFrame() end
	return true
end

function App:createSession(presetName, displayName, silent)
	if self.session then self:storeActiveSession() end
	local s = self:newSessionState(presetName or "Stack")
	if displayName and trim(displayName) ~= "" then s.name = trim(displayName):sub(1, 48) end
	self.sessions[#self.sessions + 1] = s
	self:activateSession(#self.sessions)
	self:loadPreset(s.currentPreset)
	if not silent then self:addLog(I18n.t("Created world '%s'.", s.name), UI.theme.accent) end
	if #self.sessions > App.SESSION_WARNING_THRESHOLD then
		self:addLog(I18n.t("Warning: many worlds are open. Running several worlds at once can cause severe lag."), UI.theme.warning)
	end
	return s
end

function App:switchSession(index)
	if not self.sessions[index] or index == self.sessionIndex then return false end
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self:activateSession(index)
	self:addLog(I18n.t("Switched to world '%s'.", self.session.name), UI.theme.muted)
	return true
end

function App:closeSession(index)
	index = index or self.sessionIndex
	if #self.sessions <= 1 then
		self:addLog(I18n.t("Cannot close the last world."), UI.theme.yellow)
		return false
	end
	local s = self.sessions[index]
	if not s then return false end
	if self.ui and self.ui.activeField then self.ui:commitField() end
	if s == self.session then self:storeActiveSession() end
	local W = self.T.World
	if s.worldID then
		pcall(W.destroy, s.worldID)
		self.sessionByWorldID[s.worldID] = nil
	end
	table.remove(self.sessions, index)
	local nextIndex = self.sessionIndex
	if index < self.sessionIndex then nextIndex = self.sessionIndex - 1
	elseif index == self.sessionIndex then nextIndex = math.min(index, #self.sessions) end
	self.session = nil
	self:activateSession(nextIndex)
	self:addLog(I18n.t("Closed world '%s'.", s.name), UI.theme.muted)
	return true
end

function App:duplicateSession()
	local srcWorld = self.worldID
	local srcSession = self.session
	local ok, buffer = pcall(self.T.World.serialize, srcWorld, 31)
	if not ok then self:addLog(I18n.t("Duplicate failed: %s", tostring(buffer)), UI.theme.red); return false end
	local copies = { body = {}, collider = {}, trigger = {}, joint = {} }
	for kind, map in pairs(srcSession.names) do
		copies[kind] = copies[kind] or {}
		for id, name in pairs(map) do copies[kind][id] = name end
	end
	local userdataCopies = { body = {}, collider = {}, trigger = {}, joint = {} }
	local userdataSourceCopies = { body = {}, collider = {}, trigger = {}, joint = {} }
	for kind, map in pairs(srcSession.userdata or {}) do
		for id, value in pairs(map) do
			userdataCopies[kind] = userdataCopies[kind] or {}
			userdataCopies[kind][id] = copyPlainData(value)
		end
	end
	for kind, map in pairs(srcSession.userdataSources or {}) do
		for id, value in pairs(map) do
			userdataSourceCopies[kind] = userdataSourceCopies[kind] or {}
			userdataSourceCopies[kind][id] = value
		end
	end
	local presetName = self.currentPreset
	local baseName = srcSession.name
	local newIndex = #self.sessions + 1
	local newSession = self:createSession(presetName, baseName .. " " .. I18n.t("copy"))
	local okLoad, err = pcall(self.T.World.deserialize, self.worldID, buffer, 31)
	if not okLoad then
		self:closeSession(newIndex)
		self:addLog(I18n.t("Duplicate load failed: %s", tostring(err)), UI.theme.red)
		return false, err
	end
	local layerCopies = { collider = {}, trigger = {} }
	for _, kind in ipairs({ "collider", "trigger" }) do
		for id, layer in pairs(srcSession.objectLayers and srcSession.objectLayers[kind] or {}) do
			layerCopies[kind][id] = layer
		end
	end
	self.names = copies
	self.userdata = userdataCopies
	self.userdataSources = userdataSourceCopies
	self.objectLayers = layerCopies
	if self.session then self.session.logQuiet = srcSession.logQuiet == true end
	self:storeActiveSession()
	for _, scriptName in ipairs(srcSession.scriptMounts or {}) do
		if not self:mountScript(scriptName) then
			self:addLog(I18n.t("Warning: script '%s' could not be mounted", tostring(scriptName)), UI.theme.yellow)
		end
	end
	self:refreshLists()
	self:refreshStats()
	self:syncBoundaryInputs()
	self:addLog(I18n.t("Duplicated world as '%s'.", newSession.name), UI.theme.accent)
	return true, newSession
end

function App:renameSession(index, name)
	index = index or self.sessionIndex
	local s = self.sessions[index]
	if not s then return false end
	name = Utf8.truncate(trim(name or ""), 48)
	if name == "" then self:addLog(I18n.t("World name cannot be empty"), UI.theme.yellow); return false end
	s.name = name
	if s == self.session then self.session.name = name end
	self:addLog(I18n.t("Renamed world to '%s'.", name), UI.theme.muted)
	return true
end

function App:runningSessionCount()
	local count = 0
	for _, s in ipairs(self.sessions) do if s.running then count = count + 1 end end
	return count
end

function App:runAllSessions()
	self:storeActiveSession()
	for _, s in ipairs(self.sessions) do s.running = true end
	self.running = self.session and self.session.running or self.running
	self:addLog(I18n.t("Running all worlds (%d).", #self.sessions), UI.theme.muted)
	if #self.sessions > App.SESSION_WARNING_THRESHOLD then
		self:addLog(I18n.t("Warning: many worlds are running at once. This can cause severe lag."), UI.theme.warning)
	end
end

function App:pauseAllSessions()
	self:storeActiveSession()
	for _, s in ipairs(self.sessions) do s.running = false end
	self.running = false
	self:addLog(I18n.t("Paused all worlds."), UI.theme.muted)
end

function App:setupRegistries()
	local T = self.T
	T.Material.reset()
	T.Shape.reset()
	Layers.ensureEngine(T)
	T.Material.register("Bouncy", 1.0, 0.95, 0.35, 0.25, T.Material.FrictionCombine.Minimum, 0.0, 0.0)
	T.Material.register("Sticky", 1.2, 0.1, 0.9, 0.8, T.Material.FrictionCombine.Maximum, 0.4, 0.8)
	T.Shape.predefinePolygon("Triangle", { { -1, -1 }, { 1, -1 }, { 0, 1 } })
	T.Shape.predefinePolygon("Diamond", { { 0, -1 }, { 1, 0 }, { 0, 1 }, { -1, 0 } })
	local hexagon = {}
	for i = 0, 5 do
		local angle = (i / 6) * math.pi * 2
		hexagon[#hexagon + 1] = { math.cos(angle), math.sin(angle) }
	end
	T.Shape.predefinePolygon("Hexagon", hexagon)
	self.predefinedShapeNames = { "Triangle", "Diamond", "Hexagon" }
end

function App:addSessionLog(session, text, color)
	local log = session and session.eventLog or self.eventLog
	log[#log + 1] = { text = I18n.t(tostring(text)), color = color or UI.theme.text }
	if #log > 300 then table.remove(log, 1) end
end

function App:addLog(text, color)
	self:addSessionLog(self.session, text, color)
end

function App:clearLog()
	local log = self.eventLog
	for i = #log, 1, -1 do log[i] = nil end
end

function App:installEvents()
	local T = self.T
	local app = self
	local function eventLog(session, color, format, ...)
		if session and not session.logQuiet then app:addSessionLog(session, string.format(format, ...), color) end
	end
	local function sessionFor(worldID)
		return app.sessionByWorldID[worldID]
	end
	T.Event.colliderBegin = function(worldID, bodyID1, colliderID1, bodyID2, colliderID2)
		local s = sessionFor(worldID); if not s then return end
		s.eventCounts.colliderBegin = s.eventCounts.colliderBegin + 1
		s.overlaps.collider[tostring(colliderID1) .. ":" .. tostring(colliderID2)] = true
		eventLog(s, UI.theme.green, "colliderBegin C%d(B%d) <-> C%d(B%d)", colliderID1, bodyID1, colliderID2, bodyID2)
		app:dispatchScriptEvent(worldID, "colliderBegin", { worldID = worldID, bodyID1 = bodyID1, colliderID1 = colliderID1, bodyID2 = bodyID2, colliderID2 = colliderID2 })
	end
	T.Event.collider = function(worldID)
		local s = sessionFor(worldID)
		if s then s.eventCounts.collider = s.eventCounts.collider + 1 end
		app:dispatchScriptEvent(worldID, "collider", nil)
	end
	T.Event.colliderEnd = function(worldID, bodyID1, colliderID1, bodyID2, colliderID2)
		local s = sessionFor(worldID); if not s then return end
		s.eventCounts.colliderEnd = s.eventCounts.colliderEnd + 1
		s.overlaps.collider[tostring(colliderID1) .. ":" .. tostring(colliderID2)] = nil
		eventLog(s, UI.theme.muted, "colliderEnd   C%d(B%d) <-> C%d(B%d)", colliderID1, bodyID1, colliderID2, bodyID2)
		app:dispatchScriptEvent(worldID, "colliderEnd", { worldID = worldID, bodyID1 = bodyID1, colliderID1 = colliderID1, bodyID2 = bodyID2, colliderID2 = colliderID2 })
	end
	T.Event.triggerBegin = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
		local s = sessionFor(worldID); if not s then return end
		s.eventCounts.triggerBegin = s.eventCounts.triggerBegin + 1
		s.overlaps.trigger[tostring(triggerID) .. ":" .. tostring(colliderID)] = { triggerID = triggerID, colliderID = colliderID, otherBodyID = otherBodyID }
		eventLog(s, UI.theme.yellow, "triggerBegin  T%d(B%d) <-> C%d(B%d)", triggerID, triggerBodyID, colliderID, otherBodyID)
		app:dispatchScriptEvent(worldID, "triggerBegin", { worldID = worldID, triggerBodyID = triggerBodyID, triggerID = triggerID, otherBodyID = otherBodyID, colliderID = colliderID })
	end
	T.Event.trigger = function(worldID)
		local s = sessionFor(worldID)
		if s then s.eventCounts.trigger = s.eventCounts.trigger + 1 end
		app:dispatchScriptEvent(worldID, "trigger", nil)
	end
	T.Event.triggerEnd = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
		local s = sessionFor(worldID); if not s then return end
		s.eventCounts.triggerEnd = s.eventCounts.triggerEnd + 1
		s.overlaps.trigger[tostring(triggerID) .. ":" .. tostring(colliderID)] = nil
		eventLog(s, UI.theme.muted, "triggerEnd    T%d(B%d) <-> C%d(B%d)", triggerID, triggerBodyID, colliderID, otherBodyID)
		app:dispatchScriptEvent(worldID, "triggerEnd", { worldID = worldID, triggerBodyID = triggerBodyID, triggerID = triggerID, otherBodyID = otherBodyID, colliderID = colliderID })
	end
end

function App:clearOverlaps()
	for k in pairs(self.overlaps.collider) do self.overlaps.collider[k] = nil end
	for k in pairs(self.overlaps.trigger) do self.overlaps.trigger[k] = nil end
end

function App:purgeOverlaps()
	local T, W, wid = self.T, self.T.World, self.worldID
	if not wid or not W.exists(wid) then return end
	for key in pairs(self.overlaps.collider) do
		local a, b = key:match("^(%d+):(%d+)$")
		if not a or not W.containsCollider(wid, tonumber(a)) or not W.containsCollider(wid, tonumber(b)) then
			self.overlaps.collider[key] = nil
		end
	end
	for key, record in pairs(self.overlaps.trigger) do
		if not W.containsTrigger(wid, record.triggerID) or not W.containsCollider(wid, record.colliderID) then
			self.overlaps.trigger[key] = nil
		end
	end
end

function App:purgeOverlapIDs(colliderSet, triggerSet)
	for key in pairs(self.overlaps.collider) do
		local a, b = key:match("^(%d+):(%d+)$")
		if a and (colliderSet[tonumber(a)] or colliderSet[tonumber(b)]) then self.overlaps.collider[key] = nil end
	end
	for key, record in pairs(self.overlaps.trigger) do
		if triggerSet[record.triggerID] or colliderSet[record.colliderID] then self.overlaps.trigger[key] = nil end
	end
end

function App:applySettings(settings)
	local W, w = self.T.World, self.worldID
	if self.session then self.session.logQuiet = settings.quietEvents == true end
	if settings.gravityX or settings.gravityY then
		W.setGravity(w, settings.gravityX or 0, settings.gravityY or 0)
	end
	if settings.velocityIterations then W.setVelocityIterations(w, settings.velocityIterations) end
	if settings.subSteps then W.setSubSteps(w, settings.subSteps) end
	if settings.positionIterations then W.setPositionIterations(w, settings.positionIterations) end
	if settings.positionCorrection then W.setPositionCorrection(w, settings.positionCorrection) end
	if settings.penetrationSlop then W.setPenetrationSlop(w, settings.penetrationSlop) end
	if settings.restitutionThreshold then W.setRestitutionThreshold(w, settings.restitutionThreshold) end
	if settings.fixedStep ~= nil then
		if settings.fixedStep == false then
			W.setFixedStep(w, nil)
		else
			W.setFixedStep(w, settings.fixedStep, settings.maxSubSteps or W.DefaultMaxSubSteps)
		end
	elseif settings.maxSubSteps then
		local fixed = W.getFixedStep(w)
		W.setFixedStep(w, fixed or (1 / 60), settings.maxSubSteps)
	end
	if settings.sleepingEnabled ~= nil then W.setSleepingEnabled(w, settings.sleepingEnabled) end
	if settings.sleepLinear or settings.sleepAngular or settings.sleepTime then
		local lin, ang, time = W.getSleepSettings(w)
		W.setSleepSettings(w, settings.sleepLinear or lin, settings.sleepAngular or ang, settings.sleepTime or time)
	end
	if settings.boundary ~= nil then
		if settings.boundary == false then
			W.setBoundary(w)
		else
			W.setBoundary(w, settings.boundary[1], settings.boundary[2], settings.boundary[3], settings.boundary[4])
		end
	end
	if settings.gridSize then W.setGridSize(w, settings.gridSize) end
	if settings.maximumCells then W.setSpatialHashMapMaximumCells(w, settings.maximumCells) end
	if settings.broadphase then W.setBroadphase(w, settings.broadphase) end
end

function App:syncBoundaryInputs()
	local W, w = self.T.World, self.worldID
	if not w or not W.exists(w) then return end
	local minX, minY, maxX, maxY = W.getBoundary(w)
	local inputs = self.boundaryInputs
	if minX then
		inputs.minX, inputs.minY, inputs.maxX, inputs.maxY = tostring(minX), tostring(minY), tostring(maxX), tostring(maxY)
	else
		inputs.minX, inputs.minY, inputs.maxX, inputs.maxY = "", "", "", ""
	end
end

function App:loadPreset(name)
	if self.customPresets and name and self.customPresets[name] then
		return self:applyCustomPreset(name)
	end
	local T = self.T
	local W = T.World
	if self.ui then self.ui.activeField = nil end
	if self.worldID then self.sessionByWorldID[self.worldID] = nil end
	if self.worldID and W.exists(self.worldID) then W.destroy(self.worldID) end
	self.worldID = W.create()
	self.drag, self.pan, self.forceHold = nil, nil, nil
	self.objectFilter = "all"
	self:clearOverlaps()
	for k in pairs(self.eventCounts) do self.eventCounts[k] = 0 end
	for _, map in pairs(self.names) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.userdata or {}) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.userdataSources or {}) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.objectLayers) do for id in pairs(map) do map[id] = nil end end
	if self.scriptMounts then for key in pairs(self.scriptMounts) do self.scriptMounts[key] = nil end end
	if self.scriptRuntimes then for key in pairs(self.scriptRuntimes) do self.scriptRuntimes[key] = nil end end
	self.jointDraft = newJointDraft()
	self.jointCreatorOpen = false
	local preset = self.presets[name] or self.presets[self.presetOrder[1]]
	self.currentPreset = preset.name
	self.presetNameInput = ""
	self.presetDescInput = ""
	self.selection.kind, self.selection.id = nil, nil
	self.spawnCounter = 0
	self.leftScroll, self.rightScroll = 0, 0
	self.leftScrollMax, self.rightScrollMax = 0, 0
	self.leftScrollTabs = { worlds = 0, presets = 0, objects = 0 }
	self.searchText = ""
	self:applySettings(preset.settings or {})
	preset.build(self)
	self.camera.x, self.camera.y, self.camera.zoom = preset.camera.x, preset.camera.y, preset.camera.zoom
	self:syncBoundaryInputs()
	self:refreshLists()
	self:refreshStats()
	self:storeActiveSession()
	if preset.mounts then
		for _, scriptName in ipairs(preset.mounts) do self:mountScript(scriptName, true) end
	end
	local displayName = preset.name == "Performance" and "Perf Test" or preset.name
	self:addLog(I18n.t("Loaded preset '%s': %s", I18n.t(displayName), I18n.t(preset.description)), UI.theme.accent)
end

function App:setEngine(name)
	if name ~= "standard" and name ~= "minified" then
		self:addLog(I18n.t("Unknown engine build '%s'", tostring(name)), UI.theme.red)
		return false
	end
	if name == self.engineName then return true end
	if #self.sessions > 1 then
		self:addLog(I18n.t("Close extra worlds before switching the engine build."), UI.theme.yellow)
		return false
	end
	local ok, newT = pcall(Engine.load, name)
	if not ok then
		self:addLog(I18n.t("Failed to load engine: %s", tostring(newT)), UI.theme.red)
		return false
	end
	local previousPreset = self.currentPreset
	self.T = newT
	self.engineName = name
	self:setupRegistries()
	self:installEvents()
	local nextPreset = "Stack"
	if self.customPresets and self.customPresets[previousPreset] then nextPreset = previousPreset
	elseif self.presets[previousPreset] then nextPreset = previousPreset end
	self:loadPreset(nextPreset)
	self:addLog(I18n.t("Switched engine build to %s", name), UI.theme.accent)
	return true
end

function App:makeBody(bodyType, x, y, rotation)
	local T, W, w = self.T, self.T.World, self.worldID
	local id
	if bodyType == T.Body.Type.Static then
		id = W.createStaticBody(w)
	elseif bodyType == T.Body.Type.Kinematic then
		id = W.createKinematicBody(w)
	else
		id = W.createDynamicBody(w)
	end
	W.setBodyPosition(w, id, x or 0, y or 0)
	if rotation then W.setBodyRotation(w, id, rotation) end
	return id
end

function App:attachCollider(bodyID, shapeType, shapeData, materialName, localX, localY, localRotation, layerName)
	local T, W, w = self.T, self.T.World, self.worldID
	local id = W.createCollider(w)
	if bodyID and bodyID ~= 0 then
		W.setColliderBody(w, id, bodyID, localX or 0, localY or 0, localRotation or 0)
	end
	if shapeType == T.Shape.Type.Circle then
		W.setColliderShapeCircle(w, id, shapeData)
	elseif shapeType == T.Shape.Type.Rectangle then
		W.setColliderShapeRectangle(w, id, shapeData[1], shapeData[2])
	elseif shapeType == T.Shape.Type.Polygon then
		W.setColliderShapePolygon(w, id, shapeData)
	elseif shapeType == T.Shape.Type.Point then
		W.setColliderShapePoint(w, id)
	elseif shapeType == T.Shape.Type.Line then
		W.setColliderShapeLine(w, id, shapeData[1], shapeData[2], shapeData[3], shapeData[4])
	elseif shapeType == T.Shape.Type.Grid then
		W.setColliderShapeGrid(w, id, shapeData.width, shapeData.height, shapeData.rows, shapeData.cols, shapeData.cells)
	end
	if materialName then W.setColliderMaterial(w, id, materialName) end
	local resolvedLayer = layerName or "Default"
	W.setColliderLayerMask(w, id, Layers.maskFor(resolvedLayer) or 0)
	self.objectLayers.collider[id] = resolvedLayer
	return id
end

function App:attachTrigger(bodyID, shapeType, shapeData, localX, localY, localRotation, layerName)
	local T, W, w = self.T, self.T.World, self.worldID
	local id = W.createTrigger(w)
	if bodyID and bodyID ~= 0 then
		W.setTriggerBody(w, id, bodyID, localX or 0, localY or 0, localRotation or 0)
	end
	if shapeType == T.Shape.Type.Circle then
		W.setTriggerShapeCircle(w, id, shapeData)
	elseif shapeType == T.Shape.Type.Rectangle then
		W.setTriggerShapeRectangle(w, id, shapeData[1], shapeData[2])
	elseif shapeType == T.Shape.Type.Polygon then
		W.setTriggerShapePolygon(w, id, shapeData)
	elseif shapeType == T.Shape.Type.Point then
		W.setTriggerShapePoint(w, id)
	elseif shapeType == T.Shape.Type.Line then
		W.setTriggerShapeLine(w, id, shapeData[1], shapeData[2], shapeData[3], shapeData[4])
	elseif shapeType == T.Shape.Type.Grid then
		W.setTriggerShapeGrid(w, id, shapeData.width, shapeData.height, shapeData.rows, shapeData.cols, shapeData.cells)
	end
	local resolvedLayer = layerName or "Default"
	W.setTriggerLayerMask(w, id, Layers.maskFor(resolvedLayer) or 0)
	self.objectLayers.trigger[id] = resolvedLayer
	return id
end

function App:spawnPoint()
	local idx = self.spawnCounter
	self.spawnCounter = idx + 1
	local x = self.camera.x + ((idx % 5) - 2) * 1.1
	local y = self.camera.y + ((math.floor(idx / 5) % 3) - 1) * 1.1
	return x, y
end

function App:refreshLists()
	local W, w, T = self.T.World, self.worldID, self.T
	local bodies, colliders, triggers, joints = self.bodyList, self.colliderList, self.triggerList, self.jointList
	if self.bodyTypeCacheWorldID ~= w then
		self.bodyTypeCache = {}
		self.bodyTypeCacheWorldID = w
	end
	local typeCache = self.bodyTypeCache
	local dynamicList = self.dynamicBodyList
	if not dynamicList then dynamicList = {}; self.dynamicBodyList = dynamicList end
	for i = #bodies, 1, -1 do bodies[i] = nil end
	for i = #colliders, 1, -1 do colliders[i] = nil end
	for i = #triggers, 1, -1 do triggers[i] = nil end
	for i = #joints, 1, -1 do joints[i] = nil end
	for i = #dynamicList, 1, -1 do dynamicList[i] = nil end
	if w and W.exists(w) then
		local dynamicType = T.Body.Type.Dynamic
		for _, id in W.iterateBodyIDs(w) do
			bodies[#bodies + 1] = id
			local bodyType = typeCache[id]
			if bodyType == nil then
				bodyType = W.getBodyType(w, id)
				typeCache[id] = bodyType
			end
			if bodyType == dynamicType then dynamicList[#dynamicList + 1] = id end
		end
		for _, id in W.iterateColliderIDs(w) do colliders[#colliders + 1] = id end
		for _, id in W.iterateTriggerIDs(w) do triggers[#triggers + 1] = id end
		for _, id in W.iterateJointIDs(w) do joints[#joints + 1] = id end
	end
	local kind, id = self.selection.kind, self.selection.id
	if kind == "body" and not W.hasBody(w, id) then self.selection.kind, self.selection.id = nil, nil end
	if kind == "collider" and not W.containsCollider(w, id) then self.selection.kind, self.selection.id = nil, nil end
	if kind == "trigger" and not W.containsTrigger(w, id) then self.selection.kind, self.selection.id = nil, nil end
	if kind == "joint" and not W.hasJoint(w, id) then self.selection.kind, self.selection.id = nil, nil end
	local function exists(kindName, objectID)
		if not (w and W.exists(w)) then return false end
		if kindName == "body" then return W.hasBody(w, objectID) end
		if kindName == "collider" then return W.containsCollider(w, objectID) end
		if kindName == "trigger" then return W.containsTrigger(w, objectID) end
		if kindName == "joint" then return W.hasJoint(w, objectID) end
		return true
	end
	for nameKind, map in pairs(self.names) do
		for objectID in pairs(map) do
			if not exists(nameKind, objectID) then map[objectID] = nil end
		end
	end
	for kindName, map in pairs(self.userdata or {}) do
		for objectID in pairs(map) do
			if not exists(kindName, objectID) then map[objectID] = nil end
		end
	end
	for kindName, map in pairs(self.userdataSources or {}) do
		for objectID in pairs(map) do
			if not exists(kindName, objectID) then map[objectID] = nil end
		end
	end
	if self.objectLayers then
		for kindName, map in pairs(self.objectLayers) do
			for objectID in pairs(map) do
				if not exists(kindName, objectID) then map[objectID] = nil end
			end
		end
	end
	self:purgeOverlaps()
end

local MAX_OBJECT_NAME = 48

function App:getObjectName(kind, id)
	local map = self.names and self.names[kind]
	return map and map[id] or nil
end

function App:defaultObjectLabel(kind, id)
	local T, W, w = self.T, self.T.World, self.worldID
	if not w or not W.exists(w) then return tostring(kind) .. " #" .. tostring(id) end
	if kind == "body" then
		if not W.hasBody(w, id) then return I18n.t("Body #%d", id) end
		local bodyType = W.getBodyType(w, id)
		local label = I18n.t("Body #%d  %s", id, bodyTypeLabel(T, bodyType))
		if bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(w, id) then label = label .. I18n.t("  [sleep]") end
		return label
	elseif kind == "collider" then
		local bodyID = W.getColliderBody(w, id)
		return I18n.t("Collider #%d  B%s  %s", id, bodyID and tostring(bodyID) or "-", shapeLabel(T, W.getColliderShape(w, id)))
	elseif kind == "joint" then
		if not W.hasJoint(w, id) then return I18n.t("Joint #%d", id) end
		local bodyID1, bodyID2 = W.getJointBodies(w, id)
		return I18n.t("Joint #%d  %s  B%s↔B%s", id, jointTypeLabel(T, W.getJointType(w, id)), bodyID1 and tostring(bodyID1) or "0", bodyID2 and tostring(bodyID2) or "0")
	else
		local bodyID = W.getTriggerBody(w, id)
		return I18n.t("Trigger #%d  B%s  %s", id, bodyID and tostring(bodyID) or "-", shapeLabel(T, W.getTriggerShape(w, id)))
	end
end

function App:objectDisplayName(kind, id)
	local custom = self:getObjectName(kind, id)
	if custom then return custom .. "  #" .. tostring(id) end
	return self:defaultObjectLabel(kind, id)
end

function App:objectMatchesSearch(kind, id)
	local query = trim(self.searchText or ""):lower()
	if query == "" then return true end
	local custom = self:getObjectName(kind, id)
	local haystack = (custom and (custom .. " " .. self:defaultObjectLabel(kind, id)) or self:defaultObjectLabel(kind, id)):lower()
	return haystack:find(query, 1, true) ~= nil or tostring(id) == query
end

function App:setObjectFilter(filter)
	if filter ~= "all" and filter ~= "body" and filter ~= "collider" and filter ~= "trigger" and filter ~= "joint" then filter = "all" end
	self:setLeftTab("objects")
	self.objectFilter = filter
	self.leftScroll = 0
	if self.leftScrollTabs then self.leftScrollTabs.objects = self.leftScroll end
	self:refreshLists()
end

function App:setSearchText(text)
	self:setLeftTab("objects")
	self.searchText = trim(text or "")
	-- New results start at the top of the Objects tab.
	self.leftScroll = 0
	if self.leftScrollTabs then self.leftScrollTabs.objects = self.leftScroll end
	if self.ui then self.ui:beginFrame() end
end

function App:setObjectName(kind, id, text)
	local W, w = self.T.World, self.worldID
	local exists = false
	if w and W.exists(w) then
		if kind == "body" then exists = W.hasBody(w, id)
		elseif kind == "collider" then exists = W.containsCollider(w, id)
		elseif kind == "trigger" then exists = W.containsTrigger(w, id)
		elseif kind == "joint" then exists = W.hasJoint(w, id) end
	end
	if not exists then self:addLog(I18n.t("Rename failed: object no longer exists"), UI.theme.red); return false end
	local clean = trim(text or "")
	if clean == "" then
		self.names[kind][id] = nil
	else
		if utf8 and utf8.len then
			local length = utf8.len(clean)
			if length and length > MAX_OBJECT_NAME then
				local cut = utf8.offset(clean, MAX_OBJECT_NAME + 1)
				clean = clean:sub(1, cut - 1)
			end
		elseif #clean > MAX_OBJECT_NAME then clean = clean:sub(1, MAX_OBJECT_NAME) end
		self.names[kind][id] = clean
	end
	local kindTitle = I18n.t(kind == "body" and "Body" or (kind == "collider" and "Collider" or (kind == "joint" and "Joint" or "Trigger")))
	if clean == "" then self:addLog(I18n.t("Reset name for %s #%d", kindTitle, id), UI.theme.muted)
	else self:addLog(I18n.t("Renamed %s #%d to '%s'", kindTitle, id, clean), UI.theme.accent) end
	if self.ui then self.ui:beginFrame() end
	return true
end

local function objectKindExists(app, kind, id)
	local W, w = app.T.World, app.worldID
	if not (w and W.exists(w)) then return false end
	if kind == "body" then return W.hasBody(w, id) end
	if kind == "collider" then return W.containsCollider(w, id) end
	if kind == "trigger" then return W.containsTrigger(w, id) end
	if kind == "joint" then return W.hasJoint(w, id) end
	return false
end

function App:getObjectUserdataSource(kind, id)
	local map = self.userdataSources and self.userdataSources[kind]
	return map and map[id] or nil
end

function App:getObjectUserdata(kind, id)
	local map = self.userdata and self.userdata[kind]
	local value = map and map[id]
	if value == nil then return nil end
	return copyPlainData(value)
end

function App:setObjectUserdata(kind, id, text)
	if not objectKindExists(self, kind, id) then
		self:addLog(I18n.t("Userdata change failed: object no longer exists"), UI.theme.red)
		return false
	end
	self.userdata = self.userdata or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.userdataSources = self.userdataSources or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.userdata[kind] = self.userdata[kind] or {}
	self.userdataSources[kind] = self.userdataSources[kind] or {}
	local clean = trim(text or "")
	if clean == "" then
		self.userdata[kind][id] = nil
		self.userdataSources[kind][id] = nil
		self:addLog(I18n.t("Cleared userdata for %s #%d", I18n.t(kind == "body" and "Body" or (kind == "collider" and "Collider" or (kind == "joint" and "Joint" or "Trigger"))), id), UI.theme.muted)
		if self.ui then self.ui:beginFrame() end
		return true
	end
	local value, err = Scripts.loadUserdata(clean)
	if not value then
		self:addLog(I18n.t("Userdata change failed: %s", tostring(err)), UI.theme.red)
		return false
	end
	self.userdataSources[kind][id] = clean
	self.userdata[kind][id] = value
	self:addLog(I18n.t("Updated userdata for %s #%d", I18n.t(kind == "body" and "Body" or (kind == "collider" and "Collider" or (kind == "joint" and "Joint" or "Trigger"))), id), UI.theme.accent)
	if self.ui then self.ui:beginFrame() end
	return true
end

function App:refreshStats()
	local T, W, w = self.T, self.T.World, self.worldID
	local stats = self.stats
	stats.bodyCount = #self.bodyList
	stats.colliderCount = #self.colliderList
	stats.triggerCount = #self.triggerList
	stats.jointCount = #self.jointList
	stats.fps = love.timer.getFPS()
	stats.physicsMs = self.lastPhysicsMs or 0
	if w and W.exists(w) then
		stats.contactCount = W.getContactCount(w)
		local awake = 0
		local dynamicList = self.dynamicBodyList
		if dynamicList then
			for _, id in ipairs(dynamicList) do
				if W.isBodyAwake(w, id) then awake = awake + 1 end
			end
		else
			for _, id in ipairs(self.bodyList) do
				if W.getBodyType(w, id) == T.Body.Type.Dynamic and W.isBodyAwake(w, id) then awake = awake + 1 end
			end
		end
		stats.awakeCount = awake
	else
		stats.contactCount = 0
		stats.awakeCount = 0
	end
end

function App:now()
	if love and love.timer and love.timer.getTime then
		local ok, value = pcall(love.timer.getTime)
		if ok and type(value) == "number" then return value end
	end
	return os.clock()
end

function App:inspectedBodyIDs(session)
	local W = self.T.World
	local wid = session and session.worldID
	if not wid or not W.exists(wid) then return {} end
	local ids, seen = {}, {}
	local function add(bodyID)
		if bodyID and bodyID ~= 0 and not seen[bodyID] and W.hasBody(wid, bodyID) then
			seen[bodyID] = true
			ids[#ids + 1] = bodyID
		end
	end
	local kind, id = self.selection.kind, self.selection.id
	if kind == "body" then
		add(id)
	elseif kind == "collider" then
		add(W.getColliderBody(wid, id))
	elseif kind == "trigger" then
		add(W.getTriggerBody(wid, id))
	elseif kind == "joint" then
		local b1, b2 = W.getJointBodies(wid, id)
		add(b1); add(b2)
	end
	return ids
end

function App:captureInspectedForces(session, w)
	if not session or session ~= self.session then return end
	local W = self.T.World
	local out = {}
	for _, bodyID in ipairs(self:inspectedBodyIDs(session)) do
		local fx, fy = W.getBodyForce(w, bodyID)
		out[bodyID] = { fx = fx, fy = fy, torque = W.getBodyTorque(w, bodyID) }
	end
	session.lastStepForces = out
end

function App:update(dt)
	dt = dt or 0
	if dt < 0 then dt = 0 end
	if dt > 0.1 then dt = 0.1 end
	local W = self.T.World
	if self.performance then self.performance:beginFrame() end
	self:storeActiveSession()
	for _, session in ipairs(self.sessions) do
		local w = session.worldID
		if w and W.exists(w) and session.running and dt > 0 then
			if session == self.session then
				self:applyActiveForces(session, w, dt)
				self:applyKinematicDrag(session, w, dt)
			end
			self:dispatchScriptUpdate(session, dt * session.timeScale)
			if session == self.session then self:captureInspectedForces(session, w) end
			local beforeKB = collectgarbage("count")
			local t0 = self:now()
			local steps = W.tick(w, dt * session.timeScale) or 0
			local elapsed = (self:now() - t0) * 1000
			local afterKB = collectgarbage("count")
			session.lastPhysicsMs = elapsed
			session.stats.lastSteps = steps
			if self.performance then self.performance:addEngine(elapsed, math.max(0, afterKB - beforeKB)) end
		end
	end
	if self.session then self.lastPhysicsMs = self.session.lastPhysicsMs or self.lastPhysicsMs end
	self.statRefreshTimer = (self.statRefreshTimer or 0) + dt
	if self.statRefreshTimer >= 0.15 or #self.bodyList == 0 then
		self.statRefreshTimer = 0
		self:refreshLists()
		self:refreshStats()
	elseif self.session then
		self.stats.physicsMs = self.session.lastPhysicsMs or self.stats.physicsMs
		self.stats.lastSteps = self.session.stats.lastSteps or self.stats.lastSteps
	end
	if self.profileEnabled and not self.profileDisabled and dt > 0 then
		self.profileTimer = (self.profileTimer or 0) + dt
		if self.profileTimer >= Profile.AUTOSAVE_INTERVAL then
			self.profileTimer = 0
			self:saveProfile(false)
		end
	end
end

-- Move and Rotate drags drive kinematic bodies through velocity so they push
-- sleeping and awake dynamics. Releasing the drag stops the prescribed motion.
function App:applyKinematicDrag(session, w, dt)
	local drag = self.drag
	if not drag or not drag.bodyID or drag.kinematic ~= true then return end
	if drag.mode ~= "move" and drag.mode ~= "rotate" then return end
	local W, T = self.T.World, self.T
	if not (w and W.exists(w) and W.hasBody(w, drag.bodyID)) then return end
	if W.getBodyType(w, drag.bodyID) ~= T.Body.Type.Kinematic then return end
	local stepDt = math.max(dt or (1 / 60), 1 / 240)
	if drag.mode == "move" then
		local bx, by = W.getBodyPosition(w, drag.bodyID)
		local tx = drag.targetX or bx
		local ty = drag.targetY or by
		local gain = 0.35
		local vx = (tx - bx) / stepDt * gain
		local vy = (ty - by) / stepDt * gain
		local speed = math.sqrt(vx * vx + vy * vy)
		local maxSpeed = 120
		if speed > maxSpeed then vx = vx / speed * maxSpeed; vy = vy / speed * maxSpeed end
		if math.abs(tx - bx) < 0.001 and math.abs(ty - by) < 0.001 then vx, vy = 0, 0 end
		pcall(W.setBodyVelocity, w, drag.bodyID, vx, vy)
	else
		local current = W.getBodyRotation(w, drag.bodyID)
		local target = drag.targetRotation or current
		local diff = target - current
		while diff > math.pi do diff = diff - math.pi * 2 end
		while diff < -math.pi do diff = diff + math.pi * 2 end
		local av = diff / stepDt * 0.35
		if math.abs(av) > 30 then av = av > 0 and 30 or -30 end
		if math.abs(diff) < 0.001 then av = 0 end
		pcall(W.setBodyAngularVelocity, w, drag.bodyID, av)
	end
end

function App:stepOnce()
	local W, w = self.T.World, self.worldID
	if not w or not W.exists(w) then return 0 end
	local fixed = W.getFixedStep(w)
	local dt = fixed or (1 / 60)
	if self.performance then self.performance:beginFrame() end
	self:applyActiveForces(self.session, w, dt)
	self:applyKinematicDrag(self.session, w, dt)
	self:dispatchScriptUpdate(self.session, dt)
	self:captureInspectedForces(self.session, w)
	local beforeKB = collectgarbage("count")
	local t0 = self:now()
	local ok, err = pcall(W.step, w, dt)
	local elapsed = (self:now() - t0) * 1000
	local afterKB = collectgarbage("count")
	self.lastPhysicsMs = elapsed
	if self.performance then self.performance:addEngine(elapsed, math.max(0, afterKB - beforeKB)) end
	if not ok then
		self:addLog(I18n.t("Step failed: %s", tostring(err)), UI.theme.red)
		return 0
	end
	self.stats.lastSteps = 1
	self:storeActiveSession()
	self:refreshLists()
	if self.ui then self.ui:beginFrame() end -- keep hits valid if called between frames
	self:refreshStats()
	return 1
end

function App:frameAll()
	local T, W, w = self.T, self.T.World, self.worldID
	local minX, minY, maxX, maxY = nil, nil, nil, nil
	local function include(a, b, c, d)
		if c > a and d > b then
			minX = minX and math.min(minX, a) or a
			minY = minY and math.min(minY, b) or b
			maxX = maxX and math.max(maxX, c) or c
			maxY = maxY and math.max(maxY, d) or d
		end
	end
	for _, id in ipairs(self.colliderList) do
		if W.getColliderBody(w, id) then
			local a, b, c, d = W.getColliderAABB(w, id)
			include(a, b, c, d)
		end
	end
	for _, id in ipairs(self.triggerList) do
		if W.getTriggerBody(w, id) then
			local a, b, c, d = W.getTriggerAABB(w, id)
			include(a, b, c, d)
		end
	end
	if not minX then
		self.camera.x, self.camera.y, self.camera.zoom = 0, 4, 42
		return
	end
	local width, height = love.graphics.getDimensions()
	local v = Layout.compute(width, height).viewport
	local pad = 2
	local spanX = math.max(1, maxX - minX + pad * 2)
	local spanY = math.max(1, maxY - minY + pad * 2)
	self.camera.x = (minX + maxX) * 0.5
	self.camera.y = (minY + maxY) * 0.5
	self.camera.zoom = clamp(math.min(v.w / spanX, v.h / spanY) / UI.scale, 4, 200)
end

function App:select(kind, id, locate)
	if self.ui and self.ui.activeField then self.ui:commitField() end
	if self.forceHold then self:stopForceHold() end
	if self.session and (self.selection.kind ~= kind or self.selection.id ~= id) then self.session.lastStepForces = {} end
	self.selection.kind, self.selection.id = kind, id
	if kind then
		self.rightTab = "inspector"
		if locate then self.rightScroll = 0 end
	end
	self.drag = nil
end

function App:locateObject(kind, id)
	local W, w = self.T.World, self.worldID
	if not (w and W.exists(w)) then return false end
	local minX, minY, maxX, maxY
	local function expand(a, b, c, d)
		if type(a) ~= "number" then return end
		if not minX or a < minX then minX = a end
		if not minY or b < minY then minY = b end
		if not maxX or c > maxX then maxX = c end
		if not maxY or d > maxY then maxY = d end
	end
	local ok = false
	if kind == "body" and W.hasBody(w, id) then
		local okA, a, b, c, d = pcall(W.getBodyAABB, w, id)
		if okA then expand(a, b, c, d); ok = true end
	elseif kind == "collider" and W.containsCollider(w, id) then
		local okA, a, b, c, d = pcall(W.getColliderAABB, w, id)
		if okA then expand(a, b, c, d); ok = true end
	elseif kind == "trigger" and W.containsTrigger(w, id) then
		local okA, a, b, c, d = pcall(W.getTriggerAABB, w, id)
		if okA then expand(a, b, c, d); ok = true end
	elseif kind == "joint" and W.hasJoint(w, id) then
		local a1x, a1y = W.getJointAnchor1(w, id)
		local a2x, a2y = W.getJointAnchor2(w, id)
		expand(a1x, a1y, a1x, a1y)
		expand(a2x, a2y, a2x, a2y)
		ok = true
	end
	if not ok or not minX then return false end
	self.camera.x = (minX + maxX) * 0.5
	self.camera.y = (minY + maxY) * 0.5
	return true
end

function App:clickSelect(kind, id)
	if not kind then
		self.lastSelectClick = nil
		self:select(nil, nil)
		return
	end
	local now = self:now()
	local last = self.lastSelectClick
	local isDouble = last and last.kind == kind and last.id == id and (now - (self.lastSelectClickTime or -1)) <= 0.4
	self.lastSelectClick = { kind = kind, id = id }
	self.lastSelectClickTime = now
	if isDouble then
		self.lastSelectClick = nil
		self:select(kind, id, true)
		self:locateObject(kind, id)
	else
		self:select(kind, id, false)
	end
end

function App:setLeftTab(tab)
	if tab ~= "worlds" and tab ~= "presets" and tab ~= "objects" then return false end
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self.leftScrollTabs = self.leftScrollTabs or { worlds = 0, presets = 0, objects = 0 }
	self.leftScrollTabs[self.leftTab or "worlds"] = self.leftScroll or 0
	self.leftTab = tab
	self.leftScroll = self.leftScrollTabs[tab] or 0
	self.leftScrollMax = 0
	return true
end

function App:setScrollValue(target, value)
	value = value or 0
	if target == "left" then
		self.leftScroll = clamp(value, 0, self.leftScrollMax or 0)
	elseif target == "right" then
		self.rightScroll = clamp(value, 0, self.rightScrollMax or 0)
	elseif target == "layerEditor" then
		self.layerEditorScroll = clamp(value, 0, self.layerEditorScrollMax or 0)
	elseif target == "scriptEditor" then
		self.scriptEditor.scroll = math.floor(clamp(value, 0, self.scriptEditorScrollMax or 0))
	end
end

function App:beginScrollDrag(scroll, y)
	if not scroll or not scroll.target then return end
	local current = 0
	if scroll.target == "left" then current = self.leftScroll or 0
	elseif scroll.target == "right" then current = self.rightScroll or 0
	elseif scroll.target == "layerEditor" then current = self.layerEditorScroll or 0
	elseif scroll.target == "scriptEditor" then current = self.scriptEditor.scroll or 0 end
	local travel = scroll.trackH - scroll.thumbH
	local value = current
	if scroll.thumbH < scroll.trackH and (y < scroll.thumbY or y > scroll.thumbY + scroll.thumbH) then
		local ratio = clamp((y - scroll.trackY - scroll.thumbH * 0.5) / travel, 0, 1)
		value = ratio * scroll.maxScroll
		self:setScrollValue(scroll.target, value)
	end
	self.scrollDrag = {
		target = scroll.target, startY = y, startValue = value,
		trackH = scroll.trackH, thumbH = scroll.thumbH, maxScroll = scroll.maxScroll,
	}
end

local VALID_TOOLS = { move = true, rotate = true, select = true, scale = true, push = true, torque = true }

function App:setTool(tool)
	if not VALID_TOOLS[tool] then tool = "select" end
	if self.forceHold then self:stopForceHold() end
	self.tool = tool
	self.drag = nil
	self:addLog(I18n.t("Tool: %s", tool), UI.theme.muted)
end

local FORCE_SETTING_FIELDS = {
	pushX = true, pushY = true, torque = true,
	dragSpring = true, dragDamping = true, torqueSpring = true, torqueDamping = true,
}

function App:setForceSetting(field, text)
	if not FORCE_SETTING_FIELDS[field] then return false end
	local value = parseNumber(text)
	if value == nil or value < 0 then
		self:addLog(I18n.t("Invalid number"), UI.theme.red)
		return false
	end
	self.forceSettings[field] = value
	return true
end

function App:applyProfileState(data)
	local clean = Profile.sanitize(data)
	if not clean then return false end
	local entries = clean.sessions or {}
	-- Reconcile live worlds with the profile: close extras, create missing
	-- ones, and rebuild each entry's preset and run state.
	if #entries > 0 then
		while #self.sessions > #entries do
			self:closeSession(#self.sessions)
		end
		for i = #self.sessions + 1, #entries do
			local entry = entries[i]
			local preset = entry.preset or "Stack"
			if not self.presets[preset] and not (self.customPresets and self.customPresets[preset]) then preset = "Stack" end
			self:createSession(preset, entry.name, true)
		end
		for i = 1, #entries do
			local entry = entries[i]
			self:activateSession(i)
			local validPreset = entry.preset and (self.presets[entry.preset] or (self.customPresets and self.customPresets[entry.preset]))
			if validPreset and self.currentPreset ~= entry.preset then self:loadPreset(entry.preset) end
			local s = self.sessions[i]
			if s then
				s.name = entry.name or s.name
				s.running = entry.running ~= false
				s.timeScale = entry.timeScale or 1
				self:storeActiveSession()
			end
		end
		local target = clean.activeSessionIndex or 1
		if clean.activeSessionName then
			for i = 1, #self.sessions do
				if self.sessions[i].name == clean.activeSessionName then target = i; break end
			end
		end
		target = math.max(1, math.min(#self.sessions, math.floor(target)))
		self:activateSession(target)
	end
	self.selection.kind, self.selection.id = nil, nil
	for key, defaultValue in pairs(App.DEBUG_DEFAULTS) do
		if type(clean.debug[key]) == "boolean" then self.debug[key] = clean.debug[key] else self.debug[key] = defaultValue end
	end
	for key, defaultValue in pairs(App.TOOL_DEFAULTS) do
		local value = clean.toolStrength[key]
		self.forceSettings[key] = (type(value) == "number" and value >= 0) and value or defaultValue
	end
	if clean.tool then self.tool = clean.tool end
	if clean.rightTab then self.rightTab = clean.rightTab end
	if clean.leftTab then self.leftTab = clean.leftTab end
	self.leftScrollTabs = { worlds = 0, presets = 0, objects = 0 }
	self.leftScroll, self.rightScroll = 0, 0
	self.objectFilter = clean.objectFilter or "all"
	self.searchText = ""
	if self.performance then
		local perf = clean.performance or {}
		self.performance:setSampleMs(tonumber(perf.sampleMs) or 0)
		self.performance:setStatMode(perf.statMode or "all")
		self.performance.paused = perf.paused == true
	end
	if clean.timeScale and self.session then self.session.timeScale = clean.timeScale; self.timeScale = clean.timeScale end
	if type(clean.jitEnabled) == "boolean" and self:isJitAvailable() and self:isJitEnabled() ~= clean.jitEnabled then self:setJitEnabled(clean.jitEnabled) end
	if self.ui then self.ui:beginFrame() end
	return true
end

function App:collectProfile()
	local sessions = {}
	for i, s in ipairs(self.sessions or {}) do
		sessions[i] = { name = s.name, preset = s.currentPreset, running = s.running, timeScale = s.timeScale }
	end
	local perf = self.performance
	return {
		version = Profile.VERSION,
		enabled = self.profileEnabled ~= false,
		engine = self.engineName,
		language = I18n.code(),
		themeId = Theme.activeId or "light",
		font = UI.fontFile,
		jitEnabled = self:isJitEnabled(),
		tool = self.tool,
		rightTab = self.rightTab,
		leftTab = self.leftTab,
		objectFilter = self.objectFilter,
		debug = copyPlainData(self.debug),
		toolStrength = copyPlainData(self.forceSettings),
		timeScale = self.timeScale,
		activeSessionName = self.session and self.session.name or nil,
		activeSessionIndex = self.sessionIndex,
		sessions = sessions,
		performance = perf and { sampleMs = perf.sampleMs, statMode = perf.statMode, paused = perf.paused } or nil,
	}
end

function App:saveProfile(manual)
	if not manual and (not self.profileEnabled or self.profileDisabled) then return false end
	self:storeActiveSession()
	local ok, err = Profile.save(self:collectProfile())
	if not ok then
		self:addLog(I18n.t("Profile save failed: %s", tostring(err)), UI.theme.red)
		return false, err
	end
	self.profileWarningShown = nil
	self.lastProfileSave = self:now()
	if manual then self:addLog(I18n.t("Profile saved to %s", Profile.getPath()), UI.theme.muted) end
	return true
end

function App:loadProfile()
	local data, err = Profile.read()
	if not data then
		self:addLog(I18n.t("Profile load failed: %s", tostring(err or I18n.t("file not found"))), UI.theme.red)
		return false, err
	end
	if data.language and I18n.setLanguage(data.language) then self.language = data.language end
	if data.themeId and Theme.get(data.themeId) then
		Theme.apply(data.themeId)
		local active = Theme.get()
		self.themeDraft = active and Theme.copyData(active) or nil
		if data.font and Fonts.has(data.font) and self.themeDraft and self.themeDraft.typography then
			self.themeDraft.typography.font = data.font
			UI.applyTheme(self.themeDraft)
		end
		self.ui:reloadFonts()
	end
	if data.engine and data.engine ~= self.engineName then
		if #self.sessions > 1 then
			self:addLog(I18n.t("Close extra worlds before switching engine from the profile."), UI.theme.yellow)
		else
			self.profileLoaded = data
			self:setEngine(data.engine)
		end
	end
	self:applyProfileState(data)
	self.profileLoaded = data
	self.profileEnabled = data.enabled ~= false
	self:addLog(I18n.t("Profile loaded from %s", Profile.getPath()), UI.theme.accent)
	return true
end

function App:clearProfile()
	local ok, err = Profile.clear()
	if not ok then self:addLog(I18n.t("Profile clear failed: %s", tostring(err)), UI.theme.red); return false end
	self.profileLoaded = nil
	for key, defaultValue in pairs(App.DEBUG_DEFAULTS) do self.debug[key] = defaultValue end
	for key, defaultValue in pairs(App.TOOL_DEFAULTS) do self.forceSettings[key] = defaultValue end
	self.tool = "select"
	self.rightTab = "inspector"
	self:setLeftTab("worlds")
	self.objectFilter = "all"
	self.searchText = ""
	self.timeScale = 1
	if self.session then self.session.timeScale = 1 end
	if self.performance then
		self.performance:setSampleMs(0)
		self.performance:setStatMode("all")
		self.performance.paused = false
	end
	self.profileTimer = 0
	self:addLog(I18n.t("Profile cleared"), UI.theme.muted)
	return true
end

function App:setProfileEnabled(enabled)
	self.profileEnabled = enabled == true
	if self.profileEnabled then self.profileTimer = 0 end
	self:addLog(self.profileEnabled and I18n.t("Profile autosave enabled") or I18n.t("Profile autosave disabled"), UI.theme.muted)
	return true
end

function App:setPerformanceStatMode(mode)
	if not self.performance then return false end
	local ok, err = self.performance:setStatMode(mode)
	if not ok then self:addLog(I18n.t("Invalid statistic mode: %s", tostring(err)), UI.theme.red) end
	return ok
end

function App:setPerformanceSampleMs(text)
	local value = parseNumber(text)
	if value == nil or value < 0 or value > 60000 then
		self:addLog(I18n.t("Invalid sampling interval: %s", tostring(text)), UI.theme.red)
		return false
	end
	if self.performance then self.performance:setSampleMs(value) end
	return true
end

function App:resetDebugDefaults()
	for key, value in pairs(App.DEBUG_DEFAULTS) do self.debug[key] = value end
	local W, w = self.T.World, self.worldID
	if w and W.exists(w) then pcall(W.setSleepingStayEvents, w, false) end
	self:addLog(I18n.t("Debug overlay defaults restored"), UI.theme.muted)
	return true
end

function App:resetToolDefaults()
	for key, value in pairs(App.TOOL_DEFAULTS) do self.forceSettings[key] = value end
	self:addLog(I18n.t("Tool strength defaults restored"), UI.theme.muted)
	return true
end

function App:resetSolverDefaults()
	local W, w = self.T.World, self.worldID
	if not (w and W.exists(w)) then return false end
	local d = App.SOLVER_DEFAULTS
	local ok, err = pcall(function()
		W.setGravity(w, d.gravityX, d.gravityY)
		W.setVelocityIterations(w, d.velocityIterations)
		W.setSubSteps(w, d.subSteps)
		W.setPositionIterations(w, d.positionIterations)
		W.setPositionCorrection(w, d.positionCorrection)
		W.setPenetrationSlop(w, d.penetrationSlop)
		W.setRestitutionThreshold(w, d.restitutionThreshold)
		W.setFixedStep(w, d.fixedStep, d.maxSubSteps)
		W.setSleepingEnabled(w, d.sleepingEnabled)
		W.setSleepSettings(w, d.sleepLinearThreshold, d.sleepAngularThreshold, d.sleepTimeThreshold)
	end)
	if not ok then self:addLog(I18n.t("Reset solver defaults failed: %s", tostring(err)), UI.theme.red); return false end
	self:syncBoundaryInputs()
	self:refreshStats()
	self:storeActiveSession()
	self:addLog(I18n.t("Solver defaults restored"), UI.theme.muted)
	return true
end

function App:shutdown()
	if self.shutdownDone then return end
	self.shutdownDone = true
	if self.profileEnabled and not self.profileDisabled then self:saveProfile(false) end
end

function App:startForceHold(kind, dir)
	local bodyID = self:selectedDynamicBody()
	if not bodyID then
		self:addLog(I18n.t("Select a dynamic body to apply forces."), UI.theme.yellow)
		return false
	end
	self.forceHold = { kind = kind, dir = dir, bodyID = bodyID }
	self:addLog(I18n.t("Holding %s on Body #%d (release to stop).", kind == "torque" and "torque" or "force", bodyID), UI.theme.accent)
	return true
end

function App:stopForceHold()
	local hold = self.forceHold
	self.forceHold = nil
	if hold and hold.bodyID then
		local W, w = self.T.World, self.worldID
		if w and W.exists(w) then pcall(W.clearBodyForces, w, hold.bodyID) end
	end
end

function App:applyActiveForces(session, w, dt)
	local W, T = self.T.World, self.T
	if self.ui and self.ui.activeField then return end
	if not session or session ~= self.session then return end
	if not w or not W.exists(w) then return end
	local fs = self.forceSettings
	local sums = { fx = 0, fy = 0, torque = 0 }
	local bodyID = nil
	local hold = self.forceHold
	if hold and hold.bodyID and W.hasBody(w, hold.bodyID) and W.getBodyType(w, hold.bodyID) == T.Body.Type.Dynamic then
		bodyID = hold.bodyID
		if hold.kind == "torque" then
			sums.torque = sums.torque + ((hold.dir == "cw" and -1 or 1) * fs.torque)
		else
			if hold.dir == "left" then sums.fx = sums.fx - fs.pushX elseif hold.dir == "right" then sums.fx = sums.fx + fs.pushX end
			if hold.dir == "down" then sums.fy = sums.fy - fs.pushY elseif hold.dir == "up" then sums.fy = sums.fy + fs.pushY end
		end
	end
	local kb = love and love.keyboard and love.keyboard.isDown or nil
	if not bodyID and kb then
		local dynamicID = self:selectedDynamicBody()
		if dynamicID then
			local l = kb("left"); local r = kb("right"); local u = kb("up"); local d = kb("down")
			local ccw = kb("["); local cw = kb("]")
			if l or r or u or d or ccw or cw then
				bodyID = dynamicID
				if l then sums.fx = sums.fx - fs.pushX end
				if r then sums.fx = sums.fx + fs.pushX end
				if u then sums.fy = sums.fy + fs.pushY end
				if d then sums.fy = sums.fy - fs.pushY end
				if ccw then sums.torque = sums.torque + fs.torque end
				if cw then sums.torque = sums.torque - fs.torque end
			end
		end
	end
	local drag = self.drag
	if not bodyID and drag and (drag.mode == "push" or drag.mode == "torque") then
		if drag.bodyID and W.hasBody(w, drag.bodyID) and W.getBodyType(w, drag.bodyID) == T.Body.Type.Dynamic then
			bodyID = drag.bodyID
			local bx, by = W.getBodyPosition(w, bodyID)
			local tx = drag.targetX or bx
			local ty = drag.targetY or by
			if drag.mode == "push" then
				local vx, vy = W.getBodyVelocity(w, bodyID)
				local mass = select(1, W.getBodyMass(w, bodyID))
				sums.fx = (tx - bx) * fs.dragSpring * mass - vx * fs.dragDamping * mass
				sums.fy = (ty - by) * fs.dragSpring * mass - vy * fs.dragDamping * mass
			else
				local desired = math.atan2(ty - by, tx - bx)
				local current = W.getBodyRotation(w, bodyID)
				local diff = desired - current
				while diff > math.pi do diff = diff - math.pi * 2 end
				while diff < -math.pi do diff = diff + math.pi * 2 end
				local _, av = 0, W.getBodyAngularVelocity(w, bodyID)
				local angularMass = select(1, W.getBodyAngularMass(w, bodyID))
				sums.torque = diff * fs.torqueSpring * angularMass - av * fs.torqueDamping * angularMass
			end
		end
	end
	if not bodyID then return end
	if sums.fx ~= 0 or sums.fy ~= 0 then pcall(W.applyForce, w, bodyID, sums.fx, sums.fy) end
	if sums.torque ~= 0 then pcall(W.applyTorque, w, bodyID, sums.torque) end
end

function App:toggleRunning()
	self.running = not self.running
	if not self.running and self.forceHold then self:stopForceHold() end
	self:storeActiveSession()
	self:addLog(self.running and "Simulation running" or "Simulation paused", UI.theme.muted)
end

function App:cycleTimeScale()
	local scales = { 0.25, 0.5, 1, 2 }
	local nextScale = 1
	for i = 1, #scales do
		if scales[i] == self.timeScale then
			nextScale = scales[(i % #scales) + 1]
			break
		end
	end
	self.timeScale = nextScale
	self:addLog(I18n.t("Time scale: %sx", tostring(nextScale)), UI.theme.muted)
end

function App:toggleDebug(key)
	self.debug[key] = not self.debug[key]
end

function App:isJitAvailable()
	return jitLib ~= nil
end

function App:isJitEnabled()
	if not jitLib then return false end
	local ok, enabled = pcall(jitLib.status)
	if not ok then return false end
	return enabled == true
end

function App:setJitEnabled(enabled)
	if type(enabled) ~= "boolean" then return false end
	if not jitLib then return false end
	local ok, err = pcall(function()
		if enabled then jitLib.on() else jitLib.off() end
		if type(jitLib.flush) == "function" then jitLib.flush() end
	end)
	if not ok then
		self:addLog(I18n.t("JIT change failed: %s", tostring(err)), UI.theme.red)
		return false
	end
	self:addLog(I18n.t(enabled and "LuaJIT compiler enabled" or "LuaJIT compiler disabled"), UI.theme.muted)
	return true
end

function App:selectTheme(id)
	local ok, err = Theme.apply(id)
	if not ok then self:addLog(I18n.t("Theme change failed: %s", tostring(err)), UI.theme.red); return false end
	local data = Theme.get(id)
	self.themeDraft = data and Theme.copyData(data) or nil
	self.ui:reloadFonts()
	self:resetPanelScroll()
	self:addLog(I18n.t("Applied theme '%s'.", data and data.name or tostring(id)), UI.theme.accent)
	return true
end

function App:resetPanelScroll()
	self.leftScroll = 0
	self.rightScroll = 0
end

function App:refreshUIMetrics()
	UI.setGlobalScale(Savedir.getUIScale())
	self.ui:reloadFonts()
	if Render.refreshMetrics then Render.refreshMetrics() end
	self:resetPanelScroll()
end

function App:selectThemeFont(file)
	if not self.themeDraft or not self.themeDraft.typography then return false end
	if not Fonts.has(file) then
		self:addLog(I18n.t("Font not found: %s", tostring(file)), UI.theme.red)
		return false
	end
	self.themeDraft.typography.font = file
	UI.applyTheme(self.themeDraft)
	self.ui:reloadFonts()
	self:resetPanelScroll()
	self:addLog(I18n.t("Theme font: %s", Fonts.displayName(file)), UI.theme.muted)
	return true
end

function App:rescanFonts()
	Fonts.scan()
	self:addLog(I18n.t("Found %d font(s) under fonts/", #Fonts.list), UI.theme.muted)
	return #Fonts.list
end

function App:setThemeMetric(field, text)
	if not self.themeDraft or not self.themeDraft.typography then return false end
	if field ~= "fontScale" and field ~= "uiScale" then return false end
	local value = parseNumber(text)
	if value == nil then
		self:addLog(I18n.t("Invalid number '%s'", tostring(text)), UI.theme.red)
		return false
	end
	local minValue = field == "fontScale" and Theme.FONT_SCALE_MIN or Theme.UI_SCALE_MIN
	local maxValue = field == "fontScale" and Theme.FONT_SCALE_MAX or Theme.UI_SCALE_MAX
	if value < minValue or value > maxValue then
		self:addLog(I18n.t("Value out of range: %s", tostring(text)), UI.theme.red)
		return false
	end
	self.themeDraft.typography[field] = value
	UI.applyTheme(self.themeDraft)
	self.ui:reloadFonts()
	self:resetPanelScroll()
	return true
end

function App:setGlobalUIScale(text)
	local value = parseNumber(text)
	if value == nil then
		self:addLog(I18n.t("Invalid number '%s'", tostring(text)), UI.theme.red)
		return false
	end
	local ok, err = Savedir.setUIScale(value)
	if not ok then self:addLog(I18n.t("UI scale change failed: %s", tostring(err)), UI.theme.red); return false end
	self:refreshUIMetrics()
	self:addLog(I18n.t("Interface scale: %.2fx", value), UI.theme.muted)
	return true
end

function App:resetGlobalUIScale()
	return self:setGlobalUIScale("1")
end

function App:setThemeColor(scope, key, value)
	if not self.themeDraft or not self.themeDraft[scope] or self.themeDraft[scope][key] == nil then return false end
	local clean = trim(value or ""):lower()
	if clean:sub(1, 1) ~= "#" then clean = "#" .. clean end
	if not Theme.isHex(clean) then
		self:addLog(I18n.t("Invalid color '%s' (use #rrggbb)", tostring(value)), UI.theme.red)
		return false
	end
	self.themeDraft[scope][key] = clean
	UI.applyTheme(self.themeDraft)
	return true
end

function App:setThemeText(field, text)
	if not self.themeDraft then return false end
	if field == "name" then
		local clean = trim(text or ""):sub(1, 64)
		if clean == "" then self:addLog(I18n.t("Theme name cannot be empty"), UI.theme.yellow); return false end
		self.themeDraft.name = clean
	elseif field == "id" then
		self.themeDraft.id = Theme.sanitizeId(text or "")
	else return false end
	return true
end

function App:resetThemeDraft()
	local data = Theme.get()
	if not data then return false end
	self.themeDraft = Theme.copyData(data)
	UI.applyTheme(self.themeDraft)
	self.ui:reloadFonts()
	self:resetPanelScroll()
	return true
end

function App:exportTheme()
	if not self.themeDraft then return false end
	local ok, result = Theme.export(self.themeDraft.id, self.themeDraft.name, self.themeDraft.colors, self.themeDraft.viewport, self.themeDraft.typography)
	if not ok then self:addLog(I18n.t("Theme export failed: %s", tostring(result)), UI.theme.red); return false end
	local saved = Theme.get(self.themeDraft.id)
	if saved then self.themeDraft = Theme.copyData(saved) end
	self:addLog(I18n.t("Exported theme '%s' to %s", self.themeDraft.name, tostring(result)), UI.theme.green)
	return true
end

function App:setLanguage(code)
	if not I18n.setLanguage(code) then return false end
	self.language = code
	self:addLog(I18n.t("Language: %s", I18n.label(code)), UI.theme.muted)
	return true
end

function App:toggleLanguage()
	local code = I18n.next()
	self.language = code
	self:addLog(I18n.t("Language: %s", I18n.label(code)), UI.theme.muted)
	return code
end

function App:pickAt(worldX, worldY)
	local T, W, w = self.T, self.T.World, self.worldID
	local Collision = T.Collision
	local function pointInPolygon(vertices, px, py)
		local count = #vertices
		if count < 3 then return false end
		local area = 0
		for i = 1, count do
			local a = vertices[i]
			local b = vertices[i % count + 1]
			area = area + a[1] * b[2] - b[1] * a[2]
		end
		local sign = area >= 0 and 1 or -1
		for i = 1, count do
			local a = vertices[i]
			local b = vertices[i % count + 1]
			local cross = (b[1] - a[1]) * (py - a[2]) - (b[2] - a[2]) * (px - a[1])
			if cross * sign < -1e-9 then return false end
		end
		return true
	end
	local function hitShape(shape, data, bodyID, localX, localY, kind, id)
		local bx, by = W.getBodyPosition(w, bodyID)
		local rot = W.getBodyRotation(w, bodyID)
		if shape == T.Shape.Type.Circle then
			local c, s = math.cos(rot), math.sin(rot)
			local cx = bx + c * localX - s * localY
			local cy = by + s * localX + c * localY
			if Collision.checkCircleWithCircle(cx, cy, data, worldX, worldY, 0) then return true end
		elseif shape == T.Shape.Type.Rectangle or shape == T.Shape.Type.Polygon then
			local vertices = kind == "collider" and W.getColliderVertices(w, id) or W.getTriggerVertices(w, id)
			if pointInPolygon(vertices, worldX, worldY) then return true end
		elseif shape == T.Shape.Type.Point then
			local px, py
			if kind == "collider" then px, py = W.getColliderPoint(w, id) else px, py = W.getTriggerPoint(w, id) end
			if px then
				local tolerance = UI.px(10) / (self.camera.zoom * UI.scale)
				return (worldX - px) ^ 2 + (worldY - py) ^ 2 <= tolerance * tolerance
			end
		elseif shape == T.Shape.Type.Line then
			local x1, y1, x2, y2
			if kind == "collider" then x1, y1, x2, y2 = W.getColliderLineEndpoints(w, id) else x1, y1, x2, y2 = W.getTriggerLineEndpoints(w, id) end
			if x1 then
				local tolerance = UI.px(8) / (self.camera.zoom * UI.scale)
				local dx, dy = x2 - x1, y2 - y1
				local len2 = dx * dx + dy * dy
				local u = len2 > 0 and clamp(((worldX - x1) * dx + (worldY - y1) * dy) / len2, 0, 1) or 0
				local cx, cy = x1 + dx * u, y1 + dy * u
				return (worldX - cx) ^ 2 + (worldY - cy) ^ 2 <= tolerance * tolerance
			end
		elseif shape == T.Shape.Type.Grid then
			local width, height, rows, cols, cells
			if kind == "collider" then width, height, rows, cols, cells = W.getColliderGrid(w, id) else width, height, rows, cols, cells = W.getTriggerGrid(w, id) end
			if width then
				local lx, ly, lr
				if kind == "collider" then
					lx, ly = W.getColliderLocalPosition(w, id)
					lr = W.getColliderLocalRotation(w, id)
				else
					lx, ly = W.getTriggerLocalPosition(w, id)
					lr = W.getTriggerLocalRotation(w, id)
				end
				local worldRot = rot + lr
				local c, s = math.cos(-worldRot), math.sin(-worldRot)
				local dx, dy = worldX - bx, worldY - by
				local pxLocal = c * dx - s * dy - lx
				local pyLocal = s * dx + c * dy - ly
				if math.abs(pxLocal) <= width * 0.5 and math.abs(pyLocal) <= height * 0.5 then
					local col = math.floor((pxLocal + width * 0.5) / (width / cols)) + 1
					local row = math.floor((height * 0.5 - pyLocal) / (height / rows)) + 1
					col = clamp(col, 1, cols); row = clamp(row, 1, rows)
					return cells[(row - 1) * cols + col] == true
				end
			end
		end
		return false
	end
	local function jointHit(id)
		local ax, ay = W.getJointAnchor1(w, id)
		local bx, by = W.getJointAnchor2(w, id)
		local tolerance = UI.px(10) / (self.camera.zoom * UI.scale)
		local dx, dy = bx - ax, by - ay
		local len2 = dx * dx + dy * dy
		local t = 0
		if len2 > 0 then t = clamp(((worldX - ax) * dx + (worldY - ay) * dy) / len2, 0, 1) end
		local cx, cy = ax + dx * t, ay + dy * t
		local d2 = (worldX - cx) ^ 2 + (worldY - cy) ^ 2
		local mx, my = (ax + bx) * 0.5, (ay + by) * 0.5
		local dm2 = (worldX - mx) ^ 2 + (worldY - my) ^ 2
		return d2 <= tolerance * tolerance or dm2 <= (tolerance * 1.4) ^ 2
	end
	for i = #self.jointList, 1, -1 do
		local id = self.jointList[i]
		if W.hasJoint(w, id) and jointHit(id) then return "joint", id end
	end
	for i = #self.colliderList, 1, -1 do
		local id = self.colliderList[i]
		local bodyID = W.getColliderBody(w, id)
		if bodyID then
			local shape = W.getColliderShape(w, id)
			if shape ~= T.Shape.Type.None then
				local data = W.getColliderShapeData(w, id)
				local lx, ly = W.getColliderLocalPosition(w, id)
				if hitShape(shape, data, bodyID, lx, ly, "collider", id) then return "collider", id end
			end
		end
	end
	for i = #self.triggerList, 1, -1 do
		local id = self.triggerList[i]
		local bodyID = W.getTriggerBody(w, id)
		if bodyID then
			local shape = W.getTriggerShape(w, id)
			if shape ~= T.Shape.Type.None then
				local data = W.getTriggerShapeData(w, id)
				local lx, ly = W.getTriggerLocalPosition(w, id)
				if hitShape(shape, data, bodyID, lx, ly, "trigger", id) then return "trigger", id end
			end
		end
	end
	return nil, nil
end

function App:createBody(kind)
	local T, W, w = self.T, self.T.World, self.worldID
	local bodyType
	if type(kind) == "number" then bodyType = kind
	elseif kind == "Static" or kind == "static" then bodyType = T.Body.Type.Static
	elseif kind == "Kinematic" or kind == "kinematic" then bodyType = T.Body.Type.Kinematic
	else bodyType = T.Body.Type.Dynamic end
	local x, y = self:spawnPoint()
	local ok, bodyID = pcall(self.makeBody, self, bodyType, x, y, 0)
	if not ok then self:addLog(I18n.t("Create body failed: %s", tostring(bodyID)), UI.theme.red); return nil end
	local colId = self:attachCollider(bodyID, T.Shape.Type.Rectangle, { 1.5, 1.1 }, nil, 0, 0, 0, nil)
	self:select("body", bodyID)
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Created %s body #%d with collider #%d", bodyTypeLabel(T, bodyType), bodyID, colId), UI.theme.accent)
	return bodyID
end

function App:createCollider()
	local T, W, w = self.T, self.T.World, self.worldID
	local ok, id = pcall(W.createCollider, w)
	if not ok then self:addLog(I18n.t("Create collider failed: %s", tostring(id)), UI.theme.red); return nil end
	self:select("collider", id)
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Created collider #%d (unbound; set Body in Inspector)", id), UI.theme.accent)
	return id
end

function App:createTrigger()
	local T, W, w = self.T, self.T.World, self.worldID
	local ok, id = pcall(W.createTrigger, w)
	if not ok then self:addLog(I18n.t("Create trigger failed: %s", tostring(id)), UI.theme.red); return nil end
	self:select("trigger", id)
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Created trigger #%d (unbound; set Body in Inspector)", id), UI.theme.accent)
	return id
end

function App:selectedBodyID()
	local T, W, w = self.T, self.T.World, self.worldID
	local kind, id = self.selection.kind, self.selection.id
	if not kind then return nil end
	if kind == "body" then return id end
	if kind == "collider" then return W.getColliderBody(w, id) end
	if kind == "trigger" then return W.getTriggerBody(w, id) end
	return nil
end

function App:addColliderToSelectedBody()
	local bodyID = self:selectedBodyID()
	if not bodyID then self:addLog(I18n.t("Select a body (or a bound collider/trigger) first"), UI.theme.yellow); return nil end
	local T = self.T
	local ok, colId = pcall(self.attachCollider, self, bodyID, T.Shape.Type.Rectangle, { 1.4, 1.2 }, nil, 0, 0, 0, nil)
	if not ok then self:addLog(I18n.t("Add collider failed: %s", tostring(colId)), UI.theme.red); return nil end
	self:select("collider", colId)
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Added collider #%d to body #%d", colId, bodyID), UI.theme.accent)
	return colId
end

function App:addTriggerToSelectedBody()
	local bodyID = self:selectedBodyID()
	if not bodyID then self:addLog(I18n.t("Select a body (or a bound collider/trigger) first"), UI.theme.yellow); return nil end
	local T = self.T
	local ok, trigId = pcall(self.attachTrigger, self, bodyID, T.Shape.Type.Rectangle, { 2.2, 2.2 }, 0, 0, 0, nil)
	if not ok then self:addLog(I18n.t("Add trigger failed: %s", tostring(trigId)), UI.theme.red); return nil end
	self:select("trigger", trigId)
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Added trigger #%d to body #%d", trigId, bodyID), UI.theme.accent)
	return trigId
end

function App:selectedDynamicBody()
	local W, w, T = self.T.World, self.worldID, self.T
	local bodyID = self:selectedBodyID()
	if not bodyID then return nil end
	if not w or not W.exists(w) or not W.hasBody(w, bodyID) then return nil end
	if W.getBodyType(w, bodyID) ~= T.Body.Type.Dynamic then return nil end
	return bodyID
end

function App:captureScaleData(bodyID)
	local W, w = self.T.World, self.worldID
	local data = {}
	for _, cid in W.iterateColliderIDs(w) do
		if W.getColliderBody(w, cid) == bodyID then
			local shape = W.getColliderShape(w, cid)
			local lx, ly = W.getColliderLocalPosition(w, cid)
			data[#data + 1] = { id = cid, shape = shape, shapeData = W.getColliderShapeData(w, cid), lx = lx, ly = ly }
		end
	end
	return data
end

function App:applyScaleDrag(drag, factor)
	local W, T, w = self.T.World, self.T, self.worldID
	for _, entry in ipairs(drag.scaleData or {}) do
		if W.containsCollider(w, entry.id) then
			if entry.shape == T.Shape.Type.Circle then
				pcall(W.setColliderShapeCircle, w, entry.id, entry.shapeData * factor)
			elseif entry.shape == T.Shape.Type.Rectangle then
				pcall(W.setColliderShapeRectangle, w, entry.id, entry.shapeData[1] * factor, entry.shapeData[2] * factor)
			elseif entry.shape == T.Shape.Type.Polygon then
				local scaled = {}
				for i = 1, #entry.shapeData do
					scaled[i] = { entry.shapeData[i][1] * factor, entry.shapeData[i][2] * factor }
				end
				pcall(W.setColliderShapePolygon, w, entry.id, scaled)
			elseif entry.shape == T.Shape.Type.Line then
				pcall(W.setColliderShapeLine, w, entry.id, entry.shapeData[1] * factor, entry.shapeData[2] * factor, entry.shapeData[3] * factor, entry.shapeData[4] * factor)
			elseif entry.shape == T.Shape.Type.Grid then
				local g = entry.shapeData
				pcall(W.setColliderShapeGrid, w, entry.id, g.width * factor, g.height * factor, g.rows, g.cols, g.cells)
			end
			pcall(W.setColliderLocalPosition, w, entry.id, entry.lx * factor, entry.ly * factor)
		end
	end
end

function App:pushSelectedBody(impulseX, impulseY)
	local W, w = self.T.World, self.worldID
	local bodyID = self:selectedDynamicBody()
	if not bodyID then
		self:addLog(I18n.t("Select a dynamic body to apply forces."), UI.theme.yellow)
		return false
	end
	local ok, err = pcall(W.applyImpulse, w, bodyID, impulseX, impulseY)
	if not ok then
		self:addLog(I18n.t("Push failed: %s", tostring(err)), UI.theme.red)
		return false
	end
	self:addLog(I18n.t("Applied push to Body #%d.", bodyID), UI.theme.accent)
	self:refreshStats()
	return true
end

function App:spinSelectedBody(angularImpulse)
	local W, w = self.T.World, self.worldID
	local bodyID = self:selectedDynamicBody()
	if not bodyID then
		self:addLog(I18n.t("Select a dynamic body to apply forces."), UI.theme.yellow)
		return false
	end
	local ok, err = pcall(W.applyAngularImpulse, w, bodyID, angularImpulse)
	if not ok then
		self:addLog(I18n.t("Spin failed: %s", tostring(err)), UI.theme.red)
		return false
	end
	self:addLog(I18n.t("Applied spin to Body #%d.", bodyID), UI.theme.accent)
	self:refreshStats()
	return true
end

function App:getObjectLayer(kind, id)
	local map = self.objectLayers and self.objectLayers[kind]
	local recorded = map and map[id]
	if recorded and Layers.contains(recorded) then return recorded end
	local W, w = self.T.World, self.worldID
	if w and W.exists(w) then
		local getter = kind == "collider" and W.getColliderLayerMask or W.getTriggerLayerMask
		local ok, mask = pcall(getter, w, id)
		if ok then
			for _, name in ipairs(Layers.getNames()) do
				if Layers.masksEqual(mask, Layers.maskFor(name)) then
					if map then map[id] = name end
					return name
				end
			end
		end
	end
	if recorded and Layers.contains(recorded) then return recorded end
	return Layers.contains("Default") and "Default" or Layers.getNames()[1]
end

function App:setObjectLayer(kind, id, layerName)
	local T, W, w = self.T, self.T.World, self.worldID
	if not w or not W.exists(w) then return false, "world unavailable" end
	if type(layerName) == "number" then layerName = T.Layer.getNames()[layerName] end
	if not layerName or not Layers.contains(layerName) then return false, "unknown layer '" .. tostring(layerName) .. "'" end
	local mask = Layers.maskFor(layerName)
	local setter = kind == "collider" and W.setColliderLayerMask or W.setTriggerLayerMask
	local ok, err = pcall(setter, w, id, mask)
	if not ok then return false, tostring(err) end
	if not self.objectLayers[kind] then self.objectLayers[kind] = {} end
	self.objectLayers[kind][id] = layerName
	return true
end

function App:reapplyLayerDefaults(oldConfig, allObjects)
	local W = self.T.World
	for _, s in ipairs(self.sessions) do
		local w = s.worldID
		if w and W.exists(w) then
			if not s.objectLayers then s.objectLayers = { collider = {}, trigger = {} } end
			for _, kind in ipairs({ "collider", "trigger" }) do
				local map = s.objectLayers[kind]
				if not map then map = {}; s.objectLayers[kind] = map end
				local iterate = kind == "collider" and W.iterateColliderIDs or W.iterateTriggerIDs
				local getter = kind == "collider" and W.getColliderLayerMask or W.getTriggerLayerMask
				local setter = kind == "collider" and W.setColliderLayerMask or W.setTriggerLayerMask
				local ids = {}
				for _, cid in iterate(w) do ids[#ids + 1] = cid end
				for _, cid in ipairs(ids) do
					local layerName = map[cid]
					if not layerName or not Layers.contains(layerName) then
						local mask = getter(w, cid)
						layerName = nil
						for _, candidate in ipairs(Layers.getNames()) do
							local oldMask = oldConfig and Layers.maskFor(candidate, oldConfig) or nil
							if Layers.masksEqual(mask, Layers.maskFor(candidate)) or (oldMask and Layers.masksEqual(mask, oldMask)) then
								layerName = candidate
								break
							end
						end
						if not layerName then layerName = "Default" end
						map[cid] = layerName
					end
					local mask = getter(w, cid)
					local oldDefault = oldConfig and Layers.maskFor(layerName, oldConfig) or nil
					if allObjects or (oldDefault and Layers.masksEqual(mask, oldDefault)) then
						pcall(setter, w, cid, Layers.maskFor(layerName))
					end
				end
			end
		end
	end
end

function App:persistLayers()
	if not Savedir.getRoot() then return end
	Layers.save(Savedir.getRoot())
end

function App:addCustomLayer(name)
	name = trim(name or "")
	if name == "" then self:addLog(I18n.t("Layer name cannot be empty"), UI.theme.yellow); return false end
	local oldConfig = Layers.copy()
	local added, err = Layers.addLayer(name)
	if not added then self:addLog(I18n.t("Layer change failed: %s", tostring(err)), UI.theme.red); return false end
	local ok, regErr = pcall(self.T.Layer.register, added)
	if not ok then
		Layers.set(oldConfig)
		self:addLog(I18n.t("Layer change failed: %s", tostring(regErr)), UI.theme.red)
		return false
	end
	self:reapplyLayerDefaults(oldConfig, false)
	self:persistLayers()
	if self.ui then self.ui:beginFrame() end
	self:refreshLists()
	self:addLog(I18n.t("Added layer '%s'.", added), UI.theme.accent)
	return true
end

function App:toggleLayerMatrix(a, b)
	local cfg = Layers.get()
	if not cfg.matrix[a] or cfg.matrix[a][b] == nil then return false end
	local oldConfig = Layers.copy()
	Layers.toggle(cfg, a, b)
	self:reapplyLayerDefaults(oldConfig, false)
	self:persistLayers()
	if self.ui then self.ui:beginFrame() end
	self:refreshLists()
	self:addLog(I18n.t("Layer matrix updated: %s <-> %s %s", tostring(a), tostring(b), I18n.t(Layers.collides(a, b) and "on" or "off")), UI.theme.muted)
	return true
end

function App:resetLayerMatrix()
	local oldConfig = Layers.copy()
	Layers.resetMatrix()
	self:reapplyLayerDefaults(oldConfig, false)
	self:persistLayers()
	if self.ui then self.ui:beginFrame() end
	self:refreshLists()
	self:addLog(I18n.t("Reset layer matrix to all layers colliding."), UI.theme.muted)
	return true
end

function App:applyLayerMatrixAll()
	self:reapplyLayerDefaults(nil, true)
	if self.ui then self.ui:beginFrame() end
	self:refreshLists()
	self:addLog(I18n.t("Applied layer matrix masks to all objects."), UI.theme.muted)
	return true
end

function App:setLayerInput(text)
	self.layerInput = trim(text or "")
end

function App:openLayerEditor()
	self.scriptEditorOpen = false
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self.layerEditorOpen = true
	self.layerEditorScroll = 0
	if self.ui then self.ui:beginFrame() end
end

function App:closeLayerEditor()
	self.layerEditorOpen = false
	if self.ui then self.ui:beginFrame() end
end

function App:clearObjectLayers()
	if not self.objectLayers then self.objectLayers = { collider = {}, trigger = {} } end
	for _, map in pairs(self.objectLayers) do for id in pairs(map) do map[id] = nil end end
end

function App:buildLayerStateData()
	local cfg = Layers.get()
	local names = {}
	for i, n in ipairs(cfg.names) do names[i] = n end
	local matrix = {}
	for _, a in ipairs(cfg.names) do
		matrix[a] = {}
		for _, b in ipairs(cfg.names) do matrix[a][b] = cfg.matrix[a][b] == true end
	end
	local objectLayers = { collider = {}, trigger = {} }
	for _, kind in ipairs({ "collider", "trigger" }) do
		local map = self.objectLayers and self.objectLayers[kind] or {}
		for id, layerName in pairs(map) do objectLayers[kind][tostring(id)] = layerName end
	end
	return { version = 1, names = names, matrix = matrix, objectLayers = objectLayers }
end

function App:restoreLayerStateData(data)
	local T = self.T
	Layers.syncNamesFromEngine(T)
	if type(data) == "table" and type(data.matrix) == "table" then
		local engineNames = T.Layer.getNames()
		local normalized = Layers.set({ names = engineNames, matrix = data.matrix })
		if not normalized then Layers.syncNamesFromEngine(T) end
	end
	self:clearObjectLayers()
	if type(data) == "table" and type(data.objectLayers) == "table" then
		local valid = {}
		for _, n in ipairs(Layers.getNames()) do valid[n] = true end
		for _, kind in ipairs({ "collider", "trigger" }) do
			local src = data.objectLayers[kind]
			if type(src) == "table" then
				for key, layerName in pairs(src) do
					local id = tonumber(key)
					if id and valid[layerName] then self.objectLayers[kind][id] = layerName end
				end
			end
		end
	end
end

function App:setJointDraftType(typeName)
	if not self.jointDraft then self.jointDraft = newJointDraft() end
	for _, name in ipairs(JOINT_DRAFT_TYPES) do
		if name == typeName then
			self.jointDraft.typeName = typeName
			return true
		end
	end
	return false
end

function App:setJointDraftField(field, text)
	if not self.jointDraft then self.jointDraft = newJointDraft() end
	if field == "bodyA" or field == "bodyB" or field == "anchor1X" or field == "anchor1Y" or field == "anchor2X" or field == "anchor2Y"
		or field == "length" or field == "minLength" or field == "maxLength"
		or field == "lowerLimit" or field == "upperLimit" or field == "motorSpeed" or field == "maxMotor"
		or field == "axisX" or field == "axisY" then
		self.jointDraft[field] = trim(text or "")
		return true
	end
	return false
end

function App:toggleJointCreator()
	self.jointCreatorOpen = not self.jointCreatorOpen
	return self.jointCreatorOpen
end

function App:toggleJointDraftField(field)
	if not self.jointDraft then self.jointDraft = newJointDraft() end
	if field == "collideConnected" or field == "limitEnabled" or field == "motorEnabled" then
		self.jointDraft[field] = not self.jointDraft[field]
		return true
	end
	return false
end

function App:pickJointDraftBody(slot)
	if not self.jointDraft then self.jointDraft = newJointDraft() end
	local bodyID = self:selectedBodyID()
	if not bodyID then
		self:addLog(I18n.t("Select a body first."), UI.theme.yellow)
		return nil
	end
	if slot == "A" or slot == "a" or slot == 1 then
		self.jointDraft.bodyA = tostring(bodyID)
	else
		self.jointDraft.bodyB = tostring(bodyID)
	end
	if self.ui then self.ui:beginFrame() end
	return bodyID
end

function App:createJointFromDraft()
	local T, W, w = self.T, self.T.World, self.worldID
	local draft = self.jointDraft or newJointDraft()
	local types = T and T.Joint and T.Joint.Type
	local jointType = types and types[draft.typeName]
	if not jointType then
		self:addLog(I18n.t("Create joint failed: %s", I18n.t("Invalid joint type")), UI.theme.red)
		return nil
	end
	local ok, result = pcall(function()
		local function parseNumberField(text, label, default)
			local raw = trim(text or "")
			if raw == "" then return default end
			local value = parseNumber(raw)
			if not value then error(I18n.t("%s must be a finite number.", label)) end
			return value
		end
		local function parseBodyField(text, label)
			local raw = trim(text or "")
			if raw == "" then return 0 end
			local id = parseIntegerText(raw)
			if not id or id < 0 then error(I18n.t("%s must be a non-negative integer body ID.", label)) end
			if id > 0 and not W.hasBody(w, id) then error(I18n.t("%s body #%d does not exist.", label, id)) end
			return id
		end
		local function parseAnchorPair(xText, yText, label)
			local xs, ys = trim(xText or ""), trim(yText or "")
			if xs == "" and ys == "" then return nil, nil end
			if xs == "" or ys == "" then error(I18n.t("%s X and Y must both be filled or both left blank.", label)) end
			local ax, ay = parseNumber(xs), parseNumber(ys)
			if not ax or not ay then error(I18n.t("%s must contain finite coordinates.", label)) end
			return ax, ay
		end
		local bodyID1 = parseBodyField(draft.bodyA, I18n.t("Body A"))
		local bodyID2 = parseBodyField(draft.bodyB, I18n.t("Body B"))
		if bodyID1 == 0 and bodyID2 == 0 then error(I18n.t("At least one endpoint must be a body.")) end
		if bodyID1 ~= 0 and bodyID1 == bodyID2 then error(I18n.t("Body A and Body B must be different.")) end
		local options = { collideConnected = draft.collideConnected == true }
		local a1x, a1y = parseAnchorPair(draft.anchor1X, draft.anchor1Y, I18n.t("Anchor 1"))
		local a2x, a2y = parseAnchorPair(draft.anchor2X, draft.anchor2Y, I18n.t("Anchor 2"))
		if bodyID1 == 0 and not a1x then error(I18n.t("World endpoints require anchor coordinates.")) end
		if bodyID2 == 0 and not a2x then error(I18n.t("World endpoints require anchor coordinates.")) end
		if a1x then options.anchor1X, options.anchor1Y = a1x, a1y end
		if a2x then options.anchor2X, options.anchor2Y = a2x, a2y end
		if draft.typeName == "Distance" then
			local lengthText, minText, maxText = trim(draft.length or ""), trim(draft.minLength or ""), trim(draft.maxLength or "")
			if lengthText ~= "" and (minText ~= "" or maxText ~= "") then error(I18n.t("Use Length or Min/Max length, not both.")) end
			if lengthText ~= "" then
				local length = parseNumber(lengthText)
				if not length then error(I18n.t("Length must be a finite number.")) end
				options.length = length
			else
				local minLength = minText ~= "" and parseNumber(minText) or nil
				local maxLength = maxText ~= "" and parseNumber(maxText) or nil
				if minText ~= "" and not minLength then error(I18n.t("Min length must be a finite number.")) end
				if maxText ~= "" and not maxLength then error(I18n.t("Max length must be a finite number.")) end
				if minLength then options.minLength = minLength end
				if maxLength then options.maxLength = maxLength end
			end
		elseif draft.typeName == "Revolute" or draft.typeName == "Prismatic" then
			options.enableLimit = draft.limitEnabled == true
			options.enableMotor = draft.motorEnabled == true
			if draft.typeName == "Revolute" then
				options.lowerAngle = parseNumberField(draft.lowerLimit, I18n.t("Lower limit"), 0)
				options.upperAngle = parseNumberField(draft.upperLimit, I18n.t("Upper limit"), 0)
				options.motorSpeed = parseNumberField(draft.motorSpeed, I18n.t("Motor speed"), 0)
				options.maxMotorTorque = parseNumberField(draft.maxMotor, I18n.t("Max motor"), 0)
			else
				local ax = parseNumberField(draft.axisX, I18n.t("Axis X"), 1)
				local ay = parseNumberField(draft.axisY, I18n.t("Axis Y"), 0)
				if ax == 0 and ay == 0 then error(I18n.t("Prismatic axis must be non-zero.")) end
				options.axisX, options.axisY = ax, ay
				options.lowerTranslation = parseNumberField(draft.lowerLimit, I18n.t("Lower limit"), 0)
				options.upperTranslation = parseNumberField(draft.upperLimit, I18n.t("Upper limit"), 0)
				options.motorSpeed = parseNumberField(draft.motorSpeed, I18n.t("Motor speed"), 0)
				options.maxMotorForce = parseNumberField(draft.maxMotor, I18n.t("Max motor"), 0)
			end
		end
		return W.createJoint(w, jointType, bodyID1, bodyID2, options)
	end)
	if not ok then
		self:addLog(I18n.t("Create joint failed: %s", tostring(result)), UI.theme.red)
		return nil
	end
	local jointID = result
	self:select("joint", jointID)
	self:refreshLists()
	self:refreshStats()
	self:storeActiveSession()
	local b1, b2 = W.getJointBodies(w, jointID)
	self:addLog(I18n.t("Created %s joint #%d (B%d <-> B%d).", jointTypeLabel(T, jointType), jointID, b1 or 0, b2 or 0), UI.theme.accent)
	return jointID
end

function App:cloneBody(bodyID)
	local T, W, w = self.T, self.T.World, self.worldID
	if not (w and W.exists(w)) or not W.hasBody(w, bodyID) then
		self:addLog(I18n.t("Clone body failed: %s", I18n.t("Body not found")), UI.theme.red)
		return nil
	end
	if not self.names then self.names = { body = {}, collider = {}, trigger = {}, joint = {} } end
	if not self.userdata then self.userdata = { body = {}, collider = {}, trigger = {}, joint = {} } end
	if not self.userdataSources then self.userdataSources = { body = {}, collider = {}, trigger = {}, joint = {} } end
	local createdBodyID = nil
	local createdColliders, createdTriggers = {}, {}
	local ok, result = pcall(function()
		local bodyType = W.getBodyType(w, bodyID)
		local x, y = W.getBodyPosition(w, bodyID)
		local rotation = W.getBodyRotation(w, bodyID)
		local newBodyID = self:makeBody(bodyType, x, y, rotation)
		createdBodyID = newBodyID
		local vx, vy = W.getBodyVelocity(w, bodyID)
		W.setBodyVelocity(w, newBodyID, vx, vy)
		W.setBodyAngularVelocity(w, newBodyID, W.getBodyAngularVelocity(w, bodyID))
		W.setBodyCCD(w, newBodyID, W.getBodyCCD(w, bodyID))
		W.setBodySerializable(w, newBodyID, W.getBodySerializable(w, bodyID))
		local function copyMeta(kind, sourceID, targetID)
			if self.names[kind] and self.names[kind][sourceID] then self.names[kind][targetID] = self.names[kind][sourceID] end
			if self.userdataSources[kind] and self.userdataSources[kind][sourceID] then
				self.userdataSources[kind][targetID] = self.userdataSources[kind][sourceID]
				self.userdata[kind] = self.userdata[kind] or {}
				self.userdata[kind][targetID] = copyPlainData(self.userdata[kind][sourceID])
			end
		end
		copyMeta("body", bodyID, newBodyID)
		local sourceColliders, sourceTriggers = {}, {}
		for cid in W.iterateColliderIDs(w) do
			if W.getColliderBody(w, cid) == bodyID then sourceColliders[#sourceColliders + 1] = cid end
		end
		for tid in W.iterateTriggerIDs(w) do
			if W.getTriggerBody(w, tid) == bodyID then sourceTriggers[#sourceTriggers + 1] = tid end
		end
		for _, cid in ipairs(sourceColliders) do
			do
				local shape = W.getColliderShape(w, cid)
				local shapeData = W.getColliderShapeData(w, cid)
				local lx, ly = W.getColliderLocalPosition(w, cid)
				local lr = W.getColliderLocalRotation(w, cid)
				local nc = W.createCollider(w)
				W.setColliderBody(w, nc, newBodyID, lx, ly, lr)
				W.setColliderShape(w, nc, shape, shapeData)
				W.setColliderMaterial(w, nc, W.getColliderMaterial(w, cid))
				W.setColliderLayerMask(w, nc, W.getColliderLayerMask(w, cid))
				W.setColliderSerializable(w, nc, W.getColliderSerializable(w, cid))
				createdColliders[#createdColliders + 1] = nc
				self.objectLayers.collider[nc] = self:getObjectLayer("collider", cid)
				copyMeta("collider", cid, nc)
			end
		end
		for _, tid in ipairs(sourceTriggers) do
			do
				local shape = W.getTriggerShape(w, tid)
				local shapeData = W.getTriggerShapeData(w, tid)
				local lx, ly = W.getTriggerLocalPosition(w, tid)
				local lr = W.getTriggerLocalRotation(w, tid)
				local nt = W.createTrigger(w)
				W.setTriggerBody(w, nt, newBodyID, lx, ly, lr)
				W.setTriggerShape(w, nt, shape, shapeData)
				W.setTriggerLayerMask(w, nt, W.getTriggerLayerMask(w, tid))
				W.setTriggerSerializable(w, nt, W.getTriggerSerializable(w, tid))
				createdTriggers[#createdTriggers + 1] = nt
				self.objectLayers.trigger[nt] = self:getObjectLayer("trigger", tid)
				copyMeta("trigger", tid, nt)
			end
		end
		return newBodyID
	end)
	if not ok then
		if createdBodyID and W.hasBody(w, createdBodyID) then pcall(W.destroyBody, w, createdBodyID) end
		for _, colliderID in ipairs(createdColliders) do
			if W.containsCollider(w, colliderID) then pcall(W.destroyCollider, w, colliderID) end
			for _, kind in ipairs({ "collider" }) do
				self.names[kind][colliderID] = nil
				self.userdataSources[kind][colliderID] = nil
				self.userdata[kind][colliderID] = nil
				self.objectLayers[kind][colliderID] = nil
			end
		end
		for _, triggerID in ipairs(createdTriggers) do
			if W.containsTrigger(w, triggerID) then pcall(W.destroyTrigger, w, triggerID) end
			for _, kind in ipairs({ "trigger" }) do
				self.names[kind][triggerID] = nil
				self.userdataSources[kind][triggerID] = nil
				self.userdata[kind][triggerID] = nil
				self.objectLayers[kind][triggerID] = nil
			end
		end
		if createdBodyID then
			self.names.body[createdBodyID] = nil
			self.userdataSources.body[createdBodyID] = nil
			self.userdata.body[createdBodyID] = nil
		end
		self:addLog(I18n.t("Clone body failed: %s", tostring(result)), UI.theme.red)
		self:refreshLists(); self:refreshStats()
		return nil
	end
	local newBodyID = result
	self:select("body", newBodyID)
	self:refreshLists()
	self:refreshStats()
	self:storeActiveSession()
	self:addLog(I18n.t("Cloned body #%d as #%d", bodyID, newBodyID), UI.theme.accent)
	return newBodyID
end

function App:deleteSelection()
	local T, W, w = self.T, self.T.World, self.worldID
	if self.forceHold then self:stopForceHold() end
	local kind, id = self.selection.kind, self.selection.id
	if not kind then self:addLog("Nothing selected", UI.theme.muted); return false end
	local colliderSet, triggerSet = {}, {}
	local ok, err
	if kind == "body" then
		if not W.hasBody(w, id) then self:select(nil, nil); return false end
		for _, cid in ipairs(self.colliderList) do if W.getColliderBody(w, cid) == id then colliderSet[cid] = true end end
		for _, tid in ipairs(self.triggerList) do if W.getTriggerBody(w, tid) == id then triggerSet[tid] = true end end
		ok, err = pcall(W.destroyBody, w, id)
	elseif kind == "collider" then
		colliderSet[id] = true
		ok, err = pcall(W.destroyCollider, w, id)
	elseif kind == "trigger" then
		triggerSet[id] = true
		ok, err = pcall(W.destroyTrigger, w, id)
	elseif kind == "joint" then
		if not W.hasJoint(w, id) then self:select(nil, nil); return false end
		ok, err = pcall(W.destroyJoint, w, id)
	else
		ok, err = false, "unknown object kind"
	end
	if not ok then self:addLog(I18n.t("Delete failed: %s", tostring(err)), UI.theme.red); return false end
	self:purgeOverlapIDs(colliderSet, triggerSet)
	self.selection.kind, self.selection.id = nil, nil
	self.drag = nil
	self:refreshLists()
	if self.ui then self.ui:beginFrame() end
	self:refreshStats()
	self:addLog(string.format("Deleted %s #%d", kind, id), UI.theme.yellow)
	return true
end

function App:setShape(kind, id, shapeName)
	local T, W, w = self.T, self.T.World, self.worldID
	local isCollider = kind == "collider"
	local setShape = isCollider and W.setColliderShape or W.setTriggerShape
	local setCircle = isCollider and W.setColliderShapeCircle or W.setTriggerShapeCircle
	local setRect = isCollider and W.setColliderShapeRectangle or W.setTriggerShapeRectangle
	local setPoly = isCollider and W.setColliderShapePolygon or W.setTriggerShapePolygon
	local setPoint = isCollider and W.setColliderShapePoint or W.setTriggerShapePoint
	local setLine = isCollider and W.setColliderShapeLine or W.setTriggerShapeLine
	local setGrid = isCollider and W.setColliderShapeGrid or W.setTriggerShapeGrid
	local ok, err
	if shapeName == "none" then
		ok, err = pcall(setShape, w, id, T.Shape.Type.None, 0)
	elseif shapeName == "circle" then
		ok, err = pcall(setCircle, w, id, 0.5)
	elseif shapeName == "rectangle" then
		ok, err = pcall(setRect, w, id, 1.5, 1)
	elseif shapeName == "polygon" then
		ok, err = pcall(setPoly, w, id, { { -1, -1 }, { 1, -1 }, { 0, 1 } })
	elseif shapeName == "point" then
		ok, err = pcall(setPoint, w, id)
	elseif shapeName == "line" then
		ok, err = pcall(setLine, w, id, -0.8, 0, 0.8, 0)
	elseif shapeName == "grid" then
		ok, err = pcall(setGrid, w, id, 3, 2, 2, 3, { true, false, true, true, false, true })
	else
		local polygonsOk, vertices = pcall(T.Shape.getPredefinedPolygonVertices, shapeName)
		if not polygonsOk then self:addLog(I18n.t("Shape failed: %s", tostring(vertices)), UI.theme.red); return false end
		ok, err = pcall(setPoly, w, id, vertices)
	end
	if not ok then self:addLog(I18n.t("Shape change failed: %s", tostring(err)), UI.theme.red); return false end
	if self.ui then self.ui:beginFrame() end
	self:refreshLists()
	return true
end

function App:setFieldValue(kind, id, field, text)
	local T, W, w = self.T, self.T.World, self.worldID
	local value = parseNumber(text)
	local ok, err = true, nil
	local function needNumber()
		if value == nil then error("finite number expected", 0) end
		return value
	end
	if kind == "body" then
		if field == "x" then
			local _, y = W.getBodyPosition(w, id); ok, err = pcall(W.setBodyPosition, w, id, needNumber(), y)
		elseif field == "y" then
			local x = W.getBodyPosition(w, id); ok, err = pcall(W.setBodyPosition, w, id, x, needNumber())
		elseif field == "rotation" then ok, err = pcall(W.setBodyRotation, w, id, needNumber())
		elseif field == "vx" then
			local _, vy = W.getBodyVelocity(w, id); ok, err = pcall(W.setBodyVelocity, w, id, needNumber(), vy)
		elseif field == "vy" then
			local vx = W.getBodyVelocity(w, id); ok, err = pcall(W.setBodyVelocity, w, id, vx, needNumber())
		elseif field == "angularVelocity" then ok, err = pcall(W.setBodyAngularVelocity, w, id, needNumber())
		elseif field == "ccd" then
			local enabled = trim(text):lower() == "true" or trim(text) == "1"
			ok, err = pcall(W.setBodyCCD, w, id, enabled)
		elseif field == "serializable" then
			local enabled = trim(text):lower() == "true" or trim(text) == "1"
			ok, err = pcall(W.setBodySerializable, w, id, enabled)
		end
	elseif kind == "collider" or kind == "trigger" then
		local isCollider = kind == "collider"
		if field == "body" then
			local cleaned = trim(text)
			local target
			if cleaned == "" or cleaned == "0" or cleaned:lower() == "nil" or cleaned:lower() == "none" then
				target = nil
			else
				target = parseIntegerText(cleaned)
				if not target or target <= 0 then error("positive body ID, 0 or nil expected", 0) end
			end
			if isCollider then ok, err = pcall(W.setColliderBody, w, id, target) else ok, err = pcall(W.setTriggerBody, w, id, target) end
		elseif field == "lx" then
			local fn = isCollider and W.setColliderLocalPosition or W.setTriggerLocalPosition
			local _, ly = (isCollider and W.getColliderLocalPosition or W.getTriggerLocalPosition)(w, id)
			ok, err = pcall(fn, w, id, needNumber(), ly)
		elseif field == "ly" then
			local fn = isCollider and W.setColliderLocalPosition or W.setTriggerLocalPosition
			local lx = (isCollider and W.getColliderLocalPosition or W.getTriggerLocalPosition)(w, id)
			ok, err = pcall(fn, w, id, lx, needNumber())
		elseif field == "localRotation" then
			local fn = isCollider and W.setColliderLocalRotation or W.setTriggerLocalRotation
			ok, err = pcall(fn, w, id, needNumber())
		elseif field == "material" and isCollider then
			ok, err = pcall(W.setColliderMaterial, w, id, trim(text))
		elseif field == "layer" then
			local cleaned = trim(text)
			local layerName = "Default"
			if cleaned ~= "" then
				if cleaned:match("^%d+$") then
					layerName = T.Layer.getNames()[tonumber(cleaned)]
				else
					layerName = cleaned
				end
			end
			if not layerName or not Layers.contains(layerName) then
				ok, err = false, "unknown layer '" .. tostring(cleaned) .. "'"
			else
				local layerMask = Layers.maskFor(layerName)
				if isCollider then ok, err = pcall(W.setColliderLayerMask, w, id, layerMask) else ok, err = pcall(W.setTriggerLayerMask, w, id, layerMask) end
				if ok then self.objectLayers[kind][id] = layerName end
			end
		elseif field == "mask" then
			local v = parseIntegerText(text)
			if v == nil then ok, err = false, "integer layer mask expected"
			elseif isCollider then ok, err = pcall(W.setColliderLayerMask, w, id, v)
			else ok, err = pcall(W.setTriggerLayerMask, w, id, v) end
			if ok then
				for _, lname in ipairs(Layers.getNames()) do
					if Layers.masksEqual(v, Layers.maskFor(lname)) then self.objectLayers[kind][id] = lname break end
				end
			end
		elseif field == "serializable" then
			local enabled = trim(text):lower() == "true" or trim(text) == "1"
			if isCollider then ok, err = pcall(W.setColliderSerializable, w, id, enabled) else ok, err = pcall(W.setTriggerSerializable, w, id, enabled) end
		elseif field == "radius" then
			if isCollider then ok, err = pcall(W.setColliderShapeCircle, w, id, needNumber()) else ok, err = pcall(W.setTriggerShapeCircle, w, id, needNumber()) end
		elseif field == "width" or field == "height" then
			local data = isCollider and W.getColliderShapeData(w, id) or W.getTriggerShapeData(w, id)
			local width = type(data) == "table" and data[1] or 1.5
			local height = type(data) == "table" and data[2] or 1
			if field == "width" then width = needNumber() else height = needNumber() end
			if isCollider then ok, err = pcall(W.setColliderShapeRectangle, w, id, width, height) else ok, err = pcall(W.setTriggerShapeRectangle, w, id, width, height) end
		elseif field == "polygon" then
			local vertices, parseErr = parseVertices(text)
			if not vertices then ok, err = false, parseErr
			elseif isCollider then ok, err = pcall(W.setColliderShapePolygon, w, id, vertices)
			else ok, err = pcall(W.setTriggerShapePolygon, w, id, vertices) end
		elseif field == "line_x1" or field == "line_y1" or field == "line_x2" or field == "line_y2" then
			local shape = isCollider and W.getColliderShape(w, id) or W.getTriggerShape(w, id)
			if shape ~= T.Shape.Type.Line then
				ok, err = false, "line shape expected"
			else
				local data = isCollider and W.getColliderShapeData(w, id) or W.getTriggerShapeData(w, id)
				local coordinates = { data[1], data[2], data[3], data[4] }
				local index = field == "line_x1" and 1 or field == "line_y1" and 2 or field == "line_x2" and 3 or 4
				coordinates[index] = needNumber()
				if isCollider then ok, err = pcall(W.setColliderShapeLine, w, id, coordinates[1], coordinates[2], coordinates[3], coordinates[4])
				else ok, err = pcall(W.setTriggerShapeLine, w, id, coordinates[1], coordinates[2], coordinates[3], coordinates[4]) end
			end
		elseif field == "grid_width" or field == "grid_height" or field == "grid_rows" or field == "grid_cols" or field == "grid_cells" then
			local shape = isCollider and W.getColliderShape(w, id) or W.getTriggerShape(w, id)
			if shape ~= T.Shape.Type.Grid then
				ok, err = false, "grid shape expected"
			else
				local width, height, rows, cols, cells
				if isCollider then width, height, rows, cols, cells = W.getColliderGrid(w, id) else width, height, rows, cols, cells = W.getTriggerGrid(w, id) end
				if field == "grid_width" then width = needNumber()
				elseif field == "grid_height" then height = needNumber()
				elseif field == "grid_rows" or field == "grid_cols" then
					local newRows, newCols = rows, cols
					local v = needNumber()
					if v < 1 or v ~= math.floor(v) then error("positive integer expected", 0) end
					if field == "grid_rows" then newRows = v else newCols = v end
					local nextCells = {}
					for i = 1, newRows * newCols do nextCells[i] = false end
					local copyRows, copyCols = math.min(rows, newRows), math.min(cols, newCols)
					for r = 1, copyRows do
						for c = 1, copyCols do
							nextCells[(r - 1) * newCols + c] = cells[(r - 1) * cols + c] == true
						end
					end
					rows, cols, cells = newRows, newCols, nextCells
				elseif field == "grid_cells" then
					local parsed, parseErr = parseGridCells(text)
					if not parsed then error(parseErr or "invalid cells", 0) end
					cells = parsed
				end
				if isCollider then ok, err = pcall(W.setColliderShapeGrid, w, id, width, height, rows, cols, cells)
				else ok, err = pcall(W.setTriggerShapeGrid, w, id, width, height, rows, cols, cells) end
			end
		end
	elseif kind == "world" then
		if field == "gx" or field == "gy" then
			local gx, gy = W.getGravity(w)
			if field == "gx" then gx = needNumber() else gy = needNumber() end
			ok, err = pcall(W.setGravity, w, gx, gy)
		elseif field == "iterations" then ok, err = pcall(W.setVelocityIterations, w, needNumber())
		elseif field == "subSteps" then ok, err = pcall(W.setSubSteps, w, needNumber())
		elseif field == "positionIterations" then ok, err = pcall(W.setPositionIterations, w, needNumber())
		elseif field == "positionCorrection" then ok, err = pcall(W.setPositionCorrection, w, needNumber())
		elseif field == "penetrationSlop" then ok, err = pcall(W.setPenetrationSlop, w, needNumber())
		elseif field == "restitutionThreshold" then ok, err = pcall(W.setRestitutionThreshold, w, needNumber())
		elseif field == "fixedDt" then
			local fixed, maxSub = W.getFixedStep(w)
			if not fixed then
				ok, err = false, "enable fixed step first"
			else
				ok, err = pcall(W.setFixedStep, w, needNumber(), maxSub)
			end
		elseif field == "maxSubSteps" then
			local fixed = W.getFixedStep(w)
			if not fixed then ok, err = false, "enable fixed step first" else ok, err = pcall(W.setFixedStep, w, fixed, needNumber()) end
		elseif field == "sleepLin" or field == "sleepAngular" or field == "sleepTime" then
			local lin, ang, time = W.getSleepSettings(w)
			if field == "sleepLin" then lin = needNumber() elseif field == "sleepAngular" then ang = needNumber() else time = needNumber() end
			ok, err = pcall(W.setSleepSettings, w, lin, ang, time)
		elseif field == "gridSize" then ok, err = pcall(W.setGridSize, w, needNumber())
		elseif field == "maximumCells" then ok, err = pcall(W.setSpatialHashMapMaximumCells, w, needNumber()) end
	elseif kind == "joint" then
		local JointType = T.Joint.Type
		local enabled = trim(text):lower() == "true" or trim(text) == "1"
		if field == "collide" then
			ok, err = pcall(W.setJointCollideConnected, w, id, enabled)
		else
			local jointType = W.getJointType(w, id)
			if field == "min_length" or field == "max_length" then
				if jointType ~= JointType.Distance then ok, err = false, "distance joint expected"
				else
					local minLength, maxLength = W.getDistanceJointLimits(w, id)
					if field == "min_length" then minLength = needNumber() else maxLength = needNumber() end
					ok, err = pcall(W.setDistanceJointLimits, w, id, minLength, maxLength)
				end
			elseif field == "limit_enabled" or field == "lower_limit" or field == "upper_limit" or field == "motor_enabled" or field == "motor_speed" or field == "max_motor" then
				if jointType == JointType.Revolute then
					if field == "limit_enabled" then ok, err = pcall(W.setRevoluteJointLimitEnabled, w, id, enabled)
					elseif field == "lower_limit" or field == "upper_limit" then
						local lower, upper = W.getRevoluteJointLimits(w, id)
						if field == "lower_limit" then lower = needNumber() else upper = needNumber() end
						ok, err = pcall(W.setRevoluteJointLimits, w, id, lower, upper)
					elseif field == "motor_enabled" then ok, err = pcall(W.setRevoluteJointMotorEnabled, w, id, enabled)
					else
						local speed, maxValue = W.getRevoluteJointMotor(w, id)
						if field == "motor_speed" then speed = needNumber() else maxValue = needNumber() end
						ok, err = pcall(W.setRevoluteJointMotor, w, id, speed, maxValue)
					end
				elseif jointType == JointType.Prismatic then
					if field == "limit_enabled" then ok, err = pcall(W.setPrismaticJointLimitEnabled, w, id, enabled)
					elseif field == "lower_limit" or field == "upper_limit" then
						local lower, upper = W.getPrismaticJointLimits(w, id)
						if field == "lower_limit" then lower = needNumber() else upper = needNumber() end
						ok, err = pcall(W.setPrismaticJointLimits, w, id, lower, upper)
					elseif field == "motor_enabled" then ok, err = pcall(W.setPrismaticJointMotorEnabled, w, id, enabled)
					else
						local speed, maxForce = W.getPrismaticJointMotor(w, id)
						if field == "motor_speed" then speed = needNumber() else maxForce = needNumber() end
						ok, err = pcall(W.setPrismaticJointMotor, w, id, speed, maxForce)
					end
				else ok, err = false, "limits and motors are not supported on this joint type" end
			else ok, err = false, "unknown joint field" end
		end
	end
	if not ok then
		self:addLog(string.format("Invalid %s field '%s' on #%d: %s", kind, tostring(field), id, tostring(err)), UI.theme.red)
		self:refreshLists()
		self:syncBoundaryInputs()
		self:refreshStats()
		return false
	end
	self:refreshLists()
	self:syncBoundaryInputs()
	self:refreshStats()
	return true
end

function App:setBoundaryField(component, text)
	local W, w = self.T.World, self.worldID
	self.boundaryInputs[component] = trim(text)
	local inputs = self.boundaryInputs
	local allEmpty = inputs.minX == "" and inputs.minY == "" and inputs.maxX == "" and inputs.maxY == ""
	if allEmpty then
		local ok, err = pcall(W.setBoundary, w)
		if not ok then
			self:addLog(I18n.t("Boundary update failed: %s", tostring(err)), UI.theme.red)
			self:syncBoundaryInputs()
			return false
		end
		self:syncBoundaryInputs()
		return true
	end
	local minX, minY, maxX, maxY = parseNumber(inputs.minX), parseNumber(inputs.minY), parseNumber(inputs.maxX), parseNumber(inputs.maxY)
	if not minX or not minY or not maxX or not maxY then
		self:addLog("Boundary needs all four finite fields (enter the remaining values)", UI.theme.yellow)
		return false
	end
	local ok, err = pcall(W.setBoundary, w, minX, minY, maxX, maxY)
	if not ok then
		self:addLog(I18n.t("Boundary update failed: %s", tostring(err)), UI.theme.red)
		self:syncBoundaryInputs()
		return false
	end
	self:syncBoundaryInputs()
	return true
end

function App:toggleFixedStep()
	local W, w = self.T.World, self.worldID
	local fixed, maxSub = W.getFixedStep(w)
	local ok, err
	if fixed then ok, err = pcall(W.setFixedStep, w, nil) else ok, err = pcall(W.setFixedStep, w, 1 / 60, maxSub or W.DefaultMaxSubSteps) end
	if not ok then self:addLog(I18n.t("Fixed step update failed: %s", tostring(err)), UI.theme.red) end
end

function App:toggleSleeping()
	local W, w = self.T.World, self.worldID
	W.setSleepingEnabled(w, not W.getSleepingEnabled(w))
end

function App:cycleBroadphase()
	local W, w = self.T.World, self.worldID
	local current = W.getBroadphase(w)
	local nextMode = current == "hybrid" and "hash" or (current == "hash" and "tree" or "hybrid")
	local ok, err = pcall(W.setBroadphase, w, nextMode)
	if not ok then self:addLog(I18n.t("Broadphase update failed: %s", tostring(err)), UI.theme.red) else self:addLog(I18n.t("Broadphase: %s", tostring(nextMode)), UI.theme.muted) end
end

function App:clearBoundary()
	local W, w = self.T.World, self.worldID
	local ok, err = pcall(W.setBoundary, w)
	if not ok then self:addLog(I18n.t("Clear boundary failed: %s", tostring(err)), UI.theme.red) else self:syncBoundaryInputs(); self:addLog("Boundary cleared", UI.theme.muted) end
end

function App:wakeAll()
	local T, W, w = self.T, self.T.World, self.worldID
	for _, id in ipairs(self.bodyList) do
		if W.getBodyType(w, id) == T.Body.Type.Dynamic then pcall(W.wakeBody, w, id) end
	end
	self:addLog("Woke all dynamic bodies", UI.theme.muted)
end

function App:sleepAll()
	local T, W, w = self.T, self.T.World, self.worldID
	for _, id in ipairs(self.bodyList) do
		if W.getBodyType(w, id) == T.Body.Type.Dynamic then pcall(W.sleepBody, w, id) end
	end
	self:addLog("Put all dynamic bodies to sleep", UI.theme.muted)
end

function App:getMask(kind, id)
	local W, w = self.T.World, self.worldID
	if kind == "collider" then return W.getColliderLayerMask(w, id) end
	return W.getTriggerLayerMask(w, id)
end

function App:setMask(kind, id, mask)
	local W, w = self.T.World, self.worldID
	local ok, err
	if kind == "collider" then ok, err = pcall(W.setColliderLayerMask, w, id, mask) else ok, err = pcall(W.setTriggerLayerMask, w, id, mask) end
	if not ok then self:addLog(I18n.t("Layer mask update failed: %s", tostring(err)), UI.theme.red); return false end
	if self.ui then self.ui:beginFrame() end
	return true
end

function App:toggleHybridMask(kind, id)
	local mask = self:getMask(kind, id)
	if type(mask) == "number" then
		local newMask = {}
		if mask ~= 0 then newMask[0] = mask end
		return self:setMask(kind, id, newMask)
	end
	return self:setMask(kind, id, mask[0] or 0)
end

function App:isLayerEnabledInMask(mask, layerID)
	local T = self.T
	local layerMask = T.Layer.getMask(layerID)
	if type(mask) == "number" then
		if type(layerMask) == "number" then return bitSet(mask, layerMask) end
		return false
	end
	if type(layerMask) == "number" then
		return bitSet(mask[0] or 0, layerMask)
	end
	return mask[layerMask] == true
end

function App:toggleLayerMaskBit(kind, id, layerID)
	local T = self.T
	local mask = self:getMask(kind, id)
	if type(mask) == "number" then
		local newMask = {}
		if mask ~= 0 then newMask[0] = mask end
		mask = newMask
	else
		local copy = {}
		if mask[0] and mask[0] ~= 0 then copy[0] = mask[0] end
		for i = 1, #mask do
			copy[i] = mask[i]
			copy[mask[i]] = true
		end
		mask = copy
	end
	local layerMask = T.Layer.getMask(layerID)
	if type(layerMask) == "number" then
		local bits = mask[0] or 0
		if bitSet(bits, layerMask) then
			bits = bits - layerMask
		else
			bits = bits + layerMask
		end
		if bits == 0 then mask[0] = nil else mask[0] = bits end
	else
		local names = {}
		for i = 1, #mask do names[#names + 1] = mask[i] end
		local newNames = {}
		local found = false
		for i = 1, #names do
			if names[i] == layerMask then
				found = true
			else
				newNames[#newNames + 1] = names[i]
			end
		end
		if not found then newNames[#newNames + 1] = layerMask end
		local bits = mask[0]
		for k in pairs(mask) do mask[k] = nil end
		if bits and bits ~= 0 then mask[0] = bits end
		for i = 1, #newNames do
			mask[i] = newNames[i]
			mask[newNames[i]] = true
		end
	end
	return self:setMask(kind, id, mask)
end

function App:getSaveFlags()
	local flags = 0
	if self.saveFlags.world then flags = flags + 1 end
	if self.saveFlags.bodies then flags = flags + 2 end
	if self.saveFlags.colliders then flags = flags + 4 end
	if self.saveFlags.triggers then flags = flags + 8 end
	if self.saveFlags.joints then flags = flags + 16 end
	return flags
end

function App:slotFile(slot, extension)
	return "playground_slot_" .. tostring(slot) .. extension
end

local function clearMap(map)
	if not map then return end
	for key in pairs(map) do map[key] = nil end
end

local function copyMap(target, source)
	clearMap(target)
	if type(source) == "table" then
		for key, value in pairs(source) do target[key] = copyPlainData(value) end
	end
end

function App:captureSceneSnapshot()
	local T, W, w = self.T, self.T.World, self.worldID
	local names, userdataSources = {}, {}
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		names[kind] = copyPlainData(self.names[kind] or {})
		userdataSources[kind] = copyPlainData(self.userdataSources and self.userdataSources[kind] or {})
	end
	local scripts = {}
	for i, name in ipairs(self.scriptMounts or {}) do scripts[i] = name end
	return {
		world = W.serialize(w, 31),
		material = T.Material.serialize(),
		shape = T.Shape.serialize(),
		layer = T.Layer.serialize(),
		layerMatrix = self:buildLayerStateData(),
		names = names,
		userdataSources = userdataSources,
		scripts = scripts,
		currentPreset = self.currentPreset,
		camera = { x = self.camera.x, y = self.camera.y, zoom = self.camera.zoom },
		logQuiet = self.session and self.session.logQuiet == true or false,
	}
end

function App:restoreSceneSnapshot(snap)
	local T, W, w = self.T, self.T.World, self.worldID
	if not snap or not w or not W.exists(w) then return false end
	T.Material.reset(true)
	T.Material.deserialize(snap.material)
	T.Shape.reset()
	T.Shape.deserialize(snap.shape)
	T.Layer.reset()
	T.Layer.deserialize(snap.layer)
	Layers.syncNamesFromEngine(T)
	W.deserialize(w, snap.world, 31)
	self.bodyTypeCacheWorldID, self.bodyTypeCache = nil, nil
	self:restoreLayerStateData(snap.layerMatrix)
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		self.names[kind] = self.names[kind] or {}
		self.userdata[kind] = self.userdata[kind] or {}
		self.userdataSources[kind] = self.userdataSources[kind] or {}
		copyMap(self.names[kind], snap.names[kind])
		copyMap(self.userdataSources[kind], snap.userdataSources[kind])
		clearMap(self.userdata[kind])
		for id, source in pairs(self.userdataSources[kind]) do
			local value = Scripts.loadUserdata(source)
			if value then self.userdata[kind][id] = value end
		end
	end
	self:clearMountedScripts()
	for _, name in ipairs(snap.scripts or {}) do self:mountScript(name) end
	self.currentPreset = snap.currentPreset
	if snap.camera then self.camera.x, self.camera.y, self.camera.zoom = snap.camera.x, snap.camera.y, snap.camera.zoom end
	if self.session then self.session.logQuiet = snap.logQuiet == true end
	self.selection.kind, self.selection.id = nil, nil
	self:syncBoundaryInputs()
	self:refreshLists()
	self:refreshStats()
	self:storeActiveSession()
	return true
end

function App:writeSlotFilesAtomic(slot, files)
	local root = Savedir.getRoot()
	local staged = {}
	for i = 1, #files do
		local target = self:slotFile(slot, files[i][1])
		local tempName = target .. ".new"
		local ok, err = Savedir.write(root, tempName, files[i][2])
		if not ok then
			for j = 1, #staged do Savedir.remove(root, staged[j].temp) end
			return nil, "failed to write " .. target .. ": " .. tostring(err)
		end
		staged[#staged + 1] = { target = target, temp = tempName }
	end
	local committed = {}
	for i = 1, #staged do
		local item = staged[i]
		local targetPath = Savedir.join(root, item.target)
		local tempPath = Savedir.join(root, item.temp)
		local backup = item.target .. ".bak"
		local backupPath = Savedir.join(root, backup)
		os.remove(backupPath)
		local hadTarget = Savedir.exists(root, item.target)
		if hadTarget and not os.rename(targetPath, backupPath) then
			for j = #committed, 1, -1 do
				local done = committed[j]
				os.remove(Savedir.join(root, done.target))
				if done.hadTarget then os.rename(Savedir.join(root, done.target .. ".bak"), Savedir.join(root, done.target)) end
			end
			for j = i, #staged do os.remove(Savedir.join(root, staged[j].temp)) end
			return nil, "failed to stage " .. item.target
		end
		local moved, moveErr = os.rename(tempPath, targetPath)
		if not moved then
			if hadTarget then os.rename(backupPath, targetPath) end
			for j = #committed, 1, -1 do
				local done = committed[j]
				os.remove(Savedir.join(root, done.target))
				if done.hadTarget then os.rename(Savedir.join(root, done.target .. ".bak"), Savedir.join(root, done.target)) end
			end
			for j = i, #staged do os.remove(Savedir.join(root, staged[j].temp)) end
			return nil, "failed to commit " .. item.target .. ": " .. tostring(moveErr)
		end
		committed[#committed + 1] = { target = item.target, hadTarget = hadTarget }
	end
	for i = 1, #committed do os.remove(Savedir.join(root, committed[i].target .. ".bak")) end
	return true
end

function App:hasSlot(slot)
	return Savedir.exists(Savedir.getRoot(), self:slotFile(slot, ".world"))
end

function App:saveSlot(slot)
	local T, W = self.T, self.T.World
	local flags = self:getSaveFlags()
	if flags == 0 then self:addLog("Save failed: select at least one WorldFlags section", UI.theme.red); return false end
	local root = Savedir.getRoot()
	local ok, err = pcall(function()
		local worldBuffer = W.serialize(self.worldID, flags)
		local materialBuffer = T.Material.serialize()
		local shapeBuffer = T.Shape.serialize()
		local layerBuffer = T.Layer.serialize()
		local metaBuffer = "version=1\nengine=" .. self.engineName .. "\nscene=" .. tostring(self.currentPreset) .. "\nflags=" .. tostring(flags) .. "\n"
		local namesData = {}
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			local out = {}
			for id, customName in pairs(self.names[kind] or {}) do out[tostring(id)] = customName end
			namesData[kind] = out
		end
		local namesBuffer = Json.encode(namesData, { indent = 2 }) .. "\n"
		local layerMatrixBuffer = Json.encode(self:buildLayerStateData(), { indent = 2 }) .. "\n"
		local scriptNames = {}
		for i, scriptName in ipairs(self.scriptMounts or {}) do scriptNames[i] = scriptName end
		local scriptsBuffer = Json.encode({ version = 1, mounts = scriptNames }, { indent = 2 }) .. "\n"
		local userdataData = {}
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			local out = {}
			for id, source in pairs(self.userdataSources and self.userdataSources[kind] or {}) do out[tostring(id)] = source end
			userdataData[kind] = out
		end
		local userdataBuffer = Json.encode({ version = 1, kinds = userdataData }, { indent = 2 }) .. "\n"
		local files = {
			{ ".world", worldBuffer }, { ".material", materialBuffer }, { ".shape", shapeBuffer },
			{ ".layer", layerBuffer }, { ".layerMatrix", layerMatrixBuffer }, { ".meta", metaBuffer }, { ".names", namesBuffer },
			{ ".scripts", scriptsBuffer }, { ".userdata", userdataBuffer },
		}
		local written, message = self:writeSlotFilesAtomic(slot, files)
		if not written then error(message, 0) end
	end)
	if not ok then self:addLog(I18n.t("Save slot %d failed: %s", slot, tostring(err)), UI.theme.red); return false end
	self:addLog(I18n.t("Saved slot %d (flags=%d)", slot, flags), UI.theme.green)
	return true
end

function App:loadSlot(slot)
	local T, W, w = self.T, self.T.World, self.worldID
	local function fail(message) self:addLog(I18n.t("Load slot %d failed: %s", slot, tostring(message)), UI.theme.red); return false end
	if not self:hasSlot(slot) then self:addLog(I18n.t("Load failed: slot %d is empty", slot), UI.theme.yellow); return false end
	local flags = self:getSaveFlags()
	if flags == 0 then self:addLog("Load failed: select at least one WorldFlags section", UI.theme.red); return false end
	local root = Savedir.getRoot()
	local files = { ".world", ".material", ".shape", ".layer" }
	local buffers = {}
	for i = 1, #files do
		local data, readErr = Savedir.read(root, self:slotFile(slot, files[i]))
		if not data then return fail("cannot read " .. files[i] .. ": " .. tostring(readErr)) end
		buffers[files[i]] = data
	end
	local layerMatrixBuffer = Savedir.read(root, self:slotFile(slot, ".layerMatrix"))
	local namesBuffer = Savedir.read(root, self:slotFile(slot, ".names"))
	local scriptsBuffer = Savedir.read(root, self:slotFile(slot, ".scripts"))
	local userdataBuffer = Savedir.read(root, self:slotFile(slot, ".userdata"))
	-- Parse and validate every sidecar before touching the live scene.
	local decodedLayer
	if layerMatrixBuffer then
		local value, derr = Json.decode(layerMatrixBuffer)
		if type(value) ~= "table" then return fail("invalid layer state: " .. tostring(derr or "not an object")) end
		decodedLayer = value
	end
	local decodedNames
	if namesBuffer then
		local value, derr = Json.decode(namesBuffer)
		if type(value) ~= "table" then return fail("invalid names file: " .. tostring(derr or "not an object")) end
		decodedNames = value
	end
	local validatedUserdata = {}
	if userdataBuffer then
		local value, derr = Json.decode(userdataBuffer)
		if type(value) ~= "table" or (value.kinds ~= nil and type(value.kinds) ~= "table") then
			return fail("invalid userdata file: " .. tostring(derr or "bad structure"))
		end
		local kinds = value.kinds or {}
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			if kinds[kind] ~= nil and type(kinds[kind]) ~= "table" then return fail("invalid userdata section: " .. kind) end
			for key, source in pairs(kinds[kind] or {}) do
				local id = tonumber(key)
				if not id then return fail("invalid userdata object ID") end
				if type(source) ~= "string" then return fail("invalid userdata source") end
				local compiled, loadErr = Scripts.loadUserdata(source)
				if not compiled then return fail("userdata " .. kind .. " #" .. tostring(id) .. ": " .. tostring(loadErr)) end
				validatedUserdata[#validatedUserdata + 1] = { kind = kind, id = id, source = source, value = compiled }
			end
		end
	end
	local mountList
	if scriptsBuffer then
		local value, derr = Json.decode(scriptsBuffer)
		if type(value) ~= "table" or (value.mounts ~= nil and type(value.mounts) ~= "table") then
			return fail("invalid scripts file: " .. tostring(derr or "bad structure"))
		end
		mountList = {}
		for _, scriptName in ipairs(value.mounts or {}) do
			if type(scriptName) ~= "string" or not Scripts.isValidName(scriptName) then return fail("invalid script mount entry") end
			mountList[#mountList + 1] = scriptName
		end
	end
	local snap = self:captureSceneSnapshot()
	local ok, err = pcall(function()
		T.Material.reset(true)
		T.Material.deserialize(buffers[".material"])
		T.Shape.reset()
		T.Shape.deserialize(buffers[".shape"])
		T.Layer.reset()
		T.Layer.deserialize(buffers[".layer"])
		Layers.syncNamesFromEngine(T)
		W.deserialize(w, buffers[".world"], flags)
	end)
	if not ok then
		self.bodyTypeCacheWorldID, self.bodyTypeCache = nil, nil
		if snap then pcall(self.restoreSceneSnapshot, self, snap) end
		return fail(err)
	end
	if decodedLayer then self:restoreLayerStateData(decodedLayer) else self:clearObjectLayers() end
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		local map = self.names[kind]
		clearMap(map)
		if decodedNames and type(decodedNames[kind]) == "table" then
			for key, value in pairs(decodedNames[kind]) do
				local id = tonumber(key)
				if id and type(value) == "string" then map[id] = Utf8.truncate(value, App.MAX_OBJECT_NAME) end
			end
		end
	end
	self.userdata = self.userdata or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.userdataSources = self.userdataSources or { body = {}, collider = {}, trigger = {}, joint = {} }
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		self.userdata[kind] = self.userdata[kind] or {}
		self.userdataSources[kind] = self.userdataSources[kind] or {}
		clearMap(self.userdata[kind])
		clearMap(self.userdataSources[kind])
	end
	for _, entry in ipairs(validatedUserdata) do
		self.userdata[entry.kind][entry.id] = entry.value
		self.userdataSources[entry.kind][entry.id] = entry.source
	end
	self:clearOverlaps()
	for k in pairs(self.eventCounts) do self.eventCounts[k] = 0 end
	self.selection.kind, self.selection.id = nil, nil
	self.drag, self.pan, self.forceHold = nil, nil, nil
	self:syncBoundaryInputs()
	self:clearMountedScripts()
	for _, scriptName in ipairs(mountList or {}) do self:mountScript(scriptName) end
	self:refreshLists()
	if self.ui then self.ui:beginFrame() end
	self:refreshStats()
	self:storeActiveSession()
	self:addLog(I18n.t("Loaded slot %d (flags=%d)", slot, flags), UI.theme.green)
	return true
end

function App:openSaveDirectory(opts)
	opts = opts or {}
	local directory = Savedir.getRoot() or love.filesystem.getSaveDirectory()
	local opener = opts.opener or self.saveDirOpener
	if not opts.dryRun then
		local ready, err = Savedir.ensureDirectory(directory)
		if not ready then
			self:addLog(I18n.t("Could not open save directory: %s", tostring(err)), UI.theme.red)
			return false, Platform.commandFor(directory), directory
		end
	end
	local ok, command, result = Platform.openDirectory(directory, { dryRun = opts.dryRun, opener = opener })
	if not ok then
		self:addLog(I18n.t("Could not open save directory: %s", tostring(command)), UI.theme.red)
		return false, result or Platform.commandFor(directory), directory
	end
	if not opts.dryRun then
		self:addLog(I18n.t("Opened save directory: %s", directory), UI.theme.muted)
	end
	return true, command, directory
end

function App:reloadProfileForRoot()
	if self.profileDisabled then return end
	self.profileLoaded = nil
	local data, err = Profile.read()
	if not data then
		if err then self:addLog(I18n.t("Profile load failed: %s", tostring(err)), UI.theme.yellow) end
		return false
	end
	self.profileLoaded = data
	self.profileEnabled = data.enabled ~= false
	if data.language and I18n.setLanguage(data.language) then self.language = data.language end
	if data.themeId and Theme.get(data.themeId) then
		Theme.apply(data.themeId)
		local active = Theme.get()
		self.themeDraft = active and Theme.copyData(active) or nil
		if data.font and Fonts.has(data.font) and self.themeDraft and self.themeDraft.typography then
			self.themeDraft.typography.font = data.font
			UI.applyTheme(self.themeDraft)
		end
		self.ui:reloadFonts()
	end
	if data.engine and data.engine ~= self.engineName and #self.sessions <= 1 then self:setEngine(data.engine) end
	self:applyProfileState(data)
	self.profileTimer = 0
	return true
end

function App:setSaveDirectory(path)
	local ok, result = Savedir.setRoot(path)
	if not ok then
		self:addLog(I18n.t("Save directory change failed: %s", tostring(result)), UI.theme.red)
		return false
	end
	self.pendingDeleteSlot = nil
	self.pendingDeleteAll = false
	self:persistLayers()
	self:reloadCustomPresets()
	self:reloadProfileForRoot()
	self:addLog(I18n.t("Save directory: %s", tostring(result)), UI.theme.muted)
	return true, result
end

function App:resetSaveDirectory()
	local ok, result = Savedir.resetRoot()
	if not ok then
		self:addLog(I18n.t("Save directory change failed: %s", tostring(result)), UI.theme.red)
		return false
	end
	self.pendingDeleteSlot = nil
	self.pendingDeleteAll = false
	self:persistLayers()
	self:reloadCustomPresets()
	self:reloadProfileForRoot()
	self:addLog(I18n.t("Save directory: %s", tostring(result)), UI.theme.muted)
	return true, result
end

function App:browseSaveDirectory(opts)
	opts = opts or {}
	local osName = love.system and love.system.getOS and love.system.getOS() or "Windows"
	local command
	if osName == "Windows" then
		command = "powershell.exe -NoProfile -STA -Command \"Add-Type -AssemblyName System.Windows.Forms; $f = New-Object System.Windows.Forms.FolderBrowserDialog; $f.Description = 'Select save folder'; if ($f.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8; Write-Output $f.SelectedPath }\""
	elseif osName == "OS X" then
		command = "osascript -e 'POSIX path of (choose folder)'"
	else
		command = "zenity --file-selection --directory 2>/dev/null || kdialog --getexistingdirectory 2>/dev/null"
	end
	if opts.dryRun then return true, command end
	local path
	local picker = opts.picker or self.saveDirPicker
	if picker then
		local ok, result = pcall(picker, command)
		if not ok then
			self:addLog(I18n.t("Folder picker failed: %s", tostring(result)), UI.theme.red)
			return false
		end
		path = result
	else
		local ok, handle = pcall(io.popen, command, "r")
		if not ok or not handle then
			self:addLog(I18n.t("Folder picker is not available"), UI.theme.red)
			return false
		end
		local output = handle:read("*a") or ""
		handle:close()
		path = trim(output)
	end
	if type(path) ~= "string" or trim(path) == "" then
		self:addLog(I18n.t("Folder selection cancelled"), UI.theme.yellow)
		return false
	end
	return self:setSaveDirectory(trim(path))
end

local SLOT_EXTENSIONS = { ".world", ".material", ".shape", ".layer", ".layerMatrix", ".meta", ".names", ".scripts", ".userdata" }

function App:deleteSlot(slot)
	local root = Savedir.getRoot()
	if not root then return false end
	local removed = 0
	for i = 1, #SLOT_EXTENSIONS do
		local name = self:slotFile(slot, SLOT_EXTENSIONS[i])
		if Savedir.exists(root, name) then
			local ok, err = Savedir.remove(root, name)
			if not ok then
				self:addLog(I18n.t("Delete failed: %s", tostring(err)), UI.theme.red)
				return false
			end
			removed = removed + 1
		end
	end
	self.pendingDeleteSlot = nil
	self.pendingDeleteAll = false
	if removed == 0 then
		self:addLog(I18n.t("Slot %d is already empty", slot), UI.theme.muted)
	else
		self:addLog(I18n.t("Deleted slot %d", slot), UI.theme.muted)
	end
	return true
end

function App:deleteAllSlots()
	local root = Savedir.getRoot()
	if not root then return false end
	local removed = 0
	local slots = {}
	local entries = Savedir.listDir(root)
	for _, filename in ipairs(entries) do
		local slot, ext = filename:match("^playground_slot_(%d+)%.([%w]+)$")
		if slot and (ext == "world" or ext == "material" or ext == "shape" or ext == "layer" or ext == "layerMatrix" or ext == "meta" or ext == "names" or ext == "scripts" or ext == "userdata") then
			local ok, err = Savedir.remove(root, filename)
			if not ok then
				self:addLog(I18n.t("Delete failed: %s", tostring(err)), UI.theme.red)
				return false
			end
			removed = removed + 1
			slots[slot] = true
		end
	end
	self.pendingDeleteSlot = nil
	self.pendingDeleteAll = false
	local slotCount = 0
	for _ in pairs(slots) do slotCount = slotCount + 1 end
	self:addLog(I18n.t("Deleted %d slot(s)", slotCount), UI.theme.muted)
	return true, slotCount, removed
end

function App:requestDeleteSlot(slot)
	if self.pendingDeleteSlot == slot then
		self.pendingDeleteSlot = nil
		return self:deleteSlot(slot)
	end
	self.pendingDeleteSlot = slot
	self.pendingDeleteAll = false
	self:addLog(I18n.t("Click Delete again to remove slot %d", slot), UI.theme.yellow)
	return false
end

function App:requestDeleteAllSlots()
	if self.pendingDeleteAll then
		self.pendingDeleteAll = false
		return self:deleteAllSlots()
	end
	self.pendingDeleteAll = true
	self.pendingDeleteSlot = nil
	self:addLog(I18n.t("Click Delete all again to remove every save slot"), UI.theme.yellow)
	return false
end

function App:mousepressed(x, y, button)
	self.mouseScreenX, self.mouseScreenY = x, y
	if self.performance and self.performance.open then
		return self.performance:mousepressed(x, y, button)
	end
	if self.scriptEditorOpen then
		local hit = self.ui:hitAt(x, y)
		if self.ui.activeField and hit and not hit.isField then self.ui:commitField()
		elseif self.ui.activeField and not hit then self.ui:commitField() end
		if hit then
			if button == 1 and hit.scroll then self:beginScrollDrag(hit.scroll, y); return true end
			if button == 1 and hit.onClick then hit.onClick() end
			return true
		end
		if button == 1 then self:scriptEditorClick(x, y) end
		return true
	end
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	local hit = self.ui:hitAt(x, y)
	if self.ui.activeField and hit and not hit.isField then
		self.ui:commitField()
	elseif self.ui.activeField and not hit and button == 1 then
		self.ui:commitField()
	end
	if hit then
		if button == 1 and hit.scroll then
			self:beginScrollDrag(hit.scroll, y)
			return true
		end
		if button == 1 and hit.onClick then
			hit.onClick()
			return true
		end
		return false
	end
	local v = layout.viewport
	if not self.ui:inRect(v.x, v.y, v.w, v.h, x, y) then return false end
	if not self.worldID or not self.T.World.exists(self.worldID) then return false end
	if button == 1 then
		local wx, wy = Render.screenToWorld(self, x, y)
		local kind, id = self:pickAt(wx, wy)
		if kind then
			self:clickSelect(kind, id)
			if kind == "joint" then return true end
			local T, W, w = self.T, self.T.World, self.worldID
			local bodyID = kind == "collider" and W.getColliderBody(w, id) or W.getTriggerBody(w, id)
			if bodyID and self.tool ~= "select" then
				local bx, by = W.getBodyPosition(w, bodyID)
				self.drag = {
					mode = self.tool, bodyID = bodyID,
					startMouseX = wx, startMouseY = wy,
					startX = bx, startY = by,
					startRotation = W.getBodyRotation(w, bodyID),
					startAngle = math.atan2(wy - by, wx - bx),
					targetRotation = W.getBodyRotation(w, bodyID),
					kinematic = W.getBodyType(w, bodyID) == T.Body.Type.Kinematic,
					targetX = wx, targetY = wy,
				}
				if self.tool == "scale" then
					self.drag.scaleData = self:captureScaleData(bodyID)
				end
			end
		else
			self:select(nil, nil)
		end
		return true
	elseif button == 2 or button == 3 then
		self.pan = { startX = x, startY = y, camX = self.camera.x, camY = self.camera.y }
		return true
	end
	return false
end

function App:mousemoved(x, y, dx, dy)
	self.mouseScreenX, self.mouseScreenY = x, y
	if self.scrollDrag then
		local sd = self.scrollDrag
		local travel = sd.trackH - sd.thumbH
		if travel > 0 then
			local value = sd.startValue + ((y - sd.startY) / travel) * sd.maxScroll
			self:setScrollValue(sd.target, value)
		end
		return
	end
	if self.drag then
		local W, w = self.T.World, self.worldID
		local bodyID = self.drag.bodyID
		if not w or not W.exists(w) or not W.hasBody(w, bodyID) then self.drag = nil; return end
		local wx, wy = Render.screenToWorld(self, x, y)
		if self.drag.mode == "rotate" then
			local bx, by = W.getBodyPosition(w, bodyID)
			local angle = math.atan2(wy - by, wx - bx)
			local rotation = self.drag.startRotation + (angle - self.drag.startAngle)
			if love.keyboard.isDown("lshift", "rshift") then rotation = math.floor(rotation / (math.pi / 12) + 0.5) * (math.pi / 12) end
			if self.drag.kinematic then self.drag.targetRotation = rotation
			else pcall(W.setBodyRotation, w, bodyID, rotation) end
		elseif self.drag.mode == "push" or self.drag.mode == "torque" then
			self.drag.targetX, self.drag.targetY = wx, wy
		elseif self.drag.mode == "scale" then
			local factor = clamp(1 + (wx - self.drag.startMouseX) * 0.5, 0.15, 8)
			if love.keyboard.isDown("lshift", "rshift") then factor = math.floor(factor * 4 + 0.5) / 4; if factor < 0.25 then factor = 0.25 end end
			self.drag.factor = factor
			self:applyScaleDrag(self.drag, factor)
		else
			local nx = self.drag.startX + (wx - self.drag.startMouseX)
			local ny = self.drag.startY + (wy - self.drag.startMouseY)
			if love.keyboard.isDown("lshift", "rshift") then
				nx = math.floor(nx * 4 + 0.5) / 4
				ny = math.floor(ny * 4 + 0.5) / 4
			end
			if self.drag.kinematic then
				self.drag.targetX, self.drag.targetY = wx, wy
			else
				pcall(W.setBodyPosition, w, bodyID, nx, ny)
			end
		end
	elseif self.pan then
		local zoom = self.camera.zoom * UI.scale
		self.camera.x = self.pan.camX - (x - self.pan.startX) / zoom
		self.camera.y = self.pan.camY + (y - self.pan.startY) / zoom
	end
end

function App:mousereleased(x, y, button)
	if button == 1 then
		self.scrollDrag = nil
		if self.forceHold then self:stopForceHold() end
		local drag = self.drag
		self.drag = nil
		if drag and drag.bodyID then
			local W, w = self.T.World, self.worldID
			if w and W.exists(w) and W.hasBody(w, drag.bodyID) then
				if (drag.mode == "push" or drag.mode == "torque") then pcall(W.clearBodyForces, w, drag.bodyID) end
				if drag.kinematic and (drag.mode == "move" or drag.mode == "rotate") then
					pcall(W.setBodyVelocity, w, drag.bodyID, 0, 0)
					pcall(W.setBodyAngularVelocity, w, drag.bodyID, 0)
				end
			end
		end
	elseif button == 2 or button == 3 then self.pan = nil end
end

function App:wheelmoved(wx, wy)
	if self.performance and self.performance.open then return end
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	local mx, my = love.mouse.getPosition()
	if self.scriptEditorOpen then
		local ed = self.scriptEditor
		ed.scroll = clamp((ed.scroll or 0) - wy * 3, 0, math.max(0, #ed.lines - 1))
		return
	end
	if self.layerEditorOpen then
		self.layerEditorScroll = clamp((self.layerEditorScroll or 0) - wy * UI.px(56), 0, self.layerEditorScrollMax or 0)
		return
	end
	local v = layout.viewport
	if self.ui:inRect(v.x, v.y, v.w, v.h, mx, my) then
		local beforeX, beforeY = Render.screenToWorld(self, mx, my)
		local factor = wy > 0 and 1.12 or (1 / 1.12)
		self.camera.zoom = clamp(self.camera.zoom * factor, 6, 240)
		local afterX, afterY = Render.screenToWorld(self, mx, my)
		self.camera.x = self.camera.x + (beforeX - afterX)
		self.camera.y = self.camera.y + (beforeY - afterY)
	elseif self.ui:inRect(layout.left.x, layout.left.y, layout.left.w, layout.left.h, mx, my) then
		self.leftScroll = clamp(self.leftScroll - wy * UI.px(56), 0, self.leftScrollMax or 0)
	elseif self.ui:inRect(layout.right.x, layout.right.y, layout.right.w, layout.right.h, mx, my) then
		self.rightScroll = clamp(self.rightScroll - wy * UI.px(56), 0, self.rightScrollMax or 0)
	end
end

function App:keypressed(key)
	if self.performance and self.performance.open then return self.performance:keypressed(key) end
	if self.scriptEditorOpen then return self:scriptEditorKey(key) end
	if self.ui and self.ui:keypressed(key) then return true end
	if self.layerEditorOpen then
		if key == "escape" then self:closeLayerEditor(); return true end
		return false
	end
	if key == "space" then self:toggleRunning(); return true
	elseif key == "s" then self:stepOnce(); return true
	elseif key == "r" then self:loadPreset(self.currentPreset); return true
	elseif key == "delete" or key == "backspace" then self:deleteSelection(); return true
	elseif key == "m" then self:setTool("move"); return true
	elseif key == "e" or key == "t" then self:setTool("rotate"); return true
	elseif key == "v" then self:setTool("select"); return true
	elseif key == "p" then self:setTool("push"); return true
	elseif key == "h" then self:setTool("torque"); return true
	elseif key == "x" then self:setTool("scale"); return true
	elseif key == "f" then self:frameAll(); return true
	elseif key == "g" then self:addLog(I18n.t("Grid %s", I18n.t(self.debug.grid and "off" or "on")), UI.theme.muted); self.debug.grid = not self.debug.grid; return true
	elseif key == "escape" then self:select(nil, nil); return true
	end
	return false
end

function App:textinput(text)
	if self.scriptEditorOpen and not (self.ui and self.ui.activeField) then self:scriptInsertText(text); return end
	if self.ui then self.ui:textinput(text) end
end

function App:focus(focus)
	if not focus then
		if self.ui and self.ui.activeField then self.ui:commitField() end
		if self.forceHold then self:stopForceHold() end
	end
end

-- Script runtime and editor -------------------------------------------------

local SCRIPT_CALLBACKS = Scripts.CALLBACK_NAMES

function App:dispatchScriptEvent(worldID, callbackName, event)
	local session = self.sessionByWorldID and self.sessionByWorldID[worldID]
	if not session then return end
	local mounts = session.scriptMounts
	if not mounts or #mounts == 0 then return end
	local t0 = self.performance and self:now() or nil
	local runtimes = session.scriptRuntimes or {}
	for i = 1, #mounts do
		local name = mounts[i]
		local runtime = runtimes[name]
		if runtime then
			local ok, err = Scripts.dispatch(runtime, callbackName, event)
			if not ok then
				self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, callbackName, tostring(err)), UI.theme.red)
			end
		end
	end
	if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
end

function App:dispatchScriptUpdate(session, dt)
	if not session then return end
	local mounts = session.scriptMounts
	if not mounts or #mounts == 0 then return end
	local W = self.T.World
	if not (session.worldID and W.exists(session.worldID)) then return end
	local runtimes = session.scriptRuntimes or {}
	local t0 = self.performance and self:now() or nil
	for i = 1, #mounts do
		local name = mounts[i]
		local runtime = runtimes[name]
		if runtime then
			local ok, err = Scripts.dispatch(runtime, "update", dt)
			if not ok then self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, "update", tostring(err)), UI.theme.red) end
		end
	end
	if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
end

function App:dispatchScriptRender(session)
	if not session then return end
	local mounts = session.scriptMounts
	if not mounts or #mounts == 0 then return end
	local runtimes = session.scriptRuntimes or {}
	local t0 = self.performance and self:now() or nil
	for i = 1, #mounts do
		local name = mounts[i]
		local runtime = runtimes[name]
		if runtime and runtime.callbacks.render and not runtime.disabled then
			local ok, err = Scripts.dispatch(runtime, "render")
			if not ok then self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, "render", tostring(err)), UI.theme.red) end
		end
	end
	if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
end

function App:refreshScriptList()
	self.scripts = Scripts.list()
	return self.scripts
end

function App:scriptMounted(name)
	local session = self.session
	return session ~= nil and session.scriptRuntimes ~= nil and session.scriptRuntimes[name] ~= nil
end

function App:mountScript(name)
	local session = self.session
	if not session or not self.worldID then return false end
	local source, readErr = Scripts.read(name)
	if not source then
		self:addLog(I18n.t("Script mount failed: %s", tostring(readErr)), UI.theme.red)
		return false, readErr
	end
	local runtime, err = Scripts.newRuntime(self, session, name, source)
	if not runtime then
		self:addLog(I18n.t("Script mount failed: %s", tostring(err)), UI.theme.red)
		return false, err
	end
	local mounts = session.scriptMounts
	local runtimes = session.scriptRuntimes
	if not mounts[name] then
		local exists = false
		for i = 1, #mounts do if mounts[i] == name then exists = true break end end
		if not exists then mounts[#mounts + 1] = name end
	end
	runtimes[name] = runtime
	self.scriptMounts = mounts
	self.scriptRuntimes = runtimes
	self:addLog(I18n.t("Mounted script '%s'.", name), UI.theme.green)
	return true
end

function App:unmountScript(name, silent)
	local session = self.session
	if not session then return false end
	local mounts = session.scriptMounts or {}
	local runtimes = session.scriptRuntimes or {}
	local removed = false
	for i = #mounts, 1, -1 do
		if mounts[i] == name then table.remove(mounts, i); removed = true end
	end
	if runtimes[name] then runtimes[name] = nil; removed = true end
	if removed and not silent then self:addLog(I18n.t("Unmounted script '%s'.", name), UI.theme.muted) end
	return removed
end

function App:reloadScript(name, fromEditor)
	local session = self.session
	if not session then return false end
	local source, err = Scripts.read(name)
	if not source then
		self:addLog(I18n.t("Script reload failed: %s", tostring(err)), UI.theme.red)
		return false, err
	end
	-- Compile the replacement before touching the live runtime so a syntax or
	-- load error leaves the previously running script mounted.
	local wasMounted = self:scriptMounted(name)
	local replacement
	if wasMounted then
		local runtime, runtimeErr = Scripts.newRuntime(self, session, name, source)
		if not runtime then
			self:addLog(I18n.t("Script reload failed: %s", tostring(runtimeErr)), UI.theme.red)
			return false, runtimeErr
		end
		replacement = runtime
	end
	if self.scriptEditorOpen and self.scriptEditor.name == name and not fromEditor then
		self:scriptEditorLoad(name, source)
	end
	if replacement then
		self:unmountScript(name, true)
		session.scriptMounts[#session.scriptMounts + 1] = name
		session.scriptRuntimes[name] = replacement
		self:addLog(I18n.t("Mounted script '%s'.", name), UI.theme.green)
	else
		self:addLog(I18n.t("Reloaded script '%s'.", name), UI.theme.muted)
	end
	return true
end

function App:clearMountedScripts()
	local session = self.session
	if not session then return end
	self.forceHold = nil
	local mounts = session.scriptMounts or {}
	local runtimes = session.scriptRuntimes or {}
	for i = #mounts, 1, -1 do mounts[i] = nil end
	for key in pairs(runtimes) do runtimes[key] = nil end
end

local function splitScriptLines(source)
	source = tostring(source or ""):gsub("\r\n", "\n"):gsub("\r", "\n")
	local lines = {}
	local start = 1
	while true do
		local pos = source:find("\n", start, true)
		if not pos then lines[#lines + 1] = source:sub(start); break end
		lines[#lines + 1] = source:sub(start, pos - 1)
		start = pos + 1
	end
	if #lines == 0 then lines[1] = "" end
	return lines
end

local function copyLines(lines)
	local out = {}
	for i = 1, #lines do out[i] = lines[i] end
	return out
end

function App:scriptEditorSource()
	return table.concat(self.scriptEditor.lines, "\n")
end

function App:scriptEditorLoad(name, source)
	local ed = self.scriptEditor
	ed.name = name or "script_1"
	ed.source = source or ""
	ed.lines = splitScriptLines(ed.source)
	ed.cursorRow, ed.cursorCol = 1, 1
	ed.anchorRow, ed.anchorCol = nil, nil
	ed.scroll = 0
	ed.dirty = false
	ed.focus = "code"
	ed.status = ""
	ed.undo, ed.redo = {}, {}
end

function App:openScriptEditor(name)
	self.layerEditorOpen = false
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self:refreshScriptList()
	if not name then
		if self.scripts and #self.scripts > 0 then name = self.scripts[1].name else name = "script_1" end
	end
	if self.scriptEditorOpen and self.scriptEditor.dirty and self.scriptEditor.name ~= name then
		self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
		return false
	end
	local source, err = Scripts.read(name)
	if not source then
		if name == "script_1" or not Scripts.exists(name) then
			source = "-- " .. name .. "\n-- Callbacks: update(dt), render(), colliderBegin(e), collider(), colliderEnd(e), triggerBegin(e), trigger(), triggerEnd(e)\n"
		else
			self:addLog(I18n.t("Script reload failed: %s", tostring(err)), UI.theme.red)
			return false
		end
	end
	self:scriptEditorLoad(name, source)
	self.scriptEditorOpen = true
	self.scriptEditorOpenName = name
	self:addLog(I18n.t("Editing script '%s'.", name), UI.theme.muted)
	return true
end

function App:closeScriptEditor()
	if self.ui and self.ui.activeField then self.ui:commitField() end
	if self.scriptEditor.dirty then
		self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
		return false
	end
	self.scriptEditorOpen = false
	self.scriptEditor.rect = nil
	return true
end

function App:newScript()
	if self.scriptEditorOpen and self.scriptEditor.dirty then
		self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
		return nil
	end
	self:refreshScriptList()
	local existing = {}
	for _, rec in ipairs(self.scripts or {}) do existing[rec.name] = true end
	local index = 1
	while existing["script_" .. index] do index = index + 1 end
	local name = "script_" .. index
	local source = "-- " .. name .. "\n-- Callbacks: update(dt), render(), colliderBegin(e), collider(), colliderEnd(e), triggerBegin(e), trigger(), triggerEnd(e)\n-- Controls the selected world through 'world' (kinematic bodies, forces, queries) and draws with 'draw'.\n"
	self:scriptEditorLoad(name, source)
	self.scriptEditor.dirty = false
	self.scriptEditor.isNew = true
	self.scriptEditorOpen = true
	self.scriptEditorOpenName = name
	return name
end

function App:setScriptEditorName(text)
	local ed = self.scriptEditor
	local name = trim(text or "")
	if not Scripts.isValidName(name) then
		self:addLog(I18n.t("Script save failed: %s", I18n.t("script names may contain letters, digits, '_' and '-' (max 48)")), UI.theme.red)
		return false
	end
	if name ~= ed.name and Scripts.exists(name) then
		self:addLog(I18n.t("Script save failed: %s", I18n.t("a script with that name already exists")), UI.theme.red)
		return false
	end
	ed.name = name
	ed.dirty = true
	ed.status = ""
	return true
end

function App:saveScript()
	local ed = self.scriptEditor
	if not Scripts.isValidName(ed.name) then
		self:addLog(I18n.t("Script save failed: %s", I18n.t("invalid script name")), UI.theme.red)
		return false
	end
	local source = self:scriptEditorSource()
	local ok, err = Scripts.save(ed.name, source)
	if not ok then
		self:addLog(I18n.t("Script save failed: %s", tostring(err)), UI.theme.red)
		ed.status = I18n.t("Save failed")
		return false
	end
	ed.source = source
	ed.dirty = false
	ed.isNew = false
	ed.status = I18n.t("Saved")
	self:refreshScriptList()
	self:addLog(I18n.t("Saved script '%s'.", ed.name), UI.theme.green)
	return true
end

function App:saveAndMountScript()
	if not self:saveScript() then return false end
	return self:mountScript(self.scriptEditor.name)
end

function App:deleteScriptFile()
	local ed = self.scriptEditor
	if ed.dirty then
		self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
		return false
	end
	if not Scripts.exists(ed.name) then
		self:addLog(I18n.t("Script delete failed: %s", I18n.t("script is not saved")), UI.theme.yellow)
		return false
	end
	self:unmountScript(ed.name, true)
	local ok, err = Scripts.remove(ed.name)
	if not ok then
		self:addLog(I18n.t("Script delete failed: %s", tostring(err)), UI.theme.red)
		return false
	end
	self:refreshScriptList()
	self:addLog(I18n.t("Deleted script '%s'.", ed.name), UI.theme.muted)
	local nextName = self.scripts and #self.scripts > 0 and self.scripts[1].name or nil
	if nextName then
		local source = Scripts.read(nextName)
		self:scriptEditorLoad(nextName, source or "")
	else
		self:newScript()
	end
	return true
end

function App:scriptSelectionRange()
	local ed = self.scriptEditor
	if not ed.anchorRow then return nil end
	local ar, ac, cr, cc = ed.anchorRow, ed.anchorCol, ed.cursorRow, ed.cursorCol
	if ar > cr or (ar == cr and ac > cc) then ar, ac, cr, cc = cr, cc, ar, ac end
	if ar == cr and ac == cc then return nil end
	return ar, ac, cr, cc
end

function App:scriptPushUndo()
	local ed = self.scriptEditor
	ed.undo = ed.undo or {}
	ed.undo[#ed.undo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
	if #ed.undo > 100 then table.remove(ed.undo, 1) end
	ed.redo = {}
end

function App:scriptDeleteSelectionRaw()
	local ar, ac, cr, cc = self:scriptSelectionRange()
	if not ar then return false end
	local ed = self.scriptEditor
	local lines = ed.lines
	if ar == cr then
		lines[ar] = lines[ar]:sub(1, ac - 1) .. lines[ar]:sub(cc)
	else
		local first = lines[ar]:sub(1, ac - 1)
		local last = lines[cr]:sub(cc)
		lines[ar] = first .. last
		for i = cr, ar + 1, -1 do table.remove(lines, i) end
	end
	ed.cursorRow, ed.cursorCol = ar, ac
	ed.anchorRow, ed.anchorCol = nil, nil
	ed.dirty = true
	return true
end

function App:scriptInsertText(text)
	local ed = self.scriptEditor
	text = tostring(text or ""):gsub("\r\n", "\n"):gsub("\r", "\n")
	if text == "" then return end
	self:scriptPushUndo()
	if self:scriptSelectionRange() then self:scriptDeleteSelectionRaw() end
	local lines = ed.lines
	local row, col = ed.cursorRow, ed.cursorCol
	local parts = splitScriptLines(text)
	local before = lines[row]:sub(1, col - 1)
	local after = lines[row]:sub(col)
	if #parts == 1 then
		lines[row] = before .. parts[1] .. after
		ed.cursorCol = col + #parts[1]
	else
		local replacement = {}
		replacement[1] = before .. parts[1]
		for i = 2, #parts do replacement[#replacement + 1] = parts[i] end
		replacement[#replacement] = replacement[#replacement] .. after
		table.remove(lines, row)
		for i = #replacement, 1, -1 do table.insert(lines, row, replacement[i]) end
		ed.cursorRow = row + #parts - 1
		ed.cursorCol = #parts[#parts] + 1
	end
	ed.dirty = true
	ed.status = ""
end

function App:scriptBackspace()
	local ed = self.scriptEditor
	if self:scriptSelectionRange() then self:scriptPushUndo(); self:scriptDeleteSelectionRaw(); return end
	local row, col = ed.cursorRow, ed.cursorCol
	if col > 1 then
		self:scriptPushUndo()
		local line = ed.lines[row]
		local prev = Utf8.prevIndex(line, col)
		ed.lines[row] = line:sub(1, prev - 1) .. line:sub(col)
		ed.cursorCol = prev
		ed.dirty = true
	elseif row > 1 then
		self:scriptPushUndo()
		local previous = ed.lines[row - 1]
		ed.lines[row - 1] = previous .. ed.lines[row]
		table.remove(ed.lines, row)
		ed.cursorRow = row - 1
		ed.cursorCol = #previous + 1
		ed.dirty = true
	end
	ed.status = ""
end

function App:scriptDeleteForward()
	local ed = self.scriptEditor
	if self:scriptSelectionRange() then self:scriptPushUndo(); self:scriptDeleteSelectionRaw(); return end
	local row, col = ed.cursorRow, ed.cursorCol
	local line = ed.lines[row]
	if col <= #line then
		self:scriptPushUndo()
		local nxt = Utf8.nextIndex(line, col)
		ed.lines[row] = line:sub(1, col - 1) .. line:sub(nxt)
		ed.dirty = true
	elseif row < #ed.lines then
		self:scriptPushUndo()
		ed.lines[row] = line .. ed.lines[row + 1]
		table.remove(ed.lines, row + 1)
		ed.dirty = true
	end
	ed.status = ""
end

function App:scriptMoveCursor(dRow, dCol, extend)
	local ed = self.scriptEditor
	if extend then
		if not ed.anchorRow then ed.anchorRow, ed.anchorCol = ed.cursorRow, ed.cursorCol end
	else
		ed.anchorRow, ed.anchorCol = nil, nil
	end
	if dCol and dCol ~= 0 then
		local row, col = ed.cursorRow, ed.cursorCol
		local steps = math.abs(dCol)
		for _ = 1, steps do
			local line = ed.lines[row]
			if dCol > 0 then
				if col <= #line then
					col = Utf8.nextIndex(line, col)
				elseif row < #ed.lines then
					row = row + 1; col = 1
				else
					break
				end
			else
				if col > 1 then
					col = Utf8.prevIndex(line, col)
				elseif row > 1 then
					row = row - 1; col = #ed.lines[row] + 1
				else
					break
				end
			end
		end
		ed.cursorRow = row
		ed.cursorCol = col
	end
	if dRow and dRow ~= 0 then
		ed.cursorRow = clamp(ed.cursorRow + dRow, 1, #ed.lines)
		ed.cursorCol = clamp(ed.cursorCol, 1, #ed.lines[ed.cursorRow] + 1)
	end
	self:scriptEditorEnsureVisible()
end

function App:scriptEditorEnsureVisible()
	local ed = self.scriptEditor
	local rect = ed.rect
	if not rect then return end
	local visible = rect.rows or 10
	if ed.cursorRow < ed.scroll + 1 then ed.scroll = ed.cursorRow - 1 end
	if ed.cursorRow > ed.scroll + visible then ed.scroll = ed.cursorRow - visible end
	if ed.scroll < 0 then ed.scroll = 0 end
end

function App:scriptUndo()
	local ed = self.scriptEditor
	local item = ed.undo and ed.undo[#ed.undo]
	if not item then return end
	table.remove(ed.undo)
	ed.redo = ed.redo or {}
	ed.redo[#ed.redo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
	ed.lines = item.lines
	ed.cursorRow, ed.cursorCol = item.row, item.col
	ed.anchorRow, ed.anchorCol = nil, nil
	ed.dirty = true
	self:scriptEditorEnsureVisible()
end

function App:scriptRedo()
	local ed = self.scriptEditor
	local item = ed.redo and ed.redo[#ed.redo]
	if not item then return end
	table.remove(ed.redo)
	ed.undo = ed.undo or {}
	ed.undo[#ed.undo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
	ed.lines = item.lines
	ed.cursorRow, ed.cursorCol = item.row, item.col
	ed.anchorRow, ed.anchorCol = nil, nil
	ed.dirty = true
	self:scriptEditorEnsureVisible()
end

function App:scriptCopySelection()
	local ar, ac, cr, cc = self:scriptSelectionRange()
	if not ar then return false end
	local ed = self.scriptEditor
	local out = {}
	if ar == cr then
		out[1] = ed.lines[ar]:sub(ac, cc - 1)
	else
		out[#out + 1] = ed.lines[ar]:sub(ac)
		for i = ar + 1, cr - 1 do out[#out + 1] = ed.lines[i] end
		out[#out + 1] = ed.lines[cr]:sub(1, cc - 1)
	end
	local ok = pcall(love.system.setClipboardText, table.concat(out, "\n"))
	return ok
end

function App:scriptCutSelection()
	if not self:scriptSelectionRange() then return false end
	self:scriptCopySelection()
	self:scriptPushUndo()
	self:scriptDeleteSelectionRaw()
	return true
end

function App:scriptPaste()
	local ok, text = pcall(love.system.getClipboardText)
	if ok and type(text) == "string" and text ~= "" then self:scriptInsertText(text) end
end

function App:scriptEditorClick(x, y)
	local ed = self.scriptEditor
	local rect = ed.rect
	if not rect then return end
	if not (x >= rect.codeX and x <= rect.codeX + rect.codeW and y >= rect.codeY and y <= rect.codeY + rect.codeH) then return end
	local row = math.floor((y - rect.codeY + ed.scroll) / rect.lineH) + 1
	row = clamp(row, 1, #ed.lines)
	local line = ed.lines[row]
	local col = 1
	local font = self.ui.fonts.mono
	local len = #line
	while col <= len do
		local nxt = Utf8.nextIndex(line, col)
		local w = font:getWidth(line:sub(1, nxt - 1))
		if rect.codeX + w > x then break end
		col = nxt
	end
	ed.cursorRow, ed.cursorCol = row, clamp(col, 1, #line + 1)
	ed.anchorRow, ed.anchorCol = nil, nil
	ed.focus = "code"
	self:scriptEditorEnsureVisible()
end

function App:scriptEditorKey(key)
	local ed = self.scriptEditor
	if self.ui and self.ui.activeField then return self.ui:keypressed(key) end
	local ctrl = love.keyboard.isDown("lctrl", "rctrl", "lgui", "rgui")
	local shift = love.keyboard.isDown("lshift", "rshift")
	if ctrl then
		if key == "s" then self:saveScript(); return true end
		if key == "z" then if shift then self:scriptRedo() else self:scriptUndo() end; return true end
		if key == "y" then self:scriptRedo(); return true end
		if key == "c" then self:scriptCopySelection(); return true end
		if key == "x" then self:scriptCutSelection(); return true end
		if key == "v" then self:scriptPaste(); return true end
		if key == "a" then
			ed.anchorRow, ed.anchorCol = 1, 1
			ed.cursorRow = #ed.lines
			ed.cursorCol = #ed.lines[#ed.lines] + 1
			return true
		end
	end
	if key == "escape" then self:closeScriptEditor(); return true end
	if key == "return" or key == "kpenter" then
		local line = ed.lines[ed.cursorRow]
		local indent = line:match("^%s*") or ""
		self:scriptInsertText("\n" .. indent)
		return true
	end
	if key == "tab" then self:scriptInsertText("  "); return true end
	if key == "backspace" then self:scriptBackspace(); return true end
	if key == "delete" then self:scriptDeleteForward(); return true end
	if key == "left" then self:scriptMoveCursor(0, -1, shift); return true end
	if key == "right" then self:scriptMoveCursor(0, 1, shift); return true end
	if key == "up" then self:scriptMoveCursor(-1, 0, shift); return true end
	if key == "down" then self:scriptMoveCursor(1, 0, shift); return true end
	if key == "home" then
		ed.cursorCol = 1
		if not shift then ed.anchorRow, ed.anchorCol = nil, nil end
		self:scriptEditorEnsureVisible()
		return true
	end
	if key == "end" then
		ed.cursorCol = #ed.lines[ed.cursorRow] + 1
		if not shift then ed.anchorRow, ed.anchorCol = nil, nil end
		self:scriptEditorEnsureVisible()
		return true
	end
	if key == "pageup" then self:scriptMoveCursor(-(ed.rect and ed.rect.rows or 10), 0, shift); return true end
	if key == "pagedown" then self:scriptMoveCursor(ed.rect and ed.rect.rows or 10, 0, shift); return true end
	return false
end

function App:openPerformanceMonitor()
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self.performance:toggle()
end

function App:closePerformanceMonitor()
	self.performance:close()
end

function App:togglePerformanceMonitor()
	if self.performance.open then self.performance:close() else self:openPerformanceMonitor() end
end

function App:clearPerformance()
	self.performance:clear()
end

function App:setPerformancePaused(paused)
	self.performance.paused = paused == true
end

function App:setStayEventsWhileSleeping(enabled)
	enabled = enabled == true
	local W = self.T.World
	for _, session in ipairs(self.sessions) do
		if session.worldID and W.exists(session.worldID) then pcall(W.setSleepingStayEvents, session.worldID, enabled) end
	end
	local ok, err = pcall(W.setSleepingStayEvents, self.worldID, enabled)
	if not ok then self:addLog(I18n.t("Stay event setting failed: %s", tostring(err)), UI.theme.red); return false end
	self:addLog(enabled and I18n.t("Collider/trigger stay events while sleeping: enabled") or I18n.t("Collider/trigger stay events while sleeping: disabled"), UI.theme.muted)
	return true
end

function App:getStayEventsWhileSleeping()
	local W, w = self.T.World, self.worldID
	if w and W.exists(w) then
		local ok, value = pcall(W.getSleepingStayEvents, w)
		if ok then return value == true end
	end
	return false
end

function App:draw()
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	self.layout = layout
	self.ui:beginFrame()
	Render.drawViewport(self)
	if self.session and self.session.scriptRuntimes then
		local v = layout.viewport
		love.graphics.push("all")
		if love.graphics.setScissor then love.graphics.setScissor(v.x, v.y, v.w, v.h) end
		self:dispatchScriptRender(self.session)
		love.graphics.pop()
	end
	Panels.draw(self, layout)
	if self.performance then
		if self.performance.open then self.performance:draw() end
		local frameMs = 0
		if self.performance.frameStart then frameMs = (self:now() - self.performance.frameStart) * 1000 end
		local memoryKB = 0
		local ok, value = pcall(collectgarbage, "count")
		if ok and type(value) == "number" then memoryKB = value end
		self.performance:finishFrame(frameMs, memoryKB)
	end
end

-- Custom presets -----------------------------------------------------------

function App:getBuiltinPresetOrder()
	return App.builtinPresetOrder or App.presetOrder or {}
end

function App:reloadCustomPresets(silent)
	local builtinNames = {}
	for _, id in ipairs(self:getBuiltinPresetOrder()) do
		builtinNames[id:lower()] = true
		local translated = I18n.t(id)
		if translated and translated ~= "" then builtinNames[translated:lower()] = true end
	end
	local docs, warnings, ids = PresetStore.loadAll(Savedir.getRoot(), builtinNames)
	self.customPresets = docs
	self.presetWarnings = warnings or {}
	self:rebuildPresetOrder()
	if not silent then
		for _, warning in ipairs(self.presetWarnings) do
			self:addLog(I18n.t("Warning: %s", tostring(warning)), UI.theme.yellow)
		end
	end
	if self.currentPreset and not self.presets[self.currentPreset] and not self.customPresets[self.currentPreset] then
		self.currentPreset = nil
	end
	return ids
end

function App:rebuildPresetOrder()
	local order = {}
	for _, id in ipairs(self:getBuiltinPresetOrder()) do order[#order + 1] = id end
	local customIds = {}
	for id in pairs(self.customPresets or {}) do customIds[#customIds + 1] = id end
	table.sort(customIds)
	for _, id in ipairs(customIds) do order[#order + 1] = id end
	self.presetOrder = order
end

function App:presetIsBuiltin(id)
	for _, builtin in ipairs(self:getBuiltinPresetOrder()) do
		if builtin == id then return true end
	end
	return false
end

function App:presetLabel(id)
	local record = self.customPresets and self.customPresets[id]
	if record then return record.name end
	return id
end

function App:setPresetInput(field, text)
	text = trim(text or "")
	if field == "name" then
		self.presetNameInput = text
	elseif field == "description" then
		self.presetDescInput = text
	end
end

function App:collectPresetSettings()
	local W, w = self.T.World, self.worldID
	local settings = {
		quietEvents = self.session and self.session.logQuiet == true or false,
		tool = self.tool,
		forceSettings = {},
	}
	for key, value in pairs(self.forceSettings or {}) do settings.forceSettings[key] = value end
	return settings
end

function App:reloadCustomPresetIds()
	local ids = {}
	for id in pairs(self.customPresets or {}) do ids[#ids + 1] = id end
	return ids
end

function App:saveCurrentAsPreset()
	local T, W, w = self.T, self.T.World, self.worldID
	local name = PresetStore.normalizeName(self.presetNameInput)
	local description = PresetStore.normalizeDescription(self.presetDescInput)
	if name == "" then self:addLog(I18n.t("Preset name cannot be empty"), UI.theme.yellow); return false end
	if #name > PresetStore.MAX_NAME then self:addLog(I18n.t("Preset name is too long"), UI.theme.yellow); return false end
	if #description > PresetStore.MAX_DESCRIPTION then self:addLog(I18n.t("Preset description is too long"), UI.theme.yellow); return false end
	local lower = name:lower()
	local builtinNames = {}
	for _, id in ipairs(self:getBuiltinPresetOrder()) do
		builtinNames[id:lower()] = true
		local translated = I18n.t(id)
		if translated and translated ~= "" then builtinNames[translated:lower()] = true end
		for _, language in ipairs(I18n.languages) do
			local catalog = I18n.strings[language.code]
			local label = catalog and catalog[id]
			if type(label) == "string" and label ~= "" then builtinNames[label:lower()] = true end
		end
	end
	if builtinNames[lower] then
		self:addLog(I18n.t("Preset name matches a built-in preset"), UI.theme.yellow)
		return false
	end
	local existingId = nil
	for id, record in pairs(self.customPresets or {}) do
		if record.name:lower() == lower then existingId = id break end
	end
	local flags = 31
	local ok, record = pcall(function()
		local namesData = {}
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			local out = {}
			for id, customName in pairs(self.names[kind] or {}) do out[tostring(id)] = customName end
			namesData[kind] = out
		end
		local userdataData = {}
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			local out = {}
			for id, source in pairs(self.userdataSources and self.userdataSources[kind] or {}) do out[tostring(id)] = source end
			userdataData[kind] = out
		end
		local scripts = {}
		for i, scriptName in ipairs(self.scriptMounts or {}) do scripts[i] = scriptName end
		return {
			version = PresetStore.VERSION,
			name = name,
			description = description,
			engine = self.engineName,
			worldFlags = flags,
			world = W.serialize(w, flags),
			material = T.Material.serialize(),
			shape = T.Shape.serialize(),
			layer = T.Layer.serialize(),
			layerMatrix = self:buildLayerStateData(),
			names = namesData,
			userdata = { version = 1, kinds = userdataData },
			scripts = scripts,
			camera = { x = self.camera.x, y = self.camera.y, zoom = self.camera.zoom },
			settings = self:collectPresetSettings(),
		}
	end)
	if not ok then self:addLog(I18n.t("Save preset failed: %s", tostring(record)), UI.theme.red); return false end
	local existingIds = {}
	local ids = self:reloadCustomPresetIds()
	for _, id in ipairs(ids) do existingIds[id] = true end
	local id = existingId or PresetStore.makeId(name, existingIds, builtinNames)
	record.id = id
	local valid, validErr = PresetStore.validate(record, id, builtinNames)
	if not valid then self:addLog(I18n.t("Save preset failed: %s", tostring(validErr)), UI.theme.red); return false end
	local saved, saveErr = PresetStore.save(Savedir.getRoot(), record)
	if not saved then self:addLog(I18n.t("Save preset failed: %s", tostring(saveErr)), UI.theme.red); return false end
	self.customPresets[id] = record
	self:rebuildPresetOrder()
	self.currentPreset = id
	self.presetNameInput = record.name
	self.presetDescInput = record.description or ""
	self:storeActiveSession()
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Saved preset '%s'", record.name), UI.theme.green)
	return true, id
end

function App:deleteCurrentCustomPreset()
	local id = self.currentPreset
	if not id or not (self.customPresets and self.customPresets[id]) then
		self:addLog(I18n.t("Only custom presets can be deleted"), UI.theme.yellow)
		return false
	end
	local record = self.customPresets[id]
	local ok, err = PresetStore.remove(Savedir.getRoot(), id)
	if not ok then self:addLog(I18n.t("Preset delete failed: %s", tostring(err)), UI.theme.red); return false end
	self.customPresets[id] = nil
	self:rebuildPresetOrder()
	self.currentPreset = nil
	self.presetNameInput = ""
	self.presetDescInput = ""
	self:storeActiveSession()
	self:refreshLists()
	self:refreshStats()
	self:addLog(I18n.t("Deleted preset '%s'", record.name), UI.theme.muted)
	return true
end

function App:applyCustomPreset(name)
	local record = self.customPresets and self.customPresets[name]
	if not record then return false end
	local T, W = self.T, self.T.World
	local flags = record.worldFlags or 31
	local validatedUserdata = {}
	local ok, err = pcall(function()
		-- Validate the snapshot against a fresh engine module before touching the live scene.
		local testT = Engine.load(self.engineName)
		local testW = testT.World
		testT.Material.reset(true)
		testT.Material.deserialize(record.material)
		testT.Shape.reset()
		testT.Shape.deserialize(record.shape)
		testT.Layer.reset()
		testT.Layer.deserialize(record.layer)
		local testWorldID = testW.create()
		local deserializeOK, deserializeErr = pcall(testW.deserialize, testWorldID, record.world, flags)
		if not deserializeOK then error(deserializeErr, 0) end
		testW.destroy(testWorldID)
		local kinds = type(record.userdata) == "table" and record.userdata.kinds or nil
		if type(kinds) == "table" then
			for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
				if type(kinds[kind]) == "table" then
					for key, source in pairs(kinds[kind]) do
						local id = tonumber(key)
						if not id then error("invalid userdata object ID", 0) end
						if type(source) ~= "string" then error("invalid userdata source", 0) end
						local value, loadErr = Scripts.loadUserdata(source)
						if not value then error(loadErr, 0) end
						validatedUserdata[#validatedUserdata + 1] = { kind = kind, id = id, source = source, value = value }
					end
				end
			end
		end
		for _, scriptName in ipairs(record.scripts or {}) do
			if not Scripts.exists(scriptName) then error("script '" .. tostring(scriptName) .. "' does not exist", 0) end
		end
	end)
	if not ok then
		self:addLog(I18n.t("Load preset '%s' failed: %s", tostring(name), tostring(err)), UI.theme.red)
		return false
	end
	-- Commit: replace active world, registries and metadata from the validated
	-- snapshot. Keep a rollback snapshot so an unexpected commit error cannot
	-- leave the active world half replaced.
	local snapshot = self:captureSceneSnapshot()
	local commitOk, commitErr = pcall(function()
	if self.ui then self.ui.activeField = nil end
	if self.worldID then self.sessionByWorldID[self.worldID] = nil end
	if self.worldID and W.exists(self.worldID) then W.destroy(self.worldID) end
	self.worldID = W.create()
	self.drag, self.pan, self.forceHold = nil, nil, nil
	self.objectFilter = "all"
	self:clearOverlaps()
	for k in pairs(self.eventCounts) do self.eventCounts[k] = 0 end
	for _, map in pairs(self.names) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.userdata or {}) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.userdataSources or {}) do for id in pairs(map) do map[id] = nil end end
	for _, map in pairs(self.objectLayers) do for id in pairs(map) do map[id] = nil end end
	if self.scriptMounts then for key in pairs(self.scriptMounts) do self.scriptMounts[key] = nil end end
	if self.scriptRuntimes then for key in pairs(self.scriptRuntimes) do self.scriptRuntimes[key] = nil end end
	self.currentPreset = name
	self.selection.kind, self.selection.id = nil, nil
	self.spawnCounter = 0
	self.leftScroll, self.rightScroll = 0, 0
	self.leftScrollMax, self.rightScrollMax = 0, 0
	self.searchText = ""
	T.Material.reset(true)
	T.Material.deserialize(record.material)
	T.Shape.reset()
	T.Shape.deserialize(record.shape)
	T.Layer.reset()
	T.Layer.deserialize(record.layer)
	Layers.syncNamesFromEngine(T)
	W.deserialize(self.worldID, record.world, flags)
	self:restoreLayerStateData(record.layerMatrix)
	local namesData = record.names or {}
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		local map = self.names[kind]
		for key in pairs(map) do map[key] = nil end
		if type(namesData[kind]) == "table" then
			for key, value in pairs(namesData[kind]) do
				local id = tonumber(key)
				if id and type(value) == "string" and #value > 0 then map[id] = value:sub(1, App.MAX_OBJECT_NAME) end
			end
		end
	end
	self.userdata = self.userdata or { body = {}, collider = {}, trigger = {}, joint = {} }
	self.userdataSources = self.userdataSources or { body = {}, collider = {}, trigger = {}, joint = {} }
	for _, entry in ipairs(validatedUserdata) do
		self.userdata[entry.kind][entry.id] = entry.value
		self.userdataSources[entry.kind][entry.id] = entry.source
	end
	local camera = record.camera or {}
	self.camera.x, self.camera.y, self.camera.zoom = tonumber(camera.x) or 0, tonumber(camera.y) or 4, tonumber(camera.zoom) or 42
	local settings = record.settings or {}
	if self.session then self.session.logQuiet = settings.quietEvents == true end
	if settings.tool and VALID_TOOLS[settings.tool] then self.tool = settings.tool end
	if type(settings.forceSettings) == "table" then
		for key, value in pairs(settings.forceSettings) do
			if App.TOOL_DEFAULTS[key] ~= nil and type(value) == "number" and value == value and value >= 0 and value <= 1000000 then self.forceSettings[key] = value end
		end
	end
	self.presetNameInput = record.name or ""
	self.presetDescInput = record.description or ""
	self:syncBoundaryInputs()
	self:refreshLists()
	self:refreshStats()
	end)
	if not commitOk then
		if snapshot then pcall(self.restoreSceneSnapshot, self, snapshot) end
		self:addLog(I18n.t("Load preset '%s' failed: %s", tostring(name), tostring(commitErr)), UI.theme.red)
		return false, commitErr
	end
	for _, scriptName in ipairs(record.scripts or {}) do
		local mounted = self:mountScript(scriptName)
		if not mounted then self:addLog(I18n.t("Warning: script '%s' could not be mounted", tostring(scriptName)), UI.theme.yellow) end
	end
	self:storeActiveSession()
	self:addLog(I18n.t("Loaded custom preset '%s'", record.name), UI.theme.accent)
	return true
end

-- Built-in scenes.
local Presets = {}
Presets.Stack = {
	name = "Stack",
	description = "Five boxes resting on a static floor.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		for i = 1, 5 do
			local box = app:makeBody(T.Body.Type.Dynamic, 0, 2 + (i - 1) * 2.0, 0)
			app:attachCollider(box, T.Shape.Type.Rectangle, { 2, 2 }, "Wood", 0, 0, 0, nil)
		end
	end,
}
Presets.Pyramid = {
	name = "Pyramid",
	description = "Fifteen boxes stacked into a five-row pyramid.",
	camera = { x = 0, y = 5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 2 }, "Stone", 0, 0, 0, "World")
		for row = 0, 4 do
			local count = 5 - row
			local size = 1.4
			local spacing = 1.45
			local startX = -((count - 1) * spacing) * 0.5
			for col = 0, count - 1 do
				local box = app:makeBody(T.Body.Type.Dynamic, startX + col * spacing, 1 + size * 0.5 + row * spacing, 0)
				app:attachCollider(box, T.Shape.Type.Rectangle, { size, size }, col % 2 == 0 and "Wood" or "Plastic", 0, 0, 0, nil)
			end
		end
	end,
}
Presets.Pile = {
	name = "Pile",
	description = "Mixed circles and boxes falling over ramps inside a boundary.",
	camera = { x = 0, y = 2, zoom = 34 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 8192, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -8, 12, 16 } },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, -7, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 2 }, "Stone", 0, 0, 0, "World")
		local ramp1 = app:makeBody(T.Body.Type.Static, -2, 1, 0.22)
		app:attachCollider(ramp1, T.Shape.Type.Rectangle, { 9, 0.8 }, "Stone", 0, 0, 0, "World")
		local ramp2 = app:makeBody(T.Body.Type.Static, 5, 3, -0.15)
		app:attachCollider(ramp2, T.Shape.Type.Rectangle, { 5, 0.8 }, "Stone", 0, 0, 0, "World")
		local circles = {
			{ -5, 10, 0.9, "Rubber" }, { -2.5, 12, 0.6, "Glass" }, { 0, 9, 0.75, "Rubber" },
			{ 2, 13, 0.55, "Ice" }, { 5, 10, 0.85, "Glass" }, { -6, 14, 0.65, "Plastic" },
		}
		for i = 1, #circles do
			local c = circles[i]
			local body = app:makeBody(T.Body.Type.Dynamic, c[1], c[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, c[3], c[4], 0, 0, 0, nil)
		end
		local boxes = {
			{ -3, 14, 1.6, 1.0, "Wood", 0.1 }, { 1, 16, 1.2, 1.2, "Plastic", -0.2 },
			{ 3.5, 15, 1.4, 0.9, "Wood", 0.3 }, { -1, 11, 1.0, 1.0, "Stone", 0.0 },
		}
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[6])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[4] }, b[5], 0, 0, 0, nil)
		end
	end,
}
Presets.Bounce = {
	name = "Bounce",
	description = "High-restitution balls and boxes bouncing inside walls.",
	camera = { x = 0, y = 7, zoom = 32 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -3, 12, 18 }, restitutionThreshold = 0.5 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 18, 2 }, "Stone", 0, 0, 0, "World")
		local leftWall = app:makeBody(T.Body.Type.Static, -9, 8, 0)
		app:attachCollider(leftWall, T.Shape.Type.Rectangle, { 1, 16 }, "Stone", 0, 0, 0, "World")
		local rightWall = app:makeBody(T.Body.Type.Static, 9, 8, 0)
		app:attachCollider(rightWall, T.Shape.Type.Rectangle, { 1, 16 }, "Stone", 0, 0, 0, "World")
		local balls = {
			{ -5, 6, 0.75 }, { -2, 9.5, 0.65 }, { 1, 12, 0.85 }, { 4.5, 7.5, 0.7 }, { 6.5, 13, 0.55 },
		}
		for i = 1, #balls do
			local b = balls[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, b[3], "Bouncy", 0, 0, 0, nil)
		end
		local boxes = { { -6, 12, 1.2, "Rubber", 0.2 }, { 3, 10, 1.3, "Bouncy", -0.1 }, { 0, 15, 1.1, "Rubber", 0.4 } }
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[5])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[3] }, b[4], 0, 0, 0, nil)
		end
	end,
}
Presets.Joints = {
	name = "Joints",
	description = "Distance, revolute motor, prismatic slider and weld joints.",
	camera = { x = 0, y = 4.8, zoom = 38 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		local ceiling = app:makeBody(T.Body.Type.Static, 0, 8.5, 0)
		app:attachCollider(ceiling, T.Shape.Type.Rectangle, { 16, 0.5 }, "Stone", 0, 0, 0, "World")
		local bob = app:makeBody(T.Body.Type.Dynamic, -5, 6.5, 0)
		app:attachCollider(bob, T.Shape.Type.Circle, 0.6, "Rubber", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Distance, nil, bob, { anchor1X = -5, anchor1Y = 8.25, anchor2X = -5, anchor2Y = 6.5, length = 1.75 })
		local wheel = app:makeBody(T.Body.Type.Dynamic, -1.5, 5.2, 0)
		app:attachCollider(wheel, T.Shape.Type.Rectangle, { 1.6, 0.45 }, "Wood", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Revolute, nil, wheel, { anchor1X = -1.5, anchor1Y = 5.2, anchor2X = -1.5, anchor2Y = 5.2, enableMotor = true, motorSpeed = 2, maxMotorTorque = 25 })
		local slider = app:makeBody(T.Body.Type.Dynamic, 2, 5.5, 0)
		app:attachCollider(slider, T.Shape.Type.Rectangle, { 0.9, 0.9 }, "Plastic", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Prismatic, nil, slider, { anchor1X = 2, anchor1Y = 5.5, anchor2X = 2, anchor2Y = 5.5, axisX = 1, axisY = 0, enableLimit = true, lowerTranslation = -2, upperTranslation = 2, enableMotor = true, motorSpeed = 0.8, maxMotorForce = 25 })
		local weldA = app:makeBody(T.Body.Type.Dynamic, 5.2, 6.5, 0)
		app:attachCollider(weldA, T.Shape.Type.Rectangle, { 1, 1 }, "Wood", 0, 0, 0, nil)
		local weldB = app:makeBody(T.Body.Type.Dynamic, 6.4, 6.5, 0)
		app:attachCollider(weldB, T.Shape.Type.Rectangle, { 1, 1 }, "Plastic", 0, 0, 0, nil)
		W.createJoint(w, T.Joint.Type.Weld, weldA, weldB, { anchor1X = 5.8, anchor1Y = 6.5, anchor2X = 5.8, anchor2Y = 6.5 })
	end,
}
Presets.Sensors = {
	name = "Sensors",
	description = "Triggers with layer masks detect falling Player and Enemy bodies.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		local floorCol = app:attachCollider(floor, T.Shape.Type.Rectangle, { 22, 2 }, "Stone", 0, 0, 0, "World")
		-- Trigger masks include only Player (bit 4) or Enemy (bit 8).
		local sensor = app:attachTrigger(floor, T.Shape.Type.Rectangle, { 12, 3 }, 0, 4.5, 0, "Sensor")
		W.setTriggerLayerMask(w, sensor, 4 + 8)
		local playerZone = app:attachTrigger(floor, T.Shape.Type.Rectangle, { 4, 2 }, -6, 3, 0, "Trigger")
		W.setTriggerLayerMask(w, playerZone, 4)
		local playerMask = 2 + 4
		local enemyMask = 2 + 8
		local function setMaskFor(id, mask)
			W.setColliderLayerMask(w, id, mask)
		end
		local box = app:makeBody(T.Body.Type.Dynamic, 0, 8, 0)
		local boxCol = app:attachCollider(box, T.Shape.Type.Rectangle, { 1.6, 1.6 }, "Wood", 0, 0, 0, "Player")
		setMaskFor(boxCol, playerMask)
		local circle = app:makeBody(T.Body.Type.Dynamic, 4, 10, 0)
		local circleCol = app:attachCollider(circle, T.Shape.Type.Circle, 0.8, "Rubber", 0, 0, 0, "Enemy")
		setMaskFor(circleCol, enemyMask)
		local box2 = app:makeBody(T.Body.Type.Dynamic, -6, 7, 0)
		local box2Col = app:attachCollider(box2, T.Shape.Type.Rectangle, { 1.2, 1.2 }, "Plastic", 0, 0, 0, "Player")
		setMaskFor(box2Col, playerMask)
		-- Layer field display uses exact layer masks; this collider shows World (bit 2).
		local _ = floorCol
	end,
}
Presets.CCD = {
	name = "CCD",
	description = "Fast projectiles: CCD enabled on the left, disabled on the right.",
	camera = { x = 0, y = 7.5, zoom = 32 },
	settings = { gravityX = 0, gravityY = 0, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, fixedStep = 1 / 60, maxSubSteps = 8, sleepingEnabled = false, boundary = { -12, -2, 12, 17 } },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 24, 0.5 }, "Stone", 0, 0, 0, "World")
		local divider = app:makeBody(T.Body.Type.Static, 0, 7, 0)
		app:attachCollider(divider, T.Shape.Type.Rectangle, { 0.3, 10 }, "Stone", 0, 0, 0, "World")
		local left = app:makeBody(T.Body.Type.Dynamic, -4, 14, 0)
		app:attachCollider(left, T.Shape.Type.Circle, 0.2, "Lead", 0, 0, 0, nil)
		W.setBodyCCD(w, left, true)
		W.setBodyVelocity(w, left, 0, -60)
		local right = app:makeBody(T.Body.Type.Dynamic, 4, 14, 0)
		app:attachCollider(right, T.Shape.Type.Circle, 0.2, "Lead", 0, 0, 0, nil)
		W.setBodyVelocity(w, right, 0, -60)
	end,
}
Presets.Grid = {
	name = "Grid",
	description = "A solid-cell grid platform with holes and falling shapes.",
	camera = { x = 0, y = 6.5, zoom = 38 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
	build = function(app)
		local T = app.T
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 36, 2 }, "Stone", 0, 0, 0, "World")
		local platform = app:makeBody(T.Body.Type.Static, 0, 5, 0)
		app:attachCollider(platform, T.Shape.Type.Grid, { width = 12, height = 6, rows = 3, cols = 6, cells = {
			true, true, false, true, true, false,
			true, false, false, true, false, true,
			true, true, true, true, true, true,
		} }, "Stone", 0, 0, 0, "World")
		local circles = {
			{ -4, 11, 0.5, "Rubber" }, { -1, 12.5, 0.4, "Wood" }, { 2, 11.5, 0.55, "Plastic" }, { 4, 13.5, 0.45, "Glass" },
		}
		for i = 1, #circles do
			local c = circles[i]
			local body = app:makeBody(T.Body.Type.Dynamic, c[1], c[2], 0)
			app:attachCollider(body, T.Shape.Type.Circle, c[3], c[4], 0, 0, 0, nil)
		end
		local boxes = {
			{ -3, 14.5, 1.0, 1.0, "Wood", 0.1 }, { 1, 15, 1.1, 1.1, "Stone", -0.2 }, { 3.5, 16, 0.8, 0.8, "Plastic", 0.25 },
		}
		for i = 1, #boxes do
			local b = boxes[i]
			local body = app:makeBody(T.Body.Type.Dynamic, b[1], b[2], b[6])
			app:attachCollider(body, T.Shape.Type.Rectangle, { b[3], b[4] }, b[5], 0, 0, 0, nil)
		end
	end,
}
Presets.Raycast = {
	name = "Raycast",
	description = "Raycast sensors: a kinematic probe sweeps rays across obstacles, a grid and a trigger.",
	camera = { x = 0, y = 5.5, zoom = 38 },
	mounts = { "ray_sensors" },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4, fixedStep = 1 / 60, maxSubSteps = 8, sleepingEnabled = true, boundary = { -14, -2, 14, 13 } },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local floor = app:makeBody(T.Body.Type.Static, 0, 0, 0)
		app:attachCollider(floor, T.Shape.Type.Rectangle, { 36, 2 }, "Stone", 0, 0, 0, "World")
		local pillar = app:makeBody(T.Body.Type.Static, -5, 3.6, 0)
		app:attachCollider(pillar, T.Shape.Type.Circle, 1.2, "Stone", 0, 0, 0, "World")
		local tilted = app:makeBody(T.Body.Type.Static, 0, 3.2, 0.22)
		app:attachCollider(tilted, T.Shape.Type.Rectangle, { 3.6, 1.3 }, "Stone", 0, 0, 0, "World")
		local grid = app:makeBody(T.Body.Type.Static, 6, 4.5, 0)
		app:attachCollider(grid, T.Shape.Type.Grid, { width = 5, height = 3, rows = 3, cols = 5, cells = {
			true, false, true, true, false,
			true, true, true, false, true,
			true, true, true, true, true,
		} }, "Stone", 0, 0, 0, "World")
		local probe = app:makeBody(T.Body.Type.Kinematic, -8, 7, 0)
		app:attachCollider(probe, T.Shape.Type.Circle, 0.35, "Rubber", 0, 0, 0, "Default")
		local target = app:makeBody(T.Body.Type.Dynamic, 9.5, 3, 0)
		app:attachCollider(target, T.Shape.Type.Circle, 0.5, "Bouncy", 0, 0, 0, "Default")
		local sensorBody = app:makeBody(T.Body.Type.Static, 8, 7.5, 0)
		app:attachTrigger(sensorBody, T.Shape.Type.Rectangle, { 3, 2.4 }, 0, 0, 0, "Trigger")
	end,
}
Presets.Performance = {
	name = "Performance",
	description = "240 dynamic circles and boxes rolling over a dense field of 10,000 static bodies.",
	camera = { x = 0, y = 6, zoom = 30 },
	settings = { gravityX = 0, gravityY = -9.81, gridSize = 2, maximumCells = 8192, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4, subSteps = 1, fixedStep = 1 / 60, maxSubSteps = 4, sleepingEnabled = true, quietEvents = true },
	build = function(app)
		local T, W, w = app.T, app.T.World, app.worldID
		local size = 0.48
		for row = 0, 99 do
			local y = -row * 0.5
			for col = 0, 99 do
				local x = (col - 49.5) * 0.5
				local body = app:makeBody(T.Body.Type.Static, x, y, 0)
				app:attachCollider(body, T.Shape.Type.Rectangle, { size, size }, "Stone", 0, 0, 0, "World")
			end
		end
		local circleMaterials = { "Rubber", "Glass", "Bouncy", "Wood" }
		for row = 0, 11 do
			for col = 0, 9 do
				local i = row * 10 + col + 1
				local x = -10 + col * 0.95
				local y = 2 + row * 0.9
				local radius = 0.3 + (row % 3) * 0.03
				local body = app:makeBody(T.Body.Type.Dynamic, x, y, 0)
				app:attachCollider(body, T.Shape.Type.Circle, radius, circleMaterials[(row + col) % #circleMaterials + 1], 0, 0, 0, nil)
				W.setBodyVelocity(w, body, ((i % 7) - 3) * 0.25, 0)
				W.setBodyAngularVelocity(w, body, ((i % 5) - 2) * 0.3)
			end
		end
		local boxMaterials = { "Wood", "Plastic", "Bouncy", "Stone" }
		for row = 0, 9 do
			for col = 0, 11 do
				local i = row * 12 + col + 1
				local x = 1 + col * 0.95
				local y = 2 + row * 0.95
				local boxSize = 0.55 + ((row + col) % 3) * 0.08
				local body = app:makeBody(T.Body.Type.Dynamic, x, y, ((i % 5) - 2) * 0.08)
				app:attachCollider(body, T.Shape.Type.Rectangle, { boxSize, boxSize }, boxMaterials[(row * 2 + col) % #boxMaterials + 1], 0, 0, 0, nil)
				W.setBodyVelocity(w, body, ((i % 5) - 2) * 0.2, 0)
				W.setBodyAngularVelocity(w, body, ((i % 7) - 3) * 0.2)
			end
		end
	end,
}
App.builtinPresetOrder = { "Stack", "Pyramid", "Pile", "Bounce", "Joints", "Sensors", "CCD", "Grid", "Raycast", "Performance" }
App.presetOrder = { "Stack", "Pyramid", "Pile", "Bounce", "Joints", "Sensors", "CCD", "Grid", "Raycast", "Performance" }
App.presets = Presets

return App
