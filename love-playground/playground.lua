-- TinyLuaPhysics2D Physics Playground: application state, presets, input and actions.
local Layout = require("layout")
local Render = require("render")
local UI = require("ui")
local Engine = require("engine")
local Panels = require("panels")

local App = {}
App.__index = App

local function clamp(v, lo, hi)
	if v < lo then return lo end
	if v > hi then return hi end
	return v
end

local function trim(s)
	return (tostring(s):gsub("^%s+", ""):gsub("%s+$", ""))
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

local function shapeLabel(T, shape)
	if shape == T.Shape.Type.Circle then return "Circle" end
	if shape == T.Shape.Type.Rectangle then return "Rectangle" end
	if shape == T.Shape.Type.Polygon then return "Polygon" end
	return "None"
end

local function bodyTypeLabel(T, bodyType)
	if bodyType == T.Body.Type.Static then return "Static" end
	if bodyType == T.Body.Type.Kinematic then return "Kinematic" end
	return "Dynamic"
end

function App.new(options)
	options = options or {}
	local self = setmetatable({}, App)
	self.engineName = options.engine or "standard"
	if self.engineName ~= "minified" then self.engineName = "standard" end
	self.T = Engine.load(self.engineName)
	self.ui = UI.new()
	self.camera = { x = 0, y = 4, zoom = 42 }
	self.debug = {
		grid = true, aabb = false, contacts = true, normals = false,
		featureIDs = false, triggers = true, sleep = true, ccd = false, velocities = false,
	}
	self.selection = { kind = nil, id = nil }
	self.tool = "move"
	self.running = true
	self.timeScale = 1
	self.eventLog = {}
	self.eventCounts = { colliderBegin = 0, collider = 0, colliderEnd = 0, triggerBegin = 0, trigger = 0, triggerEnd = 0 }
	self.overlaps = { collider = {}, trigger = {} }
	self.stats = { fps = 0, physicsMs = 0, lastSteps = 0, bodyCount = 0, colliderCount = 0, triggerCount = 0, contactCount = 0, awakeCount = 0 }
	self.rightTab = "inspector"
	self.leftScroll = 0
	self.rightScroll = 0
	self.leftScrollMax = 0
	self.rightScrollMax = 0
	self.saveFlags = { world = true, bodies = true, colliders = true, triggers = true }
	self.spawnCounter = 0
	self.currentPreset = "Stack"
	self.bodyList = {}
	self.colliderList = {}
	self.triggerList = {}
	self.boundaryInputs = { minX = "", minY = "", maxX = "", maxY = "" }
	self.drag = nil
	self.pan = nil
	self.worldID = nil
	self.lastPhysicsMs = 0
	self:setupRegistries()
	self:loadPreset("Stack")
	self:addLog("Playground ready. Space run/pause, S step, R reset, F frame view.", UI.theme.muted)
	return self
end

function App:setupRegistries()
	local T = self.T
	T.Material.reset()
	T.Shape.reset()
	T.Layer.reset()
	for _, name in ipairs({ "Default", "World", "Player", "Enemy", "Sensor", "Platform", "Trigger", "Debris" }) do
		T.Layer.register(name)
	end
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

function App:addLog(text, color)
	self.eventLog[#self.eventLog + 1] = { text = tostring(text), color = color or UI.theme.text }
	if #self.eventLog > 300 then table.remove(self.eventLog, 1) end
end

function App:installEvents()
	local T = self.T
	local app = self
	T.Event.colliderBegin = function(worldID, bodyID1, colliderID1, bodyID2, colliderID2)
		if worldID ~= app.worldID then return end
		app.eventCounts.colliderBegin = app.eventCounts.colliderBegin + 1
		app.overlaps.collider[tostring(colliderID1) .. ":" .. tostring(colliderID2)] = true
		app:addLog(string.format("colliderBegin C%d(B%d) <-> C%d(B%d)", colliderID1, bodyID1, colliderID2, bodyID2), UI.theme.green)
	end
	T.Event.collider = function(worldID)
		if worldID == app.worldID then app.eventCounts.collider = app.eventCounts.collider + 1 end
	end
	T.Event.colliderEnd = function(worldID, bodyID1, colliderID1, bodyID2, colliderID2)
		if worldID ~= app.worldID then return end
		app.eventCounts.colliderEnd = app.eventCounts.colliderEnd + 1
		app.overlaps.collider[tostring(colliderID1) .. ":" .. tostring(colliderID2)] = nil
		app:addLog(string.format("colliderEnd   C%d(B%d) <-> C%d(B%d)", colliderID1, bodyID1, colliderID2, bodyID2), UI.theme.muted)
	end
	T.Event.triggerBegin = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
		if worldID ~= app.worldID then return end
		app.eventCounts.triggerBegin = app.eventCounts.triggerBegin + 1
		app.overlaps.trigger[tostring(triggerID) .. ":" .. tostring(colliderID)] = { triggerID = triggerID, colliderID = colliderID, otherBodyID = otherBodyID }
		app:addLog(string.format("triggerBegin  T%d(B%d) <-> C%d(B%d)", triggerID, triggerBodyID, colliderID, otherBodyID), UI.theme.yellow)
	end
	T.Event.trigger = function(worldID)
		if worldID == app.worldID then app.eventCounts.trigger = app.eventCounts.trigger + 1 end
	end
	T.Event.triggerEnd = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
		if worldID ~= app.worldID then return end
		app.eventCounts.triggerEnd = app.eventCounts.triggerEnd + 1
		app.overlaps.trigger[tostring(triggerID) .. ":" .. tostring(colliderID)] = nil
		app:addLog(string.format("triggerEnd    T%d(B%d) <-> C%d(B%d)", triggerID, triggerBodyID, colliderID, otherBodyID), UI.theme.muted)
	end
end

function App:clearOverlaps()
	self.overlaps.collider = {}
	self.overlaps.trigger = {}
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
	if minX then
		self.boundaryInputs = { minX = tostring(minX), minY = tostring(minY), maxX = tostring(maxX), maxY = tostring(maxY) }
	else
		self.boundaryInputs = { minX = "", minY = "", maxX = "", maxY = "" }
	end
end

function App:loadPreset(name)
	local T = self.T
	local W = T.World
	if self.worldID and W.exists(self.worldID) then W.destroy(self.worldID) end
	self.worldID = W.create()
	self.drag, self.pan = nil, nil
	self:clearOverlaps()
	for k in pairs(self.eventCounts) do self.eventCounts[k] = 0 end
	self:installEvents()
	local preset = self.presets[name] or self.presets[self.presetOrder[1]]
	self.currentPreset = preset.name
	self.selection.kind, self.selection.id = nil, nil
	self.spawnCounter = 0
	self.leftScroll, self.rightScroll = 0, 0
	self:applySettings(preset.settings or {})
	preset.build(self)
	self.camera = { x = preset.camera.x, y = preset.camera.y, zoom = preset.camera.zoom }
	if preset.debug then
		for key, value in pairs(preset.debug) do self.debug[key] = value end
	end
	self:syncBoundaryInputs()
	self:refreshLists()
	self:refreshStats()
	self:addLog("Loaded preset '" .. preset.name .. "': " .. preset.description, UI.theme.accent)
end

function App:setEngine(name)
	if name ~= "standard" and name ~= "minified" then
		self:addLog("Unknown engine build '" .. tostring(name) .. "'", UI.theme.red)
		return false
	end
	if name == self.engineName then return true end
	local ok, newT = pcall(Engine.load, name)
	if not ok then
		self:addLog("Failed to load engine: " .. tostring(newT), UI.theme.red)
		return false
	end
	local previousPreset = self.currentPreset
	self.T = newT
	self.engineName = name
	self:setupRegistries()
	self:loadPreset(self.presets[previousPreset] and previousPreset or "Stack")
	self:addLog("Switched engine build to " .. name, UI.theme.accent)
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
	end
	if materialName then W.setColliderMaterial(w, id, materialName) end
	if layerName then W.setColliderLayer(w, id, layerName) end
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
	end
	if layerName then W.setTriggerLayer(w, id, layerName) end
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
	local bodies, colliders, triggers = {}, {}, {}
	if w and W.exists(w) then
		for _, id in W.iterateBodyIDs(w) do bodies[#bodies + 1] = id end
		for _, id in W.iterateColliderIDs(w) do colliders[#colliders + 1] = id end
		for _, id in W.iterateTriggerIDs(w) do triggers[#triggers + 1] = id end
	end
	self.bodyList, self.colliderList, self.triggerList = bodies, colliders, triggers
	local kind, id = self.selection.kind, self.selection.id
	if kind == "body" and not W.hasBody(w, id) then self.selection.kind, self.selection.id = nil, nil end
	if kind == "collider" and not W.containsCollider(w, id) then self.selection.kind, self.selection.id = nil, nil end
	if kind == "trigger" and not W.containsTrigger(w, id) then self.selection.kind, self.selection.id = nil, nil end
	self:purgeOverlaps()
end

function App:refreshStats()
	local T, W, w = self.T, self.T.World, self.worldID
	local stats = self.stats
	stats.bodyCount = #self.bodyList
	stats.colliderCount = #self.colliderList
	stats.triggerCount = #self.triggerList
	stats.fps = love.timer.getFPS()
	stats.physicsMs = self.lastPhysicsMs or 0
	if w and W.exists(w) then
		stats.contactCount = W.getContactCount(w)
		local awake = 0
		for _, id in ipairs(self.bodyList) do
			if W.isBodyAwake(w, id) then awake = awake + 1 end
		end
		stats.awakeCount = awake
	else
		stats.contactCount = 0
		stats.awakeCount = 0
	end
end

function App:update(dt)
	dt = dt or 0
	if dt < 0 then dt = 0 end
	if dt > 0.1 then dt = 0.1 end
	local W, w = self.T.World, self.worldID
	if not w or not W.exists(w) then return end
	local steps = 0
	if self.running and dt > 0 then
		local t0 = os.clock()
		steps = W.tick(w, dt * self.timeScale) or 0
		self.lastPhysicsMs = (os.clock() - t0) * 1000
	else
		self.lastPhysicsMs = 0
	end
	self.stats.lastSteps = steps
	self:refreshLists()
	self:refreshStats()
end

function App:stepOnce()
	local W, w = self.T.World, self.worldID
	if not w or not W.exists(w) then return 0 end
	local fixed = W.getFixedStep(w)
	local dt = fixed or (1 / 60)
	local t0 = os.clock()
	local ok, err = pcall(W.step, w, dt)
	self.lastPhysicsMs = (os.clock() - t0) * 1000
	if not ok then
		self:addLog("Step failed: " .. tostring(err), UI.theme.red)
		return 0
	end
	self.stats.lastSteps = 1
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

function App:select(kind, id)
	if self.ui and self.ui.activeField then self.ui:commitField() end
	self.selection.kind, self.selection.id = kind, id
	if kind then
		self.rightTab = "inspector"
		self.rightScroll = 0
	end
	self.drag = nil
end

function App:setTool(tool)
	self.tool = tool == "rotate" and "rotate" or "move"
	self:addLog("Tool: " .. self.tool, UI.theme.muted)
end

function App:toggleRunning()
	self.running = not self.running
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
	self:addLog("Time scale: " .. tostring(nextScale) .. "x", UI.theme.muted)
end

function App:toggleDebug(key)
	self.debug[key] = not self.debug[key]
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
		end
		return false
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
	if self.debug.triggers then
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
	if not ok then self:addLog("Create body failed: " .. tostring(bodyID), UI.theme.red); return nil end
	local colId = self:attachCollider(bodyID, T.Shape.Type.Rectangle, { 1.5, 1.1 }, nil, 0, 0, 0, nil)
	self:select("body", bodyID)
	self:refreshLists()
	self:refreshStats()
	self:addLog(string.format("Created %s body #%d with collider #%d", bodyTypeLabel(T, bodyType), bodyID, colId), UI.theme.accent)
	return bodyID
end

function App:createCollider()
	local T, W, w = self.T, self.T.World, self.worldID
	local ok, id = pcall(W.createCollider, w)
	if not ok then self:addLog("Create collider failed: " .. tostring(id), UI.theme.red); return nil end
	self:select("collider", id)
	self:refreshLists()
	self:refreshStats()
	self:addLog("Created collider #" .. id .. " (unbound; set Body in Inspector)", UI.theme.accent)
	return id
end

function App:createTrigger()
	local T, W, w = self.T, self.T.World, self.worldID
	local ok, id = pcall(W.createTrigger, w)
	if not ok then self:addLog("Create trigger failed: " .. tostring(id), UI.theme.red); return nil end
	self:select("trigger", id)
	self:refreshLists()
	self:refreshStats()
	self:addLog("Created trigger #" .. id .. " (unbound; set Body in Inspector)", UI.theme.accent)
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
	if not bodyID then self:addLog("Select a body (or a bound collider/trigger) first", UI.theme.yellow); return nil end
	local T = self.T
	local ok, colId = pcall(self.attachCollider, self, bodyID, T.Shape.Type.Rectangle, { 1.4, 1.2 }, nil, 0, 0, 0, nil)
	if not ok then self:addLog("Add collider failed: " .. tostring(colId), UI.theme.red); return nil end
	self:select("collider", colId)
	self:refreshLists()
	self:refreshStats()
	self:addLog(string.format("Added collider #%d to body #%d", colId, bodyID), UI.theme.accent)
	return colId
end

function App:addTriggerToSelectedBody()
	local bodyID = self:selectedBodyID()
	if not bodyID then self:addLog("Select a body (or a bound collider/trigger) first", UI.theme.yellow); return nil end
	local T = self.T
	local ok, trigId = pcall(self.attachTrigger, self, bodyID, T.Shape.Type.Rectangle, { 2.2, 2.2 }, 0, 0, 0, nil)
	if not ok then self:addLog("Add trigger failed: " .. tostring(trigId), UI.theme.red); return nil end
	self:select("trigger", trigId)
	self:refreshLists()
	self:refreshStats()
	self:addLog(string.format("Added trigger #%d to body #%d", trigId, bodyID), UI.theme.accent)
	return trigId
end

function App:deleteSelection()
	local T, W, w = self.T, self.T.World, self.worldID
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
	else
		triggerSet[id] = true
		ok, err = pcall(W.destroyTrigger, w, id)
	end
	if not ok then self:addLog("Delete failed: " .. tostring(err), UI.theme.red); return false end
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
	local ok, err
	if shapeName == "none" then
		ok, err = pcall(setShape, w, id, T.Shape.Type.None, 0)
	elseif shapeName == "circle" then
		ok, err = pcall(setCircle, w, id, 0.5)
	elseif shapeName == "rectangle" then
		ok, err = pcall(setRect, w, id, 1.5, 1)
	elseif shapeName == "polygon" then
		ok, err = pcall(setPoly, w, id, { { -1, -1 }, { 1, -1 }, { 0, 1 } })
	else
		local polygonsOk, vertices = pcall(T.Shape.getPredefinedPolygonVertices, shapeName)
		if not polygonsOk then self:addLog("Shape failed: " .. tostring(vertices), UI.theme.red); return false end
		ok, err = pcall(setPoly, w, id, vertices)
	end
	if not ok then self:addLog("Shape change failed: " .. tostring(err), UI.theme.red); return false end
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
			if cleaned == "" then
				if isCollider then ok, err = pcall(W.setColliderLayerMask, w, id, 4294967295) else ok, err = pcall(W.setTriggerLayerMask, w, id, 4294967295) end
			else
				local ref = cleaned
				if cleaned:match("^%d+$") then ref = tonumber(cleaned) end
				if isCollider then ok, err = pcall(W.setColliderLayer, w, id, ref) else ok, err = pcall(W.setTriggerLayer, w, id, ref) end
			end
		elseif field == "mask" then
			local v = parseIntegerText(text)
			if v == nil then ok, err = false, "integer layer mask expected"
			elseif isCollider then ok, err = pcall(W.setColliderLayerMask, w, id, v)
			else ok, err = pcall(W.setTriggerLayerMask, w, id, v) end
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
			self:addLog("Boundary update failed: " .. tostring(err), UI.theme.red)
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
		self:addLog("Boundary update failed: " .. tostring(err), UI.theme.red)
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
	if not ok then self:addLog("Fixed step update failed: " .. tostring(err), UI.theme.red) end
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
	if not ok then self:addLog("Broadphase update failed: " .. tostring(err), UI.theme.red) else self:addLog("Broadphase: " .. nextMode, UI.theme.muted) end
end

function App:clearBoundary()
	local W, w = self.T.World, self.worldID
	local ok, err = pcall(W.setBoundary, w)
	if not ok then self:addLog("Clear boundary failed: " .. tostring(err), UI.theme.red) else self:syncBoundaryInputs(); self:addLog("Boundary cleared", UI.theme.muted) end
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
	if not ok then self:addLog("Layer mask update failed: " .. tostring(err), UI.theme.red); return false end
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
	return flags
end

function App:slotFile(slot, extension)
	return "playground_slot_" .. tostring(slot) .. extension
end

function App:hasSlot(slot)
	return love.filesystem.getInfo(self:slotFile(slot, ".world")) ~= nil
end

function App:saveSlot(slot)
	local T, W = self.T, self.T.World
	local flags = self:getSaveFlags()
	if flags == 0 then self:addLog("Save failed: select at least one WorldFlags section", UI.theme.red); return false end
	local ok, err = pcall(function()
		local worldBuffer = W.serialize(self.worldID, flags)
		local materialBuffer = T.Material.serialize()
		local shapeBuffer = T.Shape.serialize()
		local layerBuffer = T.Layer.serialize()
		local metaBuffer = "version=1\nengine=" .. self.engineName .. "\nscene=" .. tostring(self.currentPreset) .. "\nflags=" .. tostring(flags) .. "\n"
		local files = {
			{ ".world", worldBuffer }, { ".material", materialBuffer }, { ".shape", shapeBuffer },
			{ ".layer", layerBuffer }, { ".meta", metaBuffer },
		}
		for i = 1, #files do
			local name = self:slotFile(slot, files[i][1])
			local written, message = love.filesystem.write(name, files[i][2])
			if not written then error("failed to write " .. name .. ": " .. tostring(message), 0) end
		end
	end)
	if not ok then self:addLog("Save slot " .. slot .. " failed: " .. tostring(err), UI.theme.red); return false end
	self:addLog("Saved slot " .. slot .. " (flags=" .. flags .. ")", UI.theme.green)
	return true
end

function App:loadSlot(slot)
	local T, W, w = self.T, self.T.World, self.worldID
	if not self:hasSlot(slot) then self:addLog("Load failed: slot " .. slot .. " is empty", UI.theme.yellow); return false end
	local flags = self:getSaveFlags()
	if flags == 0 then self:addLog("Load failed: select at least one WorldFlags section", UI.theme.red); return false end
	local ok, err = pcall(function()
		local worldBuffer, er = love.filesystem.read(self:slotFile(slot, ".world"))
		if not worldBuffer then error("cannot read world: " .. tostring(er), 0) end
		local materialBuffer, em = love.filesystem.read(self:slotFile(slot, ".material"))
		if not materialBuffer then error("cannot read materials: " .. tostring(em), 0) end
		local shapeBuffer, es = love.filesystem.read(self:slotFile(slot, ".shape"))
		if not shapeBuffer then error("cannot read shapes: " .. tostring(es), 0) end
		local layerBuffer, el = love.filesystem.read(self:slotFile(slot, ".layer"))
		if not layerBuffer then error("cannot read layers: " .. tostring(el), 0) end
		T.Material.reset(true)
		T.Material.deserialize(materialBuffer)
		T.Shape.reset()
		T.Shape.deserialize(shapeBuffer)
		T.Layer.reset()
		T.Layer.deserialize(layerBuffer)
		W.deserialize(w, worldBuffer, flags)
	end)
	if not ok then self:addLog("Load slot " .. slot .. " failed: " .. tostring(err), UI.theme.red); return false end
	self:clearOverlaps()
	for k in pairs(self.eventCounts) do self.eventCounts[k] = 0 end
	self.selection.kind, self.selection.id = nil, nil
	self.drag, self.pan = nil, nil
	self:syncBoundaryInputs()
	self:refreshLists()
	if self.ui then self.ui:beginFrame() end
	self:refreshStats()
	self:addLog("Loaded slot " .. slot .. " (flags=" .. flags .. ")", UI.theme.green)
	return true
end

function App:mousepressed(x, y, button)
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	local hit = self.ui:hitAt(x, y)
	if self.ui.activeField and hit and not hit.isField then
		self.ui:commitField()
	elseif self.ui.activeField and not hit and button == 1 then
		self.ui:commitField()
	end
	if hit then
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
			self:select(kind, id)
			local T, W, w = self.T, self.T.World, self.worldID
			local bodyID = kind == "collider" and W.getColliderBody(w, id) or W.getTriggerBody(w, id)
			if bodyID then
				local bx, by = W.getBodyPosition(w, bodyID)
				self.drag = {
					mode = self.tool, bodyID = bodyID,
					startMouseX = wx, startMouseY = wy,
					startX = bx, startY = by,
					startRotation = W.getBodyRotation(w, bodyID),
					startAngle = math.atan2(wy - by, wx - bx),
				}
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
			pcall(W.setBodyRotation, w, bodyID, rotation)
		else
			local nx = self.drag.startX + (wx - self.drag.startMouseX)
			local ny = self.drag.startY + (wy - self.drag.startMouseY)
			if love.keyboard.isDown("lshift", "rshift") then
				nx = math.floor(nx * 4 + 0.5) / 4
				ny = math.floor(ny * 4 + 0.5) / 4
			end
			pcall(W.setBodyPosition, w, bodyID, nx, ny)
		end
	elseif self.pan then
		local zoom = self.camera.zoom * UI.scale
		self.camera.x = self.pan.camX - (x - self.pan.startX) / zoom
		self.camera.y = self.pan.camY + (y - self.pan.startY) / zoom
	end
end

function App:mousereleased(x, y, button)
	if button == 1 then self.drag = nil elseif button == 2 or button == 3 then self.pan = nil end
end

function App:wheelmoved(wx, wy)
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	local mx, my = love.mouse.getPosition()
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
	if self.ui and self.ui:keypressed(key) then return true end
	if key == "space" then self:toggleRunning(); return true
	elseif key == "s" then self:stepOnce(); return true
	elseif key == "r" then self:loadPreset(self.currentPreset); return true
	elseif key == "delete" or key == "backspace" then self:deleteSelection(); return true
	elseif key == "m" then self:setTool("move"); return true
	elseif key == "e" or key == "t" then self:setTool("rotate"); return true
	elseif key == "f" then self:frameAll(); return true
	elseif key == "g" then self:addLog("Grid " .. (self.debug.grid and "off" or "on"), UI.theme.muted); self.debug.grid = not self.debug.grid; return true
	elseif key == "escape" then self:select(nil, nil); return true
	end
	return false
end

function App:textinput(text)
	if self.ui then self.ui:textinput(text) end
end

function App:draw()
	local width, height = love.graphics.getDimensions()
	local layout = Layout.compute(width, height)
	self.layout = layout
	self.ui:beginFrame()
	Render.drawViewport(self)
	Panels.draw(self, layout)
end

-- Built-in scenes.
local Presets = {}
Presets.Stack = {
	name = "Stack",
	description = "Five boxes resting on a static floor.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -10, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, positionIterations = 4 },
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
	settings = { gravityX = 0, gravityY = -10, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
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
	settings = { gravityX = 0, gravityY = -10, gridSize = 2, maximumCells = 8192, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -8, 12, 16 } },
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
	settings = { gravityX = 0, gravityY = -10, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8, boundary = { -12, -3, 12, 18 }, restitutionThreshold = 0.5 },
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
Presets.Sensors = {
	name = "Sensors",
	description = "Triggers with layer masks detect falling Player and Enemy bodies.",
	camera = { x = 0, y = 5.5, zoom = 42 },
	settings = { gravityX = 0, gravityY = -10, gridSize = 2, maximumCells = 4096, broadphase = "hybrid", velocityIterations = 8 },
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
	debug = { ccd = true, velocities = true },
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
App.presetOrder = { "Stack", "Pyramid", "Pile", "Bounce", "Sensors", "CCD" }
App.presets = Presets

return App
