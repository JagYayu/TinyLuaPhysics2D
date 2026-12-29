-- User script storage, sandboxed runtime and world API for the Physics Playground.
-- Scripts live in <save root>/scripts/<name>.lua; bundled samples live in
-- love-playground/scripts/. Scripts never receive TLP2D or the raw World tables:
-- they interact through the copied functions on env.world and env.draw.

local Savedir = require("savedir")
local Platform = require("platform")
local Json = require("json")

local Scripts = {}

Scripts.CALLBACK_NAMES = {
	"update", "render",
	"colliderBegin", "collider", "colliderEnd",
	"triggerBegin", "trigger", "triggerEnd",
}
Scripts.SCRIPT_BUDGET = 400000
Scripts.CALLBACK_BUDGET = 120000
Scripts.MAX_FILE_SIZE = 512 * 1024
Scripts.MAX_LOGS_PER_SECOND = 300

local function trim(text)
	return (tostring(text or ""):gsub("^%s+", ""):gsub("%s+$", ""))
end

local function copyLib(source)
	local out = {}
	if type(source) ~= "table" then return out end
	for k, v in pairs(source) do
		if type(k) == "string" then out[k] = v end
	end
	return out
end

local function copyList(list)
	local out = {}
	if type(list) == "table" then
		for i = 1, #list do out[i] = list[i] end
	end
	return out
end

local function copyShapeData(shape, data)
	if type(data) ~= "table" then return data end
	if shape == 3 then
		local verts = {}
		for i = 1, #data do verts[i] = { data[i][1], data[i][2] } end
		return verts
	end
	local out = {}
	for i = 1, #data do out[i] = data[i] end
	return out
end

function Scripts.isValidName(name)
	return type(name) == "string" and #name >= 1 and #name <= 48 and name:match("^[%w_%-]+$") ~= nil
end

function Scripts.fileName(name)
	return "scripts/" .. name .. ".lua"
end

local function listBundled()
	local out = {}
	if not (love and love.filesystem and love.filesystem.getDirectoryItems) then return out end
	local ok, items = pcall(love.filesystem.getDirectoryItems, "scripts")
	if not ok or type(items) ~= "table" then return out end
	for _, file in ipairs(items) do
		local name = file:match("^(.+)%.lua$")
		if name and Scripts.isValidName(name) then out[#out + 1] = name end
	end
	return out
end

local function listCustom(root)
	local out = {}
	if not root then return out end
	for _, file in ipairs(Savedir.listDir(root, "scripts")) do
		local name = file:match("^(.+)%.lua$")
		if name and Scripts.isValidName(name) then out[#out + 1] = name end
	end
	return out
end

function Scripts.list()
	local found = {}
	for _, name in ipairs(listBundled()) do
		found[name] = { name = name, source = "bundled" }
	end
	for _, name in ipairs(listCustom(Savedir.getRoot())) do
		found[name] = { name = name, source = "save" }
	end
	local out = {}
	for _, record in pairs(found) do out[#out + 1] = record end
	table.sort(out, function(a, b) return a.name < b.name end)
	return out
end

function Scripts.read(name)
	if not Scripts.isValidName(name) then return nil, "invalid script name" end
	local root = Savedir.getRoot()
	if root then
		local exists, probeErr = Savedir.exists(root, Scripts.fileName(name))
		if exists == nil then return nil, probeErr end
		if exists then return Savedir.read(root, Scripts.fileName(name), Scripts.MAX_FILE_SIZE) end
	end
	local ok, content, err = pcall(love.filesystem.read, "scripts/" .. name .. ".lua", Scripts.MAX_FILE_SIZE + 1)
	if ok and content then
		if #content > Scripts.MAX_FILE_SIZE then return nil, "script is too large" end
		return content
	end
	return nil, tostring(err or ("script '" .. name .. "' not found"))
end

function Scripts.exists(name)
	if not Scripts.isValidName(name) then return false end
	local root = Savedir.getRoot()
	if root and Savedir.exists(root, Scripts.fileName(name)) then return true end
	local ok, info = pcall(love.filesystem.getInfo, "scripts/" .. name .. ".lua")
	return ok and info ~= nil
end

function Scripts.isBundled(name)
	local root = Savedir.getRoot()
	if root and Savedir.exists(root, Scripts.fileName(name)) then return false end
	local ok, info = pcall(love.filesystem.getInfo, "scripts/" .. name .. ".lua")
	return ok and info ~= nil
end

function Scripts.save(name, source)
	if not Scripts.isValidName(name) then return nil, "script names may contain letters, digits, '_' and '-' (max 48)" end
	if type(source) ~= "string" then return nil, "source must be a string" end
	if #source > Scripts.MAX_FILE_SIZE then return nil, "script is too large" end
	return Savedir.write(Savedir.getRoot(), Scripts.fileName(name), source)
end

function Scripts.remove(name)
	if not Scripts.isValidName(name) then return nil, "invalid script name" end
	if Scripts.isBundled(name) then return nil, "bundled sample scripts can only be overridden, not deleted" end
	return Savedir.remove(Savedir.getRoot(), Scripts.fileName(name))
end

function Scripts.scriptsDirectory()
	local root = Savedir.getRoot()
	if not root then return nil end
	return Savedir.join(root, "scripts")
end

function Scripts.openDirectory(opts)
	opts = opts or {}
	local directory = Scripts.scriptsDirectory()
	if not directory then return false, "no save directory" end
	if not opts.dryRun then
		local created, createErr = Savedir.ensureDirectory(directory)
		if not created then return false, tostring(createErr or "cannot create scripts directory"), directory end
	end
	return Platform.openDirectory(directory, opts)
end

-- Runs a function with a per-call Lua instruction budget. Errors (including the
-- budget error) are returned; the hook is always cleared before returning.
local jitOff = nil
local okJit, jitModule = pcall(require, "jit")
if okJit and type(jitModule) == "table" and type(jitModule.off) == "function" then
	jitOff = jitModule.off
end

local BUDGET_ERROR = "script instruction budget exceeded"

local function isBudgetError(err)
	return type(err) == "string" and string.find(err, BUDGET_ERROR, 1, true) ~= nil
end

local function packValues(...)
	local values = { ... }
	values.n = select("#", ...)
	return values
end

local function safePcall(fn, ...)
	local values = packValues(pcall(fn, ...))
	if values[1] ~= true and isBudgetError(values[2]) then
		error(values[2], 0)
	end
	return (table.unpack or unpack)(values, 1, values.n)
end

local function safeXpcall(fn, handler, ...)
	local values = packValues(xpcall(fn, handler, ...))
	if values[1] ~= true and isBudgetError(values[2]) then
		error(values[2], 0)
	end
	return (table.unpack or unpack)(values, 1, values.n)
end

local function runBudget(fn, budget)
	local hook = function()
		error(BUDGET_ERROR, 0)
	end
	local oldHook, oldMask, oldCount
	local hasDebug = type(debug) == "table" and type(debug.sethook) == "function"
	if hasDebug then
		if type(debug.gethook) == "function" then
			oldHook, oldMask, oldCount = debug.gethook()
		end
		pcall(debug.sethook, hook, "", budget or Scripts.CALLBACK_BUDGET)
	end
	local ok, result = pcall(fn)
	if hasDebug then
		if oldHook then
			pcall(debug.sethook, oldHook, oldMask, oldCount)
		else
			pcall(debug.sethook)
		end
	end
	if not ok then return nil, tostring(result) end
	return true, result
end

local function newSandboxEnv()
	local env = {}
	local base = {
		assert = assert, error = error, ipairs = ipairs, next = next, pairs = pairs,
		pcall = safePcall, xpcall = safeXpcall, select = select, tonumber = tonumber, tostring = tostring,
		type = type, unpack = table.unpack or unpack,
		rawget = rawget, rawset = rawset, rawequal = rawequal,
	}
	for k, v in pairs(base) do env[k] = v end
	for _, libName in ipairs({ "math", "string", "table", "utf8", "bit" }) do
		local lib = rawget(_G, libName)
		if type(lib) == "table" then env[libName] = copyLib(lib) end
	end
	if type(env.string) == "table" and type(env.string.unpack) == "function" then
		env.unpack = env.string.unpack
	end
	env._G = env
	return env
end

local function parseColor(value)
	if type(value) == "string" then
		local hex = value:gsub("#", "")
		if #hex == 3 then hex = hex:sub(1, 1):rep(2) .. hex:sub(2, 2):rep(2) .. hex:sub(3, 3):rep(2) end
		if #hex == 6 and hex:match("^[0-9a-fA-F]+$") then
			return { tonumber(hex:sub(1, 2), 16) / 255, tonumber(hex:sub(3, 4), 16) / 255, tonumber(hex:sub(5, 6), 16) / 255, 1 }
		end
		return { 1, 1, 1, 1 }
	end
	if type(value) == "table" then
		return { tonumber(value[1]) or 1, tonumber(value[2]) or 1, tonumber(value[3]) or 1, tonumber(value[4]) or 1 }
	end
	return { 1, 1, 1, 1 }
end

local function makeDrawAPI(app, Render, UI)
	local draw = {}
	draw.color = parseColor
	local function screen(x, y)
		local sx, sy = Render.worldToScreen(app, x, y)
		return sx, sy
	end
	local function zoom()
		return app.camera.zoom * UI.scale
	end
	local function setColor(color)
		local c = parseColor(color)
		love.graphics.setColor(c[1], c[2], c[3], c[4])
	end
	function draw.line(x1, y1, x2, y2, color, width)
		local ax, ay = screen(x1, y1)
		local bx, by = screen(x2, y2)
		setColor(color)
		love.graphics.setLineWidth(math.max(1, (tonumber(width) or 0.03) * zoom()))
		love.graphics.line(ax, ay, bx, by)
	end
	function draw.circle(x, y, radius, color, filled)
		local sx, sy = screen(x, y)
		setColor(color)
		love.graphics.setLineWidth(math.max(1, 0.03 * zoom()))
		love.graphics.circle(filled and "fill" or "line", sx, sy, math.max(0.5, (tonumber(radius) or 0.5) * zoom()))
	end
	function draw.rect(x, y, w, h, color, filled, rotation)
		local sx, sy = screen(x, y)
		local z = zoom()
		setColor(color)
		love.graphics.setLineWidth(math.max(1, 0.03 * z))
		love.graphics.push()
		love.graphics.translate(sx, sy)
		if rotation and rotation ~= 0 then love.graphics.rotate(-rotation) end
		local pw, ph = w * z, h * z
		if filled then
			love.graphics.rectangle("fill", -pw * 0.5, -ph * 0.5, pw, ph)
		else
			love.graphics.rectangle("line", -pw * 0.5, -ph * 0.5, pw, ph)
		end
		love.graphics.pop()
	end
	function draw.polygon(points, color, filled)
		if type(points) ~= "table" or #points < 3 then return end
		local coords = {}
		local flat = type(points[1]) == "number"
		local count = flat and math.floor(#points / 2) or #points
		for i = 1, count do
			local px, py
			if flat then px, py = points[i * 2 - 1], points[i * 2] else
				local pt = points[i]
				if type(pt) ~= "table" then return end
				px, py = pt[1], pt[2]
			end
			local sx, sy = screen(px, py)
			coords[#coords + 1] = sx
			coords[#coords + 1] = sy
		end
		setColor(color)
		love.graphics.setLineWidth(math.max(1, 0.03 * zoom()))
		love.graphics.polygon(filled and "fill" or "line", coords)
	end
	local fontCache = {}
	function draw.text(text, x, y, size, color)
		local sx, sy = screen(x, y)
		local pxSize = math.max(8, math.min(96, math.floor((tonumber(size) or 0.4) * zoom())))
		if not fontCache[pxSize] then
			local ok, font = pcall(love.graphics.newFont, pxSize)
			fontCache[pxSize] = ok and font or false
		end
		if fontCache[pxSize] then
			local previous = love.graphics.getFont()
			love.graphics.setFont(fontCache[pxSize])
			setColor(color)
			love.graphics.print(tostring(text or ""), sx, sy)
			if previous then love.graphics.setFont(previous) end
		end
	end
	return draw
end

local function loadUserdata(source)
	if type(source) ~= "string" then return nil, "userdata source must be a string" end
	local clean = trim(source)
	if clean == "" then return nil end
	local rest = clean:sub(7)
	if clean:sub(1, 6) ~= "return" or rest:match("^[%w_]") then
		return nil, "userdata source must start with 'return'"
	end
	local env = newSandboxEnv()
	local chunk, err = load(clean, "@userdata.lua", "t", env)
	if not chunk then return nil, "load error: " .. tostring(err) end
	if jitOff then pcall(jitOff, chunk, true) end
	local ok, result = runBudget(function() return chunk() end, Scripts.CALLBACK_BUDGET)
	if not ok then return nil, tostring(result) end
	if type(result) ~= "table" then return nil, "userdata source must return a table" end
	local encodedOk, encoded = pcall(Json.encode, result, { indent = 2 })
	if not encodedOk then return nil, "userdata must contain JSON-compatible data: " .. tostring(encoded) end
	local decoded
	local decodeOk, decodeErr = pcall(function() decoded = Json.decode(encoded) end)
	if not decodeOk or type(decoded) ~= "table" then return nil, "userdata must return a table" end
	return decoded
end

Scripts.loadUserdata = loadUserdata

local function makeWorldAPI(app, session, runtime)
	local W = app.T.World
	local T = app.T
	local worldID = session.worldID
	local api = {}
	api.BodyType = { Static = T.Body.Type.Static, Kinematic = T.Body.Type.Kinematic, Dynamic = T.Body.Type.Dynamic }
	api.ShapeType = { None = T.Shape.Type.None, Circle = T.Shape.Type.Circle, Rectangle = T.Shape.Type.Rectangle, Polygon = T.Shape.Type.Polygon, Point = T.Shape.Type.Point, Line = T.Shape.Type.Line, Grid = T.Shape.Type.Grid }
	api.worldID = worldID
	local function check()
		T = app.T
		W = T.World
		if not W.exists(worldID) then error("world is no longer available", 0) end
	end
	local function copyShape(shape, data)
		if type(data) ~= "table" then return data end
		if shape == T.Shape.Type.Polygon then
			local out = {}
			for i = 1, #data do out[i] = { data[i][1], data[i][2] } end
			return out
		end
		if shape == T.Shape.Type.Grid then
			local cells = {}
			for i = 1, #data.cells do cells[i] = data.cells[i] end
			return { width = data.width, height = data.height, rows = data.rows, cols = data.cols, cells = cells }
		end
		local out = {}
		for i = 1, #data do out[i] = data[i] end
		return out
	end
	-- Read-only / call-only accessors. Every getter returns numbers or fresh copies;
	-- no engine module table or internal world data table is ever handed to scripts.
	function api.getBodyIDs() check(); local out = {}; for _, id in W.iterateBodyIDs(worldID) do out[#out + 1] = id end; return out end
	function api.hasBody(id) check(); return W.hasBody(worldID, id) end
	function api.getBodyType(id) check(); return W.getBodyType(worldID, id) end
	function api.getBodyTypeName(id) check(); local t = W.getBodyType(worldID, id); if t == T.Body.Type.Static then return "static" elseif t == T.Body.Type.Kinematic then return "kinematic" else return "dynamic" end end
	function api.getBodyPosition(id) check(); return W.getBodyPosition(worldID, id) end
	function api.setBodyPosition(id, x, y) check(); return W.setBodyPosition(worldID, id, x, y) end
	function api.getBodyRotation(id) check(); return W.getBodyRotation(worldID, id) end
	function api.setBodyRotation(id, r) check(); return W.setBodyRotation(worldID, id, r) end
	function api.getBodyVelocity(id) check(); return W.getBodyVelocity(worldID, id) end
	function api.setBodyVelocity(id, x, y) check(); return W.setBodyVelocity(worldID, id, x, y) end
	function api.getBodyAngularVelocity(id) check(); return W.getBodyAngularVelocity(worldID, id) end
	function api.setBodyAngularVelocity(id, av) check(); return W.setBodyAngularVelocity(worldID, id, av) end
	function api.getBodyAABB(id) check(); return W.getBodyAABB(worldID, id) end
	function api.getBodyMass(id) check(); local mass, inv = W.getBodyMass(worldID, id); return mass, inv end
	function api.getBodyAngularMass(id) check(); local mass, inv = W.getBodyAngularMass(worldID, id); return mass, inv end
	function api.isBodyAwake(id) check(); return W.isBodyAwake(worldID, id) end
	function api.wakeBody(id) check(); return W.wakeBody(worldID, id) end
	function api.sleepBody(id) check(); return W.sleepBody(worldID, id) end
	function api.getBodyCCD(id) check(); return W.getBodyCCD(worldID, id) end
	function api.setBodyCCD(id, enabled) check(); return W.setBodyCCD(worldID, id, enabled) end
	function api.applyForce(id, fx, fy) check(); return W.applyForce(worldID, id, fx, fy) end
	function api.applyTorque(id, torque) check(); return W.applyTorque(worldID, id, torque) end
	function api.applyForceAtPoint(id, fx, fy, px, py) check(); return W.applyForceAtPoint(worldID, id, fx, fy, px, py) end
	function api.applyImpulse(id, ix, iy) check(); return W.applyImpulse(worldID, id, ix, iy) end
	function api.applyAngularImpulse(id, ai) check(); return W.applyAngularImpulse(worldID, id, ai) end
	function api.applyImpulseAtPoint(id, ix, iy, px, py) check(); return W.applyImpulseAtPoint(worldID, id, ix, iy, px, py) end
	function api.clearBodyForces(id) check(); return W.clearBodyForces(worldID, id) end
	function api.getBodyForce(id) check(); return W.getBodyForce(worldID, id) end
	function api.getBodyTorque(id) check(); return W.getBodyTorque(worldID, id) end
	function api.getBodySleepTime(id) check(); return W.getBodySleepTime(worldID, id) end
	function api.getBodyLinearDrag(id) check(); return W.getBodyLinearDrag(worldID, id) end
	function api.getBodyAngularDrag(id) check(); return W.getBodyAngularDrag(worldID, id) end
	function api.getBodyColliderIDs(id) check(); return W.getBodyColliderIDs(worldID, id) end
	function api.getBodyTriggerIDs(id) check(); return W.getBodyTriggerIDs(worldID, id) end
	function api.getBodyJointIDs(id) check(); return W.getBodyJointIDs(worldID, id) end
	function api.getSleepingStayEvents() check(); return W.getSleepingStayEvents(worldID) end
	function api.setSleepingStayEvents(enabled) check(); return W.setSleepingStayEvents(worldID, enabled) end
	function api.getGravity() check(); return W.getGravity(worldID) end
	function api.setGravity(x, y) check(); return W.setGravity(worldID, x, y) end
	function api.getIterations() check(); return W.getVelocityIterations(worldID) end
	function api.setIterations(n) check(); return W.setVelocityIterations(worldID, n) end
	function api.getFixedStep() check(); return W.getFixedStep(worldID) end
	function api.getBoundary() check(); return W.getBoundary(worldID) end
	function api.setBoundary(a, b, c, d) check(); return W.setBoundary(worldID, a, b, c, d) end
	function api.getColliderIDs() check(); local out = {}; for _, id in W.iterateColliderIDs(worldID) do out[#out + 1] = id end; return out end
	function api.getColliderBody(id) check(); return W.getColliderBody(worldID, id) end
	function api.getColliderShape(id) check(); return W.getColliderShape(worldID, id) end
	function api.getColliderShapeData(id) check(); local shape = W.getColliderShape(worldID, id); return copyShape(shape, W.getColliderShapeData(worldID, id)) end
	function api.getColliderLocalPosition(id) check(); return W.getColliderLocalPosition(worldID, id) end
	function api.setColliderLocalPosition(id, x, y) check(); return W.setColliderLocalPosition(worldID, id, x, y) end
	function api.setColliderLocalRotation(id, r) check(); return W.setColliderLocalRotation(worldID, id, r) end
	function api.getColliderAABB(id) check(); return W.getColliderAABB(worldID, id) end
	function api.setColliderShapePoint(id) check(); return W.setColliderShapePoint(worldID, id) end
	function api.setColliderShapeLine(id, x1, y1, x2, y2) check(); return W.setColliderShapeLine(worldID, id, x1, y1, x2, y2) end
	function api.getColliderPoint(id) check(); return W.getColliderPoint(worldID, id) end
	function api.getColliderLineEndpoints(id) check(); return W.getColliderLineEndpoints(worldID, id) end
	function api.setColliderShapeGrid(id, width, height, rows, cols, cells) check(); return W.setColliderShapeGrid(worldID, id, width, height, rows, cols, cells) end
	function api.setColliderShapePredefinedGrid(id, width, height, predefGrid) check(); return W.setColliderShapePredefinedGrid(worldID, id, width, height, predefGrid) end
	function api.getColliderGrid(id) check(); local width, height, rows, cols, cells = W.getColliderGrid(worldID, id); if not width then return nil end; local copy = {}; for i = 1, #cells do copy[i] = cells[i] end; return width, height, rows, cols, copy end
	function api.getColliderVertices(id) check(); local out = {}; local verts = W.getColliderVertices(worldID, id); for i = 1, #verts do out[i] = { verts[i][1], verts[i][2] } end; return out end
	function api.getTriggerIDs() check(); local out = {}; for _, id in W.iterateTriggerIDs(worldID) do out[#out + 1] = id end; return out end
	function api.getTriggerBody(id) check(); return W.getTriggerBody(worldID, id) end
	function api.getTriggerShape(id) check(); return W.getTriggerShape(worldID, id) end
	function api.getTriggerShapeData(id) check(); local shape = W.getTriggerShape(worldID, id); return copyShape(shape, W.getTriggerShapeData(worldID, id)) end
	function api.getTriggerAABB(id) check(); return W.getTriggerAABB(worldID, id) end
	function api.setTriggerShapePoint(id) check(); return W.setTriggerShapePoint(worldID, id) end
	function api.setTriggerShapeLine(id, x1, y1, x2, y2) check(); return W.setTriggerShapeLine(worldID, id, x1, y1, x2, y2) end
	function api.getTriggerPoint(id) check(); return W.getTriggerPoint(worldID, id) end
	function api.getTriggerLineEndpoints(id) check(); return W.getTriggerLineEndpoints(worldID, id) end
	function api.setTriggerShapeGrid(id, width, height, rows, cols, cells) check(); return W.setTriggerShapeGrid(worldID, id, width, height, rows, cols, cells) end
	function api.setTriggerShapePredefinedGrid(id, width, height, predefGrid) check(); return W.setTriggerShapePredefinedGrid(worldID, id, width, height, predefGrid) end
	function api.getTriggerGrid(id) check(); local width, height, rows, cols, cells = W.getTriggerGrid(worldID, id); if not width then return nil end; local copy = {}; for i = 1, #cells do copy[i] = cells[i] end; return width, height, rows, cols, copy end
	function api.getContacts() check(); local out = {}; local contacts = W.getContacts(worldID); for i = 1, #contacts do local c = contacts[i]; local copy = {}; for k, v in pairs(c) do if k ~= "points" then copy[k] = v elseif type(v) == "table" then copy.points = {}; for j = 1, #v do local pt = v[j]; local pcopy = {}; for pk, pv in pairs(pt) do pcopy[pk] = pv end; copy.points[j] = pcopy end end end; out[i] = copy end; return out end
	local getters = { "getJointIDs", "getJointType", "getJointBodies", "getJointAnchor1", "getJointAnchor2" }
	function api.getJointIDs() check(); local out = {}; for _, id in W.iterateJointIDs(worldID) do out[#out + 1] = id end; return out end
	function api.getJointType(id) check(); return W.getJointType(worldID, id) end
	function api.getJointBodies(id) check(); return W.getJointBodies(worldID, id) end
	function api.getJointAnchor1(id) check(); return W.getJointAnchor1(worldID, id) end
	function api.getJointAnchor2(id) check(); return W.getJointAnchor2(worldID, id) end
	function api.testRay(x, y, dx, dy, dist, mask, cc, ct) check(); return W.testRay(worldID, x, y, dx, dy, dist, mask, cc, ct) end
	function api.castRay(x, y, dx, dy, dist, mask, cc, ct, results) check(); return W.castRay(worldID, x, y, dx, dy, dist, mask, cc, ct, results) end
	function api.castRayHits(x, y, dx, dy, dist, mask, cc, ct, results) check(); return W.castRayHits(worldID, x, y, dx, dy, dist, mask, cc, ct, results) end
	function api.castRayClosest(x, y, dx, dy, dist, mask, cc, ct) check(); return W.castRayClosest(worldID, x, y, dx, dy, dist, mask, cc, ct) end
	function api.castRayToPoint(x1, y1, x2, y2, mask, cc, ct) check(); return W.castRayToPoint(worldID, x1, y1, x2, y2, mask, cc, ct) end
	local function checkKind(kind)
		if kind ~= "body" and kind ~= "collider" and kind ~= "trigger" and kind ~= "joint" then
			error("unknown object kind: " .. tostring(kind), 0)
		end
	end
	function api.getName(kind, id)
		check()
		checkKind(kind)
		if app.getObjectName then return app:getObjectName(kind, id) end
		return nil
	end
	function api.getUserData(kind, id)
		check()
		checkKind(kind)
		if app.getObjectUserdata then return app:getObjectUserdata(kind, id) end
		return nil
	end
	for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
		local kindTitle = kind:sub(1, 1):upper() .. kind:sub(2)
		api["get" .. kindTitle .. "Name"] = function(id)
			check()
			if app.getObjectName then return app:getObjectName(kind, id) end
			return nil
		end
		api["get" .. kindTitle .. "UserData"] = function(id)
			check()
			if app.getObjectUserdata then return app:getObjectUserdata(kind, id) end
			return nil
		end
	end
	function api.log(...)
		-- Bound work before string conversion. All mounts in one session share
		-- the event log and its rate limit. Errors still go through the host.
		local now = app:now()
		if not session.scriptLogStart or now - session.scriptLogStart >= 1 or now < session.scriptLogStart then
			session.scriptLogStart, session.scriptLogCount = now, 0
		end
		if session.scriptLogCount >= Scripts.MAX_LOGS_PER_SECOND then
			runtime.droppedLogs = runtime.droppedLogs + 1
			return
		end
		session.scriptLogCount = session.scriptLogCount + 1
		local parts = {}
		for i = 1, select("#", ...) do parts[#parts + 1] = tostring(select(i, ...)) end
		app:addSessionLog(session, "[script:" .. runtime.name .. "] " .. table.concat(parts, " "), app and app.ui and app.ui.theme and app.ui.theme.text or nil)
	end
	return api, getters
end

local function makeEnv(app, session, runtime, drawAPI)
	local env = newSandboxEnv()
	env.print = function(...) end
	local api = makeWorldAPI(app, session, runtime)
	env.world = api
	env.draw = drawAPI
	env.log = api.log
	env.print = api.log
	return env
end

function Scripts.newRuntime(app, session, name, source)
	if not Scripts.isValidName(name) then return nil, "invalid script name" end
	if type(source) ~= "string" then return nil, "script source must be a string" end
	if #source > Scripts.MAX_FILE_SIZE then return nil, "script is too large" end
	local runtime = { name = name, worldID = session.worldID, droppedLogs = 0, callbacks = {}, disabled = false, lastError = nil, calls = 0, errors = 0 }
	local okRender, Render = pcall(require, "render")
	local okUI, UI = pcall(require, "ui")
	if not (okRender and okUI) then return nil, "render/UI modules unavailable" end
	local drawAPI = makeDrawAPI(app, Render, UI)
	local env = makeEnv(app, session, runtime, drawAPI)
	runtime.env = env
	local chunk, err = load(source, "@scripts/" .. name .. ".lua", "t", env)
	if not chunk then return nil, "load error: " .. tostring(err) end
	-- LuaJIT count hooks do not fire in compiled loops; run user code in the interpreter.
	if jitOff then pcall(jitOff, chunk, true) end
	local ok, result = runBudget(function() return chunk() end, Scripts.SCRIPT_BUDGET)
	if not ok then return nil, tostring(result) end
	local sourceCallbacks = env
	if type(result) == "table" then sourceCallbacks = result end
	for _, callbackName in ipairs(Scripts.CALLBACK_NAMES) do
		local fn = sourceCallbacks[callbackName]
		if type(fn) == "function" then
			if jitOff then pcall(jitOff, fn, true) end
			runtime.callbacks[callbackName] = fn
		end
	end
	local mountNow = 0
	if app.now then mountNow = app:now() end
	runtime.mountedAt = mountNow
	return runtime
end

function Scripts.dispatch(runtime, callbackName, ...)
	if not runtime or runtime.disabled then return true end
	local fn = runtime.callbacks[callbackName]
	if not fn then return true end
	runtime.calls = runtime.calls + 1
	local n = select("#", ...)
	local args = { ... }
	local unpackFn = table.unpack or unpack
	local ok, err = runBudget(function()
		return fn(unpackFn(args, 1, n))
	end, Scripts.CALLBACK_BUDGET)
	if not ok then
		runtime.disabled = true
		runtime.errors = runtime.errors + 1
		runtime.lastError = tostring(err)
		return false, runtime.lastError
	end
	return true
end

function Scripts.callbackNames(runtime)
	local names = {}
	for _, callbackName in ipairs(Scripts.CALLBACK_NAMES) do
		if runtime and runtime.callbacks[callbackName] then names[#names + 1] = callbackName end
	end
	return names
end

return Scripts
