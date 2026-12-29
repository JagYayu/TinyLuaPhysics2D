-- Headless smoke check: lovec.exe love-playground --smoke [--engine=minified]
local Engine = require("engine")

local Smoke = {}

local function traceback(err)
	if debug and debug.traceback then return debug.traceback(tostring(err), 2) end
	return tostring(err)
end

local function writeLog(name, text)
	local lines = {}
	for line in (text .. "\n"):gmatch("([^\n]*)\n") do lines[#lines + 1] = line end
	for i = 1, math.min(12, #lines) do print(lines[i]) end
	if #lines > 12 then print("... (" .. #lines .. " lines total)") end
	pcall(love.filesystem.write, name, text .. "\n")
	if io and io.open then
		local okSource, source = pcall(love.filesystem.getSource)
		if okSource and type(source) == "string" and source:sub(-1) ~= ".love" then
			pcall(function()
				local f = io.open(source .. "/" .. name, "w")
				if f then f:write(text .. "\n"); f:close() end
			end)
		end
	end
end

function Smoke.run(options)
	options = options or {}
	local engineName = options.engine or "standard"
	local checks = 0
	local notes = {}
	local function check(condition, message)
		checks = checks + 1
		if not condition then error("smoke check failed: " .. tostring(message), 2) end
	end
	local function near(a, b, eps, message)
		check(type(a) == "number" and math.abs(a - b) <= (eps or 1e-6), (message or "value") .. " (expected " .. tostring(b) .. ", got " .. tostring(a) .. ")")
	end
	local ok, err = xpcall(function()
		local T = Engine.load(engineName)
		check(type(T) == "table", "engine table")
		check(type(T.version) == "string" and #T.version > 0, "engine version")
		for _, module in ipairs({ "World", "Body", "Collider", "Trigger", "Collision", "Material", "Shape", "Layer", "Event", "Serializer", "DynAABBTree", "SpatialHashMap", "Utils", "Vector" }) do
			check(type(T[module]) == "table", "module " .. module)
		end
		check(T.Object == true, "OO wrappers available")
		check(type(T.Event.colliderBegin) == "function", "event callbacks")
		check(T.Serializer.WorldFlags ~= nil and T.Serializer.WorldFlags.World == 1, "WorldFlags")
		local Material, Shape, Layer, World, ShapeType = T.Material, T.Shape, T.Layer, T.World, T.Shape.Type

		-- Registry serialize / merge / default rules.
		Material.reset()
		check(Material.count() == 8, "default materials")
		Material.register("SmokeMat", 2.2, 0.3, 0.6, 0.5, Material.FrictionCombine.Multiply, 0.1, 0.05)
		Material.setDefaultMaterial("SmokeMat")
		local matSnapshot = Material.serialize()
		Material.reset(true)
		check(Material.count() == 0 and Material.getDefaultMaterial() == nil, "materialless reset")
		check(T.Collider.DefaultMaterial == 0, "collider default material reset")
		Material.deserialize(matSnapshot)
		check(Material.count() == 9, "material merge count")
		check(Material.getDefaultMaterial().name == "SmokeMat", "material default adopted when empty")
		check(T.Collider.DefaultMaterial == Material.getID("SmokeMat"), "collider default material synced")

		Shape.reset()
		local tri = { { -1, -1 }, { 1, -1 }, { 0, 1 } }
		Shape.predefinePolygon("SmokeTri", tri)
		Shape.predefinePolygon("SmokeQuad", { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } })
		local shapeSnapshot = Shape.serialize()
		Shape.reset()
		Shape.deserialize(shapeSnapshot)
		local triRestored = Shape.getPredefinedPolygonVertices("SmokeTri")
		check(#triRestored == 3 and triRestored[2][1] == tri[2][1], "shape merge")
		check(Shape.predefinePolygon("SmokeNext", tri) == 3, "shape id preserved")

		Layer.reset()
		Layer.register("SmokeA")
		Layer.register("SmokeB")
		local layerSnapshot = Layer.serialize()
		Layer.reset()
		Layer.deserialize(layerSnapshot)
		check(Layer.getCount() == 2 and Layer.getNames()[2] == "SmokeB", "layer merge")

		-- World simulation, events, contacts, sleep, trigger overlaps.
		local w = World.create()
		World.setGravity(w, 0, -10)
		World.setGridSize(w, 2)
		World.setSpatialHashMapMaximumCells(w, 4096)
		World.setBroadphase(w, "hybrid")
		World.setSleepSettings(w, 0.05, 0.05, 0.15)
		local floor = World.createStaticBody(w)
		World.setBodyPosition(w, floor, 0, 0)
		local floorCol = World.createCollider(w)
		World.setColliderBody(w, floorCol, floor, 0, 0, 0)
		World.setColliderShapeRectangle(w, floorCol, 20, 2)
		World.setColliderMaterial(w, floorCol, "Wood")
		local box = World.createDynamicBody(w)
		World.setBodyPosition(w, box, 0, 2)
		local boxCol = World.createCollider(w)
		World.setColliderBody(w, boxCol, box, 0, 0, 0)
		World.setColliderShapeRectangle(w, boxCol, 2, 2)
		World.setColliderMaterial(w, boxCol, "Wood")
		local ball = World.createDynamicBody(w)
		World.setBodyPosition(w, ball, 4, 6)
		local ballCol = World.createCollider(w)
		World.setColliderBody(w, ballCol, ball, 0, 0, 0)
		World.setColliderShapeCircle(w, ballCol, 0.8)
		World.setColliderMaterial(w, ballCol, "SmokeMat")
		local trigger = World.createTrigger(w)
		World.setTriggerBody(w, trigger, floor, 0, 2, 0)
		World.setTriggerShapeRectangle(w, trigger, 8, 5)
		local events = { colliderBegin = 0, colliderStay = 0, colliderEnd = 0, triggerBegin = 0, triggerStay = 0, triggerEnd = 0 }
		T.Event.colliderBegin = function(worldID, b1, c1, b2, c2) if worldID == w then events.colliderBegin = events.colliderBegin + 1 end end
		T.Event.collider = function(worldID) if worldID == w then events.colliderStay = events.colliderStay + 1 end end
		T.Event.colliderEnd = function(worldID) if worldID == w then events.colliderEnd = events.colliderEnd + 1 end end
		T.Event.triggerBegin = function(worldID) if worldID == w then events.triggerBegin = events.triggerBegin + 1 end end
		T.Event.trigger = function(worldID) if worldID == w then events.triggerStay = events.triggerStay + 1 end end
		T.Event.triggerEnd = function(worldID) if worldID == w then events.triggerEnd = events.triggerEnd + 1 end end
		local hadContact = false
		for _ = 1, 180 do
			World.step(w, 1 / 60)
			if World.getContactCount(w) > 0 then hadContact = true end
		end
		check(hadContact, "collision contact produced")
		check(events.colliderBegin > 0 and events.colliderStay > 0, "collider events fired")
		check(events.triggerBegin > 0 and events.triggerStay > 0, "trigger events fired")
		local _, boxY = World.getBodyPosition(w, box)
		near(boxY, 2, 0.08, "box rests on floor")
		local _, ballY = World.getBodyPosition(w, ball)
		check(ballY > 1.5, "ball rests above floor")
		local contacts = World.getContacts(w)
		check(#contacts > 0, "contact snapshots")
		local buffer = World.serialize(w, 15)
		check(type(buffer) == "string" and #buffer > 0, "world serialization")
		local target = World.create()
		World.deserialize(target, buffer)
		local bodyCount, colliderCount, triggerCount = 0, 0, 0
		for _ in World.iterateBodyIDs(target) do bodyCount = bodyCount + 1 end
		for _ in World.iterateColliderIDs(target) do colliderCount = colliderCount + 1 end
		for _ in World.iterateTriggerIDs(target) do triggerCount = triggerCount + 1 end
		check(bodyCount == 3 and colliderCount == 3 and triggerCount == 1, "world restore counts")
		check(World.getColliderMaterial(target, boxCol) == Material.getID("Wood"), "material restored by name")
		local targetBox = World.getBodyPosition(target, box)
		near(targetBox, 0, 0.08, "restored box x")
		World.wakeBody(target, box)
		World.wakeBody(target, ball)
		for _ = 1, 10 do World.step(target, 1 / 60) end
		check(World.getContactCount(target) > 0, "restored world simulates")
		local flagsBuffer = World.serialize(w, T.Serializer.WorldFlags.World + T.Serializer.WorldFlags.Bodies)
		local partial = World.create()
		World.deserialize(partial, flagsBuffer)
		check(World.getVelocityIterations(partial) == World.getVelocityIterations(w), "partial flags restore world")
		local invalidFlagOk = pcall(World.serialize, w, 99)
		check(not invalidFlagOk, "invalid flags rejected")
		local eventOk = pcall(function() local _ = T.Event.triggerBegin end)
		check(eventOk, "event table remains accessible")

		-- OO wrapper smoke.
		local wo = T.WorldObject.new()
		local ob = wo:newDynamicBody()
		ob:setPosition(1, 2)
	local oc = wo:newCollider(ob)
		oc:setShapeCircle(0.5)
		local ox, oy = ob:getPosition()
		near(ox, 1, 1e-9, "OO body x")
		near(oy, 2, 1e-9, "OO body y")
		wo:step(1 / 60)
		check(#wo:getContacts() == 0, "isolated OO body has no contacts")
		wo:delete()

		World.destroy(target)
		World.destroy(partial)
		World.destroy(w)
		notes[#notes + 1] = "version=" .. T.version
		notes[#notes + 1] = "engine=" .. engineName
		notes[#notes + 1] = "checks=" .. checks
		notes[#notes + 1] = "events=" .. events.colliderBegin .. "/" .. events.triggerBegin
	end, traceback)
	if not ok then
		local text = "smoke FAILED: " .. tostring(err)
		writeLog("smoke.log", text)
		return false, text
	end
	local text = "smoke OK " .. table.concat(notes, " ")
	writeLog("smoke.log", text)
	return true, text
end

return Smoke
