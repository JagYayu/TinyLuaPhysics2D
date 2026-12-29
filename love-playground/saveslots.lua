-- Playground slot UI, metadata preflight and selective restore.
local UI = require("ui")
local I18n = require("i18n")
local Json = require("json")
local Savedir = require("savedir")
local Slots = require("slotstore")
local Scene = require("scenestore")
local Scripts = require("scripts")
local Utf8 = require("utf8util")

return function(App)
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

	function App:writeSlotFilesAtomic(slot, files)
		return Slots.write(Savedir.getRoot(), self:slotFile(slot, ""), files)
	end

	function App:hasSlot(slot)
		local root = Savedir.getRoot()
		if not root then return false end
		if not Slots.recover(root, self:slotFile(slot, "")) then return false end
		return Savedir.exists(root, self:slotFile(slot, ".world"))
	end

	function App:saveSlot(slot)
		local T, W = self.T, self.T.World
		local flags = self:getSaveFlags()
		if flags == 0 then self:addLog("Save failed: select at least one WorldFlags section", UI.theme.red); return false end
		local ok, err = pcall(function()
			local worldBuffer = W.serialize(self.worldID, flags)
			if flags == 31 then Scene.validate(T, worldBuffer) end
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
		local T, w = self.T, self.worldID
		local function fail(message) self:addLog(I18n.t("Load slot %d failed: %s", slot, tostring(message)), UI.theme.red); return false end
		if not self:hasSlot(slot) then self:addLog(I18n.t("Load failed: slot %d is empty", slot), UI.theme.yellow); return false end
		local flags = self:getSaveFlags()
		if flags == 0 then self:addLog("Load failed: select at least one WorldFlags section", UI.theme.red); return false end
		local root = Savedir.getRoot()
		local files = flags == 1 and { ".world" } or { ".world", ".material", ".shape", ".layer" }
		local buffers = {}
		for i = 1, #files do
			local data, readErr = Savedir.read(root, self:slotFile(slot, files[i]))
			if not data then return fail("cannot read " .. files[i] .. ": " .. tostring(readErr)) end
			buffers[files[i]] = data
		end
		local full = flags == 31
		local sections = { body = 2, collider = 4, trigger = 8, joint = 16 }
		local function selected(kind) return flags % (sections[kind] * 2) >= sections[kind] end
		-- A missing file is permitted for legacy slots. A read error on an
		-- existing file must stop the restore before it clears any live metadata.
		local optional = {}
		if full then optional = { ".meta", ".scripts" } end
		if flags ~= 1 then
			optional[#optional + 1] = ".names"
			optional[#optional + 1] = ".userdata"
		end
		if selected("collider") or selected("trigger") then optional[#optional + 1] = ".layerMatrix" end
		for _, ext in ipairs(optional) do
			local name = self:slotFile(slot, ext)
			local exists, probeErr = Savedir.exists(root, name)
			if exists == nil then return fail(probeErr) end
			if exists then
				local data, readErr = Savedir.read(root, name)
				if not data then return fail(readErr) end
				buffers[ext] = data
			end
		end
		local meta = buffers[".meta"]
		local sceneName = meta and meta:match("scene=([^\r\n]+)")
		local layerMatrixBuffer = buffers[".layerMatrix"]
		local namesBuffer, scriptsBuffer, userdataBuffer = buffers[".names"], buffers[".scripts"], buffers[".userdata"]
		-- Parse and validate every relevant sidecar before touching the live scene.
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
					if selected(kind) then validatedUserdata[#validatedUserdata + 1] = { kind = kind, id = id, source = source, value = compiled } end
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
		local data = { material = buffers[".material"], shape = buffers[".shape"], layer = buffers[".layer"], world = buffers[".world"] }
		local ok, err = pcall(Scene.restore, T, w, data, flags, full and #self.sessions == 1)
		if not ok then return fail(err) end
		self.bodyTypeCacheWorldID, self.bodyTypeCache = nil, nil
		if full then
			if sceneName and (self.presets[sceneName] or self.customPresets[sceneName]) then self.currentPreset = sceneName end
			if decodedLayer then self:restoreLayerStateData(decodedLayer) else self:clearObjectLayers() end
		elseif selected("collider") or selected("trigger") then
			local saved = decodedLayer and decodedLayer.objectLayers
			for _, kind in ipairs({"collider", "trigger"}) do
				if selected(kind) then
					local map = self.objectLayers[kind]
					clearMap(map)
					local source = type(saved) == "table" and saved[kind]
					if type(source) == "table" then
						for id, layer in pairs(source) do
							if tonumber(id) and type(layer) == "string" then map[tonumber(id)] = layer end
						end
					end
				end
			end
		end
		for _, kind in ipairs({ "body", "collider", "trigger", "joint" }) do
			local map = self.names[kind]
			if selected(kind) then clearMap(map) end
			if selected(kind) and decodedNames and type(decodedNames[kind]) == "table" then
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
			if selected(kind) then
				clearMap(self.userdata[kind])
				clearMap(self.userdataSources[kind])
			end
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
		if full then
			self:clearMountedScripts()
			for _, scriptName in ipairs(mountList or {}) do self:mountScript(scriptName) end
		end
		self:refreshLists()
		if self.ui then self.ui:beginFrame() end
		self:refreshStats()
		self:storeActiveSession()
		self:addLog(I18n.t("Loaded slot %d (flags=%d)", slot, flags), UI.theme.green)
		return true
	end

	local SLOT_EXTENSIONS = Slots.extensions

	function App:deleteSlot(slot)
		local root = Savedir.getRoot()
		if not root then return false end
		if not Slots.recover(root, self:slotFile(slot, "")) then return false end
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
		for _, file in ipairs(Savedir.listDir(root)) do
			local prefix = file:match("^(playground_slot_%d+)%.txn$")
			if prefix and not Slots.recover(root, prefix) then return false end
		end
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
end
