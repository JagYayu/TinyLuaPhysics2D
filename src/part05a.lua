--#region Serializer

--- The serializer can be replaced by users. The default implementation is a
--- safe, pure-Lua literal encoder/decoder: it never runs load()/loadstring()
--- on saved data and validates the complete payload before returning it.
--- Serialized snapshots record materials and layers by registry value so custom
--- materials, shapes and layers must be registered before deserializing.
---@class TLP2D.SerializerModule
---@field type "Default"|"LJBuffer" Active backend name: pure-Lua literal text or native LJBuffer binary.
TLP2D.Serializer = {}

--- Bit mask selecting which sections World.serialize writes and
--- World.deserialize reads. Combine values with addition (for example
--- WorldFlags.World + WorldFlags.Bodies). The default for both calls is 31.
TLP2D.Serializer.WorldFlags = {
	World = 1,
	Bodies = 2,
	Colliders = 4,
	Triggers = 8,
	Joints = 16,
	All = 31,
}

local function serializerHasFlag(flags, bit)
	return math_floor(flags / bit) % 2 == 1
end

local function serializerExportShape(shape, shapeData, context)
	if shape == TLP2D_Shape_Type_None then
		return 0
	elseif shape == TLP2D_Shape_Type_Circle then
		if not isNumber(shapeData) or shapeData <= 0 then
			error(context .. ": invalid circle radius", 0)
		end
		return shapeData
	elseif shape == TLP2D_Shape_Type_Rectangle then
		if
			type(shapeData) ~= "table"
			or not isNumber(shapeData[1])
			or shapeData[1] <= 0
			or not isNumber(shapeData[2])
			or shapeData[2] <= 0
		then
			error(context .. ": invalid rectangle shape data", 0)
		end
		return { shapeData[1], shapeData[2] }
	elseif shape == TLP2D.Shape.Type.Point then
		return 0
	elseif shape == TLP2D.Shape.Type.Line then
		if type(shapeData) ~= "table" or not isNumber(shapeData[1]) or not isNumber(shapeData[2]) or not isNumber(shapeData[3]) or not isNumber(shapeData[4]) then
			error(context .. ": invalid line shape data", 0)
		end
		local dx, dy = shapeData[3] - shapeData[1], shapeData[4] - shapeData[2]
		if dx * dx + dy * dy <= 0 then
			error(context .. ": invalid line shape data", 0)
		end
		return { shapeData[1], shapeData[2], shapeData[3], shapeData[4] }
	elseif shape == TLP2D_Shape_Type_Polygon then
		local ok, normalized = pcall(shapeNormalizePolygonVertices, shapeData, 3, "shapeData", 1)
		if not ok then
			error(context .. ": invalid polygon shape data: " .. tostring(normalized), 0)
		end
		return normalized
	elseif shape == TLP2D.Shape.Type.Grid then
		if type(shapeData) ~= "table" then
			error(context .. ": invalid grid shape data", 0)
		end
		local ok, normalized = pcall(
			physicsInternal.normalizeGridShapeData,
			shapeData.width, shapeData.height, shapeData.rows, shapeData.cols, shapeData.cells, 1, "shapeData"
		)
		if not ok then
			error(context .. ": invalid grid shape data: " .. tostring(normalized), 0)
		end
		return normalized
	end
	error(context .. ": invalid shape type " .. tostring(shape), 0)
end

local function serializerBuildWorldEnvelope(worldData, flags)
	local function fail(message)
		error(message, 0)
	end
	local envelope = {
		version = 3,
		flags = flags,
		latestBodyID = worldData.bodyLatestID,
		latestColliderID = worldData.colliderLatestID,
		latestTriggerID = worldData.triggerLatestID,
		latestJointID = worldData.jointLatestID or 0,
	}
	if serializerHasFlag(flags, 2) then
	local bodyIDs = {}
	for i = 1, #worldData.serializableBodyIDs do
		bodyIDs[#bodyIDs + 1] = worldData.serializableBodyIDs[i]
	end
	table_sort(bodyIDs)
	local bodyRecords = {}
	for index = 1, #bodyIDs do
		local bodyID = bodyIDs[index]
		local bodyData = worldData.bodiesData[bodyID]
		local bodyCache = worldData.bodyCaches[bodyID]
		local context = "body " .. tostring(bodyID)
		if not bodyData or not bodyCache then
			fail(context .. ": serializable body is missing its data")
		end
		local x = bodyData[BODY_DATA_POSITION_X]
		local y = bodyData[BODY_DATA_POSITION_Y]
		local vx = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local vy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		local rotation = bodyData[BODY_DATA_ROTATION]
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		if
			not isNumber(x)
			or not isNumber(y)
			or not isNumber(vx)
			or not isNumber(vy)
			or not isNumber(rotation)
			or not isNumber(angularVelocity)
		then
			fail(context .. ": one or more numeric state fields are not finite numbers")
		end
		bodyRecords[#bodyRecords + 1] = {
			id = bodyID,
			bodyType = bodyData[BODY_DATA_TYPE],
			x = x,
			y = y,
			vx = vx,
			vy = vy,
			rotation = rotation,
			angularVelocity = angularVelocity,
			ccd = bodyData[BODY_DATA_CCD] == true,
			awake = bodyCache.awake == true,
			sleepTime = bodyCache.sleepTime or 0,
		}
	end
	envelope.bodies = bodyRecords
	end
	if serializerHasFlag(flags, 4) then
	local colliderIDs = {}
	for i = 1, #worldData.serializableColliderIDs do
		colliderIDs[#colliderIDs + 1] = worldData.serializableColliderIDs[i]
	end
	table_sort(colliderIDs)
	local colliderRecords = {}
	for index = 1, #colliderIDs do
		local colliderID = colliderIDs[index]
		local colliderData = worldData.collidersData[colliderID]
		local context = "collider " .. tostring(colliderID)
		if not colliderData then
			fail(context .. ": serializable collider is missing its data")
		end
		local owner = colliderData[COLLIDER_DATA_BODY]
		if serializerHasFlag(flags, 2) and owner and owner ~= 0 and not worldData.serializableBodiesSet[owner] then
			fail(context .. " references non-serializable body " .. tostring(owner))
		end
		local localX = colliderData[COLLIDER_DATA_LOCAL_X]
		local localY = colliderData[COLLIDER_DATA_LOCAL_Y]
		local localRotation = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
		if not isNumber(localX) or not isNumber(localY) or not isNumber(localRotation) then
			fail(context .. ": local transform must contain finite numbers")
		end
		local shape = colliderData[COLLIDER_DATA_SHAPE]
		local materialID = colliderData[COLLIDER_DATA_MATERIAL]
		local materialRecord
		if materialID == 0 then
			if shape ~= TLP2D_Shape_Type_None then
				fail(context .. ": has no material; assign one with World.setColliderMaterial before serializing")
			end
			materialRecord = 0
		else
			local materialData = materials[materialID]
			if not materialData then
				fail(context .. ": unknown material id " .. tostring(materialID))
			end
			materialRecord = materialData.name
		end
		local exportedShapeData = serializerExportShape(shape, colliderData[COLLIDER_DATA_SHAPE_DATA], context)
		local layerMask = physicsInternal.layerCloneMask(colliderData[COLLIDER_DATA_LAYER_MASK])
		colliderRecords[#colliderRecords + 1] = {
			id = colliderID,
			bodyID = colliderData[COLLIDER_DATA_BODY],
			localX = localX,
			localY = localY,
			localRotation = localRotation,
			shape = shape,
			shapeData = exportedShapeData,
			material = materialRecord,
			layerMask = layerMask,
			serializable = true,
		}
	end
	envelope.colliders = colliderRecords
	end
	if serializerHasFlag(flags, 8) then
	local triggerIDs = {}
	for i = 1, #worldData.serializableTriggerIDs do
		triggerIDs[#triggerIDs + 1] = worldData.serializableTriggerIDs[i]
	end
	table_sort(triggerIDs)
	local triggerRecords = {}
	for index = 1, #triggerIDs do
		local triggerID = triggerIDs[index]
		local triggerData = worldData.triggersData[triggerID]
		local context = "trigger " .. tostring(triggerID)
		if not triggerData then
			fail(context .. ": serializable trigger is missing its data")
		end
		local owner = triggerData[TRIGGER_DATA_BODY]
		if serializerHasFlag(flags, 2) and owner and owner ~= 0 and not worldData.serializableBodiesSet[owner] then
			fail(context .. " references non-serializable body " .. tostring(owner))
		end
		local localX = triggerData[TRIGGER_DATA_LOCAL_X]
		local localY = triggerData[TRIGGER_DATA_LOCAL_Y]
		local localRotation = triggerData[TRIGGER_DATA_LOCAL_ROTATION]
		if not isNumber(localX) or not isNumber(localY) or not isNumber(localRotation) then
			fail(context .. ": local transform must contain finite numbers")
		end
		local shape = triggerData[TRIGGER_DATA_SHAPE]
		local exportedShapeData = serializerExportShape(shape, triggerData[TRIGGER_DATA_SHAPE_DATA], context)
		local layerMask = physicsInternal.layerCloneMask(triggerData[TRIGGER_DATA_LAYER_MASK])
		triggerRecords[#triggerRecords + 1] = {
			id = triggerID,
			bodyID = triggerData[TRIGGER_DATA_BODY],
			localX = localX,
			localY = localY,
			localRotation = localRotation,
			shape = shape,
			shapeData = exportedShapeData,
			layerMask = layerMask,
			serializable = true,
		}
	end
	envelope.triggers = triggerRecords
	end
	if serializerHasFlag(flags, 16) then
		local jointIDs = {}
		for i = 1, #worldData.jointIDs do
			jointIDs[#jointIDs + 1] = worldData.jointIDs[i]
		end
		table_sort(jointIDs)
		local jointRecords = {}
		local serialBodiesSet = worldData.serializableBodiesSet
		local hasBodiesFlag = serializerHasFlag(flags, 2)
		for index = 1, #jointIDs do
			local jointID = jointIDs[index]
			local joint = worldData.jointsData[jointID]
			local context = "joint " .. tostring(jointID)
			if not joint then
				fail(context .. ": joint is missing its data")
			end
			if hasBodiesFlag then
				if joint.bodyID1 ~= 0 and not serialBodiesSet[joint.bodyID1] then
					fail(context .. " references non-serializable body " .. tostring(joint.bodyID1))
				end
				if joint.bodyID2 ~= 0 and not serialBodiesSet[joint.bodyID2] then
					fail(context .. " references non-serializable body " .. tostring(joint.bodyID2))
				end
			end
			local okExport, record = pcall(jointInternal.exportRecord, joint, context)
			if not okExport then
				fail(tostring(record))
			end
			jointRecords[#jointRecords + 1] = record
		end
		envelope.joints = jointRecords
	end
	if serializerHasFlag(flags, 1) then
	local boundary
	if worldData.boundary then
		boundary = { worldData.boundary[1], worldData.boundary[2], worldData.boundary[3], worldData.boundary[4] }
	end
	envelope.world = {
			velocityIterations = worldData.iterations,
			positionIterations = worldData.positionIterations,
			positionCorrection = worldData.positionCorrection,
			penetrationSlop = worldData.penetrationSlop,
			restitutionThreshold = worldData.restitutionThreshold,
			subSteps = worldData.subSteps,
			fixedStep = worldData.fixedStep or false,
			maxSubSteps = worldData.maxSubSteps,
			accumulator = worldData.accumulator,
			gravityX = worldData.gravityX,
			gravityY = worldData.gravityY,
			sleepingEnabled = worldData.sleepingEnabled == true,
			sleepingStayEvents = worldData.sleepingStayEvents == true,
			sleepLinearThreshold = worldData.sleepLinearThreshold,
			sleepAngularThreshold = worldData.sleepAngularThreshold,
			sleepTimeThreshold = worldData.sleepTimeThreshold,
			boundary = boundary,
			gridSize = worldData.spatialHashMap:getGridSize(),
		maximumCells = worldData.spatialHashMap:getMaximumCells(),
		broadphase = worldData.broadphase,
	}
	end
	return envelope
end

local function serializerCheckEnvelope(envelope)
	if type(envelope) ~= "table" then
		error("serialized data must contain a table envelope", 0)
	end
	local flags = envelope.flags
	local version = envelope.version
	if version ~= 2 and version ~= 3 then
		error("unsupported serialized data version " .. tostring(envelope.version), 0)
	end
	local maxFlags = version == 2 and 15 or 31
	if not isInteger(flags) or flags < 0 or flags > maxFlags then
		error("serialized flags must be an integer between 0 and " .. tostring(maxFlags), 0)
	end
	if not isInteger(envelope.latestBodyID) or envelope.latestBodyID < 0 then
		error("serialized latestBodyID must be a non-negative integer", 0)
	end
	if not isInteger(envelope.latestColliderID) or envelope.latestColliderID < 0 then
		error("serialized latestColliderID must be a non-negative integer", 0)
	end
	if not isInteger(envelope.latestTriggerID) or envelope.latestTriggerID < 0 then
		error("serialized latestTriggerID must be a non-negative integer", 0)
	end
	if version == 3 then
		if not isInteger(envelope.latestJointID) or envelope.latestJointID < 0 then
			error("serialized latestJointID must be a non-negative integer", 0)
		end
	elseif envelope.latestJointID ~= nil then
		error("serialized latestJointID requires version 3 data", 0)
	end
	if serializerHasFlag(flags, 1) then
		if type(envelope.world) ~= "table" then
			error("serialized world settings must be a table", 0)
		end
	elseif envelope.world ~= nil then
		error("serialized world settings are present but the World flag is unset", 0)
	end
	local lists = { "bodies", "colliders", "triggers", "joints" }
	local bits = { 2, 4, 8, 16 }
	for l = 1, 4 do
		local list = envelope[lists[l]]
		if serializerHasFlag(flags, bits[l]) then
			if type(list) ~= "table" then
				error("serialized " .. lists[l] .. " must be an array", 0)
			end
			local count = 0
			for key in pairs(list) do
				if not isInteger(key) or key < 1 then
					error("serialized " .. lists[l] .. " must be an array", 0)
				end
				count = count + 1
			end
			if count ~= #list then
				error("serialized " .. lists[l] .. " array is sparse", 0)
			end
		elseif list ~= nil then
			error("serialized " .. lists[l] .. " are present but their flag is unset", 0)
		end
	end
	return envelope
end

local function serializerUseDefault()
	TLP2D.Serializer.type = "Default"
	physicsInternal.serializerEncodeWorld = function(worldData, flags)
		return utilsEncodeLiteral(serializerBuildWorldEnvelope(worldData, flags))
	end
	physicsInternal.serializerDecodeWorld = function(buffer)
		if type(buffer) ~= "string" then
			error("serialized buffer must be a string", 0)
		end
		local ok, envelope = pcall(utilsParseLiteral, buffer)
		if not ok then
			error("malformed serialized data: " .. tostring(envelope), 0)
		end
		return serializerCheckEnvelope(envelope)
	end
end

local function serializerUseLJBuffer(encode, decode)
	TLP2D.Serializer.type = "LJBuffer"
	physicsInternal.serializerEncodeWorld = function(worldData, flags)
		return encode(serializerBuildWorldEnvelope(worldData, flags))
	end
	physicsInternal.serializerDecodeWorld = function(buffer)
		if type(buffer) ~= "string" then
			error("serialized buffer must be a string", 0)
		end
		local okDecode, tbl = pcall(decode, buffer)
		if not okDecode or type(tbl) ~= "table" then
			error("failed to deserialize buffer: " .. tostring(tbl), 0)
		end
		return serializerCheckEnvelope(tbl)
	end
end

if env == "LuaJIT-WOS" then
	local ok, LJBuffer = pcall(require, "system.utils.serial.LJBuffer")
	if ok and type(LJBuffer) == "table" and type(LJBuffer.encode) == "function" and type(LJBuffer.decode) == "function" then
		local encode, decode = LJBuffer.encode, LJBuffer.decode
		serializerUseLJBuffer(encode, decode)
	else
		serializerUseDefault()
	end
elseif env == "LuaJIT" then
	local ok, stringBuffer = pcall(require, "string.buffer")
	if ok and type(stringBuffer) == "table" and type(stringBuffer.encode) == "function" and type(stringBuffer.decode) == "function" then
		local encode, decode = stringBuffer.encode, stringBuffer.decode
		serializerUseLJBuffer(encode, decode)
	else
		serializerUseDefault()
	end
else
	serializerUseDefault()
end

--- Validate an optional WorldFlags argument and return the default 31 when nil.
--- This internal helper lives on physicsInternal so it is not a public member.
function physicsInternal.serializerValidateFlags(flags, argIndex, level)
	if flags == nil then
		return 31
	end
	if type(flags) ~= "number" or not isInteger(flags) or flags < 0 or flags > 31 then
		error(string_format("bad argument #%d 'flags': integer between 0 and 31 expected", argIndex), level + 1)
	end
	return flags
end

--- Return true when every bit in mask is set in flags (flags are 0..31).
physicsInternal.serializerHasFlag = serializerHasFlag

--#endregion
