
--#region World Serialization

function worldInternal.restoreFail(message)
	error("cannot deserialize world: " .. message, 0)
end

function worldInternal.restoreFinite(value, label)
	if not isNumber(value) then
		worldInternal.restoreFail(label .. " must be a finite number")
	end
	return value
end

function worldInternal.restoreInteger(value, label, minimum)
	if not isInteger(value) or value < minimum then
		worldInternal.restoreFail(label .. " must be an integer >= " .. tostring(minimum))
	end
	return value
end

function worldInternal.restoreBoolean(value, label)
	if type(value) ~= "boolean" then
		worldInternal.restoreFail(label .. " must be a boolean")
	end
	return value
end

function worldInternal.restoreWorld(worldData, envelope, flags)
	if worldInternal.clearCCDScratch then
		worldInternal.clearCCDScratch()
	end
	local function fail(message)
		worldInternal.restoreFail(message)
	end
	local hasFlag = physicsInternal.serializerHasFlag
	local ws = envelope.world
	local iterations, positionIterations, positionCorrection, penetrationSlop, restitutionThreshold
	local subSteps, fixedStep, maxSubSteps, accumulator, gravityX, gravityY, sleepingEnabled, sleepingStayEvents
	local sleepLinearThreshold, sleepAngularThreshold, sleepTimeThreshold, restoredBoundary, gridSize, maximumCells, broadphase
	if hasFlag(flags, 1) then
		iterations = worldInternal.restoreInteger(ws.velocityIterations, "world.velocityIterations", 1)
		positionIterations = worldInternal.restoreInteger(ws.positionIterations, "world.positionIterations", 1)
		positionCorrection = worldInternal.restoreFinite(ws.positionCorrection, "world.positionCorrection")
		if positionCorrection < 0 or positionCorrection > 1 then
			fail("world.positionCorrection must be between 0 and 1")
		end
		penetrationSlop = worldInternal.restoreFinite(ws.penetrationSlop, "world.penetrationSlop")
		if penetrationSlop < 0 then
			fail("world.penetrationSlop must be non-negative")
		end
		restitutionThreshold = worldInternal.restoreFinite(ws.restitutionThreshold, "world.restitutionThreshold")
		if restitutionThreshold < 0 then
			fail("world.restitutionThreshold must be non-negative")
		end
		subSteps = worldInternal.restoreInteger(ws.subSteps, "world.subSteps", 1)
		local fixedValue = ws.fixedStep
		if fixedValue == false or fixedValue == nil then
			fixedStep = nil
		else
			fixedStep = worldInternal.restoreFinite(fixedValue, "world.fixedStep")
			if fixedStep <= 0 then
				fail("world.fixedStep must be greater than 0 or false")
			end
		end
		maxSubSteps = worldInternal.restoreInteger(ws.maxSubSteps, "world.maxSubSteps", 1)
		accumulator = worldInternal.restoreFinite(ws.accumulator, "world.accumulator")
		if accumulator < 0 then
			fail("world.accumulator must be non-negative")
		end
		gravityX = worldInternal.restoreFinite(ws.gravityX, "world.gravityX")
		gravityY = worldInternal.restoreFinite(ws.gravityY, "world.gravityY")
		sleepingEnabled = worldInternal.restoreBoolean(ws.sleepingEnabled, "world.sleepingEnabled")
		if ws.sleepingStayEvents == nil then
			sleepingStayEvents = false
		else
			sleepingStayEvents = worldInternal.restoreBoolean(ws.sleepingStayEvents, "world.sleepingStayEvents")
		end
		sleepLinearThreshold = worldInternal.restoreFinite(ws.sleepLinearThreshold, "world.sleepLinearThreshold")
		sleepAngularThreshold = worldInternal.restoreFinite(ws.sleepAngularThreshold, "world.sleepAngularThreshold")
		sleepTimeThreshold = worldInternal.restoreFinite(ws.sleepTimeThreshold, "world.sleepTimeThreshold")
		if sleepLinearThreshold < 0 or sleepAngularThreshold < 0 or sleepTimeThreshold < 0 then
			fail("world sleep thresholds must be non-negative")
		end
		local boundaryValue = ws.boundary
		if boundaryValue ~= nil and boundaryValue ~= false then
			if type(boundaryValue) ~= "table" then
				fail("world.boundary must be an array of 4 numbers or absent")
			end
			local boundaryCount = 0
			for key in pairs(boundaryValue) do
				if not isInteger(key) or key < 1 or key > 4 then
					fail("world.boundary must be an array of 4 numbers")
				end
				boundaryCount = boundaryCount + 1
			end
			if boundaryCount ~= 4 then
				fail("world.boundary must contain exactly 4 numbers")
			end
			local minX = worldInternal.restoreFinite(boundaryValue[1], "world.boundary[1]")
			local minY = worldInternal.restoreFinite(boundaryValue[2], "world.boundary[2]")
			local maxX = worldInternal.restoreFinite(boundaryValue[3], "world.boundary[3]")
			local maxY = worldInternal.restoreFinite(boundaryValue[4], "world.boundary[4]")
			if minX >= maxX or minY >= maxY then
				fail("world.boundary requires minX < maxX and minY < maxY")
			end
			restoredBoundary = { minX, minY, maxX, maxY }
		end
		gridSize = worldInternal.restoreFinite(ws.gridSize, "world.gridSize")
		if gridSize <= 0 then
			fail("world.gridSize must be greater than 0")
		end
		maximumCells = worldInternal.restoreInteger(ws.maximumCells, "world.maximumCells", 1)
		broadphase = ws.broadphase
		if broadphase ~= "hybrid" and broadphase ~= "hash" and broadphase ~= "tree" then
			fail("world.broadphase must be 'hybrid', 'hash' or 'tree'")
		end
	else
		iterations = worldData.iterations
		positionIterations = worldData.positionIterations
		positionCorrection = worldData.positionCorrection
		penetrationSlop = worldData.penetrationSlop
		restitutionThreshold = worldData.restitutionThreshold
		subSteps = worldData.subSteps
		fixedStep = worldData.fixedStep
		maxSubSteps = worldData.maxSubSteps
		accumulator = worldData.accumulator
		gravityX = worldData.gravityX
		gravityY = worldData.gravityY
		sleepingEnabled = worldData.sleepingEnabled
		sleepingStayEvents = worldData.sleepingStayEvents == true
		sleepLinearThreshold = worldData.sleepLinearThreshold
		sleepAngularThreshold = worldData.sleepAngularThreshold
		sleepTimeThreshold = worldData.sleepTimeThreshold
		local targetBoundary = worldData.boundary
		if targetBoundary then
			restoredBoundary = { targetBoundary[1], targetBoundary[2], targetBoundary[3], targetBoundary[4] }
		end
		gridSize = worldData.spatialHashMap:getGridSize()
		maximumCells = worldData.spatialHashMap:getMaximumCells()
		broadphase = worldData.broadphase
	end
	local newBodiesData, newBodyCaches, newBodyIDs = {}, {}, {}
	local newSerialBodiesSet, newSerialBodyIDs = {}, {}
	local maxBodyID = 0
	if hasFlag(flags, 2) then
		local bodyRecords = envelope.bodies
		for index = 1, #bodyRecords do
			local record = bodyRecords[index]
			if type(record) ~= "table" then
				fail("body record #" .. index .. " must be a table")
			end
			local bodyID = record.id
			if not isInteger(bodyID) or bodyID < 1 then
				fail("body record #" .. index .. " has an invalid id")
			end
			local context = "body " .. tostring(bodyID)
			if newBodiesData[bodyID] then
				fail(context .. " is duplicated")
			end
			local bodyType = record.bodyType
			if bodyType ~= TLP2D_Body_Type_Static and bodyType ~= TLP2D_Body_Type_Kinematic and bodyType ~= TLP2D_Body_Type_Dynamic then
				fail(context .. " has an invalid bodyType")
			end
			local x = worldInternal.restoreFinite(record.x, context .. ".x")
			local y = worldInternal.restoreFinite(record.y, context .. ".y")
			local vx = worldInternal.restoreFinite(record.vx, context .. ".vx")
			local vy = worldInternal.restoreFinite(record.vy, context .. ".vy")
			local rotation = worldInternal.restoreFinite(record.rotation, context .. ".rotation")
			local angularVelocity = worldInternal.restoreFinite(record.angularVelocity, context .. ".angularVelocity")
			local ccd = worldInternal.restoreBoolean(record.ccd, context .. ".ccd")
			local awake = worldInternal.restoreBoolean(record.awake, context .. ".awake")
			local sleepTime = worldInternal.restoreFinite(record.sleepTime, context .. ".sleepTime")
			if sleepTime < 0 then
				fail(context .. ".sleepTime must be non-negative")
			end
			local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
			bodyData[BODY_DATA_POSITION_X] = x
			bodyData[BODY_DATA_POSITION_Y] = y
			bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx
			bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy
			bodyData[BODY_DATA_ROTATION] = rotation
			bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
			bodyData[BODY_DATA_CCD] = ccd
			if bodyType == TLP2D_Body_Type_Dynamic then
				bodyCache.awake = awake
				bodyCache.sleepTime = sleepTime
			else
				bodyCache.awake = true
				bodyCache.sleepTime = 0
			end
			newBodiesData[bodyID] = bodyData
			newBodyCaches[bodyID] = bodyCache
			newBodyIDs[#newBodyIDs + 1] = bodyID
			newSerialBodiesSet[bodyID] = true
			newSerialBodyIDs[#newSerialBodyIDs + 1] = bodyID
			if bodyID > maxBodyID then
				maxBodyID = bodyID
			end
		end
		if envelope.latestBodyID < maxBodyID then
			fail("latestBodyID is smaller than body id " .. tostring(maxBodyID))
		end
	else
		local oldIDs = worldData.bodyIDs
		local oldData = worldData.bodiesData
		local oldCaches = worldData.bodyCaches
		local oldSerial = worldData.serializableBodiesSet or {}
		for i = 1, #oldIDs do
			local bodyID = oldIDs[i]
			local sourceData = oldData[bodyID]
			local sourceCache = oldCaches[bodyID]
			local bodyType = sourceData[BODY_DATA_TYPE]
			local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
			for f = 1, 9 do
				bodyData[f] = sourceData[f]
			end
			if bodyType == TLP2D_Body_Type_Dynamic then
				bodyCache.awake = sourceCache and sourceCache.awake == true or false
				bodyCache.sleepTime = sourceCache and sourceCache.sleepTime or 0
			else
				bodyCache.awake = true
				bodyCache.sleepTime = 0
			end
			newBodiesData[bodyID] = bodyData
			newBodyCaches[bodyID] = bodyCache
			newBodyIDs[#newBodyIDs + 1] = bodyID
			if oldSerial[bodyID] then
				newSerialBodiesSet[bodyID] = true
				newSerialBodyIDs[#newSerialBodyIDs + 1] = bodyID
			end
			if bodyID > maxBodyID then
				maxBodyID = bodyID
			end
		end
	end
	local tempWorld = { bodiesData = newBodiesData, bodyCaches = newBodyCaches }
	for i = 1, #newBodyIDs do
		newBodyCaches[newBodyIDs[i]].worldData = tempWorld
	end
	local newHashMap = TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	local newTree = TLP2D.DynAABBTree.new()
	local newCollidersData, newColliderCaches, newColliderIDs = {}, {}, {}
	local newSerialCollidersSet, newSerialColliderIDs = {}, {}
	local maxColliderID = 0
	if hasFlag(flags, 4) then
		local colliderRecords = envelope.colliders
		for index = 1, #colliderRecords do
			local record = colliderRecords[index]
			if type(record) ~= "table" then
				fail("collider record #" .. index .. " must be a table")
			end
			local colliderID = record.id
			if not isInteger(colliderID) or colliderID < 1 then
				fail("collider record #" .. index .. " has an invalid id")
			end
			local context = "collider " .. tostring(colliderID)
			if newCollidersData[colliderID] then
				fail(context .. " is duplicated")
			end
			local bodyID = record.bodyID
			if not isInteger(bodyID) or bodyID < 0 then
				fail(context .. ".bodyID must be a non-negative integer")
			end
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(context .. " references unknown body " .. tostring(bodyID))
			end
			local localX = worldInternal.restoreFinite(record.localX, context .. ".localX")
			local localY = worldInternal.restoreFinite(record.localY, context .. ".localY")
			local localRotation = worldInternal.restoreFinite(record.localRotation, context .. ".localRotation")
			local okShape, normalizedShape, normalizedShapeData = pcall(worldInternal.parseShape, record.shape, record.shapeData, 4, 5, "shapeData")
			if not okShape then
				fail(context .. ": " .. tostring(normalizedShape))
			end
			local materialRecord = record.material
			local materialID = 0
			if materialRecord ~= 0 then
				if type(materialRecord) ~= "string" or materialRecord == "" then
					fail(context .. " has an invalid material reference")
				end
				local materialData = materials[materialRecord]
				if not materialData then
					fail(context .. " references unknown material '" .. materialRecord .. "'")
				end
				materialID = materialData.id
			elseif normalizedShape ~= TLP2D_Shape_Type_None then
				fail(context .. " has a shape but no material")
			end
			local rawMask = record.layerMask
			if rawMask == nil then
				rawMask = 4294967295
			end
			local okMask, normalizedMask = pcall(physicsInternal.layerNormalizeMask, rawMask, 1, "layerMask", 1)
			if not okMask then
				fail(context .. ": " .. tostring(normalizedMask))
			end
			local serializable = record.serializable
			if serializable == nil then
				serializable = true
			end
			if type(serializable) ~= "boolean" then
				fail(context .. ".serializable must be a boolean")
			end
			local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
			colliderData[COLLIDER_DATA_BODY] = bodyID
			colliderData[COLLIDER_DATA_LOCAL_X] = localX
			colliderData[COLLIDER_DATA_LOCAL_Y] = localY
			colliderData[COLLIDER_DATA_LOCAL_ROTATION] = localRotation
			colliderData[COLLIDER_DATA_SHAPE] = normalizedShape
			colliderData[COLLIDER_DATA_SHAPE_DATA] = normalizedShapeData
			colliderData[COLLIDER_DATA_LAYER_MASK] = normalizedMask
			colliderData[COLLIDER_DATA_SERIALIZABLE] = serializable
			colliderCache.worldData = tempWorld
			colliderCache.needUpdateTransform = true
			colliderCache.spatialHashDirty = true
			colliderCache.broadphasePlacement = 0
			colliderCache.spatialHashMapElementID = newHashMap:addElement(colliderID)
			colliderCache.treeElementID = newTree:addElement(colliderID)
			newCollidersData[colliderID] = colliderData
			newColliderCaches[colliderID] = colliderCache
			newColliderIDs[#newColliderIDs + 1] = colliderID
			if colliderID > maxColliderID then
				maxColliderID = colliderID
			end
		end
		if envelope.latestColliderID < maxColliderID then
			fail("latestColliderID is smaller than collider id " .. tostring(maxColliderID))
		end
	else
		local oldIDs = worldData.colliderIDs
		local oldData = worldData.collidersData
		for i = 1, #oldIDs do
			local colliderID = oldIDs[i]
			local sourceData = oldData[colliderID]
			local bodyID = sourceData[COLLIDER_DATA_BODY]
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail("collider " .. tostring(colliderID) .. " references body " .. tostring(bodyID) .. " that is not present after restoring bodies")
			end
			local shape = sourceData[COLLIDER_DATA_SHAPE]
			local shapeData = physicsInternal.cloneShapeData(shape, sourceData[COLLIDER_DATA_SHAPE_DATA])
			local materialID = sourceData[COLLIDER_DATA_MATERIAL]
			local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
			colliderData[COLLIDER_DATA_BODY] = bodyID
			colliderData[COLLIDER_DATA_LOCAL_X] = sourceData[COLLIDER_DATA_LOCAL_X]
			colliderData[COLLIDER_DATA_LOCAL_Y] = sourceData[COLLIDER_DATA_LOCAL_Y]
			colliderData[COLLIDER_DATA_LOCAL_ROTATION] = sourceData[COLLIDER_DATA_LOCAL_ROTATION]
			colliderData[COLLIDER_DATA_SHAPE] = shape
			colliderData[COLLIDER_DATA_SHAPE_DATA] = shapeData
			colliderData[COLLIDER_DATA_LAYER_MASK] = physicsInternal.layerCloneMask(sourceData[COLLIDER_DATA_LAYER_MASK])
			colliderData[COLLIDER_DATA_SERIALIZABLE] = sourceData[COLLIDER_DATA_SERIALIZABLE] == true
			colliderCache.worldData = tempWorld
			colliderCache.needUpdateTransform = true
			colliderCache.spatialHashDirty = true
			colliderCache.broadphasePlacement = 0
			colliderCache.spatialHashMapElementID = newHashMap:addElement(colliderID)
			colliderCache.treeElementID = newTree:addElement(colliderID)
			newCollidersData[colliderID] = colliderData
			newColliderCaches[colliderID] = colliderCache
			newColliderIDs[#newColliderIDs + 1] = colliderID
			if colliderID > maxColliderID then
				maxColliderID = colliderID
			end
		end
	end
	tempWorld.collidersData = newCollidersData
	tempWorld.colliderCaches = newColliderCaches
	tempWorld.triggersData = {}
	tempWorld.triggerCaches = {}
	local newTriggersData, newTriggerCaches, newTriggerIDs = {}, {}, {}
	local newSerialTriggersSet, newSerialTriggerIDs = {}, {}
	local maxTriggerID = 0
	if hasFlag(flags, 8) then
		local triggerRecords = envelope.triggers
		for index = 1, #triggerRecords do
			local record = triggerRecords[index]
			if type(record) ~= "table" then
				fail("trigger record #" .. index .. " must be a table")
			end
			local triggerID = record.id
			if not isInteger(triggerID) or triggerID < 1 then
				fail("trigger record #" .. index .. " has an invalid id")
			end
			local context = "trigger " .. tostring(triggerID)
			if newTriggersData[triggerID] then
				fail(context .. " is duplicated")
			end
			local bodyID = record.bodyID
			if not isInteger(bodyID) or bodyID < 0 then
				fail(context .. ".bodyID must be a non-negative integer")
			end
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(context .. " references unknown body " .. tostring(bodyID))
			end
			local localX = worldInternal.restoreFinite(record.localX, context .. ".localX")
			local localY = worldInternal.restoreFinite(record.localY, context .. ".localY")
			local localRotation = worldInternal.restoreFinite(record.localRotation, context .. ".localRotation")
			local okShape, normalizedShape, normalizedShapeData = pcall(worldInternal.parseShape, record.shape, record.shapeData, 4, 5, "shapeData")
			if not okShape then
				fail(context .. ": " .. tostring(normalizedShape))
			end
			local rawMask = record.layerMask
			if rawMask == nil then
				rawMask = 4294967295
			end
			local okMask, normalizedMask = pcall(physicsInternal.layerNormalizeMask, rawMask, 1, "layerMask", 1)
			if not okMask then
				fail(context .. ": " .. tostring(normalizedMask))
			end
			local serializable = record.serializable
			if serializable == nil then
				serializable = true
			end
			if type(serializable) ~= "boolean" then
				fail(context .. ".serializable must be a boolean")
			end
			local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
			triggerData[TRIGGER_DATA_BODY] = bodyID
			triggerData[TRIGGER_DATA_LOCAL_X] = localX
			triggerData[TRIGGER_DATA_LOCAL_Y] = localY
			triggerData[TRIGGER_DATA_LOCAL_ROTATION] = localRotation
			triggerData[TRIGGER_DATA_SHAPE] = normalizedShape
			triggerData[TRIGGER_DATA_SHAPE_DATA] = normalizedShapeData
			triggerData[TRIGGER_DATA_LAYER_MASK] = normalizedMask
			triggerData[TRIGGER_DATA_SERIALIZABLE] = serializable
			triggerCache.worldData = tempWorld
			triggerCache.needUpdateTransform = true
			newTriggersData[triggerID] = triggerData
			newTriggerCaches[triggerID] = triggerCache
			newTriggerIDs[#newTriggerIDs + 1] = triggerID
			if triggerID > maxTriggerID then
				maxTriggerID = triggerID
			end
		end
		if envelope.latestTriggerID < maxTriggerID then
			fail("latestTriggerID is smaller than trigger id " .. tostring(maxTriggerID))
		end
	else
		local oldIDs = worldData.triggerIDs
		local oldData = worldData.triggersData
		for i = 1, #oldIDs do
			local triggerID = oldIDs[i]
			local sourceData = oldData[triggerID]
			local bodyID = sourceData[TRIGGER_DATA_BODY]
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail("trigger " .. tostring(triggerID) .. " references body " .. tostring(bodyID) .. " that is not present after restoring bodies")
			end
			local shape = sourceData[TRIGGER_DATA_SHAPE]
			local shapeData = physicsInternal.cloneShapeData(shape, sourceData[TRIGGER_DATA_SHAPE_DATA])
			local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
			triggerData[TRIGGER_DATA_BODY] = bodyID
			triggerData[TRIGGER_DATA_LOCAL_X] = sourceData[TRIGGER_DATA_LOCAL_X]
			triggerData[TRIGGER_DATA_LOCAL_Y] = sourceData[TRIGGER_DATA_LOCAL_Y]
			triggerData[TRIGGER_DATA_LOCAL_ROTATION] = sourceData[TRIGGER_DATA_LOCAL_ROTATION]
			triggerData[TRIGGER_DATA_SHAPE] = shape
			triggerData[TRIGGER_DATA_SHAPE_DATA] = shapeData
			triggerData[TRIGGER_DATA_LAYER_MASK] = physicsInternal.layerCloneMask(sourceData[TRIGGER_DATA_LAYER_MASK])
			triggerData[TRIGGER_DATA_SERIALIZABLE] = sourceData[TRIGGER_DATA_SERIALIZABLE] == true
			triggerCache.worldData = tempWorld
			triggerCache.needUpdateTransform = true
			newTriggersData[triggerID] = triggerData
			newTriggerCaches[triggerID] = triggerCache
			newTriggerIDs[#newTriggerIDs + 1] = triggerID
			if triggerID > maxTriggerID then
				maxTriggerID = triggerID
			end
		end
	end
	tempWorld.triggersData = newTriggersData
	tempWorld.triggerCaches = newTriggerCaches
	local newJointsData, newJointIDs = {}, {}
	local maxJointID = 0
	tempWorld.jointsData = newJointsData
	tempWorld.jointIDs = newJointIDs
	if hasFlag(flags, 16) then
		local jointRecords = envelope.joints
		if type(jointRecords) ~= "table" then
			fail("joints must be an array")
		end
		for index = 1, #jointRecords do
			local record = jointRecords[index]
			local rawID = type(record) == "table" and record.id or nil
			local context = "joint " .. tostring(rawID or index)
			local ok, params = pcall(jointInternal.validateSerializedParams, tempWorld, record, context)
			if not ok then
				fail(tostring(params))
			end
			local jointID = params.id
			if newJointsData[jointID] then
				fail(context .. " is duplicated")
			end
			jointInternal.install(tempWorld, jointID, params)
			if jointID > maxJointID then
				maxJointID = jointID
			end
		end
		if envelope.latestJointID < maxJointID then
			fail("latestJointID is smaller than joint id " .. tostring(maxJointID))
		end
	else
		local oldIDs = worldData.jointIDs or {}
		local oldData = worldData.jointsData or {}
		for i = 1, #oldIDs do
			local jointID = oldIDs[i]
			local sourceJoint = oldData[jointID]
			if sourceJoint then
				local context = "joint " .. tostring(jointID)
				local okExport, record = pcall(jointInternal.exportRecord, sourceJoint, context)
				if not okExport then
					fail(tostring(record))
				end
				local ok, params = pcall(jointInternal.validateSerializedParams, tempWorld, record, context)
				if not ok then
					fail(tostring(params))
				end
				jointInternal.install(tempWorld, jointID, params)
				if jointID > maxJointID then
					maxJointID = jointID
				end
			end
		end
	end
	table_sort(newBodyIDs)
	table_sort(newColliderIDs)
	table_sort(newTriggerIDs)
	for i = 1, #newColliderIDs do
		local colliderID = newColliderIDs[i]
		local colliderData = newCollidersData[colliderID]
		local colliderCache = newColliderCaches[colliderID]
		if colliderData[COLLIDER_DATA_SERIALIZABLE] == true then
			newSerialCollidersSet[colliderID] = true
			newSerialColliderIDs[#newSerialColliderIDs + 1] = colliderID
		end
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		if bodyID ~= 0 then
			local attached = newBodyCaches[bodyID].colliderIDs
			attached[#attached + 1] = colliderID
		end
		if physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			local bodyData = newBodiesData[bodyID]
			local kind = 2
			if broadphase == "hash" then
				kind = 1
			elseif broadphase == "tree" then
				kind = 2
			elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
				kind = 1
			end
			if kind == 1 then
				newHashMap:updateElement(colliderCache.spatialHashMapElementID, aabb[1], aabb[2], aabb[3], aabb[4])
			else
				newTree:updateElement(colliderCache.treeElementID, aabb[1], aabb[2], aabb[3], aabb[4])
			end
			colliderCache.broadphasePlacement = kind
		end
		colliderCache.spatialHashDirty = false
		colliderCache.needUpdateTransform = false
	end
	for i = 1, #newTriggerIDs do
		local triggerID = newTriggerIDs[i]
		local triggerData = newTriggersData[triggerID]
		if triggerData[TRIGGER_DATA_SERIALIZABLE] == true then
			newSerialTriggersSet[triggerID] = true
			newSerialTriggerIDs[#newSerialTriggerIDs + 1] = triggerID
		end
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		if bodyID ~= 0 then
			local attached = newBodyCaches[bodyID].triggerIDs
			attached[#attached + 1] = triggerID
		end
	end
	table_sort(newSerialBodyIDs)
	table_sort(newSerialColliderIDs)
	table_sort(newSerialTriggerIDs)
	local latestBodyID
	if hasFlag(flags, 1) then
		latestBodyID = envelope.latestBodyID
	else
		latestBodyID = worldData.bodyLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 2)) and latestBodyID < maxBodyID then
		latestBodyID = maxBodyID
	end
	local latestColliderID
	if hasFlag(flags, 1) then
		latestColliderID = envelope.latestColliderID
	else
		latestColliderID = worldData.colliderLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 4)) and latestColliderID < maxColliderID then
		latestColliderID = maxColliderID
	end
	local latestTriggerID
	if hasFlag(flags, 1) then
		latestTriggerID = envelope.latestTriggerID
	else
		latestTriggerID = worldData.triggerLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 8)) and latestTriggerID < maxTriggerID then
		latestTriggerID = maxTriggerID
	end
	local latestJointID
	if hasFlag(flags, 1) then
		latestJointID = envelope.latestJointID or 0
	else
		latestJointID = worldData.jointLatestID or 0
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 16)) and latestJointID < maxJointID then
		latestJointID = maxJointID
	end
	worldData.bodiesData = newBodiesData
	worldData.bodyCaches = newBodyCaches
	worldData.bodyIDs = newBodyIDs
	worldData.collidersData = newCollidersData
	worldData.colliderCaches = newColliderCaches
	worldData.colliderIDs = newColliderIDs
	worldData.triggersData = newTriggersData
	worldData.triggerCaches = newTriggerCaches
	worldData.triggerIDs = newTriggerIDs
	worldData.jointsData = newJointsData
	worldData.jointIDs = newJointIDs
	worldData.bodyLatestID = latestBodyID
	worldData.colliderLatestID = latestColliderID
	worldData.triggerLatestID = latestTriggerID
	worldData.jointLatestID = latestJointID
	worldData.serializableBodyIDs = newSerialBodyIDs
	worldData.serializableBodiesSet = newSerialBodiesSet
	worldData.serializableColliderIDs = newSerialColliderIDs
	worldData.serializableCollidersSet = newSerialCollidersSet
	worldData.serializableTriggerIDs = newSerialTriggerIDs
	worldData.serializableTriggersSet = newSerialTriggersSet
	worldData.spatialHashMap = newHashMap
	worldData.broadphaseTree = newTree
	worldData.queryStack = {}
	worldData.queryResults = {}
	worldData.spatialQueryScratch = { seen = {}, stamp = 0 }
	worldData.stepIndex = 0
	worldData.contacts = {}
	worldData.contactCache = {}
	worldData.freeContacts = {}
	worldData.event = physicsInternal.eventNewState()
	worldData.scratchManifold = {
		normalX = 0,
		normalY = 0,
		depth = 0,
		pointCount = 0,
		referenceSide = 0,
		referenceEdge = 0,
		incidentEdge = 0,
		points = {
			{ x = 0, y = 0, depth = 0, featureID = 0 },
			{ x = 0, y = 0, depth = 0, featureID = 0 },
		},
	}
	worldData.iterations = iterations
	worldData.positionIterations = positionIterations
	worldData.positionCorrection = positionCorrection
	worldData.penetrationSlop = penetrationSlop
	worldData.restitutionThreshold = restitutionThreshold
	worldData.subSteps = subSteps
	worldData.fixedStep = fixedStep
	worldData.maxSubSteps = maxSubSteps
	worldData.accumulator = accumulator
	worldData.gravityX = gravityX
	worldData.gravityY = gravityY
	worldData.sleepingEnabled = sleepingEnabled
	worldData.sleepingStayEvents = sleepingStayEvents == true
	worldData.sleepLinearThreshold = sleepLinearThreshold
	worldData.sleepAngularThreshold = sleepAngularThreshold
	worldData.sleepTimeThreshold = sleepTimeThreshold
	worldData.boundary = restoredBoundary
	worldData.broadphase = broadphase
	for i = 1, #newBodyIDs do
		newBodyCaches[newBodyIDs[i]].worldData = worldData
	end
	for i = 1, #newColliderIDs do
		newColliderCaches[newColliderIDs[i]].worldData = worldData
	end
	for i = 1, #newTriggerIDs do
		newTriggerCaches[newTriggerIDs[i]].worldData = worldData
	end
	local newDynamicBodyIDs, newKinematicBodyIDs = {}, {}
	for i = 1, #newBodyIDs do
		local bodyID = newBodyIDs[i]
		local bodyType = newBodiesData[bodyID][BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Dynamic then
			newDynamicBodyIDs[#newDynamicBodyIDs + 1] = bodyID
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			newKinematicBodyIDs[#newKinematicBodyIDs + 1] = bodyID
		end
	end
	worldData.dynamicBodyIDs = newDynamicBodyIDs
	worldData.kinematicBodyIDs = newKinematicBodyIDs
	worldData.staticShapedColliderIDs = {}
	worldData.staticShapedIndex = {}
	worldData.staticShapedColliderCount = 0
	worldData.dirtyColliderIDs = {}
	worldData.dirtyColliderIDsSpare = {}
	worldData.activeColliderIDs = {}
	worldData.boundaryBodyIDs = {}
	worldData.awakeDynamicBodyIDs = {}
	worldData.awakeDynamicIndex = {}
	worldData.movingKinematicBodyIDs = {}
	worldData.movingKinematicIndex = {}
	worldData.pendingForceBodyIDs = {}
	worldData.pendingForceSet = {}
	worldData.activeContactRecords = {}
	worldData.solveContactRecords = {}
	worldData.activeContactStampCounter = 0
	worldData.activeJointRecords = {}
	worldData.activeJointStamp = {}
	worldData.solveJointCount = 0
	worldData.motorJointIDs = {}
	worldData.motorJointSet = {}
	for i = 1, #newBodyIDs do
		local bodyID = newBodyIDs[i]
		local bodyData = newBodiesData[bodyID]
		local bodyCache = newBodyCaches[bodyID]
		local bodyType = bodyData[BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Dynamic then
			if not sleepingEnabled then bodyCache.awake, bodyCache.sleepTime = true, 0 end
			if bodyCache.awake == true then
				worldInternal.addAwakeBody(worldData, bodyID)
			end
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			if
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			then
				worldInternal.addMovingKinematic(worldData, bodyID)
			end
		end
	end
	for jointID in pairs(newJointsData) do
		local joint = newJointsData[jointID]
		if joint.motorEnabled then
			worldData.motorJointSet[jointID] = true
			worldData.motorJointIDs[#worldData.motorJointIDs + 1] = jointID
		end
	end
	worldData.materialValidationDirty = true
	worldData.materialsRevision = nil
	for i = 1, #newColliderIDs do
		local colliderID = newColliderIDs[i]
		local colliderCache = newColliderCaches[colliderID]
		if colliderCache then
			colliderCache.dirtyQueued = false
			colliderCache.contactList = {}
		end
		worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	end
end

--- Serialize a world into a snapshot string using the active serializer backend.
--- Only bodies, colliders, triggers and joints marked serializable are included.
---@param worldID TLP2D.WorldID World ID.
---@param flags? integer Bit mask matching TLP2D.Serializer.WorldFlags (default 31).
---@return string buffer Serialized snapshot.
function TLP2D.World.serialize(worldID, flags)
	local worldData = worldInternal.getDataOrError(worldID)
	flags = physicsInternal.serializerValidateFlags(flags, 2, 2)
	return physicsInternal.serializerEncodeWorld(worldData, flags)
end

--- Restore a world from a snapshot produced by World.serialize. Validation and
--- construction complete before the world is modified, so invalid snapshots
--- leave the target world untouched. Contacts are cleared and idle contacts
--- are discarded; sleep state is restored from the snapshot.
---@param worldID TLP2D.WorldID World ID.
---@param buffer string Serialized snapshot.
---@param flags? integer Bit mask matching TLP2D.Serializer.WorldFlags selecting which saved sections to restore.
---@return integer flags Sections restored.
function TLP2D.World.deserialize(worldID, buffer, flags)
	local worldData = worldInternal.getDataOrError(worldID)
	local requestedFlags
	if flags ~= nil then
		requestedFlags = physicsInternal.serializerValidateFlags(flags, 3, 2)
	end
	local ok, envelope = pcall(physicsInternal.serializerDecodeWorld, buffer)
	if not ok then
		error(tostring(envelope), 2)
	end
	local effectiveFlags = envelope.flags
	if requestedFlags ~= nil then
		local hasFlag = physicsInternal.serializerHasFlag
		local missing = 0
		if hasFlag(requestedFlags, 1) and not hasFlag(envelope.flags, 1) then missing = missing + 1 end
		if hasFlag(requestedFlags, 2) and not hasFlag(envelope.flags, 2) then missing = missing + 2 end
		if hasFlag(requestedFlags, 4) and not hasFlag(envelope.flags, 4) then missing = missing + 4 end
		if hasFlag(requestedFlags, 8) and not hasFlag(envelope.flags, 8) then missing = missing + 8 end
		if hasFlag(requestedFlags, 16) and not hasFlag(envelope.flags, 16) then missing = missing + 16 end
		if missing ~= 0 then
			error(
				"cannot deserialize world: snapshot was not saved with requested flags " .. tostring(missing) .. " (saved flags " .. tostring(envelope.flags) .. ")",
				2
			)
		end
		effectiveFlags = requestedFlags
	end
	worldInternal.restoreWorld(worldData, envelope, effectiveFlags)
	return effectiveFlags
end

--#endregion
