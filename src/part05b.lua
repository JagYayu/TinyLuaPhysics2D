--#region World

-- Private world state and helpers live on this local table, never on the public
-- TLP2D.World module. This keeps helper calls out of the public surface and
-- avoids adding top-level locals to the Lua 5.1 main chunk.
local worldInternal = { latestID = 0, worlds = {} }

--#region Event
--- Event callbacks invoked once per physics substep after collision, trigger
--- and sleep resolution. Replace any field with your own function; restoring
--- the original empty function (or another non-function) disables dispatch.
---@class TLP2D.Event
---@field colliderBegin fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field collider fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field colliderEnd fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field triggerBegin fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field trigger fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field triggerEnd fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field bodyAwake fun(worldID: TLP2D.WorldID, bodyID: TLP2D.BodyID)
---@field bodySleep fun(worldID: TLP2D.WorldID, bodyID: TLP2D.BodyID)
TLP2D.Event = {}

do
	TLP2D.Event = {
		colliderBegin = TLP2D_Utils_emptyFunction,
		collider = TLP2D_Utils_emptyFunction,
		colliderEnd = TLP2D_Utils_emptyFunction,
		triggerBegin = TLP2D_Utils_emptyFunction,
		trigger = TLP2D_Utils_emptyFunction,
		triggerEnd = TLP2D_Utils_emptyFunction,
		bodyAwake = TLP2D_Utils_emptyFunction,
		bodySleep = TLP2D_Utils_emptyFunction,
	}
	local Event = TLP2D.Event
	local Collision = TLP2D.Collision
	local maskOverlap = physicsInternal.layerMaskOverlap
	local colliderEnsureTransform = physicsInternal.colliderEnsureTransform
	local colliderIsAttachedShaped = physicsInternal.colliderIsAttachedShaped
	local triggerEnsureTransform = physicsInternal.triggerEnsureTransform
	local triggerIsAttachedShaped = physicsInternal.triggerIsAttachedShaped
	local dynTreeQueryInto = physicsInternal.dynTreeQueryInto
	local spatialHashMapQueryInto = physicsInternal.spatialHashMapQueryInto
	local checkCircleWithCircle = Collision.checkCircleWithCircle
	local checkPolygonWithPolygon = Collision.checkPolygonWithPolygon
	local intersectPolygonWithCircle = Collision.intersectPolygonWithCircle

	local function newState()
		return {
			colliderPairsCache = {},
			colliderPairsList = {},
			triggerPairsCache = {},
			triggerPairsList = {},
			colliderBegin = {},
			colliderStay = {},
			colliderEnd = {},
			triggerBegin = {},
			triggerStay = {},
			triggerEnd = {},
			bodyAwakeList = {},
			bodySleepList = {},
		}
	end

	local function clearList(list)
		for i = #list, 1, -1 do
			list[i] = nil
		end
	end

	local function resetColliderState(state)
		state.colliderPairsCache = {}
		state.colliderPairsList = {}
		clearList(state.colliderBegin)
		clearList(state.colliderStay)
		clearList(state.colliderEnd)
	end

	local function resetTriggerState(state)
		state.triggerPairsCache = {}
		state.triggerPairsList = {}
		clearList(state.triggerBegin)
		clearList(state.triggerStay)
		clearList(state.triggerEnd)
	end

	local function compareCollider(a, b)
		if a.id1 ~= b.id1 then
			return a.id1 < b.id1
		end
		return a.id2 < b.id2
	end

	local function compareTrigger(a, b)
		if a.triggerID ~= b.triggerID then
			return a.triggerID < b.triggerID
		end
		return a.colliderID < b.colliderID
	end

	local function sortList(list, compare)
		if #list > 1 then
			table_sort(list, compare)
		end
	end

	local function callbackEnabled(callback)
		return type(callback) == "function" and callback ~= TLP2D_Utils_emptyFunction
	end

	local function bodyAwakeForStay(worldData, bodyID)
		if bodyID == 0 then
			return false
		end
		local bodyData = worldData.bodiesData[bodyID]
		if not bodyData or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		local cache = worldData.bodyCaches[bodyID]
		return cache ~= nil and cache.awake == true
	end

	local function shouldEmitStay(worldData, bodyID1, bodyID2)
		if worldData.sleepingStayEvents == true then
			return true
		end
		return bodyAwakeForStay(worldData, bodyID1) or bodyAwakeForStay(worldData, bodyID2)
	end

	local function dispatchBodyEventList(worldData, state, list, field)
		local count = #list
		if count == 0 then
			return
		end
		for i = 1, count do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local callback = Event[field]
			if callbackEnabled(callback) then
				local bodyID = list[i]
				local bodyData = worldData.bodiesData[bodyID]
				if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
					callback(worldData.id, bodyID)
				end
			end
		end
		clearList(list)
	end

	local function colliderCallbacksEnabled()
		return callbackEnabled(Event.colliderBegin) or callbackEnabled(Event.collider) or callbackEnabled(Event.colliderEnd)
	end

	local function removeColliderPairRecord(state, record)
		local pairsCache, pairsList = state.colliderPairsCache, state.colliderPairsList
		local inner = pairsCache[record.id1]
		if inner and inner[record.id2] == record then
			inner[record.id2] = nil
		end
		local pos = record.pairsIndex
		if pos and pairsList[pos] == record then
			local last = pairsList[#pairsList]
			pairsList[pos] = last
			pairsList[#pairsList] = nil
			if last ~= record then
				last.pairsIndex = pos
			end
		else
			for i = #pairsList, 1, -1 do
				if pairsList[i] == record then
					local last = pairsList[#pairsList]
					pairsList[i] = last
					pairsList[#pairsList] = nil
					if last ~= record then
						last.pairsIndex = i
					end
					break
				end
			end
		end
		record.pairsIndex = nil
	end

	local function queueColliderEndRecord(state, record)
		if callbackEnabled(Event.colliderEnd) then
			state.colliderEnd[#state.colliderEnd + 1] = record
		end
	end

	local function eventColliderContactRemoved(worldData, contact)
		local state = worldData.event
		if not state then
			return
		end
		local id1, id2 = contact.colliderID1, contact.colliderID2
		if id1 > id2 then
			id1, id2 = id2, id1
		end
		local inner = state.colliderPairsCache[id1]
		local record = inner and inner[id2]
		if record then
			removeColliderPairRecord(state, record)
			queueColliderEndRecord(state, record)
		end
	end

	local function eventColliderReset(worldData)
		local state = worldData.event
		if not state then
			return
		end
		local pairsList = state.colliderPairsList
		for i = 1, #pairsList do
			local record = pairsList[i]
			record.pairsIndex = nil
			queueColliderEndRecord(state, record)
		end
		state.colliderPairsCache = {}
		state.colliderPairsList = {}
	end

	local function detectColliderEvents(worldData, state, stepIndex)
		local beginList, stayList = state.colliderBegin, state.colliderStay
		clearList(beginList)
		clearList(stayList)
		local pairsCache, pairsList = state.colliderPairsCache, state.colliderPairsList
		local contacts = worldData.activeContactRecords
		if worldData.sleepingStayEvents or not contacts then
			contacts = worldData.contacts
		end
		for i = 1, #contacts do
			local contact = contacts[i]
			if contact and contact.active then
				local id1, id2 = contact.colliderID1, contact.colliderID2
				local bodyID1, bodyID2 = contact.bodyID1, contact.bodyID2
				if id1 > id2 then
					id1, id2 = id2, id1
					bodyID1, bodyID2 = bodyID2, bodyID1
				end
				local inner = pairsCache[id1]
				if not inner then
					inner = {}
					pairsCache[id1] = inner
				end
				local record = inner[id2]
				if not record then
					record = {
						id1 = id1,
						id2 = id2,
						bodyID1 = bodyID1,
						bodyID2 = bodyID2,
						seenStep = stepIndex,
					}
					inner[id2] = record
					local count = #pairsList + 1
					pairsList[count] = record
					record.pairsIndex = count
					beginList[#beginList + 1] = record
				elseif record.seenStep ~= stepIndex then
					record.seenStep = stepIndex
					record.bodyID1 = bodyID1
					record.bodyID2 = bodyID2
					if shouldEmitStay(worldData, bodyID1, bodyID2) then
						stayList[#stayList + 1] = record
					end
				end
			end
		end
		sortList(beginList, compareCollider)
		sortList(stayList, compareCollider)
		sortList(state.colliderEnd, compareCollider)
	end

	local function shapesOverlap(triggerShape, triggerShapeData, triggerCache, colliderData, colliderCache)
		local colliderShape = colliderData[COLLIDER_DATA_SHAPE]
		local colliderShapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		return physicsInternal.strictShapeOverlap(triggerShape, triggerShapeData, triggerCache, colliderShape, colliderShapeData, colliderCache)
	end

	local function tryTriggerCandidate(
		worldData,
		state,
		stepIndex,
		triggerID,
		triggerBodyID,
		triggerMask,
		triggerShape,
		triggerShapeData,
		triggerCache,
		triggerAABB,
		colliderID
	)
		local colliderData = worldData.collidersData[colliderID]
		local colliderCache = worldData.colliderCaches[colliderID]
		if not colliderData or not colliderCache then
			return
		end
		if not colliderIsAttachedShaped(colliderData, colliderCache) then
			return
		end
		local otherBodyID = colliderData[COLLIDER_DATA_BODY]
		if otherBodyID == triggerBodyID then
			return
		end
		if not maskOverlap(triggerMask, colliderData[COLLIDER_DATA_LAYER_MASK]) then
			return
		end
		local pairsCache = state.triggerPairsCache
		local inner = pairsCache[triggerID]
		local existing = inner and inner[colliderID] or nil
		if existing and existing.seenStep == stepIndex then
			return
		end
		local colliderAABB = colliderEnsureTransform(colliderData, colliderCache)
		if not Collision.checkAABB(triggerAABB, colliderAABB) then
			return
		end
		if not shapesOverlap(triggerShape, triggerShapeData, triggerCache, colliderData, colliderCache) then
			return
		end
		if not inner then
			inner = {}
			pairsCache[triggerID] = inner
		end
		if existing then
			existing.seenStep = stepIndex
			existing.triggerBodyID = triggerBodyID
			existing.bodyID = otherBodyID
			if shouldEmitStay(worldData, triggerBodyID, otherBodyID) then
				local stayList = state.triggerStay
				stayList[#stayList + 1] = existing
			end
		else
			local record = {
				triggerID = triggerID,
				colliderID = colliderID,
				triggerBodyID = triggerBodyID,
				bodyID = otherBodyID,
				seenStep = stepIndex,
			}
			inner[colliderID] = record
			local pairsList = state.triggerPairsList
			pairsList[#pairsList + 1] = record
			local beginList = state.triggerBegin
			beginList[#beginList + 1] = record
		end
	end

	local function detectTriggerEvents(worldData, state, stepIndex)
		local beginList, stayList, endList = state.triggerBegin, state.triggerStay, state.triggerEnd
		clearList(beginList)
		clearList(stayList)
		clearList(endList)
		worldInternal.syncDirtyColliders(worldData)
		local triggerIDs = worldData.triggerIDs
		local triggersData = worldData.triggersData
		local triggerCaches = worldData.triggerCaches
		local broadphaseTree = worldData.broadphaseTree
		local spatialHashMap = worldData.spatialHashMap
		local queryStack = worldData.queryStack
		local queryResults = worldData.queryResults
		local spatialQueryScratch = worldData.spatialQueryScratch
		for i = 1, #triggerIDs do
			local triggerID = triggerIDs[i]
			local triggerData = triggersData[triggerID]
			local triggerCache = triggerCaches[triggerID]
			if triggerData and triggerCache and triggerIsAttachedShaped(triggerData, triggerCache) then
				local aabb = triggerEnsureTransform(triggerData, triggerCache)
				local minX, minY, maxX, maxY = aabb[1], aabb[2], aabb[3], aabb[4]
				local triggerBodyID = triggerData[TRIGGER_DATA_BODY]
				local triggerMask = triggerData[TRIGGER_DATA_LAYER_MASK]
				local triggerShape = triggerData[TRIGGER_DATA_SHAPE]
				local triggerShapeData = triggerData[TRIGGER_DATA_SHAPE_DATA]
				local count = dynTreeQueryInto(broadphaseTree, minX, minY, maxX, maxY, queryStack, queryResults)
				for c = 1, count do
					tryTriggerCandidate(
						worldData,
						state,
						stepIndex,
						triggerID,
						triggerBodyID,
						triggerMask,
						triggerShape,
						triggerShapeData,
						triggerCache,
						aabb,
						queryResults[c].customData
					)
					queryResults[c] = nil
				end
				count = spatialHashMapQueryInto(
					spatialHashMap,
					minX,
					minY,
					maxX,
					maxY,
					spatialQueryScratch,
					queryResults
				)
				for c = 1, count do
					tryTriggerCandidate(
						worldData,
						state,
						stepIndex,
						triggerID,
						triggerBodyID,
						triggerMask,
						triggerShape,
						triggerShapeData,
						triggerCache,
						aabb,
						queryResults[c].customData
					)
					queryResults[c] = nil
				end
			end
		end
		local pairsList = state.triggerPairsList
		local pairsCache = state.triggerPairsCache
		for i = #pairsList, 1, -1 do
			local record = pairsList[i]
			if record.seenStep ~= stepIndex then
				endList[#endList + 1] = record
				local inner = pairsCache[record.triggerID]
				if inner then
					inner[record.colliderID] = nil
				end
				pairsList[i] = pairsList[#pairsList]
				pairsList[#pairsList] = nil
			end
		end
		sortList(beginList, compareTrigger)
		sortList(stayList, compareTrigger)
		sortList(endList, compareTrigger)
	end

	local function dispatchColliderList(worldData, state, list, field)
		local count = #list
		if count == 0 then
			return
		end
		for i = 1, count do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local callback = Event[field]
			if callbackEnabled(callback) then
				local record = list[i]
				local colliderData1 = worldData.collidersData[record.id1]
				local colliderData2 = worldData.collidersData[record.id2]
				if
					colliderData1
					and colliderData2
					and colliderData1[COLLIDER_DATA_BODY] == record.bodyID1
					and colliderData2[COLLIDER_DATA_BODY] == record.bodyID2
					then
					callback(worldData.id, record.bodyID1, record.id1, record.bodyID2, record.id2)
				end
			end
		end
	end

	local function dispatchTriggerList(worldData, state, list, field)
		local count = #list
		if count == 0 then
			return
		end
		for i = 1, count do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local callback = Event[field]
			if callbackEnabled(callback) then
				local record = list[i]
				local triggerData = worldData.triggersData[record.triggerID]
				local colliderData = worldData.collidersData[record.colliderID]
				if
					triggerData
					and colliderData
					and triggerData[TRIGGER_DATA_BODY] == record.triggerBodyID
					and colliderData[COLLIDER_DATA_BODY] == record.bodyID
					then
					callback(
						worldData.id,
						record.triggerBodyID,
						record.triggerID,
						record.bodyID,
						record.colliderID
					)
				end
			end
		end
	end

	local function step(worldData)
		local state = worldData.event
		if not state then
			return
		end
		local stepIndex = worldData.stepIndex
		local bodyEnabled = callbackEnabled(Event.bodyAwake) or callbackEnabled(Event.bodySleep)
		if bodyEnabled or state.bodyAwakeList[1] ~= nil or state.bodySleepList[1] ~= nil then
			dispatchBodyEventList(worldData, state, state.bodySleepList, "bodySleep")
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			dispatchBodyEventList(worldData, state, state.bodyAwakeList, "bodyAwake")
		end
		if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
			return
		end
		local colliderEnabled = callbackEnabled(Event.colliderBegin)
			or callbackEnabled(Event.collider)
			or callbackEnabled(Event.colliderEnd)
		if colliderEnabled then
			detectColliderEvents(worldData, state, stepIndex)
			dispatchColliderList(worldData, state, state.colliderBegin, "colliderBegin")
			dispatchColliderList(worldData, state, state.colliderStay, "collider")
			dispatchColliderList(worldData, state, state.colliderEnd, "colliderEnd")
			clearList(state.colliderEnd)
		elseif state.colliderPairsList[1] ~= nil then
			resetColliderState(state)
		end
		if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
			return
		end
		local triggerEnabled = callbackEnabled(Event.triggerBegin)
			or callbackEnabled(Event.trigger)
			or callbackEnabled(Event.triggerEnd)
		if triggerEnabled then
			detectTriggerEvents(worldData, state, stepIndex)
			dispatchTriggerList(worldData, state, state.triggerBegin, "triggerBegin")
			dispatchTriggerList(worldData, state, state.triggerStay, "trigger")
			dispatchTriggerList(worldData, state, state.triggerEnd, "triggerEnd")
		elseif state.triggerPairsList[1] ~= nil then
			resetTriggerState(state)
		end
	end

	physicsInternal.eventNewState = newState
	physicsInternal.eventStep = step
	physicsInternal.eventColliderContactRemoved = eventColliderContactRemoved
	physicsInternal.eventColliderReset = eventColliderReset
end
--#endregion

--- World module: creates independent physics worlds and exposes body, collider,
--- trigger, solver, timestep, sleep, boundary, spatial-hash and serialization APIs.
---@class TLP2D.World
TLP2D.World = {}

--- Default velocity-solver iterations per physics substep.
---@type integer
TLP2D.World.DefaultVelocityIterations = 8
--- Default number of equal physics substeps per advance (step/fixed tick).
---@type integer
TLP2D.World.DefaultSubSteps = 1
--- Default fixed timestep in seconds (1/60).
---@type number
TLP2D.World.DefaultFixedTimeStep = 1 / 60
--- Default maximum number of fixed steps executed by one tick call.
---@type integer
TLP2D.World.DefaultMaxSubSteps = 8
--- Default linear speed threshold below which a body counts as low-motion.
---@type number
TLP2D.World.DefaultSleepLinearThreshold = 0.05
--- Default angular speed threshold below which a body counts as low-motion.
---@type number
TLP2D.World.DefaultSleepAngularThreshold = 0.05
--- Default seconds of continuous low motion before an island sleeps.
---@type number
TLP2D.World.DefaultSleepTimeThreshold = 0.25
--- Default position-correction iterations per physics substep.
---@type integer
TLP2D.World.DefaultPositionIterations = 4
--- Default fraction of remaining penetration corrected per position iteration.
---@type number
TLP2D.World.DefaultPositionCorrection = 0.8
--- Default tolerated penetration depth for the position solver.
---@type number
TLP2D.World.DefaultPenetrationSlop = 0.005
--- Default approach-speed threshold below which restitution is suppressed.
---@type number
TLP2D.World.DefaultRestitutionThreshold = 0.5

function worldInternal.getDataOrError(worldID, extraLevel)
	local worldData = worldInternal.worlds[worldID]
	if worldData then
		return worldData
	end
	error(
		string_format("bad argument #1 'worldID': world %s is not a physics world", tostring(worldID)),
		3 + (extraLevel or 0)
	)
end

function worldInternal.queueBodySleepEvent(worldData, bodyID, awake)
	local state = worldData.event
	if not state then
		return
	end
	local list = awake and state.bodyAwakeList or state.bodySleepList
	if list then
		list[#list + 1] = bodyID
	end
end

function worldInternal.clearRecordList(list)
	if not list then
		return
	end
	for i = #list, 1, -1 do
		list[i] = nil
	end
end

function worldInternal.addAwakeBody(worldData, bodyID)
	local list = worldData.awakeDynamicBodyIDs
	local index = worldData.awakeDynamicIndex
	if not list then
		list = {}
		worldData.awakeDynamicBodyIDs = list
	end
	if not index then
		index = {}
		worldData.awakeDynamicIndex = index
	end
	if not index[bodyID] then
		local count = #list + 1
		list[count] = bodyID
		index[bodyID] = count
	end
end

function worldInternal.removeAwakeBody(worldData, bodyID)
	local index = worldData.awakeDynamicIndex
	local pos = index and index[bodyID]
	if not pos then
		return
	end
	local list = worldData.awakeDynamicBodyIDs
	local last = list[#list]
	list[pos] = last
	list[#list] = nil
	index[bodyID] = nil
	if last ~= bodyID then
		index[last] = pos
	end
end

function worldInternal.addMovingKinematic(worldData, bodyID)
	local list = worldData.movingKinematicBodyIDs
	local index = worldData.movingKinematicIndex
	if not list then
		list = {}
		worldData.movingKinematicBodyIDs = list
	end
	if not index then
		index = {}
		worldData.movingKinematicIndex = index
	end
	if not index[bodyID] then
		local count = #list + 1
		list[count] = bodyID
		index[bodyID] = count
	end
end

function worldInternal.removeMovingKinematic(worldData, bodyID)
	local index = worldData.movingKinematicIndex
	local pos = index and index[bodyID]
	if not pos then
		return
	end
	local list = worldData.movingKinematicBodyIDs
	local last = list[#list]
	list[pos] = last
	list[#list] = nil
	index[bodyID] = nil
	if last ~= bodyID then
		index[last] = pos
	end
end

function worldInternal.updateKinematicMotion(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	if not bodyData or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Kinematic then
		return
	end
	if
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
		or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
		or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
	then
		worldInternal.addMovingKinematic(worldData, bodyID)
	else
		worldInternal.removeMovingKinematic(worldData, bodyID)
	end
end

function worldInternal.markPendingForce(worldData, bodyID)
	local set = worldData.pendingForceSet
	local list = worldData.pendingForceBodyIDs
	if not set then
		set = {}
		worldData.pendingForceSet = set
	end
	if not list then
		list = {}
		worldData.pendingForceBodyIDs = list
	end
	if not set[bodyID] then
		set[bodyID] = true
		list[#list + 1] = bodyID
	end
end

function worldInternal.removePendingForce(worldData, bodyID)
	local set = worldData.pendingForceSet
	if not set or not set[bodyID] then
		return
	end
	set[bodyID] = nil
	local list = worldData.pendingForceBodyIDs
	for i = #list, 1, -1 do
		if list[i] == bodyID then
			list[i] = list[#list]
			list[#list] = nil
			break
		end
	end
end

function worldInternal.markSleepingBodyContacts(worldData, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyCache then
		return
	end
	local colliderIDs = bodyCache.colliderIDs
	local colliderCaches = worldData.colliderCaches
	for i = 1, #colliderIDs do
		local colliderCache = colliderCaches[colliderIDs[i]]
		local contacts = colliderCache and colliderCache.contactList
		if contacts then
			for k = 1, #contacts do
				local contact = contacts[k]
				if contact.active then
					local bodyData1, bodyData2 = contact.bodyData1, contact.bodyData2
					local cache1, cache2 = contact.cache1, contact.cache2
					local awake1 = bodyData1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1.awake
					local awake2 = bodyData2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2.awake
					if not awake1 and not awake2 then
						contact.solve = false
					end
				end
			end
		end
	end
	local jointIDs = bodyCache.jointIDs
	local jointsData = worldData.jointsData
	if jointsData and jointIDs then
		for i = 1, #jointIDs do
			local joint = jointsData[jointIDs[i]]
			if joint then
				local bodyData1 = joint.bodyID1 ~= 0 and worldData.bodiesData[joint.bodyID1] or nil
				local bodyData2 = joint.bodyID2 ~= 0 and worldData.bodiesData[joint.bodyID2] or nil
				local cache1 = joint.bodyID1 ~= 0 and worldData.bodyCaches[joint.bodyID1] or nil
				local cache2 = joint.bodyID2 ~= 0 and worldData.bodyCaches[joint.bodyID2] or nil
				local awake1 = bodyData1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1.awake
				local awake2 = bodyData2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2.awake
				if not awake1 and not awake2 then
					joint.solve = false
					joint.lastSolvedStep = -1
				end
			end
		end
	end
end

function worldInternal.wakeBodyCache(bodyCache)
	bodyCache.awake = true
	bodyCache.sleepTime = 0
end

--- Wake a dynamic body by ID, queueing Event.bodyAwake only on a real
--- asleep -> awake transition. Returns true when the body was woken.
function worldInternal.wakeBodyByID(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return false
	end
	if bodyCache.awake ~= true then
		bodyCache.awake = true
		bodyCache.sleepTime = 0
		worldInternal.addAwakeBody(worldData, bodyID)
		worldInternal.queueBodySleepEvent(worldData, bodyID, true)
	else
		bodyCache.sleepTime = 0
		worldInternal.addAwakeBody(worldData, bodyID)
	end
	return true
end

--- Put a dynamic body to sleep by ID. Queues Event.bodySleep only when it was
--- awake before. When zeroVelocity is true its velocities are zeroed.
function worldInternal.sleepBodyByID(worldData, bodyID, zeroVelocity)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return false
	end
	if bodyCache.awake == true then
		bodyCache.awake = false
		bodyCache.sleepTime = 0
		worldInternal.removeAwakeBody(worldData, bodyID)
		worldInternal.queueBodySleepEvent(worldData, bodyID, false)
	else
		worldInternal.removeAwakeBody(worldData, bodyID)
		bodyCache.sleepTime = 0
	end
	worldInternal.markSleepingBodyContacts(worldData, bodyID)
	if zeroVelocity then
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = 0
	end
	return true
end

function worldInternal.wakeBody(worldData, bodyID)
	return worldInternal.wakeBodyByID(worldData, bodyID)
end

function worldInternal.wakeAllDynamic(worldData)
	local dynamicBodyIDs = worldData.dynamicBodyIDs
	if not dynamicBodyIDs then
		return
	end
	for i = 1, #dynamicBodyIDs do
		worldInternal.wakeBodyByID(worldData, dynamicBodyIDs[i])
	end
end

function worldInternal.wakeBodyOrAll(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeBodyByID(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Collect the dynamic bodies connected to bodyID through active contacts and
--- joints. For an awake dynamic target this returns an empty set: its island is
--- already awake by the per-step island union, so wake propagation is skipped.
function worldInternal.collectBodyWakeIsland(worldData, bodyID)
	local wake = {}
	local bodiesData = worldData.bodiesData
	local bodyData = bodiesData[bodyID]
	if not bodyData then
		return wake
	end
	local bodyType = bodyData[BODY_DATA_TYPE]
	if bodyType == TLP2D_Body_Type_Dynamic then
		local cache = worldData.bodyCaches[bodyID]
		if cache and cache.awake == true then
			return wake
		end
	elseif bodyType ~= TLP2D_Body_Type_Static and bodyType ~= TLP2D_Body_Type_Kinematic then
		return wake
	end
	local function addDynamic(id)
		if id == 0 or wake[id] then
			return false
		end
		local data = bodiesData[id]
		if not data or data[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		wake[id] = true
		return true
	end
	if bodyType == TLP2D_Body_Type_Dynamic then
		addDynamic(bodyID)
	else
		local cache = worldData.bodyCaches[bodyID]
		local colliderIDs = cache and cache.colliderIDs
		if colliderIDs then
			for i = 1, #colliderIDs do
				local cid = colliderIDs[i]
				local colliderData = worldData.collidersData[cid]
				local colliderCache = worldData.colliderCaches[cid]
				if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
					local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
					worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
				end
			end
		end
	end
	local contacts = worldData.contacts
	local jointsData = worldData.jointsData
	local jointIDs = worldData.jointIDs
	if bodyType ~= TLP2D_Body_Type_Dynamic then
		for i = 1, #contacts do
			local contact = contacts[i]
			if contact.bodyID1 == bodyID then
				addDynamic(contact.bodyID2)
			elseif contact.bodyID2 == bodyID then
				addDynamic(contact.bodyID1)
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					if joint.bodyID1 == bodyID then
						addDynamic(joint.bodyID2)
					elseif joint.bodyID2 == bodyID then
						addDynamic(joint.bodyID1)
					end
				end
			end
		end
	end
	local changed = true
	while changed do
		changed = false
		for i = 1, #contacts do
			local contact = contacts[i]
			local b1, b2 = contact.bodyID1, contact.bodyID2
			if wake[b1] then
				if addDynamic(b2) then changed = true end
			elseif wake[b2] then
				if addDynamic(b1) then changed = true end
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					local b1, b2 = joint.bodyID1, joint.bodyID2
					if wake[b1] then
						if addDynamic(b2) then changed = true end
					elseif wake[b2] then
						if addDynamic(b1) then changed = true end
					end
				end
			end
		end
	end
	return wake
end

--- Wake all dynamic bodies overlapping bodyID's current shaped colliders.
function worldInternal.collectBodyOverlapWake(worldData, bodyID)
	local wake = {}
	local cache = worldData.bodyCaches[bodyID]
	if not cache then
		return wake
	end
	local colliderIDs = cache.colliderIDs
	for i = 1, #colliderIDs do
		local cid = colliderIDs[i]
		local colliderData = worldData.collidersData[cid]
		local colliderCache = worldData.colliderCaches[cid]
		if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
		end
	end
	return wake
end

--- Prepare a wake set for a body pose mutation. Dynamic awake bodies skip the
--- graph scan; sleeping dynamics and static/kinematic bodies collect their
--- connected sleeping contact/joint island before contacts are reset.
function worldInternal.wakeForBodyMutation(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache then
		return {}, false
	end
	local needsOverlap = bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic or bodyCache.awake ~= true
	local wake = worldInternal.collectBodyWakeIsland(worldData, bodyID)
	return wake, needsOverlap
end

function worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
	worldInternal.wakeBodySet(worldData, wake)
	if needsOverlap then
		local overlapWake = worldInternal.collectBodyOverlapWake(worldData, bodyID)
		worldInternal.wakeBodySet(worldData, overlapWake)
	end
	worldInternal.wakeBodyByID(worldData, bodyID)
end

physicsInternal.wakeJointBodies = function(worldData, joint)
	local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
	if bodyID1 ~= 0 then
		worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID1))
		worldInternal.wakeBodyByID(worldData, bodyID1)
	end
	if bodyID2 ~= 0 then
		worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID2))
		worldInternal.wakeBodyByID(worldData, bodyID2)
	end
end

--- Wake a sleeping dynamic target's connected island before forces/impulses or
--- velocity edits. Already-awake bodies skip graph traversal.
function worldInternal.wakeForForce(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return
	end
	if bodyCache.awake ~= true then
		local wake = worldInternal.collectBodyWakeIsland(worldData, bodyID)
		worldInternal.wakeBodySet(worldData, wake)
	end
	worldInternal.wakeBodyByID(worldData, bodyID)
end

function worldInternal.markBodyMassDirty(bodyCache)
	bodyCache.needUpdateMass = true
	bodyCache.needUpdateAngularMass = true
end

function worldInternal.markBodyGeometryDirty(bodyCache)
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.markBodyMassDirty(bodyCache)
end

function worldInternal.resetContacts(worldData)
	if physicsInternal.eventColliderReset then
		physicsInternal.eventColliderReset(worldData)
	end
	local contacts = worldData.contacts
	if contacts then
		local colliderCaches = worldData.colliderCaches
		for i = 1, #contacts do
			local contact = contacts[i]
			contact.active = false
			contact.contactIndex = nil
			contact.colliderIndex1 = nil
			contact.colliderIndex2 = nil
			local cache1 = colliderCaches[contact.colliderID1]
			local cache2 = colliderCaches[contact.colliderID2]
			if cache1 then
				cache1.contactList = {}
			end
			if cache2 then
				cache2.contactList = {}
			end
		end
	end
	worldData.contacts = {}
	worldData.contactCache = {}
	worldInternal.clearRecordList(worldData.activeContactRecords)
	worldInternal.clearRecordList(worldData.solveContactRecords)
end

--- Collect dynamic body IDs whose colliders overlap an AABB in the current
--- broadphase (both structures are queried so hash, tree and hybrid modes work).
function worldInternal.collectOverlappingDynamicBodies(worldData, minX, minY, maxX, maxY, outSet)
	local collidersData = worldData.collidersData
	local bodiesData = worldData.bodiesData
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	local queryResults = worldData.queryResults
	local function addCollider(otherID)
		if not otherID then return end
		local otherData = collidersData[otherID]
		if not otherData then return end
		local otherBodyID = otherData[COLLIDER_DATA_BODY]
		if otherBodyID == 0 then return end
		local otherBody = bodiesData[otherBodyID]
		if otherBody and otherBody[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
			outSet[otherBodyID] = true
		end
	end
	if spatialHashMap then
		local count = physicsInternal.spatialHashMapQueryInto(
			spatialHashMap,
			minX,
			minY,
			maxX,
			maxY,
			worldData.spatialQueryScratch,
			queryResults
		)
		for c = 1, count do
			addCollider(queryResults[c].customData)
			queryResults[c] = nil
		end
	end
	if broadphaseTree then
		local count = physicsInternal.dynTreeQueryInto(
			broadphaseTree,
			minX,
			minY,
			maxX,
			maxY,
			worldData.queryStack,
			queryResults
		)
		for c = 1, count do
			addCollider(queryResults[c].customData)
			queryResults[c] = nil
		end
	end
end

--- Gather the dynamic contact/joint island touched by a collider before its
--- geometry or body binding changes. Must run before resetContacts clears the
--- contact graph. oldAABB is the collider's AABB before the mutation (if shaped).
function worldInternal.collectColliderWakeIsland(worldData, colliderID, bodyID, oldMinX, oldMinY, oldMaxX, oldMaxY)
	local wake = {}
	if bodyID == 0 then return wake end
	local bodiesData = worldData.bodiesData
	local owner = bodiesData[bodyID]
	if not owner or owner[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return wake
	end
	local function addBody(id)
		if id == 0 or wake[id] then return false end
		local data = bodiesData[id]
		if not data or data[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		wake[id] = true
		return true
	end
	addBody(bodyID)
	local contacts = worldData.contacts
	for i = 1, #contacts do
		local contact = contacts[i]
		if
			contact.colliderID1 == colliderID
			or contact.colliderID2 == colliderID
			or contact.bodyID1 == bodyID
			or contact.bodyID2 == bodyID
		then
			addBody(contact.bodyID1)
			addBody(contact.bodyID2)
		end
	end
	if oldMinX and oldMinY and oldMaxX and oldMaxY then
		worldInternal.collectOverlappingDynamicBodies(worldData, oldMinX, oldMinY, oldMaxX, oldMaxY, wake)
	end
	local changed = true
	local jointsData = worldData.jointsData
	local jointIDs = worldData.jointIDs
	while changed do
		changed = false
		for i = 1, #contacts do
			local contact = contacts[i]
			local b1, b2 = contact.bodyID1, contact.bodyID2
			if wake[b1] then
				if addBody(b2) then changed = true end
			elseif wake[b2] then
				if addBody(b1) then changed = true end
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					local b1, b2 = joint.bodyID1, joint.bodyID2
					if wake[b1] then
						if addBody(b2) then changed = true end
					elseif wake[b2] then
						if addBody(b1) then changed = true end
					end
				end
			end
		end
	end
	return wake
end

function worldInternal.wakeBodySet(worldData, wake)
	for bodyID in pairs(wake) do
		worldInternal.wakeBodyByID(worldData, bodyID)
	end
end

function worldInternal.wakeBodiesOverlappingCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if
		not colliderData
		or not colliderCache
		or not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
	then
		return {}
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	local wake = {}
	worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
	return wake
end

local function colliderOldAABB(colliderData, colliderCache)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return nil
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end
worldInternal.colliderOldAABB = colliderOldAABB

function worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	local minX, minY, maxX, maxY = colliderOldAABB(colliderData, colliderCache)
	return worldInternal.collectColliderWakeIsland(worldData, colliderID, bodyID, minX, minY, maxX, maxY)
end

function worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	worldInternal.wakeBodySet(worldData, wake)
	local newWake = worldInternal.wakeBodiesOverlappingCollider(worldData, colliderID)
	worldInternal.wakeBodySet(worldData, newWake)
end

function worldInternal.clearPendingForces(worldData)
	local bodyCaches = worldData.bodyCaches
	local pendingForceBodyIDs = worldData.pendingForceBodyIDs
	local pendingForceSet = worldData.pendingForceSet
	if not pendingForceBodyIDs then
		return
	end
	for i = 1, #pendingForceBodyIDs do
		local bodyID = pendingForceBodyIDs[i]
		local cache = bodyCaches[bodyID]
		if cache then
			cache.forceX = 0
			cache.forceY = 0
			cache.torque = 0
		end
		if pendingForceSet then
			pendingForceSet[bodyID] = nil
		end
		pendingForceBodyIDs[i] = nil
	end
end

function worldInternal.deactivatePairContacts(worldData, bodyID1, bodyID2)
	local contacts = worldData.contacts
	for i = #contacts, 1, -1 do
		local contact = contacts[i]
		if (contact.bodyID1 == bodyID1 and contact.bodyID2 == bodyID2) or (contact.bodyID1 == bodyID2 and contact.bodyID2 == bodyID1) then
			worldInternal.deactivateContact(worldData, contact)
		end
	end
end

function worldInternal.resetBodyContacts(worldData, bodyID)
	local contacts = worldData.contacts
	for i = #contacts, 1, -1 do
		local contact = contacts[i]
		if contact.bodyID1 == bodyID or contact.bodyID2 == bodyID then
			worldInternal.deactivateContact(worldData, contact)
			local lowerCache = worldData.contactCache[contact.colliderID1]
			if lowerCache then
				lowerCache[contact.colliderID2] = nil
				if next(lowerCache) == nil then
					worldData.contactCache[contact.colliderID1] = nil
				end
			end
		end
	end
end

function worldInternal.assertCollidersHaveMaterials(worldData)
	local revision = physicsInternal.materialsRevision or 0
	if not worldData.materialValidationDirty and worldData.materialsRevision == revision then
		return
	end
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local colliderIDs = worldData.colliderIDs
	for i = 1, #colliderIDs do
		local colliderID = colliderIDs[i]
		local colliderData = collidersData[colliderID]
		local colliderCache = colliderCaches[colliderID]
		if
			colliderData
			and colliderCache
			and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
		then
			local materialID = colliderData[COLLIDER_DATA_MATERIAL]
			if not materials[materialID] then
				if materialID == 0 then
					error(
						string_format(
							"cannot simulate: collider %d on body %d has no material; assign one with World.setColliderMaterial(worldID, colliderID, material) or Material.setDefaultMaterial before stepping",
							colliderID,
							colliderData[COLLIDER_DATA_BODY]
						),
						0
					)
				end
				error(
					string_format(
						"cannot simulate: collider %d on body %d references unknown material id %s; assign a registered material with World.setColliderMaterial",
						colliderID,
						colliderData[COLLIDER_DATA_BODY],
						tostring(materialID)
					),
					0
				)
			end
		end
	end
	worldData.materialValidationDirty = false
	worldData.materialsRevision = revision
end

function worldInternal.removeColliderFromBroadphase(worldData, colliderCache)
	local hash = worldData.spatialHashMap
	local tree = worldData.broadphaseTree
	if colliderCache.spatialHashMapElementID and hash then
		hash:removeElement(colliderCache.spatialHashMapElementID)
		colliderCache.spatialHashMapElementID = nil
	end
	if colliderCache.treeElementID and tree then
		tree:removeElement(colliderCache.treeElementID)
		colliderCache.treeElementID = nil
	end
	colliderCache.broadphasePlacement = 0
end

function worldInternal.syncColliderBroadphase(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if not colliderData or not colliderCache then
		return
	end
	local mode = worldData.broadphase
	local targetKind = 0
	if physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
		if mode == "tree" then
			targetKind = 2
		elseif mode == "hash" then
			targetKind = 1
		elseif bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
			targetKind = 1
		else
			targetKind = 2
		end
	end
	local currentKind = colliderCache.broadphasePlacement or 0
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	if currentKind ~= targetKind then
		if currentKind == 1 and spatialHashMap and colliderCache.spatialHashMapElementID then
			spatialHashMap:updateElement(colliderCache.spatialHashMapElementID)
		elseif currentKind == 2 and broadphaseTree and colliderCache.treeElementID then
			broadphaseTree:updateElement(colliderCache.treeElementID)
		end
		colliderCache.broadphasePlacement = targetKind
	end
	if targetKind == 1 then
		if spatialHashMap and colliderCache.spatialHashMapElementID then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			spatialHashMap:updateElement(
				colliderCache.spatialHashMapElementID,
				aabb[1],
				aabb[2],
				aabb[3],
				aabb[4]
			)
		end
	elseif targetKind == 2 then
		if broadphaseTree and colliderCache.treeElementID then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			broadphaseTree:updateElement(
				colliderCache.treeElementID,
				aabb[1],
				aabb[2],
				aabb[3],
				aabb[4]
			)
		end
	end
	colliderCache.spatialHashDirty = false
	colliderCache.dirtyQueued = false
end

function worldInternal.syncDirtyColliders(worldData)
	local list = worldData.dirtyColliderIDs
	if not list or #list == 0 then
		return
	end
	local spare = worldData.dirtyColliderIDsSpare
	if not spare then
		spare = {}
	end
	worldData.dirtyColliderIDs = spare
	worldData.dirtyColliderIDsSpare = list
	local colliderCaches = worldData.colliderCaches
	local count = #list
	for i = 1, count do
		local colliderID = list[i]
		local colliderCache = colliderCaches[colliderID]
		if colliderCache then
			colliderCache.dirtyQueued = false
			if colliderCache.spatialHashDirty or colliderCache.needUpdateTransform then
				worldInternal.syncColliderBroadphase(worldData, colliderID)
			end
		end
	end
	for i = 1, count do
		list[i] = nil
	end
end

function worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	local isStaticShaped = false
	if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
		if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
			isStaticShaped = true
		end
	end
	local list = worldData.staticShapedColliderIDs
	local index = worldData.staticShapedIndex
	local existing = index[colliderID]
	if isStaticShaped then
		if not existing then
			local n = #list + 1
			list[n] = colliderID
			index[colliderID] = n
			worldData.staticShapedColliderCount = n
		end
	elseif existing then
		local last = list[#list]
		list[existing] = last
		list[#list] = nil
		index[colliderID] = nil
		if last ~= colliderID then
			index[last] = existing
		end
		worldData.staticShapedColliderCount = #list
	end
end

function worldInternal.syncAllBroadphase(worldData)
	local colliderIDs = worldData.colliderIDs
	for i = 1, #colliderIDs do
		worldInternal.syncColliderBroadphase(worldData, colliderIDs[i])
	end
end

function worldInternal.createBody(worldID, bodyType)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local bodyID = worldData.bodyLatestID + 1
	worldData.bodyLatestID = bodyID
	worldData.bodyIDs[#worldData.bodyIDs + 1] = bodyID
	if bodyType == TLP2D_Body_Type_Dynamic then
		worldData.dynamicBodyIDs[#worldData.dynamicBodyIDs + 1] = bodyID
	elseif bodyType == TLP2D_Body_Type_Kinematic then
		worldData.kinematicBodyIDs[#worldData.kinematicBodyIDs + 1] = bodyID
	end
	local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
	worldData.bodiesData[bodyID] = bodyData
	worldData.bodyCaches[bodyID] = bodyCache
	if bodyType == TLP2D_Body_Type_Dynamic then
		worldInternal.addAwakeBody(worldData, bodyID)
	end
	worldData.serializableBodiesSet[bodyID] = true
	worldData.serializableBodyIDs[#worldData.serializableBodyIDs + 1] = bodyID
	return bodyID
end

function worldInternal.getBodyDataOrError(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local bodyData = worldData.bodiesData[bodyID]
	if bodyData then
		return bodyData, worldData
	end
	error(string_format("bad argument #2 'bodyID': body %s not found", tostring(bodyID)), 3)
end

function worldInternal.getColliderDataOrError(worldID, colliderID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local colliderData = worldData.collidersData[colliderID]
	if colliderData then
		return colliderData, worldData.colliderCaches[colliderID], worldData
	end
	error(string_format("bad argument #2 'colliderID': collider %s not found", tostring(colliderID)), 3)
end

function worldInternal.getTriggerDataOrError(worldID, triggerID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local triggerData = worldData.triggersData[triggerID]
	if triggerData then
		return triggerData, worldData.triggerCaches[triggerID], worldData
	end
	error(string_format("bad argument #2 'triggerID': trigger %s not found", tostring(triggerID)), 3)
end

function worldInternal.removeCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if not colliderData or not colliderCache then
		return
	end
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			TLP2D.Utils.listFastRemoveFirst(bodyCache.colliderIDs, colliderID)
			worldInternal.markBodyMassDirty(bodyCache)
		end
	end
	worldInternal.removeColliderFromBroadphase(worldData, colliderCache)
	if colliderCache.worldData then
		colliderCache.worldData = nil
	end
	worldData.collidersData[colliderID] = nil
	worldData.colliderCaches[colliderID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.colliderIDs, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	if colliderData[COLLIDER_DATA_SERIALIZABLE] then
		worldInternal.removeSerializableCollider(worldData, colliderID)
	end
end

function worldInternal.removeTrigger(worldData, triggerID)
	local triggerData = worldData.triggersData[triggerID]
	local triggerCache = worldData.triggerCaches[triggerID]
	if not triggerData or not triggerCache then
		return
	end
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			TLP2D.Utils.listFastRemoveFirst(bodyCache.triggerIDs, triggerID)
		end
	end
	if triggerCache.worldData then
		triggerCache.worldData = nil
	end
	worldData.triggersData[triggerID] = nil
	worldData.triggerCaches[triggerID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.triggerIDs, triggerID)
	if triggerData[TRIGGER_DATA_SERIALIZABLE] then
		worldInternal.removeSerializableTrigger(worldData, triggerID)
	end
end

function worldInternal.removeSerializableCollider(worldData, colliderID)
	if worldData.serializableCollidersSet and worldData.serializableCollidersSet[colliderID] then
		worldData.serializableCollidersSet[colliderID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableColliderIDs, colliderID)
	end
end

function worldInternal.removeSerializableTrigger(worldData, triggerID)
	if worldData.serializableTriggersSet and worldData.serializableTriggersSet[triggerID] then
		worldData.serializableTriggersSet[triggerID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableTriggerIDs, triggerID)
	end
end

function worldInternal.parseShape(shape, shapeData, shapeIndex, dataIndex, dataName)
	local shapeType = TLP2D.Shape.Type
	if
		shape ~= TLP2D_Shape_Type_None
		and shape ~= TLP2D_Shape_Type_Circle
		and shape ~= TLP2D_Shape_Type_Rectangle
		and shape ~= TLP2D_Shape_Type_Polygon
		and shape ~= shapeType.Point
		and shape ~= shapeType.Line
		and shape ~= shapeType.Grid
	then
		error(
			string_format(
				"bad argument #%d 'shape': valid shape type expected got %s",
				shapeIndex,
				tostring(shape)
			),
			1
		)
	end
	if shape == TLP2D_Shape_Type_None then
		return shape, 0
	elseif shape == shapeType.Point then
		if shapeData ~= nil and shapeData ~= 0 then
			error(
				string_format("bad argument #%d '%s': 0 expected for Point shape got %s", dataIndex, dataName, tostring(shapeData)),
				1
			)
		end
		return shape, 0
	elseif shape == shapeType.Line then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		local x1, y1, x2, y2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			error(
				string_format("bad argument #%d '%s': line endpoints must be finite numbers", dataIndex, dataName),
				1
			)
		end
		local dx, dy = x2 - x1, y2 - y1
		if dx * dx + dy * dy <= 0 then
			error(
				string_format("bad argument #%d '%s': nonzero-length line expected", dataIndex, dataName),
				1
			)
		end
		return shape, { x1, y1, x2, y2 }
	elseif shape == TLP2D_Shape_Type_Circle then
		if not isNumber(shapeData) or shapeData <= 0 then
			error(
				string_format("bad argument #%d '%s': finite number greater than 0 expected", dataIndex, dataName),
				1
			)
		end
		return shape, shapeData
	elseif shape == shapeType.Grid then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		return shape, physicsInternal.normalizeGridShapeData(
			shapeData.width, shapeData.height, shapeData.rows, shapeData.cols, shapeData.cells, dataIndex, dataName
		)
	elseif shape == TLP2D_Shape_Type_Rectangle then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		local width, height = shapeData[1], shapeData[2]
		if not isNumber(width) or width <= 0 then
			error(
				string_format("bad argument #%d '%s': width and height must be finite numbers greater than 0", dataIndex, dataName),
				1
			)
		end
		if not isNumber(height) or height <= 0 then
			error(
				string_format("bad argument #%d '%s': width and height must be finite numbers greater than 0", dataIndex, dataName),
				1
			)
		end
		return shape, { width, height }
	end
	local normalized = shapeNormalizePolygonVertices(shapeData, dataIndex, dataName, 1)
	return shape, normalized
end

function worldInternal.attachCollider(colliderID, colliderData, colliderCache, worldData, bodyID, localXProvided, localYProvided, localRotationProvided)
	local oldBodyID = colliderData[COLLIDER_DATA_BODY]
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	if oldBodyID ~= 0 and oldBodyID ~= bodyID then
		local oldBodyCache = worldData.bodyCaches[oldBodyID]
		if oldBodyCache then
			TLP2D.Utils.listFastRemoveFirst(oldBodyCache.colliderIDs, colliderID)
			worldInternal.markBodyMassDirty(oldBodyCache)
		end
	end
	if bodyID == 0 then
		colliderData[COLLIDER_DATA_BODY] = 0
	else
		colliderData[COLLIDER_DATA_BODY] = bodyID
		local bodyCache = worldData.bodyCaches[bodyID]
		local list = bodyCache.colliderIDs
		local found = false
		for i = 1, #list do
			if list[i] == colliderID then
				found = true
				break
			end
		end
		if not found then
			list[#list + 1] = colliderID
		end
		worldInternal.markBodyMassDirty(bodyCache)
	end
	if localXProvided then
		colliderData[COLLIDER_DATA_LOCAL_X] = localXProvided
	end
	if localYProvided then
		colliderData[COLLIDER_DATA_LOCAL_Y] = localYProvided
	end
	if localRotationProvided then
		colliderData[COLLIDER_DATA_LOCAL_ROTATION] = localRotationProvided
	end
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	worldInternal.resetContacts(worldData)
	worldInternal.syncColliderBroadphase(worldData, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	worldData.materialValidationDirty = true
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	if oldBodyID ~= 0 and oldBodyID ~= bodyID then
		worldInternal.wakeBodyOrAll(worldData, oldBodyID)
	end
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

function worldInternal.attachTrigger(triggerID, triggerData, triggerCache, worldData, bodyID, localXProvided, localYProvided, localRotationProvided)
	local oldBodyID = triggerData[TRIGGER_DATA_BODY]
	if oldBodyID ~= 0 and oldBodyID ~= bodyID then
		local oldBodyCache = worldData.bodyCaches[oldBodyID]
		if oldBodyCache then
			TLP2D.Utils.listFastRemoveFirst(oldBodyCache.triggerIDs, triggerID)
		end
	end
	if bodyID == 0 then
		triggerData[TRIGGER_DATA_BODY] = 0
	else
		triggerData[TRIGGER_DATA_BODY] = bodyID
		local bodyCache = worldData.bodyCaches[bodyID]
		local list = bodyCache.triggerIDs
		local found = false
		for i = 1, #list do
			if list[i] == triggerID then
				found = true
				break
			end
		end
		if not found then
			list[#list + 1] = triggerID
		end
	end
	if localXProvided then
		triggerData[TRIGGER_DATA_LOCAL_X] = localXProvided
	end
	if localYProvided then
		triggerData[TRIGGER_DATA_LOCAL_Y] = localYProvided
	end
	if localRotationProvided then
		triggerData[TRIGGER_DATA_LOCAL_ROTATION] = localRotationProvided
	end
	triggerCache.needUpdateTransform = true
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Create a new independent physics world with default timestep, solver,
--- gravity (0, 0), sleep, position-correction and broadphase settings. The
--- optional options table configures the spatial hash: { gridSize = number,
--- maximumCells = integer }. Omitted fields use the current
--- TLP2D.SpatialHashMap.DefaultGridSize / DefaultMaximumCells values.
---@param options? { gridSize?: number, maximumCells?: integer } Optional spatial-hash settings.
---@return TLP2D.WorldID worldID Positive ID of the new world.
function TLP2D.World.create(options)
	if options ~= nil and type(options) ~= "table" then
		error("bad argument #1 'options': table expected got " .. type(options), 2)
	end
	if options then
		for key in pairs(options) do
			if key ~= "gridSize" and key ~= "maximumCells" then
				error("bad argument #1 'options': unknown option '" .. tostring(key) .. "'", 2)
			end
		end
	end
	local gridSize, maximumCells
	if options then
		gridSize = options.gridSize
		maximumCells = options.maximumCells
	end
	local spatialHashMap = TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	local worldID = worldInternal.latestID + 1
	worldInternal.latestID = worldID
	local worldData = {
		id = worldID,
		iterations = TLP2D.World.DefaultVelocityIterations,
		subSteps = TLP2D.World.DefaultSubSteps,
		fixedStep = TLP2D.World.DefaultFixedTimeStep,
		maxSubSteps = TLP2D.World.DefaultMaxSubSteps,
		accumulator = 0,
		gravityX = 0,
		gravityY = 0,
		sleepingEnabled = true,
		sleepingStayEvents = false,
		sleepLinearThreshold = TLP2D.World.DefaultSleepLinearThreshold,
		sleepAngularThreshold = TLP2D.World.DefaultSleepAngularThreshold,
		sleepTimeThreshold = TLP2D.World.DefaultSleepTimeThreshold,
		positionIterations = TLP2D.World.DefaultPositionIterations,
		positionCorrection = TLP2D.World.DefaultPositionCorrection,
		penetrationSlop = TLP2D.World.DefaultPenetrationSlop,
		restitutionThreshold = TLP2D.World.DefaultRestitutionThreshold,
		bodyLatestID = 0,
		bodiesData = {},
		bodyCaches = {},
		bodyIDs = {},
		dynamicBodyIDs = {},
		kinematicBodyIDs = {},
		awakeDynamicBodyIDs = {},
		awakeDynamicIndex = {},
		movingKinematicBodyIDs = {},
		movingKinematicIndex = {},
		pendingForceBodyIDs = {},
		pendingForceSet = {},
		colliderLatestID = 0,
		collidersData = {},
		colliderCaches = {},
		colliderIDs = {},
		staticShapedColliderIDs = {},
		staticShapedIndex = {},
		staticShapedColliderCount = 0,
		dirtyColliderIDs = {},
		dirtyColliderIDsSpare = {},
		activeColliderIDs = {},
		boundaryBodyIDs = {},
		activeContactRecords = {},
		solveContactRecords = {},
		activeJointRecords = {},
		activeJointStamp = {},
		solveJointCount = 0,
		motorJointIDs = {},
		motorJointSet = {},
		materialValidationDirty = true,
		materialsRevision = nil,
		triggerLatestID = 0,
		triggersData = {},
		triggerCaches = {},
		triggerIDs = {},
		jointLatestID = 0,
		jointsData = {},
		jointIDs = {},
		serializableBodyIDs = {},
		serializableBodiesSet = {},
		serializableColliderIDs = {},
		serializableCollidersSet = {},
		serializableTriggerIDs = {},
		serializableTriggersSet = {},
		boundary = nil,
		broadphase = "hybrid",
		spatialHashMap = spatialHashMap,
		broadphaseTree = TLP2D.DynAABBTree.new(),
		queryStack = {},
		queryResults = {},
		spatialQueryScratch = { seen = {}, stamp = 0 },
		stepIndex = 0,
		contacts = {},
		contactCache = {},
		event = physicsInternal.eventNewState(),
		scratchManifold = {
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
		},
	}
	worldInternal.worlds[worldID] = worldData
	return worldID
end

--- Test whether a world ID refers to a live world.
---@param worldID TLP2D.WorldID World ID to test.
---@return boolean exists True when the world exists.
function TLP2D.World.exists(worldID)
	return worldInternal.worlds[worldID] ~= nil
end

--- Destroy a world and all of its bodies, colliders, triggers and cached
--- contacts. Raises when worldID is not a live world.
---@param worldID TLP2D.WorldID World ID to destroy.
function TLP2D.World.destroy(worldID)
	if worldInternal.worlds[worldID] then
		worldInternal.worlds[worldID] = nil
		if worldInternal.clearCCDScratch then
			worldInternal.clearCCDScratch()
		end
		return
	end
	if worldID == 0 then
		error("bad argument #1 'worldID': world 0 is not a physics world (already destroyed or never created)", 2)
	end
	error(string_format("bad argument #1 'worldID': world %s does not exist", tostring(worldID)), 2)
end

--- Remove every body, collider and trigger from a world while keeping the
--- world ID, settings and monotonic ID counters (IDs are never reused).
---@param worldID TLP2D.WorldID World ID.
function TLP2D.World.clearBodies(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.bodiesData = {}
	worldData.bodyCaches = {}
	worldData.bodyIDs = {}
	worldData.dynamicBodyIDs = {}
	worldData.kinematicBodyIDs = {}
	worldData.collidersData = {}
	worldData.colliderCaches = {}
	worldData.colliderIDs = {}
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
	worldData.materialValidationDirty = true
	worldData.triggersData = {}
	worldData.triggerCaches = {}
	worldData.triggerIDs = {}
	worldData.jointsData = {}
	worldData.jointIDs = {}
	worldData.serializableBodyIDs = {}
	worldData.serializableBodiesSet = {}
	worldData.serializableColliderIDs = {}
	worldData.serializableCollidersSet = {}
	worldData.serializableTriggerIDs = {}
	worldData.serializableTriggersSet = {}
	if worldData.spatialHashMap then
		worldData.spatialHashMap:clearElements()
	end
	if worldData.broadphaseTree then
		worldData.broadphaseTree:clearElements()
	end
	worldInternal.resetContacts(worldData)
	worldData.event = physicsInternal.eventNewState()
end

--- Test whether a world currently contains a body with the given ID.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to test.
---@return boolean exists True when the body exists.
function TLP2D.World.hasBody(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.bodiesData[bodyID] ~= nil
end

--- Create a static body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createStaticBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Static)
end

--- Create a kinematic body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createKinematicBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Kinematic)
end

--- Create a dynamic body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createDynamicBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Dynamic)
end

--- Create an unbound collider with no shape and the current default material.
--- The collider ID space is independent and monotonic.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.ColliderID colliderID Positive ID of the new collider.
function TLP2D.World.createCollider(worldID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local colliderID = worldData.colliderLatestID + 1
	worldData.colliderLatestID = colliderID
	local materialID = TLP2D.Collider.DefaultMaterial or 0
	local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
	colliderCache.spatialHashDirty = true
	if worldData.spatialHashMap then
		colliderCache.spatialHashMapElementID = worldData.spatialHashMap:addElement(colliderID)
	end
	if worldData.broadphaseTree then
		colliderCache.treeElementID = worldData.broadphaseTree:addElement(colliderID)
	end
	worldData.collidersData[colliderID] = colliderData
	worldData.colliderCaches[colliderID] = colliderCache
	worldData.colliderIDs[#worldData.colliderIDs + 1] = colliderID
	if colliderData[COLLIDER_DATA_SERIALIZABLE] then
		worldData.serializableCollidersSet[colliderID] = true
		worldData.serializableColliderIDs[#worldData.serializableColliderIDs + 1] = colliderID
	end
	return colliderID
end

--- Create an unbound trigger with no shape. Trigger IDs use a separate
--- monotonic counter from bodies and colliders.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.TriggerID triggerID Positive ID of the new trigger.
function TLP2D.World.createTrigger(worldID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local triggerID = worldData.triggerLatestID + 1
	worldData.triggerLatestID = triggerID
	local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
	worldData.triggersData[triggerID] = triggerData
	worldData.triggerCaches[triggerID] = triggerCache
	worldData.triggerIDs[#worldData.triggerIDs + 1] = triggerID
	if triggerData[TRIGGER_DATA_SERIALIZABLE] then
		worldData.serializableTriggersSet[triggerID] = true
		worldData.serializableTriggerIDs[#worldData.serializableTriggerIDs + 1] = triggerID
	end
	return triggerID
end

--- Remove a body and destroy all of its attached colliders and triggers.
--- Cached contacts are cleared. Raises when worldID or bodyID is invalid.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to remove.
function TLP2D.World.destroyBody(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	local bodyData = worldData.bodiesData[bodyID]
	if not bodyData then
		error(string_format("body %s does not exist in world %s", tostring(bodyID), tostring(worldID)), 2)
	end
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyCache then
		if bodyCache.jointIDs then
			local jointIDs = {}
			for i = 1, #bodyCache.jointIDs do
				jointIDs[i] = bodyCache.jointIDs[i]
			end
			for i = 1, #jointIDs do
				physicsInternal.removeJoint(worldData, jointIDs[i])
			end
		end
		local colliderIDs = {}
		for i = 1, #bodyCache.colliderIDs do
			colliderIDs[i] = bodyCache.colliderIDs[i]
		end
		for i = 1, #colliderIDs do
			worldInternal.removeCollider(worldData, colliderIDs[i])
		end
		local triggerIDs = {}
		for i = 1, #bodyCache.triggerIDs do
			triggerIDs[i] = bodyCache.triggerIDs[i]
		end
		for i = 1, #triggerIDs do
			worldInternal.removeTrigger(worldData, triggerIDs[i])
		end
	end
	worldInternal.removeAwakeBody(worldData, bodyID)
	worldInternal.removeMovingKinematic(worldData, bodyID)
	worldInternal.removePendingForce(worldData, bodyID)
	worldData.bodiesData[bodyID] = nil
	worldData.bodyCaches[bodyID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.bodyIDs, bodyID)
	TLP2D.Utils.listFastRemoveFirst(worldData.dynamicBodyIDs, bodyID)
	TLP2D.Utils.listFastRemoveFirst(worldData.kinematicBodyIDs, bodyID)
	if worldData.serializableBodiesSet[bodyID] then
		worldData.serializableBodiesSet[bodyID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableBodyIDs, bodyID)
	end
	worldInternal.resetContacts(worldData)
	worldInternal.wakeAllDynamic(worldData)
end

--- Test whether a world contains the given collider ID.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID to test.
---@return boolean exists True when the collider exists.
function TLP2D.World.containsCollider(worldID, colliderID)
	return worldInternal.getDataOrError(worldID).collidersData[colliderID] ~= nil
end

--- Destroy a collider, remove its broadphase elements, detach it from its body
--- and clear cached contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
function TLP2D.World.destroyCollider(worldID, colliderID)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	worldInternal.removeCollider(worldData, colliderID)
	worldInternal.resetContacts(worldData)
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Test whether a world contains the given trigger ID.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID to test.
---@return boolean exists True when the trigger exists.
function TLP2D.World.containsTrigger(worldID, triggerID)
	return worldInternal.getDataOrError(worldID).triggersData[triggerID] ~= nil
end

--- Destroy a trigger and detach it from its body.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
function TLP2D.World.destroyTrigger(worldID, triggerID)
	local triggerData, _, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	worldInternal.removeTrigger(worldData, triggerID)
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get a body's simulation type.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.BodyType bodyType Static, Kinematic or Dynamic.
function TLP2D.World.getBodyType(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_TYPE]
end

--- Get a body's position in world units.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number x Position X.
---@return number y Position Y.
function TLP2D.World.getBodyPosition(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return bodyData[BODY_DATA_POSITION_X], bodyData[BODY_DATA_POSITION_Y]
end

--- Teleport a body to (x, y), refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param x number New position X.
---@param y number New position Y.
function TLP2D.World.setBodyPosition(worldID, bodyID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_POSITION_X] = x
	bodyData[BODY_DATA_POSITION_Y] = y
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Translate a body by (dx, dy), refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param dx number Position delta X.
---@param dy number Position delta Y.
function TLP2D.World.changeBodyPosition(worldID, bodyID, dx, dy)
	assertFiniteNumber(dx, 3, "dx", 1)
	assertFiniteNumber(dy, 4, "dy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + dx
	bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + dy
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Get a body's rotation in radians.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number rotation Rotation angle in radians.
function TLP2D.World.getBodyRotation(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ROTATION]
end

--- Set a body's rotation in radians, refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param rotation number New rotation angle in radians.
function TLP2D.World.setBodyRotation(worldID, bodyID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_ROTATION] = rotation
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Add deltaRotation radians to a body's rotation and wake it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaRotation number Rotation delta in radians.
function TLP2D.World.changeBodyRotation(worldID, bodyID, deltaRotation)
	assertFiniteNumber(deltaRotation, 3, "deltaRotation", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + deltaRotation
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Get a body's linear velocity in units per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number vx Velocity X.
---@return number vy Velocity Y.
function TLP2D.World.getBodyVelocity(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return bodyData[BODY_DATA_LINEAR_VELOCITY_X], bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
end

--- Set a body's linear velocity in units per second, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param vx number Velocity X.
---@param vy number Velocity Y.
function TLP2D.World.setBodyVelocity(worldID, bodyID, vx, vy)
	assertFiniteNumber(vx, 3, "vx", 1)
	assertFiniteNumber(vy, 4, "vy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if vx ~= 0 or vy ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Add (dvx, dvy) to a body's linear velocity, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param dvx number Velocity delta X.
---@param dvy number Velocity delta Y.
function TLP2D.World.changeBodyVelocity(worldID, bodyID, dvx, dvy)
	assertFiniteNumber(dvx, 3, "dvx", 1)
	assertFiniteNumber(dvy, 4, "dvy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + dvx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + dvy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if dvx ~= 0 or dvy ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Get a body's angular velocity in radians per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularVelocity Angular velocity in radians per second.
function TLP2D.World.getBodyAngularVelocity(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ANGULAR_VELOCITY]
end

--- Set a body's angular velocity in radians per second, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param angularVelocity number Angular velocity in radians per second.
function TLP2D.World.setBodyAngularVelocity(worldID, bodyID, angularVelocity)
	assertFiniteNumber(angularVelocity, 3, "angularVelocity", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if angularVelocity ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Add deltaAngularVelocity radians/second to a body, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaAngularVelocity number Angular velocity delta in radians per second.
function TLP2D.World.changeBodyAngularVelocity(worldID, bodyID, deltaAngularVelocity)
	assertFiniteNumber(deltaAngularVelocity, 3, "deltaAngularVelocity", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + deltaAngularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if deltaAngularVelocity ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Get a body's continuous-collision-detection flag.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean ccd True when CCD is enabled.
function TLP2D.World.getBodyCCD(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
		return false
	end
	return bodyData[BODY_DATA_CCD] == true
end

--- Enable or disable CCD for a body. Static bodies cannot use CCD.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param enabled boolean New CCD flag.
function TLP2D.World.setBodyCCD(worldID, bodyID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
		error("bad argument #2 'bodyID': static bodies cannot use CCD", 2)
	end
	bodyData[BODY_DATA_CCD] = enabled
	worldInternal.wakeBodyOrAll(worldData, bodyID)
end

--- Get the union world-space AABB of all attached shaped colliders. Bodies
--- without shaped colliders return 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getBodyAABB(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	return physicsInternal.bodyUnionAABB(bodyCache)
end

--- Get a body's total mass and inverse mass. Static and kinematic bodies are
--- treated as infinite mass and return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number mass Mass (0 for static/kinematic).
---@return number inverseMass Inverse mass (0 for static/kinematic).
function TLP2D.World.getBodyMass(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return physicsInternal.bodyGetMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Get a body's rotational inertia about its origin and its inverse.
--- Static and kinematic bodies return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularMass Rotational inertia about the body origin.
---@return number inverseAngularMass Inverse rotational inertia.
function TLP2D.World.getBodyAngularMass(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return physicsInternal.bodyGetAngularMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Get the current sleep timer (seconds) of a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number sleepTime Seconds of continuous low motion.
function TLP2D.World.getBodySleepTime(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	return worldData.bodyCaches[bodyID].sleepTime or 0
end

--- Get the area-weighted linear drag of a dynamic body (0 for non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number drag Linear drag coefficient.
function TLP2D.World.getBodyLinearDrag(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	physicsInternal.bodyGetMass(bodyData, bodyCache)
	return bodyCache.linearDrag or 0
end

--- Get the area-weighted angular drag of a dynamic body (0 for non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number drag Angular drag coefficient.
function TLP2D.World.getBodyAngularDrag(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	physicsInternal.bodyGetMass(bodyData, bodyCache)
	return bodyCache.angularDrag or 0
end

local function copyIDList(list)
	local result = {}
	if not list then
		return result
	end
	for i = 1, #list do
		result[i] = list[i]
	end
	return result
end

--- Get a detached copy of collider IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.ColliderID[] colliderIDs Collider IDs.
function TLP2D.World.getBodyColliderIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].colliderIDs)
end

--- Get a detached copy of trigger IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.TriggerID[] triggerIDs Trigger IDs.
function TLP2D.World.getBodyTriggerIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].triggerIDs)
end

--- Get a detached copy of joint IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return integer[] jointIDs Joint IDs.
function TLP2D.World.getBodyJointIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].jointIDs)
end

--- Iterate the IDs of all live bodies in world creation order using the
--- generic-for triple returned by ipairs().
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.BodyID[], index: integer): TLP2D.BodyID
---@return TLP2D.BodyID[]
---@return integer
function TLP2D.World.iterateBodyIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).bodyIDs)
end

--- Iterate the IDs of all live colliders in creation order.
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.ColliderID[], index: integer): TLP2D.ColliderID
---@return TLP2D.ColliderID[]
---@return integer
function TLP2D.World.iterateColliderIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).colliderIDs)
end

--- Iterate the IDs of all live triggers in creation order.
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.TriggerID[], index: integer): TLP2D.TriggerID
---@return TLP2D.TriggerID[]
---@return integer
function TLP2D.World.iterateTriggerIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).triggerIDs)
end


--- Get a collider's shape type.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.ShapeType shape Shape type enum.
function TLP2D.World.getColliderShape(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_SHAPE]
end

--- Return a detached copy of a collider's shape payload: radius number for
--- circles, fresh { width, height } for rectangles, deep-copied vertices for
--- polygons and 0 for colliders without a shape.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.ShapeData shapeData Copy of the shape payload.
function TLP2D.World.getColliderShapeData(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.cloneShapeData(colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA])
end

--- Apply validated geometry changes to a collider: refresh transforms, mass,
--- broadphase placement and contacts, and wake its body (or all dynamics).
function worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, shape, shapeData)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_SHAPE] = shape
	colliderData[COLLIDER_DATA_SHAPE_DATA] = shapeData
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			worldInternal.markBodyMassDirty(bodyCache)
		end
	end
	worldInternal.syncColliderBroadphase(worldData, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	worldData.materialValidationDirty = true
	worldInternal.resetContacts(worldData)
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Replace a collider's shape. Shape data is validated, cloned and normalized
--- to counter-clockwise winding for polygons. Refreshes mass, bounds and
--- contacts and wakes the attached body.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param shape TLP2D.ShapeType Shape type enum.
---@param shapeData TLP2D.ShapeData Shape payload.
function TLP2D.World.setColliderShape(worldID, colliderID, shape, shapeData)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local normalizedShape, normalizedData = worldInternal.parseShape(shape, shapeData, 3, 4, "shapeData")
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, normalizedShape, normalizedData)
end

--- Replace a collider's shape with a circle.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param radius number Circle radius; finite number greater than 0.
function TLP2D.World.setColliderShapeCircle(worldID, colliderID, radius)
	if not isNumber(radius) or radius <= 0 then
		error("bad argument #3 'radius': finite number greater than 0 expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D_Shape_Type_Circle, radius)
end

--- Replace a collider's shape with a rectangle.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param width number Full rectangle width; finite number greater than 0.
---@param height number Full rectangle height; finite number greater than 0.
function TLP2D.World.setColliderShapeRectangle(worldID, colliderID, width, height)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D_Shape_Type_Rectangle, { width, height })
end

--- Replace a collider's shape with a convex polygon. Vertices are validated,
--- cloned and normalized to counter-clockwise winding.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in collider-local space.
function TLP2D.World.setColliderShapePolygon(worldID, colliderID, vertices)
	local normalized = shapeNormalizePolygonVertices(vertices, 3, "vertices", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D_Shape_Type_Polygon, normalized)
end
--- Replace a collider's shape with a zero-area point mass.
function TLP2D.World.setColliderShapePoint(worldID, colliderID)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D.Shape.Type.Point, 0)
end

--- Replace a collider's shape with a zero-width line segment in local space.
function TLP2D.World.setColliderShapeLine(worldID, colliderID, x1, y1, x2, y2)
	assertFiniteNumber(x1, 3, "x1", 1)
	assertFiniteNumber(y1, 4, "y1", 1)
	assertFiniteNumber(x2, 5, "x2", 1)
	assertFiniteNumber(y2, 6, "y2", 1)
	local dx, dy = x2 - x1, y2 - y1
	if dx * dx + dy * dy <= 0 then
		error("bad argument #3 'x1': nonzero-length line expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D.Shape.Type.Line, { x1, y1, x2, y2 })
end

--- Replace a collider's shape with a rectangular solid-cell grid.
--- Width and height are full grid extents; cells are row-major booleans
--- starting at the top-left cell.
function TLP2D.World.setColliderShapeGrid(worldID, colliderID, width, height, rows, cols, cells)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D.Shape.Type.Grid, gridData)
end

--- Replace a collider's shape with a grid copied from a predefined grid.
--- Width and height are full grid extents in collider-local space.
function TLP2D.World.setColliderShapePredefinedGrid(worldID, colliderID, width, height, predefGrid)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local rows, cols = TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local cells = TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D.Shape.Type.Grid, gridData)
end

--- Return a collider's grid payload or nil when the shape is not a grid.
---@return number? width
---@return number? height
---@return integer? rows
---@return integer? cols
---@return boolean[]? cells
function TLP2D.World.getColliderGrid(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Grid then return nil end
	local data = colliderData[COLLIDER_DATA_SHAPE_DATA]
	local cells = {}
	for i = 1, #data.cells do cells[i] = data.cells[i] end
	return data.width, data.height, data.rows, data.cols, cells
end

--- Get the radius of a circle collider, or 0 for any other shape.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number radius Circle radius, or 0 when not a circle.
function TLP2D.World.getColliderRadius(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return colliderData[COLLIDER_DATA_SHAPE_DATA]
	end
	return 0
end

--- Return detached copies of a collider's world-space vertices (4 for
--- rectangles, N for polygons, empty for circles, shapeless or unbound
--- colliders).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.Vertex[] vertices World-space vertex copies.
function TLP2D.World.getColliderVertices(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return {}
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return shapeCloneVertices(colliderCache.transformedVertices)
end

--- Return a circle collider's radius, otherwise detached copies of its
--- transformed world-space vertices.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertex copies.
function TLP2D.World.getColliderShapeRadiusOrVertices(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return colliderData[COLLIDER_DATA_SHAPE_DATA]
	end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return {}
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return shapeCloneVertices(colliderCache.transformedVertices)
end
--- Return the world-space point of a Point collider, or nil for other shapes.
function TLP2D.World.getColliderPoint(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Point then return nil end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then return nil end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return colliderCache.worldX, colliderCache.worldY
end

--- Return world-space endpoints of a Line collider, or nil for other shapes.
function TLP2D.World.getColliderLineEndpoints(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Line then return nil end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then return nil end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	local vertices = colliderCache.transformedVertices
	local p1, p2 = vertices[1], vertices[2]
	return p1[1], p1[2], p2[1], p2[2]
end

--- Get a collider's world-space axis-aligned bounding box. Unbound or
--- shapeless colliders return 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getColliderAABB(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return 0, 0, 0, 0
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end

--- Get the body a collider is attached to, or nil when unbound.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.BodyID? bodyID Attached body ID or nil.
function TLP2D.World.getColliderBody(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID == 0 then
		return nil
	end
	return bodyID
end

--- Attach, rebind or detach a collider. Passing nil bodyID unbinds the
--- collider. Optional localX, localY and localRotation replace the collider's
--- body-local transform when provided; omitted values are kept. All arguments
--- are validated before the collider is modified.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param bodyID? TLP2D.BodyID Target body ID, or nil to detach.
---@param localX? number Collider-local X offset.
---@param localY? number Collider-local Y offset.
---@param localRotation? number Collider-local rotation in radians.
function TLP2D.World.setColliderBody(worldID, colliderID, bodyID, localX, localY, localRotation)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local targetBodyID = 0
	if bodyID ~= nil then
		if not isNumber(bodyID) or not isInteger(bodyID) or bodyID <= 0 then
			error(
				"bad argument #3 'bodyID': positive integer body ID or nil expected got " .. tostring(bodyID),
				2
			)
		end
		if not worldData.bodiesData[bodyID] then
			error(string_format("bad argument #3 'bodyID': body %s not found", tostring(bodyID)), 2)
		end
		targetBodyID = bodyID
	end
	if localX ~= nil then
		assertFiniteNumber(localX, 4, "localX", 1)
	end
	if localY ~= nil then
		assertFiniteNumber(localY, 5, "localY", 1)
	end
	if localRotation ~= nil then
		assertFiniteNumber(localRotation, 6, "localRotation", 1)
	end
	worldInternal.attachCollider(
		colliderID,
		colliderData,
		colliderCache,
		worldData,
		targetBodyID,
		localX,
		localY,
		localRotation
	)
end

--- Get a collider's position in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number x Local X offset.
---@return number y Local Y offset.
function TLP2D.World.getColliderLocalPosition(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_LOCAL_X], colliderData[COLLIDER_DATA_LOCAL_Y]
end

--- Set a collider's body-local position, refreshing mass, bounds and contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param x number Local X offset.
---@param y number Local Y offset.
function TLP2D.World.setColliderLocalPosition(worldID, colliderID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_X] = x
	colliderData[COLLIDER_DATA_LOCAL_Y] = y
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.resetContacts(worldData)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get a collider's rotation in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number rotation Local rotation in radians.
function TLP2D.World.getColliderLocalRotation(worldID, colliderID)
	return worldInternal.getColliderDataOrError(worldID, colliderID)[COLLIDER_DATA_LOCAL_ROTATION]
end

--- Set a collider's body-local rotation, refreshing mass, bounds and contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param rotation number Local rotation in radians.
function TLP2D.World.setColliderLocalRotation(worldID, colliderID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_ROTATION] = rotation
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.resetContacts(worldData)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get the registered material ID of a collider (0 means none).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.MaterialID materialID Registered material ID or 0.
function TLP2D.World.getColliderMaterial(worldID, colliderID)
	return worldInternal.getColliderDataOrError(worldID, colliderID)[COLLIDER_DATA_MATERIAL]
end

--- Assign a material by ID, name or record to a collider. Recomputes mass and
--- drag on demand, clears cached contacts and wakes the attached body.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param material TLP2D.MaterialRef Material ID, registered name or record.
function TLP2D.World.setColliderMaterial(worldID, colliderID, material)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local materialData = materials[material]
	if not materialData then
		error("bad argument #3 'material': material " .. tostring(material) .. " does not exist", 2)
	end
	colliderData[COLLIDER_DATA_MATERIAL] = materialData.id
	worldData.materialValidationDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.resetContacts(worldData)
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Return the layer ID whose default mask equals the collider's current mask,
--- or nil when the mask is a custom combination.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.LayerID? layerID Matching layer ID or nil.
function TLP2D.World.getColliderLayer(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.layerFindLayerIDByMask(colliderData[COLLIDER_DATA_LAYER_MASK])
end

--- Set a collider's layer mask from a registered layer's default mask.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param layerIDOrName TLP2D.LayerID|string Registered layer ID or name.
function TLP2D.World.setColliderLayer(worldID, colliderID, layerIDOrName)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local record = physicsInternal.layerResolveRecord(layerIDOrName, 3, "layer", 2)
	colliderData[COLLIDER_DATA_LAYER_MASK] = physicsInternal.layerCloneMask(physicsInternal.layerMaskFromLayerRecord(record))
	worldInternal.resetContacts(worldData)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get a detached copy of a collider's layer mask (integer or hybrid table).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.LayerMask mask Layer mask copy.
function TLP2D.World.getColliderLayerMask(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.layerCloneMask(colliderData[COLLIDER_DATA_LAYER_MASK])
end

--- Set a collider's layer mask. Accepts an integer bitmask or a hybrid
--- {[0]=bits, "NameA", NameA=true} table. Validates and clones before applying.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param layerMask TLP2D.LayerMask Integer layer mask or hybrid table.
function TLP2D.World.setColliderLayerMask(worldID, colliderID, layerMask)
	local normalizedMask = physicsInternal.layerNormalizeMask(layerMask, 3, "layerMask", 2)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	colliderData[COLLIDER_DATA_LAYER_MASK] = normalizedMask
	worldInternal.resetContacts(worldData)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get the body a trigger is attached to, or nil when unbound.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.BodyID? bodyID Attached body ID or nil.
function TLP2D.World.getTriggerBody(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID == 0 then
		return nil
	end
	return bodyID
end

--- Attach, rebind or detach a trigger. Passing nil bodyID unbinds the trigger.
--- Optional local transform values replace the trigger's body-local transform
--- when provided; omitted values are kept.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param bodyID? TLP2D.BodyID Target body ID, or nil to detach.
---@param localX? number Trigger-local X offset.
---@param localY? number Trigger-local Y offset.
---@param localRotation? number Trigger-local rotation in radians.
function TLP2D.World.setTriggerBody(worldID, triggerID, bodyID, localX, localY, localRotation)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local targetBodyID = 0
	if bodyID ~= nil then
		if not isNumber(bodyID) or not isInteger(bodyID) or bodyID <= 0 then
			error(
				"bad argument #3 'bodyID': positive integer body ID or nil expected got " .. tostring(bodyID),
				2
			)
		end
		if not worldData.bodiesData[bodyID] then
			error(string_format("bad argument #3 'bodyID': body %s not found", tostring(bodyID)), 2)
		end
		targetBodyID = bodyID
	end
	if localX ~= nil then
		assertFiniteNumber(localX, 4, "localX", 1)
	end
	if localY ~= nil then
		assertFiniteNumber(localY, 5, "localY", 1)
	end
	if localRotation ~= nil then
		assertFiniteNumber(localRotation, 6, "localRotation", 1)
	end
	worldInternal.attachTrigger(
		triggerID,
		triggerData,
		triggerCache,
		worldData,
		targetBodyID,
		localX,
		localY,
		localRotation
	)
end

--- Get a trigger's position in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number x Local X offset.
---@return number y Local Y offset.
function TLP2D.World.getTriggerLocalPosition(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return triggerData[TRIGGER_DATA_LOCAL_X], triggerData[TRIGGER_DATA_LOCAL_Y]
end

--- Set a trigger's body-local position.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param x number Local X offset.
---@param y number Local Y offset.
function TLP2D.World.setTriggerLocalPosition(worldID, triggerID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LOCAL_X] = x
	triggerData[TRIGGER_DATA_LOCAL_Y] = y
	triggerCache.needUpdateTransform = true
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	end
end

--- Get a trigger's rotation in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number rotation Local rotation in radians.
function TLP2D.World.getTriggerLocalRotation(worldID, triggerID)
	return worldInternal.getTriggerDataOrError(worldID, triggerID)[TRIGGER_DATA_LOCAL_ROTATION]
end

--- Set a trigger's body-local rotation.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param rotation number Local rotation in radians.
function TLP2D.World.setTriggerLocalRotation(worldID, triggerID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LOCAL_ROTATION] = rotation
	triggerCache.needUpdateTransform = true
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	end
end

--- Get a trigger's shape type.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.ShapeType shape Shape type enum.
function TLP2D.World.getTriggerShape(worldID, triggerID)
	return worldInternal.getTriggerDataOrError(worldID, triggerID)[TRIGGER_DATA_SHAPE]
end

--- Return a detached copy of a trigger's shape payload.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.ShapeData shapeData Copy of the shape payload.
function TLP2D.World.getTriggerShapeData(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.cloneShapeData(triggerData[TRIGGER_DATA_SHAPE], triggerData[TRIGGER_DATA_SHAPE_DATA])
end

function worldInternal.applyTriggerShape(triggerCache, triggerData, shape, shapeData)
	triggerData[TRIGGER_DATA_SHAPE] = shape
	triggerData[TRIGGER_DATA_SHAPE_DATA] = shapeData
	triggerCache.needUpdateTransform = true
end

--- Replace a trigger's shape; shape data is validated and cloned.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param shape TLP2D.ShapeType Shape type enum.
---@param shapeData TLP2D.ShapeData Shape payload.
function TLP2D.World.setTriggerShape(worldID, triggerID, shape, shapeData)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local normalizedShape, normalizedData = worldInternal.parseShape(shape, shapeData, 3, 4, "shapeData")
	worldInternal.applyTriggerShape(triggerCache, triggerData, normalizedShape, normalizedData)
end

--- Replace a trigger's shape with a circle.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param radius number Circle radius; finite number greater than 0.
function TLP2D.World.setTriggerShapeCircle(worldID, triggerID, radius)
	if not isNumber(radius) or radius <= 0 then
		error("bad argument #3 'radius': finite number greater than 0 expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Circle, radius)
end

--- Replace a trigger's shape with a rectangle.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param width number Full rectangle width; finite number greater than 0.
---@param height number Full rectangle height; finite number greater than 0.
function TLP2D.World.setTriggerShapeRectangle(worldID, triggerID, width, height)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Rectangle, { width, height })
end

--- Replace a trigger's shape with a convex polygon (normalized to CCW).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in trigger-local space.
function TLP2D.World.setTriggerShapePolygon(worldID, triggerID, vertices)
	local normalized = shapeNormalizePolygonVertices(vertices, 3, "vertices", 1)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Polygon, normalized)
end
--- Replace a trigger's shape with a zero-area point.
function TLP2D.World.setTriggerShapePoint(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Point, 0)
end

--- Replace a trigger's shape with a zero-width line segment in local space.
function TLP2D.World.setTriggerShapeLine(worldID, triggerID, x1, y1, x2, y2)
	assertFiniteNumber(x1, 3, "x1", 1)
	assertFiniteNumber(y1, 4, "y1", 1)
	assertFiniteNumber(x2, 5, "x2", 1)
	assertFiniteNumber(y2, 6, "y2", 1)
	local dx, dy = x2 - x1, y2 - y1
	if dx * dx + dy * dy <= 0 then
		error("bad argument #3 'x1': nonzero-length line expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Line, { x1, y1, x2, y2 })
end

--- Replace a trigger's shape with a rectangular solid-cell grid.
function TLP2D.World.setTriggerShapeGrid(worldID, triggerID, width, height, rows, cols, cells)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Grid, gridData)
end

--- Replace a trigger's shape with a grid copied from a predefined grid.
function TLP2D.World.setTriggerShapePredefinedGrid(worldID, triggerID, width, height, predefGrid)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local rows, cols = TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local cells = TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Grid, gridData)
end

--- Return a trigger's grid payload or nil when the shape is not a grid.
function TLP2D.World.getTriggerGrid(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Grid then return nil end
	local data = triggerData[TRIGGER_DATA_SHAPE_DATA]
	local cells = {}
	for i = 1, #data.cells do cells[i] = data.cells[i] end
	return data.width, data.height, data.rows, data.cols, cells
end

--- Get the radius of a circle trigger, or 0 for any other shape.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number radius Circle radius, or 0 when not a circle.
function TLP2D.World.getTriggerRadius(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return triggerData[TRIGGER_DATA_SHAPE_DATA]
	end
	return 0
end

--- Return detached copies of a trigger's world-space vertices (empty for
--- circles, shapeless or unbound triggers).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.Vertex[] vertices World-space vertex copies.
function TLP2D.World.getTriggerVertices(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return {}
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return shapeCloneVertices(triggerCache.transformedVertices)
end

--- Return a circle trigger's radius, otherwise detached copies of its
--- transformed world-space vertices.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertex copies.
function TLP2D.World.getTriggerShapeRadiusOrVertices(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return triggerData[TRIGGER_DATA_SHAPE_DATA]
	end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return {}
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return shapeCloneVertices(triggerCache.transformedVertices)
end
--- Return the world-space point of a Point trigger, or nil for other shapes.
function TLP2D.World.getTriggerPoint(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Point then return nil end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then return nil end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return triggerCache.worldX, triggerCache.worldY
end

--- Return world-space endpoints of a Line trigger, or nil for other shapes.
function TLP2D.World.getTriggerLineEndpoints(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Line then return nil end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then return nil end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	local vertices = triggerCache.transformedVertices
	local p1, p2 = vertices[1], vertices[2]
	return p1[1], p1[2], p2[1], p2[2]
end

--- Get a trigger's world-space AABB. Unbound or shapeless triggers return
--- 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getTriggerAABB(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return 0, 0, 0, 0
	end
	local aabb = physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end

--- Return the layer ID matching the trigger's current mask, or nil for a
--- custom combination.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.LayerID? layerID Matching layer ID or nil.
function TLP2D.World.getTriggerLayer(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.layerFindLayerIDByMask(triggerData[TRIGGER_DATA_LAYER_MASK])
end

--- Set a trigger's layer mask from a registered layer's default mask.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param layerIDOrName TLP2D.LayerID|string Registered layer ID or name.
function TLP2D.World.setTriggerLayer(worldID, triggerID, layerIDOrName)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local record = physicsInternal.layerResolveRecord(layerIDOrName, 3, "layer", 2)
	triggerData[TRIGGER_DATA_LAYER_MASK] = physicsInternal.layerCloneMask(physicsInternal.layerMaskFromLayerRecord(record))
end

--- Get a detached copy of a trigger's layer mask.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.LayerMask mask Layer mask copy.
function TLP2D.World.getTriggerLayerMask(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.layerCloneMask(triggerData[TRIGGER_DATA_LAYER_MASK])
end

--- Set a trigger's layer mask (integer bitmask or validated hybrid table).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param layerMask TLP2D.LayerMask Integer layer mask or hybrid table.
function TLP2D.World.setTriggerLayerMask(worldID, triggerID, layerMask)
	local normalizedMask = physicsInternal.layerNormalizeMask(layerMask, 3, "layerMask", 2)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LAYER_MASK] = normalizedMask
end


--- Get the number of velocity-solver iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Velocity iteration count.
function TLP2D.World.getVelocityIterations(worldID)
	return worldInternal.getDataOrError(worldID).iterations
end

--- Set velocity-solver iterations per physics substep. Positive values are
--- floored and clamped to at least 1; zero or negative values reset to
--- TLP2D.World.DefaultVelocityIterations. Non-numbers and non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param iterations number Velocity iteration count.
function TLP2D.World.setVelocityIterations(worldID, iterations)
	if type(iterations) ~= "number" then
		error("bad argument #2 'velocityIterations': number expected got " .. type(iterations), 2)
	elseif not isNumber(iterations) then
		error("bad argument #2 'velocityIterations': finite number expected", 2)
	elseif iterations > 0 then
		iterations = math_floor(iterations)
		if iterations < 1 then
			iterations = 1
		end
	else
		iterations = TLP2D.World.DefaultVelocityIterations
	end
	worldInternal.getDataOrError(worldID).iterations = iterations
end

--- Get how many equal physics substeps each direct step/fixed tick is split into.
---@param worldID TLP2D.WorldID World ID.
---@return integer subSteps Physics substeps per advance.
function TLP2D.World.getSubSteps(worldID)
	return worldInternal.getDataOrError(worldID).subSteps
end

--- Set the number of equal physics substeps per direct step/fixed tick.
--- Positive values are floored and clamped to at least 1; zero or negative values
--- reset to DefaultSubSteps. Non-numbers and non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param subSteps number Substeps per advance.
function TLP2D.World.setSubSteps(worldID, subSteps)
	if type(subSteps) ~= "number" then
		error("bad argument #2 'subSteps': number expected got " .. type(subSteps), 2)
	elseif not isNumber(subSteps) then
		error("bad argument #2 'subSteps': finite number expected", 2)
	elseif subSteps > 0 then
		subSteps = math_floor(subSteps)
		if subSteps < 1 then
			subSteps = 1
		end
	else
		subSteps = TLP2D.World.DefaultSubSteps
	end
	worldInternal.getDataOrError(worldID).subSteps = subSteps
end

--- Get position-correction iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Position iteration count.
function TLP2D.World.getPositionIterations(worldID)
	return worldInternal.getDataOrError(worldID).positionIterations
end

--- Set position-correction iterations per physics substep. Positive values are
--- floored and clamped to at least 1; zero or negative resets to the default.
---@param worldID TLP2D.WorldID World ID.
---@param iterations number Position iteration count.
function TLP2D.World.setPositionIterations(worldID, iterations)
	if type(iterations) ~= "number" then
		error("bad argument #2 'positionIterations': number expected got " .. type(iterations), 2)
	elseif not isNumber(iterations) then
		error("bad argument #2 'positionIterations': finite number expected", 2)
	elseif iterations > 0 then
		iterations = math_floor(iterations)
		if iterations < 1 then
			iterations = 1
		end
	else
		iterations = TLP2D.World.DefaultPositionIterations
	end
	worldInternal.getDataOrError(worldID).positionIterations = iterations
end

--- Get the fraction of remaining penetration corrected per position iteration.
---@param worldID TLP2D.WorldID World ID.
---@return number correction Correction factor.
function TLP2D.World.getPositionCorrection(worldID)
	return worldInternal.getDataOrError(worldID).positionCorrection
end

--- Set the position-correction factor (finite number between 0 and 1).
---@param worldID TLP2D.WorldID World ID.
---@param correction number Correction factor in [0, 1].
function TLP2D.World.setPositionCorrection(worldID, correction)
	if type(correction) ~= "number" then
		error("bad argument #2 'positionCorrection': number expected got " .. type(correction), 2)
	elseif not isNumber(correction) or correction < 0 or correction > 1 then
		error("bad argument #2 'positionCorrection': finite number between 0 and 1 expected", 2)
	end
	worldInternal.getDataOrError(worldID).positionCorrection = correction
end

--- Get the tolerated penetration depth of the position solver.
---@param worldID TLP2D.WorldID World ID.
---@return number slop Penetration slop.
function TLP2D.World.getPenetrationSlop(worldID)
	return worldInternal.getDataOrError(worldID).penetrationSlop
end

--- Set the tolerated penetration depth (finite non-negative number).
---@param worldID TLP2D.WorldID World ID.
---@param slop number Penetration slop.
function TLP2D.World.setPenetrationSlop(worldID, slop)
	if not isNumber(slop) or slop < 0 then
		error("bad argument #2 'penetrationSlop': finite non-negative number expected", 2)
	end
	worldInternal.getDataOrError(worldID).penetrationSlop = slop
end

--- Get the approach-speed threshold below which restitution is suppressed.
---@param worldID TLP2D.WorldID World ID.
---@return number threshold Restitution velocity threshold.
function TLP2D.World.getRestitutionThreshold(worldID)
	return worldInternal.getDataOrError(worldID).restitutionThreshold
end

--- Set the restitution threshold (finite non-negative number).
---@param worldID TLP2D.WorldID World ID.
---@param threshold number Restitution velocity threshold.
function TLP2D.World.setRestitutionThreshold(worldID, threshold)
	if not isNumber(threshold) or threshold < 0 then
		error("bad argument #2 'restitutionThreshold': finite non-negative number expected", 2)
	end
	worldInternal.getDataOrError(worldID).restitutionThreshold = threshold
end

--- Configure the fixed timestep. fixedDeltaTime may be nil to disable fixed
--- stepping and make tick advance directly. maxSubSteps is optional and
--- defaults to TLP2D.World.DefaultMaxSubSteps. Validation is atomic.
---@param worldID TLP2D.WorldID World ID.
---@param fixedDeltaTime? number Positive fixed step in seconds, or nil to disable.
---@param maxSubSteps? number Maximum fixed steps per tick.
function TLP2D.World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps)
	local worldData = worldInternal.getDataOrError(worldID)
	if fixedDeltaTime == nil then
		worldData.fixedStep = nil
		worldData.accumulator = 0
		return
	end
	if type(fixedDeltaTime) ~= "number" then
		error("bad argument #2 'fixedDeltaTime': finite number expected (or nil to disable)", 2)
	elseif not isNumber(fixedDeltaTime) then
		error("bad argument #2 'fixedDeltaTime': finite number expected", 2)
	elseif fixedDeltaTime <= 0 then
		error("bad argument #2 'fixedDeltaTime': finite number greater than 0 expected", 2)
	end
	if maxSubSteps == nil then
		maxSubSteps = TLP2D.World.DefaultMaxSubSteps
	elseif not isNumber(maxSubSteps) or maxSubSteps < 1 then
		error("bad argument #3 'maxSubSteps': finite number greater than or equal to 1 expected", 2)
	end
	maxSubSteps = math_floor(maxSubSteps)
	if maxSubSteps < 1 then
		maxSubSteps = 1
	end
	worldData.fixedStep = fixedDeltaTime
	worldData.maxSubSteps = maxSubSteps
end

--- Return the fixed-step configuration: fixed step (nil when disabled),
--- maximum fixed steps per tick and the pending accumulator.
---@param worldID TLP2D.WorldID World ID.
---@return number? fixedDeltaTime Fixed step or nil when disabled.
---@return integer maxSubSteps Maximum fixed steps per tick.
---@return number accumulator Pending accumulated time.
function TLP2D.World.getFixedStep(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.fixedStep, worldData.maxSubSteps, worldData.accumulator
end

--- Set world gravity acceleration in units per second squared. Gravity is
--- applied once per physics substep to awake dynamic bodies. Changing gravity
--- wakes all dynamic bodies.
---@param worldID TLP2D.WorldID World ID.
---@param gx number Gravity X acceleration.
---@param gy number Gravity Y acceleration.
function TLP2D.World.setGravity(worldID, gx, gy)
	assertFiniteNumber(gx, 2, "gx", 1)
	assertFiniteNumber(gy, 3, "gy", 1)
	local worldData = worldInternal.getDataOrError(worldID)
	local changed = worldData.gravityX ~= gx or worldData.gravityY ~= gy
	worldData.gravityX = gx
	worldData.gravityY = gy
	if changed then
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get world gravity acceleration.
---@param worldID TLP2D.WorldID World ID.
---@return number gx Gravity X acceleration.
---@return number gy Gravity Y acceleration.
function TLP2D.World.getGravity(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.gravityX, worldData.gravityY
end

--- Return whether a body is awake. Static and kinematic bodies are always awake.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean awake True when the body is awake.
function TLP2D.World.isBodyAwake(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return true
	end
	return worldData.bodyCaches[bodyID].awake == true
end

--- Wake a dynamic body and reset its sleep timer. Also wakes the body's island
--- on the next step. Waking a static or kinematic body wakes every dynamic
--- body (useful when a static shape is moved externally).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.wakeBody(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeBodyByID(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Put a dynamic body to sleep immediately (zeroes its velocities). Only
--- meaningful while sleeping is enabled; non-dynamic bodies are unaffected.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.sleepBody(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return
	end
	worldInternal.sleepBodyByID(worldData, bodyID, true)
end

--- Enable or disable automatic sleep. Disabling wakes all dynamic bodies;
--- enabling does not wake them. Enabling always resets the sleep timers.
---@param worldID TLP2D.WorldID World ID.
---@param enabled boolean True to enable sleeping.
function TLP2D.World.setSleepingEnabled(worldID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #2 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	if not enabled then
		worldInternal.wakeAllDynamic(worldData)
	else
		local bodyCaches = worldData.bodyCaches
		local bodyIDs = worldData.bodyIDs
		for i = 1, #bodyIDs do
			local cache = bodyCaches[bodyIDs[i]]
			if cache then
				cache.sleepTime = 0
			end
		end
	end
	worldData.sleepingEnabled = enabled
end

--- Return whether automatic sleeping is enabled.
---@param worldID TLP2D.WorldID World ID.
---@return boolean enabled True when sleeping is enabled.
function TLP2D.World.getSleepingEnabled(worldID)
	return worldInternal.getDataOrError(worldID).sleepingEnabled == true
end

--- When true, collider/trigger stay callbacks are emitted even for pairs where
--- no dynamic body is awake (legacy behavior). Default false skips stay events
--- for sleeping pairs while keeping begin/end events and pair state intact.
---@param worldID TLP2D.WorldID World ID.
---@param enabled boolean True to emit stay callbacks for sleeping pairs.
function TLP2D.World.setSleepingStayEvents(worldID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #2 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.sleepingStayEvents = enabled
end

--- Return whether stay callbacks for sleeping pairs are enabled.
---@param worldID TLP2D.WorldID World ID.
---@return boolean enabled True when sleeping-pair stay callbacks are emitted.
function TLP2D.World.getSleepingStayEvents(worldID)
	return worldInternal.getDataOrError(worldID).sleepingStayEvents == true
end

function worldInternal.assertNonNegative(value, argIndex, argName)
	if not isNumber(value) or value < 0 then
		error(
			string_format("bad argument #%d '%s': finite non-negative number expected", argIndex, argName),
			2
		)
	end
end

--- Set sleep thresholds: linear speed, angular speed and required continuous
--- low-motion time (all finite non-negative numbers).
---@param worldID TLP2D.WorldID World ID.
---@param linearThreshold number Linear speed threshold.
---@param angularThreshold number Angular speed threshold.
---@param timeThreshold number Seconds of low motion before sleeping.
function TLP2D.World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)
	local worldData = worldInternal.getDataOrError(worldID)
	worldInternal.assertNonNegative(linearThreshold, 2, "linearThreshold")
	worldInternal.assertNonNegative(angularThreshold, 3, "angularThreshold")
	worldInternal.assertNonNegative(timeThreshold, 4, "timeThreshold")
	worldData.sleepLinearThreshold = linearThreshold
	worldData.sleepAngularThreshold = angularThreshold
	worldData.sleepTimeThreshold = timeThreshold
	worldInternal.wakeAllDynamic(worldData)
end

--- Return sleep thresholds: linear speed, angular speed and time.
---@param worldID TLP2D.WorldID World ID.
---@return number linearThreshold Linear speed threshold.
---@return number angularThreshold Angular speed threshold.
---@return number timeThreshold Seconds of low motion before sleeping.
function TLP2D.World.getSleepSettings(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.sleepLinearThreshold, worldData.sleepAngularThreshold, worldData.sleepTimeThreshold
end

--- Get the rectangular world boundary, or nil when none is set.
---@param worldID TLP2D.WorldID World ID.
---@return number? minX Minimum X or nil.
---@return number minY Minimum Y (0 when no boundary).
---@return number maxX Maximum X (0 when no boundary).
---@return number maxY Maximum Y (0 when no boundary).
function TLP2D.World.getBoundary(worldID)
	local boundary = worldInternal.getDataOrError(worldID).boundary
	if boundary then
		return boundary[1], boundary[2], boundary[3], boundary[4]
	end
	return nil, 0, 0, 0
end

--- Set the rectangular world boundary (minX, minY, maxX, maxY). Passing no
--- arguments (or all nil) removes the boundary. Partial or invalid arguments
--- raise; minX < maxX and minY < maxY are required. Wakes all dynamic bodies.
---@param worldID TLP2D.WorldID World ID.
---@param minX? number Minimum X, or nil to clear.
---@param minY? number Minimum Y, or nil to clear.
---@param maxX? number Maximum X, or nil to clear.
---@param maxY? number Maximum Y, or nil to clear.
function TLP2D.World.setBoundary(worldID, minX, minY, maxX, maxY)
	local worldData = worldInternal.getDataOrError(worldID)
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		worldData.boundary = nil
		worldInternal.wakeAllDynamic(worldData)
		return
	end
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments #2-#5 'minX, minY, maxX, maxY': finite numbers expected (or all nil to clear)", 2)
	end
	if minX >= maxX or minY >= maxY then
		error("bad arguments #2-#5: boundary requires minX < maxX and minY < maxY", 2)
	end
	if worldData.boundary then
		local boundary = worldData.boundary
		boundary[1], boundary[2], boundary[3], boundary[4] = minX, minY, maxX, maxY
	else
		worldData.boundary = { minX, minY, maxX, maxY }
	end
	worldInternal.wakeAllDynamic(worldData)
end

--- Get the spatial-hash cell size in world units.
---@param worldID TLP2D.WorldID World ID.
---@return number gridSize Positive cell size.
function TLP2D.World.getGridSize(worldID)
	return worldInternal.getDataOrError(worldID).spatialHashMap:getGridSize()
end

--- Change the spatial-hash cell size and rebuild all existing placements.
---@param worldID TLP2D.WorldID World ID.
---@param size number Positive finite cell size.
function TLP2D.World.setGridSize(worldID, size)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.spatialHashMap:setGridSize(size)
	worldInternal.syncAllBroadphase(worldData)
end

--- Get the spatial-hash maximum cell footprint.
---@param worldID TLP2D.WorldID World ID.
---@return integer maximumCells Positive integer cell limit.
function TLP2D.World.getSpatialHashMapMaximumCells(worldID)
	return worldInternal.getDataOrError(worldID).spatialHashMap:getMaximumCells()
end

--- Set the spatial-hash maximum cell footprint (positive integer).
---@param worldID TLP2D.WorldID World ID.
---@param maximumCells integer Positive integer cell limit.
function TLP2D.World.setSpatialHashMapMaximumCells(worldID, maximumCells)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.spatialHashMap:setMaximumCells(maximumCells)
end

--- Get the active broadphase backend mode ("hybrid", "hash" or "tree").
---@param worldID TLP2D.WorldID World ID.
---@return "hybrid"|"hash"|"tree" mode Active broadphase mode.
function TLP2D.World.getBroadphase(worldID)
	return worldInternal.getDataOrError(worldID).broadphase
end

--- Select the broadphase backend. "hybrid" stores static colliders in the
--- SpatialHashMap and dynamic/kinematic colliders in DynAABBTree; "hash" stores
--- every collider in SpatialHashMap; "tree" stores every collider in DynAABBTree.
--- Switching modes re-buckets every placed collider without resetting contacts.
---@param worldID TLP2D.WorldID World ID.
---@param mode "hybrid"|"hash"|"tree" Broadphase backend mode.
function TLP2D.World.setBroadphase(worldID, mode)
	if mode ~= "hybrid" and mode ~= "hash" and mode ~= "tree" then
		error(
			"bad argument #2 'mode': 'hybrid', 'hash' or 'tree' expected got " .. tostring(mode),
			2
		)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	if worldData.broadphase == mode then
		return
	end
	worldData.broadphase = mode
	worldInternal.syncAllBroadphase(worldData)
end

--- Return whether a body is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean serializable True when the body is serializable.
function TLP2D.World.getBodySerializable(worldID, bodyID)
	worldInternal.getBodyDataOrError(worldID, bodyID)
	return worldInternal.getDataOrError(worldID).serializableBodiesSet[bodyID] == true
end

--- Include or exclude a body from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param serializable boolean True to include the body in snapshots.
function TLP2D.World.setBodySerializable(worldID, bodyID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	worldInternal.getBodyDataOrError(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	local set = worldData.serializableBodiesSet
	local list = worldData.serializableBodyIDs
	if serializable then
		if not set[bodyID] then
			set[bodyID] = true
			list[#list + 1] = bodyID
		end
	elseif set[bodyID] then
		set[bodyID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, bodyID)
	end
end

--- Return whether a collider is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return boolean serializable True when the collider is serializable.
function TLP2D.World.getColliderSerializable(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_SERIALIZABLE] == true
end

--- Include or exclude a collider from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param serializable boolean True to include the collider in snapshots.
function TLP2D.World.setColliderSerializable(worldID, colliderID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local worldData = worldInternal.getDataOrError(worldID)
	colliderData[COLLIDER_DATA_SERIALIZABLE] = serializable
	local set = worldData.serializableCollidersSet
	local list = worldData.serializableColliderIDs
	if serializable then
		if not set[colliderID] then
			set[colliderID] = true
			list[#list + 1] = colliderID
		end
	elseif set[colliderID] then
		set[colliderID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, colliderID)
	end
end

--- Return whether a trigger is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return boolean serializable True when the trigger is serializable.
function TLP2D.World.getTriggerSerializable(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return triggerData[TRIGGER_DATA_SERIALIZABLE] == true
end

--- Include or exclude a trigger from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param serializable boolean True to include the trigger in snapshots.
function TLP2D.World.setTriggerSerializable(worldID, triggerID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local worldData = worldInternal.getDataOrError(worldID)
	triggerData[TRIGGER_DATA_SERIALIZABLE] = serializable
	local set = worldData.serializableTriggersSet
	local list = worldData.serializableTriggerIDs
	if serializable then
		if not set[triggerID] then
			set[triggerID] = true
			list[#list + 1] = triggerID
		end
	elseif set[triggerID] then
		set[triggerID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, triggerID)
	end
end


function worldInternal.createContactRecord(worldData, lowerID, higherID)
	local lowerData = worldData.collidersData[lowerID]
	local higherData = worldData.collidersData[higherID]
	local lowerBodyID = lowerData[COLLIDER_DATA_BODY]
	local higherBodyID = higherData[COLLIDER_DATA_BODY]
	local contact = {
		colliderID1 = lowerID,
		colliderID2 = higherID,
		colliderData1 = lowerData,
		colliderData2 = higherData,
		colliderCache1 = worldData.colliderCaches[lowerID],
		colliderCache2 = worldData.colliderCaches[higherID],
		bodyID1 = lowerBodyID,
		bodyID2 = higherBodyID,
		bodyData1 = worldData.bodiesData[lowerBodyID],
		bodyData2 = worldData.bodiesData[higherBodyID],
		cache1 = worldData.bodyCaches[lowerBodyID],
		cache2 = worldData.bodyCaches[higherBodyID],
		active = false,
		seenStep = 0,
		lastSolvedStep = -1,
		solve = false,
		gridContact = false,
		isCircle1 = false,
		isCircle2 = false,
		normalX = 0,
		normalY = 0,
		tangentX = 0,
		tangentY = 0,
		depth = 0,
		pointCount = 0,
		referenceSide = 0,
		referenceEdge = 0,
		incidentEdge = 0,
		staticFriction = 0,
		dynamicFriction = 0,
		restitution = 0,
		invMass1 = 0,
		invMass2 = 0,
		invAngularMass1 = 0,
		invAngularMass2 = 0,
		contactIndex = nil,
		points = {
			{
				x = 0,
				y = 0,
				depth = 0,
				featureID = 0,
				gridCellA = 0,
				gridCellB = 0,
				gridLocal = 0,
				normalImpulse = 0,
				tangentImpulse = 0,
				normalMass = 0,
				tangentMass = 0,
				velocityBias = 0,
				rx1 = 0,
				ry1 = 0,
				rx2 = 0,
				ry2 = 0,
				anchor1X = 0,
				anchor1Y = 0,
				anchor2X = 0,
				anchor2Y = 0,
			},
			{
				x = 0,
				y = 0,
				depth = 0,
				featureID = 0,
				gridCellA = 0,
				gridCellB = 0,
				gridLocal = 0,
				normalImpulse = 0,
				tangentImpulse = 0,
				normalMass = 0,
				tangentMass = 0,
				velocityBias = 0,
				rx1 = 0,
				ry1 = 0,
				rx2 = 0,
				ry2 = 0,
				anchor1X = 0,
				anchor1Y = 0,
				anchor2X = 0,
				anchor2Y = 0,
			},
		},
	}
	local cache = worldData.contactCache
	local lowerCache = cache[lowerID]
	if not lowerCache then
		lowerCache = {}
		cache[lowerID] = lowerCache
	end
	lowerCache[higherID] = contact
	return contact
end

function worldInternal.activateContact(worldData, contact)
	if not contact.active then
		local contacts = worldData.contacts
		local index = #contacts + 1
		contacts[index] = contact
		contact.active = true
		contact.contactIndex = index
		local cache1 = worldData.colliderCaches[contact.colliderID1]
		if cache1 then
			local list = cache1.contactList
			if not list then
				list = {}
				cache1.contactList = list
			end
			local count = #list + 1
			list[count] = contact
			contact.colliderIndex1 = count
		end
		local cache2 = worldData.colliderCaches[contact.colliderID2]
		if cache2 then
			local list = cache2.contactList
			if not list then
				list = {}
				cache2.contactList = list
			end
			local count = #list + 1
			list[count] = contact
			contact.colliderIndex2 = count
		end
	end
end

function worldInternal.deactivateContact(worldData, contact)
	if not contact.active then
		return
	end
	local contacts = worldData.contacts
	local index = contact.contactIndex
	local lastIndex = #contacts
	if index and index <= lastIndex and contacts[index] == contact then
		local moved = contacts[lastIndex]
		contacts[lastIndex] = nil
		if index ~= lastIndex then
			contacts[index] = moved
			moved.contactIndex = index
		end
	else
		for i = lastIndex, 1, -1 do
			if contacts[i] == contact then
				local moved = contacts[lastIndex]
				contacts[lastIndex] = nil
				if i ~= lastIndex then
					contacts[i] = moved
					moved.contactIndex = i
				end
				break
			end
		end
	end
	local cache1 = worldData.colliderCaches[contact.colliderID1]
	local list1 = cache1 and cache1.contactList
	if list1 then
		local pos = contact.colliderIndex1
		if pos and list1[pos] == contact then
			local last = list1[#list1]
			list1[pos] = last
			list1[#list1] = nil
			if last and last ~= contact then
				if last.colliderID1 == contact.colliderID1 then
					last.colliderIndex1 = pos
				else
					last.colliderIndex2 = pos
				end
			end
		end
	end
	local cache2 = worldData.colliderCaches[contact.colliderID2]
	local list2 = cache2 and cache2.contactList
	if list2 then
		local pos = contact.colliderIndex2
		if pos and list2[pos] == contact then
			local last = list2[#list2]
			list2[pos] = last
			list2[#list2] = nil
			if last and last ~= contact then
				if last.colliderID1 == contact.colliderID2 then
					last.colliderIndex1 = pos
				else
					last.colliderIndex2 = pos
				end
			end
		end
	end
	contact.colliderIndex1 = nil
	contact.colliderIndex2 = nil
	if physicsInternal.eventColliderContactRemoved then
		physicsInternal.eventColliderContactRemoved(worldData, contact)
	end
	contact.active = false
	contact.contactIndex = nil
	contact.solve = false
	contact.pointCount = 0
	contact.lastSolvedStep = -1
	contact.referenceSide = 0
	contact.referenceEdge = 0
	contact.incidentEdge = 0
	local points = contact.points
	for i = 1, 2 do
		local point = points[i]
		point.normalImpulse = 0
		point.tangentImpulse = 0
	end
end

function worldInternal.sameFeature(oldFeatureID, oldCellA, oldCellB, oldLocal, source)
	local sourceCellA = source.gridCellA or 0
	local sourceCellB = source.gridCellB or 0
	local sourceLocal = source.gridLocal or 0
	if oldCellA ~= 0 or oldCellB ~= 0 then
		return sourceLocal ~= 0 and oldCellA == sourceCellA and oldCellB == sourceCellB and oldLocal == sourceLocal
	end
	if sourceCellA ~= 0 or sourceCellB ~= 0 then
		return false
	end
	return oldFeatureID == source.featureID
end

function worldInternal.mergeManifold(worldData, contact, manifold)
	local oldID1, oldNormal1, oldTangent1 = nil, 0, 0
	local oldID2, oldNormal2, oldTangent2 = nil, 0, 0
	local oldA1, oldB1, oldL1 = 0, 0, 0
	local oldA2, oldB2, oldL2 = 0, 0, 0
	if contact.active then
		local oldPoint1 = contact.points[1]
		if oldPoint1 then
			oldID1, oldNormal1, oldTangent1 = oldPoint1.featureID, oldPoint1.normalImpulse, oldPoint1.tangentImpulse
			if contact.gridContact then
				oldA1, oldB1, oldL1 = oldPoint1.gridCellA or 0, oldPoint1.gridCellB or 0, oldPoint1.gridLocal or 0
			end
		end
		if contact.pointCount >= 2 then
			local oldPoint2 = contact.points[2]
			oldID2, oldNormal2, oldTangent2 = oldPoint2.featureID, oldPoint2.normalImpulse, oldPoint2.tangentImpulse
			if contact.gridContact then
				oldA2, oldB2, oldL2 = oldPoint2.gridCellA or 0, oldPoint2.gridCellB or 0, oldPoint2.gridLocal or 0
			end
		end
	end
	contact.normalX = manifold.normalX
	contact.normalY = manifold.normalY
	contact.depth = manifold.depth
	contact.referenceSide = manifold.referenceSide
	contact.referenceEdge = manifold.referenceEdge
	contact.incidentEdge = manifold.incidentEdge
	local pointCount = manifold.pointCount
	contact.pointCount = pointCount
	local points = contact.points
	if contact.gridContact then
		local sameFeature = worldInternal.sameFeature
		for i = 1, pointCount do
			local source = manifold.points[i]
			local target = points[i]
			target.x = source.x
			target.y = source.y
			target.depth = source.depth
			target.featureID = source.featureID
			target.gridCellA = source.gridCellA or 0
			target.gridCellB = source.gridCellB or 0
			target.gridLocal = source.gridLocal or 0
			if oldID1 and sameFeature(oldID1, oldA1, oldB1, oldL1, source) then
				target.normalImpulse = oldNormal1
				target.tangentImpulse = oldTangent1
			elseif oldID2 and sameFeature(oldID2, oldA2, oldB2, oldL2, source) then
				target.normalImpulse = oldNormal2
				target.tangentImpulse = oldTangent2
			else
				target.normalImpulse = 0
				target.tangentImpulse = 0
			end
		end
	else
		for i = 1, pointCount do
			local source = manifold.points[i]
			local target = points[i]
			target.x = source.x
			target.y = source.y
			target.depth = source.depth
			target.featureID = source.featureID
			if oldID1 and oldID1 == source.featureID then
				target.normalImpulse = oldNormal1
				target.tangentImpulse = oldTangent1
			elseif oldID2 and oldID2 == source.featureID then
				target.normalImpulse = oldNormal2
				target.tangentImpulse = oldTangent2
			else
				target.normalImpulse = 0
				target.tangentImpulse = 0
			end
		end
	end
	for i = pointCount + 1, 2 do
		local target = points[i]
		target.normalImpulse = 0
		target.tangentImpulse = 0
	end
	worldInternal.activateContact(worldData, contact)
end

function worldInternal.buildManifold(contact, manifold, colliderData1, colliderCache1, colliderData2, colliderCache2)
	local shape1 = colliderData1[COLLIDER_DATA_SHAPE]
	local shape2 = colliderData2[COLLIDER_DATA_SHAPE]
	local shapeType = TLP2D.Shape.Type
	local isCircle1 = shape1 == TLP2D_Shape_Type_Circle
	local isCircle2 = shape2 == TLP2D_Shape_Type_Circle
	contact.isCircle1 = isCircle1
	contact.isCircle2 = isCircle2
	local wasGridContact = contact.gridContact == true
	local isGridContact = shape1 == shapeType.Grid or shape2 == shapeType.Grid
	contact.gridContact = isGridContact
	physicsInternal.colliderEnsureTransform(colliderData1, colliderCache1)
	physicsInternal.colliderEnsureTransform(colliderData2, colliderCache2)
	if isGridContact or wasGridContact then
		for i = 1, 2 do
			local scratchPoint = manifold.points[i]
			scratchPoint.gridCellA, scratchPoint.gridCellB, scratchPoint.gridLocal = 0, 0, 0
		end
		if wasGridContact and not isGridContact then
			for i = 1, 2 do
				local oldPoint = contact.points[i]
				oldPoint.gridCellA, oldPoint.gridCellB, oldPoint.gridLocal = 0, 0, 0
			end
		end
	end
	local vertices1 = colliderCache1.transformedVertices
	local vertices2 = colliderCache2.transformedVertices
	local shapeData1 = colliderData1[COLLIDER_DATA_SHAPE_DATA]
	local shapeData2 = colliderData2[COLLIDER_DATA_SHAPE_DATA]
	-- Grid shapes are unions of solid cells; they compose cell manifolds.
	if shape1 == shapeType.Grid then
		return physicsInternal.buildGridOtherManifold(shapeData1, colliderCache1, shape2, shapeData2, colliderCache2, manifold)
	elseif shape2 == shapeType.Grid then
		local hit = physicsInternal.buildGridOtherManifold(shapeData2, colliderCache2, shape1, shapeData1, colliderCache1, manifold)
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	end
	-- Point and Line shapes (zero-area).
	if shape1 == shapeType.Point then
		local px, py = colliderCache1.worldX, colliderCache1.worldY
		if isCircle2 then
			return physicsInternal.buildPointCircleManifold(px, py, colliderCache2.worldX, colliderCache2.worldY, shapeData2, manifold)
		end
		return physicsInternal.buildPointPolygonManifold(px, py, vertices2, manifold)
	elseif shape2 == shapeType.Point then
		local px, py = colliderCache2.worldX, colliderCache2.worldY
		local hit
		if isCircle1 then
			hit = physicsInternal.buildPointCircleManifold(px, py, colliderCache1.worldX, colliderCache1.worldY, shapeData1, manifold)
		else
			hit = physicsInternal.buildPointPolygonManifold(px, py, vertices1, manifold)
		end
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	elseif shape1 == shapeType.Line then
		local v1, v2 = vertices1[1], vertices1[2]
		if isCircle2 then
			return physicsInternal.buildLineCircleManifold(v1[1], v1[2], v2[1], v2[2], colliderCache2.worldX, colliderCache2.worldY, shapeData2, manifold)
		end
		local prefX, prefY = 0, 0
		if contact.active then prefX, prefY = -contact.normalX, -contact.normalY end
		return physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], vertices2, manifold, prefX, prefY)
	elseif shape2 == shapeType.Line then
		local v1, v2 = vertices2[1], vertices2[2]
		local hit
		if isCircle1 then
			hit = physicsInternal.buildLineCircleManifold(v1[1], v1[2], v2[1], v2[2], colliderCache1.worldX, colliderCache1.worldY, shapeData1, manifold)
		else
			local prefX, prefY = 0, 0
			if contact.active then prefX, prefY = contact.normalX, contact.normalY end
			hit = physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], vertices1, manifold, prefX, prefY)
		end
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	end
	if isCircle1 and isCircle2 then
		return physicsInternal.buildCircleCircleManifold(
			colliderCache1.worldX,
			colliderCache1.worldY,
			shapeData1,
			colliderCache2.worldX,
			colliderCache2.worldY,
			shapeData2,
			manifold
		)
	elseif isCircle1 then
		return physicsInternal.buildCirclePolygonManifold(
			colliderCache1.worldX,
			colliderCache1.worldY,
			shapeData1,
			vertices2,
			manifold
		)
	elseif isCircle2 then
		local hit = physicsInternal.buildCirclePolygonManifold(
			colliderCache2.worldX,
			colliderCache2.worldY,
			shapeData2,
			vertices1,
			manifold
		)
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	else
		local previousSide = contact.active and contact.referenceSide or 0
		local previousEdge = contact.active and contact.referenceEdge or 0
		local previousIncidentEdge = contact.active and contact.incidentEdge or 0
		return physicsInternal.buildPolygonPolygonManifold(
			vertices1,
			#vertices1,
			1,
			vertices2,
			#vertices2,
			1,
			previousSide,
			previousEdge,
			previousIncidentEdge,
			manifold
		)
	end
end

function worldInternal.tryPair(worldData, colliderID, otherColliderID, stepIndex)
	if otherColliderID == colliderID then
		return
	end
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local colliderData = collidersData[colliderID]
	local otherColliderData = collidersData[otherColliderID]
	if not colliderData or not otherColliderData then
		return
	end
	local colliderCache = colliderCaches[colliderID]
	local otherColliderCache = colliderCaches[otherColliderID]
	if not colliderCache or not otherColliderCache then
		return
	end
	if colliderData[COLLIDER_DATA_BODY] == otherColliderData[COLLIDER_DATA_BODY] then
		return
	end
	local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
	local otherBodyData = worldData.bodiesData[otherColliderData[COLLIDER_DATA_BODY]]
	if not bodyData or not otherBodyData then
		return
	end
	if
		bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic
		and otherBodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic
	then
		return
	end
	local lowerID, higherID = colliderID, otherColliderID
	if otherColliderID < colliderID then
		lowerID, higherID = otherColliderID, colliderID
	end
	local lowerCache = worldData.contactCache[lowerID]
	local record = lowerCache and lowerCache[higherID] or nil
	local lowerData = collidersData[lowerID]
	local higherData = collidersData[higherID]
	local lowerColliderCache = colliderCaches[lowerID]
	local higherColliderCache = colliderCaches[higherID]
	if
		not physicsInternal.jointsAllowCollision(
			worldData,
			lowerData[COLLIDER_DATA_BODY],
			higherData[COLLIDER_DATA_BODY]
		)
	then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if
		not physicsInternal.colliderIsAttachedShaped(lowerData, lowerColliderCache)
		or not physicsInternal.colliderIsAttachedShaped(higherData, higherColliderCache)
	then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if not physicsInternal.layerMaskOverlap(lowerData[COLLIDER_DATA_LAYER_MASK], higherData[COLLIDER_DATA_LAYER_MASK]) then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	local aabb1 = physicsInternal.colliderEnsureTransform(lowerData, lowerColliderCache)
	local aabb2 = physicsInternal.colliderEnsureTransform(higherData, higherColliderCache)
	if not TLP2D_Collision_checkAABB(aabb1, aabb2) then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if not record then
		record = worldInternal.createContactRecord(worldData, lowerID, higherID)
	end
	if record.seenStep == stepIndex then
		return
	end
	record.seenStep = stepIndex
	local manifold = worldData.scratchManifold
	local hit = worldInternal.buildManifold(record, manifold, lowerData, lowerColliderCache, higherData, higherColliderCache)
	if hit then
		worldInternal.mergeManifold(worldData, record, manifold)
	elseif record.active then
		worldInternal.deactivateContact(worldData, record)
	end
end

function worldInternal.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
	bodyCache.boundaryMinX = false
	bodyCache.boundaryMaxX = false
	bodyCache.boundaryMinY = false
	bodyCache.boundaryMaxY = false
	local aabbMinX, aabbMinY, aabbMaxX, aabbMaxY = physicsInternal.bodyUnionAABB(bodyCache)
	local width = aabbMaxX - aabbMinX
	local height = aabbMaxY - aabbMinY
	local boundaryWidth = maxX - minX
	local boundaryHeight = maxY - minY
	local correctionX, correctionY = 0, 0
	local hitX, hitY = false, false
	if width >= boundaryWidth then
		correctionX = (minX + maxX) * 0.5 - (aabbMinX + aabbMaxX) * 0.5
		hitX = true
		bodyCache.boundaryMinX = true
		bodyCache.boundaryMaxX = true
	elseif aabbMinX < minX then
		correctionX = minX - aabbMinX
		hitX = true
		bodyCache.boundaryMinX = true
	elseif aabbMaxX > maxX then
		correctionX = maxX - aabbMaxX
		hitX = true
		bodyCache.boundaryMaxX = true
	end
	if height >= boundaryHeight then
		correctionY = (minY + maxY) * 0.5 - (aabbMinY + aabbMaxY) * 0.5
		hitY = true
		bodyCache.boundaryMinY = true
		bodyCache.boundaryMaxY = true
	elseif aabbMinY < minY then
		correctionY = minY - aabbMinY
		hitY = true
		bodyCache.boundaryMinY = true
	elseif aabbMaxY > maxY then
		correctionY = maxY - aabbMaxY
		hitY = true
		bodyCache.boundaryMaxY = true
	end
	if hitX or hitY then
		bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + correctionX
		bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + correctionY
		if hitX then
			bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
		end
		if hitY then
			bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
		end
		physicsInternal.markBodyChildrenDirty(bodyCache)
	end
end

function worldInternal.broadphase(worldData, stepIndex)
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local mode = worldData.broadphase
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	local queryStack = worldData.queryStack
	local queryResults = worldData.queryResults
	local spatialQueryScratch = worldData.spatialQueryScratch
	local active = worldData.activeColliderIDs
	if not active then
		active = {}
		worldData.activeColliderIDs = active
	end
	local oldActiveCount = #active
	for i = 1, oldActiveCount do
		local colliderCache = colliderCaches[active[i]]
		if colliderCache then
			colliderCache.broadphaseActive = false
			local hits = colliderCache.broadphaseStaticHits
			for h = #hits, 1, -1 do
				hits[h] = nil
			end
		end
	end
	local activeCount = 0
	local dynamicBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
	for i = 1, #dynamicBodyIDs do
		local bodyCache = bodyCaches[dynamicBodyIDs[i]]
		if bodyCache and bodyCache.awake then
			local colliderIDs = bodyCache.colliderIDs
			for j = 1, #colliderIDs do
				local colliderID = colliderIDs[j]
				local colliderData = collidersData[colliderID]
				local colliderCache = colliderCaches[colliderID]
				if
					colliderData
					and colliderCache
					and not colliderCache.broadphaseActive
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					colliderCache.broadphaseActive = true
					activeCount = activeCount + 1
					active[activeCount] = colliderID
				end
			end
		end
	end
	local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
	for i = 1, #kinematicBodyIDs do
		local bodyID = kinematicBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if
			bodyData
			and bodyCache
			and (
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			)
		then
			local colliderIDs = bodyCache.colliderIDs
			for j = 1, #colliderIDs do
				local colliderID = colliderIDs[j]
				local colliderData = collidersData[colliderID]
				local colliderCache = colliderCaches[colliderID]
				if
					colliderData
					and colliderCache
					and not colliderCache.broadphaseActive
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					colliderCache.broadphaseActive = true
					activeCount = activeCount + 1
					active[activeCount] = colliderID
				end
			end
		end
	end
	for i = oldActiveCount, activeCount + 1, -1 do
		active[i] = nil
	end
	worldInternal.clearRecordList(worldData.activeContactRecords)
	if activeCount == 0 then
		return
	end
	local staticCount = worldData.staticShapedColliderCount or 0
	local useStaticPass = mode == "hybrid" and staticCount > 0 and staticCount * 4 <= activeCount
	if useStaticPass then
		local staticColliderIDs = worldData.staticShapedColliderIDs or {}
		for i = 1, #staticColliderIDs do
			local colliderID = staticColliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
				local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
				local count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					local otherID = queryResults[c].customData
					local otherCache = colliderCaches[otherID]
					if otherCache and otherCache.broadphaseActive then
						local hits = otherCache.broadphaseStaticHits
						hits[#hits + 1] = colliderID
					end
					queryResults[c] = nil
				end
			end
		end
	end
	for ai = 1, activeCount do
		local colliderID = active[ai]
		local colliderData = collidersData[colliderID]
		local colliderCache = colliderCaches[colliderID]
		if colliderData and colliderCache then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			if useStaticPass then
				local hits = colliderCache.broadphaseStaticHits
				for h = 1, #hits do
					worldInternal.tryPair(worldData, colliderID, hits[h], stepIndex)
					hits[h] = nil
				end
			end
			if mode == "hash" then
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					spatialQueryScratch,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			elseif mode == "tree" or (mode == "hybrid" and (useStaticPass or staticCount == 0)) then
				local count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			else
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					spatialQueryScratch,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
				count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			end
		end
	end
	local contactStamp = (worldData.activeContactStampCounter or 0) + 1
	worldData.activeContactStampCounter = contactStamp
	local activeContacts = worldData.activeContactRecords
	local contactCount = 0
	for ai = 1, activeCount do
		local colliderCache = colliderCaches[active[ai]]
		local contacts = colliderCache and colliderCache.contactList
		if contacts then
			for k = 1, #contacts do
				local contact = contacts[k]
				if contact.active and contact.contactActiveStamp ~= contactStamp then
					contact.contactActiveStamp = contactStamp
					contactCount = contactCount + 1
					activeContacts[contactCount] = contact
				end
			end
		end
	end
end

function worldInternal.pruneContacts(worldData, stepIndex)
	local active = worldData.activeContactRecords
	local write = 0
	for i = 1, #active do
		local contact = active[i]
		if contact.active then
			if contact.seenStep ~= stepIndex then
				local cache1, cache2 = contact.colliderCache1, contact.colliderCache2
				if (cache1 and cache1.broadphaseActive) or (cache2 and cache2.broadphaseActive) then
					worldInternal.deactivateContact(worldData, contact)
				end
			end
			if contact.active then
				write = write + 1
				active[write] = contact
			end
		end
	end
	for i = #active, write + 1, -1 do
		active[i] = nil
	end
end

function worldInternal.findIslandRoot(worldData, bodyID)
	local bodyCaches = worldData.bodyCaches
	local root = bodyID
	while true do
		local parent = bodyCaches[root].islandParent
		if parent == root then
			break
		end
		root = parent
	end
	while bodyID ~= root do
		local cache = bodyCaches[bodyID]
		local parent = cache.islandParent
		cache.islandParent = root
		bodyID = parent
	end
	return root
end

function worldInternal.unionIslands(worldData, bodyID1, bodyID2)
	local root1 = worldInternal.findIslandRoot(worldData, bodyID1)
	local root2 = worldInternal.findIslandRoot(worldData, bodyID2)
	if root1 == root2 then
		return root1
	end
	local bodyCaches = worldData.bodyCaches
	local cache1, cache2 = bodyCaches[root1], bodyCaches[root2]
	if cache1.islandRank < cache2.islandRank then
		root1, root2 = root2, root1
		cache1, cache2 = cache2, cache1
	end
	cache2.islandParent = root1
	if cache1.islandRank == cache2.islandRank then
		cache1.islandRank = cache1.islandRank + 1
	end
	return root1
end

function worldInternal.updateIslandsAndWake(worldData)
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awake = worldData.awakeDynamicBodyIDs
	if not awake then
		awake = {}
		worldData.awakeDynamicBodyIDs = awake
		worldData.awakeDynamicIndex = {}
	end
	local function wakeIslandBody(bodyID)
		local cache = bodyCaches[bodyID]
		if not cache then
			return nil
		end
		if not cache.awake then
			worldInternal.wakeBodyByID(worldData, bodyID)
			cache.islandParent = bodyID
			cache.islandRank = 1
			cache.islandAwake = false
		end
		return cache
	end
	for i = 1, #awake do
		local cache = bodyCaches[awake[i]]
		cache.islandParent = awake[i]
		cache.islandRank = 1
		cache.islandAwake = false
	end
	local function processDynamicBody(bodyID)
		local bodyCache = bodyCaches[bodyID]
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		for ci = 1, #colliderIDs do
			local colliderCache = worldData.colliderCaches[colliderIDs[ci]]
			local contacts = colliderCache and colliderCache.contactList
			if contacts then
				for k = 1, #contacts do
					local contact = contacts[k]
					if contact.active then
						local otherID = nil
						local otherCache = nil
						local otherData = nil
						if contact.bodyID1 == bodyID then
							otherID = contact.bodyID2
							otherCache = contact.cache2
							otherData = contact.bodyData2
						else
							otherID = contact.bodyID1
							otherCache = contact.cache1
							otherData = contact.bodyData1
						end
						if otherData then
							local otherType = otherData[BODY_DATA_TYPE]
							if otherType == TLP2D_Body_Type_Dynamic then
								wakeIslandBody(otherID)
								worldInternal.unionIslands(worldData, bodyID, otherID)
							elseif otherType == TLP2D_Body_Type_Kinematic then
								if
									otherData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
									or otherData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
									or otherData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
								then
									bodyCache.sleepBlocked = true
								end
							end
						end
					end
				end
			end
		end
		local jointIDs = bodyCache.jointIDs
		local jointsData = worldData.jointsData
		if jointsData and jointIDs then
			for ji = 1, #jointIDs do
				local joint = jointsData[jointIDs[ji]]
				if joint then
					local otherID = joint.bodyID1 == bodyID and joint.bodyID2 or joint.bodyID1
					local otherData = otherID ~= 0 and bodiesData[otherID] or nil
					local otherType = otherData and otherData[BODY_DATA_TYPE] or 0
					if otherType == TLP2D_Body_Type_Dynamic then
						local otherCache = wakeIslandBody(otherID)
						worldInternal.unionIslands(worldData, bodyID, otherID)
						if joint.motorEnabled and otherCache then
							bodyCache.sleepBlocked = true
							otherCache.sleepBlocked = true
						end
					elseif joint.motorEnabled then
						bodyCache.sleepBlocked = true
					elseif otherType == TLP2D_Body_Type_Kinematic and otherData then
						if
							otherData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
							or otherData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
							or otherData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
							then
							bodyCache.sleepBlocked = true
						end
					end
				end
			end
		end
	end
	local movingKinematics = worldData.movingKinematicBodyIDs
	if movingKinematics then
		for mi = 1, #movingKinematics do
			local bodyID = movingKinematics[mi]
			local bodyCache = bodyCaches[bodyID]
			local colliderIDs = bodyCache.colliderIDs
			for ci = 1, #colliderIDs do
				local colliderCache = worldData.colliderCaches[colliderIDs[ci]]
				local contacts = colliderCache and colliderCache.contactList
				if contacts then
					for k = 1, #contacts do
						local contact = contacts[k]
						if contact.active then
							local otherType = contact.bodyData2 and contact.bodyData2[BODY_DATA_TYPE] or 0
							local otherID, otherCache = contact.bodyID2, contact.cache2
							if contact.bodyID2 == bodyID then
								otherType = contact.bodyData1 and contact.bodyData1[BODY_DATA_TYPE] or 0
								otherID, otherCache = contact.bodyID1, contact.cache1
							end
							if otherType == TLP2D_Body_Type_Dynamic and otherCache then
								otherCache.sleepBlocked = true
								wakeIslandBody(otherID)
							end
						end
					end
				end
			end
			local jointIDs = bodyCache.jointIDs
			local jointsData = worldData.jointsData
			if jointsData and jointIDs then
				for ji = 1, #jointIDs do
					local joint = jointsData[jointIDs[ji]]
					if joint then
						for endIndex = 1, 2 do
							local otherID = endIndex == 1 and joint.bodyID1 or joint.bodyID2
							if otherID ~= 0 and otherID ~= bodyID then
								local otherData = bodiesData[otherID]
								if otherData and otherData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
									local otherCache = wakeIslandBody(otherID)
									if otherCache then
										otherCache.sleepBlocked = true
									end
								end
							end
						end
					end
				end
			end
		end
	end
	local motorJointIDs = worldData.motorJointIDs
	local jointsData = worldData.jointsData
	if motorJointIDs and jointsData then
		for ji = 1, #motorJointIDs do
			local joint = jointsData[motorJointIDs[ji]]
			if joint and joint.motorEnabled then
				local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
				local b1 = bodyID1 ~= 0 and bodiesData[bodyID1] or nil
				local b2 = bodyID2 ~= 0 and bodiesData[bodyID2] or nil
				local dyn1 = b1 and b1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local dyn2 = b2 and b2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				if dyn1 then
					local c1 = wakeIslandBody(bodyID1)
					if c1 then
						c1.sleepBlocked = true
					end
				end
				if dyn2 then
					local c2 = wakeIslandBody(bodyID2)
					if c2 then
						c2.sleepBlocked = true
					end
				end
				if dyn1 and dyn2 then
					worldInternal.unionIslands(worldData, bodyID1, bodyID2)
				end
			end
		end
	end
	local i = 1
	while i <= #awake do
		processDynamicBody(awake[i])
		i = i + 1
	end
	for i = 1, #awake do
		local root = worldInternal.findIslandRoot(worldData, awake[i])
		bodyCaches[root].islandAwake = true
	end
end

function worldInternal.updateSleep(worldData, deltaTime)
	if not worldData.sleepingEnabled then
		return
	end
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awake = worldData.awakeDynamicBodyIDs
	if not awake then
		return
	end
	local linearThreshold = worldData.sleepLinearThreshold
	local linearThresholdSq = linearThreshold * linearThreshold
	local angularThreshold = worldData.sleepAngularThreshold
	local timeThreshold = worldData.sleepTimeThreshold
	for i = 1, #awake do
		local cache = bodyCaches[awake[i]]
		cache.islandCanSleep = true
		cache.islandMinSleep = math_huge
		local bodyData = bodiesData[awake[i]]
		local velocityX = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local velocityY = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		local lowMotion = velocityX * velocityX + velocityY * velocityY <= linearThresholdSq
			and math_abs(angularVelocity) <= angularThreshold
		if lowMotion then
			cache.sleepTime = cache.sleepTime + deltaTime
		else
			cache.sleepTime = 0
		end
	end
	for i = 1, #awake do
		local bodyID = awake[i]
		local cache = bodyCaches[bodyID]
		local root = worldInternal.findIslandRoot(worldData, bodyID)
		local rootCache = bodyCaches[root]
		if cache.sleepTime <= 0 or cache.sleepBlocked then
			rootCache.islandCanSleep = false
		end
		if cache.sleepTime < rootCache.islandMinSleep then
			rootCache.islandMinSleep = cache.sleepTime
		end
	end
	local i = 1
	while i <= #awake do
		local bodyID = awake[i]
		local cache = bodyCaches[bodyID]
		local root = worldInternal.findIslandRoot(worldData, bodyID)
		local rootCache = bodyCaches[root]
		if rootCache.islandCanSleep and rootCache.islandMinSleep >= timeThreshold then
			worldInternal.sleepBodyByID(worldData, bodyID, true)
		else
			i = i + 1
		end
	end
end

--#region Continuous collision detection (exact swept distance, conservative advancement)
(function()
	local HIT_TOL = 1e-4
	local MAX_ITER = 96
	local MAX_ARC_STEP = 0.5
	local math_ceil = math.ceil
	local RECT_X = { -1, 1, 1, -1 }
	local RECT_Y = { -1, -1, 1, 1 }

	local geomA = { circle = false, kind = 0, cx = 0, cy = 0, radius = 0, count = 0, x = {}, y = {} }
	local geomB = { circle = false, kind = 0, cx = 0, cy = 0, radius = 0, count = 0, x = {}, y = {} }
	local cellGeomA = { kind = 2, count = 4, x = { 0, 0, 0, 0 }, y = { 0, 0, 0, 0 } }
	local cellGeomB = { kind = 2, count = 4, x = { 0, 0, 0, 0 }, y = { 0, 0, 0, 0 } }
	local motionA = { x0 = 0, y0 = 0, rot0 = 0, dx = 0, dy = 0, dr = 0 }
	local motionB = { x0 = 0, y0 = 0, rot0 = 0, dx = 0, dy = 0, dr = 0 }
	local phaseTimes = { 0, 0, 0, 0 }

	local startX, startY, startRot = {}, {}, {}
	local deltaX, deltaY, deltaRot = {}, {}, {}
	local fraction, bodyRMax, preparedStamp, moverStamp = {}, {}, {}, {}
	local hitNX, hitNY = {}, {}
	local stampCounter = 0
	local candidateStampCounter = 0
	local scratchDirty = false
	local scratchMovers = {}
	local candidateStamp = {}
	local ccdCandidateList = {}
	local moverColliderIDs = {}
	local scratchMaps = {
		startX,
		startY,
		startRot,
		deltaX,
		deltaY,
		deltaRot,
		fraction,
		bodyRMax,
		preparedStamp,
		moverStamp,
		hitNX,
		hitNY,
		candidateStamp,
	}

	local function addCCDCandidate(cid, excludeID, cstamp, count, collidersData, colliderCaches)
		if cid == nil or cid == excludeID or candidateStamp[cid] == cstamp then
			return count
		end
		local cd = collidersData[cid]
		local cc = colliderCaches[cid]
		if cd and cc and physicsInternal.colliderIsAttachedShaped(cd, cc) then
			candidateStamp[cid] = cstamp
			count = count + 1
			ccdCandidateList[count] = cid
		end
		return count
	end

	local function colliderRMax(colliderData)
		local shape = colliderData[COLLIDER_DATA_SHAPE]
		local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		local lx = colliderData[COLLIDER_DATA_LOCAL_X]
		local ly = colliderData[COLLIDER_DATA_LOCAL_Y]
		local offset = math_sqrt(lx * lx + ly * ly)
		if shape == TLP2D_Shape_Type_Circle then
			return offset + shapeData
		elseif shape == TLP2D.Shape.Type.Point then
			return offset
		elseif shape == TLP2D.Shape.Type.Line then
			local r1 = math_sqrt(shapeData[1] * shapeData[1] + shapeData[2] * shapeData[2])
			local r2 = math_sqrt(shapeData[3] * shapeData[3] + shapeData[4] * shapeData[4])
			return offset + (r1 > r2 and r1 or r2)
		elseif shape == TLP2D_Shape_Type_Rectangle then
			return offset + 0.5 * math_sqrt(shapeData[1] * shapeData[1] + shapeData[2] * shapeData[2])
		elseif shape == TLP2D_Shape_Type_Polygon then
			local maxRadius = 0
			for i = 1, #shapeData do
				local v = shapeData[i]
				local r = math_sqrt(v[1] * v[1] + v[2] * v[2])
				if r > maxRadius then maxRadius = r end
			end
			return offset + maxRadius
		elseif shape == TLP2D.Shape.Type.Grid then
			local hw, hh = shapeData.width * 0.5, shapeData.height * 0.5
			return offset + math_sqrt(hw * hw + hh * hh)
		end
		return offset
	end

	local function prepareBody(worldData, bodyID, deltaTime, stamp)
		if preparedStamp[bodyID] == stamp then return end
		preparedStamp[bodyID] = stamp
		local bodyData = worldData.bodiesData[bodyID]
		local bodyCache = worldData.bodyCaches[bodyID]
		local bodyType = bodyData[BODY_DATA_TYPE]
		local moved = false
		if bodyType == TLP2D_Body_Type_Dynamic then
			moved = bodyCache.awake == true
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			moved = true
		end
		local dx, dy, dr = 0, 0, 0
		if moved then
			dx = bodyData[BODY_DATA_LINEAR_VELOCITY_X] * deltaTime
			dy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] * deltaTime
			dr = bodyData[BODY_DATA_ANGULAR_VELOCITY] * deltaTime
		end
		startX[bodyID] = bodyData[BODY_DATA_POSITION_X] - dx
		startY[bodyID] = bodyData[BODY_DATA_POSITION_Y] - dy
		startRot[bodyID] = bodyData[BODY_DATA_ROTATION] - dr
		deltaX[bodyID] = dx
		deltaY[bodyID] = dy
		deltaRot[bodyID] = dr
		fraction[bodyID] = 1
		hitNX[bodyID], hitNY[bodyID] = 0, 0
		local rmax = 0
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
				local r = colliderRMax(colliderData)
				if r > rmax then rmax = r end
			end
		end
		bodyRMax[bodyID] = rmax
	end

	local K_CIRCLE, K_POLYGON, K_POINT, K_LINE, K_GRID = 1, 2, 3, 4, 5
	local CELL_X = { -1, 1, 1, -1 }
	local CELL_Y = { -1, -1, 1, 1 }

	local function fillGridCellPolygon(geom, row, col, poly)
		local halfW, halfH = geom.gridHalfW, geom.gridHalfH
		local cellW, cellH = geom.gridCellW, geom.gridCellH
		local cx = -halfW + (col + 0.5) * cellW
		local cy = halfH - (row + 0.5) * cellH
		local cosT, sinT = geom.gridCos, geom.gridSin
		local hx, hy = cellW * 0.5, cellH * 0.5
		local ox, oy = geom.gridOriginX, geom.gridOriginY
		local px, py = poly.x, poly.y
		for i = 1, 4 do
			local lx = cx + CELL_X[i] * hx
			local ly = cy + CELL_Y[i] * hy
			px[i] = ox + lx * cosT - ly * sinT
			py[i] = oy + lx * sinT + ly * cosT
		end
		poly.kind = K_POLYGON
		poly.count = 4
	end

	local function fillGeometry(geom, colliderData, bodyX, bodyY, bodyRot)
		local shape = colliderData[COLLIDER_DATA_SHAPE]
		local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		local lx = colliderData[COLLIDER_DATA_LOCAL_X]
		local ly = colliderData[COLLIDER_DATA_LOCAL_Y]
		local cosB, sinB = math_cos(bodyRot), math_sin(bodyRot)
		local originX = bodyX + lx * cosB - ly * sinB
		local originY = bodyY + lx * sinB + ly * cosB
		if shape == TLP2D_Shape_Type_Circle then
			geom.kind = K_CIRCLE
			geom.cx, geom.cy = originX, originY
			geom.radius = shapeData
			geom.count = 0
			return
		end
		local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
		local totalRot = bodyRot + localRot
		local cosT, sinT = math_cos(totalRot), math_sin(totalRot)
		if shape == TLP2D.Shape.Type.Point then
			geom.kind = K_POINT
			geom.cx, geom.cy = originX, originY
			geom.count = 0
			return
		elseif shape == TLP2D.Shape.Type.Line then
			geom.kind = K_LINE
			local vx1, vy1, vx2, vy2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
			geom.x[1] = originX + vx1 * cosT - vy1 * sinT
			geom.y[1] = originY + vx1 * sinT + vy1 * cosT
			geom.x[2] = originX + vx2 * cosT - vy2 * sinT
			geom.y[2] = originY + vx2 * sinT + vy2 * cosT
			geom.count = 2
			return
		elseif shape == TLP2D.Shape.Type.Grid then
			geom.kind = K_GRID
			geom.gridOriginX, geom.gridOriginY = originX, originY
			geom.gridCos, geom.gridSin = cosT, sinT
			geom.gridHalfW, geom.gridHalfH = shapeData.width * 0.5, shapeData.height * 0.5
			geom.gridRows, geom.gridCols = shapeData.rows, shapeData.cols
			geom.gridCellW, geom.gridCellH = shapeData.width / shapeData.cols, shapeData.height / shapeData.rows
			geom.gridCells = shapeData.cells
			geom.count = 0
			return
		end
		geom.kind = K_POLYGON
		local gx, gy = geom.x, geom.y
		local count
		if shape == TLP2D_Shape_Type_Rectangle then
			count = 4
			local hw, hh = shapeData[1] * 0.5, shapeData[2] * 0.5
			for i = 1, 4 do
				local vx, vy = RECT_X[i] * hw, RECT_Y[i] * hh
				gx[i] = originX + vx * cosT - vy * sinT
				gy[i] = originY + vx * sinT + vy * cosT
			end
		else
			local source = shapeData
			count = #source
			for i = 1, count do
				local v = source[i]
				local vx, vy = v[1], v[2]
				gx[i] = originX + vx * cosT - vy * sinT
				gy[i] = originY + vx * sinT + vy * cosT
			end
		end
		geom.count = count
	end

	local function circlePolygonDistance(circle, poly)
		local px, py = circle.cx, circle.cy
		local radius = circle.radius
		local gx, gy = poly.x, poly.y
		local n = poly.count
		local inside = true
		for i = 1, n do
			local j = i == n and 1 or i + 1
			local ex, ey = gx[j] - gx[i], gy[j] - gy[i]
			local cross = ex * (py - gy[i]) - ey * (px - gx[i])
			if cross < 0 then
				inside = false
				break
			end
		end
		if inside then
			return -radius, 0, 1
		end
		local bestD2 = math_huge
		local bestX, bestY = 0, 0
		for i = 1, n do
			local j = i == n and 1 or i + 1
			local ax, ay = gx[i], gy[i]
			local ex, ey = gx[j] - ax, gy[j] - ay
			local len2 = ex * ex + ey * ey
			local t = 0
			if len2 > 0 then
				t = ((px - ax) * ex + (py - ay) * ey) / len2
				if t < 0 then t = 0 elseif t > 1 then t = 1 end
			end
			local cx, cy = ax + ex * t, ay + ey * t
			local dx, dy = px - cx, py - cy
			local d2 = dx * dx + dy * dy
			if d2 < bestD2 then
				bestD2 = d2
				bestX, bestY = cx, cy
			end
		end
		local d = math_sqrt(bestD2)
		if d <= 1e-15 then
			return -radius, 0, 1
		end
		return d - radius, (bestX - px) / d, (bestY - py) / d
	end

	local function supportValue(g, dx, dy)
		local kind = g.kind
		if kind == K_CIRCLE then
			return g.cx * dx + g.cy * dy + g.radius
		elseif kind == K_POINT then
			return g.cx * dx + g.cy * dy
		elseif kind == K_LINE then
			local a = g.x[1] * dx + g.y[1] * dy
			local b = g.x[2] * dx + g.y[2] * dy
			return a > b and a or b
		elseif kind == K_GRID then
			local cosT, sinT = g.gridCos, g.gridSin
			local dlx, dly = dx * cosT + dy * sinT, -dx * sinT + dy * cosT
			local halfW, halfH = g.gridHalfW, g.gridHalfH
			local cellW, cellH = g.gridCellW, g.gridCellH
			local best = -math_huge
			local cells = g.gridCells
			local cols = g.gridCols
			local offset = g.gridOriginX * dx + g.gridOriginY * dy
			local extra = math_abs(dlx) * cellW * 0.5 + math_abs(dly) * cellH * 0.5
			for row = 0, g.gridRows - 1 do
				local cy = halfH - (row + 0.5) * cellH
				local base = row * cols
				for col = 0, cols - 1 do
					if cells[base + col + 1] then
						local cx = -halfW + (col + 0.5) * cellW
						local value = cx * dlx + cy * dly + extra
						if value > best then best = value end
					end
				end
			end
			if best == -math_huge then return -math_huge end
			return offset + best
		end
		local gx, gy = g.x, g.y
		local best = -math_huge
		for i = 1, g.count do
			local d = gx[i] * dx + gy[i] * dy
			if d > best then best = d end
		end
		return best
	end

	local function axisSeparation(gA, gB, nx, ny)
		return -supportValue(gB, -nx, -ny) - supportValue(gA, nx, ny)
	end

	local function convexConsiderAxis(gA, gB, ax, ay, bestSep, bestNx, bestNy)
		local len = math_sqrt(ax * ax + ay * ay)
		if len <= 1e-15 then return bestSep, bestNx, bestNy end
		local nx, ny = ax / len, ay / len
		local sep = axisSeparation(gA, gB, nx, ny)
		if sep > bestSep then bestSep, bestNx, bestNy = sep, nx, ny end
		local sep2 = axisSeparation(gA, gB, -nx, -ny)
		if sep2 > bestSep then bestSep, bestNx, bestNy = sep2, -nx, -ny end
		return bestSep, bestNx, bestNy
	end

	local function convexDistance(gA, gB)
		local kindA, kindB = gA.kind, gB.kind
		if (kindA == K_POINT or kindA == K_LINE) and (kindB == K_POINT or kindB == K_LINE) then
			return math_huge, 0, 1
		end
		local bestSep = -math_huge
		local bestNx, bestNy = 0, 1
		if kindA == K_POLYGON then
			local ax, ay = gA.x, gA.y
			local n = gA.count
			for i = 1, n do
				local j = i == n and 1 or i + 1
				bestSep, bestNx, bestNy = convexConsiderAxis(gA, gB, ay[j] - ay[i], -(ax[j] - ax[i]), bestSep, bestNx, bestNy)
			end
		elseif kindA == K_LINE then
			bestSep, bestNx, bestNy = convexConsiderAxis(gA, gB, gA.y[1] - gA.y[2], gA.x[2] - gA.x[1], bestSep, bestNx, bestNy)
		end
		if kindB == K_POLYGON then
			local bx, by = gB.x, gB.y
			local n = gB.count
			for i = 1, n do
				local j = i == n and 1 or i + 1
				bestSep, bestNx, bestNy = convexConsiderAxis(gA, gB, by[j] - by[i], -(bx[j] - bx[i]), bestSep, bestNx, bestNy)
			end
		elseif kindB == K_LINE then
			bestSep, bestNx, bestNy = convexConsiderAxis(gA, gB, gB.y[1] - gB.y[2], gB.x[2] - gB.x[1], bestSep, bestNx, bestNy)
		end
		return bestSep, bestNx, bestNy
	end

	local function circlePointDistance(circle, point)
		local dx, dy = point.cx - circle.cx, point.cy - circle.cy
		local d = math_sqrt(dx * dx + dy * dy)
		if d <= 1e-15 then
			return -circle.radius, 0, 1
		end
		return d - circle.radius, dx / d, dy / d
	end

	local function circleLineDistance(circle, line)
		local ax, ay = line.x[1], line.y[1]
		local bx, by = line.x[2], line.y[2]
		local ex, ey = bx - ax, by - ay
		local len2 = ex * ex + ey * ey
		local t = 0
		if len2 > 0 then
			t = ((circle.cx - ax) * ex + (circle.cy - ay) * ey) / len2
			if t < 0 then t = 0 elseif t > 1 then t = 1 end
		end
		local px, py = ax + ex * t, ay + ey * t
		local dx, dy = px - circle.cx, py - circle.cy
		local d = math_sqrt(dx * dx + dy * dy)
		if d <= 1e-15 then
			local len = math_sqrt(len2)
			if len <= 0 then return -circle.radius, 0, 1 end
			return -circle.radius, -ey / len, ex / len
		end
		return d - circle.radius, dx / d, dy / d
	end

	local function distanceNonGrid(gA, gB)
		local kindA, kindB = gA.kind, gB.kind
		if kindA == K_CIRCLE and kindB == K_CIRCLE then
			local dx, dy = gB.cx - gA.cx, gB.cy - gA.cy
			local d = math_sqrt(dx * dx + dy * dy)
			if d <= 1e-15 then
				return -(gA.radius + gB.radius), 0, 1
			end
			return d - gA.radius - gB.radius, dx / d, dy / d
		elseif kindA == K_CIRCLE then
			if kindB == K_POLYGON then
				return circlePolygonDistance(gA, gB)
			elseif kindB == K_POINT then
				return circlePointDistance(gA, gB)
			elseif kindB == K_LINE then
				return circleLineDistance(gA, gB)
			end
		elseif kindB == K_CIRCLE then
			local d, nx, ny
			if kindA == K_POLYGON then
				d, nx, ny = circlePolygonDistance(gB, gA)
			elseif kindA == K_POINT then
				d, nx, ny = circlePointDistance(gB, gA)
			elseif kindA == K_LINE then
				d, nx, ny = circleLineDistance(gB, gA)
			end
			return d, -nx, -ny
		end
		return convexDistance(gA, gB)
	end

	local function exactConvexDistance(gA, gB)
		local minX, maxX, minY, maxY = gA.x[1], gA.x[1], gA.y[1], gA.y[1]
		for i = 2, gA.count do
			if gA.x[i] < minX then minX = gA.x[i] end
			if gA.x[i] > maxX then maxX = gA.x[i] end
			if gA.y[i] < minY then minY = gA.y[i] end
			if gA.y[i] > maxY then maxY = gA.y[i] end
		end
		local best2 = math_huge
		local bnx, bny = 0, 1
		for i = 1, gB.count do
			local px, py = gB.x[i], gB.y[i]
			local cx = px < minX and minX or (px > maxX and maxX or px)
			local cy = py < minY and minY or (py > maxY and maxY or py)
			local dx, dy = px - cx, py - cy
			local d2 = dx * dx + dy * dy
			if d2 > 0 and d2 < best2 then
				local d = math_sqrt(d2)
				best2, bnx, bny = d2, dx / d, dy / d
			end
		end
		for i = 1, gA.count do
			local px, py = gA.x[i], gA.y[i]
			for j = 1, gB.count do
				local j2 = j == gB.count and 1 or j + 1
				local ax, ay = gB.x[j], gB.y[j]
				local ex, ey = gB.x[j2] - ax, gB.y[j2] - ay
				local len2 = ex * ex + ey * ey
				local t = 0
				if len2 > 0 then
					t = ((px - ax) * ex + (py - ay) * ey) / len2
					if t < 0 then t = 0 elseif t > 1 then t = 1 end
				end
				local qx, qy = ax + ex * t, ay + ey * t
				local dx, dy = qx - px, qy - py
				local d2 = dx * dx + dy * dy
				if d2 > 0 and d2 < best2 then
					local d = math_sqrt(d2)
					best2, bnx, bny = d2, dx / d, dy / d
				end
			end
		end
		if best2 == math_huge then return 0, 0, 1 end
		return math_sqrt(best2), bnx, bny
	end

	local function gridToNonGrid(grid, other)
		local cell = cellGeomA
		local best = math_huge
		local bestNx, bestNy = 0, 1
		local cells = grid.gridCells
		local cols = grid.gridCols
		for row = 0, grid.gridRows - 1 do
			local base = row * cols
			for col = 0, cols - 1 do
				if cells[base + col + 1] then
					fillGridCellPolygon(grid, row, col, cell)
					local d, nx, ny
					if other.kind == K_CIRCLE then
						local cd, cnx, cny = circlePolygonDistance(other, cell)
						d, nx, ny = cd, -cnx, -cny
					elseif other.kind == K_POLYGON then
						d, nx, ny = convexDistance(cell, other)
						if d > 0 then d, nx, ny = exactConvexDistance(cell, other) end
					else
						d, nx, ny = convexDistance(cell, other)
					end
					if d < best then
						best, bestNx, bestNy = d, nx, ny
					end
				end
			end
		end
		return best, bestNx, bestNy
	end

	local function gridToGrid(gridA, gridB)
		local cellA, cellB = cellGeomA, cellGeomB
		local best = math_huge
		local bestNx, bestNy = 0, 1
		local cellsA, colsA = gridA.gridCells, gridA.gridCols
		local cellsB, colsB = gridB.gridCells, gridB.gridCols
		for rowA = 0, gridA.gridRows - 1 do
			local baseA = rowA * colsA
			for colA = 0, colsA - 1 do
				if cellsA[baseA + colA + 1] then
					fillGridCellPolygon(gridA, rowA, colA, cellA)
					for rowB = 0, gridB.gridRows - 1 do
						local baseB = rowB * colsB
						for colB = 0, colsB - 1 do
							if cellsB[baseB + colB + 1] then
								fillGridCellPolygon(gridB, rowB, colB, cellB)
								local d, nx, ny = convexDistance(cellA, cellB)
								if d > 0 then d, nx, ny = exactConvexDistance(cellA, cellB) end
								if d < best then
									best, bestNx, bestNy = d, nx, ny
								end
							end
						end
					end
				end
			end
		end
		return best, bestNx, bestNy
	end

	local function geometryDistance(gA, gB)
		if gA.kind == K_GRID and gB.kind == K_GRID then
			return gridToGrid(gA, gB)
		elseif gA.kind == K_GRID then
			return gridToNonGrid(gA, gB)
		elseif gB.kind == K_GRID then
			local d, nx, ny = gridToNonGrid(gB, gA)
			return d, -nx, -ny
		end
		return distanceNonGrid(gA, gB)
	end

	local function evaluateDistance(colliderDataA, mA, colliderDataB, mB, s)
		local ax, ay = mA.x0 + mA.dx * s, mA.y0 + mA.dy * s
		local bx, by = mB.x0 + mB.dx * s, mB.y0 + mB.dy * s
		fillGeometry(geomA, colliderDataA, ax, ay, mA.rot0 + mA.dr * s)
		fillGeometry(geomB, colliderDataB, bx, by, mB.rot0 + mB.dr * s)
		return geometryDistance(geomA, geomB)
	end

	local function supportPoint(geom, dirX, dirY)
		local kind = geom.kind
		if kind == K_CIRCLE then
			return geom.cx + geom.radius * dirX, geom.cy + geom.radius * dirY
		elseif kind == K_POINT then
			return geom.cx, geom.cy
		elseif kind == K_LINE then
			local d1 = geom.x[1] * dirX + geom.y[1] * dirY
			local d2 = geom.x[2] * dirX + geom.y[2] * dirY
			if d2 > d1 then return geom.x[2], geom.y[2] end
			return geom.x[1], geom.y[1]
		elseif kind == K_GRID then
			local best = -math_huge
			local bestX, bestY = geom.gridOriginX, geom.gridOriginY
			local cells = geom.gridCells
			local cols = geom.gridCols
			for row = 0, geom.gridRows - 1 do
				local base = row * cols
				for col = 0, cols - 1 do
					if cells[base + col + 1] then
						fillGridCellPolygon(geom, row, col, cellGeomA)
						local px, py = cellGeomA.x, cellGeomA.y
						for i = 1, 4 do
							local d = px[i] * dirX + py[i] * dirY
							if d > best then
								best = d
								bestX, bestY = px[i], py[i]
							end
						end
					end
				end
			end
			return bestX, bestY
		end
		local gx, gy = geom.x, geom.y
		local best = -math_huge
		local bestX, bestY = gx[1], gy[1]
		for i = 1, geom.count do
			local px, py = gx[i], gy[i]
			local d = px * dirX + py * dirY
			if d > best then
				best = d
				bestX, bestY = px, py
			end
		end
		return bestX, bestY
	end

	local function closingRate(mA, mB, s, nx, ny)
		local ax, ay = mA.x0 + mA.dx * s, mA.y0 + mA.dy * s
		local bx, by = mB.x0 + mB.dx * s, mB.y0 + mB.dy * s
		local pax, pay = supportPoint(geomA, nx, ny)
		local pbx, pby = supportPoint(geomB, -nx, -ny)
		local vax = mA.dx - mA.dr * (pay - ay)
		local vay = mA.dy + mA.dr * (pax - ax)
		local vbx = mB.dx - mB.dr * (pby - by)
		local vby = mB.dy + mB.dr * (pbx - bx)
		return (vax - vbx) * nx + (vay - vby) * ny
	end

	local function sweepPhase(colliderDataA, colliderDataB, skin)
		local shapeA = colliderDataA[COLLIDER_DATA_SHAPE]
		local shapeB = colliderDataB[COLLIDER_DATA_SHAPE]
		local shapeType = TLP2D.Shape.Type
		local zeroAreaA = shapeA == shapeType.Point or shapeA == shapeType.Line
		local zeroAreaB = shapeB == shapeType.Point or shapeB == shapeType.Line
		if zeroAreaA and zeroAreaB then
			return nil
		end
		local rmaxA = colliderRMax(colliderDataA)
		local rmaxB = colliderRMax(colliderDataB)
		local rate = math_sqrt(motionA.dx * motionA.dx + motionA.dy * motionA.dy)
			+ math_abs(motionA.dr) * rmaxA
			+ math_sqrt(motionB.dx * motionB.dx + motionB.dy * motionB.dy)
			+ math_abs(motionB.dr) * rmaxB
		if rate <= 1e-15 then return nil end
		local s = 0
		local dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, 0)
		if dist <= 0 then
			-- Already overlapping or resting in the slop band. Let the contact
			-- solver resolve it; only extreme approach motion is clamped by CCD.
			local closing = closingRate(motionA, motionB, 0, nx, ny)
			if closing > math_max(0.5, skin * 8) then
				return 0, nx, ny
			end
			return nil
		end

		local contact = dist <= HIT_TOL * 2
		local iter = 0
		while not contact and iter < MAX_ITER do
			iter = iter + 1
			local step = (dist - HIT_TOL) / rate
			if step <= 0 then
				contact = true
				break
			end
			if s + step >= 1 then
				if dist - rate * (1 - s) > HIT_TOL * 2 then return nil end
				s = 1
				dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, s)
				if dist <= HIT_TOL * 2 then contact = true end
				break
			end
			s = s + step
			dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, s)
			if dist <= HIT_TOL * 2 then contact = true end
		end
		if not contact then
			if dist <= HIT_TOL * 8 then
				contact = true
			else
				return nil
			end
		end
		if skin <= 0 then
			if s == 0 then
				if dist <= 0 then return nil end
				local closing = closingRate(motionA, motionB, s, nx, ny)
				if closing <= 1e-12 then return nil end
			end
			return s, nx, ny
		end
		if dist <= 0 then return s, nx, ny end
		local closing = closingRate(motionA, motionB, s, nx, ny)
		if closing <= 1e-12 then return nil end
		local curS, curDist = s, dist
		local curNx, curNy = nx, ny
		local attempts = 0
		while attempts < 6 do
			attempts = attempts + 1
			local extra = (curDist + skin) / closing
			if extra < 0 then extra = 0 end
			local nextS = curS + extra
			if nextS > 1 then nextS = 1 end
			local d2, n2x, n2y = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, nextS)
			if d2 <= -skin * 0.25 then
				return nextS
			end
			if nextS >= 1 then
				if d2 <= 0 then return nextS, n2x, n2y end
				return nil
			end
			curS, curDist = nextS, d2
			curNx, curNy = n2x, n2y
			closing = closingRate(motionA, motionB, curS, curNx, curNy)
			if closing <= 1e-12 then
				if curDist <= 0 then return curS, curNx, curNy end
				return nil
			end
		end
		if curDist <= 0 then return curS, curNx, curNy end
		return nil
	end

	local function setMotion(motion, bodyID, g0, g1, f)
		local t0 = g0 < f and g0 or f
		local t1 = g1 < f and g1 or f
		local x0 = startX[bodyID] + deltaX[bodyID] * t0
		local y0 = startY[bodyID] + deltaY[bodyID] * t0
		local rot0 = startRot[bodyID] + deltaRot[bodyID] * t0
		local x1 = startX[bodyID] + deltaX[bodyID] * t1
		local y1 = startY[bodyID] + deltaY[bodyID] * t1
		local rot1 = startRot[bodyID] + deltaRot[bodyID] * t1
		motion.x0, motion.y0, motion.rot0 = x0, y0, rot0
		motion.dx, motion.dy, motion.dr = x1 - x0, y1 - y0, rot1 - rot0
	end

	local function sweepBodies(colliderDataA, bodyIDA, colliderDataB, bodyIDB, skin)
		local fA, fB = fraction[bodyIDA], fraction[bodyIDB]
		local n = 2
		phaseTimes[1], phaseTimes[2] = 0, 1
		if fA > 0 and fA < 1 then
			n = n + 1
			phaseTimes[n] = fA
		end
		if fB > 0 and fB < 1 then
			n = n + 1
			phaseTimes[n] = fB
		end
		for i = 2, n do
			local value = phaseTimes[i]
			local j = i - 1
			while j >= 1 and phaseTimes[j] > value do
				phaseTimes[j + 1] = phaseTimes[j]
				j = j - 1
			end
			phaseTimes[j + 1] = value
		end
		local rmaxA = colliderRMax(colliderDataA)
		local rmaxB = colliderRMax(colliderDataB)
		for i = 1, n - 1 do
			local g0, g1 = phaseTimes[i], phaseTimes[i + 1]
			if g1 > g0 + 1e-12 then
				setMotion(motionA, bodyIDA, g0, g1, fA)
				setMotion(motionB, bodyIDB, g0, g1, fB)
				local maxArc = math_max(math_abs(motionA.dr) * rmaxA, math_abs(motionB.dr) * rmaxB)
				local subCount = 1
				if maxArc > MAX_ARC_STEP then
					subCount = math_ceil(maxArc / MAX_ARC_STEP)
					if subCount > 128 then subCount = 128 end
				end
				for sub = 0, subCount - 1 do
					local subG0 = g0 + (g1 - g0) * sub / subCount
					local subG1 = g0 + (g1 - g0) * (sub + 1) / subCount
					setMotion(motionA, bodyIDA, subG0, subG1, fA)
					setMotion(motionB, bodyIDB, subG0, subG1, fB)
					local s, hnx, hny = sweepPhase(colliderDataA, colliderDataB, skin)
					if s then
						return subG0 + (subG1 - subG0) * s, hnx, hny
					end
				end
			end
		end
		return nil
	end

	local function clearScratch()
		for i = 1, #scratchMaps do
			local map = scratchMaps[i]
			for k in pairs(map) do
				map[k] = nil
			end
		end
		for i = 1, #phaseTimes do
			phaseTimes[i] = 0
		end
		scratchDirty = false
	end
	worldInternal.clearCCDScratch = clearScratch

	local function step(worldData, deltaTime)
		if scratchDirty then clearScratch() end
		local bodiesData = worldData.bodiesData
		local bodyCaches = worldData.bodyCaches
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		local colliderIDs = worldData.colliderIDs
		stampCounter = stampCounter + 1
		local stamp = stampCounter
		local moverCount = 0
		local movers = nil
		local dynamicBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
		for i = 1, #dynamicBodyIDs do
			local bodyID = dynamicBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyData[BODY_DATA_CCD] == true and bodyCache.awake == true then
				if
					(
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
						or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
						or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
					)
					and physicsInternal.bodyHasShapedCollider(bodyCache)
				then
					if not movers then movers = scratchMovers end
					prepareBody(worldData, bodyID, deltaTime, stamp)
					moverStamp[bodyID] = stamp
					moverCount = moverCount + 1
					movers[moverCount] = bodyID
				end
			end
		end
		local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
		for i = 1, #kinematicBodyIDs do
			local bodyID = kinematicBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyData[BODY_DATA_CCD] == true then
				if
					(
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
						or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
						or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
					)
					and physicsInternal.bodyHasShapedCollider(bodyCache)
				then
					if not movers then movers = scratchMovers end
					prepareBody(worldData, bodyID, deltaTime, stamp)
					moverStamp[bodyID] = stamp
					moverCount = moverCount + 1
					movers[moverCount] = bodyID
				end
			end
		end
		if moverCount == 0 then return end
		scratchDirty = true
		local moverColliderCount = 0
		for mi = 1, moverCount do
			local moverCache = bodyCaches[movers[mi]]
			local ids = moverCache.colliderIDs
			for ci = 1, #ids do
				local cid = ids[ci]
				local cd = collidersData[cid]
				local cc = colliderCaches[cid]
				if cd and cc and physicsInternal.colliderIsAttachedShaped(cd, cc) then
					moverColliderCount = moverColliderCount + 1
					moverColliderIDs[moverColliderCount] = cid
				end
			end
		end
		local skin = math_max(1e-4, worldData.penetrationSlop * 0.25)
		for _ = 1, 4 do
			local changed = false
			for mi = 1, moverCount do
				local bodyIDA = movers[mi]
				if fraction[bodyIDA] > 0 then
					local bodyDataA = bodiesData[bodyIDA]
					local bodyCacheA = bodyCaches[bodyIDA]
					local collidersA = bodyCacheA.colliderIDs
					for ca = 1, #collidersA do
						local colliderIDA = collidersA[ca]
						local colliderDataA = collidersData[colliderIDA]
						local colliderCacheA = colliderCaches[colliderIDA]
						if
							colliderDataA
							and colliderCacheA
							and physicsInternal.colliderIsAttachedShaped(colliderDataA, colliderCacheA)
						then
							local fA = fraction[bodyIDA]
							local aEndX = startX[bodyIDA] + deltaX[bodyIDA] * fA
							local aEndY = startY[bodyIDA] + deltaY[bodyIDA] * fA
							local rA = bodyRMax[bodyIDA]
							local aMinX = math_min(startX[bodyIDA], aEndX) - rA
							local aMinY = math_min(startY[bodyIDA], aEndY) - rA
							local aMaxX = math_max(startX[bodyIDA], aEndX) + rA
							local aMaxY = math_max(startY[bodyIDA], aEndY) + rA
							candidateStampCounter = candidateStampCounter + 1
							local cstamp = candidateStampCounter
							local candidateCount = 0
							local queryCount = physicsInternal.dynTreeQueryInto(
								worldData.broadphaseTree,
								aMinX,
								aMinY,
								aMaxX,
								aMaxY,
								worldData.queryStack,
								worldData.queryResults
							)
							for q = 1, queryCount do
								candidateCount = addCCDCandidate(worldData.queryResults[q].customData, colliderIDA, cstamp, candidateCount, collidersData, colliderCaches)
								worldData.queryResults[q] = nil
							end
							queryCount = physicsInternal.spatialHashMapQueryInto(
								worldData.spatialHashMap,
								aMinX,
								aMinY,
								aMaxX,
								aMaxY,
								worldData.spatialQueryScratch,
								worldData.queryResults
							)
							for q = 1, queryCount do
								candidateCount = addCCDCandidate(worldData.queryResults[q].customData, colliderIDA, cstamp, candidateCount, collidersData, colliderCaches)
								worldData.queryResults[q] = nil
							end
							for q = 1, moverColliderCount do
								candidateCount = addCCDCandidate(moverColliderIDs[q], colliderIDA, cstamp, candidateCount, collidersData, colliderCaches)
							end
							for ci = 1, candidateCount do
								local colliderIDB = ccdCandidateList[ci]
								if colliderIDB ~= colliderIDA then
									local colliderDataB = collidersData[colliderIDB]
									local colliderCacheB = colliderCaches[colliderIDB]
									if
										colliderDataB
										and colliderCacheB
										and physicsInternal.colliderIsAttachedShaped(colliderDataB, colliderCacheB)
									then
										local bodyIDB = colliderDataB[COLLIDER_DATA_BODY]
										if bodyIDB ~= bodyIDA then
											local otherIsMover = moverStamp[bodyIDB] == stamp
											if (not otherIsMover) or bodyIDB > bodyIDA then
												if
													physicsInternal.layerMaskOverlap(
														colliderDataA[COLLIDER_DATA_LAYER_MASK],
														colliderDataB[COLLIDER_DATA_LAYER_MASK]
													)
												then
													prepareBody(worldData, bodyIDB, deltaTime, stamp)
													local fB = fraction[bodyIDB]
													local bEndX = startX[bodyIDB] + deltaX[bodyIDB] * fB
													local bEndY = startY[bodyIDB] + deltaY[bodyIDB] * fB
													local rB = bodyRMax[bodyIDB]
													local bMinX = math_min(startX[bodyIDB], bEndX) - rB
													local bMinY = math_min(startY[bodyIDB], bEndY) - rB
													local bMaxX = math_max(startX[bodyIDB], bEndX) + rB
													local bMaxY = math_max(startY[bodyIDB], bEndY) + rB
													if aMinX <= bMaxX and bMinX <= aMaxX and aMinY <= bMaxY and bMinY <= aMaxY then
														local hasDynamic = bodyDataA[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
															or bodiesData[bodyIDB][BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
														local hit, hnx, hny = sweepBodies(
															colliderDataA,
															bodyIDA,
															colliderDataB,
															bodyIDB,
															hasDynamic and skin or 0
														)
														if hit then
															if hit < fraction[bodyIDA] then
																fraction[bodyIDA] = hit
																hitNX[bodyIDA], hitNY[bodyIDA] = hnx or 0, hny or 0
																changed = true
															end
															if otherIsMover and hit < fraction[bodyIDB] then
																fraction[bodyIDB] = hit
																hitNX[bodyIDB], hitNY[bodyIDB] = -(hnx or 0), -(hny or 0)
																changed = true
															end
														end
													end
												end
											end
										end
									end
								end
							end
						end
					end
				end
			end
			if not changed then break end
		end
		for mi = 1, moverCount do
			local bodyID = movers[mi]
			local f = fraction[bodyID]
			if f < 1 then
				local bodyData = bodiesData[bodyID]
				local bodyCache = bodyCaches[bodyID]
				bodyData[BODY_DATA_POSITION_X] = startX[bodyID] + deltaX[bodyID] * f
				bodyData[BODY_DATA_POSITION_Y] = startY[bodyID] + deltaY[bodyID] * f
				bodyData[BODY_DATA_ROTATION] = startRot[bodyID] + deltaRot[bodyID] * f
				if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
					local nx, ny = hitNX[bodyID], hitNY[bodyID]
					if nx ~= 0 or ny ~= 0 then
						local vx, vy = bodyData[BODY_DATA_LINEAR_VELOCITY_X], bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
						local closing = vx * nx + vy * ny
						if closing > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx - nx * closing
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy - ny * closing
						end
					end
				end
				physicsInternal.markBodyChildrenDirty(bodyCache)
			end
		end
	end

	physicsInternal.ccdStep = step
end)()
--#endregion

function worldInternal.physicsStep(worldData, deltaTime)
	worldData.stepIndex = worldData.stepIndex + 1
	worldData.lastStepDeltaTime = deltaTime
	local stepIndex = worldData.stepIndex
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awakeBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
	local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
	local gravityX, gravityY = worldData.gravityX, worldData.gravityY
	local gravityDeltaX, gravityDeltaY = gravityX * deltaTime, gravityY * deltaTime
	for i = 1, #awakeBodyIDs do
		local bodyID = awakeBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if bodyCache.awake then
			bodyCache.broadphaseActive = false
			bodyCache.boundaryMinX = false
			bodyCache.boundaryMaxX = false
			bodyCache.boundaryMinY = false
			bodyCache.boundaryMaxY = false
			bodyCache.positionCorrectionMagnitude = 0
			bodyCache.sleepBlocked = false
			if bodyCache.forceX ~= 0 or bodyCache.forceY ~= 0 or bodyCache.torque ~= 0 then
				bodyCache.sleepBlocked = true
			end
			if gravityDeltaX ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + gravityDeltaX
			end
			if gravityDeltaY ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + gravityDeltaY
			end
			physicsInternal.bodyApplyForces(bodyData, bodyCache, deltaTime)
			physicsInternal.bodyUpdate(bodyData, bodyCache, deltaTime)
		end
	end
	for i = 1, #kinematicBodyIDs do
		local bodyID = kinematicBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		bodyCache.broadphaseActive = false
		bodyCache.boundaryMinX = false
		bodyCache.boundaryMaxX = false
		bodyCache.boundaryMinY = false
		bodyCache.boundaryMaxY = false
		physicsInternal.bodyUpdate(bodyData, bodyCache, deltaTime)
	end
	worldInternal.syncDirtyColliders(worldData)
	physicsInternal.ccdStep(worldData, deltaTime)
	local boundary = worldData.boundary
	local boundaryBodyIDs = worldData.boundaryBodyIDs
	if not boundaryBodyIDs then
		boundaryBodyIDs = {}
		worldData.boundaryBodyIDs = boundaryBodyIDs
	end
	local boundaryBodyCount = 0
	if boundary then
		local minX, minY, maxX, maxY = boundary[1], boundary[2], boundary[3], boundary[4]
		for i = 1, #awakeBodyIDs do
			local bodyID = awakeBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyCache.awake and physicsInternal.bodyHasShapedCollider(bodyCache) then
				worldInternal.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
				if
					bodyCache.boundaryMinX
					or bodyCache.boundaryMaxX
					or bodyCache.boundaryMinY
					or bodyCache.boundaryMaxY
					then
					boundaryBodyCount = boundaryBodyCount + 1
					boundaryBodyIDs[boundaryBodyCount] = bodyID
				end
			end
		end
	end
	for i = #boundaryBodyIDs, boundaryBodyCount + 1, -1 do
		boundaryBodyIDs[i] = nil
	end
	worldInternal.syncDirtyColliders(worldData)
	worldInternal.broadphase(worldData, stepIndex)
	worldInternal.pruneContacts(worldData, stepIndex)
	worldInternal.updateIslandsAndWake(worldData)
	physicsInternal.prepareContacts(worldData)
	physicsInternal.warmStartContacts(worldData)
	physicsInternal.jointsPrepare(worldData)
	physicsInternal.jointsWarmStart(worldData)
	physicsInternal.solveVelocityIterations(worldData)
	physicsInternal.solvePositionIterations(worldData)
	worldInternal.updateSleep(worldData, deltaTime)
	physicsInternal.eventStep(worldData)
end

function worldInternal.advance(worldData, deltaTime)
	worldInternal.assertCollidersHaveMaterials(worldData)
	local subSteps = worldData.subSteps
	local subDeltaTime = deltaTime / subSteps
	for _ = 1, subSteps do
		worldInternal.physicsStep(worldData, subDeltaTime)
	end
end

function worldInternal.validateDeltaTime(deltaTime)
	if type(deltaTime) ~= "number" then
		error("bad argument #2 'deltaTime': number expected got " .. type(deltaTime), 3)
	elseif not isNumber(deltaTime) then
		error("bad argument #2 'deltaTime': finite number expected", 3)
	end
end

--- Advance the simulation using the fixed-timestep accumulator. deltaTime
--- seconds are accumulated; up to maxSubSteps fixed steps are executed and
--- whole-step backlog beyond the cap is dropped while keeping the fractional
--- remainder. When fixed stepping is disabled with World.setFixedStep(id, nil)
--- tick advances directly by deltaTime through subSteps and returns 1.
--- Non-positive deltaTime does not advance and returns 0.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
---@return integer stepsFixed Number of fixed steps executed.
function TLP2D.World.tick(worldID, deltaTime)
	worldInternal.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return 0
	end
	local worldData = worldInternal.getDataOrError(worldID)
	local fixedStep = worldData.fixedStep
	if not fixedStep then
		worldInternal.advance(worldData, deltaTime)
		worldInternal.clearPendingForces(worldData)
		return 1
	end
	local accumulator = worldData.accumulator + deltaTime
	local maxSubSteps = worldData.maxSubSteps
	local steps = 0
	while accumulator >= fixedStep and steps < maxSubSteps do
		accumulator = accumulator - fixedStep
		steps = steps + 1
		worldInternal.advance(worldData, fixedStep)
	end
	if accumulator >= fixedStep then
		accumulator = accumulator - math_floor(accumulator / fixedStep) * fixedStep
		if accumulator >= fixedStep then
			accumulator = 0
		end
	end
	worldData.accumulator = accumulator
	if steps > 0 then
		worldInternal.clearPendingForces(worldData)
	end
	return steps
end

--- Advance directly by deltaTime seconds, split into subSteps equal physics
--- steps. Bypasses the fixed-step accumulator; non-positive deltaTime does
--- nothing.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
function TLP2D.World.step(worldID, deltaTime)
	worldInternal.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return
	end
	local worldData = worldInternal.getDataOrError(worldID)
	worldInternal.advance(worldData, deltaTime)
	worldInternal.clearPendingForces(worldData)
end

--- Get the number of active cached contacts, including sleeping contacts.
---@param worldID TLP2D.WorldID World ID.
---@return integer count Active contact count.
function TLP2D.World.getContactCount(worldID)
	return #worldInternal.getDataOrError(worldID).contacts
end

--- Return fresh detached debug snapshots of all active contacts, including
--- body/collider IDs, canonical normal, depth, point count and per-point
--- position, depth, feature ID and accumulated normal/tangent impulses.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.ContactSnapshot[] contacts Active contact snapshots.
function TLP2D.World.getContacts(worldID)
	local contacts = worldInternal.getDataOrError(worldID).contacts
	local result = {}
	for i = 1, #contacts do
		local contact = contacts[i]
		local pointSnapshots = {}
		for p = 1, contact.pointCount do
			local point = contact.points[p]
			pointSnapshots[p] = {
				x = point.x,
				y = point.y,
				depth = point.depth,
				featureID = point.featureID,
				gridCellA = point.gridCellA or 0,
				gridCellB = point.gridCellB or 0,
				gridLocal = point.gridLocal or 0,
				normalImpulse = point.normalImpulse,
				tangentImpulse = point.tangentImpulse,
			}
		end
		result[i] = {
			colliderID1 = contact.colliderID1,
			colliderID2 = contact.colliderID2,
			bodyID1 = contact.bodyID1,
			bodyID2 = contact.bodyID2,
			normalX = contact.normalX,
			normalY = contact.normalY,
			depth = contact.depth,
			pointCount = contact.pointCount,
			solve = contact.solve == true,
			points = pointSnapshots,
		}
	end
	return result
end

--- Copy active cached contact snapshots into a reusable table to avoid
--- allocating fresh snapshot tables on every call. Entries and point tables
--- already present in `out` are reused in place and stale trailing entries
--- are removed; the returned table has the same layout as getContacts().
---@param worldID TLP2D.WorldID World ID.
---@param out TLP2D.ContactSnapshot[] Destination table.
---@return TLP2D.ContactSnapshot[] out The same destination table.
function TLP2D.World.getContactsInto(worldID, out)
	if type(out) ~= "table" then
		error("bad argument #2 'out': table expected", 2)
	end
	local contacts = worldInternal.getDataOrError(worldID).contacts
	local oldLength = #out
	for i = 1, #contacts do
		local contact = contacts[i]
		local snapshot = out[i]
		if type(snapshot) ~= "table" then
			snapshot = {}
			out[i] = snapshot
		end
		local pointSnapshots = snapshot.points
		if type(pointSnapshots) ~= "table" then
			pointSnapshots = {}
			snapshot.points = pointSnapshots
		end
		for p = 1, contact.pointCount do
			local point = contact.points[p]
			local pointSnapshot = pointSnapshots[p]
			if type(pointSnapshot) ~= "table" then
				pointSnapshot = {}
				pointSnapshots[p] = pointSnapshot
			end
			pointSnapshot.x = point.x
			pointSnapshot.y = point.y
			pointSnapshot.depth = point.depth
			pointSnapshot.featureID = point.featureID
			pointSnapshot.gridCellA = point.gridCellA or 0
			pointSnapshot.gridCellB = point.gridCellB or 0
			pointSnapshot.gridLocal = point.gridLocal or 0
			pointSnapshot.normalImpulse = point.normalImpulse
			pointSnapshot.tangentImpulse = point.tangentImpulse
		end
		for p = contact.pointCount + 1, #pointSnapshots do
			pointSnapshots[p] = nil
		end
		snapshot.colliderID1 = contact.colliderID1
		snapshot.colliderID2 = contact.colliderID2
		snapshot.bodyID1 = contact.bodyID1
		snapshot.bodyID2 = contact.bodyID2
		snapshot.normalX = contact.normalX
		snapshot.normalY = contact.normalY
		snapshot.depth = contact.depth
		snapshot.pointCount = contact.pointCount
		snapshot.solve = contact.solve == true
	end
	for i = #contacts + 1, oldLength do
		out[i] = nil
	end
	return out
end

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
