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

	-- A host can supply category-vs-mask logic. A nil decision delegates to
	-- the engine's original symmetric mask intersection.
	function physicsInternal.pairAllowed(worldData, kind, a, b, maskA, maskB)
		local filter = worldData.collisionFilter
		if filter then
			local decision = filter(worldData.id, kind, a, b)
			if decision ~= nil then return decision == true end
		end
		return maskOverlap(maskA, maskB)
	end
	local colliderEnsureTransform = physicsInternal.colliderEnsureTransform
	local colliderIsAttachedShaped = physicsInternal.colliderIsAttachedShaped
	local triggerEnsureTransform = physicsInternal.triggerEnsureTransform
	local triggerIsAttachedShaped = physicsInternal.triggerIsAttachedShaped
	local dynTreeQueryInto = physicsInternal.dynTreeQueryInto
	local spatialHashMapQueryInto = physicsInternal.spatialHashMapQueryInto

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
			bodyTransitions = {},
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

	local function dispatchBodyTransitions(worldData, state)
		local list = state.bodyTransitions
		local i = 1
		-- Positive IDs denote waking, negative IDs sleeping. A callback may
		-- append another transition and it belongs at the end of this queue.
		while i <= #list do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then return end
			local transition = list[i]
			local id = math_abs(transition)
			local callback = transition > 0 and Event.bodyAwake or Event.bodySleep
			local data = worldData.bodiesData[id]
			if callbackEnabled(callback) and data and data[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				callback(worldData.id, id)
			end
			i = i + 1
		end
		clearList(list)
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
		if not physicsInternal.pairAllowed(worldData, "trigger", triggerID, colliderID, triggerMask, colliderData[COLLIDER_DATA_LAYER_MASK]) then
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
				-- End is a snapshot of the removed pair. Begin and stay require live bindings.
				if field == "colliderEnd" or (colliderData1 and colliderData2
					and colliderData1[COLLIDER_DATA_BODY] == record.bodyID1
					and colliderData2[COLLIDER_DATA_BODY] == record.bodyID2) then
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
		if state.bodyTransitions[1] then dispatchBodyTransitions(worldData, state) end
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
	local list = state.bodyTransitions
	list[#list + 1] = awake and bodyID or -bodyID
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
				local awake1 = bodyData1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1 and cache1.awake
				local awake2 = bodyData2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2 and cache2.awake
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
	worldData.freeContacts = {}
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
	if not owner then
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
			or (owner[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and (contact.bodyID1 == bodyID or contact.bodyID2 == bodyID))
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
	local owner = worldData.collidersData[colliderID][COLLIDER_DATA_BODY]
	if owner ~= 0 then worldInternal.wakeBodyByID(worldData, owner) end
end

function worldInternal.invalidateCollider(worldData, colliderID)
	local cache = worldData.colliderCaches[colliderID]
	local contacts = cache and cache.contactList
	if contacts then
		for i = #contacts, 1, -1 do
			worldInternal.deactivateContact(worldData, contacts[i])
		end
	end
end

function worldInternal.refreshColliderContacts(worldData, colliderID, data)
	local cache = worldData.colliderCaches[colliderID]
	if data[COLLIDER_DATA_BODY] == 0 then return end
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, data, cache)
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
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
							"cannot simulate: collider %d on body %d has no material; assign one with World.setColliderMaterial(worldID, colliderID, material) before stepping",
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
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.wakeBodySet(worldData, wake)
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

function worldInternal.validatePlacement(worldData, mode, data, owner, shape, payload, x, y, rotation, pose)
	if owner == 0 or mode == "tree" or shape == TLP2D.Shape.Type.None then return end
	if mode == "hybrid" and worldData.bodiesData[owner][BODY_DATA_TYPE] ~= TLP2D_Body_Type_Static then return end
	local candidate = worldData.placementCandidate
	if not candidate then
		candidate = {}
		worldData.placementCandidate = candidate
		worldData.placementCache = physicsInternal.createShapeCache(worldData)
	end
	candidate[COLLIDER_DATA_SHAPE], candidate[COLLIDER_DATA_SHAPE_DATA] = shape, payload
	candidate[COLLIDER_DATA_LOCAL_X] = x or data[COLLIDER_DATA_LOCAL_X]
	candidate[COLLIDER_DATA_LOCAL_Y] = y or data[COLLIDER_DATA_LOCAL_Y]
	candidate[COLLIDER_DATA_LOCAL_ROTATION] = rotation or data[COLLIDER_DATA_LOCAL_ROTATION]
	candidate[COLLIDER_DATA_BODY] = owner
	local cache = worldData.placementCache
	cache.needUpdateTransform = true
	local bounds = physicsInternal.colliderEnsureTransform(candidate, cache, pose)
	physicsInternal.validateHashPlacement(worldData.spatialHashMap, bounds)
end

-- Validate an edit against every child before invalidating contacts or waking
-- neighbours. A small translation alone can increase the number of grid cells.
function worldInternal.validateBodyPose(worldData, id, body, x, y, angle)
	if not isNumber(x) or not isNumber(y) or not isNumber(angle) then
		error("body pose must be finite", 3)
	end
	local mode = worldData.broadphase
	if mode == "tree" or (mode == "hybrid" and body[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Static) then return end
	local ids = worldData.bodyCaches[id].colliderIDs
	if #ids == 0 then return end
	local pose = worldData.placementPose
	if not pose then pose = {}; worldData.placementPose = pose end
	pose[BODY_DATA_POSITION_X], pose[BODY_DATA_POSITION_Y], pose[BODY_DATA_ROTATION] = x, y, angle
	for i = 1, #ids do
		local c = worldData.collidersData[ids[i]]
		worldInternal.validatePlacement(worldData, mode, c, id, c[COLLIDER_DATA_SHAPE], c[COLLIDER_DATA_SHAPE_DATA], nil, nil, nil, pose)
	end
end

function worldInternal.attachCollider(colliderID, colliderData, colliderCache, worldData, bodyID, localXProvided, localYProvided, localRotationProvided)
	local oldBodyID = colliderData[COLLIDER_DATA_BODY]
	worldInternal.validatePlacement(worldData, worldData.broadphase, colliderData, bodyID, colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA], localXProvided, localYProvided, localRotationProvided)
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
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.syncColliderBroadphase(worldData, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	worldData.materialValidationDirty = true
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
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
		freeContacts = {},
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
	local _, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.removeCollider(worldData, colliderID)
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
	worldInternal.validateBodyPose(worldData, bodyID, bodyData, x, y, bodyData[BODY_DATA_ROTATION])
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
	worldInternal.validateBodyPose(worldData, bodyID, bodyData, bodyData[BODY_DATA_POSITION_X] + dx, bodyData[BODY_DATA_POSITION_Y] + dy, bodyData[BODY_DATA_ROTATION])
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
	worldInternal.validateBodyPose(worldData, bodyID, bodyData, bodyData[BODY_DATA_POSITION_X], bodyData[BODY_DATA_POSITION_Y], rotation)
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
	worldInternal.validateBodyPose(worldData, bodyID, bodyData, bodyData[BODY_DATA_POSITION_X], bodyData[BODY_DATA_POSITION_Y], bodyData[BODY_DATA_ROTATION] + deltaRotation)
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

-- Batch readers return scalars. Keep engine-owned tables out of the return
-- values and let a hot loop gather a pose or bounds with a single lookup.
do
	local function nextBodyPose(worldID, index)
		local world = worldInternal.getDataOrError(worldID)
		index = index + 1
		local id = world.bodyIDs[index]
		if not id then return end
		local body = world.bodiesData[id]
		return index, id, body[BODY_DATA_POSITION_X], body[BODY_DATA_POSITION_Y], body[BODY_DATA_ROTATION], body[BODY_DATA_TYPE]
	end

	--- Iterate bodies in creation order. Each row yields index, ID, world X
	--- and Y, angle in radians and body type. Do not edit the list in the loop.
	---@param worldID TLP2D.WorldID
	---@return fun(worldID: integer, index: integer):(integer, TLP2D.BodyID, number, number, number, TLP2D.BodyType)
	---@return TLP2D.WorldID
	---@return integer
	function TLP2D.World.iterateBodyPoses(worldID)
		worldInternal.getDataOrError(worldID)
		return nextBodyPose, worldID, 0
	end

	local function nextColliderBounds(worldID, index)
		local world = worldInternal.getDataOrError(worldID)
		index = index + 1
		local id = world.colliderIDs[index]
		if not id then return end
		local data, cache = world.collidersData[id], world.colliderCaches[id]
		local shape = data[COLLIDER_DATA_SHAPE]
		local owner = data[COLLIDER_DATA_BODY]
		local body = world.bodiesData[owner]
		if not body then return index, id, 0, 0, 0, 0, nil, nil, shape, 0 end
		if not physicsInternal.colliderIsAttachedShaped(data, cache) then
			return index, id, 0, 0, 0, 0, owner, body[BODY_DATA_TYPE], shape, 0
		end
		local box = physicsInternal.colliderEnsureTransform(data, cache)
		return index, id, box[1], box[2], box[3], box[4], owner, body[BODY_DATA_TYPE], shape, cache.worldRotation
	end

	--- Iterate colliders in creation order. Yields index, ID, min X/Y, max X/Y
	--- in world units, body ID and type, shape and world angle in radians.
	--- Missing bodies yield nil for ID/type. Unplaced or unshaped colliders
	--- have zero bounds and angle. Do not edit the list in the loop.
	---@param worldID TLP2D.WorldID
	---@return fun(worldID: integer, index: integer):(integer, TLP2D.ColliderID, number, number, number, number, TLP2D.BodyID?, TLP2D.BodyType?, TLP2D.ShapeType, number)
	---@return TLP2D.WorldID
	---@return integer
	function TLP2D.World.iterateColliderBounds(worldID)
		worldInternal.getDataOrError(worldID)
		return nextColliderBounds, worldID, 0
	end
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
	worldInternal.validatePlacement(worldData, worldData.broadphase, colliderData, colliderData[COLLIDER_DATA_BODY], shape, shapeData)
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
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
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
	worldInternal.validatePlacement(worldData, worldData.broadphase, colliderData, colliderData[COLLIDER_DATA_BODY], colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA], x, y)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_X] = x
	colliderData[COLLIDER_DATA_LOCAL_Y] = y
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.invalidateCollider(worldData, colliderID)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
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
	worldInternal.validatePlacement(worldData, worldData.broadphase, colliderData, colliderData[COLLIDER_DATA_BODY], colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA], nil, nil, rotation)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_ROTATION] = rotation
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.invalidateCollider(worldData, colliderID)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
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
		worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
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
	worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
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
	worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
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
	for _, id in ipairs(worldData.colliderIDs) do
		local data = worldData.collidersData[id]
		worldInternal.validatePlacement(worldData, mode, data, data[COLLIDER_DATA_BODY], data[COLLIDER_DATA_SHAPE], data[COLLIDER_DATA_SHAPE_DATA])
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
