
function worldInternal.physicsStep(worldData, deltaTime, consumeForces)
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
	-- Retire only forces already integrated. An event can queue a force for
	-- the next step even when this is the final substep of a tick.
	if consumeForces then worldInternal.clearPendingForces(worldData) end
	physicsInternal.eventStep(worldData)
end

function worldInternal.advance(worldData, deltaTime, consumeForces)
	worldInternal.assertCollidersHaveMaterials(worldData)
	local subSteps = worldData.subSteps
	local subDeltaTime = deltaTime / subSteps
	for i = 1, subSteps do
		worldInternal.physicsStep(worldData, subDeltaTime, consumeForces and i == subSteps)
	end
end

function worldInternal.validateDeltaTime(deltaTime)
	if type(deltaTime) ~= "number" then
		error("bad argument #2 'deltaTime': number expected got " .. type(deltaTime), 3)
	elseif not isNumber(deltaTime) then
		error("bad argument #2 'deltaTime': finite number expected", 3)
	end
end

--- Set a world-local, non-serialized collision filter. Return nil to use the
--- built-in mask rule. The discrete pass filters an overlapping AABB pair
--- at most once per substep. CCD and triggers run their own checks.
--- Do not mutate the world during a filter callback.
---@param worldID TLP2D.WorldID
---@param filter? fun(worldID:integer, kind:string, id:integer, colliderID:integer):boolean?
function TLP2D.World.setCollisionFilter(worldID, filter)
	local worldData = worldInternal.getDataOrError(worldID)
	if filter ~= nil and type(filter) ~= "function" then
		error("bad argument #2 'filter': function or nil expected", 2)
	end
	if worldData.collisionFilter == filter then return end
	worldData.collisionFilter = filter
	worldInternal.wakeAllDynamic(worldData)
end

--- Advance the simulation using the fixed-timestep accumulator. deltaTime
--- seconds are accumulated; up to maxSubSteps fixed steps are executed and
--- whole-step backlog beyond the cap is dropped while keeping the fractional
--- remainder. When fixed stepping is disabled with World.setFixedStep(id, nil)
--- tick advances directly by deltaTime through subSteps and returns 1.
--- Non-positive deltaTime does not advance and returns 0.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
---@param beforeStep? fun(worldID:integer, dt:number) Called once before each actual fixed step. Forces are consumed per step when supplied.
---@return integer stepsFixed Number of fixed steps executed.
function TLP2D.World.tick(worldID, deltaTime, beforeStep)
	if beforeStep ~= nil and type(beforeStep) ~= "function" then
		error("bad argument #3 'beforeStep': function or nil expected", 2)
	end
	worldInternal.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return 0
	end
	local worldData = worldInternal.getDataOrError(worldID)
	local fixedStep = worldData.fixedStep
	if not fixedStep then
		if beforeStep then beforeStep(worldID, deltaTime) end
		worldInternal.advance(worldData, deltaTime, true)
		return 1
	end
	local accumulator = worldData.accumulator + deltaTime
	local maxSubSteps = worldData.maxSubSteps
	local steps = 0
	while accumulator >= fixedStep and steps < maxSubSteps do
		accumulator = accumulator - fixedStep
		steps = steps + 1
		if beforeStep then beforeStep(worldID, fixedStep) end
		local consume = beforeStep ~= nil or accumulator < fixedStep or steps == maxSubSteps
		worldInternal.advance(worldData, fixedStep, consume)
	end
	if accumulator >= fixedStep then
		accumulator = accumulator - math_floor(accumulator / fixedStep) * fixedStep
		if accumulator >= fixedStep then
			accumulator = 0
		end
	end
	worldData.accumulator = accumulator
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
	worldInternal.advance(worldData, deltaTime, true)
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
			snapshot = {colliderID1=0, colliderID2=0, bodyID1=0, bodyID2=0, normalX=0, normalY=0, depth=0, pointCount=0, solve=false, points={}}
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
				pointSnapshot = {x=0, y=0, depth=0, featureID=0, gridCellA=0, gridCellB=0, gridLocal=0, normalImpulse=0, tangentImpulse=0}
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
