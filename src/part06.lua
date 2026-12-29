--#region Object Oriented

local OBJECT_SENTINEL_KEY = {}
local setObjectMetatable
if env == "LuaJIT-WOS" then
	setObjectMetatable = function(object, index, gc)
		return require("system.utils.Proxy").setMetatable(object, {
			__index = index,
			-- WOS's Proxy forwards the userdata sentinel to __gc, not the
			-- object table. Close over the object so finalizers receive it.
			__gc = function()
				if gc then
					gc(object)
				end
			end,
		})
	end
elseif env == "LuaJIT" or env == "Lua 5.1" or env == "Luau" then
	-- Lua 5.1 / LuaJIT only honour __gc on userdata, not on tables. A tiny
	-- newproxy() sentinel is stored in the object and finalizes it when the
	-- object (and therefore the sentinel) becomes unreachable. The public
	-- object stays a normal table, which keeps the API consistent.
	-- newproxy/getmetatable are unavailable in restricted environments;
	-- acquire them defensively so loading never reads a missing global.
	local newproxyFunction = select(2, pcall(function()
		---@diagnostic disable-next-line: deprecated, undefined-field
		return _G.newproxy
	end))
	if type(newproxyFunction) == "function" then
		local getmetatableFunction = select(2, pcall(function()
			return _G.getmetatable
		end))
		setObjectMetatable = function(object, index, gc)
			local sentinel = newproxyFunction(true)
			local sentinelMetatable = getmetatableFunction(sentinel)
			sentinelMetatable.__gc = function()
				if gc then
					gc(object)
				end
			end
			object[OBJECT_SENTINEL_KEY] = sentinel
			return setmetatable(object, { __index = index })
		end
	end
elseif env == "Lua 5.2" or env == "Lua 5.3" or env == "Lua 5.4" or env == "Lua 5.5" then
	setObjectMetatable = function(object, index, gc)
		return setmetatable(object, {
			__index = index,
			__gc = gc,
		})
	end
end

if setObjectMetatable == nil and env == "Luau" then
	setObjectMetatable = function(object, index, gc)
		return setmetatable(object, {
			__index = index,
			__gc = gc,
		})
	end
end

--- Whether the object-oriented API (WorldObject, BodyObject, ColliderObject
--- and TriggerObject) is available in this environment.
---@type boolean
TLP2D.Object = setObjectMetatable ~= nil

if setObjectMetatable then
	local function removeWrapper(list, wrapper)
		if list then
			TLP2D.Utils.listFastRemoveFirst(list, wrapper)
		end
	end

	--#region World Object
	TLP2D.WorldObject = {}
	local function invalidateChildren(worldObject)
		local bodies, colliders, triggers = worldObject._bodies, worldObject._colliders, worldObject._triggers
		local joints = worldObject._joints or {}
		worldObject._bodies, worldObject._colliders, worldObject._triggers = {}, {}, {}
		worldObject._joints = {}
		for i = 1, #bodies do
			bodies[i]._bodyID = 0
		end
		for i = 1, #colliders do
			colliders[i]._colliderID = 0
		end
		for i = 1, #triggers do
			triggers[i]._triggerID = 0
		end
		for i = 1, #joints do
			joints[i]._jointID = 0
		end
	end
	local function newWorldBody(worldObject, bodyType)
		local factory = "createDynamicBody"
		if bodyType == TLP2D.Body.Type.Static then
			factory = "createStaticBody"
		elseif bodyType == TLP2D.Body.Type.Kinematic then
			factory = "createKinematicBody"
		end
		local bodyID = TLP2D.World[factory](worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _bodyID = bodyID }, TLP2D.BodyObject, nil)
		worldObject._bodies[#worldObject._bodies + 1] = object
		return object
	end
	local function newWorldCollider(worldObject)
		local colliderID = TLP2D.World.createCollider(worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _colliderID = colliderID }, TLP2D.ColliderObject, nil)
		worldObject._colliders[#worldObject._colliders + 1] = object
		return object
	end
	local function newWorldTrigger(worldObject)
		local triggerID = TLP2D.World.createTrigger(worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _triggerID = triggerID }, TLP2D.TriggerObject, nil)
		worldObject._triggers[#worldObject._triggers + 1] = object
		return object
	end
	local function finalizeWorldObject(worldObject)
		local worldID = worldObject._worldID
		if worldID ~= 0 and TLP2D.World.exists(worldID) then
			TLP2D.World.destroy(worldID)
		end
		worldObject._worldID = 0
		invalidateChildren(worldObject)
	end
	local function pruneDeadChildren(worldObject)
		local bodies = worldObject._bodies
		for i = #bodies, 1, -1 do
			local wrapper = bodies[i]
			if not wrapper:exists() then
				wrapper._bodyID = 0
				table.remove(bodies, i)
			end
		end
		local colliders = worldObject._colliders
		for i = #colliders, 1, -1 do
			local wrapper = colliders[i]
			if not wrapper:exists() then
				wrapper._colliderID = 0
				table.remove(colliders, i)
			end
		end
		local triggers = worldObject._triggers
		for i = #triggers, 1, -1 do
			local wrapper = triggers[i]
			if not wrapper:exists() then
				wrapper._triggerID = 0
				table.remove(triggers, i)
			end
		end
		local joints = worldObject._joints
		if joints then
			for i = #joints, 1, -1 do
				local wrapper = joints[i]
				if not wrapper:exists() then
					wrapper._jointID = 0
					table.remove(joints, i)
				end
			end
		end
	end
	local function validateBodyObjectArgument(worldObject, bodyObject)
		if bodyObject ~= nil and (type(bodyObject) ~= "table" or bodyObject._world ~= worldObject) then
			error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 3)
		end
	end
	function TLP2D.WorldObject.new(options)
		local worldID = TLP2D.World.create(options)
		return setObjectMetatable({ _worldID = worldID, _bodies = {}, _colliders = {}, _triggers = {}, _joints = {} }, TLP2D.WorldObject, finalizeWorldObject)
	end
	--- Advance the fixed-step accumulator, optionally running a pre-step input callback.
	---@param deltaTime number
	---@param beforeStep? fun(worldID:integer, dt:number)
	---@return integer
	function TLP2D.WorldObject:tick(deltaTime, beforeStep)
		return TLP2D.World.tick(self._worldID, deltaTime, beforeStep)
	end
	--- Set this world's category filter. A nil decision uses the layer masks.
	---@param filter? fun(worldID:integer, kind:string, id:integer, colliderID:integer):boolean?
	function TLP2D.WorldObject:setCollisionFilter(filter)
		TLP2D.World.setCollisionFilter(self._worldID, filter)
	end
	--- Advance the world directly without the fixed-timestep accumulator.
	function TLP2D.WorldObject:step(deltaTime)
		return TLP2D.World.step(self._worldID, deltaTime)
	end
	function TLP2D.WorldObject:getVelocityIterations()
		return TLP2D.World.getVelocityIterations(self._worldID)
	end
	function TLP2D.WorldObject:setVelocityIterations(iterations)
		return TLP2D.World.setVelocityIterations(self._worldID, iterations)
	end
	function TLP2D.WorldObject:getSubSteps()
		return TLP2D.World.getSubSteps(self._worldID)
	end
	function TLP2D.WorldObject:setSubSteps(subSteps)
		return TLP2D.World.setSubSteps(self._worldID, subSteps)
	end
	function TLP2D.WorldObject:getPositionIterations()
		return TLP2D.World.getPositionIterations(self._worldID)
	end
	function TLP2D.WorldObject:setPositionIterations(iterations)
		return TLP2D.World.setPositionIterations(self._worldID, iterations)
	end
	function TLP2D.WorldObject:getPositionCorrection()
		return TLP2D.World.getPositionCorrection(self._worldID)
	end
	function TLP2D.WorldObject:setPositionCorrection(correction)
		return TLP2D.World.setPositionCorrection(self._worldID, correction)
	end
	function TLP2D.WorldObject:getPenetrationSlop()
		return TLP2D.World.getPenetrationSlop(self._worldID)
	end
	function TLP2D.WorldObject:setPenetrationSlop(slop)
		return TLP2D.World.setPenetrationSlop(self._worldID, slop)
	end
	function TLP2D.WorldObject:getRestitutionThreshold()
		return TLP2D.World.getRestitutionThreshold(self._worldID)
	end
	function TLP2D.WorldObject:setRestitutionThreshold(threshold)
		return TLP2D.World.setRestitutionThreshold(self._worldID, threshold)
	end
	function TLP2D.WorldObject:getFixedStep()
		return TLP2D.World.getFixedStep(self._worldID)
	end
	function TLP2D.WorldObject:setFixedStep(fixedDeltaTime, maxSubSteps)
		return TLP2D.World.setFixedStep(self._worldID, fixedDeltaTime, maxSubSteps)
	end
	function TLP2D.WorldObject:getGravity()
		return TLP2D.World.getGravity(self._worldID)
	end
	function TLP2D.WorldObject:setGravity(gx, gy)
		return TLP2D.World.setGravity(self._worldID, gx, gy)
	end
	function TLP2D.WorldObject:getSleepingEnabled()
		return TLP2D.World.getSleepingEnabled(self._worldID)
	end
	function TLP2D.WorldObject:setSleepingEnabled(enabled)
		return TLP2D.World.setSleepingEnabled(self._worldID, enabled)
	end
	function TLP2D.WorldObject:getSleepSettings()
		return TLP2D.World.getSleepSettings(self._worldID)
	end
	function TLP2D.WorldObject:setSleepSettings(linearThreshold, angularThreshold, timeThreshold)
		return TLP2D.World.setSleepSettings(self._worldID, linearThreshold, angularThreshold, timeThreshold)
	end
	function TLP2D.WorldObject:getBoundary()
		return TLP2D.World.getBoundary(self._worldID)
	end
	function TLP2D.WorldObject:setBoundary(minX, minY, maxX, maxY)
		return TLP2D.World.setBoundary(self._worldID, minX, minY, maxX, maxY)
	end
	function TLP2D.WorldObject:getGridSize()
		return TLP2D.World.getGridSize(self._worldID)
	end
	function TLP2D.WorldObject:setGridSize(size)
		return TLP2D.World.setGridSize(self._worldID, size)
	end
	function TLP2D.WorldObject:getSpatialHashMapMaximumCells()
		return TLP2D.World.getSpatialHashMapMaximumCells(self._worldID)
	end
	function TLP2D.WorldObject:setSpatialHashMapMaximumCells(maximumCells)
		return TLP2D.World.setSpatialHashMapMaximumCells(self._worldID, maximumCells)
	end
	function TLP2D.WorldObject:getBroadphase()
		return TLP2D.World.getBroadphase(self._worldID)
	end
	function TLP2D.WorldObject:setBroadphase(mode)
		return TLP2D.World.setBroadphase(self._worldID, mode)
	end
	function TLP2D.WorldObject:getContactCount()
		return TLP2D.World.getContactCount(self._worldID)
	end
	function TLP2D.WorldObject:getContacts()
		return TLP2D.World.getContacts(self._worldID)
	end

	function TLP2D.WorldObject:getContactsInto(out)
		return TLP2D.World.getContactsInto(self._worldID, out)
	end
	function TLP2D.WorldObject:getSleepingStayEvents()
		return TLP2D.World.getSleepingStayEvents(self._worldID)
	end
	function TLP2D.WorldObject:setSleepingStayEvents(enabled)
		return TLP2D.World.setSleepingStayEvents(self._worldID, enabled)
	end
	function TLP2D.WorldObject:serialize(flags)
		return TLP2D.World.serialize(self._worldID, flags)
	end

	function TLP2D.WorldObject:getID()
		return self._worldID
	end
	function TLP2D.WorldObject:testRay(x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
		return TLP2D.World.testRay(self._worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
	end

	function TLP2D.WorldObject:castRay(x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
		return TLP2D.World.castRay(self._worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
	end

	function TLP2D.WorldObject:castRayHits(x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
		return TLP2D.World.castRayHits(self._worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
	end
	function TLP2D.WorldObject:castRayClosest(x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
		return TLP2D.World.castRayClosest(self._worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
	end

	function TLP2D.WorldObject:castRayToPoint(startX, startY, endX, endY, layerMask, collideColliders, collideTriggers)
		return TLP2D.World.castRayToPoint(self._worldID, startX, startY, endX, endY, layerMask, collideColliders, collideTriggers)
	end
	function TLP2D.WorldObject:exists()
		local worldID = self._worldID
		return worldID ~= 0 and TLP2D.World.exists(worldID)
	end
	function TLP2D.WorldObject:delete()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			self._worldID = 0
			invalidateChildren(self)
			return false
		end
		self._worldID = 0
		invalidateChildren(self)
		TLP2D.World.destroy(worldID)
		return true
	end
	function TLP2D.WorldObject:clearBodies()
		TLP2D.World.clearBodies(self._worldID)
		invalidateChildren(self)
	end
	--- Replace selected sections. Fetch new wrappers through the world iterators.
	---@param buffer string Serialized world snapshot.
	---@param flags? integer Requested sections, defaulting to those in the snapshot.
	---@return integer flags Sections restored.
	function TLP2D.WorldObject:deserialize(buffer, flags)
		local effectiveFlags = TLP2D.World.deserialize(self._worldID, buffer, flags)
		if physicsInternal.serializerHasFlag(effectiveFlags, 2) then
			for i = 1, #self._bodies do
				self._bodies[i]._bodyID = 0
			end
			self._bodies = {}
			for _, id in TLP2D.World.iterateBodyIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _bodyID = id }, TLP2D.BodyObject, nil)
				self._bodies[#self._bodies + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 4) then
			for i = 1, #self._colliders do
				self._colliders[i]._colliderID = 0
			end
			self._colliders = {}
			for _, id in TLP2D.World.iterateColliderIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _colliderID = id }, TLP2D.ColliderObject, nil)
				self._colliders[#self._colliders + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 8) then
			for i = 1, #self._triggers do
				self._triggers[i]._triggerID = 0
			end
			self._triggers = {}
			for _, id in TLP2D.World.iterateTriggerIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _triggerID = id }, TLP2D.TriggerObject, nil)
				self._triggers[#self._triggers + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 16) then
			for i = 1, #self._joints do
				self._joints[i]._jointID = 0
			end
			self._joints = {}
			for _, id in TLP2D.World.iterateJointIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _jointID = id }, TLP2D.JointObject, nil)
				self._joints[#self._joints + 1] = object
			end
		end
		pruneDeadChildren(self)
		return effectiveFlags
	end
	function TLP2D.WorldObject:newStaticBody()
		return newWorldBody(self, TLP2D.Body.Type.Static)
	end
	function TLP2D.WorldObject:newKinematicBody()
		return newWorldBody(self, TLP2D.Body.Type.Kinematic)
	end
	function TLP2D.WorldObject:newDynamicBody()
		return newWorldBody(self, TLP2D.Body.Type.Dynamic)
	end
	function TLP2D.WorldObject:getBodyCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateBodyIDs(worldID) do
			count = count + 1
		end
		return count
	end
	--- Iterate numeric body IDs, positions, angles and types in creation order.
	--- The values match World.iterateBodyPoses, independent of wrapper lifetimes.
	function TLP2D.WorldObject:iterateBodyPoses()
		return TLP2D.World.iterateBodyPoses(self._worldID)
	end
	--- Iterate numeric collider IDs, world bounds, owners, shapes and angles.
	--- The values match World.iterateColliderBounds in creation order.
	function TLP2D.WorldObject:iterateColliderBounds()
		return TLP2D.World.iterateColliderBounds(self._worldID)
	end
	function TLP2D.WorldObject:iterateBodies()
		pruneDeadChildren(self)
		return ipairs(self._bodies)
	end
	function TLP2D.WorldObject:getColliderCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateColliderIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateColliders()
		pruneDeadChildren(self)
		return ipairs(self._colliders)
	end
	function TLP2D.WorldObject:getTriggerCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateTriggerIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateTriggers()
		pruneDeadChildren(self)
		return ipairs(self._triggers)
	end
	--- Create a collider wrapper, optionally attached to a body of this world.
	function TLP2D.WorldObject:newCollider(bodyObject)
		validateBodyObjectArgument(self, bodyObject)
		local collider = newWorldCollider(self)
		if bodyObject ~= nil then
			collider:setBody(bodyObject)
		end
		return collider
	end
	--- Create a trigger wrapper, optionally attached to a body of this world.
	function TLP2D.WorldObject:newTrigger(bodyObject)
		validateBodyObjectArgument(self, bodyObject)
		local trigger = newWorldTrigger(self)
		if bodyObject ~= nil then
			trigger:setBody(bodyObject)
		end
		return trigger
	end
	--- Clear all pending forces and torques in this world.
	function TLP2D.WorldObject:clearForces()
		return TLP2D.World.clearForces(self._worldID)
	end
	--- Create a joint between two body wrappers or a body and a world anchor.
	--- Pass nil for either body to attach that endpoint to a fixed world anchor.
	function TLP2D.WorldObject:createJoint(jointType, bodyObject1, bodyObject2, options)
		local function bodyID(bodyObject)
			if bodyObject == nil then
				return nil
			end
			if type(bodyObject) ~= "table" or bodyObject._world ~= self or bodyObject._bodyID == 0 then
				error("bad argument #2 'bodyObject': BodyObject of the same world or nil expected", 3)
			end
			return bodyObject._bodyID
		end
		local id1 = bodyID(bodyObject1)
		local id2 = bodyID(bodyObject2)
		local jointID = TLP2D.World.createJoint(self._worldID, jointType, id1, id2, options)
		local object = setObjectMetatable({ _world = self, _jointID = jointID }, TLP2D.JointObject, nil)
		self._joints[#self._joints + 1] = object
		return object
	end
	function TLP2D.WorldObject:getJointCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateJointIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateJoints()
		pruneDeadChildren(self)
		return ipairs(self._joints)
	end
	function TLP2D.WorldObject:hasJoint(jointID)
		if self._worldID == 0 or not TLP2D.World.exists(self._worldID) then
			return false
		end
		return TLP2D.World.hasJoint(self._worldID, jointID)
	end
	--#endregion

	--#region Joint Object
	TLP2D.JointObject = {}
	function TLP2D.JointObject:getID()
		return self._jointID
	end
	function TLP2D.JointObject:getWorld()
		return self._world
	end
	function TLP2D.JointObject:exists()
		local jointID = self._jointID
		if jointID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.hasJoint(worldID, jointID)
	end
	function TLP2D.JointObject:delete()
		local jointID = self._jointID
		if jointID == 0 then
			return false
		end
		self._jointID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._joints, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.hasJoint(worldID, jointID) then
				TLP2D.World.destroyJoint(worldID, jointID)
			end
		end
		return true
	end
	function TLP2D.JointObject:getType()
		return TLP2D.World.getJointType(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getBody1()
		local bodyID = TLP2D.World.getJointBodies(self._world._worldID, self._jointID)
		if bodyID == 0 then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local body = bodies[i]
			if body._bodyID == bodyID and body:exists() then
				return body
			end
		end
		return nil
	end
	function TLP2D.JointObject:getBody2()
		local _, bodyID = TLP2D.World.getJointBodies(self._world._worldID, self._jointID)
		if bodyID == 0 then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local body = bodies[i]
			if body._bodyID == bodyID and body:exists() then
				return body
			end
		end
		return nil
	end
	function TLP2D.JointObject:getAnchor1()
		return TLP2D.World.getJointAnchor1(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getAnchor2()
		return TLP2D.World.getJointAnchor2(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getCollideConnected()
		return TLP2D.World.getJointCollideConnected(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:setCollideConnected(collideConnected)
		return TLP2D.World.setJointCollideConnected(self._world._worldID, self._jointID, collideConnected)
	end
	function TLP2D.JointObject:getLimits()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Distance then
			return TLP2D.World.getDistanceJointLimits(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointLimits(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointLimits(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:setLimits(lower, upper)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Distance then
			return TLP2D.World.setDistanceJointLimits(worldID, jointID, lower, upper)
		elseif jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointLimits(worldID, jointID, lower, upper)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointLimits(worldID, jointID, lower, upper)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:isLimitEnabled()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointLimitEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointLimitEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Distance then
			return true
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:setLimitEnabled(enabled)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointLimitEnabled(worldID, jointID, enabled)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointLimitEnabled(worldID, jointID, enabled)
		end
		if jointType == TLP2D.Joint.Type.Distance then
			error("joint " .. tostring(jointID) .. " distance limits are always enabled; use setLimits", 2)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limit switch", 2)
	end
	function TLP2D.JointObject:isMotorEnabled()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointMotorEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointMotorEnabled(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:setMotorEnabled(enabled)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointMotorEnabled(worldID, jointID, enabled)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointMotorEnabled(worldID, jointID, enabled)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:getMotor()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointMotor(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointMotor(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:setMotor(speed, maxForceOrTorque)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointMotor(worldID, jointID, speed, maxForceOrTorque)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointMotor(worldID, jointID, speed, maxForceOrTorque)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:getAngle()
		return TLP2D.World.getRevoluteJointAngle(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getReferenceAngle()
		return TLP2D.World.getRevoluteJointReferenceAngle(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getTranslation()
		return TLP2D.World.getPrismaticJointTranslation(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getAxis()
		return TLP2D.World.getPrismaticJointAxis(self._world._worldID, self._jointID)
	end
	--#endregion

	--#region Body Object
	TLP2D.BodyObject = {}
	function TLP2D.BodyObject:getType()
		return TLP2D.World.getBodyType(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getPosition()
		return TLP2D.World.getBodyPosition(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setPosition(x, y)
		return TLP2D.World.setBodyPosition(self._world._worldID, self._bodyID, x, y)
	end
	function TLP2D.BodyObject:changePosition(dx, dy)
		return TLP2D.World.changeBodyPosition(self._world._worldID, self._bodyID, dx, dy)
	end
	function TLP2D.BodyObject:getVelocity()
		return TLP2D.World.getBodyVelocity(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setVelocity(vx, vy)
		return TLP2D.World.setBodyVelocity(self._world._worldID, self._bodyID, vx, vy)
	end
	function TLP2D.BodyObject:changeVelocity(dvx, dvy)
		return TLP2D.World.changeBodyVelocity(self._world._worldID, self._bodyID, dvx, dvy)
	end
	function TLP2D.BodyObject:getRotation()
		return TLP2D.World.getBodyRotation(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setRotation(rotation)
		return TLP2D.World.setBodyRotation(self._world._worldID, self._bodyID, rotation)
	end
	function TLP2D.BodyObject:changeRotation(deltaRotation)
		return TLP2D.World.changeBodyRotation(self._world._worldID, self._bodyID, deltaRotation)
	end
	function TLP2D.BodyObject:getAngularVelocity()
		return TLP2D.World.getBodyAngularVelocity(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setAngularVelocity(angularVelocity)
		return TLP2D.World.setBodyAngularVelocity(self._world._worldID, self._bodyID, angularVelocity)
	end
	function TLP2D.BodyObject:changeAngularVelocity(deltaAngularVelocity)
		return TLP2D.World.changeBodyAngularVelocity(self._world._worldID, self._bodyID, deltaAngularVelocity)
	end
	function TLP2D.BodyObject:applyForce(forceX, forceY)
		return TLP2D.World.applyForce(self._world._worldID, self._bodyID, forceX, forceY)
	end
	function TLP2D.BodyObject:applyTorque(torque)
		return TLP2D.World.applyTorque(self._world._worldID, self._bodyID, torque)
	end
	function TLP2D.BodyObject:applyForceAtPoint(forceX, forceY, pointX, pointY)
		return TLP2D.World.applyForceAtPoint(self._world._worldID, self._bodyID, forceX, forceY, pointX, pointY)
	end
	function TLP2D.BodyObject:applyImpulse(impulseX, impulseY)
		return TLP2D.World.applyImpulse(self._world._worldID, self._bodyID, impulseX, impulseY)
	end
	function TLP2D.BodyObject:applyAngularImpulse(impulse)
		return TLP2D.World.applyAngularImpulse(self._world._worldID, self._bodyID, impulse)
	end
	function TLP2D.BodyObject:applyImpulseAtPoint(impulseX, impulseY, pointX, pointY)
		return TLP2D.World.applyImpulseAtPoint(self._world._worldID, self._bodyID, impulseX, impulseY, pointX, pointY)
	end
	function TLP2D.BodyObject:clearForces()
		return TLP2D.World.clearBodyForces(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getForce()
		return TLP2D.World.getBodyForce(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getTorque()
		return TLP2D.World.getBodyTorque(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAABB()
		return TLP2D.World.getBodyAABB(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getMass()
		return TLP2D.World.getBodyMass(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAngularMass()
		return TLP2D.World.getBodyAngularMass(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getSleepTime()
		return TLP2D.World.getBodySleepTime(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getLinearDrag()
		return TLP2D.World.getBodyLinearDrag(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAngularDrag()
		return TLP2D.World.getBodyAngularDrag(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getColliderIDs()
		return TLP2D.World.getBodyColliderIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getTriggerIDs()
		return TLP2D.World.getBodyTriggerIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getJointIDs()
		return TLP2D.World.getBodyJointIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:isAwake()
		return TLP2D.World.isBodyAwake(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:wake()
		return TLP2D.World.wakeBody(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:sleep()
		return TLP2D.World.sleepBody(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getCCD()
		return TLP2D.World.getBodyCCD(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setCCD(enabled)
		return TLP2D.World.setBodyCCD(self._world._worldID, self._bodyID, enabled)
	end
	function TLP2D.BodyObject:isSerializable()
		return TLP2D.World.getBodySerializable(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setSerializable(serializable)
		return TLP2D.World.setBodySerializable(self._world._worldID, self._bodyID, serializable)
	end
	function TLP2D.BodyObject:getID()
		return self._bodyID
	end
	function TLP2D.BodyObject:getWorld()
		return self._world
	end
	function TLP2D.BodyObject:exists()
		local bodyID = self._bodyID
		if bodyID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.hasBody(worldID, bodyID)
	end
	function TLP2D.BodyObject:delete()
		local bodyID = self._bodyID
		if bodyID == 0 then
			return false
		end
		self._bodyID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._bodies, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.hasBody(worldID, bodyID) then
				TLP2D.World.destroyBody(worldID, bodyID)
			end
			pruneDeadChildren(worldObject)
		end
		return true
	end
	function TLP2D.BodyObject:createCollider()
		local collider = newWorldCollider(self._world)
		collider:setBody(self)
		return collider
	end
	function TLP2D.BodyObject:createTrigger()
		local trigger = newWorldTrigger(self._world)
		trigger:setBody(self)
		return trigger
	end
	--#endregion

	--#region Collider Object
	TLP2D.ColliderObject = {}
	function TLP2D.ColliderObject:getShape()
		return TLP2D.World.getColliderShape(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShape(shape, shapeData)
		return TLP2D.World.setColliderShape(self._world._worldID, self._colliderID, shape, shapeData)
	end
	function TLP2D.ColliderObject:getShapeData()
		return TLP2D.World.getColliderShapeData(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeCircle(radius)
		return TLP2D.World.setColliderShapeCircle(self._world._worldID, self._colliderID, radius)
	end
	function TLP2D.ColliderObject:setShapeRectangle(width, height)
		return TLP2D.World.setColliderShapeRectangle(self._world._worldID, self._colliderID, width, height)
	end
	function TLP2D.ColliderObject:setShapePolygon(vertices)
		return TLP2D.World.setColliderShapePolygon(self._world._worldID, self._colliderID, vertices)
	end
	function TLP2D.ColliderObject:setShapePoint()
		return TLP2D.World.setColliderShapePoint(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeLine(x1, y1, x2, y2)
		return TLP2D.World.setColliderShapeLine(self._world._worldID, self._colliderID, x1, y1, x2, y2)
	end
	function TLP2D.ColliderObject:getRadius()
		return TLP2D.World.getColliderRadius(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getVertices()
		return TLP2D.World.getColliderVertices(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getPoint()
		return TLP2D.World.getColliderPoint(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getLineEndpoints()
		return TLP2D.World.getColliderLineEndpoints(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeGrid(width, height, rows, cols, cells)
		return TLP2D.World.setColliderShapeGrid(self._world._worldID, self._colliderID, width, height, rows, cols, cells)
	end
	function TLP2D.ColliderObject:setShapePredefinedGrid(width, height, predefGrid)
		return TLP2D.World.setColliderShapePredefinedGrid(self._world._worldID, self._colliderID, width, height, predefGrid)
	end
	function TLP2D.ColliderObject:getGrid()
		return TLP2D.World.getColliderGrid(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getAABB()
		return TLP2D.World.getColliderAABB(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getMaterial()
		return TLP2D.World.getColliderMaterial(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setMaterial(material)
		return TLP2D.World.setColliderMaterial(self._world._worldID, self._colliderID, material)
	end
	function TLP2D.ColliderObject:getLayer()
		return TLP2D.World.getColliderLayer(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLayer(layerIDOrName)
		return TLP2D.World.setColliderLayer(self._world._worldID, self._colliderID, layerIDOrName)
	end
	function TLP2D.ColliderObject:getLayerMask()
		return TLP2D.World.getColliderLayerMask(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLayerMask(layerMask)
		return TLP2D.World.setColliderLayerMask(self._world._worldID, self._colliderID, layerMask)
	end
	function TLP2D.ColliderObject:getLocalPosition()
		return TLP2D.World.getColliderLocalPosition(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLocalPosition(x, y)
		return TLP2D.World.setColliderLocalPosition(self._world._worldID, self._colliderID, x, y)
	end
	function TLP2D.ColliderObject:getLocalRotation()
		return TLP2D.World.getColliderLocalRotation(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLocalRotation(rotation)
		return TLP2D.World.setColliderLocalRotation(self._world._worldID, self._colliderID, rotation)
	end
	function TLP2D.ColliderObject:isSerializable()
		return TLP2D.World.getColliderSerializable(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setSerializable(serializable)
		return TLP2D.World.setColliderSerializable(self._world._worldID, self._colliderID, serializable)
	end
	function TLP2D.ColliderObject:getRadiusOrVertices()
		return TLP2D.World.getColliderShapeRadiusOrVertices(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getID()
		return self._colliderID
	end
	function TLP2D.ColliderObject:getWorld()
		return self._world
	end
	function TLP2D.ColliderObject:exists()
		local colliderID = self._colliderID
		if colliderID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.containsCollider(worldID, colliderID)
	end
	function TLP2D.ColliderObject:delete()
		local colliderID = self._colliderID
		if colliderID == 0 then
			return false
		end
		self._colliderID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._colliders, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.containsCollider(worldID, colliderID) then
				TLP2D.World.destroyCollider(worldID, colliderID)
			end
		end
		return true
	end
	function TLP2D.ColliderObject:getBody()
		local bodyID = TLP2D.World.getColliderBody(self._world._worldID, self._colliderID)
		if bodyID == nil then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local bodyObject = bodies[i]
			if bodyObject._bodyID == bodyID and bodyObject:exists() then
				return bodyObject
			end
		end
		return nil
	end
	function TLP2D.ColliderObject:setBody(bodyObject, localX, localY, localRotation)
		local bodyID = nil
		if bodyObject ~= nil then
			if type(bodyObject) ~= "table" or bodyObject._world ~= self._world then
				error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 2)
			end
			bodyID = bodyObject._bodyID
			if bodyID == 0 then
				bodyID = nil
			end
		end
		TLP2D.World.setColliderBody(self._world._worldID, self._colliderID, bodyID, localX, localY, localRotation)
	end
	--#endregion

	--#region Trigger Object
	TLP2D.TriggerObject = {}
	function TLP2D.TriggerObject:getShape()
		return TLP2D.World.getTriggerShape(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShape(shape, shapeData)
		return TLP2D.World.setTriggerShape(self._world._worldID, self._triggerID, shape, shapeData)
	end
	function TLP2D.TriggerObject:getShapeData()
		return TLP2D.World.getTriggerShapeData(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeCircle(radius)
		return TLP2D.World.setTriggerShapeCircle(self._world._worldID, self._triggerID, radius)
	end
	function TLP2D.TriggerObject:setShapeRectangle(width, height)
		return TLP2D.World.setTriggerShapeRectangle(self._world._worldID, self._triggerID, width, height)
	end
	function TLP2D.TriggerObject:setShapePolygon(vertices)
		return TLP2D.World.setTriggerShapePolygon(self._world._worldID, self._triggerID, vertices)
	end
	function TLP2D.TriggerObject:setShapePoint()
		return TLP2D.World.setTriggerShapePoint(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeLine(x1, y1, x2, y2)
		return TLP2D.World.setTriggerShapeLine(self._world._worldID, self._triggerID, x1, y1, x2, y2)
	end
	function TLP2D.TriggerObject:getRadius()
		return TLP2D.World.getTriggerRadius(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getVertices()
		return TLP2D.World.getTriggerVertices(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getPoint()
		return TLP2D.World.getTriggerPoint(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getLineEndpoints()
		return TLP2D.World.getTriggerLineEndpoints(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeGrid(width, height, rows, cols, cells)
		return TLP2D.World.setTriggerShapeGrid(self._world._worldID, self._triggerID, width, height, rows, cols, cells)
	end
	function TLP2D.TriggerObject:setShapePredefinedGrid(width, height, predefGrid)
		return TLP2D.World.setTriggerShapePredefinedGrid(self._world._worldID, self._triggerID, width, height, predefGrid)
	end
	function TLP2D.TriggerObject:getGrid()
		return TLP2D.World.getTriggerGrid(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getAABB()
		return TLP2D.World.getTriggerAABB(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getLayer()
		return TLP2D.World.getTriggerLayer(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLayer(layerIDOrName)
		return TLP2D.World.setTriggerLayer(self._world._worldID, self._triggerID, layerIDOrName)
	end
	function TLP2D.TriggerObject:getLayerMask()
		return TLP2D.World.getTriggerLayerMask(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLayerMask(layerMask)
		return TLP2D.World.setTriggerLayerMask(self._world._worldID, self._triggerID, layerMask)
	end
	function TLP2D.TriggerObject:getLocalPosition()
		return TLP2D.World.getTriggerLocalPosition(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLocalPosition(x, y)
		return TLP2D.World.setTriggerLocalPosition(self._world._worldID, self._triggerID, x, y)
	end
	function TLP2D.TriggerObject:getLocalRotation()
		return TLP2D.World.getTriggerLocalRotation(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLocalRotation(rotation)
		return TLP2D.World.setTriggerLocalRotation(self._world._worldID, self._triggerID, rotation)
	end
	function TLP2D.TriggerObject:isSerializable()
		return TLP2D.World.getTriggerSerializable(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setSerializable(serializable)
		return TLP2D.World.setTriggerSerializable(self._world._worldID, self._triggerID, serializable)
	end
	function TLP2D.TriggerObject:getRadiusOrVertices()
		return TLP2D.World.getTriggerShapeRadiusOrVertices(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getID()
		return self._triggerID
	end
	function TLP2D.TriggerObject:getWorld()
		return self._world
	end
	function TLP2D.TriggerObject:exists()
		local triggerID = self._triggerID
		if triggerID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.containsTrigger(worldID, triggerID)
	end
	function TLP2D.TriggerObject:delete()
		local triggerID = self._triggerID
		if triggerID == 0 then
			return false
		end
		self._triggerID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._triggers, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.containsTrigger(worldID, triggerID) then
				TLP2D.World.destroyTrigger(worldID, triggerID)
			end
		end
		return true
	end
	function TLP2D.TriggerObject:getBody()
		local bodyID = TLP2D.World.getTriggerBody(self._world._worldID, self._triggerID)
		if bodyID == nil then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local bodyObject = bodies[i]
			if bodyObject._bodyID == bodyID and bodyObject:exists() then
				return bodyObject
			end
		end
		return nil
	end
	function TLP2D.TriggerObject:setBody(bodyObject, localX, localY, localRotation)
		local bodyID = nil
		if bodyObject ~= nil then
			if type(bodyObject) ~= "table" or bodyObject._world ~= self._world then
				error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 2)
			end
			bodyID = bodyObject._bodyID
			if bodyID == 0 then
				bodyID = nil
			end
		end
		TLP2D.World.setTriggerBody(self._world._worldID, self._triggerID, bodyID, localX, localY, localRotation)
	end
	--#endregion
end

--#endregion

return TLP2D
