--#region Forces and joints public API
do
	local JOINT_TYPE_DISTANCE = TLP2D.Joint.Type.Distance
	local JOINT_TYPE_REVOLUTE = TLP2D.Joint.Type.Revolute
	local JOINT_TYPE_PRISMATIC = TLP2D.Joint.Type.Prismatic

	local function wakeWithForce(worldData, bodyID, bodyCache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyCache.sleepBlocked = true
	end

	local function prepareImpulseBody(bodyData, bodyCache)
		local _, invMass = physicsInternal.bodyGetMass(bodyData, bodyCache)
		local _, invAngular = physicsInternal.bodyGetAngularMass(bodyData, bodyCache)
		return invMass or 0, invAngular or 0
	end

	local function getJointOrError(worldID, jointID, extraLevel)
		local worldData = worldInternal.getDataOrError(worldID, 1 + (extraLevel or 0))
		local joint = worldData.jointsData and worldData.jointsData[jointID]
		if not joint then
			error(string_format("bad argument #2 'jointID': joint %s not found", tostring(jointID)), 3 + (extraLevel or 0))
		end
		return joint, worldData
	end

	local function expectJointType(joint, jointType, typeName)
		if joint.type ~= jointType then
			error(string_format("bad argument #2 'jointID': joint %s is not a %s joint", tostring(joint.id), typeName), 4)
		end
	end

	local function resetJointSolveState(joint)
		joint.lastSolvedStep = -1
	end

	local function getJointBodyRotation(worldData, bodyID)
		if bodyID == 0 then
			return 0
		end
		return worldData.bodiesData[bodyID][BODY_DATA_ROTATION]
	end

	local function getJointBodyData(worldData, bodyID)
		if bodyID == 0 then
			return nil
		end
		return worldData.bodiesData[bodyID]
	end

	--- Apply a force to a dynamic body for the next physics step. Force is
	--- accumulated and cleared after the next World.tick/World.step that runs
	--- at least one physics step. Non-dynamic bodies are ignored.
	function TLP2D.World.applyForce(worldID, bodyID, forceX, forceY)
		assertFiniteNumber(forceX, 3, "forceX", 1)
		assertFiniteNumber(forceY, 4, "forceY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		cache.forceX = cache.forceX + forceX
		cache.forceY = cache.forceY + forceY
		if forceX ~= 0 or forceY ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyTorque(worldID, bodyID, torque)
		assertFiniteNumber(torque, 3, "torque", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		cache.torque = cache.torque + torque
		if torque ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyForceAtPoint(worldID, bodyID, forceX, forceY, pointX, pointY)
		assertFiniteNumber(forceX, 3, "forceX", 1)
		assertFiniteNumber(forceY, 4, "forceY", 1)
		assertFiniteNumber(pointX, 5, "pointX", 1)
		assertFiniteNumber(pointY, 6, "pointY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local rx = pointX - bodyData[BODY_DATA_POSITION_X]
		local ry = pointY - bodyData[BODY_DATA_POSITION_Y]
		local torque = rx * forceY - ry * forceX
		cache.forceX = cache.forceX + forceX
		cache.forceY = cache.forceY + forceY
		cache.torque = cache.torque + torque
		if forceX ~= 0 or forceY ~= 0 or torque ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyImpulse(worldID, bodyID, impulseX, impulseY)
		assertFiniteNumber(impulseX, 3, "impulseX", 1)
		assertFiniteNumber(impulseY, 4, "impulseY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		if impulseX == 0 and impulseY == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local invMass = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass
	end

	function TLP2D.World.applyAngularImpulse(worldID, bodyID, impulse)
		assertFiniteNumber(impulse, 3, "impulse", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		if impulse == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local _, invAngular = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + impulse * invAngular
	end

	function TLP2D.World.applyImpulseAtPoint(worldID, bodyID, impulseX, impulseY, pointX, pointY)
		assertFiniteNumber(impulseX, 3, "impulseX", 1)
		assertFiniteNumber(impulseY, 4, "impulseY", 1)
		assertFiniteNumber(pointX, 5, "pointX", 1)
		assertFiniteNumber(pointY, 6, "pointY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local rx = pointX - bodyData[BODY_DATA_POSITION_X]
		local ry = pointY - bodyData[BODY_DATA_POSITION_Y]
		local torque = rx * impulseY - ry * impulseX
		if impulseX == 0 and impulseY == 0 and torque == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local invMass, invAngular = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + torque * invAngular
	end

	function TLP2D.World.clearBodyForces(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		local cache = worldData.bodyCaches[bodyID]
		cache.forceX = 0
		cache.forceY = 0
		cache.torque = 0
		worldInternal.removePendingForce(worldData, bodyID)
	end

	function TLP2D.World.clearForces(worldID)
		worldInternal.clearPendingForces(worldInternal.getDataOrError(worldID, 1))
	end

	function TLP2D.World.getBodyForce(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		local cache = worldData.bodyCaches[bodyID]
		return cache.forceX, cache.forceY
	end

	function TLP2D.World.getBodyTorque(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		return worldData.bodyCaches[bodyID].torque
	end

	function TLP2D.World.createJoint(worldID, jointType, bodyID1, bodyID2, options)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		local params = jointInternal.validateCreate(worldData, jointType, bodyID1, bodyID2, options, 4)
		worldData.jointLatestID = worldData.jointLatestID + 1
		local jointID = worldData.jointLatestID
		local joint = jointInternal.install(worldData, jointID, params)
		jointInternal.wakeConnected(worldData, joint)
		if not joint.collideConnected and joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
		return jointID
	end

	function TLP2D.World.destroyJoint(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		jointInternal.remove(worldData, joint.id)
		if joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
	end

	function TLP2D.World.hasJoint(worldID, jointID)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		return worldData.jointsData[jointID] ~= nil
	end

	function TLP2D.World.getJointType(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.type
	end

	function TLP2D.World.iterateJointIDs(worldID)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		return ipairs(worldData.jointIDs)
	end

	function TLP2D.World.getJointBodies(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.bodyID1, joint.bodyID2
	end

	function TLP2D.World.getJointAnchor1(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		return jointInternal.jointWorldAnchor(getJointBodyData(worldData, joint.bodyID1), joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
	end

	function TLP2D.World.getJointAnchor2(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		return jointInternal.jointWorldAnchor(getJointBodyData(worldData, joint.bodyID2), joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
	end

	function TLP2D.World.getJointCollideConnected(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.collideConnected == true
	end

	function TLP2D.World.setJointCollideConnected(worldID, jointID, collideConnected)
		if type(collideConnected) ~= "boolean" then
			error("bad argument #3 'collideConnected': boolean expected got " .. type(collideConnected), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		joint.collideConnected = collideConnected
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
		if not collideConnected and joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
	end

	-- Distance joint accessors
	function TLP2D.World.getDistanceJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_DISTANCE, "distance")
		return joint.minLength, joint.maxLength
	end

	function TLP2D.World.setDistanceJointLimits(worldID, jointID, minLength, maxLength)
		assertFiniteNumber(minLength, 3, "minLength", 1)
		assertFiniteNumber(maxLength, 4, "maxLength", 1)
		if minLength < 0 or maxLength < 0 then
			error("bad argument #3 'minLength': distance limits must be non-negative", 2)
		end
		if minLength > maxLength then
			error("bad argument #3 'minLength': must not exceed maxLength", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_DISTANCE, "distance")
		joint.minLength = minLength
		joint.maxLength = maxLength
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	-- Revolute joint accessors
	function TLP2D.World.getRevoluteJointReferenceAngle(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.referenceAngle
	end

	function TLP2D.World.getRevoluteJointAngle(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		local rot1 = getJointBodyRotation(worldData, joint.bodyID1)
		local rot2 = getJointBodyRotation(worldData, joint.bodyID2)
		return rot2 - rot1 - joint.referenceAngle
	end

	function TLP2D.World.getRevoluteJointLimitEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.limitEnabled == true
	end

	function TLP2D.World.setRevoluteJointLimitEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.limitEnabled = enabled
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.lowerAngle, joint.upperAngle
	end

	function TLP2D.World.setRevoluteJointLimits(worldID, jointID, lowerAngle, upperAngle)
		assertFiniteNumber(lowerAngle, 3, "lowerAngle", 1)
		assertFiniteNumber(upperAngle, 4, "upperAngle", 1)
		if lowerAngle > upperAngle then
			error("bad argument #3 'lowerAngle': must not exceed upperAngle", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.lowerAngle = lowerAngle
		joint.upperAngle = upperAngle
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointMotorEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.motorEnabled == true
	end

	function TLP2D.World.setRevoluteJointMotorEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.motorEnabled = enabled
		jointInternal.updateMotorList(worldData, joint)
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointMotor(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.motorSpeed, joint.maxMotorTorque
	end

	function TLP2D.World.setRevoluteJointMotor(worldID, jointID, motorSpeed, maxMotorTorque)
		assertFiniteNumber(motorSpeed, 3, "motorSpeed", 1)
		assertFiniteNumber(maxMotorTorque, 4, "maxMotorTorque", 1)
		if maxMotorTorque < 0 then
			error("bad argument #4 'maxMotorTorque': must be non-negative", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.motorSpeed = motorSpeed
		joint.maxMotorTorque = maxMotorTorque
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	-- Prismatic joint accessors
	function TLP2D.World.getPrismaticJointAxis(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		local rotation = getJointBodyRotation(worldData, joint.bodyID1)
		local c, s = math_cos(rotation), math_sin(rotation)
		return joint.localAxisX * c - joint.localAxisY * s, joint.localAxisX * s + joint.localAxisY * c
	end

	function TLP2D.World.getPrismaticJointTranslation(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		local rotation = getJointBodyRotation(worldData, joint.bodyID1)
		local c, s = math_cos(rotation), math_sin(rotation)
		local axisX = joint.localAxisX * c - joint.localAxisY * s
		local axisY = joint.localAxisX * s + joint.localAxisY * c
		local a1x, a1y = jointInternal.jointWorldAnchor(getJointBodyData(worldData, joint.bodyID1), joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
		local a2x, a2y = jointInternal.jointWorldAnchor(getJointBodyData(worldData, joint.bodyID2), joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
		return (a2x - a1x) * axisX + (a2y - a1y) * axisY - joint.referenceTranslation
	end

	function TLP2D.World.getPrismaticJointLimitEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.limitEnabled == true
	end

	function TLP2D.World.setPrismaticJointLimitEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.limitEnabled = enabled
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.lowerTranslation, joint.upperTranslation
	end

	function TLP2D.World.setPrismaticJointLimits(worldID, jointID, lowerTranslation, upperTranslation)
		assertFiniteNumber(lowerTranslation, 3, "lowerTranslation", 1)
		assertFiniteNumber(upperTranslation, 4, "upperTranslation", 1)
		if lowerTranslation > upperTranslation then
			error("bad argument #3 'lowerTranslation': must not exceed upperTranslation", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.lowerTranslation = lowerTranslation
		joint.upperTranslation = upperTranslation
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointMotorEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.motorEnabled == true
	end

	function TLP2D.World.setPrismaticJointMotorEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.motorEnabled = enabled
		jointInternal.updateMotorList(worldData, joint)
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointMotor(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.motorSpeed, joint.maxMotorForce
	end

	function TLP2D.World.setPrismaticJointMotor(worldID, jointID, motorSpeed, maxMotorForce)
		assertFiniteNumber(motorSpeed, 3, "motorSpeed", 1)
		assertFiniteNumber(maxMotorForce, 4, "maxMotorForce", 1)
		if maxMotorForce < 0 then
			error("bad argument #4 'maxMotorForce': must be non-negative", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.motorSpeed = motorSpeed
		joint.maxMotorForce = maxMotorForce
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end
end
--#endregion
