--#region Joints and constraints

--- Joint module: constraint type enum and solver data. Joints connect two
--- bodies, or one body to a fixed world anchor (bodyID 0).
---@class TLP2D.Joint
TLP2D.Joint = {}

--- Joint type identifiers accepted by World.createJoint.
---@enum TLP2D.JointType
TLP2D.Joint.Type = {
	Distance = 1,
	Revolute = 2,
	Weld = 3,
	Prismatic = 4,
}

local jointInternal = {}

do
	local JOINT_TYPE_DISTANCE = TLP2D.Joint.Type.Distance
	local JOINT_TYPE_REVOLUTE = TLP2D.Joint.Type.Revolute
	local JOINT_TYPE_WELD = TLP2D.Joint.Type.Weld
	local JOINT_TYPE_PRISMATIC = TLP2D.Joint.Type.Prismatic

	local function clamp(value, low, high)
		if value < low then
			return low
		end
		if value > high then
			return high
		end
		return value
	end

	local function resetJointImpulses(joint)
		joint.anchorX = 0
		joint.anchorY = 0
		joint.perpImpulse = 0
		joint.angleImpulse = 0
		joint.motorImpulse = 0
		joint.limitImpulse = 0
		joint.distanceImpulse = 0
	end

	local function jointWorldAnchor(bodyData, bodyID, localX, localY)
		if bodyID == 0 then
			return localX, localY
		end
		local rotation = bodyData[BODY_DATA_ROTATION]
		local c, s = math_cos(rotation), math_sin(rotation)
		return bodyData[BODY_DATA_POSITION_X] + localX * c - localY * s, bodyData[BODY_DATA_POSITION_Y] + localX * s + localY * c
	end

	local function jointInvMasses(worldData, bodyID1, bodyID2)
		local invMass1, invAngularMass1, invMass2, invAngularMass2 = 0, 0, 0, 0
		local bodyData1, bodyData2
		if bodyID1 ~= 0 then
			bodyData1 = worldData.bodiesData[bodyID1]
			local cache1 = worldData.bodyCaches[bodyID1]
			if bodyData1 and cache1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				local _, m = physicsInternal.bodyGetMass(bodyData1, cache1)
				local _, am = physicsInternal.bodyGetAngularMass(bodyData1, cache1)
				invMass1, invAngularMass1 = m, am
			end
		end
		if bodyID2 ~= 0 then
			bodyData2 = worldData.bodiesData[bodyID2]
			local cache2 = worldData.bodyCaches[bodyID2]
			if bodyData2 and cache2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				local _, m = physicsInternal.bodyGetMass(bodyData2, cache2)
				local _, am = physicsInternal.bodyGetAngularMass(bodyData2, cache2)
				invMass2, invAngularMass2 = m, am
			end
		end
		return invMass1, invAngularMass1, invMass2, invAngularMass2, bodyData1, bodyData2
	end

	local function jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, px, py)
		if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
			body1[BODY_DATA_LINEAR_VELOCITY_X] = body1[BODY_DATA_LINEAR_VELOCITY_X] - px * invMass1
			body1[BODY_DATA_LINEAR_VELOCITY_Y] = body1[BODY_DATA_LINEAR_VELOCITY_Y] - py * invMass1
			if invAngular1 ~= 0 then
				body1[BODY_DATA_ANGULAR_VELOCITY] = body1[BODY_DATA_ANGULAR_VELOCITY] - invAngular1 * (r1x * py - r1y * px)
			end
		end
		if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
			body2[BODY_DATA_LINEAR_VELOCITY_X] = body2[BODY_DATA_LINEAR_VELOCITY_X] + px * invMass2
			body2[BODY_DATA_LINEAR_VELOCITY_Y] = body2[BODY_DATA_LINEAR_VELOCITY_Y] + py * invMass2
			if invAngular2 ~= 0 then
				body2[BODY_DATA_ANGULAR_VELOCITY] = body2[BODY_DATA_ANGULAR_VELOCITY] + invAngular2 * (r2x * py - r2y * px)
			end
		end
	end

	local function jointApplyAngular(body1, body2, invAngular1, invAngular2, torque)
		if body1 and invAngular1 ~= 0 then
			body1[BODY_DATA_ANGULAR_VELOCITY] = body1[BODY_DATA_ANGULAR_VELOCITY] - torque * invAngular1
		end
		if body2 and invAngular2 ~= 0 then
			body2[BODY_DATA_ANGULAR_VELOCITY] = body2[BODY_DATA_ANGULAR_VELOCITY] + torque * invAngular2
		end
	end

	local function jointPrepare(worldData)
		local stepIndex = worldData.stepIndex
		local jointsData = worldData.jointsData
		local bodyCaches = worldData.bodyCaches
		local activeJoints = worldData.activeJointRecords
		if not activeJoints then
			activeJoints = {}
			worldData.activeJointRecords = activeJoints
		end
		local seen = worldData.activeJointStamp
		if not seen then
			seen = {}
			worldData.activeJointStamp = seen
		end
		local activeCount = 0
		local function addJointID(jointID)
			if seen[jointID] ~= stepIndex then
				seen[jointID] = stepIndex
				local jointRecord = jointsData[jointID]
				if jointRecord then
					activeCount = activeCount + 1
					activeJoints[activeCount] = jointRecord
				end
			end
		end
		local awakeIDs = worldData.awakeDynamicBodyIDs or {}
		for i = 1, #awakeIDs do
			local cache = bodyCaches[awakeIDs[i]]
			local ids = cache and cache.jointIDs
			if ids then
				for k = 1, #ids do
					addJointID(ids[k])
				end
			end
		end
		local motorIDs = worldData.motorJointIDs or {}
		for k = 1, #motorIDs do
			addJointID(motorIDs[k])
		end
		for i = #activeJoints, activeCount + 1, -1 do
			activeJoints[i] = nil
		end
		local solveJointCount = 0
		for j = 1, activeCount do
			local joint = activeJoints[j]
			if joint then
				local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
				local invMass1, invAngular1, invMass2, invAngular2, bodyData1, bodyData2 = jointInvMasses(worldData, bodyID1, bodyID2)
				joint.data1, joint.data2 = bodyData1, bodyData2
				joint.invMass1, joint.invAngular1 = invMass1, invAngular1
				joint.invMass2, joint.invAngular2 = invMass2, invAngular2
				local dynamic1 = bodyData1 ~= nil and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local dynamic2 = bodyData2 ~= nil and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local awake1 = dynamic1 and bodyCaches[bodyID1].awake == true
				local awake2 = dynamic2 and bodyCaches[bodyID2].awake == true
				local solve = (dynamic1 and awake1) or (dynamic2 and awake2)
				joint.solve = solve == true
				if not joint.solve then
					joint.lastSolvedStep = -1
				end
				if joint.solve then
					solveJointCount = solveJointCount + 1
					if joint.lastSolvedStep ~= stepIndex - 1 then
						resetJointImpulses(joint)
					end
					local anchor1X, anchor1Y = jointWorldAnchor(bodyData1, bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local anchor2X, anchor2Y = jointWorldAnchor(bodyData2, bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local r1x, r1y, r2x, r2y = 0, 0, 0, 0
					if bodyData1 then
						r1x = anchor1X - bodyData1[BODY_DATA_POSITION_X]
						r1y = anchor1Y - bodyData1[BODY_DATA_POSITION_Y]
					end
					if bodyData2 then
						r2x = anchor2X - bodyData2[BODY_DATA_POSITION_X]
						r2y = anchor2Y - bodyData2[BODY_DATA_POSITION_Y]
					end
					joint.anchor1X, joint.anchor1Y = anchor1X, anchor1Y
					joint.anchor2X, joint.anchor2Y = anchor2X, anchor2Y
					joint.r1x, joint.r1y, joint.r2x, joint.r2y = r1x, r1y, r2x, r2y
					local angularMass = invAngular1 + invAngular2
					joint.angularMass = angularMass > 1e-18 and 1 / angularMass or 0
					local jointType = joint.type
					if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
						local k11 = invMass1 + invMass2 + invAngular1 * r1y * r1y + invAngular2 * r2y * r2y
						local k12 = -invAngular1 * r1x * r1y - invAngular2 * r2x * r2y
						local k22 = invMass1 + invMass2 + invAngular1 * r1x * r1x + invAngular2 * r2x * r2x
						local det = k11 * k22 - k12 * k12
						joint.anchorK11, joint.anchorK12, joint.anchorK22 = k11, k12, k22
						joint.anchorInvDet = det > 1e-18 and 1 / det or 0
						if jointType == JOINT_TYPE_REVOLUTE then
							local rot1 = bodyData1 and bodyData1[BODY_DATA_ROTATION] or 0
							local rot2 = bodyData2 and bodyData2[BODY_DATA_ROTATION] or 0
							joint.angle = rot2 - rot1 - joint.referenceAngle
							if joint.limitEnabled then
								if joint.lowerAngle == joint.upperAngle then
									joint.limitMode = 1
								elseif joint.angle <= joint.lowerAngle then
									joint.limitMode = 2
								elseif joint.angle >= joint.upperAngle then
									joint.limitMode = 3
								else
									joint.limitMode = 0
								end
							else
								joint.limitMode = 0
							end
							if joint.limitMode == 0 then
								joint.limitImpulse = 0
							end
						end
					elseif jointType == JOINT_TYPE_DISTANCE then
						local dx, dy = anchor2X - anchor1X, anchor2Y - anchor1Y
						local length = math_sqrt(dx * dx + dy * dy)
						local nx, ny = joint.distanceAxisX, joint.distanceAxisY
						if length > 1e-9 then
							nx, ny = dx / length, dy / length
						else
							nx, ny = 1, 0
						end
						joint.distanceAxisX, joint.distanceAxisY = nx, ny
						joint.length = length
						local c1 = r1x * ny - r1y * nx
						local c2 = r2x * ny - r2y * nx
						local k = invMass1 + invMass2 + invAngular1 * c1 * c1 + invAngular2 * c2 * c2
						joint.distanceMass = k > 1e-18 and 1 / k or 0
						if joint.minLength == joint.maxLength then
							joint.distanceMode = 1
						elseif length >= joint.maxLength - 1e-4 then
							joint.distanceMode = 2
						elseif length <= joint.minLength + 1e-4 then
							joint.distanceMode = 3
						else
							joint.distanceMode = 0
						end
						if joint.distanceMode == 0 then
							joint.distanceImpulse = 0
						end
						joint.limitImpulse, joint.motorImpulse, joint.angleImpulse = 0, 0, 0
						joint.perpImpulse = 0
					elseif jointType == JOINT_TYPE_PRISMATIC then
						local axisX, axisY = joint.localAxisX, joint.localAxisY
						if bodyData1 then
							local rotation = bodyData1[BODY_DATA_ROTATION]
							local c, s = math_cos(rotation), math_sin(rotation)
							axisX, axisY = axisX * c - axisY * s, axisX * s + axisY * c
						end
						joint.axisX, joint.axisY = axisX, axisY
						local perpX, perpY = -axisY, axisX
						local s1 = r1x * perpY - r1y * perpX
						local s2 = r2x * perpY - r2y * perpX
						local kPerp = invMass1 + invMass2 + invAngular1 * s1 * s1 + invAngular2 * s2 * s2
						joint.perpMass = kPerp > 1e-18 and 1 / kPerp or 0
						local a1 = r1x * axisY - r1y * axisX
						local a2 = r2x * axisY - r2y * axisX
						local kAxis = invMass1 + invMass2 + invAngular1 * a1 * a1 + invAngular2 * a2 * a2
						joint.axisMass = kAxis > 1e-18 and 1 / kAxis or 0
						joint.translation = (anchor2X - anchor1X) * axisX + (anchor2Y - anchor1Y) * axisY - joint.referenceTranslation
						if joint.limitEnabled then
							if joint.lowerTranslation == joint.upperTranslation then
								joint.limitMode = 1
							elseif joint.translation <= joint.lowerTranslation then
								joint.limitMode = 2
							elseif joint.translation >= joint.upperTranslation then
								joint.limitMode = 3
							else
								joint.limitMode = 0
							end
						else
							joint.limitMode = 0
						end
						if joint.limitMode == 0 then
							joint.limitImpulse = 0
						end
					end
					joint.lastSolvedStep = stepIndex
				end
			end
		end
		worldData.solveJointCount = solveJointCount
	end

	local function jointWarmStart(worldData)
		local jointsData = worldData.jointsData
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local body1, body2 = joint.data1, joint.data2
				local invMass1, invMass2 = joint.invMass1, joint.invMass2
				local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
				local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
					local ax, ay = joint.anchorX, joint.anchorY
					if ax ~= 0 or ay ~= 0 then
						jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, ax, ay)
					end
					if jointType == JOINT_TYPE_WELD then
						if joint.angleImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.angleImpulse)
						end
					else
						if joint.motorEnabled and joint.motorImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.motorImpulse)
						end
						if joint.limitEnabled and joint.limitMode ~= 0 and joint.limitImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.limitImpulse)
						end
					end
				elseif jointType == JOINT_TYPE_DISTANCE then
					if joint.distanceMode ~= 0 and joint.distanceImpulse ~= 0 then
						local ix, iy = joint.distanceAxisX * joint.distanceImpulse, joint.distanceAxisY * joint.distanceImpulse
						jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, ix, iy)
					end
				elseif jointType == JOINT_TYPE_PRISMATIC then
					local axisX, axisY = joint.axisX, joint.axisY
					local perpX, perpY = -axisY, axisX
					if joint.perpImpulse ~= 0 then
						jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, perpX * joint.perpImpulse, perpY * joint.perpImpulse)
					end
					if joint.angleImpulse ~= 0 then
						jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.angleImpulse)
					end
					if joint.motorEnabled and joint.motorImpulse ~= 0 then
						jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, axisX * joint.motorImpulse, axisY * joint.motorImpulse)
					end
					if joint.limitEnabled and joint.limitMode ~= 0 and joint.limitImpulse ~= 0 then
						jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, axisX * joint.limitImpulse, axisY * joint.limitImpulse)
					end
				end
			end
		end
	end

	local function jointSolveRevolute(joint, deltaTime)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local invDet = joint.anchorInvDet
		if invDet ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local jx = -(relvx * joint.anchorK22 - relvy * joint.anchorK12) * invDet
			local jy = -(relvy * joint.anchorK11 - relvx * joint.anchorK12) * invDet
			joint.anchorX = joint.anchorX + jx
			joint.anchorY = joint.anchorY + jy
			jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, jx, jy)
		end
		local angularMass = joint.angularMass
		if joint.motorEnabled and angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = (joint.motorSpeed - (w2 - w1)) * angularMass
			local maxImpulse = joint.maxMotorTorque * deltaTime
			local old = joint.motorImpulse
			local newImpulse = clamp(old + j, -maxImpulse, maxImpulse)
			local delta = newImpulse - old
			joint.motorImpulse = newImpulse
			if delta ~= 0 then
				jointApplyAngular(body1, body2, invAngular1, invAngular2, delta)
			end
		end
		if joint.limitEnabled and angularMass ~= 0 and joint.limitMode ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -((w2 - w1)) * angularMass
			local old = joint.limitImpulse
			local newImpulse = old + j
			if joint.limitMode == 2 then
				newImpulse = math_max(0, newImpulse)
			elseif joint.limitMode == 3 then
				newImpulse = math_min(0, newImpulse)
			end
			local delta = newImpulse - old
			joint.limitImpulse = newImpulse
			if delta ~= 0 then
				jointApplyAngular(body1, body2, invAngular1, invAngular2, delta)
			end
		end
	end

	local function jointSolveWeld(joint)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local invDet = joint.anchorInvDet
		if invDet ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local jx = -(relvx * joint.anchorK22 - relvy * joint.anchorK12) * invDet
			local jy = -(relvy * joint.anchorK11 - relvx * joint.anchorK12) * invDet
			joint.anchorX = joint.anchorX + jx
			joint.anchorY = joint.anchorY + jy
			jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, jx, jy)
		end
		local angularMass = joint.angularMass
		if angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -((w2 - w1)) * angularMass
			joint.angleImpulse = joint.angleImpulse + j
			jointApplyAngular(body1, body2, invAngular1, invAngular2, j)
		end
	end

	local function jointSolveDistance(joint)
		local mode = joint.distanceMode
		if mode == 0 or joint.distanceMass == 0 then
			return
		end
		local body1, body2 = joint.data1, joint.data2
		local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
		local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
		local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
		local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
		local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
		local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
		local nx, ny = joint.distanceAxisX, joint.distanceAxisY
		local relvx = (v2x - w2 * joint.r2y) - (v1x - w1 * joint.r1y)
		local relvy = (v2y + w2 * joint.r2x) - (v1y + w1 * joint.r1x)
		local j = -(relvx * nx + relvy * ny) * joint.distanceMass
		local old = joint.distanceImpulse
		local newImpulse = old + j
		if mode == 2 then
			newImpulse = math_min(0, newImpulse)
		elseif mode == 3 then
			newImpulse = math_max(0, newImpulse)
		end
		local delta = newImpulse - old
		joint.distanceImpulse = newImpulse
		if delta ~= 0 then
			jointApplyLinear(body1, body2, joint.invMass1, joint.invMass2, joint.invAngular1, joint.invAngular2, joint.r1x, joint.r1y, joint.r2x, joint.r2y, nx * delta, ny * delta)
		end
	end

	local function jointSolvePrismatic(joint, deltaTime)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local axisX, axisY = joint.axisX, joint.axisY
		local perpX, perpY = -axisY, axisX
		if joint.perpMass ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local j = -(relvx * perpX + relvy * perpY) * joint.perpMass
			joint.perpImpulse = joint.perpImpulse + j
			jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, perpX * j, perpY * j)
		end
		if joint.angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -((w2 - w1)) * joint.angularMass
			joint.angleImpulse = joint.angleImpulse + j
			jointApplyAngular(body1, body2, invAngular1, invAngular2, j)
		end
		if joint.motorEnabled and joint.axisMass ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local vaxis = relvx * axisX + relvy * axisY
			local j = (joint.motorSpeed - vaxis) * joint.axisMass
			local maxImpulse = joint.maxMotorForce * deltaTime
			local old = joint.motorImpulse
			local newImpulse = clamp(old + j, -maxImpulse, maxImpulse)
			local delta = newImpulse - old
			joint.motorImpulse = newImpulse
			if delta ~= 0 then
				jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, axisX * delta, axisY * delta)
			end
		end
		if joint.limitEnabled and joint.axisMass ~= 0 and joint.limitMode ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local vaxis = relvx * axisX + relvy * axisY
			local old = joint.limitImpulse
			local j = -vaxis * joint.axisMass
			local newImpulse = old + j
			if joint.limitMode == 2 then
				newImpulse = math_max(0, newImpulse)
			elseif joint.limitMode == 3 then
				newImpulse = math_min(0, newImpulse)
			end
			local delta = newImpulse - old
			joint.limitImpulse = newImpulse
			if delta ~= 0 then
				jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, axisX * delta, axisY * delta)
			end
		end
	end

	local function jointsSolveVelocity(worldData)
		local deltaTime = worldData.lastStepDeltaTime
		if not deltaTime then
			deltaTime = worldData.fixedStep or (1 / 60)
		end
		local jointsData = worldData.jointsData
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE then
					jointSolveRevolute(joint, deltaTime)
				elseif jointType == JOINT_TYPE_WELD then
					jointSolveWeld(joint)
				elseif jointType == JOINT_TYPE_DISTANCE then
					jointSolveDistance(joint)
				elseif jointType == JOINT_TYPE_PRISMATIC then
					jointSolvePrismatic(joint, deltaTime)
				end
			end
		end
	end

	local function jointPositionAnchor(joint, invMass1, invMass2, invAngular1, invAngular2, beta, lockAngle)
		local body1, body2 = joint.data1, joint.data2
		local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
		local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
		local r1x = body1 and (a1x - body1[BODY_DATA_POSITION_X]) or 0
		local r1y = body1 and (a1y - body1[BODY_DATA_POSITION_Y]) or 0
		local r2x = body2 and (a2x - body2[BODY_DATA_POSITION_X]) or 0
		local r2y = body2 and (a2y - body2[BODY_DATA_POSITION_Y]) or 0
		local cx, cy = a2x - a1x, a2y - a1y
		local k11 = invMass1 + invMass2 + invAngular1 * r1y * r1y + invAngular2 * r2y * r2y
		local k12 = -invAngular1 * r1x * r1y - invAngular2 * r2x * r2y
		local k22 = invMass1 + invMass2 + invAngular1 * r1x * r1x + invAngular2 * r2x * r2x
		local det = k11 * k22 - k12 * k12
		local moved1, moved2 = false, false
		if det > 1e-18 then
			local invDet = 1 / det
			local s = -beta
			local px = (cx * k22 - cy * k12) * invDet * s
			local py = (cy * k11 - cx * k12) * invDet * s
			if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
				body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
				body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
				if invAngular1 ~= 0 then
					body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - invAngular1 * (r1x * py - r1y * px)
				end
				moved1 = true
			end
			if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
				body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
				body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
				if invAngular2 ~= 0 then
					body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + invAngular2 * (r2x * py - r2y * px)
				end
				moved2 = true
			end
		end
		if lockAngle and (invAngular1 + invAngular2) > 1e-18 then
			local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0) - (body1 and body1[BODY_DATA_ROTATION] or 0) - joint.referenceAngle
			local delta = -relAngle * beta / (invAngular1 + invAngular2)
			if body1 and invAngular1 ~= 0 then
				body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
				moved1 = true
			end
			if body2 and invAngular2 ~= 0 then
				body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
				moved2 = true
			end
		end
		return moved1, moved2
	end

	local function jointPositionAngleLimit(joint, beta)
		if not joint.limitEnabled then
			return false, false
		end
		local body1, body2 = joint.data1, joint.data2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local total = invAngular1 + invAngular2
		if total <= 1e-18 then
			return false, false
		end
		local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0) - (body1 and body1[BODY_DATA_ROTATION] or 0) - joint.referenceAngle
		local angleError = 0
		if relAngle < joint.lowerAngle then
			angleError = relAngle - joint.lowerAngle
		elseif relAngle > joint.upperAngle then
			angleError = relAngle - joint.upperAngle
		end
		if angleError == 0 then
			return false, false
		end
		local delta = -angleError * beta / total
		local moved1, moved2 = false, false
		if body1 and invAngular1 ~= 0 then
			body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
			moved1 = true
		end
		if body2 and invAngular2 ~= 0 then
			body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
			moved2 = true
		end
		return moved1, moved2
	end

	local function jointSolvePosition(worldData)
		local beta = worldData.positionCorrection or 0.8
		local jointsData = worldData.jointsData
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local body1, body2 = joint.data1, joint.data2
				local invMass1, invMass2 = joint.invMass1, joint.invMass2
				local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
				local moved1, moved2 = false, false
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
					moved1, moved2 = jointPositionAnchor(joint, invMass1, invMass2, invAngular1, invAngular2, beta, jointType == JOINT_TYPE_WELD)
					if jointType == JOINT_TYPE_REVOLUTE then
						local m1, m2 = jointPositionAngleLimit(joint, beta)
						moved1 = moved1 or m1
						moved2 = moved2 or m2
					end
				elseif jointType == JOINT_TYPE_DISTANCE then
					local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local dx, dy = a2x - a1x, a2y - a1y
					local length = math_sqrt(dx * dx + dy * dy)
					local nx, ny = joint.distanceAxisX, joint.distanceAxisY
					if length > 1e-9 then
						nx, ny = dx / length, dy / length
					else
						nx, ny = 1, 0
					end
					local distanceError = 0
					if length > joint.maxLength then
						distanceError = length - joint.maxLength
					elseif length < joint.minLength then
						distanceError = length - joint.minLength
					end
					local totalInvMass = invMass1 + invMass2
					if distanceError ~= 0 and totalInvMass > 1e-18 then
						local c = distanceError * beta / totalInvMass
						if body1 and invMass1 ~= 0 then
							body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] + nx * c * invMass1
							body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] + ny * c * invMass1
							moved1 = true
						end
						if body2 and invMass2 ~= 0 then
							body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] - nx * c * invMass2
							body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] - ny * c * invMass2
							moved2 = true
						end
					end
				elseif jointType == JOINT_TYPE_PRISMATIC then
					local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local r1x = body1 and (a1x - body1[BODY_DATA_POSITION_X]) or 0
					local r1y = body1 and (a1y - body1[BODY_DATA_POSITION_Y]) or 0
					local r2x = body2 and (a2x - body2[BODY_DATA_POSITION_X]) or 0
					local r2y = body2 and (a2y - body2[BODY_DATA_POSITION_Y]) or 0
					local axisX, axisY = joint.localAxisX, joint.localAxisY
					if body1 then
						local c, s = math_cos(body1[BODY_DATA_ROTATION]), math_sin(body1[BODY_DATA_ROTATION])
						axisX, axisY = axisX * c - axisY * s, axisX * s + axisY * c
					end
					local perpX, perpY = -axisY, axisX
					local dx, dy = a2x - a1x, a2y - a1y
					local perpError = dx * perpX + dy * perpY
					local s1 = r1x * perpY - r1y * perpX
					local s2 = r2x * perpY - r2y * perpX
					local k = invMass1 + invMass2 + invAngular1 * s1 * s1 + invAngular2 * s2 * s2
					if k > 1e-18 and perpError ~= 0 then
						local perpImpulse = -perpError * beta / k
						local px, py = perpX * perpImpulse, perpY * perpImpulse
						if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
							body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
							body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
							body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - invAngular1 * (r1x * py - r1y * px)
							moved1 = true
						end
						if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
							body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
							body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
							body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + invAngular2 * (r2x * py - r2y * px)
							moved2 = true
						end
					end
					if joint.limitEnabled then
						local translation = dx * axisX + dy * axisY - joint.referenceTranslation
						local limitError = 0
						if translation < joint.lowerTranslation then
							limitError = translation - joint.lowerTranslation
						elseif translation > joint.upperTranslation then
							limitError = translation - joint.upperTranslation
						end
						local a1 = r1x * axisY - r1y * axisX
						local a2 = r2x * axisY - r2y * axisX
						local ka = invMass1 + invMass2 + invAngular1 * a1 * a1 + invAngular2 * a2 * a2
						if ka > 1e-18 and limitError ~= 0 then
							local limitImpulse = -limitError * beta / ka
							local px, py = axisX * limitImpulse, axisY * limitImpulse
							if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
								body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
								body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
								body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - invAngular1 * (r1x * py - r1y * px)
								moved1 = true
							end
							if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
								body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
								body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
								body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + invAngular2 * (r2x * py - r2y * px)
								moved2 = true
							end
						end
					end
					local total = invAngular1 + invAngular2
					if total > 1e-18 then
						local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0) - (body1 and body1[BODY_DATA_ROTATION] or 0) - joint.referenceAngle
						if relAngle ~= 0 then
							local delta = -relAngle * beta / total
							if body1 and invAngular1 ~= 0 then
								body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
								moved1 = true
							end
							if body2 and invAngular2 ~= 0 then
								body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
								moved2 = true
							end
						end
					end
				end
				if moved1 then
					physicsInternal.markBodyChildrenDirty(worldData.bodyCaches[joint.bodyID1])
				end
				if moved2 then
					physicsInternal.markBodyChildrenDirty(worldData.bodyCaches[joint.bodyID2])
				end
			end
		end
	end

	local function jointsAllowCollision(worldData, bodyID1, bodyID2)
		if bodyID1 == bodyID2 then
			return true
		end
		local bodyCaches = worldData.bodyCaches
		local cache1 = bodyCaches[bodyID1]
		local jointsData = worldData.jointsData
		if not cache1 or not jointsData then
			return true
		end
		local ids1 = cache1.jointIDs
		if not ids1 then
			return true
		end
		for i = 1, #ids1 do
			local joint = jointsData[ids1[i]]
			if joint and joint.collideConnected == false then
				if (joint.bodyID1 == bodyID1 and joint.bodyID2 == bodyID2) or (joint.bodyID1 == bodyID2 and joint.bodyID2 == bodyID1) then
					return false
				end
			end
		end
		return true
	end

	local function jointWakeConnected(worldData, joint)
		local hook = physicsInternal.wakeJointBodies
		if hook then
			hook(worldData, joint)
			return
		end
		local bodyCaches = worldData.bodyCaches
		local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
		if bodyID1 ~= 0 and bodyCaches[bodyID1] then
			local bodyData = worldData.bodiesData[bodyID1]
			if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				bodyCaches[bodyID1].awake = true
				bodyCaches[bodyID1].sleepTime = 0
			end
		end
		if bodyID2 ~= 0 and bodyCaches[bodyID2] then
			local bodyData = worldData.bodiesData[bodyID2]
			if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				bodyCaches[bodyID2].awake = true
				bodyCaches[bodyID2].sleepTime = 0
			end
		end
	end

	local function updateMotorList(worldData, joint)
		local list = worldData.motorJointIDs
		local set = worldData.motorJointSet
		if not list then
			list = {}
			worldData.motorJointIDs = list
		end
		if not set then
			set = {}
			worldData.motorJointSet = set
		end
		if joint.motorEnabled then
			if not set[joint.id] then
				set[joint.id] = true
				list[#list + 1] = joint.id
			end
		elseif set[joint.id] then
			set[joint.id] = nil
			TLP2D.Utils.listFastRemoveFirst(list, joint.id)
		end
	end

	local function installJoint(worldData, jointID, params)
		local joint = {
			id = jointID,
			type = params.type,
			bodyID1 = params.bodyID1,
			bodyID2 = params.bodyID2,
			localAnchor1X = params.localAnchor1X,
			localAnchor1Y = params.localAnchor1Y,
			localAnchor2X = params.localAnchor2X,
			localAnchor2Y = params.localAnchor2Y,
			collideConnected = params.collideConnected == true,
			minLength = params.minLength,
			maxLength = params.maxLength,
			referenceAngle = params.referenceAngle,
			limitEnabled = params.limitEnabled == true,
			lowerAngle = params.lowerAngle,
			upperAngle = params.upperAngle,
			motorEnabled = params.motorEnabled == true,
			motorSpeed = params.motorSpeed,
			maxMotorTorque = params.maxMotorTorque,
			localAxisX = params.localAxisX,
			localAxisY = params.localAxisY,
			referenceTranslation = params.referenceTranslation,
			lowerTranslation = params.lowerTranslation,
			upperTranslation = params.upperTranslation,
			maxMotorForce = params.maxMotorForce,
			lastSolvedStep = -1,
			distanceAxisX = 1,
			distanceAxisY = 0,
			distanceMode = 0,
			solve = false,
			anchorX = 0,
			anchorY = 0,
			perpImpulse = 0,
			angleImpulse = 0,
			motorImpulse = 0,
			limitImpulse = 0,
			distanceImpulse = 0,
			invMass1 = 0,
			invMass2 = 0,
			invAngular1 = 0,
			invAngular2 = 0,
			angularMass = 0,
			anchorInvDet = 0,
			distanceMass = 0,
			perpMass = 0,
			axisMass = 0,
			r1x = 0,
			r1y = 0,
			r2x = 0,
			r2y = 0,
		}
		worldData.jointsData[jointID] = joint
		worldData.jointIDs[#worldData.jointIDs + 1] = jointID
		local bodyCaches = worldData.bodyCaches
		if params.bodyID1 ~= 0 and bodyCaches[params.bodyID1] then
			local ids = bodyCaches[params.bodyID1].jointIDs
			ids[#ids + 1] = jointID
		end
		if params.bodyID2 ~= 0 and bodyCaches[params.bodyID2] then
			local ids = bodyCaches[params.bodyID2].jointIDs
			ids[#ids + 1] = jointID
		end
		updateMotorList(worldData, joint)
		return joint
	end

	local function removeJoint(worldData, jointID)
		local jointsData = worldData.jointsData
		local joint = jointsData and jointsData[jointID]
		if not joint then
			return false
		end
		jointWakeConnected(worldData, joint)
		local bodyCaches = worldData.bodyCaches
		if joint.bodyID1 ~= 0 and bodyCaches[joint.bodyID1] and bodyCaches[joint.bodyID1].jointIDs then
			TLP2D.Utils.listFastRemoveFirst(bodyCaches[joint.bodyID1].jointIDs, jointID)
		end
		if joint.bodyID2 ~= 0 and bodyCaches[joint.bodyID2] and bodyCaches[joint.bodyID2].jointIDs then
			TLP2D.Utils.listFastRemoveFirst(bodyCaches[joint.bodyID2].jointIDs, jointID)
		end
		if worldData.motorJointSet and worldData.motorJointSet[jointID] then
			worldData.motorJointSet[jointID] = nil
			TLP2D.Utils.listFastRemoveFirst(worldData.motorJointIDs, jointID)
		end
		jointsData[jointID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.jointIDs, jointID)
		return true
	end

	local VALID_TYPES = {
		[JOINT_TYPE_DISTANCE] = true,
		[JOINT_TYPE_REVOLUTE] = true,
		[JOINT_TYPE_WELD] = true,
		[JOINT_TYPE_PRISMATIC] = true,
	}
	local ALLOWED_OPTIONS = {
		collideConnected = true,
		anchor1X = true,
		anchor1Y = true,
		anchor2X = true,
		anchor2Y = true,
		length = true,
		minLength = true,
		maxLength = true,
		enableLimit = true,
		lowerAngle = true,
		upperAngle = true,
		enableMotor = true,
		motorSpeed = true,
		maxMotorTorque = true,
		axisX = true,
		axisY = true,
		lowerTranslation = true,
		upperTranslation = true,
		maxMotorForce = true,
	}

	local function validateOptionsTable(options, jointType, level)
		if options ~= nil and type(options) ~= "table" then
			error("bad argument #5 'options': table expected got " .. type(options), level)
		end
		if options == nil then
			return {}
		end
		for key in pairs(options) do
			if not ALLOWED_OPTIONS[key] then
				error("bad argument #5 'options': unknown option '" .. tostring(key) .. "'", level)
			end
		end
		if jointType == JOINT_TYPE_WELD then
			if options.length ~= nil or options.minLength ~= nil or options.maxLength ~= nil or options.enableLimit ~= nil or options.lowerAngle ~= nil or options.upperAngle ~= nil or options.enableMotor ~= nil or options.motorSpeed ~= nil or options.maxMotorTorque ~= nil or options.axisX ~= nil or options.axisY ~= nil or options.lowerTranslation ~= nil or options.upperTranslation ~= nil or options.maxMotorForce ~= nil then
				error("bad argument #5 'options': weld joints only accept anchors and collideConnected", level)
			end
		elseif jointType == JOINT_TYPE_DISTANCE then
			if options.enableLimit ~= nil or options.lowerAngle ~= nil or options.upperAngle ~= nil or options.enableMotor ~= nil or options.motorSpeed ~= nil or options.maxMotorTorque ~= nil or options.axisX ~= nil or options.axisY ~= nil or options.lowerTranslation ~= nil or options.upperTranslation ~= nil or options.maxMotorForce ~= nil then
				error("bad argument #5 'options': distance joints accept anchors, collideConnected, length, minLength and maxLength", level)
			end
		elseif jointType == JOINT_TYPE_REVOLUTE then
			if options.length ~= nil or options.minLength ~= nil or options.maxLength ~= nil or options.axisX ~= nil or options.axisY ~= nil or options.lowerTranslation ~= nil or options.upperTranslation ~= nil or options.maxMotorForce ~= nil then
				error("bad argument #5 'options': revolute joints accept anchors, collideConnected, limit and motor options", level)
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			if options.length ~= nil or options.minLength ~= nil or options.maxLength ~= nil or options.lowerAngle ~= nil or options.upperAngle ~= nil or options.maxMotorTorque ~= nil then
				error("bad argument #5 'options': prismatic joints accept anchors, collideConnected, axis, limit and motor options", level)
			end
		end
		return options
	end

	local function validationFail(level, message)
		error(message, level)
	end

	local function optionNumber(options, key, default, level, allowNil)
		local value = options[key]
		if value == nil then
			if allowNil then
				return default
			end
			return default
		end
		if type(value) ~= "number" or not isNumber(value) then
			validationFail(level, "bad argument #5 'options': '" .. key .. "' must be a finite number")
		end
		return value
	end

	local function optionBoolean(options, key, default, level)
		local value = options[key]
		if value == nil then
			return default
		end
		if type(value) ~= "boolean" then
			validationFail(level, "bad argument #5 'options': '" .. key .. "' must be a boolean")
		end
		return value
	end

	local function validateCreate(worldData, jointType, bodyID1, bodyID2, options, level)
		if type(jointType) ~= "number" or not isInteger(jointType) or not VALID_TYPES[jointType] then
			validationFail(level, "bad argument #2 'jointType': invalid joint type " .. tostring(jointType))
		end
		local function checkBody(value, argIndex, name)
			if value == nil or value == 0 then
				return 0
			end
			if type(value) ~= "number" or not isInteger(value) or value < 0 then
				validationFail(level, "bad argument #" .. argIndex .. " '" .. name .. "': body ID, 0 or nil expected")
			end
			if not worldData.bodiesData[value] then
				validationFail(level, "bad argument #" .. argIndex .. " '" .. name .. "': body " .. tostring(value) .. " not found")
			end
			return value
		end
		bodyID1 = checkBody(bodyID1, 3, "bodyID1")
		bodyID2 = checkBody(bodyID2, 4, "bodyID2")
		if bodyID1 == 0 and bodyID2 == 0 then
			validationFail(level, "bad argument #3 'bodyID1': at least one joint endpoint must be a body")
		end
		if bodyID1 ~= 0 and bodyID1 == bodyID2 then
			validationFail(level, "bad argument #4 'bodyID2': joint endpoints must be distinct")
		end
		options = validateOptionsTable(options, jointType, level)
		local collideConnected = optionBoolean(options, "collideConnected", false, level)
		local a1x, a1y = options.anchor1X, options.anchor1Y
		local a2x, a2y = options.anchor2X, options.anchor2Y
		if (a1x == nil) ~= (a1y == nil) then
			validationFail(level, "bad argument #5 'options': anchor1X and anchor1Y must be provided together")
		end
		if (a2x == nil) ~= (a2y == nil) then
			validationFail(level, "bad argument #5 'options': anchor2X and anchor2Y must be provided together")
		end
		if a1x == nil then
			if bodyID1 == 0 then
				validationFail(level, "bad argument #5 'options': anchor1X and anchor1Y are required for a world endpoint")
			end
			local body = worldData.bodiesData[bodyID1]
			a1x, a1y = body[BODY_DATA_POSITION_X], body[BODY_DATA_POSITION_Y]
		elseif type(a1x) ~= "number" or not isNumber(a1x) or type(a1y) ~= "number" or not isNumber(a1y) then
			validationFail(level, "bad argument #5 'options': anchor1X and anchor1Y must be finite numbers")
		end
		if a2x == nil then
			if bodyID2 == 0 then
				validationFail(level, "bad argument #5 'options': anchor2X and anchor2Y are required for a world endpoint")
			end
			local body = worldData.bodiesData[bodyID2]
			a2x, a2y = body[BODY_DATA_POSITION_X], body[BODY_DATA_POSITION_Y]
		elseif type(a2x) ~= "number" or not isNumber(a2x) or type(a2y) ~= "number" or not isNumber(a2y) then
			validationFail(level, "bad argument #5 'options': anchor2X and anchor2Y must be finite numbers")
		end
		local function toLocal(ax, ay, bodyID)
			if bodyID == 0 then
				return ax, ay
			end
			local body = worldData.bodiesData[bodyID]
			local dx, dy = ax - body[BODY_DATA_POSITION_X], ay - body[BODY_DATA_POSITION_Y]
			local rotation = body[BODY_DATA_ROTATION]
			local c, s = math_cos(rotation), math_sin(rotation)
			return dx * c + dy * s, -dx * s + dy * c
		end
		local l1x, l1y = toLocal(a1x, a1y, bodyID1)
		local l2x, l2y = toLocal(a2x, a2y, bodyID2)
		local rot1 = bodyID1 ~= 0 and worldData.bodiesData[bodyID1][BODY_DATA_ROTATION] or 0
		local rot2 = bodyID2 ~= 0 and worldData.bodiesData[bodyID2][BODY_DATA_ROTATION] or 0
		local params = {
			type = jointType,
			bodyID1 = bodyID1,
			bodyID2 = bodyID2,
			localAnchor1X = l1x,
			localAnchor1Y = l1y,
			localAnchor2X = l2x,
			localAnchor2Y = l2y,
			collideConnected = collideConnected,
			minLength = 0,
			maxLength = 0,
			referenceAngle = rot2 - rot1,
			limitEnabled = false,
			lowerAngle = 0,
			upperAngle = 0,
			motorEnabled = false,
			motorSpeed = 0,
			maxMotorTorque = 0,
			localAxisX = 1,
			localAxisY = 0,
			referenceTranslation = 0,
			lowerTranslation = 0,
			upperTranslation = 0,
			maxMotorForce = 0,
		}
		if jointType == JOINT_TYPE_DISTANCE then
			local dx, dy = a2x - a1x, a2y - a1y
			local currentLength = math_sqrt(dx * dx + dy * dy)
			local hasLength = options.length ~= nil
			local hasMin = options.minLength ~= nil
			local hasMax = options.maxLength ~= nil
			if hasLength and (hasMin or hasMax) then
				validationFail(level, "bad argument #5 'options': use either length or minLength/maxLength")
			end
			local minLength, maxLength
			if hasLength then
				local length = optionNumber(options, "length", currentLength, level)
				if length < 0 then
					validationFail(level, "bad argument #5 'options': length must be non-negative")
				end
				minLength, maxLength = length, length
			elseif hasMin or hasMax then
				if hasMin and not hasMax then
					validationFail(level, "bad argument #5 'options': maxLength is required when minLength is used without length")
				end
				minLength = hasMin and optionNumber(options, "minLength", 0, level) or 0
				maxLength = optionNumber(options, "maxLength", currentLength, level)
				if minLength < 0 or maxLength < 0 then
					validationFail(level, "bad argument #5 'options': distance limits must be non-negative")
				end
				if minLength > maxLength then
					validationFail(level, "bad argument #5 'options': minLength must not exceed maxLength")
				end
			else
				minLength, maxLength = currentLength, currentLength
			end
			params.minLength, params.maxLength = minLength, maxLength
		elseif jointType == JOINT_TYPE_REVOLUTE then
			params.limitEnabled = optionBoolean(options, "enableLimit", false, level)
			params.lowerAngle = optionNumber(options, "lowerAngle", 0, level)
			params.upperAngle = optionNumber(options, "upperAngle", 0, level)
			if params.lowerAngle > params.upperAngle then
				validationFail(level, "bad argument #5 'options': lowerAngle must not exceed upperAngle")
			end
			params.motorEnabled = optionBoolean(options, "enableMotor", false, level)
			params.motorSpeed = optionNumber(options, "motorSpeed", 0, level)
			params.maxMotorTorque = optionNumber(options, "maxMotorTorque", 0, level)
			if params.maxMotorTorque < 0 then
				validationFail(level, "bad argument #5 'options': maxMotorTorque must be non-negative")
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			local axisX, axisY = options.axisX, options.axisY
			if (axisX == nil) ~= (axisY == nil) then
				validationFail(level, "bad argument #5 'options': axisX and axisY must be provided together")
			end
			if axisX == nil then
				axisX, axisY = 1, 0
			elseif type(axisX) ~= "number" or not isNumber(axisX) or type(axisY) ~= "number" or not isNumber(axisY) then
				validationFail(level, "bad argument #5 'options': axisX and axisY must be finite numbers")
			end
			local axisLength = math_sqrt(axisX * axisX + axisY * axisY)
			if axisLength <= 1e-12 then
				validationFail(level, "bad argument #5 'options': axis must be non-zero")
			end
			local worldAxisX, worldAxisY = axisX / axisLength, axisY / axisLength
			params.localAxisX = worldAxisX * math_cos(rot1) + worldAxisY * math_sin(rot1)
			params.localAxisY = -worldAxisX * math_sin(rot1) + worldAxisY * math_cos(rot1)
			params.referenceTranslation = (a2x - a1x) * worldAxisX + (a2y - a1y) * worldAxisY
			params.limitEnabled = optionBoolean(options, "enableLimit", false, level)
			params.lowerTranslation = optionNumber(options, "lowerTranslation", 0, level)
			params.upperTranslation = optionNumber(options, "upperTranslation", 0, level)
			if params.lowerTranslation > params.upperTranslation then
				validationFail(level, "bad argument #5 'options': lowerTranslation must not exceed upperTranslation")
			end
			params.motorEnabled = optionBoolean(options, "enableMotor", false, level)
			params.motorSpeed = optionNumber(options, "motorSpeed", 0, level)
			params.maxMotorForce = optionNumber(options, "maxMotorForce", 0, level)
			if params.maxMotorForce < 0 then
				validationFail(level, "bad argument #5 'options': maxMotorForce must be non-negative")
			end
		end
		return params
	end

	local function validateSerializedParams(worldData, record, context)
		if type(record) ~= "table" then
			validationFail(0, context .. " must be a table")
		end
		local id = record.id
		if not isInteger(id) or id < 1 then
			validationFail(0, context .. " has an invalid id")
		end
		local jointType = record.type
		if type(jointType) ~= "number" or not isInteger(jointType) or not VALID_TYPES[jointType] then
			validationFail(0, context .. " has an invalid joint type")
		end
		local bodyID1, bodyID2 = record.bodyID1, record.bodyID2
		if not isInteger(bodyID1) or bodyID1 < 0 or not isInteger(bodyID2) or bodyID2 < 0 then
			validationFail(0, context .. " has invalid body IDs")
		end
		if bodyID1 == 0 and bodyID2 == 0 then
			validationFail(0, context .. " needs at least one body endpoint")
		end
		if bodyID1 ~= 0 and bodyID1 == bodyID2 then
			validationFail(0, context .. " endpoints must be distinct")
		end
		if bodyID1 ~= 0 and not worldData.bodiesData[bodyID1] then
			validationFail(0, context .. " references unknown body " .. tostring(bodyID1))
		end
		if bodyID2 ~= 0 and not worldData.bodiesData[bodyID2] then
			validationFail(0, context .. " references unknown body " .. tostring(bodyID2))
		end
		local function num(key)
			local value = record[key]
			if type(value) ~= "number" or not isNumber(value) then
				validationFail(0, context .. " field '" .. key .. "' must be a finite number")
			end
			return value
		end
		local function bool(key, default)
			local value = record[key]
			if value == nil then
				return default
			end
			if type(value) ~= "boolean" then
				validationFail(0, context .. " field '" .. key .. "' must be a boolean")
			end
			return value
		end
		local params = {
			id = id,
			type = jointType,
			bodyID1 = bodyID1,
			bodyID2 = bodyID2,
			localAnchor1X = num("localAnchor1X"),
			localAnchor1Y = num("localAnchor1Y"),
			localAnchor2X = num("localAnchor2X"),
			localAnchor2Y = num("localAnchor2Y"),
			collideConnected = bool("collideConnected", false),
			minLength = 0,
			maxLength = 0,
			referenceAngle = num("referenceAngle"),
			limitEnabled = false,
			lowerAngle = 0,
			upperAngle = 0,
			motorEnabled = false,
			motorSpeed = 0,
			maxMotorTorque = 0,
			localAxisX = 1,
			localAxisY = 0,
			referenceTranslation = 0,
			lowerTranslation = 0,
			upperTranslation = 0,
			maxMotorForce = 0,
		}
		if jointType == JOINT_TYPE_DISTANCE then
			params.minLength = num("minLength")
			params.maxLength = num("maxLength")
			if params.minLength < 0 or params.maxLength < 0 or params.minLength > params.maxLength then
				validationFail(0, context .. " has invalid distance limits")
			end
		elseif jointType == JOINT_TYPE_REVOLUTE then
			params.limitEnabled = bool("limitEnabled", false)
			params.lowerAngle = num("lowerAngle")
			params.upperAngle = num("upperAngle")
			if params.lowerAngle > params.upperAngle then
				validationFail(0, context .. " has invalid angle limits")
			end
			params.motorEnabled = bool("motorEnabled", false)
			params.motorSpeed = num("motorSpeed")
			params.maxMotorTorque = num("maxMotorTorque")
			if params.maxMotorTorque < 0 then
				validationFail(0, context .. " has a negative maxMotorTorque")
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			params.localAxisX = num("localAxisX")
			params.localAxisY = num("localAxisY")
			local axisLength = math_sqrt(params.localAxisX * params.localAxisX + params.localAxisY * params.localAxisY)
			if axisLength <= 1e-12 then
				validationFail(0, context .. " has a zero-length axis")
			end
			params.referenceTranslation = num("referenceTranslation")
			params.limitEnabled = bool("limitEnabled", false)
			params.lowerTranslation = num("lowerTranslation")
			params.upperTranslation = num("upperTranslation")
			if params.lowerTranslation > params.upperTranslation then
				validationFail(0, context .. " has invalid translation limits")
			end
			params.motorEnabled = bool("motorEnabled", false)
			params.motorSpeed = num("motorSpeed")
			params.maxMotorForce = num("maxMotorForce")
			if params.maxMotorForce < 0 then
				validationFail(0, context .. " has a negative maxMotorForce")
			end
		end
		return params
	end

	local function exportRecord(joint, context)
		local function num(key)
			local value = joint[key]
			if type(value) ~= "number" or not isNumber(value) then
				validationFail(0, context .. " field '" .. key .. "' is not a finite number")
			end
			return value
		end
		return {
			id = joint.id,
			type = joint.type,
			bodyID1 = joint.bodyID1,
			bodyID2 = joint.bodyID2,
			collideConnected = joint.collideConnected == true,
			localAnchor1X = num("localAnchor1X"),
			localAnchor1Y = num("localAnchor1Y"),
			localAnchor2X = num("localAnchor2X"),
			localAnchor2Y = num("localAnchor2Y"),
			minLength = num("minLength"),
			maxLength = num("maxLength"),
			referenceAngle = num("referenceAngle"),
			limitEnabled = joint.limitEnabled == true,
			lowerAngle = num("lowerAngle"),
			upperAngle = num("upperAngle"),
			motorEnabled = joint.motorEnabled == true,
			motorSpeed = num("motorSpeed"),
			maxMotorTorque = num("maxMotorTorque"),
			localAxisX = num("localAxisX"),
			localAxisY = num("localAxisY"),
			referenceTranslation = num("referenceTranslation"),
			lowerTranslation = num("lowerTranslation"),
			upperTranslation = num("upperTranslation"),
			maxMotorForce = num("maxMotorForce"),
		}
	end

	jointInternal.Types = TLP2D.Joint.Type
	jointInternal.VALID_TYPES = VALID_TYPES
	jointInternal.validateCreate = validateCreate
	jointInternal.validateSerializedParams = validateSerializedParams
	jointInternal.install = installJoint
	jointInternal.remove = removeJoint
	jointInternal.updateMotorList = updateMotorList
	jointInternal.exportRecord = exportRecord
	jointInternal.wakeConnected = jointWakeConnected
	jointInternal.jointWorldAnchor = jointWorldAnchor
	jointInternal.jointInvMasses = jointInvMasses
	jointInternal.validateOptionsTable = validateOptionsTable

	physicsInternal.jointsAllowCollision = jointsAllowCollision
	physicsInternal.jointsPrepare = jointPrepare
	physicsInternal.jointsWarmStart = jointWarmStart
	physicsInternal.jointsSolveVelocity = jointsSolveVelocity
	physicsInternal.jointsSolvePosition = jointSolvePosition
	physicsInternal.removeJoint = removeJoint
end

--#endregion
