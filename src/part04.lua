--#region Body, Collider and Trigger core

--- Body module: body type enum and kinematic/dynamic body state helpers.
---@class TLP2D.Body
TLP2D.Body = {}

--- Body type identifiers accepted by World.create*Body factories.
---@enum TLP2D.BodyType
TLP2D.Body.Type = {
	Static = 1,
	Kinematic = 2,
	Dynamic = 3,
}

--- Collider module: collision volumes attached to bodies in body-local space.
---@class TLP2D.Collider
TLP2D.Collider = {}
TLP2D.Collider.DefaultMaterial = materialDefault and materialDefault.id or 0

--- Trigger module: volume queries attached to bodies in body-local space.
---@class TLP2D.Trigger
TLP2D.Trigger = {}

local BODY_DATA_ID = 1
local BODY_DATA_TYPE = 2
local BODY_DATA_POSITION_X = 3
local BODY_DATA_POSITION_Y = 4
local BODY_DATA_LINEAR_VELOCITY_X = 5
local BODY_DATA_LINEAR_VELOCITY_Y = 6
local BODY_DATA_ROTATION = 7
local BODY_DATA_ANGULAR_VELOCITY = 8
local BODY_DATA_CCD = 9

local COLLIDER_DATA_ID = 1
local COLLIDER_DATA_BODY = 2
local COLLIDER_DATA_LOCAL_X = 3
local COLLIDER_DATA_LOCAL_Y = 4
local COLLIDER_DATA_LOCAL_ROTATION = 5
local COLLIDER_DATA_MATERIAL = 6
local COLLIDER_DATA_SHAPE = 7
local COLLIDER_DATA_SHAPE_DATA = 8
local COLLIDER_DATA_LAYER_MASK = 9
local COLLIDER_DATA_SERIALIZABLE = 10

local TRIGGER_DATA_BODY = 2
local TRIGGER_DATA_LOCAL_X = 3
local TRIGGER_DATA_LOCAL_Y = 4
local TRIGGER_DATA_LOCAL_ROTATION = 5
local TRIGGER_DATA_SHAPE = 6
local TRIGGER_DATA_SHAPE_DATA = 7
local TRIGGER_DATA_LAYER_MASK = 8
local TRIGGER_DATA_SERIALIZABLE = 9

local TLP2D_Body_Type_Static = TLP2D.Body.Type.Static
local TLP2D_Body_Type_Kinematic = TLP2D.Body.Type.Kinematic
local TLP2D_Body_Type_Dynamic = TLP2D.Body.Type.Dynamic

do
	local RECT_CORNER_X = { -1, 1, 1, -1 }
	local RECT_CORNER_Y = { -1, -1, 1, 1 }

	local function shapeIsValid(shape, shapeData)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			return shapeData == 0
		elseif shape == shapeType.Line then
			if type(shapeData) ~= "table" or #shapeData < 4 then return false end
			local x1, y1, x2, y2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
			if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then return false end
			local dx, dy = x2 - x1, y2 - y1
			return dx * dx + dy * dy > 0
		elseif shape == TLP2D_Shape_Type_Circle then

			return isNumber(shapeData) and shapeData > 0
		elseif shape == TLP2D_Shape_Type_Rectangle then
			return type(shapeData) == "table"
				and isNumber(shapeData[1])
				and shapeData[1] > 0
				and isNumber(shapeData[2])
				and shapeData[2] > 0
		elseif shape == TLP2D_Shape_Type_Polygon then
			return type(shapeData) == "table" and #shapeData >= 3 and collisionPolygonArea2(shapeData) ~= 0
		elseif shape == shapeType.Grid then
			if type(shapeData) ~= "table" then return false end
			local width, height = shapeData.width, shapeData.height
			local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
			if not isNumber(width) or width <= 0 or not isNumber(height) or height <= 0 then return false end
			if not isInteger(rows) or rows < 1 or not isInteger(cols) or cols < 1 then return false end
			if type(cells) ~= "table" or rows * cols > physicsInternal.MAX_GRID_CELLS then return false end
			for i = 1, rows * cols do
				if type(cells[i]) ~= "boolean" then return false end
			end
			return true
		end
		return false
	end

	local function cloneShapeData(shape, shapeData)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			return 0
		elseif shape == shapeType.Line then
			if type(shapeData) == "table" then
				return { shapeData[1], shapeData[2], shapeData[3], shapeData[4] }
			end
			return {}
		elseif shape == TLP2D_Shape_Type_Rectangle then

			if type(shapeData) == "table" then
				return { shapeData[1], shapeData[2] }
			end
			return {}
		elseif shape == TLP2D_Shape_Type_Polygon then
			if type(shapeData) == "table" then
				return shapeCloneVertices(shapeData)
			end
			return {}
		elseif shape == shapeType.Grid then
			if type(shapeData) == "table" then
				local cells = {}
				if type(shapeData.cells) == "table" then
					for i = 1, #shapeData.cells do cells[i] = shapeData.cells[i] end
				end
				return { width = shapeData.width, height = shapeData.height, rows = shapeData.rows, cols = shapeData.cols, cells = cells }
			end
			return {}
		end
		return shapeData
	end

	local function clearShapeCache(cache)
		local vertices = cache.transformedVertices
		for i = #vertices, 1, -1 do
			vertices[i] = nil
		end
		local aabb = cache.transformedAABB
		aabb[1], aabb[2], aabb[3], aabb[4] = 0, 0, 0, 0
		cache.worldX, cache.worldY = 0, 0
		cache.worldRotation = 0
		return aabb
	end

	local function transformShapeCache(cache, shape, shapeData, bodyX, bodyY, cosB, sinB, localX, localY, localRot, bodyRot)
		cache.worldRotation = (bodyRot or 0) + localRot
		local originX = bodyX + localX * cosB - localY * sinB
		local originY = bodyY + localX * sinB + localY * cosB
		cache.worldX, cache.worldY = originX, originY
		local aabb = cache.transformedAABB
		local vertices = cache.transformedVertices
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			for i = #vertices, 1, -1 do vertices[i] = nil end
			aabb[1], aabb[2], aabb[3], aabb[4] = originX, originY, originX, originY
			return aabb
		elseif shape == shapeType.Line and type(shapeData) == "table" and #shapeData >= 4 then
			local cosL, sinL = math_cos(localRot), math_sin(localRot)
			local ox1, oy1 = shapeData[1], shapeData[2]
			local ox2, oy2 = shapeData[3], shapeData[4]
			local ax = localX + ox1 * cosL - oy1 * sinL
			local ay = localY + ox1 * sinL + oy1 * cosL
			local bx = localX + ox2 * cosL - oy2 * sinL
			local by = localY + ox2 * sinL + oy2 * cosL
			local wx1 = bodyX + ax * cosB - ay * sinB
			local wy1 = bodyY + ax * sinB + ay * cosB
			local wx2 = bodyX + bx * cosB - by * sinB
			local wy2 = bodyY + bx * sinB + by * cosB
			local vertex1 = vertices[1]
			if not vertex1 then vertex1 = { 0, 0 }; vertices[1] = vertex1 end
			local vertex2 = vertices[2]
			if not vertex2 then vertex2 = { 0, 0 }; vertices[2] = vertex2 end
			vertex1[1], vertex1[2] = wx1, wy1
			vertex2[1], vertex2[2] = wx2, wy2
			for i = #vertices, 3, -1 do vertices[i] = nil end
			aabb[1] = wx1 < wx2 and wx1 or wx2
			aabb[2] = wy1 < wy2 and wy1 or wy2
			aabb[3] = wx1 > wx2 and wx1 or wx2
			aabb[4] = wy1 > wy2 and wy1 or wy2
			return aabb
		elseif shape == TLP2D_Shape_Type_Circle then

			for i = #vertices, 1, -1 do
				vertices[i] = nil
			end
			local radius = shapeData
			aabb[1], aabb[2], aabb[3], aabb[4] = originX - radius, originY - radius, originX + radius, originY + radius
			return aabb
		end
		local count = 0
		if shape == TLP2D_Shape_Type_Rectangle then
			count = 4
		elseif shape == shapeType.Grid and type(shapeData) == "table" then
			count = 4
		elseif shape == TLP2D_Shape_Type_Polygon and type(shapeData) == "table" then
			count = #shapeData
		end
		if count == 0 then
			return clearShapeCache(cache)
		end
		local existing = #vertices
		local cosL, sinL = math_cos(localRot), math_sin(localRot)
		local halfWidth, halfHeight = 0, 0
		if shape == TLP2D_Shape_Type_Rectangle then
			halfWidth, halfHeight = shapeData[1] * 0.5, shapeData[2] * 0.5
		elseif shape == shapeType.Grid then
			halfWidth, halfHeight = shapeData.width * 0.5, shapeData.height * 0.5
		end
		local minX, minY = math_huge, math_huge
		local maxX, maxY = -math_huge, -math_huge
		for i = 1, count do
			local vx, vy
			if shape == TLP2D_Shape_Type_Rectangle or shape == shapeType.Grid then
				vx, vy = RECT_CORNER_X[i] * halfWidth, RECT_CORNER_Y[i] * halfHeight
			else
				local source = shapeData[i]
				vx, vy = source[1], source[2]
			end
			local offsetX = localX + vx * cosL - vy * sinL
			local offsetY = localY + vx * sinL + vy * cosL
			local worldX = bodyX + offsetX * cosB - offsetY * sinB
			local worldY = bodyY + offsetX * sinB + offsetY * cosB
			local vertex = vertices[i]
			if not vertex then
				vertex = { 0, 0 }
				vertices[i] = vertex
			end
			vertex[1], vertex[2] = worldX, worldY
			if worldX < minX then minX = worldX end
			if worldX > maxX then maxX = worldX end
			if worldY < minY then minY = worldY end
			if worldY > maxY then maxY = worldY end
		end
		for i = existing, count + 1, -1 do
			vertices[i] = nil
		end
		aabb[1], aabb[2], aabb[3], aabb[4] = minX, minY, maxX, maxY
		return aabb
	end

	local function createShapeCache(worldData)
		return {
			worldData = worldData,
			needUpdateTransform = true,
			transformedVertices = {},
			transformedAABB = { 0, 0, 0, 0 },
			worldX = 0,
			worldY = 0,
			worldRotation = 0,
			spatialHashMapElementID = nil,
			treeElementID = nil,
			broadphasePlacement = 0,
			spatialHashDirty = false,
			dirtyQueued = false,
			broadphaseOrder = false,
			broadphaseStaticHits = {},
			contactList = {},
		}
	end

	local function createBody(bodyID, bodyType, worldData)
		local bodyData = {
			[1] = bodyID,
			[2] = bodyType,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = 0,
			[7] = 0,
			[8] = 0,
			[9] = false,
		}
		local bodyCache = {
			worldData = worldData,
			needUpdateMass = true,
			mass = 0,
			invMass = 0,
			needUpdateAngularMass = true,
			angularMass = 0,
			invAngularMass = 0,
			linearDrag = 0,
			angularDrag = 0,
			awake = true,
			sleepTime = 0,
			islandParent = bodyID,
			islandRank = 1,
			islandAwake = true,
			islandCanSleep = true,
			islandMinSleep = 0,
			sleepBlocked = false,
			boundaryMinX = false,
			boundaryMaxX = false,
			boundaryMinY = false,
			boundaryMaxY = false,
			positionCorrectionMagnitude = 0,
			colliderIDs = {},
			triggerIDs = {},
			jointIDs = {},
			forceX = 0,
			forceY = 0,
			torque = 0,
			broadphaseActive = false,
			spatialHashDirty = false,
		}
		return bodyData, bodyCache
	end

	local function createCollider(colliderID, materialID, worldData)
		local colliderData = {
			[1] = colliderID,
			[2] = 0,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = materialID,
			[7] = TLP2D_Shape_Type_None,
			[8] = 0,
			[9] = 4294967295,
			[10] = true,
		}
		return colliderData, createShapeCache(worldData)
	end

	local function createTrigger(triggerID, worldData)
		local triggerData = {
			[1] = triggerID,
			[2] = 0,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = TLP2D_Shape_Type_None,
			[7] = 0,
			[8] = 4294967295,
			[9] = true,
		}
		return triggerData, createShapeCache(worldData)
	end

	local function markShapeCacheDirty(cache, worldData, colliderID)
		cache.needUpdateTransform = true
		cache.spatialHashDirty = true
		if colliderID and worldData and not cache.dirtyQueued then
			cache.dirtyQueued = true
			local list = worldData.dirtyColliderIDs
			if not list then
				list = {}
				worldData.dirtyColliderIDs = list
			end
			list[#list + 1] = colliderID
		end
	end

	local function markBodyChildrenDirty(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return
		end
		local colliderIDs = bodyCache.colliderIDs
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local cache = colliderCaches[colliderID]
			if cache then
				markShapeCacheDirty(cache, worldData, colliderID)
			end
		end
		local triggerIDs = bodyCache.triggerIDs
		local triggerCaches = worldData.triggerCaches
		for i = 1, #triggerIDs do
			local cache = triggerCaches[triggerIDs[i]]
			if cache then
				markShapeCacheDirty(cache)
			end
		end
	end

	local function colliderEnsureTransform(colliderData, colliderCache, bodyOverride)
		if not colliderCache.needUpdateTransform then
			return colliderCache.transformedAABB
		end
		colliderCache.needUpdateTransform = false
		local worldData = colliderCache.worldData
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		local bodyData = bodyOverride or (worldData and bodyID ~= 0 and worldData.bodiesData[bodyID] or nil)
		if not bodyData then
			return clearShapeCache(colliderCache)
		end
		local bodyRot = bodyData[BODY_DATA_ROTATION]
		return transformShapeCache(
			colliderCache,
			colliderData[COLLIDER_DATA_SHAPE],
			colliderData[COLLIDER_DATA_SHAPE_DATA],
			bodyData[BODY_DATA_POSITION_X],
			bodyData[BODY_DATA_POSITION_Y],
			math_cos(bodyRot),
			math_sin(bodyRot),
			colliderData[COLLIDER_DATA_LOCAL_X],
			colliderData[COLLIDER_DATA_LOCAL_Y],
			colliderData[COLLIDER_DATA_LOCAL_ROTATION],
			bodyRot
		)
	end

	local function triggerEnsureTransform(triggerData, triggerCache)
		if not triggerCache.needUpdateTransform then
			return triggerCache.transformedAABB
		end
		triggerCache.needUpdateTransform = false
		local worldData = triggerCache.worldData
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		local bodyData = worldData and bodyID ~= 0 and worldData.bodiesData[bodyID] or nil
		if not bodyData then
			return clearShapeCache(triggerCache)
		end
		local bodyRot = bodyData[BODY_DATA_ROTATION]
		return transformShapeCache(
			triggerCache,
			triggerData[TRIGGER_DATA_SHAPE],
			triggerData[TRIGGER_DATA_SHAPE_DATA],
			bodyData[BODY_DATA_POSITION_X],
			bodyData[BODY_DATA_POSITION_Y],
			math_cos(bodyRot),
			math_sin(bodyRot),
			triggerData[TRIGGER_DATA_LOCAL_X],
			triggerData[TRIGGER_DATA_LOCAL_Y],
			triggerData[TRIGGER_DATA_LOCAL_ROTATION],
			bodyRot
		)
	end

	local function colliderIsAttachedShaped(colliderData, colliderCache)
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		if bodyID == 0 then
			return false
		end
		local worldData = colliderCache.worldData
		if not worldData or not worldData.bodiesData[bodyID] then
			return false
		end
		return shapeIsValid(colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA])
	end

	local function triggerIsAttachedShaped(triggerData, triggerCache)
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		if bodyID == 0 then
			return false
		end
		local worldData = triggerCache.worldData
		if not worldData or not worldData.bodiesData[bodyID] then
			return false
		end
		return shapeIsValid(triggerData[TRIGGER_DATA_SHAPE], triggerData[TRIGGER_DATA_SHAPE_DATA])
	end

	local function bodyHasShapedCollider(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return false
		end
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and colliderIsAttachedShaped(colliderData, colliderCache) then
				return true
			end
		end
		return false
	end

	local function bodyUnionAABB(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return 0, 0, 0, 0
		end
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		local minX, minY = math_huge, math_huge
		local maxX, maxY = -math_huge, -math_huge
		local found = false
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and colliderIsAttachedShaped(colliderData, colliderCache) then
				local aabb = colliderEnsureTransform(colliderData, colliderCache)
				if aabb[1] < minX then minX = aabb[1] end
				if aabb[2] < minY then minY = aabb[2] end
				if aabb[3] > maxX then maxX = aabb[3] end
				if aabb[4] > maxY then maxY = aabb[4] end
				found = true
			end
		end
		if not found then
			return 0, 0, 0, 0
		end
		return minX, minY, maxX, maxY
	end

	local function bodyComputeMassProperties(bodyData, bodyCache)
		bodyCache.mass, bodyCache.invMass = 0, 0
		bodyCache.angularMass, bodyCache.invAngularMass = 0, 0
		bodyCache.linearDrag, bodyCache.angularDrag = 0, 0
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			bodyCache.needUpdateMass = false
			bodyCache.needUpdateAngularMass = false
			return
		end
		local worldData = bodyCache.worldData
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		local totalMass, totalInertia = 0, 0
		local linearDragSum, angularDragSum, totalArea = 0, 0, 0
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache then
				local shape = colliderData[COLLIDER_DATA_SHAPE]
				local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
				if shape ~= TLP2D_Shape_Type_None and shapeIsValid(shape, shapeData) then
					local material = materials[colliderData[COLLIDER_DATA_MATERIAL]]
					if not material then
						error(
							string_format(
								"dynamic body %s collider %s has no material; assign one with World.setColliderMaterial before using its mass",
								tostring(bodyData[BODY_DATA_ID]),
								tostring(colliderData[COLLIDER_DATA_ID])
							),
							0
						)
					end
					local density = material.density
					local localX = colliderData[COLLIDER_DATA_LOCAL_X]
					local localY = colliderData[COLLIDER_DATA_LOCAL_Y]
					local area, mass, inertia
					local shapeType = TLP2D.Shape.Type
					if shape == shapeType.Point then
						area = 1
						mass = density
						inertia = mass * (localX * localX + localY * localY)
					elseif shape == shapeType.Line then
						local dx, dy = shapeData[3] - shapeData[1], shapeData[4] - shapeData[2]
						local length = math_sqrt(dx * dx + dy * dy)
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local midX, midY = (shapeData[1] + shapeData[3]) * 0.5, (shapeData[2] + shapeData[4]) * 0.5
						local cx = localX + midX * cosL - midY * sinL
						local cy = localY + midX * sinL + midY * cosL
						area = length
						mass = density * length
						inertia = mass * (length * length / 12 + cx * cx + cy * cy)
					elseif shape == TLP2D_Shape_Type_Circle then

						local radius = shapeData
						area = math_pi * radius * radius
						mass = density * area
						inertia = 0.5 * mass * radius * radius + mass * (localX * localX + localY * localY)
					elseif shape == TLP2D_Shape_Type_Rectangle then
						local width, height = shapeData[1], shapeData[2]
						area = width * height
						mass = density * area
						inertia = mass * (width * width + height * height) / 12 + mass * (localX * localX + localY * localY)
					elseif shape == shapeType.Grid then
						local width, height = shapeData.width, shapeData.height
						local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
						local cellW, cellH = width / cols, height / rows
						local cellArea = cellW * cellH
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local halfW, halfH = width * 0.5, height * 0.5
						local solidMass, solidInertia, solidCount = 0, 0, 0
						local cellMass = density * cellArea
						local cellInertia = cellMass * (cellW * cellW + cellH * cellH) / 12
						for row = 0, rows - 1 do
							local cy0 = halfH - (row + 0.5) * cellH
							for col = 0, cols - 1 do
								if cells[row * cols + col + 1] then
									local cx0 = -halfW + (col + 0.5) * cellW
									local cx = localX + cx0 * cosL - cy0 * sinL
									local cy = localY + cx0 * sinL + cy0 * cosL
									solidMass = solidMass + cellMass
									solidInertia = solidInertia + cellInertia + cellMass * (cx * cx + cy * cy)
									solidCount = solidCount + 1
								end
							end
						end
						area = solidCount * cellArea
						mass = solidMass
						inertia = solidInertia
					else
						local count = #shapeData
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local xs, ys = {}, {}
						for v = 1, count do
							local vertex = shapeData[v]
							local vx, vy = vertex[1], vertex[2]
							xs[v] = localX + vx * cosL - vy * sinL
							ys[v] = localY + vx * sinL + vy * cosL
						end
						local area2, inertiaSum = 0, 0
						for v = 1, count do
							local nextV = v == count and 1 or v + 1
							local xi, yi = xs[v], ys[v]
							local xj, yj = xs[nextV], ys[nextV]
							local cross = xi * yj - xj * yi
							area2 = area2 + cross
							inertiaSum = inertiaSum
								+ cross
									* (
										xi * xi + xi * xj + xj * xj
										+ yi * yi + yi * yj + yj * yj
									)
						end
						area = math_abs(area2) * 0.5
						mass = density * area
						inertia = density * math_abs(inertiaSum) / 12
					end
					totalMass = totalMass + mass
					totalInertia = totalInertia + inertia
					totalArea = totalArea + area
					linearDragSum = linearDragSum + area * material.linearDrag
					angularDragSum = angularDragSum + area * material.angularDrag
				end
			end
		end
		if totalArea > 0 then
			bodyCache.linearDrag = linearDragSum / totalArea
			bodyCache.angularDrag = angularDragSum / totalArea
		end
		if totalMass > 0 then
			bodyCache.mass = totalMass
			bodyCache.invMass = 1 / totalMass
			bodyCache.angularMass = totalInertia
			if totalInertia > 0 then
				bodyCache.invAngularMass = 1 / totalInertia
			end
		end
		-- Clear the dirty flags only after a complete, error-free refresh so a
		-- missing material never leaves an uninitialised cache marked clean.
		bodyCache.needUpdateMass = false
		bodyCache.needUpdateAngularMass = false
		bodyCache.massRevision = physicsInternal.materialsRevision
	end

	local function bodyGetMass(bodyData, bodyCache)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return 0, 0
		end
		if bodyCache.needUpdateMass or bodyCache.needUpdateAngularMass or bodyCache.massRevision ~= physicsInternal.materialsRevision then
			bodyComputeMassProperties(bodyData, bodyCache)
		end
		return bodyCache.mass, bodyCache.invMass
	end

	local function bodyGetAngularMass(bodyData, bodyCache)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return 0, 0
		end
		if bodyCache.needUpdateMass or bodyCache.needUpdateAngularMass or bodyCache.massRevision ~= physicsInternal.materialsRevision then
			bodyComputeMassProperties(bodyData, bodyCache)
		end
		return bodyCache.angularMass, bodyCache.invAngularMass
	end

	local function bodyUpdate(bodyData, bodyCache, deltaTime)
		local bodyType = bodyData[BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Static then
			return
		end
		if bodyType == TLP2D_Body_Type_Dynamic then
			if bodyCache.needUpdateMass or bodyCache.needUpdateAngularMass or bodyCache.massRevision ~= physicsInternal.materialsRevision then
				bodyComputeMassProperties(bodyData, bodyCache)
			end
			local linearDrag = bodyCache.linearDrag
			if linearDrag ~= 0 then
				local factor = math_exp(-linearDrag * deltaTime)
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] * factor
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] * factor
			end
			local angularDrag = bodyCache.angularDrag
			if angularDrag ~= 0 then
				bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] * math_exp(-angularDrag * deltaTime)
			end
		end
		local velocityX = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local velocityY = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		local moved = false
		if velocityX ~= 0 or velocityY ~= 0 then
			bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + velocityX * deltaTime
			bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + velocityY * deltaTime
			moved = true
		end
		if angularVelocity ~= 0 then
			bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + angularVelocity * deltaTime
			moved = true
		end
		if moved then
			markBodyChildrenDirty(bodyCache)
		end
	end

	local function bodyApplyForces(bodyData, bodyCache, deltaTime)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local forceX, forceY, torque = bodyCache.forceX, bodyCache.forceY, bodyCache.torque
		if forceX ~= 0 or forceY ~= 0 or torque ~= 0 then
			local _, invMass = bodyGetMass(bodyData, bodyCache)
			local _, invAngularMass = bodyGetAngularMass(bodyData, bodyCache)
			if invMass ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + forceX * invMass * deltaTime
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + forceY * invMass * deltaTime
			end
			if invAngularMass ~= 0 and torque ~= 0 then
				bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + torque * invAngularMass * deltaTime
			end
		end
	end

	local function contactMaterial(colliderData)
		local material = materials[colliderData[COLLIDER_DATA_MATERIAL]]
		if not material then
			error(
				string_format(
					"cannot simulate: collider %s has no registered material",
					tostring(colliderData[COLLIDER_DATA_ID])
				),
				0
			)
		end
		return material
	end

	local function contactGetCombinedFrictions(contact)
		local material1 = contactMaterial(contact.colliderData1)
		local material2 = contactMaterial(contact.colliderData2)
		local combine = material1.frictionCombine
		if material2.frictionCombine > combine then
			combine = material2.frictionCombine
		end
		if combine == TLP2D_Material_FrictionCombine_Average then
			return (material1.staticFriction + material2.staticFriction) * 0.5, (material1.dynamicFriction + material2.dynamicFriction) * 0.5
		elseif combine == TLP2D_Material_FrictionCombine_Minimum then
			return math_min(material1.staticFriction, material2.staticFriction), math_min(material1.dynamicFriction, material2.dynamicFriction)
		elseif combine == TLP2D_Material_FrictionCombine_Maximum then
			return math_max(material1.staticFriction, material2.staticFriction), math_max(material1.dynamicFriction, material2.dynamicFriction)
		elseif combine == TLP2D_Material_FrictionCombine_Multiply then
			return material1.staticFriction * material2.staticFriction, material1.dynamicFriction * material2.dynamicFriction
		end
		return 0, 0
	end

	local function contactGetCombinedRestitution(contact)
		local material1 = contactMaterial(contact.colliderData1)
		local material2 = contactMaterial(contact.colliderData2)
		return math_max(material1.restitution, material2.restitution)
	end

	--- Prepare every active contact for one physics step: combined material
	--- properties, inverse masses, constraint effective masses, anchor points and
	--- the restitution target velocity. Velocity bias is computed once per contact
	--- point from the pre-solve relative velocity, and restitution is applied only
	--- when a contact is new or re-activated after separation.
	local function prepareContacts(worldData)
		local contacts = worldData.activeContactRecords or worldData.contacts
		local solveContacts = worldData.solveContactRecords
		if not solveContacts then
			solveContacts = {}
			worldData.solveContactRecords = solveContacts
		end
		local writeCount = 0
		local stepIndex = worldData.stepIndex
		local restitutionThreshold = worldData.restitutionThreshold
		for c = 1, #contacts do
			local contact = contacts[c]
			if contact.active then
				local bodyData1 = contact.bodyData1
				local bodyData2 = contact.bodyData2
				local cache1 = contact.cache1
				local cache2 = contact.cache2
				local solve = (bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1.awake)
					or (bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2.awake)
				contact.solve = solve
				if solve then
					writeCount = writeCount + 1
					solveContacts[writeCount] = contact
					local isNewContact = contact.lastSolvedStep ~= stepIndex - 1
					if isNewContact then
						for i = 1, contact.pointCount do
							local point = contact.points[i]
							point.normalImpulse = 0
							point.tangentImpulse = 0
						end
					end
					local _, invMass1 = bodyGetMass(bodyData1, cache1)
					local _, invMass2 = bodyGetMass(bodyData2, cache2)
					local _, invAngularMass1 = bodyGetAngularMass(bodyData1, cache1)
					local _, invAngularMass2 = bodyGetAngularMass(bodyData2, cache2)
					contact.invMass1 = invMass1
					contact.invMass2 = invMass2
					contact.invAngularMass1 = invAngularMass1
					contact.invAngularMass2 = invAngularMass2
					local staticFriction, dynamicFriction = contactGetCombinedFrictions(contact)
					contact.staticFriction = staticFriction
					contact.dynamicFriction = dynamicFriction
					local restitution = contactGetCombinedRestitution(contact)
					contact.restitution = restitution
					local normalX, normalY = contact.normalX, contact.normalY
					local tangentX, tangentY = -normalY, normalX
					contact.tangentX, contact.tangentY = tangentX, tangentY
					local pos1X, pos1Y = bodyData1[BODY_DATA_POSITION_X], bodyData1[BODY_DATA_POSITION_Y]
					local pos2X, pos2Y = bodyData2[BODY_DATA_POSITION_X], bodyData2[BODY_DATA_POSITION_Y]
					local rot1 = bodyData1[BODY_DATA_ROTATION]
					local rot2 = bodyData2[BODY_DATA_ROTATION]
					local cos1, sin1 = 1, 0
					local cos2, sin2 = 1, 0
					if not contact.isCircle1 then
						cos1, sin1 = math_cos(rot1), math_sin(rot1)
					end
					if not contact.isCircle2 then
						cos2, sin2 = math_cos(rot2), math_sin(rot2)
					end
					local lv1X, lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_X], bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
					local lv2X, lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_X], bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
					local av1, av2 = bodyData1[BODY_DATA_ANGULAR_VELOCITY], bodyData2[BODY_DATA_ANGULAR_VELOCITY]
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local rx1 = point.x - pos1X
						local ry1 = point.y - pos1Y
						local rx2 = point.x - pos2X
						local ry2 = point.y - pos2Y
						point.rx1, point.ry1, point.rx2, point.ry2 = rx1, ry1, rx2, ry2
						local rn1 = rx1 * normalY - ry1 * normalX
						local rn2 = rx2 * normalY - ry2 * normalX
						local normalDenominator = invMass1 + invMass2
							+ rn1 * rn1 * invAngularMass1
							+ rn2 * rn2 * invAngularMass2
						if normalDenominator > 0 then
							point.normalMass = 1 / normalDenominator
						else
							point.normalMass = 0
						end
						local rt1 = rx1 * tangentY - ry1 * tangentX
						local rt2 = rx2 * tangentY - ry2 * tangentX
						local tangentDenominator = invMass1 + invMass2
							+ rt1 * rt1 * invAngularMass1
							+ rt2 * rt2 * invAngularMass2
						if tangentDenominator > 0 then
							point.tangentMass = 1 / tangentDenominator
						else
							point.tangentMass = 0
						end
						local rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
						local rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
						local normalVelocity = rvX * normalX + rvY * normalY
						if isNewContact and -normalVelocity > restitutionThreshold then
							point.velocityBias = -restitution * normalVelocity
						else
							point.velocityBias = 0
						end
						if contact.isCircle1 then
							point.anchor1X, point.anchor1Y = rx1, ry1
						else
							point.anchor1X = rx1 * cos1 + ry1 * sin1
							point.anchor1Y = -rx1 * sin1 + ry1 * cos1
						end
						if contact.isCircle2 then
							point.anchor2X, point.anchor2Y = rx2, ry2
						else
							point.anchor2X = rx2 * cos2 + ry2 * sin2
							point.anchor2Y = -rx2 * sin2 + ry2 * cos2
						end
					end
					contact.lastSolvedStep = stepIndex
				end
			end
		end
		for i = #solveContacts, writeCount + 1, -1 do
			solveContacts[i] = nil
		end
	end

	local function warmStartContacts(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		for c = 1, #contacts do
			local contact = contacts[c]
			if contact.solve then
				local bodyData1 = contact.bodyData1
				local bodyData2 = contact.bodyData2
				local invMass1, invMass2 = contact.invMass1, contact.invMass2
				local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
				local normalX, normalY = contact.normalX, contact.normalY
				local tangentX, tangentY = contact.tangentX, contact.tangentY
				for i = 1, contact.pointCount do
					local point = contact.points[i]
					local normalImpulse, tangentImpulse = point.normalImpulse, point.tangentImpulse
					if normalImpulse ~= 0 or tangentImpulse ~= 0 then
						local impulseX = normalX * normalImpulse + tangentX * tangentImpulse
						local impulseY = normalY * normalImpulse + tangentY * tangentImpulse
						if invMass1 ~= 0 then
							bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
							bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
						end
						if invAngularMass1 ~= 0 then
							bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
								- (point.rx1 * impulseY - point.ry1 * impulseX) * invAngularMass1
						end
						if invMass2 ~= 0 then
							bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
							bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
						end
						if invAngularMass2 ~= 0 then
							bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
								+ (point.rx2 * impulseY - point.ry2 * impulseX) * invAngularMass2
						end
					end
				end
			end
		end
	end

	local function solveVelocityIterations(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		local solverIterations = worldData.iterations
		local boundaryBodyIDs = worldData.boundaryBodyIDs
		local boundaryBodyCount = boundaryBodyIDs and #boundaryBodyIDs or 0
		local solveJointCount = worldData.solveJointCount or 0
		if #contacts == 0 and boundaryBodyCount == 0 and solveJointCount == 0 then
			return
		end
		for _ = 1, solverIterations do
			for c = 1, #contacts do
				local contact = contacts[c]
				if contact.solve then
					local bodyData1 = contact.bodyData1
					local bodyData2 = contact.bodyData2
					local invMass1, invMass2 = contact.invMass1, contact.invMass2
					local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
					local normalX, normalY = contact.normalX, contact.normalY
					local tangentX, tangentY = contact.tangentX, contact.tangentY
					local staticFriction, dynamicFriction = contact.staticFriction, contact.dynamicFriction
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local pointNormalMass = point.normalMass
						if pointNormalMass > 0 then
							local rx1, ry1 = point.rx1, point.ry1
							local rx2, ry2 = point.rx2, point.ry2
							local lv1X = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
							local lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
							local lv2X = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
							local lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
							local av1 = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
							local av2 = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
							local rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
							local rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
							local normalVelocity = rvX * normalX + rvY * normalY
							local lambda = -(normalVelocity - point.velocityBias) * pointNormalMass
							local newImpulse = point.normalImpulse + lambda
							if newImpulse < 0 then
								newImpulse = 0
							end
							lambda = newImpulse - point.normalImpulse
							if lambda ~= 0 then
								point.normalImpulse = newImpulse
								local impulseX = normalX * lambda
								local impulseY = normalY * lambda
								if invMass1 ~= 0 then
									bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
									bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
								end
								if invAngularMass1 ~= 0 then
									bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
										- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
								end
								if invMass2 ~= 0 then
									bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
									bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
								end
								if invAngularMass2 ~= 0 then
									bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
										+ (rx2 * impulseY - ry2 * impulseX) * invAngularMass2
								end
							end
							-- A zero normal impulse also clamps friction to zero. Undo any
							-- tangent impulse already applied by warm starting or an earlier iteration.
							if point.tangentMass > 0 and (point.normalImpulse > 0 or point.tangentImpulse ~= 0) then
								lv1X = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
								lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
								lv2X = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
								lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
								av1 = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
								av2 = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
								rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
								rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
								local tangentVelocity = rvX * tangentX + rvY * tangentY
								local tangentLambda = -tangentVelocity * point.tangentMass
								local oldTangentImpulse = point.tangentImpulse
								local newTangentImpulse = oldTangentImpulse + tangentLambda
								local maxStatic = staticFriction * point.normalImpulse
								if newTangentImpulse > maxStatic or newTangentImpulse < -maxStatic then
									local maxDynamic = dynamicFriction * point.normalImpulse
									if maxDynamic > maxStatic then
										maxDynamic = maxStatic
									end
									if newTangentImpulse > maxDynamic then
										newTangentImpulse = maxDynamic
									elseif newTangentImpulse < -maxDynamic then
										newTangentImpulse = -maxDynamic
									end
								end
								tangentLambda = newTangentImpulse - oldTangentImpulse
								if tangentLambda ~= 0 then
									point.tangentImpulse = newTangentImpulse
									local impulseX = tangentX * tangentLambda
									local impulseY = tangentY * tangentLambda
									if invMass1 ~= 0 then
										bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
										bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
									end
									if invAngularMass1 ~= 0 then
										bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
											- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
									end
									if invMass2 ~= 0 then
										bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
										bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
									end
									if invAngularMass2 ~= 0 then
										bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
											+ (rx2 * impulseY - ry2 * impulseX) * invAngularMass2
									end
								end
							end
						end
					end
				end
			end
			if solveJointCount > 0 and physicsInternal.jointsSolveVelocity then
				physicsInternal.jointsSolveVelocity(worldData)
			end
			for b = 1, boundaryBodyCount do
				local bodyID = boundaryBodyIDs[b]
				local cache = worldData.bodyCaches[bodyID]
				if cache and (cache.boundaryMinX or cache.boundaryMaxX or cache.boundaryMinY or cache.boundaryMaxY) then
					local bodyData = worldData.bodiesData[bodyID]
					if cache.boundaryMinX and cache.boundaryMaxX then
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
					elseif cache.boundaryMinX then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_X] < 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
						end
					elseif cache.boundaryMaxX then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_X] > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
						end
					end
					if cache.boundaryMinY and cache.boundaryMaxY then
						bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
					elseif cache.boundaryMinY then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_Y] < 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
						end
					elseif cache.boundaryMaxY then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_Y] > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
						end
					end
				end
			end
		end
	end

	local function solvePositionIterations(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		local positionIterations = worldData.positionIterations
		local correction = worldData.positionCorrection
		local slop = worldData.penetrationSlop
		local solveJointCount = worldData.solveJointCount or 0
		if #contacts == 0 and solveJointCount == 0 then
			return
		end
		for _ = 1, positionIterations do
			for c = 1, #contacts do
				local contact = contacts[c]
				if contact.solve then
					local bodyData1 = contact.bodyData1
					local bodyData2 = contact.bodyData2
					local cache1, cache2 = contact.cache1, contact.cache2
					local invMass1, invMass2 = contact.invMass1, contact.invMass2
					local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
					local normalX, normalY = contact.normalX, contact.normalY
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local pos1X = bodyData1[BODY_DATA_POSITION_X]
						local pos1Y = bodyData1[BODY_DATA_POSITION_Y]
						local pos2X = bodyData2[BODY_DATA_POSITION_X]
						local pos2Y = bodyData2[BODY_DATA_POSITION_Y]
						local rot1 = bodyData1[BODY_DATA_ROTATION]
						local rot2 = bodyData2[BODY_DATA_ROTATION]
						local p1X, p1Y, p2X, p2Y
						if contact.isCircle1 then
							p1X = pos1X + point.anchor1X
							p1Y = pos1Y + point.anchor1Y
						else
							local cos1, sin1 = math_cos(rot1), math_sin(rot1)
							p1X = pos1X + point.anchor1X * cos1 - point.anchor1Y * sin1
							p1Y = pos1Y + point.anchor1X * sin1 + point.anchor1Y * cos1
						end
						if contact.isCircle2 then
							p2X = pos2X + point.anchor2X
							p2Y = pos2Y + point.anchor2Y
						else
							local cos2, sin2 = math_cos(rot2), math_sin(rot2)
							p2X = pos2X + point.anchor2X * cos2 - point.anchor2Y * sin2
							p2Y = pos2Y + point.anchor2X * sin2 + point.anchor2Y * cos2
						end
						local depth = point.depth - ((p2X - p1X) * normalX + (p2Y - p1Y) * normalY)
						if depth > slop then
							local r1X, r1Y = p1X - pos1X, p1Y - pos1Y
							local r2X, r2Y = p2X - pos2X, p2Y - pos2Y
							local rn1 = r1X * normalY - r1Y * normalX
							local rn2 = r2X * normalY - r2Y * normalX
							local denominator = invMass1 + invMass2
								+ rn1 * rn1 * invAngularMass1
								+ rn2 * rn2 * invAngularMass2
							if denominator > 0 then
								local lambda = (depth - slop) * correction / denominator
								local move1X, move1Y = normalX * lambda * invMass1, normalY * lambda * invMass1
								local move2X, move2Y = normalX * lambda * invMass2, normalY * lambda * invMass2
								local moveRot1 = rn1 * lambda * invAngularMass1
								local moveRot2 = rn2 * lambda * invAngularMass2
								if invMass1 ~= 0 then
									bodyData1[BODY_DATA_POSITION_X] = pos1X - move1X
									bodyData1[BODY_DATA_POSITION_Y] = pos1Y - move1Y
									cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude + math_abs(move1X) + math_abs(move1Y)
								end
								if invAngularMass1 ~= 0 then
									bodyData1[BODY_DATA_ROTATION] = rot1 - moveRot1
									cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude + math_abs(moveRot1)
								end
								if invMass2 ~= 0 then
									bodyData2[BODY_DATA_POSITION_X] = pos2X + move2X
									bodyData2[BODY_DATA_POSITION_Y] = pos2Y + move2Y
									cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude + math_abs(move2X) + math_abs(move2Y)
								end
								if invAngularMass2 ~= 0 then
									bodyData2[BODY_DATA_ROTATION] = rot2 + moveRot2
									cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude + math_abs(moveRot2)
								end
								if invMass1 ~= 0 or invAngularMass1 ~= 0 then
									markBodyChildrenDirty(cache1)
								end
								if invMass2 ~= 0 or invAngularMass2 ~= 0 then
									markBodyChildrenDirty(cache2)
								end
							end
						end
					end
				end
			end
			if solveJointCount > 0 and physicsInternal.jointsSolvePosition then
				physicsInternal.jointsSolvePosition(worldData)
			end
		end
	end

	physicsInternal.cloneShapeData = cloneShapeData
	physicsInternal.createBody = createBody
	physicsInternal.createCollider = createCollider
	physicsInternal.createTrigger = createTrigger
	physicsInternal.markBodyChildrenDirty = markBodyChildrenDirty
	physicsInternal.createShapeCache = createShapeCache
	physicsInternal.colliderEnsureTransform = colliderEnsureTransform
	physicsInternal.triggerEnsureTransform = triggerEnsureTransform
	physicsInternal.colliderIsAttachedShaped = colliderIsAttachedShaped
	physicsInternal.triggerIsAttachedShaped = triggerIsAttachedShaped
	physicsInternal.bodyHasShapedCollider = bodyHasShapedCollider
	physicsInternal.bodyUnionAABB = bodyUnionAABB
	physicsInternal.bodyGetMass = bodyGetMass
	physicsInternal.bodyGetAngularMass = bodyGetAngularMass
	physicsInternal.bodyUpdate = bodyUpdate
	physicsInternal.bodyApplyForces = bodyApplyForces
	physicsInternal.prepareContacts = prepareContacts
	physicsInternal.warmStartContacts = warmStartContacts
	physicsInternal.solveVelocityIterations = solveVelocityIterations
	physicsInternal.solvePositionIterations = solvePositionIterations
end

--#endregion
