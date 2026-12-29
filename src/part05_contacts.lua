
function worldInternal.createContactRecord(worldData, lowerID, higherID)
	local lowerData = worldData.collidersData[lowerID]
	local higherData = worldData.collidersData[higherID]
	local lowerBodyID = lowerData[COLLIDER_DATA_BODY]
	local higherBodyID = higherData[COLLIDER_DATA_BODY]
	local free = worldData.freeContacts
	local count = #free
	local contact = free[count]
	if contact then
		free[count] = nil
	else
		contact = {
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
	end
	contact.colliderID1 = lowerID
	contact.colliderID2 = higherID
	contact.colliderData1 = lowerData
	contact.colliderData2 = higherData
	contact.colliderCache1 = worldData.colliderCaches[lowerID]
	contact.colliderCache2 = worldData.colliderCaches[higherID]
	contact.bodyID1 = lowerBodyID
	contact.bodyID2 = higherBodyID
	contact.bodyData1 = worldData.bodiesData[lowerBodyID]
	contact.bodyData2 = worldData.bodiesData[higherBodyID]
	contact.cache1 = worldData.bodyCaches[lowerBodyID]
	contact.cache2 = worldData.bodyCaches[higherBodyID]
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
	local row = worldData.contactCache[contact.colliderID1]
	if row and row[contact.colliderID2] == contact then
		row[contact.colliderID2] = nil
		if not next(row) then worldData.contactCache[contact.colliderID1] = nil end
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
		point.gridCellA, point.gridCellB, point.gridLocal = 0, 0, 0
	end
	-- End events own a separate pair snapshot. Do not retain a body's data
	-- or carry warm-start state to another pair. Bound the idle storage even
	-- when a large pile separates in one step.
	local free = worldData.freeContacts
	if #free < 128 then
		contact.colliderData1, contact.colliderData2 = nil, nil
		contact.colliderCache1, contact.colliderCache2 = nil, nil
		contact.bodyData1, contact.bodyData2 = nil, nil
		contact.cache1, contact.cache2 = nil, nil
		contact.contactActiveStamp = nil
		contact.seenStep = 0
		free[#free + 1] = contact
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
	-- tryPair already synchronized both transforms for the AABB test.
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
	-- Active queries are symmetric for overlapping AABBs. Keep the first
	-- encounter in traversal order, including rejected and separated pairs.
	if otherColliderCache.broadphaseOrder and otherColliderCache.broadphaseOrder < colliderCache.broadphaseOrder then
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
	-- Hash queries also return distant occupants of the same grid cells.
	local aabb1 = physicsInternal.colliderEnsureTransform(lowerData, lowerColliderCache)
	local aabb2 = physicsInternal.colliderEnsureTransform(higherData, higherColliderCache)
	if not TLP2D_Collision_checkAABB(aabb1, aabb2) then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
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
	if not physicsInternal.pairAllowed(worldData, "collider", lowerID, higherID, lowerData[COLLIDER_DATA_LAYER_MASK], higherData[COLLIDER_DATA_LAYER_MASK]) then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if record and record.seenStep == stepIndex then return end
	local manifold = worldData.scratchManifold
	-- Only allocate persistent impulses and adjacency for a real contact.
	local probe = record or worldData.contactProbe
	if not probe then
		probe = { active = false, points = { {}, {} } }
		worldData.contactProbe = probe
	end
	if worldInternal.buildManifold(probe, manifold, lowerData, lowerColliderCache, higherData, higherColliderCache) then
		if not record then
			record = worldInternal.createContactRecord(worldData, lowerID, higherID)
			record.gridContact = probe.gridContact
			record.isCircle1, record.isCircle2 = probe.isCircle1, probe.isCircle2
		end
		record.seenStep = stepIndex
		worldInternal.mergeManifold(worldData, record, manifold)
	elseif record and record.active then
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
			colliderCache.broadphaseOrder = false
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
					and not colliderCache.broadphaseOrder
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					activeCount = activeCount + 1
					colliderCache.broadphaseOrder = activeCount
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
					and not colliderCache.broadphaseOrder
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					activeCount = activeCount + 1
					colliderCache.broadphaseOrder = activeCount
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
					if otherCache and otherCache.broadphaseOrder then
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
				if (cache1 and cache1.broadphaseOrder) or (cache2 and cache2.broadphaseOrder) then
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
		for ci = 1, #colliderIDs do
			local colliderCache = worldData.colliderCaches[colliderIDs[ci]]
			local contacts = colliderCache and colliderCache.contactList
			if contacts then
				for k = 1, #contacts do
					local contact = contacts[k]
					if contact.active then
						local otherID = nil
						local otherData = nil
						if contact.bodyID1 == bodyID then
							otherID = contact.bodyID2
							otherData = contact.bodyData2
						else
							otherID = contact.bodyID1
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
	local nextAwake = 1
	while nextAwake <= #awake do
		processDynamicBody(awake[nextAwake])
		nextAwake = nextAwake + 1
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
		local root = worldInternal.findIslandRoot(worldData, bodyID)
		local rootCache = bodyCaches[root]
		if rootCache.islandCanSleep and rootCache.islandMinSleep >= timeThreshold then
			worldInternal.sleepBodyByID(worldData, bodyID, true)
		else
			i = i + 1
		end
	end
end
