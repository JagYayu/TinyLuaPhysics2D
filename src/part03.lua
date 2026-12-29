--#region Collision

--- Low-level collision detection and contact query helpers. All polygon
--- vertices are in world space and all contact results are freshly allocated.
TLP2D.Collision = {}

local TLP2D_Vector_findClosestPointToSegment = TLP2D.Vector.findClosestPointToSegment

local function collisionPolygonArea2(vertices)
	local count = #vertices
	local area2 = 0
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local cross = vertex1[1] * vertex2[2] - vertex1[2] * vertex2[1]
		area2 = area2 + cross
	end
	return area2
end

local function collisionPolygonIsUsable(vertices)
	if type(vertices) ~= "table" then
		return false
	end
	local count = #vertices
	if count < 3 then
		return false
	end
	for i = 1, count do
		local vertex = vertices[i]
		if type(vertex) ~= "table" or not isNumber(vertex[1]) or not isNumber(vertex[2]) then
			return false
		end
	end
	local area2 = collisionPolygonArea2(vertices)
	return isNumber(area2) and math_abs(area2) > epsilon
end

local function collisionPolygonCenter(vertices)
	local count = #vertices
	local x, y = 0, 0
	for i = 1, count do
		local vertex = vertices[i]
		x = x + vertex[1]
		y = y + vertex[2]
	end
	return x / count, y / count
end

local function collisionProjectPolygon(vertices, axisX, axisY)
	local minValue = math_huge
	local maxValue = -math_huge
	for i = 1, #vertices do
		local vertex = vertices[i]
		local projection = vertex[1] * axisX + vertex[2] * axisY
		if projection < minValue then
			minValue = projection
		end
		if projection > maxValue then
			maxValue = projection
		end
	end
	return minValue, maxValue
end

local function collisionPolygonSAT(vertices1, vertices2, preferredX, preferredY)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return false, 0, 0, 0
	end
	local bestDepth = math_huge
	local bestAxisX, bestAxisY = 0, 0

	local center1X, center1Y = collisionPolygonCenter(vertices1)
	local center2X, center2Y = collisionPolygonCenter(vertices2)
	local centerDX, centerDY = center2X - center1X, center2Y - center1Y
	local hasPreferredDirection = false
	if centerDX * centerDX + centerDY * centerDY <= epsilon and isNumber(preferredX) and isNumber(preferredY) then
		local preferredLengthSq = preferredX * preferredX + preferredY * preferredY
		if preferredLengthSq > 0 and isNumber(preferredLengthSq) then
			hasPreferredDirection = true
		end
	end

	local function testAxes(vertices)
		local count = #vertices
		for i = 1, count do
			local vertex1 = vertices[i]
			local vertex2 = vertices[i == count and 1 or i + 1]
			local edgeX = vertex2[1] - vertex1[1]
			local edgeY = vertex2[2] - vertex1[2]
			if edgeX ~= 0 or edgeY ~= 0 then
				local axisX, axisY = TLP2D_Vector_normalize(edgeY, -edgeX)
				local min1, max1 = collisionProjectPolygon(vertices1, axisX, axisY)
				local min2, max2 = collisionProjectPolygon(vertices2, axisX, axisY)
				if max1 <= min2 or max2 <= min1 then
					return false
				end
				local overlap = math_min(max1 - min2, max2 - min1)
				local useAxis = false
				if overlap < bestDepth then
					useAxis = true
				elseif hasPreferredDirection and bestDepth < math_huge then
					local tolerance = 1e-9 * math_max(1, bestDepth)
					if math_abs(overlap - bestDepth) <= tolerance and math_abs(axisX * preferredX + axisY * preferredY) > math_abs(bestAxisX * preferredX + bestAxisY * preferredY) then
						useAxis = true
					end
				end
				if useAxis then
					bestDepth = overlap
					bestAxisX, bestAxisY = axisX, axisY
				end
			end
		end
		return true
	end

	if not testAxes(vertices1) then
		return false, 0, 0, 0
	end
	if not testAxes(vertices2) then
		return false, 0, 0, 0
	end
	if bestDepth <= 0 or not isNumber(bestDepth) then
		return false, 0, 0, 0
	end

	if centerDX * bestAxisX + centerDY * bestAxisY < 0 then
		bestAxisX, bestAxisY = -bestAxisX, -bestAxisY
	elseif hasPreferredDirection and centerDX * centerDX + centerDY * centerDY <= epsilon then
		if preferredX * bestAxisX + preferredY * bestAxisY < 0 then
			bestAxisX, bestAxisY = -bestAxisX, -bestAxisY
		end
	end
	return true, bestDepth, bestAxisX, bestAxisY
end

local function collisionPointInConvexPolygon(vertices, x, y)
	local count = #vertices
	local sign = 0
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local cross = (vertex2[1] - vertex1[1]) * (y - vertex1[2]) - (vertex2[2] - vertex1[2]) * (x - vertex1[1])
		if math_abs(cross) > 1e-12 then
			local currentSign = cross > 0 and 1 or -1
			if sign == 0 then
				sign = currentSign
			elseif sign ~= currentSign then
				return false
			end
		end
	end
	return true
end

local function collisionClosestPointOnPolygon(vertices, x, y)
	local count = #vertices
	local minSqDist = math_huge
	local bestX, bestY = vertices[1][1], vertices[1][2]
	local bestEdge = 1
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local pointX, pointY, sqDist = TLP2D_Vector_findClosestPointToSegment(
			x,
			y,
			vertex1[1],
			vertex1[2],
			vertex2[1],
			vertex2[2]
		)
		if sqDist < minSqDist then
			minSqDist = sqDist
			bestX, bestY = pointX, pointY
			bestEdge = i
		end
	end
	return bestX, bestY, minSqDist, bestEdge
end

local function collisionEdgeOutwardNormal(vertices, edgeIndex)
	local count = #vertices
	local vertex1 = vertices[edgeIndex]
	local vertex2 = vertices[edgeIndex == count and 1 or edgeIndex + 1]
	local edgeX = vertex2[1] - vertex1[1]
	local edgeY = vertex2[2] - vertex1[2]
	local windingSign = collisionPolygonArea2(vertices) >= 0 and 1 or -1
	return TLP2D_Vector_normalize(edgeY * windingSign, -edgeX * windingSign)
end

--- Circle versus convex polygon. Returns depth and a normal pointing from the
--- polygon toward the circle. Touching circles (distance == radius) do not
--- count as collision.
local function collisionCircleWithPolygon(vertices, circleX, circleY, radius)
	if not collisionPolygonIsUsable(vertices) or not isNumber(circleX) or not isNumber(circleY) then
		return nil, 0, 0
	end
	if not isNumber(radius) or radius <= 0 then
		return nil, 0, 0
	end
	local closestX, closestY, sqDist, edgeIndex = collisionClosestPointOnPolygon(vertices, circleX, circleY)
	local distance = math_sqrt(sqDist)
	local inside = collisionPointInConvexPolygon(vertices, circleX, circleY)
	if inside then
		local normalX, normalY
		if distance > epsilon then
			normalX, normalY = (closestX - circleX) / distance, (closestY - circleY) / distance
		else
			normalX, normalY = collisionEdgeOutwardNormal(vertices, edgeIndex)
		end
		return radius + distance, normalX, normalY, edgeIndex, closestX, closestY
	end
	if distance <= epsilon then
		local normalX, normalY = collisionEdgeOutwardNormal(vertices, edgeIndex)
		return radius, normalX, normalY, edgeIndex, closestX, closestY
	end
	if distance >= radius then
		return nil, 0, 0
	end
	return radius - distance, (circleX - closestX) / distance, (circleY - closestY) / distance, edgeIndex, closestX, closestY
end

local function collisionNewContact(count, x1, y1, x2, y2)
	return {
		count = count,
		list = {
			{ x1 or 0, y1 or 0 },
			{ x2 or 0, y2 or 0 },
		},
	}
end

--- Outward unit normal of one convex polygon edge. Winding sign is +1 for
--- counter-clockwise vertices and -1 for clockwise vertices. Returns nil for a
--- degenerate zero-length edge.
---@param vertices TLP2D.Vertex[] Polygon vertices.
---@param count integer Vertex count.
---@param edgeIndex integer Edge index in 1..count.
---@param windingSign integer +1 for CCW, -1 for CW.
---@return number normalX Outward unit normal X.
---@return number normalY Outward unit normal Y.
---@return boolean valid False when the edge is degenerate.
function physicsInternal.polygonEdgeNormal(vertices, count, edgeIndex, windingSign)
	local vertex1 = vertices[edgeIndex]
	local vertex2 = vertices[edgeIndex == count and 1 or edgeIndex + 1]
	local edgeX = vertex2[1] - vertex1[1]
	local edgeY = vertex2[2] - vertex1[2]
	local lengthSq = edgeX * edgeX + edgeY * edgeY
	if lengthSq <= epsilon * epsilon then
		return 0, 0, false
	end
	local invLength = 1 / math_sqrt(lengthSq)
	return edgeY * windingSign * invLength, -edgeX * windingSign * invLength, true
end

--- Signed separation of one polygon face against another polygon. Positive
--- values mean the polygons are separated along this face normal.
---@param vertices TLP2D.Vertex[] Reference polygon vertices.
---@param count integer Reference vertex count.
---@param edgeIndex integer Reference edge index.
---@param windingSign integer Reference winding sign (+1 CCW, -1 CW).
---@param otherVertices TLP2D.Vertex[] Other polygon vertices.
---@param otherCount integer Other vertex count.
---@return number? separation Negative penetration depth, or nil for a degenerate face.
---@return number normalX Outward unit face normal X.
---@return number normalY Outward unit face normal Y.
function physicsInternal.polygonFaceSeparation(vertices, count, edgeIndex, windingSign, otherVertices, otherCount)
	local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(vertices, count, edgeIndex, windingSign)
	if not valid then
		return nil, 0, 0
	end
	local faceVertex = vertices[edgeIndex]
	local faceProjection = faceVertex[1] * normalX + faceVertex[2] * normalY
	local minProjection = math_huge
	for i = 1, otherCount do
		local vertex = otherVertices[i]
		local projection = vertex[1] * normalX + vertex[2] * normalY
		if projection < minProjection then
			minProjection = projection
		end
	end
	return minProjection - faceProjection, normalX, normalY
end

--- Absolute axis hysteresis for reference-face selection. Keeping the previous
--- face when it is within this penetration tolerance avoids SAT axis flicker.
physicsInternal.axisHysteresis = 0.005

function physicsInternal.buildCircleCircleManifold(x1, y1, r1, x2, y2, r2, manifold)
	local radii = r1 + r2
	if radii <= 0 then
		return false
	end
	local dx, dy = x2 - x1, y2 - y1
	local sqDist = dx * dx + dy * dy
	if sqDist >= radii * radii then
		return false
	end
	local distance = math_sqrt(sqDist)
	local normalX, normalY = TLP2D_Vector_normalize(dx, dy)
	local depth = radii - distance
	manifold.normalX = normalX
	manifold.normalY = normalY
	manifold.depth = depth
	manifold.pointCount = 1
	manifold.referenceSide = 0
	manifold.referenceEdge = 0
	manifold.incidentEdge = 0
	local point = manifold.points[1]
	point.x = x1 + normalX * r1
	point.y = y1 + normalY * r1
	point.depth = depth
	point.featureID = 1
	return true
end

--- Builds a one-point circle-polygon manifold. The manifold normal points
--- from the circle to the polygon. Contact feature IDs are the closest polygon
--- edge index, which keeps warm-start impulses sticky while the circle rolls
--- along the same edge and cleanly drops them when it crosses a vertex.
function physicsInternal.buildCirclePolygonManifold(circleX, circleY, radius, vertices, manifold)
	local depth, normalX, normalY, edgeIndex, closestX, closestY = collisionCircleWithPolygon(vertices, circleX, circleY, radius)
	if not depth then
		return false
	end
	manifold.normalX = -normalX
	manifold.normalY = -normalY
	manifold.depth = depth
	manifold.pointCount = 1
	manifold.referenceSide = 0
	manifold.referenceEdge = edgeIndex or 1
	manifold.incidentEdge = 0
	local point = manifold.points[1]
	point.x = closestX
	point.y = closestY
	point.depth = depth
	point.featureID = edgeIndex or 1
	return true
end

--- Reference/incident face clipping manifold for two convex polygons. Both
--- vertex lists are world-space; winding signs are +1 for CCW and -1 for CW.
--- The manifold normal points from polygon 1 to polygon 2. Each clipping point
--- keeps a numeric feature ID derived from reference side, reference edge,
--- incident edge and the source vertex or clipping plane.
function physicsInternal.buildPolygonPolygonManifold(
	vertices1,
	count1,
	winding1,
	vertices2,
	count2,
	winding2,
	previousSide,
	previousEdge,
	previousIncidentEdge,
	manifold
)
	if count1 < 3 or count2 < 3 then
		return false
	end
	local bestSeparation = -math_huge
	local bestSide = 0
	local bestEdge = 0
	local bestNormalX, bestNormalY = 0.0, 0.0

	for edgeIndex = 1, count1 do
		local separation, normalX, normalY = physicsInternal.polygonFaceSeparation(
			vertices1,
			count1,
			edgeIndex,
			winding1,
			vertices2,
			count2
		)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = separation, 1, edgeIndex, normalX, normalY
			end
		end
	end
	for edgeIndex = 1, count2 do
		local separation, normalX, normalY = physicsInternal.polygonFaceSeparation(
			vertices2,
			count2,
			edgeIndex,
			winding2,
			vertices1,
			count1
		)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = separation, 2, edgeIndex, normalX, normalY
			end
		end
	end
	if bestSide == 0 or bestSeparation >= 0 then
		return false
	end

	-- Hysteresis: if the previous reference face is still penetrating and is
	-- within a tiny tolerance of the best new face, keep it. This prevents two
	-- nearly equal axes (for example a box resting flat) from flickering and
	-- invalidating feature IDs / warm-start impulses every step.
	if (previousSide == 1 or previousSide == 2) and type(previousEdge) == "number" then
		local prevVertices, prevCount, prevWinding, prevOtherVertices, prevOtherCount
		if previousSide == 1 then
			prevVertices, prevCount, prevWinding = vertices1, count1, winding1
			prevOtherVertices, prevOtherCount = vertices2, count2
		else
			prevVertices, prevCount, prevWinding = vertices2, count2, winding2
			prevOtherVertices, prevOtherCount = vertices1, count1
		end
		if previousEdge >= 1 and previousEdge <= prevCount then
			local prevSeparation, prevNX, prevNY = physicsInternal.polygonFaceSeparation(
				prevVertices,
				prevCount,
				previousEdge,
				prevWinding,
				prevOtherVertices,
				prevOtherCount
			)
			if prevSeparation and prevSeparation < 0 and prevSeparation >= bestSeparation - physicsInternal.axisHysteresis then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = prevSeparation, previousSide, previousEdge, prevNX, prevNY
			end
		end
	end

	local refVertices, refCount, otherVertices, otherCount, otherWinding
	if bestSide == 1 then
		refVertices, refCount = vertices1, count1
		otherVertices, otherCount, otherWinding = vertices2, count2, winding2
	else
		refVertices, refCount = vertices2, count2
		otherVertices, otherCount, otherWinding = vertices1, count1, winding1
	end

	local incidentEdge = 0
	local bestIncidentDot = math_huge
	for edgeIndex = 1, otherCount do
		local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(otherVertices, otherCount, edgeIndex, otherWinding)
		if valid then
			local dot = normalX * bestNormalX + normalY * bestNormalY
			if dot < bestIncidentDot then
				bestIncidentDot = dot
				incidentEdge = edgeIndex
			end
		end
	end
	if incidentEdge == 0 then
		return false
	end
	if previousSide == bestSide and previousEdge == bestEdge and type(previousIncidentEdge) == "number" then
		if previousIncidentEdge >= 1 and previousIncidentEdge <= otherCount then
			local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(otherVertices, otherCount, previousIncidentEdge, otherWinding)
			if valid then
				local dot = normalX * bestNormalX + normalY * bestNormalY
				if dot <= bestIncidentDot + 1e-9 then
					bestIncidentDot = dot
					incidentEdge = previousIncidentEdge
				end
			end
		end
	end

	local refVertexA = refVertices[bestEdge]
	local refVertexB = refVertices[bestEdge == refCount and 1 or bestEdge + 1]
	local edgeX = refVertexB[1] - refVertexA[1]
	local edgeY = refVertexB[2] - refVertexA[2]
	local edgeLengthSq = edgeX * edgeX + edgeY * edgeY
	if edgeLengthSq <= epsilon * epsilon then
		return false
	end
	local invEdgeLength = 1 / math_sqrt(edgeLengthSq)
	local tangentX = edgeX * invEdgeLength
	local tangentY = edgeY * invEdgeLength

	local incidentA = otherVertices[incidentEdge]
	local incidentB = otherVertices[incidentEdge == otherCount and 1 or incidentEdge + 1]
	local ax, ay, featureCodeA = incidentA[1], incidentA[2], 0
	local bx, by, featureCodeB = incidentB[1], incidentB[2], 1
	local baseFeature = (((bestSide - 1) * 65536 + bestEdge) * 65536 + incidentEdge) * 8

	-- Clip the incident edge against the lower side plane at reference vertex A.
	local distanceA = (ax - refVertexA[1]) * tangentX + (ay - refVertexA[2]) * tangentY
	local distanceB = (bx - refVertexA[1]) * tangentX + (by - refVertexA[2]) * tangentY
	if distanceA < 0 and distanceB < 0 then
		return false
	elseif distanceA < 0 then
		local s = distanceA / (distanceA - distanceB)
		ax, ay, featureCodeA = ax + (bx - ax) * s, ay + (by - ay) * s, 2
	elseif distanceB < 0 then
		local s = distanceB / (distanceB - distanceA)
		bx, by, featureCodeB = bx + (ax - bx) * s, by + (ay - by) * s, 2
	end

	-- Clip against the upper side plane at reference vertex B.
	distanceA = (ax - refVertexB[1]) * tangentX + (ay - refVertexB[2]) * tangentY
	distanceB = (bx - refVertexB[1]) * tangentX + (by - refVertexB[2]) * tangentY
	if distanceA > 0 and distanceB > 0 then
		return false
	elseif distanceA > 0 then
		local s = distanceA / (distanceA - distanceB)
		ax, ay, featureCodeA = ax + (bx - ax) * s, ay + (by - ay) * s, 3
	elseif distanceB > 0 then
		local s = distanceB / (distanceB - distanceA)
		bx, by, featureCodeB = bx + (ax - bx) * s, by + (ay - by) * s, 3
	end

	-- Keep only points behind (or on) the reference face.
	local separationA = (ax - refVertexA[1]) * bestNormalX + (ay - refVertexA[2]) * bestNormalY
	local separationB = (bx - refVertexA[1]) * bestNormalX + (by - refVertexA[2]) * bestNormalY
	local keepA = separationA <= 1e-12
	local keepB = separationB <= 1e-12
	if not keepA and not keepB then
		return false
	end
	if keepA and keepB then
		local dx, dy = ax - bx, ay - by
		if dx * dx + dy * dy <= epsilon * epsilon then
			keepB = false
		end
	end

	local pointCount = 0
	if keepA then
		pointCount = pointCount + 1
		local point = manifold.points[pointCount]
		point.x = ax
		point.y = ay
		point.depth = separationA < 0 and -separationA or 0
		point.featureID = baseFeature + featureCodeA
	end
	if keepB then
		pointCount = pointCount + 1
		local point = manifold.points[pointCount]
		point.x = bx
		point.y = by
		point.depth = separationB < 0 and -separationB or 0
		point.featureID = baseFeature + featureCodeB
	end
	if pointCount == 2 then
		local point1 = manifold.points[1]
		local point2 = manifold.points[2]
		if point1.x * tangentX + point1.y * tangentY > point2.x * tangentX + point2.y * tangentY then
			point1.x, point2.x = point2.x, point1.x
			point1.y, point2.y = point2.y, point1.y
			point1.depth, point2.depth = point2.depth, point1.depth
			point1.featureID, point2.featureID = point2.featureID, point1.featureID
		end
	end

	if bestSide == 1 then
		manifold.normalX, manifold.normalY = bestNormalX, bestNormalY
	else
		manifold.normalX, manifold.normalY = -bestNormalX, -bestNormalY
	end
	manifold.depth = -bestSeparation
	manifold.pointCount = pointCount
	manifold.referenceSide = bestSide
	manifold.referenceEdge = bestEdge
	manifold.incidentEdge = incidentEdge
	return true
end

--- Test two AABBs for strict overlap. Touching edges/corners are not an overlap.
---@param aabb1 TLP2D.AABB First AABB {minX, minY, maxX, maxY}.
---@param aabb2 TLP2D.AABB Second AABB {minX, minY, maxX, maxY}.
---@return boolean overlapping True when the interiors overlap.
function TLP2D.Collision.checkAABB(aabb1, aabb2)
	return not (aabb1[3] <= aabb2[1] or aabb2[3] <= aabb1[1] or aabb1[4] <= aabb2[2] or aabb2[4] <= aabb1[2])
end

local TLP2D_Collision_checkAABB = TLP2D.Collision.checkAABB

--- Test two circles for strict overlap. Tangency and non-positive radii do
--- not count as a collision.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@param r2 number Circle 2 radius.
---@return boolean overlapping True when the circles overlap.
function TLP2D.Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)
	local radii = r1 + r2
	if not isNumber(radii) or radii <= 0 then
		return false
	end
	local dx, dy = x2 - x1, y2 - y1
	return dx * dx + dy * dy < radii * radii
end

--- Compute circle-circle overlap depth and unit normal pointing from circle 1
--- to circle 2. Returns nil, 0, 0 when separated, touching or invalid.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@param r2 number Circle 2 radius.
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from circle 1 to circle 2 (0 when no hit).
---@return number normalY Unit normal Y from circle 1 to circle 2 (0 when no hit).
function TLP2D.Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)
	if not (isNumber(x1) and isNumber(y1) and isNumber(r1) and isNumber(x2) and isNumber(y2) and isNumber(r2)) then
		return nil, 0, 0
	end
	local radii = r1 + r2
	if radii <= 0 then
		return nil, 0, 0
	end
	local dx, dy = x2 - x1, y2 - y1
	local sqDist = dx * dx + dy * dy
	if sqDist >= radii * radii then
		return nil, 0, 0
	end
	local distance = math_sqrt(sqDist)
	local normalX, normalY = TLP2D_Vector_normalize(dx, dy)
	return radii - distance, normalX, normalY
end

--- Test two convex world-space polygons for strict overlap using SAT.
--- Invalid (fewer than 3 vertices, degenerate or non-finite) polygons never
--- collide. Touching polygons are reported as separated.
---@param vertices1 TLP2D.Vertex[] First convex polygon vertices in world space.
---@param vertices2 TLP2D.Vertex[] Second convex polygon vertices in world space.
---@return boolean overlapping True when the polygons overlap.
function TLP2D.Collision.checkPolygonWithPolygon(vertices1, vertices2)
	local hit = collisionPolygonSAT(vertices1, vertices2)
	return hit
end

--- Compute polygon-polygon overlap depth and unit normal (from polygon 1 to
--- polygon 2). Vertices are world-space convex polygons. The supplied body
--- positions x1,y1,x2,y2 are only used as a deterministic direction tie-breaker
--- when both polygon centers coincide.
---@param x1 number Polygon 1 reference position X.
---@param y1 number Polygon 1 reference position Y.
---@param vertices1 TLP2D.Vertex[] Polygon 1 world-space vertices.
---@param x2 number Polygon 2 reference position X.
---@param y2 number Polygon 2 reference position Y.
---@param vertices2 TLP2D.Vertex[] Polygon 2 world-space vertices.
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from polygon 1 to polygon 2 (0 when no hit).
---@return number normalY Unit normal Y from polygon 1 to polygon 2 (0 when no hit).
function TLP2D.Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return nil, 0, 0
	end
	local preferredX, preferredY = nil, nil
	if isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2) then
		preferredX, preferredY = x2 - x1, y2 - y1
	end
	local hit, depth, normalX, normalY = collisionPolygonSAT(vertices1, vertices2, preferredX, preferredY)
	if not hit then
		return nil, 0, 0
	end
	-- SAT already oriented by polygon centers. If both centers coincide, use
	-- the supplied body positions as a deterministic tie breaker.
	local center1X, center1Y = collisionPolygonCenter(vertices1)
	local center2X, center2Y = collisionPolygonCenter(vertices2)
	local centerDX, centerDY = center2X - center1X, center2Y - center1Y
	if centerDX * centerDX + centerDY * centerDY <= epsilon then
		if isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2) then
			if (x2 - x1) * normalX + (y2 - y1) * normalY < 0 then
				normalX, normalY = -normalX, -normalY
			end
		end
	end
	return depth, normalX, normalY
end

--- Vertices are supplied in world space. The normal points from the polygon
--- (first shape) toward the circle (second shape); all geometric tests use
--- the world-space vertices and circle center.
--- Returns nil, 0, 0 for separated, touching or invalid input. When the
--- circle center lies inside the polygon the depth pushes it out through the
--- nearest boundary point.
---@param vertices1 TLP2D.Vertex[] Convex polygon world-space vertices.
---@param x2 number Circle center X.
---@param y2 number Circle center Y.
---@param r2 number Circle radius (must be > 0).
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from polygon to circle (0 when no hit).
---@return number normalY Unit normal Y from polygon to circle (0 when no hit).
function TLP2D.Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)
	if not collisionPolygonIsUsable(vertices1) or not isNumber(x2) or not isNumber(y2) or not isNumber(r2) then
		return nil, 0, 0
	end
	if r2 <= 0 then
		return nil, 0, 0
	end
	local depth, normalX, normalY = collisionCircleWithPolygon(vertices1, x2, y2, r2)
	if not depth then
		return nil, 0, 0
	end
	return depth, normalX, normalY
end

--- Build a fresh point-contact table for a circle-circle pair. The contact
--- point lies on circle 1's boundary toward circle 2's center; overlap is not
--- checked by this helper.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@return TLP2D.PointContact contact Fresh {count = 1, list = {{x, y}, {0, 0}}} table.
function TLP2D.Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)
	local dirX, dirY = TLP2D_Vector_normalize(x2 - x1, y2 - y1)
	return collisionNewContact(1, x1 + dirX * r1, y1 + dirY * r1)
end

--- Stable reference/incident-face clipping contacts for two overlapping convex
--- polygons. Returns a fresh contact table. Each contact point is
--- { x, y, featureID, depth }: featureID stays stable while the same clipped
--- vertex/edge pair remains active, and depth is that point's penetration.
---@param vertices1 TLP2D.Vertex[] Polygon 1 world-space vertices.
---@param vertices2 TLP2D.Vertex[] Polygon 2 world-space vertices.
---@return TLP2D.PolygonContact contact Fresh clipped contact points (count 0 when separated/invalid).
function TLP2D.Collision.contactPolygonWithPolygon(vertices1, vertices2)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return collisionNewContact(0)
	end
	local winding1 = collisionPolygonArea2(vertices1) >= 0 and 1 or -1
	local winding2 = collisionPolygonArea2(vertices2) >= 0 and 1 or -1
	local manifold = {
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
	local hit = physicsInternal.buildPolygonPolygonManifold(
		vertices1,
		#vertices1,
		winding1,
		vertices2,
		#vertices2,
		winding2,
		nil,
		nil,
		nil,
		manifold
	)
	if not hit or manifold.pointCount <= 0 then
		return collisionNewContact(0)
	end
	local list = {}
	for i = 1, manifold.pointCount do
		local point = manifold.points[i]
		list[i] = { point.x, point.y, point.featureID, point.depth }
	end
	return { count = manifold.pointCount, list = list }
end

--- Closest point on the polygon boundary to the circle center. Returns count
--- 0 for malformed or empty polygons instead of a stale contact.
---@param vertices1 TLP2D.Vertex[] Convex polygon world-space vertices.
---@param x2 number Circle center X.
---@param y2 number Circle center Y.
---@return TLP2D.PointContact contact Fresh {count = 1, list = {{x, y}, {0, 0}}} or count 0 when invalid.
function TLP2D.Collision.contactPolygonWithCircle(vertices1, x2, y2)
	if not collisionPolygonIsUsable(vertices1) or not isNumber(x2) or not isNumber(y2) then
		return collisionNewContact(0)
	end
	local closestX, closestY = collisionClosestPointOnPolygon(vertices1, x2, y2)
	return collisionNewContact(1, closestX, closestY)
end


do
	local function collisionPointStrictlyInsidePolygon(vertices, x, y)
		if not collisionPointInConvexPolygon(vertices, x, y) then
			return nil, 0, 0, 0, 0, 0
		end
		local closestX, closestY, sqDist, edgeIndex = collisionClosestPointOnPolygon(vertices, x, y)
		if sqDist <= epsilon * epsilon then
			return nil, 0, 0, 0, 0, 0
		end
		local distance = math_sqrt(sqDist)
		return distance, (x - closestX) / distance, (y - closestY) / distance, edgeIndex, closestX, closestY
	end

	local function collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			return nil, 0, 0, 0, 0
		end
		local lineDX, lineDY = x2 - x1, y2 - y1
		if lineDX * lineDX + lineDY * lineDY <= epsilon * epsilon then
			return nil, 0, 0, 0, 0
		end
		if not isNumber(circleX) or not isNumber(circleY) or not isNumber(radius) or radius <= 0 then
			return nil, 0, 0, 0, 0
		end
		local closestX, closestY, sqDist = TLP2D_Vector_findClosestPointToSegment(circleX, circleY, x1, y1, x2, y2)
		if sqDist >= radius * radius then
			return nil, 0, 0, 0, 0
		end
		local distance = math_sqrt(sqDist)
		local normalX, normalY
		if distance > epsilon then
			normalX, normalY = (circleX - closestX) / distance, (circleY - closestY) / distance
		else
			local length = math_sqrt(lineDX * lineDX + lineDY * lineDY)
			normalX, normalY = -lineDY / length, lineDX / length
		end
		return radius - distance, normalX, normalY, closestX, closestY
	end

	local function collisionClipLineToPolygon(vertices, x1, y1, x2, y2)
		local count = #vertices
		for i = 1, count do
			local vertex = vertices[i]
			local nx, ny = collisionEdgeOutwardNormal(vertices, i)
			local s1 = (x1 - vertex[1]) * nx + (y1 - vertex[2]) * ny
			local s2 = (x2 - vertex[1]) * nx + (y2 - vertex[2]) * ny
			if s1 > 0 and s2 > 0 then
				return {}
			elseif s1 > 0 then
				local t = s1 / (s1 - s2)
				x1, y1 = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
			elseif s2 > 0 then
				local t = s1 / (s1 - s2)
				x2, y2 = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
			end
		end
		local dx, dy = x2 - x1, y2 - y1
		if dx * dx + dy * dy <= epsilon * epsilon then
			return { { x1, y1 } }
		end
		return { { x1, y1 }, { x2, y2 } }
	end

	local function collisionLineWithPolygon(vertices, x1, y1, x2, y2, preferOutX, preferOutY)
		if not collisionPolygonIsUsable(vertices) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local dx, dy = x2 - x1, y2 - y1
		local lengthSq = dx * dx + dy * dy
		if lengthSq <= epsilon * epsilon then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		-- The segment has zero thickness, so it can only intersect the polygon
		-- when the infinite supporting line passes strictly through the interior.
		-- Testing the line normal here removes corner false positives that the
		-- polygon edge normals alone cannot reject.
		local length = math_sqrt(lengthSq)
		local lineNX, lineNY = -dy / length, dx / length
		local hasPositive, hasNegative = false, false
		for i = 1, #vertices do
			local vertex = vertices[i]
			local side = (vertex[1] - x1) * lineNX + (vertex[2] - y1) * lineNY
			if side > epsilon then
				hasPositive = true
			elseif side < -epsilon then
				hasNegative = true
			end
		end
		if not (hasPositive and hasNegative) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local count = #vertices
		local bestEdge, bestDepth, bestNX, bestNY = 0, math_huge, 0, 0
		local hasPreference = isNumber(preferOutX) and isNumber(preferOutY)
			and preferOutX * preferOutX + preferOutY * preferOutY > 1e-12
		local tieTolerance = 1e-5
		for i = 1, count do
			local vertex = vertices[i]
			local nx, ny = collisionEdgeOutwardNormal(vertices, i)
			local s1 = (x1 - vertex[1]) * nx + (y1 - vertex[2]) * ny
			local s2 = (x2 - vertex[1]) * nx + (y2 - vertex[2]) * ny
			if s1 >= 0 and s2 >= 0 then
				return nil, 0, 0, 0, nil, nil, 0, nil
			end
			local smaller = s1 < s2 and s1 or s2
			local depth = -smaller
			if depth > epsilon then
				local better = false
				if bestEdge == 0 then
					better = true
				elseif depth < bestDepth - tieTolerance * math_max(1, bestDepth) then
					better = true
				elseif hasPreference
					and math_abs(depth - bestDepth) <= tieTolerance * math_max(1, bestDepth)
				then
					local currentDot = bestNX * preferOutX + bestNY * preferOutY
					local candidateDot = nx * preferOutX + ny * preferOutY
					if candidateDot > currentDot + 1e-6 then
						better = true
					end
				end
				if better then
					bestEdge, bestDepth, bestNX, bestNY = i, depth, nx, ny
				end
			end
		end
		if bestEdge == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local clipped = collisionClipLineToPolygon(vertices, x1, y1, x2, y2)
		if #clipped == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		-- Give every clipped point its own depth relative to the selected face
		-- and drop points that sit exactly on the boundary. A boundary point
		-- must not receive a full-depth impulse or torque together with the
		-- point that is actually embedded in the polygon.
		local vertex = vertices[bestEdge]
		local kept, pointDepths, slots = {}, {}, {}
		local maxPointDepth = 0
		for i = 1, #clipped do
			local px, py = clipped[i][1], clipped[i][2]
			local pointDepth = -((px - vertex[1]) * bestNX + (py - vertex[2]) * bestNY)
			if pointDepth < 0 then pointDepth = 0 end
			if pointDepth > epsilon then
				kept[#kept + 1] = { px, py }
				pointDepths[#pointDepths + 1] = pointDepth
				slots[#slots + 1] = i
				if pointDepth > maxPointDepth then maxPointDepth = pointDepth end
			end
		end
		if #kept == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		return bestDepth, bestNX, bestNY, bestEdge, kept, pointDepths, maxPointDepth, slots
	end

	local function collisionWorldShapeParts(shape, shapeData, cache)
		if shape == TLP2D.Shape.Type.Circle then
			return "circle", cache.worldX, cache.worldY, shapeData
		elseif shape == TLP2D.Shape.Type.Rectangle or shape == TLP2D.Shape.Type.Polygon then
			return "polygon", cache.transformedVertices
		elseif shape == TLP2D.Shape.Type.Point then
			return "point", cache.worldX, cache.worldY
		elseif shape == TLP2D.Shape.Type.Line then
			local verts = cache.transformedVertices
			local p1, p2 = verts[1], verts[2]
			if not p1 or not p2 then return "empty" end
			return "line", p1[1], p1[2], p2[1], p2[2]
		end
		return "empty"
	end

	local function overlapPointOrLineWithOther(kindA, ax, ay, az, aw, kindB, bx, by, bz)
		if kindA == "point" and kindB == "circle" then
			local dx, dy = ax - bx, ay - by
			return bz > 0 and dx * dx + dy * dy < bz * bz
		elseif kindA == "point" and kindB == "polygon" then
			return collisionPointStrictlyInsidePolygon(bz, ax, ay) ~= nil
		elseif kindA == "line" and kindB == "circle" then
			return collisionLineWithCircle(ax, ay, az, aw, bx, by, bz) ~= nil
		elseif kindA == "line" and kindB == "polygon" then
			return collisionLineWithPolygon(bz, ax, ay, az, aw) ~= nil
		end
		return nil
	end

	function physicsInternal.strictShapeOverlap(shapeA, dataA, cacheA, shapeB, dataB, cacheB)
		local T = TLP2D.Shape.Type
		if shapeA == T.None or shapeB == T.None then return false end
		if shapeA == T.Grid then return physicsInternal.gridOverlapOther(dataA, cacheA, shapeB, dataB, cacheB) end
		if shapeB == T.Grid then return physicsInternal.gridOverlapOther(dataB, cacheB, shapeA, dataA, cacheA) end
		local kindA, ax, ay, az, aw = collisionWorldShapeParts(shapeA, dataA, cacheA)
		local kindB, bx, by, bz, bw = collisionWorldShapeParts(shapeB, dataB, cacheB)
		if kindA == "empty" or kindB == "empty" then return false end
		if kindA == "circle" and kindB == "circle" then
			---@cast ax number
			---@cast ay number
			---@cast az number
			---@cast bx number
			---@cast by number
			---@cast bz number
			return TLP2D.Collision.checkCircleWithCircle(ax, ay, az, bx, by, bz)
		elseif kindA == "polygon" and kindB == "polygon" then
			return collisionPolygonSAT(ax, bx)
		elseif kindA == "circle" and kindB == "polygon" then
			return collisionCircleWithPolygon(bx, ax, ay, az) ~= nil
		elseif kindA == "polygon" and kindB == "circle" then
			return collisionCircleWithPolygon(ax, bx, by, bz) ~= nil
		end
		local result = overlapPointOrLineWithOther(kindA, ax, ay, az, aw, kindB, bx, by, bz)
		if result ~= nil then return result end
		result = overlapPointOrLineWithOther(kindB, bx, by, bz, bw, kindA, ax, ay, az)
		return result == true
	end

	function physicsInternal.buildPointCircleManifold(pointX, pointY, circleX, circleY, radius, manifold)
		local dx, dy = pointX - circleX, pointY - circleY
		local sqDist = dx * dx + dy * dy
		if radius <= 0 or sqDist >= radius * radius then
			manifold.pointCount = 0
			return false
		end
		local distance = math_sqrt(sqDist)
		local nx, ny
		if distance > epsilon then
			nx, ny = -dx / distance, -dy / distance
		else
			nx, ny = 0, -1
		end
		local depth = radius - distance
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, 0, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = pointX, pointY, depth, 1
		return true
	end

	function physicsInternal.buildPointPolygonManifold(pointX, pointY, vertices, manifold)
		local depth, nx, ny, edgeIndex = collisionPointStrictlyInsidePolygon(vertices, pointX, pointY)
		if not depth then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, edgeIndex, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = pointX, pointY, depth, math_max(1, edgeIndex)
		return true
	end

	function physicsInternal.buildLineCircleManifold(x1, y1, x2, y2, circleX, circleY, radius, manifold)
		local depth, nx, ny, closestX, closestY = collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not depth then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, 0, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = closestX, closestY, depth, 1
		return true
	end

	function physicsInternal.buildLinePolygonManifold(x1, y1, x2, y2, vertices, manifold, preferOutX, preferOutY)
		local depth, nxOut, nyOut, edgeIndex, clipped, pointDepths, maxDepth, slots =
			collisionLineWithPolygon(vertices, x1, y1, x2, y2, preferOutX, preferOutY)
		if not depth or not clipped or not pointDepths or #clipped == 0 then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = -nxOut, -nyOut
		manifold.depth = maxDepth
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, edgeIndex, 0
		local count = #clipped
		if count > 2 then count = 2 end
		manifold.pointCount = count
		for i = 1, count do
			local point = manifold.points[i]
			point.x, point.y = clipped[i][1], clipped[i][2]
			point.depth = pointDepths[i]
			point.featureID = edgeIndex * 8 + (slots and slots[i] or i)
		end
		return true
	end

	--- Strict overlap query for two transformed shapes (used by triggers/tests).
	function TLP2D.Collision.checkShapeOverlap(shapeA, shapeDataA, cacheA, shapeB, shapeDataB, cacheB)
		if type(cacheA) ~= "table" or type(cacheB) ~= "table" then return false end
		return physicsInternal.strictShapeOverlap(shapeA, shapeDataA, cacheA, shapeB, shapeDataB, cacheB)
	end

	function TLP2D.Collision.intersectPointWithCircle(pointX, pointY, circleX, circleY, radius)
		local dx, dy = pointX - circleX, pointY - circleY
		local sqDist = dx * dx + dy * dy
		if not isNumber(radius) or radius <= 0 or sqDist >= radius * radius then return nil, 0, 0 end
		local distance = math_sqrt(sqDist)
		if distance > epsilon then return radius - distance, -dx / distance, -dy / distance end
		return radius, 0, -1
	end

	function TLP2D.Collision.intersectPointWithPolygon(pointX, pointY, vertices)
		if not collisionPolygonIsUsable(vertices) then return nil, 0, 0 end
		local depth, nx, ny = collisionPointStrictlyInsidePolygon(vertices, pointX, pointY)
		if not depth then return nil, 0, 0 end
		return depth, nx, ny
	end

	function TLP2D.Collision.intersectLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		local depth, nx, ny = collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not depth then return nil, 0, 0 end
		return depth, nx, ny
	end

	function TLP2D.Collision.intersectLineWithPolygon(x1, y1, x2, y2, vertices)
		local depth, nxOut, nyOut = collisionLineWithPolygon(vertices, x1, y1, x2, y2)
		if not depth then return nil, 0, 0 end
		return depth, -nxOut, -nyOut
	end
end


do
	local gridCellVertsA = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } }
	local gridCellVertsB = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } }
	local gridTempManifold = {
		normalX = 0, normalY = 0, depth = 0, pointCount = 0,
		referenceSide = 0, referenceEdge = 0, incidentEdge = 0,
		points = { { x = 0, y = 0, depth = 0, featureID = 0 }, { x = 0, y = 0, depth = 0, featureID = 0 } },
	}
	local gridState = {}

	local function gridFillCell(verts, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
		local cornersX = { -halfW, halfW, halfW, -halfW }
		local cornersY = { -halfH, -halfH, halfH, halfH }
		for i = 1, 4 do
			local lx = cx + cornersX[i]
			local ly = cy + cornersY[i]
			local vertex = verts[i]
			vertex[1] = gx + lx * cosR - ly * sinR
			vertex[2] = gy + lx * sinR + ly * cosR
		end
	end

	local function gridCandidateRange(gridData, gx, gy, cosR, sinR, minWX, minWY, maxWX, maxWY)
		local width, height = gridData.width, gridData.height
		local minLX, minLY = math_huge, math_huge
		local maxLX, maxLY = -math_huge, -math_huge
		for i = 1, 4 do
			local wx, wy
			if i == 1 then wx, wy = minWX, minWY
			elseif i == 2 then wx, wy = maxWX, minWY
			elseif i == 3 then wx, wy = maxWX, maxWY
			else wx, wy = minWX, maxWY end
			local dx, dy = wx - gx, wy - gy
			local lx = dx * cosR + dy * sinR
			local ly = -dx * sinR + dy * cosR
			if lx < minLX then minLX = lx end
			if lx > maxLX then maxLX = lx end
			if ly < minLY then minLY = ly end
			if ly > maxLY then maxLY = ly end
		end
		local cols, rows = gridData.cols, gridData.rows
		local cellW, cellH = width / cols, height / rows
		local c0 = math_floor((minLX + width * 0.5) / cellW)
		local c1 = math_floor((maxLX + width * 0.5) / cellW)
		local r0 = math_floor((height * 0.5 - maxLY) / cellH)
		local r1 = math_floor((height * 0.5 - minLY) / cellH)
		if c0 < 0 then c0 = 0 end
		if c1 >= cols then c1 = cols - 1 end
		if r0 < 0 then r0 = 0 end
		if r1 >= rows then r1 = rows - 1 end
		if c0 > c1 or r0 > r1 then return nil end
		return r0, r1, c0, c1, cellW, cellH
	end

	local function gridStateReset()
		gridState.has = false
		gridState.depth = 0
		gridState.nx, gridState.ny = 0, 0
		gridState.count = 0
		gridState.minT, gridState.maxT = 0, 0
		gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = 0, 0, 0, 0
		gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = 0, 0, 0, 0
		gridState.p1c, gridState.p1cb, gridState.p1l = 0, 0, 0
		gridState.p2c, gridState.p2cb, gridState.p2l = 0, 0, 0
		gridState.refCell = 0
	end

	local function gridStateSetPrimary(normalX, normalY, depth, refCell)
		gridState.has = true
		gridState.depth = depth
		gridState.nx, gridState.ny = normalX, normalY
		gridState.count = 0
		gridState.minT, gridState.maxT = 0, 0
		gridState.refCell = refCell
	end

	local function gridStateAddPoint(px, py, depth, featureID, featureCellA, featureCellB, featureLocal)
		local tx, ty = -gridState.ny, gridState.nx
		local t = px * tx + py * ty
		local ca, cb, fl = featureCellA or 0, featureCellB or 0, featureLocal or 0
		if gridState.count == 0 then
			gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
			gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
			gridState.minT, gridState.maxT = t, t
			gridState.count = 1
		elseif gridState.count == 1 then
			if math_abs(t - gridState.minT) <= 1e-7 then
				if depth > gridState.p1d then
					gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
					gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				end
			elseif t < gridState.minT then
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f
				gridState.p2c, gridState.p2cb, gridState.p2l = gridState.p1c, gridState.p1cb, gridState.p1l
				gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
				gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				gridState.maxT, gridState.minT = gridState.minT, t
				gridState.count = 2
			else
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = px, py, depth, featureID
				gridState.p2c, gridState.p2cb, gridState.p2l = ca, cb, fl
				gridState.maxT = t
				gridState.count = 2
			end
		else
			if t < gridState.minT then
				gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
				gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				gridState.minT = t
			elseif t > gridState.maxT then
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = px, py, depth, featureID
				gridState.p2c, gridState.p2cb, gridState.p2l = ca, cb, fl
				gridState.maxT = t
			end
		end
	end


	local function gridStateAdd(temp, flipNormal, cellBase, gridCellA, gridCellB)
		if temp.pointCount <= 0 then return end
		local nx, ny = temp.normalX, temp.normalY
		if flipNormal then nx, ny = -nx, -ny end
		local depth = temp.depth
		local aligned = gridState.has and (nx * gridState.nx + ny * gridState.ny >= 0.95)
		if gridState.has and not aligned and depth <= gridState.depth + 1e-6 then
			return
		end
		if not gridState.has or not aligned then
			gridStateSetPrimary(nx, ny, depth, cellBase)
		elseif depth > gridState.depth then
			gridState.depth = depth
		end
		for i = 1, temp.pointCount do
			local point = temp.points[i]
			local localFeature = point.featureID or i
			gridStateAddPoint(point.x, point.y, point.depth, cellBase + localFeature, gridCellA, gridCellB, localFeature)
		end
	end

	local function gridStateWrite(manifold)
		if not gridState.has or gridState.count == 0 then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = gridState.nx, gridState.ny
		manifold.depth = gridState.depth
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, gridState.refCell, 0
		local count = gridState.count
		if count == 2 and math_abs(gridState.maxT - gridState.minT) <= 1e-7 then count = 1 end
		manifold.pointCount = count
		local p = manifold.points[1]
		p.x, p.y, p.depth, p.featureID = gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f
		p.gridCellA, p.gridCellB, p.gridLocal = gridState.p1c, gridState.p1cb, gridState.p1l
		if count == 2 then
			p = manifold.points[2]
			p.x, p.y, p.depth, p.featureID = gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f
			p.gridCellA, p.gridCellB, p.gridLocal = gridState.p2c, gridState.p2cb, gridState.p2l
		end
		return true
	end

	local function gridCellCollision(verts, otherShape, otherData, otherCache, temp)
		if otherShape == TLP2D.Shape.Type.Circle then
			local depth, nx, ny, edgeIndex, closestX, closestY = collisionCircleWithPolygon(
				verts, otherCache.worldX, otherCache.worldY, otherData
			)
			if not depth then return false end
			temp.normalX, temp.normalY = nx, ny
			temp.depth = depth
			temp.pointCount = 1
			temp.referenceEdge = edgeIndex or 1
			local point = temp.points[1]
			point.x, point.y, point.depth, point.featureID = closestX, closestY, depth, edgeIndex or 1
			return true
		elseif otherShape == TLP2D.Shape.Type.Rectangle or otherShape == TLP2D.Shape.Type.Polygon then
			local otherVerts = otherCache.transformedVertices
			local hit = physicsInternal.buildPolygonPolygonManifold(verts, 4, 1, otherVerts, #otherVerts, 1, 0, 0, 0, temp)
			return hit
		elseif otherShape == TLP2D.Shape.Type.Point then
			local hit = physicsInternal.buildPointPolygonManifold(otherCache.worldX, otherCache.worldY, verts, temp)
			if hit then
				temp.normalX, temp.normalY = -temp.normalX, -temp.normalY
			end
			return hit
		elseif otherShape == TLP2D.Shape.Type.Line then
			local endpointData = otherCache.transformedVertices
			local v1, v2 = endpointData[1], endpointData[2]
			if not v1 or not v2 then return false end
			local hit = physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], verts, temp, 0, 0)
			if hit then
				temp.normalX, temp.normalY = -temp.normalX, -temp.normalY
			end
			return hit
		end
		return false
	end

	function physicsInternal.buildGridOtherManifold(gridData, gridCache, otherShape, otherData, otherCache, manifold)
		if type(gridData) ~= "table" or type(otherCache) ~= "table" then return false end
		if otherShape == TLP2D.Shape.Type.Grid then
			return physicsInternal.buildGridGridManifold(gridData, gridCache, otherData, otherCache, manifold)
		end
		if otherShape ~= TLP2D.Shape.Type.Circle and otherShape ~= TLP2D.Shape.Type.Rectangle and otherShape ~= TLP2D.Shape.Type.Polygon
			and otherShape ~= TLP2D.Shape.Type.Point and otherShape ~= TLP2D.Shape.Type.Line
		then
			return false
		end
		local aabb = otherCache.transformedAABB
		if type(aabb) ~= "table" then return false end
		local gx, gy = gridCache.worldX, gridCache.worldY
		local rot = gridCache.worldRotation or 0
		local cosR, sinR = math_cos(rot), math_sin(rot)
		local r0, r1, c0, c1, cellW, cellH = gridCandidateRange(
			gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4]
		)
		if not r0 then return false end
		gridStateReset()
		local halfW, halfH = cellW * 0.5, cellH * 0.5
		local width, height = gridData.width, gridData.height
		local cols, cells = gridData.cols, gridData.cells
		for row = r0, r1 do
			local cy = height * 0.5 - (row + 0.5) * cellH
			local rowBase = row * cols
			for col = c0, c1 do
				local cellIndex = rowBase + col + 1
				if cells[cellIndex] then
					local cx = -width * 0.5 + (col + 0.5) * cellW
					gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
					if gridCellCollision(gridCellVertsA, otherShape, otherData, otherCache, gridTempManifold) then
						gridStateAdd(gridTempManifold, false, cellIndex * 100000, cellIndex, 0)
					end
				end
			end
		end
		return gridStateWrite(manifold)
	end

	function physicsInternal.buildGridGridManifold(gridDataA, cacheA, gridDataB, cacheB, manifold)
		if type(gridDataA) ~= "table" or type(gridDataB) ~= "table" then return false end
		local ax, ay = cacheA.worldX, cacheA.worldY
		local rotA = cacheA.worldRotation or 0
		local cosA, sinA = math_cos(rotA), math_sin(rotA)
		local bx, by = cacheB.worldX, cacheB.worldY
		local rotB = cacheB.worldRotation or 0
		local cosB, sinB = math_cos(rotB), math_sin(rotB)
		local aabbA = cacheA.transformedAABB
		if type(aabbA) ~= "table" then return false end
		local r0, r1, c0, c1, cellWA, cellHA = gridCandidateRange(gridDataA, ax, ay, cosA, sinA, aabbA[1], aabbA[2], aabbA[3], aabbA[4])
		if not r0 then return false end
		gridStateReset()
		local halfWA, halfHA = cellWA * 0.5, cellHA * 0.5
		local widthA, heightA, colsA, cellsA = gridDataA.width, gridDataA.height, gridDataA.cols, gridDataA.cells
		local widthB, heightB, colsB, rowsB, cellsB = gridDataB.width, gridDataB.height, gridDataB.cols, gridDataB.rows, gridDataB.cells
		local cellWB, cellHB = widthB / colsB, heightB / rowsB
		local halfWB, halfHB = cellWB * 0.5, cellHB * 0.5
		for rowA = r0, r1 do
			local cyA = heightA * 0.5 - (rowA + 0.5) * cellHA
			local rowBaseA = rowA * colsA
			for colA = c0, c1 do
				local cellIndexA = rowBaseA + colA + 1
				if cellsA[cellIndexA] then
					local cxA = -widthA * 0.5 + (colA + 0.5) * cellWA
					gridFillCell(gridCellVertsA, ax, ay, cosA, sinA, cxA, cyA, halfWA, halfHA)
					local minX, minY, maxX, maxY = math_huge, math_huge, -math_huge, -math_huge
					for i = 1, 4 do
						local v = gridCellVertsA[i]
						if v[1] < minX then minX = v[1] end
						if v[1] > maxX then maxX = v[1] end
						if v[2] < minY then minY = v[2] end
						if v[2] > maxY then maxY = v[2] end
					end
					local br0, br1, bc0, bc1 = gridCandidateRange(gridDataB, bx, by, cosB, sinB, minX, minY, maxX, maxY)
					if br0 then
						for rowB = br0, br1 do
							local cyB = heightB * 0.5 - (rowB + 0.5) * cellHB
							local rowBaseB = rowB * colsB
							for colB = bc0, bc1 do
								local cellIndexB = rowBaseB + colB + 1
								if cellsB[cellIndexB] then
									local cxB = -widthB * 0.5 + (colB + 0.5) * cellWB
									gridFillCell(gridCellVertsB, bx, by, cosB, sinB, cxB, cyB, halfWB, halfHB)
									if physicsInternal.buildPolygonPolygonManifold(
										gridCellVertsA, 4, 1, gridCellVertsB, 4, 1, 0, 0, 0, gridTempManifold
									) then
										gridStateAdd(gridTempManifold, false, cellIndexA * 100000000 + cellIndexB * 100, cellIndexA, cellIndexB)
									end
								end
							end
						end
					end
				end
			end
		end
		return gridStateWrite(manifold)
	end

	function physicsInternal.gridOverlapOther(gridData, gridCache, otherShape, otherData, otherCache)
		if type(gridData) ~= "table" or type(otherCache) ~= "table" then return false end
		local gx, gy = gridCache.worldX, gridCache.worldY
		local rot = gridCache.worldRotation or 0
		local cosR, sinR = math_cos(rot), math_sin(rot)
		local width, height = gridData.width, gridData.height
		local cols, rows, cells = gridData.cols, gridData.rows, gridData.cells
		local cellW, cellH = width / cols, height / rows
		local halfW, halfH = cellW * 0.5, cellH * 0.5
		if otherShape == TLP2D.Shape.Type.Grid then
			local aabb = otherCache.transformedAABB
			if type(aabb) ~= "table" then return false end
			local r0, r1, c0, c1 = gridCandidateRange(gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4])
			if not r0 then return false end
			local bx, by = otherCache.worldX, otherCache.worldY
			local rotB = otherCache.worldRotation or 0
			local cosB, sinB = math_cos(rotB), math_sin(rotB)
			local widthB, heightB = otherData.width, otherData.height
			local colsB, rowsB, cellsB = otherData.cols, otherData.rows, otherData.cells
			local cellWB, cellHB = widthB / colsB, heightB / rowsB
			local halfWB, halfHB = cellWB * 0.5, cellHB * 0.5
			for rowA = r0, r1 do
				local cyA = height * 0.5 - (rowA + 0.5) * cellH
				local rowBaseA = rowA * cols
				for colA = c0, c1 do
					if cells[rowBaseA + colA + 1] then
						local cxA = -width * 0.5 + (colA + 0.5) * cellW
						gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cxA, cyA, halfW, halfH)
						local minX, minY, maxX, maxY = math_huge, math_huge, -math_huge, -math_huge
						for i = 1, 4 do
							local v = gridCellVertsA[i]
							if v[1] < minX then minX = v[1] end
							if v[1] > maxX then maxX = v[1] end
							if v[2] < minY then minY = v[2] end
							if v[2] > maxY then maxY = v[2] end
						end
						local br0, br1, bc0, bc1 = gridCandidateRange(otherData, bx, by, cosB, sinB, minX, minY, maxX, maxY)
						if br0 then
							for rowB = br0, br1 do
								local cyB = heightB * 0.5 - (rowB + 0.5) * cellHB
								local rowBaseB = rowB * colsB
								for colB = bc0, bc1 do
									if cellsB[rowBaseB + colB + 1] then
										local cxB = -widthB * 0.5 + (colB + 0.5) * cellWB
										gridFillCell(gridCellVertsB, bx, by, cosB, sinB, cxB, cyB, halfWB, halfHB)
										if collisionPolygonSAT(gridCellVertsA, gridCellVertsB) then
											return true
										end
									end
								end
							end
						end
					end
				end
			end
			return false
		end
		local aabb = otherCache.transformedAABB
		if type(aabb) ~= "table" then return false end
		local r0, r1, c0, c1 = gridCandidateRange(gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4])
		if not r0 then return false end
		for row = r0, r1 do
			local cy = height * 0.5 - (row + 0.5) * cellH
			local rowBase = row * cols
			for col = c0, c1 do
				if cells[rowBase + col + 1] then
					local cx = -width * 0.5 + (col + 0.5) * cellW
					gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
					if otherShape == TLP2D.Shape.Type.Circle then
						if collisionCircleWithPolygon(gridCellVertsA, otherCache.worldX, otherCache.worldY, otherData) ~= nil then return true end
					elseif otherShape == TLP2D.Shape.Type.Rectangle or otherShape == TLP2D.Shape.Type.Polygon then
						if collisionPolygonSAT(gridCellVertsA, otherCache.transformedVertices) then return true end
					elseif otherShape == TLP2D.Shape.Type.Point then
						gridTempManifold.pointCount = 0
						if physicsInternal.buildPointPolygonManifold(otherCache.worldX, otherCache.worldY, gridCellVertsA, gridTempManifold) then return true end
					elseif otherShape == TLP2D.Shape.Type.Line then
						local vv = otherCache.transformedVertices
						if vv[1] and vv[2] then
							gridTempManifold.pointCount = 0
							if physicsInternal.buildLinePolygonManifold(vv[1][1], vv[1][2], vv[2][1], vv[2][2], gridCellVertsA, gridTempManifold, 0, 0) then return true end
						end
					end
				end
			end
		end
		return false
	end
end

--#endregion

--#region Material

--- Material registry and material property accessors. Materials are looked up
--- by positive ID, unique name or record table; all getters return copies or
--- immutable scalars.
TLP2D.Material = {}

--- Rule used when two materials interact; the highest enum value wins, so
--- Multiply overrides Maximum, which overrides Minimum, which overrides Average.
---@enum TLP2D.FrictionCombineMode
TLP2D.Material.FrictionCombine = {
	Average = 1, -- (friction1 + friction2) / 2
	Minimum = 2, -- minimum of the two friction values
	Maximum = 3, -- maximum of the two friction values
	Multiply = 4, -- friction1 * friction2
}

local TLP2D_Material_FrictionCombine_Average = TLP2D.Material.FrictionCombine.Average
local TLP2D_Material_FrictionCombine_Minimum = TLP2D.Material.FrictionCombine.Minimum
local TLP2D_Material_FrictionCombine_Maximum = TLP2D.Material.FrictionCombine.Maximum
local TLP2D_Material_FrictionCombine_Multiply = TLP2D.Material.FrictionCombine.Multiply

local materials
local materialsList
local materialLatestID
local materialDefault

local function materialNotFound(material)
	error(string_format("bad argument #1 'material': material %s does not exist", tostring(material)), 3)
end

local function materialGetOrError(material)
	local materialData = materials[material]
	if not materialData then
		materialNotFound(material)
	end
	return materialData
end

local function materialCopy(materialData)
	if not materialData then
		return nil
	end
	local copy = {}
	for key, value in pairs(materialData) do
		copy[key] = value
	end
	return copy
end

local function materialValidate(name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)
	if type(name) ~= "string" and type(name) ~= "number" then
		error("bad argument #1 'materialName': string expected got " .. type(name), 3)
	end
	if not isNumber(density) or density <= 0 then
		error("bad argument #2 'density': finite number greater than 0 expected", 3)
	end
	if not isNumber(restitution) or restitution < 0 or restitution > 1 then
		error("bad argument #3 'restitution': finite number between 0 and 1 expected", 3)
	end
	if not isNumber(staticFriction) or staticFriction < 0 or staticFriction > 1 then
		error("bad argument #4 'staticFriction': finite number between 0 and 1 expected", 3)
	end
	if not isNumber(dynamicFriction) or dynamicFriction < 0 or dynamicFriction > 1 then
		error("bad argument #5 'dynamicFriction': finite number between 0 and 1 expected", 3)
	end
	if
		frictionCombine ~= TLP2D_Material_FrictionCombine_Average
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Minimum
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Maximum
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Multiply
	then
		error("bad argument #6 'frictionCombine': invalid friction combine mode", 3)
	end
	if not isNumber(linearDrag) or linearDrag < 0 then
		error("bad argument #7 'linearDrag': finite non-negative number expected", 3)
	end
	if not isNumber(angularDrag) or angularDrag < 0 then
		error("bad argument #8 'angularDrag': finite non-negative number expected", 3)
	end
end

--- Register a new named material. The name must not already exist (duplicate
--- names raise without consuming an ID). All numeric parameters are validated.
---@param materialName string Unique material name (numbers are converted to strings).
---@param density number Mass per unit area; finite number > 0.
---@param restitution number Bounciness coefficient in [0, 1].
---@param staticFriction number Static friction coefficient in [0, 1].
---@param dynamicFriction number Dynamic friction coefficient in [0, 1].
---@param frictionCombine TLP2D.FrictionCombineMode Combination rule (1..4).
---@param linearDrag number Non-negative finite linear damping coefficient.
---@param angularDrag number Non-negative finite angular damping coefficient.
---@return TLP2D.MaterialID materialID Positive ID assigned to the new material.
function TLP2D.Material.register(
	materialName,
	density,
	restitution,
	staticFriction,
	dynamicFriction,
	frictionCombine,
	linearDrag,
	angularDrag
)
	materialValidate(
		materialName,
		density,
		restitution,
		staticFriction,
		dynamicFriction,
		frictionCombine,
		linearDrag,
		angularDrag
	)
	materialName = tostring(materialName)
	if materials[materialName] then
		error(string_format("bad argument #1 'materialName': material '%s' already exists", materialName), 2)
	end

	materialLatestID = materialLatestID + 1
	local materialID = materialLatestID
	local materialData = {
		id = materialID,
		name = materialName,
		density = density,
		restitution = restitution,
		staticFriction = staticFriction,
		dynamicFriction = dynamicFriction,
		frictionCombine = frictionCombine,
		linearDrag = linearDrag,
		angularDrag = angularDrag,
	}
	materials[materialID] = materialData
	materials[materialName] = materialData
	materials[materialData] = materialData
	materialsList[#materialsList + 1] = materialData
	if physicsInternal then
		physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
	end
	return materialID
end

--- Test whether a material ID or name is registered.
---@param materialIDOrName TLP2D.MaterialRef Material ID, name or record table.
---@return boolean exists True when the material is registered.
function TLP2D.Material.contains(materialIDOrName)
	return materials[materialIDOrName] ~= nil
end

--- Return a detached copy of the current default material record.
--- Returns nil when no default material is set (after
--- Material.reset(true)).
---@return TLP2D.MaterialData? materialData Copy of the default material, or nil.
function TLP2D.Material.getDefaultMaterial()
	local copy = materialCopy(materialDefault)
	---@cast copy TLP2D.MaterialData
	return copy
end

--- Set the default material used for new colliders. Also synchronizes
--- TLP2D.Collider.DefaultMaterial when the Collider module exists.
---@param materialIDOrName TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialID defaultMaterialID ID of the new default material.
function TLP2D.Material.setDefaultMaterial(materialIDOrName)
	local materialData = materialGetOrError(materialIDOrName)
	materialDefault = materialData
	if TLP2D.Collider then
		TLP2D.Collider.DefaultMaterial = materialData.id
	end
	return materialData.id
end

--- Resolve any material reference to its numeric ID.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialID id Positive material ID.
function TLP2D.Material.getID(material)
	return materialGetOrError(material).id
end

--- Resolve any material reference to its registered name.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialName name Registered material name.
function TLP2D.Material.getName(material)
	return materialGetOrError(material).name
end

--- Get a material's density (mass per unit area).
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number density Density greater than 0.
function TLP2D.Material.getDensity(material)
	return materialGetOrError(material).density
end

--- Get a material's restitution (bounciness) coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number restitution Restitution in [0, 1].
function TLP2D.Material.getRestitution(material)
	return materialGetOrError(material).restitution
end

--- Get a material's static friction coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number staticFriction Static friction in [0, 1].
function TLP2D.Material.getStaticFriction(material)
	return materialGetOrError(material).staticFriction
end

--- Get a material's dynamic (kinetic) friction coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number dynamicFriction Dynamic friction in [0, 1].
function TLP2D.Material.getDynamicFriction(material)
	return materialGetOrError(material).dynamicFriction
end

--- Get a material's friction combination rule.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.FrictionCombineMode frictionCombine Friction combine mode.
function TLP2D.Material.getFrictionCombine(material)
	return materialGetOrError(material).frictionCombine
end

--- Get a material's linear velocity damping coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number linearDrag Non-negative linear drag coefficient.
function TLP2D.Material.getLinearDrag(material)
	return materialGetOrError(material).linearDrag
end

--- Get a material's angular velocity damping coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number angularDrag Non-negative angular drag coefficient.
function TLP2D.Material.getAngularDrag(material)
	return materialGetOrError(material).angularDrag
end

--- Iterate over detached copies of all registered materials in registration
--- order. Uses the generic-for triple returned by ipairs(), so writes to the
--- yielded tables never mutate the registry.
---@return fun(tbl: TLP2D.MaterialData[], index: integer): TLP2D.MaterialData
---@return TLP2D.MaterialData[]
---@return integer
function TLP2D.Material.iterate()
	local snapshot = {}
	for i = 1, #materialsList do
		snapshot[i] = materialCopy(materialsList[i])
	end
	return ipairs(snapshot)
end

--- Number of registered materials.
---@return integer count Material count.
function TLP2D.Material.count()
	return #materialsList
end

--- Reset the material registry. With no argument (or false) the eight
--- built-in materials (Glass, Ice, Lead, Plastic, Rubber, Steel, Stone, Wood)
--- are registered and Wood becomes the default. With withoutDefaultMaterials
--- = true the registry is left empty and no default material is set:
--- TLP2D.Material.getDefaultMaterial() returns nil and
--- TLP2D.Collider.DefaultMaterial becomes 0. New colliders can still be
--- created with material ID 0 (meaning "no material"), but simulating a world
--- that contains a shaped collider without a registered material raises an
--- error until a material is assigned with World.setColliderMaterial or a new
--- default is registered with Material.register + Material.setDefaultMaterial.
--- IDs restart from 1; existing collider material IDs are not remapped.
---@param withoutDefaultMaterials? boolean True to leave the registry empty.
function TLP2D.Material.reset(withoutDefaultMaterials)
	if withoutDefaultMaterials ~= nil and type(withoutDefaultMaterials) ~= "boolean" then
		error(
			"bad argument #1 'withoutDefaultMaterials': boolean expected got " .. type(withoutDefaultMaterials),
			2
		)
	end
	materials = {}
	materialsList = {}
	materialLatestID = 0
	materialDefault = nil

	if not withoutDefaultMaterials then
		for _, params in ipairs({
			{ "Glass", 2.5, 0.1, 0.3, 0.25, TLP2D_Material_FrictionCombine_Average, 0.06, 0.02 },
			{ "Ice", 0.9, 0.05, 0.05, 0.01, TLP2D_Material_FrictionCombine_Average, 0.03, 0.01 },
			{ "Lead", 11.3, 0.05, 0.3, 0.28, TLP2D_Material_FrictionCombine_Average, 0.03, 0.05 },
			{ "Plastic", 1.2, 0.4, 0.4, 0.35, TLP2D_Material_FrictionCombine_Average, 0.12, 0.06 },
			{ "Rubber", 1.1, 0.8, 0.9, 0.75, TLP2D_Material_FrictionCombine_Average, 0.3, 0.2 },
			{ "Steel", 7.8, 0.03, 0.35, 0.30, TLP2D_Material_FrictionCombine_Average, 0.06, 0.03 },
			{ "Stone", 2.4, 0.1, 0.45, 0.40, TLP2D_Material_FrictionCombine_Average, 0.15, 0.04 },
			{ "Wood", 0.6, 0.3, 0.5, 0.45, TLP2D_Material_FrictionCombine_Average, 0.25, 0.08 },
		}) do
			TLP2D.Material.register(
				params[1],
				params[2],
				params[3],
				params[4],
				params[5],
				params[6],
				params[7],
				params[8]
			)
		end

		materialDefault = materials["Wood"]
	end

	if TLP2D.Collider then
		TLP2D.Collider.DefaultMaterial = materialDefault and materialDefault.id or 0
	end
	if physicsInternal then
		physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
	end
end

TLP2D.Material.reset()


do
local materialFields = {
	"id", "name", "density", "restitution", "staticFriction", "dynamicFriction",
	"frictionCombine", "linearDrag", "angularDrag",
}
local function sameMaterialProperties(a, b)
	return a.density == b.density
		and a.restitution == b.restitution
		and a.staticFriction == b.staticFriction
		and a.dynamicFriction == b.dynamicFriction
		and a.frictionCombine == b.frictionCombine
		and a.linearDrag == b.linearDrag
		and a.angularDrag == b.angularDrag
end

--- Serialize the complete material registry (including the current default
--- material) into a portable literal string.
---@return string buffer Serialized material registry.
function TLP2D.Material.serialize()
	local records = {}
	for i = 1, #materialsList do
		local m = materialsList[i]
		records[i] = {
			id = m.id,
			name = m.name,
			density = m.density,
			restitution = m.restitution,
			staticFriction = m.staticFriction,
			dynamicFriction = m.dynamicFriction,
			frictionCombine = m.frictionCombine,
			linearDrag = m.linearDrag,
			angularDrag = m.angularDrag,
		}
	end
	return utilsEncodeLiteral({
		version = 1,
		materials = records,
		defaultMaterial = materialDefault and materialDefault.name or false,
	})
end

--- Merge a material registry snapshot into the current registry.
--- Existing materials keep their IDs and names. Same ID/name with identical
--- properties is idempotent; any ID/name/property conflict aborts atomically.
--- The current default material is kept unless none is set, in which case
--- the snapshot default is adopted.
---@param buffer string Serialized material registry.
function TLP2D.Material.deserialize(buffer)
	if type(buffer) ~= "string" then
		error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
	end
	local okParse, decoded = pcall(utilsParseLiteral, buffer)
	if not okParse then
		error("cannot deserialize materials: malformed serialized data", 2)
	end
	if type(decoded) ~= "table" then
		error("cannot deserialize materials: envelope must be a table", 2)
	end
	for key in pairs(decoded) do
		if key ~= "version" and key ~= "materials" and key ~= "defaultMaterial" then
			error("cannot deserialize materials: unknown envelope field '" .. tostring(key) .. "'", 2)
		end
	end
	if decoded.version ~= 1 then
		error("cannot deserialize materials: unsupported serialized data version " .. tostring(decoded.version), 2)
	end
	local records = decoded.materials
	if type(records) ~= "table" then
		error("cannot deserialize materials: materials must be an array", 2)
	end
	local count = 0
	for key in pairs(records) do
		if not isInteger(key) or key < 1 then
			error("cannot deserialize materials: materials must be an array", 2)
		end
		count = count + 1
	end
	for i = 1, count do
		if records[i] == nil then
			error("cannot deserialize materials: materials must be a contiguous array", 2)
		end
	end
	local parsed = {}
	local seenIDs = {}
	local seenNames = {}
	for i = 1, count do
		local record = records[i]
		if type(record) ~= "table" then
			error("cannot deserialize materials: material #" .. i .. " must be a table", 2)
		end
		for key in pairs(record) do
			local known = false
			for f = 1, #materialFields do
				if key == materialFields[f] then
					known = true
					break
				end
			end
			if not known then
				error("cannot deserialize materials: material #" .. i .. " has unknown field '" .. tostring(key) .. "'", 2)
			end
		end
		for f = 1, #materialFields do
			if record[materialFields[f]] == nil then
				error("cannot deserialize materials: material #" .. i .. " is missing field '" .. materialFields[f] .. "'", 2)
			end
		end
		local id = record.id
		if not isInteger(id) or id < 1 then
			error("cannot deserialize materials: material #" .. i .. " has an invalid id", 2)
		end
		local name = record.name
		if type(name) ~= "string" or name == "" then
			error("cannot deserialize materials: material #" .. i .. " has an invalid name", 2)
		end
		if seenIDs[id] then
			error("cannot deserialize materials: duplicate material id " .. id, 2)
		end
		if seenNames[name] then
			error("cannot deserialize materials: duplicate material name '" .. name .. "'", 2)
		end
		local okValidate, validationError = pcall(
			materialValidate,
			name,
			record.density,
			record.restitution,
			record.staticFriction,
			record.dynamicFriction,
			record.frictionCombine,
			record.linearDrag,
			record.angularDrag
		)
		if not okValidate then
			error("cannot deserialize materials: material #" .. i .. " is invalid: " .. tostring(validationError), 2)
		end
		seenIDs[id] = true
		seenNames[name] = true
		parsed[i] = {
			id = id,
			name = name,
			density = record.density,
			restitution = record.restitution,
			staticFriction = record.staticFriction,
			dynamicFriction = record.dynamicFriction,
			frictionCombine = record.frictionCombine,
			linearDrag = record.linearDrag,
			angularDrag = record.angularDrag,
		}
	end
	local defaultName = decoded.defaultMaterial
	if defaultName ~= false then
		if type(defaultName) ~= "string" or defaultName == "" then
			error("cannot deserialize materials: defaultMaterial must be a material name or false", 2)
		end
		if not seenNames[defaultName] then
			error("cannot deserialize materials: defaultMaterial references unknown material '" .. defaultName .. "'", 2)
		end
	end
	for i = 1, count do
		local record = parsed[i]
		local existingByID = materials[record.id]
		local existingByName = materials[record.name]
		if existingByID and existingByID.name ~= record.name then
			error(
				"cannot deserialize materials: material id " .. record.id .. " conflicts with existing material '" .. existingByID.name .. "'",
				2
			)
		end
		if existingByName and existingByName.id ~= record.id then
			error(
				"cannot deserialize materials: material name '" .. record.name .. "' conflicts with existing material id " .. existingByName.id,
				2
			)
		end
		if existingByID then
			if not sameMaterialProperties(existingByID, record) then
				error(
					"cannot deserialize materials: material '" .. record.name .. "' conflicts with the existing material of the same id",
					2
				)
			end
		end
	end
	for i = 1, count do
		local record = parsed[i]
		if not materials[record.id] then
			materials[record.id] = record
			materials[record.name] = record
			materials[record] = record
			materialsList[#materialsList + 1] = record
			if record.id > materialLatestID then
				materialLatestID = record.id
			end
		end
	end
	if materialDefault == nil and defaultName ~= false then
		local defaultRecord = materials[defaultName]
		materialDefault = defaultRecord
		if TLP2D.Collider then
			TLP2D.Collider.DefaultMaterial = defaultRecord.id
		end
	end
	if physicsInternal then
		physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
	end
end
end



--#endregion

--#region Shape

--- Shape type enum and predefined-polygon registry. Polygon inputs must be
--- convex, non-degenerate and are normalized to counter-clockwise order.
TLP2D.Shape = {}

--- Shape type identifiers stored on colliders and triggers.
---@enum TLP2D.ShapeType
TLP2D.Shape.Type = {
	None = 0, -- no collision shape
	Circle = 1, -- circle with radius stored in shape data
	Rectangle = 2, -- rectangle with {width, height} shape data
	Polygon = 3, -- convex local-space vertex list
	Point = 4, -- zero-area point mass; shape data is 0
	Line = 5, -- zero-width segment {x1, y1, x2, y2} in local space
	Grid = 6, -- rectangular cell grid {width, height, rows, cols, cells}
}

local TLP2D_Shape_Type_None = TLP2D.Shape.Type.None
local TLP2D_Shape_Type_Circle = TLP2D.Shape.Type.Circle
local TLP2D_Shape_Type_Rectangle = TLP2D.Shape.Type.Rectangle
local TLP2D_Shape_Type_Polygon = TLP2D.Shape.Type.Polygon

local shapePredefinedPolygons = { __grids = {}, __gridLatestID = 0 }
local shapePredefinedPolygonID = 0

local function shapeCloneVertices(vertices)
	local clone = {}
	for i = 1, #vertices do
		local vertex = vertices[i]
		clone[i] = { vertex[1], vertex[2] }
	end
	return clone
end

local function shapeDistanceSquared(x1, y1, x2, y2)
	local dx, dy = x2 - x1, y2 - y1
	return dx * dx + dy * dy
end

--- Validate a convex polygon (either winding accepted), clone it and return
--- vertices in counter-clockwise order. Collinear consecutive edges are
--- allowed; duplicate points, non-finite coordinates, zero area and reflex
--- vertices are rejected.
local function shapeNormalizePolygonVertices(vertices, argIndex, argName, level)
	level = (level or 1) + 1
	if type(vertices) ~= "table" then
		error(string_format("bad argument #%d '%s': table expected got %s", argIndex, argName, type(vertices)), level)
	end
	local count = #vertices
	if count < 3 then
		error(string_format("bad argument #%d '%s': polygon vertices number must be at least 3", argIndex, argName), level)
	end
	local normalized = {}
	for i = 1, count do
		local vertex = vertices[i]
		if type(vertex) ~= "table" or not isNumber(vertex[1]) or not isNumber(vertex[2]) then
			error(
				string_format(
					"bad argument #%d '%s': vertex %d must be a table of two finite numbers",
					argIndex,
					argName,
					i
				),
				level
			)
		end
		normalized[i] = { vertex[1], vertex[2] }
	end
	for i = 1, count do
		local vertex1 = normalized[i]
		for j = i + 1, count do
			local vertex2 = normalized[j]
			if shapeDistanceSquared(vertex1[1], vertex1[2], vertex2[1], vertex2[2]) <= 1e-24 then
				error(
					string_format("bad argument #%d '%s': polygon contains duplicate vertices", argIndex, argName),
					level
				)
			end
		end
	end
	local area2 = collisionPolygonArea2(normalized)
	if not isNumber(area2) or math_abs(area2) <= polygonEpsilon then
		error(string_format("bad argument #%d '%s': polygon has zero area", argIndex, argName), level)
	end
	local windingSign = area2 > 0 and 1 or -1
	for i = 1, count do
		local vertex1 = normalized[i]
		local vertex2 = normalized[i == count and 1 or i + 1]
		local vertex3 = normalized[i == count - 1 and 1 or (i == count and 2 or i + 2)]
		local edge1X, edge1Y = vertex2[1] - vertex1[1], vertex2[2] - vertex1[2]
		local edge2X, edge2Y = vertex3[1] - vertex2[1], vertex3[2] - vertex2[2]
		local cross = edge1X * edge2Y - edge1Y * edge2X
		-- A star can turn the same way at every corner. Every vertex must
		-- lie on the inner side of every edge, including non-adjacent ones.
		for j = 1, count do
			local v = normalized[j]
			local side = edge1X * (v[2] - vertex1[2]) - edge1Y * (v[1] - vertex1[1])
			if side * windingSign < -polygonEpsilon then
				error(string_format("bad argument #%d '%s': polygon must be convex and have no self-intersections", argIndex, argName), level)
			end
		end
		if cross * windingSign < -polygonEpsilon or (math_abs(cross) <= polygonEpsilon and edge1X * edge2X + edge1Y * edge2Y < 0) then
			error(
				string_format("bad argument #%d '%s': polygon must be convex and have no self-intersections", argIndex, argName),
				level
			)
		end
	end
	if area2 < 0 then
		local reversed = {}
		for i = 1, count do
			reversed[i] = normalized[count - i + 1]
		end
		normalized = reversed
	end
	return normalized
end

--- Remove all predefined polygons and reset predefined-polygon IDs.
function TLP2D.Shape.reset()
	shapePredefinedPolygons = { __grids = {}, __gridLatestID = 0 }
	shapePredefinedPolygonID = 0
end

--- Register a reusable convex polygon under a unique string name. Vertex input
--- is validated, cloned and normalized to counter-clockwise winding.
---@param name string Unique non-empty identifier for the polygon.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in local space.
---@return integer predefPolygonID Positive predefined polygon ID (usable as a lookup key).
function TLP2D.Shape.predefinePolygon(name, vertices)
	if type(name) ~= "string" then
		error("bad argument #1 'name': string expected got " .. type(name), 2)
	end
	if shapePredefinedPolygons[name] then
		error(string_format("bad argument #1 'name': predefined polygon '%s' already exists", name), 2)
	end
	local normalized = shapeNormalizePolygonVertices(vertices, 2, "vertices", 2)
	local id = shapePredefinedPolygonID + 1
	shapePredefinedPolygonID = id
	local predefinedPolygon = {
		id = id,
		name = name,
		vertices = normalized,
	}
	shapePredefinedPolygons[id] = predefinedPolygon
	shapePredefinedPolygons[name] = predefinedPolygon
	return id
end

--- Return a detached counter-clockwise vertex copy of a predefined polygon.
---@param predefPolygon string|integer Predefined polygon name or numeric ID.
---@return TLP2D.Vertex[] vertices Cloned polygon vertices.
function TLP2D.Shape.getPredefinedPolygonVertices(predefPolygon)
	local data = shapePredefinedPolygons[predefPolygon]
	if data then
		return shapeCloneVertices(data.vertices)
	end
	error(
		string_format(
			"bad argument #1 'predefPolygon': predefined polygon %s does not exist",
			tostring(predefPolygon)
		),
		2
	)
end


local function shapeGridRegistry()
	local grids = shapePredefinedPolygons.__grids
	if not grids then
		grids = {}
		shapePredefinedPolygons.__grids = grids
	end
	return grids
end

local function shapeValidateGridInput(rows, cols, cells, name)
	if not isInteger(rows) or rows < 1 then
		error(string_format("bad argument #1 '%s': positive integer expected got %s", name, tostring(rows)), 3)
	end
	if not isInteger(cols) or cols < 1 then
		error(string_format("bad argument #2 '%s': positive integer expected got %s", name, tostring(cols)), 3)
	end
	if cols > math_floor(physicsInternal.MAX_GRID_CELLS / rows) then
		error(string_format("bad argument #1 '%s': grid has more than %d cells", name, physicsInternal.MAX_GRID_CELLS), 3)
	end
	if type(cells) ~= "table" then
		error(string_format("bad argument #3 '%s': table of booleans expected got %s", name, type(cells)), 3)
	end
	local total = rows * cols
	for key in pairs(cells) do
		if not isInteger(key) or key < 1 or key > total then
			error(string_format("bad argument #3 '%s': cells must be an array of %d booleans", name, total), 3)
		end
	end
	local copy = {}
	for i = 1, total do
		local value = cells[i]
		if type(value) ~= "boolean" then
			error(string_format("bad argument #3 '%s': cells must contain booleans only", name), 3)
		end
		copy[i] = value
	end
	return copy
end

--- Validate and normalize a predefined/inline grid payload.
--- Rows are ordered from top to bottom, columns from left to right.
function physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, argBase, argName)
	argBase = argBase or 3
	argName = argName or "shapeData"
	if not isNumber(width) or width <= 0 then
		error(string_format("bad argument #%d '%s': width must be a finite number greater than 0", argBase, argName), 2)
	end
	if not isNumber(height) or height <= 0 then
		error(string_format("bad argument #%d '%s': height must be a finite number greater than 0", argBase + 1, argName), 2)
	end
	if not isInteger(rows) or rows < 1 then
		error(string_format("bad argument #%d '%s': rows must be a positive integer", argBase + 2, argName), 2)
	end
	if not isInteger(cols) or cols < 1 then
		error(string_format("bad argument #%d '%s': cols must be a positive integer", argBase + 3, argName), 2)
	end
	if cols > math_floor(physicsInternal.MAX_GRID_CELLS / rows) then
		error(string_format("bad argument #%d '%s': grid has more than %d cells", argBase + 2, argName, physicsInternal.MAX_GRID_CELLS), 2)
	end
	local total = rows * cols
	if type(cells) ~= "table" then
		error(string_format("bad argument #%d '%s': cells must be a table of booleans", argBase + 4, argName), 2)
	end
	for key in pairs(cells) do
		if not isInteger(key) or key < 1 or key > total then
			error(string_format("bad argument #%d '%s': cells must be an array of %d booleans", argBase + 4, argName, total), 2)
		end
	end
	local copy = {}
	for i = 1, total do
		local value = cells[i]
		if type(value) ~= "boolean" then
			error(string_format("bad argument #%d '%s': cells must contain booleans only", argBase + 4, argName), 2)
		end
		copy[i] = value
	end
	return { width = width, height = height, rows = rows, cols = cols, cells = copy }
end
physicsInternal.MAX_GRID_CELLS = 65536

--- Register a reusable solid-cell grid. ID values are separate from polygon IDs.
---@param name string Unique non-empty identifier for the grid.
---@param rows integer Number of rows; positive integer.
---@param cols integer Number of columns; positive integer.
---@param cells boolean[] Row-major solid flags (first row is the top row).
---@return integer predefGridID Positive predefined grid ID or name lookup key.
function TLP2D.Shape.predefineGrid(name, rows, cols, cells)
	if type(name) ~= "string" then
		error("bad argument #1 'name': string expected got " .. type(name), 2)
	end
	local grids = shapeGridRegistry()
	if grids[name] then
		error(string_format("bad argument #1 'name': predefined grid '%s' already exists", name), 2)
	end
	local ok, copyOrError = pcall(shapeValidateGridInput, rows, cols, cells, "cells")
	if not ok then
		error(tostring(copyOrError):gsub("bad argument #%d+'cells':", "bad argument #%d 'cells':"), 2)
	end
	local id = (shapePredefinedPolygons.__gridLatestID or 0) + 1
	shapePredefinedPolygons.__gridLatestID = id
	local record = { id = id, name = name, rows = rows, cols = cols, cells = copyOrError }
	grids[id] = record
	grids[name] = record
	return id
end

--- Return the row and column count of a predefined grid.
---@param predefGrid string|integer Predefined grid name or numeric ID.
---@return integer rows
---@return integer cols
function TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local grids = shapeGridRegistry()
	local data = grids[predefGrid]
	if data then
		return data.rows, data.cols
	end
	error(
		string_format("bad argument #1 'predefGrid': predefined grid %s does not exist", tostring(predefGrid)),
		2
	)
end

--- Return a detached copy of a predefined grid's row-major solid flags.
---@param predefGrid string|integer Predefined grid name or numeric ID.
---@return boolean[] cells Copy of the boolean solid flags.
function TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local grids = shapeGridRegistry()
	local data = grids[predefGrid]
	if not data then
		error(
			string_format("bad argument #1 'predefGrid': predefined grid %s does not exist", tostring(predefGrid)),
			2
		)
	end
	local copy = {}
	for i = 1, #data.cells do
		copy[i] = data.cells[i]
	end
	return copy
end

do
	local function shapeSameVertices(a, b)
		if #a ~= #b then return false end
		for i = 1, #a do
			if a[i][1] ~= b[i][1] or a[i][2] ~= b[i][2] then return false end
		end
		return true
	end

	--- Serialize all predefined polygons into a portable literal string.
	---@return string buffer Serialized predefined polygon registry.
	function TLP2D.Shape.serialize()
		local records = {}
		for key, polygon in pairs(shapePredefinedPolygons) do
			if type(key) == "number" then
				records[#records + 1] = {
					id = polygon.id,
					name = polygon.name,
					vertices = shapeCloneVertices(polygon.vertices),
				}
			end
		end
		table_sort(records, function(a, b) return a.id < b.id end)
		local gridRecords = {}
		local grids = shapePredefinedPolygons.__grids or {}
		for key, grid in pairs(grids) do
			if type(key) == "number" then
				gridRecords[#gridRecords + 1] = {
					id = grid.id,
					name = grid.name,
					rows = grid.rows,
					cols = grid.cols,
					cells = grid.cells,
				}
			end
		end
		table_sort(gridRecords, function(a, b) return a.id < b.id end)
		return utilsEncodeLiteral({ version = 1, polygons = records, grids = gridRecords })
	end
	--- Merge a predefined polygon snapshot into the current registry.
	--- Existing polygons keep their IDs and names. Same ID/name with identical
	--- normalized vertices is idempotent; any conflict aborts atomically.
	---@param buffer string Serialized predefined polygon registry.
	function TLP2D.Shape.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
		end
		local okParse, decoded = pcall(utilsParseLiteral, buffer)
		if not okParse then
			error("cannot deserialize shapes: malformed serialized data", 2)
		end
		if type(decoded) ~= "table" then
			error("cannot deserialize shapes: envelope must be a table", 2)
		end
		for key in pairs(decoded) do
			if key ~= "version" and key ~= "polygons" and key ~= "grids" then
				error("cannot deserialize shapes: unknown envelope field '" .. tostring(key) .. "'", 2)
			end
		end
		if decoded.version ~= 1 then
			error("cannot deserialize shapes: unsupported serialized data version " .. tostring(decoded.version), 2)
		end
		local records = decoded.polygons
		if type(records) ~= "table" then
			error("cannot deserialize shapes: polygons must be an array", 2)
		end
		local count = 0
		for key in pairs(records) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize shapes: polygons must be an array", 2)
			end
			count = count + 1
		end
		for i = 1, count do
			if records[i] == nil then
				error("cannot deserialize shapes: polygons must be a contiguous array", 2)
			end
		end
		local parsed = {}
		local seenIDs, seenNames = {}, {}
		for i = 1, count do
			local record = records[i]
			if type(record) ~= "table" then
				error("cannot deserialize shapes: polygon #" .. i .. " must be a table", 2)
			end
			for key in pairs(record) do
				if key ~= "id" and key ~= "name" and key ~= "vertices" then
					error("cannot deserialize shapes: polygon #" .. i .. " has unknown field '" .. tostring(key) .. "'", 2)
				end
			end
			local id = record.id
			if not isInteger(id) or id < 1 then
				error("cannot deserialize shapes: polygon #" .. i .. " has an invalid id", 2)
			end
			local name = record.name
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize shapes: polygon #" .. i .. " has an invalid name", 2)
			end
			if seenIDs[id] then
				error("cannot deserialize shapes: duplicate polygon id " .. id, 2)
			end
			if seenNames[name] then
				error("cannot deserialize shapes: duplicate polygon name '" .. name .. "'", 2)
			end
			local okNormalize, normalized = pcall(shapeNormalizePolygonVertices, record.vertices, 1, "vertices", 0)
			if not okNormalize then
				error("cannot deserialize shapes: polygon #" .. i .. " is invalid: " .. tostring(normalized), 2)
			end
			seenIDs[id], seenNames[name] = true, true
			parsed[i] = { id = id, name = name, vertices = normalized }
		end
		for i = 1, count do
			local record = parsed[i]
			local existingByID = shapePredefinedPolygons[record.id]
			local existingByName = shapePredefinedPolygons[record.name]
			if existingByID and existingByID.name ~= record.name then
				error("cannot deserialize shapes: polygon id " .. record.id .. " conflicts with existing polygon '" .. existingByID.name .. "'", 2)
			end
			if existingByName and existingByName.id ~= record.id then
				error("cannot deserialize shapes: polygon name '" .. record.name .. "' conflicts with existing polygon id " .. existingByName.id, 2)
			end
			if existingByID and not shapeSameVertices(existingByID.vertices, record.vertices) then
				error("cannot deserialize shapes: polygon '" .. record.name .. "' conflicts with the existing polygon of the same id", 2)
			end
		end
		local gridRecords = decoded.grids
		if gridRecords == nil then gridRecords = {} end
		if type(gridRecords) ~= "table" then
			error("cannot deserialize shapes: grids must be an array", 2)
		end
		local gridCount = 0
		for key in pairs(gridRecords) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize shapes: grids must be an array", 2)
			end
			gridCount = gridCount + 1
		end
		for i = 1, gridCount do
			if gridRecords[i] == nil then
				error("cannot deserialize shapes: grids must be a contiguous array", 2)
			end
		end
		local parsedGrids = {}
		local seenGridIDs, seenGridNames = {}, {}
		for i = 1, gridCount do
			local record = gridRecords[i]
			if type(record) ~= "table" then
				error("cannot deserialize shapes: grid #" .. i .. " must be a table", 2)
			end
			for key in pairs(record) do
				if key ~= "id" and key ~= "name" and key ~= "rows" and key ~= "cols" and key ~= "cells" then
					error("cannot deserialize shapes: grid #" .. i .. " has unknown field '" .. tostring(key) .. "'", 2)
				end
			end
			local id = record.id
			if not isInteger(id) or id < 1 then
				error("cannot deserialize shapes: grid #" .. i .. " has an invalid id", 2)
			end
			local name = record.name
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize shapes: grid #" .. i .. " has an invalid name", 2)
			end
			if seenGridIDs[id] then
				error("cannot deserialize shapes: duplicate grid id " .. id, 2)
			end
			if seenGridNames[name] then
				error("cannot deserialize shapes: duplicate grid name '" .. name .. "'", 2)
			end
			local okGrid, normalizedCells = pcall(shapeValidateGridInput, record.rows, record.cols, record.cells, "cells")
			if not okGrid then
				error("cannot deserialize shapes: grid #" .. i .. " is invalid: " .. tostring(normalizedCells), 2)
			end
			seenGridIDs[id], seenGridNames[name] = true, true
			parsedGrids[i] = { id = id, name = name, rows = record.rows, cols = record.cols, cells = normalizedCells }
		end
		local grids = shapeGridRegistry()
		for i = 1, gridCount do
			local record = parsedGrids[i]
			local existingByID = grids[record.id]
			local existingByName = grids[record.name]
			if existingByID and existingByID.name ~= record.name then
				error("cannot deserialize shapes: grid id " .. record.id .. " conflicts with existing grid '" .. existingByID.name .. "'", 2)
			end
			if existingByName and existingByName.id ~= record.id then
				error("cannot deserialize shapes: grid name '" .. record.name .. "' conflicts with existing grid id " .. existingByName.id, 2)
			end
			if existingByID then
				if existingByID.rows ~= record.rows or existingByID.cols ~= record.cols then
					error("cannot deserialize shapes: grid '" .. record.name .. "' conflicts with the existing grid of the same id", 2)
				end
				for j = 1, #record.cells do
					if existingByID.cells[j] ~= record.cells[j] then
						error("cannot deserialize shapes: grid '" .. record.name .. "' conflicts with the existing grid of the same id", 2)
					end
				end
			end
		end
		for i = 1, count do
			local record = parsed[i]
			if not shapePredefinedPolygons[record.id] then
				shapePredefinedPolygons[record.id] = record
				shapePredefinedPolygons[record.name] = record
				if record.id > shapePredefinedPolygonID then
					shapePredefinedPolygonID = record.id
				end
			end
		end
		for i = 1, gridCount do
			local record = parsedGrids[i]
			if not grids[record.id] then
				grids[record.id] = record
				grids[record.name] = record
				if record.id > (shapePredefinedPolygons.__gridLatestID or 0) then
					shapePredefinedPolygons.__gridLatestID = record.id
				end
			end
		end
	end
end
--#endregion

--#region Layer

--- Layer registry and hybrid numeric/string layer masks.
--- The first 32 registered layers map to bit32 bits; later layers map to their
--- names. Collision filtering compares mask values only ([0] bitmask plus
--- string set intersection). Integer-only filters use the fast bit path; the
--- filter switches to the hybrid path once strings are introduced.
TLP2D.Layer = {}

do
	local hybridMode = false
	local layerCount = 0
	local layersByID = {}
	local layersByName = {}
	local MAX_MASK = 4294967296

	local function bitOverlapBuilder()
		local ok, lib = pcall(function()
			---@diagnostic disable-next-line: undefined-field
			return _G.bit32
		end)
		if ok and type(lib) == "table" and type(lib.band) == "function" then
			local band = lib.band
			return function(a, b) return band(a, b) ~= 0 end
		end
		ok, lib = pcall(function()
			---@diagnostic disable-next-line: undefined-field
			return _G.bit
		end)
		if ok and type(lib) == "table" and type(lib.band) == "function" then
			local band = lib.band
			return function(a, b) return band(a, b) ~= 0 end
		end
		local nibble = {}
		for a = 0, 15 do
			local row = {}
			nibble[a] = row
			for b = 0, 15 do
				local hit = false
				for k = 0, 3 do
					local bitValue = 2 ^ k
					if math_floor(a / bitValue) % 2 == 1 and math_floor(b / bitValue) % 2 == 1 then
						hit = true
						break
					end
				end
				row[b] = hit
			end
		end
		return function(a, b)
			while a > 0 and b > 0 do
				if nibble[a % 16][b % 16] then
					return true
				end
				a = math_floor(a / 16)
				b = math_floor(b / 16)
			end
			return false
		end
	end

	local bitMaskOverlap = bitOverlapBuilder()
	local function fastOverlap(a, b)
		return bitMaskOverlap(a, b)
	end
	local function hybridOverlap(maskA, maskB)
		local bitsA, listA, bitsB, listB
		if type(maskA) == "number" then
			bitsA, listA = maskA, nil
		else
			bitsA, listA = maskA[0] or 0, maskA
		end
		if type(maskB) == "number" then
			bitsB, listB = maskB, nil
		else
			bitsB, listB = maskB[0] or 0, maskB
		end
		if bitsA ~= 0 and bitsB ~= 0 and bitMaskOverlap(bitsA, bitsB) then
			return true
		end
		if listA and listB then
			for i = 1, #listA do
				if listB[listA[i]] then
					return true
				end
			end
		end
		return false
	end
	local function maskOverlap(a, b)
		if type(a) ~= "number" or type(b) ~= "number" then
			return hybridOverlap(a, b)
		end
		if hybridMode then
			return hybridOverlap(a, b)
		end
		return fastOverlap(a, b)
	end
	local function enableHybrid()
		if not hybridMode then
			hybridMode = true
		end
	end

	local function cloneMask(mask)
		if type(mask) == "number" then
			return mask
		end
		local copy = {}
		if mask[0] and mask[0] ~= 0 then
			copy[0] = mask[0]
		end
		for i = 1, #mask do
			local name = mask[i]
			copy[i] = name
			copy[name] = true
		end
		return copy
	end

	local function normalizeMask(mask, argIndex, argName, level)
		if type(mask) == "number" then
			if not isInteger(mask) then
				error(string_format("bad argument #%d '%s': integer layer mask or table expected", argIndex, argName), level)
			end
			return mask % MAX_MASK
		end
		if type(mask) ~= "table" then
			error(
				string_format(
					"bad argument #%d '%s': integer layer mask or table expected got %s",
					argIndex,
					argName,
					type(mask)
				),
				level
			)
		end
		local bits = 0
		local entries = {}
		local maxIndex = 0
		local arrayCount = 0
		local setSeen = {}
		for key, value in pairs(mask) do
			if type(key) == "number" then
				if not isInteger(key) or key < 0 then
					error(string_format("bad argument #%d '%s': invalid layer mask key %s", argIndex, argName, tostring(key)), level)
				end
				if key == 0 then
					if not isInteger(value) then
						error(string_format("bad argument #%d '%s': layer mask [0] must be an integer", argIndex, argName), level)
					end
					bits = value % MAX_MASK
				else
					if type(value) ~= "string" or value == "" then
						error(string_format("bad argument #%d '%s': layer mask array entries must be non-empty strings", argIndex, argName), level)
					end
					entries[key] = value
					arrayCount = arrayCount + 1
					if key > maxIndex then
						maxIndex = key
					end
				end
			elseif type(key) == "string" then
				if value ~= true or key == "" then
					error(string_format("bad argument #%d '%s': layer mask fields must be name = true", argIndex, argName), level)
				end
				setSeen[key] = true
			else
				error(string_format("bad argument #%d '%s': invalid layer mask key type %s", argIndex, argName, type(key)), level)
			end
		end
		if arrayCount ~= maxIndex then
			error(string_format("bad argument #%d '%s': layer mask string array must be contiguous", argIndex, argName), level)
		end
		local seenNames = {}
		local normalized = {}
		local hasStrings = false
		for i = 1, maxIndex do
			local name = entries[i]
			if seenNames[name] then
				error(string_format("bad argument #%d '%s': duplicate layer name '%s'", argIndex, argName, name), level)
			end
			if setSeen[name] ~= true then
				error(string_format("bad argument #%d '%s': layer mask name '%s' is missing its set field", argIndex, argName, name), level)
			end
			seenNames[name] = true
			normalized[i] = name
			normalized[name] = true
			hasStrings = true
		end
		for name in pairs(setSeen) do
			if not seenNames[name] then
				error(string_format("bad argument #%d '%s': layer mask set field '%s' is missing from the string array", argIndex, argName, name), level)
			end
		end
		if bits ~= 0 then
			normalized[0] = bits
		end
		if hasStrings then
			enableHybrid()
		end
		return normalized
	end

	local function resolveRecord(layerIDOrName, argIndex, argName, level)
		local record
		if type(layerIDOrName) == "string" then
			record = layersByName[layerIDOrName]
		elseif type(layerIDOrName) == "number" then
			record = layersByID[layerIDOrName]
		end
		if not record then
			error(
				string_format("bad argument #%d '%s': layer %s does not exist", argIndex, argName, tostring(layerIDOrName)),
				level
			)
		end
		return record
	end

	local function maskFromLayerRecord(record)
		if type(record.mask) == "number" then
			return record.mask
		end
		return { record.name, [record.name] = true }
	end

	local function masksEqual(a, b)
		if a == b then
			return true
		end
		local bitsA, listA, bitsB, listB
		if type(a) == "number" then
			bitsA, listA = a, nil
		else
			bitsA, listA = a[0] or 0, a
		end
		if type(b) == "number" then
			bitsB, listB = b, nil
		else
			bitsB, listB = b[0] or 0, b
		end
		if bitsA ~= bitsB then
			return false
		end
		local countA = listA and #listA or 0
		local countB = listB and #listB or 0
		if countA ~= countB then
			return false
		end
		if countA > 0 then
			for i = 1, countA do
				if not listB[listA[i]] then
					return false
				end
			end
		end
		return true
	end

	local function findLayerIDByMask(mask)
		for i = 1, layerCount do
			local record = layersByID[i]
			if masksEqual(mask, maskFromLayerRecord(record)) then
				return record.id
			end
		end
		return nil
	end

	function TLP2D.Layer.register(layerName)
		if type(layerName) ~= "string" or layerName == "" then
			error("bad argument #1 'layerName': non-empty string expected got " .. type(layerName), 2)
		end
		if layersByName[layerName] then
			error(string_format("bad argument #1 'layerName': layer '%s' already exists", layerName), 2)
		end
		layerCount = layerCount + 1
		local mask
		if layerCount <= 32 then
			mask = 2 ^ (layerCount - 1)
		else
			mask = layerName
			enableHybrid()
		end
		local record = { id = layerCount, name = layerName, mask = mask }
		layersByID[layerCount] = record
		layersByName[layerName] = record
		return record.id, record.mask
	end

	function TLP2D.Layer.getCount()
		return layerCount
	end

	function TLP2D.Layer.getNames()
		local names = {}
		for i = 1, layerCount do
			names[i] = layersByID[i].name
		end
		return names
	end

	function TLP2D.Layer.contains(layerIDOrName)
		if type(layerIDOrName) == "string" then
			return layersByName[layerIDOrName] ~= nil
		elseif type(layerIDOrName) == "number" then
			return layersByID[layerIDOrName] ~= nil
		end
		return false
	end

	function TLP2D.Layer.getMask(layerIDOrName)
		local record = resolveRecord(layerIDOrName, 1, "layerIDOrName", 2)
		return record.mask
	end

	function TLP2D.Layer.reset()
		layerCount = 0
		layersByID = {}
		layersByName = {}
		-- Existing collider/trigger masks are intentionally left untouched;
		-- layer IDs may be reused after reset and stale masks are undefined.
	end

	--- Serialize the complete layer registry into a portable literal string.
	--- The format is a versioned table: { version = 1, layers = { name1, ... } }.
	---@return string buffer Serialized layer registry.
	function TLP2D.Layer.serialize()
		local names = {}
		for i = 1, layerCount do
			names[i] = layersByID[i].name
		end
		return utilsEncodeLiteral({ version = 1, layers = names })
	end

	--- Merge a layer registry snapshot into the current registry.
	--- Existing layers keep their IDs. An existing ID with a different name or
	--- an existing name at a different ID is a conflict and aborts atomically.
	--- New trailing layers are appended in order.
	---@param buffer string Serialized layer registry.
	function TLP2D.Layer.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
		end
		local okParse, decoded = pcall(utilsParseLiteral, buffer)
		if not okParse then
			error("cannot deserialize layers: malformed serialized data", 2)
		end
		if type(decoded) ~= "table" then
			error("cannot deserialize layers: envelope must be a table", 2)
		end
		for key in pairs(decoded) do
			if key ~= "version" and key ~= "layers" then
				error("cannot deserialize layers: unknown envelope field '" .. tostring(key) .. "'", 2)
			end
		end
		if decoded.version ~= 1 then
			error("cannot deserialize layers: unsupported serialized data version " .. tostring(decoded.version), 2)
		end
		local records = decoded.layers
		if type(records) ~= "table" then
			error("cannot deserialize layers: layers must be an array", 2)
		end
		local count = 0
		for key in pairs(records) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize layers: layers must be an array", 2)
			end
			count = count + 1
		end
		for i = 1, count do
			if records[i] == nil then
				error("cannot deserialize layers: layers must be a contiguous array", 2)
			end
		end
		local names = {}
		local seenNames = {}
		for i = 1, count do
			local name = records[i]
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize layers: layer #" .. i .. " must be a non-empty string", 2)
			end
			if seenNames[name] then
				error("cannot deserialize layers: duplicate layer name '" .. name .. "'", 2)
			end
			seenNames[name] = true
			names[i] = name
		end
		-- Validate the whole merge before mutating the registry.
		for i = 1, count do
			local name = names[i]
			local existingByID = layersByID[i]
			if existingByID and existingByID.name ~= name then
				error(
					"cannot deserialize layers: layer id " .. i .. " conflicts with existing layer '" .. existingByID.name .. "'",
					2
				)
			end
			local existingByName = layersByName[name]
			if existingByName and existingByName.id ~= i then
				error(
					"cannot deserialize layers: layer name '" .. name .. "' conflicts with existing layer id " .. existingByName.id,
					2
				)
			end
		end
		for i = 1, count do
			if layersByID[i] == nil then
				TLP2D.Layer.register(names[i])
			end
		end
	end

	physicsInternal.layerCloneMask = cloneMask
	physicsInternal.layerNormalizeMask = normalizeMask
	physicsInternal.layerResolveRecord = resolveRecord
	physicsInternal.layerMaskFromLayerRecord = maskFromLayerRecord
	physicsInternal.layerFindLayerIDByMask = findLayerIDByMask
	physicsInternal.layerMaskOverlap = maskOverlap
end

--#endregion
