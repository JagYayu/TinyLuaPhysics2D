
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

	-- Index full-step swept intervals on the axis with the wider spread. The
	-- solver only shortens paths, so the index stays conservative on retries.
	-- Indices refer to scratchMovers positions to preserve original pair order.
	local order, lo, hi, prefix, matches = {}, {}, {}, {}, {}
	local useX, indexed
	local function earlier(i, j)
		if lo[i] == lo[j] then return i < j end
		return lo[i] < lo[j]
	end

	local function indexSweeps(count, ccdCount)
		indexed = count >= 16 and ccdCount >= 4
		if not indexed then return end
		local left, right, bottom, top = math_huge, -math_huge, math_huge, -math_huge
		for i = 1, count do
			local id = scratchMovers[i]
			left, right = math_min(left, startX[id]), math_max(right, startX[id])
			bottom, top = math_min(bottom, startY[id]), math_max(top, startY[id])
		end
		useX = right - left >= top - bottom
		local starts, deltas = useX and startX or startY, useX and deltaX or deltaY
		for i = #order, count + 1, -1 do order[i] = nil end
		for i = 1, count do
			local id = scratchMovers[i]
			local a, b = starts[id], starts[id] + deltas[id]
			order[i] = i
			lo[i] = math_min(a, b) - bodyRMax[id]
			hi[i] = math_max(a, b) + bodyRMax[id]
		end
		table_sort(order, earlier)
		local farthest = -math_huge
		for i = 1, count do
			farthest = math_max(farthest, hi[order[i]])
			prefix[i] = farthest
		end
	end

	local function collectSweeps(world, n, minX, minY, maxX, maxY, cid, stamp, count)
		local first, last = 1, n
		if indexed then
			local low, high = useX and minX or minY, useX and maxX or maxY
			local after = n + 1
			while first < after do
				local mid = math_floor((first + after) / 2)
				if prefix[mid] < low then first = mid + 1 else after = mid end
			end
			local found = 0
			for i = first, n do
				local rank = order[i]
				if lo[rank] > high then break end
				if hi[rank] >= low then
					found = found + 1
					matches[found] = rank
				end
			end
			for i = #matches, found + 1, -1 do matches[i] = nil end
			if found > 1 then table_sort(matches) end
			last = found
		end
		for i = 1, last do
			local id = scratchMovers[indexed and matches[i] or i]
			local x, y, r = startX[id], startY[id], bodyRMax[id]
			local ex, ey = x + deltaX[id], y + deltaY[id]
			if minX <= math_max(x, ex) + r and math_min(x, ex) - r <= maxX
				and minY <= math_max(y, ey) + r and math_min(y, ey) - r <= maxY then
				local ids = world.bodyCaches[id].colliderIDs
				for k = 1, #ids do
					count = addCCDCandidate(ids[k], cid, stamp, count, world.collidersData, world.colliderCaches)
				end
			end
		end
		return count
	end

	local function step(worldData, deltaTime)
		if scratchDirty then clearScratch() end
		local bodiesData = worldData.bodiesData
		local bodyCaches = worldData.bodyCaches
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		stampCounter = stampCounter + 1
		local stamp = stampCounter
		local moverCount = 0
		local movers = scratchMovers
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
					prepareBody(worldData, bodyID, deltaTime, stamp)
					moverStamp[bodyID] = stamp
					moverCount = moverCount + 1
					movers[moverCount] = bodyID
				end
			end
		end
		if moverCount == 0 then return end
		scratchDirty = true
		-- Include the swept bounds of other moving bodies. Querying only their
		-- final AABBs misses perpendicular crossings within the same step.
		local movingCount = moverCount
		for group = 1, 2 do
			local ids = group == 1 and dynamicBodyIDs or kinematicBodyIDs
			for i = 1, #ids do
				local id = ids[i]
				local data = bodiesData[id]
				if moverStamp[id] ~= stamp and (data[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
					or data[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0 or data[BODY_DATA_ANGULAR_VELOCITY] ~= 0)
					and physicsInternal.bodyHasShapedCollider(bodyCaches[id]) then
					prepareBody(worldData, id, deltaTime, stamp)
					movingCount = movingCount + 1
					movers[movingCount] = id
				end
			end
		end
		indexSweeps(movingCount, moverCount)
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
							candidateCount = collectSweeps(worldData, movingCount, aMinX, aMinY, aMaxX, aMaxY, colliderIDA, cstamp, candidateCount)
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
										if bodyIDB ~= bodyIDA and physicsInternal.jointsAllowCollision(worldData, bodyIDA, bodyIDB) then
											local otherIsMover = moverStamp[bodyIDB] == stamp
											if (not otherIsMover) or bodyIDB > bodyIDA then
												if
													physicsInternal.pairAllowed(worldData, "collider", colliderIDA, colliderIDB,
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
															if hit < fraction[bodyIDB] then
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
		for mi = 1, movingCount do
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
