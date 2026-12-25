--#region Raycast queries

(function()
	local math_abs, math_cos, math_sin, math_sqrt, math_huge, math_min, math_max = math.abs, math.cos, math.sin, math.sqrt, math.huge, math.min, math.max
	local layerMaskOverlap = physicsInternal.layerMaskOverlap
	local layerNormalizeMask = physicsInternal.layerNormalizeMask
	local colliderEnsureTransform = physicsInternal.colliderEnsureTransform
	local triggerEnsureTransform = physicsInternal.triggerEnsureTransform
	local dynTreeQueryInto = physicsInternal.dynTreeQueryInto

	local function newWorkspace()
		return {
			inUse = false,
			stack = {},
			results = {},
			hitIDs = {},
			hitFracs = {},
			hitKinds = {},
			hitX = {},
			hitY = {},
			hitNX = {},
			hitNY = {},
			hitCount = 0,
			dedupeSeen = {},
			dedupeStamp = 0,
			spatialScratch = { seen = {}, stamp = 0 },
		}
	end

	local function workspaceFor(worldData)
		local ws = worldData.rayWorkspace
		if not ws then
			ws = newWorkspace()
			worldData.rayWorkspace = ws
		end
		if ws.inUse then
			ws = newWorkspace()
		end
		ws.inUse = true
		return ws
	end

	local function resetWorkspace(ws)
		-- Hit arrays are parallel scratch storage; only hitCount bounds valid entries.
		-- Keeping the array slots avoids table regrowth (allocations) on every query.
		ws.hitCount = 0
	end

	local function rayCircle(ox, oy, dx, dy, maxT, cx, cy, radius)
		local mx, my = ox - cx, oy - cy
		local c = mx * mx + my * my - radius * radius
		if c <= 0 then
			local l = math_sqrt(mx * mx + my * my)
			if l > 1e-12 then
				return 0, mx / l, my / l
			end
			return 0, -dx, -dy
		end
		local b = mx * dx + my * dy
		local disc = b * b - c
		if disc < 0 then return nil end
		local t = -b - math_sqrt(disc)
		if t < 0 or t > maxT then return nil end
		local hx, hy = ox + dx * t, oy + dy * t
		local l = math_sqrt((hx - cx) * (hx - cx) + (hy - cy) * (hy - cy))
		if l <= 1e-12 then return nil end
		return t, (hx - cx) / l, (hy - cy) / l
	end

	local function rayConvexPolygon(ox, oy, dx, dy, maxT, vertices, count)
		local tEnter, tExit = 0, maxT
		local nx, ny = 0, 0
		local inside = true
		for i = 1, count do
			local a = vertices[i]
			local b = vertices[i == count and 1 or i + 1]
			local ex, ey = b[1] - a[1], b[2] - a[2]
			-- CCW edges keep the interior on the left: cross(edge, p-a) >= 0.
			local s0 = ex * (oy - a[2]) - ey * (ox - a[1])
			if s0 < 0 then inside = false end
			local sd = ex * dy - ey * dx
			if math_abs(sd) <= 1e-14 then
				if s0 < -1e-9 then return nil end
			else
				local t = -s0 / sd
				if sd > 0 then
					if t > tEnter then
						tEnter = t
						local l = math_sqrt(ex * ex + ey * ey)
						nx, ny = ey / l, -ex / l
					end
				else
					if t < tExit then tExit = t end
				end
				if tEnter > tExit + 1e-12 then return nil end
			end
		end
		if inside then return 0, -dx, -dy end
		if nx == 0 and ny == 0 then return nil end
		if tEnter < 0 then tEnter = 0 end
		if tEnter > maxT or tEnter > tExit + 1e-9 then return nil end
		return tEnter, nx, ny
	end

	local function raySegment(ox, oy, dx, dy, maxT, x1, y1, x2, y2)
		local sx, sy = x2 - x1, y2 - y1
		local den = dx * sy - dy * sx
		if math_abs(den) <= 1e-14 then
			-- Collinear overlap: report the nearest point on the segment.
			local cross = sx * (oy - y1) - sy * (ox - x1)
			if math_abs(cross) > 1e-9 * math_max(1, math_sqrt(sx * sx + sy * sy)) then return nil end
			local t = (x1 - ox) * dx + (y1 - oy) * dy
			local t2 = (x2 - ox) * dx + (y2 - oy) * dy
			local lo, hi = math_min(t, t2), math_max(t, t2)
			if hi < 0 or lo > maxT then return nil end
			if lo < 0 then lo = 0 end
			return lo, -dx, -dy
		end
		local qx, qy = x1 - ox, y1 - oy
		local t = (qx * sy - qy * sx) / den
		local u = (qx * dy - qy * dx) / den
		if t < 0 or t > maxT or u < -1e-9 or u > 1 + 1e-9 then return nil end
		local l = math_sqrt(sx * sx + sy * sy)
		if l <= 1e-12 then return nil end
		-- Face the ray origin for stable double-sided line queries.
		local nx, ny = -sy / l, sx / l
		if nx * dx + ny * dy > 0 then nx, ny = -nx, -ny end
		return t, nx, ny
	end

	local function slabRay(ox, oy, dx, dy, maxT, minX, minY, maxX, maxY)
		local tEnter, tExit = 0, maxT
		local nx, ny = 0, 0
		if math_abs(dx) <= 1e-14 then
			if ox < minX or ox > maxX then return nil end
		else
			local t1, t2 = (minX - ox) / dx, (maxX - ox) / dx
			if t1 > t2 then t1, t2 = t2, t1 end
			if t1 > tEnter then tEnter = t1; nx, ny = dx > 0 and -1 or 1, 0 end
			if t2 < tExit then tExit = t2 end
			if tEnter > tExit + 1e-12 then return nil end
		end
		if math_abs(dy) <= 1e-14 then
			if oy < minY or oy > maxY then return nil end
		else
			local t1, t2 = (minY - oy) / dy, (maxY - oy) / dy
			if t1 > t2 then t1, t2 = t2, t1 end
			if t1 > tEnter then tEnter = t1; nx, ny = 0, dy > 0 and -1 or 1 end
			if t2 < tExit then tExit = t2 end
			if tEnter > tExit + 1e-12 then return nil end
		end
		if tEnter < 0 then tEnter = 0 end
		if tEnter > maxT or tExit < 0 then return nil end
		if nx == 0 and ny == 0 then nx, ny = -dx, -dy end
		return tEnter, nx, ny
	end

	local function rayGrid(shapeData, cache, ox, oy, dx, dy, maxT)
		local width, height = shapeData.width, shapeData.height
		local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
		local cosR, sinR = math_cos(cache.worldRotation), math_sin(cache.worldRotation)
		local rx, ry = ox - cache.worldX, oy - cache.worldY
		local lox, loy = rx * cosR + ry * sinR, -rx * sinR + ry * cosR
		local ldx, ldy = dx * cosR + dy * sinR, -dx * sinR + dy * cosR
		local halfW, halfH = width * 0.5, height * 0.5
		local gridHit = slabRay(lox, loy, ldx, ldy, maxT, -halfW, -halfH, halfW, halfH)
		if not gridHit then return nil end
		-- Limit the candidate window to the part of the ray inside the grid AABB.
		local gx = lox + ldx * maxT
		local gy = loy + ldy * maxT
		if maxT == math_huge then
			-- Compute the exit t from the slab bounds for an unbounded ray.
			local tx = math_huge
			local ty = math_huge
			if math_abs(ldx) > 1e-14 then tx = (ldx > 0 and halfW or -halfW) - lox; tx = tx / ldx end
			if math_abs(ldy) > 1e-14 then ty = (ldy > 0 and halfH or -halfH) - loy; ty = ty / ldy end
			local endT = math_min(tx, ty)
			if endT < 0 then endT = 0 end
			if endT == math_huge then endT = 0 end
			gx, gy = lox + ldx * endT, loy + ldy * endT
		end
		local minX, maxX = math_min(lox, gx), math_max(lox, gx)
		local minY, maxY = math_min(loy, gy), math_max(loy, gy)
		local cw, ch = width / cols, height / rows
		local c0 = math_max(0, math.floor((minX + halfW) / cw))
		local c1 = math_min(cols - 1, math.floor((maxX + halfW) / cw))
		local topY, bottomY = halfH - minY, halfH - maxY
		local r0 = math_max(0, math.floor((bottomY) / ch))
		local r1 = math_min(rows - 1, math.floor((topY) / ch))
		if c1 < c0 or r1 < r0 then return nil end
		local bestT, bestNX, bestNY = nil, nil, nil
		local bestLX, bestLY = nil, nil
		for r = r0, r1 do
			local cellTop = halfH - r * ch
			local cellBottom = cellTop - ch
			for c = c0, c1 do
				if cells[r * cols + c + 1] then
					local cellLeft = -halfW + c * cw
					local cellRight = cellLeft + cw
					local t, nx, ny = slabRay(lox, loy, ldx, ldy, maxT, cellLeft, cellBottom, cellRight, cellTop)
					if t and (not bestT or t < bestT - 1e-12) then
						bestT, bestNX, bestNY = t, nx, ny
						bestLX, bestLY = lox + ldx * t, loy + ldy * t
						if t <= 0 then break end
					end
				end
			end
			if bestT and bestT <= 0 then break end
		end
		if not bestT then return nil end
		local wnx = bestNX * cosR - bestNY * sinR
		local wny = bestNX * sinR + bestNY * cosR
		local wx = cache.worldX + bestLX * cosR - bestLY * sinR
		local wy = cache.worldY + bestLX * sinR + bestLY * cosR
		return bestT, wnx, wny, wx, wy
	end

	local function rayShape(shape, shapeData, cache, ox, oy, dx, dy, maxT)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Circle then
			if type(shapeData) ~= "number" or shapeData <= 0 then return nil end
			local t, nx, ny = rayCircle(ox, oy, dx, dy, maxT, cache.worldX, cache.worldY, shapeData)
			if not t then return nil end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Point then
			local px, py = cache.worldX, cache.worldY
			local vx, vy = px - ox, py - oy
			local t = vx * dx + vy * dy
			if t < 0 or t > maxT then return nil end
			local cross = math_abs(vx * dy - vy * dx)
			if cross > 1e-9 * math_max(1, t) then return nil end
			return t, -dx, -dy, px, py
		elseif shape == shapeType.Line then
			local v = cache.transformedVertices
			if not v[1] or not v[2] then return nil end
			local t, nx, ny = raySegment(ox, oy, dx, dy, maxT, v[1][1], v[1][2], v[2][1], v[2][2])
			if not t then return nil end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Rectangle or shape == shapeType.Polygon then
			local v = cache.transformedVertices
			local count = #v
			if count < 3 then return nil end
			local t, nx, ny = rayConvexPolygon(ox, oy, dx, dy, maxT, v, count)
			if not t then return nil end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Grid then
			if type(shapeData) ~= "table" then return nil end
			return rayGrid(shapeData, cache, ox, oy, dx, dy, maxT)
		end
		return nil
	end

	local function maskAllows(queryMask, queryAll, targetMask)
		if queryAll then return true end
		return layerMaskOverlap(queryMask, targetMask)
	end

	local function rayConsider(ws, t, nx, ny, hx, hy, kind, id, needAll)
		if t == nil then return end
		if needAll then
			local n = ws.hitCount + 1
			ws.hitCount = n
			ws.hitIDs[n] = id
			ws.hitFracs[n] = t
			ws.hitKinds[n] = kind
			ws.hitX[n] = hx
			ws.hitY[n] = hy
			ws.hitNX[n] = nx
			ws.hitNY[n] = ny
		end
		if not ws.bestT or t < ws.bestT - 1e-12 then
			ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID = t, nx, ny, hx, hy, kind, id
		end
	end

	local function rayConsiderElement(ws, element, collidersData, colliderCaches, queryMask, queryAll, ox, oy, dx, dy, maxT, needAll, stamp)
		local colliderID = element.customData
		local seen = ws.dedupeSeen
		if seen[colliderID] == stamp then
			return 0
		end
		seen[colliderID] = stamp
		local colliderData = collidersData[colliderID]
		if colliderData then
			local bodyID = colliderData[COLLIDER_DATA_BODY]
			local shape = colliderData[COLLIDER_DATA_SHAPE]
			if bodyID ~= 0 and shape ~= TLP2D.Shape.Type.None and maskAllows(queryMask, queryAll, colliderData[COLLIDER_DATA_LAYER_MASK]) then
				local cache = colliderCaches[colliderID]
				if cache then
					colliderEnsureTransform(colliderData, cache)
					local hit, nx, ny, hx, hy = rayShape(shape, colliderData[COLLIDER_DATA_SHAPE_DATA], cache, ox, oy, dx, dy, maxT)
					if hit then
						rayConsider(ws, hit, nx, ny, hx, hy, "collider", colliderID, needAll)
					end
				end
			end
		end
		return 1
	end

	-- The implementation above is split into query engine functions to keep
	-- each helper small and avoid temporary per-hit tables.
	local function queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, collideColliders, collideTriggers, needAll, wantDetails)
		local queryAll = queryMask == -1
		local queryT = maxT == math_huge and 1e30 or maxT
		local ws = workspaceFor(worldData)
		resetWorkspace(ws)
		ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID = nil, nil, nil, nil, nil, nil, nil

		if collideColliders then
			local tree = worldData.broadphaseTree
			local spatialHashMap = worldData.spatialHashMap
			local ex, ey = ox + dx * queryT, oy + dy * queryT
			local minX, maxX = math_min(ox, ex), math_max(ox, ex)
			local minY, maxY = math_min(oy, ey), math_max(oy, ey)
			local hashQueryUsable = false
			if spatialHashMap then
				local inv = spatialHashMap._invGridSize or 1
				local gx0, gx1 = math_floor(minX * inv), math_floor(maxX * inv)
				local gy0, gy1 = math_floor(minY * inv), math_floor(maxY * inv)
				local span = (gx1 - gx0 + 1) * (gy1 - gy0 + 1)
				if isNumber(span) and span >= 0 and span <= (spatialHashMap._maximumCells or 0) + 1 then
					hashQueryUsable = true
				end
			end
			local collidersData = worldData.collidersData
			local colliderCaches = worldData.colliderCaches
			ws.dedupeStamp = ws.dedupeStamp + 1
			local stamp = ws.dedupeStamp
			local seen = ws.dedupeSeen
			local considered = 0
			if tree then
				local count = dynTreeQueryInto(tree, minX, minY, maxX, maxY, ws.stack, ws.results)
				for i = 1, count do
					local element = ws.results[i]
					ws.results[i] = nil
					considered = considered + rayConsiderElement(ws, element, collidersData, colliderCaches, queryMask, queryAll, ox, oy, dx, dy, maxT, needAll, stamp)
					if not needAll and ws.bestT and ws.bestT <= 0 then break end
				end
			end
			if spatialHashMap and hashQueryUsable and (needAll or not ws.bestT or ws.bestT > 0) then
				-- Hybrid worlds keep static colliders only in the spatial hash;
				-- always query both structures so a tree hit cannot hide statics.
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap, minX, minY, maxX, maxY, ws.spatialScratch, ws.results
				)
				for i = 1, count do
					local element = ws.results[i]
					ws.results[i] = nil
					considered = considered + rayConsiderElement(ws, element, collidersData, colliderCaches, queryMask, queryAll, ox, oy, dx, dy, maxT, needAll, stamp)
					if not needAll and ws.bestT and ws.bestT <= 0 then break end
				end
			end
			if (not hashQueryUsable) or (considered == 0 and (not tree or not spatialHashMap)) then
				-- Minimal fallback for worlds whose broadphase structures are absent.
				local colliderIDs = worldData.colliderIDs
				for i = 1, #colliderIDs do
					local colliderID = colliderIDs[i]
					local colliderData = collidersData[colliderID]
					if colliderData then
						local cache = colliderCaches[colliderID]
						if cache then
							colliderEnsureTransform(colliderData, cache)
							local aabb = cache.transformedAABB
							if aabb[3] >= minX and aabb[1] <= maxX and aabb[4] >= minY and aabb[2] <= maxY then
								considered = considered + 1
								local shape = colliderData[COLLIDER_DATA_SHAPE]
								if colliderData[COLLIDER_DATA_BODY] ~= 0 and shape ~= TLP2D.Shape.Type.None and maskAllows(queryMask, queryAll, colliderData[COLLIDER_DATA_LAYER_MASK]) then
									local hit, nx, ny, hx, hy = rayShape(shape, colliderData[COLLIDER_DATA_SHAPE_DATA], cache, ox, oy, dx, dy, maxT)
									if hit then rayConsider(ws, hit, nx, ny, hx, hy, "collider", colliderID, needAll) end
								end
							end
						end
					end
				end
			end
		end

		if collideTriggers and (needAll or not ws.bestT or ws.bestT > 0) then
			local triggerIDs = worldData.triggerIDs
			for i = 1, #triggerIDs do
				local triggerID = triggerIDs[i]
				local triggerData = worldData.triggersData[triggerID]
				if triggerData and triggerData[TRIGGER_DATA_BODY] ~= 0 and triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.None and maskAllows(queryMask, queryAll, triggerData[TRIGGER_DATA_LAYER_MASK]) then
					local cache = worldData.triggerCaches[triggerID]
					if cache then
						triggerEnsureTransform(triggerData, cache)
						local aabb = cache.transformedAABB
						local ex, ey = ox + dx * queryT, oy + dy * queryT
						local minX, maxX = math_min(ox, ex), math_max(ox, ex)
						local minY, maxY = math_min(oy, ey), math_max(oy, ey)
						if aabb[3] >= minX and aabb[1] <= maxX and aabb[4] >= minY and aabb[2] <= maxY then
							local hit, nx, ny, hx, hy = rayShape(triggerData[TRIGGER_DATA_SHAPE], triggerData[TRIGGER_DATA_SHAPE_DATA], cache, ox, oy, dx, dy, maxT)
							if hit then
								rayConsider(ws, hit, nx, ny, hx, hy, "trigger", triggerID, needAll)
							end
						end
					end
				end
			end
		end

		ws.inUse = false
		return ws, ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID
	end

	local function validateQuery(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, argOffset)
		local worldData = worldInternal.getDataOrError(worldID)
		assertFiniteNumber(x, 2 + argOffset, "x")
		assertFiniteNumber(y, 3 + argOffset, "y")
		assertFiniteNumber(directionX, 4 + argOffset, "directionX")
		assertFiniteNumber(directionY, 5 + argOffset, "directionY")
		local length = math_sqrt(directionX * directionX + directionY * directionY)
		if length <= 1e-15 then
			error("bad argument #4 'directionX': nonzero direction vector expected", 3)
		end
		if distance == nil then distance = math_huge end
		if type(distance) ~= "number" or distance ~= distance or distance < 0 or (distance ~= math_huge and distance == -math_huge) then
			error("bad argument #6 'distance': non-negative number or math.huge expected", 3)
		end
		if layerMask == nil then layerMask = -1 end
		local queryMask = layerMask
		if queryMask ~= -1 then
			queryMask = layerNormalizeMask(layerMask, 7 + argOffset, "layerMask", 2)
		end
		if collideColliders == nil then collideColliders = true end
		if collideTriggers == nil then collideTriggers = false end
		if type(collideColliders) ~= "boolean" then
			error("bad argument #8 'collideColliders': boolean expected", 3)
		end
		if type(collideTriggers) ~= "boolean" then
			error("bad argument #9 'collideTriggers': boolean expected", 3)
		end
		return worldData, x, y, directionX / length, directionY / length, distance, queryMask, collideColliders, collideTriggers
	end

	function TLP2D.World.testRay(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, 0)
		local ws, bestT = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, false, false)
		resetWorkspace(ws)
		return bestT ~= nil
	end

	function TLP2D.World.castRayClosest(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers)
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, 0)
		local ws, bestT, nx, ny, hx, hy, kind, id = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, false, true)
		resetWorkspace(ws)
		if not bestT then return false end
		local fraction = maxT == math_huge and 0 or bestT / maxT
		return true, bestT, fraction, hx, hy, nx, ny, kind, id
	end

	function TLP2D.World.castRay(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
		if results ~= nil and type(results) ~= "table" then
			error("bad argument #10 'results': table expected", 2)
		end
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, 0)
		if results == nil then results = {} end
		local ws = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, true, false)
		local n = ws.hitCount
		-- Insertion sort numeric parallel arrays; n is normally small.
		local ids, fracs, kinds = ws.hitIDs, ws.hitFracs, ws.hitKinds
		local xs, ys, nxs, nys = ws.hitX, ws.hitY, ws.hitNX, ws.hitNY
		for i = 2, n do
			local id, frac, kind = ids[i], fracs[i], kinds[i]
			local hx, hy, hnx, hny = xs[i], ys[i], nxs[i], nys[i]
			local j = i - 1
			while j >= 1 and (fracs[j] > frac or (fracs[j] == frac and (ids[j] > id or (ids[j] == id and kinds[j] > kind)))) do
				ids[j + 1], fracs[j + 1], kinds[j + 1] = ids[j], fracs[j], kinds[j]
				xs[j + 1], ys[j + 1], nxs[j + 1], nys[j + 1] = xs[j], ys[j], nxs[j], nys[j]
				j = j - 1
			end
			ids[j + 1], fracs[j + 1], kinds[j + 1] = id, frac, kind
			xs[j + 1], ys[j + 1], nxs[j + 1], nys[j + 1] = hx, hy, hnx, hny
		end

		for i = 1, n do
			results[#results + 1] = ws.hitIDs[i]
		end
		resetWorkspace(ws)
		return results
	end

	function TLP2D.World.castRayHits(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, results)
		if results ~= nil and type(results) ~= "table" then
			error("bad argument #10 'results': table expected", 2)
		end
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(worldID, x, y, directionX, directionY, distance, layerMask, collideColliders, collideTriggers, 0)
		if results == nil then results = {} end
		local ws = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, true, true)
		local n = ws.hitCount
		local ids, fracs, kinds = ws.hitIDs, ws.hitFracs, ws.hitKinds
		local xs, ys, nxs, nys = ws.hitX, ws.hitY, ws.hitNX, ws.hitNY
		for i = 2, n do
			local id, frac, kind = ids[i], fracs[i], kinds[i]
			local hx, hy, hnx, hny = xs[i], ys[i], nxs[i], nys[i]
			local j = i - 1
			while j >= 1 and (fracs[j] > frac or (fracs[j] == frac and (ids[j] > id or (ids[j] == id and kinds[j] > kind)))) do
				ids[j + 1], fracs[j + 1], kinds[j + 1] = ids[j], fracs[j], kinds[j]
				xs[j + 1], ys[j + 1], nxs[j + 1], nys[j + 1] = xs[j], ys[j], nxs[j], nys[j]
				j = j - 1
			end
			ids[j + 1], fracs[j + 1], kinds[j + 1] = id, frac, kind
			xs[j + 1], ys[j + 1], nxs[j + 1], nys[j + 1] = hx, hy, hnx, hny
		end

		for i = 1, n do
			local hit = {
				kind = kinds[i],
				id = ids[i],
				fraction = maxT == math_huge and 0 or fracs[i] / maxT,
				distance = fracs[i],
				x = ws.hitX[i],
				y = ws.hitY[i],
				nx = ws.hitNX[i],
				ny = ws.hitNY[i],
			}
			results[#results + 1] = hit
		end
		resetWorkspace(ws)
		return results
	end

	function TLP2D.World.castRayToPoint(worldID, startX, startY, endX, endY, layerMask, collideColliders, collideTriggers)
		local dx, dy = endX - startX, endY - startY
		local distance = math_sqrt(dx * dx + dy * dy)
		return TLP2D.World.castRayClosest(worldID, startX, startY, dx, dy, distance, layerMask, collideColliders, collideTriggers)
	end
end)()

--#endregion
