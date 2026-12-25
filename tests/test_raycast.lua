-- Raycast queries: shapes, grid cells, triggers, layers, closest/all ordering and allocation behavior.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local Layer = TLP2D.Layer

local function reset()
	M.reset(false)
	M.register('RayStone', 1, 0, 0.5, 0.4, M.FrictionCombine.Average, 0, 0)
	Layer.reset()
end

local function body(w)
	return W.createStaticBody(w)
end

local function addCircle(w, x, y, r, b)
	b = b or body(w)
	local c = W.createCollider(w)
	W.setColliderShapeCircle(w, c, r)
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, x, y)
	return c, b
end

local function addRect(w, x, y, width, height, rot, b)
	b = b or body(w)
	local c = W.createCollider(w)
	W.setColliderShapeRectangle(w, c, width, height)
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, x, y)
	if rot then W.setBodyRotation(w, b, rot) end
	return c, b
end

T.suite('Raycast API basics and validation')
T.test('testRay/castRayClosest/castRay defaults and argument validation', function()
	reset()
	local w = W.create()
	local c = addCircle(w, 0, 0, 1)
	T.assertTrue(W.testRay(w, -5, 0, 1, 0) == true, 'default infinite ray hits circle')
	local hit, hitDist, fraction, hx, hy, nx, ny, kind, id = W.castRayClosest(w, -5, 0, 1, 0, 10)
	T.assertTrue(hit == true and kind == 'collider' and id == c, 'closest returns collider kind and id')
	T.assertNear(fraction, 0.4, 1e-6, 'fraction is relative to finite distance')
	T.assertNear(hx, -1, 1e-9); T.assertNear(hy, 0, 1e-9)
	T.assertNear(nx, -1, 1e-9); T.assertNear(ny, 0, 1e-9)
	local results = {}
	local returned = W.castRay(w, -5, 0, 1, 0, 10, -1, true, false, results)
	T.assertTrue(returned == results and #results == 1 and results[1] == c, 'castRay returns and appends to provided table')
	local badZero = pcall(W.testRay, w, 0, 0, 0, 0)
	T.assertFalse(badZero, 'zero direction rejected')
	local badDistance = pcall(W.testRay, w, 0, 0, 1, 0, -1)
	T.assertFalse(badDistance, 'negative distance rejected')
	local badMask = pcall(W.testRay, w, 0, 0, 1, 0, 10, 1.5)
	T.assertFalse(badMask, 'fractional layer mask rejected')
	local badBool = pcall(W.testRay, w, 0, 0, 1, 0, 10, -1, 'yes')
	T.assertFalse(badBool, 'non-boolean collideColliders rejected')
	local badResults = pcall(W.castRay, w, 0, 0, 1, 0, 10, -1, true, false, 5)
	T.assertFalse(badResults, 'non-table results rejected')
	W.destroy(w)
end)

T.suite('Raycast shapes and Grid')
T.test('circle inside origin, distance bounds and tangent miss', function()
	reset()
	local w = W.create()
	local c = addCircle(w, 0, 0, 1)
	local hit, hitDist, fraction, hx, hy, nx, ny = W.castRayClosest(w, 0, 0, 1, 0)
	T.assertTrue(hit and fraction == 0 and hx == 0 and hy == 0, 'origin inside circle hits at fraction zero')
	T.assertTrue(W.testRay(w, -5, 1, 1, 0) == true, 'tangent ray at y=1 hits')
	T.assertTrue(W.testRay(w, -5, 1.0001, 1, 0) == false, 'ray above tangent misses')
	T.assertTrue(W.testRay(w, -5, 0, 1, 0, 3.99) == false, 'finite distance before hit misses')
	T.assertTrue(W.testRay(w, -5, 0, 1, 0, 4) == true, 'finite distance at exact hit hits')
	W.destroy(w)
end)

T.test('rectangle and rotated convex polygon hits with normals', function()
	reset()
	local w = W.create()
	local r = addRect(w, 0, 0, 4, 2)
	local hit, hitDist, frac, hx, hy, nx, ny, kind, id = W.castRayClosest(w, -10, 0, 1, 0, 20)
	T.assertTrue(hit and id == r and kind == 'collider')
	T.assertNear(hx, -2, 1e-9); T.assertNear(hy, 0, 1e-9)
	T.assertNear(nx, -1, 1e-9); T.assertNear(ny, 0, 1e-9)
	T.assertNear(frac, 8 / 20, 1e-9)
	T.assertTrue(W.testRay(w, 0, -10, 0, 1) == true, 'vertical ray hits rectangle')
	W.destroy(w)
	reset()
	w = W.create()
	local b = body(w)
	local c = W.createCollider(w)
	W.setColliderShapePolygon(w, c, { { -1, -1 }, { 1, -1 }, { 0, 1 } })
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, 2, 3)
	local ok, _, _, px, py, pnx, pny, _, pid = W.castRayClosest(w, 2, 10, 0, -1, 20)
	T.assertTrue(ok and pid == c)
	T.assertNear(py, 4, 1e-9, 'polygon top vertex reached')
	T.assertTrue(pny > 0 and (pnx ~= 0 or pny > 0.7), 'top vertex normal points upward')
	T.assertTrue(W.testRay(w, 2, 10, 0, -1, 5) == false, 'short ray stops above polygon vertex')
	W.destroy(w)
end)

T.test('Point and Line shapes are raycastable', function()
	reset()
	local w = W.create()
	local b = body(w)
	local c = W.createCollider(w)
	W.setColliderShapePoint(w, c)
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, 3, 1)
	T.assertTrue(W.testRay(w, 0, 1, 1, 0) == true, 'ray through point hits')
	T.assertTrue(W.testRay(w, 0, 2, 1, 0) == false, 'ray missing point misses')
	W.destroy(w)
	reset()
	w = W.create()
	b = body(w)
	c = W.createCollider(w)
	W.setColliderShapeLine(w, c, -2, -2, 2, 2)
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, 1, 1)
	local ok, _, _, hx, hy, nx, ny = W.castRayClosest(w, 1, 10, 0, -1)
	T.assertTrue(ok); T.assertNear(hx, 1, 1e-9); T.assertNear(hy, 1, 1e-9)
	T.assertTrue(ny > 0.5, 'line normal faces ray origin')
	T.assertTrue(W.testRay(w, 5, 5, 1, 0) == false, 'ray parallel away from line misses')
	W.destroy(w)
end)

T.test('Grid raycast only hits solid cells and handles holes and rotation', function()
	reset()
	local w = W.create()
	local b = body(w)
	local c = W.createCollider(w)
	W.setColliderShapeGrid(w, c, 4, 2, 2, 4, {
		true, false, false, true,
		true, true, true, true,
	})
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	T.assertTrue(W.testRay(w, 0, 5, 0, -1) == true, 'ray hits top solid row')
	local ok, _, _, hx, hy, nx, ny = W.castRayClosest(w, 1, 5, 0, -1)
	T.assertTrue(ok); T.assertNear(hy, 1, 1e-9); T.assertNear(ny, 1, 1e-9)
	T.assertTrue(W.testRay(w, 0, -5, 0, 1) == true, 'ray hits bottom solid row through hole then solid')
	-- Through the empty center column from top to bottom there is a solid bottom cell.
	local ok2, _, _, hx2, hy2 = W.castRayClosest(w, -0.5, 5, 0, -1)
	T.assertTrue(ok2); T.assertNear(hy2, 0, 1e-9, 'ray enters the bottom solid cell after crossing the hole')
	-- A horizontal ray through only empty cells misses.
	T.assertTrue(W.testRay(w, -0.9, 0.5, 1, 0, 1.4) == false, 'short horizontal ray in empty cells misses')
	-- Origin inside a solid cell.
	local inHit, inDist, inFrac, inX, inY = W.castRayClosest(w, -1.5, 0.5, 1, 0)
	T.assertTrue(inHit and inFrac == 0 and inX == -1.5 and inY == 0.5, 'origin inside solid grid cell hits at fraction zero')
	W.destroy(w)
	reset()
	w = W.create(); b = body(w); c = W.createCollider(w)
	W.setColliderShapeGrid(w, c, 2, 2, 1, 1, { true })
	W.setColliderMaterial(w, c, 'RayStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, 0, 0)
	W.setBodyRotation(w, b, math.pi / 4)
	local rotated = W.testRay(w, 0, -5, 0, 1)
	T.assertTrue(rotated == true, 'rotated grid still hit by vertical ray')
	-- At 45 degrees the rotated square's corner extends to sqrt(2), so a horizontal ray at y=1.5 misses.
	T.assertTrue(W.testRay(w, -5, 1.5, 1, 0) == false, 'rotated grid footprint respected')
	T.assertTrue(W.testRay(w, -5, 1.3, 1, 0) == true, 'ray still hits the rotated diamond near its top vertex')
	W.destroy(w)
end)

T.suite('Raycast filters, triggers, ordering and results')
T.test('triggers are opt-in and layer masks filter targets', function()
	reset()
	Layer.register('RayRed')
	Layer.register('RayBlue')
	local red, blue = 9, 10
	local w = W.create()
	local c = addCircle(w, 0, 0, 1)
	local box = body(w)
	local tr = W.createTrigger(w)
	W.setTriggerShapeRectangle(w, tr, 2, 2)
	W.setTriggerBody(w, tr, box)
	W.setBodyPosition(w, box, 5, 0)
	local ids = {}
	W.castRay(w, -10, 0, 1, 0, 30, -1, true, false, ids)
	T.assertTrue(#ids == 1 and ids[1] == c, 'triggers excluded by default')
	ids = {}
	W.castRay(w, -10, 0, 1, 0, 30, -1, false, true, ids)
	T.assertTrue(#ids == 1 and ids[1] == tr, 'colliders excluded when requested')
	ids = {}
	W.castRay(w, -10, 0, 1, 0, 30, -1, true, true, ids)
	T.assertTrue(#ids == 2 and ids[1] == c and ids[2] == tr, 'all hits sorted by distance')
	T.assertTrue(W.testRay(w, -10, 0, 1, 0, 30, -1, true, true) == true)
	-- Only the trigger is closer: collider match wins closest among allowed kinds.
	W.setColliderLayer(w, c, 'RayRed')
	W.setColliderLayer(w, tr, 'RayBlue')
	W.setColliderLayerMask(w, c, 1)
	W.setTriggerLayerMask(w, tr, 2)
	ids = {}
	W.castRay(w, -10, 0, 1, 0, 30, 2, true, true, ids)
	T.assertTrue(#ids == 1 and ids[1] == tr, 'layer mask selects only matching layer')
	ids = {}
	W.castRay(w, -10, 0, 1, 0, 30, 1, true, true, ids)
	T.assertTrue(#ids == 1 and ids[1] == c, 'other layer mask selects collider')
	-- Hybrid layer mask query still works.
	local hybrid = { [0] = 1 }
	T.assertTrue(W.testRay(w, -10, 0, 1, 0, 30, hybrid, true, true) == true, 'hybrid layer mask accepted')
	W.destroy(w)
	Layer.reset()
end)

T.test('results append without clearing and IDs are unique and ordered', function()
	reset()
	local w = W.create()
	local b = body(w)
	local c1 = addCircle(w, 2, 0, 0.5)
	local c2 = addRect(w, 0, 0, 1, 1, 0)
	local far = addCircle(w, 6, 0, 0.5)
	local results = { 777, 888 }
	local returned = W.castRay(w, -10, 0, 1, 0, 30, -1, true, false, results)
	T.assertTrue(returned == results and #results == 5, 'existing entries preserved and hits appended')
	T.assertTrue(results[1] == 777 and results[2] == 888, 'prefix preserved')
	T.assertTrue(results[3] == c2 and results[4] == c1 and results[5] == far, 'sorted nearest to farthest')
	-- A second call appends again, and repeated IDs are not duplicated within one call.
	W.castRay(w, -10, 0, 1, 0, 30, -1, true, false, results)
	T.assertTrue(#results == 8, 'second call appends one ID per collider')
	-- Overlapping colliders on the same body each appear once.
	local b2 = body(w)
	W.setBodyPosition(w, b2, 9, 0)
	local c3 = W.createCollider(w)
	W.setColliderShapeCircle(w, c3, 1)
	W.setColliderMaterial(w, c3, 'RayStone')
	W.setColliderBody(w, c3, b2)
	local c4 = W.createCollider(w)
	W.setColliderShapeCircle(w, c4, 1)
	W.setColliderMaterial(w, c4, 'RayStone')
	W.setColliderBody(w, c4, b2)
	local ids = {}
	W.castRay(w, 5, 0, 1, 0, 10, -1, true, false, ids)
	T.assertTrue(#ids == 3 and ids[1] == far and ids[2] == c3 and ids[3] == c4, 'each overlapping collider appears once and stays ordered')
	W.destroy(w)
end)

T.test('castRayToPoint and closest/tie behavior', function()
	reset()
	local w = W.create()
	local c = addCircle(w, 3, 0, 1)
	local ok, _, frac, hx, hy, nx, ny, kind, id = W.castRayToPoint(w, 0, 0, 5, 0, -1, true, false)
	T.assertTrue(ok and id == c and kind == 'collider')
	T.assertNear(frac, 2 / 5, 1e-9); T.assertNear(hx, 2, 1e-9); T.assertNear(nx, -1, 1e-9)
	local noHit = W.castRayToPoint(w, 0, 1.01, 5, 1.01)
	T.assertFalse(noHit, 'to-point miss returns false')
	T.assertTrue(W.testRay(w, 0, 0, 2, 0) == true, 'unnormalized direction accepted')
	W.destroy(w)
end)

T.suite('Raycast OO wrapper and low allocation')
T.test('WorldObject wrappers expose raycast helpers', function()
	reset()
	local world = TLP2D.WorldObject.new()
	local c = addCircle(world:getID(), 0, 0, 1)
	T.assertTrue(world:testRay(-5, 0, 1, 0) == true)
	local ok, _, fraction, hx, hy = world:castRayClosest(-5, 0, 1, 0, 5)
	T.assertTrue(ok and hx == -1 and fraction == 0.8)
	local results = {}
	T.assertTrue(world:castRay(-5, 0, 1, 0, 5, -1, true, false, results) == results and results[1] == c)
	T.assertTrue(world:castRayToPoint(-5, 0, 5, 0) == true)
	world:delete()
end)

T.test('steady-state raycast queries do not allocate per call', function()
	if type(collectgarbage) ~= 'function' then return end -- Luau sandbox has no collectgarbage
	reset()
	local w = W.create()
	addCircle(w, 0, 0, 1)
	addRect(w, 4, 0, 1, 1)
	-- Warmup JIT/interpreter paths before measuring.
	for _ = 1, 200 do W.testRay(w, -5, 0, 1, 0); W.castRayClosest(w, -5, 0, 1, 0) end
	local function queryLoop(count)
		for _ = 1, count do
			W.testRay(w, -5, 0, 1, 0)
			W.castRayClosest(w, -5, 0, 1, 0)
		end
	end
	queryLoop(1000) -- compile the measured loop before counting allocations
	local before = collectgarbage('count')
	collectgarbage('stop')
	queryLoop(5000)
	local after = collectgarbage('count')
	collectgarbage('restart')
	T.assertTrue(after - before < 64, 'testRay/castRayClosest allocate <64 KB for 5000 queries, got ' .. tostring(after - before))
	local results = {}
	for _ = 1, 200 do
		for i = #results, 1, -1 do results[i] = nil end
		W.castRay(w, -5, 0, 1, 0, 30, -1, true, false, results)
	end
	local function castLoop(count)
		for _ = 1, count do
			for i = #results, 1, -1 do results[i] = nil end
			W.castRay(w, -5, 0, 1, 0, 30, -1, true, false, results)
		end
	end
	castLoop(500) -- compile the measured loop before counting allocations
	before = collectgarbage('count')
	collectgarbage('stop')
	castLoop(2000)
	after = collectgarbage('count')
	collectgarbage('restart')
	T.assertTrue(after - before < 64, 'castRay with reused results allocates <64 KB for 2000 queries, got ' .. tostring(after - before))
	W.destroy(w)
end)
