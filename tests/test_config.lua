-- Configurable spatial-hash limits and World construction options.

local T = ...

local SH = TLP2D.SpatialHashMap
local W = TLP2D.World

local function withSpatialDefaults(fn)
	local oldGrid = SH.DefaultGridSize
	local oldMax = SH.DefaultMaximumCells
	local ok, err = pcall(fn)
	SH.DefaultGridSize = oldGrid
	SH.DefaultMaximumCells = oldMax
	if not ok then error(err, 0) end
end

T.suite('Configurable SpatialHashMap')
T.test('public default grid size and maximum cells are mutable and validated', function()
	withSpatialDefaults(function()
		T.assertEqual(SH.DefaultGridSize, 50)
		T.assertEqual(SH.DefaultMaximumCells, 100000)
		local base = SH.new()
		T.assertEqual(base:getGridSize(), 50)
		T.assertEqual(base:getMaximumCells(), 100000)

		SH.DefaultGridSize = 7
		SH.DefaultMaximumCells = 42
		local a = SH.new()
		T.assertEqual(a:getGridSize(), 7, 'new() reads mutable DefaultGridSize')
		T.assertEqual(a:getMaximumCells(), 42, 'new() reads mutable DefaultMaximumCells')
		local b = SH.new(12)
		T.assertEqual(b:getGridSize(), 12)
		T.assertEqual(b:getMaximumCells(), 42, 'omitted maximumCells uses the default')
		local c = SH.new(nil, 20)
		T.assertEqual(c:getGridSize(), 7, 'omitted gridSize uses the default')
		T.assertEqual(c:getMaximumCells(), 20)
		local d = SH.new(3, 5)
		T.assertEqual(d:getGridSize(), 3)
		T.assertEqual(d:getMaximumCells(), 5)
		T.assertEqual(base:getGridSize(), 50, 'existing instances keep their own configuration')
		T.assertEqual(a:getMaximumCells(), 42)

		for _, bad in ipairs({ 0, -1, 0 / 0, math.huge, 'x', false }) do
			SH.DefaultGridSize = bad
			T.assertError(function() SH.new() end, 'gridSize', 'invalid default gridSize ' .. tostring(bad))
			T.assertEqual(SH.new(5):getGridSize(), 5, 'explicit gridSize bypasses the invalid default')
		end
		SH.DefaultGridSize = 7
		for _, bad in ipairs({ 0, -1, 2.5, 0 / 0, math.huge, 'x', false }) do
			SH.DefaultMaximumCells = bad
			T.assertError(function() SH.new() end, 'maximumCells', 'invalid default maximumCells ' .. tostring(bad))
			T.assertEqual(SH.new(5, 2):getMaximumCells(), 2, 'explicit maximumCells bypasses the invalid default')
		end
	end)
end)

T.test('constructor validates explicit maximumCells', function()
	for _, bad in ipairs({ 0, -3, 1.5, 0 / 0, math.huge, '9', false, {} }) do
		T.assertError(function() SH.new(10, bad) end, 'maximumCells')
	end
	local hash = SH.new(10, 1)
	T.assertEqual(hash:getMaximumCells(), 1)
	T.assertEqual(hash:insertElement(0, 0, 5, 5, 'one'), 1, 'one cell fits a maximumCells limit of 1')
end)

T.test('per-instance maximumCells governs inserts and queries', function()
	local hash = SH.new(10, 4)
	T.assertEqual(hash:getMaximumCells(), 4)
	-- Bounds [0, 19.9] span two cells per axis = 4 cells.
	local id = hash:insertElement(0, 0, 19.9, 19.9, 'a')
	T.assertEqual(hash:getMaximumCells(), 4)
	T.assertEqual(#hash:queryAABB(0, 0, 19.9, 19.9), 1)
	T.assertEqual(hash:getElementCount(), 1)
	-- A 3x3 query footprint exceeds this instance's limit even though the default allows it.
	T.assertError(function() hash:queryAABB(0, 0, 20, 20) end, 'too many')
	T.assertError(function() hash:insertElement(100, 100, 120, 120, 'b') end, 'too many')
	T.assertEqual(hash:getElementCount(), 1, 'rejected insert must not register an element')
	T.assertEqual(#hash:queryAABB(100, 100, 105, 105), 0)

	-- Raising the limit enables larger footprints and queries immediately.
	hash:setMaximumCells(9)
	T.assertEqual(hash:getMaximumCells(), 9)
	T.assertEqual(hash:insertElement(100, 100, 120, 120, 'b'), 2)
	T.assertEqual(#hash:queryAABB(0, 0, 20, 20), 1)
	T.assertEqual(#hash:queryAABB(100, 100, 120, 120), 1)
	T.assertError(function() hash:queryAABB(0, 0, 30, 30) end, 'too many')

	-- Lowering below an existing footprint is rejected atomically.
	T.assertError(function() hash:setMaximumCells(4) end, 'new maximumCells is smaller than an existing element footprint')
	T.assertEqual(hash:getMaximumCells(), 9)
	T.assertTrue(hash:containsElement(id))
	T.assertEqual(#hash:queryAABB(0, 0, 20, 20), 1)
	T.assertEqual(#hash:queryAABB(100, 100, 120, 120), 1)

	for _, bad in ipairs({ 0, -1, 1.5, 0 / 0, math.huge, '9', false }) do
		T.assertError(function() hash:setMaximumCells(bad) end, 'maximumCells')
	end
	T.assertError(function() hash:setMaximumCells() end, 'maximumCells')
	T.assertEqual(hash:getMaximumCells(), 9)
	T.assertEqual(hash:getElementCount(), 2, 'failed maximumCells changes keep elements intact')

	-- After removing the larger footprint the limit can be lowered.
	T.assertTrue(hash:removeElement(2))
	hash:setMaximumCells(4)
	T.assertEqual(hash:getMaximumCells(), 4)
	T.assertEqual(#hash:queryAABB(0, 0, 19.9, 19.9), 1)
end)

T.test('setGridSize validates against the instance maximumCells atomically', function()
	local hash = SH.new(10, 6)
	-- [0, 29.9] x [0, 10.1] spans 3 x 2 = 6 cells at grid size 10.
	local id = hash:insertElement(0, 0, 29.9, 10.1, 'wide')
	T.assertEqual(#hash:queryAABB(0, 0, 29.9, 10.1), 1)
	T.assertError(function() hash:queryAABB(0, 0, 30, 10) end, 'too many')
	-- At grid size 5 the same element spans 6 x 3 = 18 cells.
	T.assertError(function() hash:setGridSize(5) end, 'new grid size makes an existing element span too many cells')
	T.assertEqual(hash:getGridSize(), 10)
	T.assertEqual(hash:getMaximumCells(), 6)
	T.assertEqual(#hash:queryAABB(0, 0, 29.9, 10.1), 1)
	T.assertEqual(hash:getElementBounds(id), 0)
	T.assertError(function() hash:setGridSize(0) end, 'greater than 0')
	T.assertEqual(hash:getGridSize(), 10)
	-- A larger grid reduces the footprint and succeeds.
	hash:setGridSize(20)
	T.assertEqual(hash:getGridSize(), 20)
	T.assertEqual(#hash:queryAABB(0, 0, 29.9, 10.1), 1)
	-- 6 x 6 = 36 cells exceeds the instance cap of 6.
	T.assertError(function() hash:queryAABB(0, 0, 100, 100) end, 'too many')
	-- The default-sized grid still works with a raised cap.
	hash:setMaximumCells(40)
	T.assertEqual(#hash:queryAABB(0, 0, 100, 100), 1)
end)

T.suite('World configuration')
T.test('World.create reads defaults and accepts options', function()
	withSpatialDefaults(function()
		SH.DefaultGridSize = 7
		SH.DefaultMaximumCells = 33
		local wDefault = W.create()
		T.assertEqual(W.getGridSize(wDefault), 7)
		T.assertEqual(W.getSpatialHashMapMaximumCells(wDefault), 33)
		T.assertEqual(W.getBroadphase(wDefault), 'hybrid')
		local wCustom = W.create({ gridSize = 12, maximumCells = 48 })
		T.assertEqual(W.getGridSize(wCustom), 12)
		T.assertEqual(W.getSpatialHashMapMaximumCells(wCustom), 48)
		local wEmpty = W.create({})
		T.assertEqual(W.getGridSize(wEmpty), 7)
		T.assertEqual(W.getSpatialHashMapMaximumCells(wEmpty), 33)

		-- Later default changes affect only newly created worlds.
		SH.DefaultGridSize = 9
		SH.DefaultMaximumCells = 40
		T.assertEqual(W.getGridSize(wDefault), 7)
		T.assertEqual(W.getSpatialHashMapMaximumCells(wDefault), 33)
		local wNew = W.create()
		T.assertEqual(W.getGridSize(wNew), 9)
		T.assertEqual(W.getSpatialHashMapMaximumCells(wNew), 40)
		W.destroy(wDefault); W.destroy(wCustom); W.destroy(wEmpty); W.destroy(wNew)
	end)
end)

T.test('World.create validates options without consuming world IDs', function()
	local w1 = W.create()
	T.assertError(function() W.create('x') end, 'table expected')
	T.assertError(function() W.create(42) end, 'table expected')
	T.assertError(function() W.create(false) end, 'table expected')
	T.assertError(function() W.create({ gridSize = 10, extra = 1 }) end, "unknown option 'extra'")
	T.assertError(function() W.create({ gridSize = false }) end, 'gridSize')
	T.assertError(function() W.create({ gridSize = 0 }) end, 'gridSize')
	T.assertError(function() W.create({ gridSize = -5 }) end, 'gridSize')
	T.assertError(function() W.create({ gridSize = 0 / 0 }) end, 'gridSize')
	T.assertError(function() W.create({ gridSize = math.huge }) end, 'gridSize')
	T.assertError(function() W.create({ gridSize = '10' }) end, 'gridSize')
	T.assertError(function() W.create({ maximumCells = false }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = 0 }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = -2 }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = 2.5 }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = 0 / 0 }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = math.huge }) end, 'maximumCells')
	T.assertError(function() W.create({ maximumCells = '9' }) end, 'maximumCells')
	local w2 = W.create()
	T.assertEqual(w2, w1 + 1, 'failed World.create calls must not consume IDs')
	W.destroy(w1); W.destroy(w2)
end)

T.test('World maximumCells accessors validate and drive collision queries', function()
	local w = W.create({ gridSize = 10, maximumCells = 25 })
	T.assertEqual(W.getSpatialHashMapMaximumCells(w), 25)
	local floor = W.createStaticBody(w)
	W.setBodyShapeRectangle(w, floor, 10, 10)
	W.setBodyMaterial(w, floor, 'Steel')
	W.setBodyPosition(w, floor, 0, 0)
	-- The 10x10 floor spans 4 cells at grid size 10.
	local box = W.createDynamicBody(w)
	W.setBodyShapeRectangle(w, box, 2, 2)
	W.setBodyMaterial(w, box, 'Wood')
	W.setBodyPosition(w, box, 0, 6)
	W.setSleepingEnabled(w, false)
	W.setGravity(w, 0, -10)
	W.step(w, 1 / 60) -- places the bodies into the spatial hash

	T.assertError(function() W.setSpatialHashMapMaximumCells(w, 3) end, 'existing element footprint')
	T.assertEqual(W.getSpatialHashMapMaximumCells(w), 25)
	for _, bad in ipairs({ 0, -1, 1.5, 0 / 0, math.huge, '8', false }) do
		T.assertError(function() W.setSpatialHashMapMaximumCells(w, bad) end, 'maximumCells')
	end
	T.assertError(function() W.setSpatialHashMapMaximumCells(w) end, 'maximumCells')
	W.setSpatialHashMapMaximumCells(w, 4)
	T.assertEqual(W.getSpatialHashMapMaximumCells(w), 4)
	for _ = 1, 120 do W.step(w, 1 / 60) end
	local _, y = W.getBodyPosition(w, box)
	T.assertBetween(y, 5.98, 6.05, 'box rests on the floor under maximumCells 4')
	T.assertTrue(W.getContactCount(w) >= 1, 'floor collision found through the spatial hash')
	T.assertError(function() W.setSpatialHashMapMaximumCells(w, 3) end, 'existing element footprint')
	W.setSpatialHashMapMaximumCells(w, 9)
	T.assertEqual(W.getSpatialHashMapMaximumCells(w), 9)
	W.setGridSize(w, 5)
	T.assertEqual(W.getGridSize(w), 5)
	W.setGridSize(w, 50)
	T.assertEqual(W.getGridSize(w), 50)
	for _ = 1, 30 do W.step(w, 1 / 60) end
	T.assertTrue(W.getContactCount(w) >= 1, 'contacts survive grid resizes')
	local _, y2 = W.getBodyPosition(w, box)
	T.assertBetween(y2, 5.98, 6.05)
	W.destroy(w)
end)
