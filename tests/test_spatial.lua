-- Spatial acceleration structures: SpatialHashMap and DynAABBTree.

local T = ...

local function queryTags(hash, minX, minY, maxX, maxY)
	local tags = {}
	for _, element in ipairs(hash:queryAABB(minX, minY, maxX, maxY)) do
		tags[#tags + 1] = element.customData
	end
	table.sort(tags)
	return table.concat(tags, ',')
end

local function gridTags(hash, gx, gy)
	local tags = {}
	for _, element in hash:iterateGrid(gx, gy) do
		tags[#tags + 1] = element.customData
	end
	table.sort(tags)
	return table.concat(tags, ',')
end

T.suite('SpatialHashMap basics')
T.test('constructor and grid coordinate helpers', function()
	local hash = TLP2D.SpatialHashMap.new()
	T.assertEqual(hash:getGridSize(), 50)
	T.assertEqual(hash:getElementCount(), 0)
	T.assertEqual(hash:reducePosition(49.9, 50), 0)
	T.assertEqual(select(2, hash:reducePosition(49.9, 50)), 1)
	T.assertEqual(hash:reducePosition(-0.1, -50.1), -1)
	T.assertEqual(select(2, hash:reducePosition(-0.1, -50.1)), -2)
	T.assertEqual(hash:reducePosition(100, -100), 2)
	T.assertEqual(select(2, hash:reducePosition(100, -100)), -2)
	local x, y = hash:unwrapPosition(2, -3)
	T.assertEqual(x, 100)
	T.assertEqual(y, -150)
	T.assertError(function() hash:reducePosition(0/0, 0) end, 'finite number')
	T.assertError(function() hash:unwrapPosition(math.huge, 0) end, 'finite number')
end)

T.test('constructor validates grid size', function()
	T.assertEqual(TLP2D.SpatialHashMap.new(25):getGridSize(), 25)
	T.assertError(function() TLP2D.SpatialHashMap.new(0) end, 'greater than 0')
	T.assertError(function() TLP2D.SpatialHashMap.new(-5) end, 'greater than 0')
	T.assertError(function() TLP2D.SpatialHashMap.new(0/0) end, 'greater than 0')
	T.assertError(function() TLP2D.SpatialHashMap.new(math.huge) end, 'greater than 0')
	T.assertError(function() TLP2D.SpatialHashMap.new('50') end, 'greater than 0')
end)

T.test('hashGrid produces collision-free exact cell keys', function()
	local hash = TLP2D.SpatialHashMap.new(1)
	local keyA = hash:hashGrid(19349663, -73856093)
	local keyB = hash:hashGrid(0, 0)
	T.assertNotEqual(keyA, keyB)
	T.assertEqual(hash:hashGrid(1.9, 2.9), hash:hashGrid(1, 2))
	T.assertEqual(hash:hashGrid(-0.5, -0.5), hash:hashGrid(-1, -1))
	T.assertEqual(hash:hashPosition(5, 5), hash:hashGrid(5, 5))
	T.assertError(function() hash:hashGrid(0/0, 1) end, 'finite number')
	T.assertError(function() hash:hashGrid(1, math.huge) end, 'finite number')
end)

T.test('element lifecycle: add, place, update, unplace, remove, clear', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	local id = hash:addElement('a')
	T.assertEqual(id, 1)
	T.assertEqual(hash:getElementCount(), 1)
	T.assertTrue(hash:containsElement(id))
	T.assertNil(hash:getElementBounds(id))
	T.assertEqual(#hash:queryAABB(-100, -100, 100, 100), 0)
	T.assertEqual(hash:updateElement(id, 10, 10, 20, 20), true)
	local minX, minY, maxX, maxY = hash:getElementBounds(id)
	T.assertEqual(minX, 10); T.assertEqual(minY, 10); T.assertEqual(maxX, 20); T.assertEqual(maxY, 20)
	T.assertEqual(gridTags(hash, 1, 1), 'a')
	T.assertEqual(gridTags(hash, 2, 2), 'a')
	T.assertEqual(queryTags(hash, 15, 15, 16, 16), 'a')
	T.assertEqual(queryTags(hash, 30, 30, 40, 40), '')

	-- Move far away: old cells must be completely cleared.
	T.assertEqual(hash:updateElement(id, 100, 100, 110, 110), true)
	T.assertEqual(gridTags(hash, 1, 1), '')
	T.assertEqual(gridTags(hash, 2, 2), '')
	T.assertEqual(gridTags(hash, 10, 10), 'a')
	T.assertEqual(queryTags(hash, 15, 15, 16, 16), '')
	T.assertEqual(queryTags(hash, 105, 105, 106, 106), 'a')

	-- Unplace removes cells but keeps the element ID.
	T.assertEqual(hash:updateElement(id), true)
	T.assertNil(hash:getElementBounds(id))
	T.assertTrue(hash:containsElement(id))
	T.assertEqual(hash:getElementCount(), 1)
	T.assertEqual(gridTags(hash, 10, 10), '')
	T.assertEqual(queryTags(hash, 105, 105, 106, 106), '')
	T.assertEqual(hash:updateElement(id, 0, 0, 5, 5), true)
	T.assertEqual(gridTags(hash, 0, 0), 'a')

	T.assertEqual(hash:removeElement(id), true)
	T.assertEqual(hash:removeElement(id), false)
	T.assertEqual(hash:getElementCount(), 0)
	T.assertEqual(queryTags(hash, 0, 0, 5, 5), '')

	local id2 = hash:addElement('b')
	T.assertEqual(id2, 2)
	hash:insertElement(0, 0, 5, 5, 'c') -- id 3
	T.assertEqual(hash:getElementCount(), 2)
	hash:clearElements()
	T.assertEqual(hash:getElementCount(), 0)
	T.assertEqual(#hash:queryAABB(0, 0, 5, 5), 0)
	T.assertFalse(hash:containsElement(id2))
	T.assertEqual(hash:removeElement(id2), false)
	local id4 = hash:addElement('d')
	T.assertEqual(id4, 4, 'element IDs must stay monotonic after clearElements')
end)

T.test('insertElement returns usable element and supports inverted bounds', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	local id = hash:insertElement(25, 15, 5, 5, 'x')
	T.assertEqual(hash:getElementBounds(id), 5)
	T.assertEqual(select(2, hash:getElementBounds(id)), 5)
	T.assertEqual(select(3, hash:getElementBounds(id)), 25)
	T.assertEqual(select(4, hash:getElementBounds(id)), 15)
	T.assertEqual(id, 1)
	local tags = {}
	for _, element in hash:iterateGrid(0, 0) do tags[#tags+1] = element.customData end
	T.assertDeepEqual(tags, { 'x' })
end)

T.test('queries deduplicate elements spanning multiple cells', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	hash:insertElement(0, 0, 30, 30, 'big')
	local results = hash:queryAABB(0, 0, 30, 30)
	T.assertEqual(#results, 1)
	T.assertEqual(results[1].customData, 'big')
	local results2 = hash:queryAABB(-10, -10, 50, 50)
	T.assertEqual(#results2, 1)
end)

T.test('cell footprint cap is enforced before mutation', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	T.assertError(function() hash:insertElement(-1e9, -1e9, 1e9, 1e9, 'huge') end, 'too many')
	T.assertEqual(hash:getElementCount(), 0)
	local id = hash:insertElement(0, 0, 5, 5, 'ok')
	T.assertError(function() hash:updateElement(id, -1e9, -1e9, 1e9, 1e9) end, 'too many')
	T.assertEqual(hash:getElementBounds(id), 0)
	T.assertEqual(select(3, hash:getElementBounds(id)), 5)
	T.assertError(function() hash:queryAABB(-1e9, -1e9, 1e9, 1e9) end, 'too many')
end)

T.test('invalid update bounds raise without losing placement', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	local id = hash:insertElement(20, 20, 30, 30, 'keep')
	T.assertError(function() hash:updateElement(id, 0/0, 0, 1, 1) end, 'finite')
	T.assertEqual(hash:getElementBounds(id), 20)
	T.assertError(function() hash:updateElement(id, 0, 0, math.huge, 1) end, 'finite')
	T.assertEqual(hash:getElementBounds(id), 20)
	T.assertEqual(queryTags(hash, 25, 25, 26, 26), 'keep')
	T.assertEqual(hash:updateElement(999, 0, 0, 1, 1), false)
	T.assertEqual(hash:removeElement(999), false)
end)

T.test('hash handles huge and negative coordinates without collisions', function()
	local hash = TLP2D.SpatialHashMap.new(1)
	local idA = hash:insertElement(19349663, -73856093, 19349663, -73856093, 'A')
	local idB = hash:insertElement(0, 0, 0, 0, 'B')
	T.assertEqual(queryTags(hash, 19349663, -73856093, 19349663, -73856093), 'A')
	T.assertEqual(queryTags(hash, 0, 0, 0, 0), 'B')
	T.assertEqual(gridTags(hash, 19349663, -73856093), 'A')
	T.assertEqual(gridTags(hash, 0, 0), 'B')
	T.assertNotEqual(hash:getElementBounds(idA), hash:getElementBounds(idB))
end)

T.test('iteratePosition uses world coordinates and empty grids iterate safely', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	hash:insertElement(0, 0, 5, 5, 'p')
	local found = {}
	for _, element in hash:iteratePosition(50, 55) do found[#found+1] = element.customData end
	T.assertEqual(table.concat(found), '') -- (50,55) is cell (5,5)
	found = {}
	for _, element in hash:iteratePosition(5, 5) do found[#found+1] = element.customData end
	T.assertEqual(table.concat(found), 'p')
	local count = 0
	for _ in hash:iterateGrid(1000, -1000) do count = count + 1 end
	T.assertEqual(count, 0)
	local empty = hash:iterateGrid(1000, -1000)
	T.assertType(empty, 'function')
	local first = empty(TLP2D.Utils.emptyTable, 0)
	T.assertNil(first)
end)

T.test('setGridSize validates, rebuilds, and preserves placements', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	local idA = hash:insertElement(0, 0, 5, 5, 'a')
	local idB = hash:insertElement(25, 25, 35, 35, 'b')
	T.assertError(function() hash:setGridSize(0) end, 'greater than 0')
	T.assertError(function() hash:setGridSize(0/0) end, 'greater than 0')
	T.assertEqual(hash:getGridSize(), 10)
	hash:setGridSize(10) -- no-op
	T.assertEqual(hash:getGridSize(), 10)
	hash:setGridSize(20)
	T.assertEqual(hash:getGridSize(), 20)
	T.assertEqual(hash:getElementCount(), 2)
	T.assertTrue(hash:containsElement(idA))
	T.assertEqual(select(4, hash:getElementBounds(idB)), 35)
	T.assertEqual(queryTags(hash, 0, 0, 5, 5), 'a')
	T.assertEqual(queryTags(hash, 30, 30, 31, 31), 'b')
	T.assertEqual(gridTags(hash, 1, 1), 'b')
	T.assertEqual(gridTags(hash, 0, 0), 'a')
	-- Element placement remains updateable after rebuilding.
	hash:updateElement(idA, 100, 100, 105, 105)
	T.assertEqual(queryTags(hash, 0, 0, 5, 5), '')
	T.assertEqual(queryTags(hash, 101, 101, 102, 102), 'a')
	hash:setGridSize(100)
	T.assertEqual(queryTags(hash, 101, 101, 102, 102), 'a')
	T.assertEqual(queryTags(hash, 30, 30, 31, 31), 'b')
	-- A new grid size that is too small for an existing footprint must fail atomically.
	local wide = TLP2D.SpatialHashMap.new(50)
	wide:insertElement(0, 0, 40, 40, 'wide')
	T.assertError(function() wide:setGridSize(0.0001) end, 'too many')
	T.assertEqual(wide:getGridSize(), 50)
	T.assertEqual(queryTags(wide, 10, 10, 11, 11), 'wide')
end)

T.test('clearCaches keeps live grids and removed empty grids', function()
	local hash = TLP2D.SpatialHashMap.new(10)
	local id = hash:insertElement(0, 0, 5, 5, 'c')
	hash:clearCaches()
	T.assertEqual(queryTags(hash, 0, 0, 5, 5), 'c')
	hash:removeElement(id)
	hash:clearCaches()
	T.assertEqual(queryTags(hash, 0, 0, 5, 5), '')
	T.assertEqual(hash:getElementCount(), 0)
end)

T.suite('DynAABBTree')
T.test('empty tree and insertion basics', function()
	local tree = TLP2D.DynAABBTree.new()
	T.assertEqual(tree:getElementCount(), 0)
	T.assertEqual(tree:getPlacedCount(), 0)
	T.assertEqual(tree:getHeight(), 0)
	T.assertEqual(#tree:queryAABB(0, 0, 10, 10), 0)
	T.assertEqual(#TLP2D.DynAABBTree.query(tree, 0, 0, 10, 10), 0)
	local id = tree:addElement('unplaced')
	T.assertEqual(id, 1)
	T.assertEqual(tree:getElementCount(), 1)
	T.assertEqual(tree:getPlacedCount(), 0)
	T.assertEqual(#tree:queryAABB(-1000, -1000, 1000, 1000), 0)
	T.assertTrue(tree:updateElement(id, 10, 10, 20, 20))
	T.assertEqual(tree:getPlacedCount(), 1)
	local minX, minY, maxX, maxY = tree:getElementBounds(id)
	T.assertEqual(minX, 10); T.assertEqual(minY, 10); T.assertEqual(maxX, 20); T.assertEqual(maxY, 20)
	local results = tree:queryAABB(15, 15, 16, 16)
	T.assertEqual(#results, 1)
	T.assertEqual(results[1].customData, 'unplaced')
	T.assertEqual(#tree:queryAABB(21, 21, 30, 30), 0)
	T.assertEqual(#tree:queryAABB(20, 20, 30, 30), 1, 'query bounds are inclusive')
end)

T.test('insert, update, unplace, remove, and clearElement lifecycle', function()
	local tree = TLP2D.DynAABBTree.new()
	local id = tree:insertElement(30, 20, 5, 5, 'norm')
	T.assertEqual(tree:getElementBounds(id), 5)
	T.assertEqual(select(3, tree:getElementBounds(id)), 30)
	T.assertEqual(select(4, tree:getElementBounds(id)), 20)
	T.assertEqual(tree:getHeight(), 0)
	T.assertEqual(tree:updateElement(id, 100, 100, 110, 110), true)
	T.assertEqual(#tree:queryAABB(20, 20, 25, 25), 0)
	T.assertEqual(#tree:queryAABB(105, 105, 106, 106), 1)
	T.assertEqual(tree:updateElement(id), true)
	T.assertNil(tree:getElementBounds(id))
	T.assertEqual(tree:getPlacedCount(), 0)
	T.assertEqual(tree:getHeight(), 0)
	T.assertEqual(#tree:queryAABB(105, 105, 106, 106), 0)
	T.assertTrue(tree:containsElement(id))
	T.assertEqual(tree:updateElement(id, 0, 0, 2, 2), true)
	T.assertEqual(tree:removeElement(id), true)
	T.assertEqual(tree:removeElement(id), false)
	T.assertEqual(tree:getElementCount(), 0)
	T.assertEqual(tree:getHeight(), 0)
	T.assertEqual(#tree:queryAABB(0, 0, 2, 2), 0)

	local id2 = tree:insertElement(0, 0, 1, 1, 'a')
	local id3 = tree:insertElement(2, 2, 3, 3, 'b')
	tree:clearElements()
	T.assertEqual(tree:getElementCount(), 0)
	T.assertEqual(tree:getPlacedCount(), 0)
	T.assertEqual(tree:getHeight(), 0)
	T.assertFalse(tree:containsElement(id2))
	T.assertEqual(tree:removeElement(id3), false)
	local id4 = tree:addElement('new')
	T.assertTrue(id4 > id3, 'tree element IDs must stay monotonic after clearElements')
	tree:clearCaches()
	T.assertEqual(tree:getElementCount(), 1)
end)

T.test('invalid bounds and missing IDs do not mutate state', function()
	local tree = TLP2D.DynAABBTree.new()
	local id = tree:insertElement(0, 0, 10, 10, 'keep')
	T.assertError(function() tree:insertElement(0, 0/0, 10, 10, 'x') end, 'finite')
	T.assertError(function() tree:insertElement('a', 0, 10, 10, 'x') end, 'finite')
	T.assertError(function() tree:updateElement(id, 0, 0, math.huge, 10) end, 'finite')
	T.assertEqual(tree:getElementCount(), 1)
	T.assertEqual(tree:getElementBounds(id), 0)
	T.assertEqual(select(4, tree:getElementBounds(id)), 10)
	T.assertEqual(tree:updateElement(12345, 0, 0, 1, 1), false)
	T.assertEqual(tree:removeElement(12345), false)
	T.assertFalse(tree:containsElement(12345))
	T.assertError(function() tree:queryAABB(0/0, 0, 1, 1) end, 'finite')
end)

T.test('randomized inserts, updates, removals match brute force queries', function()
	math.randomseed(123456)
	local tree = TLP2D.DynAABBTree.new()
	local elements = {}
	local nextTag = 1
	local function addRandom()
		local x = math.random() * 300 - 150
		local y = math.random() * 300 - 150
		local w = math.random() * 20
		local h = math.random() * 20
		local tag = 'e' .. nextTag
		nextTag = nextTag + 1
		local id = tree:insertElement(x, y, x + w, y + h, tag)
		elements[#elements + 1] = { id = id, minX = x, minY = y, maxX = x + w, maxY = y + h, tag = tag, alive = true }
	end
	for _ = 1, 120 do addRandom() end
	for _ = 1, 120 do
		local list = tree:queryAABB(-70, -70, 70, 70)
		local actual = {}
		for i = 1, #list do actual[#actual + 1] = list[i].customData end
		table.sort(actual)
		local expected = {}
		for _, e in ipairs(elements) do
			if e.alive and not (e.maxX < -70 or e.minX > 70 or e.maxY < -70 or e.minY > 70) then
				expected[#expected + 1] = e.tag
			end
		end
		table.sort(expected)
		T.assertEqual(table.concat(actual, ','), table.concat(expected, ','))
	end
	-- Updates, removals, and additions.
	for i = 1, #elements do
		local e = elements[i]
		if e.alive and i % 3 == 0 then
			local x = math.random() * 300 - 150
			local y = math.random() * 300 - 150
			local w = math.random() * 20
			local h = math.random() * 20
			tree:updateElement(e.id, x, y, x + w, y + h)
			e.minX, e.minY, e.maxX, e.maxY = x, y, x + w, y + h
		elseif e.alive and i % 4 == 0 then
			tree:removeElement(e.id)
			e.alive = false
		end
	end
	for _ = 1, 40 do addRandom() end
	local placed = 0
	for _, e in ipairs(elements) do if e.alive then placed = placed + 1 end end
	T.assertEqual(tree:getElementCount(), placed)
	T.assertEqual(tree:getPlacedCount(), placed)
	for _ = 1, 80 do
		local qx1 = math.random() * 340 - 170
		local qy1 = math.random() * 340 - 170
		local qx2 = qx1 + math.random() * 80
		local qy2 = qy1 + math.random() * 80
		local list = tree:queryAABB(qx1, qy1, qx2, qy2)
		local actual = {}
		for i = 1, #list do actual[#actual + 1] = list[i].customData end
		table.sort(actual)
		local expected = {}
		for _, e in ipairs(elements) do
			if e.alive and not (e.maxX < qx1 or e.minX > qx2 or e.maxY < qy1 or e.minY > qy2) then
				expected[#expected + 1] = e.tag
			end
		end
		table.sort(expected)
		T.assertEqual(table.concat(actual, ','), table.concat(expected, ','))
	end
	T.assertTrue(tree:getHeight() < 40, 'tree height should stay bounded after rebuilds')
	T.assertFinite(tree:getHeight())
end)

return true
