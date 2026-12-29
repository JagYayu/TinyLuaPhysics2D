--#region DynAABBTree

--- Dynamic AABB tree (bounding volume hierarchy). It mirrors the element
--- lifecycle of SpatialHashMap: addElement/insertElement, updateElement,
--- removeElement, containsElement, clearElements and queryAABB.
--- Elements keep mutable customData references and monotonically increasing
--- IDs; the tree periodically rebalances itself when insertion order degrades
--- the hierarchy.
---@class TLP2D.DynAABBTree
TLP2D.DynAABBTree = {}

local dynAABBTreeMetatable = { __index = TLP2D.DynAABBTree }

local function dynBoundsNormalize(minX, minY, maxX, maxY, level)
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments 'minX, minY, maxX, maxY': finite numbers expected", (level or 1) + 1)
	end
	if minX > maxX then
		minX, maxX = maxX, minX
	end
	if minY > maxY then
		minY, maxY = maxY, minY
	end
	return minX, minY, maxX, maxY
end

--- Create an empty dynamic AABB tree.
---@return TLP2D.DynAABBTree tree New empty tree.
function TLP2D.DynAABBTree.new()
	local tree = {
		_elementLatestID = 0,
		_elements = {},
		_nodes = {},
		_nextNodeID = 1,
		_freeNodeIDs = {},
		_root = nil,
		_placedCount = 0,
	}
	return setmetatable(tree, dynAABBTreeMetatable)
end

local function dynNodePerimeter(node)
	-- Keep both differences intact. Reassociation changes insertion ties.
	local width, height = node.maxX - node.minX, node.maxY - node.minY
	return 2 * (width + height)
end

local function dynNodeUnionPerimeter(node, minX, minY, maxX, maxY)
	local uMinX = node.minX < minX and node.minX or minX
	local uMinY = node.minY < minY and node.minY or minY
	local uMaxX = node.maxX > maxX and node.maxX or maxX
	local uMaxY = node.maxY > maxY and node.maxY or maxY
	local width, height = uMaxX - uMinX, uMaxY - uMinY
	return 2 * (width + height)
end

local function TLP2D_DynAABBTree_allocateNode(tree)
	local id = table.remove(tree._freeNodeIDs)
	local node
	if id then
		node = tree._nodes[id]
	else
		id = tree._nextNodeID
		tree._nextNodeID = id + 1
		node = {}
		tree._nodes[id] = node
	end
	node.id = id
	node.parent = nil
	node.left = nil
	node.right = nil
	node.height = 0
	node.elementID = nil
	node.minX = 0
	node.minY = 0
	node.maxX = 0
	node.maxY = 0
	return id, node
end

local function dynFreeNode(tree, nodeID)
	local node = tree._nodes[nodeID]
	if not node then
		return
	end
	node.parent = nil
	node.left = nil
	node.right = nil
	node.elementID = nil
	tree._freeNodeIDs[#tree._freeNodeIDs + 1] = nodeID
end

local function dynRefitFrom(tree, nodeID)
	local nodes = tree._nodes
	local id = nodeID
	while id do
		local node = nodes[id]
		if node.left then
			local left = nodes[node.left]
			local right = nodes[node.right]
			node.minX = left.minX < right.minX and left.minX or right.minX
			node.minY = left.minY < right.minY and left.minY or right.minY
			node.maxX = left.maxX > right.maxX and left.maxX or right.maxX
			node.maxY = left.maxY > right.maxY and left.maxY or right.maxY
			local leftHeight = left.height
			local rightHeight = right.height
			node.height = (leftHeight > rightHeight and leftHeight or rightHeight) + 1
		end
		id = node.parent
	end
end

local function dynLog2Ceil(value)
	local result = 0
	local power = 1
	while power < value do
		power = power * 2
		result = result + 1
	end
	return result
end

local function dynBuildSubtree(tree, ids, depth)
	local count = #ids
	if count == 0 then
		return nil
	elseif count == 1 then
		return ids[1]
	end
	local nodes = tree._nodes
	local minCenterX = math_huge
	local minCenterY = math_huge
	local maxCenterX = -math_huge
	local maxCenterY = -math_huge
	for i = 1, count do
		local node = nodes[ids[i]]
		local centerX = (node.minX + node.maxX) * 0.5
		local centerY = (node.minY + node.maxY) * 0.5
		if centerX < minCenterX then
			minCenterX = centerX
		end
		if centerX > maxCenterX then
			maxCenterX = centerX
		end
		if centerY < minCenterY then
			minCenterY = centerY
		end
		if centerY > maxCenterY then
			maxCenterY = centerY
		end
	end
	local splitX = (maxCenterX - minCenterX) >= (maxCenterY - minCenterY)
	table_sort(ids, function(a, b)
		local nodeA = nodes[a]
		local nodeB = nodes[b]
		local centerA, centerB
		if splitX then
			centerA = nodeA.minX + nodeA.maxX
			centerB = nodeB.minX + nodeB.maxX
		else
			centerA = nodeA.minY + nodeA.maxY
			centerB = nodeB.minY + nodeB.maxY
		end
		if centerA == centerB then
			return a < b
		end
		return centerA < centerB
	end)
	local middle = math_floor(count * 0.5)
	local leftIDs = {}
	local rightIDs = {}
	for i = 1, middle do
		leftIDs[i] = ids[i]
	end
	for i = middle + 1, count do
		rightIDs[i - middle] = ids[i]
	end
	local leftRoot = dynBuildSubtree(tree, leftIDs, depth + 1)
	local rightRoot = dynBuildSubtree(tree, rightIDs, depth + 1)
	local parentID, parent = TLP2D_DynAABBTree_allocateNode(tree)
	parent.left = leftRoot
	parent.right = rightRoot
	parent.elementID = nil
	nodes[leftRoot].parent = parentID
	nodes[rightRoot].parent = parentID
	local left = nodes[leftRoot]
	local right = nodes[rightRoot]
	parent.minX = left.minX < right.minX and left.minX or right.minX
	parent.minY = left.minY < right.minY and left.minY or right.minY
	parent.maxX = left.maxX > right.maxX and left.maxX or right.maxX
	parent.maxY = left.maxY > right.maxY and left.maxY or right.maxY
	parent.height = (left.height > right.height and left.height or right.height) + 1
	return parentID
end

local function dynRebuild(tree)
	-- Reclaim every node and rebuild a balanced hierarchy from current leaves.
	tree._nodes = {}
	tree._nextNodeID = 1
	tree._freeNodeIDs = {}
	tree._root = nil
	local ids = {}
	for elementID, element in pairs(tree._elements) do
		element.nodeID = nil
		if element.minX ~= nil then
			local nodeID, node = TLP2D_DynAABBTree_allocateNode(tree)
			node.minX = element.minX
			node.minY = element.minY
			node.maxX = element.maxX
			node.maxY = element.maxY
			node.elementID = elementID
			element.nodeID = nodeID
			ids[#ids + 1] = nodeID
		end
	end
	if #ids > 0 then
		tree._root = dynBuildSubtree(tree, ids, 0)
	end
	tree._placedCount = #ids
end

local function dynMaybeRebuild(tree)
	if tree._placedCount <= 1 then
		return
	end
	local rootID = tree._root
	if not rootID then
		return
	end
	local limit = 2 * dynLog2Ceil(tree._placedCount + 1) + 8
	if tree._nodes[rootID].height > limit then
		dynRebuild(tree)
	end
end

local function TLP2D_DynAABBTree_findBestSibling(tree, leafID)
	local nodes = tree._nodes
	local leaf = nodes[leafID]
	local nodeID = tree._root
	while true do
		local node = nodes[nodeID]
		if not node.left then
			return nodeID
		end
		local left = nodes[node.left]
		local right = nodes[node.right]
		local area = dynNodePerimeter(node)
		local combinedArea = dynNodeUnionPerimeter(node, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY)
		local cost = 2 * combinedArea
		local inheritanceCost = 2 * (combinedArea - area)
		local costLeft
		if left.left then
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) - dynNodePerimeter(left) + inheritanceCost
		else
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) + inheritanceCost
		end
		local costRight
		if right.left then
			costRight = dynNodeUnionPerimeter(right, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) - dynNodePerimeter(right) + inheritanceCost
		else
			costRight = dynNodeUnionPerimeter(right, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) + inheritanceCost
		end
		if cost < costLeft and cost < costRight then
			return nodeID
		end
		if costLeft < costRight then
			nodeID = node.left
		else
			nodeID = node.right
		end
	end
end

local function dynBalancePath(tree, nodeID)
	local nodes = tree._nodes
	local iA = nodeID
	while iA do
		local A = nodes[iA]
		local iB, iC = A.left, A.right
		if not iB or not iC then
			iA = A.parent
		else
			local B, C = nodes[iB], nodes[iC]
			local balance = C.height - B.height
			local nextID = A.parent
			if balance > 1 then
				local iF = A.parent
				nextID = iF
				local iG = C.left
				local iH = C.right
				local G, H = nodes[iG], nodes[iH]
				C.parent = iF
				C.left = iA
				A.parent = iC
				A.right = iG
				if iG then G.parent = iA end
				if iF then
					local F = nodes[iF]
					if F.left == iA then F.left = iC else F.right = iC end
				else
					tree._root = iC
				end
				A.minX = B.minX < G.minX and B.minX or G.minX
				A.minY = B.minY < G.minY and B.minY or G.minY
				A.maxX = B.maxX > G.maxX and B.maxX or G.maxX
				A.maxY = B.maxY > G.maxY and B.maxY or G.maxY
				A.height = (B.height > G.height and B.height or G.height) + 1
				C.minX = A.minX < H.minX and A.minX or H.minX
				C.minY = A.minY < H.minY and A.minY or H.minY
				C.maxX = A.maxX > H.maxX and A.maxX or H.maxX
				C.maxY = A.maxY > H.maxY and A.maxY or H.maxY
				C.height = (A.height > H.height and A.height or H.height) + 1
			elseif balance < -1 then
				local iF = A.parent
				nextID = iF
				local iG = B.left
				local iH = B.right
				local G, H = nodes[iG], nodes[iH]
				B.parent = iF
				B.right = iA
				A.parent = iB
				A.left = iH
				if iH then H.parent = iA end
				if iF then
					local F = nodes[iF]
					if F.left == iA then F.left = iB else F.right = iB end
				else
					tree._root = iB
				end
				A.minX = H.minX < C.minX and H.minX or C.minX
				A.minY = H.minY < C.minY and H.minY or C.minY
				A.maxX = H.maxX > C.maxX and H.maxX or C.maxX
				A.maxY = H.maxY > C.maxY and H.maxY or C.maxY
				A.height = (H.height > C.height and H.height or C.height) + 1
				B.minX = G.minX < A.minX and G.minX or A.minX
				B.minY = G.minY < A.minY and G.minY or A.minY
				B.maxX = G.maxX > A.maxX and G.maxX or A.maxX
				B.maxY = G.maxY > A.maxY and G.maxY or A.maxY
				B.height = (G.height > A.height and G.height or A.height) + 1
			end
			iA = nextID
		end
	end
end

local function TLP2D_DynAABBTree_insertLeaf(tree, elementID, element)
	local nodes = tree._nodes
	local leafID, leaf = TLP2D_DynAABBTree_allocateNode(tree)
	leaf.minX = element.minX
	leaf.minY = element.minY
	leaf.maxX = element.maxX
	leaf.maxY = element.maxY
	leaf.elementID = elementID
	element.nodeID = leafID
	tree._placedCount = tree._placedCount + 1
	if not tree._root then
		tree._root = leafID
		return
	end
	local siblingID = TLP2D_DynAABBTree_findBestSibling(tree, leafID)
	local sibling = nodes[siblingID]
	local oldParentID = sibling.parent
	local newParentID, newParent = TLP2D_DynAABBTree_allocateNode(tree)
	newParent.parent = oldParentID
	newParent.left = siblingID
	newParent.right = leafID
	newParent.elementID = nil
	leaf.parent = newParentID
	sibling.parent = newParentID
	newParent.minX = sibling.minX < leaf.minX and sibling.minX or leaf.minX
	newParent.minY = sibling.minY < leaf.minY and sibling.minY or leaf.minY
	newParent.maxX = sibling.maxX > leaf.maxX and sibling.maxX or leaf.maxX
	newParent.maxY = sibling.maxY > leaf.maxY and sibling.maxY or leaf.maxY
	newParent.height = sibling.height + 1
	if oldParentID then
		local oldParent = nodes[oldParentID]
		if oldParent.left == siblingID then
			oldParent.left = newParentID
		else
			oldParent.right = newParentID
		end
		dynRefitFrom(tree, oldParentID)
	else
		tree._root = newParentID
	end
	dynBalancePath(tree, newParentID)
end

local function TLP2D_DynAABBTree_removeLeaf(tree, element)
	local nodes = tree._nodes
	local leafID = element.nodeID
	if not leafID then
		return
	end
	local leaf = nodes[leafID]
	if not leaf then
		element.nodeID = nil
		return
	end
	tree._placedCount = tree._placedCount - 1
	if leafID == tree._root then
		tree._root = nil
		dynFreeNode(tree, leafID)
		element.nodeID = nil
		return
	end
	local parentID = leaf.parent
	local parent = nodes[parentID]
	local grandParentID = parent.parent
	local siblingID = parent.left == leafID and parent.right or parent.left
	if grandParentID then
		local grandParent = nodes[grandParentID]
		if grandParent.left == parentID then
			grandParent.left = siblingID
		else
			grandParent.right = siblingID
		end
		nodes[siblingID].parent = grandParentID
		dynFreeNode(tree, leafID)
		dynFreeNode(tree, parentID)
		dynRefitFrom(tree, grandParentID)
	else
		tree._root = siblingID
		nodes[siblingID].parent = nil
		dynFreeNode(tree, leafID)
		dynFreeNode(tree, parentID)
	end
	element.nodeID = nil
end

--- Remove every element and reset the tree nodes. Element IDs keep increasing
--- from the previous maximum so stale IDs never alias new elements.
function TLP2D.DynAABBTree:clearElements()
	self._elements = {}
	self._nodes = {}
	self._nextNodeID = 1
	self._freeNodeIDs = {}
	self._root = nil
	self._placedCount = 0
end

--- Clear lazily built caches. The dynamic tree keeps no lazy caches, so this
--- method exists for API symmetry with SpatialHashMap.
function TLP2D.DynAABBTree:clearCaches()
	-- The tree has no lazily-built caches yet; kept for API symmetry.
end

--- Allocate an unplaced element ID with arbitrary caller data. The element is
--- not inserted into the hierarchy until insertElement/updateElement is called.
---@param customData any Payload attached to the element (never modified by the tree).
---@return integer elementID Monotonic element identifier.
function TLP2D.DynAABBTree:addElement(customData)
	local elementID = self._elementLatestID + 1
	self._elementLatestID = elementID
	self._elements[elementID] = {
		elementID = elementID,
		customData = customData,
		placed = false,
	}
	return elementID
end

--- Check whether an element ID is currently allocated.
---@param elementID integer Element identifier to test.
---@return boolean exists True when the element ID is allocated.
function TLP2D.DynAABBTree:containsElement(elementID)
	return self._elements[elementID] ~= nil
end

--- Allocate and insert an element with the given world-space bounds. Bounds
--- are finite numbers and are normalized when min/max are swapped.
---@param minX number Minimum X extent.
---@param minY number Minimum Y extent.
---@param maxX number Maximum X extent.
---@param maxY number Maximum Y extent.
---@param customData any Payload attached to the element.
---@return integer elementID New element identifier.
function TLP2D.DynAABBTree:insertElement(minX, minY, maxX, maxY, customData)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	local elementID = self:addElement(customData)
	local element = self._elements[elementID]
	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY
	element.placed = true
	TLP2D_DynAABBTree_insertLeaf(self, elementID, element)
	dynMaybeRebuild(self)
	return elementID
end

--- Move an existing element to new bounds. Passing no bounds (all four nil)
--- removes the element from the hierarchy while keeping its ID allocated.
--- Returns false when the element ID does not exist.
---@param elementID integer Element identifier returned by addElement/insertElement.
---@param minX? number Minimum X extent; omit all four bounds to unplace.
---@param minY? number Minimum Y extent.
---@param maxX? number Maximum X extent.
---@param maxY? number Maximum Y extent.
---@return boolean updated True when the element exists and was updated.
function TLP2D.DynAABBTree:updateElement(elementID, minX, minY, maxX, maxY)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		if element.nodeID then
			TLP2D_DynAABBTree_removeLeaf(self, element)
		end
		element.placed = false
		element.minX, element.minY, element.maxX, element.maxY = nil, nil, nil, nil
		dynMaybeRebuild(self)
		return true
	end
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	if element.nodeID then
		TLP2D_DynAABBTree_removeLeaf(self, element)
	end
	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY
	element.placed = true
	TLP2D_DynAABBTree_insertLeaf(self, elementID, element)
	dynMaybeRebuild(self)
	return true
end

--- Remove an element from the hierarchy and free its ID.
---@param elementID integer Element identifier.
---@return boolean removed True when the element existed and was removed.
function TLP2D.DynAABBTree:removeElement(elementID)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if element.nodeID then
		TLP2D_DynAABBTree_removeLeaf(self, element)
	end
	self._elements[elementID] = nil
	dynMaybeRebuild(self)
	return true
end

--- Get the stored bounds of a placed element.
---@param elementID integer Element identifier.
---@return number? minX Minimum X extent, or nil when absent/unplaced.
---@return number? minY Minimum Y extent, or nil when absent/unplaced.
---@return number? maxX Maximum X extent, or nil when absent/unplaced.
---@return number? maxY Maximum Y extent, or nil when absent/unplaced.
function TLP2D.DynAABBTree:getElementBounds(elementID)
	local element = self._elements[elementID]
	if element and element.placed then
		return element.minX, element.minY, element.maxX, element.maxY
	end
	return nil
end

--- Count allocated elements, including unplaced ones.
---@return integer count Total allocated element count.
function TLP2D.DynAABBTree:getElementCount()
	local count = 0
	for _ in pairs(self._elements) do
		count = count + 1
	end
	return count
end

--- Count elements currently placed in the hierarchy.
---@return integer count Number of placed elements.
function TLP2D.DynAABBTree:getPlacedCount()
	return self._placedCount
end

--- Get the current hierarchy height (0 for an empty tree).
---@return integer height Tree height in edges.
function TLP2D.DynAABBTree:getHeight()
	if self._root then
		return self._nodes[self._root].height
	end
	return 0
end

--- Return all placed elements whose bounds overlap the query AABB (inclusive
--- touching). The returned list is freshly allocated and unordered.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.DynAABBTreeElement[] elements Overlapping elements (fresh array).
function TLP2D.DynAABBTree:queryAABB(minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	local results = {}
	if not self._root then
		return results
	end
	local nodes = self._nodes
	local stack = { self._root }
	local stackSize = 1
	local resultCount = 0
	while stackSize > 0 do
		local nodeID = stack[stackSize]
		stack[stackSize] = nil
		stackSize = stackSize - 1
		local node = nodes[nodeID]
		if node and node.maxX >= minX and node.minX <= maxX and node.maxY >= minY and node.minY <= maxY then
			if node.left then
				stackSize = stackSize + 1
				stack[stackSize] = node.left
				stackSize = stackSize + 1
				stack[stackSize] = node.right
			else
				local element = self._elements[node.elementID]
				if element then
					resultCount = resultCount + 1
					results[resultCount] = element
				end
			end
		end
	end
	return results
end

--- Static alias for queryAABB(). Useful when passing the query as a callback.
---@param tree TLP2D.DynAABBTree Tree to query.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.DynAABBTreeElement[] elements Overlapping elements (fresh array).
function TLP2D.DynAABBTree.query(tree, minX, minY, maxX, maxY)
	return tree:queryAABB(minX, minY, maxX, maxY)
end

--- Private allocation-free query used by the World broadphase. Instead of
--- returning a fresh array it fills a caller-provided reusable results table
--- and returns the number of written entries. The caller owns both tables.
function physicsInternal.dynTreeQueryInto(tree, minX, minY, maxX, maxY, stack, results)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	if not tree._root then
		return 0
	end
	local nodes = tree._nodes
	local stackSize = 1
	stack[1] = tree._root
	local count = 0
	while stackSize > 0 do
		local nodeID = stack[stackSize]
		stack[stackSize] = nil
		stackSize = stackSize - 1
		local node = nodes[nodeID]
		if node and node.maxX >= minX and node.minX <= maxX and node.maxY >= minY and node.minY <= maxY then
			if node.left then
				stackSize = stackSize + 1
				stack[stackSize] = node.left
				stackSize = stackSize + 1
				stack[stackSize] = node.right
			else
				local element = tree._elements[node.elementID]
				if element then
					count = count + 1
					results[count] = element
				end
			end
		end
	end
	return count
end

--#endregion

--#region SpatialHashMap

--- Uniform-grid spatial hash broadphase. Elements can span multiple cells;
--- queries return each overlapping element once. Cell keys are collision-free
--- strings derived from exact floor grid coordinates.
---@class TLP2D.SpatialHashMap
TLP2D.SpatialHashMap = {}

local spatialHashMapMetatable = { __index = TLP2D.SpatialHashMap }

--- Default cell size used by SpatialHashMap.new() when gridSize is omitted.
--- This value is public and mutable; changing it affects newly created hashes
--- only. Positive finite numbers are valid.
---@type number
TLP2D.SpatialHashMap.DefaultGridSize = 50
--- Default maximum footprint (in cells) allowed per element when maximumCells
--- is omitted. Public and mutable; changing it affects newly created hashes
--- only. Positive integers are valid.
---@type integer
TLP2D.SpatialHashMap.DefaultMaximumCells = 100000

local function spatialHashMapValidateGridSize(gridSize, argIndex, argName, level)
	if not isNumber(gridSize) or gridSize <= 0 then
		error(
			string_format("bad argument #%d '%s': finite number greater than 0 expected", argIndex, argName),
			(level or 1) + 1
		)
	end
	return gridSize
end

local function spatialHashMapValidateMaximumCells(maximumCells, argIndex, argName, level)
	if not isInteger(maximumCells) or maximumCells < 1 then
		error(
			string_format("bad argument #%d '%s': positive integer expected got %s", argIndex, argName, tostring(maximumCells)),
			(level or 1) + 1
		)
	end
	return maximumCells
end

local function spatialHashMapValidateBounds(minX, minY, maxX, maxY, level)
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments 'minX, minY, maxX, maxY': finite numbers expected", (level or 1) + 1)
	end
	if minX > maxX then
		minX, maxX = maxX, minX
	end
	if minY > maxY then
		minY, maxY = maxY, minY
	end
	return minX, minY, maxX, maxY
end

--- Create an empty spatial hash.
---@param gridSize? number Positive finite cell size in world units. Defaults to TLP2D.SpatialHashMap.DefaultGridSize.
---@param maximumCells? integer Maximum cells one element or query may span. Defaults to TLP2D.SpatialHashMap.DefaultMaximumCells.
---@return TLP2D.SpatialHashMap spatialHashMap New empty spatial hash.
function TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	if gridSize == nil then
		gridSize = TLP2D.SpatialHashMap.DefaultGridSize
	end
	if maximumCells == nil then
		maximumCells = TLP2D.SpatialHashMap.DefaultMaximumCells
	end
	spatialHashMapValidateGridSize(gridSize, 1, "gridSize", 2)
	spatialHashMapValidateMaximumCells(maximumCells, 2, "maximumCells", 2)
	local spatialHashMap = {
		_gridSize = gridSize,
		_invGridSize = 1 / gridSize,
		_maximumCells = maximumCells,
		_elementLatestID = 0,
		_elements = {},
		_cellRows = {},
		_freeGrids = {},
	}
	return setmetatable(spatialHashMap, spatialHashMapMetatable)
end

--- Remove all elements and grid buckets. Element IDs stay monotonic so stale
--- identifiers can never refer to newly added elements.
function TLP2D.SpatialHashMap:clearElements()
	-- IDs stay monotonic so old IDs/iterators never alias newly inserted elements.
	self._elements = {}
	self._cellRows = {}
	self._freeGrids = {}
end

--- Remove empty grid buckets left in the internal cell map.
function TLP2D.SpatialHashMap:clearCaches()
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids
	for gx, row in pairs(cellRows) do
		for gy, grid in pairs(row) do
			if not grid.list[1] then
				row[gy] = nil
				grid.gx, grid.gy = nil, nil
				freeGrids[#freeGrids + 1] = grid
			end
		end
		if next(row) == nil then
			cellRows[gx] = nil
		end
	end
end

--- Convert a world position to the integer grid cell containing it.
---@param x number World X coordinate.
---@param y number World Y coordinate.
---@return integer gridX Floor(x / gridSize).
---@return integer gridY Floor(y / gridSize).
function TLP2D.SpatialHashMap:reducePosition(x, y)
	assertFiniteNumber(x, 1, "x", 1)
	assertFiniteNumber(y, 2, "y", 1)
	local invSize = self._invGridSize
	return math_floor(x * invSize), math_floor(y * invSize)
end

--- Convert integer grid coordinates back to the world-space cell origin.
---@param gridX number Grid X coordinate.
---@param gridY number Grid Y coordinate.
---@return number posX gridX * gridSize.
---@return number posY gridY * gridSize.
function TLP2D.SpatialHashMap:unwrapPosition(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	local size = self._gridSize
	return gridX * size, gridY * size
end

--- Exact, collision-free cell key. The cell indices are computed with floor so
--- grid coordinate inputs need not be pre-rounded; non-integers address the
--- cell containing that grid coordinate.
---@param gridX number Grid X coordinate.
---@param gridY number Grid Y coordinate.
---@return string hashKey Unique key for the floored cell.
function TLP2D.SpatialHashMap:hashGrid(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	return string_format("%.17g,%.17g", math_floor(gridX), math_floor(gridY))
end

--- Hash a world position to the key of its containing grid cell.
---@param posX number World X coordinate.
---@param posY number World Y coordinate.
---@return string hashKey Cell key.
function TLP2D.SpatialHashMap:hashPosition(posX, posY)
	local gridX, gridY = self:reducePosition(posX, posY)
	return self:hashGrid(gridX, gridY)
end

--- Current cell size in world units.
---@return number gridSize Positive cell size.
function TLP2D.SpatialHashMap:getGridSize()
	return self._gridSize
end

--- Current maximum number of cells one element or query may span.
---@return integer maximumCells Positive integer cell limit.
function TLP2D.SpatialHashMap:getMaximumCells()
	return self._maximumCells
end

--- Count allocated elements, including those without bounds.
---@return integer count Total allocated element count.
function TLP2D.SpatialHashMap:getElementCount()
	local count = 0
	for _ in pairs(self._elements) do
		count = count + 1
	end
	return count
end

--- Get the stored bounds of an element that has a placement.
---@param elementID integer Element identifier.
---@return number? minX Minimum X extent, or nil when absent/unplaced.
---@return number? minY Minimum Y extent, or nil when absent/unplaced.
---@return number? maxX Maximum X extent, or nil when absent/unplaced.
---@return number? maxY Maximum Y extent, or nil when absent/unplaced.
function TLP2D.SpatialHashMap:getElementBounds(elementID)
	local element = self._elements[elementID]
	if element and element.minX ~= nil then
		return element.minX, element.minY, element.maxX, element.maxY
	end
	return nil
end

local function spatialHashMapGetCellRange(self, minX, minY, maxX, maxY, allowFallback)
	local invGridSize = self._invGridSize
	local minGridX = math_floor(minX * invGridSize)
	local minGridY = math_floor(minY * invGridSize)
	local maxGridX = math_floor(maxX * invGridSize)
	local maxGridY = math_floor(maxY * invGridSize)
	local width = maxGridX - minGridX + 1
	local height = maxGridY - minGridY + 1
	if width <= 0 or height <= 0 or not isNumber(width) or not isNumber(height) or width * height > self._maximumCells then
		if allowFallback then return nil end
		error("argument bounds span too many spatial hash cells", 0)
	end
	return minGridX, minGridY, maxGridX, maxGridY
end

function physicsInternal.validateHashPlacement(map, bounds)
	local a, b, c, d = spatialHashMapValidateBounds(bounds[1], bounds[2], bounds[3], bounds[4], 1)
	spatialHashMapGetCellRange(map, a, b, c, d)
end

local function spatialHashMapEmplaceElement(self, elementID, element, minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 2)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local cellGrids = element.cellGrids
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids

	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY

	local count = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			if not row then
				row = {}
				cellRows[gx] = row
			end
			local grid = row[gy]
			if not grid then
				grid = freeGrids[#freeGrids]
				if grid then
					freeGrids[#freeGrids] = nil
					grid.gx, grid.gy = gx, gy
				else
					grid = { gx = gx, gy = gy, list = {}, set = {} }
				end
				row[gy] = grid
			end
			count = count + 1
			cellGrids[count] = grid
			local list = grid.list
			local listIndex = #list + 1
			list[listIndex] = element
			grid.set[elementID] = listIndex
		end
	end
end

local function spatialHashMapEraseElement(self, elementID, element)
	local cellGrids = element.cellGrids
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids

	for i = #cellGrids, 1, -1 do
		local grid = cellGrids[i]
		if grid then
			local removeIndex = grid.set[elementID]
			if removeIndex then
				local gridList = grid.list
				local lastIndex = #gridList
				if removeIndex ~= lastIndex then
					local movedElement = gridList[lastIndex]
					gridList[removeIndex] = movedElement
					grid.set[movedElement.elementID] = removeIndex
				end
				gridList[lastIndex] = nil
				grid.set[elementID] = nil
			end
			if not grid.list[1] then
				local row = cellRows[grid.gx]
				if row then row[grid.gy] = nil end
				grid.gx, grid.gy = nil, nil
				freeGrids[#freeGrids + 1] = grid
			end
		end
		cellGrids[i] = nil
	end

	element.minX, element.minY, element.maxX, element.maxY = nil, nil, nil, nil
end

--- Allocate an element ID without placing it in any grid cell.
---@param customData any Payload attached to the element.
---@return integer elementID Monotonic element identifier.
function TLP2D.SpatialHashMap:addElement(customData)
	local elementID = self._elementLatestID + 1
	self._elementLatestID = elementID
	self._elements[elementID] = {
		elementID = elementID,
		customData = customData,
		cellGrids = {},
		minX = nil,
		minY = nil,
		maxX = nil,
		maxY = nil,
	}
	return elementID
end

--- Allocate and insert an element spanning the given world-space AABB. The
--- bounds must not touch more than the instance maximumCells value.
---@param minX number Minimum X extent.
---@param minY number Minimum Y extent.
---@param maxX number Maximum X extent.
---@param maxY number Maximum Y extent.
---@param customData any Payload attached to the element.
---@return integer elementID New element identifier.
function TLP2D.SpatialHashMap:insertElement(minX, minY, maxX, maxY, customData)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local elementID = self:addElement(customData)
	spatialHashMapEmplaceElement(self, elementID, self._elements[elementID], minX, minY, maxX, maxY)
	return elementID
end

--- Check whether an element ID is currently allocated.
---@param elementID integer Element identifier to test.
---@return boolean exists True when the element ID is allocated.
function TLP2D.SpatialHashMap:containsElement(elementID)
	return self._elements[elementID] ~= nil
end

--- Update an element placement. Passing no bounds removes only its placement
--- while keeping the element ID allocated. Invalid bounds raise without changing
--- the existing placement.
---@param elementID integer Element identifier returned by addElement/insertElement.
---@param minX? number Minimum X extent; omit all four bounds to unplace.
---@param minY? number Minimum Y extent.
---@param maxX? number Maximum X extent.
---@param maxY? number Maximum Y extent.
---@return boolean updated True when the element exists and was updated.
function TLP2D.SpatialHashMap:updateElement(elementID, minX, minY, maxX, maxY)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		spatialHashMapEraseElement(self, elementID, element)
		return true
	end
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	spatialHashMapEraseElement(self, elementID, element)
	spatialHashMapEmplaceElement(self, elementID, element, minX, minY, maxX, maxY)
	return true
end

--- Remove an element and erase it from every cell it occupies.
---@param elementID integer Element identifier.
---@return boolean removed True when the element existed and was removed.
function TLP2D.SpatialHashMap:removeElement(elementID)
	local element = self._elements[elementID]
	if element then
		spatialHashMapEraseElement(self, elementID, element)
		self._elements[elementID] = nil
		return true
	end
	return false
end

--- Iterate elements in one grid cell. Returns the same generic-for triple as
--- ipairs(): iterator function, list, initial index 0. An empty cell yields an
--- empty iterator and allocates nothing.
---@param gridX number Grid X coordinate (floored).
---@param gridY number Grid Y coordinate (floored).
---@return fun(tbl: TLP2D.SpatialHashMapElement[], index: integer): TLP2D.SpatialHashMapElement
---@return TLP2D.SpatialHashMapElement[]
---@return integer
function TLP2D.SpatialHashMap:iterateGrid(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	local row = self._cellRows[math_floor(gridX)]
	local grid = row and row[math_floor(gridY)]
	if grid then
		return ipairs(grid.list)
	else
		return ipairs(TLP2D_Utils_emptyTable)
	end
end

--- Iterate elements in the cell containing a world position.
---@param posX number World X coordinate.
---@param posY number World Y coordinate.
---@return fun(tbl: TLP2D.SpatialHashMapElement[], index: integer): TLP2D.SpatialHashMapElement
---@return TLP2D.SpatialHashMapElement[]
---@return integer
function TLP2D.SpatialHashMap:iteratePosition(posX, posY)
	local gridX, gridY = self:reducePosition(posX, posY)
	local row = self._cellRows[gridX]
	local grid = row and row[gridY]
	if grid then
		return ipairs(grid.list)
	else
		return ipairs(TLP2D_Utils_emptyTable)
	end
end

--- Return a fresh list of all elements whose cells overlap the AABB.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.SpatialHashMapElement[] elements Deduplicated overlapping elements.
function TLP2D.SpatialHashMap:queryAABB(minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local cellRows = self._cellRows
	local seen = {}
	local results = {}
	local resultCount = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			local grid = row and row[gy]
			if grid then
				local list = grid.list
				for i = 1, #list do
					local element = list[i]
					local elementID = element.elementID
					if not seen[elementID] then
						seen[elementID] = true
						resultCount = resultCount + 1
						results[resultCount] = element
					end
				end
			end
		end
	end
	return results
end

--- Private allocation-free query used by the World broadphase. It writes
--- deduplicated element records into the caller-provided results table and
--- returns the count. The caller owns the results table and the scratch state
--- table (a reusable seen table plus a monotonically increasing stamp).
function physicsInternal.spatialHashMapQueryInto(self, minX, minY, maxX, maxY, scratch, results)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY, true)
	if not minGridX then
		-- Private sweeps and wake queries may exceed the placement budget.
		local count = 0
		for _, element in pairs(self._elements) do
			if element.minX and element.minX <= maxX and element.maxX >= minX and element.minY <= maxY and element.maxY >= minY then
				count = count + 1
				results[count] = element
			end
		end
		return count
	end
	local cellRows = self._cellRows
	local stamp = scratch.stamp + 1
	scratch.stamp = stamp
	local seen = scratch.seen
	local count = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			local grid = row and row[gy]
			if grid then
				local list = grid.list
				for i = 1, #list do
					local element = list[i]
					local elementID = element.elementID
					if seen[elementID] ~= stamp then
						seen[elementID] = stamp
						count = count + 1
						results[count] = element
					end
				end
			end
		end
	end
	return count
end

--- Change the cell size and re-bucket every placed element. The new footprint
--- of every element is validated before any state changes, so an error leaves
--- the hash unchanged.
---@param gridSize number Positive finite cell size in world units.
function TLP2D.SpatialHashMap:setGridSize(gridSize)
	spatialHashMapValidateGridSize(gridSize, 1, "gridSize", 2)
	if gridSize == self._gridSize then
		return
	end
	-- Validate every existing footprint before mutating, then rebuild.
	local placed = {}
	for elementID, element in pairs(self._elements) do
		if element.minX ~= nil then
			-- Validate the footprint under the new grid size before mutating.
			local inv = 1 / gridSize
			local minGridX = math_floor(element.minX * inv)
			local minGridY = math_floor(element.minY * inv)
			local maxGridX = math_floor(element.maxX * inv)
			local maxGridY = math_floor(element.maxY * inv)
			local footprint = (maxGridX - minGridX + 1) * (maxGridY - minGridY + 1)
			if footprint > self._maximumCells or not isNumber(footprint) then
				error("new grid size makes an existing element span too many cells", 2)
			end
			placed[#placed + 1] = elementID
		end
	end
	self._gridSize = gridSize
	self._invGridSize = 1 / gridSize
	self._cellRows = {}
	self._freeGrids = {}
	for _, element in pairs(self._elements) do
		local cellGrids = element.cellGrids
		for i = #cellGrids, 1, -1 do
			cellGrids[i] = nil
		end
	end
	for i = 1, #placed do
		local elementID = placed[i]
		local element = self._elements[elementID]
		spatialHashMapEmplaceElement(self, elementID, element, element.minX, element.minY, element.maxX, element.maxY)
	end
end

--- Change the per-element/per-query cell footprint cap and validate every
--- existing placement before mutating. Lowering the cap below an existing
--- element footprint raises and leaves the hash unchanged.
---@param maximumCells integer Positive integer cell limit.
function TLP2D.SpatialHashMap:setMaximumCells(maximumCells)
	spatialHashMapValidateMaximumCells(maximumCells, 1, "maximumCells", 2)
	if maximumCells == self._maximumCells then
		return
	end
	local invGridSize = self._invGridSize
	for _, element in pairs(self._elements) do
		if element.minX ~= nil then
			local minGridX = math_floor(element.minX * invGridSize)
			local minGridY = math_floor(element.minY * invGridSize)
			local maxGridX = math_floor(element.maxX * invGridSize)
			local maxGridY = math_floor(element.maxY * invGridSize)
			local footprint = (maxGridX - minGridX + 1) * (maxGridY - minGridY + 1)
			if footprint > maximumCells or not isNumber(footprint) then
				error("new maximumCells is smaller than an existing element footprint", 2)
			end
		end
	end
	self._maximumCells = maximumCells
end

--#endregion
