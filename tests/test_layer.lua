-- Layer registry, hybrid layer masks and bit-compatible collision filtering.

local T = ...

local W = TLP2D.World
local Layer = TLP2D.Layer
local Shape = TLP2D.Shape
local INVALID = 0 / 0

Layer.reset()

local function addCircle(w, bodyType, x, y, radius, mask)
	local b
	if bodyType == 'static' then b = W.createStaticBody(w)
	elseif bodyType == 'dynamic' then b = W.createDynamicBody(w)
	else b = W.createKinematicBody(w) end
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	W.setColliderShapeCircle(w, c, radius)
	W.setColliderMaterial(w, c, 'Wood')
	W.setBodyPosition(w, b, x, y)
	if mask ~= nil then W.setColliderLayerMask(w, c, mask) end
	return b, c
end

local function collides(maskA, maskB)
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local _, ca = addCircle(w, 'static', 0, 0, 2, maskA)
	local _, cb = addCircle(w, 'dynamic', 1, 0, 2, maskB)
	W.step(w, 1 / 60)
	local count = W.getContactCount(w)
	local hit = count > 0
	W.destroy(w)
	return hit
end

T.suite('Layer registry')
T.test('bit layers 1..32 get unique powers of two and validate registration', function()
	T.assertEqual(Layer.getCount(), 0)
	T.assertDeepEqual(Layer.getNames(), {})
	local expect = { 'Alpha', 'Beta', 'Gamma' }
	for i = 1, 3 do
		local id, mask = Layer.register(expect[i])
		T.assertEqual(id, i)
		T.assertEqual(mask, 2 ^ (i - 1))
		T.assertEqual(Layer.getMask(id), 2 ^ (i - 1))
		T.assertEqual(Layer.getMask(expect[i]), 2 ^ (i - 1))
		T.assertTrue(Layer.contains(id))
		T.assertTrue(Layer.contains(expect[i]))
	end
	T.assertEqual(Layer.getCount(), 3)
	local names = Layer.getNames()
	names[1] = 'Mutated'
	T.assertEqual(Layer.getNames()[1], 'Alpha', 'getNames returns a copy')
	for _, bad in ipairs({ '', 1, true, {}, nil }) do
		T.assertError(function() Layer.register(bad) end, 'layerName')
	end
	T.assertError(function() Layer.register('Alpha') end, 'already exists')
	T.assertError(function() Layer.getMask('Missing') end, 'does not exist')
	T.assertError(function() Layer.getMask(99) end, 'does not exist')
	T.assertError(function() Layer.getMask(nil) end, 'does not exist')
	T.assertError(function() Layer.getMask({}) end, 'does not exist')
	T.assertFalse(Layer.contains(0)); T.assertFalse(Layer.contains(4))
	T.assertFalse(Layer.contains('Missing')); T.assertFalse(Layer.contains(nil)); T.assertFalse(Layer.contains({}))
	for i = 4, 32 do
		local id, mask = Layer.register('Bit' .. i)
		T.assertEqual(id, i)
		T.assertEqual(mask, 2 ^ (i - 1))
	end
	T.assertEqual(Layer.getCount(), 32)
	local topID, topMask = Layer.register('Sensor')
	T.assertEqual(topID, 33)
	T.assertEqual(topMask, 'Sensor', 'layer 33 uses its string name as mask')
	T.assertEqual(Layer.getMask(33), 'Sensor')
	T.assertEqual(Layer.getMask('Sensor'), 'Sensor')
	T.assertTrue(Layer.contains(33) and Layer.contains('Sensor'))
	local id34, mask34 = Layer.register('Other')
	T.assertEqual(id34, 34); T.assertEqual(mask34, 'Other')
	local id35, mask35 = Layer.register('Wall')
	T.assertEqual(id35, 35); T.assertEqual(mask35, 'Wall')
	T.assertError(function() Layer.register('Sensor') end, 'already exists')
end)

T.suite('Integer mask fast path')
T.test('integer masks filter collisions on the fast bit path', function()
	T.assertFalse(Layer.getMask('Sensor') == 0)
	T.assertTrue(collides(1, 1), 'same bit overlaps')
	T.assertTrue(collides(3, 2), 'shared bit overlaps')
	T.assertFalse(collides(1, 2), 'distinct bits do not overlap')
	T.assertFalse(collides(0, 4294967295), 'zero mask never overlaps')
	T.assertTrue(collides(4294967295, 1), 'all layers default mask overlaps everything')
	-- High bits (31 and 32) must survive storage and comparison in every runtime.
	T.assertTrue(collides(2147483648, 2147483648), 'bit 31 overlaps itself')
	T.assertTrue(collides(2147483648, 2147483649), 'bit 31 overlaps a combined mask')
	T.assertFalse(collides(2147483648, 2147483647), 'bit 31 does not overlap bits 0..30')
	T.assertTrue(collides(4294967295, 2147483648), 'full mask overlaps the top bit')
	T.assertFalse(collides(1073741824, 2147483648), 'bit 30 and bit 31 differ')
	T.assertTrue(collides(4294967295, 4294967295))
end)

T.suite('Hybrid string layer masks')
T.test('valid hybrid masks are normalized, copied and compared by bit and string set', function()
	T.assertTrue(collides({ [0] = 1, 'Sensor', Sensor = true }, { [0] = 2, 'Sensor', Sensor = true }), 'string intersection collides even without bit overlap')
	T.assertTrue(collides({ [0] = 1, 'Sensor', Sensor = true }, { [0] = 1, 'Other', Other = true }), 'bit overlap collides even without shared strings')
	T.assertFalse(collides({ [0] = 1, 'Sensor', Sensor = true }, { [0] = 2, 'Other', Other = true }), 'neither bit nor string overlap')
	T.assertTrue(collides({ 'Sensor', Sensor = true }, { 'Sensor', Sensor = true }), 'string-only masks collide on shared name')
	T.assertFalse(collides({ 'Sensor', Sensor = true }, { 'Other', Other = true }), 'distinct string-only masks do not collide')
	T.assertTrue(collides({ [0] = 2147483648, 'Sensor', Sensor = true }, { [0] = 2147483648, 'Other', Other = true }), 'hybrid top bit overlap')
	T.assertTrue(collides({ [0] = 2147483648, 'Sensor', Sensor = true }, 2147483648), 'hybrid vs integer mask')
	T.assertFalse(collides({ [0] = 2147483648, 'Sensor', Sensor = true }, 1073741824), 'hybrid top bit vs bit 30 does not collide')
	T.assertFalse(collides({ [0] = 1 }, 2), 'integer-only hybrid table with distinct bit')
	T.assertTrue(collides({ [0] = 1 }, 1), 'integer-only hybrid table sharing bit')
	T.assertTrue(collides({ [0] = 1 }, 4294967295), 'hybrid table shares bit 0 with the default all-bits mask')
end)

T.test('world collider and trigger layer APIs validate, clone and reverse-look-up masks', function()
	local w = W.create()
	local b = W.createDynamicBody(w)
	local c = W.createCollider(w)
	local t = W.createTrigger(w)
	T.assertEqual(W.getColliderLayerMask(w, c), 4294967295)
	T.assertNil(W.getColliderLayer(w, c), 'default mask matches no registered layer')
	T.assertEqual(W.getTriggerLayerMask(w, t), 4294967295)
	T.assertNil(W.getTriggerLayer(w, t))
	W.setColliderLayer(w, c, 1)
	T.assertEqual(W.getColliderLayerMask(w, c), 1)
	T.assertEqual(W.getColliderLayer(w, c), 1)
	W.setColliderLayer(w, c, 'Alpha')
	T.assertEqual(W.getColliderLayerMask(w, c), 1)
	T.assertEqual(W.getColliderLayer(w, c), 1)
	local ok = pcall(W.setColliderLayer, w, c, 'Missing')
	T.assertFalse(ok); T.assertEqual(W.getColliderLayerMask(w, c), 1, 'invalid layer leaves mask unchanged')
	T.assertEqual(W.setColliderLayerMask(w, c, 3), nil)
	T.assertEqual(W.getColliderLayerMask(w, c), 3)
	T.assertNil(W.getColliderLayer(w, c), 'combined mask matches no single registered layer')
	W.setColliderLayerMask(w, c, -1)
	T.assertEqual(W.getColliderLayerMask(w, c), 4294967295, 'integer masks wrap to 32 bits')
	W.setColliderLayerMask(w, c, 4294967297)
	T.assertEqual(W.getColliderLayerMask(w, c), 1, 'bit 32 wraps around to bit 0')
	W.setColliderLayer(w, c, 'Sensor')
	local mask = W.getColliderLayerMask(w, c)
	T.assertEqual(type(mask), 'table')
	T.assertNil(mask[0])
	T.assertEqual(#mask, 1); T.assertEqual(mask[1], 'Sensor'); T.assertTrue(mask.Sensor)
	T.assertEqual(W.getColliderLayer(w, c), 33, 'string layer mask reverse-resolves')
	local source = { [0] = 5, 'Sensor', 'Other', Sensor = true, Other = true }
	W.setColliderLayerMask(w, c, source)
	source[0] = 9; source[1] = 'Wall'; source.Sensor = nil
	local stored = W.getColliderLayerMask(w, c)
	T.assertEqual(stored[0], 5)
	T.assertEqual(stored[1], 'Sensor'); T.assertEqual(stored[2], 'Other')
	T.assertTrue(stored.Sensor and stored.Other)
	stored[1] = 'Wall'; stored.Sensor = nil
	local again = W.getColliderLayerMask(w, c)
	T.assertEqual(again[1], 'Sensor'); T.assertTrue(again.Sensor, 'getter returns a detached copy')
	T.assertNil(W.getColliderLayer(w, c), 'custom hybrid mask matches no layer')
	-- Trigger layer APIs mirror collider masking.
	W.setTriggerLayer(w, t, 'Alpha')
	T.assertEqual(W.getTriggerLayerMask(w, t), 1)
	T.assertEqual(W.getTriggerLayer(w, t), 1)
	W.setTriggerLayerMask(w, t, { [0] = 1, 'Sensor', Sensor = true })
	local tmask = W.getTriggerLayerMask(w, t)
	T.assertEqual(tmask[0], 1); T.assertEqual(tmask[1], 'Sensor'); T.assertTrue(tmask.Sensor)
	T.assertNil(W.getTriggerLayer(w, t))
	W.setTriggerLayerMask(w, t, 2)
	T.assertEqual(W.getTriggerLayer(w, t), 2)
	-- Rejected masks never change existing values.
	local badMasks = {
		1.5, INVALID, math.huge, -1.5, 'Alpha', true,
		{ [0] = 1.5 }, { [0] = 'x' }, { [1] = 1 }, { [1] = '' }, { [1] = 'A' },
		{ [1] = 'A', [3] = 'B', A = true, B = true }, { [1] = 'A', [2] = 'A', A = true },
		{ 'A', A = false }, { 'A', B = true }, { [1.5] = 'A', A = true },
		{ [true] = true }, { [0] = 1, 'A', A = 'yes' },
	}
	for i = 1, #badMasks do
		local okCollider = pcall(W.setColliderLayerMask, w, c, badMasks[i])
		T.assertFalse(okCollider, 'bad collider mask #' .. i .. ' must fail')
		local okTrigger = pcall(W.setTriggerLayerMask, w, t, badMasks[i])
		T.assertFalse(okTrigger, 'bad trigger mask #' .. i .. ' must fail')
	end
	T.assertEqual(W.getTriggerLayerMask(w, t), 2)
	T.assertEqual(W.getColliderLayerMask(w, c)[1], 'Sensor')
	T.assertError(function() W.setColliderLayer(w, c + 77, 1) end, 'colliderID')
	T.assertError(function() W.setTriggerLayer(w, t + 77, 1) end, 'triggerID')
	T.assertError(function() W.getColliderLayerMask(w, c + 77) end, 'colliderID')
	T.assertError(function() W.getTriggerLayerMask(w, t + 77) end, 'triggerID')
	W.destroy(w)
end)

T.test('reset clears the registry but leaves existing masks untouched', function()
	local w = W.create()
	local b = W.createDynamicBody(w)
	local c = W.createCollider(w)
	W.setColliderLayer(w, c, 'Sensor')
	local before = W.getColliderLayerMask(w, c)
	T.assertEqual(W.getColliderLayer(w, c), 33)
	Layer.reset()
	T.assertEqual(Layer.getCount(), 0)
	T.assertDeepEqual(Layer.getNames(), {})
	T.assertFalse(Layer.contains(1)); T.assertFalse(Layer.contains('Sensor'))
	T.assertFalse(Layer.contains(33))
	T.assertError(function() Layer.getMask(1) end, 'does not exist')
	local after = W.getColliderLayerMask(w, c)
	T.assertEqual(after[1], before[1]); T.assertEqual(after.Sensor, true)
	T.assertNil(W.getColliderLayer(w, c), 'stale registry has no matching layer')
	-- IDs restart from 1 with fresh bit masks.
	local id, mask = Layer.register('Fresh')
	T.assertEqual(id, 1); T.assertEqual(mask, 1)
	T.assertEqual(Layer.getCount(), 1)
	local id2, mask2 = Layer.register('Second')
	T.assertEqual(id2, 2); T.assertEqual(mask2, 2)
	-- Existing masks still participate in filtering.
	local dynamic = W.createDynamicBody(w)
	local c2 = W.createCollider(w)
	W.setColliderBody(w, c2, dynamic, 0, 0, 0)
	W.setColliderShapeCircle(w, c2, 1)
	W.setColliderLayerMask(w, c2, { 'Sensor', Sensor = true })
	local old = W.createStaticBody(w)
	local c3 = W.createCollider(w)
	W.setColliderBody(w, c3, old, 0, 0, 0)
	W.setColliderShapeCircle(w, c3, 1)
	W.setColliderLayerMask(w, c3, { 'Sensor', Sensor = true })
	W.setBodyPosition(w, dynamic, 0, 0)
	W.setBodyPosition(w, old, 0.5, 0)
	W.step(w, 1 / 60)
	T.assertTrue(W.getContactCount(w) >= 1, 'stale string masks still filter correctly')
	W.destroy(w)
	Layer.reset()
end)

T.test('layer state is consistent across repeated reset/register cycles', function()
	for cycle = 1, 3 do
		Layer.reset()
		T.assertEqual(Layer.getCount(), 0)
		for i = 1, 34 do
			local name = 'Cycle' .. cycle .. '_' .. i
			local id, mask = Layer.register(name)
			T.assertEqual(id, i)
			if i <= 32 then T.assertEqual(mask, 2 ^ (i - 1)) else T.assertEqual(mask, name) end
		end
		T.assertEqual(Layer.getCount(), 34)
	end
	Layer.reset()
end)

T.suite('Layer serialization')
T.test('serialize/deserialize preserves bit and string layers across a reset', function()
	Layer.reset()
	for i = 1, 35 do
		Layer.register('Round' .. i)
	end
	local buffer = Layer.serialize()
	T.assertType(buffer, 'string')
	T.assertEqual(string.sub(buffer, 1, 1), '{')
	local expected = Layer.getNames()
	Layer.reset()
	T.assertEqual(Layer.getCount(), 0)
	Layer.deserialize(buffer)
	T.assertEqual(Layer.getCount(), 35)
	T.assertDeepEqual(Layer.getNames(), expected)
	T.assertEqual(Layer.getMask(1), 1)
	T.assertEqual(Layer.getMask(32), 2147483648)
	T.assertEqual(Layer.getMask(33), 'Round33')
	T.assertEqual(Layer.getMask('Round35'), 'Round35')
	T.assertTrue(collides({ 'Round33', Round33 = true }, { 'Round35', Round35 = true }) == false)
	T.assertTrue(collides({ 'Round33', Round33 = true }, { [0] = 1, 'Round33', Round33 = true }))
	Layer.reset()
end)

T.test('deserialize merges identical prefixes and appends trailing layers', function()
	Layer.reset()
	Layer.register('A'); Layer.register('B'); Layer.register('C')
	local buffer = Layer.serialize()
	Layer.register('D'); Layer.register('E')
	T.assertEqual(Layer.getCount(), 5)
	Layer.deserialize(buffer)
	T.assertEqual(Layer.getCount(), 5, 'existing trailing layers survive merge')
	T.assertDeepEqual(Layer.getNames(), { 'A', 'B', 'C', 'D', 'E' })
	-- Merging the smaller snapshot into a registry that ends before the snapshot extends it.
	Layer.reset()
	Layer.register('A')
	Layer.deserialize(buffer)
	T.assertEqual(Layer.getCount(), 3)
	T.assertDeepEqual(Layer.getNames(), { 'A', 'B', 'C' })
	-- Identical merge is a no-op.
	Layer.deserialize(buffer)
	T.assertEqual(Layer.getCount(), 3)
	Layer.reset()
end)

T.test('conflicting or malformed layer snapshots fail atomically', function()
	Layer.reset()
	Layer.register('A'); Layer.register('B'); Layer.register('C')
	local function expectUnchanged(label, fn, expected)
		local ok, err = pcall(fn)
		T.assertFalse(ok, label .. ' must fail')
		if expected then
			T.assertTrue(string.find(tostring(err), expected, 1, true) ~= nil, label .. ': ' .. tostring(err))
		end
		T.assertEqual(Layer.getCount(), 3, label .. ' leaves count unchanged')
		T.assertDeepEqual(Layer.getNames(), { 'A', 'B', 'C' }, label .. ' leaves names unchanged')
		T.assertEqual(Layer.getMask(2), 2)
	end
	expectUnchanged('same id different name', function() Layer.deserialize('{version=1,layers={"A","X","C","D"}}') end, 'conflicts')
	local conflicting = Layer.serialize()
	Layer.reset(); Layer.register('A'); Layer.register('B'); Layer.register('C')
	expectUnchanged('non-string buffer', function() Layer.deserialize({}) end, 'string')
	expectUnchanged('nil buffer', function() Layer.deserialize(nil) end, 'string')
	expectUnchanged('malformed literal', function() Layer.deserialize('{version=1,layers={') end, 'malformed')
	expectUnchanged('non-table envelope', function() Layer.deserialize('42') end, 'envelope')
	expectUnchanged('wrong version', function() Layer.deserialize('{version=2,layers={}}') end, 'version')
	expectUnchanged('missing version', function() Layer.deserialize('{layers={}}') end, 'version')
	expectUnchanged('unknown envelope field', function() Layer.deserialize('{version=1,layers={},x=1}') end, 'unknown')
	expectUnchanged('non-array layers', function() Layer.deserialize('{version=1,layers="x"}') end, 'array')
	expectUnchanged('dictionary layers', function() Layer.deserialize('{version=1,layers={a="A"}}') end, 'array')
	expectUnchanged('gapped layers', function() Layer.deserialize('{version=1,layers={[1]="A",[3]="B"}}') end, 'contiguous')
	expectUnchanged('non-string name', function() Layer.deserialize('{version=1,layers={"A",2}}') end, 'non-empty string')
	expectUnchanged('empty name', function() Layer.deserialize('{version=1,layers={"A",""}}') end, 'non-empty string')
	expectUnchanged('duplicate name', function() Layer.deserialize('{version=1,layers={"A","A"}}') end, 'duplicate')
	-- Same name at a different ID (trailing placement) conflicts atomically.
	Layer.reset(); Layer.register('A'); Layer.register('B'); Layer.register('C')
	local ok = pcall(Layer.deserialize, '{version=1,layers={"A","B","C","X","Y"}}')
	T.assertTrue(ok)
	T.assertDeepEqual(Layer.getNames(), { 'A', 'B', 'C', 'X', 'Y' })
	local before = Layer.getNames()
	local okConflict = pcall(Layer.deserialize, '{version=1,layers={"A","B","C","Y","Z"}}')
	T.assertFalse(okConflict)
	T.assertDeepEqual(Layer.getNames(), before, 'failed merge does not append any trailing layer')
	Layer.reset()
end)

return true
