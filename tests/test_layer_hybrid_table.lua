-- Regression: numeric-only layer registries with table masks must not call bit.band on tables.
local T = ...
local W = TLP2D.World
local Layer = TLP2D.Layer

local function addCircle(w, bodyType, x, y, radius, mask)
	local b = bodyType == 'static' and W.createStaticBody(w) or W.createDynamicBody(w)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	W.setColliderShapeCircle(w, c, radius)
	W.setColliderMaterial(w, c, 'Wood')
	W.setBodyPosition(w, b, x, y)
	W.setColliderLayerMask(w, c, mask)
	return b, c
end

local function collides(maskA, maskB)
	local w = W.create()
	W.setSleepingEnabled(w, false)
	addCircle(w, 'static', 0, 0, 2, maskA)
	addCircle(w, 'dynamic', 1, 0, 2, maskB)
	local ok, err = pcall(W.step, w, 1 / 60)
	T.assertTrue(ok, tostring(err))
	local hit = W.getContactCount(w) > 0
	W.destroy(w)
	return hit
end

T.test('table masks work before hybrid mode is enabled by string layers', function()
	Layer.reset()
	for i = 1, 8 do Layer.register('Num' .. i) end
	T.assertEqual(Layer.getCount(), 8)
	T.assertTrue(collides({ [0] = 1 }, { [0] = 1 }), 'matching table masks collide on a numeric-only registry')
	T.assertTrue(collides({ [0] = 3 }, 2), 'table mask collides with numeric mask')
	T.assertFalse(collides({ [0] = 1 }, { [0] = 2 }), 'distinct table masks stay separated')
	T.assertFalse(collides({ [0] = 1 }, 2), 'distinct table/number masks stay separated')
	T.assertFalse(collides(1, 2), 'plain numeric fast path still filters')
	T.assertTrue(collides(1, 3), 'plain numeric fast path still collides')
	Layer.reset()
end)

T.test('trigger table masks and collider round-trips are safe on a numeric-only registry', function()
	Layer.reset()
	for i = 1, 8 do Layer.register('Num' .. i) end
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local _, c = addCircle(w, 'static', 0, 0, 2, { [0] = 4 })
	local body = W.createDynamicBody(w)
	local dc = W.createCollider(w)
	W.setColliderBody(w, dc, body, 0, 0, 0)
	W.setColliderShapeCircle(w, dc, 2)
	W.setColliderLayerMask(w, dc, { [0] = 4 })
	W.setBodyPosition(w, body, 1, 0)
	local tb = W.createStaticBody(w)
	local t = W.createTrigger(w)
	W.setTriggerBody(w, t, tb, 0, 0, 0)
	W.setTriggerShapeCircle(w, t, 3)
	W.setTriggerLayerMask(w, t, { [0] = 4 })
	local hits = 0
	local ok, err = pcall(W.step, w, 1 / 60)
	T.assertTrue(ok, tostring(err))
	T.assertTrue(W.getContactCount(w) > 0, 'table-masked colliders still solve contacts')
	local masks = W.getColliderLayerMask(w, c)
	T.assertEqual(type(masks), 'table')
	T.assertEqual(masks[0], 4)
	T.assertType(W.getTriggerLayerMask(w, t), 'table')
	local okMask, errMask = pcall(W.setColliderLayerMask, w, c, { [0] = 8 })
	T.assertTrue(okMask, tostring(errMask))
	T.assertEqual(W.getColliderLayerMask(w, c)[0], 8)
	W.destroy(w)
	Layer.reset()
end)

return true