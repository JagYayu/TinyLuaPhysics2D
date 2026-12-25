-- Event callbacks: collider/trigger begin, stay and end lifecycle per substep.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local Event = TLP2D.Event
local FC = M.FrictionCombine

local function freshMaterials()
	M.reset(false)
	M.register('EventFloor', 1, 0, 0.4, 0.3, FC.Average, 0, 0)
	M.register('EventBody', 1, 0, 0.4, 0.3, FC.Average, 0, 0)
end

local DEFAULT_EVENT = {}
for key, value in pairs(Event) do
	DEFAULT_EVENT[key] = value
end

local function resetEvents()
	for key, value in pairs(DEFAULT_EVENT) do
		Event[key] = value
	end
end

local function installRecorder()
	local events = {}
	for _, field in ipairs({ 'colliderBegin', 'collider', 'colliderEnd', 'triggerBegin', 'trigger', 'triggerEnd' }) do
		Event[field] = function(...)
			events[#events + 1] = { field = field, args = { ... } }
		end
	end
	return events
end

local function recordOnly(events, fields)
	for _, field in ipairs(fields) do
		Event[field] = function(...)
			events[#events + 1] = { field = field, args = { ... } }
		end
	end
end

local function countField(events, field)
	local n = 0
	for i = 1, #events do
		if events[i].field == field then n = n + 1 end
	end
	return n
end

local function fieldsOf(events)
	local out = {}
	for i = 1, #events do out[i] = events[i].field end
	return out
end

local function addColliderBody(w, bodyType, x, y, kind, shapeData, material, layerMask)
	local b
	if bodyType == 'static' then b = W.createStaticBody(w)
	elseif bodyType == 'dynamic' then b = W.createDynamicBody(w)
	else b = W.createKinematicBody(w) end
	W.setBodyPosition(w, b, x, y)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, b, 0, 0, 0)
	if kind == 'circle' then
		W.setColliderShapeCircle(w, c, shapeData)
	elseif kind == 'rectangle' then
		W.setColliderShapeRectangle(w, c, shapeData[1], shapeData[2])
	elseif kind == 'polygon' then
		W.setColliderShapePolygon(w, c, shapeData)
	end
	if material then W.setColliderMaterial(w, c, material) end
	if layerMask then W.setColliderLayerMask(w, c, layerMask) end
	return b, c
end

local function addTriggerEntity(w, body, localX, localY, kind, shapeData, layerMask)
	local t = W.createTrigger(w)
	if body then
		W.setTriggerBody(w, t, body, localX or 0, localY or 0, 0)
	end
	if kind == 'circle' then
		W.setTriggerShapeCircle(w, t, shapeData)
	elseif kind == 'rectangle' then
		W.setTriggerShapeRectangle(w, t, shapeData[1], shapeData[2])
	elseif kind == 'polygon' then
		W.setTriggerShapePolygon(w, t, shapeData)
	end
	if layerMask then W.setTriggerLayerMask(w, t, layerMask) end
	return t
end

local function pairKey(c1, c2)
	if c1 < c2 then return tostring(c1) .. ':' .. tostring(c2) end
	return tostring(c2) .. ':' .. tostring(c1)
end

T.suite('Event defaults and recorder basics')
T.test('six default callbacks exist, callable, and non-functions disable safely', function()
	resetEvents()
	local fields = { 'colliderBegin', 'collider', 'colliderEnd', 'triggerBegin', 'trigger', 'triggerEnd' }
	for _, field in ipairs(fields) do
		T.assertType(Event[field], 'function')
		T.assertEqual(Event[field](), nil)
	end
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	addColliderBody(w, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(#events, 1, 'one begin event for the floor/box collider pair')
	T.assertEqual(events[1].field, 'colliderBegin')
	-- Invalid callback values are ignored without errors.
	local defaults = {}
	for _, field in ipairs(fields) do defaults[field] = DEFAULT_EVENT[field] end
	for _, field in ipairs(fields) do Event[field] = nil end
	W.step(w, 1 / 60)
	for _, field in ipairs(fields) do Event[field] = false end
	W.step(w, 1 / 60)
	for _, field in ipairs(fields) do Event[field] = 42 end
	W.step(w, 1 / 60)
	for _, field in ipairs(fields) do Event[field] = defaults[field] end
	W.destroy(w)
	resetEvents()
end)

T.suite('Collider events')
T.test('collider begin, stay and end lifecycle with canonical collider order', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setGravity(w, 0, -10)
	W.setSleepingEnabled(w, false)
	-- body 1 owns collider 2; body 2 owns collider 1 -> canonical order is by collider ID.
	local bodyA = W.createDynamicBody(w)
	W.setBodyPosition(w, bodyA, 0, 0)
	local bodyB = W.createDynamicBody(w)
	W.setBodyPosition(w, bodyB, 0, 0)
	local colliderB = W.createCollider(w) -- collider 1 attached to bodyB
	W.setColliderBody(w, colliderB, bodyB, 0, 0, 0)
	W.setColliderShapeCircle(w, colliderB, 1)
	W.setColliderMaterial(w, colliderB, 'EventBody')
	local colliderA = W.createCollider(w) -- collider 2 attached to bodyA
	W.setColliderBody(w, colliderA, bodyA, 0, 0, 0)
	W.setColliderShapeCircle(w, colliderA, 1)
	W.setColliderMaterial(w, colliderA, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	local beginEvents = {}
	for i = 1, #events do
		if events[i].field == 'colliderBegin' then beginEvents[#beginEvents + 1] = events[i] end
	end
	T.assertEqual(#beginEvents, 1)
	local args = beginEvents[1].args
	T.assertEqual(#args, 5)
	T.assertEqual(args[1], w)
	T.assertEqual(args[2], bodyB, 'body 1 is the body of the lower collider ID')
	T.assertEqual(args[3], colliderB)
	T.assertEqual(args[4], bodyA)
	T.assertEqual(args[5], colliderA)
	-- Next step keeps contact: stay only, once.
	local before = #events
	W.step(w, 1 / 60)
	local newFields = {}
	for i = before + 1, #events do newFields[#newFields + 1] = events[i].field end
	T.assertDeepEqual(newFields, { 'collider' })
	T.assertEqual(events[#events].args[3], colliderB)
	T.assertEqual(events[#events].args[5], colliderA)
	-- Move one body apart: end fires once and not again on later steps.
	W.setBodyPosition(w, bodyA, 20, 0)
	local beforeEnd = #events
	W.step(w, 1 / 60)
	local fields = {}
	for i = beforeEnd + 1, #events do fields[#fields + 1] = events[i].field end
	T.assertDeepEqual(fields, { 'colliderEnd' })
	T.assertEqual(events[#events].args[3], colliderB)
	T.assertEqual(events[#events].args[5], colliderA)
	local afterEnd = #events
	W.step(w, 1 / 60)
	T.assertEqual(#events, afterEnd, 'end is not repeated')
	W.destroy(w)
	resetEvents()
end)

T.test('multi-collider bodies never emit events against themselves', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local body1 = W.createDynamicBody(w)
	W.setBodyPosition(w, body1, 0, 0)
	local body2 = W.createDynamicBody(w)
	W.setBodyPosition(w, body2, 0.5, 0)
	local c1 = W.createCollider(w)
	W.setColliderBody(w, c1, body1, -1, 0, 0)
	W.setColliderShapeCircle(w, c1, 1)
	W.setColliderMaterial(w, c1, 'EventBody')
	local c2 = W.createCollider(w)
	W.setColliderBody(w, c2, body1, 1, 0, 0)
	W.setColliderShapeCircle(w, c2, 1)
	W.setColliderMaterial(w, c2, 'EventBody')
	local c3 = W.createCollider(w)
	W.setColliderBody(w, c3, body2, 0, 0, 0)
	W.setColliderShapeCircle(w, c3, 1)
	W.setColliderMaterial(w, c3, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	local pairsSeen = {}
	local count = 0
	for i = 1, #events do
		local e = events[i]
		T.assertEqual(e.field, 'colliderBegin')
		local id1, id2 = e.args[3], e.args[5]
		T.assertTrue(id1 < id2, 'canonical order')
		T.assertEqual(e.args[2], W.getColliderBody(w, id1))
		T.assertEqual(e.args[4], W.getColliderBody(w, id2))
		local key = pairKey(id1, id2)
		T.assertNil(pairsSeen[key])
		pairsSeen[key] = true
		count = count + 1
	end
	T.assertEqual(count, 2, 'two cross-body collider pairs; self pair excluded')
	T.assertNil(pairsSeen['1:2'])
	T.assertNotNil(pairsSeen['1:3'])
	T.assertNotNil(pairsSeen['2:3'])
	for i = 1, #events do
		T.assertNotEqual(pairKey(events[i].args[3], events[i].args[5]), '1:2')
	end
	W.destroy(w)
	resetEvents()
end)

T.suite('Trigger events')
T.test('trigger begin, stay and end args, one-way and no collider events', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local tBody = W.createDynamicBody(w)
	W.setBodyPosition(w, tBody, 0, 0)
	local trigger = addTriggerEntity(w, tBody, 0, 0, 'circle', 2)
	local otherBody, collider = addColliderBody(w, 'dynamic', 0, 0, 'circle', 1, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(#events, 1)
	T.assertEqual(events[1].field, 'triggerBegin')
	T.assertEqual(#events[1].args, 5)
	T.assertEqual(events[1].args[1], w)
	T.assertEqual(events[1].args[2], tBody)
	T.assertEqual(events[1].args[3], trigger)
	T.assertEqual(events[1].args[4], otherBody)
	T.assertEqual(events[1].args[5], collider)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 2)
	T.assertEqual(events[2].field, 'trigger')
	T.assertDeepEqual(events[2].args, events[1].args)
	W.setBodyPosition(w, otherBody, 30, 0)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 3)
	T.assertEqual(events[3].field, 'triggerEnd')
	T.assertEqual(events[3].args[3], trigger)
	T.assertEqual(events[3].args[5], collider)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 3, 'triggerEnd fires only once')
	W.destroy(w)
	resetEvents()
end)

T.test('trigger geometry pairs and layer filtering', function()
	resetEvents()
	freshMaterials()
	local function runPair(triggerBodyType, trigKind, trigShape, colliderKind, colliderShape, trigX, trigY, colX, colY)
		local w = W.create()
		W.setSleepingEnabled(w, false)
		local trigBody = W.createDynamicBody(w)
		W.setBodyPosition(w, trigBody, trigX or 0, trigY or 0)
		local trigger = addTriggerEntity(w, trigBody, 0, 0, trigKind, trigShape)
		local colBody, collider = addColliderBody(w, 'static', colX or 0, colY or 0, colliderKind, colliderShape, 'EventBody')
		local events = installRecorder()
		W.step(w, 1 / 60)
		local beginCount = 0
		for i = 1, #events do
			T.assertEqual(events[i].field, 'triggerBegin')
			T.assertEqual(events[i].args[3], trigger)
			T.assertEqual(events[i].args[5], collider)
			beginCount = beginCount + 1
		end
		W.destroy(w)
		resetEvents()
		return beginCount
	end
	T.assertEqual(runPair('dynamic', 'circle', 1, 'circle', 1, 0, 0, 1.5, 0), 1, 'circle-circle overlap')
	T.assertEqual(runPair('dynamic', 'circle', 1, 'circle', 1, 0, 0, 2.5, 0), 0, 'circle-circle separated')
	T.assertEqual(runPair('dynamic', 'circle', 1, 'rectangle', { 2, 2 }, 5, 0, 5.5, 0), 1, 'circle-rectangle overlap')
	T.assertEqual(runPair('dynamic', 'rectangle', { 2, 2 }, 'circle', 1, 0, 0, 0.8, 0), 1, 'rectangle-circle overlap')
	T.assertEqual(runPair('dynamic', 'polygon', { { -1, -1 }, { 1, -1 }, { 0, 1 } }, 'circle', 0.8, 20, 0, 20, 0), 1, 'triangle-circle overlap')
	T.assertEqual(runPair('dynamic', 'polygon', { { -1, -1 }, { 1, -1 }, { 0, 1 } }, 'circle', 0.2, 20, 0, 20, 5), 0, 'triangle-circle separated')
	T.assertEqual(runPair('dynamic', 'rectangle', { 4, 4 }, 'rectangle', { 2, 2 }, 0, 0, 0.5, 0), 1, 'rectangle-rectangle overlap')
	T.assertEqual(runPair('dynamic', 'polygon', { { -2, -2 }, { 2, -2 }, { 2, 2 }, { -2, 2 } }, 'polygon', { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } }, 0, 0, 0, 0), 1, 'polygon-polygon overlap')
	-- Layer mask filtering with bit masks.
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local trigBody = W.createStaticBody(w)
	local trigger = addTriggerEntity(w, trigBody, 0, 0, 'circle', 2, 2)
	local colBody, collider = addColliderBody(w, 'static', 0, 0, 'circle', 1, 'EventBody', 1)
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(#events, 0, 'disjoint layer masks filter trigger overlap')
	W.setColliderLayerMask(w, collider, 3)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 1)
	T.assertEqual(events[1].field, 'triggerBegin')
	W.setTriggerLayerMask(w, trigger, 4)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 2)
	T.assertEqual(events[2].field, 'triggerEnd')
	W.destroy(w)
	resetEvents()
end)

T.test('same-body triggers and trigger-trigger pairs are ignored', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local body = W.createDynamicBody(w)
	W.setBodyPosition(w, body, 0, 0)
	local collider = W.createCollider(w)
	W.setColliderBody(w, collider, body, 0, 0, 0)
	W.setColliderShapeCircle(w, collider, 1)
	W.setColliderMaterial(w, collider, 'EventBody')
	local trigger1 = addTriggerEntity(w, body, 0, 0, 'circle', 2)
	local trigger2 = addTriggerEntity(w, body, 0, 0, 'circle', 3)
	-- Trigger on another body overlapping trigger1/2, layer-filtered from collider 1.
	local body2 = W.createDynamicBody(w)
	local trigger3 = addTriggerEntity(w, body2, 0, 0, 'circle', 3, 2)
	W.setColliderLayerMask(w, collider, 1)
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(#events, 0)
	W.step(w, 1 / 60)
	T.assertEqual(#events, 0)
	T.assertNotNil(trigger1)
	T.assertNotNil(trigger2)
	T.assertNotNil(trigger3)
	W.destroy(w)
	resetEvents()
end)

T.suite('Events with sleep and broadphase')
T.test('sleeping collider and trigger continue stay events without waking', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setGravity(w, 0, -10)
	addColliderBody(w, 'static', 0, 0, 'rectangle', { 20, 2 }, 'EventFloor')
	local box = addColliderBody(w, 'dynamic', 0, 2.02, 'rectangle', { 2, 2 }, 'EventBody')
	W.setSleepingStayEvents(w, true)
	local sensorBody = W.createStaticBody(w)
	W.setBodyPosition(w, sensorBody, 0, 2)
	local sensor = addTriggerEntity(w, sensorBody, 0, 0, 'rectangle', { 8, 8 })
	-- Trigger attached to the dynamic box itself; it overlaps the floor collider.
	local bodyTrigger = addTriggerEntity(w, box, 0, 0, 'circle', 3)
	local events = installRecorder()
	local slept = false
	for _ = 1, 300 do
		W.step(w, 1 / 60)
		if not W.isBodyAwake(w, box) then
			slept = true
			break
		end
	end
	T.assertTrue(slept, 'resting box falls asleep')
	T.assertFalse(W.isBodyAwake(w, box))
	local before = #events
	W.step(w, 1 / 60)
	T.assertFalse(W.isBodyAwake(w, box), 'trigger stay does not wake the sleeping box')
	local stayTriggers = 0
	local endCount = 0
	local beginCount = 0
	for i = before + 1, #events do
		local e = events[i]
		if e.field == 'trigger' then stayTriggers = stayTriggers + 1 end
		if e.field == 'triggerEnd' then endCount = endCount + 1 end
		if e.field == 'triggerBegin' then beginCount = beginCount + 1 end
	end
	T.assertEqual(stayTriggers, 3, 'static sensor pairs with box and floor; body trigger pairs with floor')
	T.assertEqual(endCount, 0)
	T.assertEqual(beginCount, 0)
	local foundStaticPair = false
	local foundBodyPair = false
	for i = before + 1, #events do
		local e = events[i]
		if e.field == 'trigger' then
			if e.args[3] == sensor then foundStaticPair = true end
			if e.args[3] == bodyTrigger then foundBodyPair = true end
		end
	end
	T.assertTrue(foundStaticPair)
	T.assertTrue(foundBodyPair)
	local stayColliders = 0
	for i = before + 1, #events do
		if events[i].field == 'collider' then stayColliders = stayColliders + 1 end
	end
	T.assertEqual(stayColliders, 1, 'sleeping floor/box contact stay event')
	W.destroy(w)
	resetEvents()
end)

T.test('trigger on a sleeping dynamic body still detects static colliders', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, true)
	W.setSleepSettings(w, 0.05, 0.05, 0.1)
	local tBody = W.createDynamicBody(w)
	W.setBodyPosition(w, tBody, 0, 0)
	W.setSleepingStayEvents(w, true)
	local trigger = addTriggerEntity(w, tBody, 0, 0, 'circle', 4)
	local colBody, collider = addColliderBody(w, 'static', 1, 0, 'circle', 1, 'EventBody')
	local events = installRecorder()
	local slept = false
	for _ = 1, 120 do
		W.step(w, 1 / 60)
		if not W.isBodyAwake(w, tBody) then slept = true break end
	end
	T.assertTrue(slept, 'dynamic body with trigger and no collider sleeps')
	local before = #events
	W.step(w, 1 / 60)
	T.assertFalse(W.isBodyAwake(w, tBody))
	local stays = 0
	for i = before + 1, #events do
		local e = events[i]
		if e.field == 'trigger' then
			stays = stays + 1
			T.assertEqual(e.args[3], trigger)
			T.assertEqual(e.args[5], collider)
		elseif e.field == 'triggerBegin' or e.field == 'triggerEnd' then
			T.fail('sleeping trigger should stay overlapped')
		end
	end
	T.assertEqual(stays, 1)
	W.destroy(w)
	resetEvents()
end)

T.suite('Event substeps and mutation safety')
T.test('events dispatch once per substep', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	W.setSleepingStayEvents(w, true)
	W.setSubSteps(w, 2)
	local floor = addColliderBody(w, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	local box = addColliderBody(w, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(countField(events, 'colliderBegin'), 1)
	T.assertEqual(countField(events, 'collider'), 1)
	T.assertEqual(countField(events, 'colliderEnd'), 0)
	T.assertEqual(#events, 2)
	local before = #events
	W.step(w, 1 / 60)
	T.assertEqual(#events - before, 2, 'two stay events for two substeps')
	T.assertEqual(countField(events, 'collider'), 3)
	-- Trigger pair also emits begin then stay across two substeps.
	local tBody = W.createStaticBody(w)
	local trigger = addTriggerEntity(w, tBody, 0, 1.8, 'rectangle', { 8, 8 })
	local beforeTrig = #events
	W.step(w, 1 / 60)
	local beginTrig, stayTrig = 0, 0
	for i = beforeTrig + 1, #events do
		local f = events[i].field
		if f == 'triggerBegin' then beginTrig = beginTrig + 1 end
		if f == 'trigger' then stayTrig = stayTrig + 1 end
	end
	T.assertEqual(beginTrig, 2, 'trigger overlaps floor and box colliders in the first substep')
	T.assertEqual(stayTrig, 2, 'both trigger pairs stay in the second substep')
	W.destroy(w)
	resetEvents()
end)

T.test('callbacks can mutate the world and invalid queued entries are skipped', function()
	resetEvents()
	freshMaterials()
	-- Destroying a queued collider skips its event.
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local floor = addColliderBody(w, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	local boxA = addColliderBody(w, 'dynamic', -1, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local boxB = addColliderBody(w, 'dynamic', 1, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local destroyed = false
	local calls = 0
	Event.colliderBegin = function(worldID, b1, c1, b2, c2)
		calls = calls + 1
		if not destroyed then
			destroyed = true
			-- Pair (floor collider 1, boxA collider 2) runs first; remove collider 3.
			T.assertEqual(c1, 1)
			T.assertEqual(c2, 2)
			W.destroyCollider(worldID, 3)
		end
	end
	W.step(w, 1 / 60)
	T.assertTrue(destroyed)
	T.assertEqual(calls, 1, 'queued pair with destroyed collider is skipped')
	W.destroy(w)
	resetEvents()
	-- Destroying the world inside a callback stops remaining dispatch.
	local w2 = W.create()
	W.setSleepingEnabled(w2, false)
	addColliderBody(w2, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w2, 'dynamic', -1, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	addColliderBody(w2, 'dynamic', 1, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local calls2 = 0
	local triggerCalls = 0
	Event.colliderBegin = function(worldID)
		calls2 = calls2 + 1
		W.destroy(worldID)
	end
	Event.triggerBegin = function() triggerCalls = triggerCalls + 1 end
	W.step(w2, 1 / 60)
	T.assertEqual(calls2, 1)
	T.assertEqual(triggerCalls, 0)
	T.assertFalse(W.exists(w2))
	resetEvents()
	-- clearBodies resets pair state silently (no end events).
	local w3 = W.create()
	W.setSleepingEnabled(w3, false)
	addColliderBody(w3, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w3, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local events3 = installRecorder()
	W.step(w3, 1 / 60)
	T.assertEqual(countField(events3, 'colliderBegin'), 1)
	local beforeClear = #events3
	W.clearBodies(w3)
	W.step(w3, 1 / 60)
	T.assertEqual(#events3, beforeClear, 'clearBodies discards event pairs without end events')
	addColliderBody(w3, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w3, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	W.step(w3, 1 / 60)
	T.assertEqual(countField(events3, 'colliderBegin'), 2, 'fresh pairs begin after clearBodies')
	W.destroy(w3)
	resetEvents()
	-- Trigger callback destroying another collider skips its queued trigger event.
	local w4 = W.create()
	W.setSleepingEnabled(w4, false)
	local tBody4 = W.createStaticBody(w4)
	local trig4 = addTriggerEntity(w4, tBody4, 0, 0, 'circle', 5)
	local bA, cA = addColliderBody(w4, 'static', 0, 0, 'circle', 1, 'EventBody')
	local bB, cB = addColliderBody(w4, 'static', 1, 0, 'circle', 1, 'EventBody')
	local triggerCalls4 = 0
	Event.triggerBegin = function(worldID)
		triggerCalls4 = triggerCalls4 + 1
		if triggerCalls4 == 1 then W.destroyCollider(worldID, cB) end
	end
	W.step(w4, 1 / 60)
	T.assertEqual(triggerCalls4, 1)
	T.assertTrue(W.containsCollider(w4, cA))
	W.destroy(w4)
	resetEvents()
end)

T.test('deserialize and callback overrides reset dispatch state safely', function()
	resetEvents()
	freshMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	addColliderBody(w, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	addColliderBody(w, 'dynamic', 2, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(countField(events, 'colliderBegin'), 2)
	local emptyWorld = W.create()
	local emptyBuffer = W.serialize(emptyWorld)
	W.destroy(emptyWorld)
	local target = W.create()
	local targetEvents = installRecorder()
	-- Deserializing during a callback stops further dispatch from the old snapshot.
	local savedBegin = Event.colliderBegin
	local savedStay = Event.collider
	local count = 0
	Event.collider = function(worldID)
		count = count + 1
		if count == 1 then W.deserialize(worldID, emptyBuffer) end
	end
	W.step(w, 1 / 60)
	T.assertEqual(count, 1, 'second stay event is skipped after deserialize reset event state')
	Event.colliderBegin = savedBegin
	Event.collider = savedStay
	-- Target world: deserialize a full snapshot with bodies there resets target events.
	local source = W.create()
	W.setSleepingEnabled(source, false)
	addColliderBody(source, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(source, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local snapshot = W.serialize(source)
	addColliderBody(target, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(target, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local beforeTarget = #targetEvents
	W.step(target, 1 / 60)
	T.assertTrue(#targetEvents > beforeTarget, 'target begins events')
	Event.colliderBegin = function() error('old callback must not run') end
	W.deserialize(target, snapshot)
	-- Restore recorder callbacks after deserialize; new state should be empty.
	Event.colliderBegin = savedBegin
	Event.colliderEnd = DEFAULT_EVENT.colliderEnd
	local afterDeserialize = #targetEvents
	W.step(target, 1 / 60)
	T.assertEqual(countField(targetEvents, 'colliderEnd'), 0, 'no end from pre-deserialize pairs')
	T.assertTrue(countField(targetEvents, 'colliderBegin') >= 2, 'restored overlaps begin fresh')
	T.assertTrue(#targetEvents > afterDeserialize)
	-- Restoring callbacks during dispatch: reassign colliderEnd to a new callback mid-begin.
	local w3 = W.create()
	W.setSleepingEnabled(w3, false)
	addColliderBody(w3, 'static', 0, 0, 'rectangle', { 10, 2 }, 'EventFloor')
	addColliderBody(w3, 'dynamic', 0, 1.8, 'rectangle', { 2, 2 }, 'EventBody')
	local changed = 0
	Event.colliderBegin = function(worldID)
		W.setBodyPosition(worldID, 2, 30, 0)
	end
	Event.colliderEnd = function() changed = changed + 1 end
	W.step(w3, 1 / 60) -- begin + position move resets contact
	W.step(w3, 1 / 60)
	T.assertEqual(changed, 1, 'queued end event delivered to live callback')
	W.destroy(w3)
	W.destroy(source)
	W.destroy(target)
	W.destroy(w)
	resetEvents()
end)

T.suite('OO wrappers')
T.test('OO wrappers and Event callbacks interoperate', function()
	resetEvents()
	freshMaterials()
	local OO = TLP2D
	local world = OO.WorldObject.new()
	world:setSleepingEnabled(false)
	local floor = world:newStaticBody()
	floor:setPosition(0, 0)
	local floorCollider = world:newCollider(floor)
	floorCollider:setShapeRectangle(10, 2)
	floorCollider:setMaterial('EventFloor')
	local box = world:newDynamicBody()
	box:setPosition(0, 1.8)
	local boxCollider = world:newCollider(box)
	boxCollider:setShapeRectangle(2, 2)
	boxCollider:setMaterial('EventBody')
	local triggerBody = world:newStaticBody()
	triggerBody:setPosition(0, 0)
	local trigger = world:newTrigger(triggerBody)
	trigger:setShapeCircle(5)
	local events = installRecorder()
	world:step(1 / 60)
	T.assertEqual(countField(events, 'colliderBegin'), 1)
	T.assertEqual(countField(events, 'triggerBegin'), 2)
	local sawCollider = false
	local sawTriggerBox = false
	for i = 1, #events do
		local e = events[i]
		if e.field == 'colliderBegin' then
			T.assertEqual(e.args[1], world:getID())
			T.assertEqual(e.args[2], floor:getID())
			T.assertEqual(e.args[3], floorCollider:getID())
			T.assertEqual(e.args[4], box:getID())
			T.assertEqual(e.args[5], boxCollider:getID())
			sawCollider = true
		elseif e.field == 'triggerBegin' then
			T.assertEqual(e.args[1], world:getID())
			T.assertEqual(e.args[2], triggerBody:getID())
			T.assertEqual(e.args[3], trigger:getID())
			if e.args[5] == boxCollider:getID() then
				T.assertEqual(e.args[4], box:getID())
				sawTriggerBox = true
			else
				T.assertEqual(e.args[5], floorCollider:getID())
				T.assertEqual(e.args[4], floor:getID())
			end
		end
	end
	T.assertTrue(sawCollider)
	T.assertTrue(sawTriggerBox)
	local before = #events
	box:setPosition(30, 0)
	world:step(1 / 60)
	local ends = 0
	for i = before + 1, #events do
		if events[i].field == 'colliderEnd' or events[i].field == 'triggerEnd' then
			ends = ends + 1
		end
	end
	T.assertEqual(ends, 2, 'one collider end and one trigger end after moving the box away')
	world:delete()
	resetEvents()
end)

T.suite('Event hybrid layer filtering')
T.test('hybrid string layer masks filter collider and trigger events after Layer registration', function()
	resetEvents()
	freshMaterials()
	local Layer = TLP2D.Layer
	Layer.reset()
	for i = 1, 33 do
		Layer.register('EventLayer' .. i)
	end
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local staticBody, staticCollider = addColliderBody(w, 'static', 0, 0, 'circle', 1.5, 'EventFloor')
	local dynamicBody, dynamicCollider = addColliderBody(w, 'dynamic', 0.5, 0, 'circle', 1, 'EventBody')
	W.setColliderLayer(w, staticCollider, 'EventLayer33')
	W.setColliderLayer(w, dynamicCollider, 'EventLayer33')
	local triggerBody = W.createStaticBody(w)
	local trigger = addTriggerEntity(w, triggerBody, 0, 0, 'circle', 2, nil)
	W.setTriggerLayer(w, trigger, 'EventLayer33')
	local events = installRecorder()
	W.step(w, 1 / 60)
	T.assertEqual(countField(events, 'colliderBegin'), 1, 'same string layer colliders produce a colliderBegin event')
	T.assertEqual(countField(events, 'triggerBegin'), 2, 'trigger on a string layer detects both colliders')
	T.assertEqual(countField(events, 'collider'), 0)
	W.setColliderLayer(w, dynamicCollider, 'EventLayer32')
	W.setColliderLayer(w, staticCollider, 'EventLayer31')
	W.step(w, 1 / 60)
	T.assertEqual(countField(events, 'colliderEnd'), 1, 'moved to a different layer ends the collider pair')
	T.assertEqual(countField(events, 'triggerEnd'), 2, 'changed string layers end both trigger pairs')
	T.assertEqual(countField(events, 'colliderBegin'), 1, 'no new collider overlap on the other bit layer')
	W.destroy(w)
	Layer.reset()
	resetEvents()
end)

return true
