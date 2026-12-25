-- v0.12.0 sleep events, stay skipping, new read-only getters and island wake propagation.
local T = ...
local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local Event = TLP2D.Event
local FC = M.FrictionCombine
local DT = 1 / 60
local function near(a, b, tol, msg) T.assertNear(a, b, tol or 1e-6, msg) end

local function setupMaterials()
  M.reset(false)
  M.register('V120Block', 1, 0, 0.8, 0.6, FC.Average, 0, 0)
  M.register('V120Drag', 2, 0.3, 0.4, 0.4, FC.Average, 1.5, 2.5)
end
local function newWorld(gravity)
  setupMaterials()
  local w = W.create()
  W.setFixedStep(w, nil)
  W.setSubSteps(w, 1)
  W.setGravity(w, 0, gravity or 0)
  W.setSleepingEnabled(w, true)
  W.setSleepSettings(w, 0.05, 0.05, 0.15)
  W.setVelocityIterations(w, 8)
  W.setPositionIterations(w, 4)
  return w
end
local function addBox(w, x, y, mat, sx, sy)
  local b = W.createDynamicBody(w)
  local c = W.createCollider(w)
  W.setColliderShapeRectangle(w, c, sx or 2, sy or 2)
  W.setColliderMaterial(w, c, mat or 'V120Block')
  W.setColliderBody(w, c, b, 0, 0, 0)
  W.setBodyPosition(w, b, x, y)
  return b, c
end
local function addFloor(w, width, mat)
  local b = W.createStaticBody(w)
  local c = W.createCollider(w)
  W.setColliderShapeRectangle(w, c, width or 40, 2)
  W.setColliderMaterial(w, c, mat or 'V120Block')
  W.setColliderBody(w, c, b, 0, 0, 0)
  return b, c
end
local function settleAll(w, ids, maxSteps)
  for step = 1, maxSteps or 500 do
    W.step(w, DT)
    local ok = true
    for i = 1, #ids do if W.isBodyAwake(w, ids[i]) then ok = false; break end end
    if ok then return step end
  end
  return nil
end
local fields = { 'colliderBegin', 'collider', 'colliderEnd', 'triggerBegin', 'trigger', 'triggerEnd', 'bodyAwake', 'bodySleep' }
local defaults = {}
for _, f in ipairs(fields) do defaults[f] = Event[f] end
local function resetEvents()
  for _, f in ipairs(fields) do Event[f] = defaults[f] end
end
local function recorder()
  local events = {}
  for _, f in ipairs(fields) do
    Event[f] = function(...) events[#events + 1] = { field = f, args = { ... } } end
  end
  return events
end
local function countField(events, field, from, to)
  local n = 0
  for i = from or 1, to or #events do if events[i].field == field then n = n + 1 end end
  return n
end

T.suite('v0.12 sleep events and wake propagation')

T.test('bodyAwake and bodySleep fire once per state transition', function()
  now = nil
  local w = newWorld(-10)
  local floor = addFloor(w, 40)
  W.setBodyPosition(w, floor, 0, 0)
  local box = addBox(w, 0, 2)
  local events = recorder()
  local slept = false
  for i = 1, 400 do
    W.step(w, DT)
    if not W.isBodyAwake(w, box) then slept = true; break end
  end
  T.assertTrue(slept, 'box sleeps')
  T.assertEqual(countField(events, 'bodySleep'), 1, 'one sleep event on transition')
  for i = 1, #events do
    if events[i].field == 'bodySleep' then
      T.assertEqual(events[i].args[1], w); T.assertEqual(events[i].args[2], box)
    end
  end
  local mark = #events
  for _ = 1, 5 do W.step(w, DT) end
  T.assertEqual(countField(events, 'bodySleep', mark + 1), 0, 'no duplicate sleep event while sleeping')
  W.wakeBody(w, box)
  T.assertEqual(countField(events, 'bodyAwake', mark + 1), 0, 'body events are delivered during the next step')
  W.wakeBody(w, box)
  W.step(w, DT)
  T.assertEqual(countField(events, 'bodyAwake', mark + 1), 1, 'wake event delivered once on the next step')
  mark = #events
  W.sleepBody(w, box)
  T.assertEqual(countField(events, 'bodySleep', mark + 1), 0, 'sleep event is queued until the next step')
  W.step(w, DT)
  T.assertEqual(countField(events, 'bodySleep', mark + 1), 1, 'manual sleep event delivered once')
  -- waking a non-dynamic body wakes the dynamic sleepers (existing documented behavior)
  W.sleepBody(w, box)
  local static = floor
  W.wakeBody(w, static); W.step(w, DT)
  T.assertTrue(W.isBodyAwake(w, box), 'wakeBody on static wakes dynamic bodies')
  -- non-dynamic sleep calls are no-ops and never emit body events
  local w2 = newWorld(0)
  local sf = addFloor(w2, 20); W.setBodyPosition(w2, sf, 0, 0)
  local k = W.createKinematicBody(w2); W.setBodyPosition(w2, k, 4, 4)
  local kc = W.createCollider(w2)
  W.setColliderShapeRectangle(w2, kc, 1, 1); W.setColliderMaterial(w2, kc, 'V120Block'); W.setColliderBody(w2, kc, k)
  local events2 = recorder()
  W.sleepBody(w2, sf); W.sleepBody(w2, k); W.setBodyVelocity(w2, k, 1, 0); W.step(w2, DT)
  T.assertEqual(countField(events2, 'bodySleep'), 0)
  T.assertEqual(countField(events2, 'bodyAwake'), 0)
  W.destroy(w2)
  -- invalid callback values for body events are ignored safely
  Event.bodyAwake = false; Event.bodySleep = 42
  W.sleepBody(w, box); W.wakeBody(w, box); W.step(w, DT)
  W.destroy(w); resetEvents()
end)

T.test('stay events skip sleeping pairs by default and resume after wake', function()
  local w = newWorld(-10)
  local floor = addFloor(w, 40)
  W.setBodyPosition(w, floor, 0, 0)
  local box = addBox(w, 0, 2)
  local events = recorder()
  local sleptAt = settleAll(w, { box }, 500)
  T.assertNotNil(sleptAt, 'box asleep')
  T.assertEqual(countField(events, 'colliderBegin'), 1, 'begin recorded while settling')
  T.assertEqual(W.getSleepingStayEvents(w), false, 'default is false')
  local asleepMark = #events
  W.step(w, DT); W.step(w, DT)
  T.assertEqual(countField(events, 'collider', asleepMark + 1), 0, 'no stay event while only sleeper pair')
  T.assertEqual(countField(events, 'colliderBegin', asleepMark + 1), 0, 'begin is not re-emitted')
  T.assertEqual(countField(events, 'colliderEnd', asleepMark + 1), 0, 'end is not emitted')
  local wakeMark = #events
  W.wakeBody(w, box)
  W.step(w, DT)
  T.assertEqual(countField(events, 'collider', wakeMark + 1), 1, 'stay resumes once awake without duplicate begin')
  T.assertEqual(countField(events, 'colliderBegin', wakeMark + 1), 0)
  W.setSleepingStayEvents(w, true)
  T.assertTrue(W.getSleepingStayEvents(w))
  W.sleepBody(w, box)
  local mark = #events
  W.step(w, DT); W.step(w, DT)
  T.assertEqual(countField(events, 'collider', mark + 1), 2, 'opt-in emits stay for sleeping pairs')
  T.assertError(function() W.setSleepingStayEvents(w, 1) end, 'boolean')
  W.destroy(w); resetEvents()
end)

T.test('trigger stay events skip sleeping dynamic pairs by default', function()
  local w = newWorld(-10)
  local floor = addFloor(w, 40)
  W.setBodyPosition(w, floor, 0, 0)
  local box = addBox(w, 0, 2)
  local trigBody = W.createStaticBody(w)
  local trig = W.createTrigger(w)
  W.setTriggerBody(w, trig, trigBody, 0, 2, 0)
  W.setTriggerShapeRectangle(w, trig, 2, 2)
  local events = recorder()
  local sleptAt = settleAll(w, { box }, 500)
  T.assertNotNil(sleptAt, 'box asleep inside trigger')
  T.assertEqual(countField(events, 'triggerBegin'), 1, 'trigger begin recorded while settling')
  local asleepMark = #events
  W.step(w, DT); W.step(w, DT)
  T.assertEqual(countField(events, 'trigger', asleepMark + 1), 0, 'trigger stay skipped for sleeping pair by default')
  local wakeMark = #events
  W.wakeBody(w, box)
  W.step(w, DT)
  T.assertEqual(countField(events, 'trigger', wakeMark + 1), 1, 'trigger stay resumes when awake')
  T.assertEqual(countField(events, 'triggerBegin', wakeMark + 1), 0, 'no duplicate triggerBegin after wake')
  W.sleepBody(w, box)
  W.setSleepingStayEvents(w, true)
  local mark = #events
  W.step(w, DT); W.step(w, DT)
  T.assertEqual(countField(events, 'trigger', mark + 1), 2, 'opt-in emits trigger stay while asleep')
  W.setSleepingStayEvents(w, false)
  mark = #events
  W.step(w, DT)
  T.assertEqual(countField(events, 'trigger', mark + 1), 0)
  -- moving the sleeping box out still emits triggerEnd
  W.setBodyPosition(w, box, 30, 2)
  W.step(w, DT)
  T.assertEqual(countField(events, 'triggerEnd', mark + 1), 1, 'triggerEnd still fires on separation')
  W.destroy(w); resetEvents()
end)

T.test('new read-only getters report drags, sleep time, IDs and forces', function()
  local w = newWorld(0)
  local b = W.createDynamicBody(w)
  W.setBodyPosition(w, b, 1, 2)
  local c1 = W.createCollider(w); W.setColliderShapeCircle(w, c1, 0.5); W.setColliderMaterial(w, c1, 'V120Drag'); W.setColliderBody(w, c1, b)
  local c2 = W.createCollider(w); W.setColliderShapeRectangle(w, c2, 1, 1); W.setColliderMaterial(w, c2, 'V120Drag'); W.setColliderBody(w, c2, b)
  local tb = W.createStaticBody(w)
  local trig = W.createTrigger(w); W.setTriggerBody(w, trig, tb)
  local other = W.createDynamicBody(w); W.setBodyPosition(w, other, 5, 2)
  local joint = W.createJoint(w, TLP2D.Joint.Type.Distance, b, other, { anchor1X = 1, anchor1Y = 2, anchor2X = 5, anchor2Y = 2, length = 4 })
  near(W.getBodyLinearDrag(w, b), 1.5, 1e-9)
  near(W.getBodyAngularDrag(w, b), 2.5, 1e-9)
  local cids = W.getBodyColliderIDs(w, b)
  T.assertEqual(#cids, 2); T.assertTrue((cids[1] == c1 and cids[2] == c2) or (cids[1] == c2 and cids[2] == c1))
  cids[1] = 999
  T.assertTrue(W.getBodyColliderIDs(w, b)[1] ~= 999 or W.getBodyColliderIDs(w, b)[2] ~= 999, 'collider IDs are a copy')
  local tids = W.getBodyTriggerIDs(w, b); T.assertEqual(#tids, 0)
  local jids = W.getBodyJointIDs(w, b); T.assertEqual(#jids, 1); T.assertEqual(jids[1], joint)
  W.setBodyVelocity(w, b, 3, 0)
  W.sleepBody(w, b)
  W.step(w, DT)
  T.assertTrue(W.getBodySleepTime(w, b) >= 0, 'sleep time readable')
  T.assertType(W.getBodyLinearDrag(w, b), 'number')
  W.destroy(w)
end)

T.test('pose edits wake the connected sleeping island but not far sleepers', function()
  local w = newWorld(-10)
  local floor = addFloor(w, 50)
  W.setBodyPosition(w, floor, 0, 0)
  local boxes = {}
  for i = 1, 3 do boxes[i] = addBox(w, 0, 2 * i) end
  local far = addBox(w, 20, 2)
  local ids = { boxes[1], boxes[2], boxes[3], far }
  T.assertNotNil(settleAll(w, ids, 600), 'stack and far box sleep')
  W.setBodyPosition(w, boxes[3], 0.25, 6)
  for i = 1, 3 do T.assertTrue(W.isBodyAwake(w, boxes[i]), 'pose edit wakes connected stack ' .. i) end
  T.assertFalse(W.isBodyAwake(w, far), 'far sleeper stays asleep')
  W.destroy(w)
  -- rotation edit on middle body
  w = newWorld(-10); floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  boxes = {}; for i = 1, 3 do boxes[i] = addBox(w, 0, 2 * i) end
  far = addBox(w, 20, 2); ids = { boxes[1], boxes[2], boxes[3], far }
  settleAll(w, ids, 600)
  W.setBodyRotation(w, boxes[2], 0.05)
  for i = 1, 3 do T.assertTrue(W.isBodyAwake(w, boxes[i]), 'rotation edit wakes stack ' .. i) end
  T.assertFalse(W.isBodyAwake(w, far))
  W.destroy(w)
  -- velocity and impulse on bottom body
  w = newWorld(-10); floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  boxes = {}; for i = 1, 3 do boxes[i] = addBox(w, 0, 2 * i) end
  far = addBox(w, 20, 2); ids = { boxes[1], boxes[2], boxes[3], far }
  settleAll(w, ids, 600)
  W.setBodyVelocity(w, boxes[1], 1, 0)
  for i = 1, 3 do T.assertTrue(W.isBodyAwake(w, boxes[i]), 'velocity edit wakes stack ' .. i) end
  T.assertFalse(W.isBodyAwake(w, far))
  W.destroy(w)
  w = newWorld(-10); floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  boxes = {}; for i = 1, 3 do boxes[i] = addBox(w, 0, 2 * i) end
  far = addBox(w, 20, 2); ids = { boxes[1], boxes[2], boxes[3], far }
  settleAll(w, ids, 600)
  W.applyImpulse(w, boxes[1], 2, 0)
  for i = 1, 3 do T.assertTrue(W.isBodyAwake(w, boxes[i]), 'impulse wakes stack ' .. i) end
  T.assertFalse(W.isBodyAwake(w, far))
  W.destroy(w)
  -- continuous force blocks sleep and wakes island
  w = newWorld(-10); floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  boxes = {}; for i = 1, 3 do boxes[i] = addBox(w, 0, 2 * i) end
  far = addBox(w, 20, 2); ids = { boxes[1], boxes[2], boxes[3], far }
  settleAll(w, ids, 600)
  W.applyForce(w, boxes[2], 1, 0)
  for i = 1, 3 do T.assertTrue(W.isBodyAwake(w, boxes[i]), 'force wakes stack ' .. i) end
  T.assertFalse(W.isBodyAwake(w, far))
  W.step(w, DT)
  T.assertTrue(W.isBodyAwake(w, boxes[2]), 'force blocks sleep for the step')
  W.destroy(w)
  -- static floor move wakes touching sleeper
  w = newWorld(-10); floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  local b2 = addBox(w, 0, 2); T.assertNotNil(settleAll(w, { b2 }, 400))
  W.setBodyPosition(w, floor, 0.2, 0)
  T.assertTrue(W.isBodyAwake(w, b2), 'moving static wakes touching sleeper')
  W.destroy(w)
end)

T.test('joints connect sleeping islands and edits wake both ends', function()
  -- put two boxes on floor, link with a distance joint so they form one joint island
  local w = newWorld(-10)
  local floor = addFloor(w, 50); W.setBodyPosition(w, floor, 0, 0)
  local a = addBox(w, -1.5, 2)
  local b = addBox(w, 1.5, 2)
  local far = addBox(w, 20, 2)
  local aX, aY = W.getBodyPosition(w, a)
  local bX, bY = W.getBodyPosition(w, b)
  local j = W.createJoint(w, TLP2D.Joint.Type.Distance, a, b, {
    anchor1X = aX, anchor1Y = aY, anchor2X = bX, anchor2Y = bY, minLength = 2.5, maxLength = 2.5,
  })
  T.assertNotNil(settleAll(w, { a, b, far }, 700), 'jointed pair sleeps')
  T.assertFalse(W.isBodyAwake(w, a)); T.assertFalse(W.isBodyAwake(w, b))
  W.setBodyPosition(w, a, -1.0, 2)
  T.assertTrue(W.isBodyAwake(w, a)); T.assertTrue(W.isBodyAwake(w, b), 'joint island wakes partner')
  T.assertFalse(W.isBodyAwake(w, far))
  settleAll(w, { a, b, far }, 700)
  T.assertFalse(W.isBodyAwake(w, a)); T.assertFalse(W.isBodyAwake(w, b))
  W.setBodyVelocity(w, b, 0.5, 0)
  T.assertTrue(W.isBodyAwake(w, a), 'velocity edit on partner wakes joint island')
  settleAll(w, { a, b, far }, 700)
  T.assertFalse(W.isBodyAwake(w, a))
  W.setDistanceJointLimits(w, j, 2.2, 2.8)
  T.assertTrue(W.isBodyAwake(w, a)); T.assertTrue(W.isBodyAwake(w, b), 'joint limit edit wakes both bodies')
  T.assertFalse(W.isBodyAwake(w, far))
  W.destroy(w)
end)

T.test('moving kinematic bodies wake sleeping contacts', function()
  local w = newWorld(-10)
  -- kinematic floor carries a resting dynamic box; moving or moving the floor wakes it
  local kb = W.createKinematicBody(w); W.setBodyPosition(w, kb, 0, 0)
  local kc = W.createCollider(w); W.setColliderShapeRectangle(w, kc, 50, 2); W.setColliderMaterial(w, kc, 'V120Block'); W.setColliderBody(w, kc, kb)
  local box = addBox(w, 0, 2)
  T.assertNotNil(settleAll(w, { box }, 400), 'box asleep on kinematic floor')
  W.setBodyVelocity(w, kb, 0.5, 0)
  T.assertTrue(W.isBodyAwake(w, box), 'nonzero kinematic velocity wakes touched sleeper')
  W.setBodyVelocity(w, kb, 0, 0)
  W.sleepBody(w, box)
  settleAll(w, { box }, 20)
  W.setBodyPosition(w, kb, 0.2, 0)
  T.assertTrue(W.isBodyAwake(w, box), 'moving kinematic pose wakes touched sleeper')
  W.destroy(w)
end)

resetEvents()
return true
