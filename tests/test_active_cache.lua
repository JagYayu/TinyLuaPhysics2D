-- Incremental active-body, contact-adjacency and joint caches (v1.0.2).
local T = ...
local World = TLP2D.World
local Material = TLP2D.Material
local Event = TLP2D.Event
local FC = Material.FrictionCombine
Material.reset(false)
Material.register('CacheZero', 1, 0, 0.5, 0.5, FC.Average, 0, 0)
local DT = 1 / 60
local function addBox(w, body, width, height, lx, ly, material)
  local c = World.createCollider(w)
  World.setColliderShapeRectangle(w, c, width or 1, height or 1)
  World.setColliderMaterial(w, c, material or 'CacheZero')
  World.setColliderBody(w, c, body, lx or 0, ly or 0, 0)
  return c
end
local function addCircle(w, body, radius, lx, ly, material)
  local c = World.createCollider(w)
  World.setColliderShapeCircle(w, c, radius or 0.5)
  World.setColliderMaterial(w, c, material or 'CacheZero')
  World.setColliderBody(w, c, body, lx or 0, ly or 0, 0)
  return c
end
local function makeWorld(gravity)
  local w = World.create()
  World.setFixedStep(w, nil)
  World.setSubSteps(w, 1)
  World.setGravity(w, 0, gravity or 0)
  World.setVelocityIterations(w, 8)
  World.setPositionIterations(w, 4)
  return w
end
local function makeStack(w, count, gravity)
  World.setGravity(w, 0, gravity or -9.81)
  local floor = World.createStaticBody(w)
  World.setBodyPosition(w, floor, 0, -0.5)
  addBox(w, floor, 40, 1, 0, 0, 'CacheFriction')
  local boxes = {}
  for i = 1, count do
    local b = World.createDynamicBody(w)
    World.setBodyPosition(w, b, 0, (i - 1) * 1.01 + 0.5)
    addBox(w, b, 1, 1, 0, 0, 'CacheFriction')
    boxes[i] = b
  end
  return boxes, floor
end
Material.register('CacheFriction', 1, 0, 0.8, 0.6, FC.Average, 0, 0)

T.suite('Active cache')

T.test('moving kinematic wakes a whole sleeping contact island', function()
  local w = makeWorld(-9.81)
  local boxes = makeStack(w, 5)
  for _ = 1, 600 do World.step(w, DT) end
  for i = 1, #boxes do T.assertFalse(World.isBodyAwake(w, boxes[i]), 'asleep ' .. i) end
  local mover = World.createKinematicBody(w)
  World.setBodyPosition(w, mover, -6, 0.5)
  addBox(w, mover, 1.5, 1.2, 0, 0, 'CacheZero')
  World.setBodyVelocity(w, mover, 14, 0)
  local woke = false
  for _ = 1, 60 do
    World.step(w, DT)
    local all = true
    for i = 1, #boxes do
      if not World.isBodyAwake(w, boxes[i]) then all = false end
    end
    if all then woke = true break end
  end
  T.assertTrue(woke, 'contact island woke through cached sleeping contacts')
end)

T.test('zero-velocity kinematic stops being integrated and moving one advances', function()
  local w = makeWorld(0)
  local k = World.createKinematicBody(w)
  World.setBodyPosition(w, k, 0, 0)
  addBox(w, k, 1, 1)
  World.setBodyVelocity(w, k, 4, 0)
  World.step(w, DT)
  local x = World.getBodyPosition(w, k)
  T.assertTrue(x > 0.05, 'moving kinematic advances')
  World.setBodyVelocity(w, k, 0, 0)
  local x2 = World.getBodyPosition(w, k)
  for _ = 1, 10 do World.step(w, DT) end
  T.assertNear(World.getBodyPosition(w, k), x2, 1e-12, 'stopped kinematic stays put')
  World.setBodyAngularVelocity(w, k, 2)
  World.step(w, DT)
  T.assertTrue(math.abs(World.getBodyRotation(w, k)) > 0.01, 'angular kinematic advances')
end)

T.test('sleeping contact pairs emit no stay by default and resume after waking', function()
  local begins, stays, ends = 0, 0, 0
  local saved = { Event.colliderBegin, Event.collider, Event.colliderEnd }
  Event.colliderBegin = function() begins = begins + 1 end
  Event.collider = function() stays = stays + 1 end
  Event.colliderEnd = function() ends = ends + 1 end
  local ok, err = pcall(function()
    local w = makeWorld(-9.81)
    local boxes = makeStack(w, 3)
    for _ = 1, 600 do World.step(w, DT) end
    for i = 1, #boxes do T.assertFalse(World.isBodyAwake(w, boxes[i]), 'asleep ' .. i) end
    local b0, s0, e0 = begins, stays, ends
    for _ = 1, 10 do World.step(w, DT) end
    T.assertEqual(begins, b0, 'no begin while sleeping')
    T.assertEqual(stays, s0, 'no stay while sleeping')
    T.assertEqual(ends, e0, 'no end while sleeping')
    World.applyImpulse(w, boxes[1], 0, 1)
    World.step(w, DT)
    T.assertTrue(stays > s0, 'stay resumed after wake without duplicate begin')
    T.assertEqual(begins, b0, 'no duplicate begin on wake')
  end)
  for i = 1, 3 do Event[({ 'colliderBegin', 'collider', 'colliderEnd' })[i]] = saved[i] end
  if not ok then error(err) end
end)

T.test('destroying a sleeping body still queues collider end once', function()
  local ends = 0
  local savedEnd = Event.colliderEnd
  Event.colliderEnd = function() ends = ends + 1 end
  local ok, err = pcall(function()
    local w = makeWorld(-9.81)
    local boxes = makeStack(w, 2)
    for _ = 1, 600 do World.step(w, DT) end
    local before = ends
    World.destroyBody(w, boxes[2])
    World.step(w, DT)
    T.assertEqual(ends, before + 1, 'one end event for removed sleeping contact')
    World.step(w, DT)
    T.assertEqual(ends, before + 1, 'end is not repeated')
  end)
  Event.colliderEnd = savedEnd
  if not ok then error(err) end
end)

T.test('setSleepingStayEvents(true) keeps stays for sleeping pairs', function()
  local stays = 0
  local savedStay = Event.collider
  Event.collider = function() stays = stays + 1 end
  local ok, err = pcall(function()
    local w = makeWorld(-9.81)
    World.setSleepingStayEvents(w, true)
    local boxes = makeStack(w, 2)
    for _ = 1, 600 do World.step(w, DT) end
    local before = stays
    for _ = 1, 5 do World.step(w, DT) end
    T.assertTrue(stays > before, 'legacy opt-in still emits stay for sleeping pairs')
  end)
  Event.collider = savedStay
  if not ok then error(err) end
end)

T.test('forces are tracked only for pending bodies and cleared once', function()
  local w = makeWorld(0)
  local a = World.createDynamicBody(w)
  World.setBodyPosition(w, a, 0, 0)
  addBox(w, a, 1, 1)
  local b = World.createDynamicBody(w)
  World.setBodyPosition(w, b, 5, 0)
  addBox(w, b, 1, 1)
  World.applyForce(w, a, 3, 1)
  World.applyTorque(w, a, 2)
  World.applyForce(w, b, -1, 0)
  local fx, fy = World.getBodyForce(w, a)
  T.assertNear(fx, 3, 1e-12)
  T.assertNear(fy, 1, 1e-12)
  T.assertNear(World.getBodyTorque(w, a), 2, 1e-12)
  World.clearBodyForces(w, b)
  local fa = World.getBodyForce(w, b)
  T.assertNear(fa, 0, 1e-12, 'cleared body force is zero')
  World.step(w, DT)
  local ax, ay = World.getBodyForce(w, a)
  T.assertNear(ax, 0, 1e-12, 'force cleared after step')
  T.assertNear(ay, 0, 1e-12)
  T.assertNear(World.getBodyTorque(w, a), 0, 1e-12)
  local _, bvx = World.getBodyVelocity(w, b)
  local vx = World.getBodyVelocity(w, b)
  T.assertNear(vx, 0, 1e-12, 'cleared force was not applied')
  -- Pending force on a body destroyed before stepping is cleaned up.
  World.applyForce(w, a, 100, 0)
  World.destroyBody(w, a)
  World.step(w, DT)
  World.clearForces(w)
end)

T.test('motor joint wakes a sleeping pair and keeps it awake while active', function()
  local w = makeWorld(0)
  World.setSleepingEnabled(w, true)
  World.setSleepSettings(w, 0.05, 0.05, 0.05)
  local a = World.createDynamicBody(w)
  World.setBodyPosition(w, a, 0, 0)
  addBox(w, a, 1, 1)
  local b = World.createDynamicBody(w)
  World.setBodyPosition(w, b, 1.5, 0)
  addBox(w, b, 1, 1)
  local joint = World.createJoint(w, TLP2D.Joint.Type.Revolute, a, b, { anchor1X = 0.75, anchor1Y = 0, anchor2X = 0.75, anchor2Y = 0 })
  -- No gravity and no motor: both fall asleep.
  for _ = 1, 200 do World.step(w, DT) end
  T.assertFalse(World.isBodyAwake(w, a), 'a slept')
  T.assertFalse(World.isBodyAwake(w, b), 'b slept')
  World.setRevoluteJointMotorEnabled(w, joint, true)
  World.setRevoluteJointMotor(w, joint, 2, 10)
  T.assertTrue(World.isBodyAwake(w, a), 'enabling motor wakes a')
  T.assertTrue(World.isBodyAwake(w, b), 'enabling motor wakes b')
  for _ = 1, 30 do World.step(w, DT) end
  T.assertTrue(World.isBodyAwake(w, a) and World.isBodyAwake(w, b), 'motor joint prevents sleep')
  World.setRevoluteJointMotorEnabled(w, joint, false)
  World.setBodyVelocity(w, a, 0, 0)
  World.setBodyVelocity(w, b, 0, 0)
  World.setBodyAngularVelocity(w, a, 0)
  World.setBodyAngularVelocity(w, b, 0)
  for _ = 1, 300 do World.step(w, DT) end
  T.assertFalse(World.isBodyAwake(w, a), 'a sleeps after motor off and motion stops')
  T.assertFalse(World.isBodyAwake(w, b), 'b sleeps after motor off and motion stops')
end)

T.test('CCD broadphase candidates include sleeping colliders and wake them', function()
  local w = makeWorld(0)
  local target = World.createDynamicBody(w)
  World.setBodyPosition(w, target, 3, 0)
  addBox(w, target, 1, 1)
  for _ = 1, 200 do World.step(w, DT) end
  T.assertFalse(World.isBodyAwake(w, target), 'target asleep before CCD impact')
  local bullet = World.createDynamicBody(w)
  World.setBodyPosition(w, bullet, -3, 0)
  addBox(w, bullet, 0.25, 0.25)
  World.setBodyCCD(w, bullet, true)
  World.setBodyVelocity(w, bullet, 120, 0)
  World.step(w, DT)
  T.assertFalse(World.isBodyAwake(w, target), 'adding a distant bullet preserves sleep')
  World.step(w, DT)
  World.step(w, DT)
  T.assertTrue(World.isBodyAwake(w, target), 'CCD woke sleeping dynamic target')
  local bx = World.getBodyPosition(w, bullet)
  T.assertTrue(bx < 3, 'CCD stopped bullet before passing through target')
end)

T.test('sleeping islands stay quiescent while a separate awake island runs', function()
  local w = makeWorld(-9.81)
  local floor = World.createStaticBody(w)
  World.setBodyPosition(w, floor, 0, -0.5)
  addBox(w, floor, 80, 1)
  local sleepingBodies = {}
  for i = 1, 6 do
    local b = World.createDynamicBody(w)
    World.setBodyPosition(w, b, -25, (i - 1) * 1.01 + 0.5)
    addBox(w, b, 1, 1, 0, 0, 'CacheFriction')
    sleepingBodies[i] = b
  end
  local active = World.createDynamicBody(w)
  World.setBodyPosition(w, active, 25, 0.5)
  addBox(w, active, 1, 1)
  for _ = 1, 800 do World.step(w, DT) end
  for i = 1, #sleepingBodies do T.assertFalse(World.isBodyAwake(w, sleepingBodies[i]), 'far asleep ' .. i) end
  local _, y0 = World.getBodyPosition(w, active)
  World.applyImpulse(w, active, 0, 3)
  T.assertTrue(World.isBodyAwake(w, active), 'impulse wakes the active island')
  for _ = 1, 10 do World.step(w, DT) end
  local _, y = World.getBodyPosition(w, active)
  T.assertTrue(y > y0 + 0.05, 'active body lifted off the floor')
  for _ = 1, 50 do World.step(w, DT) end
  for i = 1, #sleepingBodies do T.assertFalse(World.isBodyAwake(w, sleepingBodies[i]), 'far stays asleep ' .. i) end
end)

T.test('deserialize rebuilds active caches for awake and motor bodies', function()
  local w = makeWorld(-9.81)
  local boxes = makeStack(w, 2)
  local b1 = boxes[1]
  local k = World.createKinematicBody(w)
  World.setBodyPosition(w, k, 5, 2)
  addBox(w, k, 1, 1)
  World.setBodyVelocity(w, k, 2, 0)
  for _ = 1, 30 do World.step(w, DT) end
  World.setBodyVelocity(w, b1, 0, 2)
  local buf = World.serialize(w)
  local w2 = makeWorld(-9.81)
  World.deserialize(w2, buf)
  World.step(w2, DT)
  local x = World.getBodyPosition(w2, k)
  T.assertTrue(x > 5.01, 'kinematic restored into moving list advances')
  T.assertTrue(World.isBodyAwake(w2, b1), 'dynamic restored awake in active list')
  local _, vyAfter = World.getBodyVelocity(w2, b1)
  T.assertTrue(vyAfter < 2 - 0.1, 'restored awake dynamic integrates gravity immediately')
end)

T.test('changing body pose wakes connected sleeping bodies and far sleepers stay asleep', function()
  local w = makeWorld(-9.81)
  local boxes = makeStack(w, 3)
  for _ = 1, 600 do World.step(w, DT) end
  for i = 1, #boxes do T.assertFalse(World.isBodyAwake(w, boxes[i]), 'asleep ' .. i) end
  World.setBodyPosition(w, boxes[3], 6, 4)
  T.assertTrue(World.isBodyAwake(w, boxes[3]), 'moved body wakes')
  T.assertTrue(World.isBodyAwake(w, boxes[2]), 'connected lower body wakes')
  T.assertTrue(World.isBodyAwake(w, boxes[1]), 'connected bottom body wakes')
  World.step(w, DT)
end)

T.test('dynamic tree stays balanced under repeated descending updates', function()
  local tree = TLP2D.DynAABBTree.new()
  local ids = {}
  for i = 1, 1000 do
    local x = ((i - 1) % 100) * 0.6 - 30
    local y = math.floor((i - 1) / 100) * 0.6 + 0.24
    ids[i] = tree:insertElement(x, y, x + 0.5, y + 0.5, i)
  end
  for i = 1001, 1100 do
    local x = 40 + (i - 1001) * 1.2
    ids[i] = tree:insertElement(x, 0.3, x + 0.5, 0.8, i)
  end
  for step = 1, 200 do
    for i = 1100, 1001, -1 do
      local x = 40 + (i - 1001) * 1.2 + step * (1 / 60)
      tree:updateElement(ids[i], x, 0.3, x + 0.5, 0.8)
    end
  end
  T.assertEqual(tree:getPlacedCount(), 1100, 'all leaves remain placed')
  T.assertTrue(tree:getHeight() <= 24, 'height stays logarithmic, got ' .. tree:getHeight())
  local hits = tree:queryAABB(46.5, 0.2, 49.0, 1.0)
  local found = {}
  for i = 1, #hits do found[hits[i].customData] = true end
  T.assertTrue(found[1004] and found[1005], 'query finds moved leaves at new bounds')
end)
