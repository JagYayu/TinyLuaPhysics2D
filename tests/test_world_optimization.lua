-- Active-list, dirty-collider and material-validation caches used by the
-- large-world performance optimization (v0.11.3 follow-up).
local T = ...
local World = TLP2D.World
local Material = TLP2D.Material
local Event = TLP2D.Event
local FC = Material.FrictionCombine
Material.reset(false)
Material.register('OptZero', 1, 0, 0, 0, FC.Average, 0, 0)
local DT = 1 / 60
local function near(a, b, tol, msg) T.assertNear(a, b, tol or 1e-6, msg) end
local function addBox(w, body, width, height, lx, ly)
  local c = World.createCollider(w)
  World.setColliderShapeRectangle(w, c, width or 1, height or 1)
  World.setColliderMaterial(w, c, 'OptZero')
  World.setColliderBody(w, c, body, lx or 0, ly or 0, 0)
  return c
end
local function makeWorld()
  local w = World.create()
  World.setFixedStep(w, nil)
  World.setSubSteps(w, 1)
  World.setGravity(w, 0, -9.81)
  World.setVelocityIterations(w, 8)
  World.setPositionIterations(w, 4)
  return w
end

T.suite('World active-list optimization')

T.test('large static field keeps sleeping dynamics quiescent and in contact', function()
  local w = makeWorld()
  local floorBody = World.createStaticBody(w)
  World.setBodyPosition(w, floorBody, 0, 0)
  for col = 1, 80 do
    local c = World.createCollider(w)
    World.setColliderShapeRectangle(w, c, 0.58, 0.58)
    World.setColliderMaterial(w, c, 'OptZero')
    World.setColliderBody(w, c, floorBody, (col - 40.5) * 0.6, 0, 0)
  end
  -- Additional static bulk far away: all must stay in the maintained static
  -- list without being scanned while every dynamic body sleeps.
  local bulk = World.createStaticBody(w)
  for row = 0, 29 do
    for col = 0, 59 do
      local c = World.createCollider(w)
      World.setColliderShapeRectangle(w, c, 0.4, 0.4)
      World.setColliderMaterial(w, c, 'OptZero')
      World.setColliderBody(w, c, bulk, (col - 29.5) * 0.6, -5 - row * 0.6, 0)
    end
  end
  local boxes = {}
  for i = 1, 4 do
    local b = World.createDynamicBody(w)
    World.setBodyPosition(w, b, -1.5 + (i - 1) * 1.0, 0.6)
    addBox(w, b, 0.5, 0.5)
    boxes[i] = b
  end
  for _ = 1, 500 do World.step(w, DT) end
  for i = 1, 4 do T.assertFalse(World.isBodyAwake(w, boxes[i]), 'box asleep ' .. i) end
  T.assertTrue(World.getContactCount(w) >= 4, 'sleeping boxes retain contacts')
  local px, py = {}, {}
  for i = 1, 4 do
    local x, y = World.getBodyPosition(w, boxes[i])
    px[i], py[i] = x, y
  end
  for _ = 1, 120 do World.step(w, DT) end
  for i = 1, 4 do
    local x, y = World.getBodyPosition(w, boxes[i])
    near(x, px[i], 1e-10, 'sleeping x stable ' .. i)
    near(y, py[i], 1e-10, 'sleeping y stable ' .. i)
    T.assertFalse(World.isBodyAwake(w, boxes[i]), 'box still asleep ' .. i)
  end
  -- Waking one body still resolves its contact with the static floor.
  World.applyImpulse(w, boxes[1], 0, 3)
  T.assertTrue(World.isBodyAwake(w, boxes[1]), 'impulse wakes box')
  local _, y0 = World.getBodyPosition(w, boxes[1])
  for _ = 1, 5 do World.step(w, DT) end
  local _, y1 = World.getBodyPosition(w, boxes[1])
  T.assertTrue(y1 > y0 + 0.01, 'woken box lifts off the static floor')
end)

T.test('dirty collider sync drives moving kinematic trigger events and trigger moves', function()
  local savedBegin, savedStay, savedEnd = Event.triggerBegin, Event.trigger, Event.triggerEnd
  local begins, stays, ends = {}, {}, {}
  Event.triggerBegin = function(_, _, triggerID, otherBodyID) begins[#begins + 1] = { triggerID, otherBodyID } end
  Event.trigger = function(_, _, triggerID, otherBodyID) stays[#stays + 1] = { triggerID, otherBodyID } end
  Event.triggerEnd = function(_, _, triggerID, otherBodyID) ends[#ends + 1] = { triggerID, otherBodyID } end
  local ok, err = pcall(function()
    local w = makeWorld()
    World.setGravity(w, 0, 0)
    World.setSleepingStayEvents(w, true)
    local tb = World.createStaticBody(w)
    local trig = World.createTrigger(w)
    World.setTriggerBody(w, trig, tb, 0, 0, 0)
    World.setTriggerShapeRectangle(w, trig, 1, 2)
    local kb = World.createKinematicBody(w)
    World.setBodyPosition(w, kb, -3, 0)
    World.setBodyVelocity(w, kb, 4, 0)
    local c = World.createCollider(w)
    World.setColliderShapeCircle(w, c, 0.5)
    World.setColliderMaterial(w, c, 'OptZero')
    World.setColliderBody(w, c, kb)
    local sawBegin, sawStay = false, false
    for _ = 1, 90 do
      World.step(w, DT)
      if #begins > 0 then sawBegin = true end
      if #stays > 0 then sawStay = true end
    end
    T.assertTrue(sawBegin, 'triggerBegin fired while kinematic passed')
    T.assertTrue(sawStay, 'triggerStay fired while overlapping')
    -- Move the trigger far away: the overlapping record must end.
    World.setTriggerLocalPosition(w, trig, 50, 50)
    local ended = false
    for _ = 1, 3 do
      World.step(w, DT)
      for i = 1, #ends do
        if ends[i][1] == trig and ends[i][2] == kb then ended = true end
      end
    end
    T.assertTrue(ended, 'triggerEnd fired after moving trigger away')
  end)
  Event.triggerBegin, Event.trigger, Event.triggerEnd = savedBegin, savedStay, savedEnd
  if not ok then error(err, 0) end
end)

T.test('dynamic and kinematic body destruction updates the active lists', function()
  local w = makeWorld()
  local floor = World.createStaticBody(w); addBox(w, floor, 20, 2, 0, -1)
  local dyn = World.createDynamicBody(w); World.setBodyPosition(w, dyn, 0, 2); addBox(w, dyn, 1, 1)
  local kin = World.createKinematicBody(w); World.setBodyPosition(w, kin, -5, 4)
  World.setBodyVelocity(w, kin, 2, 0); addBox(w, kin, 1, 1)
  World.step(w, DT)
  World.destroyBody(w, dyn)
  World.destroyBody(w, kin)
  for _ = 1, 5 do World.step(w, DT) end
  local remaining = 0
  for _ in World.iterateBodyIDs(w) do remaining = remaining + 1 end
  T.assertEqual(remaining, 1)
  T.assertTrue(World.hasBody(w, floor))
  T.assertFalse(World.hasBody(w, dyn))
  -- Re-created bodies with new monotonic IDs still move after being added to the lists.
  local dyn2 = World.createDynamicBody(w); World.setBodyPosition(w, dyn2, 0, 3); addBox(w, dyn2, 1, 1)
  local kin2 = World.createKinematicBody(w); World.setBodyPosition(w, kin2, -5, 4)
  World.setBodyVelocity(w, kin2, 2, 0); addBox(w, kin2, 1, 1)
  local _, y0 = World.getBodyPosition(w, dyn2)
  local x0 = World.getBodyPosition(w, kin2)
  for _ = 1, 10 do World.step(w, DT) end
  local _, y1 = World.getBodyPosition(w, dyn2)
  local x1 = World.getBodyPosition(w, kin2)
  T.assertTrue(y1 < y0, 'new dynamic body is integrated')
  T.assertTrue(x1 > x0, 'new kinematic body is integrated')
end)

T.test('material reset invalidates the validation cache and re-registration recovers', function()
  local w = makeWorld()
  local floor = World.createStaticBody(w); addBox(w, floor, 10, 2, 0, -1)
  local b = World.createDynamicBody(w); World.setBodyPosition(w, b, 0, 2)
  local c = addBox(w, b, 1, 1)
  World.step(w, DT)
  Material.reset(false)
  T.assertError(function() World.step(w, DT) end, 'unknown material id')
  Material.register('OptZero', 1, 0, 0, 0, FC.Average, 0, 0)
  World.setColliderMaterial(w, c, 'OptZero')
  World.step(w, DT)
  -- Resetting the registry again must be noticed even without touching colliders,
  -- because Material.reset bumps the global revision.
  Material.reset(false)
  Material.register('OptZero', 1, 0, 0, 0, FC.Average, 0, 0)
  World.step(w, DT)
  -- A world that never validated material still errors after an empty reset.
  Material.reset(false)
  T.assertError(function() World.step(w, DT) end, 'unknown material id')
  Material.register('OptZero', 1, 0, 0, 0, FC.Average, 0, 0)
  World.setColliderMaterial(w, c, 'OptZero')
  World.step(w, DT)
end)

T.test('deserialize rebuilds dynamic, kinematic and static tracking lists', function()
  local w = makeWorld()
  local floor = World.createStaticBody(w); World.setBodyPosition(w, floor, 0, 0); addBox(w, floor, 20, 2)
  local dyn = World.createDynamicBody(w); World.setBodyPosition(w, dyn, 0, 3); addBox(w, dyn, 1, 1)
  local kin = World.createKinematicBody(w); World.setBodyPosition(w, kin, -4, 4)
  World.setBodyVelocity(w, kin, 2, 0); addBox(w, kin, 1, 1)
  for _ = 1, 5 do World.step(w, DT) end
  local buffer = World.serialize(w)
  local target = makeWorld()
  World.deserialize(target, buffer)
  local _, dy0 = World.getBodyPosition(target, dyn)
  local kx0 = World.getBodyPosition(target, kin)
  for _ = 1, 30 do World.step(target, DT) end
  local _, dy1 = World.getBodyPosition(target, dyn)
  local kx1 = World.getBodyPosition(target, kin)
  T.assertTrue(dy1 < dy0 - 0.01, 'restored dynamic body falls')
  T.assertTrue(kx1 > kx0 + 0.5, 'restored kinematic body integrates velocity')
  -- Restored static collider still supports the dynamic body after it lands.
  for _ = 1, 180 do World.step(target, DT) end
  local _, restY = World.getBodyPosition(target, dyn)
  T.assertTrue(restY > 1.3 and restY < 1.6, 'restored static floor collides with restored dynamic')
end)
