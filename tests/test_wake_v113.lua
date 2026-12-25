-- Collider geometry wake propagation regressions (v0.11.3).
local T = ...
local World = TLP2D.World
local Material = TLP2D.Material
local FC = Material.FrictionCombine
Material.reset(false)
Material.register('WakeZero', 1, 0, 0, 0, FC.Average, 0, 0)
local DT = 1 / 60
local function near(a, b, tol, msg) T.assertNear(a, b, tol or 1e-6, msg) end
local function addBox(w, body, width, height, lx, ly, mat)
  local c = World.createCollider(w)
  World.setColliderShapeRectangle(w, c, width or 2, height or 2)
  World.setColliderMaterial(w, c, mat or 'WakeZero')
  World.setColliderBody(w, c, body, lx or 0, ly or 0, 0)
  return c
end
local function buildStack()
  local w = World.create()
  World.setFixedStep(w, nil)
  World.setSubSteps(w, 1)
  World.setGravity(w, 0, -9.81)
  World.setVelocityIterations(w, 8)
  World.setPositionIterations(w, 4)
  local floor = World.createStaticBody(w)
  World.setBodyPosition(w, floor, 0, 0)
  local floorCol = addBox(w, floor, 70, 2)
  local ids, cols = {}, {}
  for i = 1, 5 do
    local b = World.createDynamicBody(w)
    World.setBodyPosition(w, b, 0, 2 + (i - 1) * 2)
    cols[i] = addBox(w, b, 2, 2)
    ids[i] = b
  end
  local far = World.createDynamicBody(w)
  World.setBodyPosition(w, far, 20, 2)
  local farCol = addBox(w, far, 2, 2)
  return w, ids, cols, floorCol, far, farCol
end
local function settle(w, maxSteps)
  for i = 1, maxSteps or 700 do World.step(w, DT) end
end
T.suite('Wake propagation')
T.test('Stack Rect to Hexagon wakes boxes above but not a far sleeper', function()
  local w, ids, cols, _, far = buildStack()
  settle(w, 800)
  for i = 1, 5 do T.assertFalse(World.isBodyAwake(w, ids[i]), 'stack asleep ' .. i) end
  T.assertFalse(World.isBodyAwake(w, far), 'far asleep')
  local hex = { { 1, 0 }, { 0.5, 0.8660254 }, { -0.5, 0.8660254 }, { -1, 0 }, { -0.5, -0.8660254 }, { 0.5, -0.8660254 } }
  World.setColliderShapePolygon(w, cols[3], hex)
  T.assertTrue(World.isBodyAwake(w, ids[3]), 'changed box awake')
  T.assertTrue(World.isBodyAwake(w, ids[4]), 'box above changed awake')
  T.assertTrue(World.isBodyAwake(w, ids[5]), 'top box awake')
  T.assertFalse(World.isBodyAwake(w, far), 'far box stays asleep')
  local topBefore = select(2, World.getBodyPosition(w, ids[5]))
  for i = 1, 360 do World.step(w, DT) end
  local topAfter = select(2, World.getBodyPosition(w, ids[5]))
  T.assertTrue(topAfter < topBefore - 0.05, 'top box falls with changed geometry')
  T.assertTrue(topAfter > 9.3 and topAfter < 9.95, 'top box rests supported, not falling through')
end)
T.test('Static floor collider position change wakes touching sleeper', function()
  local w = World.create()
  World.setFixedStep(w, nil); World.setGravity(w, 0, -9.81)
  local floor = World.createStaticBody(w)
  local fc = addBox(w, floor, 20, 2)
  local body = World.createDynamicBody(w); World.setBodyPosition(w, body, 0, 2)
  local c = addBox(w, body, 2, 2)
  settle(w, 600)
  T.assertFalse(World.isBodyAwake(w, body))
  World.setColliderLocalPosition(w, fc, 0, 0.5)
  T.assertTrue(World.isBodyAwake(w, body), 'floor move wakes body resting on it')
end)
T.test('Growing a collider wakes a newly overlapped sleeping body', function()
  local w = World.create()
  World.setFixedStep(w, nil); World.setGravity(w, 0, -9.81)
  local floor = World.createStaticBody(w); addBox(w, floor, 40, 2)
  local a = World.createDynamicBody(w); World.setBodyPosition(w, a, 0, 2); local ca = addBox(w, a, 2, 2)
  local b = World.createDynamicBody(w); World.setBodyPosition(w, b, 5, 2); addBox(w, b, 2, 2)
  settle(w, 600)
  T.assertFalse(World.isBodyAwake(w, a)); T.assertFalse(World.isBodyAwake(w, b))
  World.setColliderShapeRectangle(w, ca, 9, 2)
  T.assertTrue(World.isBodyAwake(w, a))
  T.assertTrue(World.isBodyAwake(w, b), 'newly overlapped sleeping body woken')
end)
T.test('Trigger shape changes do not wake sleeping bodies', function()
  local w = World.create()
  World.setFixedStep(w, nil); World.setGravity(w, 0, -9.81)
  local floor = World.createStaticBody(w); addBox(w, floor, 20, 2)
  local body = World.createDynamicBody(w); World.setBodyPosition(w, body, 0, 2); addBox(w, body, 2, 2)
  local trig = World.createTrigger(w)
  World.setTriggerShapeRectangle(w, trig, 1, 1)
  World.setTriggerBody(w, trig, floor, 0, 0, 0)
  settle(w, 600)
  T.assertFalse(World.isBodyAwake(w, body))
  World.setTriggerShapeRectangle(w, trig, 30, 30)
  T.assertFalse(World.isBodyAwake(w, body), 'trigger change leaves bodies asleep')
end)
