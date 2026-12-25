-- Grid shapes, Line corner stability, sleep events and wake propagation (v0.12.0).
local T = ...
local math_abs, math_max, math_min = math.abs, math.max, math.min
local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local S = Shape.Type
local Event = TLP2D.Event
local FC = M.FrictionCombine
local DT = 1 / 60
local function near(a, b, tol, msg) T.assertNear(a, b, tol or 1e-6, msg) end
local function setupMaterial()
  M.reset(false)
  M.register('V120Mat', 1, 0, 0.4, 0.3, FC.Average, 0, 0)
  M.register('V120Heavy', 2, 0, 0.4, 0.3, FC.Average, 0, 0)
end
local function world(gravity)
  setupMaterial()
  local w = W.create()
  W.setFixedStep(w, nil)
  W.setSubSteps(w, 1)
  W.setGravity(w, 0, gravity or 0)
  W.setVelocityIterations(w, 8)
  W.setPositionIterations(w, 4)
  return w
end
local function attach(w, body, kind, data, lx, ly, lr)
  local c = W.createCollider(w)
  if kind == 'circle' then W.setColliderShapeCircle(w, c, data)
  elseif kind == 'rect' then W.setColliderShapeRectangle(w, c, data[1], data[2])
  elseif kind == 'grid' then W.setColliderShapeGrid(w, c, data.width, data.height, data.rows, data.cols, data.cells)
  elseif kind == 'line' then W.setColliderShapeLine(w, c, data[1], data[2], data[3], data[4])
  elseif kind == 'point' then W.setColliderShapePoint(w, c) end
  W.setColliderMaterial(w, c, 'V120Mat')
  W.setColliderBody(w, c, body, lx or 0, ly or 0, lr or 0)
  return c
end

T.suite('v0.12 Grid, Line corner and sleep events')

T.test('Grid enum and predefined grid registry validation', function()
  T.assertEqual(S.Grid, 6)
  Shape.reset()
  local id = Shape.predefineGrid('Floor', 1, 3, { true, false, true })
  T.assertTrue(id >= 1)
  local rows, cols = Shape.getPredefinedGridDimensions(id)
  T.assertEqual(rows, 1); T.assertEqual(cols, 3)
  local cells = Shape.getPredefinedGridCells('Floor')
  T.assertEqual(#cells, 3); T.assertTrue(cells[1]); T.assertFalse(cells[2]); T.assertTrue(cells[3])
  cells[2] = true
  T.assertFalse(Shape.getPredefinedGridCells(id)[2], 'registry returns detached copies')
  local id2 = Shape.predefineGrid('Checker', 2, 2, { true, false, false, true })
  T.assertEqual(id2, id + 1)
  local r2, c2 = Shape.getPredefinedGridDimensions('Checker')
  T.assertEqual(r2, 2); T.assertEqual(c2, 2)
  T.assertError(function() Shape.predefineGrid('Floor', 1, 1, { true }) end, 'already exists')
  T.assertError(function() Shape.predefineGrid('Bad1', 0, 2, { true }) end, 'integer')
  T.assertError(function() Shape.predefineGrid('Bad2', 2, 2, { true }) end, 'cells')
  T.assertError(function() Shape.predefineGrid('Bad3', 2, 2, { true, 1, false, true }) end, 'boolean')
  T.assertError(function() Shape.predefineGrid('Bad4', 2, 2, { true, false, false, true, extra = true }) end, 'cells')
  T.assertError(function() Shape.predefineGrid('Huge', 300, 300, {}) end, 'cells')
  T.assertError(function() Shape.getPredefinedGridDimensions('Missing') end, 'predefGrid')
  Shape.reset()
  T.assertError(function() Shape.getPredefinedGridCells('Floor') end, 'predefGrid')
  local id3 = Shape.predefineGrid('Again', 1, 1, { true })
  T.assertEqual(id3, 1, 'Shape.reset resets predefined grid IDs')
  Shape.reset()
end)

T.test('inline grid setters, transforms, mass and getters', function()
  local w = world()
  local b = W.createDynamicBody(w); W.setBodyPosition(w, b, 10, 5)
  local c = W.createCollider(w)
  W.setColliderShapeGrid(w, c, 4, 2, 2, 2, { true, false, false, true })
  W.setColliderMaterial(w, c, 'V120Heavy')
  W.setColliderBody(w, c, b)
  T.assertEqual(W.getColliderShape(w, c), S.Grid)
  near(select(1, W.getBodyMass(w, b)), 8, 1e-9, 'grid mass = density * solid cells * cell area')
  near(select(1, W.getBodyAngularMass(w, b)), 40 / 3, 1e-6, 'grid inertia about body origin sums solid cells')
  local x1, y1, x2, y2 = W.getColliderAABB(w, c)
  near(x1, 8); near(y1, 4); near(x2, 12); near(y2, 6)
  T.assertEqual(#W.getColliderVertices(w, c), 4)
  W.setBodyRotation(w, b, math.pi / 2)
  x1, y1, x2, y2 = W.getColliderAABB(w, c)
  near(x1, 9); near(y1, 3); near(x2, 11); near(y2, 7)
  local gw, gh, gr, gc, gcells = W.getColliderGrid(w, c)
  near(gw, 4); near(gh, 2); T.assertEqual(gr, 2); T.assertEqual(gc, 2); T.assertEqual(#gcells, 4)
  T.assertTrue(gcells[1]); T.assertFalse(gcells[2])
  gcells[1] = false
  T.assertTrue(select(5, W.getColliderGrid(w, c))[1], 'getColliderGrid returns copies')
  T.assertError(function() W.setColliderShapeGrid(w, c, 0, 2, 1, 1, { true }) end, 'width')
  T.assertError(function() W.setColliderShapeGrid(w, c, 2, 2, 0, 1, { true }) end, 'rows')
  T.assertError(function() W.setColliderShapeGrid(w, c, 2, 2, 1, 1, { true, false }) end, 'cells')
  T.assertError(function() W.setColliderShapeGrid(w, c, 2, 2, 1, 1, { 'yes' }) end, 'boolean')
  T.assertEqual(W.getColliderShape(w, c), S.Grid, 'failed setter leaves shape intact')
  Shape.reset(); Shape.predefineGrid('P', 2, 2, { true, false, false, true })
  W.setColliderShapePredefinedGrid(w, c, 4, 2, 'P')
  local _, _, rr, cc, pc = W.getColliderGrid(w, c)
  T.assertEqual(rr, 2); T.assertEqual(cc, 2); T.assertTrue(pc[4]); T.assertFalse(pc[2])
  T.assertEqual(W.getColliderShapePredefinedGrid, nil)
  local tb = W.createStaticBody(w); local trig = W.createTrigger(w); W.setTriggerBody(w, trig, tb)
  W.setTriggerShapeGrid(w, trig, 6, 3, 1, 3, { false, true, false })
  T.assertEqual(W.getTriggerShape(w, trig), S.Grid)
  local tw, th, tr, tc, tcell = W.getTriggerGrid(w, trig)
  near(tw, 6); near(th, 3); T.assertEqual(tr, 1); T.assertEqual(tc, 3); T.assertTrue(tcell[2]); T.assertFalse(tcell[1])
  W.setTriggerShapePredefinedGrid(w, trig, 4, 2, 'P')
  T.assertEqual(select(3, W.getTriggerGrid(w, trig)), 2)
  Shape.reset()
end)

T.test('grid solid cells collide and empty cells let bodies pass', function()
  local w = world(-10)
  local floor = W.createStaticBody(w); W.setBodyPosition(w, floor, 0, 0)
  local fc = W.createCollider(w)
  W.setColliderShapeGrid(w, fc, 4, 1, 1, 4, { true, false, true, true })
  W.setColliderMaterial(w, fc, 'V120Mat'); W.setColliderBody(w, fc, floor)
  local hole = W.createDynamicBody(w); W.setBodyPosition(w, hole, -0.5, 3)
  attach(w, hole, 'circle', 0.2)
  local solid = W.createDynamicBody(w); W.setBodyPosition(w, solid, 1.5, 3)
  attach(w, solid, 'circle', 0.2)
  for _ = 1, 120 do W.step(w, DT) end
  local _, holeY = W.getBodyPosition(w, hole)
  local _, solidY = W.getBodyPosition(w, solid)
  T.assertTrue(holeY < -1, 'circle falls through empty grid cell: ' .. tostring(holeY))
  T.assertTrue(solidY > 0.68 and solidY < 0.72, 'circle rests on solid grid cell: ' .. tostring(solidY))
  -- rectangle on solid cell
  local box = W.createDynamicBody(w); W.setBodyPosition(w, box, 0.5, 3)
  attach(w, box, 'rect', { 1, 1 })
  for _ = 1, 120 do W.step(w, DT) end
  local _, boxY = W.getBodyPosition(w, box)
  T.assertTrue(boxY > 0.98 and boxY < 1.04, 'box rests on solid grid cell: ' .. tostring(boxY))
end)

T.test('grid versus grid and concave grid structure', function()
  local w = world(-10)
  local floor = W.createStaticBody(w); W.setBodyPosition(w, floor, 0, 0)
  local fc = W.createCollider(w); W.setColliderShapeGrid(w, fc, 10, 1, 1, 10, { true, true, true, true, true, true, true, true, true, true })
  W.setColliderMaterial(w, fc, 'V120Mat'); W.setColliderBody(w, fc, floor)
  local dyn = W.createDynamicBody(w); W.setBodyPosition(w, dyn, 0, 4)
  attach(w, dyn, 'grid', { width = 2, height = 1, rows = 1, cols = 2, cells = { true, true } })
  for _ = 1, 120 do W.step(w, DT) end
  local _, y = W.getBodyPosition(w, dyn)
  T.assertTrue(y > 0.95 and y < 1.1, 'dynamic grid rests on static grid: ' .. tostring(y))
  -- L-shaped solid grid supports a box on its lower ledge, above empty cells no collision
  local w2 = world(-10)
  local sb = W.createStaticBody(w2); W.setBodyPosition(w2, sb, 0, 0)
  local sc = W.createCollider(w2)
  -- 2x2 cells: row0 top {false,true}; row1 bottom {true,true}
  W.setColliderShapeGrid(w2, sc, 4, 2, 2, 2, { false, true, true, true })
  W.setColliderMaterial(w2, sc, 'V120Mat'); W.setColliderBody(w2, sc, sb)
  local ledge = W.createDynamicBody(w2); W.setBodyPosition(w2, ledge, -1, 2.5)
  attach(w2, ledge, 'circle', 0.3)
  for _ = 1, 100 do W.step(w2, DT) end
  local _, ly = W.getBodyPosition(w2, ledge)
  T.assertTrue(ly > 0.28 and ly < 0.32, 'circle rests on lower grid ledge: ' .. tostring(ly))
  local hole = W.createDynamicBody(w2); W.setBodyPosition(w2, hole, -1.6, 6)
  attach(w2, hole, 'circle', 0.2)
  local topRight = W.createDynamicBody(w2); W.setBodyPosition(w2, topRight, 1, 6)
  attach(w2, topRight, 'circle', 0.2)
  for _ = 1, 150 do W.step(w2, DT) end
  local _, holeY = W.getBodyPosition(w2, hole)
  local _, topY = W.getBodyPosition(w2, topRight)
  T.assertTrue(holeY > 0.17 and holeY < 0.24, 'circle falls through empty cell to lower grid row: ' .. tostring(holeY))
  T.assertTrue(topY > 1.17 and topY < 1.24, 'circle rests on raised grid cell: ' .. tostring(topY))
end)

T.test('grid trigger events use solid cells only', function()
  local previous = {}
  for k, v in pairs(Event) do previous[k] = v end
  local events = {}
  Event.triggerBegin = function(...) events[#events + 1] = { kind = 'begin', args = { ... } } end
  Event.triggerEnd = function(...) events[#events + 1] = { kind = 'end', args = { ... } } end
  local ok, err = pcall(function()
    local w = world(0)
    local tb = W.createStaticBody(w)
    local trig = W.createTrigger(w); W.setTriggerBody(w, trig, tb)
    W.setTriggerShapeGrid(w, trig, 2, 1, 1, 2, { false, true })
    local cb = W.createStaticBody(w)
    local cc = attach(w, cb, 'circle', 0.2)
    W.setBodyPosition(w, cb, -0.5, 0)
    W.step(w, DT)
    T.assertEqual(#events, 0, 'no trigger begin in an empty cell')
    W.setBodyPosition(w, cb, 0.5, 0)
    W.step(w, DT)
    T.assertEqual(#events, 1); T.assertEqual(events[1].kind, 'begin')
    W.setBodyPosition(w, cb, 5, 5)
    W.step(w, DT)
    T.assertEqual(events[#events].kind, 'end')
    Shape.reset(); Shape.predefineGrid('TrigGrid', 1, 2, { false, true })
    W.setTriggerShapePredefinedGrid(w, trig, 2, 1, 'TrigGrid')
    T.assertEqual(select(3, W.getTriggerGrid(w, trig)), 1)
    Shape.reset()
  end)
  for k, v in pairs(previous) do Event[k] = v end
  if not ok then error(err, 0) end
end)

T.test('grid serialization and Shape grid registry snapshot', function()
  Shape.reset(); Shape.predefineGrid('Saved', 2, 2, { true, false, false, true })
  local shapeBuf = Shape.serialize()
  local cellsBefore = Shape.getPredefinedGridCells('Saved')
  Shape.reset()
  T.assertError(function() Shape.getPredefinedGridCells('Saved') end, 'predefGrid')
  Shape.deserialize(shapeBuf)
  local restored = Shape.getPredefinedGridCells('Saved')
  T.assertEqual(#restored, 4); T.assertTrue(restored[1]); T.assertFalse(restored[2]); T.assertTrue(restored[4])
  local dimsR, dimsC = Shape.getPredefinedGridDimensions('Saved'); T.assertEqual(dimsR, 2); T.assertEqual(dimsC, 2)
  local w = world()
  local b = W.createDynamicBody(w); W.setBodyPosition(w, b, 2, 3)
  local c = W.createCollider(w); W.setColliderShapePredefinedGrid(w, c, 4, 2, 'Saved'); W.setColliderBody(w, c, b)
  local tb = W.createStaticBody(w); local tr = W.createTrigger(w); W.setTriggerBody(w, tr, tb)
  W.setTriggerShapeGrid(w, tr, 2, 2, 2, 2, { false, true, true, false })
  local buf = W.serialize(w)
  local w2 = world()
  W.deserialize(w2, buf)
  T.assertEqual(W.getColliderShape(w2, c), S.Grid)
  local gw, gh, rows, cols, cells = W.getColliderGrid(w2, c)
  near(gw, 4); near(gh, 2); T.assertEqual(rows, 2); T.assertEqual(cols, 2); T.assertTrue(cells[4]); T.assertFalse(cells[2])
  local tw, th, trr, tcc, tcells = W.getTriggerGrid(w2, tr)
  T.assertTrue(tcells[2]); T.assertFalse(tcells[1])
  local bad = buf:gsub('cells={true,false,false,true}', 'cells={true,false,false,42}')
  if bad ~= buf then
    local ok = pcall(W.deserialize, w2, bad)
    T.assertFalse(ok, 'invalid grid snapshot rejected')
    T.assertEqual(W.getColliderShape(w2, c), S.Grid, 'failed grid restore keeps world intact')
  end
  Shape.reset()
end)

T.test('OO collider and trigger expose Grid helpers', function()
  local OO = TLP2D
  Shape.reset(); Shape.predefineGrid('OO', 1, 2, { true, false })
  local wo = OO.WorldObject.new(); wo:setFixedStep(nil)
  local body = wo:newStaticBody()
  local col = body:createCollider()
  col:setShapeGrid(2, 1, 1, 2, { false, true })
  T.assertEqual(col:getShape(), S.Grid)
  local gw, gh, rows, cols, cells = col:getGrid()
  near(gw, 2); near(gh, 1); T.assertEqual(rows, 1); T.assertEqual(cols, 2); T.assertTrue(cells[2])
  col:setShapePredefinedGrid(4, 2, 'OO')
  local _, _, rr, cc, pc = col:getGrid(); T.assertEqual(rr, 1); T.assertEqual(cc, 2); T.assertTrue(pc[1])
  local trig = wo:newTrigger(body)
  trig:setShapeGrid(2, 2, 2, 2, { true, false, false, true })
  T.assertEqual(trig:getShape(), S.Grid)
  local _, _, tr, tc, tcells = trig:getGrid(); T.assertEqual(tr, 2); T.assertEqual(tc, 2); T.assertTrue(tcells[4])
  trig:setShapePredefinedGrid(2, 1, 'OO')
  T.assertEqual(select(3, trig:getGrid()), 1)
  wo:delete(); Shape.reset()
end)

T.test('Line versus polygon corner is stable and does not push sideways oddly', function()
  local rect = { { -2, -2 }, { 2, -2 }, { 2, 2 }, { -2, 2 } }
  local d, nx, ny = TLP2D.Collision.intersectLineWithPolygon(0.5, 0.5, 2.5, 2.5, rect)
  T.assertTrue(d ~= nil, 'line crossing box corner collides')
  near(d, 1.5, 1e-6)
  T.assertTrue((math_abs(nx) + math_abs(ny)) > 0.999, 'normal is a polygon face normal')
  T.assertNil(TLP2D.Collision.intersectLineWithPolygon(-2, 0.5, 0.5, 2, { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } }),
    'segment passing outside a corner does not falsely collide')
  local w = world(0)
  local boxBody = W.createStaticBody(w); W.setBodyPosition(w, boxBody, 0, 0)
  attach(w, boxBody, 'rect', { 4, 4 })
  local lineBody = W.createDynamicBody(w); W.setBodyPosition(w, lineBody, 1.5, 1.5)
  local lc = attach(w, lineBody, 'line', { -1, -1, 1, 1 })
  W.step(w, DT)
  local x, y = W.getBodyPosition(w, lineBody)
  local shiftedX, shiftedY = math_abs(x - 1.5), math_abs(y - 1.5)
  T.assertTrue(math_max(shiftedX, shiftedY) > 0.45 and math_max(shiftedX, shiftedY) < 1.6,
    'line exits box along one face normal once: ' .. tostring(x) .. ',' .. tostring(y))
  T.assertTrue(math_min(shiftedX, shiftedY) < 1e-3, 'no simultaneous sideways corner push')
  local vx, vy = W.getBodyVelocity(w, lineBody)
  T.assertTrue(vx * vx + vy * vy < 1e-6, 'resting line gets no spurious velocity')
  local contacts = W.getContacts(w)
  local found = false
  for i = 1, #contacts do
    local ct = contacts[i]
    if (ct.colliderID1 == lc or ct.colliderID2 == lc) then
      found = true
      T.assertEqual(ct.pointCount, 1, 'boundary point is not emitted with full penetration')
      T.assertTrue(ct.points[1].depth > 1.4, 'interior point keeps the real depth')
    end
  end
  T.assertTrue(found, 'corner contact exists before the next step')
  local rot1 = W.getBodyRotation(w, lineBody)
  for _ = 1, 10 do W.step(w, DT) end
  local x2, y2 = W.getBodyPosition(w, lineBody)
  local rot2 = W.getBodyRotation(w, lineBody)
  T.assertTrue(math_abs(x2 - x) < 0.01 and math_abs(y2 - y) < 0.01, 'line corner stays stable without drift')
  T.assertTrue(math_abs(rot2 - rot1) < 0.01, 'line corner does not jitter rotation')
  local vx2, vy2 = W.getBodyVelocity(w, lineBody)
  T.assertTrue(vx2 * vx2 + vy2 * vy2 < 1e-6, 'line corner stays at rest')
  T.assertEqual(#W.getContacts(w), 1, 'settled corner contact is retained for warm starting')
  local cAfter = W.getContacts(w)[1]
  T.assertTrue(cAfter.depth < 0.01, 'settled contact depth is within slop')
  -- horizontal line resting on box top under gravity
  local w2 = world(-9.81)
  local floor = W.createStaticBody(w2); W.setBodyPosition(w2, floor, 0, 0)
  attach(w2, floor, 'rect', { 4, 4 })
  local resting = W.createDynamicBody(w2); W.setBodyPosition(w2, resting, 0, 2.2)
  attach(w2, resting, 'line', { -1, 0, 1, 0 })
  for _ = 1, 180 do W.step(w2, DT) end
  local rx, ry = W.getBodyPosition(w2, resting)
  T.assertTrue(ry > 1.98 and ry < 2.05, 'line rests on polygon top: ' .. tostring(ry))
  T.assertTrue(math_abs(rx) < 0.05, 'line does not drift sideways while resting')
end)

return true
