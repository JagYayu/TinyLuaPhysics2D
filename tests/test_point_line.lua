-- Point and Line zero-area shapes, wake, trigger, serialization and OO (v0.11.3).
local T = ...
local W = TLP2D.World
local M = TLP2D.Material
local S = TLP2D.Shape.Type
local Event = TLP2D.Event
local FC = M.FrictionCombine
local DT = 1 / 60
local INVALID = 0 / 0
local function near(a, b, tol, msg) T.assertNear(a, b, tol or 1e-6, msg) end
local function freshMaterial()
  M.reset(false)
  M.register('PLMat', 1, 0, 0, 0, FC.Average, 0, 0)
end
local function addCollider(w, body, kind, data, lx, ly, lr)
  local c = W.createCollider(w)
  if kind == 'point' then W.setColliderShapePoint(w, c)
  elseif kind == 'line' then W.setColliderShapeLine(w, c, data[1], data[2], data[3], data[4])
  elseif kind == 'circle' then W.setColliderShapeCircle(w, c, data)
  elseif kind == 'rect' then W.setColliderShapeRectangle(w, c, data[1], data[2])
  end
  W.setColliderMaterial(w, c, 'PLMat')
  W.setColliderBody(w, c, body, lx or 0, ly or 0, lr or 0)
  return c
end
local function world()
  freshMaterial()
  local w = W.create()
  W.setFixedStep(w, nil)
  W.setSubSteps(w, 1)
  W.setGravity(w, 0, 0)
  W.setVelocityIterations(w, 8)
  W.setPositionIterations(w, 4)
  return w
end

T.suite('Point and Line shapes')
T.test('type enum values and validation', function()
  T.assertEqual(S.Point, 4); T.assertEqual(S.Line, 5)
  local w = world()
  local b = W.createStaticBody(w)
  local c = W.createCollider(w); W.setColliderBody(w, c, b)
  W.setColliderShapePoint(w, c)
  T.assertEqual(W.getColliderShape(w, c), S.Point)
  T.assertEqual(W.getColliderShapeData(w, c), 0)
  local px, py = W.getColliderPoint(w, c); near(px, 0); near(py, 0)
  local trig = W.createTrigger(w); W.setTriggerBody(w, trig, b)
  W.setTriggerShapePoint(w, trig)
  T.assertEqual(W.getTriggerShape(w, trig), S.Point)
  T.assertEqual(W.getTriggerShapeData(w, trig), 0)
  local tx, ty = W.getTriggerPoint(w, trig); near(tx, 0); near(ty, 0)
  T.assertError(function() W.setColliderShapeLine(w, c, 0, 0, 0, 0) end, 'nonzero')
  T.assertError(function() W.setColliderShapeLine(w, c, INVALID, 0, 1, 0) end, 'x1')
  T.assertError(function() W.setColliderShapeLine(w, c, 0, 0, math.huge, 0) end, 'x2')
  T.assertError(function() W.setTriggerShapeLine(w, trig, 0, 0, 0, 0) end, 'nonzero')
  T.assertError(function() W.setTriggerShape(w, trig, S.Line, { 0, 0, 0, 0 }) end, 'shapeData')
  T.assertError(function() W.setColliderShape(w, c, S.Line, { 0, 0, 'x', 1 }) end, 'shapeData')
  T.assertError(function() W.setColliderShape(w, c, 99, 1) end, 'shape')
  W.setColliderShapeLine(w, c, 1, 2, 3, 4)
  T.assertEqual(W.getColliderShape(w, c), S.Line)
  local d = W.getColliderShapeData(w, c)
  T.assertEqual(#d, 4); near(d[1], 1); near(d[2], 2); near(d[3], 3); near(d[4], 4)
  d[1] = 99
  local d2 = W.getColliderShapeData(w, c); near(d2[1], 1, 1e-12, 'shape data getter returns a copy')
  local e = W.getColliderShapeData(w, c)
  T.assertNil(W.getColliderPoint(w, c), 'line has no point getter value')
  local ex1, ey1, ex2, ey2 = W.getColliderLineEndpoints(w, c)
  near(ex1, 1); near(ey1, 2); near(ex2, 3); near(ey2, 4)
  W.setTriggerShape(w, trig, S.Line, { 0, 0, 2, 0 })
  local trigD = W.getTriggerShapeData(w, trig); T.assertEqual(#trigD, 4)
  T.assertError(function() W.setTriggerShape(w, trig, S.Point, 1) end, 'shapeData')
end)

T.test('transforms, AABB and mass conventions', function()
  local w = world()
  local b = W.createDynamicBody(w)
  local c = addCollider(w, b, 'point', nil, 2, 0)
  local m, inv = W.getBodyMass(w, b); near(m, 1, 1e-9, 'point mass = density'); near(inv, 1)
  local im, iinv = W.getBodyAngularMass(w, b); near(im, 4, 1e-9, 'point inertia about origin = m*offset^2')
  W.setBodyPosition(w, b, 10, 5)
  T.assertEqual(select(1, W.getBodyPosition(w, b)), 10)
  local px, py = W.getColliderPoint(w, c); near(px, 12); near(py, 5)
  local x1, y1, x2, y2 = W.getColliderAABB(w, c)
  near(x1, 12); near(y1, 5); near(x2, 12); near(y2, 5)
  W.setBodyPosition(w, b, 0, 0)
  W.setBodyRotation(w, b, math.pi / 2)
  near(px, 12); local qx, qy = W.getColliderPoint(w, c); near(qx, 0, 1e-9); near(qy, 2, 1e-9)
  W.setBodyRotation(w, b, 0)
  W.setColliderLocalPosition(w, c, 0, 0)
  W.setColliderShapeLine(w, c, -1, 0, 1, 0)
  m = W.getBodyMass(w, b); near(m, 2, 1e-9, 'line mass = density*length')
  im = W.getBodyAngularMass(w, b); near(im, 2 / 3, 1e-9, 'line inertia about midpoint')
  W.setColliderLocalPosition(w, c, 1, 0)
  m = W.getBodyMass(w, b); im = W.getBodyAngularMass(w, b)
  near(im, 2 * (4 / 12 + 1), 1e-9, 'line inertia includes center offset')
  W.setBodyRotation(w, b, math.pi / 2)
  local lx1, ly1, lx2, ly2 = W.getColliderLineEndpoints(w, c)
  near(lx1, 0, 1e-9); near(ly1, 0, 1e-9); near(lx2, 0, 1e-9); near(ly2, 2, 1e-9)
  near(select(1, W.getColliderAABB(w, c)), 0, 1e-9); near(select(3, W.getColliderAABB(w, c)), 0, 1e-9, 'rotated line zero-width AABB')
  local v = W.getColliderVertices(w, c); T.assertEqual(#v, 2)
  local rid, ri = W.getBodyMass(w, b); T.assertTrue(rid > 0)
end)

T.test('point collisions strict inside and normals', function()
  local d, nx, ny = TLP2D.Collision.intersectPointWithCircle(0, 0, 1, 0, 1)
  T.assertNil(d, 'point on circle boundary is not colliding')
  d, nx, ny = TLP2D.Collision.intersectPointWithCircle(0, 0, 0.5, 0, 1)
  near(d, 0.5); near(nx, 1, 1e-9); near(ny, 0, 1e-9)
  d, nx, ny = TLP2D.Collision.intersectPointWithCircle(0, 0, 2, 0, 1)
  T.assertNil(d, 'point outside circle')
  local rect = { {-1,-1},{1,-1},{1,1},{-1,1} }
  d, nx, ny = TLP2D.Collision.intersectPointWithPolygon(0, 0, rect)
  near(d, 1); near(nx, 0, 1e-9); near(ny, 1, 1e-9, 'normal points from point toward polygon interior')
  T.assertNil(TLP2D.Collision.intersectPointWithPolygon(1, 0, rect), 'point on polygon boundary')
  T.assertNil(TLP2D.Collision.intersectPointWithPolygon(2, 0, rect))
  -- point at circle center fallback
  d, nx, ny = TLP2D.Collision.intersectPointWithCircle(0, 0, 0, 0, 1)
  near(d, 1); near(nx, 0); near(ny, -1)
end)

T.test('line collisions: circle, polygon clipping, touching', function()
  local d, nx, ny = TLP2D.Collision.intersectLineWithCircle(-1, 0, 1, 0, 0, 0.5, 1)
  near(d, 0.5); near(nx, 0, 1e-9); near(ny, 1, 1e-9)
  T.assertNil(TLP2D.Collision.intersectLineWithCircle(-1, 0, 1, 0, 0, 1, 1), 'line-circle touching is not a hit')
  T.assertNil(TLP2D.Collision.intersectLineWithCircle(-1, 0, 1, 0, 2.5, 0, 1))
  local rect = { {-1,-1},{1,-1},{1,1},{-1,1} }
  d, nx, ny = TLP2D.Collision.intersectLineWithPolygon(-2, 0, 2, 0, rect)
  near(d, 1); near(nx, 0, 1e-9); near(ny, 1, 1e-9)
  local d2, nx2, ny2 = TLP2D.Collision.intersectLineWithPolygon(-0.5, 0.8, 0.5, 0.8, rect)
  near(d2, 0.2); near(nx2, 0); near(ny2, -1)
  T.assertNil(TLP2D.Collision.intersectLineWithPolygon(-2, 1, 2, 1, rect), 'line along polygon boundary is not a hit')
  T.assertNil(TLP2D.Collision.intersectLineWithPolygon(-2, 2, 2, 2, rect))
  T.assertNil(TLP2D.Collision.intersectLineWithPolygon(-2, -2, -2, 2, rect))
  T.assertNil(TLP2D.Collision.intersectLineWithPolygon(-2, 0, -1, 0, rect), 'endpoint only touching is not a hit')
  local w = world()
  local b = W.createDynamicBody(w); W.setBodyPosition(w, b, 0, 0)
  local cLine = addCollider(w, b, 'line', {-2, 0, 2, 0})
  local sb = W.createStaticBody(w)
  local sc = addCollider(w, sb, 'rect', {2, 2})
  W.step(w, 1e-4)
  local contacts = W.getContacts(w)
  local found = false
  for i = 1, #contacts do local ct = contacts[i]
    if (ct.colliderID1 == cLine and ct.colliderID2 == sc) or (ct.colliderID1 == sc and ct.colliderID2 == cLine) then
      found = true
      T.assertEqual(ct.pointCount, 2, 'line clipped against rectangle yields 2 contacts')
      if ct.colliderID1 == cLine then near(ct.normalX, 0, 1e-5); near(ct.normalY, 1, 1e-5)
      else near(ct.normalX, 0, 1e-5); near(ct.normalY, -1, 1e-5) end
      T.assertTrue(ct.points[1].featureID > 0 and ct.points[2].featureID > 0)
    end
  end
  T.assertTrue(found, 'line vs rectangle contact exists')
end)

T.test('zero-area pairs never collide or generate contacts', function()
  local w = world()
  local a = W.createDynamicBody(w); W.setBodyPosition(w, a, 0, 0)
  local ca = addCollider(w, a, 'point')
  local b = W.createDynamicBody(w); W.setBodyPosition(w, b, 0, 0)
  local cb = addCollider(w, b, 'line', {-1, 0, 1, 0})
  local c = W.createDynamicBody(w); W.setBodyPosition(w, c, 0, 0)
  local cc = addCollider(w, c, 'line', {0, -1, 0, 1})
  local d = W.createDynamicBody(w); W.setBodyPosition(w, d, 0, 0)
  local cd = addCollider(w, d, 'point')
  W.step(w, DT)
  T.assertEqual(#W.getContacts(w), 0, 'point-point, point-line and line-line produce no contacts')
end)

T.test('dynamic point and line interact with circles and polygons', function()
  local w = world()
  W.setGravity(w, 0, -9.81)
  local floor = W.createStaticBody(w); W.setBodyPosition(w, floor, 0, 0)
  local line = addCollider(w, floor, 'line', {-5, 0, 5, 0})
  local ball = W.createDynamicBody(w); W.setBodyPosition(w, ball, 0, 3)
  addCollider(w, ball, 'circle', 0.5)
  for i = 1, 180 do W.step(w, DT) end
  local _, by = W.getBodyPosition(w, ball)
  T.assertTrue(by > 0.45, 'circle rests above a zero-width line: y=' .. tostring(by))
  T.assertTrue(by < 0.65, 'circle does not tunnel through line: y=' .. tostring(by))
  T.assertTrue(#W.getContacts(w) >= 1, 'circle-line contact is active')
  -- point falling onto a static circle
  local w2 = world(); W.setGravity(w2, 0, -9.81)
  local s = W.createStaticBody(w2); W.setBodyPosition(w2, s, 0, 0)
  addCollider(w2, s, 'circle', 1)
  local p = W.createDynamicBody(w2); W.setBodyPosition(w2, p, 0, 4)
  addCollider(w2, p, 'point')
  for i = 1, 240 do W.step(w2, DT) end
  local _, py = W.getBodyPosition(w2, p)
  T.assertTrue(py > 0.95 and py < 1.15, 'point rests on circle surface: y=' .. tostring(py))
  local m, invm = W.getBodyMass(w2, p); near(m, 1); near(invm, 1)
  local inert, invInert = W.getBodyAngularMass(w2, p); near(inert, 0, 1e-12, 'point at origin has zero inertia'); near(invInert, 0, 1e-12)
end)

T.test('triggers report point/line overlap events strictly', function()
  freshMaterial()
  local previous = {}
  for k,v in pairs(Event) do previous[k] = v end
  local events = {}
  Event.triggerBegin = function(...) events[#events+1] = {kind='begin', args={...}} end
  Event.triggerEnd = function(...) events[#events+1] = {kind='end', args={...}} end
  local ok, err = pcall(function()
    local w = world()
    local tb = W.createStaticBody(w)
    local trig = W.createTrigger(w); W.setTriggerBody(w, trig, tb)
    W.setTriggerShapeLine(w, trig, -1, 0, 1, 0)
    local cb = W.createStaticBody(w); W.setBodyPosition(w, cb, 0, 0.4)
    local cc = addCollider(w, cb, 'circle', 0.5)
    W.step(w, DT)
    T.assertTrue(#events >= 1 and events[1].kind == 'begin', 'line trigger begins on overlapping circle')
    -- same setup but circle just touching (distance 1.0 > radius 0.5)
    local ev0 = #events
    W.setBodyPosition(w, cb, 0, 2)
    W.step(w, DT)
    local sawEnd = false
    for i = ev0 + 1, #events do if events[i].kind == 'end' then sawEnd = true end end
    T.assertTrue(sawEnd, 'line trigger ends after separation')
    -- point trigger vs circle
    local trig2 = W.createTrigger(w); W.setTriggerBody(w, trig2, tb)
    W.setTriggerShapePoint(w, trig2)
    W.setBodyPosition(w, cb, 0, 0)
    local before = #events
    W.step(w, DT)
    local began = false
    for i = before + 1, #events do if events[i].kind == 'begin' then began = true end end
    T.assertTrue(began, 'point trigger begins inside circle')
  end)
  for k,v in pairs(previous) do Event[k] = v end
  if not ok then error(err, 0) end
end)

T.test('serialization round trip for point and line colliders and triggers', function()
  local w = world()
  local b = W.createDynamicBody(w); W.setBodyPosition(w, b, 3, 4); W.setBodyRotation(w, b, 0.5)
  local cp = addCollider(w, b, 'point', nil, 1, 0.5)
  local cl = addCollider(w, b, 'line', {0, 0, 2, 1}, -1, 2, 0.25)
  local tb = W.createStaticBody(w)
  local tr = W.createTrigger(w); W.setTriggerBody(w, tr, tb, 1, 1, 0)
  W.setTriggerShapeLine(w, tr, 0, 0, 3, 2)
  local buf = W.serialize(w)
  local w2 = W.create(); W.setFixedStep(w2, nil)
  W.deserialize(w2, buf)
  T.assertEqual(W.getColliderShape(w2, cp), S.Point)
  T.assertEqual(W.getColliderShapeData(w2, cp), 0)
  T.assertEqual(W.getColliderShape(w2, cl), S.Line)
  local d = W.getColliderShapeData(w2, cl); near(d[1], 0); near(d[2], 0); near(d[3], 2); near(d[4], 1)
  T.assertEqual(W.getTriggerShape(w2, tr), S.Line)
  local td = W.getTriggerShapeData(w2, tr); near(td[3], 3); near(td[4], 2)
  local px, py = W.getColliderPoint(w2, cp)
  local ax, ay = W.getBodyPosition(w2, b)
  T.assertNear(select(1, W.getColliderAABB(w2, cp)), px)
  local m1 = W.getBodyMass(w2, b); T.assertTrue(m1 > 0)
  local x1 = W.getColliderLineEndpoints(w2, cl)
  T.assertNear(x1, select(1, W.getColliderLineEndpoints(w, cl)))
  -- invalid serialized line data rejects atomically
  local bad = buf:gsub('"shape":5,"shapeData":%[0,0,2,1%]', '"shape":5,"shapeData":[0,0,0,0]')
  if bad ~= buf then
    local ok = pcall(W.deserialize, w2, bad)
    T.assertFalse(ok, 'zero-length line snapshot rejected')
    T.assertEqual(W.getColliderShape(w2, cl), S.Line, 'failed restore leaves world intact')
  end
end)

T.test('OO and script facade expose point/line helpers', function()
  T.assertTrue(TLP2D.Object)
  local OO = TLP2D
  local wo = OO.WorldObject.new(); wo:setFixedStep(nil)
  local body = wo:newStaticBody()
  local col = body:createCollider()
  col:setShapePoint()
  T.assertEqual(col:getShape(), S.Point)
  local x, y = col:getPoint(); T.assertNear(x, 0); T.assertNear(y, 0)
  col:setShapeLine(0, 0, 2, 0)
  T.assertEqual(col:getShape(), S.Line)
  local a, b, c, d = col:getLineEndpoints()
  T.assertNear(a, 0); T.assertNear(c, 2)
  local trig = wo:newTrigger(body); trig:setShapePoint()
  T.assertEqual(trig:getShape(), S.Point)
  trig:setShapeLine(1, 2, 3, 4)
  local t1, t2, t3, t4 = trig:getLineEndpoints()
  T.assertNear(t1, 1); T.assertNear(t2, 2); T.assertNear(t3, 3); T.assertNear(t4, 4)
  T.assertError(function() col:setShapeLine(0, 0, 0, 0) end, 'nonzero')
end)

T.test('fast CCD and boundary remain safe for zero-area shapes', function()
  local w = world(); W.setGravity(w, 0, -9.81)
  local floor = W.createStaticBody(w); W.setBodyPosition(w, floor, 0, -0.5)
  addCollider(w, floor, 'rect', {10, 1})
  local p = W.createDynamicBody(w); W.setBodyPosition(w, p, 0, 2); addCollider(w, p, 'point')
  W.setBodyCCD(w, p, true)
  for i = 1, 180 do W.step(w, DT) end
  local _, py = W.getBodyPosition(w, p); T.assertTrue(py > -0.05 and py < 0.25, 'point with CCD settles on rectangle: ' .. tostring(py))
  W.setBoundary(w, -2, 0, 2, 100)
  local p2 = W.createDynamicBody(w); W.setBodyPosition(w, p2, 5, 1); W.setBodyVelocity(w, p2, 2, 0)
  addCollider(w, p2, 'point')
  for i = 1, 30 do W.step(w, DT) end
  local px2 = W.getBodyPosition(w, p2); T.assertTrue(px2 <= 2.05, 'point boundary clamp: ' .. tostring(px2))
end)
