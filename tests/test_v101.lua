-- v1.0.1: reusable contact snapshots and grid/non-grid contact record reuse.
local T = ...
local W = TLP2D.World
local M = TLP2D.Material
local FC = M.FrictionCombine
local DT = 1 / 60

local function setup()
  M.reset(false)
  M.register("V101Mat", 1, 0, 0.4, 0.3, FC.Average, 0, 0)
  local w = W.create()
  W.setFixedStep(w, nil)
  W.setSubSteps(w, 1)
  W.setGravity(w, 0, -9.81)
  W.setVelocityIterations(w, 8)
  W.setPositionIterations(w, 4)
  return w
end

local function addBody(w, bodyType, x, y)
  local b
  if bodyType == TLP2D.Body.Type.Static then
    b = W.createStaticBody(w)
  elseif bodyType == TLP2D.Body.Type.Kinematic then
    b = W.createKinematicBody(w)
  else
    b = W.createDynamicBody(w)
  end
  W.setBodyPosition(w, b, x, y)
  return b
end

local function addBox(w, bodyType, x, y, bw, bh)
  local b = addBody(w, bodyType, x, y)
  local c = W.createCollider(w)
  W.setColliderShapeRectangle(w, c, bw, bh)
  W.setColliderMaterial(w, c, "V101Mat")
  W.setColliderBody(w, c, b)
  return b, c
end

T.suite("v1.0.1 contact snapshots and grid contact reuse")

T.test("getContactsInto reuses tables, matches fresh snapshots and trims stale entries", function()
  local w = setup()
  addBox(w, TLP2D.Body.Type.Static, 0, 0, 20, 2)
  local box, collider = addBox(w, TLP2D.Body.Type.Dynamic, 0, 3, 2, 2)
  for _ = 1, 180 do W.step(w, DT) end
  T.assertTrue(W.getContactCount(w) >= 1, "expected a resting contact")

  local scratch = {}
  local first = W.getContactsInto(w, scratch)
  T.assertEqual(first, scratch, "returns the destination table")
  T.assertEqual(#first, W.getContactCount(w), "entry count matches active contacts")
  local entry = first[1]
  local pointTable = entry.points[1]
  T.assertTrue(type(pointTable) == "table", "point snapshot exists")

  for i = 1, 60 do W.step(w, DT) end
  local second = W.getContactsInto(w, scratch)
  T.assertEqual(second, scratch, "destination identity preserved")
  T.assertEqual(second[1], entry, "entry table reused")
  T.assertEqual(second[1].points, entry.points, "points container reused")
  T.assertEqual(second[1].points[1], pointTable, "point table reused")

  local fresh = W.getContacts(w)
  T.assertEqual(#second, #fresh, "same count as fresh snapshot")
  for i = 1, #fresh do
    local a, b = second[i], fresh[i]
    for _, key in ipairs({ "colliderID1", "colliderID2", "bodyID1", "bodyID2", "normalX", "normalY", "depth", "pointCount", "solve" }) do
      T.assertEqual(a[key], b[key], "contact field " .. key)
    end
    T.assertEqual(#a.points, #b.points, "point count")
    for p = 1, #b.points do
      for _, key in ipairs({ "x", "y", "depth", "featureID", "gridCellA", "gridCellB", "gridLocal", "normalImpulse", "tangentImpulse" }) do
        T.assertEqual(a.points[p][key], b.points[p][key], "point field " .. key)
      end
    end
  end

  -- Move the box far away so the contact disappears and stale entries are trimmed.
  W.setBodyPosition(w, box, 100, 100)
  W.setBodyVelocity(w, box, 0, 0)
  for _ = 1, 5 do W.step(w, DT) end
  local empty = W.getContactsInto(w, scratch)
  T.assertEqual(empty, scratch, "destination identity preserved after trim")
  T.assertEqual(#empty, 0, "stale entries removed")
  T.assertEqual(#scratch, 0, "scratch length trimmed")
  W.destroy(w)
end)

T.test("getContactsInto validates destination and handles shrinking point lists", function()
  local w = setup()
  addBox(w, TLP2D.Body.Type.Static, 0, 0, 20, 2)
  addBox(w, TLP2D.Body.Type.Dynamic, 0, 3, 2, 2)
  for _ = 1, 120 do W.step(w, DT) end
  local ok, err = pcall(W.getContactsInto, w, "not a table")
  T.assertFalse(ok, "non-table destination rejected")
  T.assertTrue(tostring(err):find("out", 1, true) ~= nil, "error names out")
  local ok2 = pcall(W.getContactsInto, w, nil)
  T.assertFalse(ok2, "nil destination rejected")

  local scratch = {}
  -- Seed the scratch entry with extra stale points to verify they are trimmed.
  W.getContactsInto(w, scratch)
  while #scratch[1].points < 6 do
    local index = #scratch[1].points + 1
    scratch[1].points[index] = { x = index }
  end
  W.getContactsInto(w, scratch)
  T.assertEqual(#scratch[1].points, scratch[1].pointCount, "extra point snapshots trimmed")
  W.destroy(w)
end)

T.test("grid contact fields are cleared when the shape switches to rectangle", function()
  local w = setup()
  addBox(w, TLP2D.Body.Type.Static, 0, 0, 20, 2)
  local box = addBody(w, TLP2D.Body.Type.Dynamic, 0, 3)
  local collider = W.createCollider(w)
  W.setColliderShapeGrid(w, collider, 2, 2, 1, 1, { true })
  W.setColliderMaterial(w, collider, "V101Mat")
  W.setColliderBody(w, collider, box)
  for _ = 1, 160 do W.step(w, DT) end
  local contacts = W.getContacts(w)
  T.assertEqual(#contacts, 1, "grid floor contact exists")
  local hadGridFields = false
  for p = 1, #contacts[1].points do
    if contacts[1].points[p].gridCellA ~= 0 or contacts[1].points[p].gridCellB ~= 0 then hadGridFields = true end
  end
  T.assertTrue(hadGridFields, "grid tuple fields populated")

  W.setColliderShapeRectangle(w, collider, 2, 2)
  for _ = 1, 120 do W.step(w, DT) end
  local converted = W.getContacts(w)
  T.assertEqual(#converted, 1, "rectangle floor contact exists after switch")
  T.assertTrue(#converted[1].points >= 1, "points exist after switch")
  for p = 1, #converted[1].points do
    local point = converted[1].points[p]
    T.assertEqual(point.gridCellA, 0, "gridCellA cleared")
    T.assertEqual(point.gridCellB, 0, "gridCellB cleared")
    T.assertEqual(point.gridLocal, 0, "gridLocal cleared")
  end
  W.destroy(w)
end)
