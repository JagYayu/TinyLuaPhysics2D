-- v1.0.0 audit regressions: hybrid raycasts, castRayHits, grid feature tuples, atomic shapes, OO wrappers and CCD validation.

local T = ...

local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local Layer = TLP2D.Layer
local Serializer = TLP2D.Serializer
local Flags = Serializer.WorldFlags

local function resetMaterials()
	M.reset(false)
	M.register('AuditStone', 1, 0, 0.5, 0.4, M.FrictionCombine.Average, 0, 0)
	Layer.reset()
end

local function addCircle(w, x, y, r, dynamic)
	local b = dynamic and W.createDynamicBody(w) or W.createStaticBody(w)
	local c = W.createCollider(w)
	W.setColliderShapeCircle(w, c, r)
	W.setColliderMaterial(w, c, 'AuditStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, x, y)
	return b, c
end

local function addRect(w, x, y, width, height, dynamic)
	local b = dynamic and W.createDynamicBody(w) or W.createStaticBody(w)
	local c = W.createCollider(w)
	W.setColliderShapeRectangle(w, c, width, height)
	W.setColliderMaterial(w, c, 'AuditStone')
	W.setColliderBody(w, c, b)
	W.setBodyPosition(w, b, x, y)
	return b, c
end

T.suite('v1.0.0 raycast regressions')

T.test('hybrid raycasts find static colliders while dynamic bodies sit in the ray AABB', function()
	resetMaterials()
	local w = W.create()
	local staticBody, staticCollider = addRect(w, 0, 0, 10, 1)
	local dynamicBody = addCircle(w, 3, 3, 0.4, true)
	W.setSleepingEnabled(w, false)
	for _, mode in ipairs({ 'tree', 'hash', 'hybrid' }) do
		W.setBroadphase(w, mode)
		W.step(w, 1 / 60)
		T.assertTrue(W.testRay(w, 0, 5, 0, -1), mode .. ': testRay hits static floor despite dynamic collider in AABB')
		local hit, hitDist, fraction, hx, hy, nx, ny, kind, id = W.castRayClosest(w, 0, 5, 0, -1)
		T.assertTrue(hit, mode .. ': castRayClosest finds a hit')
		T.assertEqual(kind, 'collider')
		T.assertEqual(id, staticCollider)
		T.assertNear(hitDist, 4.5, 1e-6)
		T.assertEqual(fraction, 0, 'infinite ray fraction is 0')
		T.assertNear(hx, 0, 1e-9); T.assertNear(hy, 0.5, 1e-9)
		T.assertNear(nx, 0, 1e-9); T.assertNear(ny, 1, 1e-9)
		local ids = W.castRay(w, 0, 5, 0, -1, 10)
		local found = false
		for i = 1, #ids do
			if ids[i] == staticCollider then found = true end
		end
		T.assertTrue(found, mode .. ': castRay includes static collider')
	end
	T.assertTrue(dynamicBody ~= 0)
	W.destroy(w)
end)

T.test('castRayHits returns ordered detail tables and appends without clearing', function()
	resetMaterials()
	local w = W.create()
	local nearBody, nearC = addRect(w, 2, 0, 1, 4)
	local farBody, farC = addCircle(w, 6, 0, 1)
	local tb = W.createStaticBody(w)
	local trigger = W.createTrigger(w)
	W.setTriggerBody(w, trigger, tb, 0, 0, 0)
	W.setTriggerShapeCircle(w, trigger, 0.5)
	W.setBodyPosition(w, tb, 4, 0)
	local results = { { marker = 'keep' } }
	local returned = W.castRayHits(w, 0, 0, 1, 0, 20, -1, true, true, results)
	T.assertTrue(returned == results)
	T.assertEqual(#results, 4)
	T.assertEqual(results[1].marker, 'keep')
	T.assertEqual(results[2].id, nearC)
	T.assertEqual(results[2].kind, 'collider')
	T.assertNear(results[2].distance, 1.5, 1e-6)
	T.assertNear(results[2].fraction, 1.5 / 20, 1e-6)
	T.assertNear(results[2].x, 1.5, 1e-6); T.assertNear(results[2].y, 0, 1e-6)
	T.assertNear(results[2].nx, -1, 1e-9); T.assertNear(results[2].ny, 0, 1e-9)
	T.assertEqual(results[3].kind, 'trigger')
	T.assertEqual(results[3].id, trigger)
	T.assertNear(results[3].distance, 3.5, 1e-6)
	T.assertEqual(results[4].id, farC)
	T.assertNear(results[4].distance, 5, 1e-6)
	local none = {}
	W.castRayHits(w, 0, 10, 1, 0, 2, -1, true, true, none)
	T.assertEqual(#none, 0)
	T.assertError(function() W.castRayHits(w, 0, 0, 1, 0, 20, -1, true, true, 5) end, 'results')
	W.destroy(w)
end)

T.test('OO castRayHits wraps World results identically', function()
	resetMaterials()
	local wo = TLP2D.WorldObject.new()
	local c = wo:newCollider()
	c:setShapeCircle(1)
	c:setMaterial('AuditStone')
	local body = wo:newStaticBody()
	body:setPosition(5, 0)
	c:setBody(body)
	local hits = {}
	local returned = wo:castRayHits(0, 0, 1, 0, 20, -1, true, false, hits)
	T.assertTrue(returned == hits and #hits == 1)
	T.assertEqual(hits[1].id, c:getID())
	T.assertNear(hits[1].distance, 4, 1e-6)
	T.assertNear(hits[1].fraction, 0.2, 1e-6)
	wo:delete()
end)

T.suite('v1.0.0 grid feature identity and shape atomicity')

T.test('grid-grid contacts carry cell-pair feature tuples', function()
	resetMaterials()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	local b1, c1 = nil, nil
	local function gridBody(bx, by, cells, dynamic)
		local b = dynamic and W.createDynamicBody(w) or W.createStaticBody(w)
		local c = W.createCollider(w)
		W.setColliderShapeGrid(w, c, 4, 4, 2, 2, cells)
		W.setColliderMaterial(w, c, 'AuditStone')
		W.setColliderBody(w, c, b)
		W.setBodyPosition(w, b, bx, by)
		return b, c
	end
	b1, c1 = gridBody(0, 0, { true, true, true, true })
	local b2, c2 = gridBody(1.5, 1.5, { true, true, true, true }, true)
	W.setGravity(w, 0, 0)
	W.step(w, 1 / 60)
	local contacts = W.getContacts(w)
	local seen, count = {}, 0
	for i = 1, #contacts do
		local contact = contacts[i]
		if (contact.colliderID1 == c1 and contact.colliderID2 == c2) or (contact.colliderID1 == c2 and contact.colliderID2 == c1) then
			for p = 1, #contact.points do
				local point = contact.points[p]
				count = count + 1
				T.assertTrue(point.gridCellA > 0, 'grid point identifies first cell')
				T.assertTrue(point.gridCellB > 0, 'grid point identifies second cell')
				T.assertTrue(point.gridLocal > 0, 'grid point identifies local feature')
				local key = tostring(point.gridCellA) .. ':' .. tostring(point.gridCellB) .. ':' .. tostring(point.gridLocal)
				T.assertFalse(seen[key] == true, 'contact point feature tuples are unique')
				seen[key] = true
			end
		end
	end
	T.assertTrue(count > 0, 'overlapping grids produce contact points')
	W.destroy(w)
end)

T.test('Shape.deserialize leaves the registry unchanged when a grid record is invalid', function()
	Shape.reset()
	Shape.predefinePolygon('KeepPoly', { { 0, 0 }, { 1, 0 }, { 0, 1 } })
	Shape.predefineGrid('KeepGrid', 2, 2, { true, false, false, true })
	local before = Shape.serialize()
	local bad = '{["version"]=1,["polygons"]={{["id"]=60,["name"]="NewPoly",["vertices"]={{0,0},{1,0},{0,1}}}},["grids"]={{["id"]=60,["name"]="BadGrid",["rows"]=2,["cols"]=2,["cells"]={true,false}}}}'
	T.assertError(function() Shape.deserialize(bad) end, 'grid')
	T.assertError(function() Shape.getPredefinedPolygonVertices('NewPoly') end, 'predefPolygon')
	T.assertError(function() Shape.getPredefinedGridCells('BadGrid') end, 'predefGrid')
	T.assertEqual(Shape.serialize(), before)
	local okBuffer = '{["version"]=1,["polygons"]={{["id"]=60,["name"]="NewPoly",["vertices"]={{0,0},{1,0},{0,1}}}},["grids"]={{["id"]=60,["name"]="GoodGrid",["rows"]=1,["cols"]=2,["cells"]={true,false}}}}'
	Shape.deserialize(okBuffer)
	T.assertEqual(#Shape.getPredefinedPolygonVertices('NewPoly'), 3)
	T.assertEqual(#Shape.getPredefinedGridCells('GoodGrid'), 2)
end)

T.suite('v1.0.0 wrappers, CCD validation and joint getters')

T.test('setBodyCCD rejects static bodies and reports false', function()
	resetMaterials()
	local w = W.create()
	local s = W.createStaticBody(w)
	local k = W.createKinematicBody(w)
	local d = W.createDynamicBody(w)
	T.assertError(function() W.setBodyCCD(w, s, true) end, 'static')
	T.assertFalse(W.getBodyCCD(w, s))
	W.setBodyCCD(w, k, true); T.assertTrue(W.getBodyCCD(w, k))
	W.setBodyCCD(w, d, true); T.assertTrue(W.getBodyCCD(w, d))
	W.destroy(w)
end)

T.test('OO partial deserialize preserves wrappers of skipped sections and prunes deleted bodies', function()
	resetMaterials()
	local source = TLP2D.WorldObject.new()
	local sb = source:newStaticBody()
	local sc = source:newCollider()
	sc:setShapeCircle(1); sc:setMaterial('AuditStone'); sc:setBody(sb); sb:setPosition(0, 0)
	local st = source:newTrigger()
	st:setBody(sb)
	local buffer = source:serialize(Flags.World + Flags.Bodies)
	local target = TLP2D.WorldObject.new()
	local tb = target:newStaticBody()
	local tc = target:newCollider()
	tc:setShapeCircle(1); tc:setMaterial('AuditStone'); tc:setBody(tb); tb:setPosition(3, 0)
	local tt = target:newTrigger()
	tt:setBody(tb)
	local tbID, tcID, ttID = tb:getID(), tc:getID(), tt:getID()
	target:deserialize(buffer, Flags.World)
	T.assertTrue(tb:exists() and tc:exists() and tt:exists(), 'World-only restore keeps all wrappers')
	T.assertEqual(tb:getID(), tbID); T.assertEqual(tc:getID(), tcID); T.assertEqual(tt:getID(), ttID)
	target:deserialize(buffer, Flags.World + Flags.Bodies)
	-- Existing body wrappers point at replaced bodies and must be invalidated; collider/trigger sections were not restored.
	T.assertFalse(tb:exists(), 'replaced bodies invalidate body wrappers')
	T.assertTrue(tc:exists(), 'skipped collider section keeps its wrapper')
	T.assertTrue(tt:exists(), 'skipped trigger section keeps its wrapper')
	local bodies = {}
	for _, b in target:iterateBodies() do bodies[#bodies + 1] = b end
	T.assertEqual(#bodies, 1, 'replaced body has a fresh wrapper')
	T.assertTrue(bodies[1] ~= tb and bodies[1]:exists() and bodies[1]:getID() == tbID)
	local fresh = target:newDynamicBody()
	T.assertTrue(fresh:exists())
	fresh:delete()
	T.assertFalse(fresh:exists())
	local countAfter = 0
	for _ in target:iterateBodies() do countAfter = countAfter + 1 end
	T.assertEqual(countAfter, 1, 'deleting a new body keeps the restored wrapper')
	T.assertTrue(bodies[1]:exists())
	source:delete(); target:delete()
end)

T.test('joint OO limit and motor getters throw consistently for unsupported types', function()
	resetMaterials()
	local wo = TLP2D.WorldObject.new()
	local b = wo:newDynamicBody()
	local distance = wo:createJoint(TLP2D.Joint.Type.Distance, nil, b, { anchor1X = 0, anchor1Y = 0, anchor2X = 0, anchor2Y = 0, length = 2 })
	T.assertTrue(distance:isLimitEnabled())
	T.assertError(function() distance:setLimitEnabled(false) end, 'distance')
	T.assertError(function() distance:isMotorEnabled() end, 'motor')
	T.assertError(function() distance:setMotorEnabled(true) end, 'motor')
	local weld = wo:createJoint(TLP2D.Joint.Type.Weld, nil, b, { anchor1X = 0, anchor1Y = 0, anchor2X = 0, anchor2Y = 0 })
	T.assertError(function() weld:isLimitEnabled() end, 'weld')
	T.assertError(function() weld:setLimitEnabled(true) end, 'weld')
	T.assertError(function() weld:isMotorEnabled() end, 'motor')
	T.assertError(function() weld:getLimits() end, 'weld')
	wo:delete()
end)
