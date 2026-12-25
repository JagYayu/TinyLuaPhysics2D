-- Persistent manifolds, clipping, feature IDs, warm starting and solver tuning.

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material
local FC = Material.FrictionCombine

Material.register('SolverFriction', 1, 0, 0.8, 0.6, FC.Average, 0, 0)
Material.register('SolverNoFriction', 1, 0, 0, 0, FC.Average, 0, 0)
Material.register('SolverBouncy', 1, 1, 0, 0, FC.Average, 0, 0)

local function near(actual, expected, tol, msg)
	T.assertNear(actual, expected, tol or 1e-9, msg)
end

local function newWorld(sleeping)
	local w = World.create()
	World.setGravity(w, 0, 0)
	if not sleeping then
		World.setSleepingEnabled(w, false)
	end
	return w
end

local function findContact(w, id1, id2)
	if id1 > id2 then id1, id2 = id2, id1 end
	for _, contact in ipairs(World.getContacts(w)) do
		if contact.bodyID1 == id1 and contact.bodyID2 == id2 then
			return contact
		end
	end
	return nil
end

local function featureKey(contact)
	local ids = {}
	for i = 1, contact.pointCount do
		ids[i] = tostring(contact.points[i].featureID)
	end
	table.sort(ids)
	return table.concat(ids, ',')
end

local function addDynamicCircle(w, material, x, y, radius)
	local id = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, id, radius or 1)
	World.setBodyMaterial(w, id, material)
	World.setBodyPosition(w, id, x, y)
	return id
end

T.suite('Persistent contacts and warm starting')
T.test('resting box keeps a stable two-point manifold with cached impulses', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SolverFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 2, 2)
	World.setBodyMaterial(w, box, 'SolverFriction')
	World.setBodyPosition(w, box, 0, 2)
	World.setGravity(w, 0, -10)
	for _ = 1, 12 do
		World.step(w, 1 / 60)
	end
	T.assertEqual(World.getContactCount(w), 1)
	local contact = findContact(w, floor, box)
	T.assertNotNil(contact)
	T.assertEqual(contact.pointCount, 2)
	near(contact.normalX, 0, 1e-9)
	near(contact.normalY, 1, 1e-9)
	T.assertTrue(contact.solve)
	local ids = featureKey(contact)
	local idParts = {}
	for part in string.gmatch(ids, '[^,]+') do idParts[#idParts + 1] = tonumber(part) end
	T.assertEqual(#idParts, 2)
	T.assertNotEqual(idParts[1], idParts[2], 'distinct contact features get distinct IDs')
	for i = 1, 2 do
		local point = contact.points[i]
		T.assertTrue(point.featureID > 0 and math.floor(point.featureID) == point.featureID)
		T.assertTrue(point.depth > 0, 'active contacts carry positive penetration')
		T.assertFinite(point.normalImpulse)
		T.assertTrue(point.normalImpulse >= 0)
		T.assertFinite(point.tangentImpulse)
	end
	local totalImpulse = contact.points[1].normalImpulse + contact.points[2].normalImpulse
	T.assertTrue(totalImpulse > 0, 'solver stores a positive normal impulse')
	local firstKey = ids
	for step = 1, 30 do
		World.step(w, 1 / 60)
		local current = findContact(w, floor, box)
		T.assertNotNil(current, 'contact persists while bodies remain in contact')
		T.assertEqual(current.pointCount, 2)
		T.assertEqual(featureKey(current), firstKey, 'feature IDs stay stable across steps')
		T.assertTrue(current.solve)
		local impulse = current.points[1].normalImpulse + current.points[2].normalImpulse
		T.assertTrue(impulse > 0 and impulse < 100, 'warm-started impulses remain bounded')
		T.assertTrue(current.points[1].depth > 0 and current.points[2].depth > 0)
	end
	T.assertEqual(World.getContactCount(w), 1, 'the pair is stored once despite symmetric broadphase queries')
	World.destroy(w)
end)

T.test('getContacts returns fresh snapshots detached from engine state', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SolverFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 2, 2)
	World.setBodyMaterial(w, box, 'SolverFriction')
	World.setBodyPosition(w, box, 0, 2)
	World.setGravity(w, 0, -10)
	for _ = 1, 5 do World.step(w, 1 / 60) end
	local before = findContact(w, floor, box)
	T.assertNotNil(before)
	local snapshot = World.getContacts(w)
	local first = snapshot[1]
	first.depth = -12345
	first.normalX = 99
	first.points[1].featureID = -1
	first.points[1].normalImpulse = -777
	first.points[1].tangentImpulse = -888
	local again = findContact(w, floor, box)
	T.assertNotEqual(again.depth, -12345)
	T.assertNotEqual(again.normalX, 99)
	T.assertNotEqual(again.points[1].featureID, -1)
	T.assertNotEqual(again.points[1].normalImpulse, -777)
	T.assertNotEqual(again.points[1].tangentImpulse, -888)
	T.assertEqual(featureKey(again), featureKey(before))
	World.destroy(w)
end)

T.test('sliding friction applies tangent impulses across steps', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SolverFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 2, 2)
	World.setBodyMaterial(w, box, 'SolverFriction')
	World.setBodyPosition(w, box, 0, 2)
	World.setBodyVelocity(w, box, 4, 0)
	World.setGravity(w, 0, -10)
	World.step(w, 1 / 60)
	local contact = findContact(w, floor, box)
	T.assertNotNil(contact)
	T.assertEqual(contact.pointCount, 2)
	local tangent = 0
	for i = 1, contact.pointCount do
		local point = contact.points[i]
		T.assertFinite(point.tangentImpulse)
		tangent = tangent + point.tangentImpulse
	end
	T.assertTrue(math.abs(tangent) > 1e-3, 'sliding generates nonzero tangent impulses')
	local vx1 = World.getBodyVelocity(w, box)
	T.assertTrue(vx1 < 4 and vx1 > 3.5, 'friction reduces tangential speed by a bounded amount')
	for _ = 1, 6 do World.step(w, 1 / 60) end
	local vx2 = World.getBodyVelocity(w, box)
	T.assertTrue(vx2 < vx1, 'sustained friction keeps reducing speed')
	local later = findContact(w, floor, box)
	T.assertNotNil(later)
	T.assertEqual(later.pointCount, 2)
	local laterTangent = 0
	for i = 1, later.pointCount do laterTangent = laterTangent + later.points[i].tangentImpulse end
	T.assertTrue(math.abs(laterTangent) > 1e-3 and math.abs(laterTangent) < math.abs(tangent) * 10)
	World.destroy(w)
end)

T.test('separated bodies drop their contact and re-entering creates it again', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SolverFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 2, 2)
	World.setBodyMaterial(w, box, 'SolverFriction')
	World.setBodyPosition(w, box, 0, 2)
	World.setGravity(w, 0, -10)
	for _ = 1, 6 do World.step(w, 1 / 60) end
	T.assertEqual(World.getContactCount(w), 1)
	World.setBodyPosition(w, box, 0, 10)
	World.setBodyVelocity(w, box, 0, 0)
	World.step(w, 1 / 60)
	T.assertEqual(World.getContactCount(w), 0, 'far away pair is pruned')
	T.assertNil(findContact(w, floor, box))
	World.setBodyPosition(w, box, 0, 1.99)
	World.setBodyVelocity(w, box, 0, 0)
	World.step(w, 1 / 60)
	local contact = findContact(w, floor, box)
	T.assertNotNil(contact)
	T.assertEqual(contact.pointCount, 2)
	T.assertTrue(contact.solve)
	T.assertEqual(World.getContacts(w)[1].bodyID1, floor)
	World.destroy(w)
end)

T.test('solver iterations converge a three-body contact chain', function()
	local function solveChain(iterations)
		local w = newWorld(false)
		World.setSolverIterations(w, iterations)
		local ids = {}
		for i = 1, 3 do
			ids[i] = addDynamicCircle(w, 'SolverNoFriction', (i - 1) * 1.99, 0, 1)
		end
		World.setBodyVelocity(w, ids[1], 3, 0)
		World.step(w, 0.01)
		local velocities = {}
		for i = 1, 3 do
			velocities[i] = select(1, World.getBodyVelocity(w, ids[i]))
		end
		World.destroy(w)
		return velocities
	end
	local one = solveChain(1)
	local twelve = solveChain(12)
	local function spread(v)
		return math.max(v[1], v[2], v[3]) - math.min(v[1], v[2], v[3])
	end
	T.assertEqual(World.getSolverIterations(newWorld(false)), 8, 'default iteration count is 8')
	T.assertTrue(spread(one) > 0.2, 'one Gauss-Seidel pass leaves visibly unequal velocities')
	T.assertTrue(spread(twelve) < spread(one) * 0.25, 'twelve solver iterations converge the chain')
	T.assertTrue(spread(twelve) < 0.05)
	for i = 1, 3 do
		near(twelve[i], 1, 0.05, 'momentum is approximately conserved across the chain')
	end
end)

T.suite('Clipping manifolds and feature IDs')
T.test('polygon clipping trims the incident face against reference side planes', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 4, 2)
	World.setBodyMaterial(w, floor, 'SolverNoFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 6, 2)
	World.setBodyMaterial(w, box, 'SolverNoFriction')
	World.setBodyPosition(w, box, 0.5, 1.98)
	World.step(w, 0.001)
	local contact = findContact(w, floor, box)
	T.assertNotNil(contact)
	T.assertEqual(contact.pointCount, 2)
	near(contact.normalX, 0, 1e-9)
	near(contact.normalY, 1, 1e-9)
	local xs = { contact.points[1].x, contact.points[2].x }
	table.sort(xs)
	near(xs[1], -2, 1e-6, 'clipped against left floor side plane')
	near(xs[2], 2, 1e-6, 'clipped against right floor side plane')
	for i = 1, 2 do
		local point = contact.points[i]
		near(point.y, 0.98, 1e-6, 'contact lies on the incident bottom edge')
		near(point.depth, 0.02, 1e-6)
		T.assertTrue(point.featureID > 0 and math.floor(point.featureID) == point.featureID)
	end
	T.assertNotEqual(contact.points[1].featureID, contact.points[2].featureID)
	World.destroy(w)
end)

T.test('rotated box against a floor keeps a valid clipped manifold', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 20, 2)
	World.setBodyMaterial(w, floor, 'SolverNoFriction')
	local box = World.createDynamicBody(w)
	World.setBodyShapeRectangle(w, box, 2, 2)
	World.setBodyMaterial(w, box, 'SolverNoFriction')
	World.setBodyPosition(w, box, 0, 1.75)
	World.setBodyRotation(w, box, 0.2)
	World.step(w, 0.001)
	local contact = findContact(w, floor, box)
	T.assertNotNil(contact)
	T.assertTrue(contact.pointCount >= 1 and contact.pointCount <= 2)
	local length = math.sqrt(contact.normalX * contact.normalX + contact.normalY * contact.normalY)
	near(length, 1, 1e-9, 'contact normal is unit length')
	T.assertTrue(contact.depth > 0)
	for i = 1, contact.pointCount do
		local point = contact.points[i]
		T.assertFinite(point.x); T.assertFinite(point.y); T.assertFinite(point.depth)
		T.assertTrue(point.depth > 0)
		T.assertTrue(point.x >= -2 and point.x <= 2, 'contact remains in the overlap region')
		T.assertTrue(point.y <= 1 + 1e-6 and point.y >= 0.5, 'contact remains on the box/floor boundary')
		T.assertTrue(point.featureID > 0 and math.floor(point.featureID) == point.featureID)
	end
	if contact.pointCount == 2 then
		T.assertNotEqual(contact.points[1].featureID, contact.points[2].featureID)
	end
	World.destroy(w)
end)

T.test('circle-polygon feature IDs follow the contacted polygon edge', function()
	local w = newWorld(false)
	local floor = World.createStaticBody(w)
	World.setBodyShapeRectangle(w, floor, 4, 2)
	World.setBodyMaterial(w, floor, 'SolverNoFriction')
	local circle = addDynamicCircle(w, 'SolverNoFriction', 0, 1.49, 0.5)
	World.step(w, 0.001)
	local top = findContact(w, floor, circle)
	T.assertNotNil(top)
	T.assertEqual(top.pointCount, 1)
	near(top.normalX, 0, 1e-9); near(top.normalY, 1, 1e-9)
	local topFeature = top.points[1].featureID
	T.assertTrue(topFeature > 0 and math.floor(topFeature) == topFeature)
	World.setBodyPosition(w, circle, 1.2, 1.49)
	World.setBodyVelocity(w, circle, 0, 0)
	World.step(w, 0.001)
	local stillTop = findContact(w, floor, circle)
	T.assertNotNil(stillTop)
	near(stillTop.normalX, 0, 1e-9); near(stillTop.normalY, 1, 1e-9)
	T.assertEqual(stillTop.points[1].featureID, topFeature, 'same edge keeps the same feature ID')
	World.setBodyPosition(w, circle, 2.49, 0)
	World.setBodyVelocity(w, circle, 0, 0)
	World.step(w, 0.001)
	local side = findContact(w, floor, circle)
	T.assertNotNil(side)
	T.assertEqual(side.pointCount, 1)
	near(side.normalX, 1, 1e-9); near(side.normalY, 0, 1e-9)
	T.assertNotEqual(side.points[1].featureID, topFeature, 'another edge uses a distinct feature ID')
	World.destroy(w)
end)

T.test('circle-circle manifolds use a single stable feature ID', function()
	local w = newWorld(false)
	local a = addDynamicCircle(w, 'SolverNoFriction', 0, 0, 1)
	local b = World.createStaticBody(w)
	World.setBodyShapeCircle(w, b, 1)
	World.setBodyMaterial(w, b, 'SolverNoFriction')
	World.setBodyPosition(w, b, 1.5, 0)
	World.step(w, 0.001)
	local contact = findContact(w, a, b)
	T.assertNotNil(contact)
	T.assertEqual(contact.pointCount, 1)
	near(contact.normalX, 1, 1e-9); near(contact.normalY, 0, 1e-9)
	T.assertEqual(contact.points[1].featureID, 1)
	for _ = 1, 3 do
		World.step(w, 0.001)
		local again = findContact(w, a, b)
		T.assertNotNil(again)
		T.assertEqual(again.points[1].featureID, 1)
	end
	World.destroy(w)
end)

T.suite('Solver tuning behavior')
T.test('position iterations, correction and slop control residual penetration', function()
	local function stepCircles(positionIterations, correction, slop)
		local w = newWorld(false)
		World.setPositionIterations(w, positionIterations)
		World.setPositionCorrection(w, correction)
		World.setPenetrationSlop(w, slop)
		local dynamic = addDynamicCircle(w, 'SolverNoFriction', 0, 0, 1)
		World.setBodyVelocity(w, dynamic, 5, 0)
		local static = World.createStaticBody(w)
		World.setBodyShapeCircle(w, static, 1)
		World.setBodyMaterial(w, static, 'SolverNoFriction')
		World.setBodyPosition(w, static, 1.5, 0)
		World.step(w, 0.01)
		local x = select(1, World.getBodyPosition(w, dynamic))
		local vx = select(1, World.getBodyVelocity(w, dynamic))
		near(vx, 0, 1e-9, 'inelastic velocity response is independent of position correction')
		World.destroy(w)
		return x
	end
	local onePass = stepCircles(1, 0.8, 0.005)
	local fourPass = stepCircles(4, 0.8, 0.005)
	local exact = stepCircles(4, 1, 0)
	local sloppy = stepCircles(1, 1, 0.2)
	T.assertTrue(fourPass < onePass, 'more position iterations remove more penetration')
	T.assertTrue(exact < fourPass, 'full correction without slop separates the circles')
	near(onePass, -0.386, 1e-6)
	near(fourPass, -0.494128, 1e-6)
	near(exact, -0.5, 1e-6)
	near(sloppy, -0.3, 1e-6)
end)

T.test('restitution threshold is configurable and applied at prepare time', function()
	local function impact(threshold, speed)
		local w = newWorld(false)
		if threshold ~= nil then
			World.setRestitutionThreshold(w, threshold)
		end
		local dynamic = addDynamicCircle(w, 'SolverBouncy', 0, 0, 1)
		World.setBodyVelocity(w, dynamic, speed, 0)
		local static = World.createStaticBody(w)
		World.setBodyShapeCircle(w, static, 1)
		World.setBodyMaterial(w, static, 'SolverBouncy')
		World.setBodyPosition(w, static, 1.5, 0)
		World.step(w, 0.01)
		local vx = select(1, World.getBodyVelocity(w, dynamic))
		World.destroy(w)
		return vx
	end
	near(impact(nil, 0.3), 0, 1e-9, 'default threshold suppresses slow bounces')
	near(impact(nil, 2), -2, 1e-9, 'fast impacts bounce elastically')
	near(impact(0.1, 0.3), -0.3, 1e-9, 'lowering the threshold enables slow bounces')
	near(impact(0.4, 0.3), 0, 1e-9, 'raising the threshold suppresses bounces')
	near(impact(0, 0.01), -0.01, 1e-9, 'zero threshold bounces any approaching velocity')
end)

return true
