-- Determinism, randomized stress, conservation, and mid-simulation snapshot tests.

local T = ...

local World = TLP2D.World
local Material = TLP2D.Material

Material.register('Ideal', 1, 1, 0, 0, Material.FrictionCombine.Average, 0, 0)

local function newRandom(seed)
	local state = seed % 2147483647
	if state <= 0 then state = state + 2147483646 end
	return function(low, high)
		state = (state * 48271) % 2147483647
		local unit = state / 2147483647
		if low == nil then return unit end
		return low + (high - low) * unit
	end
end

local polygons = {
	{ { -1, -1 }, { 1, -1 }, { 0, 1.2 } },
	{ { -1, -0.6 }, { 1, -0.6 }, { 1, 0.6 }, { -1, 0.6 } },
	{ { -0.5, -1 }, { 1, -0.5 }, { 0.5, 1 }, { -1, 0.5 } },
}

local materials = { 'Wood', 'Steel', 'Rubber', 'Ice', 'Plastic', 'Stone', 'Glass', 'Lead' }

local function configureShape(w, id, shape, rng)
	if shape == TLP2D.Shape.Type.Circle then
		World.setBodyShapeCircle(w, id, rng(0.4, 2.0))
	elseif shape == TLP2D.Shape.Type.Rectangle then
		World.setBodyShapeRectangle(w, id, rng(0.5, 3.0), rng(0.5, 3.0))
	elseif shape == TLP2D.Shape.Type.Polygon then
		local template = polygons[1 + math.floor(rng() * #polygons)]
		local scale = rng(0.6, 1.8)
		local vertices = {}
		for i = 1, #template do
			vertices[i] = { template[i][1] * scale, template[i][2] * scale }
		end
		World.setBodyShapePolygon(w, id, vertices)
	end
end

local function buildRandomWorld(seed, bodyCount, includeNoShape)
	local rng = newRandom(seed)
	local w = World.create()
	World.setBoundary(w, -40, -40, 40, 40)
	World.setSolverIterations(w, 1 + math.floor(rng() * 4))
	World.setGridSize(w, ({ 2, 7, 25, 100 })[1 + math.floor(rng() * 4)])
	local ids = {}
	for i = 1, bodyCount do
		local roll = rng()
		local id
		if roll < 0.18 then
			id = World.createStaticBody(w)
		elseif roll < 0.36 then
			id = World.createKinematicBody(w)
		else
			id = World.createDynamicBody(w)
		end
		local shapeRoll = rng()
		local shape = TLP2D.Shape.Type.None
		if shapeRoll < 0.4 then
			shape = TLP2D.Shape.Type.Circle
		elseif shapeRoll < 0.75 then
			shape = TLP2D.Shape.Type.Rectangle
		elseif shapeRoll < 0.95 or not includeNoShape then
			shape = TLP2D.Shape.Type.Polygon
		end
		configureShape(w, id, shape, rng)
		World.setBodyMaterial(w, id, materials[1 + math.floor(rng() * #materials)])
		World.setBodyPosition(w, id, rng(-30, 30), rng(-30, 30))
		World.setBodyRotation(w, id, rng(-math.pi, math.pi))
		World.setBodyVelocity(w, id, rng(-4, 4), rng(-4, 4))
		World.setBodyAngularVelocity(w, id, rng(-3, 3))
		ids[#ids + 1] = id
	end
	return w, ids
end

local function captureState(w, ids)
	local state = {}
	for i = 1, #ids do
		local id = ids[i]
		local x, y = World.getBodyPosition(w, id)
		local vx, vy = World.getBodyVelocity(w, id)
		local aabb = { World.getBodyAABB(w, id) }
		local mass, invMass = World.getBodyMass(w, id)
		state[i] = {
			id, x, y, vx, vy, World.getBodyRotation(w, id), World.getBodyAngularVelocity(w, id),
			mass, invMass, aabb[1], aabb[2], aabb[3], aabb[4],
		}
	end
	return state
end

local function assertStatesNear(a, b, tolerance, label)
	T.assertEqual(#a, #b, label .. ' count')
	for i = 1, #a do
		T.assertEqual(a[i][1], b[i][1], label .. ' id')
		for j = 2, 13 do
			T.assertFinite(a[i][j], label .. ' finite')
			T.assertNear(b[i][j], a[i][j], tolerance, label .. ' body ' .. tostring(a[i][1]) .. ' field ' .. tostring(j))
		end
	end
end

local function assertWorldFiniteAndConsistent(w, ids)
	for i = 1, #ids do
		local id = ids[i]
		local x, y = World.getBodyPosition(w, id)
		local vx, vy = World.getBodyVelocity(w, id)
		local rotation = World.getBodyRotation(w, id)
		local angularVelocity = World.getBodyAngularVelocity(w, id)
		T.assertFinite(x); T.assertFinite(y); T.assertFinite(vx); T.assertFinite(vy)
		T.assertFinite(rotation); T.assertFinite(angularVelocity)
		local minX, minY, maxX, maxY = World.getBodyAABB(w, id)
		T.assertFinite(minX); T.assertFinite(minY); T.assertFinite(maxX); T.assertFinite(maxY)
		T.assertTrue(minX <= maxX + 1e-12); T.assertTrue(minY <= maxY + 1e-12)
		local mass, invMass = World.getBodyMass(w, id)
		local angularMass, invAngularMass = World.getBodyAngularMass(w, id)
		T.assertFinite(mass); T.assertFinite(invMass)
		T.assertFinite(angularMass); T.assertFinite(invAngularMass)
		T.assertTrue(mass >= 0 and invMass >= 0 and angularMass >= 0 and invAngularMass >= 0)
		local bodyType = World.getBodyType(w, id)
		if bodyType == TLP2D.Body.Type.Dynamic and World.getBodyShape(w, id) ~= TLP2D.Shape.Type.None then
			T.assertTrue(mass > 0, 'dynamic shaped body has positive mass')
			T.assertNear(mass * invMass, 1, 1e-9)
		else
			T.assertNear(mass, 0, 0); T.assertNear(invMass, 0, 0)
			T.assertNear(angularMass, 0, 0); T.assertNear(invAngularMass, 0, 0)
		end
		local shape = World.getBodyShape(w, id)
		if shape == TLP2D.Shape.Type.Polygon then
			local vertices = World.getBodyVertices(w, id)
			T.assertTrue(#vertices >= 3)
			for v = 1, #vertices do
				T.assertFinite(vertices[v][1]); T.assertFinite(vertices[v][2])
				T.assertTrue(vertices[v][1] >= minX - 1e-7 and vertices[v][1] <= maxX + 1e-7)
				T.assertTrue(vertices[v][2] >= minY - 1e-7 and vertices[v][2] <= maxY + 1e-7)
			end
		end
	end
end

T.suite('Stress, determinism, and conservation')
T.test('identical worlds simulate identically', function()
	local w1, ids1 = buildRandomWorld(12345, 12, true)
	local w2, ids2 = buildRandomWorld(12345, 12, true)
	local dt = 1 / 60
	World.setGravity(w1, 0, -9.8)
	World.setGravity(w2, 0, -9.8)
	for step = 1, 150 do
		World.tick(w1, dt)
		World.tick(w2, dt)
	end
	assertStatesNear(captureState(w1, ids1), captureState(w2, ids2), 0, 'deterministic simulation')
	assertWorldFiniteAndConsistent(w1, ids1)
	World.destroy(w1); World.destroy(w2)
end)

T.test('randomized multi-shape worlds stay finite and physically consistent', function()
	local seeds = { 1, 7, 42, 31415, 271828, 8675309 }
	local dt = 1 / 60
	for s = 1, #seeds do
		local w, ids = buildRandomWorld(seeds[s], 8 + (s % 5), true)
		World.setGravity(w, 0, -9.8)
		for step = 1, 70 do
			World.tick(w, dt)
		end
		assertWorldFiniteAndConsistent(w, ids)
		-- No body should be ejected to absurd coordinates by a solver blow-up.
		for i = 1, #ids do
			local x, y = World.getBodyPosition(w, ids[i])
			T.assertTrue(math.abs(x) < 1000 and math.abs(y) < 1000, 'position remains bounded for seed ' .. seeds[s])
		end
		World.destroy(w)
	end
end)

T.test('mid-simulation snapshots continue with matching trajectories', function()
	local w1, ids = buildRandomWorld(2024, 10, false)
	local dt = 1 / 60
	World.setGravity(w1, 0, -9.8)
	for step = 1, 35 do
		World.tick(w1, dt)
	end
	local buffer = World.serialize(w1)
	local w2 = World.create()
	World.setBoundary(w2, -40, -40, 40, 40)
	World.setSolverIterations(w2, World.getSolverIterations(w1))
	World.setGridSize(w2, World.getGridSize(w1))
	World.deserialize(w2, buffer)
	World.setGravity(w2, 0, -9.8)
	assertStatesNear(captureState(w1, ids), captureState(w2, ids), 0, 'restored state')
	for step = 1, 65 do
		World.tick(w1, dt)
		World.tick(w2, dt)
	end
	assertStatesNear(captureState(w1, ids), captureState(w2, ids), 1e-10, 'post-restore trajectory')
	World.destroy(w1); World.destroy(w2)
end)

T.test('ideal elastic collisions conserve momentum and kinetic energy', function()
	local w = World.create()
	World.setGridSize(w, 5)
	local a = World.createDynamicBody(w)
	local b = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, a, 1)
	World.setBodyShapeCircle(w, b, 1)
	World.setBodyMaterial(w, a, 'Ideal')
	World.setBodyMaterial(w, b, 'Ideal')
	World.setBodyPosition(w, a, -2, 0)
	World.setBodyPosition(w, b, 2, 0)
	World.setBodyVelocity(w, a, 3, 0)
	World.setBodyVelocity(w, b, -3, 0)
	local mass = World.getBodyMass(w, a)
	local initialMomentum = mass * 3 + mass * -3
	local initialEnergy = 0.5 * mass * 9 + 0.5 * mass * 9
	local dt = 1 / 60
	for step = 1, 90 do World.tick(w, dt) end
	local vxA = World.getBodyVelocity(w, a)
	local vxB = World.getBodyVelocity(w, b)
	local finalMomentum = mass * vxA + mass * vxB
	local finalEnergy = 0.5 * mass * vxA * vxA + 0.5 * mass * vxB * vxB
	T.assertNear(finalMomentum, initialMomentum, 1e-9, 'momentum conserved')
	T.assertNear(finalEnergy, initialEnergy, 1e-7, 'kinetic energy conserved')
	T.assertNear(vxA, -3, 1e-6, 'first circle reversed')
	T.assertNear(vxB, 3, 1e-6, 'second circle reversed')
	local angularA = World.getBodyAngularVelocity(w, a)
	local angularB = World.getBodyAngularVelocity(w, b)
	T.assertNear(angularA, 0, 1e-12); T.assertNear(angularB, 0, 1e-12)
	World.destroy(w)
end)

T.test('static and kinematic bodies keep prescribed motion under gravity', function()
	local w = World.create()
	local s = World.createStaticBody(w)
	local k = World.createKinematicBody(w)
	local d = World.createDynamicBody(w)
	World.setBodyShapeCircle(w, s, 1)
	World.setBodyShapeCircle(w, k, 1)
	World.setBodyShapeCircle(w, d, 1)
	World.setBodyMaterial(w, s, 'Wood')
	World.setBodyMaterial(w, k, 'Wood')
	World.setBodyMaterial(w, d, 'Wood')
	World.setBodyPosition(w, s, -20, 0)
	World.setBodyPosition(w, k, 20, 0)
	World.setBodyPosition(w, d, 0, 0)
	World.setBodyVelocity(w, s, 5, 0)
	World.setBodyVelocity(w, k, 2, 0)
	World.setBodyAngularVelocity(w, k, 0.5)
	local dt = 0.05
	World.setGravity(w, 0, -10)
	for step = 1, 20 do
		World.tick(w, dt)
	end
	local sx = World.getBodyPosition(w, s)
	local kx, ky = World.getBodyPosition(w, k)
	local dx, dy = World.getBodyPosition(w, d)
	local dvx, dvy = World.getBodyVelocity(w, d)
	local kvx, kvy = World.getBodyVelocity(w, k)
	T.assertNear(sx, -20, 1e-12, 'static does not move')
	T.assertNear(kx, 22, 1e-9, 'kinematic moves at prescribed velocity')
	T.assertNear(ky, 0, 1e-12)
	T.assertNear(kvx, 2, 1e-12, 'kinematic velocity has no drag or gravity')
	T.assertNear(kvy, 0, 1e-12)
	T.assertNear(World.getBodyRotation(w, k), 0.5, 1e-9)
	T.assertNear(dx, 0, 1e-12)
	T.assertNear(dvx, 0, 1e-12)
	T.assertTrue(dy < -0.5, 'dynamic body is affected by gravity')
	T.assertTrue(dvy < 0)
	World.destroy(w)
end)

return true
