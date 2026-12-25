-- v0.12.1: CCD for Point, Line and Grid shapes plus zero-area pair guards.

local T = ...
local W = TLP2D.World
local M = TLP2D.Material
local Shape = TLP2D.Shape
local FC = M.FrictionCombine

local function freshMaterials()
	M.reset(false)
	M.register("CcdStatic121", 1, 0, 0.5, 0.4, FC.Average, 0, 0)
	M.register("CcdBody121", 1, 0, 0.5, 0.4, FC.Average, 0, 0)
end

local function makeWorld()
	local w = W.create()
	W.setSleepingEnabled(w, false)
	W.setSubSteps(w, 1)
	return w
end

local function attach(w, bodyID, shapeType, data, material)
	local c = W.createCollider(w)
	W.setColliderBody(w, c, bodyID, 0, 0, 0)
	if shapeType == "circle" then
		W.setColliderShapeCircle(w, c, data)
	elseif shapeType == "rect" then
		W.setColliderShapeRectangle(w, c, data[1], data[2])
	elseif shapeType == "polygon" then
		W.setColliderShapePolygon(w, c, data)
	elseif shapeType == "point" then
		W.setColliderShapePoint(w, c)
	elseif shapeType == "line" then
		W.setColliderShapeLine(w, c, data[1], data[2], data[3], data[4])
	elseif shapeType == "grid" then
		W.setColliderShapeGrid(w, c, data.width, data.height, data.rows, data.cols, data.cells)
	end
	W.setColliderMaterial(w, c, material)
	return c
end

local function addWallGrid(w, x)
	local b = W.createStaticBody(w)
	W.setBodyPosition(w, b, x, 0)
	local cells = { true, true, true, true }
	attach(w, b, "grid", { width = 0.5, height = 4, rows = 4, cols = 1, cells = cells }, "CcdStatic121")
	return b
end

local function addRectWall(w, x)
	local b = W.createStaticBody(w)
	W.setBodyPosition(w, b, x, 0)
	attach(w, b, "rect", { 0.5, 4 }, "CcdStatic121")
	return b
end

T.suite("v0.12.1 CCD Point/Line/Grid")
T.test("fast polygon stops at a static grid wall (and CCD-off control tunnels)", function()
	freshMaterials()
	for _, ccd in ipairs({ false, true }) do
		local w = makeWorld()
		addWallGrid(w, 3)
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		local poly = { { -0.5, -0.5 }, { 0.5, -0.5 }, { 0, 0.5 } }
		attach(w, b, "polygon", poly, "CcdBody121")
		W.setBodyCCD(w, b, ccd)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		if ccd then
			T.assertTrue(x < 2.8, "polygon must stop before the grid wall, x=" .. tostring(x))
			T.assertTrue(x > 1.2, "polygon stops near the grid wall, x=" .. tostring(x))
		else
			T.assertTrue(x > 3, "CCD-off control should pass through the thin grid wall, x=" .. tostring(x))
		end
		W.destroy(w)
	end
end)

T.test("fast Point stops at a static grid wall", function()
	freshMaterials()
	for _, ccd in ipairs({ false, true }) do
		local w = makeWorld()
		addWallGrid(w, 3)
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		attach(w, b, "point", nil, "CcdBody121")
		W.setBodyCCD(w, b, ccd)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		if ccd then
			T.assertTrue(x > 2.2 and x < 2.85, "point stops near grid wall surface, x=" .. tostring(x))
		else
			T.assertTrue(x > 3, "CCD-off control passes through, x=" .. tostring(x))
		end
		W.destroy(w)
	end
end)

T.test("fast Line stops at a static grid wall", function()
	freshMaterials()
	for _, ccd in ipairs({ false, true }) do
		local w = makeWorld()
		addWallGrid(w, 3)
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		attach(w, b, "line", { 0, -0.4, 0, 0.4 }, "CcdBody121")
		W.setBodyCCD(w, b, ccd)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		if ccd then
			T.assertTrue(x > 2.2 and x < 2.85, "line stops near grid wall surface, x=" .. tostring(x))
		else
			T.assertTrue(x > 3, "CCD-off control passes through, x=" .. tostring(x))
		end
		W.destroy(w)
	end
end)

T.test("fast dynamic Grid stops at a static polygon wall", function()
	freshMaterials()
	for _, ccd in ipairs({ false, true }) do
		local w = makeWorld()
		local wall = W.createStaticBody(w)
		W.setBodyPosition(w, wall, 3, 0)
		local verts = { { -0.25, -2 }, { 0.25, -2 }, { 0.25, 2 }, { -0.25, 2 } }
		attach(w, wall, "polygon", verts, "CcdStatic121")
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		attach(w, b, "grid", { width = 1, height = 1, rows = 2, cols = 2, cells = { true, true, true, true } }, "CcdBody121")
		W.setBodyCCD(w, b, ccd)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		if ccd then
			T.assertTrue(x > 1.4 and x < 2.6, "grid stops before polygon wall, x=" .. tostring(x))
		else
			T.assertTrue(x > 3, "CCD-off grid tunnels, x=" .. tostring(x))
		end
		W.destroy(w)
	end
end)

T.test("fast dynamic Grid stops at a static Grid wall", function()
	freshMaterials()
	for _, ccd in ipairs({ false, true }) do
		local w = makeWorld()
		addWallGrid(w, 3)
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		attach(w, b, "grid", { width = 1, height = 1, rows = 1, cols = 1, cells = { true } }, "CcdBody121")
		W.setBodyCCD(w, b, ccd)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		if ccd then
			T.assertTrue(x > 1.3 and x < 2.55, "grid stops before grid wall, x=" .. tostring(x))
		else
			T.assertTrue(x > 3, "CCD-off grid tunnels, x=" .. tostring(x))
		end
		W.destroy(w)
	end
end)

T.test("fast Point and Line stop at a static Circle", function()
	freshMaterials()
	for _, shapeType in ipairs({ "point", "line" }) do
		local w = makeWorld()
		local wall = W.createStaticBody(w)
		W.setBodyPosition(w, wall, 3.5, 0)
		attach(w, wall, "circle", 0.5, "CcdStatic121")
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		if shapeType == "point" then
			attach(w, b, "point", nil, "CcdBody121")
		else
			attach(w, b, "line", { 0, -0.3, 0, 0.3 }, "CcdBody121")
		end
		W.setBodyCCD(w, b, true)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		T.assertTrue(x > 2.6 and x < 3.1, shapeType .. " stops at circle, x=" .. tostring(x))
		T.assertTrue(W.getContactCount(w) >= 1, shapeType .. " produces a contact")
		W.destroy(w)
	end
end)

T.test("Point/Line zero-area pairs are skipped by CCD and do not block each other", function()
	freshMaterials()
	for _, pair in ipairs({ { "point", "point" }, { "point", "line" }, { "line", "line" } }) do
		local w = makeWorld()
		local wall = W.createStaticBody(w)
		W.setBodyPosition(w, wall, 3, 0)
		if pair[2] == "point" then
			attach(w, wall, "point", nil, "CcdStatic121")
		else
			attach(w, wall, "line", { 0, -0.5, 0, 0.5 }, "CcdStatic121")
		end
		local b = W.createDynamicBody(w)
		W.setBodyPosition(w, b, 0, 0)
		if pair[1] == "point" then
			attach(w, b, "point", nil, "CcdBody121")
		else
			attach(w, b, "line", { 0, -0.5, 0, 0.5 }, "CcdBody121")
		end
		W.setBodyCCD(w, b, true)
		W.setBodyVelocity(w, b, 300, 0)
		W.step(w, 1 / 60)
		local x = W.getBodyPosition(w, b)
		T.assertTrue(x > 3, pair[1] .. "/" .. pair[2] .. " should pass through, x=" .. tostring(x))
		W.destroy(w)
	end
end)

T.test("fast polygon and circle CCD against a Grid with a hole cell (only solid cells block)", function()
	freshMaterials()
	local w = makeWorld()
	local grid = W.createStaticBody(w)
	W.setBodyPosition(w, grid, 3, 0)
	-- 2x2 grid, top row empty; a point aimed at the empty row should pass, one aimed at the solid row stops.
	attach(w, grid, "grid", { width = 2, height = 2, rows = 2, cols = 2, cells = { false, false, true, true } }, "CcdStatic121")
	local mover = W.createDynamicBody(w)
	W.setBodyPosition(w, mover, 0, 0.5)
	attach(w, mover, "point", nil, "CcdBody121")
	W.setBodyCCD(w, mover, true)
	W.setBodyVelocity(w, mover, 300, 0)
	W.step(w, 1 / 60)
	local x = W.getBodyPosition(w, mover)
	T.assertTrue(x > 4, "point through a holes row should pass the 2x2 grid, x=" .. tostring(x))
	W.destroy(w)

	local w2 = makeWorld()
	local grid2 = W.createStaticBody(w2)
	W.setBodyPosition(w2, grid2, 3, 0)
	attach(w2, grid2, "grid", { width = 2, height = 2, rows = 2, cols = 2, cells = { false, false, true, true } }, "CcdStatic121")
	local mover2 = W.createDynamicBody(w2)
	W.setBodyPosition(w2, mover2, 0, -0.5)
	attach(w2, mover2, "point", nil, "CcdBody121")
	W.setBodyCCD(w2, mover2, true)
	W.setBodyVelocity(w2, mover2, 300, 0)
	W.step(w2, 1 / 60)
	local x2 = W.getBodyPosition(w2, mover2)
	T.assertTrue(x2 < 2.3, "point at a solid row stops at the grid, x=" .. tostring(x2))
	W.destroy(w2)
end)
