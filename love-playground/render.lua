-- Viewport renderer: shapes, grid, selection, debug overlays and HUD.
local Layout = require("layout")
local UI = require("ui")
local I18n = require("i18n")
local Layer = require("staticlayer")
local t = I18n.t

local Render = {}
local theme = UI.theme
local V = theme.viewport
local tokens = UI.tokens
local space = tokens.space
local size = tokens.size
local radius = tokens.radius
local px = UI.px

local lines = {}
function Render.refreshMetrics()
	lines.normal = px(1.5)
	lines.selected = px(2.5)
	lines.halo = px(6)
	lines.thin = px(1)
end
Render.refreshMetrics()

local function viewport(app)
	local width, height = love.graphics.getDimensions()
	local layout = app and app.layout
	if layout and layout.viewport and layout.width == width and layout.height == height then
		return layout.viewport
	end
	layout = Layout.compute(width, height)
	if app then app.layout = layout end
	return layout.viewport
end

local function project(app, v, wx, wy)
	local zoom = app.camera.zoom * UI.scale
	return v.x + v.w * 0.5 + (wx - app.camera.x) * zoom,
		v.y + v.h * 0.5 - (wy - app.camera.y) * zoom
end

function Render.worldToScreen(app, wx, wy)
	return project(app, viewport(app), wx, wy)
end

function Render.screenToWorld(app, sx, sy)
	local v = viewport(app)
	local zoom = app.camera.zoom * UI.scale
	return app.camera.x + (sx - (v.x + v.w * 0.5)) / zoom,
		app.camera.y - (sy - (v.y + v.h * 0.5)) / zoom
end

local function worldTransform(bodyX, bodyY, bodyRotation, localX, localY)
	local c, s = math.cos(bodyRotation), math.sin(bodyRotation)
	return bodyX + c * localX - s * localY, bodyY + s * localX + c * localY
end

local function setColor(color, alpha)
	love.graphics.setColor(color[1], color[2], color[3], alpha or color[4] or 1)
end

local function drawWorldPolygon(app, vertices, fillColor, fillAlpha, lineColor, lineWidth)
	local points = Render.polygonScratch
	if not points then points = {}; Render.polygonScratch = points end
	local count = 0
	for i = 1, #vertices do
		local sx, sy = Render.worldToScreen(app, vertices[i][1], vertices[i][2])
		count = count + 1
		points[count] = sx
		count = count + 1
		points[count] = sy
	end
	for i = #points, count + 1, -1 do points[i] = nil end
	if #points < 6 then return end
	if fillColor then
		setColor(fillColor, fillAlpha or 0.16)
		love.graphics.polygon("fill", points)
	end
	if lineColor then
		setColor(lineColor, 1)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		love.graphics.polygon("line", points)
	end
end

local function drawWorldRectangle(app, cx, cy, halfW, halfH, rotation, fillColor, fillAlpha, lineColor, lineWidth)
	local v = app.layout.viewport
	local x1, y1, x2, y2, x3, y3, x4, y4
	if rotation == 0 then
		x1, y1 = project(app, v, cx - halfW, cy - halfH)
		x3, y3 = project(app, v, cx + halfW, cy + halfH)
		x2, y2, x4, y4 = x3, y1, x1, y3
	else
		local c, s = math.cos(rotation), math.sin(rotation)
		x1, y1 = project(app, v, cx - c * halfW + s * halfH, cy - s * halfW - c * halfH)
		x2, y2 = project(app, v, cx + c * halfW + s * halfH, cy + s * halfW - c * halfH)
		x3, y3 = project(app, v, cx + c * halfW - s * halfH, cy + s * halfW + c * halfH)
		x4, y4 = project(app, v, cx - c * halfW - s * halfH, cy - s * halfW + c * halfH)
	end
	if fillColor then
		setColor(fillColor, fillAlpha or 0.16)
		love.graphics.polygon("fill", x1, y1, x2, y2, x3, y3, x4, y4)
	end
	if lineColor then
		setColor(lineColor, 1)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		love.graphics.polygon("line", x1, y1, x2, y2, x3, y3, x4, y4)
	end
end

local function drawWorldCircle(app, cx, cy, radiusWorld, fillColor, fillAlpha, lineColor, lineWidth)
	local sx, sy = Render.worldToScreen(app, cx, cy)
	local r = math.max(px(2), radiusWorld * app.camera.zoom * UI.scale)
	if fillColor then
		setColor(fillColor, fillAlpha or 0.16)
		love.graphics.circle("fill", sx, sy, r)
	end
	if lineColor then
		setColor(lineColor, 1)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		love.graphics.circle("line", sx, sy, r)
	end
end

local function drawWorldPoint(app, cx, cy, fillColor, fillAlpha, lineColor, lineWidth)
	local sx, sy = Render.worldToScreen(app, cx, cy)
	local r = px(4)
	if fillColor then
		setColor(fillColor, fillAlpha or 0.8)
		love.graphics.circle("fill", sx, sy, r)
	end
	if lineColor then
		setColor(lineColor, 1)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		love.graphics.circle("line", sx, sy, r + px(1.5))
	end
end

local function drawWorldLine(app, x1, y1, x2, y2, color, lineWidth, endpointDots)
	local sx1, sy1 = Render.worldToScreen(app, x1, y1)
	local sx2, sy2 = Render.worldToScreen(app, x2, y2)
	setColor(color, 1)
	love.graphics.setLineWidth(lineWidth or lines.normal)
	love.graphics.line(sx1, sy1, sx2, sy2)
	if endpointDots then
		love.graphics.circle("fill", sx1, sy1, px(3))
		love.graphics.circle("fill", sx2, sy2, px(3))
	end
end

local function boundsIntersect(minX, minY, maxX, maxY, b)
	if not b then return true end
	return maxX >= b.minX and minX <= b.maxX and maxY >= b.minY and minY <= b.maxY
end

local function drawDashedLine(x1, y1, x2, y2, dash, gap)
	local dx, dy = x2 - x1, y2 - y1
	local length = math.sqrt(dx * dx + dy * dy)
	if length <= 0 then return end
	dash, gap = dash or px(6), gap or px(4)
	local nx, ny = dx / length, dy / length
	local pos = 0
	while pos < length do
		local stop = math.min(pos + dash, length)
		love.graphics.line(x1 + nx * pos, y1 + ny * pos, x1 + nx * stop, y1 + ny * stop)
		pos = stop + gap
	end
end

local function drawDashedCircle(sx, sy, radiusValue, dash, gap)
	local circumference = 2 * math.pi * radiusValue
	if circumference <= 0 then return end
	dash = dash or px(6)
	gap = gap or px(4)
	local segments = math.max(8, math.floor(circumference / (dash + gap)))
	local piece = circumference / segments
	local dashAngle = (piece * dash / (dash + gap)) / radiusValue
	local step = piece / radiusValue
	for i = 0, segments - 1 do
		local a0 = i * step
		love.graphics.arc("line", "open", sx, sy, radiusValue, a0, a0 + dashAngle, 4)
	end
end

local function drawArrow(app, wx1, wy1, wx2, wy2, color, width)
	local x1, y1 = Render.worldToScreen(app, wx1, wy1)
	local x2, y2 = Render.worldToScreen(app, wx2, wy2)
	setColor(color, 1)
	love.graphics.setLineWidth(width or px(1.5))
	love.graphics.line(x1, y1, x2, y2)
	local dx, dy = x2 - x1, y2 - y1
	local length = math.sqrt(dx * dx + dy * dy)
	if length < px(1) then return end
	local angle = math.atan2(dy, dx)
	local head = px(8)
	love.graphics.line(x2, y2, x2 - head * math.cos(angle - 0.45), y2 - head * math.sin(angle - 0.45))
	love.graphics.line(x2, y2, x2 - head * math.cos(angle + 0.45), y2 - head * math.sin(angle + 0.45))
end

local function drawGrid(app, v)
	if not app.debug.grid then return end
	local zoom = app.camera.zoom * UI.scale
	local step = 1
	while step * zoom < px(26) do step = step * 2 end
	while step * zoom > px(96) do step = step * 0.5 end
	local worldLeft, worldTop = Render.screenToWorld(app, v.x, v.y)
	local worldRight, worldBottom = Render.screenToWorld(app, v.x + v.w, v.y + v.h)
	local startX = math.floor(worldLeft / step) * step
	local startY = math.floor(worldBottom / step) * step
	love.graphics.setLineWidth(lines.thin)
	local x = startX
	local guard = 0
	while x <= worldRight + step and guard < 400 do
		local sx = math.floor(Render.worldToScreen(app, x, 0)) + 0.5
		if math.abs(x) < step * 0.001 then
			setColor(V.axis, 0.9)
			love.graphics.setLineWidth(px(1.5))
		else
			setColor(V.grid, 0.8)
			love.graphics.setLineWidth(lines.thin)
		end
		love.graphics.line(sx, v.y, sx, v.y + v.h)
		x = x + step
		guard = guard + 1
	end
	local y = startY
	guard = 0
	while y <= worldTop + step and guard < 400 do
		local sy = math.floor(Render.worldToScreen(app, 0, y)) + 0.5
		if math.abs(y) < step * 0.001 then
			setColor(V.axis, 0.9)
			love.graphics.setLineWidth(px(1.5))
		else
			setColor(V.grid, 0.8)
			love.graphics.setLineWidth(lines.thin)
		end
		love.graphics.line(v.x, sy, v.x + v.w, sy)
		y = y + step
		guard = guard + 1
	end
end

local function bodyTypeColor(bodyType, T)
	if bodyType == T.Body.Type.Static then return V.static end
	if bodyType == T.Body.Type.Kinematic then return V.kinematic end
	return V.dynamic
end

local function buildOverlapSets(app)
	local sets = app.triggerOverlapSets
	if not sets then
		sets = { colliders = {}, triggers = {} }
		app.triggerOverlapSets = sets
	end
	for key in pairs(sets.colliders) do sets.colliders[key] = nil end
	for key in pairs(sets.triggers) do sets.triggers[key] = nil end
	for _, record in pairs(app.overlaps.trigger or {}) do
		if type(record) == "table" then
			sets.colliders[record.colliderID] = true
			sets.triggers[record.triggerID] = true
		end
	end
	return sets
end

local function triggerIsActive(app, triggerID)
	local sets = app.triggerOverlapSets
	return sets ~= nil and sets.triggers[triggerID] == true
end

local function triggerWorldShape(app, triggerID)
	local T, W, wid = app.T, app.T.World, app.worldID
	local bodyID = W.getTriggerBody(wid, triggerID)
	if not bodyID or bodyID == 0 then return nil end
	local shape = W.getTriggerShape(wid, triggerID)
	if shape == T.Shape.Type.None then return nil end
	if shape == T.Shape.Type.Point then
		local pxPos, pyPos = W.getTriggerPoint(wid, triggerID)
		if not pxPos then return nil end
		return "point", pxPos, pyPos
	end
	if shape == T.Shape.Type.Line then
		local x1, y1, x2, y2 = W.getTriggerLineEndpoints(wid, triggerID)
		if not x1 then return nil end
		return "line", x1, y1, x2, y2
	end
	if shape == T.Shape.Type.Circle then
		local radiusValue = W.getTriggerRadius(wid, triggerID)
		if radiusValue <= 0 then return nil end
		local bx, by = W.getBodyPosition(wid, bodyID)
		local rotation = W.getBodyRotation(wid, bodyID)
		local lx, ly = W.getTriggerLocalPosition(wid, triggerID)
		local localRotation = W.getTriggerLocalRotation(wid, triggerID)
		local cx, cy = worldTransform(bx, by, rotation, lx, ly)
		return "circle", cx, cy, radiusValue, rotation + localRotation
	end
	local vertices = W.getTriggerVertices(wid, triggerID)
	if #vertices >= 3 then return "polygon", vertices end
	return nil
end

local function drawGridCells(app, kind, id, fillColor, lineAlpha, lineColor, lineWidth)
	local T, W, wid = app.T, app.T.World, app.worldID
	local isCollider = kind == "collider"
	local bodyID = isCollider and W.getColliderBody(wid, id) or W.getTriggerBody(wid, id)
	if not bodyID or bodyID == 0 then return false end
	local width, height, rows, cols, cells
	local lx, ly, localRotation
	if isCollider then
		width, height, rows, cols, cells = W.getColliderGrid(wid, id)
		lx, ly = W.getColliderLocalPosition(wid, id)
		localRotation = W.getColliderLocalRotation(wid, id)
	else
		width, height, rows, cols, cells = W.getTriggerGrid(wid, id)
		lx, ly = W.getTriggerLocalPosition(wid, id)
		localRotation = W.getTriggerLocalRotation(wid, id)
	end
	if not width then return false end
	local bx, by = W.getBodyPosition(wid, bodyID)
	local bodyRotation = W.getBodyRotation(wid, bodyID)
	local cellW, cellH = width / cols, height / rows
	local function cellPoint(column, row)
		local x = -width * 0.5 + column * cellW
		local y = height * 0.5 - row * cellH
		local c, s = math.cos(localRotation), math.sin(localRotation)
		local pxPos, pyPos = lx + c * x - s * y, ly + s * x + c * y
		local cb, sb = math.cos(bodyRotation), math.sin(bodyRotation)
		return bx + cb * pxPos - sb * pyPos, by + sb * pxPos + cb * pyPos
	end
	local drawn = 0
	for row = 0, rows - 1 do
		for col = 0, cols - 1 do
			if cells[row * cols + col + 1] == true then
				drawn = drawn + 1
				local x1, y1 = cellPoint(col, row)
				local x2, y2 = cellPoint(col + 1, row)
				local x3, y3 = cellPoint(col + 1, row + 1)
				local x4, y4 = cellPoint(col, row + 1)
				drawWorldPolygon(app, { { x1, y1 }, { x2, y2 }, { x3, y3 }, { x4, y4 } }, fillColor, lineAlpha, lineColor, lineWidth or lines.normal)
			end
		end
	end
	return drawn > 0
end

local function drawTriggerShape(app, triggerID, fillColor, fillAlpha, lineColor, lineWidth, active)
	local shape = app.T.World.getTriggerShape(app.worldID, triggerID)
	if shape == app.T.Shape.Type.Grid then
		return drawGridCells(app, "trigger", triggerID, fillColor or lineColor, (fillAlpha or 0.2) * 0.7, lineColor, lineWidth)
	end
	local kind, first, second, third, fourth = triggerWorldShape(app, triggerID)
	if not kind then return false end
	if kind == "point" then
		local sx, sy = Render.worldToScreen(app, first, second)
		local r = px(5)
		setColor(fillColor or lineColor, fillAlpha or 0.2)
		love.graphics.circle("fill", sx, sy, r)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		setColor(lineColor, 1)
		drawDashedCircle(sx, sy, r + px(2))
		if active then love.graphics.circle("line", sx, sy, r + px(2)) end
		return true
	end
	if kind == "line" then
		local x1, y1 = Render.worldToScreen(app, first, second)
		local x2, y2 = Render.worldToScreen(app, third, fourth)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		setColor(lineColor, 1)
		drawDashedLine(x1, y1, x2, y2)
		if active then love.graphics.line(x1, y1, x2, y2) end
		return true
	end
	if kind == "circle" then
		local cx, cy, radiusValue = first, second, third
		local sx, sy = Render.worldToScreen(app, cx, cy)
		local r = math.max(px(2), radiusValue * app.camera.zoom * UI.scale)
		setColor(fillColor, fillAlpha or 0.10)
		love.graphics.circle("fill", sx, sy, r)
		love.graphics.setLineWidth(lineWidth or lines.normal)
		setColor(lineColor, 1)
		drawDashedCircle(sx, sy, r)
		if active then
			love.graphics.setLineWidth(lines.normal)
			love.graphics.circle("line", sx, sy, r)
		end
		return true
	end
	local vertices = first
	if fillColor then
		local points = {}
		for i = 1, #vertices do
			local sx, sy = Render.worldToScreen(app, vertices[i][1], vertices[i][2])
			points[#points + 1] = sx
			points[#points + 1] = sy
		end
		if #points >= 6 then
			setColor(fillColor, fillAlpha or 0.10)
			love.graphics.polygon("fill", points)
		end
	end
	love.graphics.setLineWidth(lineWidth or lines.normal)
	setColor(lineColor, 1)
	for i = 1, #vertices do
		local a, b = vertices[i], vertices[i % #vertices + 1]
		local x1, y1 = Render.worldToScreen(app, a[1], a[2])
		local x2, y2 = Render.worldToScreen(app, b[1], b[2])
		drawDashedLine(x1, y1, x2, y2)
	end
	if active then
		local points = {}
		for i = 1, #vertices do
			local sx, sy = Render.worldToScreen(app, vertices[i][1], vertices[i][2])
			points[#points + 1] = sx
			points[#points + 1] = sy
		end
		love.graphics.setLineWidth(lines.normal)
		love.graphics.polygon("line", points)
	end
	return true
end

local function drawColliderShape(app, colliderID, lineColor, fillColor, fillAlpha, lineWidth, bounds)
	local T, W, wid = app.T, app.T.World, app.worldID
	local bodyID = bounds.bodyID
	local shape = bounds.shape
	if shape == T.Shape.Type.None then return false end
	if shape == T.Shape.Type.Grid then
		return drawGridCells(app, "collider", colliderID, fillColor or lineColor, fillAlpha or 0.16, lineColor, lineWidth)
	end
	if shape == T.Shape.Type.Point then
		local pxPos, pyPos = W.getColliderPoint(wid, colliderID)
		if not pxPos then return false end
		drawWorldPoint(app, pxPos, pyPos, fillColor or lineColor, fillAlpha, lineColor, lineWidth)
		return true
	end
	if shape == T.Shape.Type.Line then
		local x1, y1, x2, y2 = W.getColliderLineEndpoints(wid, colliderID)
		if not x1 then return false end
		drawWorldLine(app, x1, y1, x2, y2, lineColor or fillColor, lineWidth, true)
		return true
	end
	if shape == T.Shape.Type.Circle then
		local radiusValue = W.getColliderRadius(wid, colliderID)
		if radiusValue <= 0 then return false end
		local bx, by = W.getBodyPosition(wid, bodyID)
		local rotation = W.getBodyRotation(wid, bodyID)
		local lx, ly = W.getColliderLocalPosition(wid, colliderID)
		local cx, cy = worldTransform(bx, by, rotation, lx, ly)
		drawWorldCircle(app, cx, cy, radiusValue, fillColor, fillAlpha, lineColor, lineWidth)
		return true
	end
	if shape == T.Shape.Type.Rectangle then
		local bodyRotation, localRotation = 0, 0
		if not bounds.fixed then
			bodyRotation = W.getBodyRotation(wid, bodyID)
			localRotation = W.getColliderLocalRotation(wid, colliderID)
		end
		-- Culling already fetched the exact corners of an axis-aligned box.
		-- Avoid copying shape data for every static tile on every draw.
		if bodyRotation + localRotation == 0 then
			local halfW = (bounds.maxX - bounds.minX) * 0.5
			local halfH = (bounds.maxY - bounds.minY) * 0.5
			drawWorldRectangle(app, bounds.minX + halfW, bounds.minY + halfH, halfW, halfH, 0, fillColor, fillAlpha, lineColor, lineWidth)
			return true
		end
		local size = W.getColliderShapeData(wid, colliderID)
		local halfW, halfH = size[1] * 0.5, size[2] * 0.5
		local bx, by = W.getBodyPosition(wid, bodyID)
		local lx, ly = W.getColliderLocalPosition(wid, colliderID)
		local cx, cy = worldTransform(bx, by, bodyRotation, lx, ly)
		drawWorldRectangle(app, cx, cy, halfW, halfH, bodyRotation + localRotation, fillColor, fillAlpha, lineColor, lineWidth)
		return true
	end
	local vertices = W.getColliderVertices(wid, colliderID)
	if #vertices >= 3 then
		drawWorldPolygon(app, vertices, fillColor, fillAlpha, lineColor, lineWidth)
		return true
	end
	return false
end

local function drawSelectionHandles(app, minX, minY, maxX, maxY)
	local x1, y1 = Render.worldToScreen(app, minX, maxY)
	local x2, y2 = Render.worldToScreen(app, maxX, minY)
	local half = math.floor(size.handle * 0.5)
	local points = { { x1, y1 }, { x2, y1 }, { x2, y2 }, { x1, y2 } }
	for i = 1, #points do
		local hx, hy = math.floor(points[i][1]) - half, math.floor(points[i][2]) - half
		UI.rect(app.ui, hx, hy, size.handle, size.handle, px(2), V.handleFill)
		UI.strokeRect(app.ui, hx, hy, size.handle, size.handle, px(2), V.handleBorder, px(1.5))
	end
end

local function drawMarker(sx, sy, bodyType, T, radiusValue)
	if bodyType == T.Body.Type.Static then
		love.graphics.rectangle("fill", sx - radiusValue, sy - radiusValue, radiusValue * 2, radiusValue * 2)
	elseif bodyType == T.Body.Type.Kinematic then
		love.graphics.polygon("fill", sx, sy - radiusValue * 1.25, sx + radiusValue * 1.25, sy, sx, sy + radiusValue * 1.25, sx - radiusValue * 1.25, sy)
	else
		love.graphics.circle("fill", sx, sy, radiusValue)
	end
end

local function paintMarkers(app, items, first, last)
	local T, W, wid = app.T, app.T.World, app.worldID
	local ui = app.ui
	for i = first, last do
		local item = items[i]
		local x, y, rotation = item.x, item.y, item.rotation
		local bodyID, bodyType, selected = item.id, item.bodyType, item.selected
		local sx, sy = project(app, app.layout.viewport, x, y)
		local color = bodyTypeColor(bodyType, T)
		local sleeping = bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(wid, bodyID)
		if sleeping then color = V.sleeping end
		local markerRadius = selected and px(5.5) or px(4)
		if selected then
			setColor(V.selectionHalo, 0.24)
			love.graphics.setLineWidth(lines.halo)
			love.graphics.circle("line", sx, sy, markerRadius + px(7))
			color = V.selection
		end
		love.graphics.setLineWidth(lines.thin)
		setColor(theme.surface, 0.95)
		drawMarker(sx, sy, bodyType, T, markerRadius + px(1.5))
		setColor(color, 1)
		drawMarker(sx, sy, bodyType, T, markerRadius)
		love.graphics.setLineWidth(selected and px(2.5) or px(1.5))
		local dirX, dirY = math.cos(rotation), math.sin(rotation)
		love.graphics.line(sx, sy, sx + dirX * px(18), sy - dirY * px(18))
		if app.debug.ccd and W.getBodyCCD(wid, bodyID) then
			setColor(V.overlap, 1)
			love.graphics.setLineWidth(lines.thin)
			love.graphics.circle("line", sx, sy, markerRadius + px(5))
		end
		if app.debug.sleep and sleeping then
			local label = "zZ"
			local font = ui.fonts.small
			local w, h = font:getWidth(label) + px(8), font:getHeight() + px(2)
			local bx, by = math.floor(sx + px(8)), math.floor(sy - h - px(6))
			ui:rect(bx, by, w, h, radius.sm, theme.surface, 0.92)
			ui:strokeRect(bx, by, w, h, radius.sm, theme.border, lines.thin)
			ui:print(label, bx + px(4), by + px(1), theme.textMuted, "small")
		end
		if app.debug.velocities then
			local vx, vy = W.getBodyVelocity(wid, bodyID)
			if vx ~= 0 or vy ~= 0 then
				drawArrow(app, x, y, x + vx * 0.35, y + vy * 0.35, V.normal, px(1.5))
			end
		end
		if app.debug.ccd and W.getBodyCCD(wid, bodyID) then
			local vx, vy = W.getBodyVelocity(wid, bodyID)
			local fixed = W.getFixedStep(wid)
			local dt = fixed or (1 / 60)
			local minX, minY, maxX, maxY = W.getBodyAABB(wid, bodyID)
			if maxX > minX and maxY > minY and (vx ~= 0 or vy ~= 0) then
				local dx, dy = vx * dt, vy * dt
				local sx1, sy1 = Render.worldToScreen(app, math.min(minX, minX + dx), math.max(maxY, maxY + dy))
				local sx2, sy2 = Render.worldToScreen(app, math.max(maxX, maxX + dx), math.min(minY, minY + dy))
				setColor(V.overlap, 0.55)
				love.graphics.setLineWidth(lines.thin)
				love.graphics.rectangle("line", sx1, sy1, sx2 - sx1, sy2 - sy1)
				drawArrow(app, x, y, x + dx, y + dy, V.overlap, lines.thin)
			end
		end
	end
end

local function drawBodyMarkers(app, v, enabled)
	local T, W, wid = app.T, app.T.World, app.worldID
	local bounds, layer = app.renderBounds, app.markerLayer
	local count, total = 0, 0
	local items = layer.items
	local selectedID = app.selection.kind == "body" and app.selection.id
	local allowCache = not app.debug.velocities
	local static = T.Body.Type.Static
	for _, id, x, y, rotation, bodyType in W.iterateBodyPoses(wid) do
		total = total + 1
		if x >= bounds.minX and x <= bounds.maxX and y >= bounds.minY and y <= bounds.maxY then
			count = count + 1
			local item = items[count]
			if not item then
				item = {
					id = 0, bodyType = 0, fixed = false, same = false, selected = false,
					x = 0, y = 0, rotation = 0,
				}
				items[count] = item
			end
			local selected = selectedID == id
			-- Even static bodies can have an explicitly assigned velocity to display.
			local fixed = allowCache and bodyType == static
			item.same = fixed and item.fixed and item.id == id and item.selected == selected
				and item.x == x and item.y == y and item.rotation == rotation
			if not item.same then
				item.fixed, item.id, item.bodyType, item.selected = fixed, id, bodyType, selected
				item.x, item.y, item.rotation = x, y, rotation
			end
		end
	end
	layer:draw(app, v, count, paintMarkers, enabled)
	app.renderStats.bodiesDrawn, app.renderStats.bodiesTotal = count, total
	app.renderStats.cachedBodies = layer.reused
end

local function drawContacts(app)
	if not app.debug.contacts then return end
	local W, wid = app.T.World, app.worldID
	if not app.contactScratch then app.contactScratch = {} end
	local contacts = W.getContactsInto(wid, app.contactScratch)
	local ui = app.ui
	for i = 1, #contacts do
		local contact = contacts[i]
		local active = contact.solve
		local color = active and V.contactActive or V.contactIdle
		local pointRadius = px(3)
		local pxPos, pyPos
		for p = 1, #contact.points do
			local point = contact.points[p]
			local sx, sy = Render.worldToScreen(app, point.x, point.y)
			if active then
				setColor(color, 1)
				love.graphics.circle("fill", sx, sy, pointRadius)
			else
				setColor(theme.surface, 1)
				love.graphics.circle("fill", sx, sy, pointRadius + px(1))
				setColor(color, 1)
				love.graphics.setLineWidth(lines.thin)
				love.graphics.circle("line", sx, sy, pointRadius + px(1))
			end
			if not pxPos then pxPos, pyPos = point.x, point.y end
			if app.debug.featureIDs then
				local label = "f" .. tostring(point.featureID)
				local font = ui.fonts.small
				local w, h = font:getWidth(label) + px(4), font:getHeight()
				local tx, ty = math.floor(sx + px(6)), math.floor(sy + px(3))
				ui:rect(tx - px(2), ty, w, h, radius.sm, theme.surface, 0.86)
				ui:print(label, tx, ty, theme.textSecondary, "small")
			end
		end
		if app.debug.normals and pxPos then
			local length = 0.8
			drawArrow(app, pxPos, pyPos, pxPos + contact.normalX * length, pyPos + contact.normalY * length, active and V.normal or V.contactIdle, px(1.5))
		end
	end
end

local function drawDebugAABBs(app)
	local W, wid = app.T.World, app.worldID
	if not app.debug.aabb then return end
	love.graphics.setLineWidth(lines.thin)
	for _, entry in ipairs(app.renderVisibleColliders or {}) do
		local minX, minY, maxX, maxY = entry.minX, entry.minY, entry.maxX, entry.maxY
		if maxX > minX and maxY > minY then
			local x1, y1 = Render.worldToScreen(app, minX, maxY)
			local x2, y2 = Render.worldToScreen(app, maxX, minY)
			setColor(V.aabb, 0.5)
			love.graphics.rectangle("line", x1, y1, x2 - x1, y2 - y1)
		end
	end
	for _, triggerID in W.iterateTriggerIDs(wid) do
		local minX, minY, maxX, maxY = W.getTriggerAABB(wid, triggerID)
		if maxX > minX and maxY > minY and boundsIntersect(minX, minY, maxX, maxY, app.renderBounds) then
			local x1, y1 = Render.worldToScreen(app, minX, maxY)
			local x2, y2 = Render.worldToScreen(app, maxX, minY)
			setColor(V.triggerAabb, 0.6)
			love.graphics.rectangle("line", x1, y1, x2 - x1, y2 - y1)
		end
	end
end

local function drawBoundary(app)
	local T, W, wid = app.T, app.T.World, app.worldID
	local minX, minY, maxX, maxY = W.getBoundary(wid)
	if not minX then return end
	local x1, y1 = Render.worldToScreen(app, minX, maxY)
	local x2, y2 = Render.worldToScreen(app, maxX, minY)
	setColor(V.boundary, 0.85)
	love.graphics.setLineWidth(lines.normal)
	drawDashedLine(x1, y1, x2, y1)
	drawDashedLine(x2, y1, x2, y2)
	drawDashedLine(x2, y2, x1, y2)
	drawDashedLine(x1, y2, x1, y1)
	app.ui:print("World boundary", x1 + px(6), y1 + px(4), V.boundary, "small")
end

local function drawJoints(app)
	local T, W, wid = app.T, app.T.World, app.worldID
	if not wid or not W.exists(wid) then return end
	if not app.debug.joints and not (app.selection and app.selection.kind == "joint") then return end
	local JointType = T.Joint.Type
	local r = px(4)
	local function drawAnchor(sx, sy, selected)
		setColor(selected and V.selection or V.hudSurface, 1)
		love.graphics.circle("fill", sx, sy, selected and r * 1.35 or r)
		setColor(selected and V.selectionHalo or V.handleBorder, 1)
		love.graphics.setLineWidth(selected and lines.selected or lines.normal)
		love.graphics.circle("line", sx, sy, selected and r * 1.35 or r)
	end
	for _, jointID in W.iterateJointIDs(wid) do
		local selected = app.selection and app.selection.kind == "joint" and app.selection.id == jointID
		if app.debug.joints or selected then
			local ax, ay = W.getJointAnchor1(wid, jointID)
			local bx, by = W.getJointAnchor2(wid, jointID)
			local sx1, sy1 = Render.worldToScreen(app, ax, ay)
			local sx2, sy2 = Render.worldToScreen(app, bx, by)
			local jointType = W.getJointType(wid, jointID)
			local color = V.selectionHalo
			if jointType == JointType.Revolute then color = V.dynamic
			elseif jointType == JointType.Prismatic then color = V.kinematic
			elseif jointType == JointType.Weld then color = V.contactActive end
			if selected then
				setColor(V.selectionHalo, 0.35)
				love.graphics.setLineWidth(lines.halo)
				love.graphics.line(sx1, sy1, sx2, sy2)
				color = V.selection
			end
			setColor(color, 0.95)
			love.graphics.setLineWidth(selected and lines.selected or lines.normal)
			love.graphics.line(sx1, sy1, sx2, sy2)
			local mx, my = (sx1 + sx2) * 0.5, (sy1 + sy2) * 0.5
			if jointType == JointType.Weld then
				setColor(color, 1)
				love.graphics.rectangle("fill", mx - r, my - r, r * 2, r * 2)
			elseif jointType == JointType.Revolute then
				setColor(color, 1)
				love.graphics.circle("fill", mx, my, r)
			elseif jointType == JointType.Prismatic then
				setColor(color, 1)
				love.graphics.rectangle("fill", mx - r * 1.5, my - r * 0.6, r * 3, r * 1.2)
			else
				setColor(color, 1)
				love.graphics.circle("line", mx, my, r)
			end
			drawAnchor(sx1, sy1, selected)
			drawAnchor(sx2, sy2, selected)
		end
	end
end
local function drawMaterialLabels(app, v)
	if not app.debug.materials then return end
	local T, W, wid = app.T, app.T.World, app.worldID
	local ui = app.ui
	local font = ui.fonts.small
	local padX, padY = px(6), px(2)
	for _, entry in ipairs(app.renderVisibleColliders or {}) do
		local colliderID = entry.id
		local shape = W.getColliderShape(wid, colliderID)
		if shape ~= T.Shape.Type.None then
			local materialID = W.getColliderMaterial(wid, colliderID)
			local ok, materialName = pcall(T.Material.getName, materialID)
			if ok and type(materialName) == "string" and materialName ~= "" then
				local minX, minY, maxX, maxY = entry.minX, entry.minY, entry.maxX, entry.maxY
				if maxX > minX and maxY > minY then
					local sx, sy = Render.worldToScreen(app, (minX + maxX) * 0.5, (minY + maxY) * 0.5)
					local textW = font:getWidth(materialName)
					local h = font:getHeight() + padY * 2
					local w = textW + padX * 2
					local bx, by = math.floor(sx - w * 0.5), math.floor(sy - h * 0.5)
					ui:rect(bx, by, w, h, radius.sm, V.hudSurface, 0.92)
					ui:strokeRect(bx, by, w, h, radius.sm, V.hudBorder, tokens.borderWidth)
					ui:print(materialName, bx + padX, by + padY, V.hudText, "small", true)
				end
			end
		end
	end
end

local function drawHUD(app, v)
	local T, W, wid = app.T, app.T.World, app.worldID
	local ui = app.ui
	local stats = app.stats
	local pad = space.md
	local panelX = v.x + space.md
	local panelY = v.y + space.md
	local panelW = math.min(px(580), v.w - space.xl)
	local pillH = px(24)
	local smallH = ui.fonts.small:getHeight()
	local showWarning = app.sessions and #app.sessions > (app.SESSION_WARNING_THRESHOLD or 2)
	local panelH = pad * 2 + pillH + px(4) + smallH + px(2) + smallH + px(2) + smallH + (showWarning and (smallH + px(3)) or 0)
	ui:shadow(panelX, panelY, panelW, panelH, radius.lg, "sm")
	ui:rect(panelX, panelY, panelW, panelH, radius.lg, V.hudSurface, 0.96)
	ui:strokeRect(panelX, panelY, panelW, panelH, radius.lg, V.hudBorder, tokens.borderWidth)
	local contentX = panelX + pad
	local contentY = panelY + pad
	local running = app.running == true
	local statusLabel = t(running and "Running" or "Paused")
	local statusColor = running and theme.success or theme.warning
	local statusBg = running and theme.successBg or theme.warningBg
	local statusBorder = running and theme.successBorder or theme.warningBorder
	local pillW = ui.fonts.normal:getWidth(statusLabel) + px(20)
	ui:rect(contentX, contentY, pillW, pillH, radius.pill, statusBg)
	ui:strokeRect(contentX, contentY, pillW, pillH, radius.pill, statusBorder, tokens.borderWidth)
	ui:print(statusLabel, contentX + math.floor((pillW - ui.fonts.normal:getWidth(statusLabel)) * 0.5), contentY + math.floor((pillH - ui.fonts.normal:getHeight()) * 0.5), statusColor, "normal", true)
	local statsText = t("FPS %d  |  Physics %.3f ms  |  Steps %d", stats.fps or 0, stats.physicsMs or 0, stats.lastSteps or 0)
	local statsX = contentX + pillW + px(10)
	local statsMaxW = panelX + panelW - pad - statsX
	ui:print(ui:fitText(statsText, "small", statsMaxW, true), statsX, contentY + math.floor((pillH - smallH) * 0.5), V.hudSecondary, "small", true)
	local row2Y = contentY + pillH + px(4)
	local row2 = t("Bodies %d   Colliders %d   Triggers %d   Joints %d   Contacts %d   Awake %d", stats.bodyCount or 0, stats.colliderCount or 0, stats.triggerCount or 0, stats.jointCount or 0, stats.contactCount or 0, stats.awakeCount or 0)
	ui:print(ui:fitText(row2, "small", panelW - pad * 2, true), contentX, row2Y, V.hudMuted, "small", true)
	local row3Y = row2Y + smallH + px(2)
	local row3 = t("Camera (%.2f, %.2f)  |  Zoom %.1f", app.camera.x, app.camera.y, app.camera.zoom)
	ui:print(ui:fitText(row3, "small", panelW - pad * 2, true), contentX, row3Y, V.hudMuted, "small", true)
	local row4Y = row3Y + smallH + px(2)
	local mouseText = t("Mouse --")
	local msx, msy = app.mouseScreenX, app.mouseScreenY
	if msx and msy and msx >= v.x and msx <= v.x + v.w and msy >= v.y and msy <= v.y + v.h then
		local mwx, mwy = Render.screenToWorld(app, msx, msy)
		mouseText = t("Mouse (%.2f, %.2f)", mwx, mwy)
	end
	ui:print(ui:fitText(mouseText, "small", panelW - pad * 2, true), contentX, row4Y, V.hudMuted, "small", true)
	local extraY = row4Y + smallH
	if showWarning then
		local warnText = t("Warning: many worlds are open. Simulation may lag.")
		ui:print(ui:fitText(warnText, "small", panelW - pad * 2, true), contentX, extraY + px(3), theme.warning, "small", true)
		extraY = extraY + smallH + px(3)
	end
	local help = t("LMB select/drag  |  RMB/MMB pan  |  Wheel zoom  |  Space run/pause  |  S step  |  R reset  |  Del delete")
	local helpPadX = px(8)
	local helpH = smallH + px(8)
	local helpW = math.min(v.w - space.xl, ui.fonts.small:getWidth(help) + helpPadX * 2)
	local helpX = v.x + space.md
	local helpY = v.y + v.h - space.md - helpH
	ui:rect(helpX, helpY, helpW, helpH, radius.md, V.helpSurface, 0.92)
	ui:strokeRect(helpX, helpY, helpW, helpH, radius.md, V.hudBorder, tokens.borderWidth)
	local helpText = ui:fitText(help, "small", helpW - helpPadX * 2, true)
	ui:print(helpText, helpX + helpPadX, helpY + math.floor((helpH - smallH) * 0.5), V.helpText, "small", true)
end

local function paintColliders(app, items, first, last)
	local T, W, wid = app.T, app.T.World, app.worldID
	for i = first, last do
		local item = items[i]
		local id = item.id
		if item.selected then
			drawColliderShape(app, id, V.selectionHalo, nil, nil, lines.halo, item)
			drawColliderShape(app, id, V.selection, V.selectionFill, 0.24, lines.selected, item)
		else
			local color = item.overlapping and V.overlap or bodyTypeColor(item.bodyType, T)
			local sleeping = item.bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(wid, item.bodyID)
			local outline = sleeping and not item.overlapping and V.sleeping or color
			drawColliderShape(app, id, outline, color, sleeping and 0.08 or 0.16, lines.normal, item)
		end
	end
end

local function drawColliders(app, v, enabled)
	local T, W, wid = app.T, app.T.World, app.worldID
	local layer, bounds = app.colliderLayer, app.renderBounds
	local total, count = 0, 0
	local items = layer.items
	local selectedCollider = app.selection.kind == "collider" and app.selection.id
	local selectedBody = app.selection.kind == "body" and app.selection.id
	local static, rectangle = T.Body.Type.Static, T.Shape.Type.Rectangle
	local overlaps = app.triggerOverlapSets.colliders
	for _, id, x0, y0, x1, y1, bodyID, bodyType, shape, rotation in W.iterateColliderBounds(wid) do
		total = total + 1
		if bodyID and boundsIntersect(x0, y0, x1, y1, bounds) then
			count = count + 1
			local item = items[count]
			if not item then
				item = {
					id = 0, bodyType = 0, fixed = false, same = false, selected = false,
					bodyID = 0, shape = 0, minX = 0, minY = 0, maxX = 0, maxY = 0, overlapping = false,
				}
				items[count] = item
			end
			local selected = selectedCollider == id or selectedBody == bodyID
			local overlapping = overlaps[id] == true
			-- For an unrotated box the AABB is also its exact drawing geometry.
			local fixed = bodyType == static and shape == rectangle and rotation == 0
			item.same = fixed and item.fixed and item.id == id and item.bodyID == bodyID
				and item.minX == x0 and item.minY == y0 and item.maxX == x1 and item.maxY == y1
				and item.selected == selected and item.overlapping == overlapping
			if not item.same then
				item.fixed, item.id, item.bodyID, item.bodyType, item.shape = fixed, id, bodyID, bodyType, shape
				item.minX, item.minY, item.maxX, item.maxY = x0, y0, x1, y1
				item.selected, item.overlapping = selected, overlapping
			end
		end
	end
	layer:draw(app, v, count, paintColliders, enabled)
	app.renderStats.collidersDrawn, app.renderStats.collidersTotal = count, total
	app.renderStats.cachedColliders = layer.reused
end

function Render.releaseLayers(app)
	if app.colliderLayer then app.colliderLayer:release() end
	if app.markerLayer then app.markerLayer:release() end
end

function Render.drawViewport(app, useLayers)
	local W, wid = app.T.World, app.worldID
	local v = viewport(app)
	local ui = app.ui
	buildOverlapSets(app)
	if not app.colliderLayer then
		app.colliderLayer, app.markerLayer = Layer.new(), Layer.new()
		app.renderVisibleColliders = app.colliderLayer.items
	end
	love.graphics.setScissor(math.floor(v.x), math.floor(v.y), math.floor(v.w), math.floor(v.h))
	ui:rect(v.x, v.y, v.w, v.h, 0, V.background)
	drawGrid(app, v)
	drawBoundary(app)
	local wx1, wy1 = Render.screenToWorld(app, v.x, v.y)
	local wx2, wy2 = Render.screenToWorld(app, v.x + v.w, v.y + v.h)
	app.renderBounds = {
		minX = math.min(wx1, wx2) - 1,
		maxX = math.max(wx1, wx2) + 1,
		minY = math.min(wy1, wy2) - 1,
		maxY = math.max(wy1, wy2) + 1,
	}

	-- Colliders.
	local renderStats = { collidersDrawn = 0, collidersTotal = 0, triggersDrawn = 0, triggersTotal = 0, bodiesDrawn = 0, bodiesTotal = 0 }
	app.renderStats = renderStats
	drawColliders(app, v, useLayers ~= false)

	-- Triggers on top of colliders (dashed sensor outlines).
	if app.debug.triggers then
		for _, triggerID in W.iterateTriggerIDs(wid) do
			renderStats.triggersTotal = renderStats.triggersTotal + 1
			local taX0, taY0, taX1, taY1 = W.getTriggerAABB(wid, triggerID)
			if boundsIntersect(taX0, taY0, taX1, taY1, app.renderBounds) then
				renderStats.triggersDrawn = renderStats.triggersDrawn + 1
				local selected = app.selection.kind == "trigger" and app.selection.id == triggerID
				local active = triggerIsActive(app, triggerID)
				if selected then
					drawTriggerShape(app, triggerID, V.selectionHalo, 0.12, V.selectionHalo, lines.halo, active)
					drawTriggerShape(app, triggerID, V.selectionFill, 0.22, V.selection, lines.selected, active)
				else
					local lineColor = active and V.triggerActive or V.trigger
					drawTriggerShape(app, triggerID, active and V.triggerActive or V.trigger, active and 0.18 or 0.09, lineColor, lines.normal, active)
				end
			end
		end
	end

	-- Selection corner handles for the active collider or trigger.
	local selection = app.selection
	if selection.kind == "collider" and W.containsCollider(wid, selection.id) then
		local minX, minY, maxX, maxY = W.getColliderAABB(wid, selection.id)
		if maxX > minX and maxY > minY then drawSelectionHandles(app, minX, minY, maxX, maxY) end
	elseif selection.kind == "trigger" and W.containsTrigger(wid, selection.id) then
		local minX, minY, maxX, maxY = W.getTriggerAABB(wid, selection.id)
		if maxX > minX and maxY > minY then drawSelectionHandles(app, minX, minY, maxX, maxY) end
	end
	drawBodyMarkers(app, v, useLayers ~= false)
	drawDebugAABBs(app)
	drawContacts(app)
	drawJoints(app)
	drawMaterialLabels(app, v)
	drawHUD(app, v)
	love.graphics.setScissor()
end

return Render
