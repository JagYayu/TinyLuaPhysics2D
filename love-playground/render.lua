-- Viewport renderer: shapes, grid, selection, debug overlays and HUD.
local Layout = require("layout")
local UITheme = require("ui").theme

local Render = {}

local function viewport(app)
	local width, height = love.graphics.getDimensions()
	return Layout.compute(width, height).viewport
end

function Render.worldToScreen(app, wx, wy)
	local v = viewport(app)
	local zoom = app.camera.zoom
	return v.x + v.w * 0.5 + (wx - app.camera.x) * zoom,
		v.y + v.h * 0.5 - (wy - app.camera.y) * zoom
end

function Render.screenToWorld(app, sx, sy)
	local v = viewport(app)
	local zoom = app.camera.zoom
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

local function drawWorldPolygon(app, vertices, fillColor, lineColor, lineWidth)
	local points = {}
	for i = 1, #vertices do
		local sx, sy = Render.worldToScreen(app, vertices[i][1], vertices[i][2])
		points[#points + 1] = sx
		points[#points + 1] = sy
	end
	if #points < 6 then return end
	if fillColor then
		setColor(fillColor, fillColor[4] or 0.32)
		love.graphics.polygon("fill", points)
	end
	if lineColor then
		setColor(lineColor, lineColor[4] or 1)
		love.graphics.setLineWidth(lineWidth or 2)
		love.graphics.polygon("line", points)
	end
end

local function drawWorldCircle(app, cx, cy, radius, fillColor, lineColor, lineWidth)
	local sx, sy = Render.worldToScreen(app, cx, cy)
	local r = math.max(2, radius * app.camera.zoom)
	if fillColor then
		setColor(fillColor, fillColor[4] or 0.32)
		love.graphics.circle("fill", sx, sy, r)
	end
	if lineColor then
		setColor(lineColor, lineColor[4] or 1)
		love.graphics.setLineWidth(lineWidth or 2)
		love.graphics.circle("line", sx, sy, r)
	end
end

local function drawDashedLine(x1, y1, x2, y2, dash, gap)
	local dx, dy = x2 - x1, y2 - y1
	local length = math.sqrt(dx * dx + dy * dy)
	if length <= 0 then return end
	dash, gap = dash or 6, gap or 4
	local nx, ny = dx / length, dy / length
	local pos = 0
	while pos < length do
		local stop = math.min(pos + dash, length)
		love.graphics.line(x1 + nx * pos, y1 + ny * pos, x1 + nx * stop, y1 + ny * stop)
		pos = stop + gap
	end
end

local function drawArrow(app, wx1, wy1, wx2, wy2, color, width)
	local x1, y1 = Render.worldToScreen(app, wx1, wy1)
	local x2, y2 = Render.worldToScreen(app, wx2, wy2)
	setColor(color, color[4] or 1)
	love.graphics.setLineWidth(width or 2)
	love.graphics.line(x1, y1, x2, y2)
	local dx, dy = x2 - x1, y2 - y1
	local length = math.sqrt(dx * dx + dy * dy)
	if length < 1 then return end
	local angle = math.atan2(dy, dx)
	local head = 8
	love.graphics.line(x2, y2, x2 - head * math.cos(angle - 0.45), y2 - head * math.sin(angle - 0.45))
	love.graphics.line(x2, y2, x2 - head * math.cos(angle + 0.45), y2 - head * math.sin(angle + 0.45))
end

local function drawGrid(app, v)
	if not app.debug.grid then return end
	local zoom = app.camera.zoom
	local step = 1
	while step * zoom < 26 do step = step * 2 end
	while step * zoom > 96 do step = step * 0.5 end
	local worldLeft, worldTop = Render.screenToWorld(app, v.x, v.y)
	local worldRight, worldBottom = Render.screenToWorld(app, v.x + v.w, v.y + v.h)
	local startX = math.floor(worldLeft / step) * step
	local startY = math.floor(worldBottom / step) * step
	love.graphics.setLineWidth(1)
	local x = startX
	local guard = 0
	while x <= worldRight + step and guard < 400 do
		local sx = Render.worldToScreen(app, x, 0)
		if math.abs(x) < step * 0.001 then setColor(UITheme.accent, 0.28) else setColor(UITheme.border, 0.45) end
		love.graphics.line(sx, v.y, sx, v.y + v.h)
		x = x + step
		guard = guard + 1
	end
	local y = startY
	guard = 0
	while y <= worldTop + step and guard < 400 do
		local sy = Render.worldToScreen(app, 0, y)
		if math.abs(y) < step * 0.001 then setColor(UITheme.accent, 0.28) else setColor(UITheme.border, 0.45) end
		love.graphics.line(v.x, sy, v.x + v.w, sy)
		y = y + step
		guard = guard + 1
	end
end

local function bodyTypeColor(bodyType, T)
	if bodyType == T.Body.Type.Static then return { 0.55, 0.63, 0.73, 1 } end
	if bodyType == T.Body.Type.Kinematic then return { 0.95, 0.63, 0.25, 1 } end
	return { 0.29, 0.78, 0.83, 1 }
end

local function hasTriggerOverlap(app, colliderID)
	for key in pairs(app.overlaps.trigger) do
		local id = tonumber(string.match(key, ":(%d+)$"))
		if id == colliderID then return true end
	end
	return false
end

local function triggerIsActive(app, triggerID)
	local prefix = tostring(triggerID) .. ":"
	for key in pairs(app.overlaps.trigger) do
		if string.sub(key, 1, #prefix) == prefix then return true end
	end
	return false
end

local function drawTriggerShape(app, triggerID, color, lineColor, lineWidth)
	local T, W, wid = app.T, app.T.World, app.worldID
	local bodyID = W.getTriggerBody(wid, triggerID)
	if not bodyID or bodyID == 0 then return false end
	local shape = W.getTriggerShape(wid, triggerID)
	if shape == T.Shape.Type.None then return false end
	if shape == T.Shape.Type.Circle then
		local radius = W.getTriggerRadius(wid, triggerID)
		if radius > 0 then
			local bx, by = W.getBodyPosition(wid, bodyID)
			local rotation = W.getBodyRotation(wid, bodyID)
			local lx, ly = W.getTriggerLocalPosition(wid, triggerID)
			local rotationLocal = W.getTriggerLocalRotation(wid, triggerID)
			local cx, cy = worldTransform(bx, by, rotation, lx, ly)
			drawWorldCircle(app, cx, cy, radius, color, lineColor, lineWidth)
			return true
		end
	else
		local vertices = W.getTriggerVertices(wid, triggerID)
		if #vertices >= 3 then
			drawWorldPolygon(app, vertices, color, lineColor, lineWidth)
			return true
		end
	end
	return false
end

local function drawColliderShape(app, colliderID, color, fillColor, lineWidth)
	local T, W, wid = app.T, app.T.World, app.worldID
	local bodyID = W.getColliderBody(wid, colliderID)
	if not bodyID or bodyID == 0 then return false end
	local shape = W.getColliderShape(wid, colliderID)
	if shape == T.Shape.Type.None then return false end
	if shape == T.Shape.Type.Circle then
		local radius = W.getColliderRadius(wid, colliderID)
		if radius <= 0 then return false end
		local bx, by = W.getBodyPosition(wid, bodyID)
		local rotation = W.getBodyRotation(wid, bodyID)
		local lx, ly = W.getColliderLocalPosition(wid, colliderID)
		local cx, cy = worldTransform(bx, by, rotation, lx, ly)
		drawWorldCircle(app, cx, cy, radius, fillColor, color, lineWidth)
		return true
	else
		local vertices = W.getColliderVertices(wid, colliderID)
		if #vertices >= 3 then
			drawWorldPolygon(app, vertices, fillColor, color, lineWidth)
			return true
		end
	end
	return false
end

local function drawBodyMarkers(app)
	local T, W, wid = app.T, app.T.World, app.worldID
	local zoom = app.camera.zoom
	for _, bodyID in W.iterateBodyIDs(wid) do
		local x, y = W.getBodyPosition(wid, bodyID)
		local rotation = W.getBodyRotation(wid, bodyID)
		local sx, sy = Render.worldToScreen(app, x, y)
		local bodyType = W.getBodyType(wid, bodyID)
		local color = bodyTypeColor(bodyType, T)
		local selected = app.selection.kind == "body" and app.selection.id == bodyID
		local sleeping = bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(wid, bodyID)
		if sleeping then color = { 0.42, 0.46, 0.52, 1 } end
		setColor(selected and UITheme.yellow or color, 0.95)
		love.graphics.setLineWidth(selected and 3 or 2)
		local radius = selected and 6 or 4
		love.graphics.circle("fill", sx, sy, radius)
		local dirX, dirY = math.cos(rotation), math.sin(rotation)
		love.graphics.line(sx, sy, sx + dirX * 18, sy - dirY * 18)
		if app.debug.ccd and W.getBodyCCD(wid, bodyID) then
			setColor(UITheme.red, 0.95)
			love.graphics.circle("line", sx, sy, radius + 4)
		end
		if app.debug.sleep and sleeping then
			local ui = app.ui
			ui:print("zZ", sx + 8, sy - 16, UITheme.yellow, "small")
		end
		if app.debug.velocities then
			local vx, vy = W.getBodyVelocity(wid, bodyID)
			if vx ~= 0 or vy ~= 0 then
				drawArrow(app, x, y, x + vx * 0.35, y + vy * 0.35, UITheme.green, 2)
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
				setColor(UITheme.red, 0.55)
				love.graphics.setLineWidth(1)
				love.graphics.rectangle("line", sx1, sy1, sx2 - sx1, sy2 - sy1)
				drawArrow(app, x, y, x + dx, y + dy, UITheme.red, 1)
			end
		end
	end
end

local function drawContacts(app)
	if not app.debug.contacts then return end
	local W, wid = app.T.World, app.worldID
	local contacts = W.getContacts(wid)
	local ui = app.ui
	for i = 1, #contacts do
		local contact = contacts[i]
		local active = contact.solve
		local color = active and UITheme.yellow or UITheme.dim
		local px, py
		for p = 1, #contact.points do
			local point = contact.points[p]
			local sx, sy = Render.worldToScreen(app, point.x, point.y)
			setColor(color, active and 1 or 0.6)
			love.graphics.circle("fill", sx, sy, 3)
			if not px then px, py = point.x, point.y end
			if app.debug.featureIDs then
				ui:print("f" .. tostring(point.featureID), sx + 5, sy + 4, UITheme.accent, "small")
			end
		end
		if app.debug.normals and px then
			local length = 0.8
			drawArrow(app, px, py, px + contact.normalX * length, py + contact.normalY * length, active and UITheme.green or UITheme.dim, 2)
		end
	end
end

local function drawDebugAABBs(app)
	local W, wid = app.T.World, app.worldID
	if app.debug.aabb then
		love.graphics.setLineWidth(1)
		for _, colliderID in W.iterateColliderIDs(wid) do
			local minX, minY, maxX, maxY = W.getColliderAABB(wid, colliderID)
			if maxX > minX and maxY > minY then
				local x1, y1 = Render.worldToScreen(app, minX, maxY)
				local x2, y2 = Render.worldToScreen(app, maxX, minY)
				setColor(UITheme.accent, 0.42)
				love.graphics.rectangle("line", x1, y1, x2 - x1, y2 - y1)
			end
		end
		for _, triggerID in W.iterateTriggerIDs(wid) do
			local minX, minY, maxX, maxY = W.getTriggerAABB(wid, triggerID)
			if maxX > minX and maxY > minY then
				local x1, y1 = Render.worldToScreen(app, minX, maxY)
				local x2, y2 = Render.worldToScreen(app, maxX, minY)
				setColor(UITheme.magenta, 0.45)
				love.graphics.rectangle("line", x1, y1, x2 - x1, y2 - y1)
			end
		end
	end
end

local function drawBoundary(app)
	local T, W, wid = app.T, app.T.World, app.worldID
	local minX, minY, maxX, maxY = W.getBoundary(wid)
	if not minX then return end
	local x1, y1 = Render.worldToScreen(app, minX, maxY)
	local x2, y2 = Render.worldToScreen(app, maxX, minY)
	setColor(UITheme.red, 0.8)
	love.graphics.setLineWidth(2)
	drawDashedLine(x1, y1, x2, y1)
	drawDashedLine(x2, y1, x2, y2)
	drawDashedLine(x2, y2, x1, y2)
	drawDashedLine(x1, y2, x1, y1)
	app.ui:print("World boundary", x1 + 6, y1 + 4, UITheme.red, "small")
end

local function drawHUD(app, v)
	local T, W, wid = app.T, app.T.World, app.worldID
	local ui = app.ui
	local stats = app.stats
	local panelW, panelH = 470, 60
	setColor({ 0.05, 0.065, 0.082, 1 }, 0.82)
	love.graphics.rectangle("fill", v.x + 10, v.y + 10, panelW, panelH, 4, 4)
	setColor(UITheme.border, 0.9)
	love.graphics.setLineWidth(1)
	love.graphics.rectangle("line", v.x + 10, v.y + 10, panelW, panelH, 4, 4)
	ui:print(string.format("v%s %s | FPS %d | physics %.3f ms | steps %d", T.version, app.engineName, stats.fps or 0, stats.physicsMs or 0, stats.lastSteps or 0), v.x + 18, v.y + 15, UITheme.text, "small")
	ui:print(string.format("Bodies %d  Colliders %d  Triggers %d  Contacts %d  Awake %d", stats.bodyCount or 0, stats.colliderCount or 0, stats.triggerCount or 0, stats.contactCount or 0, stats.awakeCount or 0), v.x + 18, v.y + 31, UITheme.muted, "small")
	ui:print(string.format("Tool: %s | Camera (%.2f, %.2f) zoom %.1f | %s %.2fx", app.tool == "rotate" and "rotate" or "move", app.camera.x, app.camera.y, app.camera.zoom, app.running and "running" or "paused", app.timeScale), v.x + 18, v.y + 47, UITheme.muted, "small")
	setColor(UITheme.text, 1)
	love.graphics.setColor(0.6, 0.65, 0.72, 0.75)
	love.graphics.setFont(ui.fonts.small)
	local help = "LMB select/drag | RMB/MMB pan | Wheel zoom | Space run | S step | R reset | Del delete"
	love.graphics.print(help, v.x + 12, v.y + v.h - 18)
	love.graphics.setColor(1, 1, 1, 1)
end

function Render.drawViewport(app)
	local T, W, wid = app.T, app.T.World, app.worldID
	local v = viewport(app)
	local ui = app.ui
	love.graphics.setScissor(v.x, v.y, v.w, v.h)
	love.graphics.setColor(0.071, 0.086, 0.106, 1)
	love.graphics.rectangle("fill", v.x, v.y, v.w, v.h)
	drawGrid(app, v)
	drawBoundary(app)

	-- Colliders.
	for _, colliderID in W.iterateColliderIDs(wid) do
		local bodyID = W.getColliderBody(wid, colliderID)
		if bodyID and bodyID ~= 0 then
			local bodyType = W.getBodyType(wid, bodyID)
			local color = bodyTypeColor(bodyType, T)
			local sleeping = bodyType == T.Body.Type.Dynamic and not W.isBodyAwake(wid, bodyID)
			if sleeping then color = { 0.40, 0.45, 0.52, 1 } end
			local selected = (app.selection.kind == "collider" and app.selection.id == colliderID)
				or (app.selection.kind == "body" and app.selection.id == bodyID)
			local overlapping = hasTriggerOverlap(app, colliderID)
			local lineColor = selected and UITheme.yellow or (overlapping and UITheme.magenta or color)
			local fillColor = { color[1], color[2], color[3], sleeping and 0.22 or 0.32 }
			if selected then fillColor = { UITheme.yellow[1], UITheme.yellow[2], UITheme.yellow[3], 0.36 } end
			drawColliderShape(app, colliderID, lineColor, fillColor, selected and 3 or 2)
		end
	end

	-- Triggers on top of colliders (sensor outlines).
	if app.debug.triggers then
		for _, triggerID in W.iterateTriggerIDs(wid) do
			local selected = app.selection.kind == "trigger" and app.selection.id == triggerID
			local active = triggerIsActive(app, triggerID)
			local lineColor = selected and UITheme.yellow or (active and UITheme.orange or UITheme.magenta)
			local fill = { UITheme.magenta[1], UITheme.magenta[2], UITheme.magenta[3], active and 0.26 or 0.13 }
			drawTriggerShape(app, triggerID, fill, lineColor, selected and 3 or 2)
		end
	end

	drawBodyMarkers(app)
	drawDebugAABBs(app)
	drawContacts(app)
	drawHUD(app, v)
	love.graphics.setScissor()
end

return Render
