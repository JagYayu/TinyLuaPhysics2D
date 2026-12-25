-- Dev-only compatibility shim for the pre-0.7 regression suites. It maps the
-- removed body-shape/material shortcut APIs onto one implicit attached collider
-- per body so old physics regressions stay meaningful. New tests must not load
-- this file and must exercise the real Collider/Trigger APIs.
local T = ...
local World = T.World
local firstCollider = {}

local function ensureCollider(worldID, bodyID)
	local worldMap = firstCollider[worldID]
	if not worldMap then
		worldMap = {}
		firstCollider[worldID] = worldMap
	end
	local colliderID = worldMap[bodyID]
	if colliderID and World.containsCollider(worldID, colliderID) then
		return colliderID
	end
	colliderID = World.createCollider(worldID)
	World.setColliderBody(worldID, colliderID, bodyID)
	worldMap[bodyID] = colliderID
	return colliderID
end

local function wrapFactory(name)
	local original = World[name]
	World[name] = function(worldID, ...)
		local bodyID = original(worldID, ...)
		ensureCollider(worldID, bodyID)
		return bodyID
	end
end
wrapFactory("createStaticBody")
wrapFactory("createKinematicBody")
wrapFactory("createDynamicBody")

function World.setBodyShapeCircle(worldID, bodyID, radius)
	World.setColliderShapeCircle(worldID, ensureCollider(worldID, bodyID), radius)
end
function World.setBodyShapeRectangle(worldID, bodyID, width, height)
	World.setColliderShapeRectangle(worldID, ensureCollider(worldID, bodyID), width, height)
end
function World.setBodyShapePolygon(worldID, bodyID, vertices)
	World.setColliderShapePolygon(worldID, ensureCollider(worldID, bodyID), vertices)
end
function World.setBodyShape(worldID, bodyID, shape, shapeData)
	World.setColliderShape(worldID, ensureCollider(worldID, bodyID), shape, shapeData)
end
function World.getBodyShape(worldID, bodyID)
	return World.getColliderShape(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyShapeData(worldID, bodyID)
	return World.getColliderShapeData(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyRadius(worldID, bodyID)
	return World.getColliderRadius(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyVertices(worldID, bodyID)
	return World.getColliderVertices(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyShapeRadiusOrVertices(worldID, bodyID)
	return World.getColliderShapeRadiusOrVertices(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyData(worldID, bodyID)
	-- Validate the body through a raw accessor before lazily resolving its collider.
	World.getBodyPosition(worldID, bodyID)
	return World.getColliderShapeData(worldID, ensureCollider(worldID, bodyID))
end
function World.getBodyMaterial(worldID, bodyID)
	return World.getColliderMaterial(worldID, ensureCollider(worldID, bodyID))
end
function World.setBodyMaterial(worldID, bodyID, material)
	World.setColliderMaterial(worldID, ensureCollider(worldID, bodyID), material)
end
function World.getSolverIterations(worldID)
	return World.getVelocityIterations(worldID)
end
function World.setSolverIterations(worldID, iterations)
	World.setVelocityIterations(worldID, iterations)
end

if T.WorldObject then
	function T.WorldObject:getSolverIterations()
		return T.World.getVelocityIterations(self._worldID)
	end
	function T.WorldObject:setSolverIterations(iterations)
		T.World.setVelocityIterations(self._worldID, iterations)
	end
	local function bodyCollider(self, create)
		local worldID = self._world._worldID
		local bodyID = self._bodyID
		if create then
			return ensureCollider(worldID, bodyID)
		end
		local worldMap = firstCollider[worldID]
		local colliderID = worldMap and worldMap[bodyID]
		if colliderID and T.World.containsCollider(worldID, colliderID) then
			return colliderID
		end
		return nil
	end
	function T.BodyObject:setShapeCircle(radius)
		T.World.setColliderShapeCircle(self._world._worldID, bodyCollider(self, true), radius)
	end
	function T.BodyObject:setShapeRectangle(width, height)
		T.World.setColliderShapeRectangle(self._world._worldID, bodyCollider(self, true), width, height)
	end
	function T.BodyObject:setShapePolygon(vertices)
		T.World.setColliderShapePolygon(self._world._worldID, bodyCollider(self, true), vertices)
	end
	function T.BodyObject:getShape()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return T.Shape.Type.None end
		return T.World.getColliderShape(self._world._worldID, colliderID)
	end
	function T.BodyObject:getShapeData()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return 0 end
		return T.World.getColliderShapeData(self._world._worldID, colliderID)
	end
	function T.BodyObject:getRadius()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return 0 end
		return T.World.getColliderRadius(self._world._worldID, colliderID)
	end
	function T.BodyObject:getVertices()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return {} end
		return T.World.getColliderVertices(self._world._worldID, colliderID)
	end
	function T.BodyObject:getRadiusOrVertices()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return {} end
		return T.World.getColliderShapeRadiusOrVertices(self._world._worldID, colliderID)
	end
	function T.BodyObject:getMaterial()
		local colliderID = bodyCollider(self, false)
		if not colliderID then return T.Collider.DefaultMaterial or 0 end
		return T.World.getColliderMaterial(self._world._worldID, colliderID)
	end
	function T.BodyObject:setMaterial(material)
		T.World.setColliderMaterial(self._world._worldID, bodyCollider(self, true), material)
	end
end
return true
