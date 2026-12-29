-- Registry changes are staged separately from the world's atomic deserialize.
-- A user export cannot serve as rollback storage: it omits excluded objects.
local Scene = {}

function Scene.registries(T)
	return { material = T.Material.serialize(), shape = T.Shape.serialize(), layer = T.Layer.serialize() }
end

local function apply(T, data, replace)
	if replace then
		T.Material.reset(true)
		T.Shape.reset()
		T.Layer.reset()
	end
	T.Material.deserialize(data.material)
	T.Shape.deserialize(data.shape)
	T.Layer.deserialize(data.layer)
end

function Scene.restore(T, w, data, flags, replace)
	if flags == 1 then return T.World.deserialize(w, data.world, flags) end
	local previous = Scene.registries(T)
	local ok, result = pcall(function()
		apply(T, data, replace)
		return T.World.deserialize(w, data.world, flags)
	end)
	if not ok then
		apply(T, previous, true)
		error(result, 0)
	end
	return result
end

function Scene.validate(T, buffer)
	local w = T.World.create()
	local ok, err = pcall(T.World.deserialize, w, buffer, 31)
	T.World.destroy(w)
	if not ok then error(err, 0) end
end

function Scene.migrate(from, id, to)
	local world = from.World
	local data = Scene.registries(from)
	data.world = world.serialize(id, 31)
	local target = to.World.create()
	Scene.restore(to, target, data, 31, true)
	local function count(W, w, key)
		local n = 0
		for _ in W[key](w) do n = n + 1 end
		return n
	end
	for _, key in ipairs({ "iterateBodyIDs", "iterateColliderIDs", "iterateTriggerIDs", "iterateJointIDs" }) do
		if count(world, id, key) ~= count(to.World, target, key) then
			error("Cannot switch engine while objects are excluded from serialization", 0)
		end
	end
	return target
end

return Scene
