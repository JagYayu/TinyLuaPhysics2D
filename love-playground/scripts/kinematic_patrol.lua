-- Moves every kinematic body back and forth around its starting position.
-- Mount this on a world that contains a Kinematic body.
local elapsed = 0
local bodies = {}

function update(dt)
	elapsed = elapsed + dt
	if #bodies == 0 then
		for _, id in ipairs(world.getBodyIDs()) do
			if world.getBodyType(id) == world.BodyType.Kinematic then
				local x, y = world.getBodyPosition(id)
				bodies[#bodies + 1] = { id = id, x = x, y = y, rotation = world.getBodyRotation(id) }
			end
		end
	end
	for i = 1, #bodies do
		local b = bodies[i]
		if world.hasBody(b.id) then
			local dx = math.sin(elapsed * 1.5) * 2
			world.setBodyPosition(b.id, b.x + dx, b.y)
			world.setBodyRotation(b.id, b.rotation + dx * 0.15)
			world.setBodyVelocity(b.id, math.cos(elapsed * 1.5) * 3, 0)
			world.setBodyAngularVelocity(b.id, math.cos(elapsed * 1.5) * 0.45)
		end
	end
end

function render()
	draw.text("kinematic_patrol: " .. tostring(#bodies) .. " bodies", -9, 10.2, 0.38, "#2563eb")
end
