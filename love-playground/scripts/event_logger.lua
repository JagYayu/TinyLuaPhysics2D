-- Logs collision and trigger callbacks; useful as a template for event scripts.
local colliderBegins = 0
local colliderEnds = 0
local triggerBegins = 0

function update(dt)
end

function render()
	draw.text("events: C+ " .. colliderBegins .. "  C- " .. colliderEnds .. "  T+ " .. triggerBegins, -9, 9.5, 0.38, "#0f766e")
end

function colliderBegin(e)
	colliderBegins = colliderBegins + 1
	log("colliderBegin C" .. e.colliderID1 .. " <-> C" .. e.colliderID2)
end

function collider()
end

function colliderEnd(e)
	colliderEnds = colliderEnds + 1
	log("colliderEnd C" .. e.colliderID1 .. " <-> C" .. e.colliderID2)
end

function triggerBegin(e)
	triggerBegins = triggerBegins + 1
	log("triggerBegin T" .. e.triggerID .. " <-> C" .. e.colliderID)
end

function trigger()
end

function triggerEnd(e)
	log("triggerEnd T" .. e.triggerID .. " <-> C" .. e.colliderID)
end
