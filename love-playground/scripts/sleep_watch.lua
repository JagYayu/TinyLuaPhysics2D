-- sleep_watch.lua: manual sleep monitor example (mount from the Script editor).
-- Collider/trigger stay callbacks skip sleeping pairs by default. This script
-- polls body awake state once per update, logs transitions, and draws a HUD badge.
-- Copy this pattern to run custom realtime logic for sleeping objects yourself.

local seen = {}
local awakeCount = 0
local totalCount = 0
local lastChange = "none"

local function refresh()
	awakeCount = 0
	totalCount = 0
	for _, id in ipairs(world.getBodyIDs()) do
		if world.getBodyType(id) == world.BodyType.Dynamic then
			totalCount = totalCount + 1
			local awake = world.isBodyAwake(id)
			if awake then awakeCount = awakeCount + 1 end
			local was = seen[id]
			if was == nil then
				seen[id] = awake
			elseif was ~= awake then
				seen[id] = awake
				lastChange = (awake and "woke #" or "slept #") .. tostring(id)
				world.log(lastChange)
			end
		end
	end
	-- forget removed bodies so recycled IDs start fresh
	for id in pairs(seen) do
		if not world.hasBody(id) then seen[id] = nil end
	end
end

function update(dt)
	refresh()
end

function render()
	draw.text("sleep_watch  awake " .. tostring(awakeCount) .. "/" .. tostring(totalCount), -6, -4.6, 12, "#2563eb")
	draw.text("last: " .. lastChange, -6, -4.2, 10, "#64748b")
end
