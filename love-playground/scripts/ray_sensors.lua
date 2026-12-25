-- Raycast sensor sweep: moves the kinematic probe and casts a fan of rays.
-- Logs a throttled summary and draws every ray plus hit markers.

local W = world
local probe = nil
local angle = 0
local elapsed = 0
local hitTotal = 0
local rayTotal = 0
local rays = {}
local offsets = { -1.2, -0.9, -0.6, -0.3, 0, 0.3, 0.6, 0.9, 1.2 }
local maxDist = 15

local function findProbe()
	for _, id in ipairs(W.getBodyIDs()) do
		if W.getBodyTypeName(id) == "kinematic" then return id end
	end
	return nil
end

function update(dt)
	dt = dt or 0
	if not probe or not W.hasBody(probe) then probe = findProbe() end
	if not probe then return end
	angle = angle + dt * 0.7
	W.setBodyPosition(probe, -8.0 + math.cos(angle) * 2.2, 6.5 + math.sin(angle) * 1.3)
	elapsed = elapsed + dt
	if elapsed < 0.5 then return end
	elapsed = 0
	local px, py = W.getBodyPosition(probe)
	local hits = 0
	local bestDist = nil
	local bestKind = nil
	local bestID = nil
	for i = 1, #offsets do
		local a = angle * 0.5 + offsets[i]
		local dx, dy = math.cos(a), math.sin(a)
		local hit, dist, fraction, hx, hy, nx, ny, kind, id = W.castRayClosest(px, py, dx, dy, maxDist, -1, true, true)
		local ray = rays[i]
		if not ray then ray = {}; rays[i] = ray end
		ray[1], ray[2] = px, py
		if hit then
			hits = hits + 1
			ray[3], ray[4], ray[5], ray[6] = hx, hy, kind, id
			if not bestDist or dist < bestDist then
				bestDist, bestKind, bestID = dist, kind, id
			end
		else
			ray[3], ray[4], ray[5], ray[6] = px + dx * maxDist, py + dy * maxDist, nil, nil
		end
	end
	rayTotal = rayTotal + #offsets
	hitTotal = hitTotal + hits
	local nearest = "none"
	if bestDist then nearest = tostring(bestKind) .. " #" .. tostring(bestID) .. " at " .. string.format("%.2f", bestDist) end
	log(string.format("raycast sweep: %d rays, %d hits, nearest %s, sensors test=%s", #offsets, hits, nearest, tostring(W.testRay(px, py, 0, -1, maxDist, -1, true, true))))
end

function render()
	for i = 1, #offsets do
		local ray = rays[i]
		if ray and ray[3] then
			local color = ray[5] and "#f97316" or "#94a3b8"
			draw.line(ray[1], ray[2], ray[3], ray[4], color, ray[5] and 0.045 or 0.025)
			if ray[5] then draw.circle(ray[3], ray[4], 0.12, "#f97316", true) end
		end
	end
	local line = string.format("ray_sensors: %d rays, %d hits total, %d rays", #offsets, hitTotal, rayTotal)
	draw.text(line, -10.5, 10.2, 0.36, "#0f766e")
end
