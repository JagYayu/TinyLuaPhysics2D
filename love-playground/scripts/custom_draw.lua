-- Minimal custom renderer: draws a marker at the world origin and a circle.
local angle = 0

function update(dt)
	angle = angle + (dt or 0) * 0.8
end

function render()
	draw.line(-1, 0, 1, 0, "#2563eb", 0.03)
	draw.line(0, -1, 0, 1, "#2563eb", 0.03)
	draw.circle(math.cos(angle) * 1.2, math.sin(angle) * 1.2, 0.18, "#f97316", true)
	draw.text("custom_draw", -9, 9, 0.38, "#334155")
end
