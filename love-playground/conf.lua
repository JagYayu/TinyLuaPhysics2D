-- LOVE configuration for the TinyLuaPhysics2D Physics Playground.
-- On Windows high-DPI displays LÖVE 11.5 ignores highdpi/usedpiscale, so the
-- process opts into DPI awareness before the window is created and all layout
-- metrics are authored in logical pixels and scaled by dpi.lua.
local BASE_WIDTH = 1440
local BASE_HEIGHT = 900
local MIN_WIDTH = 1100
local MIN_HEIGHT = 680

local function windowsDpiScale()
	local okFfi, ffi = pcall(require, "ffi")
	if not okFfi or type(ffi) ~= "table" then return 1 end
	local okUser32, user32 = pcall(ffi.load, "user32")
	if not okUser32 then return 1 end
	pcall(ffi.cdef, [[
		int SetProcessDPIAware(void);
		unsigned int GetDpiForSystem(void);
	]])
	pcall(function() user32.SetProcessDPIAware() end)
	local okDpi, dpi = pcall(function() return tonumber(user32.GetDpiForSystem()) end)
	if okDpi and dpi and dpi > 0 then
		local scale = dpi / 96
		if scale < 1 then scale = 1 end
		if scale > 4 then scale = 4 end
		return scale
	end
	return 1
end

function love.conf(t)
	local scale = windowsDpiScale()
	t.identity = "TinyLuaPhysicsPlayground"
	for _, value in ipairs(arg or {}) do
		if value == "--selftest" or value == "--smoke" then
			local nonce = tostring({}):gsub("[^%w]", "")
			t.identity = ("TLP2D-test-%d-%s"):format(os.time(), nonce)
			t.window.visible = false
			break
		end
	end
	t.version = "11.5"
	t.console = false
	t.window.title = "TinyLuaPhysics2D - Playground"
	t.window.icon = "assets/icon.png"
	t.window.width = math.floor(BASE_WIDTH * scale + 0.5)
	t.window.height = math.floor(BASE_HEIGHT * scale + 0.5)
	t.window.minwidth = math.floor(MIN_WIDTH * scale + 0.5)
	t.window.minheight = math.floor(MIN_HEIGHT * scale + 0.5)
	t.window.resizable = true
	t.window.vsync = 1
	t.window.highdpi = false
	t.modules.joystick = false
	t.modules.audio = false
	t.modules.sound = false
	t.modules.video = false
	t.modules.physics = false
end