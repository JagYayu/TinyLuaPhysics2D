-- DPI scaling helper: keep LOVE's window pixel-exact on high-DPI Windows displays.
-- conf.lua calls SetProcessDPIAware before the window is created; this module
-- reads the same system DPI so layout, fonts and input share one scale factor.
local DPI = { scale = 1 }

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

DPI.scale = windowsDpiScale()

function DPI.px(value)
	return math.floor(value * DPI.scale + 0.5)
end

return DPI