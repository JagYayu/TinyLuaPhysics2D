-- Cross-platform directory opening helpers used by the Physics Playground.
-- Windows uses ShellExecuteW directly with UTF-16 paths so explorer.exe is
-- never invoked through cmd.exe, which avoids native error dialogs and does
-- not depend on the console code page.
local Platform = {}

local function osName()
	if love and love.system and love.system.getOS then
		return love.system.getOS() or "Windows"
	end
	return "Windows"
end

local function buildCommand(path)
	local name = osName()
	if name == "Windows" then
		return string.format('explorer.exe "%s"', tostring(path):gsub("/", "\\"))
	elseif name == "OS X" then
		return string.format('open "%s"', tostring(path))
	end
	return string.format('xdg-open "%s"', tostring(path))
end

local function openWindows(path)
	local okFfi, ffi = pcall(require, "ffi")
	if not okFfi then return false, "FFI is unavailable" end
	pcall(ffi.cdef, [[
		intptr_t ShellExecuteW(void* hwnd, const uint16_t* operation, const uint16_t* file, const uint16_t* parameters, const uint16_t* directory, int showCmd);
		int MultiByteToWideChar(unsigned int codePage, unsigned long flags, const char* input, int inputLength, uint16_t* output, int outputLength);
	]])
	local function wide(text)
		local needed = ffi.C.MultiByteToWideChar(65001, 0, text, -1, nil, 0)
		if needed <= 0 then return nil end
		local buffer = ffi.new("uint16_t[?]", needed)
		if ffi.C.MultiByteToWideChar(65001, 0, text, -1, buffer, needed) <= 0 then return nil end
		return buffer
	end
	local op = wide("open")
	local file = wide(path)
	if not op or not file then return false, "path could not be converted to UTF-16" end
	local ok, result = pcall(function()
		return ffi.C.ShellExecuteW(nil, op, file, nil, nil, 1)
	end)
	if not ok then return false, tostring(result) end
	local code = tonumber(result) or 0
	if code <= 32 then
		return false, string.format("ShellExecuteW failed (code %d)", code)
	end
	return true
end

function Platform.commandFor(path)
	return buildCommand(path)
end

-- Opens a directory with the platform opener. opts.dryRun returns the
-- descriptive command without opening. opts.opener receives (command, path)
-- and may return false to report failure. On Windows the default opener is
-- ShellExecuteW; elsewhere the command is run with os.execute.
function Platform.openDirectory(path, opts)
	opts = opts or {}
	local command = buildCommand(path)
	if opts.dryRun then return true, command, path end
	if opts.opener then
		local ok, result = pcall(opts.opener, command, path)
		if not ok then return false, tostring(result), command end
		if result == false then return false, "opener failed", command end
		return true, command, path
	end
	local name = osName()
	if name == "Windows" then
		local ok, err = openWindows(path)
		if not ok then return false, tostring(err), command end
		return true, command, path
	end
	local ok, result = pcall(os.execute, command)
	if not ok then return false, tostring(result), command end
	if result == true or result == 0 then return true, command, path end
	return false, "command failed", command
end

return Platform
