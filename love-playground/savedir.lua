-- Configurable filesystem storage for the Physics Playground.
-- Slots and exported themes are written directly through Lua's file API so a
-- user-chosen writable directory works even if LOVE's default save location is
-- blocked. The currently selected root is persisted in playground_settings.json.
local Json = require("json")

local Savedir = {}
Savedir.DEFAULT_UI_SCALE = 1
Savedir.MIN_UI_SCALE = 0.75
Savedir.MAX_UI_SCALE = 1.5
Savedir.configFileName = "playground_settings.json"

local state = {
	root = nil,
	defaultRoot = nil,
	customRoot = nil,
	cliOverride = false,
	rootWritable = false,
	uiScale = Savedir.DEFAULT_UI_SCALE,
	config = { saveDir = nil, uiScale = Savedir.DEFAULT_UI_SCALE },
	configPathOverride = nil,
	sourceConfigPath = nil,
	saveConfigPath = nil,
	configFile = nil,
}

Savedir.state = state

local function trim(text)
	return (tostring(text or ""):gsub("^%s+", ""):gsub("%s+$", ""))
end

local function isWindows()
	return love.system and love.system.getOS and love.system.getOS() == "Windows"
end

function Savedir.join(root, rel)
	if not rel or rel == "" then return root end
	rel = tostring(rel):gsub("^[\\/]+", "")
	if root:sub(-1) == "/" or root:sub(-1) == "\\" then return root .. rel end
	return root .. "/" .. rel
end

function Savedir.normalizePath(text)
	if type(text) ~= "string" then return nil, "path must be a string" end
	local value = trim(text)
	if #value >= 2 and ((value:sub(1, 1) == '"' and value:sub(-1) == '"') or (value:sub(1, 1) == "'" and value:sub(-1) == "'")) then
		value = value:sub(2, -2)
	end
	if value == "" then return nil, "path is empty" end
	if value:find("[%z\1-\31\127]") or value:find('"', 1, true) then
		return nil, "path contains unsupported characters"
	end
	local absolute = value:match("^[A-Za-z]:[\\/]") or value:match("^\\\\") or value:match("^//") or value:sub(1, 1) == "/"
	if not absolute then return nil, "path must be absolute" end
	-- Remove trailing separators except for a filesystem root.
	while #value > 1 and (value:sub(-1) == "/" or value:sub(-1) == "\\") do
		if value:match("^[A-Za-z]:[\\/]$") then break end
		value = value:sub(1, -2)
	end
	if value == "" then return nil, "path is empty" end
	return value
end

local probeCounter = 0

local function probeWritable(path)
	if type(path) ~= "string" or path == "" then return false, "directory path is empty" end
	probeCounter = probeCounter + 1
	local probe = Savedir.join(path, string.format(".tlp_write_%d_%d", os.time(), probeCounter))
	local file = io.open(probe, "wb")
	if not file then return false, "cannot create files in " .. tostring(path) end
	local written = file:write("ok")
	file:close()
	os.remove(probe)
	if not written then return false, "cannot write files in " .. tostring(path) end
	return true
end

local function ensureDirectoryWindows(path)
	local okFfi, ffi = pcall(require, "ffi")
	if not okFfi then return false end
	pcall(ffi.cdef, [[
		int MultiByteToWideChar(unsigned int CodePage, unsigned long dwFlags, const char* lpMultiByteStr, int cbMultiByte, uint16_t* lpWideCharStr, int cchWideChar);
		int CreateDirectoryW(const uint16_t* lpPathName, void* lpSecurityAttributes);
		unsigned long GetLastError(void);
	]])
	local winPath = path:gsub("/", "\\")
	if winPath:sub(1, 2) == "\\\\" then return false end
	local function wide(text)
		local needed = ffi.C.MultiByteToWideChar(65001, 0, text, -1, nil, 0)
		if needed <= 0 then return nil end
		local buf = ffi.new("uint16_t[?]", needed)
		if ffi.C.MultiByteToWideChar(65001, 0, text, -1, buf, needed) <= 0 then return nil end
		return buf
	end
	local function create(prefix)
		if prefix == "" or prefix:match("^[A-Za-z]:$") then return true end
		local buf = wide(prefix)
		if not buf then return false end
		local ok = ffi.C.CreateDirectoryW(buf, nil) ~= 0
		if ok then return true end
		local code = ffi.C.GetLastError()
		-- ERROR_ALREADY_EXISTS (183) and ERROR_ACCESS_DENIED (5, often an existing directory)
		if code == 183 or code == 5 then return true end
		return false
	end
	local start = 3
	for i = 3, #winPath do
		if winPath:sub(i, i) == "\\" then
			if not create(winPath:sub(1, i - 1)) then return false end
		end
	end
	return create(winPath)
end

local function mkdirp(path)
	if type(path) ~= "string" or path == "" then return false, "directory path is empty" end
	local ok = probeWritable(path)
	if ok then return true end
	if isWindows() then
		local ffiOk, ffiErr = ensureDirectoryWindows(path)
		if not ffiOk then
			return false, ffiErr or "cannot create directory " .. tostring(path)
		end
		local ok2, err2 = probeWritable(path)
		if ok2 then return true end
		return false, err2 or "directory is not writable"
	end
	local escaped = path:gsub("'", "'\\''")
	local command = "mkdir -p '" .. escaped .. "' >/dev/null 2>&1"
	pcall(os.execute, command)
	local ok3, err3 = probeWritable(path)
	if ok3 then return true end
	return false, err3 or "cannot create directory " .. tostring(path)
end
function Savedir.ensureDirectory(path)
	return mkdirp(path)
end

function Savedir.validateRoot(path)
	local normalized, err = Savedir.normalizePath(path)
	if not normalized then return nil, err end
	local ok, perr = mkdirp(normalized)
	if not ok then return nil, "directory is not writable: " .. tostring(perr or normalized) end
	return normalized
end

function Savedir.joinRoot(rel)
	return Savedir.join(state.root, rel)
end

function Savedir.getRoot()
	return state.root
end

function Savedir.getDefaultRoot()
	return state.defaultRoot
end

function Savedir.getCustomRoot()
	return state.customRoot
end

function Savedir.isDefaultRoot()
	return state.customRoot == nil
end

function Savedir.isWritable()
	return state.rootWritable == true
end

function Savedir.getUIScale()
	return state.uiScale
end

function Savedir.getConfig()
	return { saveDir = state.config.saveDir, uiScale = state.config.uiScale }
end

function Savedir.getConfigFile()
	return state.configFile
end

function Savedir.getWarnings()
	return Savedir.warnings
end
Savedir.warnings = {}

local function readTextFile(path)
	local file, err = io.open(path, "rb")
	if not file then return nil, tostring(err or "cannot open") end
	local content = file:read("*a")
	file:close()
	return content
end

function Savedir.read(root, rel, limit)
	if not root then return nil, "no save directory" end
	local target = Savedir.join(root, rel)
	local file, err = io.open(target, "rb")
	if not file then return nil, tostring(err or "cannot open " .. target) end
	local content, readErr = file:read(limit and limit + 1 or "*a")
	file:close()
	if limit and content == nil and not readErr then return "" end
	if content == nil then return nil, readErr or ("cannot read " .. target) end
	if limit and #content > limit then return nil, "file exceeds " .. limit .. " bytes" end
	return content
end

function Savedir.exists(root, rel)
	if not root then return false end
	local file, message, errno = io.open(Savedir.join(root, rel), "rb")
	if file then file:close(); return true end
	if errno == 2 then return false end
	return nil, message or "cannot probe file"
end

local function replaceFile(temp, target)
	local renamed = os.rename(temp, target)
	if renamed then return true end
	local backup = target .. ".bak"
	os.remove(backup)
	local movedOld = os.rename(target, backup)
	if not movedOld then
		os.remove(temp)
		return nil, "cannot replace " .. tostring(target)
	end
	local replaced = os.rename(temp, target)
	if replaced then
		os.remove(backup)
		return true
	end
	os.rename(backup, target)
	os.remove(temp)
	return nil, "cannot replace " .. tostring(target)
end

local function writeFileAtomic(path, content)
	local temp = path .. ".tmp"
	local file, err = io.open(temp, "wb")
	if not file then return nil, tostring(err or ("cannot write " .. tostring(path))) end
	local written, werr = file:write(content)
	local closed, cerr = file:close()
	if not written or closed == nil then
		os.remove(temp)
		return nil, tostring(werr or cerr or ("cannot write " .. tostring(path)))
	end
	return replaceFile(temp, path)
end

function Savedir.write(root, rel, content)
	if not root then return nil, "no save directory" end
	if type(content) ~= "string" then content = tostring(content) end
	local target = Savedir.join(root, rel)
	local parent = target:match("^(.*)[\\/][^\\/]+$")
	if parent and parent ~= "" then
		local ok, err = mkdirp(parent)
		if not ok then return nil, err end
	end
	local written, werr = writeFileAtomic(target, content)
	if not written then return nil, werr end
	return true
end

function Savedir.remove(root, rel)
	if not root then return nil, "no save directory" end
	local target = Savedir.join(root, rel)
	local file, message, errno = io.open(target, "rb")
	if not file then
		if errno == 2 then return true end
		return nil, message or "cannot probe file"
	end
	file:close()
	local ok, err = os.remove(target)
	if not ok then return nil, tostring(err or ("cannot remove " .. target)) end
	return true
end

local function listDirectoryWindows(dir)
	local okFfi, ffi = pcall(require, "ffi")
	if not okFfi then return {} end
	pcall(ffi.cdef, [[
		int MultiByteToWideChar(unsigned int CodePage, unsigned long dwFlags, const char* lpMultiByteStr, int cbMultiByte, uint16_t* lpWideCharStr, int cchWideChar);
		int WideCharToMultiByte(unsigned int CodePage, unsigned long dwFlags, const uint16_t* lpWideCharStr, int cchWideChar, char* lpMultiByteStr, int cbMultiByte, const char* lpDefaultChar, int* lpUsedDefaultChar);
		intptr_t FindFirstFileW(const uint16_t* lpFileName, void* lpFindFileData);
		int FindNextFileW(intptr_t hFindFile, void* lpFindFileData);
		int FindClose(intptr_t hFindFile);
	]])
	local function wide(text)
		local needed = ffi.C.MultiByteToWideChar(65001, 0, text, -1, nil, 0)
		if needed <= 0 then return nil end
		local buf = ffi.new("uint16_t[?]", needed)
		if ffi.C.MultiByteToWideChar(65001, 0, text, -1, buf, needed) <= 0 then return nil end
		return buf
	end
	local pattern = wide(dir:gsub("/", "\\") .. "\\*")
	if not pattern then return {} end
	local data = ffi.new("uint8_t[592]")
	local handle = ffi.C.FindFirstFileW(pattern, data)
	if handle == -1 then return {} end
	local entries = {}
	local namePtr = ffi.cast("uint16_t*", data + 44)
	local function addCurrent()
		local len = 0
		while len < 260 and namePtr[len] ~= 0 do len = len + 1 end
		if len == 0 then return end
		local needed = ffi.C.WideCharToMultiByte(65001, 0, namePtr, len, nil, 0, nil, nil)
		if needed > 0 then
			local out = ffi.new("char[?]", needed)
			if ffi.C.WideCharToMultiByte(65001, 0, namePtr, len, out, needed, nil, nil) > 0 then
				local name = ffi.string(out, needed)
				if name ~= "." and name ~= ".." then entries[#entries + 1] = name end
			end
		end
	end
	local firstAttrs = data[0] + data[1] * 256 + data[2] * 65536 + data[3] * 16777216
	if firstAttrs % 16 < 8 then addCurrent() end
	while ffi.C.FindNextFileW(handle, data) ~= 0 do
		local attrs = data[0] + data[1] * 256 + data[2] * 65536 + data[3] * 16777216
		if attrs % 16 < 8 then addCurrent() end
	end
	ffi.C.FindClose(handle)
	return entries
end

function Savedir.listDir(root, rel)
	if not root then return {} end
	local dir = rel and Savedir.join(root, rel) or root
	local entries = {}
	if isWindows() then
		entries = listDirectoryWindows(dir)
	else
		local escaped = dir:gsub("'", "'\\''")
		local ok, pipe = pcall(io.popen, "ls -1 '" .. escaped .. "' 2>/dev/null", "r")
		if ok and pipe then
			local text = pipe:read("*a") or ""
			pipe:close()
			for rawLine in text:gmatch("[^\r\n]+") do
				local line = trim(rawLine)
				if line ~= "" then entries[#entries + 1] = line end
			end
		end
	end
	table.sort(entries)
	return entries
end
local function configCandidates()
	local list = {}
	if state.configPathOverride then list[#list + 1] = state.configPathOverride end
	if state.sourceConfigPath and state.sourceConfigPath ~= state.configPathOverride then list[#list + 1] = state.sourceConfigPath end
	if state.saveConfigPath and state.saveConfigPath ~= state.configPathOverride and state.saveConfigPath ~= state.sourceConfigPath then list[#list + 1] = state.saveConfigPath end
	return list
end

function Savedir.persistConfig()
	local payload = Json.encode({ saveDir = state.config.saveDir or "", uiScale = state.config.uiScale }, { indent = 2 }) .. "\n"
	local candidates = configCandidates()
	local lastError = "no writable configuration location"
	for _, path in ipairs(candidates) do
		local ok, err = Savedir.writeFileDirect(path, payload)
		if ok then
			state.configFile = path
			return true
		end
		lastError = err or lastError
	end
	Savedir.warnings[#Savedir.warnings + 1] = "could not write playground settings: " .. tostring(lastError)
	return false, lastError
end

function Savedir.writeFileDirect(path, content)
	if type(path) ~= "string" or path == "" then return nil, "path is empty" end
	if type(content) ~= "string" then content = tostring(content) end
	local parent = path:match("^(.*)[\\/][^\\/]+$")
	if parent and parent ~= "" then
		local ok, err = mkdirp(parent)
		if not ok then return nil, err end
	end
	return writeFileAtomic(path, content)
end

local function readConfigFile(path)
	local text, err = readTextFile(path)
	if not text then return nil, err end
	local data, jerr = Json.decode(text)
	if type(data) ~= "table" then return nil, tostring(jerr or "settings must be a JSON object") end
	return data
end

function Savedir.init(options)
	options = options or {}
	state.defaultRoot = options.defaultRoot or love.filesystem.getSaveDirectory()
	state.configPathOverride = options.configPath and Savedir.normalizePath(options.configPath) or nil
	if options.configPath and not state.configPathOverride then state.configPathOverride = options.configPath end
	local source = options.sourceDir
	if source == nil and not Savedir.isolated then
		local ok, src = pcall(love.filesystem.getSource)
		if ok and type(src) == "string" and src:sub(-1) ~= ".love" and src ~= "" then source = src end
	end
	state.sourceConfigPath = nil
	if source then
		local normalizedSource = source:gsub("\\", "/")
		state.sourceConfigPath = Savedir.normalizePath(normalizedSource .. "/" .. Savedir.configFileName) or nil
	end
	state.saveConfigPath = Savedir.normalizePath(Savedir.join(state.defaultRoot, Savedir.configFileName)) or nil
	Savedir.warnings = {}

	local loaded = nil
	local loadedPath = nil
	for _, path in ipairs(configCandidates()) do
		local okRead, data = pcall(readConfigFile, path)
		if okRead and type(data) == "table" then
			loaded = data
			loadedPath = path
			break
		elseif okRead == false and type(data) == "string" then
			-- readConfigFile returns nil,err without throwing; ignore missing files
		elseif okRead and data == nil then
			-- missing file
		end
	end
	if not loaded then
		-- Check whether an existing config was malformed (only if file readable).
		for _, path in ipairs(configCandidates()) do
			local text = readTextFile(path)
			if text then
				local data, err = Json.decode(text)
				if type(data) ~= "table" then
					Savedir.warnings[#Savedir.warnings + 1] = "invalid settings file " .. path .. ": " .. tostring(err)
				end
				break
			end
		end
	end

	local persistedSaveDir = nil
	local persistedScale = Savedir.DEFAULT_UI_SCALE
	if type(loaded) == "table" then
		if type(loaded.uiScale) == "number" and loaded.uiScale == loaded.uiScale and loaded.uiScale >= Savedir.MIN_UI_SCALE and loaded.uiScale <= Savedir.MAX_UI_SCALE then
			persistedScale = loaded.uiScale
		end
		if type(loaded.saveDir) == "string" and loaded.saveDir ~= "" then
			persistedSaveDir = Savedir.normalizePath(loaded.saveDir)
		end
	end
	state.uiScale = persistedScale
	state.config = { saveDir = persistedSaveDir, uiScale = persistedScale }
	if loadedPath then state.configFile = loadedPath end

	local cliPath = nil
	local args = options.args or {}
	for i = 1, #args do
		local arg = tostring(args[i])
		if arg == "--save-dir" and args[i + 1] then
			cliPath = tostring(args[i + 1])
		elseif arg:sub(1, 11) == "--save-dir=" then
			cliPath = arg:sub(12)
		end
	end

	state.cliOverride = false
	local chosen = nil
	if cliPath then
		local valid, err = Savedir.validateRoot(cliPath)
		if valid then
			chosen = valid
			state.cliOverride = true
			state.customRoot = valid
		else
			Savedir.warnings[#Savedir.warnings + 1] = "invalid --save-dir: " .. tostring(err)
		end
	end
	if not chosen and persistedSaveDir then
		local valid, err = Savedir.validateRoot(persistedSaveDir)
		if valid then
			chosen = valid
			state.customRoot = valid
		else
			Savedir.warnings[#Savedir.warnings + 1] = "configured save directory unavailable: " .. tostring(err)
		end
	end
	if not chosen then
		chosen = state.defaultRoot
		state.customRoot = nil
		local ok, err = mkdirp(state.defaultRoot)
		if not ok then Savedir.warnings[#Savedir.warnings + 1] = "default save directory is not writable: " .. tostring(err) end
	end
	state.root = chosen
	state.rootWritable = Savedir.isWritablePath(chosen)
	return state
end

function Savedir.isWritablePath(path)
	if not path then return false end
	local ok = probeWritable(path)
	return ok
end

function Savedir.refreshStatus()
	state.rootWritable = Savedir.isWritablePath(state.root)
	return state.rootWritable
end

function Savedir.setRoot(path, options)
	options = options or {}
	local valid, err = Savedir.validateRoot(path)
	if not valid then return nil, err end
	state.root = valid
	state.customRoot = valid
	state.cliOverride = false
	state.rootWritable = true
	if options.persist ~= false then
		state.config.saveDir = valid
		Savedir.persistConfig()
	end
	return true, valid
end

function Savedir.resetRoot(options)
	options = options or {}
	local ok, err = mkdirp(state.defaultRoot)
	if not ok then return nil, "default save directory is not writable: " .. tostring(err) end
	state.root = state.defaultRoot
	state.customRoot = nil
	state.cliOverride = false
	state.rootWritable = true
	if options.persist ~= false then
		state.config.saveDir = nil
		Savedir.persistConfig()
	end
	return true, state.defaultRoot
end

function Savedir.setUIScale(value, options)
	options = options or {}
	if type(value) ~= "number" or value ~= value or value == math.huge or value == -math.huge then
		return nil, "UI scale must be a finite number"
	end
	if value < Savedir.MIN_UI_SCALE or value > Savedir.MAX_UI_SCALE then
		return nil, string.format("UI scale must be between %.2f and %.2f", Savedir.MIN_UI_SCALE, Savedir.MAX_UI_SCALE)
	end
	state.uiScale = value
	if options.persist ~= false then
		state.config.uiScale = value
		Savedir.persistConfig()
	end
	return true, value
end

function Savedir.getThemeDir(root)
	root = root or state.root
	if not root then return nil end
	return Savedir.join(root, "theme")
end

return Savedir
