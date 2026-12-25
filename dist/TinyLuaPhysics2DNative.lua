-- TinyLuaPhysics2D Native accelerator (LuaJIT FFI).
-- Loads TinyLuaPhysics2DNative.dll (C++17) and exposes spatial-hash and
-- collision kernels. The Lua engine keeps its public API; World orchestration
-- and callbacks stay in Lua in this version.
local Native = {}
Native.available = false
Native.version = nil
Native.error = nil
Native.dll = nil

local okFfi, ffi = pcall(require, "ffi")
if not okFfi then
	Native.error = "LuaJIT FFI is not available in this runtime"
	return Native
end

local function dirOf(path)
	if type(path) ~= "string" then return nil end
	path = path:gsub("^@", "")
	local dir = path:match("^(.*)[/\\][^/\\]+$")
	return dir
end

local function candidates()
	local out = {}
	local env = os.getenv("TLP_NATIVE_DLL")
	if env and env ~= "" then out[#out + 1] = env end
	local info = debug and debug.getinfo and debug.getinfo(1, "S")
	if info and info.source then
		local dir = dirOf(info.source)
		if dir then
			out[#out + 1] = dir .. "/TinyLuaPhysics2DNative.dll"
			out[#out + 1] = dir .. "/../dist/TinyLuaPhysics2DNative.dll"
		end
	end
	if love and love.filesystem and love.filesystem.getSource then
		local ok, source = pcall(love.filesystem.getSource)
		if ok and type(source) == "string" then
			if source:sub(-5) == ".love" or source:sub(-4) == ".exe" then
				local dir = dirOf(source)
				if dir then out[#out + 1] = dir .. "/TinyLuaPhysics2DNative.dll" end
			else
				out[#out + 1] = source .. "/../dist/TinyLuaPhysics2DNative.dll"
				out[#out + 1] = source .. "/engine/TinyLuaPhysics2DNative.dll"
			end
		end
	end
	out[#out + 1] = "TinyLuaPhysics2DNative.dll"
	return out
end

local lib, loadErr
for _, path in ipairs(candidates()) do
	local ok, handle = pcall(ffi.load, path)
	if ok then lib = handle; Native.dll = path; break end
	loadErr = handle
end
if not lib then
	Native.error = "cannot load TinyLuaPhysics2DNative.dll: " .. tostring(loadErr)
	return Native
end

pcall(ffi.cdef, [[
typedef struct TlpGrid TlpGrid;
const char* tlp_native_version(void);
void* tlp_grid_create(double cellSize);
void tlp_grid_destroy(void* handle);
void tlp_grid_clear(void* handle);
void tlp_grid_set_cell_size(void* handle, double cellSize);
int tlp_grid_insert(void* handle, int id, double minX, double minY, double maxX, double maxY);
int tlp_grid_remove(void* handle, int id);
int tlp_grid_query(void* handle, double minX, double minY, double maxX, double maxY, int* out, int capacity);
int tlp_grid_element_count(void* handle);
int tlp_grid_cell_count(void* handle);
int tlp_collide_circle_circle(double x1, double y1, double r1, double x2, double y2, double r2, double* out);
int tlp_collide_circle_aabb(double cx, double cy, double r, double minX, double minY, double maxX, double maxY, double* out);
int tlp_sat_convex(const double* ax, const double* ay, int na, const double* bx, const double* by, int nb, double* out);
int tlp_aabb_pairs(const double* minX, const double* minY, const double* maxX, const double* maxY, int count, int* outA, int* outB, int capacity);
]])

Native.ffi = ffi
Native.lib = lib
Native.available = true
Native.version = ffi.string(lib.tlp_native_version())

local Grid = {}
local GridMT = { __index = Grid, __name = "TlpGrid" }
local outScratch = ffi.new("double[5]")

function Native.newGrid(cellSize)
	if not Native.available then return nil, Native.error end
	cellSize = cellSize or 50
	local raw = lib.tlp_grid_create(cellSize)
	if raw == nil then return nil, "invalid cell size" end
	local managed = ffi.gc(raw, lib.tlp_grid_destroy)
	return setmetatable({ raw = managed }, GridMT)
end

function Grid:insert(id, minX, minY, maxX, maxY) return lib.tlp_grid_insert(self.raw, id, minX, minY, maxX, maxY) == 1 end
function Grid:update(id, minX, minY, maxX, maxY) return lib.tlp_grid_insert(self.raw, id, minX, minY, maxX, maxY) == 1 end
function Grid:remove(id) return lib.tlp_grid_remove(self.raw, id) == 1 end
function Grid:clear() lib.tlp_grid_clear(self.raw) end
function Grid:setCellSize(v) lib.tlp_grid_set_cell_size(self.raw, v) end
function Grid:elementCount() return lib.tlp_grid_element_count(self.raw) end
function Grid:cellCount() return lib.tlp_grid_cell_count(self.raw) end
function Grid:queryCount(minX, minY, maxX, maxY)
	if maxX < minX then maxX = minX end
	if maxY < minY then maxY = minY end
	return lib.tlp_grid_query(self.raw, minX, minY, maxX, maxY, nil, 0)
end
function Grid:query(minX, minY, maxX, maxY, outBuffer)
	if maxX < minX then maxX = minX end
	if maxY < minY then maxY = minY end
	local needed = lib.tlp_grid_query(self.raw, minX, minY, maxX, maxY, nil, 0)
	if needed == 0 then return {} end
	local buf = outBuffer
	if not buf then buf = ffi.new("int[?]", needed) end
	local written = lib.tlp_grid_query(self.raw, minX, minY, maxX, maxY, buf, needed)
	local result = {}
	for i = 1, math.min(written, needed) do result[i] = buf[i - 1] end
	return result
end

function Native.collideCircleCircle(x1, y1, r1, x2, y2, r2)
	if lib.tlp_collide_circle_circle(x1, y1, r1, x2, y2, r2, outScratch) == 0 then return nil end
	return outScratch[0], outScratch[1], outScratch[2], outScratch[3], outScratch[4]
end

function Native.collideCircleAABB(cx, cy, r, minX, minY, maxX, maxY)
	if lib.tlp_collide_circle_aabb(cx, cy, r, minX, minY, maxX, maxY, outScratch) == 0 then return nil end
	return outScratch[0], outScratch[1], outScratch[2], outScratch[3], outScratch[4]
end

local function polyArrays(poly)
	local n = #poly
	local ax = ffi.new("double[?]", n)
	local ay = ffi.new("double[?]", n)
	for i = 1, n do ax[i - 1] = poly[i][1]; ay[i - 1] = poly[i][2] end
	return ax, ay, n
end

function Native.collideConvex(polyA, polyB, outBuf)
	local ax, ay, na = polyArrays(polyA)
	local bx, by, nb = polyArrays(polyB)
	local out = outBuf or ffi.new("double[3]")
	if lib.tlp_sat_convex(ax, ay, na, bx, by, nb, out) == 0 then return nil end
	return out[0], out[1], out[2]
end

function Native.aabbPairs(entries, capacity, outBuf)
	local n = #entries
	local minX = ffi.new("double[?]", n)
	local minY = ffi.new("double[?]", n)
	local maxX = ffi.new("double[?]", n)
	local maxY = ffi.new("double[?]", n)
	for i = 1, n do
		local e = entries[i]
		minX[i - 1], minY[i - 1], maxX[i - 1], maxY[i - 1] = e[1], e[2], e[3], e[4]
	end
	local cap = capacity or n * 4
	local outA = ffi.new("int[?]", cap)
	local outB = ffi.new("int[?]", cap)
	local total = lib.tlp_aabb_pairs(minX, minY, maxX, maxY, n, outA, outB, cap)
	local limit = math.min(total, cap)
	local pairs = {}
	for i = 0, limit - 1 do pairs[#pairs + 1] = { outA[i] + 1, outB[i] + 1 } end
	return pairs, total
end

function Native.describe()
	if not Native.available then return "native unavailable: " .. tostring(Native.error) end
	return "TinyLuaPhysics2DNative " .. tostring(Native.version) .. " (" .. tostring(Native.dll) .. ")"
end

function Native.attach(TLP2D)
	if type(TLP2D) == "table" then
		TLP2D.Native = Native
		Native.attached = true
	end
	return Native
end

return Native
