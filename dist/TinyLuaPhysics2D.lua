-- TinyLuaPhysics2D v1.1.0
-- A tiny 2D physics engine written in pure Lua, licensed under WTFPL.
-- Original v0.3 by JagYayu; hardening and completion of unfinished modules.
--
-- Supported Lua environments: Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.x and Luau.
-- Load with dofile("dist/TinyLuaPhysics2D.lua") in this repository, or copy the
-- file onto package.path and use require("TinyLuaPhysics2D").
-- The explicit environment override (load(chunk, name, mode, ENV_LUA_JIT)) is
-- still accepted. Recognized environment strings are listed below.
--
-- Implemented modules: Vector, Utils, DynAABBTree, SpatialHashMap, Collision,
-- Material, Shape, Layer, Body, Collider, Trigger, Event, Serializer, World and optional OO API.
---@class TLP2D
local TLP2D = {}

-- Private implementation namespace shared by the source parts. Functions stored
-- here are never exported as public members of a TLP2D module.
local physicsInternal = {}

--- Semantic version of the library.
---@type string
TLP2D.version = "1.1.0"

--#region Public type definitions

--- Identifier of a physics world. Zero is reserved for deleted/invalid
--- object-oriented wrappers and never identifies a live world.
---@alias TLP2D.WorldID integer

--- Identifier of a body inside one world. Body IDs are positive and
--- monotonic within a world; zero marks an invalid/deleted OO wrapper.
---@alias TLP2D.BodyID integer

--- Identifier of a collider inside one world. Collider IDs are positive and
--- monotonic within a world and independent of body and trigger IDs.
---@alias TLP2D.ColliderID integer

--- Identifier of a trigger inside one world. Trigger IDs are positive and
--- monotonic within a world and independent of body and collider IDs.
---@alias TLP2D.TriggerID integer

--- Identifier returned by TLP2D.Layer.register. The first 32 layer IDs map to
--- integer bit positions; later IDs use a hybrid mask table entry.
---@alias TLP2D.LayerID integer

--- Layer mask accepted by collider and trigger APIs: an integer bit mask, or a
--- hybrid table {[0] = bits, "LayerName", LayerName = true} once string layers
--- are involved.
---@alias TLP2D.LayerMask integer|table

--- Identifier returned by TLP2D.Material.register. IDs are unique among the
--- currently registered materials; Material.reset() clears the registry,
--- re-registers the built-in materials as IDs 1..8 and resets the default.
---@alias TLP2D.MaterialID integer

--- Unique, case-sensitive name of a registered material.
---@alias TLP2D.MaterialName string

--- A polygon vertex or 2D point stored as a two-element array {x, y}.
---@class TLP2D.Vertex
---@field [1] number X coordinate.
---@field [2] number Y coordinate.

--- Detached copy of one material record returned by Material.iterate() or
--- Material.getDefaultMaterial().
---@class TLP2D.MaterialData
---@field id TLP2D.MaterialID Unique positive material ID.
---@field name TLP2D.MaterialName Registered material name.
---@field density number Mass per unit area, greater than 0.
---@field restitution number Bounciness coefficient in [0, 1].
---@field staticFriction number Static friction coefficient in [0, 1].
---@field dynamicFriction number Kinetic friction coefficient in [0, 1].
---@field frictionCombine TLP2D.FrictionCombineMode Rule used to combine two materials' friction.
---@field linearDrag number Non-negative linear velocity damping coefficient.
---@field angularDrag number Non-negative angular velocity damping coefficient.

--- Anything accepted wherever a material is expected: an ID, a name or a
--- material record table.
---@alias TLP2D.MaterialRef TLP2D.MaterialID|TLP2D.MaterialName|TLP2D.MaterialData

--- Shape payload: circle radius (number), rectangle data {width, height}
--- (two-element number array), or local polygon vertices (Vertex[]).
---@alias TLP2D.ShapeData number|number[]|TLP2D.Vertex[]

--- Axis-aligned bounding box stored as four numbers
--- {minX, minY, maxX, maxY}.
---@class TLP2D.AABB
---@field [1] number Minimum X extent.
---@field [2] number Minimum Y extent.
---@field [3] number Maximum X extent.
---@field [4] number Maximum Y extent.

--- Element record stored by DynAABBTree and returned from queries.
---@class TLP2D.DynAABBTreeElement
---@field elementID integer Monotonic element identifier.
---@field customData any Caller payload supplied when the element was added.
---@field placed boolean True while the element has bounds in the tree.
---@field minX? number Placed minimum X (nil while unplaced).
---@field minY? number Placed minimum Y (nil while unplaced).
---@field maxX? number Placed maximum X (nil while unplaced).
---@field maxY? number Placed maximum Y (nil while unplaced).

--- Element record stored by SpatialHashMap and returned from queries.
---@class TLP2D.SpatialHashMapElement
---@field elementID integer Monotonic element identifier.
---@field customData any Caller payload supplied when the element was added.
---@field minX? number Placed minimum X (nil while unplaced).
---@field minY? number Placed minimum Y (nil while unplaced).
---@field maxX? number Placed maximum X (nil while unplaced).
---@field maxY? number Placed maximum Y (nil while unplaced).

--- Fresh contact-point snapshot returned by World.getContacts().
---@class TLP2D.ContactPoint
---@field x number World-space contact X coordinate.
---@field y number World-space contact Y coordinate.
---@field depth number Penetration depth at this contact point.
---@field featureID integer Stable feature ID used to match warm-start impulses.
---@field gridCellA integer Cell index on the first grid, or zero.
---@field gridCellB integer Cell index on the second grid, or zero.
---@field gridLocal integer Cell-local feature index, or zero.
---@field normalImpulse number Accumulated normal impulse from the last step.
---@field tangentImpulse number Accumulated friction/tangent impulse from the last step.

--- Fresh persistent-contact snapshot returned by World.getContacts().
---@class TLP2D.ContactSnapshot
---@field colliderID1 TLP2D.ColliderID Lower collider ID.
---@field colliderID2 TLP2D.ColliderID Higher collider ID.
---@field bodyID1 TLP2D.BodyID Body attached to the first collider.
---@field bodyID2 TLP2D.BodyID Body attached to the second collider.
---@field normalX number Unit contact normal X pointing from body 1 to body 2.
---@field normalY number Unit contact normal Y pointing from body 1 to body 2.
---@field depth number Representative penetration depth of the manifold.
---@field pointCount integer Number of active contact points (0 to 2).
---@field solve boolean True when the solver processes this contact.
---@field points TLP2D.ContactPoint[] Contact point snapshots.

--- A contact position stored as {x, y}.
---@class TLP2D.PointContactPoint
---@field [1] number X coordinate.
---@field [2] number Y coordinate.

--- Fresh collision contact table returned by circle contact helpers.
---@class TLP2D.PointContact
---@field count integer Number of valid entries in list (0 or 1).
---@field list TLP2D.PointContactPoint[] Contact point slots (slot 1 is valid when count == 1).

--- A polygon clipping contact stored as {x, y, featureID, depth}.
---@class TLP2D.PolygonContactPoint
---@field [1] number X coordinate.
---@field [2] number Y coordinate.
---@field [3] integer Stable clipping feature ID.
---@field [4] number Penetration depth at this point.

--- Fresh collision contact table returned by contactPolygonWithPolygon().
---@class TLP2D.PolygonContact
---@field count integer Number of valid clipping points (0 to 2).
---@field list TLP2D.PolygonContactPoint[] Clipped contact points.

--#endregion

--#region Initialization

local error = error
local ipairs = ipairs
local pairs = pairs
local pcall = pcall
local select = select
local tonumber = tonumber
local tostring = tostring
local type = type
local setmetatable = setmetatable
local require = require

local math_abs = math.abs
local math_cos = math.cos
local math_exp = math.exp
local math_floor = math.floor
local math_huge = math.huge
local math_max = math.max
local math_min = math.min
local math_pi = math.pi
local math_sin = math.sin
local math_sqrt = math.sqrt

local table_concat = table.concat
local table_sort = table.sort

local string_byte = string.byte
local string_char = string.char
local string_find = string.find
local string_format = string.format
local string_match = string.match
local string_sub = string.sub

local knownEnvironments = {
	["Lua 5.1"] = true,
	["Lua 5.2"] = true,
	["Lua 5.3"] = true,
	["Lua 5.4"] = true,
	["Lua 5.5"] = true,
	["LuaJIT"] = true,
	["LuaJIT-WOS"] = true, -- WOS game engine environment (Crypt of the Necrodancer: Synchrony)
	["Luau"] = true,
}

-- When loaded through require(), Lua passes the module name as the first
-- vararg. Only accept a recognized environment string; otherwise detect from
-- the WOS script infrastructure (the WOS mod sandbox hides _VERSION and jit),
-- _VERSION and the jit table. Every probe goes through pcall because the WOS
-- script environment raises on reads of globals it does not export.
local function detectEnvironment(...)
	local environmentArg = select(1, ...)
	if type(environmentArg) == "string" and knownEnvironments[environmentArg] then
		return environmentArg
	end
	local okWOS, isWOS = pcall(function()
		---@diagnostic disable-next-line: undefined-field
		local scriptValue = _G.script
		return type(scriptValue) == "table"
			and type(scriptValue.fullName) == "string"
			---@diagnostic disable-next-line: undefined-field
			and _G.log ~= nil
	end)
	if okWOS and isWOS then
		return "LuaJIT-WOS"
	end
	local okJit, jitValue = pcall(function()
		---@diagnostic disable-next-line: undefined-field
		return _G.jit
	end)
	if okJit and type(jitValue) == "table" then
		return "LuaJIT"
	end
	local okVersion, versionValue = pcall(function()
		return _G._VERSION
	end)
	if okVersion and type(versionValue) == "string" and knownEnvironments[versionValue] then
		return versionValue
	end
	return "Lua 5.1"
end
local env = detectEnvironment(...)

local epsilon = 1e-9
local polygonEpsilon = 1e-10

--* The "Angular Mass" in this engine is equivalent to "Rotational Inertia".

local function isNumber(value)
	return type(value) == "number" and value == value and value ~= math_huge and value ~= -math_huge
end

local function isInteger(value)
	return isNumber(value) and value == math_floor(value)
end

local function assertFiniteNumber(value, argIndex, argName, level)
	if not isNumber(value) then
		error(
			string_format(
				"bad argument #%d '%s': finite number expected got %s",
				argIndex,
				tostring(argName),
				tostring(value)
			),
			(level or 1) + 1
		)
	end
	return value
end

--#endregion

--#region Vector

--- Scalar vector math helpers. Every function takes x/y components directly
--- and returns numbers, avoiding temporary vector table allocations.
TLP2D.Vector = {}

--- Scalar 2D cross product of vectors (x1, y1) and (x2, y2).
---@param x1 number First vector X component.
---@param y1 number First vector Y component.
---@param x2 number Second vector X component.
---@param y2 number Second vector Y component.
---@return number cross product z component (x1 * y2 - y1 * x2).
function TLP2D.Vector.cross(x1, y1, x2, y2)
	return x1 * y2 - y1 * x2
end

--- Euclidean distance between points (x1, y1) and (x2, y2).
---@param x1 number First point X coordinate.
---@param y1 number First point Y coordinate.
---@param x2 number Second point X coordinate.
---@param y2 number Second point Y coordinate.
---@return number Non-negative distance.
function TLP2D.Vector.distance(x1, y1, x2, y2)
	local dx = x2 - x1
	local dy = y2 - y1
	return math_sqrt(dx * dx + dy * dy)
end

--- Dot product of vectors (x1, y1) and (x2, y2).
---@param x1 number First vector X component.
---@param y1 number First vector Y component.
---@param x2 number Second vector X component.
---@param y2 number Second vector Y component.
---@return number Scalar dot product.
function TLP2D.Vector.dot(x1, y1, x2, y2)
	return x1 * x2 + y1 * y2
end

--- Euclidean length of vector (x, y).
---@param x number Vector X component.
---@param y number Vector Y component.
---@return number Non-negative magnitude.
function TLP2D.Vector.magnitude(x, y)
	return math_sqrt(x * x + y * y)
end

--- Fallback returned by normalize(0, 0). It is normalized when used, so a
--- non-unit or zero fallback can never corrupt callers.
---@type number[]
TLP2D.Vector.normalizeFallback = { 1, 0 }

local function normalizeFallbackVector()
	local fallback = TLP2D.Vector.normalizeFallback
	if type(fallback) == "table" and isNumber(fallback[1]) and isNumber(fallback[2]) then
		local fx, fy = fallback[1], fallback[2]
		if fx ~= 0 or fy ~= 0 then
			local ax = math_abs(fx)
			local ay = math_abs(fy)
			local scale = ax > ay and ax or ay
			local sx, sy = fx / scale, fy / scale
			local length = math_sqrt(sx * sx + sy * sy)
			return sx / length, sy / length
		end
	end
	return 1, 0
end

--- Normalize vector (x, y) to unit length. Zero or non-finite input returns
--- the configured normalizeFallback (default (1, 0)). Large/small magnitudes
--- are rescaled first to avoid overflow and underflow.
---@param x number Vector X component.
---@param y number Vector Y component.
---@return number nx Unit vector X component.
---@return number ny Unit vector Y component.
function TLP2D.Vector.normalize(x, y)
	if not isNumber(x) or not isNumber(y) then
		return normalizeFallbackVector()
	end
	if x == 0 and y == 0 then
		return normalizeFallbackVector()
	end
	local ax = math_abs(x)
	local ay = math_abs(y)
	local scale = ax > ay and ax or ay
	local sx, sy = x / scale, y / scale
	local length = math_sqrt(sx * sx + sy * sy)
	return sx / length, sy / length
end

local TLP2D_Vector_normalize = TLP2D.Vector.normalize
local TLP2D_Vector_dot = TLP2D.Vector.dot

--- Squared Euclidean distance between points (x1, y1) and (x2, y2).
---@param x1 number First point X coordinate.
---@param y1 number First point Y coordinate.
---@param x2 number Second point X coordinate.
---@param y2 number Second point Y coordinate.
---@return number Squared distance (avoids a square root).
function TLP2D.Vector.squareDistance(x1, y1, x2, y2)
	local dx = x2 - x1
	local dy = y2 - y1
	return dx * dx + dy * dy
end

--- Squared length of vector (x, y).
---@param x number Vector X component.
---@param y number Vector Y component.
---@return number Squared magnitude.
function TLP2D.Vector.squareMagnitude(x, y)
	return x * x + y * y
end

--- Closest point on segment (x1, y1)-(x2, y2) to point (x, y).
--- A degenerate zero-length segment returns its endpoint and the squared
--- distance from the query point to that endpoint.
---@param x number Query point X coordinate.
---@param y number Query point Y coordinate.
---@param x1 number Segment start X coordinate.
---@param y1 number Segment start Y coordinate.
---@param x2 number Segment end X coordinate.
---@param y2 number Segment end Y coordinate.
---@return number px Closest point X coordinate.
---@return number py Closest point Y coordinate.
---@return number distSq Squared distance from (x, y) to (px, py).
function TLP2D.Vector.findClosestPointToSegment(x, y, x1, y1, x2, y2)
	local segX = x2 - x1
	local segY = y2 - y1
	local segLenSq = segX * segX + segY * segY

	if not isNumber(segLenSq) or segLenSq <= 0 then
		-- Degenerate (zero length) segment: the closest point is the endpoint.
		local dx, dy = x - x1, y - y1
		return x1, y1, dx * dx + dy * dy
	end

	local proj = TLP2D_Vector_dot(x - x1, y - y1, segX, segY)
	if proj <= 0 then
		local dx, dy = x - x1, y - y1
		return x1, y1, dx * dx + dy * dy
	end
	if proj >= segLenSq then
		local dx, dy = x - x2, y - y2
		return x2, y2, dx * dx + dy * dy
	end

	local t = proj / segLenSq
	local px = x1 + segX * t
	local py = y1 + segY * t
	local dx, dy = x - px, y - py
	return px, py, dx * dx + dy * dy
end

--#endregion

--#region Utils

--- General utility helpers used by the engine and available to callers.
TLP2D.Utils = {}

--- Clamp value into the inclusive range [min, max].
---@param min number Lower bound.
---@param value number Value to clamp.
---@param max number Upper bound.
---@return number value when inside the range, otherwise the nearest bound.
function TLP2D.Utils.clamp(min, value, max)
	if value < min then
		return min
	elseif value > max then
		return max
	else
		return value
	end
end

local function utilsCopyArrayImpl(list, depth, memo)
	local result = {}
	memo[list] = result
	for index, value in ipairs(list) do
		if type(value) == "table" and depth > 0 then
			local existing = memo[value]
			if existing then
				result[index] = existing
			else
				result[index] = utilsCopyArrayImpl(value, depth - 1, memo)
			end
		else
			result[index] = value
		end
	end
	return result
end

--- Copy the array part of a list. depth 0 copies only the outer array; depth N
--- recursively copies tables up to N levels. Shared references are preserved
--- and cyclic tables are copied without infinite recursion.
---@param list table Array to copy.
---@param depth? number Non-negative nesting depth (default 0; floored).
---@return table Detached array copy.
function TLP2D.Utils.copyArray(list, depth)
	if type(list) ~= "table" then
		error("bad argument #1 'list': table expected got " .. type(list), 2)
	end
	depth = depth or 0
	if not isNumber(depth) or depth < 0 then
		error("bad argument #2 'depth': non-negative number expected", 2)
	end
	depth = math_floor(depth)
	return utilsCopyArrayImpl(list, depth, {})
end

--- Empty callback used internally for read-only/empty proxies.
function TLP2D.Utils.emptyFunction() end

local TLP2D_Utils_emptyFunction = TLP2D.Utils.emptyFunction

--- Shared immutable empty table used by empty spatial-hash iterators. Writes
--- are routed to emptyFunction and silently ignored.
---@type table
TLP2D.Utils.emptyTable = setmetatable({}, { __newindex = TLP2D_Utils_emptyFunction })

local TLP2D_Utils_emptyTable = TLP2D.Utils.emptyTable

--- Remove the first occurrence of value from an array in O(n) time without
--- preserving order (the last element is moved into the removed slot).
---@param list table Array to mutate.
---@param value any Value to search for with ==.
---@return integer? index Index from which the value was removed, or nil if absent.
function TLP2D.Utils.listFastRemoveFirst(list, value)
	for i = 1, #list do
		if list[i] == value then
			local lastIndex = #list
			list[i] = list[lastIndex]
			list[lastIndex] = nil
			return i
		end
	end
	return nil
end

-- Safe literal encoder/parser used by Utils and Serializer. It never executes
-- loaded code; supported values are finite numbers, strings, booleans, nil
-- (as table values, which are omitted) and tables.

local function utilsEncodeNumber(value)
	if value == 0 then
		return "0"
	end
	return string_format("%.17g", value)
end

local function utilsEncodeString(value)
	local parts = { '"' }
	local count = 0
	for i = 1, #value do
		local byte = string_byte(value, i)
		---@cast byte integer
		local replacement
		if byte == 34 then
			replacement = '\\"'
		elseif byte == 92 then
			replacement = "\\\\"
		elseif byte == 10 then
			replacement = "\\n"
		elseif byte == 13 then
			replacement = "\\r"
		elseif byte == 9 then
			replacement = "\\t"
		elseif byte >= 32 and byte <= 126 then
			replacement = string_char(byte)
		else
			replacement = string_format("\\%03d", byte)
		end
		count = count + 1
		parts[count + 1] = replacement
	end
	parts[count + 2] = '"'
	return table_concat(parts)
end

local function utilsTableIsArray(value)
	local count = 0
	local maxKey = 0
	for key in pairs(value) do
		if type(key) ~= "number" or key < 1 or key ~= math_floor(key) then
			return false, count
		end
		count = count + 1
		if key > maxKey then
			maxKey = key
		end
	end
	return count == maxKey, count
end

local utilsEncodeLiteral

local function utilsEncodeLiteralImpl(value, depth, stack)
	if depth > 64 then
		error("failed to serialize: nesting too deep", 0)
	end
	local valueType = type(value)
	if valueType == "number" then
		if not isNumber(value) then
			error("failed to serialize: non-finite number", 0)
		end
		return utilsEncodeNumber(value)
	elseif valueType == "string" then
		return utilsEncodeString(value)
	elseif valueType == "boolean" then
		return value and "true" or "false"
	elseif valueType == "table" then
		if stack[value] then
			error("failed to serialize: cyclic reference detected", 0)
		end
		stack[value] = true
		local isArray = utilsTableIsArray(value)
		local parts = {}
		local count = 0
		if isArray then
			for i = 1, #value do
				count = count + 1
				parts[count] = utilsEncodeLiteralImpl(value[i], depth + 1, stack)
			end
		else
			local numericKeys = {}
			local stringKeys = {}
			local booleanKeys = {}
			for key in pairs(value) do
				local keyType = type(key)
				if keyType == "number" then
					if not isNumber(key) then
						error("failed to serialize: non-finite table key", 0)
					end
					numericKeys[#numericKeys + 1] = key
				elseif keyType == "string" then
					stringKeys[#stringKeys + 1] = key
				elseif keyType == "boolean" then
					booleanKeys[#booleanKeys + 1] = key
				else
					error("failed to serialize: unsupported table key type " .. keyType, 0)
				end
			end
			table_sort(numericKeys)
			table_sort(stringKeys)
			if booleanKeys[2] then
				booleanKeys[1], booleanKeys[2] = false, true
			end
			for i = 1, #numericKeys do
				local key = numericKeys[i]
				count = count + 1
				parts[count] = "["
					.. utilsEncodeNumber(key)
					.. "]="
					.. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
			end
			for i = 1, #stringKeys do
				local key = stringKeys[i]
				count = count + 1
				parts[count] = "["
					.. utilsEncodeString(key)
					.. "]="
					.. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
			end
			for i = 1, #booleanKeys do
				local key = booleanKeys[i]
				count = count + 1
				parts[count] = "["
					.. (key and "true" or "false")
					.. "]="
					.. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
			end
		end
		stack[value] = nil
		return "{" .. table_concat(parts, ",") .. "}"
	else
		error("failed to serialize: unsupported type " .. valueType, 0)
	end
end

utilsEncodeLiteral = function(value)
	return utilsEncodeLiteralImpl(value, 0, {})
end

local function utilsParseLiteral(text)
	if type(text) ~= "string" then
		error("bad argument #1 'text': string expected got " .. type(text), 2)
	end
	local length = #text
	local position = 1

	local function parseError(message)
		error(string_format("invalid serialized data at position %d: %s", position, message), 0)
	end

	local function skipWhitespace()
		local _, endPosition = string_find(text, "^[ \t\r\n]*", position)
		if endPosition then
			position = endPosition + 1
		end
	end

	local function peek()
		if position > length then
			return ""
		end
		return string_sub(text, position, position)
	end

	local function expect(character)
		if peek() ~= character then
			parseError("'" .. character .. "' expected")
		end
		position = position + 1
	end

	local function parseString()
		position = position + 1
		local parts = {}
		local count = 0
		while true do
			if position > length then
				parseError("unfinished string")
			end
			local character = string_sub(text, position, position)
			if character == '"' then
				position = position + 1
				return table_concat(parts)
			elseif character == "\\" then
				position = position + 1
				local escape = peek()
				local replacement
				if escape == "n" then
					replacement = "\n"
					position = position + 1
				elseif escape == "r" then
					replacement = "\r"
					position = position + 1
				elseif escape == "t" then
					replacement = "\t"
					position = position + 1
				elseif escape == '"' then
					replacement = '"'
					position = position + 1
				elseif escape == "\\" then
					replacement = "\\"
					position = position + 1
				elseif escape == "b" then
					replacement = "\b"
					position = position + 1
				elseif escape == "f" then
					replacement = "\f"
					position = position + 1
				elseif escape >= "0" and escape <= "9" then
					local digits = string_sub(text, position, position + 2)
					if #digits ~= 3 or not string_match(digits, "^%d%d%d$") then
						parseError("invalid decimal escape")
					end
					local byte = tonumber(digits)
					---@cast byte integer
					if byte > 255 then
						parseError("decimal escape out of range")
					end
					replacement = string_char(byte)
					position = position + 3
				else
					parseError("invalid escape sequence")
				end
				count = count + 1
				parts[count] = replacement
			else
				count = count + 1
				parts[count] = character
				position = position + 1
			end
		end
	end

	local parseValue

	local function parseNumber()
		local start = position
		if peek() == "-" then
			position = position + 1
		end
		local digitsStart = position
		while peek() >= "0" and peek() <= "9" and peek() ~= "" do
			position = position + 1
		end
		if position == digitsStart then
			parseError("invalid number")
		end
		if peek() == "." then
			position = position + 1
			local fractionStart = position
			while peek() >= "0" and peek() <= "9" and peek() ~= "" do
				position = position + 1
			end
			if position == fractionStart then
				parseError("invalid number fraction")
			end
		end
		if peek() == "e" or peek() == "E" then
			position = position + 1
			if peek() == "+" or peek() == "-" then
				position = position + 1
			end
			local exponentStart = position
			while peek() >= "0" and peek() <= "9" and peek() ~= "" do
				position = position + 1
			end
			if position == exponentStart then
				parseError("invalid number exponent")
			end
		end
		local numberText = string_sub(text, start, position - 1)
		local value = tonumber(numberText)
		if not isNumber(value) then
			parseError("number out of range")
		end
		return value
	end

	local function parseTable(depth)
		position = position + 1
		local result = {}
		local arrayIndex = 1
		skipWhitespace()
		if peek() == "}" then
			position = position + 1
			return result
		end
		while true do
			skipWhitespace()
			if position > length then
				parseError("unexpected end of input")
			end
			if peek() == "}" then
				position = position + 1
				return result
			end
			local key
			local value
			if peek() == "[" then
				position = position + 1
				key = parseValue(depth + 1)
				skipWhitespace()
				expect("]")
				skipWhitespace()
				expect("=")
				value = parseValue(depth + 1)
			else
				local savedPosition = position
				local identifier = string_match(text, "^[A-Za-z_][A-Za-z0-9_]*", position)
				if identifier then
					local afterIdentifier = position + #identifier
					local _, endPosition = string_find(text, "^[ \t\r\n]*", afterIdentifier)
					local candidatePosition = endPosition and (endPosition + 1) or afterIdentifier
					if string_sub(text, candidatePosition, candidatePosition) == "=" then
						key = identifier
						position = candidatePosition + 1
						value = parseValue(depth + 1)
					else
						position = savedPosition
						value = parseValue(depth + 1)
					end
				else
					value = parseValue(depth + 1)
				end
			end
			if key ~= nil then
				local keyType = type(key)
				if keyType ~= "string" and keyType ~= "number" and keyType ~= "boolean" then
					parseError("unsupported table key type")
				end
				if keyType == "number" and not isNumber(key) then
					parseError("invalid table key")
				end
				result[key] = value
			elseif value ~= nil then
				result[arrayIndex] = value
				arrayIndex = arrayIndex + 1
			end
			skipWhitespace()
			local separator = peek()
			if separator == "," or separator == ";" then
				position = position + 1
			elseif separator == "}" then
				position = position + 1
				return result
			else
				parseError("',' or '}' expected")
			end
		end
	end

	parseValue = function(depth)
		if depth > 64 then
			parseError("nesting too deep")
		end
		skipWhitespace()
		if position > length then
			parseError("unexpected end of input")
		end
		local character = peek()
		if character == "{" then
			return parseTable(depth)
		elseif character == '"' then
			return parseString()
		elseif character == "-" or (character >= "0" and character <= "9") then
			return parseNumber()
		else
			local identifier = string_match(text, "^[A-Za-z_][A-Za-z0-9_]*", position)
			if not identifier then
				parseError("unexpected character '" .. character .. "'")
			end
			if identifier == "true" then
				position = position + 4
				return true
			elseif identifier == "false" then
				position = position + 5
				return false
			elseif identifier == "nil" then
				position = position + 3
				return nil
			else
				parseError("unknown identifier '" .. identifier .. "'")
			end
		end
	end

	local value = parseValue(1)
	skipWhitespace()
	if position <= length then
		parseError("unexpected trailing characters")
	end
	return value
end

local function utilsValidateNumberArray(value, stack)
	if type(value) ~= "table" then
		error("serialized value is not an array of numbers", 0)
	end
	if stack[value] then
		error("serialized data contains a cyclic reference", 0)
	end
	stack[value] = true
	local count = 0
	local maxKey = 0
	for key, child in pairs(value) do
		if type(key) ~= "number" or key < 1 or key ~= math_floor(key) then
			error("serialized array contains a non-array key", 0)
		end
		if key > maxKey then
			maxKey = key
		end
		count = count + 1
		if type(child) == "number" then
			if not isNumber(child) then
				error("serialized array contains a non-finite number", 0)
			end
		elseif type(child) == "table" then
			utilsValidateNumberArray(child, stack)
		else
			error("serialized array contains unsupported type " .. type(child), 0)
		end
	end
	stack[value] = nil
	if count ~= maxKey then
		error("serialized array is sparse", 0)
	end
end

--- Serialize a nested array of finite numbers to a deterministic Lua literal
--- string using the safe codec (never executes code). Sparse arrays,
--- non-numeric entries and non-finite numbers raise an error.
---@param array table Array (or nested arrays) of finite numbers.
---@return string Serialized literal representation.
function TLP2D.Utils.serializeNumberArray(array)
	if type(array) ~= "table" then
		error("bad argument #1 'array': table expected got " .. type(array), 2)
	end
	local ok, result = pcall(function()
		utilsValidateNumberArray(array, {})
		return utilsEncodeLiteral(array)
	end)
	if not ok then
		error("failed to serialize number array: " .. tostring(result), 2)
	end
	return result
end

--- Parse and validate a string produced by serializeNumberArray().
---@param arrayBuffer string Serialized literal text.
---@return table Detached nested array of finite numbers.
function TLP2D.Utils.deserializeNumberArray(arrayBuffer)
	local ok, value = pcall(utilsParseLiteral, arrayBuffer)
	if not ok then
		error("failed to deserialize number array: " .. tostring(value), 2)
	end
	utilsValidateNumberArray(value, {})
	---@cast value table
	return value
end

--#endregion
--#region DynAABBTree

--- Dynamic AABB tree (bounding volume hierarchy). It mirrors the element
--- lifecycle of SpatialHashMap: addElement/insertElement, updateElement,
--- removeElement, containsElement, clearElements and queryAABB.
--- Elements keep mutable customData references and monotonically increasing
--- IDs; the tree periodically rebalances itself when insertion order degrades
--- the hierarchy.
---@class TLP2D.DynAABBTree
TLP2D.DynAABBTree = {}

local dynAABBTreeMetatable = { __index = TLP2D.DynAABBTree }

local function dynBoundsNormalize(minX, minY, maxX, maxY, level)
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments 'minX, minY, maxX, maxY': finite numbers expected", (level or 1) + 1)
	end
	if minX > maxX then
		minX, maxX = maxX, minX
	end
	if minY > maxY then
		minY, maxY = maxY, minY
	end
	return minX, minY, maxX, maxY
end

--- Create an empty dynamic AABB tree.
---@return TLP2D.DynAABBTree tree New empty tree.
function TLP2D.DynAABBTree.new()
	local tree = {
		_elementLatestID = 0,
		_elements = {},
		_nodes = {},
		_nextNodeID = 1,
		_freeNodeIDs = {},
		_root = nil,
		_placedCount = 0,
	}
	return setmetatable(tree, dynAABBTreeMetatable)
end

local function dynNodePerimeter(node)
	-- Keep both differences intact. Reassociation changes insertion ties.
	local width, height = node.maxX - node.minX, node.maxY - node.minY
	return 2 * (width + height)
end

local function dynNodeUnionPerimeter(node, minX, minY, maxX, maxY)
	local uMinX = node.minX < minX and node.minX or minX
	local uMinY = node.minY < minY and node.minY or minY
	local uMaxX = node.maxX > maxX and node.maxX or maxX
	local uMaxY = node.maxY > maxY and node.maxY or maxY
	local width, height = uMaxX - uMinX, uMaxY - uMinY
	return 2 * (width + height)
end

local function TLP2D_DynAABBTree_allocateNode(tree)
	local id = table.remove(tree._freeNodeIDs)
	local node
	if id then
		node = tree._nodes[id]
	else
		id = tree._nextNodeID
		tree._nextNodeID = id + 1
		node = {}
		tree._nodes[id] = node
	end
	node.id = id
	node.parent = nil
	node.left = nil
	node.right = nil
	node.height = 0
	node.elementID = nil
	node.minX = 0
	node.minY = 0
	node.maxX = 0
	node.maxY = 0
	return id, node
end

local function dynFreeNode(tree, nodeID)
	local node = tree._nodes[nodeID]
	if not node then
		return
	end
	node.parent = nil
	node.left = nil
	node.right = nil
	node.elementID = nil
	tree._freeNodeIDs[#tree._freeNodeIDs + 1] = nodeID
end

local function dynRefitFrom(tree, nodeID)
	local nodes = tree._nodes
	local id = nodeID
	while id do
		local node = nodes[id]
		if node.left then
			local left = nodes[node.left]
			local right = nodes[node.right]
			node.minX = left.minX < right.minX and left.minX or right.minX
			node.minY = left.minY < right.minY and left.minY or right.minY
			node.maxX = left.maxX > right.maxX and left.maxX or right.maxX
			node.maxY = left.maxY > right.maxY and left.maxY or right.maxY
			local leftHeight = left.height
			local rightHeight = right.height
			node.height = (leftHeight > rightHeight and leftHeight or rightHeight) + 1
		end
		id = node.parent
	end
end

local function dynLog2Ceil(value)
	local result = 0
	local power = 1
	while power < value do
		power = power * 2
		result = result + 1
	end
	return result
end

local function dynBuildSubtree(tree, ids, depth)
	local count = #ids
	if count == 0 then
		return nil
	elseif count == 1 then
		return ids[1]
	end
	local nodes = tree._nodes
	local minCenterX = math_huge
	local minCenterY = math_huge
	local maxCenterX = -math_huge
	local maxCenterY = -math_huge
	for i = 1, count do
		local node = nodes[ids[i]]
		local centerX = (node.minX + node.maxX) * 0.5
		local centerY = (node.minY + node.maxY) * 0.5
		if centerX < minCenterX then
			minCenterX = centerX
		end
		if centerX > maxCenterX then
			maxCenterX = centerX
		end
		if centerY < minCenterY then
			minCenterY = centerY
		end
		if centerY > maxCenterY then
			maxCenterY = centerY
		end
	end
	local splitX = (maxCenterX - minCenterX) >= (maxCenterY - minCenterY)
	table_sort(ids, function(a, b)
		local nodeA = nodes[a]
		local nodeB = nodes[b]
		local centerA, centerB
		if splitX then
			centerA = nodeA.minX + nodeA.maxX
			centerB = nodeB.minX + nodeB.maxX
		else
			centerA = nodeA.minY + nodeA.maxY
			centerB = nodeB.minY + nodeB.maxY
		end
		if centerA == centerB then
			return a < b
		end
		return centerA < centerB
	end)
	local middle = math_floor(count * 0.5)
	local leftIDs = {}
	local rightIDs = {}
	for i = 1, middle do
		leftIDs[i] = ids[i]
	end
	for i = middle + 1, count do
		rightIDs[i - middle] = ids[i]
	end
	local leftRoot = dynBuildSubtree(tree, leftIDs, depth + 1)
	local rightRoot = dynBuildSubtree(tree, rightIDs, depth + 1)
	local parentID, parent = TLP2D_DynAABBTree_allocateNode(tree)
	parent.left = leftRoot
	parent.right = rightRoot
	parent.elementID = nil
	nodes[leftRoot].parent = parentID
	nodes[rightRoot].parent = parentID
	local left = nodes[leftRoot]
	local right = nodes[rightRoot]
	parent.minX = left.minX < right.minX and left.minX or right.minX
	parent.minY = left.minY < right.minY and left.minY or right.minY
	parent.maxX = left.maxX > right.maxX and left.maxX or right.maxX
	parent.maxY = left.maxY > right.maxY and left.maxY or right.maxY
	parent.height = (left.height > right.height and left.height or right.height) + 1
	return parentID
end

local function dynRebuild(tree)
	-- Reclaim every node and rebuild a balanced hierarchy from current leaves.
	tree._nodes = {}
	tree._nextNodeID = 1
	tree._freeNodeIDs = {}
	tree._root = nil
	local ids = {}
	for elementID, element in pairs(tree._elements) do
		element.nodeID = nil
		if element.minX ~= nil then
			local nodeID, node = TLP2D_DynAABBTree_allocateNode(tree)
			node.minX = element.minX
			node.minY = element.minY
			node.maxX = element.maxX
			node.maxY = element.maxY
			node.elementID = elementID
			element.nodeID = nodeID
			ids[#ids + 1] = nodeID
		end
	end
	if #ids > 0 then
		tree._root = dynBuildSubtree(tree, ids, 0)
	end
	tree._placedCount = #ids
end

local function dynMaybeRebuild(tree)
	if tree._placedCount <= 1 then
		return
	end
	local rootID = tree._root
	if not rootID then
		return
	end
	local limit = 2 * dynLog2Ceil(tree._placedCount + 1) + 8
	if tree._nodes[rootID].height > limit then
		dynRebuild(tree)
	end
end

local function TLP2D_DynAABBTree_findBestSibling(tree, leafID)
	local nodes = tree._nodes
	local leaf = nodes[leafID]
	local nodeID = tree._root
	while true do
		local node = nodes[nodeID]
		if not node.left then
			return nodeID
		end
		local left = nodes[node.left]
		local right = nodes[node.right]
		local area = dynNodePerimeter(node)
		local combinedArea = dynNodeUnionPerimeter(node, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY)
		local cost = 2 * combinedArea
		local inheritanceCost = 2 * (combinedArea - area)
		local costLeft
		if left.left then
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY)
				- dynNodePerimeter(left)
				+ inheritanceCost
		else
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) + inheritanceCost
		end
		local costRight
		if right.left then
			costRight = dynNodeUnionPerimeter(right, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY)
				- dynNodePerimeter(right)
				+ inheritanceCost
		else
			costRight = dynNodeUnionPerimeter(right, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) + inheritanceCost
		end
		if cost < costLeft and cost < costRight then
			return nodeID
		end
		if costLeft < costRight then
			nodeID = node.left
		else
			nodeID = node.right
		end
	end
end

local function dynBalancePath(tree, nodeID)
	local nodes = tree._nodes
	local iA = nodeID
	while iA do
		local A = nodes[iA]
		local iB, iC = A.left, A.right
		if not iB or not iC then
			iA = A.parent
		else
			local B, C = nodes[iB], nodes[iC]
			local balance = C.height - B.height
			local nextID = A.parent
			if balance > 1 then
				local iF = A.parent
				nextID = iF
				local iG = C.left
				local iH = C.right
				local G, H = nodes[iG], nodes[iH]
				C.parent = iF
				C.left = iA
				A.parent = iC
				A.right = iG
				if iG then
					G.parent = iA
				end
				if iF then
					local F = nodes[iF]
					if F.left == iA then
						F.left = iC
					else
						F.right = iC
					end
				else
					tree._root = iC
				end
				A.minX = B.minX < G.minX and B.minX or G.minX
				A.minY = B.minY < G.minY and B.minY or G.minY
				A.maxX = B.maxX > G.maxX and B.maxX or G.maxX
				A.maxY = B.maxY > G.maxY and B.maxY or G.maxY
				A.height = (B.height > G.height and B.height or G.height) + 1
				C.minX = A.minX < H.minX and A.minX or H.minX
				C.minY = A.minY < H.minY and A.minY or H.minY
				C.maxX = A.maxX > H.maxX and A.maxX or H.maxX
				C.maxY = A.maxY > H.maxY and A.maxY or H.maxY
				C.height = (A.height > H.height and A.height or H.height) + 1
			elseif balance < -1 then
				local iF = A.parent
				nextID = iF
				local iG = B.left
				local iH = B.right
				local G, H = nodes[iG], nodes[iH]
				B.parent = iF
				B.right = iA
				A.parent = iB
				A.left = iH
				if iH then
					H.parent = iA
				end
				if iF then
					local F = nodes[iF]
					if F.left == iA then
						F.left = iB
					else
						F.right = iB
					end
				else
					tree._root = iB
				end
				A.minX = H.minX < C.minX and H.minX or C.minX
				A.minY = H.minY < C.minY and H.minY or C.minY
				A.maxX = H.maxX > C.maxX and H.maxX or C.maxX
				A.maxY = H.maxY > C.maxY and H.maxY or C.maxY
				A.height = (H.height > C.height and H.height or C.height) + 1
				B.minX = G.minX < A.minX and G.minX or A.minX
				B.minY = G.minY < A.minY and G.minY or A.minY
				B.maxX = G.maxX > A.maxX and G.maxX or A.maxX
				B.maxY = G.maxY > A.maxY and G.maxY or A.maxY
				B.height = (G.height > A.height and G.height or A.height) + 1
			end
			iA = nextID
		end
	end
end

local function TLP2D_DynAABBTree_insertLeaf(tree, elementID, element)
	local nodes = tree._nodes
	local leafID, leaf = TLP2D_DynAABBTree_allocateNode(tree)
	leaf.minX = element.minX
	leaf.minY = element.minY
	leaf.maxX = element.maxX
	leaf.maxY = element.maxY
	leaf.elementID = elementID
	element.nodeID = leafID
	tree._placedCount = tree._placedCount + 1
	if not tree._root then
		tree._root = leafID
		return
	end
	local siblingID = TLP2D_DynAABBTree_findBestSibling(tree, leafID)
	local sibling = nodes[siblingID]
	local oldParentID = sibling.parent
	local newParentID, newParent = TLP2D_DynAABBTree_allocateNode(tree)
	newParent.parent = oldParentID
	newParent.left = siblingID
	newParent.right = leafID
	newParent.elementID = nil
	leaf.parent = newParentID
	sibling.parent = newParentID
	newParent.minX = sibling.minX < leaf.minX and sibling.minX or leaf.minX
	newParent.minY = sibling.minY < leaf.minY and sibling.minY or leaf.minY
	newParent.maxX = sibling.maxX > leaf.maxX and sibling.maxX or leaf.maxX
	newParent.maxY = sibling.maxY > leaf.maxY and sibling.maxY or leaf.maxY
	newParent.height = sibling.height + 1
	if oldParentID then
		local oldParent = nodes[oldParentID]
		if oldParent.left == siblingID then
			oldParent.left = newParentID
		else
			oldParent.right = newParentID
		end
		dynRefitFrom(tree, oldParentID)
	else
		tree._root = newParentID
	end
	dynBalancePath(tree, newParentID)
end

local function TLP2D_DynAABBTree_removeLeaf(tree, element)
	local nodes = tree._nodes
	local leafID = element.nodeID
	if not leafID then
		return
	end
	local leaf = nodes[leafID]
	if not leaf then
		element.nodeID = nil
		return
	end
	tree._placedCount = tree._placedCount - 1
	if leafID == tree._root then
		tree._root = nil
		dynFreeNode(tree, leafID)
		element.nodeID = nil
		return
	end
	local parentID = leaf.parent
	local parent = nodes[parentID]
	local grandParentID = parent.parent
	local siblingID = parent.left == leafID and parent.right or parent.left
	if grandParentID then
		local grandParent = nodes[grandParentID]
		if grandParent.left == parentID then
			grandParent.left = siblingID
		else
			grandParent.right = siblingID
		end
		nodes[siblingID].parent = grandParentID
		dynFreeNode(tree, leafID)
		dynFreeNode(tree, parentID)
		dynRefitFrom(tree, grandParentID)
	else
		tree._root = siblingID
		nodes[siblingID].parent = nil
		dynFreeNode(tree, leafID)
		dynFreeNode(tree, parentID)
	end
	element.nodeID = nil
end

--- Remove every element and reset the tree nodes. Element IDs keep increasing
--- from the previous maximum so stale IDs never alias new elements.
function TLP2D.DynAABBTree:clearElements()
	self._elements = {}
	self._nodes = {}
	self._nextNodeID = 1
	self._freeNodeIDs = {}
	self._root = nil
	self._placedCount = 0
end

--- Clear lazily built caches. The dynamic tree keeps no lazy caches, so this
--- method exists for API symmetry with SpatialHashMap.
function TLP2D.DynAABBTree:clearCaches()
	-- The tree has no lazily-built caches yet; kept for API symmetry.
end

--- Allocate an unplaced element ID with arbitrary caller data. The element is
--- not inserted into the hierarchy until insertElement/updateElement is called.
---@param customData any Payload attached to the element (never modified by the tree).
---@return integer elementID Monotonic element identifier.
function TLP2D.DynAABBTree:addElement(customData)
	local elementID = self._elementLatestID + 1
	self._elementLatestID = elementID
	self._elements[elementID] = {
		elementID = elementID,
		customData = customData,
		placed = false,
	}
	return elementID
end

--- Check whether an element ID is currently allocated.
---@param elementID integer Element identifier to test.
---@return boolean exists True when the element ID is allocated.
function TLP2D.DynAABBTree:containsElement(elementID)
	return self._elements[elementID] ~= nil
end

--- Allocate and insert an element with the given world-space bounds. Bounds
--- are finite numbers and are normalized when min/max are swapped.
---@param minX number Minimum X extent.
---@param minY number Minimum Y extent.
---@param maxX number Maximum X extent.
---@param maxY number Maximum Y extent.
---@param customData any Payload attached to the element.
---@return integer elementID New element identifier.
function TLP2D.DynAABBTree:insertElement(minX, minY, maxX, maxY, customData)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	local elementID = self:addElement(customData)
	local element = self._elements[elementID]
	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY
	element.placed = true
	TLP2D_DynAABBTree_insertLeaf(self, elementID, element)
	dynMaybeRebuild(self)
	return elementID
end

--- Move an existing element to new bounds. Passing no bounds (all four nil)
--- removes the element from the hierarchy while keeping its ID allocated.
--- Returns false when the element ID does not exist.
---@param elementID integer Element identifier returned by addElement/insertElement.
---@param minX? number Minimum X extent; omit all four bounds to unplace.
---@param minY? number Minimum Y extent.
---@param maxX? number Maximum X extent.
---@param maxY? number Maximum Y extent.
---@return boolean updated True when the element exists and was updated.
function TLP2D.DynAABBTree:updateElement(elementID, minX, minY, maxX, maxY)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		if element.nodeID then
			TLP2D_DynAABBTree_removeLeaf(self, element)
		end
		element.placed = false
		element.minX, element.minY, element.maxX, element.maxY = nil, nil, nil, nil
		dynMaybeRebuild(self)
		return true
	end
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	if element.nodeID then
		TLP2D_DynAABBTree_removeLeaf(self, element)
	end
	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY
	element.placed = true
	TLP2D_DynAABBTree_insertLeaf(self, elementID, element)
	dynMaybeRebuild(self)
	return true
end

--- Remove an element from the hierarchy and free its ID.
---@param elementID integer Element identifier.
---@return boolean removed True when the element existed and was removed.
function TLP2D.DynAABBTree:removeElement(elementID)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if element.nodeID then
		TLP2D_DynAABBTree_removeLeaf(self, element)
	end
	self._elements[elementID] = nil
	dynMaybeRebuild(self)
	return true
end

--- Get the stored bounds of a placed element.
---@param elementID integer Element identifier.
---@return number? minX Minimum X extent, or nil when absent/unplaced.
---@return number? minY Minimum Y extent, or nil when absent/unplaced.
---@return number? maxX Maximum X extent, or nil when absent/unplaced.
---@return number? maxY Maximum Y extent, or nil when absent/unplaced.
function TLP2D.DynAABBTree:getElementBounds(elementID)
	local element = self._elements[elementID]
	if element and element.placed then
		return element.minX, element.minY, element.maxX, element.maxY
	end
	return nil
end

--- Count allocated elements, including unplaced ones.
---@return integer count Total allocated element count.
function TLP2D.DynAABBTree:getElementCount()
	local count = 0
	for _ in pairs(self._elements) do
		count = count + 1
	end
	return count
end

--- Count elements currently placed in the hierarchy.
---@return integer count Number of placed elements.
function TLP2D.DynAABBTree:getPlacedCount()
	return self._placedCount
end

--- Get the current hierarchy height (0 for an empty tree).
---@return integer height Tree height in edges.
function TLP2D.DynAABBTree:getHeight()
	if self._root then
		return self._nodes[self._root].height
	end
	return 0
end

--- Return all placed elements whose bounds overlap the query AABB (inclusive
--- touching). The returned list is freshly allocated and unordered.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.DynAABBTreeElement[] elements Overlapping elements (fresh array).
function TLP2D.DynAABBTree:queryAABB(minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	local results = {}
	if not self._root then
		return results
	end
	local nodes = self._nodes
	local stack = { self._root }
	local stackSize = 1
	local resultCount = 0
	while stackSize > 0 do
		local nodeID = stack[stackSize]
		stack[stackSize] = nil
		stackSize = stackSize - 1
		local node = nodes[nodeID]
		if node and node.maxX >= minX and node.minX <= maxX and node.maxY >= minY and node.minY <= maxY then
			if node.left then
				stackSize = stackSize + 1
				stack[stackSize] = node.left
				stackSize = stackSize + 1
				stack[stackSize] = node.right
			else
				local element = self._elements[node.elementID]
				if element then
					resultCount = resultCount + 1
					results[resultCount] = element
				end
			end
		end
	end
	return results
end

--- Static alias for queryAABB(). Useful when passing the query as a callback.
---@param tree TLP2D.DynAABBTree Tree to query.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.DynAABBTreeElement[] elements Overlapping elements (fresh array).
function TLP2D.DynAABBTree.query(tree, minX, minY, maxX, maxY)
	return tree:queryAABB(minX, minY, maxX, maxY)
end

--- Private allocation-free query used by the World broadphase. Instead of
--- returning a fresh array it fills a caller-provided reusable results table
--- and returns the number of written entries. The caller owns both tables.
function physicsInternal.dynTreeQueryInto(tree, minX, minY, maxX, maxY, stack, results)
	minX, minY, maxX, maxY = dynBoundsNormalize(minX, minY, maxX, maxY, 1)
	if not tree._root then
		return 0
	end
	local nodes = tree._nodes
	local stackSize = 1
	stack[1] = tree._root
	local count = 0
	while stackSize > 0 do
		local nodeID = stack[stackSize]
		stack[stackSize] = nil
		stackSize = stackSize - 1
		local node = nodes[nodeID]
		if node and node.maxX >= minX and node.minX <= maxX and node.maxY >= minY and node.minY <= maxY then
			if node.left then
				stackSize = stackSize + 1
				stack[stackSize] = node.left
				stackSize = stackSize + 1
				stack[stackSize] = node.right
			else
				local element = tree._elements[node.elementID]
				if element then
					count = count + 1
					results[count] = element
				end
			end
		end
	end
	return count
end

--#endregion

--#region SpatialHashMap

--- Uniform-grid spatial hash broadphase. Elements can span multiple cells;
--- queries return each overlapping element once. Cell keys are collision-free
--- strings derived from exact floor grid coordinates.
---@class TLP2D.SpatialHashMap
TLP2D.SpatialHashMap = {}

local spatialHashMapMetatable = { __index = TLP2D.SpatialHashMap }

--- Default cell size used by SpatialHashMap.new() when gridSize is omitted.
--- This value is public and mutable; changing it affects newly created hashes
--- only. Positive finite numbers are valid.
---@type number
TLP2D.SpatialHashMap.DefaultGridSize = 50
--- Default maximum footprint (in cells) allowed per element when maximumCells
--- is omitted. Public and mutable; changing it affects newly created hashes
--- only. Positive integers are valid.
---@type integer
TLP2D.SpatialHashMap.DefaultMaximumCells = 100000

local function spatialHashMapValidateGridSize(gridSize, argIndex, argName, level)
	if not isNumber(gridSize) or gridSize <= 0 then
		error(
			string_format("bad argument #%d '%s': finite number greater than 0 expected", argIndex, argName),
			(level or 1) + 1
		)
	end
	return gridSize
end

local function spatialHashMapValidateMaximumCells(maximumCells, argIndex, argName, level)
	if not isInteger(maximumCells) or maximumCells < 1 then
		error(
			string_format(
				"bad argument #%d '%s': positive integer expected got %s",
				argIndex,
				argName,
				tostring(maximumCells)
			),
			(level or 1) + 1
		)
	end
	return maximumCells
end

local function spatialHashMapValidateBounds(minX, minY, maxX, maxY, level)
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments 'minX, minY, maxX, maxY': finite numbers expected", (level or 1) + 1)
	end
	if minX > maxX then
		minX, maxX = maxX, minX
	end
	if minY > maxY then
		minY, maxY = maxY, minY
	end
	return minX, minY, maxX, maxY
end

--- Create an empty spatial hash.
---@param gridSize? number Positive finite cell size in world units. Defaults to TLP2D.SpatialHashMap.DefaultGridSize.
---@param maximumCells? integer Maximum cells one element or query may span. Defaults to TLP2D.SpatialHashMap.DefaultMaximumCells.
---@return TLP2D.SpatialHashMap spatialHashMap New empty spatial hash.
function TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	if gridSize == nil then
		gridSize = TLP2D.SpatialHashMap.DefaultGridSize
	end
	if maximumCells == nil then
		maximumCells = TLP2D.SpatialHashMap.DefaultMaximumCells
	end
	spatialHashMapValidateGridSize(gridSize, 1, "gridSize", 2)
	spatialHashMapValidateMaximumCells(maximumCells, 2, "maximumCells", 2)
	local spatialHashMap = {
		_gridSize = gridSize,
		_invGridSize = 1 / gridSize,
		_maximumCells = maximumCells,
		_elementLatestID = 0,
		_elements = {},
		_cellRows = {},
		_freeGrids = {},
	}
	return setmetatable(spatialHashMap, spatialHashMapMetatable)
end

--- Remove all elements and grid buckets. Element IDs stay monotonic so stale
--- identifiers can never refer to newly added elements.
function TLP2D.SpatialHashMap:clearElements()
	-- IDs stay monotonic so old IDs/iterators never alias newly inserted elements.
	self._elements = {}
	self._cellRows = {}
	self._freeGrids = {}
end

--- Remove empty grid buckets left in the internal cell map.
function TLP2D.SpatialHashMap:clearCaches()
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids
	for gx, row in pairs(cellRows) do
		for gy, grid in pairs(row) do
			if not grid.list[1] then
				row[gy] = nil
				grid.gx, grid.gy = nil, nil
				freeGrids[#freeGrids + 1] = grid
			end
		end
		if next(row) == nil then
			cellRows[gx] = nil
		end
	end
end

--- Convert a world position to the integer grid cell containing it.
---@param x number World X coordinate.
---@param y number World Y coordinate.
---@return integer gridX Floor(x / gridSize).
---@return integer gridY Floor(y / gridSize).
function TLP2D.SpatialHashMap:reducePosition(x, y)
	assertFiniteNumber(x, 1, "x", 1)
	assertFiniteNumber(y, 2, "y", 1)
	local invSize = self._invGridSize
	return math_floor(x * invSize), math_floor(y * invSize)
end

--- Convert integer grid coordinates back to the world-space cell origin.
---@param gridX number Grid X coordinate.
---@param gridY number Grid Y coordinate.
---@return number posX gridX * gridSize.
---@return number posY gridY * gridSize.
function TLP2D.SpatialHashMap:unwrapPosition(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	local size = self._gridSize
	return gridX * size, gridY * size
end

--- Exact, collision-free cell key. The cell indices are computed with floor so
--- grid coordinate inputs need not be pre-rounded; non-integers address the
--- cell containing that grid coordinate.
---@param gridX number Grid X coordinate.
---@param gridY number Grid Y coordinate.
---@return string hashKey Unique key for the floored cell.
function TLP2D.SpatialHashMap:hashGrid(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	return string_format("%.17g,%.17g", math_floor(gridX), math_floor(gridY))
end

--- Hash a world position to the key of its containing grid cell.
---@param posX number World X coordinate.
---@param posY number World Y coordinate.
---@return string hashKey Cell key.
function TLP2D.SpatialHashMap:hashPosition(posX, posY)
	local gridX, gridY = self:reducePosition(posX, posY)
	return self:hashGrid(gridX, gridY)
end

--- Current cell size in world units.
---@return number gridSize Positive cell size.
function TLP2D.SpatialHashMap:getGridSize()
	return self._gridSize
end

--- Current maximum number of cells one element or query may span.
---@return integer maximumCells Positive integer cell limit.
function TLP2D.SpatialHashMap:getMaximumCells()
	return self._maximumCells
end

--- Count allocated elements, including those without bounds.
---@return integer count Total allocated element count.
function TLP2D.SpatialHashMap:getElementCount()
	local count = 0
	for _ in pairs(self._elements) do
		count = count + 1
	end
	return count
end

--- Get the stored bounds of an element that has a placement.
---@param elementID integer Element identifier.
---@return number? minX Minimum X extent, or nil when absent/unplaced.
---@return number? minY Minimum Y extent, or nil when absent/unplaced.
---@return number? maxX Maximum X extent, or nil when absent/unplaced.
---@return number? maxY Maximum Y extent, or nil when absent/unplaced.
function TLP2D.SpatialHashMap:getElementBounds(elementID)
	local element = self._elements[elementID]
	if element and element.minX ~= nil then
		return element.minX, element.minY, element.maxX, element.maxY
	end
	return nil
end

local function spatialHashMapGetCellRange(self, minX, minY, maxX, maxY, allowFallback)
	local invGridSize = self._invGridSize
	local minGridX = math_floor(minX * invGridSize)
	local minGridY = math_floor(minY * invGridSize)
	local maxGridX = math_floor(maxX * invGridSize)
	local maxGridY = math_floor(maxY * invGridSize)
	local width = maxGridX - minGridX + 1
	local height = maxGridY - minGridY + 1
	if
		width <= 0
		or height <= 0
		or not isNumber(width)
		or not isNumber(height)
		or width * height > self._maximumCells
	then
		if allowFallback then
			return nil
		end
		error("argument bounds span too many spatial hash cells", 0)
	end
	return minGridX, minGridY, maxGridX, maxGridY
end

function physicsInternal.validateHashPlacement(map, bounds)
	local a, b, c, d = spatialHashMapValidateBounds(bounds[1], bounds[2], bounds[3], bounds[4], 1)
	spatialHashMapGetCellRange(map, a, b, c, d)
end

local function spatialHashMapEmplaceElement(self, elementID, element, minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 2)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local cellGrids = element.cellGrids
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids

	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY

	local count = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			if not row then
				row = {}
				cellRows[gx] = row
			end
			local grid = row[gy]
			if not grid then
				grid = freeGrids[#freeGrids]
				if grid then
					freeGrids[#freeGrids] = nil
					grid.gx, grid.gy = gx, gy
				else
					grid = { gx = gx, gy = gy, list = {}, set = {} }
				end
				row[gy] = grid
			end
			count = count + 1
			cellGrids[count] = grid
			local list = grid.list
			local listIndex = #list + 1
			list[listIndex] = element
			grid.set[elementID] = listIndex
		end
	end
end

local function spatialHashMapEraseElement(self, elementID, element)
	local cellGrids = element.cellGrids
	local cellRows = self._cellRows
	local freeGrids = self._freeGrids

	for i = #cellGrids, 1, -1 do
		local grid = cellGrids[i]
		if grid then
			local removeIndex = grid.set[elementID]
			if removeIndex then
				local gridList = grid.list
				local lastIndex = #gridList
				if removeIndex ~= lastIndex then
					local movedElement = gridList[lastIndex]
					gridList[removeIndex] = movedElement
					grid.set[movedElement.elementID] = removeIndex
				end
				gridList[lastIndex] = nil
				grid.set[elementID] = nil
			end
			if not grid.list[1] then
				local row = cellRows[grid.gx]
				if row then
					row[grid.gy] = nil
				end
				grid.gx, grid.gy = nil, nil
				freeGrids[#freeGrids + 1] = grid
			end
		end
		cellGrids[i] = nil
	end

	element.minX, element.minY, element.maxX, element.maxY = nil, nil, nil, nil
end

--- Allocate an element ID without placing it in any grid cell.
---@param customData any Payload attached to the element.
---@return integer elementID Monotonic element identifier.
function TLP2D.SpatialHashMap:addElement(customData)
	local elementID = self._elementLatestID + 1
	self._elementLatestID = elementID
	self._elements[elementID] = {
		elementID = elementID,
		customData = customData,
		cellGrids = {},
		minX = nil,
		minY = nil,
		maxX = nil,
		maxY = nil,
	}
	return elementID
end

--- Allocate and insert an element spanning the given world-space AABB. The
--- bounds must not touch more than the instance maximumCells value.
---@param minX number Minimum X extent.
---@param minY number Minimum Y extent.
---@param maxX number Maximum X extent.
---@param maxY number Maximum Y extent.
---@param customData any Payload attached to the element.
---@return integer elementID New element identifier.
function TLP2D.SpatialHashMap:insertElement(minX, minY, maxX, maxY, customData)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local elementID = self:addElement(customData)
	spatialHashMapEmplaceElement(self, elementID, self._elements[elementID], minX, minY, maxX, maxY)
	return elementID
end

--- Check whether an element ID is currently allocated.
---@param elementID integer Element identifier to test.
---@return boolean exists True when the element ID is allocated.
function TLP2D.SpatialHashMap:containsElement(elementID)
	return self._elements[elementID] ~= nil
end

--- Update an element placement. Passing no bounds removes only its placement
--- while keeping the element ID allocated. Invalid bounds raise without changing
--- the existing placement.
---@param elementID integer Element identifier returned by addElement/insertElement.
---@param minX? number Minimum X extent; omit all four bounds to unplace.
---@param minY? number Minimum Y extent.
---@param maxX? number Maximum X extent.
---@param maxY? number Maximum Y extent.
---@return boolean updated True when the element exists and was updated.
function TLP2D.SpatialHashMap:updateElement(elementID, minX, minY, maxX, maxY)
	local element = self._elements[elementID]
	if not element then
		return false
	end
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		spatialHashMapEraseElement(self, elementID, element)
		return true
	end
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	spatialHashMapEraseElement(self, elementID, element)
	spatialHashMapEmplaceElement(self, elementID, element, minX, minY, maxX, maxY)
	return true
end

--- Remove an element and erase it from every cell it occupies.
---@param elementID integer Element identifier.
---@return boolean removed True when the element existed and was removed.
function TLP2D.SpatialHashMap:removeElement(elementID)
	local element = self._elements[elementID]
	if element then
		spatialHashMapEraseElement(self, elementID, element)
		self._elements[elementID] = nil
		return true
	end
	return false
end

--- Iterate elements in one grid cell. Returns the same generic-for triple as
--- ipairs(): iterator function, list, initial index 0. An empty cell yields an
--- empty iterator and allocates nothing.
---@param gridX number Grid X coordinate (floored).
---@param gridY number Grid Y coordinate (floored).
---@return fun(tbl: TLP2D.SpatialHashMapElement[], index: integer): TLP2D.SpatialHashMapElement
---@return TLP2D.SpatialHashMapElement[]
---@return integer
function TLP2D.SpatialHashMap:iterateGrid(gridX, gridY)
	assertFiniteNumber(gridX, 1, "gridX", 1)
	assertFiniteNumber(gridY, 2, "gridY", 1)
	local row = self._cellRows[math_floor(gridX)]
	local grid = row and row[math_floor(gridY)]
	if grid then
		return ipairs(grid.list)
	else
		return ipairs(TLP2D_Utils_emptyTable)
	end
end

--- Iterate elements in the cell containing a world position.
---@param posX number World X coordinate.
---@param posY number World Y coordinate.
---@return fun(tbl: TLP2D.SpatialHashMapElement[], index: integer): TLP2D.SpatialHashMapElement
---@return TLP2D.SpatialHashMapElement[]
---@return integer
function TLP2D.SpatialHashMap:iteratePosition(posX, posY)
	local gridX, gridY = self:reducePosition(posX, posY)
	local row = self._cellRows[gridX]
	local grid = row and row[gridY]
	if grid then
		return ipairs(grid.list)
	else
		return ipairs(TLP2D_Utils_emptyTable)
	end
end

--- Return a fresh list of all elements whose cells overlap the AABB.
---@param minX number Query minimum X.
---@param minY number Query minimum Y.
---@param maxX number Query maximum X.
---@param maxY number Query maximum Y.
---@return TLP2D.SpatialHashMapElement[] elements Deduplicated overlapping elements.
function TLP2D.SpatialHashMap:queryAABB(minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local cellRows = self._cellRows
	local seen = {}
	local results = {}
	local resultCount = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			local grid = row and row[gy]
			if grid then
				local list = grid.list
				for i = 1, #list do
					local element = list[i]
					local elementID = element.elementID
					if not seen[elementID] then
						seen[elementID] = true
						resultCount = resultCount + 1
						results[resultCount] = element
					end
				end
			end
		end
	end
	return results
end

--- Private allocation-free query used by the World broadphase. It writes
--- deduplicated element records into the caller-provided results table and
--- returns the count. The caller owns the results table and the scratch state
--- table (a reusable seen table plus a monotonically increasing stamp).
function physicsInternal.spatialHashMapQueryInto(self, minX, minY, maxX, maxY, scratch, results)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 1)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY, true)
	if not minGridX then
		-- Private sweeps and wake queries may exceed the placement budget.
		local count = 0
		for _, element in pairs(self._elements) do
			if
				element.minX
				and element.minX <= maxX
				and element.maxX >= minX
				and element.minY <= maxY
				and element.maxY >= minY
			then
				count = count + 1
				results[count] = element
			end
		end
		return count
	end
	local cellRows = self._cellRows
	local stamp = scratch.stamp + 1
	scratch.stamp = stamp
	local seen = scratch.seen
	local count = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local row = cellRows[gx]
			local grid = row and row[gy]
			if grid then
				local list = grid.list
				for i = 1, #list do
					local element = list[i]
					local elementID = element.elementID
					if seen[elementID] ~= stamp then
						seen[elementID] = stamp
						count = count + 1
						results[count] = element
					end
				end
			end
		end
	end
	return count
end

--- Change the cell size and re-bucket every placed element. The new footprint
--- of every element is validated before any state changes, so an error leaves
--- the hash unchanged.
---@param gridSize number Positive finite cell size in world units.
function TLP2D.SpatialHashMap:setGridSize(gridSize)
	spatialHashMapValidateGridSize(gridSize, 1, "gridSize", 2)
	if gridSize == self._gridSize then
		return
	end
	-- Validate every existing footprint before mutating, then rebuild.
	local placed = {}
	for elementID, element in pairs(self._elements) do
		if element.minX ~= nil then
			-- Validate the footprint under the new grid size before mutating.
			local inv = 1 / gridSize
			local minGridX = math_floor(element.minX * inv)
			local minGridY = math_floor(element.minY * inv)
			local maxGridX = math_floor(element.maxX * inv)
			local maxGridY = math_floor(element.maxY * inv)
			local footprint = (maxGridX - minGridX + 1) * (maxGridY - minGridY + 1)
			if footprint > self._maximumCells or not isNumber(footprint) then
				error("new grid size makes an existing element span too many cells", 2)
			end
			placed[#placed + 1] = elementID
		end
	end
	self._gridSize = gridSize
	self._invGridSize = 1 / gridSize
	self._cellRows = {}
	self._freeGrids = {}
	for _, element in pairs(self._elements) do
		local cellGrids = element.cellGrids
		for i = #cellGrids, 1, -1 do
			cellGrids[i] = nil
		end
	end
	for i = 1, #placed do
		local elementID = placed[i]
		local element = self._elements[elementID]
		spatialHashMapEmplaceElement(self, elementID, element, element.minX, element.minY, element.maxX, element.maxY)
	end
end

--- Change the per-element/per-query cell footprint cap and validate every
--- existing placement before mutating. Lowering the cap below an existing
--- element footprint raises and leaves the hash unchanged.
---@param maximumCells integer Positive integer cell limit.
function TLP2D.SpatialHashMap:setMaximumCells(maximumCells)
	spatialHashMapValidateMaximumCells(maximumCells, 1, "maximumCells", 2)
	if maximumCells == self._maximumCells then
		return
	end
	local invGridSize = self._invGridSize
	for _, element in pairs(self._elements) do
		if element.minX ~= nil then
			local minGridX = math_floor(element.minX * invGridSize)
			local minGridY = math_floor(element.minY * invGridSize)
			local maxGridX = math_floor(element.maxX * invGridSize)
			local maxGridY = math_floor(element.maxY * invGridSize)
			local footprint = (maxGridX - minGridX + 1) * (maxGridY - minGridY + 1)
			if footprint > maximumCells or not isNumber(footprint) then
				error("new maximumCells is smaller than an existing element footprint", 2)
			end
		end
	end
	self._maximumCells = maximumCells
end

--#endregion
--#region Collision

--- Low-level collision detection and contact query helpers. All polygon
--- vertices are in world space and all contact results are freshly allocated.
TLP2D.Collision = {}

local TLP2D_Vector_findClosestPointToSegment = TLP2D.Vector.findClosestPointToSegment

local function collisionPolygonArea2(vertices)
	local count = #vertices
	local area2 = 0
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local cross = vertex1[1] * vertex2[2] - vertex1[2] * vertex2[1]
		area2 = area2 + cross
	end
	return area2
end

local function collisionPolygonIsUsable(vertices)
	if type(vertices) ~= "table" then
		return false
	end
	local count = #vertices
	if count < 3 then
		return false
	end
	for i = 1, count do
		local vertex = vertices[i]
		if type(vertex) ~= "table" or not isNumber(vertex[1]) or not isNumber(vertex[2]) then
			return false
		end
	end
	local area2 = collisionPolygonArea2(vertices)
	return isNumber(area2) and math_abs(area2) > epsilon
end

local function collisionPolygonCenter(vertices)
	local count = #vertices
	local x, y = 0, 0
	for i = 1, count do
		local vertex = vertices[i]
		x = x + vertex[1]
		y = y + vertex[2]
	end
	return x / count, y / count
end

local function collisionProjectPolygon(vertices, axisX, axisY)
	local minValue = math_huge
	local maxValue = -math_huge
	for i = 1, #vertices do
		local vertex = vertices[i]
		local projection = vertex[1] * axisX + vertex[2] * axisY
		if projection < minValue then
			minValue = projection
		end
		if projection > maxValue then
			maxValue = projection
		end
	end
	return minValue, maxValue
end

local function collisionPolygonSAT(vertices1, vertices2, preferredX, preferredY)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return false, 0, 0, 0
	end
	local bestDepth = math_huge
	local bestAxisX, bestAxisY = 0, 0

	local center1X, center1Y = collisionPolygonCenter(vertices1)
	local center2X, center2Y = collisionPolygonCenter(vertices2)
	local centerDX, centerDY = center2X - center1X, center2Y - center1Y
	local hasPreferredDirection = false
	if centerDX * centerDX + centerDY * centerDY <= epsilon and isNumber(preferredX) and isNumber(preferredY) then
		local preferredLengthSq = preferredX * preferredX + preferredY * preferredY
		if preferredLengthSq > 0 and isNumber(preferredLengthSq) then
			hasPreferredDirection = true
		end
	end

	local function testAxes(vertices)
		local count = #vertices
		for i = 1, count do
			local vertex1 = vertices[i]
			local vertex2 = vertices[i == count and 1 or i + 1]
			local edgeX = vertex2[1] - vertex1[1]
			local edgeY = vertex2[2] - vertex1[2]
			if edgeX ~= 0 or edgeY ~= 0 then
				local axisX, axisY = TLP2D_Vector_normalize(edgeY, -edgeX)
				local min1, max1 = collisionProjectPolygon(vertices1, axisX, axisY)
				local min2, max2 = collisionProjectPolygon(vertices2, axisX, axisY)
				if max1 <= min2 or max2 <= min1 then
					return false
				end
				local overlap = math_min(max1 - min2, max2 - min1)
				local useAxis = false
				if overlap < bestDepth then
					useAxis = true
				elseif hasPreferredDirection and bestDepth < math_huge then
					local tolerance = 1e-9 * math_max(1, bestDepth)
					if
						math_abs(overlap - bestDepth) <= tolerance
						and math_abs(axisX * preferredX + axisY * preferredY)
							> math_abs(bestAxisX * preferredX + bestAxisY * preferredY)
					then
						useAxis = true
					end
				end
				if useAxis then
					bestDepth = overlap
					bestAxisX, bestAxisY = axisX, axisY
				end
			end
		end
		return true
	end

	if not testAxes(vertices1) then
		return false, 0, 0, 0
	end
	if not testAxes(vertices2) then
		return false, 0, 0, 0
	end
	if bestDepth <= 0 or not isNumber(bestDepth) then
		return false, 0, 0, 0
	end

	if centerDX * bestAxisX + centerDY * bestAxisY < 0 then
		bestAxisX, bestAxisY = -bestAxisX, -bestAxisY
	elseif hasPreferredDirection and centerDX * centerDX + centerDY * centerDY <= epsilon then
		if preferredX * bestAxisX + preferredY * bestAxisY < 0 then
			bestAxisX, bestAxisY = -bestAxisX, -bestAxisY
		end
	end
	return true, bestDepth, bestAxisX, bestAxisY
end

local function collisionPointInConvexPolygon(vertices, x, y)
	local count = #vertices
	local sign = 0
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local cross = (vertex2[1] - vertex1[1]) * (y - vertex1[2]) - (vertex2[2] - vertex1[2]) * (x - vertex1[1])
		if math_abs(cross) > 1e-12 then
			local currentSign = cross > 0 and 1 or -1
			if sign == 0 then
				sign = currentSign
			elseif sign ~= currentSign then
				return false
			end
		end
	end
	return true
end

local function collisionClosestPointOnPolygon(vertices, x, y)
	local count = #vertices
	local minSqDist = math_huge
	local bestX, bestY = vertices[1][1], vertices[1][2]
	local bestEdge = 1
	for i = 1, count do
		local vertex1 = vertices[i]
		local vertex2 = vertices[i == count and 1 or i + 1]
		local pointX, pointY, sqDist =
			TLP2D_Vector_findClosestPointToSegment(x, y, vertex1[1], vertex1[2], vertex2[1], vertex2[2])
		if sqDist < minSqDist then
			minSqDist = sqDist
			bestX, bestY = pointX, pointY
			bestEdge = i
		end
	end
	return bestX, bestY, minSqDist, bestEdge
end

local function collisionEdgeOutwardNormal(vertices, edgeIndex)
	local count = #vertices
	local vertex1 = vertices[edgeIndex]
	local vertex2 = vertices[edgeIndex == count and 1 or edgeIndex + 1]
	local edgeX = vertex2[1] - vertex1[1]
	local edgeY = vertex2[2] - vertex1[2]
	local windingSign = collisionPolygonArea2(vertices) >= 0 and 1 or -1
	return TLP2D_Vector_normalize(edgeY * windingSign, -edgeX * windingSign)
end

--- Circle versus convex polygon. Returns depth and a normal pointing from the
--- polygon toward the circle. Touching circles (distance == radius) do not
--- count as collision.
local function collisionCircleWithPolygon(vertices, circleX, circleY, radius)
	if not collisionPolygonIsUsable(vertices) or not isNumber(circleX) or not isNumber(circleY) then
		return nil, 0, 0
	end
	if not isNumber(radius) or radius <= 0 then
		return nil, 0, 0
	end
	local closestX, closestY, sqDist, edgeIndex = collisionClosestPointOnPolygon(vertices, circleX, circleY)
	local distance = math_sqrt(sqDist)
	local inside = collisionPointInConvexPolygon(vertices, circleX, circleY)
	if inside then
		local normalX, normalY
		if distance > epsilon then
			normalX, normalY = (closestX - circleX) / distance, (closestY - circleY) / distance
		else
			normalX, normalY = collisionEdgeOutwardNormal(vertices, edgeIndex)
		end
		return radius + distance, normalX, normalY, edgeIndex, closestX, closestY
	end
	if distance <= epsilon then
		local normalX, normalY = collisionEdgeOutwardNormal(vertices, edgeIndex)
		return radius, normalX, normalY, edgeIndex, closestX, closestY
	end
	if distance >= radius then
		return nil, 0, 0
	end
	return radius - distance,
		(circleX - closestX) / distance,
		(circleY - closestY) / distance,
		edgeIndex,
		closestX,
		closestY
end

local function collisionNewContact(count, x1, y1, x2, y2)
	return {
		count = count,
		list = {
			{ x1 or 0, y1 or 0 },
			{ x2 or 0, y2 or 0 },
		},
	}
end

--- Outward unit normal of one convex polygon edge. Winding sign is +1 for
--- counter-clockwise vertices and -1 for clockwise vertices. Returns nil for a
--- degenerate zero-length edge.
---@param vertices TLP2D.Vertex[] Polygon vertices.
---@param count integer Vertex count.
---@param edgeIndex integer Edge index in 1..count.
---@param windingSign integer +1 for CCW, -1 for CW.
---@return number normalX Outward unit normal X.
---@return number normalY Outward unit normal Y.
---@return boolean valid False when the edge is degenerate.
function physicsInternal.polygonEdgeNormal(vertices, count, edgeIndex, windingSign)
	local vertex1 = vertices[edgeIndex]
	local vertex2 = vertices[edgeIndex == count and 1 or edgeIndex + 1]
	local edgeX = vertex2[1] - vertex1[1]
	local edgeY = vertex2[2] - vertex1[2]
	local lengthSq = edgeX * edgeX + edgeY * edgeY
	if lengthSq <= epsilon * epsilon then
		return 0, 0, false
	end
	local invLength = 1 / math_sqrt(lengthSq)
	return edgeY * windingSign * invLength, -edgeX * windingSign * invLength, true
end

--- Signed separation of one polygon face against another polygon. Positive
--- values mean the polygons are separated along this face normal.
---@param vertices TLP2D.Vertex[] Reference polygon vertices.
---@param count integer Reference vertex count.
---@param edgeIndex integer Reference edge index.
---@param windingSign integer Reference winding sign (+1 CCW, -1 CW).
---@param otherVertices TLP2D.Vertex[] Other polygon vertices.
---@param otherCount integer Other vertex count.
---@return number? separation Negative penetration depth, or nil for a degenerate face.
---@return number normalX Outward unit face normal X.
---@return number normalY Outward unit face normal Y.
function physicsInternal.polygonFaceSeparation(vertices, count, edgeIndex, windingSign, otherVertices, otherCount)
	local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(vertices, count, edgeIndex, windingSign)
	if not valid then
		return nil, 0, 0
	end
	local faceVertex = vertices[edgeIndex]
	local faceProjection = faceVertex[1] * normalX + faceVertex[2] * normalY
	local minProjection = math_huge
	for i = 1, otherCount do
		local vertex = otherVertices[i]
		local projection = vertex[1] * normalX + vertex[2] * normalY
		if projection < minProjection then
			minProjection = projection
		end
	end
	return minProjection - faceProjection, normalX, normalY
end

--- Absolute axis hysteresis for reference-face selection. Keeping the previous
--- face when it is within this penetration tolerance avoids SAT axis flicker.
physicsInternal.axisHysteresis = 0.005

function physicsInternal.buildCircleCircleManifold(x1, y1, r1, x2, y2, r2, manifold)
	local radii = r1 + r2
	if radii <= 0 then
		return false
	end
	local dx, dy = x2 - x1, y2 - y1
	local sqDist = dx * dx + dy * dy
	if sqDist >= radii * radii then
		return false
	end
	local distance = math_sqrt(sqDist)
	local normalX, normalY = TLP2D_Vector_normalize(dx, dy)
	local depth = radii - distance
	manifold.normalX = normalX
	manifold.normalY = normalY
	manifold.depth = depth
	manifold.pointCount = 1
	manifold.referenceSide = 0
	manifold.referenceEdge = 0
	manifold.incidentEdge = 0
	local point = manifold.points[1]
	point.x = x1 + normalX * r1
	point.y = y1 + normalY * r1
	point.depth = depth
	point.featureID = 1
	return true
end

--- Builds a one-point circle-polygon manifold. The manifold normal points
--- from the circle to the polygon. Contact feature IDs are the closest polygon
--- edge index, which keeps warm-start impulses sticky while the circle rolls
--- along the same edge and cleanly drops them when it crosses a vertex.
function physicsInternal.buildCirclePolygonManifold(circleX, circleY, radius, vertices, manifold)
	local depth, normalX, normalY, edgeIndex, closestX, closestY =
		collisionCircleWithPolygon(vertices, circleX, circleY, radius)
	if not depth then
		return false
	end
	manifold.normalX = -normalX
	manifold.normalY = -normalY
	manifold.depth = depth
	manifold.pointCount = 1
	manifold.referenceSide = 0
	manifold.referenceEdge = edgeIndex or 1
	manifold.incidentEdge = 0
	local point = manifold.points[1]
	point.x = closestX
	point.y = closestY
	point.depth = depth
	point.featureID = edgeIndex or 1
	return true
end

--- Reference/incident face clipping manifold for two convex polygons. Both
--- vertex lists are world-space; winding signs are +1 for CCW and -1 for CW.
--- The manifold normal points from polygon 1 to polygon 2. Each clipping point
--- keeps a numeric feature ID derived from reference side, reference edge,
--- incident edge and the source vertex or clipping plane.
function physicsInternal.buildPolygonPolygonManifold(
	vertices1,
	count1,
	winding1,
	vertices2,
	count2,
	winding2,
	previousSide,
	previousEdge,
	previousIncidentEdge,
	manifold
)
	if count1 < 3 or count2 < 3 then
		return false
	end
	local bestSeparation = -math_huge
	local bestSide = 0
	local bestEdge = 0
	local bestNormalX, bestNormalY = 0.0, 0.0

	for edgeIndex = 1, count1 do
		local separation, normalX, normalY =
			physicsInternal.polygonFaceSeparation(vertices1, count1, edgeIndex, winding1, vertices2, count2)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY =
					separation, 1, edgeIndex, normalX, normalY
			end
		end
	end
	for edgeIndex = 1, count2 do
		local separation, normalX, normalY =
			physicsInternal.polygonFaceSeparation(vertices2, count2, edgeIndex, winding2, vertices1, count1)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY =
					separation, 2, edgeIndex, normalX, normalY
			end
		end
	end
	if bestSide == 0 or bestSeparation >= 0 then
		return false
	end

	-- Hysteresis: if the previous reference face is still penetrating and is
	-- within a tiny tolerance of the best new face, keep it. This prevents two
	-- nearly equal axes (for example a box resting flat) from flickering and
	-- invalidating feature IDs / warm-start impulses every step.
	if (previousSide == 1 or previousSide == 2) and type(previousEdge) == "number" then
		local prevVertices, prevCount, prevWinding, prevOtherVertices, prevOtherCount
		if previousSide == 1 then
			prevVertices, prevCount, prevWinding = vertices1, count1, winding1
			prevOtherVertices, prevOtherCount = vertices2, count2
		else
			prevVertices, prevCount, prevWinding = vertices2, count2, winding2
			prevOtherVertices, prevOtherCount = vertices1, count1
		end
		if previousEdge >= 1 and previousEdge <= prevCount then
			local prevSeparation, prevNX, prevNY = physicsInternal.polygonFaceSeparation(
				prevVertices,
				prevCount,
				previousEdge,
				prevWinding,
				prevOtherVertices,
				prevOtherCount
			)
			if
				prevSeparation
				and prevSeparation < 0
				and prevSeparation >= bestSeparation - physicsInternal.axisHysteresis
			then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY =
					prevSeparation, previousSide, previousEdge, prevNX, prevNY
			end
		end
	end

	local refVertices, refCount, otherVertices, otherCount, otherWinding
	if bestSide == 1 then
		refVertices, refCount = vertices1, count1
		otherVertices, otherCount, otherWinding = vertices2, count2, winding2
	else
		refVertices, refCount = vertices2, count2
		otherVertices, otherCount, otherWinding = vertices1, count1, winding1
	end

	local incidentEdge = 0
	local bestIncidentDot = math_huge
	for edgeIndex = 1, otherCount do
		local normalX, normalY, valid =
			physicsInternal.polygonEdgeNormal(otherVertices, otherCount, edgeIndex, otherWinding)
		if valid then
			local dot = normalX * bestNormalX + normalY * bestNormalY
			if dot < bestIncidentDot then
				bestIncidentDot = dot
				incidentEdge = edgeIndex
			end
		end
	end
	if incidentEdge == 0 then
		return false
	end
	if previousSide == bestSide and previousEdge == bestEdge and type(previousIncidentEdge) == "number" then
		if previousIncidentEdge >= 1 and previousIncidentEdge <= otherCount then
			local normalX, normalY, valid =
				physicsInternal.polygonEdgeNormal(otherVertices, otherCount, previousIncidentEdge, otherWinding)
			if valid then
				local dot = normalX * bestNormalX + normalY * bestNormalY
				if dot <= bestIncidentDot + 1e-9 then
					bestIncidentDot = dot
					incidentEdge = previousIncidentEdge
				end
			end
		end
	end

	local refVertexA = refVertices[bestEdge]
	local refVertexB = refVertices[bestEdge == refCount and 1 or bestEdge + 1]
	local edgeX = refVertexB[1] - refVertexA[1]
	local edgeY = refVertexB[2] - refVertexA[2]
	local edgeLengthSq = edgeX * edgeX + edgeY * edgeY
	if edgeLengthSq <= epsilon * epsilon then
		return false
	end
	local invEdgeLength = 1 / math_sqrt(edgeLengthSq)
	local tangentX = edgeX * invEdgeLength
	local tangentY = edgeY * invEdgeLength

	local incidentA = otherVertices[incidentEdge]
	local incidentB = otherVertices[incidentEdge == otherCount and 1 or incidentEdge + 1]
	local ax, ay, featureCodeA = incidentA[1], incidentA[2], 0
	local bx, by, featureCodeB = incidentB[1], incidentB[2], 1
	local baseFeature = (((bestSide - 1) * 65536 + bestEdge) * 65536 + incidentEdge) * 8

	-- Clip the incident edge against the lower side plane at reference vertex A.
	local distanceA = (ax - refVertexA[1]) * tangentX + (ay - refVertexA[2]) * tangentY
	local distanceB = (bx - refVertexA[1]) * tangentX + (by - refVertexA[2]) * tangentY
	if distanceA < 0 and distanceB < 0 then
		return false
	elseif distanceA < 0 then
		local s = distanceA / (distanceA - distanceB)
		ax, ay, featureCodeA = ax + (bx - ax) * s, ay + (by - ay) * s, 2
	elseif distanceB < 0 then
		local s = distanceB / (distanceB - distanceA)
		bx, by, featureCodeB = bx + (ax - bx) * s, by + (ay - by) * s, 2
	end

	-- Clip against the upper side plane at reference vertex B.
	distanceA = (ax - refVertexB[1]) * tangentX + (ay - refVertexB[2]) * tangentY
	distanceB = (bx - refVertexB[1]) * tangentX + (by - refVertexB[2]) * tangentY
	if distanceA > 0 and distanceB > 0 then
		return false
	elseif distanceA > 0 then
		local s = distanceA / (distanceA - distanceB)
		ax, ay, featureCodeA = ax + (bx - ax) * s, ay + (by - ay) * s, 3
	elseif distanceB > 0 then
		local s = distanceB / (distanceB - distanceA)
		bx, by, featureCodeB = bx + (ax - bx) * s, by + (ay - by) * s, 3
	end

	-- Keep only points behind (or on) the reference face.
	local separationA = (ax - refVertexA[1]) * bestNormalX + (ay - refVertexA[2]) * bestNormalY
	local separationB = (bx - refVertexA[1]) * bestNormalX + (by - refVertexA[2]) * bestNormalY
	local keepA = separationA <= 1e-12
	local keepB = separationB <= 1e-12
	if not keepA and not keepB then
		return false
	end
	if keepA and keepB then
		local dx, dy = ax - bx, ay - by
		if dx * dx + dy * dy <= epsilon * epsilon then
			keepB = false
		end
	end

	local pointCount = 0
	if keepA then
		pointCount = pointCount + 1
		local point = manifold.points[pointCount]
		point.x = ax
		point.y = ay
		point.depth = separationA < 0 and -separationA or 0
		point.featureID = baseFeature + featureCodeA
	end
	if keepB then
		pointCount = pointCount + 1
		local point = manifold.points[pointCount]
		point.x = bx
		point.y = by
		point.depth = separationB < 0 and -separationB or 0
		point.featureID = baseFeature + featureCodeB
	end
	if pointCount == 2 then
		local point1 = manifold.points[1]
		local point2 = manifold.points[2]
		if point1.x * tangentX + point1.y * tangentY > point2.x * tangentX + point2.y * tangentY then
			point1.x, point2.x = point2.x, point1.x
			point1.y, point2.y = point2.y, point1.y
			point1.depth, point2.depth = point2.depth, point1.depth
			point1.featureID, point2.featureID = point2.featureID, point1.featureID
		end
	end

	if bestSide == 1 then
		manifold.normalX, manifold.normalY = bestNormalX, bestNormalY
	else
		manifold.normalX, manifold.normalY = -bestNormalX, -bestNormalY
	end
	manifold.depth = -bestSeparation
	manifold.pointCount = pointCount
	manifold.referenceSide = bestSide
	manifold.referenceEdge = bestEdge
	manifold.incidentEdge = incidentEdge
	return true
end

--- Test two AABBs for strict overlap. Touching edges/corners are not an overlap.
---@param aabb1 TLP2D.AABB First AABB {minX, minY, maxX, maxY}.
---@param aabb2 TLP2D.AABB Second AABB {minX, minY, maxX, maxY}.
---@return boolean overlapping True when the interiors overlap.
function TLP2D.Collision.checkAABB(aabb1, aabb2)
	return not (aabb1[3] <= aabb2[1] or aabb2[3] <= aabb1[1] or aabb1[4] <= aabb2[2] or aabb2[4] <= aabb1[2])
end

local TLP2D_Collision_checkAABB = TLP2D.Collision.checkAABB

--- Test two circles for strict overlap. Tangency and non-positive radii do
--- not count as a collision.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@param r2 number Circle 2 radius.
---@return boolean overlapping True when the circles overlap.
function TLP2D.Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)
	local radii = r1 + r2
	if not isNumber(radii) or radii <= 0 then
		return false
	end
	local dx, dy = x2 - x1, y2 - y1
	return dx * dx + dy * dy < radii * radii
end

--- Compute circle-circle overlap depth and unit normal pointing from circle 1
--- to circle 2. Returns nil, 0, 0 when separated, touching or invalid.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@param r2 number Circle 2 radius.
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from circle 1 to circle 2 (0 when no hit).
---@return number normalY Unit normal Y from circle 1 to circle 2 (0 when no hit).
function TLP2D.Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)
	if not (isNumber(x1) and isNumber(y1) and isNumber(r1) and isNumber(x2) and isNumber(y2) and isNumber(r2)) then
		return nil, 0, 0
	end
	local radii = r1 + r2
	if radii <= 0 then
		return nil, 0, 0
	end
	local dx, dy = x2 - x1, y2 - y1
	local sqDist = dx * dx + dy * dy
	if sqDist >= radii * radii then
		return nil, 0, 0
	end
	local distance = math_sqrt(sqDist)
	local normalX, normalY = TLP2D_Vector_normalize(dx, dy)
	return radii - distance, normalX, normalY
end

--- Test two convex world-space polygons for strict overlap using SAT.
--- Invalid (fewer than 3 vertices, degenerate or non-finite) polygons never
--- collide. Touching polygons are reported as separated.
---@param vertices1 TLP2D.Vertex[] First convex polygon vertices in world space.
---@param vertices2 TLP2D.Vertex[] Second convex polygon vertices in world space.
---@return boolean overlapping True when the polygons overlap.
function TLP2D.Collision.checkPolygonWithPolygon(vertices1, vertices2)
	local hit = collisionPolygonSAT(vertices1, vertices2)
	return hit
end

--- Compute polygon-polygon overlap depth and unit normal (from polygon 1 to
--- polygon 2). Vertices are world-space convex polygons. The supplied body
--- positions x1,y1,x2,y2 are only used as a deterministic direction tie-breaker
--- when both polygon centers coincide.
---@param x1 number Polygon 1 reference position X.
---@param y1 number Polygon 1 reference position Y.
---@param vertices1 TLP2D.Vertex[] Polygon 1 world-space vertices.
---@param x2 number Polygon 2 reference position X.
---@param y2 number Polygon 2 reference position Y.
---@param vertices2 TLP2D.Vertex[] Polygon 2 world-space vertices.
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from polygon 1 to polygon 2 (0 when no hit).
---@return number normalY Unit normal Y from polygon 1 to polygon 2 (0 when no hit).
function TLP2D.Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return nil, 0, 0
	end
	local preferredX, preferredY = nil, nil
	if isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2) then
		preferredX, preferredY = x2 - x1, y2 - y1
	end
	local hit, depth, normalX, normalY = collisionPolygonSAT(vertices1, vertices2, preferredX, preferredY)
	if not hit then
		return nil, 0, 0
	end
	-- SAT already oriented by polygon centers. If both centers coincide, use
	-- the supplied body positions as a deterministic tie breaker.
	local center1X, center1Y = collisionPolygonCenter(vertices1)
	local center2X, center2Y = collisionPolygonCenter(vertices2)
	local centerDX, centerDY = center2X - center1X, center2Y - center1Y
	if centerDX * centerDX + centerDY * centerDY <= epsilon then
		if isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2) then
			if (x2 - x1) * normalX + (y2 - y1) * normalY < 0 then
				normalX, normalY = -normalX, -normalY
			end
		end
	end
	return depth, normalX, normalY
end

--- Vertices are supplied in world space. The normal points from the polygon
--- (first shape) toward the circle (second shape); all geometric tests use
--- the world-space vertices and circle center.
--- Returns nil, 0, 0 for separated, touching or invalid input. When the
--- circle center lies inside the polygon the depth pushes it out through the
--- nearest boundary point.
---@param vertices1 TLP2D.Vertex[] Convex polygon world-space vertices.
---@param x2 number Circle center X.
---@param y2 number Circle center Y.
---@param r2 number Circle radius (must be > 0).
---@return number? depth Penetration depth when overlapping, nil otherwise.
---@return number normalX Unit normal X from polygon to circle (0 when no hit).
---@return number normalY Unit normal Y from polygon to circle (0 when no hit).
function TLP2D.Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)
	if not collisionPolygonIsUsable(vertices1) or not isNumber(x2) or not isNumber(y2) or not isNumber(r2) then
		return nil, 0, 0
	end
	if r2 <= 0 then
		return nil, 0, 0
	end
	local depth, normalX, normalY = collisionCircleWithPolygon(vertices1, x2, y2, r2)
	if not depth then
		return nil, 0, 0
	end
	return depth, normalX, normalY
end

--- Build a fresh point-contact table for a circle-circle pair. The contact
--- point lies on circle 1's boundary toward circle 2's center; overlap is not
--- checked by this helper.
---@param x1 number Circle 1 center X.
---@param y1 number Circle 1 center Y.
---@param r1 number Circle 1 radius.
---@param x2 number Circle 2 center X.
---@param y2 number Circle 2 center Y.
---@return TLP2D.PointContact contact Fresh {count = 1, list = {{x, y}, {0, 0}}} table.
function TLP2D.Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)
	local dirX, dirY = TLP2D_Vector_normalize(x2 - x1, y2 - y1)
	return collisionNewContact(1, x1 + dirX * r1, y1 + dirY * r1)
end

--- Stable reference/incident-face clipping contacts for two overlapping convex
--- polygons. Returns a fresh contact table. Each contact point is
--- { x, y, featureID, depth }: featureID stays stable while the same clipped
--- vertex/edge pair remains active, and depth is that point's penetration.
---@param vertices1 TLP2D.Vertex[] Polygon 1 world-space vertices.
---@param vertices2 TLP2D.Vertex[] Polygon 2 world-space vertices.
---@return TLP2D.PolygonContact contact Fresh clipped contact points (count 0 when separated/invalid).
function TLP2D.Collision.contactPolygonWithPolygon(vertices1, vertices2)
	if not collisionPolygonIsUsable(vertices1) or not collisionPolygonIsUsable(vertices2) then
		return collisionNewContact(0)
	end
	local winding1 = collisionPolygonArea2(vertices1) >= 0 and 1 or -1
	local winding2 = collisionPolygonArea2(vertices2) >= 0 and 1 or -1
	local manifold = {
		normalX = 0,
		normalY = 0,
		depth = 0,
		pointCount = 0,
		referenceSide = 0,
		referenceEdge = 0,
		incidentEdge = 0,
		points = {
			{ x = 0, y = 0, depth = 0, featureID = 0 },
			{ x = 0, y = 0, depth = 0, featureID = 0 },
		},
	}
	local hit = physicsInternal.buildPolygonPolygonManifold(
		vertices1,
		#vertices1,
		winding1,
		vertices2,
		#vertices2,
		winding2,
		nil,
		nil,
		nil,
		manifold
	)
	if not hit or manifold.pointCount <= 0 then
		return collisionNewContact(0)
	end
	local list = {}
	for i = 1, manifold.pointCount do
		local point = manifold.points[i]
		list[i] = { point.x, point.y, point.featureID, point.depth }
	end
	return { count = manifold.pointCount, list = list }
end

--- Closest point on the polygon boundary to the circle center. Returns count
--- 0 for malformed or empty polygons instead of a stale contact.
---@param vertices1 TLP2D.Vertex[] Convex polygon world-space vertices.
---@param x2 number Circle center X.
---@param y2 number Circle center Y.
---@return TLP2D.PointContact contact Fresh {count = 1, list = {{x, y}, {0, 0}}} or count 0 when invalid.
function TLP2D.Collision.contactPolygonWithCircle(vertices1, x2, y2)
	if not collisionPolygonIsUsable(vertices1) or not isNumber(x2) or not isNumber(y2) then
		return collisionNewContact(0)
	end
	local closestX, closestY = collisionClosestPointOnPolygon(vertices1, x2, y2)
	return collisionNewContact(1, closestX, closestY)
end

do
	local function collisionPointStrictlyInsidePolygon(vertices, x, y)
		if not collisionPointInConvexPolygon(vertices, x, y) then
			return nil, 0, 0, 0, 0, 0
		end
		local closestX, closestY, sqDist, edgeIndex = collisionClosestPointOnPolygon(vertices, x, y)
		if sqDist <= epsilon * epsilon then
			return nil, 0, 0, 0, 0, 0
		end
		local distance = math_sqrt(sqDist)
		return distance, (x - closestX) / distance, (y - closestY) / distance, edgeIndex, closestX, closestY
	end

	local function collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			return nil, 0, 0, 0, 0
		end
		local lineDX, lineDY = x2 - x1, y2 - y1
		if lineDX * lineDX + lineDY * lineDY <= epsilon * epsilon then
			return nil, 0, 0, 0, 0
		end
		if not isNumber(circleX) or not isNumber(circleY) or not isNumber(radius) or radius <= 0 then
			return nil, 0, 0, 0, 0
		end
		local closestX, closestY, sqDist = TLP2D_Vector_findClosestPointToSegment(circleX, circleY, x1, y1, x2, y2)
		if sqDist >= radius * radius then
			return nil, 0, 0, 0, 0
		end
		local distance = math_sqrt(sqDist)
		local normalX, normalY
		if distance > epsilon then
			normalX, normalY = (circleX - closestX) / distance, (circleY - closestY) / distance
		else
			local length = math_sqrt(lineDX * lineDX + lineDY * lineDY)
			normalX, normalY = -lineDY / length, lineDX / length
		end
		return radius - distance, normalX, normalY, closestX, closestY
	end

	local function collisionClipLineToPolygon(vertices, x1, y1, x2, y2)
		local count = #vertices
		for i = 1, count do
			local vertex = vertices[i]
			local nx, ny = collisionEdgeOutwardNormal(vertices, i)
			local s1 = (x1 - vertex[1]) * nx + (y1 - vertex[2]) * ny
			local s2 = (x2 - vertex[1]) * nx + (y2 - vertex[2]) * ny
			if s1 > 0 and s2 > 0 then
				return {}
			elseif s1 > 0 then
				local t = s1 / (s1 - s2)
				x1, y1 = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
			elseif s2 > 0 then
				local t = s1 / (s1 - s2)
				x2, y2 = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
			end
		end
		local dx, dy = x2 - x1, y2 - y1
		if dx * dx + dy * dy <= epsilon * epsilon then
			return { { x1, y1 } }
		end
		return { { x1, y1 }, { x2, y2 } }
	end

	local function collisionLineWithPolygon(vertices, x1, y1, x2, y2, preferOutX, preferOutY)
		if not collisionPolygonIsUsable(vertices) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local dx, dy = x2 - x1, y2 - y1
		local lengthSq = dx * dx + dy * dy
		if lengthSq <= epsilon * epsilon then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		-- The segment has zero thickness, so it can only intersect the polygon
		-- when the infinite supporting line passes strictly through the interior.
		-- Testing the line normal here removes corner false positives that the
		-- polygon edge normals alone cannot reject.
		local length = math_sqrt(lengthSq)
		local lineNX, lineNY = -dy / length, dx / length
		local hasPositive, hasNegative = false, false
		for i = 1, #vertices do
			local vertex = vertices[i]
			local side = (vertex[1] - x1) * lineNX + (vertex[2] - y1) * lineNY
			if side > epsilon then
				hasPositive = true
			elseif side < -epsilon then
				hasNegative = true
			end
		end
		if not (hasPositive and hasNegative) then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local count = #vertices
		local bestEdge, bestDepth, bestNX, bestNY = 0, math_huge, 0, 0
		local hasPreference = isNumber(preferOutX)
			and isNumber(preferOutY)
			and preferOutX * preferOutX + preferOutY * preferOutY > 1e-12
		local tieTolerance = 1e-5
		for i = 1, count do
			local vertex = vertices[i]
			local nx, ny = collisionEdgeOutwardNormal(vertices, i)
			local s1 = (x1 - vertex[1]) * nx + (y1 - vertex[2]) * ny
			local s2 = (x2 - vertex[1]) * nx + (y2 - vertex[2]) * ny
			if s1 >= 0 and s2 >= 0 then
				return nil, 0, 0, 0, nil, nil, 0, nil
			end
			local smaller = s1 < s2 and s1 or s2
			local depth = -smaller
			if depth > epsilon then
				local better = false
				if bestEdge == 0 then
					better = true
				elseif depth < bestDepth - tieTolerance * math_max(1, bestDepth) then
					better = true
				elseif hasPreference and math_abs(depth - bestDepth) <= tieTolerance * math_max(1, bestDepth) then
					local currentDot = bestNX * preferOutX + bestNY * preferOutY
					local candidateDot = nx * preferOutX + ny * preferOutY
					if candidateDot > currentDot + 1e-6 then
						better = true
					end
				end
				if better then
					bestEdge, bestDepth, bestNX, bestNY = i, depth, nx, ny
				end
			end
		end
		if bestEdge == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		local clipped = collisionClipLineToPolygon(vertices, x1, y1, x2, y2)
		if #clipped == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		-- Give every clipped point its own depth relative to the selected face
		-- and drop points that sit exactly on the boundary. A boundary point
		-- must not receive a full-depth impulse or torque together with the
		-- point that is actually embedded in the polygon.
		local vertex = vertices[bestEdge]
		local kept, pointDepths, slots = {}, {}, {}
		local maxPointDepth = 0
		for i = 1, #clipped do
			local px, py = clipped[i][1], clipped[i][2]
			local pointDepth = -((px - vertex[1]) * bestNX + (py - vertex[2]) * bestNY)
			if pointDepth < 0 then
				pointDepth = 0
			end
			if pointDepth > epsilon then
				kept[#kept + 1] = { px, py }
				pointDepths[#pointDepths + 1] = pointDepth
				slots[#slots + 1] = i
				if pointDepth > maxPointDepth then
					maxPointDepth = pointDepth
				end
			end
		end
		if #kept == 0 then
			return nil, 0, 0, 0, nil, nil, 0, nil
		end
		return bestDepth, bestNX, bestNY, bestEdge, kept, pointDepths, maxPointDepth, slots
	end

	local function collisionWorldShapeParts(shape, shapeData, cache)
		if shape == TLP2D.Shape.Type.Circle then
			return "circle", cache.worldX, cache.worldY, shapeData
		elseif shape == TLP2D.Shape.Type.Rectangle or shape == TLP2D.Shape.Type.Polygon then
			return "polygon", cache.transformedVertices
		elseif shape == TLP2D.Shape.Type.Point then
			return "point", cache.worldX, cache.worldY
		elseif shape == TLP2D.Shape.Type.Line then
			local verts = cache.transformedVertices
			local p1, p2 = verts[1], verts[2]
			if not p1 or not p2 then
				return "empty"
			end
			return "line", p1[1], p1[2], p2[1], p2[2]
		end
		return "empty"
	end

	local function overlapPointOrLineWithOther(kindA, ax, ay, az, aw, kindB, bx, by, bz)
		if kindA == "point" and kindB == "circle" then
			local dx, dy = ax - bx, ay - by
			return bz > 0 and dx * dx + dy * dy < bz * bz
		elseif kindA == "point" and kindB == "polygon" then
			return collisionPointStrictlyInsidePolygon(bz, ax, ay) ~= nil
		elseif kindA == "line" and kindB == "circle" then
			return collisionLineWithCircle(ax, ay, az, aw, bx, by, bz) ~= nil
		elseif kindA == "line" and kindB == "polygon" then
			return collisionLineWithPolygon(bz, ax, ay, az, aw) ~= nil
		end
		return nil
	end

	function physicsInternal.strictShapeOverlap(shapeA, dataA, cacheA, shapeB, dataB, cacheB)
		local T = TLP2D.Shape.Type
		if shapeA == T.None or shapeB == T.None then
			return false
		end
		if shapeA == T.Grid then
			return physicsInternal.gridOverlapOther(dataA, cacheA, shapeB, dataB, cacheB)
		end
		if shapeB == T.Grid then
			return physicsInternal.gridOverlapOther(dataB, cacheB, shapeA, dataA, cacheA)
		end
		local kindA, ax, ay, az, aw = collisionWorldShapeParts(shapeA, dataA, cacheA)
		local kindB, bx, by, bz, bw = collisionWorldShapeParts(shapeB, dataB, cacheB)
		if kindA == "empty" or kindB == "empty" then
			return false
		end
		if kindA == "circle" and kindB == "circle" then
			---@cast ax number
			---@cast ay number
			---@cast az number
			---@cast bx number
			---@cast by number
			---@cast bz number
			return TLP2D.Collision.checkCircleWithCircle(ax, ay, az, bx, by, bz)
		elseif kindA == "polygon" and kindB == "polygon" then
			return collisionPolygonSAT(ax, bx)
		elseif kindA == "circle" and kindB == "polygon" then
			return collisionCircleWithPolygon(bx, ax, ay, az) ~= nil
		elseif kindA == "polygon" and kindB == "circle" then
			return collisionCircleWithPolygon(ax, bx, by, bz) ~= nil
		end
		local result = overlapPointOrLineWithOther(kindA, ax, ay, az, aw, kindB, bx, by, bz)
		if result ~= nil then
			return result
		end
		result = overlapPointOrLineWithOther(kindB, bx, by, bz, bw, kindA, ax, ay, az)
		return result == true
	end

	function physicsInternal.buildPointCircleManifold(pointX, pointY, circleX, circleY, radius, manifold)
		local dx, dy = pointX - circleX, pointY - circleY
		local sqDist = dx * dx + dy * dy
		if radius <= 0 or sqDist >= radius * radius then
			manifold.pointCount = 0
			return false
		end
		local distance = math_sqrt(sqDist)
		local nx, ny
		if distance > epsilon then
			nx, ny = -dx / distance, -dy / distance
		else
			nx, ny = 0, -1
		end
		local depth = radius - distance
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, 0, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = pointX, pointY, depth, 1
		return true
	end

	function physicsInternal.buildPointPolygonManifold(pointX, pointY, vertices, manifold)
		local depth, nx, ny, edgeIndex = collisionPointStrictlyInsidePolygon(vertices, pointX, pointY)
		if not depth then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, edgeIndex, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = pointX, pointY, depth, math_max(1, edgeIndex)
		return true
	end

	function physicsInternal.buildLineCircleManifold(x1, y1, x2, y2, circleX, circleY, radius, manifold)
		local depth, nx, ny, closestX, closestY = collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not depth then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = nx, ny
		manifold.depth = depth
		manifold.pointCount = 1
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, 0, 0
		local point = manifold.points[1]
		point.x, point.y, point.depth, point.featureID = closestX, closestY, depth, 1
		return true
	end

	function physicsInternal.buildLinePolygonManifold(x1, y1, x2, y2, vertices, manifold, preferOutX, preferOutY)
		local depth, nxOut, nyOut, edgeIndex, clipped, pointDepths, maxDepth, slots =
			collisionLineWithPolygon(vertices, x1, y1, x2, y2, preferOutX, preferOutY)
		if not depth or not clipped or not pointDepths or #clipped == 0 then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = -nxOut, -nyOut
		manifold.depth = maxDepth
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, edgeIndex, 0
		local count = #clipped
		if count > 2 then
			count = 2
		end
		manifold.pointCount = count
		for i = 1, count do
			local point = manifold.points[i]
			point.x, point.y = clipped[i][1], clipped[i][2]
			point.depth = pointDepths[i]
			point.featureID = edgeIndex * 8 + (slots and slots[i] or i)
		end
		return true
	end

	--- Strict overlap query for two transformed shapes (used by triggers/tests).
	function TLP2D.Collision.checkShapeOverlap(shapeA, shapeDataA, cacheA, shapeB, shapeDataB, cacheB)
		if type(cacheA) ~= "table" or type(cacheB) ~= "table" then
			return false
		end
		return physicsInternal.strictShapeOverlap(shapeA, shapeDataA, cacheA, shapeB, shapeDataB, cacheB)
	end

	function TLP2D.Collision.intersectPointWithCircle(pointX, pointY, circleX, circleY, radius)
		local dx, dy = pointX - circleX, pointY - circleY
		local sqDist = dx * dx + dy * dy
		if not isNumber(radius) or radius <= 0 or sqDist >= radius * radius then
			return nil, 0, 0
		end
		local distance = math_sqrt(sqDist)
		if distance > epsilon then
			return radius - distance, -dx / distance, -dy / distance
		end
		return radius, 0, -1
	end

	function TLP2D.Collision.intersectPointWithPolygon(pointX, pointY, vertices)
		if not collisionPolygonIsUsable(vertices) then
			return nil, 0, 0
		end
		local depth, nx, ny = collisionPointStrictlyInsidePolygon(vertices, pointX, pointY)
		if not depth then
			return nil, 0, 0
		end
		return depth, nx, ny
	end

	function TLP2D.Collision.intersectLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		local depth, nx, ny = collisionLineWithCircle(x1, y1, x2, y2, circleX, circleY, radius)
		if not depth then
			return nil, 0, 0
		end
		return depth, nx, ny
	end

	function TLP2D.Collision.intersectLineWithPolygon(x1, y1, x2, y2, vertices)
		local depth, nxOut, nyOut = collisionLineWithPolygon(vertices, x1, y1, x2, y2)
		if not depth then
			return nil, 0, 0
		end
		return depth, -nxOut, -nyOut
	end
end

do
	local gridCellVertsA = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } }
	local gridCellVertsB = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } }
	local gridTempManifold = {
		normalX = 0,
		normalY = 0,
		depth = 0,
		pointCount = 0,
		referenceSide = 0,
		referenceEdge = 0,
		incidentEdge = 0,
		points = { { x = 0, y = 0, depth = 0, featureID = 0 }, { x = 0, y = 0, depth = 0, featureID = 0 } },
	}
	local gridState = {}

	local function gridFillCell(verts, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
		local cornersX = { -halfW, halfW, halfW, -halfW }
		local cornersY = { -halfH, -halfH, halfH, halfH }
		for i = 1, 4 do
			local lx = cx + cornersX[i]
			local ly = cy + cornersY[i]
			local vertex = verts[i]
			vertex[1] = gx + lx * cosR - ly * sinR
			vertex[2] = gy + lx * sinR + ly * cosR
		end
	end

	local function gridCandidateRange(gridData, gx, gy, cosR, sinR, minWX, minWY, maxWX, maxWY)
		local width, height = gridData.width, gridData.height
		local minLX, minLY = math_huge, math_huge
		local maxLX, maxLY = -math_huge, -math_huge
		for i = 1, 4 do
			local wx, wy
			if i == 1 then
				wx, wy = minWX, minWY
			elseif i == 2 then
				wx, wy = maxWX, minWY
			elseif i == 3 then
				wx, wy = maxWX, maxWY
			else
				wx, wy = minWX, maxWY
			end
			local dx, dy = wx - gx, wy - gy
			local lx = dx * cosR + dy * sinR
			local ly = -dx * sinR + dy * cosR
			if lx < minLX then
				minLX = lx
			end
			if lx > maxLX then
				maxLX = lx
			end
			if ly < minLY then
				minLY = ly
			end
			if ly > maxLY then
				maxLY = ly
			end
		end
		local cols, rows = gridData.cols, gridData.rows
		local cellW, cellH = width / cols, height / rows
		local c0 = math_floor((minLX + width * 0.5) / cellW)
		local c1 = math_floor((maxLX + width * 0.5) / cellW)
		local r0 = math_floor((height * 0.5 - maxLY) / cellH)
		local r1 = math_floor((height * 0.5 - minLY) / cellH)
		if c0 < 0 then
			c0 = 0
		end
		if c1 >= cols then
			c1 = cols - 1
		end
		if r0 < 0 then
			r0 = 0
		end
		if r1 >= rows then
			r1 = rows - 1
		end
		if c0 > c1 or r0 > r1 then
			return nil
		end
		return r0, r1, c0, c1, cellW, cellH
	end

	local function gridStateReset()
		gridState.has = false
		gridState.depth = 0
		gridState.nx, gridState.ny = 0, 0
		gridState.count = 0
		gridState.minT, gridState.maxT = 0, 0
		gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = 0, 0, 0, 0
		gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = 0, 0, 0, 0
		gridState.p1c, gridState.p1cb, gridState.p1l = 0, 0, 0
		gridState.p2c, gridState.p2cb, gridState.p2l = 0, 0, 0
		gridState.refCell = 0
	end

	local function gridStateSetPrimary(normalX, normalY, depth, refCell)
		gridState.has = true
		gridState.depth = depth
		gridState.nx, gridState.ny = normalX, normalY
		gridState.count = 0
		gridState.minT, gridState.maxT = 0, 0
		gridState.refCell = refCell
	end

	local function gridStateAddPoint(px, py, depth, featureID, featureCellA, featureCellB, featureLocal)
		local tx, ty = -gridState.ny, gridState.nx
		local t = px * tx + py * ty
		local ca, cb, fl = featureCellA or 0, featureCellB or 0, featureLocal or 0
		if gridState.count == 0 then
			gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
			gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
			gridState.minT, gridState.maxT = t, t
			gridState.count = 1
		elseif gridState.count == 1 then
			if math_abs(t - gridState.minT) <= 1e-7 then
				if depth > gridState.p1d then
					gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
					gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				end
			elseif t < gridState.minT then
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f =
					gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f
				gridState.p2c, gridState.p2cb, gridState.p2l = gridState.p1c, gridState.p1cb, gridState.p1l
				gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
				gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				gridState.maxT, gridState.minT = gridState.minT, t
				gridState.count = 2
			else
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = px, py, depth, featureID
				gridState.p2c, gridState.p2cb, gridState.p2l = ca, cb, fl
				gridState.maxT = t
				gridState.count = 2
			end
		else
			if t < gridState.minT then
				gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f = px, py, depth, featureID
				gridState.p1c, gridState.p1cb, gridState.p1l = ca, cb, fl
				gridState.minT = t
			elseif t > gridState.maxT then
				gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f = px, py, depth, featureID
				gridState.p2c, gridState.p2cb, gridState.p2l = ca, cb, fl
				gridState.maxT = t
			end
		end
	end

	local function gridStateAdd(temp, flipNormal, cellBase, gridCellA, gridCellB)
		if temp.pointCount <= 0 then
			return
		end
		local nx, ny = temp.normalX, temp.normalY
		if flipNormal then
			nx, ny = -nx, -ny
		end
		local depth = temp.depth
		local aligned = gridState.has and (nx * gridState.nx + ny * gridState.ny >= 0.95)
		if gridState.has and not aligned and depth <= gridState.depth + 1e-6 then
			return
		end
		if not gridState.has or not aligned then
			gridStateSetPrimary(nx, ny, depth, cellBase)
		elseif depth > gridState.depth then
			gridState.depth = depth
		end
		for i = 1, temp.pointCount do
			local point = temp.points[i]
			local localFeature = point.featureID or i
			gridStateAddPoint(
				point.x,
				point.y,
				point.depth,
				cellBase + localFeature,
				gridCellA,
				gridCellB,
				localFeature
			)
		end
	end

	local function gridStateWrite(manifold)
		if not gridState.has or gridState.count == 0 then
			manifold.pointCount = 0
			return false
		end
		manifold.normalX, manifold.normalY = gridState.nx, gridState.ny
		manifold.depth = gridState.depth
		manifold.referenceSide, manifold.referenceEdge, manifold.incidentEdge = 0, gridState.refCell, 0
		local count = gridState.count
		if count == 2 and math_abs(gridState.maxT - gridState.minT) <= 1e-7 then
			count = 1
		end
		manifold.pointCount = count
		local p = manifold.points[1]
		p.x, p.y, p.depth, p.featureID = gridState.p1x, gridState.p1y, gridState.p1d, gridState.p1f
		p.gridCellA, p.gridCellB, p.gridLocal = gridState.p1c, gridState.p1cb, gridState.p1l
		if count == 2 then
			p = manifold.points[2]
			p.x, p.y, p.depth, p.featureID = gridState.p2x, gridState.p2y, gridState.p2d, gridState.p2f
			p.gridCellA, p.gridCellB, p.gridLocal = gridState.p2c, gridState.p2cb, gridState.p2l
		end
		return true
	end

	local function gridCellCollision(verts, otherShape, otherData, otherCache, temp)
		if otherShape == TLP2D.Shape.Type.Circle then
			local depth, nx, ny, edgeIndex, closestX, closestY =
				collisionCircleWithPolygon(verts, otherCache.worldX, otherCache.worldY, otherData)
			if not depth then
				return false
			end
			temp.normalX, temp.normalY = nx, ny
			temp.depth = depth
			temp.pointCount = 1
			temp.referenceEdge = edgeIndex or 1
			local point = temp.points[1]
			point.x, point.y, point.depth, point.featureID = closestX, closestY, depth, edgeIndex or 1
			return true
		elseif otherShape == TLP2D.Shape.Type.Rectangle or otherShape == TLP2D.Shape.Type.Polygon then
			local otherVerts = otherCache.transformedVertices
			local hit =
				physicsInternal.buildPolygonPolygonManifold(verts, 4, 1, otherVerts, #otherVerts, 1, 0, 0, 0, temp)
			return hit
		elseif otherShape == TLP2D.Shape.Type.Point then
			local hit = physicsInternal.buildPointPolygonManifold(otherCache.worldX, otherCache.worldY, verts, temp)
			if hit then
				temp.normalX, temp.normalY = -temp.normalX, -temp.normalY
			end
			return hit
		elseif otherShape == TLP2D.Shape.Type.Line then
			local endpointData = otherCache.transformedVertices
			local v1, v2 = endpointData[1], endpointData[2]
			if not v1 or not v2 then
				return false
			end
			local hit = physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], verts, temp, 0, 0)
			if hit then
				temp.normalX, temp.normalY = -temp.normalX, -temp.normalY
			end
			return hit
		end
		return false
	end

	function physicsInternal.buildGridOtherManifold(gridData, gridCache, otherShape, otherData, otherCache, manifold)
		if type(gridData) ~= "table" or type(otherCache) ~= "table" then
			return false
		end
		if otherShape == TLP2D.Shape.Type.Grid then
			return physicsInternal.buildGridGridManifold(gridData, gridCache, otherData, otherCache, manifold)
		end
		if
			otherShape ~= TLP2D.Shape.Type.Circle
			and otherShape ~= TLP2D.Shape.Type.Rectangle
			and otherShape ~= TLP2D.Shape.Type.Polygon
			and otherShape ~= TLP2D.Shape.Type.Point
			and otherShape ~= TLP2D.Shape.Type.Line
		then
			return false
		end
		local aabb = otherCache.transformedAABB
		if type(aabb) ~= "table" then
			return false
		end
		local gx, gy = gridCache.worldX, gridCache.worldY
		local rot = gridCache.worldRotation or 0
		local cosR, sinR = math_cos(rot), math_sin(rot)
		local r0, r1, c0, c1, cellW, cellH =
			gridCandidateRange(gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4])
		if not r0 then
			return false
		end
		gridStateReset()
		local halfW, halfH = cellW * 0.5, cellH * 0.5
		local width, height = gridData.width, gridData.height
		local cols, cells = gridData.cols, gridData.cells
		for row = r0, r1 do
			local cy = height * 0.5 - (row + 0.5) * cellH
			local rowBase = row * cols
			for col = c0, c1 do
				local cellIndex = rowBase + col + 1
				if cells[cellIndex] then
					local cx = -width * 0.5 + (col + 0.5) * cellW
					gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
					if gridCellCollision(gridCellVertsA, otherShape, otherData, otherCache, gridTempManifold) then
						gridStateAdd(gridTempManifold, false, cellIndex * 100000, cellIndex, 0)
					end
				end
			end
		end
		return gridStateWrite(manifold)
	end

	function physicsInternal.buildGridGridManifold(gridDataA, cacheA, gridDataB, cacheB, manifold)
		if type(gridDataA) ~= "table" or type(gridDataB) ~= "table" then
			return false
		end
		local ax, ay = cacheA.worldX, cacheA.worldY
		local rotA = cacheA.worldRotation or 0
		local cosA, sinA = math_cos(rotA), math_sin(rotA)
		local bx, by = cacheB.worldX, cacheB.worldY
		local rotB = cacheB.worldRotation or 0
		local cosB, sinB = math_cos(rotB), math_sin(rotB)
		local aabbA = cacheA.transformedAABB
		if type(aabbA) ~= "table" then
			return false
		end
		local r0, r1, c0, c1, cellWA, cellHA =
			gridCandidateRange(gridDataA, ax, ay, cosA, sinA, aabbA[1], aabbA[2], aabbA[3], aabbA[4])
		if not r0 then
			return false
		end
		gridStateReset()
		local halfWA, halfHA = cellWA * 0.5, cellHA * 0.5
		local widthA, heightA, colsA, cellsA = gridDataA.width, gridDataA.height, gridDataA.cols, gridDataA.cells
		local widthB, heightB, colsB, rowsB, cellsB =
			gridDataB.width, gridDataB.height, gridDataB.cols, gridDataB.rows, gridDataB.cells
		local cellWB, cellHB = widthB / colsB, heightB / rowsB
		local halfWB, halfHB = cellWB * 0.5, cellHB * 0.5
		for rowA = r0, r1 do
			local cyA = heightA * 0.5 - (rowA + 0.5) * cellHA
			local rowBaseA = rowA * colsA
			for colA = c0, c1 do
				local cellIndexA = rowBaseA + colA + 1
				if cellsA[cellIndexA] then
					local cxA = -widthA * 0.5 + (colA + 0.5) * cellWA
					gridFillCell(gridCellVertsA, ax, ay, cosA, sinA, cxA, cyA, halfWA, halfHA)
					local minX, minY, maxX, maxY = math_huge, math_huge, -math_huge, -math_huge
					for i = 1, 4 do
						local v = gridCellVertsA[i]
						if v[1] < minX then
							minX = v[1]
						end
						if v[1] > maxX then
							maxX = v[1]
						end
						if v[2] < minY then
							minY = v[2]
						end
						if v[2] > maxY then
							maxY = v[2]
						end
					end
					local br0, br1, bc0, bc1 = gridCandidateRange(gridDataB, bx, by, cosB, sinB, minX, minY, maxX, maxY)
					if br0 then
						for rowB = br0, br1 do
							local cyB = heightB * 0.5 - (rowB + 0.5) * cellHB
							local rowBaseB = rowB * colsB
							for colB = bc0, bc1 do
								local cellIndexB = rowBaseB + colB + 1
								if cellsB[cellIndexB] then
									local cxB = -widthB * 0.5 + (colB + 0.5) * cellWB
									gridFillCell(gridCellVertsB, bx, by, cosB, sinB, cxB, cyB, halfWB, halfHB)
									if
										physicsInternal.buildPolygonPolygonManifold(
											gridCellVertsA,
											4,
											1,
											gridCellVertsB,
											4,
											1,
											0,
											0,
											0,
											gridTempManifold
										)
									then
										gridStateAdd(
											gridTempManifold,
											false,
											cellIndexA * 100000000 + cellIndexB * 100,
											cellIndexA,
											cellIndexB
										)
									end
								end
							end
						end
					end
				end
			end
		end
		return gridStateWrite(manifold)
	end

	function physicsInternal.gridOverlapOther(gridData, gridCache, otherShape, otherData, otherCache)
		if type(gridData) ~= "table" or type(otherCache) ~= "table" then
			return false
		end
		local gx, gy = gridCache.worldX, gridCache.worldY
		local rot = gridCache.worldRotation or 0
		local cosR, sinR = math_cos(rot), math_sin(rot)
		local width, height = gridData.width, gridData.height
		local cols, rows, cells = gridData.cols, gridData.rows, gridData.cells
		local cellW, cellH = width / cols, height / rows
		local halfW, halfH = cellW * 0.5, cellH * 0.5
		if otherShape == TLP2D.Shape.Type.Grid then
			local aabb = otherCache.transformedAABB
			if type(aabb) ~= "table" then
				return false
			end
			local r0, r1, c0, c1 = gridCandidateRange(gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4])
			if not r0 then
				return false
			end
			local bx, by = otherCache.worldX, otherCache.worldY
			local rotB = otherCache.worldRotation or 0
			local cosB, sinB = math_cos(rotB), math_sin(rotB)
			local widthB, heightB = otherData.width, otherData.height
			local colsB, rowsB, cellsB = otherData.cols, otherData.rows, otherData.cells
			local cellWB, cellHB = widthB / colsB, heightB / rowsB
			local halfWB, halfHB = cellWB * 0.5, cellHB * 0.5
			for rowA = r0, r1 do
				local cyA = height * 0.5 - (rowA + 0.5) * cellH
				local rowBaseA = rowA * cols
				for colA = c0, c1 do
					if cells[rowBaseA + colA + 1] then
						local cxA = -width * 0.5 + (colA + 0.5) * cellW
						gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cxA, cyA, halfW, halfH)
						local minX, minY, maxX, maxY = math_huge, math_huge, -math_huge, -math_huge
						for i = 1, 4 do
							local v = gridCellVertsA[i]
							if v[1] < minX then
								minX = v[1]
							end
							if v[1] > maxX then
								maxX = v[1]
							end
							if v[2] < minY then
								minY = v[2]
							end
							if v[2] > maxY then
								maxY = v[2]
							end
						end
						local br0, br1, bc0, bc1 =
							gridCandidateRange(otherData, bx, by, cosB, sinB, minX, minY, maxX, maxY)
						if br0 then
							for rowB = br0, br1 do
								local cyB = heightB * 0.5 - (rowB + 0.5) * cellHB
								local rowBaseB = rowB * colsB
								for colB = bc0, bc1 do
									if cellsB[rowBaseB + colB + 1] then
										local cxB = -widthB * 0.5 + (colB + 0.5) * cellWB
										gridFillCell(gridCellVertsB, bx, by, cosB, sinB, cxB, cyB, halfWB, halfHB)
										if collisionPolygonSAT(gridCellVertsA, gridCellVertsB) then
											return true
										end
									end
								end
							end
						end
					end
				end
			end
			return false
		end
		local aabb = otherCache.transformedAABB
		if type(aabb) ~= "table" then
			return false
		end
		local r0, r1, c0, c1 = gridCandidateRange(gridData, gx, gy, cosR, sinR, aabb[1], aabb[2], aabb[3], aabb[4])
		if not r0 then
			return false
		end
		for row = r0, r1 do
			local cy = height * 0.5 - (row + 0.5) * cellH
			local rowBase = row * cols
			for col = c0, c1 do
				if cells[rowBase + col + 1] then
					local cx = -width * 0.5 + (col + 0.5) * cellW
					gridFillCell(gridCellVertsA, gx, gy, cosR, sinR, cx, cy, halfW, halfH)
					if otherShape == TLP2D.Shape.Type.Circle then
						if
							collisionCircleWithPolygon(gridCellVertsA, otherCache.worldX, otherCache.worldY, otherData)
							~= nil
						then
							return true
						end
					elseif otherShape == TLP2D.Shape.Type.Rectangle or otherShape == TLP2D.Shape.Type.Polygon then
						if collisionPolygonSAT(gridCellVertsA, otherCache.transformedVertices) then
							return true
						end
					elseif otherShape == TLP2D.Shape.Type.Point then
						gridTempManifold.pointCount = 0
						if
							physicsInternal.buildPointPolygonManifold(
								otherCache.worldX,
								otherCache.worldY,
								gridCellVertsA,
								gridTempManifold
							)
						then
							return true
						end
					elseif otherShape == TLP2D.Shape.Type.Line then
						local vv = otherCache.transformedVertices
						if vv[1] and vv[2] then
							gridTempManifold.pointCount = 0
							if
								physicsInternal.buildLinePolygonManifold(
									vv[1][1],
									vv[1][2],
									vv[2][1],
									vv[2][2],
									gridCellVertsA,
									gridTempManifold,
									0,
									0
								)
							then
								return true
							end
						end
					end
				end
			end
		end
		return false
	end
end

--#endregion

--#region Material

--- Material registry and material property accessors. Materials are looked up
--- by positive ID, unique name or record table; all getters return copies or
--- immutable scalars.
TLP2D.Material = {}

--- Rule used when two materials interact; the highest enum value wins, so
--- Multiply overrides Maximum, which overrides Minimum, which overrides Average.
---@enum TLP2D.FrictionCombineMode
TLP2D.Material.FrictionCombine = {
	Average = 1, -- (friction1 + friction2) / 2
	Minimum = 2, -- minimum of the two friction values
	Maximum = 3, -- maximum of the two friction values
	Multiply = 4, -- friction1 * friction2
}

local TLP2D_Material_FrictionCombine_Average = TLP2D.Material.FrictionCombine.Average
local TLP2D_Material_FrictionCombine_Minimum = TLP2D.Material.FrictionCombine.Minimum
local TLP2D_Material_FrictionCombine_Maximum = TLP2D.Material.FrictionCombine.Maximum
local TLP2D_Material_FrictionCombine_Multiply = TLP2D.Material.FrictionCombine.Multiply

local materials
local materialsList
local materialLatestID
local materialDefault

local function materialNotFound(material)
	error(string_format("bad argument #1 'material': material %s does not exist", tostring(material)), 3)
end

local function materialGetOrError(material)
	local materialData = materials[material]
	if not materialData then
		materialNotFound(material)
	end
	return materialData
end

local function materialCopy(materialData)
	if not materialData then
		return nil
	end
	local copy = {}
	for key, value in pairs(materialData) do
		copy[key] = value
	end
	return copy
end

local function materialValidate(
	name,
	density,
	restitution,
	staticFriction,
	dynamicFriction,
	frictionCombine,
	linearDrag,
	angularDrag
)
	if type(name) ~= "string" and type(name) ~= "number" then
		error("bad argument #1 'materialName': string expected got " .. type(name), 3)
	end
	if not isNumber(density) or density <= 0 then
		error("bad argument #2 'density': finite number greater than 0 expected", 3)
	end
	if not isNumber(restitution) or restitution < 0 or restitution > 1 then
		error("bad argument #3 'restitution': finite number between 0 and 1 expected", 3)
	end
	if not isNumber(staticFriction) or staticFriction < 0 or staticFriction > 1 then
		error("bad argument #4 'staticFriction': finite number between 0 and 1 expected", 3)
	end
	if not isNumber(dynamicFriction) or dynamicFriction < 0 or dynamicFriction > 1 then
		error("bad argument #5 'dynamicFriction': finite number between 0 and 1 expected", 3)
	end
	if
		frictionCombine ~= TLP2D_Material_FrictionCombine_Average
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Minimum
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Maximum
		and frictionCombine ~= TLP2D_Material_FrictionCombine_Multiply
	then
		error("bad argument #6 'frictionCombine': invalid friction combine mode", 3)
	end
	if not isNumber(linearDrag) or linearDrag < 0 then
		error("bad argument #7 'linearDrag': finite non-negative number expected", 3)
	end
	if not isNumber(angularDrag) or angularDrag < 0 then
		error("bad argument #8 'angularDrag': finite non-negative number expected", 3)
	end
end

--- Register a new named material. The name must not already exist (duplicate
--- names raise without consuming an ID). All numeric parameters are validated.
---@param materialName string Unique material name (numbers are converted to strings).
---@param density number Mass per unit area; finite number > 0.
---@param restitution number Bounciness coefficient in [0, 1].
---@param staticFriction number Static friction coefficient in [0, 1].
---@param dynamicFriction number Dynamic friction coefficient in [0, 1].
---@param frictionCombine TLP2D.FrictionCombineMode Combination rule (1..4).
---@param linearDrag number Non-negative finite linear damping coefficient.
---@param angularDrag number Non-negative finite angular damping coefficient.
---@return TLP2D.MaterialID materialID Positive ID assigned to the new material.
function TLP2D.Material.register(
	materialName,
	density,
	restitution,
	staticFriction,
	dynamicFriction,
	frictionCombine,
	linearDrag,
	angularDrag
)
	materialValidate(
		materialName,
		density,
		restitution,
		staticFriction,
		dynamicFriction,
		frictionCombine,
		linearDrag,
		angularDrag
	)
	materialName = tostring(materialName)
	if materials[materialName] then
		error(string_format("bad argument #1 'materialName': material '%s' already exists", materialName), 2)
	end

	materialLatestID = materialLatestID + 1
	local materialID = materialLatestID
	local materialData = {
		id = materialID,
		name = materialName,
		density = density,
		restitution = restitution,
		staticFriction = staticFriction,
		dynamicFriction = dynamicFriction,
		frictionCombine = frictionCombine,
		linearDrag = linearDrag,
		angularDrag = angularDrag,
	}
	materials[materialID] = materialData
	materials[materialName] = materialData
	materials[materialData] = materialData
	materialsList[#materialsList + 1] = materialData
	if physicsInternal then
		physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
	end
	return materialID
end

--- Test whether a material ID or name is registered.
---@param materialIDOrName TLP2D.MaterialRef Material ID, name or record table.
---@return boolean exists True when the material is registered.
function TLP2D.Material.contains(materialIDOrName)
	return materials[materialIDOrName] ~= nil
end

--- Return a detached copy of the current default material record.
--- Returns nil when no default material is set (after
--- Material.reset(true)).
---@return TLP2D.MaterialData? materialData Copy of the default material, or nil.
function TLP2D.Material.getDefaultMaterial()
	local copy = materialCopy(materialDefault)
	---@cast copy TLP2D.MaterialData
	return copy
end

--- Set the default material used for new colliders. Also synchronizes
--- TLP2D.Collider.DefaultMaterial when the Collider module exists.
---@param materialIDOrName TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialID defaultMaterialID ID of the new default material.
function TLP2D.Material.setDefaultMaterial(materialIDOrName)
	local materialData = materialGetOrError(materialIDOrName)
	materialDefault = materialData
	if TLP2D.Collider then
		TLP2D.Collider.DefaultMaterial = materialData.id
	end
	return materialData.id
end

--- Resolve any material reference to its numeric ID.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialID id Positive material ID.
function TLP2D.Material.getID(material)
	return materialGetOrError(material).id
end

--- Resolve any material reference to its registered name.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialName name Registered material name.
function TLP2D.Material.getName(material)
	return materialGetOrError(material).name
end

--- Get a material's density (mass per unit area).
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number density Density greater than 0.
function TLP2D.Material.getDensity(material)
	return materialGetOrError(material).density
end

--- Get a material's restitution (bounciness) coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number restitution Restitution in [0, 1].
function TLP2D.Material.getRestitution(material)
	return materialGetOrError(material).restitution
end

--- Get a material's static friction coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number staticFriction Static friction in [0, 1].
function TLP2D.Material.getStaticFriction(material)
	return materialGetOrError(material).staticFriction
end

--- Get a material's dynamic (kinetic) friction coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number dynamicFriction Dynamic friction in [0, 1].
function TLP2D.Material.getDynamicFriction(material)
	return materialGetOrError(material).dynamicFriction
end

--- Get a material's friction combination rule.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.FrictionCombineMode frictionCombine Friction combine mode.
function TLP2D.Material.getFrictionCombine(material)
	return materialGetOrError(material).frictionCombine
end

--- Get a material's linear velocity damping coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number linearDrag Non-negative linear drag coefficient.
function TLP2D.Material.getLinearDrag(material)
	return materialGetOrError(material).linearDrag
end

--- Get a material's angular velocity damping coefficient.
---@param material TLP2D.MaterialRef Material ID, name or record table.
---@return number angularDrag Non-negative angular drag coefficient.
function TLP2D.Material.getAngularDrag(material)
	return materialGetOrError(material).angularDrag
end

--- Iterate over detached copies of all registered materials in registration
--- order. Uses the generic-for triple returned by ipairs(), so writes to the
--- yielded tables never mutate the registry.
---@return fun(tbl: TLP2D.MaterialData[], index: integer): TLP2D.MaterialData
---@return TLP2D.MaterialData[]
---@return integer
function TLP2D.Material.iterate()
	local snapshot = {}
	for i = 1, #materialsList do
		snapshot[i] = materialCopy(materialsList[i])
	end
	return ipairs(snapshot)
end

--- Number of registered materials.
---@return integer count Material count.
function TLP2D.Material.count()
	return #materialsList
end

--- Reset the material registry. With no argument (or false) the eight
--- built-in materials (Glass, Ice, Lead, Plastic, Rubber, Steel, Stone, Wood)
--- are registered and Wood becomes the default. With withoutDefaultMaterials
--- = true the registry is left empty and no default material is set:
--- TLP2D.Material.getDefaultMaterial() returns nil and
--- TLP2D.Collider.DefaultMaterial becomes 0. New colliders can still be
--- created with material ID 0 (meaning "no material"), but simulating a world
--- that contains a shaped collider without a registered material raises an
--- error until a material is assigned with World.setColliderMaterial or a new
--- default is registered with Material.register + Material.setDefaultMaterial.
--- IDs restart from 1; existing collider material IDs are not remapped.
---@param withoutDefaultMaterials? boolean True to leave the registry empty.
function TLP2D.Material.reset(withoutDefaultMaterials)
	if withoutDefaultMaterials ~= nil and type(withoutDefaultMaterials) ~= "boolean" then
		error("bad argument #1 'withoutDefaultMaterials': boolean expected got " .. type(withoutDefaultMaterials), 2)
	end
	materials = {}
	materialsList = {}
	materialLatestID = 0
	materialDefault = nil

	if not withoutDefaultMaterials then
		for _, params in ipairs({
			{ "Glass", 2.5, 0.1, 0.3, 0.25, TLP2D_Material_FrictionCombine_Average, 0.06, 0.02 },
			{ "Ice", 0.9, 0.05, 0.05, 0.01, TLP2D_Material_FrictionCombine_Average, 0.03, 0.01 },
			{ "Lead", 11.3, 0.05, 0.3, 0.28, TLP2D_Material_FrictionCombine_Average, 0.03, 0.05 },
			{ "Plastic", 1.2, 0.4, 0.4, 0.35, TLP2D_Material_FrictionCombine_Average, 0.12, 0.06 },
			{ "Rubber", 1.1, 0.8, 0.9, 0.75, TLP2D_Material_FrictionCombine_Average, 0.3, 0.2 },
			{ "Steel", 7.8, 0.03, 0.35, 0.30, TLP2D_Material_FrictionCombine_Average, 0.06, 0.03 },
			{ "Stone", 2.4, 0.1, 0.45, 0.40, TLP2D_Material_FrictionCombine_Average, 0.15, 0.04 },
			{ "Wood", 0.6, 0.3, 0.5, 0.45, TLP2D_Material_FrictionCombine_Average, 0.25, 0.08 },
		}) do
			TLP2D.Material.register(
				params[1],
				params[2],
				params[3],
				params[4],
				params[5],
				params[6],
				params[7],
				params[8]
			)
		end

		materialDefault = materials["Wood"]
	end

	if TLP2D.Collider then
		TLP2D.Collider.DefaultMaterial = materialDefault and materialDefault.id or 0
	end
	if physicsInternal then
		physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
	end
end

TLP2D.Material.reset()

do
	local materialFields = {
		"id",
		"name",
		"density",
		"restitution",
		"staticFriction",
		"dynamicFriction",
		"frictionCombine",
		"linearDrag",
		"angularDrag",
	}
	local function sameMaterialProperties(a, b)
		return a.density == b.density
			and a.restitution == b.restitution
			and a.staticFriction == b.staticFriction
			and a.dynamicFriction == b.dynamicFriction
			and a.frictionCombine == b.frictionCombine
			and a.linearDrag == b.linearDrag
			and a.angularDrag == b.angularDrag
	end

	--- Serialize the complete material registry (including the current default
	--- material) into a portable literal string.
	---@return string buffer Serialized material registry.
	function TLP2D.Material.serialize()
		local records = {}
		for i = 1, #materialsList do
			local m = materialsList[i]
			records[i] = {
				id = m.id,
				name = m.name,
				density = m.density,
				restitution = m.restitution,
				staticFriction = m.staticFriction,
				dynamicFriction = m.dynamicFriction,
				frictionCombine = m.frictionCombine,
				linearDrag = m.linearDrag,
				angularDrag = m.angularDrag,
			}
		end
		return utilsEncodeLiteral({
			version = 1,
			materials = records,
			defaultMaterial = materialDefault and materialDefault.name or false,
		})
	end

	--- Merge a material registry snapshot into the current registry.
	--- Existing materials keep their IDs and names. Same ID/name with identical
	--- properties is idempotent; any ID/name/property conflict aborts atomically.
	--- The current default material is kept unless none is set, in which case
	--- the snapshot default is adopted.
	---@param buffer string Serialized material registry.
	function TLP2D.Material.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
		end
		local okParse, decoded = pcall(utilsParseLiteral, buffer)
		if not okParse then
			error("cannot deserialize materials: malformed serialized data", 2)
		end
		if type(decoded) ~= "table" then
			error("cannot deserialize materials: envelope must be a table", 2)
		end
		for key in pairs(decoded) do
			if key ~= "version" and key ~= "materials" and key ~= "defaultMaterial" then
				error("cannot deserialize materials: unknown envelope field '" .. tostring(key) .. "'", 2)
			end
		end
		if decoded.version ~= 1 then
			error("cannot deserialize materials: unsupported serialized data version " .. tostring(decoded.version), 2)
		end
		local records = decoded.materials
		if type(records) ~= "table" then
			error("cannot deserialize materials: materials must be an array", 2)
		end
		local count = 0
		for key in pairs(records) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize materials: materials must be an array", 2)
			end
			count = count + 1
		end
		for i = 1, count do
			if records[i] == nil then
				error("cannot deserialize materials: materials must be a contiguous array", 2)
			end
		end
		local parsed = {}
		local seenIDs = {}
		local seenNames = {}
		for i = 1, count do
			local record = records[i]
			if type(record) ~= "table" then
				error("cannot deserialize materials: material #" .. i .. " must be a table", 2)
			end
			for key in pairs(record) do
				local known = false
				for f = 1, #materialFields do
					if key == materialFields[f] then
						known = true
						break
					end
				end
				if not known then
					error(
						"cannot deserialize materials: material #"
							.. i
							.. " has unknown field '"
							.. tostring(key)
							.. "'",
						2
					)
				end
			end
			for f = 1, #materialFields do
				if record[materialFields[f]] == nil then
					error(
						"cannot deserialize materials: material #"
							.. i
							.. " is missing field '"
							.. materialFields[f]
							.. "'",
						2
					)
				end
			end
			local id = record.id
			if not isInteger(id) or id < 1 then
				error("cannot deserialize materials: material #" .. i .. " has an invalid id", 2)
			end
			local name = record.name
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize materials: material #" .. i .. " has an invalid name", 2)
			end
			if seenIDs[id] then
				error("cannot deserialize materials: duplicate material id " .. id, 2)
			end
			if seenNames[name] then
				error("cannot deserialize materials: duplicate material name '" .. name .. "'", 2)
			end
			local okValidate, validationError = pcall(
				materialValidate,
				name,
				record.density,
				record.restitution,
				record.staticFriction,
				record.dynamicFriction,
				record.frictionCombine,
				record.linearDrag,
				record.angularDrag
			)
			if not okValidate then
				error(
					"cannot deserialize materials: material #" .. i .. " is invalid: " .. tostring(validationError),
					2
				)
			end
			seenIDs[id] = true
			seenNames[name] = true
			parsed[i] = {
				id = id,
				name = name,
				density = record.density,
				restitution = record.restitution,
				staticFriction = record.staticFriction,
				dynamicFriction = record.dynamicFriction,
				frictionCombine = record.frictionCombine,
				linearDrag = record.linearDrag,
				angularDrag = record.angularDrag,
			}
		end
		local defaultName = decoded.defaultMaterial
		if defaultName ~= false then
			if type(defaultName) ~= "string" or defaultName == "" then
				error("cannot deserialize materials: defaultMaterial must be a material name or false", 2)
			end
			if not seenNames[defaultName] then
				error(
					"cannot deserialize materials: defaultMaterial references unknown material '" .. defaultName .. "'",
					2
				)
			end
		end
		for i = 1, count do
			local record = parsed[i]
			local existingByID = materials[record.id]
			local existingByName = materials[record.name]
			if existingByID and existingByID.name ~= record.name then
				error(
					"cannot deserialize materials: material id "
						.. record.id
						.. " conflicts with existing material '"
						.. existingByID.name
						.. "'",
					2
				)
			end
			if existingByName and existingByName.id ~= record.id then
				error(
					"cannot deserialize materials: material name '"
						.. record.name
						.. "' conflicts with existing material id "
						.. existingByName.id,
					2
				)
			end
			if existingByID then
				if not sameMaterialProperties(existingByID, record) then
					error(
						"cannot deserialize materials: material '"
							.. record.name
							.. "' conflicts with the existing material of the same id",
						2
					)
				end
			end
		end
		for i = 1, count do
			local record = parsed[i]
			if not materials[record.id] then
				materials[record.id] = record
				materials[record.name] = record
				materials[record] = record
				materialsList[#materialsList + 1] = record
				if record.id > materialLatestID then
					materialLatestID = record.id
				end
			end
		end
		if materialDefault == nil and defaultName ~= false then
			local defaultRecord = materials[defaultName]
			materialDefault = defaultRecord
			if TLP2D.Collider then
				TLP2D.Collider.DefaultMaterial = defaultRecord.id
			end
		end
		if physicsInternal then
			physicsInternal.materialsRevision = (physicsInternal.materialsRevision or 0) + 1
		end
	end
end

--#endregion

--#region Shape

--- Shape type enum and predefined-polygon registry. Polygon inputs must be
--- convex, non-degenerate and are normalized to counter-clockwise order.
TLP2D.Shape = {}

--- Shape type identifiers stored on colliders and triggers.
---@enum TLP2D.ShapeType
TLP2D.Shape.Type = {
	None = 0, -- no collision shape
	Circle = 1, -- circle with radius stored in shape data
	Rectangle = 2, -- rectangle with {width, height} shape data
	Polygon = 3, -- convex local-space vertex list
	Point = 4, -- zero-area point mass; shape data is 0
	Line = 5, -- zero-width segment {x1, y1, x2, y2} in local space
	Grid = 6, -- rectangular cell grid {width, height, rows, cols, cells}
}

local TLP2D_Shape_Type_None = TLP2D.Shape.Type.None
local TLP2D_Shape_Type_Circle = TLP2D.Shape.Type.Circle
local TLP2D_Shape_Type_Rectangle = TLP2D.Shape.Type.Rectangle
local TLP2D_Shape_Type_Polygon = TLP2D.Shape.Type.Polygon

local shapePredefinedPolygons = { __grids = {}, __gridLatestID = 0 }
local shapePredefinedPolygonID = 0

local function shapeCloneVertices(vertices)
	local clone = {}
	for i = 1, #vertices do
		local vertex = vertices[i]
		clone[i] = { vertex[1], vertex[2] }
	end
	return clone
end

local function shapeDistanceSquared(x1, y1, x2, y2)
	local dx, dy = x2 - x1, y2 - y1
	return dx * dx + dy * dy
end

--- Validate a convex polygon (either winding accepted), clone it and return
--- vertices in counter-clockwise order. Collinear consecutive edges are
--- allowed; duplicate points, non-finite coordinates, zero area and reflex
--- vertices are rejected.
local function shapeNormalizePolygonVertices(vertices, argIndex, argName, level)
	level = (level or 1) + 1
	if type(vertices) ~= "table" then
		error(string_format("bad argument #%d '%s': table expected got %s", argIndex, argName, type(vertices)), level)
	end
	local count = #vertices
	if count < 3 then
		error(
			string_format("bad argument #%d '%s': polygon vertices number must be at least 3", argIndex, argName),
			level
		)
	end
	local normalized = {}
	for i = 1, count do
		local vertex = vertices[i]
		if type(vertex) ~= "table" or not isNumber(vertex[1]) or not isNumber(vertex[2]) then
			error(
				string_format(
					"bad argument #%d '%s': vertex %d must be a table of two finite numbers",
					argIndex,
					argName,
					i
				),
				level
			)
		end
		normalized[i] = { vertex[1], vertex[2] }
	end
	for i = 1, count do
		local vertex1 = normalized[i]
		for j = i + 1, count do
			local vertex2 = normalized[j]
			if shapeDistanceSquared(vertex1[1], vertex1[2], vertex2[1], vertex2[2]) <= 1e-24 then
				error(
					string_format("bad argument #%d '%s': polygon contains duplicate vertices", argIndex, argName),
					level
				)
			end
		end
	end
	local area2 = collisionPolygonArea2(normalized)
	if not isNumber(area2) or math_abs(area2) <= polygonEpsilon then
		error(string_format("bad argument #%d '%s': polygon has zero area", argIndex, argName), level)
	end
	local windingSign = area2 > 0 and 1 or -1
	for i = 1, count do
		local vertex1 = normalized[i]
		local vertex2 = normalized[i == count and 1 or i + 1]
		local vertex3 = normalized[i == count - 1 and 1 or (i == count and 2 or i + 2)]
		local edge1X, edge1Y = vertex2[1] - vertex1[1], vertex2[2] - vertex1[2]
		local edge2X, edge2Y = vertex3[1] - vertex2[1], vertex3[2] - vertex2[2]
		local cross = edge1X * edge2Y - edge1Y * edge2X
		-- A star can turn the same way at every corner. Every vertex must
		-- lie on the inner side of every edge, including non-adjacent ones.
		for j = 1, count do
			local v = normalized[j]
			local side = edge1X * (v[2] - vertex1[2]) - edge1Y * (v[1] - vertex1[1])
			if side * windingSign < -polygonEpsilon then
				error(
					string_format(
						"bad argument #%d '%s': polygon must be convex and have no self-intersections",
						argIndex,
						argName
					),
					level
				)
			end
		end
		if
			cross * windingSign < -polygonEpsilon
			or (math_abs(cross) <= polygonEpsilon and edge1X * edge2X + edge1Y * edge2Y < 0)
		then
			error(
				string_format(
					"bad argument #%d '%s': polygon must be convex and have no self-intersections",
					argIndex,
					argName
				),
				level
			)
		end
	end
	if area2 < 0 then
		local reversed = {}
		for i = 1, count do
			reversed[i] = normalized[count - i + 1]
		end
		normalized = reversed
	end
	return normalized
end

--- Remove all predefined polygons and reset predefined-polygon IDs.
function TLP2D.Shape.reset()
	shapePredefinedPolygons = { __grids = {}, __gridLatestID = 0 }
	shapePredefinedPolygonID = 0
end

--- Register a reusable convex polygon under a unique string name. Vertex input
--- is validated, cloned and normalized to counter-clockwise winding.
---@param name string Unique non-empty identifier for the polygon.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in local space.
---@return integer predefPolygonID Positive predefined polygon ID (usable as a lookup key).
function TLP2D.Shape.predefinePolygon(name, vertices)
	if type(name) ~= "string" then
		error("bad argument #1 'name': string expected got " .. type(name), 2)
	end
	if shapePredefinedPolygons[name] then
		error(string_format("bad argument #1 'name': predefined polygon '%s' already exists", name), 2)
	end
	local normalized = shapeNormalizePolygonVertices(vertices, 2, "vertices", 2)
	local id = shapePredefinedPolygonID + 1
	shapePredefinedPolygonID = id
	local predefinedPolygon = {
		id = id,
		name = name,
		vertices = normalized,
	}
	shapePredefinedPolygons[id] = predefinedPolygon
	shapePredefinedPolygons[name] = predefinedPolygon
	return id
end

--- Return a detached counter-clockwise vertex copy of a predefined polygon.
---@param predefPolygon string|integer Predefined polygon name or numeric ID.
---@return TLP2D.Vertex[] vertices Cloned polygon vertices.
function TLP2D.Shape.getPredefinedPolygonVertices(predefPolygon)
	local data = shapePredefinedPolygons[predefPolygon]
	if data then
		return shapeCloneVertices(data.vertices)
	end
	error(
		string_format("bad argument #1 'predefPolygon': predefined polygon %s does not exist", tostring(predefPolygon)),
		2
	)
end

local function shapeGridRegistry()
	local grids = shapePredefinedPolygons.__grids
	if not grids then
		grids = {}
		shapePredefinedPolygons.__grids = grids
	end
	return grids
end

local function shapeValidateGridInput(rows, cols, cells, name)
	if not isInteger(rows) or rows < 1 then
		error(string_format("bad argument #1 '%s': positive integer expected got %s", name, tostring(rows)), 3)
	end
	if not isInteger(cols) or cols < 1 then
		error(string_format("bad argument #2 '%s': positive integer expected got %s", name, tostring(cols)), 3)
	end
	if cols > math_floor(physicsInternal.MAX_GRID_CELLS / rows) then
		error(
			string_format("bad argument #1 '%s': grid has more than %d cells", name, physicsInternal.MAX_GRID_CELLS),
			3
		)
	end
	if type(cells) ~= "table" then
		error(string_format("bad argument #3 '%s': table of booleans expected got %s", name, type(cells)), 3)
	end
	local total = rows * cols
	for key in pairs(cells) do
		if not isInteger(key) or key < 1 or key > total then
			error(string_format("bad argument #3 '%s': cells must be an array of %d booleans", name, total), 3)
		end
	end
	local copy = {}
	for i = 1, total do
		local value = cells[i]
		if type(value) ~= "boolean" then
			error(string_format("bad argument #3 '%s': cells must contain booleans only", name), 3)
		end
		copy[i] = value
	end
	return copy
end

--- Validate and normalize a predefined/inline grid payload.
--- Rows are ordered from top to bottom, columns from left to right.
function physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, argBase, argName)
	argBase = argBase or 3
	argName = argName or "shapeData"
	if not isNumber(width) or width <= 0 then
		error(string_format("bad argument #%d '%s': width must be a finite number greater than 0", argBase, argName), 2)
	end
	if not isNumber(height) or height <= 0 then
		error(
			string_format("bad argument #%d '%s': height must be a finite number greater than 0", argBase + 1, argName),
			2
		)
	end
	if not isInteger(rows) or rows < 1 then
		error(string_format("bad argument #%d '%s': rows must be a positive integer", argBase + 2, argName), 2)
	end
	if not isInteger(cols) or cols < 1 then
		error(string_format("bad argument #%d '%s': cols must be a positive integer", argBase + 3, argName), 2)
	end
	if cols > math_floor(physicsInternal.MAX_GRID_CELLS / rows) then
		error(
			string_format(
				"bad argument #%d '%s': grid has more than %d cells",
				argBase + 2,
				argName,
				physicsInternal.MAX_GRID_CELLS
			),
			2
		)
	end
	local total = rows * cols
	if type(cells) ~= "table" then
		error(string_format("bad argument #%d '%s': cells must be a table of booleans", argBase + 4, argName), 2)
	end
	for key in pairs(cells) do
		if not isInteger(key) or key < 1 or key > total then
			error(
				string_format(
					"bad argument #%d '%s': cells must be an array of %d booleans",
					argBase + 4,
					argName,
					total
				),
				2
			)
		end
	end
	local copy = {}
	for i = 1, total do
		local value = cells[i]
		if type(value) ~= "boolean" then
			error(string_format("bad argument #%d '%s': cells must contain booleans only", argBase + 4, argName), 2)
		end
		copy[i] = value
	end
	return { width = width, height = height, rows = rows, cols = cols, cells = copy }
end
physicsInternal.MAX_GRID_CELLS = 65536

--- Register a reusable solid-cell grid. ID values are separate from polygon IDs.
---@param name string Unique non-empty identifier for the grid.
---@param rows integer Number of rows; positive integer.
---@param cols integer Number of columns; positive integer.
---@param cells boolean[] Row-major solid flags (first row is the top row).
---@return integer predefGridID Positive predefined grid ID or name lookup key.
function TLP2D.Shape.predefineGrid(name, rows, cols, cells)
	if type(name) ~= "string" then
		error("bad argument #1 'name': string expected got " .. type(name), 2)
	end
	local grids = shapeGridRegistry()
	if grids[name] then
		error(string_format("bad argument #1 'name': predefined grid '%s' already exists", name), 2)
	end
	local ok, copyOrError = pcall(shapeValidateGridInput, rows, cols, cells, "cells")
	if not ok then
		error(tostring(copyOrError):gsub("bad argument #%d+'cells':", "bad argument #%d 'cells':"), 2)
	end
	local id = (shapePredefinedPolygons.__gridLatestID or 0) + 1
	shapePredefinedPolygons.__gridLatestID = id
	local record = { id = id, name = name, rows = rows, cols = cols, cells = copyOrError }
	grids[id] = record
	grids[name] = record
	return id
end

--- Return the row and column count of a predefined grid.
---@param predefGrid string|integer Predefined grid name or numeric ID.
---@return integer rows
---@return integer cols
function TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local grids = shapeGridRegistry()
	local data = grids[predefGrid]
	if data then
		return data.rows, data.cols
	end
	error(string_format("bad argument #1 'predefGrid': predefined grid %s does not exist", tostring(predefGrid)), 2)
end

--- Return a detached copy of a predefined grid's row-major solid flags.
---@param predefGrid string|integer Predefined grid name or numeric ID.
---@return boolean[] cells Copy of the boolean solid flags.
function TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local grids = shapeGridRegistry()
	local data = grids[predefGrid]
	if not data then
		error(string_format("bad argument #1 'predefGrid': predefined grid %s does not exist", tostring(predefGrid)), 2)
	end
	local copy = {}
	for i = 1, #data.cells do
		copy[i] = data.cells[i]
	end
	return copy
end

do
	local function shapeSameVertices(a, b)
		if #a ~= #b then
			return false
		end
		for i = 1, #a do
			if a[i][1] ~= b[i][1] or a[i][2] ~= b[i][2] then
				return false
			end
		end
		return true
	end

	--- Serialize all predefined polygons into a portable literal string.
	---@return string buffer Serialized predefined polygon registry.
	function TLP2D.Shape.serialize()
		local records = {}
		for key, polygon in pairs(shapePredefinedPolygons) do
			if type(key) == "number" then
				records[#records + 1] = {
					id = polygon.id,
					name = polygon.name,
					vertices = shapeCloneVertices(polygon.vertices),
				}
			end
		end
		table_sort(records, function(a, b)
			return a.id < b.id
		end)
		local gridRecords = {}
		local grids = shapePredefinedPolygons.__grids or {}
		for key, grid in pairs(grids) do
			if type(key) == "number" then
				gridRecords[#gridRecords + 1] = {
					id = grid.id,
					name = grid.name,
					rows = grid.rows,
					cols = grid.cols,
					cells = grid.cells,
				}
			end
		end
		table_sort(gridRecords, function(a, b)
			return a.id < b.id
		end)
		return utilsEncodeLiteral({ version = 1, polygons = records, grids = gridRecords })
	end
	--- Merge a predefined polygon snapshot into the current registry.
	--- Existing polygons keep their IDs and names. Same ID/name with identical
	--- normalized vertices is idempotent; any conflict aborts atomically.
	---@param buffer string Serialized predefined polygon registry.
	function TLP2D.Shape.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
		end
		local okParse, decoded = pcall(utilsParseLiteral, buffer)
		if not okParse then
			error("cannot deserialize shapes: malformed serialized data", 2)
		end
		if type(decoded) ~= "table" then
			error("cannot deserialize shapes: envelope must be a table", 2)
		end
		for key in pairs(decoded) do
			if key ~= "version" and key ~= "polygons" and key ~= "grids" then
				error("cannot deserialize shapes: unknown envelope field '" .. tostring(key) .. "'", 2)
			end
		end
		if decoded.version ~= 1 then
			error("cannot deserialize shapes: unsupported serialized data version " .. tostring(decoded.version), 2)
		end
		local records = decoded.polygons
		if type(records) ~= "table" then
			error("cannot deserialize shapes: polygons must be an array", 2)
		end
		local count = 0
		for key in pairs(records) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize shapes: polygons must be an array", 2)
			end
			count = count + 1
		end
		for i = 1, count do
			if records[i] == nil then
				error("cannot deserialize shapes: polygons must be a contiguous array", 2)
			end
		end
		local parsed = {}
		local seenIDs, seenNames = {}, {}
		for i = 1, count do
			local record = records[i]
			if type(record) ~= "table" then
				error("cannot deserialize shapes: polygon #" .. i .. " must be a table", 2)
			end
			for key in pairs(record) do
				if key ~= "id" and key ~= "name" and key ~= "vertices" then
					error(
						"cannot deserialize shapes: polygon #" .. i .. " has unknown field '" .. tostring(key) .. "'",
						2
					)
				end
			end
			local id = record.id
			if not isInteger(id) or id < 1 then
				error("cannot deserialize shapes: polygon #" .. i .. " has an invalid id", 2)
			end
			local name = record.name
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize shapes: polygon #" .. i .. " has an invalid name", 2)
			end
			if seenIDs[id] then
				error("cannot deserialize shapes: duplicate polygon id " .. id, 2)
			end
			if seenNames[name] then
				error("cannot deserialize shapes: duplicate polygon name '" .. name .. "'", 2)
			end
			local okNormalize, normalized = pcall(shapeNormalizePolygonVertices, record.vertices, 1, "vertices", 0)
			if not okNormalize then
				error("cannot deserialize shapes: polygon #" .. i .. " is invalid: " .. tostring(normalized), 2)
			end
			seenIDs[id], seenNames[name] = true, true
			parsed[i] = { id = id, name = name, vertices = normalized }
		end
		for i = 1, count do
			local record = parsed[i]
			local existingByID = shapePredefinedPolygons[record.id]
			local existingByName = shapePredefinedPolygons[record.name]
			if existingByID and existingByID.name ~= record.name then
				error(
					"cannot deserialize shapes: polygon id "
						.. record.id
						.. " conflicts with existing polygon '"
						.. existingByID.name
						.. "'",
					2
				)
			end
			if existingByName and existingByName.id ~= record.id then
				error(
					"cannot deserialize shapes: polygon name '"
						.. record.name
						.. "' conflicts with existing polygon id "
						.. existingByName.id,
					2
				)
			end
			if existingByID and not shapeSameVertices(existingByID.vertices, record.vertices) then
				error(
					"cannot deserialize shapes: polygon '"
						.. record.name
						.. "' conflicts with the existing polygon of the same id",
					2
				)
			end
		end
		local gridRecords = decoded.grids
		if gridRecords == nil then
			gridRecords = {}
		end
		if type(gridRecords) ~= "table" then
			error("cannot deserialize shapes: grids must be an array", 2)
		end
		local gridCount = 0
		for key in pairs(gridRecords) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize shapes: grids must be an array", 2)
			end
			gridCount = gridCount + 1
		end
		for i = 1, gridCount do
			if gridRecords[i] == nil then
				error("cannot deserialize shapes: grids must be a contiguous array", 2)
			end
		end
		local parsedGrids = {}
		local seenGridIDs, seenGridNames = {}, {}
		for i = 1, gridCount do
			local record = gridRecords[i]
			if type(record) ~= "table" then
				error("cannot deserialize shapes: grid #" .. i .. " must be a table", 2)
			end
			for key in pairs(record) do
				if key ~= "id" and key ~= "name" and key ~= "rows" and key ~= "cols" and key ~= "cells" then
					error("cannot deserialize shapes: grid #" .. i .. " has unknown field '" .. tostring(key) .. "'", 2)
				end
			end
			local id = record.id
			if not isInteger(id) or id < 1 then
				error("cannot deserialize shapes: grid #" .. i .. " has an invalid id", 2)
			end
			local name = record.name
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize shapes: grid #" .. i .. " has an invalid name", 2)
			end
			if seenGridIDs[id] then
				error("cannot deserialize shapes: duplicate grid id " .. id, 2)
			end
			if seenGridNames[name] then
				error("cannot deserialize shapes: duplicate grid name '" .. name .. "'", 2)
			end
			local okGrid, normalizedCells =
				pcall(shapeValidateGridInput, record.rows, record.cols, record.cells, "cells")
			if not okGrid then
				error("cannot deserialize shapes: grid #" .. i .. " is invalid: " .. tostring(normalizedCells), 2)
			end
			seenGridIDs[id], seenGridNames[name] = true, true
			parsedGrids[i] = { id = id, name = name, rows = record.rows, cols = record.cols, cells = normalizedCells }
		end
		local grids = shapeGridRegistry()
		for i = 1, gridCount do
			local record = parsedGrids[i]
			local existingByID = grids[record.id]
			local existingByName = grids[record.name]
			if existingByID and existingByID.name ~= record.name then
				error(
					"cannot deserialize shapes: grid id "
						.. record.id
						.. " conflicts with existing grid '"
						.. existingByID.name
						.. "'",
					2
				)
			end
			if existingByName and existingByName.id ~= record.id then
				error(
					"cannot deserialize shapes: grid name '"
						.. record.name
						.. "' conflicts with existing grid id "
						.. existingByName.id,
					2
				)
			end
			if existingByID then
				if existingByID.rows ~= record.rows or existingByID.cols ~= record.cols then
					error(
						"cannot deserialize shapes: grid '"
							.. record.name
							.. "' conflicts with the existing grid of the same id",
						2
					)
				end
				for j = 1, #record.cells do
					if existingByID.cells[j] ~= record.cells[j] then
						error(
							"cannot deserialize shapes: grid '"
								.. record.name
								.. "' conflicts with the existing grid of the same id",
							2
						)
					end
				end
			end
		end
		for i = 1, count do
			local record = parsed[i]
			if not shapePredefinedPolygons[record.id] then
				shapePredefinedPolygons[record.id] = record
				shapePredefinedPolygons[record.name] = record
				if record.id > shapePredefinedPolygonID then
					shapePredefinedPolygonID = record.id
				end
			end
		end
		for i = 1, gridCount do
			local record = parsedGrids[i]
			if not grids[record.id] then
				grids[record.id] = record
				grids[record.name] = record
				if record.id > (shapePredefinedPolygons.__gridLatestID or 0) then
					shapePredefinedPolygons.__gridLatestID = record.id
				end
			end
		end
	end
end
--#endregion

--#region Layer

--- Layer registry and hybrid numeric/string layer masks.
--- The first 32 registered layers map to bit32 bits; later layers map to their
--- names. Collision filtering compares mask values only ([0] bitmask plus
--- string set intersection). Integer-only filters use the fast bit path; the
--- filter switches to the hybrid path once strings are introduced.
TLP2D.Layer = {}

do
	local hybridMode = false
	local layerCount = 0
	local layersByID = {}
	local layersByName = {}
	local MAX_MASK = 4294967296

	local function bitOverlapBuilder()
		local ok, lib = pcall(function()
			---@diagnostic disable-next-line: undefined-field
			return _G.bit32
		end)
		if ok and type(lib) == "table" and type(lib.band) == "function" then
			local band = lib.band
			return function(a, b)
				return band(a, b) ~= 0
			end
		end
		ok, lib = pcall(function()
			---@diagnostic disable-next-line: undefined-field
			return _G.bit
		end)
		if ok and type(lib) == "table" and type(lib.band) == "function" then
			local band = lib.band
			return function(a, b)
				return band(a, b) ~= 0
			end
		end
		local nibble = {}
		for a = 0, 15 do
			local row = {}
			nibble[a] = row
			for b = 0, 15 do
				local hit = false
				for k = 0, 3 do
					local bitValue = 2 ^ k
					if math_floor(a / bitValue) % 2 == 1 and math_floor(b / bitValue) % 2 == 1 then
						hit = true
						break
					end
				end
				row[b] = hit
			end
		end
		return function(a, b)
			while a > 0 and b > 0 do
				if nibble[a % 16][b % 16] then
					return true
				end
				a = math_floor(a / 16)
				b = math_floor(b / 16)
			end
			return false
		end
	end

	local bitMaskOverlap = bitOverlapBuilder()
	local function fastOverlap(a, b)
		return bitMaskOverlap(a, b)
	end
	local function hybridOverlap(maskA, maskB)
		local bitsA, listA, bitsB, listB
		if type(maskA) == "number" then
			bitsA, listA = maskA, nil
		else
			bitsA, listA = maskA[0] or 0, maskA
		end
		if type(maskB) == "number" then
			bitsB, listB = maskB, nil
		else
			bitsB, listB = maskB[0] or 0, maskB
		end
		if bitsA ~= 0 and bitsB ~= 0 and bitMaskOverlap(bitsA, bitsB) then
			return true
		end
		if listA and listB then
			for i = 1, #listA do
				if listB[listA[i]] then
					return true
				end
			end
		end
		return false
	end
	local function maskOverlap(a, b)
		if type(a) ~= "number" or type(b) ~= "number" then
			return hybridOverlap(a, b)
		end
		if hybridMode then
			return hybridOverlap(a, b)
		end
		return fastOverlap(a, b)
	end
	local function enableHybrid()
		if not hybridMode then
			hybridMode = true
		end
	end

	local function cloneMask(mask)
		if type(mask) == "number" then
			return mask
		end
		local copy = {}
		if mask[0] and mask[0] ~= 0 then
			copy[0] = mask[0]
		end
		for i = 1, #mask do
			local name = mask[i]
			copy[i] = name
			copy[name] = true
		end
		return copy
	end

	local function normalizeMask(mask, argIndex, argName, level)
		if type(mask) == "number" then
			if not isInteger(mask) then
				error(
					string_format("bad argument #%d '%s': integer layer mask or table expected", argIndex, argName),
					level
				)
			end
			return mask % MAX_MASK
		end
		if type(mask) ~= "table" then
			error(
				string_format(
					"bad argument #%d '%s': integer layer mask or table expected got %s",
					argIndex,
					argName,
					type(mask)
				),
				level
			)
		end
		local bits = 0
		local entries = {}
		local maxIndex = 0
		local arrayCount = 0
		local setSeen = {}
		for key, value in pairs(mask) do
			if type(key) == "number" then
				if not isInteger(key) or key < 0 then
					error(
						string_format(
							"bad argument #%d '%s': invalid layer mask key %s",
							argIndex,
							argName,
							tostring(key)
						),
						level
					)
				end
				if key == 0 then
					if not isInteger(value) then
						error(
							string_format("bad argument #%d '%s': layer mask [0] must be an integer", argIndex, argName),
							level
						)
					end
					bits = value % MAX_MASK
				else
					if type(value) ~= "string" or value == "" then
						error(
							string_format(
								"bad argument #%d '%s': layer mask array entries must be non-empty strings",
								argIndex,
								argName
							),
							level
						)
					end
					entries[key] = value
					arrayCount = arrayCount + 1
					if key > maxIndex then
						maxIndex = key
					end
				end
			elseif type(key) == "string" then
				if value ~= true or key == "" then
					error(
						string_format("bad argument #%d '%s': layer mask fields must be name = true", argIndex, argName),
						level
					)
				end
				setSeen[key] = true
			else
				error(
					string_format("bad argument #%d '%s': invalid layer mask key type %s", argIndex, argName, type(key)),
					level
				)
			end
		end
		if arrayCount ~= maxIndex then
			error(
				string_format("bad argument #%d '%s': layer mask string array must be contiguous", argIndex, argName),
				level
			)
		end
		local seenNames = {}
		local normalized = {}
		local hasStrings = false
		for i = 1, maxIndex do
			local name = entries[i]
			if seenNames[name] then
				error(string_format("bad argument #%d '%s': duplicate layer name '%s'", argIndex, argName, name), level)
			end
			if setSeen[name] ~= true then
				error(
					string_format(
						"bad argument #%d '%s': layer mask name '%s' is missing its set field",
						argIndex,
						argName,
						name
					),
					level
				)
			end
			seenNames[name] = true
			normalized[i] = name
			normalized[name] = true
			hasStrings = true
		end
		for name in pairs(setSeen) do
			if not seenNames[name] then
				error(
					string_format(
						"bad argument #%d '%s': layer mask set field '%s' is missing from the string array",
						argIndex,
						argName,
						name
					),
					level
				)
			end
		end
		if bits ~= 0 then
			normalized[0] = bits
		end
		if hasStrings then
			enableHybrid()
		end
		return normalized
	end

	local function resolveRecord(layerIDOrName, argIndex, argName, level)
		local record
		if type(layerIDOrName) == "string" then
			record = layersByName[layerIDOrName]
		elseif type(layerIDOrName) == "number" then
			record = layersByID[layerIDOrName]
		end
		if not record then
			error(
				string_format(
					"bad argument #%d '%s': layer %s does not exist",
					argIndex,
					argName,
					tostring(layerIDOrName)
				),
				level
			)
		end
		return record
	end

	local function maskFromLayerRecord(record)
		if type(record.mask) == "number" then
			return record.mask
		end
		return { record.name, [record.name] = true }
	end

	local function masksEqual(a, b)
		if a == b then
			return true
		end
		local bitsA, listA, bitsB, listB
		if type(a) == "number" then
			bitsA, listA = a, nil
		else
			bitsA, listA = a[0] or 0, a
		end
		if type(b) == "number" then
			bitsB, listB = b, nil
		else
			bitsB, listB = b[0] or 0, b
		end
		if bitsA ~= bitsB then
			return false
		end
		local countA = listA and #listA or 0
		local countB = listB and #listB or 0
		if countA ~= countB then
			return false
		end
		if countA > 0 then
			for i = 1, countA do
				if not listB[listA[i]] then
					return false
				end
			end
		end
		return true
	end

	local function findLayerIDByMask(mask)
		for i = 1, layerCount do
			local record = layersByID[i]
			if masksEqual(mask, maskFromLayerRecord(record)) then
				return record.id
			end
		end
		return nil
	end

	function TLP2D.Layer.register(layerName)
		if type(layerName) ~= "string" or layerName == "" then
			error("bad argument #1 'layerName': non-empty string expected got " .. type(layerName), 2)
		end
		if layersByName[layerName] then
			error(string_format("bad argument #1 'layerName': layer '%s' already exists", layerName), 2)
		end
		layerCount = layerCount + 1
		local mask
		if layerCount <= 32 then
			mask = 2 ^ (layerCount - 1)
		else
			mask = layerName
			enableHybrid()
		end
		local record = { id = layerCount, name = layerName, mask = mask }
		layersByID[layerCount] = record
		layersByName[layerName] = record
		return record.id, record.mask
	end

	function TLP2D.Layer.getCount()
		return layerCount
	end

	function TLP2D.Layer.getNames()
		local names = {}
		for i = 1, layerCount do
			names[i] = layersByID[i].name
		end
		return names
	end

	function TLP2D.Layer.contains(layerIDOrName)
		if type(layerIDOrName) == "string" then
			return layersByName[layerIDOrName] ~= nil
		elseif type(layerIDOrName) == "number" then
			return layersByID[layerIDOrName] ~= nil
		end
		return false
	end

	function TLP2D.Layer.getMask(layerIDOrName)
		local record = resolveRecord(layerIDOrName, 1, "layerIDOrName", 2)
		return record.mask
	end

	function TLP2D.Layer.reset()
		layerCount = 0
		layersByID = {}
		layersByName = {}
		-- Existing collider/trigger masks are intentionally left untouched;
		-- layer IDs may be reused after reset and stale masks are undefined.
	end

	--- Serialize the complete layer registry into a portable literal string.
	--- The format is a versioned table: { version = 1, layers = { name1, ... } }.
	---@return string buffer Serialized layer registry.
	function TLP2D.Layer.serialize()
		local names = {}
		for i = 1, layerCount do
			names[i] = layersByID[i].name
		end
		return utilsEncodeLiteral({ version = 1, layers = names })
	end

	--- Merge a layer registry snapshot into the current registry.
	--- Existing layers keep their IDs. An existing ID with a different name or
	--- an existing name at a different ID is a conflict and aborts atomically.
	--- New trailing layers are appended in order.
	---@param buffer string Serialized layer registry.
	function TLP2D.Layer.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("bad argument #1 'buffer': string expected got " .. type(buffer), 2)
		end
		local okParse, decoded = pcall(utilsParseLiteral, buffer)
		if not okParse then
			error("cannot deserialize layers: malformed serialized data", 2)
		end
		if type(decoded) ~= "table" then
			error("cannot deserialize layers: envelope must be a table", 2)
		end
		for key in pairs(decoded) do
			if key ~= "version" and key ~= "layers" then
				error("cannot deserialize layers: unknown envelope field '" .. tostring(key) .. "'", 2)
			end
		end
		if decoded.version ~= 1 then
			error("cannot deserialize layers: unsupported serialized data version " .. tostring(decoded.version), 2)
		end
		local records = decoded.layers
		if type(records) ~= "table" then
			error("cannot deserialize layers: layers must be an array", 2)
		end
		local count = 0
		for key in pairs(records) do
			if not isInteger(key) or key < 1 then
				error("cannot deserialize layers: layers must be an array", 2)
			end
			count = count + 1
		end
		for i = 1, count do
			if records[i] == nil then
				error("cannot deserialize layers: layers must be a contiguous array", 2)
			end
		end
		local names = {}
		local seenNames = {}
		for i = 1, count do
			local name = records[i]
			if type(name) ~= "string" or name == "" then
				error("cannot deserialize layers: layer #" .. i .. " must be a non-empty string", 2)
			end
			if seenNames[name] then
				error("cannot deserialize layers: duplicate layer name '" .. name .. "'", 2)
			end
			seenNames[name] = true
			names[i] = name
		end
		-- Validate the whole merge before mutating the registry.
		for i = 1, count do
			local name = names[i]
			local existingByID = layersByID[i]
			if existingByID and existingByID.name ~= name then
				error(
					"cannot deserialize layers: layer id "
						.. i
						.. " conflicts with existing layer '"
						.. existingByID.name
						.. "'",
					2
				)
			end
			local existingByName = layersByName[name]
			if existingByName and existingByName.id ~= i then
				error(
					"cannot deserialize layers: layer name '"
						.. name
						.. "' conflicts with existing layer id "
						.. existingByName.id,
					2
				)
			end
		end
		for i = 1, count do
			if layersByID[i] == nil then
				TLP2D.Layer.register(names[i])
			end
		end
	end

	physicsInternal.layerCloneMask = cloneMask
	physicsInternal.layerNormalizeMask = normalizeMask
	physicsInternal.layerResolveRecord = resolveRecord
	physicsInternal.layerMaskFromLayerRecord = maskFromLayerRecord
	physicsInternal.layerFindLayerIDByMask = findLayerIDByMask
	physicsInternal.layerMaskOverlap = maskOverlap
end

--#endregion
--#region Body, Collider and Trigger core

--- Body module: body type enum and kinematic/dynamic body state helpers.
---@class TLP2D.Body
TLP2D.Body = {}

--- Body type identifiers accepted by World.create*Body factories.
---@enum TLP2D.BodyType
TLP2D.Body.Type = {
	Static = 1,
	Kinematic = 2,
	Dynamic = 3,
}

--- Collider module: collision volumes attached to bodies in body-local space.
---@class TLP2D.Collider
TLP2D.Collider = {}
TLP2D.Collider.DefaultMaterial = materialDefault and materialDefault.id or 0

--- Trigger module: volume queries attached to bodies in body-local space.
---@class TLP2D.Trigger
TLP2D.Trigger = {}

local BODY_DATA_ID = 1
local BODY_DATA_TYPE = 2
local BODY_DATA_POSITION_X = 3
local BODY_DATA_POSITION_Y = 4
local BODY_DATA_LINEAR_VELOCITY_X = 5
local BODY_DATA_LINEAR_VELOCITY_Y = 6
local BODY_DATA_ROTATION = 7
local BODY_DATA_ANGULAR_VELOCITY = 8
local BODY_DATA_CCD = 9

local COLLIDER_DATA_ID = 1
local COLLIDER_DATA_BODY = 2
local COLLIDER_DATA_LOCAL_X = 3
local COLLIDER_DATA_LOCAL_Y = 4
local COLLIDER_DATA_LOCAL_ROTATION = 5
local COLLIDER_DATA_MATERIAL = 6
local COLLIDER_DATA_SHAPE = 7
local COLLIDER_DATA_SHAPE_DATA = 8
local COLLIDER_DATA_LAYER_MASK = 9
local COLLIDER_DATA_SERIALIZABLE = 10

local TRIGGER_DATA_BODY = 2
local TRIGGER_DATA_LOCAL_X = 3
local TRIGGER_DATA_LOCAL_Y = 4
local TRIGGER_DATA_LOCAL_ROTATION = 5
local TRIGGER_DATA_SHAPE = 6
local TRIGGER_DATA_SHAPE_DATA = 7
local TRIGGER_DATA_LAYER_MASK = 8
local TRIGGER_DATA_SERIALIZABLE = 9

local TLP2D_Body_Type_Static = TLP2D.Body.Type.Static
local TLP2D_Body_Type_Kinematic = TLP2D.Body.Type.Kinematic
local TLP2D_Body_Type_Dynamic = TLP2D.Body.Type.Dynamic

do
	local RECT_CORNER_X = { -1, 1, 1, -1 }
	local RECT_CORNER_Y = { -1, -1, 1, 1 }

	local function shapeIsValid(shape, shapeData)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			return shapeData == 0
		elseif shape == shapeType.Line then
			if type(shapeData) ~= "table" or #shapeData < 4 then
				return false
			end
			local x1, y1, x2, y2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
			if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
				return false
			end
			local dx, dy = x2 - x1, y2 - y1
			return dx * dx + dy * dy > 0
		elseif shape == TLP2D_Shape_Type_Circle then
			return isNumber(shapeData) and shapeData > 0
		elseif shape == TLP2D_Shape_Type_Rectangle then
			return type(shapeData) == "table"
				and isNumber(shapeData[1])
				and shapeData[1] > 0
				and isNumber(shapeData[2])
				and shapeData[2] > 0
		elseif shape == TLP2D_Shape_Type_Polygon then
			return type(shapeData) == "table" and #shapeData >= 3 and collisionPolygonArea2(shapeData) ~= 0
		elseif shape == shapeType.Grid then
			if type(shapeData) ~= "table" then
				return false
			end
			local width, height = shapeData.width, shapeData.height
			local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
			if not isNumber(width) or width <= 0 or not isNumber(height) or height <= 0 then
				return false
			end
			if not isInteger(rows) or rows < 1 or not isInteger(cols) or cols < 1 then
				return false
			end
			if type(cells) ~= "table" or rows * cols > physicsInternal.MAX_GRID_CELLS then
				return false
			end
			for i = 1, rows * cols do
				if type(cells[i]) ~= "boolean" then
					return false
				end
			end
			return true
		end
		return false
	end

	local function cloneShapeData(shape, shapeData)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			return 0
		elseif shape == shapeType.Line then
			if type(shapeData) == "table" then
				return { shapeData[1], shapeData[2], shapeData[3], shapeData[4] }
			end
			return {}
		elseif shape == TLP2D_Shape_Type_Rectangle then
			if type(shapeData) == "table" then
				return { shapeData[1], shapeData[2] }
			end
			return {}
		elseif shape == TLP2D_Shape_Type_Polygon then
			if type(shapeData) == "table" then
				return shapeCloneVertices(shapeData)
			end
			return {}
		elseif shape == shapeType.Grid then
			if type(shapeData) == "table" then
				local cells = {}
				if type(shapeData.cells) == "table" then
					for i = 1, #shapeData.cells do
						cells[i] = shapeData.cells[i]
					end
				end
				return {
					width = shapeData.width,
					height = shapeData.height,
					rows = shapeData.rows,
					cols = shapeData.cols,
					cells = cells,
				}
			end
			return {}
		end
		return shapeData
	end

	local function clearShapeCache(cache)
		local vertices = cache.transformedVertices
		for i = #vertices, 1, -1 do
			vertices[i] = nil
		end
		local aabb = cache.transformedAABB
		aabb[1], aabb[2], aabb[3], aabb[4] = 0, 0, 0, 0
		cache.worldX, cache.worldY = 0, 0
		cache.worldRotation = 0
		return aabb
	end

	local function transformShapeCache(
		cache,
		shape,
		shapeData,
		bodyX,
		bodyY,
		cosB,
		sinB,
		localX,
		localY,
		localRot,
		bodyRot
	)
		cache.worldRotation = (bodyRot or 0) + localRot
		local originX = bodyX + localX * cosB - localY * sinB
		local originY = bodyY + localX * sinB + localY * cosB
		cache.worldX, cache.worldY = originX, originY
		local aabb = cache.transformedAABB
		local vertices = cache.transformedVertices
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Point then
			for i = #vertices, 1, -1 do
				vertices[i] = nil
			end
			aabb[1], aabb[2], aabb[3], aabb[4] = originX, originY, originX, originY
			return aabb
		elseif shape == shapeType.Line and type(shapeData) == "table" and #shapeData >= 4 then
			local cosL, sinL = math_cos(localRot), math_sin(localRot)
			local ox1, oy1 = shapeData[1], shapeData[2]
			local ox2, oy2 = shapeData[3], shapeData[4]
			local ax = localX + ox1 * cosL - oy1 * sinL
			local ay = localY + ox1 * sinL + oy1 * cosL
			local bx = localX + ox2 * cosL - oy2 * sinL
			local by = localY + ox2 * sinL + oy2 * cosL
			local wx1 = bodyX + ax * cosB - ay * sinB
			local wy1 = bodyY + ax * sinB + ay * cosB
			local wx2 = bodyX + bx * cosB - by * sinB
			local wy2 = bodyY + bx * sinB + by * cosB
			local vertex1 = vertices[1]
			if not vertex1 then
				vertex1 = { 0, 0 }
				vertices[1] = vertex1
			end
			local vertex2 = vertices[2]
			if not vertex2 then
				vertex2 = { 0, 0 }
				vertices[2] = vertex2
			end
			vertex1[1], vertex1[2] = wx1, wy1
			vertex2[1], vertex2[2] = wx2, wy2
			for i = #vertices, 3, -1 do
				vertices[i] = nil
			end
			aabb[1] = wx1 < wx2 and wx1 or wx2
			aabb[2] = wy1 < wy2 and wy1 or wy2
			aabb[3] = wx1 > wx2 and wx1 or wx2
			aabb[4] = wy1 > wy2 and wy1 or wy2
			return aabb
		elseif shape == TLP2D_Shape_Type_Circle then
			for i = #vertices, 1, -1 do
				vertices[i] = nil
			end
			local radius = shapeData
			aabb[1], aabb[2], aabb[3], aabb[4] = originX - radius, originY - radius, originX + radius, originY + radius
			return aabb
		end
		local count = 0
		if shape == TLP2D_Shape_Type_Rectangle then
			count = 4
		elseif shape == shapeType.Grid and type(shapeData) == "table" then
			count = 4
		elseif shape == TLP2D_Shape_Type_Polygon and type(shapeData) == "table" then
			count = #shapeData
		end
		if count == 0 then
			return clearShapeCache(cache)
		end
		local existing = #vertices
		local cosL, sinL = math_cos(localRot), math_sin(localRot)
		local halfWidth, halfHeight = 0, 0
		if shape == TLP2D_Shape_Type_Rectangle then
			halfWidth, halfHeight = shapeData[1] * 0.5, shapeData[2] * 0.5
		elseif shape == shapeType.Grid then
			halfWidth, halfHeight = shapeData.width * 0.5, shapeData.height * 0.5
		end
		local minX, minY = math_huge, math_huge
		local maxX, maxY = -math_huge, -math_huge
		for i = 1, count do
			local vx, vy
			if shape == TLP2D_Shape_Type_Rectangle or shape == shapeType.Grid then
				vx, vy = RECT_CORNER_X[i] * halfWidth, RECT_CORNER_Y[i] * halfHeight
			else
				local source = shapeData[i]
				vx, vy = source[1], source[2]
			end
			local offsetX = localX + vx * cosL - vy * sinL
			local offsetY = localY + vx * sinL + vy * cosL
			local worldX = bodyX + offsetX * cosB - offsetY * sinB
			local worldY = bodyY + offsetX * sinB + offsetY * cosB
			local vertex = vertices[i]
			if not vertex then
				vertex = { 0, 0 }
				vertices[i] = vertex
			end
			vertex[1], vertex[2] = worldX, worldY
			if worldX < minX then
				minX = worldX
			end
			if worldX > maxX then
				maxX = worldX
			end
			if worldY < minY then
				minY = worldY
			end
			if worldY > maxY then
				maxY = worldY
			end
		end
		for i = existing, count + 1, -1 do
			vertices[i] = nil
		end
		aabb[1], aabb[2], aabb[3], aabb[4] = minX, minY, maxX, maxY
		return aabb
	end

	local function createShapeCache(worldData)
		return {
			worldData = worldData,
			needUpdateTransform = true,
			transformedVertices = {},
			transformedAABB = { 0, 0, 0, 0 },
			worldX = 0,
			worldY = 0,
			worldRotation = 0,
			spatialHashMapElementID = nil,
			treeElementID = nil,
			broadphasePlacement = 0,
			spatialHashDirty = false,
			dirtyQueued = false,
			broadphaseOrder = false,
			broadphaseStaticHits = {},
			contactList = {},
		}
	end

	local function createBody(bodyID, bodyType, worldData)
		local bodyData = {
			[1] = bodyID,
			[2] = bodyType,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = 0,
			[7] = 0,
			[8] = 0,
			[9] = false,
		}
		local bodyCache = {
			worldData = worldData,
			needUpdateMass = true,
			mass = 0,
			invMass = 0,
			needUpdateAngularMass = true,
			angularMass = 0,
			invAngularMass = 0,
			linearDrag = 0,
			angularDrag = 0,
			awake = true,
			sleepTime = 0,
			islandParent = bodyID,
			islandRank = 1,
			islandAwake = true,
			islandCanSleep = true,
			islandMinSleep = 0,
			sleepBlocked = false,
			boundaryMinX = false,
			boundaryMaxX = false,
			boundaryMinY = false,
			boundaryMaxY = false,
			positionCorrectionMagnitude = 0,
			colliderIDs = {},
			triggerIDs = {},
			jointIDs = {},
			forceX = 0,
			forceY = 0,
			torque = 0,
			broadphaseActive = false,
			spatialHashDirty = false,
		}
		return bodyData, bodyCache
	end

	local function createCollider(colliderID, materialID, worldData)
		local colliderData = {
			[1] = colliderID,
			[2] = 0,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = materialID,
			[7] = TLP2D_Shape_Type_None,
			[8] = 0,
			[9] = 4294967295,
			[10] = true,
		}
		return colliderData, createShapeCache(worldData)
	end

	local function createTrigger(triggerID, worldData)
		local triggerData = {
			[1] = triggerID,
			[2] = 0,
			[3] = 0,
			[4] = 0,
			[5] = 0,
			[6] = TLP2D_Shape_Type_None,
			[7] = 0,
			[8] = 4294967295,
			[9] = true,
		}
		return triggerData, createShapeCache(worldData)
	end

	local function markShapeCacheDirty(cache, worldData, colliderID)
		cache.needUpdateTransform = true
		cache.spatialHashDirty = true
		if colliderID and worldData and not cache.dirtyQueued then
			cache.dirtyQueued = true
			local list = worldData.dirtyColliderIDs
			if not list then
				list = {}
				worldData.dirtyColliderIDs = list
			end
			list[#list + 1] = colliderID
		end
	end

	local function markBodyChildrenDirty(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return
		end
		local colliderIDs = bodyCache.colliderIDs
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local cache = colliderCaches[colliderID]
			if cache then
				markShapeCacheDirty(cache, worldData, colliderID)
			end
		end
		local triggerIDs = bodyCache.triggerIDs
		local triggerCaches = worldData.triggerCaches
		for i = 1, #triggerIDs do
			local cache = triggerCaches[triggerIDs[i]]
			if cache then
				markShapeCacheDirty(cache)
			end
		end
	end

	local function colliderEnsureTransform(colliderData, colliderCache, bodyOverride)
		if not colliderCache.needUpdateTransform then
			return colliderCache.transformedAABB
		end
		colliderCache.needUpdateTransform = false
		local worldData = colliderCache.worldData
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		local bodyData = bodyOverride or (worldData and bodyID ~= 0 and worldData.bodiesData[bodyID] or nil)
		if not bodyData then
			return clearShapeCache(colliderCache)
		end
		local bodyRot = bodyData[BODY_DATA_ROTATION]
		return transformShapeCache(
			colliderCache,
			colliderData[COLLIDER_DATA_SHAPE],
			colliderData[COLLIDER_DATA_SHAPE_DATA],
			bodyData[BODY_DATA_POSITION_X],
			bodyData[BODY_DATA_POSITION_Y],
			math_cos(bodyRot),
			math_sin(bodyRot),
			colliderData[COLLIDER_DATA_LOCAL_X],
			colliderData[COLLIDER_DATA_LOCAL_Y],
			colliderData[COLLIDER_DATA_LOCAL_ROTATION],
			bodyRot
		)
	end

	local function triggerEnsureTransform(triggerData, triggerCache)
		if not triggerCache.needUpdateTransform then
			return triggerCache.transformedAABB
		end
		triggerCache.needUpdateTransform = false
		local worldData = triggerCache.worldData
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		local bodyData = worldData and bodyID ~= 0 and worldData.bodiesData[bodyID] or nil
		if not bodyData then
			return clearShapeCache(triggerCache)
		end
		local bodyRot = bodyData[BODY_DATA_ROTATION]
		return transformShapeCache(
			triggerCache,
			triggerData[TRIGGER_DATA_SHAPE],
			triggerData[TRIGGER_DATA_SHAPE_DATA],
			bodyData[BODY_DATA_POSITION_X],
			bodyData[BODY_DATA_POSITION_Y],
			math_cos(bodyRot),
			math_sin(bodyRot),
			triggerData[TRIGGER_DATA_LOCAL_X],
			triggerData[TRIGGER_DATA_LOCAL_Y],
			triggerData[TRIGGER_DATA_LOCAL_ROTATION],
			bodyRot
		)
	end

	local function colliderIsAttachedShaped(colliderData, colliderCache)
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		if bodyID == 0 then
			return false
		end
		local worldData = colliderCache.worldData
		if not worldData or not worldData.bodiesData[bodyID] then
			return false
		end
		return shapeIsValid(colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA])
	end

	local function triggerIsAttachedShaped(triggerData, triggerCache)
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		if bodyID == 0 then
			return false
		end
		local worldData = triggerCache.worldData
		if not worldData or not worldData.bodiesData[bodyID] then
			return false
		end
		return shapeIsValid(triggerData[TRIGGER_DATA_SHAPE], triggerData[TRIGGER_DATA_SHAPE_DATA])
	end

	local function bodyHasShapedCollider(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return false
		end
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and colliderIsAttachedShaped(colliderData, colliderCache) then
				return true
			end
		end
		return false
	end

	local function bodyUnionAABB(bodyCache)
		local worldData = bodyCache.worldData
		if not worldData then
			return 0, 0, 0, 0
		end
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		local minX, minY = math_huge, math_huge
		local maxX, maxY = -math_huge, -math_huge
		local found = false
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache and colliderIsAttachedShaped(colliderData, colliderCache) then
				local aabb = colliderEnsureTransform(colliderData, colliderCache)
				if aabb[1] < minX then
					minX = aabb[1]
				end
				if aabb[2] < minY then
					minY = aabb[2]
				end
				if aabb[3] > maxX then
					maxX = aabb[3]
				end
				if aabb[4] > maxY then
					maxY = aabb[4]
				end
				found = true
			end
		end
		if not found then
			return 0, 0, 0, 0
		end
		return minX, minY, maxX, maxY
	end

	local function bodyComputeMassProperties(bodyData, bodyCache)
		bodyCache.mass, bodyCache.invMass = 0, 0
		bodyCache.angularMass, bodyCache.invAngularMass = 0, 0
		bodyCache.linearDrag, bodyCache.angularDrag = 0, 0
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			bodyCache.needUpdateMass = false
			bodyCache.needUpdateAngularMass = false
			return
		end
		local worldData = bodyCache.worldData
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		local totalMass, totalInertia = 0, 0
		local linearDragSum, angularDragSum, totalArea = 0, 0, 0
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if colliderData and colliderCache then
				local shape = colliderData[COLLIDER_DATA_SHAPE]
				local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
				if shape ~= TLP2D_Shape_Type_None and shapeIsValid(shape, shapeData) then
					local material = materials[colliderData[COLLIDER_DATA_MATERIAL]]
					if not material then
						error(
							string_format(
								"dynamic body %s collider %s has no material; assign one with World.setColliderMaterial before using its mass",
								tostring(bodyData[BODY_DATA_ID]),
								tostring(colliderData[COLLIDER_DATA_ID])
							),
							0
						)
					end
					local density = material.density
					local localX = colliderData[COLLIDER_DATA_LOCAL_X]
					local localY = colliderData[COLLIDER_DATA_LOCAL_Y]
					local area, mass, inertia
					local shapeType = TLP2D.Shape.Type
					if shape == shapeType.Point then
						area = 1
						mass = density
						inertia = mass * (localX * localX + localY * localY)
					elseif shape == shapeType.Line then
						local dx, dy = shapeData[3] - shapeData[1], shapeData[4] - shapeData[2]
						local length = math_sqrt(dx * dx + dy * dy)
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local midX, midY = (shapeData[1] + shapeData[3]) * 0.5, (shapeData[2] + shapeData[4]) * 0.5
						local cx = localX + midX * cosL - midY * sinL
						local cy = localY + midX * sinL + midY * cosL
						area = length
						mass = density * length
						inertia = mass * (length * length / 12 + cx * cx + cy * cy)
					elseif shape == TLP2D_Shape_Type_Circle then
						local radius = shapeData
						area = math_pi * radius * radius
						mass = density * area
						inertia = 0.5 * mass * radius * radius + mass * (localX * localX + localY * localY)
					elseif shape == TLP2D_Shape_Type_Rectangle then
						local width, height = shapeData[1], shapeData[2]
						area = width * height
						mass = density * area
						inertia = mass * (width * width + height * height) / 12
							+ mass * (localX * localX + localY * localY)
					elseif shape == shapeType.Grid then
						local width, height = shapeData.width, shapeData.height
						local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
						local cellW, cellH = width / cols, height / rows
						local cellArea = cellW * cellH
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local halfW, halfH = width * 0.5, height * 0.5
						local solidMass, solidInertia, solidCount = 0, 0, 0
						local cellMass = density * cellArea
						local cellInertia = cellMass * (cellW * cellW + cellH * cellH) / 12
						for row = 0, rows - 1 do
							local cy0 = halfH - (row + 0.5) * cellH
							for col = 0, cols - 1 do
								if cells[row * cols + col + 1] then
									local cx0 = -halfW + (col + 0.5) * cellW
									local cx = localX + cx0 * cosL - cy0 * sinL
									local cy = localY + cx0 * sinL + cy0 * cosL
									solidMass = solidMass + cellMass
									solidInertia = solidInertia + cellInertia + cellMass * (cx * cx + cy * cy)
									solidCount = solidCount + 1
								end
							end
						end
						area = solidCount * cellArea
						mass = solidMass
						inertia = solidInertia
					else
						local count = #shapeData
						local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
						local cosL, sinL = math_cos(localRot), math_sin(localRot)
						local xs, ys = {}, {}
						for v = 1, count do
							local vertex = shapeData[v]
							local vx, vy = vertex[1], vertex[2]
							xs[v] = localX + vx * cosL - vy * sinL
							ys[v] = localY + vx * sinL + vy * cosL
						end
						local area2, inertiaSum = 0, 0
						for v = 1, count do
							local nextV = v == count and 1 or v + 1
							local xi, yi = xs[v], ys[v]
							local xj, yj = xs[nextV], ys[nextV]
							local cross = xi * yj - xj * yi
							area2 = area2 + cross
							inertiaSum = inertiaSum
								+ cross * (xi * xi + xi * xj + xj * xj + yi * yi + yi * yj + yj * yj)
						end
						area = math_abs(area2) * 0.5
						mass = density * area
						inertia = density * math_abs(inertiaSum) / 12
					end
					totalMass = totalMass + mass
					totalInertia = totalInertia + inertia
					totalArea = totalArea + area
					linearDragSum = linearDragSum + area * material.linearDrag
					angularDragSum = angularDragSum + area * material.angularDrag
				end
			end
		end
		if totalArea > 0 then
			bodyCache.linearDrag = linearDragSum / totalArea
			bodyCache.angularDrag = angularDragSum / totalArea
		end
		if totalMass > 0 then
			bodyCache.mass = totalMass
			bodyCache.invMass = 1 / totalMass
			bodyCache.angularMass = totalInertia
			if totalInertia > 0 then
				bodyCache.invAngularMass = 1 / totalInertia
			end
		end
		-- Clear the dirty flags only after a complete, error-free refresh so a
		-- missing material never leaves an uninitialised cache marked clean.
		bodyCache.needUpdateMass = false
		bodyCache.needUpdateAngularMass = false
		bodyCache.massRevision = physicsInternal.materialsRevision
	end

	local function bodyGetMass(bodyData, bodyCache)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return 0, 0
		end
		if
			bodyCache.needUpdateMass
			or bodyCache.needUpdateAngularMass
			or bodyCache.massRevision ~= physicsInternal.materialsRevision
		then
			bodyComputeMassProperties(bodyData, bodyCache)
		end
		return bodyCache.mass, bodyCache.invMass
	end

	local function bodyGetAngularMass(bodyData, bodyCache)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return 0, 0
		end
		if
			bodyCache.needUpdateMass
			or bodyCache.needUpdateAngularMass
			or bodyCache.massRevision ~= physicsInternal.materialsRevision
		then
			bodyComputeMassProperties(bodyData, bodyCache)
		end
		return bodyCache.angularMass, bodyCache.invAngularMass
	end

	local function bodyUpdate(bodyData, bodyCache, deltaTime)
		local bodyType = bodyData[BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Static then
			return
		end
		if bodyType == TLP2D_Body_Type_Dynamic then
			if
				bodyCache.needUpdateMass
				or bodyCache.needUpdateAngularMass
				or bodyCache.massRevision ~= physicsInternal.materialsRevision
			then
				bodyComputeMassProperties(bodyData, bodyCache)
			end
			local linearDrag = bodyCache.linearDrag
			if linearDrag ~= 0 then
				local factor = math_exp(-linearDrag * deltaTime)
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] * factor
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] * factor
			end
			local angularDrag = bodyCache.angularDrag
			if angularDrag ~= 0 then
				bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY]
					* math_exp(-angularDrag * deltaTime)
			end
		end
		local velocityX = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local velocityY = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		local moved = false
		if velocityX ~= 0 or velocityY ~= 0 then
			bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + velocityX * deltaTime
			bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + velocityY * deltaTime
			moved = true
		end
		if angularVelocity ~= 0 then
			bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + angularVelocity * deltaTime
			moved = true
		end
		if moved then
			markBodyChildrenDirty(bodyCache)
		end
	end

	local function bodyApplyForces(bodyData, bodyCache, deltaTime)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local forceX, forceY, torque = bodyCache.forceX, bodyCache.forceY, bodyCache.torque
		if forceX ~= 0 or forceY ~= 0 or torque ~= 0 then
			local _, invMass = bodyGetMass(bodyData, bodyCache)
			local _, invAngularMass = bodyGetAngularMass(bodyData, bodyCache)
			if invMass ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
					+ forceX * invMass * deltaTime
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
					+ forceY * invMass * deltaTime
			end
			if invAngularMass ~= 0 and torque ~= 0 then
				bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY]
					+ torque * invAngularMass * deltaTime
			end
		end
	end

	local function contactMaterial(colliderData)
		local material = materials[colliderData[COLLIDER_DATA_MATERIAL]]
		if not material then
			error(
				string_format(
					"cannot simulate: collider %s has no registered material",
					tostring(colliderData[COLLIDER_DATA_ID])
				),
				0
			)
		end
		return material
	end

	local function contactGetCombinedFrictions(contact)
		local material1 = contactMaterial(contact.colliderData1)
		local material2 = contactMaterial(contact.colliderData2)
		local combine = material1.frictionCombine
		if material2.frictionCombine > combine then
			combine = material2.frictionCombine
		end
		if combine == TLP2D_Material_FrictionCombine_Average then
			return (material1.staticFriction + material2.staticFriction) * 0.5,
				(material1.dynamicFriction + material2.dynamicFriction) * 0.5
		elseif combine == TLP2D_Material_FrictionCombine_Minimum then
			return math_min(material1.staticFriction, material2.staticFriction),
				math_min(material1.dynamicFriction, material2.dynamicFriction)
		elseif combine == TLP2D_Material_FrictionCombine_Maximum then
			return math_max(material1.staticFriction, material2.staticFriction),
				math_max(material1.dynamicFriction, material2.dynamicFriction)
		elseif combine == TLP2D_Material_FrictionCombine_Multiply then
			return material1.staticFriction * material2.staticFriction,
				material1.dynamicFriction * material2.dynamicFriction
		end
		return 0, 0
	end

	local function contactGetCombinedRestitution(contact)
		local material1 = contactMaterial(contact.colliderData1)
		local material2 = contactMaterial(contact.colliderData2)
		return math_max(material1.restitution, material2.restitution)
	end

	--- Prepare every active contact for one physics step: combined material
	--- properties, inverse masses, constraint effective masses, anchor points and
	--- the restitution target velocity. Velocity bias is computed once per contact
	--- point from the pre-solve relative velocity, and restitution is applied only
	--- when a contact is new or re-activated after separation.
	local function prepareContacts(worldData)
		local contacts = worldData.activeContactRecords or worldData.contacts
		local solveContacts = worldData.solveContactRecords
		if not solveContacts then
			solveContacts = {}
			worldData.solveContactRecords = solveContacts
		end
		local writeCount = 0
		local stepIndex = worldData.stepIndex
		local restitutionThreshold = worldData.restitutionThreshold
		for c = 1, #contacts do
			local contact = contacts[c]
			if contact.active then
				local bodyData1 = contact.bodyData1
				local bodyData2 = contact.bodyData2
				local cache1 = contact.cache1
				local cache2 = contact.cache2
				local solve = (bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1.awake)
					or (bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2.awake)
				contact.solve = solve
				if solve then
					writeCount = writeCount + 1
					solveContacts[writeCount] = contact
					local isNewContact = contact.lastSolvedStep ~= stepIndex - 1
					if isNewContact then
						for i = 1, contact.pointCount do
							local point = contact.points[i]
							point.normalImpulse = 0
							point.tangentImpulse = 0
						end
					end
					local _, invMass1 = bodyGetMass(bodyData1, cache1)
					local _, invMass2 = bodyGetMass(bodyData2, cache2)
					local _, invAngularMass1 = bodyGetAngularMass(bodyData1, cache1)
					local _, invAngularMass2 = bodyGetAngularMass(bodyData2, cache2)
					contact.invMass1 = invMass1
					contact.invMass2 = invMass2
					contact.invAngularMass1 = invAngularMass1
					contact.invAngularMass2 = invAngularMass2
					local staticFriction, dynamicFriction = contactGetCombinedFrictions(contact)
					contact.staticFriction = staticFriction
					contact.dynamicFriction = dynamicFriction
					local restitution = contactGetCombinedRestitution(contact)
					contact.restitution = restitution
					local normalX, normalY = contact.normalX, contact.normalY
					local tangentX, tangentY = -normalY, normalX
					contact.tangentX, contact.tangentY = tangentX, tangentY
					local pos1X, pos1Y = bodyData1[BODY_DATA_POSITION_X], bodyData1[BODY_DATA_POSITION_Y]
					local pos2X, pos2Y = bodyData2[BODY_DATA_POSITION_X], bodyData2[BODY_DATA_POSITION_Y]
					local rot1 = bodyData1[BODY_DATA_ROTATION]
					local rot2 = bodyData2[BODY_DATA_ROTATION]
					local cos1, sin1 = 1, 0
					local cos2, sin2 = 1, 0
					if not contact.isCircle1 then
						cos1, sin1 = math_cos(rot1), math_sin(rot1)
					end
					if not contact.isCircle2 then
						cos2, sin2 = math_cos(rot2), math_sin(rot2)
					end
					local lv1X, lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_X], bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
					local lv2X, lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_X], bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
					local av1, av2 = bodyData1[BODY_DATA_ANGULAR_VELOCITY], bodyData2[BODY_DATA_ANGULAR_VELOCITY]
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local rx1 = point.x - pos1X
						local ry1 = point.y - pos1Y
						local rx2 = point.x - pos2X
						local ry2 = point.y - pos2Y
						point.rx1, point.ry1, point.rx2, point.ry2 = rx1, ry1, rx2, ry2
						local rn1 = rx1 * normalY - ry1 * normalX
						local rn2 = rx2 * normalY - ry2 * normalX
						local normalDenominator = invMass1
							+ invMass2
							+ rn1 * rn1 * invAngularMass1
							+ rn2 * rn2 * invAngularMass2
						if normalDenominator > 0 then
							point.normalMass = 1 / normalDenominator
						else
							point.normalMass = 0
						end
						local rt1 = rx1 * tangentY - ry1 * tangentX
						local rt2 = rx2 * tangentY - ry2 * tangentX
						local tangentDenominator = invMass1
							+ invMass2
							+ rt1 * rt1 * invAngularMass1
							+ rt2 * rt2 * invAngularMass2
						if tangentDenominator > 0 then
							point.tangentMass = 1 / tangentDenominator
						else
							point.tangentMass = 0
						end
						local rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
						local rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
						local normalVelocity = rvX * normalX + rvY * normalY
						if isNewContact and -normalVelocity > restitutionThreshold then
							point.velocityBias = -restitution * normalVelocity
						else
							point.velocityBias = 0
						end
						if contact.isCircle1 then
							point.anchor1X, point.anchor1Y = rx1, ry1
						else
							point.anchor1X = rx1 * cos1 + ry1 * sin1
							point.anchor1Y = -rx1 * sin1 + ry1 * cos1
						end
						if contact.isCircle2 then
							point.anchor2X, point.anchor2Y = rx2, ry2
						else
							point.anchor2X = rx2 * cos2 + ry2 * sin2
							point.anchor2Y = -rx2 * sin2 + ry2 * cos2
						end
					end
					contact.lastSolvedStep = stepIndex
				end
			end
		end
		for i = #solveContacts, writeCount + 1, -1 do
			solveContacts[i] = nil
		end
	end

	local function warmStartContacts(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		for c = 1, #contacts do
			local contact = contacts[c]
			if contact.solve then
				local bodyData1 = contact.bodyData1
				local bodyData2 = contact.bodyData2
				local invMass1, invMass2 = contact.invMass1, contact.invMass2
				local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
				local normalX, normalY = contact.normalX, contact.normalY
				local tangentX, tangentY = contact.tangentX, contact.tangentY
				for i = 1, contact.pointCount do
					local point = contact.points[i]
					local normalImpulse, tangentImpulse = point.normalImpulse, point.tangentImpulse
					if normalImpulse ~= 0 or tangentImpulse ~= 0 then
						local impulseX = normalX * normalImpulse + tangentX * tangentImpulse
						local impulseY = normalY * normalImpulse + tangentY * tangentImpulse
						if invMass1 ~= 0 then
							bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
								- impulseX * invMass1
							bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
								- impulseY * invMass1
						end
						if invAngularMass1 ~= 0 then
							bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
								- (point.rx1 * impulseY - point.ry1 * impulseX) * invAngularMass1
						end
						if invMass2 ~= 0 then
							bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
								+ impulseX * invMass2
							bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
								+ impulseY * invMass2
						end
						if invAngularMass2 ~= 0 then
							bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
								+ (point.rx2 * impulseY - point.ry2 * impulseX) * invAngularMass2
						end
					end
				end
			end
		end
	end

	local function solveVelocityIterations(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		local solverIterations = worldData.iterations
		local boundaryBodyIDs = worldData.boundaryBodyIDs
		local boundaryBodyCount = boundaryBodyIDs and #boundaryBodyIDs or 0
		local solveJointCount = worldData.solveJointCount or 0
		if #contacts == 0 and boundaryBodyCount == 0 and solveJointCount == 0 then
			return
		end
		for _ = 1, solverIterations do
			for c = 1, #contacts do
				local contact = contacts[c]
				if contact.solve then
					local bodyData1 = contact.bodyData1
					local bodyData2 = contact.bodyData2
					local invMass1, invMass2 = contact.invMass1, contact.invMass2
					local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
					local normalX, normalY = contact.normalX, contact.normalY
					local tangentX, tangentY = contact.tangentX, contact.tangentY
					local staticFriction, dynamicFriction = contact.staticFriction, contact.dynamicFriction
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local pointNormalMass = point.normalMass
						if pointNormalMass > 0 then
							local rx1, ry1 = point.rx1, point.ry1
							local rx2, ry2 = point.rx2, point.ry2
							local lv1X = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
							local lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
							local lv2X = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
							local lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
							local av1 = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
							local av2 = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
							local rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
							local rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
							local normalVelocity = rvX * normalX + rvY * normalY
							local lambda = -(normalVelocity - point.velocityBias) * pointNormalMass
							local newImpulse = point.normalImpulse + lambda
							if newImpulse < 0 then
								newImpulse = 0
							end
							lambda = newImpulse - point.normalImpulse
							if lambda ~= 0 then
								point.normalImpulse = newImpulse
								local impulseX = normalX * lambda
								local impulseY = normalY * lambda
								if invMass1 ~= 0 then
									bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
										- impulseX * invMass1
									bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
										- impulseY * invMass1
								end
								if invAngularMass1 ~= 0 then
									bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
										- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
								end
								if invMass2 ~= 0 then
									bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
										+ impulseX * invMass2
									bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
										+ impulseY * invMass2
								end
								if invAngularMass2 ~= 0 then
									bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
										+ (rx2 * impulseY - ry2 * impulseX) * invAngularMass2
								end
							end
							-- A zero normal impulse also clamps friction to zero. Undo any
							-- tangent impulse already applied by warm starting or an earlier iteration.
							if point.tangentMass > 0 and (point.normalImpulse > 0 or point.tangentImpulse ~= 0) then
								lv1X = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
								lv1Y = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
								lv2X = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
								lv2Y = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
								av1 = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
								av2 = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
								rvX = (lv2X - ry2 * av2) - (lv1X - ry1 * av1)
								rvY = (lv2Y + rx2 * av2) - (lv1Y + rx1 * av1)
								local tangentVelocity = rvX * tangentX + rvY * tangentY
								local tangentLambda = -tangentVelocity * point.tangentMass
								local oldTangentImpulse = point.tangentImpulse
								local newTangentImpulse = oldTangentImpulse + tangentLambda
								local maxStatic = staticFriction * point.normalImpulse
								if newTangentImpulse > maxStatic or newTangentImpulse < -maxStatic then
									local maxDynamic = dynamicFriction * point.normalImpulse
									if maxDynamic > maxStatic then
										maxDynamic = maxStatic
									end
									if newTangentImpulse > maxDynamic then
										newTangentImpulse = maxDynamic
									elseif newTangentImpulse < -maxDynamic then
										newTangentImpulse = -maxDynamic
									end
								end
								tangentLambda = newTangentImpulse - oldTangentImpulse
								if tangentLambda ~= 0 then
									point.tangentImpulse = newTangentImpulse
									local impulseX = tangentX * tangentLambda
									local impulseY = tangentY * tangentLambda
									if invMass1 ~= 0 then
										bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X]
											- impulseX * invMass1
										bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y]
											- impulseY * invMass1
									end
									if invAngularMass1 ~= 0 then
										bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
											- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
									end
									if invMass2 ~= 0 then
										bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X]
											+ impulseX * invMass2
										bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y]
											+ impulseY * invMass2
									end
									if invAngularMass2 ~= 0 then
										bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
											+ (rx2 * impulseY - ry2 * impulseX) * invAngularMass2
									end
								end
							end
						end
					end
				end
			end
			if solveJointCount > 0 and physicsInternal.jointsSolveVelocity then
				physicsInternal.jointsSolveVelocity(worldData)
			end
			for b = 1, boundaryBodyCount do
				local bodyID = boundaryBodyIDs[b]
				local cache = worldData.bodyCaches[bodyID]
				if cache and (cache.boundaryMinX or cache.boundaryMaxX or cache.boundaryMinY or cache.boundaryMaxY) then
					local bodyData = worldData.bodiesData[bodyID]
					if cache.boundaryMinX and cache.boundaryMaxX then
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
					elseif cache.boundaryMinX then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_X] < 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
						end
					elseif cache.boundaryMaxX then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_X] > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
						end
					end
					if cache.boundaryMinY and cache.boundaryMaxY then
						bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
					elseif cache.boundaryMinY then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_Y] < 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
						end
					elseif cache.boundaryMaxY then
						if bodyData[BODY_DATA_LINEAR_VELOCITY_Y] > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
						end
					end
				end
			end
		end
	end

	local function solvePositionIterations(worldData)
		local contacts = worldData.solveContactRecords or worldData.contacts
		local positionIterations = worldData.positionIterations
		local correction = worldData.positionCorrection
		local slop = worldData.penetrationSlop
		local solveJointCount = worldData.solveJointCount or 0
		if #contacts == 0 and solveJointCount == 0 then
			return
		end
		for _ = 1, positionIterations do
			for c = 1, #contacts do
				local contact = contacts[c]
				if contact.solve then
					local bodyData1 = contact.bodyData1
					local bodyData2 = contact.bodyData2
					local cache1, cache2 = contact.cache1, contact.cache2
					local invMass1, invMass2 = contact.invMass1, contact.invMass2
					local invAngularMass1, invAngularMass2 = contact.invAngularMass1, contact.invAngularMass2
					local normalX, normalY = contact.normalX, contact.normalY
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						local pos1X = bodyData1[BODY_DATA_POSITION_X]
						local pos1Y = bodyData1[BODY_DATA_POSITION_Y]
						local pos2X = bodyData2[BODY_DATA_POSITION_X]
						local pos2Y = bodyData2[BODY_DATA_POSITION_Y]
						local rot1 = bodyData1[BODY_DATA_ROTATION]
						local rot2 = bodyData2[BODY_DATA_ROTATION]
						local p1X, p1Y, p2X, p2Y
						if contact.isCircle1 then
							p1X = pos1X + point.anchor1X
							p1Y = pos1Y + point.anchor1Y
						else
							local cos1, sin1 = math_cos(rot1), math_sin(rot1)
							p1X = pos1X + point.anchor1X * cos1 - point.anchor1Y * sin1
							p1Y = pos1Y + point.anchor1X * sin1 + point.anchor1Y * cos1
						end
						if contact.isCircle2 then
							p2X = pos2X + point.anchor2X
							p2Y = pos2Y + point.anchor2Y
						else
							local cos2, sin2 = math_cos(rot2), math_sin(rot2)
							p2X = pos2X + point.anchor2X * cos2 - point.anchor2Y * sin2
							p2Y = pos2Y + point.anchor2X * sin2 + point.anchor2Y * cos2
						end
						local depth = point.depth - ((p2X - p1X) * normalX + (p2Y - p1Y) * normalY)
						if depth > slop then
							local r1X, r1Y = p1X - pos1X, p1Y - pos1Y
							local r2X, r2Y = p2X - pos2X, p2Y - pos2Y
							local rn1 = r1X * normalY - r1Y * normalX
							local rn2 = r2X * normalY - r2Y * normalX
							local denominator = invMass1
								+ invMass2
								+ rn1 * rn1 * invAngularMass1
								+ rn2 * rn2 * invAngularMass2
							if denominator > 0 then
								local lambda = (depth - slop) * correction / denominator
								local move1X, move1Y = normalX * lambda * invMass1, normalY * lambda * invMass1
								local move2X, move2Y = normalX * lambda * invMass2, normalY * lambda * invMass2
								local moveRot1 = rn1 * lambda * invAngularMass1
								local moveRot2 = rn2 * lambda * invAngularMass2
								if invMass1 ~= 0 then
									bodyData1[BODY_DATA_POSITION_X] = pos1X - move1X
									bodyData1[BODY_DATA_POSITION_Y] = pos1Y - move1Y
									cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude
										+ math_abs(move1X)
										+ math_abs(move1Y)
								end
								if invAngularMass1 ~= 0 then
									bodyData1[BODY_DATA_ROTATION] = rot1 - moveRot1
									cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude
										+ math_abs(moveRot1)
								end
								if invMass2 ~= 0 then
									bodyData2[BODY_DATA_POSITION_X] = pos2X + move2X
									bodyData2[BODY_DATA_POSITION_Y] = pos2Y + move2Y
									cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude
										+ math_abs(move2X)
										+ math_abs(move2Y)
								end
								if invAngularMass2 ~= 0 then
									bodyData2[BODY_DATA_ROTATION] = rot2 + moveRot2
									cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude
										+ math_abs(moveRot2)
								end
								if invMass1 ~= 0 or invAngularMass1 ~= 0 then
									markBodyChildrenDirty(cache1)
								end
								if invMass2 ~= 0 or invAngularMass2 ~= 0 then
									markBodyChildrenDirty(cache2)
								end
							end
						end
					end
				end
			end
			if solveJointCount > 0 and physicsInternal.jointsSolvePosition then
				physicsInternal.jointsSolvePosition(worldData)
			end
		end
	end

	physicsInternal.cloneShapeData = cloneShapeData
	physicsInternal.createBody = createBody
	physicsInternal.createCollider = createCollider
	physicsInternal.createTrigger = createTrigger
	physicsInternal.markBodyChildrenDirty = markBodyChildrenDirty
	physicsInternal.createShapeCache = createShapeCache
	physicsInternal.colliderEnsureTransform = colliderEnsureTransform
	physicsInternal.triggerEnsureTransform = triggerEnsureTransform
	physicsInternal.colliderIsAttachedShaped = colliderIsAttachedShaped
	physicsInternal.triggerIsAttachedShaped = triggerIsAttachedShaped
	physicsInternal.bodyHasShapedCollider = bodyHasShapedCollider
	physicsInternal.bodyUnionAABB = bodyUnionAABB
	physicsInternal.bodyGetMass = bodyGetMass
	physicsInternal.bodyGetAngularMass = bodyGetAngularMass
	physicsInternal.bodyUpdate = bodyUpdate
	physicsInternal.bodyApplyForces = bodyApplyForces
	physicsInternal.prepareContacts = prepareContacts
	physicsInternal.warmStartContacts = warmStartContacts
	physicsInternal.solveVelocityIterations = solveVelocityIterations
	physicsInternal.solvePositionIterations = solvePositionIterations
end

--#endregion
--#region Joints and constraints

--- Joint module: constraint type enum and solver data. Joints connect two
--- bodies, or one body to a fixed world anchor (bodyID 0).
---@class TLP2D.Joint
TLP2D.Joint = {}

--- Joint type identifiers accepted by World.createJoint.
---@enum TLP2D.JointType
TLP2D.Joint.Type = {
	Distance = 1,
	Revolute = 2,
	Weld = 3,
	Prismatic = 4,
}

local jointInternal = {}

do
	local JOINT_TYPE_DISTANCE = TLP2D.Joint.Type.Distance
	local JOINT_TYPE_REVOLUTE = TLP2D.Joint.Type.Revolute
	local JOINT_TYPE_WELD = TLP2D.Joint.Type.Weld
	local JOINT_TYPE_PRISMATIC = TLP2D.Joint.Type.Prismatic

	local function clamp(value, low, high)
		if value < low then
			return low
		end
		if value > high then
			return high
		end
		return value
	end

	local function resetJointImpulses(joint)
		joint.anchorX = 0
		joint.anchorY = 0
		joint.perpImpulse = 0
		joint.angleImpulse = 0
		joint.motorImpulse = 0
		joint.limitImpulse = 0
		joint.distanceImpulse = 0
	end

	local function jointWorldAnchor(bodyData, bodyID, localX, localY)
		if bodyID == 0 then
			return localX, localY
		end
		local rotation = bodyData[BODY_DATA_ROTATION]
		local c, s = math_cos(rotation), math_sin(rotation)
		return bodyData[BODY_DATA_POSITION_X] + localX * c - localY * s,
			bodyData[BODY_DATA_POSITION_Y] + localX * s + localY * c
	end

	local function jointInvMasses(worldData, bodyID1, bodyID2)
		local invMass1, invAngularMass1, invMass2, invAngularMass2 = 0, 0, 0, 0
		local bodyData1, bodyData2
		if bodyID1 ~= 0 then
			bodyData1 = worldData.bodiesData[bodyID1]
			local cache1 = worldData.bodyCaches[bodyID1]
			if bodyData1 and cache1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				local _, m = physicsInternal.bodyGetMass(bodyData1, cache1)
				local _, am = physicsInternal.bodyGetAngularMass(bodyData1, cache1)
				invMass1, invAngularMass1 = m, am
			end
		end
		if bodyID2 ~= 0 then
			bodyData2 = worldData.bodiesData[bodyID2]
			local cache2 = worldData.bodyCaches[bodyID2]
			if bodyData2 and cache2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				local _, m = physicsInternal.bodyGetMass(bodyData2, cache2)
				local _, am = physicsInternal.bodyGetAngularMass(bodyData2, cache2)
				invMass2, invAngularMass2 = m, am
			end
		end
		return invMass1, invAngularMass1, invMass2, invAngularMass2, bodyData1, bodyData2
	end

	local function jointApplyLinear(
		body1,
		body2,
		invMass1,
		invMass2,
		invAngular1,
		invAngular2,
		r1x,
		r1y,
		r2x,
		r2y,
		px,
		py
	)
		if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
			body1[BODY_DATA_LINEAR_VELOCITY_X] = body1[BODY_DATA_LINEAR_VELOCITY_X] - px * invMass1
			body1[BODY_DATA_LINEAR_VELOCITY_Y] = body1[BODY_DATA_LINEAR_VELOCITY_Y] - py * invMass1
			if invAngular1 ~= 0 then
				body1[BODY_DATA_ANGULAR_VELOCITY] = body1[BODY_DATA_ANGULAR_VELOCITY]
					- invAngular1 * (r1x * py - r1y * px)
			end
		end
		if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
			body2[BODY_DATA_LINEAR_VELOCITY_X] = body2[BODY_DATA_LINEAR_VELOCITY_X] + px * invMass2
			body2[BODY_DATA_LINEAR_VELOCITY_Y] = body2[BODY_DATA_LINEAR_VELOCITY_Y] + py * invMass2
			if invAngular2 ~= 0 then
				body2[BODY_DATA_ANGULAR_VELOCITY] = body2[BODY_DATA_ANGULAR_VELOCITY]
					+ invAngular2 * (r2x * py - r2y * px)
			end
		end
	end

	local function jointApplyAngular(body1, body2, invAngular1, invAngular2, torque)
		if body1 and invAngular1 ~= 0 then
			body1[BODY_DATA_ANGULAR_VELOCITY] = body1[BODY_DATA_ANGULAR_VELOCITY] - torque * invAngular1
		end
		if body2 and invAngular2 ~= 0 then
			body2[BODY_DATA_ANGULAR_VELOCITY] = body2[BODY_DATA_ANGULAR_VELOCITY] + torque * invAngular2
		end
	end

	local function jointPrepare(worldData)
		local stepIndex = worldData.stepIndex
		local jointsData = worldData.jointsData
		local bodyCaches = worldData.bodyCaches
		local activeJoints = worldData.activeJointRecords
		if not activeJoints then
			activeJoints = {}
			worldData.activeJointRecords = activeJoints
		end
		local seen = worldData.activeJointStamp
		if not seen then
			seen = {}
			worldData.activeJointStamp = seen
		end
		local activeCount = 0
		local function addJointID(jointID)
			if seen[jointID] ~= stepIndex then
				seen[jointID] = stepIndex
				local jointRecord = jointsData[jointID]
				if jointRecord then
					activeCount = activeCount + 1
					activeJoints[activeCount] = jointRecord
				end
			end
		end
		local awakeIDs = worldData.awakeDynamicBodyIDs or {}
		for i = 1, #awakeIDs do
			local cache = bodyCaches[awakeIDs[i]]
			local ids = cache and cache.jointIDs
			if ids then
				for k = 1, #ids do
					addJointID(ids[k])
				end
			end
		end
		local motorIDs = worldData.motorJointIDs or {}
		for k = 1, #motorIDs do
			addJointID(motorIDs[k])
		end
		for i = #activeJoints, activeCount + 1, -1 do
			activeJoints[i] = nil
		end
		local solveJointCount = 0
		for j = 1, activeCount do
			local joint = activeJoints[j]
			if joint then
				local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
				local invMass1, invAngular1, invMass2, invAngular2, bodyData1, bodyData2 =
					jointInvMasses(worldData, bodyID1, bodyID2)
				joint.data1, joint.data2 = bodyData1, bodyData2
				joint.invMass1, joint.invAngular1 = invMass1, invAngular1
				joint.invMass2, joint.invAngular2 = invMass2, invAngular2
				local dynamic1 = bodyData1 ~= nil and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local dynamic2 = bodyData2 ~= nil and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local awake1 = dynamic1 and bodyCaches[bodyID1].awake == true
				local awake2 = dynamic2 and bodyCaches[bodyID2].awake == true
				local solve = (dynamic1 and awake1) or (dynamic2 and awake2)
				joint.solve = solve == true
				if not joint.solve then
					joint.lastSolvedStep = -1
				end
				if joint.solve then
					solveJointCount = solveJointCount + 1
					if joint.lastSolvedStep ~= stepIndex - 1 then
						resetJointImpulses(joint)
					end
					local anchor1X, anchor1Y =
						jointWorldAnchor(bodyData1, bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local anchor2X, anchor2Y =
						jointWorldAnchor(bodyData2, bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local r1x, r1y, r2x, r2y = 0, 0, 0, 0
					if bodyData1 then
						r1x = anchor1X - bodyData1[BODY_DATA_POSITION_X]
						r1y = anchor1Y - bodyData1[BODY_DATA_POSITION_Y]
					end
					if bodyData2 then
						r2x = anchor2X - bodyData2[BODY_DATA_POSITION_X]
						r2y = anchor2Y - bodyData2[BODY_DATA_POSITION_Y]
					end
					joint.anchor1X, joint.anchor1Y = anchor1X, anchor1Y
					joint.anchor2X, joint.anchor2Y = anchor2X, anchor2Y
					joint.r1x, joint.r1y, joint.r2x, joint.r2y = r1x, r1y, r2x, r2y
					local angularMass = invAngular1 + invAngular2
					joint.angularMass = angularMass > 1e-18 and 1 / angularMass or 0
					local jointType = joint.type
					if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
						local k11 = invMass1 + invMass2 + invAngular1 * r1y * r1y + invAngular2 * r2y * r2y
						local k12 = -invAngular1 * r1x * r1y - invAngular2 * r2x * r2y
						local k22 = invMass1 + invMass2 + invAngular1 * r1x * r1x + invAngular2 * r2x * r2x
						local det = k11 * k22 - k12 * k12
						joint.anchorK11, joint.anchorK12, joint.anchorK22 = k11, k12, k22
						joint.anchorInvDet = det > 1e-18 and 1 / det or 0
						if jointType == JOINT_TYPE_REVOLUTE then
							local rot1 = bodyData1 and bodyData1[BODY_DATA_ROTATION] or 0
							local rot2 = bodyData2 and bodyData2[BODY_DATA_ROTATION] or 0
							joint.angle = rot2 - rot1 - joint.referenceAngle
							if joint.limitEnabled then
								if joint.lowerAngle == joint.upperAngle then
									joint.limitMode = 1
								elseif joint.angle <= joint.lowerAngle then
									joint.limitMode = 2
								elseif joint.angle >= joint.upperAngle then
									joint.limitMode = 3
								else
									joint.limitMode = 0
								end
							else
								joint.limitMode = 0
							end
							if joint.limitMode == 0 then
								joint.limitImpulse = 0
							end
						end
					elseif jointType == JOINT_TYPE_DISTANCE then
						local dx, dy = anchor2X - anchor1X, anchor2Y - anchor1Y
						local length = math_sqrt(dx * dx + dy * dy)
						local nx, ny = joint.distanceAxisX, joint.distanceAxisY
						if length > 1e-9 then
							nx, ny = dx / length, dy / length
						else
							nx, ny = 1, 0
						end
						joint.distanceAxisX, joint.distanceAxisY = nx, ny
						joint.length = length
						local c1 = r1x * ny - r1y * nx
						local c2 = r2x * ny - r2y * nx
						local k = invMass1 + invMass2 + invAngular1 * c1 * c1 + invAngular2 * c2 * c2
						joint.distanceMass = k > 1e-18 and 1 / k or 0
						if joint.minLength == joint.maxLength then
							joint.distanceMode = 1
						elseif length >= joint.maxLength - 1e-4 then
							joint.distanceMode = 2
						elseif length <= joint.minLength + 1e-4 then
							joint.distanceMode = 3
						else
							joint.distanceMode = 0
						end
						if joint.distanceMode == 0 then
							joint.distanceImpulse = 0
						end
						joint.limitImpulse, joint.motorImpulse, joint.angleImpulse = 0, 0, 0
						joint.perpImpulse = 0
					elseif jointType == JOINT_TYPE_PRISMATIC then
						local axisX, axisY = joint.localAxisX, joint.localAxisY
						if bodyData1 then
							local rotation = bodyData1[BODY_DATA_ROTATION]
							local c, s = math_cos(rotation), math_sin(rotation)
							axisX, axisY = axisX * c - axisY * s, axisX * s + axisY * c
						end
						joint.axisX, joint.axisY = axisX, axisY
						local perpX, perpY = -axisY, axisX
						local s1 = r1x * perpY - r1y * perpX
						local s2 = r2x * perpY - r2y * perpX
						local kPerp = invMass1 + invMass2 + invAngular1 * s1 * s1 + invAngular2 * s2 * s2
						joint.perpMass = kPerp > 1e-18 and 1 / kPerp or 0
						local a1 = r1x * axisY - r1y * axisX
						local a2 = r2x * axisY - r2y * axisX
						local kAxis = invMass1 + invMass2 + invAngular1 * a1 * a1 + invAngular2 * a2 * a2
						joint.axisMass = kAxis > 1e-18 and 1 / kAxis or 0
						joint.translation = (anchor2X - anchor1X) * axisX
							+ (anchor2Y - anchor1Y) * axisY
							- joint.referenceTranslation
						if joint.limitEnabled then
							if joint.lowerTranslation == joint.upperTranslation then
								joint.limitMode = 1
							elseif joint.translation <= joint.lowerTranslation then
								joint.limitMode = 2
							elseif joint.translation >= joint.upperTranslation then
								joint.limitMode = 3
							else
								joint.limitMode = 0
							end
						else
							joint.limitMode = 0
						end
						if joint.limitMode == 0 then
							joint.limitImpulse = 0
						end
					end
					joint.lastSolvedStep = stepIndex
				end
			end
		end
		worldData.solveJointCount = solveJointCount
	end

	local function jointWarmStart(worldData)
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local body1, body2 = joint.data1, joint.data2
				local invMass1, invMass2 = joint.invMass1, joint.invMass2
				local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
				local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
					local ax, ay = joint.anchorX, joint.anchorY
					if ax ~= 0 or ay ~= 0 then
						jointApplyLinear(
							body1,
							body2,
							invMass1,
							invMass2,
							invAngular1,
							invAngular2,
							r1x,
							r1y,
							r2x,
							r2y,
							ax,
							ay
						)
					end
					if jointType == JOINT_TYPE_WELD then
						if joint.angleImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.angleImpulse)
						end
					else
						if joint.motorEnabled and joint.motorImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.motorImpulse)
						end
						if joint.limitEnabled and joint.limitMode ~= 0 and joint.limitImpulse ~= 0 then
							jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.limitImpulse)
						end
					end
				elseif jointType == JOINT_TYPE_DISTANCE then
					if joint.distanceMode ~= 0 and joint.distanceImpulse ~= 0 then
						local ix, iy =
							joint.distanceAxisX * joint.distanceImpulse, joint.distanceAxisY * joint.distanceImpulse
						jointApplyLinear(
							body1,
							body2,
							invMass1,
							invMass2,
							invAngular1,
							invAngular2,
							r1x,
							r1y,
							r2x,
							r2y,
							ix,
							iy
						)
					end
				elseif jointType == JOINT_TYPE_PRISMATIC then
					local axisX, axisY = joint.axisX, joint.axisY
					local perpX, perpY = -axisY, axisX
					if joint.perpImpulse ~= 0 then
						jointApplyLinear(
							body1,
							body2,
							invMass1,
							invMass2,
							invAngular1,
							invAngular2,
							r1x,
							r1y,
							r2x,
							r2y,
							perpX * joint.perpImpulse,
							perpY * joint.perpImpulse
						)
					end
					if joint.angleImpulse ~= 0 then
						jointApplyAngular(body1, body2, invAngular1, invAngular2, joint.angleImpulse)
					end
					if joint.motorEnabled and joint.motorImpulse ~= 0 then
						jointApplyLinear(
							body1,
							body2,
							invMass1,
							invMass2,
							invAngular1,
							invAngular2,
							r1x,
							r1y,
							r2x,
							r2y,
							axisX * joint.motorImpulse,
							axisY * joint.motorImpulse
						)
					end
					if joint.limitEnabled and joint.limitMode ~= 0 and joint.limitImpulse ~= 0 then
						jointApplyLinear(
							body1,
							body2,
							invMass1,
							invMass2,
							invAngular1,
							invAngular2,
							r1x,
							r1y,
							r2x,
							r2y,
							axisX * joint.limitImpulse,
							axisY * joint.limitImpulse
						)
					end
				end
			end
		end
	end

	local function jointSolveRevolute(joint, deltaTime)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local invDet = joint.anchorInvDet
		if invDet ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local jx = -(relvx * joint.anchorK22 - relvy * joint.anchorK12) * invDet
			local jy = -(relvy * joint.anchorK11 - relvx * joint.anchorK12) * invDet
			joint.anchorX = joint.anchorX + jx
			joint.anchorY = joint.anchorY + jy
			jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, jx, jy)
		end
		local angularMass = joint.angularMass
		if joint.motorEnabled and angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = (joint.motorSpeed - (w2 - w1)) * angularMass
			local maxImpulse = joint.maxMotorTorque * deltaTime
			local old = joint.motorImpulse
			local newImpulse = clamp(old + j, -maxImpulse, maxImpulse)
			local delta = newImpulse - old
			joint.motorImpulse = newImpulse
			if delta ~= 0 then
				jointApplyAngular(body1, body2, invAngular1, invAngular2, delta)
			end
		end
		if joint.limitEnabled and angularMass ~= 0 and joint.limitMode ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -(w2 - w1) * angularMass
			local old = joint.limitImpulse
			local newImpulse = old + j
			if joint.limitMode == 2 then
				newImpulse = math_max(0, newImpulse)
			elseif joint.limitMode == 3 then
				newImpulse = math_min(0, newImpulse)
			end
			local delta = newImpulse - old
			joint.limitImpulse = newImpulse
			if delta ~= 0 then
				jointApplyAngular(body1, body2, invAngular1, invAngular2, delta)
			end
		end
	end

	local function jointSolveWeld(joint)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local invDet = joint.anchorInvDet
		if invDet ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local jx = -(relvx * joint.anchorK22 - relvy * joint.anchorK12) * invDet
			local jy = -(relvy * joint.anchorK11 - relvx * joint.anchorK12) * invDet
			joint.anchorX = joint.anchorX + jx
			joint.anchorY = joint.anchorY + jy
			jointApplyLinear(body1, body2, invMass1, invMass2, invAngular1, invAngular2, r1x, r1y, r2x, r2y, jx, jy)
		end
		local angularMass = joint.angularMass
		if angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -(w2 - w1) * angularMass
			joint.angleImpulse = joint.angleImpulse + j
			jointApplyAngular(body1, body2, invAngular1, invAngular2, j)
		end
	end

	local function jointSolveDistance(joint)
		local mode = joint.distanceMode
		if mode == 0 or joint.distanceMass == 0 then
			return
		end
		local body1, body2 = joint.data1, joint.data2
		local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
		local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
		local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
		local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
		local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
		local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
		local nx, ny = joint.distanceAxisX, joint.distanceAxisY
		local relvx = (v2x - w2 * joint.r2y) - (v1x - w1 * joint.r1y)
		local relvy = (v2y + w2 * joint.r2x) - (v1y + w1 * joint.r1x)
		local j = -(relvx * nx + relvy * ny) * joint.distanceMass
		local old = joint.distanceImpulse
		local newImpulse = old + j
		if mode == 2 then
			newImpulse = math_min(0, newImpulse)
		elseif mode == 3 then
			newImpulse = math_max(0, newImpulse)
		end
		local delta = newImpulse - old
		joint.distanceImpulse = newImpulse
		if delta ~= 0 then
			jointApplyLinear(
				body1,
				body2,
				joint.invMass1,
				joint.invMass2,
				joint.invAngular1,
				joint.invAngular2,
				joint.r1x,
				joint.r1y,
				joint.r2x,
				joint.r2y,
				nx * delta,
				ny * delta
			)
		end
	end

	local function jointSolvePrismatic(joint, deltaTime)
		local body1, body2 = joint.data1, joint.data2
		local invMass1, invMass2 = joint.invMass1, joint.invMass2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local r1x, r1y, r2x, r2y = joint.r1x, joint.r1y, joint.r2x, joint.r2y
		local axisX, axisY = joint.axisX, joint.axisY
		local perpX, perpY = -axisY, axisX
		if joint.perpMass ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local j = -(relvx * perpX + relvy * perpY) * joint.perpMass
			joint.perpImpulse = joint.perpImpulse + j
			jointApplyLinear(
				body1,
				body2,
				invMass1,
				invMass2,
				invAngular1,
				invAngular2,
				r1x,
				r1y,
				r2x,
				r2y,
				perpX * j,
				perpY * j
			)
		end
		if joint.angularMass ~= 0 then
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local j = -(w2 - w1) * joint.angularMass
			joint.angleImpulse = joint.angleImpulse + j
			jointApplyAngular(body1, body2, invAngular1, invAngular2, j)
		end
		if joint.motorEnabled and joint.axisMass ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local vaxis = relvx * axisX + relvy * axisY
			local j = (joint.motorSpeed - vaxis) * joint.axisMass
			local maxImpulse = joint.maxMotorForce * deltaTime
			local old = joint.motorImpulse
			local newImpulse = clamp(old + j, -maxImpulse, maxImpulse)
			local delta = newImpulse - old
			joint.motorImpulse = newImpulse
			if delta ~= 0 then
				jointApplyLinear(
					body1,
					body2,
					invMass1,
					invMass2,
					invAngular1,
					invAngular2,
					r1x,
					r1y,
					r2x,
					r2y,
					axisX * delta,
					axisY * delta
				)
			end
		end
		if joint.limitEnabled and joint.axisMass ~= 0 and joint.limitMode ~= 0 then
			local v1x = body1 and body1[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v1y = body1 and body1[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w1 = body1 and body1[BODY_DATA_ANGULAR_VELOCITY] or 0
			local v2x = body2 and body2[BODY_DATA_LINEAR_VELOCITY_X] or 0
			local v2y = body2 and body2[BODY_DATA_LINEAR_VELOCITY_Y] or 0
			local w2 = body2 and body2[BODY_DATA_ANGULAR_VELOCITY] or 0
			local relvx = (v2x - w2 * r2y) - (v1x - w1 * r1y)
			local relvy = (v2y + w2 * r2x) - (v1y + w1 * r1x)
			local vaxis = relvx * axisX + relvy * axisY
			local old = joint.limitImpulse
			local j = -vaxis * joint.axisMass
			local newImpulse = old + j
			if joint.limitMode == 2 then
				newImpulse = math_max(0, newImpulse)
			elseif joint.limitMode == 3 then
				newImpulse = math_min(0, newImpulse)
			end
			local delta = newImpulse - old
			joint.limitImpulse = newImpulse
			if delta ~= 0 then
				jointApplyLinear(
					body1,
					body2,
					invMass1,
					invMass2,
					invAngular1,
					invAngular2,
					r1x,
					r1y,
					r2x,
					r2y,
					axisX * delta,
					axisY * delta
				)
			end
		end
	end

	local function jointsSolveVelocity(worldData)
		local deltaTime = worldData.lastStepDeltaTime
		if not deltaTime then
			deltaTime = worldData.fixedStep or (1 / 60)
		end
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE then
					jointSolveRevolute(joint, deltaTime)
				elseif jointType == JOINT_TYPE_WELD then
					jointSolveWeld(joint)
				elseif jointType == JOINT_TYPE_DISTANCE then
					jointSolveDistance(joint)
				elseif jointType == JOINT_TYPE_PRISMATIC then
					jointSolvePrismatic(joint, deltaTime)
				end
			end
		end
	end

	local function jointPositionAnchor(joint, invMass1, invMass2, invAngular1, invAngular2, beta, lockAngle)
		local body1, body2 = joint.data1, joint.data2
		local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
		local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
		local r1x = body1 and (a1x - body1[BODY_DATA_POSITION_X]) or 0
		local r1y = body1 and (a1y - body1[BODY_DATA_POSITION_Y]) or 0
		local r2x = body2 and (a2x - body2[BODY_DATA_POSITION_X]) or 0
		local r2y = body2 and (a2y - body2[BODY_DATA_POSITION_Y]) or 0
		local cx, cy = a2x - a1x, a2y - a1y
		local k11 = invMass1 + invMass2 + invAngular1 * r1y * r1y + invAngular2 * r2y * r2y
		local k12 = -invAngular1 * r1x * r1y - invAngular2 * r2x * r2y
		local k22 = invMass1 + invMass2 + invAngular1 * r1x * r1x + invAngular2 * r2x * r2x
		local det = k11 * k22 - k12 * k12
		local moved1, moved2 = false, false
		if det > 1e-18 then
			local invDet = 1 / det
			local s = -beta
			local px = (cx * k22 - cy * k12) * invDet * s
			local py = (cy * k11 - cx * k12) * invDet * s
			if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
				body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
				body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
				if invAngular1 ~= 0 then
					body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - invAngular1 * (r1x * py - r1y * px)
				end
				moved1 = true
			end
			if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
				body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
				body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
				if invAngular2 ~= 0 then
					body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + invAngular2 * (r2x * py - r2y * px)
				end
				moved2 = true
			end
		end
		if lockAngle and (invAngular1 + invAngular2) > 1e-18 then
			local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0)
				- (body1 and body1[BODY_DATA_ROTATION] or 0)
				- joint.referenceAngle
			local delta = -relAngle * beta / (invAngular1 + invAngular2)
			if body1 and invAngular1 ~= 0 then
				body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
				moved1 = true
			end
			if body2 and invAngular2 ~= 0 then
				body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
				moved2 = true
			end
		end
		return moved1, moved2
	end

	local function jointPositionAngleLimit(joint, beta)
		if not joint.limitEnabled then
			return false, false
		end
		local body1, body2 = joint.data1, joint.data2
		local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
		local total = invAngular1 + invAngular2
		if total <= 1e-18 then
			return false, false
		end
		local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0)
			- (body1 and body1[BODY_DATA_ROTATION] or 0)
			- joint.referenceAngle
		local angleError = 0
		if relAngle < joint.lowerAngle then
			angleError = relAngle - joint.lowerAngle
		elseif relAngle > joint.upperAngle then
			angleError = relAngle - joint.upperAngle
		end
		if angleError == 0 then
			return false, false
		end
		local delta = -angleError * beta / total
		local moved1, moved2 = false, false
		if body1 and invAngular1 ~= 0 then
			body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
			moved1 = true
		end
		if body2 and invAngular2 ~= 0 then
			body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
			moved2 = true
		end
		return moved1, moved2
	end

	local function jointSolvePosition(worldData)
		local beta = worldData.positionCorrection or 0.8
		local activeJoints = worldData.activeJointRecords or {}
		for j = 1, #activeJoints do
			local joint = activeJoints[j]
			if joint and joint.solve then
				local body1, body2 = joint.data1, joint.data2
				local invMass1, invMass2 = joint.invMass1, joint.invMass2
				local invAngular1, invAngular2 = joint.invAngular1, joint.invAngular2
				local moved1, moved2 = false, false
				local jointType = joint.type
				if jointType == JOINT_TYPE_REVOLUTE or jointType == JOINT_TYPE_WELD then
					moved1, moved2 = jointPositionAnchor(
						joint,
						invMass1,
						invMass2,
						invAngular1,
						invAngular2,
						beta,
						jointType == JOINT_TYPE_WELD
					)
					if jointType == JOINT_TYPE_REVOLUTE then
						local m1, m2 = jointPositionAngleLimit(joint, beta)
						moved1 = moved1 or m1
						moved2 = moved2 or m2
					end
				elseif jointType == JOINT_TYPE_DISTANCE then
					local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local dx, dy = a2x - a1x, a2y - a1y
					local length = math_sqrt(dx * dx + dy * dy)
					local nx, ny = joint.distanceAxisX, joint.distanceAxisY
					if length > 1e-9 then
						nx, ny = dx / length, dy / length
					else
						nx, ny = 1, 0
					end
					local distanceError = 0
					if length > joint.maxLength then
						distanceError = length - joint.maxLength
					elseif length < joint.minLength then
						distanceError = length - joint.minLength
					end
					local totalInvMass = invMass1 + invMass2
					if distanceError ~= 0 and totalInvMass > 1e-18 then
						local c = distanceError * beta / totalInvMass
						if body1 and invMass1 ~= 0 then
							body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] + nx * c * invMass1
							body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] + ny * c * invMass1
							moved1 = true
						end
						if body2 and invMass2 ~= 0 then
							body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] - nx * c * invMass2
							body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] - ny * c * invMass2
							moved2 = true
						end
					end
				elseif jointType == JOINT_TYPE_PRISMATIC then
					local a1x, a1y = jointWorldAnchor(body1, joint.bodyID1, joint.localAnchor1X, joint.localAnchor1Y)
					local a2x, a2y = jointWorldAnchor(body2, joint.bodyID2, joint.localAnchor2X, joint.localAnchor2Y)
					local r1x = body1 and (a1x - body1[BODY_DATA_POSITION_X]) or 0
					local r1y = body1 and (a1y - body1[BODY_DATA_POSITION_Y]) or 0
					local r2x = body2 and (a2x - body2[BODY_DATA_POSITION_X]) or 0
					local r2y = body2 and (a2y - body2[BODY_DATA_POSITION_Y]) or 0
					local axisX, axisY = joint.localAxisX, joint.localAxisY
					if body1 then
						local c, s = math_cos(body1[BODY_DATA_ROTATION]), math_sin(body1[BODY_DATA_ROTATION])
						axisX, axisY = axisX * c - axisY * s, axisX * s + axisY * c
					end
					local perpX, perpY = -axisY, axisX
					local dx, dy = a2x - a1x, a2y - a1y
					local perpError = dx * perpX + dy * perpY
					local s1 = r1x * perpY - r1y * perpX
					local s2 = r2x * perpY - r2y * perpX
					local k = invMass1 + invMass2 + invAngular1 * s1 * s1 + invAngular2 * s2 * s2
					if k > 1e-18 and perpError ~= 0 then
						local perpImpulse = -perpError * beta / k
						local px, py = perpX * perpImpulse, perpY * perpImpulse
						if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
							body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
							body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
							body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - invAngular1 * (r1x * py - r1y * px)
							moved1 = true
						end
						if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
							body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
							body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
							body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + invAngular2 * (r2x * py - r2y * px)
							moved2 = true
						end
					end
					if joint.limitEnabled then
						local translation = dx * axisX + dy * axisY - joint.referenceTranslation
						local limitError = 0
						if translation < joint.lowerTranslation then
							limitError = translation - joint.lowerTranslation
						elseif translation > joint.upperTranslation then
							limitError = translation - joint.upperTranslation
						end
						local a1 = r1x * axisY - r1y * axisX
						local a2 = r2x * axisY - r2y * axisX
						local ka = invMass1 + invMass2 + invAngular1 * a1 * a1 + invAngular2 * a2 * a2
						if ka > 1e-18 and limitError ~= 0 then
							local limitImpulse = -limitError * beta / ka
							local px, py = axisX * limitImpulse, axisY * limitImpulse
							if body1 and (invMass1 ~= 0 or invAngular1 ~= 0) then
								body1[BODY_DATA_POSITION_X] = body1[BODY_DATA_POSITION_X] - px * invMass1
								body1[BODY_DATA_POSITION_Y] = body1[BODY_DATA_POSITION_Y] - py * invMass1
								body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION]
									- invAngular1 * (r1x * py - r1y * px)
								moved1 = true
							end
							if body2 and (invMass2 ~= 0 or invAngular2 ~= 0) then
								body2[BODY_DATA_POSITION_X] = body2[BODY_DATA_POSITION_X] + px * invMass2
								body2[BODY_DATA_POSITION_Y] = body2[BODY_DATA_POSITION_Y] + py * invMass2
								body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION]
									+ invAngular2 * (r2x * py - r2y * px)
								moved2 = true
							end
						end
					end
					local total = invAngular1 + invAngular2
					if total > 1e-18 then
						local relAngle = (body2 and body2[BODY_DATA_ROTATION] or 0)
							- (body1 and body1[BODY_DATA_ROTATION] or 0)
							- joint.referenceAngle
						if relAngle ~= 0 then
							local delta = -relAngle * beta / total
							if body1 and invAngular1 ~= 0 then
								body1[BODY_DATA_ROTATION] = body1[BODY_DATA_ROTATION] - delta * invAngular1
								moved1 = true
							end
							if body2 and invAngular2 ~= 0 then
								body2[BODY_DATA_ROTATION] = body2[BODY_DATA_ROTATION] + delta * invAngular2
								moved2 = true
							end
						end
					end
				end
				if moved1 then
					physicsInternal.markBodyChildrenDirty(worldData.bodyCaches[joint.bodyID1])
				end
				if moved2 then
					physicsInternal.markBodyChildrenDirty(worldData.bodyCaches[joint.bodyID2])
				end
			end
		end
	end

	local function jointsAllowCollision(worldData, bodyID1, bodyID2)
		if bodyID1 == bodyID2 then
			return true
		end
		local bodyCaches = worldData.bodyCaches
		local cache1 = bodyCaches[bodyID1]
		local jointsData = worldData.jointsData
		if not cache1 or not jointsData then
			return true
		end
		local ids1 = cache1.jointIDs
		if not ids1 then
			return true
		end
		for i = 1, #ids1 do
			local joint = jointsData[ids1[i]]
			if joint and joint.collideConnected == false then
				if
					(joint.bodyID1 == bodyID1 and joint.bodyID2 == bodyID2)
					or (joint.bodyID1 == bodyID2 and joint.bodyID2 == bodyID1)
				then
					return false
				end
			end
		end
		return true
	end

	local function jointWakeConnected(worldData, joint)
		local hook = physicsInternal.wakeJointBodies
		if hook then
			hook(worldData, joint)
			return
		end
		local bodyCaches = worldData.bodyCaches
		local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
		if bodyID1 ~= 0 and bodyCaches[bodyID1] then
			local bodyData = worldData.bodiesData[bodyID1]
			if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				bodyCaches[bodyID1].awake = true
				bodyCaches[bodyID1].sleepTime = 0
			end
		end
		if bodyID2 ~= 0 and bodyCaches[bodyID2] then
			local bodyData = worldData.bodiesData[bodyID2]
			if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				bodyCaches[bodyID2].awake = true
				bodyCaches[bodyID2].sleepTime = 0
			end
		end
	end

	local function updateMotorList(worldData, joint)
		local list = worldData.motorJointIDs
		local set = worldData.motorJointSet
		if not list then
			list = {}
			worldData.motorJointIDs = list
		end
		if not set then
			set = {}
			worldData.motorJointSet = set
		end
		if joint.motorEnabled then
			if not set[joint.id] then
				set[joint.id] = true
				list[#list + 1] = joint.id
			end
		elseif set[joint.id] then
			set[joint.id] = nil
			TLP2D.Utils.listFastRemoveFirst(list, joint.id)
		end
	end

	local function installJoint(worldData, jointID, params)
		local joint = {
			id = jointID,
			type = params.type,
			bodyID1 = params.bodyID1,
			bodyID2 = params.bodyID2,
			localAnchor1X = params.localAnchor1X,
			localAnchor1Y = params.localAnchor1Y,
			localAnchor2X = params.localAnchor2X,
			localAnchor2Y = params.localAnchor2Y,
			collideConnected = params.collideConnected == true,
			minLength = params.minLength,
			maxLength = params.maxLength,
			referenceAngle = params.referenceAngle,
			limitEnabled = params.limitEnabled == true,
			lowerAngle = params.lowerAngle,
			upperAngle = params.upperAngle,
			motorEnabled = params.motorEnabled == true,
			motorSpeed = params.motorSpeed,
			maxMotorTorque = params.maxMotorTorque,
			localAxisX = params.localAxisX,
			localAxisY = params.localAxisY,
			referenceTranslation = params.referenceTranslation,
			lowerTranslation = params.lowerTranslation,
			upperTranslation = params.upperTranslation,
			maxMotorForce = params.maxMotorForce,
			lastSolvedStep = -1,
			distanceAxisX = 1,
			distanceAxisY = 0,
			distanceMode = 0,
			solve = false,
			anchorX = 0,
			anchorY = 0,
			perpImpulse = 0,
			angleImpulse = 0,
			motorImpulse = 0,
			limitImpulse = 0,
			distanceImpulse = 0,
			invMass1 = 0,
			invMass2 = 0,
			invAngular1 = 0,
			invAngular2 = 0,
			angularMass = 0,
			anchorInvDet = 0,
			distanceMass = 0,
			perpMass = 0,
			axisMass = 0,
			r1x = 0,
			r1y = 0,
			r2x = 0,
			r2y = 0,
		}
		worldData.jointsData[jointID] = joint
		worldData.jointIDs[#worldData.jointIDs + 1] = jointID
		local bodyCaches = worldData.bodyCaches
		if params.bodyID1 ~= 0 and bodyCaches[params.bodyID1] then
			local ids = bodyCaches[params.bodyID1].jointIDs
			ids[#ids + 1] = jointID
		end
		if params.bodyID2 ~= 0 and bodyCaches[params.bodyID2] then
			local ids = bodyCaches[params.bodyID2].jointIDs
			ids[#ids + 1] = jointID
		end
		updateMotorList(worldData, joint)
		return joint
	end

	local function removeJoint(worldData, jointID)
		local jointsData = worldData.jointsData
		local joint = jointsData and jointsData[jointID]
		if not joint then
			return false
		end
		jointWakeConnected(worldData, joint)
		local bodyCaches = worldData.bodyCaches
		if joint.bodyID1 ~= 0 and bodyCaches[joint.bodyID1] and bodyCaches[joint.bodyID1].jointIDs then
			TLP2D.Utils.listFastRemoveFirst(bodyCaches[joint.bodyID1].jointIDs, jointID)
		end
		if joint.bodyID2 ~= 0 and bodyCaches[joint.bodyID2] and bodyCaches[joint.bodyID2].jointIDs then
			TLP2D.Utils.listFastRemoveFirst(bodyCaches[joint.bodyID2].jointIDs, jointID)
		end
		if worldData.motorJointSet and worldData.motorJointSet[jointID] then
			worldData.motorJointSet[jointID] = nil
			TLP2D.Utils.listFastRemoveFirst(worldData.motorJointIDs, jointID)
		end
		jointsData[jointID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.jointIDs, jointID)
		return true
	end

	local VALID_TYPES = {
		[JOINT_TYPE_DISTANCE] = true,
		[JOINT_TYPE_REVOLUTE] = true,
		[JOINT_TYPE_WELD] = true,
		[JOINT_TYPE_PRISMATIC] = true,
	}
	local ALLOWED_OPTIONS = {
		collideConnected = true,
		anchor1X = true,
		anchor1Y = true,
		anchor2X = true,
		anchor2Y = true,
		length = true,
		minLength = true,
		maxLength = true,
		enableLimit = true,
		lowerAngle = true,
		upperAngle = true,
		enableMotor = true,
		motorSpeed = true,
		maxMotorTorque = true,
		axisX = true,
		axisY = true,
		lowerTranslation = true,
		upperTranslation = true,
		maxMotorForce = true,
	}

	local function validateOptionsTable(options, jointType, level)
		if options ~= nil and type(options) ~= "table" then
			error("bad argument #5 'options': table expected got " .. type(options), level)
		end
		if options == nil then
			return {}
		end
		for key in pairs(options) do
			if not ALLOWED_OPTIONS[key] then
				error("bad argument #5 'options': unknown option '" .. tostring(key) .. "'", level)
			end
		end
		if jointType == JOINT_TYPE_WELD then
			if
				options.length ~= nil
				or options.minLength ~= nil
				or options.maxLength ~= nil
				or options.enableLimit ~= nil
				or options.lowerAngle ~= nil
				or options.upperAngle ~= nil
				or options.enableMotor ~= nil
				or options.motorSpeed ~= nil
				or options.maxMotorTorque ~= nil
				or options.axisX ~= nil
				or options.axisY ~= nil
				or options.lowerTranslation ~= nil
				or options.upperTranslation ~= nil
				or options.maxMotorForce ~= nil
			then
				error("bad argument #5 'options': weld joints only accept anchors and collideConnected", level)
			end
		elseif jointType == JOINT_TYPE_DISTANCE then
			if
				options.enableLimit ~= nil
				or options.lowerAngle ~= nil
				or options.upperAngle ~= nil
				or options.enableMotor ~= nil
				or options.motorSpeed ~= nil
				or options.maxMotorTorque ~= nil
				or options.axisX ~= nil
				or options.axisY ~= nil
				or options.lowerTranslation ~= nil
				or options.upperTranslation ~= nil
				or options.maxMotorForce ~= nil
			then
				error(
					"bad argument #5 'options': distance joints accept anchors, collideConnected, length, minLength and maxLength",
					level
				)
			end
		elseif jointType == JOINT_TYPE_REVOLUTE then
			if
				options.length ~= nil
				or options.minLength ~= nil
				or options.maxLength ~= nil
				or options.axisX ~= nil
				or options.axisY ~= nil
				or options.lowerTranslation ~= nil
				or options.upperTranslation ~= nil
				or options.maxMotorForce ~= nil
			then
				error(
					"bad argument #5 'options': revolute joints accept anchors, collideConnected, limit and motor options",
					level
				)
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			if
				options.length ~= nil
				or options.minLength ~= nil
				or options.maxLength ~= nil
				or options.lowerAngle ~= nil
				or options.upperAngle ~= nil
				or options.maxMotorTorque ~= nil
			then
				error(
					"bad argument #5 'options': prismatic joints accept anchors, collideConnected, axis, limit and motor options",
					level
				)
			end
		end
		return options
	end

	local function validationFail(level, message)
		error(message, level)
	end

	local function optionNumber(options, key, default, level, allowNil)
		local value = options[key]
		if value == nil then
			if allowNil then
				return default
			end
			return default
		end
		if type(value) ~= "number" or not isNumber(value) then
			validationFail(level, "bad argument #5 'options': '" .. key .. "' must be a finite number")
		end
		return value
	end

	local function optionBoolean(options, key, default, level)
		local value = options[key]
		if value == nil then
			return default
		end
		if type(value) ~= "boolean" then
			validationFail(level, "bad argument #5 'options': '" .. key .. "' must be a boolean")
		end
		return value
	end

	local function validateCreate(worldData, jointType, bodyID1, bodyID2, options, level)
		if type(jointType) ~= "number" or not isInteger(jointType) or not VALID_TYPES[jointType] then
			validationFail(level, "bad argument #2 'jointType': invalid joint type " .. tostring(jointType))
		end
		local function checkBody(value, argIndex, name)
			if value == nil or value == 0 then
				return 0
			end
			if type(value) ~= "number" or not isInteger(value) or value < 0 then
				validationFail(level, "bad argument #" .. argIndex .. " '" .. name .. "': body ID, 0 or nil expected")
			end
			if not worldData.bodiesData[value] then
				validationFail(
					level,
					"bad argument #" .. argIndex .. " '" .. name .. "': body " .. tostring(value) .. " not found"
				)
			end
			return value
		end
		bodyID1 = checkBody(bodyID1, 3, "bodyID1")
		bodyID2 = checkBody(bodyID2, 4, "bodyID2")
		if bodyID1 == 0 and bodyID2 == 0 then
			validationFail(level, "bad argument #3 'bodyID1': at least one joint endpoint must be a body")
		end
		if bodyID1 ~= 0 and bodyID1 == bodyID2 then
			validationFail(level, "bad argument #4 'bodyID2': joint endpoints must be distinct")
		end
		options = validateOptionsTable(options, jointType, level)
		local collideConnected = optionBoolean(options, "collideConnected", false, level)
		local a1x, a1y = options.anchor1X, options.anchor1Y
		local a2x, a2y = options.anchor2X, options.anchor2Y
		if (a1x == nil) ~= (a1y == nil) then
			validationFail(level, "bad argument #5 'options': anchor1X and anchor1Y must be provided together")
		end
		if (a2x == nil) ~= (a2y == nil) then
			validationFail(level, "bad argument #5 'options': anchor2X and anchor2Y must be provided together")
		end
		if a1x == nil then
			if bodyID1 == 0 then
				validationFail(
					level,
					"bad argument #5 'options': anchor1X and anchor1Y are required for a world endpoint"
				)
			end
			local body = worldData.bodiesData[bodyID1]
			a1x, a1y = body[BODY_DATA_POSITION_X], body[BODY_DATA_POSITION_Y]
		elseif type(a1x) ~= "number" or not isNumber(a1x) or type(a1y) ~= "number" or not isNumber(a1y) then
			validationFail(level, "bad argument #5 'options': anchor1X and anchor1Y must be finite numbers")
		end
		if a2x == nil then
			if bodyID2 == 0 then
				validationFail(
					level,
					"bad argument #5 'options': anchor2X and anchor2Y are required for a world endpoint"
				)
			end
			local body = worldData.bodiesData[bodyID2]
			a2x, a2y = body[BODY_DATA_POSITION_X], body[BODY_DATA_POSITION_Y]
		elseif type(a2x) ~= "number" or not isNumber(a2x) or type(a2y) ~= "number" or not isNumber(a2y) then
			validationFail(level, "bad argument #5 'options': anchor2X and anchor2Y must be finite numbers")
		end
		local function toLocal(ax, ay, bodyID)
			if bodyID == 0 then
				return ax, ay
			end
			local body = worldData.bodiesData[bodyID]
			local dx, dy = ax - body[BODY_DATA_POSITION_X], ay - body[BODY_DATA_POSITION_Y]
			local rotation = body[BODY_DATA_ROTATION]
			local c, s = math_cos(rotation), math_sin(rotation)
			return dx * c + dy * s, -dx * s + dy * c
		end
		local l1x, l1y = toLocal(a1x, a1y, bodyID1)
		local l2x, l2y = toLocal(a2x, a2y, bodyID2)
		local rot1 = bodyID1 ~= 0 and worldData.bodiesData[bodyID1][BODY_DATA_ROTATION] or 0
		local rot2 = bodyID2 ~= 0 and worldData.bodiesData[bodyID2][BODY_DATA_ROTATION] or 0
		local params = {
			type = jointType,
			bodyID1 = bodyID1,
			bodyID2 = bodyID2,
			localAnchor1X = l1x,
			localAnchor1Y = l1y,
			localAnchor2X = l2x,
			localAnchor2Y = l2y,
			collideConnected = collideConnected,
			minLength = 0,
			maxLength = 0,
			referenceAngle = rot2 - rot1,
			limitEnabled = false,
			lowerAngle = 0,
			upperAngle = 0,
			motorEnabled = false,
			motorSpeed = 0,
			maxMotorTorque = 0,
			localAxisX = 1,
			localAxisY = 0,
			referenceTranslation = 0,
			lowerTranslation = 0,
			upperTranslation = 0,
			maxMotorForce = 0,
		}
		if jointType == JOINT_TYPE_DISTANCE then
			local dx, dy = a2x - a1x, a2y - a1y
			local currentLength = math_sqrt(dx * dx + dy * dy)
			local hasLength = options.length ~= nil
			local hasMin = options.minLength ~= nil
			local hasMax = options.maxLength ~= nil
			if hasLength and (hasMin or hasMax) then
				validationFail(level, "bad argument #5 'options': use either length or minLength/maxLength")
			end
			local minLength, maxLength
			if hasLength then
				local length = optionNumber(options, "length", currentLength, level)
				if length < 0 then
					validationFail(level, "bad argument #5 'options': length must be non-negative")
				end
				minLength, maxLength = length, length
			elseif hasMin or hasMax then
				if hasMin and not hasMax then
					validationFail(
						level,
						"bad argument #5 'options': maxLength is required when minLength is used without length"
					)
				end
				minLength = hasMin and optionNumber(options, "minLength", 0, level) or 0
				maxLength = optionNumber(options, "maxLength", currentLength, level)
				if minLength < 0 or maxLength < 0 then
					validationFail(level, "bad argument #5 'options': distance limits must be non-negative")
				end
				if minLength > maxLength then
					validationFail(level, "bad argument #5 'options': minLength must not exceed maxLength")
				end
			else
				minLength, maxLength = currentLength, currentLength
			end
			params.minLength, params.maxLength = minLength, maxLength
		elseif jointType == JOINT_TYPE_REVOLUTE then
			params.limitEnabled = optionBoolean(options, "enableLimit", false, level)
			params.lowerAngle = optionNumber(options, "lowerAngle", 0, level)
			params.upperAngle = optionNumber(options, "upperAngle", 0, level)
			if params.lowerAngle > params.upperAngle then
				validationFail(level, "bad argument #5 'options': lowerAngle must not exceed upperAngle")
			end
			params.motorEnabled = optionBoolean(options, "enableMotor", false, level)
			params.motorSpeed = optionNumber(options, "motorSpeed", 0, level)
			params.maxMotorTorque = optionNumber(options, "maxMotorTorque", 0, level)
			if params.maxMotorTorque < 0 then
				validationFail(level, "bad argument #5 'options': maxMotorTorque must be non-negative")
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			local axisX, axisY = options.axisX, options.axisY
			if (axisX == nil) ~= (axisY == nil) then
				validationFail(level, "bad argument #5 'options': axisX and axisY must be provided together")
			end
			if axisX == nil then
				axisX, axisY = 1, 0
			elseif type(axisX) ~= "number" or not isNumber(axisX) or type(axisY) ~= "number" or not isNumber(axisY) then
				validationFail(level, "bad argument #5 'options': axisX and axisY must be finite numbers")
			end
			local axisLength = math_sqrt(axisX * axisX + axisY * axisY)
			if axisLength <= 1e-12 then
				validationFail(level, "bad argument #5 'options': axis must be non-zero")
			end
			local worldAxisX, worldAxisY = axisX / axisLength, axisY / axisLength
			params.localAxisX = worldAxisX * math_cos(rot1) + worldAxisY * math_sin(rot1)
			params.localAxisY = -worldAxisX * math_sin(rot1) + worldAxisY * math_cos(rot1)
			params.referenceTranslation = (a2x - a1x) * worldAxisX + (a2y - a1y) * worldAxisY
			params.limitEnabled = optionBoolean(options, "enableLimit", false, level)
			params.lowerTranslation = optionNumber(options, "lowerTranslation", 0, level)
			params.upperTranslation = optionNumber(options, "upperTranslation", 0, level)
			if params.lowerTranslation > params.upperTranslation then
				validationFail(level, "bad argument #5 'options': lowerTranslation must not exceed upperTranslation")
			end
			params.motorEnabled = optionBoolean(options, "enableMotor", false, level)
			params.motorSpeed = optionNumber(options, "motorSpeed", 0, level)
			params.maxMotorForce = optionNumber(options, "maxMotorForce", 0, level)
			if params.maxMotorForce < 0 then
				validationFail(level, "bad argument #5 'options': maxMotorForce must be non-negative")
			end
		end
		return params
	end

	local function validateSerializedParams(worldData, record, context)
		if type(record) ~= "table" then
			validationFail(0, context .. " must be a table")
		end
		local id = record.id
		if not isInteger(id) or id < 1 then
			validationFail(0, context .. " has an invalid id")
		end
		local jointType = record.type
		if type(jointType) ~= "number" or not isInteger(jointType) or not VALID_TYPES[jointType] then
			validationFail(0, context .. " has an invalid joint type")
		end
		local bodyID1, bodyID2 = record.bodyID1, record.bodyID2
		if not isInteger(bodyID1) or bodyID1 < 0 or not isInteger(bodyID2) or bodyID2 < 0 then
			validationFail(0, context .. " has invalid body IDs")
		end
		if bodyID1 == 0 and bodyID2 == 0 then
			validationFail(0, context .. " needs at least one body endpoint")
		end
		if bodyID1 ~= 0 and bodyID1 == bodyID2 then
			validationFail(0, context .. " endpoints must be distinct")
		end
		if bodyID1 ~= 0 and not worldData.bodiesData[bodyID1] then
			validationFail(0, context .. " references unknown body " .. tostring(bodyID1))
		end
		if bodyID2 ~= 0 and not worldData.bodiesData[bodyID2] then
			validationFail(0, context .. " references unknown body " .. tostring(bodyID2))
		end
		local function num(key)
			local value = record[key]
			if type(value) ~= "number" or not isNumber(value) then
				validationFail(0, context .. " field '" .. key .. "' must be a finite number")
			end
			return value
		end
		local function bool(key, default)
			local value = record[key]
			if value == nil then
				return default
			end
			if type(value) ~= "boolean" then
				validationFail(0, context .. " field '" .. key .. "' must be a boolean")
			end
			return value
		end
		local params = {
			id = id,
			type = jointType,
			bodyID1 = bodyID1,
			bodyID2 = bodyID2,
			localAnchor1X = num("localAnchor1X"),
			localAnchor1Y = num("localAnchor1Y"),
			localAnchor2X = num("localAnchor2X"),
			localAnchor2Y = num("localAnchor2Y"),
			collideConnected = bool("collideConnected", false),
			minLength = 0,
			maxLength = 0,
			referenceAngle = num("referenceAngle"),
			limitEnabled = false,
			lowerAngle = 0,
			upperAngle = 0,
			motorEnabled = false,
			motorSpeed = 0,
			maxMotorTorque = 0,
			localAxisX = 1,
			localAxisY = 0,
			referenceTranslation = 0,
			lowerTranslation = 0,
			upperTranslation = 0,
			maxMotorForce = 0,
		}
		if jointType == JOINT_TYPE_DISTANCE then
			params.minLength = num("minLength")
			params.maxLength = num("maxLength")
			if params.minLength < 0 or params.maxLength < 0 or params.minLength > params.maxLength then
				validationFail(0, context .. " has invalid distance limits")
			end
		elseif jointType == JOINT_TYPE_REVOLUTE then
			params.limitEnabled = bool("limitEnabled", false)
			params.lowerAngle = num("lowerAngle")
			params.upperAngle = num("upperAngle")
			if params.lowerAngle > params.upperAngle then
				validationFail(0, context .. " has invalid angle limits")
			end
			params.motorEnabled = bool("motorEnabled", false)
			params.motorSpeed = num("motorSpeed")
			params.maxMotorTorque = num("maxMotorTorque")
			if params.maxMotorTorque < 0 then
				validationFail(0, context .. " has a negative maxMotorTorque")
			end
		elseif jointType == JOINT_TYPE_PRISMATIC then
			params.localAxisX = num("localAxisX")
			params.localAxisY = num("localAxisY")
			local axisLength = math_sqrt(params.localAxisX * params.localAxisX + params.localAxisY * params.localAxisY)
			if axisLength <= 1e-12 then
				validationFail(0, context .. " has a zero-length axis")
			end
			params.referenceTranslation = num("referenceTranslation")
			params.limitEnabled = bool("limitEnabled", false)
			params.lowerTranslation = num("lowerTranslation")
			params.upperTranslation = num("upperTranslation")
			if params.lowerTranslation > params.upperTranslation then
				validationFail(0, context .. " has invalid translation limits")
			end
			params.motorEnabled = bool("motorEnabled", false)
			params.motorSpeed = num("motorSpeed")
			params.maxMotorForce = num("maxMotorForce")
			if params.maxMotorForce < 0 then
				validationFail(0, context .. " has a negative maxMotorForce")
			end
		end
		return params
	end

	local function exportRecord(joint, context)
		local function num(key)
			local value = joint[key]
			if type(value) ~= "number" or not isNumber(value) then
				validationFail(0, context .. " field '" .. key .. "' is not a finite number")
			end
			return value
		end
		return {
			id = joint.id,
			type = joint.type,
			bodyID1 = joint.bodyID1,
			bodyID2 = joint.bodyID2,
			collideConnected = joint.collideConnected == true,
			localAnchor1X = num("localAnchor1X"),
			localAnchor1Y = num("localAnchor1Y"),
			localAnchor2X = num("localAnchor2X"),
			localAnchor2Y = num("localAnchor2Y"),
			minLength = num("minLength"),
			maxLength = num("maxLength"),
			referenceAngle = num("referenceAngle"),
			limitEnabled = joint.limitEnabled == true,
			lowerAngle = num("lowerAngle"),
			upperAngle = num("upperAngle"),
			motorEnabled = joint.motorEnabled == true,
			motorSpeed = num("motorSpeed"),
			maxMotorTorque = num("maxMotorTorque"),
			localAxisX = num("localAxisX"),
			localAxisY = num("localAxisY"),
			referenceTranslation = num("referenceTranslation"),
			lowerTranslation = num("lowerTranslation"),
			upperTranslation = num("upperTranslation"),
			maxMotorForce = num("maxMotorForce"),
		}
	end

	jointInternal.Types = TLP2D.Joint.Type
	jointInternal.VALID_TYPES = VALID_TYPES
	jointInternal.validateCreate = validateCreate
	jointInternal.validateSerializedParams = validateSerializedParams
	jointInternal.install = installJoint
	jointInternal.remove = removeJoint
	jointInternal.updateMotorList = updateMotorList
	jointInternal.exportRecord = exportRecord
	jointInternal.wakeConnected = jointWakeConnected
	jointInternal.jointWorldAnchor = jointWorldAnchor
	jointInternal.jointInvMasses = jointInvMasses
	jointInternal.validateOptionsTable = validateOptionsTable

	physicsInternal.jointsAllowCollision = jointsAllowCollision
	physicsInternal.jointsPrepare = jointPrepare
	physicsInternal.jointsWarmStart = jointWarmStart
	physicsInternal.jointsSolveVelocity = jointsSolveVelocity
	physicsInternal.jointsSolvePosition = jointSolvePosition
	physicsInternal.removeJoint = removeJoint
end

--#endregion
--#region Serializer

--- The serializer can be replaced by users. The default implementation is a
--- safe, pure-Lua literal encoder/decoder: it never runs load()/loadstring()
--- on saved data and validates the complete payload before returning it.
--- Serialized snapshots record materials and layers by registry value so custom
--- materials, shapes and layers must be registered before deserializing.
---@class TLP2D.SerializerModule
---@field type "Default"|"LJBuffer" Active backend name: pure-Lua literal text or native LJBuffer binary.
TLP2D.Serializer = {}

--- Bit mask selecting which sections World.serialize writes and
--- World.deserialize reads. Combine values with addition (for example
--- WorldFlags.World + WorldFlags.Bodies). The default for both calls is 31.
TLP2D.Serializer.WorldFlags = {
	World = 1,
	Bodies = 2,
	Colliders = 4,
	Triggers = 8,
	Joints = 16,
	All = 31,
}

local function serializerHasFlag(flags, bit)
	return math_floor(flags / bit) % 2 == 1
end

local function serializerExportShape(shape, shapeData, context)
	if shape == TLP2D_Shape_Type_None then
		return 0
	elseif shape == TLP2D_Shape_Type_Circle then
		if not isNumber(shapeData) or shapeData <= 0 then
			error(context .. ": invalid circle radius", 0)
		end
		return shapeData
	elseif shape == TLP2D_Shape_Type_Rectangle then
		if
			type(shapeData) ~= "table"
			or not isNumber(shapeData[1])
			or shapeData[1] <= 0
			or not isNumber(shapeData[2])
			or shapeData[2] <= 0
		then
			error(context .. ": invalid rectangle shape data", 0)
		end
		return { shapeData[1], shapeData[2] }
	elseif shape == TLP2D.Shape.Type.Point then
		return 0
	elseif shape == TLP2D.Shape.Type.Line then
		if
			type(shapeData) ~= "table"
			or not isNumber(shapeData[1])
			or not isNumber(shapeData[2])
			or not isNumber(shapeData[3])
			or not isNumber(shapeData[4])
		then
			error(context .. ": invalid line shape data", 0)
		end
		local dx, dy = shapeData[3] - shapeData[1], shapeData[4] - shapeData[2]
		if dx * dx + dy * dy <= 0 then
			error(context .. ": invalid line shape data", 0)
		end
		return { shapeData[1], shapeData[2], shapeData[3], shapeData[4] }
	elseif shape == TLP2D_Shape_Type_Polygon then
		local ok, normalized = pcall(shapeNormalizePolygonVertices, shapeData, 3, "shapeData", 1)
		if not ok then
			error(context .. ": invalid polygon shape data: " .. tostring(normalized), 0)
		end
		return normalized
	elseif shape == TLP2D.Shape.Type.Grid then
		if type(shapeData) ~= "table" then
			error(context .. ": invalid grid shape data", 0)
		end
		local ok, normalized = pcall(
			physicsInternal.normalizeGridShapeData,
			shapeData.width,
			shapeData.height,
			shapeData.rows,
			shapeData.cols,
			shapeData.cells,
			1,
			"shapeData"
		)
		if not ok then
			error(context .. ": invalid grid shape data: " .. tostring(normalized), 0)
		end
		return normalized
	end
	error(context .. ": invalid shape type " .. tostring(shape), 0)
end

local function serializerBuildWorldEnvelope(worldData, flags)
	local function fail(message)
		error(message, 0)
	end
	local envelope = {
		version = 3,
		flags = flags,
		latestBodyID = worldData.bodyLatestID,
		latestColliderID = worldData.colliderLatestID,
		latestTriggerID = worldData.triggerLatestID,
		latestJointID = worldData.jointLatestID or 0,
	}
	if serializerHasFlag(flags, 2) then
		local bodyIDs = {}
		for i = 1, #worldData.serializableBodyIDs do
			bodyIDs[#bodyIDs + 1] = worldData.serializableBodyIDs[i]
		end
		table_sort(bodyIDs)
		local bodyRecords = {}
		for index = 1, #bodyIDs do
			local bodyID = bodyIDs[index]
			local bodyData = worldData.bodiesData[bodyID]
			local bodyCache = worldData.bodyCaches[bodyID]
			local context = "body " .. tostring(bodyID)
			if not bodyData or not bodyCache then
				fail(context .. ": serializable body is missing its data")
			end
			local x = bodyData[BODY_DATA_POSITION_X]
			local y = bodyData[BODY_DATA_POSITION_Y]
			local vx = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
			local vy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
			local rotation = bodyData[BODY_DATA_ROTATION]
			local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
			if
				not isNumber(x)
				or not isNumber(y)
				or not isNumber(vx)
				or not isNumber(vy)
				or not isNumber(rotation)
				or not isNumber(angularVelocity)
			then
				fail(context .. ": one or more numeric state fields are not finite numbers")
			end
			bodyRecords[#bodyRecords + 1] = {
				id = bodyID,
				bodyType = bodyData[BODY_DATA_TYPE],
				x = x,
				y = y,
				vx = vx,
				vy = vy,
				rotation = rotation,
				angularVelocity = angularVelocity,
				ccd = bodyData[BODY_DATA_CCD] == true,
				awake = bodyCache.awake == true,
				sleepTime = bodyCache.sleepTime or 0,
			}
		end
		envelope.bodies = bodyRecords
	end
	if serializerHasFlag(flags, 4) then
		local colliderIDs = {}
		for i = 1, #worldData.serializableColliderIDs do
			colliderIDs[#colliderIDs + 1] = worldData.serializableColliderIDs[i]
		end
		table_sort(colliderIDs)
		local colliderRecords = {}
		for index = 1, #colliderIDs do
			local colliderID = colliderIDs[index]
			local colliderData = worldData.collidersData[colliderID]
			local context = "collider " .. tostring(colliderID)
			if not colliderData then
				fail(context .. ": serializable collider is missing its data")
			end
			local owner = colliderData[COLLIDER_DATA_BODY]
			if serializerHasFlag(flags, 2) and owner and owner ~= 0 and not worldData.serializableBodiesSet[owner] then
				fail(context .. " references non-serializable body " .. tostring(owner))
			end
			local localX = colliderData[COLLIDER_DATA_LOCAL_X]
			local localY = colliderData[COLLIDER_DATA_LOCAL_Y]
			local localRotation = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
			if not isNumber(localX) or not isNumber(localY) or not isNumber(localRotation) then
				fail(context .. ": local transform must contain finite numbers")
			end
			local shape = colliderData[COLLIDER_DATA_SHAPE]
			local materialID = colliderData[COLLIDER_DATA_MATERIAL]
			local materialRecord
			if materialID == 0 then
				if shape ~= TLP2D_Shape_Type_None then
					fail(context .. ": has no material; assign one with World.setColliderMaterial before serializing")
				end
				materialRecord = 0
			else
				local materialData = materials[materialID]
				if not materialData then
					fail(context .. ": unknown material id " .. tostring(materialID))
				end
				materialRecord = materialData.name
			end
			local exportedShapeData = serializerExportShape(shape, colliderData[COLLIDER_DATA_SHAPE_DATA], context)
			local layerMask = physicsInternal.layerCloneMask(colliderData[COLLIDER_DATA_LAYER_MASK])
			colliderRecords[#colliderRecords + 1] = {
				id = colliderID,
				bodyID = colliderData[COLLIDER_DATA_BODY],
				localX = localX,
				localY = localY,
				localRotation = localRotation,
				shape = shape,
				shapeData = exportedShapeData,
				material = materialRecord,
				layerMask = layerMask,
				serializable = true,
			}
		end
		envelope.colliders = colliderRecords
	end
	if serializerHasFlag(flags, 8) then
		local triggerIDs = {}
		for i = 1, #worldData.serializableTriggerIDs do
			triggerIDs[#triggerIDs + 1] = worldData.serializableTriggerIDs[i]
		end
		table_sort(triggerIDs)
		local triggerRecords = {}
		for index = 1, #triggerIDs do
			local triggerID = triggerIDs[index]
			local triggerData = worldData.triggersData[triggerID]
			local context = "trigger " .. tostring(triggerID)
			if not triggerData then
				fail(context .. ": serializable trigger is missing its data")
			end
			local owner = triggerData[TRIGGER_DATA_BODY]
			if serializerHasFlag(flags, 2) and owner and owner ~= 0 and not worldData.serializableBodiesSet[owner] then
				fail(context .. " references non-serializable body " .. tostring(owner))
			end
			local localX = triggerData[TRIGGER_DATA_LOCAL_X]
			local localY = triggerData[TRIGGER_DATA_LOCAL_Y]
			local localRotation = triggerData[TRIGGER_DATA_LOCAL_ROTATION]
			if not isNumber(localX) or not isNumber(localY) or not isNumber(localRotation) then
				fail(context .. ": local transform must contain finite numbers")
			end
			local shape = triggerData[TRIGGER_DATA_SHAPE]
			local exportedShapeData = serializerExportShape(shape, triggerData[TRIGGER_DATA_SHAPE_DATA], context)
			local layerMask = physicsInternal.layerCloneMask(triggerData[TRIGGER_DATA_LAYER_MASK])
			triggerRecords[#triggerRecords + 1] = {
				id = triggerID,
				bodyID = triggerData[TRIGGER_DATA_BODY],
				localX = localX,
				localY = localY,
				localRotation = localRotation,
				shape = shape,
				shapeData = exportedShapeData,
				layerMask = layerMask,
				serializable = true,
			}
		end
		envelope.triggers = triggerRecords
	end
	if serializerHasFlag(flags, 16) then
		local jointIDs = {}
		for i = 1, #worldData.jointIDs do
			jointIDs[#jointIDs + 1] = worldData.jointIDs[i]
		end
		table_sort(jointIDs)
		local jointRecords = {}
		local serialBodiesSet = worldData.serializableBodiesSet
		local hasBodiesFlag = serializerHasFlag(flags, 2)
		for index = 1, #jointIDs do
			local jointID = jointIDs[index]
			local joint = worldData.jointsData[jointID]
			local context = "joint " .. tostring(jointID)
			if not joint then
				fail(context .. ": joint is missing its data")
			end
			if hasBodiesFlag then
				if joint.bodyID1 ~= 0 and not serialBodiesSet[joint.bodyID1] then
					fail(context .. " references non-serializable body " .. tostring(joint.bodyID1))
				end
				if joint.bodyID2 ~= 0 and not serialBodiesSet[joint.bodyID2] then
					fail(context .. " references non-serializable body " .. tostring(joint.bodyID2))
				end
			end
			local okExport, record = pcall(jointInternal.exportRecord, joint, context)
			if not okExport then
				fail(tostring(record))
			end
			jointRecords[#jointRecords + 1] = record
		end
		envelope.joints = jointRecords
	end
	if serializerHasFlag(flags, 1) then
		local boundary
		if worldData.boundary then
			boundary = { worldData.boundary[1], worldData.boundary[2], worldData.boundary[3], worldData.boundary[4] }
		end
		envelope.world = {
			velocityIterations = worldData.iterations,
			positionIterations = worldData.positionIterations,
			positionCorrection = worldData.positionCorrection,
			penetrationSlop = worldData.penetrationSlop,
			restitutionThreshold = worldData.restitutionThreshold,
			subSteps = worldData.subSteps,
			fixedStep = worldData.fixedStep or false,
			maxSubSteps = worldData.maxSubSteps,
			accumulator = worldData.accumulator,
			gravityX = worldData.gravityX,
			gravityY = worldData.gravityY,
			sleepingEnabled = worldData.sleepingEnabled == true,
			sleepingStayEvents = worldData.sleepingStayEvents == true,
			sleepLinearThreshold = worldData.sleepLinearThreshold,
			sleepAngularThreshold = worldData.sleepAngularThreshold,
			sleepTimeThreshold = worldData.sleepTimeThreshold,
			boundary = boundary,
			gridSize = worldData.spatialHashMap:getGridSize(),
			maximumCells = worldData.spatialHashMap:getMaximumCells(),
			broadphase = worldData.broadphase,
		}
	end
	return envelope
end

local function serializerCheckEnvelope(envelope)
	if type(envelope) ~= "table" then
		error("serialized data must contain a table envelope", 0)
	end
	local flags = envelope.flags
	local version = envelope.version
	if version ~= 2 and version ~= 3 then
		error("unsupported serialized data version " .. tostring(envelope.version), 0)
	end
	local maxFlags = version == 2 and 15 or 31
	if not isInteger(flags) or flags < 0 or flags > maxFlags then
		error("serialized flags must be an integer between 0 and " .. tostring(maxFlags), 0)
	end
	if not isInteger(envelope.latestBodyID) or envelope.latestBodyID < 0 then
		error("serialized latestBodyID must be a non-negative integer", 0)
	end
	if not isInteger(envelope.latestColliderID) or envelope.latestColliderID < 0 then
		error("serialized latestColliderID must be a non-negative integer", 0)
	end
	if not isInteger(envelope.latestTriggerID) or envelope.latestTriggerID < 0 then
		error("serialized latestTriggerID must be a non-negative integer", 0)
	end
	if version == 3 then
		if not isInteger(envelope.latestJointID) or envelope.latestJointID < 0 then
			error("serialized latestJointID must be a non-negative integer", 0)
		end
	elseif envelope.latestJointID ~= nil then
		error("serialized latestJointID requires version 3 data", 0)
	end
	if serializerHasFlag(flags, 1) then
		if type(envelope.world) ~= "table" then
			error("serialized world settings must be a table", 0)
		end
	elseif envelope.world ~= nil then
		error("serialized world settings are present but the World flag is unset", 0)
	end
	local lists = { "bodies", "colliders", "triggers", "joints" }
	local bits = { 2, 4, 8, 16 }
	for l = 1, 4 do
		local list = envelope[lists[l]]
		if serializerHasFlag(flags, bits[l]) then
			if type(list) ~= "table" then
				error("serialized " .. lists[l] .. " must be an array", 0)
			end
			local count = 0
			for key in pairs(list) do
				if not isInteger(key) or key < 1 then
					error("serialized " .. lists[l] .. " must be an array", 0)
				end
				count = count + 1
			end
			if count ~= #list then
				error("serialized " .. lists[l] .. " array is sparse", 0)
			end
		elseif list ~= nil then
			error("serialized " .. lists[l] .. " are present but their flag is unset", 0)
		end
	end
	return envelope
end

local function serializerUseDefault()
	TLP2D.Serializer.type = "Default"
	physicsInternal.serializerEncodeWorld = function(worldData, flags)
		return utilsEncodeLiteral(serializerBuildWorldEnvelope(worldData, flags))
	end
	physicsInternal.serializerDecodeWorld = function(buffer)
		if type(buffer) ~= "string" then
			error("serialized buffer must be a string", 0)
		end
		local ok, envelope = pcall(utilsParseLiteral, buffer)
		if not ok then
			error("malformed serialized data: " .. tostring(envelope), 0)
		end
		return serializerCheckEnvelope(envelope)
	end
end

local function serializerUseLJBuffer(encode, decode)
	TLP2D.Serializer.type = "LJBuffer"
	physicsInternal.serializerEncodeWorld = function(worldData, flags)
		return encode(serializerBuildWorldEnvelope(worldData, flags))
	end
	physicsInternal.serializerDecodeWorld = function(buffer)
		if type(buffer) ~= "string" then
			error("serialized buffer must be a string", 0)
		end
		local okDecode, tbl = pcall(decode, buffer)
		if not okDecode or type(tbl) ~= "table" then
			error("failed to deserialize buffer: " .. tostring(tbl), 0)
		end
		return serializerCheckEnvelope(tbl)
	end
end

if env == "LuaJIT-WOS" then
	local ok, LJBuffer = pcall(require, "system.utils.serial.LJBuffer")
	if
		ok
		and type(LJBuffer) == "table"
		and type(LJBuffer.encode) == "function"
		and type(LJBuffer.decode) == "function"
	then
		local encode, decode = LJBuffer.encode, LJBuffer.decode
		serializerUseLJBuffer(encode, decode)
	else
		serializerUseDefault()
	end
elseif env == "LuaJIT" then
	local ok, stringBuffer = pcall(require, "string.buffer")
	if
		ok
		and type(stringBuffer) == "table"
		and type(stringBuffer.encode) == "function"
		and type(stringBuffer.decode) == "function"
	then
		local encode, decode = stringBuffer.encode, stringBuffer.decode
		serializerUseLJBuffer(encode, decode)
	else
		serializerUseDefault()
	end
else
	serializerUseDefault()
end

--- Validate an optional WorldFlags argument and return the default 31 when nil.
--- This internal helper lives on physicsInternal so it is not a public member.
function physicsInternal.serializerValidateFlags(flags, argIndex, level)
	if flags == nil then
		return 31
	end
	if type(flags) ~= "number" or not isInteger(flags) or flags < 0 or flags > 31 then
		error(string_format("bad argument #%d 'flags': integer between 0 and 31 expected", argIndex), level + 1)
	end
	return flags
end

--- Return true when every bit in mask is set in flags (flags are 0..31).
physicsInternal.serializerHasFlag = serializerHasFlag

--#endregion
--#region World

-- Private world state and helpers live on this local table, never on the public
-- TLP2D.World module. This keeps helper calls out of the public surface and
-- avoids adding top-level locals to the Lua 5.1 main chunk.
local worldInternal = { latestID = 0, worlds = {} }

--#region Event
--- Event callbacks invoked once per physics substep after collision, trigger
--- and sleep resolution. Replace any field with your own function; restoring
--- the original empty function (or another non-function) disables dispatch.
---@class TLP2D.Event
---@field colliderBegin fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field collider fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field colliderEnd fun(worldID: TLP2D.WorldID, bodyID1: TLP2D.BodyID, colliderID1: integer, bodyID2: TLP2D.BodyID, colliderID2: integer)
---@field triggerBegin fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field trigger fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field triggerEnd fun(worldID: TLP2D.WorldID, triggerBodyID: TLP2D.BodyID, triggerID: integer, otherBodyID: TLP2D.BodyID, colliderID: integer)
---@field bodyAwake fun(worldID: TLP2D.WorldID, bodyID: TLP2D.BodyID)
---@field bodySleep fun(worldID: TLP2D.WorldID, bodyID: TLP2D.BodyID)
TLP2D.Event = {}

do
	TLP2D.Event = {
		colliderBegin = TLP2D_Utils_emptyFunction,
		collider = TLP2D_Utils_emptyFunction,
		colliderEnd = TLP2D_Utils_emptyFunction,
		triggerBegin = TLP2D_Utils_emptyFunction,
		trigger = TLP2D_Utils_emptyFunction,
		triggerEnd = TLP2D_Utils_emptyFunction,
		bodyAwake = TLP2D_Utils_emptyFunction,
		bodySleep = TLP2D_Utils_emptyFunction,
	}
	local Event = TLP2D.Event
	local Collision = TLP2D.Collision
	local maskOverlap = physicsInternal.layerMaskOverlap

	-- A host can supply category-vs-mask logic. A nil decision delegates to
	-- the engine's original symmetric mask intersection.
	function physicsInternal.pairAllowed(worldData, kind, a, b, maskA, maskB)
		local filter = worldData.collisionFilter
		if filter then
			local decision = filter(worldData.id, kind, a, b)
			if decision ~= nil then
				return decision == true
			end
		end
		return maskOverlap(maskA, maskB)
	end
	local colliderEnsureTransform = physicsInternal.colliderEnsureTransform
	local colliderIsAttachedShaped = physicsInternal.colliderIsAttachedShaped
	local triggerEnsureTransform = physicsInternal.triggerEnsureTransform
	local triggerIsAttachedShaped = physicsInternal.triggerIsAttachedShaped
	local dynTreeQueryInto = physicsInternal.dynTreeQueryInto
	local spatialHashMapQueryInto = physicsInternal.spatialHashMapQueryInto

	local function newState()
		return {
			colliderPairsCache = {},
			colliderPairsList = {},
			triggerPairsCache = {},
			triggerPairsList = {},
			colliderBegin = {},
			colliderStay = {},
			colliderEnd = {},
			triggerBegin = {},
			triggerStay = {},
			triggerEnd = {},
			bodyTransitions = {},
		}
	end

	local function clearList(list)
		for i = #list, 1, -1 do
			list[i] = nil
		end
	end

	local function resetColliderState(state)
		state.colliderPairsCache = {}
		state.colliderPairsList = {}
		clearList(state.colliderBegin)
		clearList(state.colliderStay)
		clearList(state.colliderEnd)
	end

	local function resetTriggerState(state)
		state.triggerPairsCache = {}
		state.triggerPairsList = {}
		clearList(state.triggerBegin)
		clearList(state.triggerStay)
		clearList(state.triggerEnd)
	end

	local function compareCollider(a, b)
		if a.id1 ~= b.id1 then
			return a.id1 < b.id1
		end
		return a.id2 < b.id2
	end

	local function compareTrigger(a, b)
		if a.triggerID ~= b.triggerID then
			return a.triggerID < b.triggerID
		end
		return a.colliderID < b.colliderID
	end

	local function sortList(list, compare)
		if #list > 1 then
			table_sort(list, compare)
		end
	end

	local function callbackEnabled(callback)
		return type(callback) == "function" and callback ~= TLP2D_Utils_emptyFunction
	end

	local function bodyAwakeForStay(worldData, bodyID)
		if bodyID == 0 then
			return false
		end
		local bodyData = worldData.bodiesData[bodyID]
		if not bodyData or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		local cache = worldData.bodyCaches[bodyID]
		return cache ~= nil and cache.awake == true
	end

	local function shouldEmitStay(worldData, bodyID1, bodyID2)
		if worldData.sleepingStayEvents == true then
			return true
		end
		return bodyAwakeForStay(worldData, bodyID1) or bodyAwakeForStay(worldData, bodyID2)
	end

	local function dispatchBodyTransitions(worldData, state)
		local list = state.bodyTransitions
		local i = 1
		-- Positive IDs denote waking, negative IDs sleeping. A callback may
		-- append another transition and it belongs at the end of this queue.
		while i <= #list do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local transition = list[i]
			local id = math_abs(transition)
			local callback = transition > 0 and Event.bodyAwake or Event.bodySleep
			local data = worldData.bodiesData[id]
			if callbackEnabled(callback) and data and data[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
				callback(worldData.id, id)
			end
			i = i + 1
		end
		clearList(list)
	end

	local function removeColliderPairRecord(state, record)
		local pairsCache, pairsList = state.colliderPairsCache, state.colliderPairsList
		local inner = pairsCache[record.id1]
		if inner and inner[record.id2] == record then
			inner[record.id2] = nil
		end
		local pos = record.pairsIndex
		if pos and pairsList[pos] == record then
			local last = pairsList[#pairsList]
			pairsList[pos] = last
			pairsList[#pairsList] = nil
			if last ~= record then
				last.pairsIndex = pos
			end
		else
			for i = #pairsList, 1, -1 do
				if pairsList[i] == record then
					local last = pairsList[#pairsList]
					pairsList[i] = last
					pairsList[#pairsList] = nil
					if last ~= record then
						last.pairsIndex = i
					end
					break
				end
			end
		end
		record.pairsIndex = nil
	end

	local function queueColliderEndRecord(state, record)
		if callbackEnabled(Event.colliderEnd) then
			state.colliderEnd[#state.colliderEnd + 1] = record
		end
	end

	local function eventColliderContactRemoved(worldData, contact)
		local state = worldData.event
		if not state then
			return
		end
		local id1, id2 = contact.colliderID1, contact.colliderID2
		if id1 > id2 then
			id1, id2 = id2, id1
		end
		local inner = state.colliderPairsCache[id1]
		local record = inner and inner[id2]
		if record then
			removeColliderPairRecord(state, record)
			queueColliderEndRecord(state, record)
		end
	end

	local function eventColliderReset(worldData)
		local state = worldData.event
		if not state then
			return
		end
		local pairsList = state.colliderPairsList
		for i = 1, #pairsList do
			local record = pairsList[i]
			record.pairsIndex = nil
			queueColliderEndRecord(state, record)
		end
		state.colliderPairsCache = {}
		state.colliderPairsList = {}
	end

	local function detectColliderEvents(worldData, state, stepIndex)
		local beginList, stayList = state.colliderBegin, state.colliderStay
		clearList(beginList)
		clearList(stayList)
		local pairsCache, pairsList = state.colliderPairsCache, state.colliderPairsList
		local contacts = worldData.activeContactRecords
		if worldData.sleepingStayEvents or not contacts then
			contacts = worldData.contacts
		end
		for i = 1, #contacts do
			local contact = contacts[i]
			if contact and contact.active then
				local id1, id2 = contact.colliderID1, contact.colliderID2
				local bodyID1, bodyID2 = contact.bodyID1, contact.bodyID2
				if id1 > id2 then
					id1, id2 = id2, id1
					bodyID1, bodyID2 = bodyID2, bodyID1
				end
				local inner = pairsCache[id1]
				if not inner then
					inner = {}
					pairsCache[id1] = inner
				end
				local record = inner[id2]
				if not record then
					record = {
						id1 = id1,
						id2 = id2,
						bodyID1 = bodyID1,
						bodyID2 = bodyID2,
						seenStep = stepIndex,
					}
					inner[id2] = record
					local count = #pairsList + 1
					pairsList[count] = record
					record.pairsIndex = count
					beginList[#beginList + 1] = record
				elseif record.seenStep ~= stepIndex then
					record.seenStep = stepIndex
					record.bodyID1 = bodyID1
					record.bodyID2 = bodyID2
					if shouldEmitStay(worldData, bodyID1, bodyID2) then
						stayList[#stayList + 1] = record
					end
				end
			end
		end
		sortList(beginList, compareCollider)
		sortList(stayList, compareCollider)
		sortList(state.colliderEnd, compareCollider)
	end

	local function shapesOverlap(triggerShape, triggerShapeData, triggerCache, colliderData, colliderCache)
		local colliderShape = colliderData[COLLIDER_DATA_SHAPE]
		local colliderShapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		return physicsInternal.strictShapeOverlap(
			triggerShape,
			triggerShapeData,
			triggerCache,
			colliderShape,
			colliderShapeData,
			colliderCache
		)
	end

	local function tryTriggerCandidate(
		worldData,
		state,
		stepIndex,
		triggerID,
		triggerBodyID,
		triggerMask,
		triggerShape,
		triggerShapeData,
		triggerCache,
		triggerAABB,
		colliderID
	)
		local colliderData = worldData.collidersData[colliderID]
		local colliderCache = worldData.colliderCaches[colliderID]
		if not colliderData or not colliderCache then
			return
		end
		if not colliderIsAttachedShaped(colliderData, colliderCache) then
			return
		end
		local otherBodyID = colliderData[COLLIDER_DATA_BODY]
		if otherBodyID == triggerBodyID then
			return
		end
		if
			not physicsInternal.pairAllowed(
				worldData,
				"trigger",
				triggerID,
				colliderID,
				triggerMask,
				colliderData[COLLIDER_DATA_LAYER_MASK]
			)
		then
			return
		end
		local pairsCache = state.triggerPairsCache
		local inner = pairsCache[triggerID]
		local existing = inner and inner[colliderID] or nil
		if existing and existing.seenStep == stepIndex then
			return
		end
		local colliderAABB = colliderEnsureTransform(colliderData, colliderCache)
		if not Collision.checkAABB(triggerAABB, colliderAABB) then
			return
		end
		if not shapesOverlap(triggerShape, triggerShapeData, triggerCache, colliderData, colliderCache) then
			return
		end
		if not inner then
			inner = {}
			pairsCache[triggerID] = inner
		end
		if existing then
			existing.seenStep = stepIndex
			existing.triggerBodyID = triggerBodyID
			existing.bodyID = otherBodyID
			if shouldEmitStay(worldData, triggerBodyID, otherBodyID) then
				local stayList = state.triggerStay
				stayList[#stayList + 1] = existing
			end
		else
			local record = {
				triggerID = triggerID,
				colliderID = colliderID,
				triggerBodyID = triggerBodyID,
				bodyID = otherBodyID,
				seenStep = stepIndex,
			}
			inner[colliderID] = record
			local pairsList = state.triggerPairsList
			pairsList[#pairsList + 1] = record
			local beginList = state.triggerBegin
			beginList[#beginList + 1] = record
		end
	end

	local function detectTriggerEvents(worldData, state, stepIndex)
		local beginList, stayList, endList = state.triggerBegin, state.triggerStay, state.triggerEnd
		clearList(beginList)
		clearList(stayList)
		clearList(endList)
		worldInternal.syncDirtyColliders(worldData)
		local triggerIDs = worldData.triggerIDs
		local triggersData = worldData.triggersData
		local triggerCaches = worldData.triggerCaches
		local broadphaseTree = worldData.broadphaseTree
		local spatialHashMap = worldData.spatialHashMap
		local queryStack = worldData.queryStack
		local queryResults = worldData.queryResults
		local spatialQueryScratch = worldData.spatialQueryScratch
		for i = 1, #triggerIDs do
			local triggerID = triggerIDs[i]
			local triggerData = triggersData[triggerID]
			local triggerCache = triggerCaches[triggerID]
			if triggerData and triggerCache and triggerIsAttachedShaped(triggerData, triggerCache) then
				local aabb = triggerEnsureTransform(triggerData, triggerCache)
				local minX, minY, maxX, maxY = aabb[1], aabb[2], aabb[3], aabb[4]
				local triggerBodyID = triggerData[TRIGGER_DATA_BODY]
				local triggerMask = triggerData[TRIGGER_DATA_LAYER_MASK]
				local triggerShape = triggerData[TRIGGER_DATA_SHAPE]
				local triggerShapeData = triggerData[TRIGGER_DATA_SHAPE_DATA]
				local count = dynTreeQueryInto(broadphaseTree, minX, minY, maxX, maxY, queryStack, queryResults)
				for c = 1, count do
					tryTriggerCandidate(
						worldData,
						state,
						stepIndex,
						triggerID,
						triggerBodyID,
						triggerMask,
						triggerShape,
						triggerShapeData,
						triggerCache,
						aabb,
						queryResults[c].customData
					)
					queryResults[c] = nil
				end
				count =
					spatialHashMapQueryInto(spatialHashMap, minX, minY, maxX, maxY, spatialQueryScratch, queryResults)
				for c = 1, count do
					tryTriggerCandidate(
						worldData,
						state,
						stepIndex,
						triggerID,
						triggerBodyID,
						triggerMask,
						triggerShape,
						triggerShapeData,
						triggerCache,
						aabb,
						queryResults[c].customData
					)
					queryResults[c] = nil
				end
			end
		end
		local pairsList = state.triggerPairsList
		local pairsCache = state.triggerPairsCache
		for i = #pairsList, 1, -1 do
			local record = pairsList[i]
			if record.seenStep ~= stepIndex then
				endList[#endList + 1] = record
				local inner = pairsCache[record.triggerID]
				if inner then
					inner[record.colliderID] = nil
				end
				pairsList[i] = pairsList[#pairsList]
				pairsList[#pairsList] = nil
			end
		end
		sortList(beginList, compareTrigger)
		sortList(stayList, compareTrigger)
		sortList(endList, compareTrigger)
	end

	local function dispatchColliderList(worldData, state, list, field)
		local count = #list
		if count == 0 then
			return
		end
		for i = 1, count do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local callback = Event[field]
			if callbackEnabled(callback) then
				local record = list[i]
				local colliderData1 = worldData.collidersData[record.id1]
				local colliderData2 = worldData.collidersData[record.id2]
				-- End is a snapshot of the removed pair. Begin and stay require live bindings.
				if
					field == "colliderEnd"
					or (
						colliderData1
						and colliderData2
						and colliderData1[COLLIDER_DATA_BODY] == record.bodyID1
						and colliderData2[COLLIDER_DATA_BODY] == record.bodyID2
					)
				then
					callback(worldData.id, record.bodyID1, record.id1, record.bodyID2, record.id2)
				end
			end
		end
	end

	local function dispatchTriggerList(worldData, state, list, field)
		local count = #list
		if count == 0 then
			return
		end
		for i = 1, count do
			if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
				return
			end
			local callback = Event[field]
			if callbackEnabled(callback) then
				local record = list[i]
				local triggerData = worldData.triggersData[record.triggerID]
				local colliderData = worldData.collidersData[record.colliderID]
				if
					triggerData
					and colliderData
					and triggerData[TRIGGER_DATA_BODY] == record.triggerBodyID
					and colliderData[COLLIDER_DATA_BODY] == record.bodyID
				then
					callback(worldData.id, record.triggerBodyID, record.triggerID, record.bodyID, record.colliderID)
				end
			end
		end
	end

	local function step(worldData)
		local state = worldData.event
		if not state then
			return
		end
		local stepIndex = worldData.stepIndex
		if state.bodyTransitions[1] then
			dispatchBodyTransitions(worldData, state)
		end
		if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
			return
		end
		local colliderEnabled = callbackEnabled(Event.colliderBegin)
			or callbackEnabled(Event.collider)
			or callbackEnabled(Event.colliderEnd)
		if colliderEnabled then
			detectColliderEvents(worldData, state, stepIndex)
			dispatchColliderList(worldData, state, state.colliderBegin, "colliderBegin")
			dispatchColliderList(worldData, state, state.colliderStay, "collider")
			dispatchColliderList(worldData, state, state.colliderEnd, "colliderEnd")
			clearList(state.colliderEnd)
		elseif state.colliderPairsList[1] ~= nil then
			resetColliderState(state)
		end
		if worldData.event ~= state or worldInternal.worlds[worldData.id] == nil then
			return
		end
		local triggerEnabled = callbackEnabled(Event.triggerBegin)
			or callbackEnabled(Event.trigger)
			or callbackEnabled(Event.triggerEnd)
		if triggerEnabled then
			detectTriggerEvents(worldData, state, stepIndex)
			dispatchTriggerList(worldData, state, state.triggerBegin, "triggerBegin")
			dispatchTriggerList(worldData, state, state.triggerStay, "trigger")
			dispatchTriggerList(worldData, state, state.triggerEnd, "triggerEnd")
		elseif state.triggerPairsList[1] ~= nil then
			resetTriggerState(state)
		end
	end

	physicsInternal.eventNewState = newState
	physicsInternal.eventStep = step
	physicsInternal.eventColliderContactRemoved = eventColliderContactRemoved
	physicsInternal.eventColliderReset = eventColliderReset
end
--#endregion

--- World module: creates independent physics worlds and exposes body, collider,
--- trigger, solver, timestep, sleep, boundary, spatial-hash and serialization APIs.
---@class TLP2D.World
TLP2D.World = {}

--- Default velocity-solver iterations per physics substep.
---@type integer
TLP2D.World.DefaultVelocityIterations = 8
--- Default number of equal physics substeps per advance (step/fixed tick).
---@type integer
TLP2D.World.DefaultSubSteps = 1
--- Default fixed timestep in seconds (1/60).
---@type number
TLP2D.World.DefaultFixedTimeStep = 1 / 60
--- Default maximum number of fixed steps executed by one tick call.
---@type integer
TLP2D.World.DefaultMaxSubSteps = 8
--- Default linear speed threshold below which a body counts as low-motion.
---@type number
TLP2D.World.DefaultSleepLinearThreshold = 0.05
--- Default angular speed threshold below which a body counts as low-motion.
---@type number
TLP2D.World.DefaultSleepAngularThreshold = 0.05
--- Default seconds of continuous low motion before an island sleeps.
---@type number
TLP2D.World.DefaultSleepTimeThreshold = 0.25
--- Default position-correction iterations per physics substep.
---@type integer
TLP2D.World.DefaultPositionIterations = 4
--- Default fraction of remaining penetration corrected per position iteration.
---@type number
TLP2D.World.DefaultPositionCorrection = 0.8
--- Default tolerated penetration depth for the position solver.
---@type number
TLP2D.World.DefaultPenetrationSlop = 0.005
--- Default approach-speed threshold below which restitution is suppressed.
---@type number
TLP2D.World.DefaultRestitutionThreshold = 0.5

function worldInternal.getDataOrError(worldID, extraLevel)
	local worldData = worldInternal.worlds[worldID]
	if worldData then
		return worldData
	end
	error(
		string_format("bad argument #1 'worldID': world %s is not a physics world", tostring(worldID)),
		3 + (extraLevel or 0)
	)
end

function worldInternal.queueBodySleepEvent(worldData, bodyID, awake)
	local state = worldData.event
	if not state then
		return
	end
	local list = state.bodyTransitions
	list[#list + 1] = awake and bodyID or -bodyID
end

function worldInternal.clearRecordList(list)
	if not list then
		return
	end
	for i = #list, 1, -1 do
		list[i] = nil
	end
end

function worldInternal.addAwakeBody(worldData, bodyID)
	local list = worldData.awakeDynamicBodyIDs
	local index = worldData.awakeDynamicIndex
	if not list then
		list = {}
		worldData.awakeDynamicBodyIDs = list
	end
	if not index then
		index = {}
		worldData.awakeDynamicIndex = index
	end
	if not index[bodyID] then
		local count = #list + 1
		list[count] = bodyID
		index[bodyID] = count
	end
end

function worldInternal.removeAwakeBody(worldData, bodyID)
	local index = worldData.awakeDynamicIndex
	local pos = index and index[bodyID]
	if not pos then
		return
	end
	local list = worldData.awakeDynamicBodyIDs
	local last = list[#list]
	list[pos] = last
	list[#list] = nil
	index[bodyID] = nil
	if last ~= bodyID then
		index[last] = pos
	end
end

function worldInternal.addMovingKinematic(worldData, bodyID)
	local list = worldData.movingKinematicBodyIDs
	local index = worldData.movingKinematicIndex
	if not list then
		list = {}
		worldData.movingKinematicBodyIDs = list
	end
	if not index then
		index = {}
		worldData.movingKinematicIndex = index
	end
	if not index[bodyID] then
		local count = #list + 1
		list[count] = bodyID
		index[bodyID] = count
	end
end

function worldInternal.removeMovingKinematic(worldData, bodyID)
	local index = worldData.movingKinematicIndex
	local pos = index and index[bodyID]
	if not pos then
		return
	end
	local list = worldData.movingKinematicBodyIDs
	local last = list[#list]
	list[pos] = last
	list[#list] = nil
	index[bodyID] = nil
	if last ~= bodyID then
		index[last] = pos
	end
end

function worldInternal.updateKinematicMotion(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	if not bodyData or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Kinematic then
		return
	end
	if
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
		or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
		or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
	then
		worldInternal.addMovingKinematic(worldData, bodyID)
	else
		worldInternal.removeMovingKinematic(worldData, bodyID)
	end
end

function worldInternal.markPendingForce(worldData, bodyID)
	local set = worldData.pendingForceSet
	local list = worldData.pendingForceBodyIDs
	if not set then
		set = {}
		worldData.pendingForceSet = set
	end
	if not list then
		list = {}
		worldData.pendingForceBodyIDs = list
	end
	if not set[bodyID] then
		set[bodyID] = true
		list[#list + 1] = bodyID
	end
end

function worldInternal.removePendingForce(worldData, bodyID)
	local set = worldData.pendingForceSet
	if not set or not set[bodyID] then
		return
	end
	set[bodyID] = nil
	local list = worldData.pendingForceBodyIDs
	for i = #list, 1, -1 do
		if list[i] == bodyID then
			list[i] = list[#list]
			list[#list] = nil
			break
		end
	end
end

function worldInternal.markSleepingBodyContacts(worldData, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyCache then
		return
	end
	local colliderIDs = bodyCache.colliderIDs
	local colliderCaches = worldData.colliderCaches
	for i = 1, #colliderIDs do
		local colliderCache = colliderCaches[colliderIDs[i]]
		local contacts = colliderCache and colliderCache.contactList
		if contacts then
			for k = 1, #contacts do
				local contact = contacts[k]
				if contact.active then
					local bodyData1, bodyData2 = contact.bodyData1, contact.bodyData2
					local cache1, cache2 = contact.cache1, contact.cache2
					local awake1 = bodyData1 and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache1.awake
					local awake2 = bodyData2 and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache2.awake
					if not awake1 and not awake2 then
						contact.solve = false
					end
				end
			end
		end
	end
	local jointIDs = bodyCache.jointIDs
	local jointsData = worldData.jointsData
	if jointsData and jointIDs then
		for i = 1, #jointIDs do
			local joint = jointsData[jointIDs[i]]
			if joint then
				local bodyData1 = joint.bodyID1 ~= 0 and worldData.bodiesData[joint.bodyID1] or nil
				local bodyData2 = joint.bodyID2 ~= 0 and worldData.bodiesData[joint.bodyID2] or nil
				local cache1 = joint.bodyID1 ~= 0 and worldData.bodyCaches[joint.bodyID1] or nil
				local cache2 = joint.bodyID2 ~= 0 and worldData.bodyCaches[joint.bodyID2] or nil
				local awake1 = bodyData1
					and bodyData1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
					and cache1
					and cache1.awake
				local awake2 = bodyData2
					and bodyData2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
					and cache2
					and cache2.awake
				if not awake1 and not awake2 then
					joint.solve = false
					joint.lastSolvedStep = -1
				end
			end
		end
	end
end

function worldInternal.wakeBodyCache(bodyCache)
	bodyCache.awake = true
	bodyCache.sleepTime = 0
end

--- Wake a dynamic body by ID, queueing Event.bodyAwake only on a real
--- asleep -> awake transition. Returns true when the body was woken.
function worldInternal.wakeBodyByID(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return false
	end
	if bodyCache.awake ~= true then
		bodyCache.awake = true
		bodyCache.sleepTime = 0
		worldInternal.addAwakeBody(worldData, bodyID)
		worldInternal.queueBodySleepEvent(worldData, bodyID, true)
	else
		bodyCache.sleepTime = 0
		worldInternal.addAwakeBody(worldData, bodyID)
	end
	return true
end

--- Put a dynamic body to sleep by ID. Queues Event.bodySleep only when it was
--- awake before. When zeroVelocity is true its velocities are zeroed.
function worldInternal.sleepBodyByID(worldData, bodyID, zeroVelocity)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return false
	end
	if bodyCache.awake == true then
		bodyCache.awake = false
		bodyCache.sleepTime = 0
		worldInternal.removeAwakeBody(worldData, bodyID)
		worldInternal.queueBodySleepEvent(worldData, bodyID, false)
	else
		worldInternal.removeAwakeBody(worldData, bodyID)
		bodyCache.sleepTime = 0
	end
	worldInternal.markSleepingBodyContacts(worldData, bodyID)
	if zeroVelocity then
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = 0
	end
	return true
end

function worldInternal.wakeBody(worldData, bodyID)
	return worldInternal.wakeBodyByID(worldData, bodyID)
end

function worldInternal.wakeAllDynamic(worldData)
	local dynamicBodyIDs = worldData.dynamicBodyIDs
	if not dynamicBodyIDs then
		return
	end
	for i = 1, #dynamicBodyIDs do
		worldInternal.wakeBodyByID(worldData, dynamicBodyIDs[i])
	end
end

function worldInternal.wakeBodyOrAll(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeBodyByID(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Collect the dynamic bodies connected to bodyID through active contacts and
--- joints. For an awake dynamic target this returns an empty set: its island is
--- already awake by the per-step island union, so wake propagation is skipped.
function worldInternal.collectBodyWakeIsland(worldData, bodyID)
	local wake = {}
	local bodiesData = worldData.bodiesData
	local bodyData = bodiesData[bodyID]
	if not bodyData then
		return wake
	end
	local bodyType = bodyData[BODY_DATA_TYPE]
	if bodyType == TLP2D_Body_Type_Dynamic then
		local cache = worldData.bodyCaches[bodyID]
		if cache and cache.awake == true then
			return wake
		end
	elseif bodyType ~= TLP2D_Body_Type_Static and bodyType ~= TLP2D_Body_Type_Kinematic then
		return wake
	end
	local function addDynamic(id)
		if id == 0 or wake[id] then
			return false
		end
		local data = bodiesData[id]
		if not data or data[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		wake[id] = true
		return true
	end
	if bodyType == TLP2D_Body_Type_Dynamic then
		addDynamic(bodyID)
	else
		local cache = worldData.bodyCaches[bodyID]
		local colliderIDs = cache and cache.colliderIDs
		if colliderIDs then
			for i = 1, #colliderIDs do
				local cid = colliderIDs[i]
				local colliderData = worldData.collidersData[cid]
				local colliderCache = worldData.colliderCaches[cid]
				if
					colliderData
					and colliderCache
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
					worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
				end
			end
		end
	end
	local contacts = worldData.contacts
	local jointsData = worldData.jointsData
	local jointIDs = worldData.jointIDs
	if bodyType ~= TLP2D_Body_Type_Dynamic then
		for i = 1, #contacts do
			local contact = contacts[i]
			if contact.bodyID1 == bodyID then
				addDynamic(contact.bodyID2)
			elseif contact.bodyID2 == bodyID then
				addDynamic(contact.bodyID1)
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					if joint.bodyID1 == bodyID then
						addDynamic(joint.bodyID2)
					elseif joint.bodyID2 == bodyID then
						addDynamic(joint.bodyID1)
					end
				end
			end
		end
	end
	local changed = true
	while changed do
		changed = false
		for i = 1, #contacts do
			local contact = contacts[i]
			local b1, b2 = contact.bodyID1, contact.bodyID2
			if wake[b1] then
				if addDynamic(b2) then
					changed = true
				end
			elseif wake[b2] then
				if addDynamic(b1) then
					changed = true
				end
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					local b1, b2 = joint.bodyID1, joint.bodyID2
					if wake[b1] then
						if addDynamic(b2) then
							changed = true
						end
					elseif wake[b2] then
						if addDynamic(b1) then
							changed = true
						end
					end
				end
			end
		end
	end
	return wake
end

--- Wake all dynamic bodies overlapping bodyID's current shaped colliders.
function worldInternal.collectBodyOverlapWake(worldData, bodyID)
	local wake = {}
	local cache = worldData.bodyCaches[bodyID]
	if not cache then
		return wake
	end
	local colliderIDs = cache.colliderIDs
	for i = 1, #colliderIDs do
		local cid = colliderIDs[i]
		local colliderData = worldData.collidersData[cid]
		local colliderCache = worldData.colliderCaches[cid]
		if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
		end
	end
	return wake
end

--- Prepare a wake set for a body pose mutation. Dynamic awake bodies skip the
--- graph scan; sleeping dynamics and static/kinematic bodies collect their
--- connected sleeping contact/joint island before contacts are reset.
function worldInternal.wakeForBodyMutation(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache then
		return {}, false
	end
	local needsOverlap = bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic or bodyCache.awake ~= true
	local wake = worldInternal.collectBodyWakeIsland(worldData, bodyID)
	return wake, needsOverlap
end

function worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
	worldInternal.wakeBodySet(worldData, wake)
	if needsOverlap then
		local overlapWake = worldInternal.collectBodyOverlapWake(worldData, bodyID)
		worldInternal.wakeBodySet(worldData, overlapWake)
	end
	worldInternal.wakeBodyByID(worldData, bodyID)
end

physicsInternal.wakeJointBodies = function(worldData, joint)
	local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
	if bodyID1 ~= 0 then
		worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID1))
		worldInternal.wakeBodyByID(worldData, bodyID1)
	end
	if bodyID2 ~= 0 then
		worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID2))
		worldInternal.wakeBodyByID(worldData, bodyID2)
	end
end

--- Wake a sleeping dynamic target's connected island before forces/impulses or
--- velocity edits. Already-awake bodies skip graph traversal.
function worldInternal.wakeForForce(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache or bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return
	end
	if bodyCache.awake ~= true then
		local wake = worldInternal.collectBodyWakeIsland(worldData, bodyID)
		worldInternal.wakeBodySet(worldData, wake)
	end
	worldInternal.wakeBodyByID(worldData, bodyID)
end

function worldInternal.markBodyMassDirty(bodyCache)
	bodyCache.needUpdateMass = true
	bodyCache.needUpdateAngularMass = true
end

function worldInternal.markBodyGeometryDirty(bodyCache)
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.markBodyMassDirty(bodyCache)
end

function worldInternal.resetContacts(worldData)
	if physicsInternal.eventColliderReset then
		physicsInternal.eventColliderReset(worldData)
	end
	local contacts = worldData.contacts
	if contacts then
		local colliderCaches = worldData.colliderCaches
		for i = 1, #contacts do
			local contact = contacts[i]
			contact.active = false
			contact.contactIndex = nil
			contact.colliderIndex1 = nil
			contact.colliderIndex2 = nil
			local cache1 = colliderCaches[contact.colliderID1]
			local cache2 = colliderCaches[contact.colliderID2]
			if cache1 then
				cache1.contactList = {}
			end
			if cache2 then
				cache2.contactList = {}
			end
		end
	end
	worldData.contacts = {}
	worldData.contactCache = {}
	worldData.freeContacts = {}
	worldInternal.clearRecordList(worldData.activeContactRecords)
	worldInternal.clearRecordList(worldData.solveContactRecords)
end

--- Collect dynamic body IDs whose colliders overlap an AABB in the current
--- broadphase (both structures are queried so hash, tree and hybrid modes work).
function worldInternal.collectOverlappingDynamicBodies(worldData, minX, minY, maxX, maxY, outSet)
	local collidersData = worldData.collidersData
	local bodiesData = worldData.bodiesData
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	local queryResults = worldData.queryResults
	local function addCollider(otherID)
		if not otherID then
			return
		end
		local otherData = collidersData[otherID]
		if not otherData then
			return
		end
		local otherBodyID = otherData[COLLIDER_DATA_BODY]
		if otherBodyID == 0 then
			return
		end
		local otherBody = bodiesData[otherBodyID]
		if otherBody and otherBody[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
			outSet[otherBodyID] = true
		end
	end
	if spatialHashMap then
		local count = physicsInternal.spatialHashMapQueryInto(
			spatialHashMap,
			minX,
			minY,
			maxX,
			maxY,
			worldData.spatialQueryScratch,
			queryResults
		)
		for c = 1, count do
			addCollider(queryResults[c].customData)
			queryResults[c] = nil
		end
	end
	if broadphaseTree then
		local count =
			physicsInternal.dynTreeQueryInto(broadphaseTree, minX, minY, maxX, maxY, worldData.queryStack, queryResults)
		for c = 1, count do
			addCollider(queryResults[c].customData)
			queryResults[c] = nil
		end
	end
end

--- Gather the dynamic contact/joint island touched by a collider before its
--- geometry or body binding changes. Must run before resetContacts clears the
--- contact graph. oldAABB is the collider's AABB before the mutation (if shaped).
function worldInternal.collectColliderWakeIsland(worldData, colliderID, bodyID, oldMinX, oldMinY, oldMaxX, oldMaxY)
	local wake = {}
	if bodyID == 0 then
		return wake
	end
	local bodiesData = worldData.bodiesData
	local owner = bodiesData[bodyID]
	if not owner then
		return wake
	end
	local function addBody(id)
		if id == 0 or wake[id] then
			return false
		end
		local data = bodiesData[id]
		if not data or data[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return false
		end
		wake[id] = true
		return true
	end
	addBody(bodyID)
	local contacts = worldData.contacts
	for i = 1, #contacts do
		local contact = contacts[i]
		if
			contact.colliderID1 == colliderID
			or contact.colliderID2 == colliderID
			or (
				owner[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				and (contact.bodyID1 == bodyID or contact.bodyID2 == bodyID)
			)
		then
			addBody(contact.bodyID1)
			addBody(contact.bodyID2)
		end
	end
	if oldMinX and oldMinY and oldMaxX and oldMaxY then
		worldInternal.collectOverlappingDynamicBodies(worldData, oldMinX, oldMinY, oldMaxX, oldMaxY, wake)
	end
	local changed = true
	local jointsData = worldData.jointsData
	local jointIDs = worldData.jointIDs
	while changed do
		changed = false
		for i = 1, #contacts do
			local contact = contacts[i]
			local b1, b2 = contact.bodyID1, contact.bodyID2
			if wake[b1] then
				if addBody(b2) then
					changed = true
				end
			elseif wake[b2] then
				if addBody(b1) then
					changed = true
				end
			end
		end
		if jointsData and jointIDs then
			for j = 1, #jointIDs do
				local joint = jointsData[jointIDs[j]]
				if joint then
					local b1, b2 = joint.bodyID1, joint.bodyID2
					if wake[b1] then
						if addBody(b2) then
							changed = true
						end
					elseif wake[b2] then
						if addBody(b1) then
							changed = true
						end
					end
				end
			end
		end
	end
	return wake
end

function worldInternal.wakeBodySet(worldData, wake)
	for bodyID in pairs(wake) do
		worldInternal.wakeBodyByID(worldData, bodyID)
	end
end

function worldInternal.wakeBodiesOverlappingCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if
		not colliderData
		or not colliderCache
		or not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
	then
		return {}
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	local wake = {}
	worldInternal.collectOverlappingDynamicBodies(worldData, aabb[1], aabb[2], aabb[3], aabb[4], wake)
	return wake
end

local function colliderOldAABB(colliderData, colliderCache)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return nil
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end
worldInternal.colliderOldAABB = colliderOldAABB

function worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	local minX, minY, maxX, maxY = colliderOldAABB(colliderData, colliderCache)
	return worldInternal.collectColliderWakeIsland(worldData, colliderID, bodyID, minX, minY, maxX, maxY)
end

function worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	worldInternal.wakeBodySet(worldData, wake)
	local newWake = worldInternal.wakeBodiesOverlappingCollider(worldData, colliderID)
	worldInternal.wakeBodySet(worldData, newWake)
	local owner = worldData.collidersData[colliderID][COLLIDER_DATA_BODY]
	if owner ~= 0 then
		worldInternal.wakeBodyByID(worldData, owner)
	end
end

function worldInternal.invalidateCollider(worldData, colliderID)
	local cache = worldData.colliderCaches[colliderID]
	local contacts = cache and cache.contactList
	if contacts then
		for i = #contacts, 1, -1 do
			worldInternal.deactivateContact(worldData, contacts[i])
		end
	end
end

function worldInternal.refreshColliderContacts(worldData, colliderID, data)
	local cache = worldData.colliderCaches[colliderID]
	if data[COLLIDER_DATA_BODY] == 0 then
		return
	end
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, data, cache)
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
end

function worldInternal.clearPendingForces(worldData)
	local bodyCaches = worldData.bodyCaches
	local pendingForceBodyIDs = worldData.pendingForceBodyIDs
	local pendingForceSet = worldData.pendingForceSet
	if not pendingForceBodyIDs then
		return
	end
	for i = 1, #pendingForceBodyIDs do
		local bodyID = pendingForceBodyIDs[i]
		local cache = bodyCaches[bodyID]
		if cache then
			cache.forceX = 0
			cache.forceY = 0
			cache.torque = 0
		end
		if pendingForceSet then
			pendingForceSet[bodyID] = nil
		end
		pendingForceBodyIDs[i] = nil
	end
end

function worldInternal.deactivatePairContacts(worldData, bodyID1, bodyID2)
	local contacts = worldData.contacts
	for i = #contacts, 1, -1 do
		local contact = contacts[i]
		if
			(contact.bodyID1 == bodyID1 and contact.bodyID2 == bodyID2)
			or (contact.bodyID1 == bodyID2 and contact.bodyID2 == bodyID1)
		then
			worldInternal.deactivateContact(worldData, contact)
		end
	end
end

function worldInternal.resetBodyContacts(worldData, bodyID)
	local contacts = worldData.contacts
	for i = #contacts, 1, -1 do
		local contact = contacts[i]
		if contact.bodyID1 == bodyID or contact.bodyID2 == bodyID then
			worldInternal.deactivateContact(worldData, contact)
		end
	end
end

function worldInternal.assertCollidersHaveMaterials(worldData)
	local revision = physicsInternal.materialsRevision or 0
	if not worldData.materialValidationDirty and worldData.materialsRevision == revision then
		return
	end
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local colliderIDs = worldData.colliderIDs
	for i = 1, #colliderIDs do
		local colliderID = colliderIDs[i]
		local colliderData = collidersData[colliderID]
		local colliderCache = colliderCaches[colliderID]
		if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
			local materialID = colliderData[COLLIDER_DATA_MATERIAL]
			if not materials[materialID] then
				if materialID == 0 then
					error(
						string_format(
							"cannot simulate: collider %d on body %d has no material; assign one with World.setColliderMaterial(worldID, colliderID, material) before stepping",
							colliderID,
							colliderData[COLLIDER_DATA_BODY]
						),
						0
					)
				end
				error(
					string_format(
						"cannot simulate: collider %d on body %d references unknown material id %s; assign a registered material with World.setColliderMaterial",
						colliderID,
						colliderData[COLLIDER_DATA_BODY],
						tostring(materialID)
					),
					0
				)
			end
		end
	end
	worldData.materialValidationDirty = false
	worldData.materialsRevision = revision
end

function worldInternal.removeColliderFromBroadphase(worldData, colliderCache)
	local hash = worldData.spatialHashMap
	local tree = worldData.broadphaseTree
	if colliderCache.spatialHashMapElementID and hash then
		hash:removeElement(colliderCache.spatialHashMapElementID)
		colliderCache.spatialHashMapElementID = nil
	end
	if colliderCache.treeElementID and tree then
		tree:removeElement(colliderCache.treeElementID)
		colliderCache.treeElementID = nil
	end
	colliderCache.broadphasePlacement = 0
end

function worldInternal.syncColliderBroadphase(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if not colliderData or not colliderCache then
		return
	end
	local mode = worldData.broadphase
	local targetKind = 0
	if physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
		if mode == "tree" then
			targetKind = 2
		elseif mode == "hash" then
			targetKind = 1
		elseif bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
			targetKind = 1
		else
			targetKind = 2
		end
	end
	local currentKind = colliderCache.broadphasePlacement or 0
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	if currentKind ~= targetKind then
		if currentKind == 1 and spatialHashMap and colliderCache.spatialHashMapElementID then
			spatialHashMap:updateElement(colliderCache.spatialHashMapElementID)
		elseif currentKind == 2 and broadphaseTree and colliderCache.treeElementID then
			broadphaseTree:updateElement(colliderCache.treeElementID)
		end
		colliderCache.broadphasePlacement = targetKind
	end
	if targetKind == 1 then
		if spatialHashMap and colliderCache.spatialHashMapElementID then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			spatialHashMap:updateElement(colliderCache.spatialHashMapElementID, aabb[1], aabb[2], aabb[3], aabb[4])
		end
	elseif targetKind == 2 then
		if broadphaseTree and colliderCache.treeElementID then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			broadphaseTree:updateElement(colliderCache.treeElementID, aabb[1], aabb[2], aabb[3], aabb[4])
		end
	end
	colliderCache.spatialHashDirty = false
	colliderCache.dirtyQueued = false
end

function worldInternal.syncDirtyColliders(worldData)
	local list = worldData.dirtyColliderIDs
	if not list or #list == 0 then
		return
	end
	local spare = worldData.dirtyColliderIDsSpare
	if not spare then
		spare = {}
	end
	worldData.dirtyColliderIDs = spare
	worldData.dirtyColliderIDsSpare = list
	local colliderCaches = worldData.colliderCaches
	local count = #list
	for i = 1, count do
		local colliderID = list[i]
		local colliderCache = colliderCaches[colliderID]
		if colliderCache then
			colliderCache.dirtyQueued = false
			if colliderCache.spatialHashDirty or colliderCache.needUpdateTransform then
				worldInternal.syncColliderBroadphase(worldData, colliderID)
			end
		end
	end
	for i = 1, count do
		list[i] = nil
	end
end

function worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	local isStaticShaped = false
	if colliderData and colliderCache and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
		if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
			isStaticShaped = true
		end
	end
	local list = worldData.staticShapedColliderIDs
	local index = worldData.staticShapedIndex
	local existing = index[colliderID]
	if isStaticShaped then
		if not existing then
			local n = #list + 1
			list[n] = colliderID
			index[colliderID] = n
			worldData.staticShapedColliderCount = n
		end
	elseif existing then
		local last = list[#list]
		list[existing] = last
		list[#list] = nil
		index[colliderID] = nil
		if last ~= colliderID then
			index[last] = existing
		end
		worldData.staticShapedColliderCount = #list
	end
end

function worldInternal.syncAllBroadphase(worldData)
	local colliderIDs = worldData.colliderIDs
	for i = 1, #colliderIDs do
		worldInternal.syncColliderBroadphase(worldData, colliderIDs[i])
	end
end

function worldInternal.createBody(worldID, bodyType)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local bodyID = worldData.bodyLatestID + 1
	worldData.bodyLatestID = bodyID
	worldData.bodyIDs[#worldData.bodyIDs + 1] = bodyID
	if bodyType == TLP2D_Body_Type_Dynamic then
		worldData.dynamicBodyIDs[#worldData.dynamicBodyIDs + 1] = bodyID
	elseif bodyType == TLP2D_Body_Type_Kinematic then
		worldData.kinematicBodyIDs[#worldData.kinematicBodyIDs + 1] = bodyID
	end
	local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
	worldData.bodiesData[bodyID] = bodyData
	worldData.bodyCaches[bodyID] = bodyCache
	if bodyType == TLP2D_Body_Type_Dynamic then
		worldInternal.addAwakeBody(worldData, bodyID)
	end
	worldData.serializableBodiesSet[bodyID] = true
	worldData.serializableBodyIDs[#worldData.serializableBodyIDs + 1] = bodyID
	return bodyID
end

function worldInternal.getBodyDataOrError(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local bodyData = worldData.bodiesData[bodyID]
	if bodyData then
		return bodyData, worldData
	end
	error(string_format("bad argument #2 'bodyID': body %s not found", tostring(bodyID)), 3)
end

function worldInternal.getColliderDataOrError(worldID, colliderID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local colliderData = worldData.collidersData[colliderID]
	if colliderData then
		return colliderData, worldData.colliderCaches[colliderID], worldData
	end
	error(string_format("bad argument #2 'colliderID': collider %s not found", tostring(colliderID)), 3)
end

function worldInternal.getTriggerDataOrError(worldID, triggerID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local triggerData = worldData.triggersData[triggerID]
	if triggerData then
		return triggerData, worldData.triggerCaches[triggerID], worldData
	end
	error(string_format("bad argument #2 'triggerID': trigger %s not found", tostring(triggerID)), 3)
end

function worldInternal.removeCollider(worldData, colliderID)
	local colliderData = worldData.collidersData[colliderID]
	local colliderCache = worldData.colliderCaches[colliderID]
	if not colliderData or not colliderCache then
		return
	end
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			TLP2D.Utils.listFastRemoveFirst(bodyCache.colliderIDs, colliderID)
			worldInternal.markBodyMassDirty(bodyCache)
		end
	end
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.wakeBodySet(worldData, wake)
	worldInternal.removeColliderFromBroadphase(worldData, colliderCache)
	if colliderCache.worldData then
		colliderCache.worldData = nil
	end
	worldData.collidersData[colliderID] = nil
	worldData.colliderCaches[colliderID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.colliderIDs, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	if colliderData[COLLIDER_DATA_SERIALIZABLE] then
		worldInternal.removeSerializableCollider(worldData, colliderID)
	end
end

function worldInternal.removeTrigger(worldData, triggerID)
	local triggerData = worldData.triggersData[triggerID]
	local triggerCache = worldData.triggerCaches[triggerID]
	if not triggerData or not triggerCache then
		return
	end
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			TLP2D.Utils.listFastRemoveFirst(bodyCache.triggerIDs, triggerID)
		end
	end
	if triggerCache.worldData then
		triggerCache.worldData = nil
	end
	worldData.triggersData[triggerID] = nil
	worldData.triggerCaches[triggerID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.triggerIDs, triggerID)
	if triggerData[TRIGGER_DATA_SERIALIZABLE] then
		worldInternal.removeSerializableTrigger(worldData, triggerID)
	end
end

function worldInternal.removeSerializableCollider(worldData, colliderID)
	if worldData.serializableCollidersSet and worldData.serializableCollidersSet[colliderID] then
		worldData.serializableCollidersSet[colliderID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableColliderIDs, colliderID)
	end
end

function worldInternal.removeSerializableTrigger(worldData, triggerID)
	if worldData.serializableTriggersSet and worldData.serializableTriggersSet[triggerID] then
		worldData.serializableTriggersSet[triggerID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableTriggerIDs, triggerID)
	end
end

function worldInternal.parseShape(shape, shapeData, shapeIndex, dataIndex, dataName)
	local shapeType = TLP2D.Shape.Type
	if
		shape ~= TLP2D_Shape_Type_None
		and shape ~= TLP2D_Shape_Type_Circle
		and shape ~= TLP2D_Shape_Type_Rectangle
		and shape ~= TLP2D_Shape_Type_Polygon
		and shape ~= shapeType.Point
		and shape ~= shapeType.Line
		and shape ~= shapeType.Grid
	then
		error(
			string_format("bad argument #%d 'shape': valid shape type expected got %s", shapeIndex, tostring(shape)),
			1
		)
	end
	if shape == TLP2D_Shape_Type_None then
		return shape, 0
	elseif shape == shapeType.Point then
		if shapeData ~= nil and shapeData ~= 0 then
			error(
				string_format(
					"bad argument #%d '%s': 0 expected for Point shape got %s",
					dataIndex,
					dataName,
					tostring(shapeData)
				),
				1
			)
		end
		return shape, 0
	elseif shape == shapeType.Line then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		local x1, y1, x2, y2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
		if not (isNumber(x1) and isNumber(y1) and isNumber(x2) and isNumber(y2)) then
			error(string_format("bad argument #%d '%s': line endpoints must be finite numbers", dataIndex, dataName), 1)
		end
		local dx, dy = x2 - x1, y2 - y1
		if dx * dx + dy * dy <= 0 then
			error(string_format("bad argument #%d '%s': nonzero-length line expected", dataIndex, dataName), 1)
		end
		return shape, { x1, y1, x2, y2 }
	elseif shape == TLP2D_Shape_Type_Circle then
		if not isNumber(shapeData) or shapeData <= 0 then
			error(string_format("bad argument #%d '%s': finite number greater than 0 expected", dataIndex, dataName), 1)
		end
		return shape, shapeData
	elseif shape == shapeType.Grid then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		return shape,
			physicsInternal.normalizeGridShapeData(
				shapeData.width,
				shapeData.height,
				shapeData.rows,
				shapeData.cols,
				shapeData.cells,
				dataIndex,
				dataName
			)
	elseif shape == TLP2D_Shape_Type_Rectangle then
		if type(shapeData) ~= "table" then
			error(
				string_format("bad argument #%d '%s': table expected got %s", dataIndex, dataName, type(shapeData)),
				1
			)
		end
		local width, height = shapeData[1], shapeData[2]
		if not isNumber(width) or width <= 0 then
			error(
				string_format(
					"bad argument #%d '%s': width and height must be finite numbers greater than 0",
					dataIndex,
					dataName
				),
				1
			)
		end
		if not isNumber(height) or height <= 0 then
			error(
				string_format(
					"bad argument #%d '%s': width and height must be finite numbers greater than 0",
					dataIndex,
					dataName
				),
				1
			)
		end
		return shape, { width, height }
	end
	local normalized = shapeNormalizePolygonVertices(shapeData, dataIndex, dataName, 1)
	return shape, normalized
end

function worldInternal.validatePlacement(worldData, mode, data, owner, shape, payload, x, y, rotation, pose)
	if owner == 0 or mode == "tree" or shape == TLP2D.Shape.Type.None then
		return
	end
	if mode == "hybrid" and worldData.bodiesData[owner][BODY_DATA_TYPE] ~= TLP2D_Body_Type_Static then
		return
	end
	local candidate = worldData.placementCandidate
	if not candidate then
		candidate = {}
		worldData.placementCandidate = candidate
		worldData.placementCache = physicsInternal.createShapeCache(worldData)
	end
	candidate[COLLIDER_DATA_SHAPE], candidate[COLLIDER_DATA_SHAPE_DATA] = shape, payload
	candidate[COLLIDER_DATA_LOCAL_X] = x or data[COLLIDER_DATA_LOCAL_X]
	candidate[COLLIDER_DATA_LOCAL_Y] = y or data[COLLIDER_DATA_LOCAL_Y]
	candidate[COLLIDER_DATA_LOCAL_ROTATION] = rotation or data[COLLIDER_DATA_LOCAL_ROTATION]
	candidate[COLLIDER_DATA_BODY] = owner
	local cache = worldData.placementCache
	cache.needUpdateTransform = true
	local bounds = physicsInternal.colliderEnsureTransform(candidate, cache, pose)
	physicsInternal.validateHashPlacement(worldData.spatialHashMap, bounds)
end

-- Validate an edit against every child before invalidating contacts or waking
-- neighbours. A small translation alone can increase the number of grid cells.
function worldInternal.validateBodyPose(worldData, id, body, x, y, angle)
	if not isNumber(x) or not isNumber(y) or not isNumber(angle) then
		error("body pose must be finite", 3)
	end
	local mode = worldData.broadphase
	if mode == "tree" or (mode == "hybrid" and body[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Static) then
		return
	end
	local ids = worldData.bodyCaches[id].colliderIDs
	if #ids == 0 then
		return
	end
	local pose = worldData.placementPose
	if not pose then
		pose = {}
		worldData.placementPose = pose
	end
	pose[BODY_DATA_POSITION_X], pose[BODY_DATA_POSITION_Y], pose[BODY_DATA_ROTATION] = x, y, angle
	for i = 1, #ids do
		local c = worldData.collidersData[ids[i]]
		worldInternal.validatePlacement(
			worldData,
			mode,
			c,
			id,
			c[COLLIDER_DATA_SHAPE],
			c[COLLIDER_DATA_SHAPE_DATA],
			nil,
			nil,
			nil,
			pose
		)
	end
end

function worldInternal.attachCollider(
	colliderID,
	colliderData,
	colliderCache,
	worldData,
	bodyID,
	localXProvided,
	localYProvided,
	localRotationProvided
)
	local oldBodyID = colliderData[COLLIDER_DATA_BODY]
	worldInternal.validatePlacement(
		worldData,
		worldData.broadphase,
		colliderData,
		bodyID,
		colliderData[COLLIDER_DATA_SHAPE],
		colliderData[COLLIDER_DATA_SHAPE_DATA],
		localXProvided,
		localYProvided,
		localRotationProvided
	)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	if oldBodyID ~= 0 and oldBodyID ~= bodyID then
		local oldBodyCache = worldData.bodyCaches[oldBodyID]
		if oldBodyCache then
			TLP2D.Utils.listFastRemoveFirst(oldBodyCache.colliderIDs, colliderID)
			worldInternal.markBodyMassDirty(oldBodyCache)
		end
	end
	if bodyID == 0 then
		colliderData[COLLIDER_DATA_BODY] = 0
	else
		colliderData[COLLIDER_DATA_BODY] = bodyID
		local bodyCache = worldData.bodyCaches[bodyID]
		local list = bodyCache.colliderIDs
		local found = false
		for i = 1, #list do
			if list[i] == colliderID then
				found = true
				break
			end
		end
		if not found then
			list[#list + 1] = colliderID
		end
		worldInternal.markBodyMassDirty(bodyCache)
	end
	if localXProvided then
		colliderData[COLLIDER_DATA_LOCAL_X] = localXProvided
	end
	if localYProvided then
		colliderData[COLLIDER_DATA_LOCAL_Y] = localYProvided
	end
	if localRotationProvided then
		colliderData[COLLIDER_DATA_LOCAL_ROTATION] = localRotationProvided
	end
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.syncColliderBroadphase(worldData, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	worldData.materialValidationDirty = true
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
end

function worldInternal.attachTrigger(
	triggerID,
	triggerData,
	triggerCache,
	worldData,
	bodyID,
	localXProvided,
	localYProvided,
	localRotationProvided
)
	local oldBodyID = triggerData[TRIGGER_DATA_BODY]
	if oldBodyID ~= 0 and oldBodyID ~= bodyID then
		local oldBodyCache = worldData.bodyCaches[oldBodyID]
		if oldBodyCache then
			TLP2D.Utils.listFastRemoveFirst(oldBodyCache.triggerIDs, triggerID)
		end
	end
	if bodyID == 0 then
		triggerData[TRIGGER_DATA_BODY] = 0
	else
		triggerData[TRIGGER_DATA_BODY] = bodyID
		local bodyCache = worldData.bodyCaches[bodyID]
		local list = bodyCache.triggerIDs
		local found = false
		for i = 1, #list do
			if list[i] == triggerID then
				found = true
				break
			end
		end
		if not found then
			list[#list + 1] = triggerID
		end
	end
	if localXProvided then
		triggerData[TRIGGER_DATA_LOCAL_X] = localXProvided
	end
	if localYProvided then
		triggerData[TRIGGER_DATA_LOCAL_Y] = localYProvided
	end
	if localRotationProvided then
		triggerData[TRIGGER_DATA_LOCAL_ROTATION] = localRotationProvided
	end
	triggerCache.needUpdateTransform = true
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Create a new independent physics world with default timestep, solver,
--- gravity (0, 0), sleep, position-correction and broadphase settings. The
--- optional options table configures the spatial hash: { gridSize = number,
--- maximumCells = integer }. Omitted fields use the current
--- TLP2D.SpatialHashMap.DefaultGridSize / DefaultMaximumCells values.
---@param options? { gridSize?: number, maximumCells?: integer } Optional spatial-hash settings.
---@return TLP2D.WorldID worldID Positive ID of the new world.
function TLP2D.World.create(options)
	if options ~= nil and type(options) ~= "table" then
		error("bad argument #1 'options': table expected got " .. type(options), 2)
	end
	if options then
		for key in pairs(options) do
			if key ~= "gridSize" and key ~= "maximumCells" then
				error("bad argument #1 'options': unknown option '" .. tostring(key) .. "'", 2)
			end
		end
	end
	local gridSize, maximumCells
	if options then
		gridSize = options.gridSize
		maximumCells = options.maximumCells
	end
	local spatialHashMap = TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	local worldID = worldInternal.latestID + 1
	worldInternal.latestID = worldID
	local worldData = {
		id = worldID,
		iterations = TLP2D.World.DefaultVelocityIterations,
		subSteps = TLP2D.World.DefaultSubSteps,
		fixedStep = TLP2D.World.DefaultFixedTimeStep,
		maxSubSteps = TLP2D.World.DefaultMaxSubSteps,
		accumulator = 0,
		gravityX = 0,
		gravityY = 0,
		sleepingEnabled = true,
		sleepingStayEvents = false,
		sleepLinearThreshold = TLP2D.World.DefaultSleepLinearThreshold,
		sleepAngularThreshold = TLP2D.World.DefaultSleepAngularThreshold,
		sleepTimeThreshold = TLP2D.World.DefaultSleepTimeThreshold,
		positionIterations = TLP2D.World.DefaultPositionIterations,
		positionCorrection = TLP2D.World.DefaultPositionCorrection,
		penetrationSlop = TLP2D.World.DefaultPenetrationSlop,
		restitutionThreshold = TLP2D.World.DefaultRestitutionThreshold,
		bodyLatestID = 0,
		bodiesData = {},
		bodyCaches = {},
		bodyIDs = {},
		dynamicBodyIDs = {},
		kinematicBodyIDs = {},
		awakeDynamicBodyIDs = {},
		awakeDynamicIndex = {},
		movingKinematicBodyIDs = {},
		movingKinematicIndex = {},
		pendingForceBodyIDs = {},
		pendingForceSet = {},
		colliderLatestID = 0,
		collidersData = {},
		colliderCaches = {},
		colliderIDs = {},
		staticShapedColliderIDs = {},
		staticShapedIndex = {},
		staticShapedColliderCount = 0,
		dirtyColliderIDs = {},
		dirtyColliderIDsSpare = {},
		activeColliderIDs = {},
		boundaryBodyIDs = {},
		activeContactRecords = {},
		solveContactRecords = {},
		activeJointRecords = {},
		activeJointStamp = {},
		solveJointCount = 0,
		motorJointIDs = {},
		motorJointSet = {},
		materialValidationDirty = true,
		materialsRevision = nil,
		triggerLatestID = 0,
		triggersData = {},
		triggerCaches = {},
		triggerIDs = {},
		jointLatestID = 0,
		jointsData = {},
		jointIDs = {},
		serializableBodyIDs = {},
		serializableBodiesSet = {},
		serializableColliderIDs = {},
		serializableCollidersSet = {},
		serializableTriggerIDs = {},
		serializableTriggersSet = {},
		boundary = nil,
		broadphase = "hybrid",
		spatialHashMap = spatialHashMap,
		broadphaseTree = TLP2D.DynAABBTree.new(),
		queryStack = {},
		queryResults = {},
		spatialQueryScratch = { seen = {}, stamp = 0 },
		stepIndex = 0,
		contacts = {},
		contactCache = {},
		freeContacts = {},
		event = physicsInternal.eventNewState(),
		scratchManifold = {
			normalX = 0,
			normalY = 0,
			depth = 0,
			pointCount = 0,
			referenceSide = 0,
			referenceEdge = 0,
			incidentEdge = 0,
			points = {
				{ x = 0, y = 0, depth = 0, featureID = 0 },
				{ x = 0, y = 0, depth = 0, featureID = 0 },
			},
		},
	}
	worldInternal.worlds[worldID] = worldData
	return worldID
end

--- Test whether a world ID refers to a live world.
---@param worldID TLP2D.WorldID World ID to test.
---@return boolean exists True when the world exists.
function TLP2D.World.exists(worldID)
	return worldInternal.worlds[worldID] ~= nil
end

--- Destroy a world and all of its bodies, colliders, triggers and cached
--- contacts. Raises when worldID is not a live world.
---@param worldID TLP2D.WorldID World ID to destroy.
function TLP2D.World.destroy(worldID)
	if worldInternal.worlds[worldID] then
		worldInternal.worlds[worldID] = nil
		if worldInternal.clearCCDScratch then
			worldInternal.clearCCDScratch()
		end
		return
	end
	if worldID == 0 then
		error("bad argument #1 'worldID': world 0 is not a physics world (already destroyed or never created)", 2)
	end
	error(string_format("bad argument #1 'worldID': world %s does not exist", tostring(worldID)), 2)
end

--- Remove every body, collider and trigger from a world while keeping the
--- world ID, settings and monotonic ID counters (IDs are never reused).
---@param worldID TLP2D.WorldID World ID.
function TLP2D.World.clearBodies(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.bodiesData = {}
	worldData.bodyCaches = {}
	worldData.bodyIDs = {}
	worldData.dynamicBodyIDs = {}
	worldData.kinematicBodyIDs = {}
	worldData.collidersData = {}
	worldData.colliderCaches = {}
	worldData.colliderIDs = {}
	worldData.staticShapedColliderIDs = {}
	worldData.staticShapedIndex = {}
	worldData.staticShapedColliderCount = 0
	worldData.dirtyColliderIDs = {}
	worldData.dirtyColliderIDsSpare = {}
	worldData.activeColliderIDs = {}
	worldData.boundaryBodyIDs = {}
	worldData.awakeDynamicBodyIDs = {}
	worldData.awakeDynamicIndex = {}
	worldData.movingKinematicBodyIDs = {}
	worldData.movingKinematicIndex = {}
	worldData.pendingForceBodyIDs = {}
	worldData.pendingForceSet = {}
	worldData.activeContactRecords = {}
	worldData.solveContactRecords = {}
	worldData.activeContactStampCounter = 0
	worldData.activeJointRecords = {}
	worldData.activeJointStamp = {}
	worldData.solveJointCount = 0
	worldData.motorJointIDs = {}
	worldData.motorJointSet = {}
	worldData.materialValidationDirty = true
	worldData.triggersData = {}
	worldData.triggerCaches = {}
	worldData.triggerIDs = {}
	worldData.jointsData = {}
	worldData.jointIDs = {}
	worldData.serializableBodyIDs = {}
	worldData.serializableBodiesSet = {}
	worldData.serializableColliderIDs = {}
	worldData.serializableCollidersSet = {}
	worldData.serializableTriggerIDs = {}
	worldData.serializableTriggersSet = {}
	if worldData.spatialHashMap then
		worldData.spatialHashMap:clearElements()
	end
	if worldData.broadphaseTree then
		worldData.broadphaseTree:clearElements()
	end
	worldInternal.resetContacts(worldData)
	worldData.event = physicsInternal.eventNewState()
end

--- Test whether a world currently contains a body with the given ID.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to test.
---@return boolean exists True when the body exists.
function TLP2D.World.hasBody(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.bodiesData[bodyID] ~= nil
end

--- Create a static body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createStaticBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Static)
end

--- Create a kinematic body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createKinematicBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Kinematic)
end

--- Create a dynamic body at (0, 0) with zero rotation/velocity and no CCD.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createDynamicBody(worldID)
	return worldInternal.createBody(worldID, TLP2D_Body_Type_Dynamic)
end

--- Create an unbound collider with no shape and the current default material.
--- The collider ID space is independent and monotonic.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.ColliderID colliderID Positive ID of the new collider.
function TLP2D.World.createCollider(worldID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local colliderID = worldData.colliderLatestID + 1
	worldData.colliderLatestID = colliderID
	local materialID = TLP2D.Collider.DefaultMaterial or 0
	local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
	colliderCache.spatialHashDirty = true
	if worldData.spatialHashMap then
		colliderCache.spatialHashMapElementID = worldData.spatialHashMap:addElement(colliderID)
	end
	if worldData.broadphaseTree then
		colliderCache.treeElementID = worldData.broadphaseTree:addElement(colliderID)
	end
	worldData.collidersData[colliderID] = colliderData
	worldData.colliderCaches[colliderID] = colliderCache
	worldData.colliderIDs[#worldData.colliderIDs + 1] = colliderID
	if colliderData[COLLIDER_DATA_SERIALIZABLE] then
		worldData.serializableCollidersSet[colliderID] = true
		worldData.serializableColliderIDs[#worldData.serializableColliderIDs + 1] = colliderID
	end
	return colliderID
end

--- Create an unbound trigger with no shape. Trigger IDs use a separate
--- monotonic counter from bodies and colliders.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.TriggerID triggerID Positive ID of the new trigger.
function TLP2D.World.createTrigger(worldID)
	local worldData = worldInternal.getDataOrError(worldID, 1)
	local triggerID = worldData.triggerLatestID + 1
	worldData.triggerLatestID = triggerID
	local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
	worldData.triggersData[triggerID] = triggerData
	worldData.triggerCaches[triggerID] = triggerCache
	worldData.triggerIDs[#worldData.triggerIDs + 1] = triggerID
	if triggerData[TRIGGER_DATA_SERIALIZABLE] then
		worldData.serializableTriggersSet[triggerID] = true
		worldData.serializableTriggerIDs[#worldData.serializableTriggerIDs + 1] = triggerID
	end
	return triggerID
end

--- Remove a body and destroy all of its attached colliders and triggers.
--- Cached contacts are cleared. Raises when worldID or bodyID is invalid.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to remove.
function TLP2D.World.destroyBody(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	local bodyData = worldData.bodiesData[bodyID]
	if not bodyData then
		error(string_format("body %s does not exist in world %s", tostring(bodyID), tostring(worldID)), 2)
	end
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyCache then
		if bodyCache.jointIDs then
			local jointIDs = {}
			for i = 1, #bodyCache.jointIDs do
				jointIDs[i] = bodyCache.jointIDs[i]
			end
			for i = 1, #jointIDs do
				physicsInternal.removeJoint(worldData, jointIDs[i])
			end
		end
		local colliderIDs = {}
		for i = 1, #bodyCache.colliderIDs do
			colliderIDs[i] = bodyCache.colliderIDs[i]
		end
		for i = 1, #colliderIDs do
			worldInternal.removeCollider(worldData, colliderIDs[i])
		end
		local triggerIDs = {}
		for i = 1, #bodyCache.triggerIDs do
			triggerIDs[i] = bodyCache.triggerIDs[i]
		end
		for i = 1, #triggerIDs do
			worldInternal.removeTrigger(worldData, triggerIDs[i])
		end
	end
	worldInternal.removeAwakeBody(worldData, bodyID)
	worldInternal.removeMovingKinematic(worldData, bodyID)
	worldInternal.removePendingForce(worldData, bodyID)
	worldData.bodiesData[bodyID] = nil
	worldData.bodyCaches[bodyID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.bodyIDs, bodyID)
	TLP2D.Utils.listFastRemoveFirst(worldData.dynamicBodyIDs, bodyID)
	TLP2D.Utils.listFastRemoveFirst(worldData.kinematicBodyIDs, bodyID)
	if worldData.serializableBodiesSet[bodyID] then
		worldData.serializableBodiesSet[bodyID] = nil
		TLP2D.Utils.listFastRemoveFirst(worldData.serializableBodyIDs, bodyID)
	end
end

--- Test whether a world contains the given collider ID.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID to test.
---@return boolean exists True when the collider exists.
function TLP2D.World.containsCollider(worldID, colliderID)
	return worldInternal.getDataOrError(worldID).collidersData[colliderID] ~= nil
end

--- Destroy a collider, remove its broadphase elements, detach it from its body
--- and clear cached contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
function TLP2D.World.destroyCollider(worldID, colliderID)
	local _, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.removeCollider(worldData, colliderID)
end

--- Test whether a world contains the given trigger ID.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID to test.
---@return boolean exists True when the trigger exists.
function TLP2D.World.containsTrigger(worldID, triggerID)
	return worldInternal.getDataOrError(worldID).triggersData[triggerID] ~= nil
end

--- Destroy a trigger and detach it from its body.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
function TLP2D.World.destroyTrigger(worldID, triggerID)
	local triggerData, _, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	worldInternal.removeTrigger(worldData, triggerID)
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get a body's simulation type.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.BodyType bodyType Static, Kinematic or Dynamic.
function TLP2D.World.getBodyType(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_TYPE]
end

--- Get a body's position in world units.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number x Position X.
---@return number y Position Y.
function TLP2D.World.getBodyPosition(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return bodyData[BODY_DATA_POSITION_X], bodyData[BODY_DATA_POSITION_Y]
end

--- Teleport a body to (x, y), refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param x number New position X.
---@param y number New position Y.
function TLP2D.World.setBodyPosition(worldID, bodyID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	worldInternal.validateBodyPose(worldData, bodyID, bodyData, x, y, bodyData[BODY_DATA_ROTATION])
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_POSITION_X] = x
	bodyData[BODY_DATA_POSITION_Y] = y
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Translate a body by (dx, dy), refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param dx number Position delta X.
---@param dy number Position delta Y.
function TLP2D.World.changeBodyPosition(worldID, bodyID, dx, dy)
	assertFiniteNumber(dx, 3, "dx", 1)
	assertFiniteNumber(dy, 4, "dy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	worldInternal.validateBodyPose(
		worldData,
		bodyID,
		bodyData,
		bodyData[BODY_DATA_POSITION_X] + dx,
		bodyData[BODY_DATA_POSITION_Y] + dy,
		bodyData[BODY_DATA_ROTATION]
	)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + dx
	bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + dy
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Get a body's rotation in radians.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number rotation Rotation angle in radians.
function TLP2D.World.getBodyRotation(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ROTATION]
end

--- Set a body's rotation in radians, refreshing attached geometry and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param rotation number New rotation angle in radians.
function TLP2D.World.setBodyRotation(worldID, bodyID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	worldInternal.validateBodyPose(
		worldData,
		bodyID,
		bodyData,
		bodyData[BODY_DATA_POSITION_X],
		bodyData[BODY_DATA_POSITION_Y],
		rotation
	)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_ROTATION] = rotation
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Add deltaRotation radians to a body's rotation and wake it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaRotation number Rotation delta in radians.
function TLP2D.World.changeBodyRotation(worldID, bodyID, deltaRotation)
	assertFiniteNumber(deltaRotation, 3, "deltaRotation", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	worldInternal.validateBodyPose(
		worldData,
		bodyID,
		bodyData,
		bodyData[BODY_DATA_POSITION_X],
		bodyData[BODY_DATA_POSITION_Y],
		bodyData[BODY_DATA_ROTATION] + deltaRotation
	)
	local wake, needsOverlap = worldInternal.wakeForBodyMutation(worldData, bodyID)
	bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + deltaRotation
	local bodyCache = worldData.bodyCaches[bodyID]
	physicsInternal.markBodyChildrenDirty(bodyCache)
	worldInternal.resetBodyContacts(worldData, bodyID)
	worldInternal.finishBodyMutationWake(worldData, bodyID, wake, needsOverlap)
end

--- Get a body's linear velocity in units per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number vx Velocity X.
---@return number vy Velocity Y.
function TLP2D.World.getBodyVelocity(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return bodyData[BODY_DATA_LINEAR_VELOCITY_X], bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
end

--- Set a body's linear velocity in units per second, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param vx number Velocity X.
---@param vy number Velocity Y.
function TLP2D.World.setBodyVelocity(worldID, bodyID, vx, vy)
	assertFiniteNumber(vx, 3, "vx", 1)
	assertFiniteNumber(vy, 4, "vy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if vx ~= 0 or vy ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Add (dvx, dvy) to a body's linear velocity, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param dvx number Velocity delta X.
---@param dvy number Velocity delta Y.
function TLP2D.World.changeBodyVelocity(worldID, bodyID, dvx, dvy)
	assertFiniteNumber(dvx, 3, "dvx", 1)
	assertFiniteNumber(dvy, 4, "dvy", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + dvx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + dvy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if dvx ~= 0 or dvy ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Get a body's angular velocity in radians per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularVelocity Angular velocity in radians per second.
function TLP2D.World.getBodyAngularVelocity(worldID, bodyID)
	return worldInternal.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ANGULAR_VELOCITY]
end

--- Set a body's angular velocity in radians per second, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param angularVelocity number Angular velocity in radians per second.
function TLP2D.World.setBodyAngularVelocity(worldID, bodyID, angularVelocity)
	assertFiniteNumber(angularVelocity, 3, "angularVelocity", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if angularVelocity ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Add deltaAngularVelocity radians/second to a body, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaAngularVelocity number Angular velocity delta in radians per second.
function TLP2D.World.changeBodyAngularVelocity(worldID, bodyID, deltaAngularVelocity)
	assertFiniteNumber(deltaAngularVelocity, 3, "deltaAngularVelocity", 1)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + deltaAngularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeForForce(worldData, bodyID)
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if deltaAngularVelocity ~= 0 then
			worldInternal.wakeBodySet(worldData, worldInternal.collectBodyWakeIsland(worldData, bodyID))
		end
		worldInternal.updateKinematicMotion(worldData, bodyID)
	end
end

--- Get a body's continuous-collision-detection flag.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean ccd True when CCD is enabled.
function TLP2D.World.getBodyCCD(worldID, bodyID)
	local bodyData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
		return false
	end
	return bodyData[BODY_DATA_CCD] == true
end

--- Enable or disable CCD for a body. Static bodies cannot use CCD.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param enabled boolean New CCD flag.
function TLP2D.World.setBodyCCD(worldID, bodyID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
		error("bad argument #2 'bodyID': static bodies cannot use CCD", 2)
	end
	bodyData[BODY_DATA_CCD] = enabled
	worldInternal.wakeBodyOrAll(worldData, bodyID)
end

--- Get the union world-space AABB of all attached shaped colliders. Bodies
--- without shaped colliders return 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getBodyAABB(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	return physicsInternal.bodyUnionAABB(bodyCache)
end

--- Get a body's total mass and inverse mass. Static and kinematic bodies are
--- treated as infinite mass and return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number mass Mass (0 for static/kinematic).
---@return number inverseMass Inverse mass (0 for static/kinematic).
function TLP2D.World.getBodyMass(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return physicsInternal.bodyGetMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Get a body's rotational inertia about its origin and its inverse.
--- Static and kinematic bodies return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularMass Rotational inertia about the body origin.
---@return number inverseAngularMass Inverse rotational inertia.
function TLP2D.World.getBodyAngularMass(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return physicsInternal.bodyGetAngularMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Get the current sleep timer (seconds) of a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number sleepTime Seconds of continuous low motion.
function TLP2D.World.getBodySleepTime(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	return worldData.bodyCaches[bodyID].sleepTime or 0
end

--- Get the area-weighted linear drag of a dynamic body (0 for non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number drag Linear drag coefficient.
function TLP2D.World.getBodyLinearDrag(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	physicsInternal.bodyGetMass(bodyData, bodyCache)
	return bodyCache.linearDrag or 0
end

--- Get the area-weighted angular drag of a dynamic body (0 for non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number drag Angular drag coefficient.
function TLP2D.World.getBodyAngularDrag(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return 0
	end
	physicsInternal.bodyGetMass(bodyData, bodyCache)
	return bodyCache.angularDrag or 0
end

local function copyIDList(list)
	local result = {}
	if not list then
		return result
	end
	for i = 1, #list do
		result[i] = list[i]
	end
	return result
end

--- Get a detached copy of collider IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.ColliderID[] colliderIDs Collider IDs.
function TLP2D.World.getBodyColliderIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].colliderIDs)
end

--- Get a detached copy of trigger IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.TriggerID[] triggerIDs Trigger IDs.
function TLP2D.World.getBodyTriggerIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].triggerIDs)
end

--- Get a detached copy of joint IDs attached to a body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return integer[] jointIDs Joint IDs.
function TLP2D.World.getBodyJointIDs(worldID, bodyID)
	local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	return copyIDList(worldData.bodyCaches[bodyID].jointIDs)
end

--- Iterate the IDs of all live bodies in world creation order using the
--- generic-for triple returned by ipairs().
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.BodyID[], index: integer): TLP2D.BodyID
---@return TLP2D.BodyID[]
---@return integer
function TLP2D.World.iterateBodyIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).bodyIDs)
end

--- Iterate the IDs of all live colliders in creation order.
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.ColliderID[], index: integer): TLP2D.ColliderID
---@return TLP2D.ColliderID[]
---@return integer
function TLP2D.World.iterateColliderIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).colliderIDs)
end

-- Batch readers return scalars. Keep engine-owned tables out of the return
-- values and let a hot loop gather a pose or bounds with a single lookup.
do
	local function nextBodyPose(worldID, index)
		local world = worldInternal.getDataOrError(worldID)
		index = index + 1
		local id = world.bodyIDs[index]
		if not id then
			return
		end
		local body = world.bodiesData[id]
		return index,
			id,
			body[BODY_DATA_POSITION_X],
			body[BODY_DATA_POSITION_Y],
			body[BODY_DATA_ROTATION],
			body[BODY_DATA_TYPE]
	end

	--- Iterate bodies in creation order. Each row yields index, ID, world X
	--- and Y, angle in radians and body type. Do not edit the list in the loop.
	---@param worldID TLP2D.WorldID
	---@return fun(worldID: integer, index: integer):(integer, TLP2D.BodyID, number, number, number, TLP2D.BodyType)
	---@return TLP2D.WorldID
	---@return integer
	function TLP2D.World.iterateBodyPoses(worldID)
		worldInternal.getDataOrError(worldID)
		return nextBodyPose, worldID, 0
	end

	local function nextColliderBounds(worldID, index)
		local world = worldInternal.getDataOrError(worldID)
		index = index + 1
		local id = world.colliderIDs[index]
		if not id then
			return
		end
		local data, cache = world.collidersData[id], world.colliderCaches[id]
		local shape = data[COLLIDER_DATA_SHAPE]
		local owner = data[COLLIDER_DATA_BODY]
		local body = world.bodiesData[owner]
		if not body then
			return index, id, 0, 0, 0, 0, nil, nil, shape, 0
		end
		if not physicsInternal.colliderIsAttachedShaped(data, cache) then
			return index, id, 0, 0, 0, 0, owner, body[BODY_DATA_TYPE], shape, 0
		end
		local box = physicsInternal.colliderEnsureTransform(data, cache)
		return index, id, box[1], box[2], box[3], box[4], owner, body[BODY_DATA_TYPE], shape, cache.worldRotation
	end

	--- Iterate colliders in creation order. Yields index, ID, min X/Y, max X/Y
	--- in world units, body ID and type, shape and world angle in radians.
	--- Missing bodies yield nil for ID/type. Unplaced or unshaped colliders
	--- have zero bounds and angle. Do not edit the list in the loop.
	---@param worldID TLP2D.WorldID
	---@return fun(worldID: integer, index: integer):(integer, TLP2D.ColliderID, number, number, number, number, TLP2D.BodyID?, TLP2D.BodyType?, TLP2D.ShapeType, number)
	---@return TLP2D.WorldID
	---@return integer
	function TLP2D.World.iterateColliderBounds(worldID)
		worldInternal.getDataOrError(worldID)
		return nextColliderBounds, worldID, 0
	end
end

--- Iterate the IDs of all live triggers in creation order.
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.TriggerID[], index: integer): TLP2D.TriggerID
---@return TLP2D.TriggerID[]
---@return integer
function TLP2D.World.iterateTriggerIDs(worldID)
	return ipairs(worldInternal.getDataOrError(worldID).triggerIDs)
end

--- Get a collider's shape type.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.ShapeType shape Shape type enum.
function TLP2D.World.getColliderShape(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_SHAPE]
end

--- Return a detached copy of a collider's shape payload: radius number for
--- circles, fresh { width, height } for rectangles, deep-copied vertices for
--- polygons and 0 for colliders without a shape.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.ShapeData shapeData Copy of the shape payload.
function TLP2D.World.getColliderShapeData(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.cloneShapeData(colliderData[COLLIDER_DATA_SHAPE], colliderData[COLLIDER_DATA_SHAPE_DATA])
end

--- Apply validated geometry changes to a collider: refresh transforms, mass,
--- broadphase placement and contacts, and wake its body (or all dynamics).
function worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, shape, shapeData)
	worldInternal.validatePlacement(
		worldData,
		worldData.broadphase,
		colliderData,
		colliderData[COLLIDER_DATA_BODY],
		shape,
		shapeData
	)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_SHAPE] = shape
	colliderData[COLLIDER_DATA_SHAPE_DATA] = shapeData
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		local bodyCache = worldData.bodyCaches[bodyID]
		if bodyCache then
			worldInternal.markBodyMassDirty(bodyCache)
		end
	end
	worldInternal.syncColliderBroadphase(worldData, colliderID)
	worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	worldData.materialValidationDirty = true
	worldInternal.invalidateCollider(worldData, colliderID)
	worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
end

--- Replace a collider's shape. Shape data is validated, cloned and normalized
--- to counter-clockwise winding for polygons. Refreshes mass, bounds and
--- contacts and wakes the attached body.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param shape TLP2D.ShapeType Shape type enum.
---@param shapeData TLP2D.ShapeData Shape payload.
function TLP2D.World.setColliderShape(worldID, colliderID, shape, shapeData)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local normalizedShape, normalizedData = worldInternal.parseShape(shape, shapeData, 3, 4, "shapeData")
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		normalizedShape,
		normalizedData
	)
end

--- Replace a collider's shape with a circle.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param radius number Circle radius; finite number greater than 0.
function TLP2D.World.setColliderShapeCircle(worldID, colliderID, radius)
	if not isNumber(radius) or radius <= 0 then
		error("bad argument #3 'radius': finite number greater than 0 expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D_Shape_Type_Circle,
		radius
	)
end

--- Replace a collider's shape with a rectangle.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param width number Full rectangle width; finite number greater than 0.
---@param height number Full rectangle height; finite number greater than 0.
function TLP2D.World.setColliderShapeRectangle(worldID, colliderID, width, height)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D_Shape_Type_Rectangle,
		{ width, height }
	)
end

--- Replace a collider's shape with a convex polygon. Vertices are validated,
--- cloned and normalized to counter-clockwise winding.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in collider-local space.
function TLP2D.World.setColliderShapePolygon(worldID, colliderID, vertices)
	local normalized = shapeNormalizePolygonVertices(vertices, 3, "vertices", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D_Shape_Type_Polygon,
		normalized
	)
end
--- Replace a collider's shape with a zero-area point mass.
function TLP2D.World.setColliderShapePoint(worldID, colliderID)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(worldData, colliderID, colliderData, colliderCache, TLP2D.Shape.Type.Point, 0)
end

--- Replace a collider's shape with a zero-width line segment in local space.
function TLP2D.World.setColliderShapeLine(worldID, colliderID, x1, y1, x2, y2)
	assertFiniteNumber(x1, 3, "x1", 1)
	assertFiniteNumber(y1, 4, "y1", 1)
	assertFiniteNumber(x2, 5, "x2", 1)
	assertFiniteNumber(y2, 6, "y2", 1)
	local dx, dy = x2 - x1, y2 - y1
	if dx * dx + dy * dy <= 0 then
		error("bad argument #3 'x1': nonzero-length line expected", 2)
	end
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D.Shape.Type.Line,
		{ x1, y1, x2, y2 }
	)
end

--- Replace a collider's shape with a rectangular solid-cell grid.
--- Width and height are full grid extents; cells are row-major booleans
--- starting at the top-left cell.
function TLP2D.World.setColliderShapeGrid(worldID, colliderID, width, height, rows, cols, cells)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D.Shape.Type.Grid,
		gridData
	)
end

--- Replace a collider's shape with a grid copied from a predefined grid.
--- Width and height are full grid extents in collider-local space.
function TLP2D.World.setColliderShapePredefinedGrid(worldID, colliderID, width, height, predefGrid)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local rows, cols = TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local cells = TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.applyColliderShape(
		worldData,
		colliderID,
		colliderData,
		colliderCache,
		TLP2D.Shape.Type.Grid,
		gridData
	)
end

--- Return a collider's grid payload or nil when the shape is not a grid.
---@return number? width
---@return number? height
---@return integer? rows
---@return integer? cols
---@return boolean[]? cells
function TLP2D.World.getColliderGrid(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Grid then
		return nil
	end
	local data = colliderData[COLLIDER_DATA_SHAPE_DATA]
	local cells = {}
	for i = 1, #data.cells do
		cells[i] = data.cells[i]
	end
	return data.width, data.height, data.rows, data.cols, cells
end

--- Get the radius of a circle collider, or 0 for any other shape.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number radius Circle radius, or 0 when not a circle.
function TLP2D.World.getColliderRadius(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return colliderData[COLLIDER_DATA_SHAPE_DATA]
	end
	return 0
end

--- Return detached copies of a collider's world-space vertices (4 for
--- rectangles, N for polygons, empty for circles, shapeless or unbound
--- colliders).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.Vertex[] vertices World-space vertex copies.
function TLP2D.World.getColliderVertices(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return {}
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return shapeCloneVertices(colliderCache.transformedVertices)
end

--- Return a circle collider's radius, otherwise detached copies of its
--- transformed world-space vertices.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertex copies.
function TLP2D.World.getColliderShapeRadiusOrVertices(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return colliderData[COLLIDER_DATA_SHAPE_DATA]
	end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return {}
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return shapeCloneVertices(colliderCache.transformedVertices)
end
--- Return the world-space point of a Point collider, or nil for other shapes.
function TLP2D.World.getColliderPoint(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Point then
		return nil
	end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return nil
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return colliderCache.worldX, colliderCache.worldY
end

--- Return world-space endpoints of a Line collider, or nil for other shapes.
function TLP2D.World.getColliderLineEndpoints(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if colliderData[COLLIDER_DATA_SHAPE] ~= TLP2D.Shape.Type.Line then
		return nil
	end
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return nil
	end
	physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	local vertices = colliderCache.transformedVertices
	local p1, p2 = vertices[1], vertices[2]
	return p1[1], p1[2], p2[1], p2[2]
end

--- Get a collider's world-space axis-aligned bounding box. Unbound or
--- shapeless colliders return 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getColliderAABB(worldID, colliderID)
	local colliderData, colliderCache = worldInternal.getColliderDataOrError(worldID, colliderID)
	if not physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
		return 0, 0, 0, 0
	end
	local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end

--- Get the body a collider is attached to, or nil when unbound.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.BodyID? bodyID Attached body ID or nil.
function TLP2D.World.getColliderBody(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID == 0 then
		return nil
	end
	return bodyID
end

--- Attach, rebind or detach a collider. Passing nil bodyID unbinds the
--- collider. Optional localX, localY and localRotation replace the collider's
--- body-local transform when provided; omitted values are kept. All arguments
--- are validated before the collider is modified.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param bodyID? TLP2D.BodyID Target body ID, or nil to detach.
---@param localX? number Collider-local X offset.
---@param localY? number Collider-local Y offset.
---@param localRotation? number Collider-local rotation in radians.
function TLP2D.World.setColliderBody(worldID, colliderID, bodyID, localX, localY, localRotation)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local targetBodyID = 0
	if bodyID ~= nil then
		if not isNumber(bodyID) or not isInteger(bodyID) or bodyID <= 0 then
			error("bad argument #3 'bodyID': positive integer body ID or nil expected got " .. tostring(bodyID), 2)
		end
		if not worldData.bodiesData[bodyID] then
			error(string_format("bad argument #3 'bodyID': body %s not found", tostring(bodyID)), 2)
		end
		targetBodyID = bodyID
	end
	if localX ~= nil then
		assertFiniteNumber(localX, 4, "localX", 1)
	end
	if localY ~= nil then
		assertFiniteNumber(localY, 5, "localY", 1)
	end
	if localRotation ~= nil then
		assertFiniteNumber(localRotation, 6, "localRotation", 1)
	end
	worldInternal.attachCollider(
		colliderID,
		colliderData,
		colliderCache,
		worldData,
		targetBodyID,
		localX,
		localY,
		localRotation
	)
end

--- Get a collider's position in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number x Local X offset.
---@return number y Local Y offset.
function TLP2D.World.getColliderLocalPosition(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_LOCAL_X], colliderData[COLLIDER_DATA_LOCAL_Y]
end

--- Set a collider's body-local position, refreshing mass, bounds and contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param x number Local X offset.
---@param y number Local Y offset.
function TLP2D.World.setColliderLocalPosition(worldID, colliderID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.validatePlacement(
		worldData,
		worldData.broadphase,
		colliderData,
		colliderData[COLLIDER_DATA_BODY],
		colliderData[COLLIDER_DATA_SHAPE],
		colliderData[COLLIDER_DATA_SHAPE_DATA],
		x,
		y
	)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_X] = x
	colliderData[COLLIDER_DATA_LOCAL_Y] = y
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.invalidateCollider(worldData, colliderID)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	end
end

--- Get a collider's rotation in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return number rotation Local rotation in radians.
function TLP2D.World.getColliderLocalRotation(worldID, colliderID)
	return worldInternal.getColliderDataOrError(worldID, colliderID)[COLLIDER_DATA_LOCAL_ROTATION]
end

--- Set a collider's body-local rotation, refreshing mass, bounds and contacts.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param rotation number Local rotation in radians.
function TLP2D.World.setColliderLocalRotation(worldID, colliderID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local colliderData, colliderCache, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	worldInternal.validatePlacement(
		worldData,
		worldData.broadphase,
		colliderData,
		colliderData[COLLIDER_DATA_BODY],
		colliderData[COLLIDER_DATA_SHAPE],
		colliderData[COLLIDER_DATA_SHAPE_DATA],
		nil,
		nil,
		rotation
	)
	local wake = worldInternal.wakeForGeometryMutation(worldData, colliderID, colliderData, colliderCache)
	colliderData[COLLIDER_DATA_LOCAL_ROTATION] = rotation
	colliderCache.needUpdateTransform = true
	colliderCache.spatialHashDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.syncColliderBroadphase(worldData, colliderID)
		worldInternal.invalidateCollider(worldData, colliderID)
		worldInternal.finishGeometryMutationWake(worldData, colliderID, wake)
	end
end

--- Get the registered material ID of a collider (0 means none).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.MaterialID materialID Registered material ID or 0.
function TLP2D.World.getColliderMaterial(worldID, colliderID)
	return worldInternal.getColliderDataOrError(worldID, colliderID)[COLLIDER_DATA_MATERIAL]
end

--- Assign a material by ID, name or record to a collider. Recomputes mass and
--- drag on demand, clears cached contacts and wakes the attached body.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param material TLP2D.MaterialRef Material ID, registered name or record.
function TLP2D.World.setColliderMaterial(worldID, colliderID, material)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local materialData = materials[material]
	if not materialData then
		error("bad argument #3 'material': material " .. tostring(material) .. " does not exist", 2)
	end
	colliderData[COLLIDER_DATA_MATERIAL] = materialData.id
	worldData.materialValidationDirty = true
	local bodyID = colliderData[COLLIDER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.markBodyMassDirty(worldData.bodyCaches[bodyID])
		worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
	end
end

--- Return the layer ID whose default mask equals the collider's current mask,
--- or nil when the mask is a custom combination.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.LayerID? layerID Matching layer ID or nil.
function TLP2D.World.getColliderLayer(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.layerFindLayerIDByMask(colliderData[COLLIDER_DATA_LAYER_MASK])
end

--- Set a collider's layer mask from a registered layer's default mask.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param layerIDOrName TLP2D.LayerID|string Registered layer ID or name.
function TLP2D.World.setColliderLayer(worldID, colliderID, layerIDOrName)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local record = physicsInternal.layerResolveRecord(layerIDOrName, 3, "layer", 2)
	colliderData[COLLIDER_DATA_LAYER_MASK] =
		physicsInternal.layerCloneMask(physicsInternal.layerMaskFromLayerRecord(record))
	worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
end

--- Get a detached copy of a collider's layer mask (integer or hybrid table).
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return TLP2D.LayerMask mask Layer mask copy.
function TLP2D.World.getColliderLayerMask(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return physicsInternal.layerCloneMask(colliderData[COLLIDER_DATA_LAYER_MASK])
end

--- Set a collider's layer mask. Accepts an integer bitmask or a hybrid
--- {[0]=bits, "NameA", NameA=true} table. Validates and clones before applying.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param layerMask TLP2D.LayerMask Integer layer mask or hybrid table.
function TLP2D.World.setColliderLayerMask(worldID, colliderID, layerMask)
	local normalizedMask = physicsInternal.layerNormalizeMask(layerMask, 3, "layerMask", 2)
	local colliderData, _, worldData = worldInternal.getColliderDataOrError(worldID, colliderID)
	colliderData[COLLIDER_DATA_LAYER_MASK] = normalizedMask
	worldInternal.refreshColliderContacts(worldData, colliderID, colliderData)
end

--- Get the body a trigger is attached to, or nil when unbound.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.BodyID? bodyID Attached body ID or nil.
function TLP2D.World.getTriggerBody(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID == 0 then
		return nil
	end
	return bodyID
end

--- Attach, rebind or detach a trigger. Passing nil bodyID unbinds the trigger.
--- Optional local transform values replace the trigger's body-local transform
--- when provided; omitted values are kept.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param bodyID? TLP2D.BodyID Target body ID, or nil to detach.
---@param localX? number Trigger-local X offset.
---@param localY? number Trigger-local Y offset.
---@param localRotation? number Trigger-local rotation in radians.
function TLP2D.World.setTriggerBody(worldID, triggerID, bodyID, localX, localY, localRotation)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local targetBodyID = 0
	if bodyID ~= nil then
		if not isNumber(bodyID) or not isInteger(bodyID) or bodyID <= 0 then
			error("bad argument #3 'bodyID': positive integer body ID or nil expected got " .. tostring(bodyID), 2)
		end
		if not worldData.bodiesData[bodyID] then
			error(string_format("bad argument #3 'bodyID': body %s not found", tostring(bodyID)), 2)
		end
		targetBodyID = bodyID
	end
	if localX ~= nil then
		assertFiniteNumber(localX, 4, "localX", 1)
	end
	if localY ~= nil then
		assertFiniteNumber(localY, 5, "localY", 1)
	end
	if localRotation ~= nil then
		assertFiniteNumber(localRotation, 6, "localRotation", 1)
	end
	worldInternal.attachTrigger(
		triggerID,
		triggerData,
		triggerCache,
		worldData,
		targetBodyID,
		localX,
		localY,
		localRotation
	)
end

--- Get a trigger's position in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number x Local X offset.
---@return number y Local Y offset.
function TLP2D.World.getTriggerLocalPosition(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return triggerData[TRIGGER_DATA_LOCAL_X], triggerData[TRIGGER_DATA_LOCAL_Y]
end

--- Set a trigger's body-local position.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param x number Local X offset.
---@param y number Local Y offset.
function TLP2D.World.setTriggerLocalPosition(worldID, triggerID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LOCAL_X] = x
	triggerData[TRIGGER_DATA_LOCAL_Y] = y
	triggerCache.needUpdateTransform = true
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	end
end

--- Get a trigger's rotation in its body-local frame.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number rotation Local rotation in radians.
function TLP2D.World.getTriggerLocalRotation(worldID, triggerID)
	return worldInternal.getTriggerDataOrError(worldID, triggerID)[TRIGGER_DATA_LOCAL_ROTATION]
end

--- Set a trigger's body-local rotation.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param rotation number Local rotation in radians.
function TLP2D.World.setTriggerLocalRotation(worldID, triggerID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local triggerData, triggerCache, worldData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LOCAL_ROTATION] = rotation
	triggerCache.needUpdateTransform = true
	local bodyID = triggerData[TRIGGER_DATA_BODY]
	if bodyID ~= 0 then
		worldInternal.wakeBodyOrAll(worldData, bodyID)
	end
end

--- Get a trigger's shape type.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.ShapeType shape Shape type enum.
function TLP2D.World.getTriggerShape(worldID, triggerID)
	return worldInternal.getTriggerDataOrError(worldID, triggerID)[TRIGGER_DATA_SHAPE]
end

--- Return a detached copy of a trigger's shape payload.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.ShapeData shapeData Copy of the shape payload.
function TLP2D.World.getTriggerShapeData(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.cloneShapeData(triggerData[TRIGGER_DATA_SHAPE], triggerData[TRIGGER_DATA_SHAPE_DATA])
end

function worldInternal.applyTriggerShape(triggerCache, triggerData, shape, shapeData)
	triggerData[TRIGGER_DATA_SHAPE] = shape
	triggerData[TRIGGER_DATA_SHAPE_DATA] = shapeData
	triggerCache.needUpdateTransform = true
end

--- Replace a trigger's shape; shape data is validated and cloned.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param shape TLP2D.ShapeType Shape type enum.
---@param shapeData TLP2D.ShapeData Shape payload.
function TLP2D.World.setTriggerShape(worldID, triggerID, shape, shapeData)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local normalizedShape, normalizedData = worldInternal.parseShape(shape, shapeData, 3, 4, "shapeData")
	worldInternal.applyTriggerShape(triggerCache, triggerData, normalizedShape, normalizedData)
end

--- Replace a trigger's shape with a circle.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param radius number Circle radius; finite number greater than 0.
function TLP2D.World.setTriggerShapeCircle(worldID, triggerID, radius)
	if not isNumber(radius) or radius <= 0 then
		error("bad argument #3 'radius': finite number greater than 0 expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Circle, radius)
end

--- Replace a trigger's shape with a rectangle.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param width number Full rectangle width; finite number greater than 0.
---@param height number Full rectangle height; finite number greater than 0.
function TLP2D.World.setTriggerShapeRectangle(worldID, triggerID, width, height)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Rectangle, { width, height })
end

--- Replace a trigger's shape with a convex polygon (normalized to CCW).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in trigger-local space.
function TLP2D.World.setTriggerShapePolygon(worldID, triggerID, vertices)
	local normalized = shapeNormalizePolygonVertices(vertices, 3, "vertices", 1)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D_Shape_Type_Polygon, normalized)
end
--- Replace a trigger's shape with a zero-area point.
function TLP2D.World.setTriggerShapePoint(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Point, 0)
end

--- Replace a trigger's shape with a zero-width line segment in local space.
function TLP2D.World.setTriggerShapeLine(worldID, triggerID, x1, y1, x2, y2)
	assertFiniteNumber(x1, 3, "x1", 1)
	assertFiniteNumber(y1, 4, "y1", 1)
	assertFiniteNumber(x2, 5, "x2", 1)
	assertFiniteNumber(y2, 6, "y2", 1)
	local dx, dy = x2 - x1, y2 - y1
	if dx * dx + dy * dy <= 0 then
		error("bad argument #3 'x1': nonzero-length line expected", 2)
	end
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Line, { x1, y1, x2, y2 })
end

--- Replace a trigger's shape with a rectangular solid-cell grid.
function TLP2D.World.setTriggerShapeGrid(worldID, triggerID, width, height, rows, cols, cells)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Grid, gridData)
end

--- Replace a trigger's shape with a grid copied from a predefined grid.
function TLP2D.World.setTriggerShapePredefinedGrid(worldID, triggerID, width, height, predefGrid)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	local rows, cols = TLP2D.Shape.getPredefinedGridDimensions(predefGrid)
	local cells = TLP2D.Shape.getPredefinedGridCells(predefGrid)
	local gridData = physicsInternal.normalizeGridShapeData(width, height, rows, cols, cells, 3, "shapeData")
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	worldInternal.applyTriggerShape(triggerCache, triggerData, TLP2D.Shape.Type.Grid, gridData)
end

--- Return a trigger's grid payload or nil when the shape is not a grid.
function TLP2D.World.getTriggerGrid(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Grid then
		return nil
	end
	local data = triggerData[TRIGGER_DATA_SHAPE_DATA]
	local cells = {}
	for i = 1, #data.cells do
		cells[i] = data.cells[i]
	end
	return data.width, data.height, data.rows, data.cols, cells
end

--- Get the radius of a circle trigger, or 0 for any other shape.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number radius Circle radius, or 0 when not a circle.
function TLP2D.World.getTriggerRadius(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return triggerData[TRIGGER_DATA_SHAPE_DATA]
	end
	return 0
end

--- Return detached copies of a trigger's world-space vertices (empty for
--- circles, shapeless or unbound triggers).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.Vertex[] vertices World-space vertex copies.
function TLP2D.World.getTriggerVertices(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return {}
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return shapeCloneVertices(triggerCache.transformedVertices)
end

--- Return a circle trigger's radius, otherwise detached copies of its
--- transformed world-space vertices.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertex copies.
function TLP2D.World.getTriggerShapeRadiusOrVertices(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return triggerData[TRIGGER_DATA_SHAPE_DATA]
	end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return {}
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return shapeCloneVertices(triggerCache.transformedVertices)
end
--- Return the world-space point of a Point trigger, or nil for other shapes.
function TLP2D.World.getTriggerPoint(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Point then
		return nil
	end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return nil
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return triggerCache.worldX, triggerCache.worldY
end

--- Return world-space endpoints of a Line trigger, or nil for other shapes.
function TLP2D.World.getTriggerLineEndpoints(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.Line then
		return nil
	end
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return nil
	end
	physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	local vertices = triggerCache.transformedVertices
	local p1, p2 = vertices[1], vertices[2]
	return p1[1], p1[2], p2[1], p2[2]
end

--- Get a trigger's world-space AABB. Unbound or shapeless triggers return
--- 0, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getTriggerAABB(worldID, triggerID)
	local triggerData, triggerCache = worldInternal.getTriggerDataOrError(worldID, triggerID)
	if not physicsInternal.triggerIsAttachedShaped(triggerData, triggerCache) then
		return 0, 0, 0, 0
	end
	local aabb = physicsInternal.triggerEnsureTransform(triggerData, triggerCache)
	return aabb[1], aabb[2], aabb[3], aabb[4]
end

--- Return the layer ID matching the trigger's current mask, or nil for a
--- custom combination.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.LayerID? layerID Matching layer ID or nil.
function TLP2D.World.getTriggerLayer(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.layerFindLayerIDByMask(triggerData[TRIGGER_DATA_LAYER_MASK])
end

--- Set a trigger's layer mask from a registered layer's default mask.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param layerIDOrName TLP2D.LayerID|string Registered layer ID or name.
function TLP2D.World.setTriggerLayer(worldID, triggerID, layerIDOrName)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local record = physicsInternal.layerResolveRecord(layerIDOrName, 3, "layer", 2)
	triggerData[TRIGGER_DATA_LAYER_MASK] =
		physicsInternal.layerCloneMask(physicsInternal.layerMaskFromLayerRecord(record))
end

--- Get a detached copy of a trigger's layer mask.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return TLP2D.LayerMask mask Layer mask copy.
function TLP2D.World.getTriggerLayerMask(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return physicsInternal.layerCloneMask(triggerData[TRIGGER_DATA_LAYER_MASK])
end

--- Set a trigger's layer mask (integer bitmask or validated hybrid table).
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param layerMask TLP2D.LayerMask Integer layer mask or hybrid table.
function TLP2D.World.setTriggerLayerMask(worldID, triggerID, layerMask)
	local normalizedMask = physicsInternal.layerNormalizeMask(layerMask, 3, "layerMask", 2)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	triggerData[TRIGGER_DATA_LAYER_MASK] = normalizedMask
end

--- Get the number of velocity-solver iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Velocity iteration count.
function TLP2D.World.getVelocityIterations(worldID)
	return worldInternal.getDataOrError(worldID).iterations
end

--- Set velocity-solver iterations per physics substep. Positive values are
--- floored and clamped to at least 1; zero or negative values reset to
--- TLP2D.World.DefaultVelocityIterations. Non-numbers and non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param iterations number Velocity iteration count.
function TLP2D.World.setVelocityIterations(worldID, iterations)
	if type(iterations) ~= "number" then
		error("bad argument #2 'velocityIterations': number expected got " .. type(iterations), 2)
	elseif not isNumber(iterations) then
		error("bad argument #2 'velocityIterations': finite number expected", 2)
	elseif iterations > 0 then
		iterations = math_floor(iterations)
		if iterations < 1 then
			iterations = 1
		end
	else
		iterations = TLP2D.World.DefaultVelocityIterations
	end
	worldInternal.getDataOrError(worldID).iterations = iterations
end

--- Get how many equal physics substeps each direct step/fixed tick is split into.
---@param worldID TLP2D.WorldID World ID.
---@return integer subSteps Physics substeps per advance.
function TLP2D.World.getSubSteps(worldID)
	return worldInternal.getDataOrError(worldID).subSteps
end

--- Set the number of equal physics substeps per direct step/fixed tick.
--- Positive values are floored and clamped to at least 1; zero or negative values
--- reset to DefaultSubSteps. Non-numbers and non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param subSteps number Substeps per advance.
function TLP2D.World.setSubSteps(worldID, subSteps)
	if type(subSteps) ~= "number" then
		error("bad argument #2 'subSteps': number expected got " .. type(subSteps), 2)
	elseif not isNumber(subSteps) then
		error("bad argument #2 'subSteps': finite number expected", 2)
	elseif subSteps > 0 then
		subSteps = math_floor(subSteps)
		if subSteps < 1 then
			subSteps = 1
		end
	else
		subSteps = TLP2D.World.DefaultSubSteps
	end
	worldInternal.getDataOrError(worldID).subSteps = subSteps
end

--- Get position-correction iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Position iteration count.
function TLP2D.World.getPositionIterations(worldID)
	return worldInternal.getDataOrError(worldID).positionIterations
end

--- Set position-correction iterations per physics substep. Positive values are
--- floored and clamped to at least 1; zero or negative resets to the default.
---@param worldID TLP2D.WorldID World ID.
---@param iterations number Position iteration count.
function TLP2D.World.setPositionIterations(worldID, iterations)
	if type(iterations) ~= "number" then
		error("bad argument #2 'positionIterations': number expected got " .. type(iterations), 2)
	elseif not isNumber(iterations) then
		error("bad argument #2 'positionIterations': finite number expected", 2)
	elseif iterations > 0 then
		iterations = math_floor(iterations)
		if iterations < 1 then
			iterations = 1
		end
	else
		iterations = TLP2D.World.DefaultPositionIterations
	end
	worldInternal.getDataOrError(worldID).positionIterations = iterations
end

--- Get the fraction of remaining penetration corrected per position iteration.
---@param worldID TLP2D.WorldID World ID.
---@return number correction Correction factor.
function TLP2D.World.getPositionCorrection(worldID)
	return worldInternal.getDataOrError(worldID).positionCorrection
end

--- Set the position-correction factor (finite number between 0 and 1).
---@param worldID TLP2D.WorldID World ID.
---@param correction number Correction factor in [0, 1].
function TLP2D.World.setPositionCorrection(worldID, correction)
	if type(correction) ~= "number" then
		error("bad argument #2 'positionCorrection': number expected got " .. type(correction), 2)
	elseif not isNumber(correction) or correction < 0 or correction > 1 then
		error("bad argument #2 'positionCorrection': finite number between 0 and 1 expected", 2)
	end
	worldInternal.getDataOrError(worldID).positionCorrection = correction
end

--- Get the tolerated penetration depth of the position solver.
---@param worldID TLP2D.WorldID World ID.
---@return number slop Penetration slop.
function TLP2D.World.getPenetrationSlop(worldID)
	return worldInternal.getDataOrError(worldID).penetrationSlop
end

--- Set the tolerated penetration depth (finite non-negative number).
---@param worldID TLP2D.WorldID World ID.
---@param slop number Penetration slop.
function TLP2D.World.setPenetrationSlop(worldID, slop)
	if not isNumber(slop) or slop < 0 then
		error("bad argument #2 'penetrationSlop': finite non-negative number expected", 2)
	end
	worldInternal.getDataOrError(worldID).penetrationSlop = slop
end

--- Get the approach-speed threshold below which restitution is suppressed.
---@param worldID TLP2D.WorldID World ID.
---@return number threshold Restitution velocity threshold.
function TLP2D.World.getRestitutionThreshold(worldID)
	return worldInternal.getDataOrError(worldID).restitutionThreshold
end

--- Set the restitution threshold (finite non-negative number).
---@param worldID TLP2D.WorldID World ID.
---@param threshold number Restitution velocity threshold.
function TLP2D.World.setRestitutionThreshold(worldID, threshold)
	if not isNumber(threshold) or threshold < 0 then
		error("bad argument #2 'restitutionThreshold': finite non-negative number expected", 2)
	end
	worldInternal.getDataOrError(worldID).restitutionThreshold = threshold
end

--- Configure the fixed timestep. fixedDeltaTime may be nil to disable fixed
--- stepping and make tick advance directly. maxSubSteps is optional and
--- defaults to TLP2D.World.DefaultMaxSubSteps. Validation is atomic.
---@param worldID TLP2D.WorldID World ID.
---@param fixedDeltaTime? number Positive fixed step in seconds, or nil to disable.
---@param maxSubSteps? number Maximum fixed steps per tick.
function TLP2D.World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps)
	local worldData = worldInternal.getDataOrError(worldID)
	if fixedDeltaTime == nil then
		worldData.fixedStep = nil
		worldData.accumulator = 0
		return
	end
	if type(fixedDeltaTime) ~= "number" then
		error("bad argument #2 'fixedDeltaTime': finite number expected (or nil to disable)", 2)
	elseif not isNumber(fixedDeltaTime) then
		error("bad argument #2 'fixedDeltaTime': finite number expected", 2)
	elseif fixedDeltaTime <= 0 then
		error("bad argument #2 'fixedDeltaTime': finite number greater than 0 expected", 2)
	end
	if maxSubSteps == nil then
		maxSubSteps = TLP2D.World.DefaultMaxSubSteps
	elseif not isNumber(maxSubSteps) or maxSubSteps < 1 then
		error("bad argument #3 'maxSubSteps': finite number greater than or equal to 1 expected", 2)
	end
	maxSubSteps = math_floor(maxSubSteps)
	if maxSubSteps < 1 then
		maxSubSteps = 1
	end
	worldData.fixedStep = fixedDeltaTime
	worldData.maxSubSteps = maxSubSteps
end

--- Return the fixed-step configuration: fixed step (nil when disabled),
--- maximum fixed steps per tick and the pending accumulator.
---@param worldID TLP2D.WorldID World ID.
---@return number? fixedDeltaTime Fixed step or nil when disabled.
---@return integer maxSubSteps Maximum fixed steps per tick.
---@return number accumulator Pending accumulated time.
function TLP2D.World.getFixedStep(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.fixedStep, worldData.maxSubSteps, worldData.accumulator
end

--- Set world gravity acceleration in units per second squared. Gravity is
--- applied once per physics substep to awake dynamic bodies. Changing gravity
--- wakes all dynamic bodies.
---@param worldID TLP2D.WorldID World ID.
---@param gx number Gravity X acceleration.
---@param gy number Gravity Y acceleration.
function TLP2D.World.setGravity(worldID, gx, gy)
	assertFiniteNumber(gx, 2, "gx", 1)
	assertFiniteNumber(gy, 3, "gy", 1)
	local worldData = worldInternal.getDataOrError(worldID)
	local changed = worldData.gravityX ~= gx or worldData.gravityY ~= gy
	worldData.gravityX = gx
	worldData.gravityY = gy
	if changed then
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Get world gravity acceleration.
---@param worldID TLP2D.WorldID World ID.
---@return number gx Gravity X acceleration.
---@return number gy Gravity Y acceleration.
function TLP2D.World.getGravity(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.gravityX, worldData.gravityY
end

--- Return whether a body is awake. Static and kinematic bodies are always awake.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean awake True when the body is awake.
function TLP2D.World.isBodyAwake(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return true
	end
	return worldData.bodyCaches[bodyID].awake == true
end

--- Wake a dynamic body and reset its sleep timer. Also wakes the body's island
--- on the next step. Waking a static or kinematic body wakes every dynamic
--- body (useful when a static shape is moved externally).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.wakeBody(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldInternal.wakeBodyByID(worldData, bodyID)
	else
		worldInternal.wakeAllDynamic(worldData)
	end
end

--- Put a dynamic body to sleep immediately (zeroes its velocities). Only
--- meaningful while sleeping is enabled; non-dynamic bodies are unaffected.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.sleepBody(worldID, bodyID)
	local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return
	end
	worldInternal.sleepBodyByID(worldData, bodyID, true)
end

--- Enable or disable automatic sleep. Disabling wakes all dynamic bodies;
--- enabling does not wake them. Enabling always resets the sleep timers.
---@param worldID TLP2D.WorldID World ID.
---@param enabled boolean True to enable sleeping.
function TLP2D.World.setSleepingEnabled(worldID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #2 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	if not enabled then
		worldInternal.wakeAllDynamic(worldData)
	else
		local bodyCaches = worldData.bodyCaches
		local bodyIDs = worldData.bodyIDs
		for i = 1, #bodyIDs do
			local cache = bodyCaches[bodyIDs[i]]
			if cache then
				cache.sleepTime = 0
			end
		end
	end
	worldData.sleepingEnabled = enabled
end

--- Return whether automatic sleeping is enabled.
---@param worldID TLP2D.WorldID World ID.
---@return boolean enabled True when sleeping is enabled.
function TLP2D.World.getSleepingEnabled(worldID)
	return worldInternal.getDataOrError(worldID).sleepingEnabled == true
end

--- When true, collider/trigger stay callbacks are emitted even for pairs where
--- no dynamic body is awake (legacy behavior). Default false skips stay events
--- for sleeping pairs while keeping begin/end events and pair state intact.
---@param worldID TLP2D.WorldID World ID.
---@param enabled boolean True to emit stay callbacks for sleeping pairs.
function TLP2D.World.setSleepingStayEvents(worldID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #2 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.sleepingStayEvents = enabled
end

--- Return whether stay callbacks for sleeping pairs are enabled.
---@param worldID TLP2D.WorldID World ID.
---@return boolean enabled True when sleeping-pair stay callbacks are emitted.
function TLP2D.World.getSleepingStayEvents(worldID)
	return worldInternal.getDataOrError(worldID).sleepingStayEvents == true
end

function worldInternal.assertNonNegative(value, argIndex, argName)
	if not isNumber(value) or value < 0 then
		error(string_format("bad argument #%d '%s': finite non-negative number expected", argIndex, argName), 2)
	end
end

--- Set sleep thresholds: linear speed, angular speed and required continuous
--- low-motion time (all finite non-negative numbers).
---@param worldID TLP2D.WorldID World ID.
---@param linearThreshold number Linear speed threshold.
---@param angularThreshold number Angular speed threshold.
---@param timeThreshold number Seconds of low motion before sleeping.
function TLP2D.World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)
	local worldData = worldInternal.getDataOrError(worldID)
	worldInternal.assertNonNegative(linearThreshold, 2, "linearThreshold")
	worldInternal.assertNonNegative(angularThreshold, 3, "angularThreshold")
	worldInternal.assertNonNegative(timeThreshold, 4, "timeThreshold")
	worldData.sleepLinearThreshold = linearThreshold
	worldData.sleepAngularThreshold = angularThreshold
	worldData.sleepTimeThreshold = timeThreshold
	worldInternal.wakeAllDynamic(worldData)
end

--- Return sleep thresholds: linear speed, angular speed and time.
---@param worldID TLP2D.WorldID World ID.
---@return number linearThreshold Linear speed threshold.
---@return number angularThreshold Angular speed threshold.
---@return number timeThreshold Seconds of low motion before sleeping.
function TLP2D.World.getSleepSettings(worldID)
	local worldData = worldInternal.getDataOrError(worldID)
	return worldData.sleepLinearThreshold, worldData.sleepAngularThreshold, worldData.sleepTimeThreshold
end

--- Get the rectangular world boundary, or nil when none is set.
---@param worldID TLP2D.WorldID World ID.
---@return number? minX Minimum X or nil.
---@return number minY Minimum Y (0 when no boundary).
---@return number maxX Maximum X (0 when no boundary).
---@return number maxY Maximum Y (0 when no boundary).
function TLP2D.World.getBoundary(worldID)
	local boundary = worldInternal.getDataOrError(worldID).boundary
	if boundary then
		return boundary[1], boundary[2], boundary[3], boundary[4]
	end
	return nil, 0, 0, 0
end

--- Set the rectangular world boundary (minX, minY, maxX, maxY). Passing no
--- arguments (or all nil) removes the boundary. Partial or invalid arguments
--- raise; minX < maxX and minY < maxY are required. Wakes all dynamic bodies.
---@param worldID TLP2D.WorldID World ID.
---@param minX? number Minimum X, or nil to clear.
---@param minY? number Minimum Y, or nil to clear.
---@param maxX? number Maximum X, or nil to clear.
---@param maxY? number Maximum Y, or nil to clear.
function TLP2D.World.setBoundary(worldID, minX, minY, maxX, maxY)
	local worldData = worldInternal.getDataOrError(worldID)
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		worldData.boundary = nil
		worldInternal.wakeAllDynamic(worldData)
		return
	end
	if not (isNumber(minX) and isNumber(minY) and isNumber(maxX) and isNumber(maxY)) then
		error("bad arguments #2-#5 'minX, minY, maxX, maxY': finite numbers expected (or all nil to clear)", 2)
	end
	if minX >= maxX or minY >= maxY then
		error("bad arguments #2-#5: boundary requires minX < maxX and minY < maxY", 2)
	end
	if worldData.boundary then
		local boundary = worldData.boundary
		boundary[1], boundary[2], boundary[3], boundary[4] = minX, minY, maxX, maxY
	else
		worldData.boundary = { minX, minY, maxX, maxY }
	end
	worldInternal.wakeAllDynamic(worldData)
end

--- Get the spatial-hash cell size in world units.
---@param worldID TLP2D.WorldID World ID.
---@return number gridSize Positive cell size.
function TLP2D.World.getGridSize(worldID)
	return worldInternal.getDataOrError(worldID).spatialHashMap:getGridSize()
end

--- Change the spatial-hash cell size and rebuild all existing placements.
---@param worldID TLP2D.WorldID World ID.
---@param size number Positive finite cell size.
function TLP2D.World.setGridSize(worldID, size)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.spatialHashMap:setGridSize(size)
	worldInternal.syncAllBroadphase(worldData)
end

--- Get the spatial-hash maximum cell footprint.
---@param worldID TLP2D.WorldID World ID.
---@return integer maximumCells Positive integer cell limit.
function TLP2D.World.getSpatialHashMapMaximumCells(worldID)
	return worldInternal.getDataOrError(worldID).spatialHashMap:getMaximumCells()
end

--- Set the spatial-hash maximum cell footprint (positive integer).
---@param worldID TLP2D.WorldID World ID.
---@param maximumCells integer Positive integer cell limit.
function TLP2D.World.setSpatialHashMapMaximumCells(worldID, maximumCells)
	local worldData = worldInternal.getDataOrError(worldID)
	worldData.spatialHashMap:setMaximumCells(maximumCells)
end

--- Get the active broadphase backend mode ("hybrid", "hash" or "tree").
---@param worldID TLP2D.WorldID World ID.
---@return "hybrid"|"hash"|"tree" mode Active broadphase mode.
function TLP2D.World.getBroadphase(worldID)
	return worldInternal.getDataOrError(worldID).broadphase
end

--- Select the broadphase backend. "hybrid" stores static colliders in the
--- SpatialHashMap and dynamic/kinematic colliders in DynAABBTree; "hash" stores
--- every collider in SpatialHashMap; "tree" stores every collider in DynAABBTree.
--- Switching modes re-buckets every placed collider without resetting contacts.
---@param worldID TLP2D.WorldID World ID.
---@param mode "hybrid"|"hash"|"tree" Broadphase backend mode.
function TLP2D.World.setBroadphase(worldID, mode)
	if mode ~= "hybrid" and mode ~= "hash" and mode ~= "tree" then
		error("bad argument #2 'mode': 'hybrid', 'hash' or 'tree' expected got " .. tostring(mode), 2)
	end
	local worldData = worldInternal.getDataOrError(worldID)
	if worldData.broadphase == mode then
		return
	end
	for _, id in ipairs(worldData.colliderIDs) do
		local data = worldData.collidersData[id]
		worldInternal.validatePlacement(
			worldData,
			mode,
			data,
			data[COLLIDER_DATA_BODY],
			data[COLLIDER_DATA_SHAPE],
			data[COLLIDER_DATA_SHAPE_DATA]
		)
	end
	worldData.broadphase = mode
	worldInternal.syncAllBroadphase(worldData)
end

--- Return whether a body is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean serializable True when the body is serializable.
function TLP2D.World.getBodySerializable(worldID, bodyID)
	worldInternal.getBodyDataOrError(worldID, bodyID)
	return worldInternal.getDataOrError(worldID).serializableBodiesSet[bodyID] == true
end

--- Include or exclude a body from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param serializable boolean True to include the body in snapshots.
function TLP2D.World.setBodySerializable(worldID, bodyID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	worldInternal.getBodyDataOrError(worldID, bodyID)
	local worldData = worldInternal.getDataOrError(worldID)
	local set = worldData.serializableBodiesSet
	local list = worldData.serializableBodyIDs
	if serializable then
		if not set[bodyID] then
			set[bodyID] = true
			list[#list + 1] = bodyID
		end
	elseif set[bodyID] then
		set[bodyID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, bodyID)
	end
end

--- Return whether a collider is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@return boolean serializable True when the collider is serializable.
function TLP2D.World.getColliderSerializable(worldID, colliderID)
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	return colliderData[COLLIDER_DATA_SERIALIZABLE] == true
end

--- Include or exclude a collider from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param colliderID TLP2D.ColliderID Collider ID.
---@param serializable boolean True to include the collider in snapshots.
function TLP2D.World.setColliderSerializable(worldID, colliderID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	local colliderData = worldInternal.getColliderDataOrError(worldID, colliderID)
	local worldData = worldInternal.getDataOrError(worldID)
	colliderData[COLLIDER_DATA_SERIALIZABLE] = serializable
	local set = worldData.serializableCollidersSet
	local list = worldData.serializableColliderIDs
	if serializable then
		if not set[colliderID] then
			set[colliderID] = true
			list[#list + 1] = colliderID
		end
	elseif set[colliderID] then
		set[colliderID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, colliderID)
	end
end

--- Return whether a trigger is included by World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@return boolean serializable True when the trigger is serializable.
function TLP2D.World.getTriggerSerializable(worldID, triggerID)
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	return triggerData[TRIGGER_DATA_SERIALIZABLE] == true
end

--- Include or exclude a trigger from World.serialize.
---@param worldID TLP2D.WorldID World ID.
---@param triggerID TLP2D.TriggerID Trigger ID.
---@param serializable boolean True to include the trigger in snapshots.
function TLP2D.World.setTriggerSerializable(worldID, triggerID, serializable)
	if type(serializable) ~= "boolean" then
		error("bad argument #3 'serializable': boolean expected got " .. type(serializable), 2)
	end
	local triggerData = worldInternal.getTriggerDataOrError(worldID, triggerID)
	local worldData = worldInternal.getDataOrError(worldID)
	triggerData[TRIGGER_DATA_SERIALIZABLE] = serializable
	local set = worldData.serializableTriggersSet
	local list = worldData.serializableTriggerIDs
	if serializable then
		if not set[triggerID] then
			set[triggerID] = true
			list[#list + 1] = triggerID
		end
	elseif set[triggerID] then
		set[triggerID] = nil
		TLP2D.Utils.listFastRemoveFirst(list, triggerID)
	end
end

function worldInternal.createContactRecord(worldData, lowerID, higherID)
	local lowerData = worldData.collidersData[lowerID]
	local higherData = worldData.collidersData[higherID]
	local lowerBodyID = lowerData[COLLIDER_DATA_BODY]
	local higherBodyID = higherData[COLLIDER_DATA_BODY]
	local free = worldData.freeContacts
	local count = #free
	local contact = free[count]
	if contact then
		free[count] = nil
	else
		contact = {
			active = false,
			seenStep = 0,
			lastSolvedStep = -1,
			solve = false,
			gridContact = false,
			isCircle1 = false,
			isCircle2 = false,
			normalX = 0,
			normalY = 0,
			tangentX = 0,
			tangentY = 0,
			depth = 0,
			pointCount = 0,
			referenceSide = 0,
			referenceEdge = 0,
			incidentEdge = 0,
			staticFriction = 0,
			dynamicFriction = 0,
			restitution = 0,
			invMass1 = 0,
			invMass2 = 0,
			invAngularMass1 = 0,
			invAngularMass2 = 0,
			contactIndex = nil,
			points = {
				{
					x = 0,
					y = 0,
					depth = 0,
					featureID = 0,
					gridCellA = 0,
					gridCellB = 0,
					gridLocal = 0,
					normalImpulse = 0,
					tangentImpulse = 0,
					normalMass = 0,
					tangentMass = 0,
					velocityBias = 0,
					rx1 = 0,
					ry1 = 0,
					rx2 = 0,
					ry2 = 0,
					anchor1X = 0,
					anchor1Y = 0,
					anchor2X = 0,
					anchor2Y = 0,
				},
				{
					x = 0,
					y = 0,
					depth = 0,
					featureID = 0,
					gridCellA = 0,
					gridCellB = 0,
					gridLocal = 0,
					normalImpulse = 0,
					tangentImpulse = 0,
					normalMass = 0,
					tangentMass = 0,
					velocityBias = 0,
					rx1 = 0,
					ry1 = 0,
					rx2 = 0,
					ry2 = 0,
					anchor1X = 0,
					anchor1Y = 0,
					anchor2X = 0,
					anchor2Y = 0,
				},
			},
		}
	end
	contact.colliderID1 = lowerID
	contact.colliderID2 = higherID
	contact.colliderData1 = lowerData
	contact.colliderData2 = higherData
	contact.colliderCache1 = worldData.colliderCaches[lowerID]
	contact.colliderCache2 = worldData.colliderCaches[higherID]
	contact.bodyID1 = lowerBodyID
	contact.bodyID2 = higherBodyID
	contact.bodyData1 = worldData.bodiesData[lowerBodyID]
	contact.bodyData2 = worldData.bodiesData[higherBodyID]
	contact.cache1 = worldData.bodyCaches[lowerBodyID]
	contact.cache2 = worldData.bodyCaches[higherBodyID]
	local cache = worldData.contactCache
	local lowerCache = cache[lowerID]
	if not lowerCache then
		lowerCache = {}
		cache[lowerID] = lowerCache
	end
	lowerCache[higherID] = contact
	return contact
end

function worldInternal.activateContact(worldData, contact)
	if not contact.active then
		local contacts = worldData.contacts
		local index = #contacts + 1
		contacts[index] = contact
		contact.active = true
		contact.contactIndex = index
		local cache1 = worldData.colliderCaches[contact.colliderID1]
		if cache1 then
			local list = cache1.contactList
			if not list then
				list = {}
				cache1.contactList = list
			end
			local count = #list + 1
			list[count] = contact
			contact.colliderIndex1 = count
		end
		local cache2 = worldData.colliderCaches[contact.colliderID2]
		if cache2 then
			local list = cache2.contactList
			if not list then
				list = {}
				cache2.contactList = list
			end
			local count = #list + 1
			list[count] = contact
			contact.colliderIndex2 = count
		end
	end
end

function worldInternal.deactivateContact(worldData, contact)
	if not contact.active then
		return
	end
	local contacts = worldData.contacts
	local index = contact.contactIndex
	local lastIndex = #contacts
	if index and index <= lastIndex and contacts[index] == contact then
		local moved = contacts[lastIndex]
		contacts[lastIndex] = nil
		if index ~= lastIndex then
			contacts[index] = moved
			moved.contactIndex = index
		end
	else
		for i = lastIndex, 1, -1 do
			if contacts[i] == contact then
				local moved = contacts[lastIndex]
				contacts[lastIndex] = nil
				if i ~= lastIndex then
					contacts[i] = moved
					moved.contactIndex = i
				end
				break
			end
		end
	end
	local cache1 = worldData.colliderCaches[contact.colliderID1]
	local list1 = cache1 and cache1.contactList
	if list1 then
		local pos = contact.colliderIndex1
		if pos and list1[pos] == contact then
			local last = list1[#list1]
			list1[pos] = last
			list1[#list1] = nil
			if last and last ~= contact then
				if last.colliderID1 == contact.colliderID1 then
					last.colliderIndex1 = pos
				else
					last.colliderIndex2 = pos
				end
			end
		end
	end
	local cache2 = worldData.colliderCaches[contact.colliderID2]
	local list2 = cache2 and cache2.contactList
	if list2 then
		local pos = contact.colliderIndex2
		if pos and list2[pos] == contact then
			local last = list2[#list2]
			list2[pos] = last
			list2[#list2] = nil
			if last and last ~= contact then
				if last.colliderID1 == contact.colliderID2 then
					last.colliderIndex1 = pos
				else
					last.colliderIndex2 = pos
				end
			end
		end
	end
	contact.colliderIndex1 = nil
	contact.colliderIndex2 = nil
	if physicsInternal.eventColliderContactRemoved then
		physicsInternal.eventColliderContactRemoved(worldData, contact)
	end
	local row = worldData.contactCache[contact.colliderID1]
	if row and row[contact.colliderID2] == contact then
		row[contact.colliderID2] = nil
		if not next(row) then
			worldData.contactCache[contact.colliderID1] = nil
		end
	end
	contact.active = false
	contact.contactIndex = nil
	contact.solve = false
	contact.pointCount = 0
	contact.lastSolvedStep = -1
	contact.referenceSide = 0
	contact.referenceEdge = 0
	contact.incidentEdge = 0
	local points = contact.points
	for i = 1, 2 do
		local point = points[i]
		point.normalImpulse = 0
		point.tangentImpulse = 0
		point.gridCellA, point.gridCellB, point.gridLocal = 0, 0, 0
	end
	-- End events own a separate pair snapshot. Do not retain a body's data
	-- or carry warm-start state to another pair. Bound the idle storage even
	-- when a large pile separates in one step.
	local free = worldData.freeContacts
	if #free < 128 then
		contact.colliderData1, contact.colliderData2 = nil, nil
		contact.colliderCache1, contact.colliderCache2 = nil, nil
		contact.bodyData1, contact.bodyData2 = nil, nil
		contact.cache1, contact.cache2 = nil, nil
		contact.contactActiveStamp = nil
		contact.seenStep = 0
		free[#free + 1] = contact
	end
end

function worldInternal.sameFeature(oldFeatureID, oldCellA, oldCellB, oldLocal, source)
	local sourceCellA = source.gridCellA or 0
	local sourceCellB = source.gridCellB or 0
	local sourceLocal = source.gridLocal or 0
	if oldCellA ~= 0 or oldCellB ~= 0 then
		return sourceLocal ~= 0 and oldCellA == sourceCellA and oldCellB == sourceCellB and oldLocal == sourceLocal
	end
	if sourceCellA ~= 0 or sourceCellB ~= 0 then
		return false
	end
	return oldFeatureID == source.featureID
end

function worldInternal.mergeManifold(worldData, contact, manifold)
	local oldID1, oldNormal1, oldTangent1 = nil, 0, 0
	local oldID2, oldNormal2, oldTangent2 = nil, 0, 0
	local oldA1, oldB1, oldL1 = 0, 0, 0
	local oldA2, oldB2, oldL2 = 0, 0, 0
	if contact.active then
		local oldPoint1 = contact.points[1]
		if oldPoint1 then
			oldID1, oldNormal1, oldTangent1 = oldPoint1.featureID, oldPoint1.normalImpulse, oldPoint1.tangentImpulse
			if contact.gridContact then
				oldA1, oldB1, oldL1 = oldPoint1.gridCellA or 0, oldPoint1.gridCellB or 0, oldPoint1.gridLocal or 0
			end
		end
		if contact.pointCount >= 2 then
			local oldPoint2 = contact.points[2]
			oldID2, oldNormal2, oldTangent2 = oldPoint2.featureID, oldPoint2.normalImpulse, oldPoint2.tangentImpulse
			if contact.gridContact then
				oldA2, oldB2, oldL2 = oldPoint2.gridCellA or 0, oldPoint2.gridCellB or 0, oldPoint2.gridLocal or 0
			end
		end
	end
	contact.normalX = manifold.normalX
	contact.normalY = manifold.normalY
	contact.depth = manifold.depth
	contact.referenceSide = manifold.referenceSide
	contact.referenceEdge = manifold.referenceEdge
	contact.incidentEdge = manifold.incidentEdge
	local pointCount = manifold.pointCount
	contact.pointCount = pointCount
	local points = contact.points
	if contact.gridContact then
		local sameFeature = worldInternal.sameFeature
		for i = 1, pointCount do
			local source = manifold.points[i]
			local target = points[i]
			target.x = source.x
			target.y = source.y
			target.depth = source.depth
			target.featureID = source.featureID
			target.gridCellA = source.gridCellA or 0
			target.gridCellB = source.gridCellB or 0
			target.gridLocal = source.gridLocal or 0
			if oldID1 and sameFeature(oldID1, oldA1, oldB1, oldL1, source) then
				target.normalImpulse = oldNormal1
				target.tangentImpulse = oldTangent1
			elseif oldID2 and sameFeature(oldID2, oldA2, oldB2, oldL2, source) then
				target.normalImpulse = oldNormal2
				target.tangentImpulse = oldTangent2
			else
				target.normalImpulse = 0
				target.tangentImpulse = 0
			end
		end
	else
		for i = 1, pointCount do
			local source = manifold.points[i]
			local target = points[i]
			target.x = source.x
			target.y = source.y
			target.depth = source.depth
			target.featureID = source.featureID
			if oldID1 and oldID1 == source.featureID then
				target.normalImpulse = oldNormal1
				target.tangentImpulse = oldTangent1
			elseif oldID2 and oldID2 == source.featureID then
				target.normalImpulse = oldNormal2
				target.tangentImpulse = oldTangent2
			else
				target.normalImpulse = 0
				target.tangentImpulse = 0
			end
		end
	end
	for i = pointCount + 1, 2 do
		local target = points[i]
		target.normalImpulse = 0
		target.tangentImpulse = 0
	end
	worldInternal.activateContact(worldData, contact)
end

function worldInternal.buildManifold(contact, manifold, colliderData1, colliderCache1, colliderData2, colliderCache2)
	local shape1 = colliderData1[COLLIDER_DATA_SHAPE]
	local shape2 = colliderData2[COLLIDER_DATA_SHAPE]
	local shapeType = TLP2D.Shape.Type
	local isCircle1 = shape1 == TLP2D_Shape_Type_Circle
	local isCircle2 = shape2 == TLP2D_Shape_Type_Circle
	contact.isCircle1 = isCircle1
	contact.isCircle2 = isCircle2
	local wasGridContact = contact.gridContact == true
	local isGridContact = shape1 == shapeType.Grid or shape2 == shapeType.Grid
	contact.gridContact = isGridContact
	-- tryPair already synchronized both transforms for the AABB test.
	if isGridContact or wasGridContact then
		for i = 1, 2 do
			local scratchPoint = manifold.points[i]
			scratchPoint.gridCellA, scratchPoint.gridCellB, scratchPoint.gridLocal = 0, 0, 0
		end
		if wasGridContact and not isGridContact then
			for i = 1, 2 do
				local oldPoint = contact.points[i]
				oldPoint.gridCellA, oldPoint.gridCellB, oldPoint.gridLocal = 0, 0, 0
			end
		end
	end
	local vertices1 = colliderCache1.transformedVertices
	local vertices2 = colliderCache2.transformedVertices
	local shapeData1 = colliderData1[COLLIDER_DATA_SHAPE_DATA]
	local shapeData2 = colliderData2[COLLIDER_DATA_SHAPE_DATA]
	-- Grid shapes are unions of solid cells; they compose cell manifolds.
	if shape1 == shapeType.Grid then
		return physicsInternal.buildGridOtherManifold(
			shapeData1,
			colliderCache1,
			shape2,
			shapeData2,
			colliderCache2,
			manifold
		)
	elseif shape2 == shapeType.Grid then
		local hit = physicsInternal.buildGridOtherManifold(
			shapeData2,
			colliderCache2,
			shape1,
			shapeData1,
			colliderCache1,
			manifold
		)
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	end
	-- Point and Line shapes (zero-area).
	if shape1 == shapeType.Point then
		local px, py = colliderCache1.worldX, colliderCache1.worldY
		if isCircle2 then
			return physicsInternal.buildPointCircleManifold(
				px,
				py,
				colliderCache2.worldX,
				colliderCache2.worldY,
				shapeData2,
				manifold
			)
		end
		return physicsInternal.buildPointPolygonManifold(px, py, vertices2, manifold)
	elseif shape2 == shapeType.Point then
		local px, py = colliderCache2.worldX, colliderCache2.worldY
		local hit
		if isCircle1 then
			hit = physicsInternal.buildPointCircleManifold(
				px,
				py,
				colliderCache1.worldX,
				colliderCache1.worldY,
				shapeData1,
				manifold
			)
		else
			hit = physicsInternal.buildPointPolygonManifold(px, py, vertices1, manifold)
		end
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	elseif shape1 == shapeType.Line then
		local v1, v2 = vertices1[1], vertices1[2]
		if isCircle2 then
			return physicsInternal.buildLineCircleManifold(
				v1[1],
				v1[2],
				v2[1],
				v2[2],
				colliderCache2.worldX,
				colliderCache2.worldY,
				shapeData2,
				manifold
			)
		end
		local prefX, prefY = 0, 0
		if contact.active then
			prefX, prefY = -contact.normalX, -contact.normalY
		end
		return physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], vertices2, manifold, prefX, prefY)
	elseif shape2 == shapeType.Line then
		local v1, v2 = vertices2[1], vertices2[2]
		local hit
		if isCircle1 then
			hit = physicsInternal.buildLineCircleManifold(
				v1[1],
				v1[2],
				v2[1],
				v2[2],
				colliderCache1.worldX,
				colliderCache1.worldY,
				shapeData1,
				manifold
			)
		else
			local prefX, prefY = 0, 0
			if contact.active then
				prefX, prefY = contact.normalX, contact.normalY
			end
			hit =
				physicsInternal.buildLinePolygonManifold(v1[1], v1[2], v2[1], v2[2], vertices1, manifold, prefX, prefY)
		end
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	end
	if isCircle1 and isCircle2 then
		return physicsInternal.buildCircleCircleManifold(
			colliderCache1.worldX,
			colliderCache1.worldY,
			shapeData1,
			colliderCache2.worldX,
			colliderCache2.worldY,
			shapeData2,
			manifold
		)
	elseif isCircle1 then
		return physicsInternal.buildCirclePolygonManifold(
			colliderCache1.worldX,
			colliderCache1.worldY,
			shapeData1,
			vertices2,
			manifold
		)
	elseif isCircle2 then
		local hit = physicsInternal.buildCirclePolygonManifold(
			colliderCache2.worldX,
			colliderCache2.worldY,
			shapeData2,
			vertices1,
			manifold
		)
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	else
		local previousSide = contact.active and contact.referenceSide or 0
		local previousEdge = contact.active and contact.referenceEdge or 0
		local previousIncidentEdge = contact.active and contact.incidentEdge or 0
		return physicsInternal.buildPolygonPolygonManifold(
			vertices1,
			#vertices1,
			1,
			vertices2,
			#vertices2,
			1,
			previousSide,
			previousEdge,
			previousIncidentEdge,
			manifold
		)
	end
end

function worldInternal.tryPair(worldData, colliderID, otherColliderID, stepIndex)
	if otherColliderID == colliderID then
		return
	end
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local colliderData = collidersData[colliderID]
	local otherColliderData = collidersData[otherColliderID]
	if not colliderData or not otherColliderData then
		return
	end
	local colliderCache = colliderCaches[colliderID]
	local otherColliderCache = colliderCaches[otherColliderID]
	if not colliderCache or not otherColliderCache then
		return
	end
	-- Active queries are symmetric for overlapping AABBs. Keep the first
	-- encounter in traversal order, including rejected and separated pairs.
	if otherColliderCache.broadphaseOrder and otherColliderCache.broadphaseOrder < colliderCache.broadphaseOrder then
		return
	end
	if colliderData[COLLIDER_DATA_BODY] == otherColliderData[COLLIDER_DATA_BODY] then
		return
	end
	local bodyData = worldData.bodiesData[colliderData[COLLIDER_DATA_BODY]]
	local otherBodyData = worldData.bodiesData[otherColliderData[COLLIDER_DATA_BODY]]
	if not bodyData or not otherBodyData then
		return
	end
	if
		bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic
		and otherBodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic
	then
		return
	end
	local lowerID, higherID = colliderID, otherColliderID
	if otherColliderID < colliderID then
		lowerID, higherID = otherColliderID, colliderID
	end
	local lowerCache = worldData.contactCache[lowerID]
	local record = lowerCache and lowerCache[higherID] or nil
	local lowerData = collidersData[lowerID]
	local higherData = collidersData[higherID]
	local lowerColliderCache = colliderCaches[lowerID]
	local higherColliderCache = colliderCaches[higherID]
	-- Hash queries also return distant occupants of the same grid cells.
	local aabb1 = physicsInternal.colliderEnsureTransform(lowerData, lowerColliderCache)
	local aabb2 = physicsInternal.colliderEnsureTransform(higherData, higherColliderCache)
	if not TLP2D_Collision_checkAABB(aabb1, aabb2) then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if
		not physicsInternal.jointsAllowCollision(
			worldData,
			lowerData[COLLIDER_DATA_BODY],
			higherData[COLLIDER_DATA_BODY]
		)
	then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if
		not physicsInternal.colliderIsAttachedShaped(lowerData, lowerColliderCache)
		or not physicsInternal.colliderIsAttachedShaped(higherData, higherColliderCache)
	then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if
		not physicsInternal.pairAllowed(
			worldData,
			"collider",
			lowerID,
			higherID,
			lowerData[COLLIDER_DATA_LAYER_MASK],
			higherData[COLLIDER_DATA_LAYER_MASK]
		)
	then
		if record and record.active then
			worldInternal.deactivateContact(worldData, record)
		end
		return
	end
	if record and record.seenStep == stepIndex then
		return
	end
	local manifold = worldData.scratchManifold
	-- Only allocate persistent impulses and adjacency for a real contact.
	local probe = record or worldData.contactProbe
	if not probe then
		probe = { active = false, points = { {}, {} } }
		worldData.contactProbe = probe
	end
	if worldInternal.buildManifold(probe, manifold, lowerData, lowerColliderCache, higherData, higherColliderCache) then
		if not record then
			record = worldInternal.createContactRecord(worldData, lowerID, higherID)
			record.gridContact = probe.gridContact
			record.isCircle1, record.isCircle2 = probe.isCircle1, probe.isCircle2
		end
		record.seenStep = stepIndex
		worldInternal.mergeManifold(worldData, record, manifold)
	elseif record and record.active then
		worldInternal.deactivateContact(worldData, record)
	end
end

function worldInternal.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
	bodyCache.boundaryMinX = false
	bodyCache.boundaryMaxX = false
	bodyCache.boundaryMinY = false
	bodyCache.boundaryMaxY = false
	local aabbMinX, aabbMinY, aabbMaxX, aabbMaxY = physicsInternal.bodyUnionAABB(bodyCache)
	local width = aabbMaxX - aabbMinX
	local height = aabbMaxY - aabbMinY
	local boundaryWidth = maxX - minX
	local boundaryHeight = maxY - minY
	local correctionX, correctionY = 0, 0
	local hitX, hitY = false, false
	if width >= boundaryWidth then
		correctionX = (minX + maxX) * 0.5 - (aabbMinX + aabbMaxX) * 0.5
		hitX = true
		bodyCache.boundaryMinX = true
		bodyCache.boundaryMaxX = true
	elseif aabbMinX < minX then
		correctionX = minX - aabbMinX
		hitX = true
		bodyCache.boundaryMinX = true
	elseif aabbMaxX > maxX then
		correctionX = maxX - aabbMaxX
		hitX = true
		bodyCache.boundaryMaxX = true
	end
	if height >= boundaryHeight then
		correctionY = (minY + maxY) * 0.5 - (aabbMinY + aabbMaxY) * 0.5
		hitY = true
		bodyCache.boundaryMinY = true
		bodyCache.boundaryMaxY = true
	elseif aabbMinY < minY then
		correctionY = minY - aabbMinY
		hitY = true
		bodyCache.boundaryMinY = true
	elseif aabbMaxY > maxY then
		correctionY = maxY - aabbMaxY
		hitY = true
		bodyCache.boundaryMaxY = true
	end
	if hitX or hitY then
		bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + correctionX
		bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + correctionY
		if hitX then
			bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
		end
		if hitY then
			bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
		end
		physicsInternal.markBodyChildrenDirty(bodyCache)
	end
end

function worldInternal.broadphase(worldData, stepIndex)
	local collidersData = worldData.collidersData
	local colliderCaches = worldData.colliderCaches
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local mode = worldData.broadphase
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	local queryStack = worldData.queryStack
	local queryResults = worldData.queryResults
	local spatialQueryScratch = worldData.spatialQueryScratch
	local active = worldData.activeColliderIDs
	if not active then
		active = {}
		worldData.activeColliderIDs = active
	end
	local oldActiveCount = #active
	for i = 1, oldActiveCount do
		local colliderCache = colliderCaches[active[i]]
		if colliderCache then
			colliderCache.broadphaseOrder = false
			local hits = colliderCache.broadphaseStaticHits
			for h = #hits, 1, -1 do
				hits[h] = nil
			end
		end
	end
	local activeCount = 0
	local dynamicBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
	for i = 1, #dynamicBodyIDs do
		local bodyCache = bodyCaches[dynamicBodyIDs[i]]
		if bodyCache and bodyCache.awake then
			local colliderIDs = bodyCache.colliderIDs
			for j = 1, #colliderIDs do
				local colliderID = colliderIDs[j]
				local colliderData = collidersData[colliderID]
				local colliderCache = colliderCaches[colliderID]
				if
					colliderData
					and colliderCache
					and not colliderCache.broadphaseOrder
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					activeCount = activeCount + 1
					colliderCache.broadphaseOrder = activeCount
					active[activeCount] = colliderID
				end
			end
		end
	end
	local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
	for i = 1, #kinematicBodyIDs do
		local bodyID = kinematicBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if
			bodyData
			and bodyCache
			and (
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			)
		then
			local colliderIDs = bodyCache.colliderIDs
			for j = 1, #colliderIDs do
				local colliderID = colliderIDs[j]
				local colliderData = collidersData[colliderID]
				local colliderCache = colliderCaches[colliderID]
				if
					colliderData
					and colliderCache
					and not colliderCache.broadphaseOrder
					and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
				then
					activeCount = activeCount + 1
					colliderCache.broadphaseOrder = activeCount
					active[activeCount] = colliderID
				end
			end
		end
	end
	for i = oldActiveCount, activeCount + 1, -1 do
		active[i] = nil
	end
	worldInternal.clearRecordList(worldData.activeContactRecords)
	if activeCount == 0 then
		return
	end
	local staticCount = worldData.staticShapedColliderCount or 0
	local useStaticPass = mode == "hybrid" and staticCount > 0 and staticCount * 4 <= activeCount
	if useStaticPass then
		local staticColliderIDs = worldData.staticShapedColliderIDs or {}
		for i = 1, #staticColliderIDs do
			local colliderID = staticColliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if
				colliderData
				and colliderCache
				and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
			then
				local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
				local count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					local otherID = queryResults[c].customData
					local otherCache = colliderCaches[otherID]
					if otherCache and otherCache.broadphaseOrder then
						local hits = otherCache.broadphaseStaticHits
						hits[#hits + 1] = colliderID
					end
					queryResults[c] = nil
				end
			end
		end
	end
	for ai = 1, activeCount do
		local colliderID = active[ai]
		local colliderData = collidersData[colliderID]
		local colliderCache = colliderCaches[colliderID]
		if colliderData and colliderCache then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			if useStaticPass then
				local hits = colliderCache.broadphaseStaticHits
				for h = 1, #hits do
					worldInternal.tryPair(worldData, colliderID, hits[h], stepIndex)
					hits[h] = nil
				end
			end
			if mode == "hash" then
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					spatialQueryScratch,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			elseif mode == "tree" or (mode == "hybrid" and (useStaticPass or staticCount == 0)) then
				local count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			else
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					spatialQueryScratch,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
				count = physicsInternal.dynTreeQueryInto(
					broadphaseTree,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4],
					queryStack,
					queryResults
				)
				for c = 1, count do
					worldInternal.tryPair(worldData, colliderID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			end
		end
	end
	local contactStamp = (worldData.activeContactStampCounter or 0) + 1
	worldData.activeContactStampCounter = contactStamp
	local activeContacts = worldData.activeContactRecords
	local contactCount = 0
	for ai = 1, activeCount do
		local colliderCache = colliderCaches[active[ai]]
		local contacts = colliderCache and colliderCache.contactList
		if contacts then
			for k = 1, #contacts do
				local contact = contacts[k]
				if contact.active and contact.contactActiveStamp ~= contactStamp then
					contact.contactActiveStamp = contactStamp
					contactCount = contactCount + 1
					activeContacts[contactCount] = contact
				end
			end
		end
	end
end

function worldInternal.pruneContacts(worldData, stepIndex)
	local active = worldData.activeContactRecords
	local write = 0
	for i = 1, #active do
		local contact = active[i]
		if contact.active then
			if contact.seenStep ~= stepIndex then
				local cache1, cache2 = contact.colliderCache1, contact.colliderCache2
				if (cache1 and cache1.broadphaseOrder) or (cache2 and cache2.broadphaseOrder) then
					worldInternal.deactivateContact(worldData, contact)
				end
			end
			if contact.active then
				write = write + 1
				active[write] = contact
			end
		end
	end
	for i = #active, write + 1, -1 do
		active[i] = nil
	end
end

function worldInternal.findIslandRoot(worldData, bodyID)
	local bodyCaches = worldData.bodyCaches
	local root = bodyID
	while true do
		local parent = bodyCaches[root].islandParent
		if parent == root then
			break
		end
		root = parent
	end
	while bodyID ~= root do
		local cache = bodyCaches[bodyID]
		local parent = cache.islandParent
		cache.islandParent = root
		bodyID = parent
	end
	return root
end

function worldInternal.unionIslands(worldData, bodyID1, bodyID2)
	local root1 = worldInternal.findIslandRoot(worldData, bodyID1)
	local root2 = worldInternal.findIslandRoot(worldData, bodyID2)
	if root1 == root2 then
		return root1
	end
	local bodyCaches = worldData.bodyCaches
	local cache1, cache2 = bodyCaches[root1], bodyCaches[root2]
	if cache1.islandRank < cache2.islandRank then
		root1, root2 = root2, root1
		cache1, cache2 = cache2, cache1
	end
	cache2.islandParent = root1
	if cache1.islandRank == cache2.islandRank then
		cache1.islandRank = cache1.islandRank + 1
	end
	return root1
end

function worldInternal.updateIslandsAndWake(worldData)
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awake = worldData.awakeDynamicBodyIDs
	if not awake then
		awake = {}
		worldData.awakeDynamicBodyIDs = awake
		worldData.awakeDynamicIndex = {}
	end
	local function wakeIslandBody(bodyID)
		local cache = bodyCaches[bodyID]
		if not cache then
			return nil
		end
		if not cache.awake then
			worldInternal.wakeBodyByID(worldData, bodyID)
			cache.islandParent = bodyID
			cache.islandRank = 1
			cache.islandAwake = false
		end
		return cache
	end
	for i = 1, #awake do
		local cache = bodyCaches[awake[i]]
		cache.islandParent = awake[i]
		cache.islandRank = 1
		cache.islandAwake = false
	end
	local function processDynamicBody(bodyID)
		local bodyCache = bodyCaches[bodyID]
		local colliderIDs = bodyCache.colliderIDs
		for ci = 1, #colliderIDs do
			local colliderCache = worldData.colliderCaches[colliderIDs[ci]]
			local contacts = colliderCache and colliderCache.contactList
			if contacts then
				for k = 1, #contacts do
					local contact = contacts[k]
					if contact.active then
						local otherID = nil
						local otherData = nil
						if contact.bodyID1 == bodyID then
							otherID = contact.bodyID2
							otherData = contact.bodyData2
						else
							otherID = contact.bodyID1
							otherData = contact.bodyData1
						end
						if otherData then
							local otherType = otherData[BODY_DATA_TYPE]
							if otherType == TLP2D_Body_Type_Dynamic then
								wakeIslandBody(otherID)
								worldInternal.unionIslands(worldData, bodyID, otherID)
							elseif otherType == TLP2D_Body_Type_Kinematic then
								if
									otherData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
									or otherData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
									or otherData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
								then
									bodyCache.sleepBlocked = true
								end
							end
						end
					end
				end
			end
		end
		local jointIDs = bodyCache.jointIDs
		local jointsData = worldData.jointsData
		if jointsData and jointIDs then
			for ji = 1, #jointIDs do
				local joint = jointsData[jointIDs[ji]]
				if joint then
					local otherID = joint.bodyID1 == bodyID and joint.bodyID2 or joint.bodyID1
					local otherData = otherID ~= 0 and bodiesData[otherID] or nil
					local otherType = otherData and otherData[BODY_DATA_TYPE] or 0
					if otherType == TLP2D_Body_Type_Dynamic then
						local otherCache = wakeIslandBody(otherID)
						worldInternal.unionIslands(worldData, bodyID, otherID)
						if joint.motorEnabled and otherCache then
							bodyCache.sleepBlocked = true
							otherCache.sleepBlocked = true
						end
					elseif joint.motorEnabled then
						bodyCache.sleepBlocked = true
					elseif otherType == TLP2D_Body_Type_Kinematic and otherData then
						if
							otherData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
							or otherData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
							or otherData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
						then
							bodyCache.sleepBlocked = true
						end
					end
				end
			end
		end
	end
	local movingKinematics = worldData.movingKinematicBodyIDs
	if movingKinematics then
		for mi = 1, #movingKinematics do
			local bodyID = movingKinematics[mi]
			local bodyCache = bodyCaches[bodyID]
			local colliderIDs = bodyCache.colliderIDs
			for ci = 1, #colliderIDs do
				local colliderCache = worldData.colliderCaches[colliderIDs[ci]]
				local contacts = colliderCache and colliderCache.contactList
				if contacts then
					for k = 1, #contacts do
						local contact = contacts[k]
						if contact.active then
							local otherType = contact.bodyData2 and contact.bodyData2[BODY_DATA_TYPE] or 0
							local otherID, otherCache = contact.bodyID2, contact.cache2
							if contact.bodyID2 == bodyID then
								otherType = contact.bodyData1 and contact.bodyData1[BODY_DATA_TYPE] or 0
								otherID, otherCache = contact.bodyID1, contact.cache1
							end
							if otherType == TLP2D_Body_Type_Dynamic and otherCache then
								otherCache.sleepBlocked = true
								wakeIslandBody(otherID)
							end
						end
					end
				end
			end
			local jointIDs = bodyCache.jointIDs
			local jointsData = worldData.jointsData
			if jointsData and jointIDs then
				for ji = 1, #jointIDs do
					local joint = jointsData[jointIDs[ji]]
					if joint then
						for endIndex = 1, 2 do
							local otherID = endIndex == 1 and joint.bodyID1 or joint.bodyID2
							if otherID ~= 0 and otherID ~= bodyID then
								local otherData = bodiesData[otherID]
								if otherData and otherData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
									local otherCache = wakeIslandBody(otherID)
									if otherCache then
										otherCache.sleepBlocked = true
									end
								end
							end
						end
					end
				end
			end
		end
	end
	local motorJointIDs = worldData.motorJointIDs
	local jointsData = worldData.jointsData
	if motorJointIDs and jointsData then
		for ji = 1, #motorJointIDs do
			local joint = jointsData[motorJointIDs[ji]]
			if joint and joint.motorEnabled then
				local bodyID1, bodyID2 = joint.bodyID1, joint.bodyID2
				local b1 = bodyID1 ~= 0 and bodiesData[bodyID1] or nil
				local b2 = bodyID2 ~= 0 and bodiesData[bodyID2] or nil
				local dyn1 = b1 and b1[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				local dyn2 = b2 and b2[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				if dyn1 then
					local c1 = wakeIslandBody(bodyID1)
					if c1 then
						c1.sleepBlocked = true
					end
				end
				if dyn2 then
					local c2 = wakeIslandBody(bodyID2)
					if c2 then
						c2.sleepBlocked = true
					end
				end
				if dyn1 and dyn2 then
					worldInternal.unionIslands(worldData, bodyID1, bodyID2)
				end
			end
		end
	end
	local nextAwake = 1
	while nextAwake <= #awake do
		processDynamicBody(awake[nextAwake])
		nextAwake = nextAwake + 1
	end
	for i = 1, #awake do
		local root = worldInternal.findIslandRoot(worldData, awake[i])
		bodyCaches[root].islandAwake = true
	end
end

function worldInternal.updateSleep(worldData, deltaTime)
	if not worldData.sleepingEnabled then
		return
	end
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awake = worldData.awakeDynamicBodyIDs
	if not awake then
		return
	end
	local linearThreshold = worldData.sleepLinearThreshold
	local linearThresholdSq = linearThreshold * linearThreshold
	local angularThreshold = worldData.sleepAngularThreshold
	local timeThreshold = worldData.sleepTimeThreshold
	for i = 1, #awake do
		local cache = bodyCaches[awake[i]]
		cache.islandCanSleep = true
		cache.islandMinSleep = math_huge
		local bodyData = bodiesData[awake[i]]
		local velocityX = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local velocityY = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		local lowMotion = velocityX * velocityX + velocityY * velocityY <= linearThresholdSq
			and math_abs(angularVelocity) <= angularThreshold
		if lowMotion then
			cache.sleepTime = cache.sleepTime + deltaTime
		else
			cache.sleepTime = 0
		end
	end
	for i = 1, #awake do
		local bodyID = awake[i]
		local cache = bodyCaches[bodyID]
		local root = worldInternal.findIslandRoot(worldData, bodyID)
		local rootCache = bodyCaches[root]
		if cache.sleepTime <= 0 or cache.sleepBlocked then
			rootCache.islandCanSleep = false
		end
		if cache.sleepTime < rootCache.islandMinSleep then
			rootCache.islandMinSleep = cache.sleepTime
		end
	end
	local i = 1
	while i <= #awake do
		local bodyID = awake[i]
		local root = worldInternal.findIslandRoot(worldData, bodyID)
		local rootCache = bodyCaches[root]
		if rootCache.islandCanSleep and rootCache.islandMinSleep >= timeThreshold then
			worldInternal.sleepBodyByID(worldData, bodyID, true)
		else
			i = i + 1
		end
	end
end

--#region Continuous collision detection (exact swept distance, conservative advancement)
(function()
	local HIT_TOL = 1e-4
	local MAX_ITER = 96
	local MAX_ARC_STEP = 0.5
	local math_ceil = math.ceil
	local RECT_X = { -1, 1, 1, -1 }
	local RECT_Y = { -1, -1, 1, 1 }

	local geomA = { circle = false, kind = 0, cx = 0, cy = 0, radius = 0, count = 0, x = {}, y = {} }
	local geomB = { circle = false, kind = 0, cx = 0, cy = 0, radius = 0, count = 0, x = {}, y = {} }
	local cellGeomA = { kind = 2, count = 4, x = { 0, 0, 0, 0 }, y = { 0, 0, 0, 0 } }
	local cellGeomB = { kind = 2, count = 4, x = { 0, 0, 0, 0 }, y = { 0, 0, 0, 0 } }
	local motionA = { x0 = 0, y0 = 0, rot0 = 0, dx = 0, dy = 0, dr = 0 }
	local motionB = { x0 = 0, y0 = 0, rot0 = 0, dx = 0, dy = 0, dr = 0 }
	local phaseTimes = { 0, 0, 0, 0 }

	local startX, startY, startRot = {}, {}, {}
	local deltaX, deltaY, deltaRot = {}, {}, {}
	local fraction, bodyRMax, preparedStamp, moverStamp = {}, {}, {}, {}
	local hitNX, hitNY = {}, {}
	local stampCounter = 0
	local candidateStampCounter = 0
	local scratchDirty = false
	local scratchMovers = {}
	local candidateStamp = {}
	local ccdCandidateList = {}
	local scratchMaps = {
		startX,
		startY,
		startRot,
		deltaX,
		deltaY,
		deltaRot,
		fraction,
		bodyRMax,
		preparedStamp,
		moverStamp,
		hitNX,
		hitNY,
		candidateStamp,
	}

	local function addCCDCandidate(cid, excludeID, cstamp, count, collidersData, colliderCaches)
		if cid == nil or cid == excludeID or candidateStamp[cid] == cstamp then
			return count
		end
		local cd = collidersData[cid]
		local cc = colliderCaches[cid]
		if cd and cc and physicsInternal.colliderIsAttachedShaped(cd, cc) then
			candidateStamp[cid] = cstamp
			count = count + 1
			ccdCandidateList[count] = cid
		end
		return count
	end

	local function colliderRMax(colliderData)
		local shape = colliderData[COLLIDER_DATA_SHAPE]
		local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		local lx = colliderData[COLLIDER_DATA_LOCAL_X]
		local ly = colliderData[COLLIDER_DATA_LOCAL_Y]
		local offset = math_sqrt(lx * lx + ly * ly)
		if shape == TLP2D_Shape_Type_Circle then
			return offset + shapeData
		elseif shape == TLP2D.Shape.Type.Point then
			return offset
		elseif shape == TLP2D.Shape.Type.Line then
			local r1 = math_sqrt(shapeData[1] * shapeData[1] + shapeData[2] * shapeData[2])
			local r2 = math_sqrt(shapeData[3] * shapeData[3] + shapeData[4] * shapeData[4])
			return offset + (r1 > r2 and r1 or r2)
		elseif shape == TLP2D_Shape_Type_Rectangle then
			return offset + 0.5 * math_sqrt(shapeData[1] * shapeData[1] + shapeData[2] * shapeData[2])
		elseif shape == TLP2D_Shape_Type_Polygon then
			local maxRadius = 0
			for i = 1, #shapeData do
				local v = shapeData[i]
				local r = math_sqrt(v[1] * v[1] + v[2] * v[2])
				if r > maxRadius then
					maxRadius = r
				end
			end
			return offset + maxRadius
		elseif shape == TLP2D.Shape.Type.Grid then
			local hw, hh = shapeData.width * 0.5, shapeData.height * 0.5
			return offset + math_sqrt(hw * hw + hh * hh)
		end
		return offset
	end

	local function prepareBody(worldData, bodyID, deltaTime, stamp)
		if preparedStamp[bodyID] == stamp then
			return
		end
		preparedStamp[bodyID] = stamp
		local bodyData = worldData.bodiesData[bodyID]
		local bodyCache = worldData.bodyCaches[bodyID]
		local bodyType = bodyData[BODY_DATA_TYPE]
		local moved = false
		if bodyType == TLP2D_Body_Type_Dynamic then
			moved = bodyCache.awake == true
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			moved = true
		end
		local dx, dy, dr = 0, 0, 0
		if moved then
			dx = bodyData[BODY_DATA_LINEAR_VELOCITY_X] * deltaTime
			dy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] * deltaTime
			dr = bodyData[BODY_DATA_ANGULAR_VELOCITY] * deltaTime
		end
		startX[bodyID] = bodyData[BODY_DATA_POSITION_X] - dx
		startY[bodyID] = bodyData[BODY_DATA_POSITION_Y] - dy
		startRot[bodyID] = bodyData[BODY_DATA_ROTATION] - dr
		deltaX[bodyID] = dx
		deltaY[bodyID] = dy
		deltaRot[bodyID] = dr
		fraction[bodyID] = 1
		hitNX[bodyID], hitNY[bodyID] = 0, 0
		local rmax = 0
		local colliderIDs = bodyCache.colliderIDs
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		for i = 1, #colliderIDs do
			local colliderID = colliderIDs[i]
			local colliderData = collidersData[colliderID]
			local colliderCache = colliderCaches[colliderID]
			if
				colliderData
				and colliderCache
				and physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache)
			then
				local r = colliderRMax(colliderData)
				if r > rmax then
					rmax = r
				end
			end
		end
		bodyRMax[bodyID] = rmax
	end

	local K_CIRCLE, K_POLYGON, K_POINT, K_LINE, K_GRID = 1, 2, 3, 4, 5
	local CELL_X = { -1, 1, 1, -1 }
	local CELL_Y = { -1, -1, 1, 1 }

	local function fillGridCellPolygon(geom, row, col, poly)
		local halfW, halfH = geom.gridHalfW, geom.gridHalfH
		local cellW, cellH = geom.gridCellW, geom.gridCellH
		local cx = -halfW + (col + 0.5) * cellW
		local cy = halfH - (row + 0.5) * cellH
		local cosT, sinT = geom.gridCos, geom.gridSin
		local hx, hy = cellW * 0.5, cellH * 0.5
		local ox, oy = geom.gridOriginX, geom.gridOriginY
		local px, py = poly.x, poly.y
		for i = 1, 4 do
			local lx = cx + CELL_X[i] * hx
			local ly = cy + CELL_Y[i] * hy
			px[i] = ox + lx * cosT - ly * sinT
			py[i] = oy + lx * sinT + ly * cosT
		end
		poly.kind = K_POLYGON
		poly.count = 4
	end

	local function fillGeometry(geom, colliderData, bodyX, bodyY, bodyRot)
		local shape = colliderData[COLLIDER_DATA_SHAPE]
		local shapeData = colliderData[COLLIDER_DATA_SHAPE_DATA]
		local lx = colliderData[COLLIDER_DATA_LOCAL_X]
		local ly = colliderData[COLLIDER_DATA_LOCAL_Y]
		local cosB, sinB = math_cos(bodyRot), math_sin(bodyRot)
		local originX = bodyX + lx * cosB - ly * sinB
		local originY = bodyY + lx * sinB + ly * cosB
		if shape == TLP2D_Shape_Type_Circle then
			geom.kind = K_CIRCLE
			geom.cx, geom.cy = originX, originY
			geom.radius = shapeData
			geom.count = 0
			return
		end
		local localRot = colliderData[COLLIDER_DATA_LOCAL_ROTATION]
		local totalRot = bodyRot + localRot
		local cosT, sinT = math_cos(totalRot), math_sin(totalRot)
		if shape == TLP2D.Shape.Type.Point then
			geom.kind = K_POINT
			geom.cx, geom.cy = originX, originY
			geom.count = 0
			return
		elseif shape == TLP2D.Shape.Type.Line then
			geom.kind = K_LINE
			local vx1, vy1, vx2, vy2 = shapeData[1], shapeData[2], shapeData[3], shapeData[4]
			geom.x[1] = originX + vx1 * cosT - vy1 * sinT
			geom.y[1] = originY + vx1 * sinT + vy1 * cosT
			geom.x[2] = originX + vx2 * cosT - vy2 * sinT
			geom.y[2] = originY + vx2 * sinT + vy2 * cosT
			geom.count = 2
			return
		elseif shape == TLP2D.Shape.Type.Grid then
			geom.kind = K_GRID
			geom.gridOriginX, geom.gridOriginY = originX, originY
			geom.gridCos, geom.gridSin = cosT, sinT
			geom.gridHalfW, geom.gridHalfH = shapeData.width * 0.5, shapeData.height * 0.5
			geom.gridRows, geom.gridCols = shapeData.rows, shapeData.cols
			geom.gridCellW, geom.gridCellH = shapeData.width / shapeData.cols, shapeData.height / shapeData.rows
			geom.gridCells = shapeData.cells
			geom.count = 0
			return
		end
		geom.kind = K_POLYGON
		local gx, gy = geom.x, geom.y
		local count
		if shape == TLP2D_Shape_Type_Rectangle then
			count = 4
			local hw, hh = shapeData[1] * 0.5, shapeData[2] * 0.5
			for i = 1, 4 do
				local vx, vy = RECT_X[i] * hw, RECT_Y[i] * hh
				gx[i] = originX + vx * cosT - vy * sinT
				gy[i] = originY + vx * sinT + vy * cosT
			end
		else
			local source = shapeData
			count = #source
			for i = 1, count do
				local v = source[i]
				local vx, vy = v[1], v[2]
				gx[i] = originX + vx * cosT - vy * sinT
				gy[i] = originY + vx * sinT + vy * cosT
			end
		end
		geom.count = count
	end

	local function circlePolygonDistance(circle, poly)
		local px, py = circle.cx, circle.cy
		local radius = circle.radius
		local gx, gy = poly.x, poly.y
		local n = poly.count
		local inside = true
		for i = 1, n do
			local j = i == n and 1 or i + 1
			local ex, ey = gx[j] - gx[i], gy[j] - gy[i]
			local cross = ex * (py - gy[i]) - ey * (px - gx[i])
			if cross < 0 then
				inside = false
				break
			end
		end
		if inside then
			return -radius, 0, 1
		end
		local bestD2 = math_huge
		local bestX, bestY = 0, 0
		for i = 1, n do
			local j = i == n and 1 or i + 1
			local ax, ay = gx[i], gy[i]
			local ex, ey = gx[j] - ax, gy[j] - ay
			local len2 = ex * ex + ey * ey
			local t = 0
			if len2 > 0 then
				t = ((px - ax) * ex + (py - ay) * ey) / len2
				if t < 0 then
					t = 0
				elseif t > 1 then
					t = 1
				end
			end
			local cx, cy = ax + ex * t, ay + ey * t
			local dx, dy = px - cx, py - cy
			local d2 = dx * dx + dy * dy
			if d2 < bestD2 then
				bestD2 = d2
				bestX, bestY = cx, cy
			end
		end
		local d = math_sqrt(bestD2)
		if d <= 1e-15 then
			return -radius, 0, 1
		end
		return d - radius, (bestX - px) / d, (bestY - py) / d
	end

	local function supportValue(g, dx, dy)
		local kind = g.kind
		if kind == K_CIRCLE then
			return g.cx * dx + g.cy * dy + g.radius
		elseif kind == K_POINT then
			return g.cx * dx + g.cy * dy
		elseif kind == K_LINE then
			local a = g.x[1] * dx + g.y[1] * dy
			local b = g.x[2] * dx + g.y[2] * dy
			return a > b and a or b
		elseif kind == K_GRID then
			local cosT, sinT = g.gridCos, g.gridSin
			local dlx, dly = dx * cosT + dy * sinT, -dx * sinT + dy * cosT
			local halfW, halfH = g.gridHalfW, g.gridHalfH
			local cellW, cellH = g.gridCellW, g.gridCellH
			local best = -math_huge
			local cells = g.gridCells
			local cols = g.gridCols
			local offset = g.gridOriginX * dx + g.gridOriginY * dy
			local extra = math_abs(dlx) * cellW * 0.5 + math_abs(dly) * cellH * 0.5
			for row = 0, g.gridRows - 1 do
				local cy = halfH - (row + 0.5) * cellH
				local base = row * cols
				for col = 0, cols - 1 do
					if cells[base + col + 1] then
						local cx = -halfW + (col + 0.5) * cellW
						local value = cx * dlx + cy * dly + extra
						if value > best then
							best = value
						end
					end
				end
			end
			if best == -math_huge then
				return -math_huge
			end
			return offset + best
		end
		local gx, gy = g.x, g.y
		local best = -math_huge
		for i = 1, g.count do
			local d = gx[i] * dx + gy[i] * dy
			if d > best then
				best = d
			end
		end
		return best
	end

	local function axisSeparation(gA, gB, nx, ny)
		return -supportValue(gB, -nx, -ny) - supportValue(gA, nx, ny)
	end

	local function convexConsiderAxis(gA, gB, ax, ay, bestSep, bestNx, bestNy)
		local len = math_sqrt(ax * ax + ay * ay)
		if len <= 1e-15 then
			return bestSep, bestNx, bestNy
		end
		local nx, ny = ax / len, ay / len
		local sep = axisSeparation(gA, gB, nx, ny)
		if sep > bestSep then
			bestSep, bestNx, bestNy = sep, nx, ny
		end
		local sep2 = axisSeparation(gA, gB, -nx, -ny)
		if sep2 > bestSep then
			bestSep, bestNx, bestNy = sep2, -nx, -ny
		end
		return bestSep, bestNx, bestNy
	end

	local function convexDistance(gA, gB)
		local kindA, kindB = gA.kind, gB.kind
		if (kindA == K_POINT or kindA == K_LINE) and (kindB == K_POINT or kindB == K_LINE) then
			return math_huge, 0, 1
		end
		local bestSep = -math_huge
		local bestNx, bestNy = 0, 1
		if kindA == K_POLYGON then
			local ax, ay = gA.x, gA.y
			local n = gA.count
			for i = 1, n do
				local j = i == n and 1 or i + 1
				bestSep, bestNx, bestNy =
					convexConsiderAxis(gA, gB, ay[j] - ay[i], -(ax[j] - ax[i]), bestSep, bestNx, bestNy)
			end
		elseif kindA == K_LINE then
			bestSep, bestNx, bestNy =
				convexConsiderAxis(gA, gB, gA.y[1] - gA.y[2], gA.x[2] - gA.x[1], bestSep, bestNx, bestNy)
		end
		if kindB == K_POLYGON then
			local bx, by = gB.x, gB.y
			local n = gB.count
			for i = 1, n do
				local j = i == n and 1 or i + 1
				bestSep, bestNx, bestNy =
					convexConsiderAxis(gA, gB, by[j] - by[i], -(bx[j] - bx[i]), bestSep, bestNx, bestNy)
			end
		elseif kindB == K_LINE then
			bestSep, bestNx, bestNy =
				convexConsiderAxis(gA, gB, gB.y[1] - gB.y[2], gB.x[2] - gB.x[1], bestSep, bestNx, bestNy)
		end
		return bestSep, bestNx, bestNy
	end

	local function circlePointDistance(circle, point)
		local dx, dy = point.cx - circle.cx, point.cy - circle.cy
		local d = math_sqrt(dx * dx + dy * dy)
		if d <= 1e-15 then
			return -circle.radius, 0, 1
		end
		return d - circle.radius, dx / d, dy / d
	end

	local function circleLineDistance(circle, line)
		local ax, ay = line.x[1], line.y[1]
		local bx, by = line.x[2], line.y[2]
		local ex, ey = bx - ax, by - ay
		local len2 = ex * ex + ey * ey
		local t = 0
		if len2 > 0 then
			t = ((circle.cx - ax) * ex + (circle.cy - ay) * ey) / len2
			if t < 0 then
				t = 0
			elseif t > 1 then
				t = 1
			end
		end
		local px, py = ax + ex * t, ay + ey * t
		local dx, dy = px - circle.cx, py - circle.cy
		local d = math_sqrt(dx * dx + dy * dy)
		if d <= 1e-15 then
			local len = math_sqrt(len2)
			if len <= 0 then
				return -circle.radius, 0, 1
			end
			return -circle.radius, -ey / len, ex / len
		end
		return d - circle.radius, dx / d, dy / d
	end

	local function distanceNonGrid(gA, gB)
		local kindA, kindB = gA.kind, gB.kind
		if kindA == K_CIRCLE and kindB == K_CIRCLE then
			local dx, dy = gB.cx - gA.cx, gB.cy - gA.cy
			local d = math_sqrt(dx * dx + dy * dy)
			if d <= 1e-15 then
				return -(gA.radius + gB.radius), 0, 1
			end
			return d - gA.radius - gB.radius, dx / d, dy / d
		elseif kindA == K_CIRCLE then
			if kindB == K_POLYGON then
				return circlePolygonDistance(gA, gB)
			elseif kindB == K_POINT then
				return circlePointDistance(gA, gB)
			elseif kindB == K_LINE then
				return circleLineDistance(gA, gB)
			end
		elseif kindB == K_CIRCLE then
			local d, nx, ny
			if kindA == K_POLYGON then
				d, nx, ny = circlePolygonDistance(gB, gA)
			elseif kindA == K_POINT then
				d, nx, ny = circlePointDistance(gB, gA)
			elseif kindA == K_LINE then
				d, nx, ny = circleLineDistance(gB, gA)
			end
			return d, -nx, -ny
		end
		return convexDistance(gA, gB)
	end

	local function exactConvexDistance(gA, gB)
		local minX, maxX, minY, maxY = gA.x[1], gA.x[1], gA.y[1], gA.y[1]
		for i = 2, gA.count do
			if gA.x[i] < minX then
				minX = gA.x[i]
			end
			if gA.x[i] > maxX then
				maxX = gA.x[i]
			end
			if gA.y[i] < minY then
				minY = gA.y[i]
			end
			if gA.y[i] > maxY then
				maxY = gA.y[i]
			end
		end
		local best2 = math_huge
		local bnx, bny = 0, 1
		for i = 1, gB.count do
			local px, py = gB.x[i], gB.y[i]
			local cx = px < minX and minX or (px > maxX and maxX or px)
			local cy = py < minY and minY or (py > maxY and maxY or py)
			local dx, dy = px - cx, py - cy
			local d2 = dx * dx + dy * dy
			if d2 > 0 and d2 < best2 then
				local d = math_sqrt(d2)
				best2, bnx, bny = d2, dx / d, dy / d
			end
		end
		for i = 1, gA.count do
			local px, py = gA.x[i], gA.y[i]
			for j = 1, gB.count do
				local j2 = j == gB.count and 1 or j + 1
				local ax, ay = gB.x[j], gB.y[j]
				local ex, ey = gB.x[j2] - ax, gB.y[j2] - ay
				local len2 = ex * ex + ey * ey
				local t = 0
				if len2 > 0 then
					t = ((px - ax) * ex + (py - ay) * ey) / len2
					if t < 0 then
						t = 0
					elseif t > 1 then
						t = 1
					end
				end
				local qx, qy = ax + ex * t, ay + ey * t
				local dx, dy = qx - px, qy - py
				local d2 = dx * dx + dy * dy
				if d2 > 0 and d2 < best2 then
					local d = math_sqrt(d2)
					best2, bnx, bny = d2, dx / d, dy / d
				end
			end
		end
		if best2 == math_huge then
			return 0, 0, 1
		end
		return math_sqrt(best2), bnx, bny
	end

	local function gridToNonGrid(grid, other)
		local cell = cellGeomA
		local best = math_huge
		local bestNx, bestNy = 0, 1
		local cells = grid.gridCells
		local cols = grid.gridCols
		for row = 0, grid.gridRows - 1 do
			local base = row * cols
			for col = 0, cols - 1 do
				if cells[base + col + 1] then
					fillGridCellPolygon(grid, row, col, cell)
					local d, nx, ny
					if other.kind == K_CIRCLE then
						local cd, cnx, cny = circlePolygonDistance(other, cell)
						d, nx, ny = cd, -cnx, -cny
					elseif other.kind == K_POLYGON then
						d, nx, ny = convexDistance(cell, other)
						if d > 0 then
							d, nx, ny = exactConvexDistance(cell, other)
						end
					else
						d, nx, ny = convexDistance(cell, other)
					end
					if d < best then
						best, bestNx, bestNy = d, nx, ny
					end
				end
			end
		end
		return best, bestNx, bestNy
	end

	local function gridToGrid(gridA, gridB)
		local cellA, cellB = cellGeomA, cellGeomB
		local best = math_huge
		local bestNx, bestNy = 0, 1
		local cellsA, colsA = gridA.gridCells, gridA.gridCols
		local cellsB, colsB = gridB.gridCells, gridB.gridCols
		for rowA = 0, gridA.gridRows - 1 do
			local baseA = rowA * colsA
			for colA = 0, colsA - 1 do
				if cellsA[baseA + colA + 1] then
					fillGridCellPolygon(gridA, rowA, colA, cellA)
					for rowB = 0, gridB.gridRows - 1 do
						local baseB = rowB * colsB
						for colB = 0, colsB - 1 do
							if cellsB[baseB + colB + 1] then
								fillGridCellPolygon(gridB, rowB, colB, cellB)
								local d, nx, ny = convexDistance(cellA, cellB)
								if d > 0 then
									d, nx, ny = exactConvexDistance(cellA, cellB)
								end
								if d < best then
									best, bestNx, bestNy = d, nx, ny
								end
							end
						end
					end
				end
			end
		end
		return best, bestNx, bestNy
	end

	local function geometryDistance(gA, gB)
		if gA.kind == K_GRID and gB.kind == K_GRID then
			return gridToGrid(gA, gB)
		elseif gA.kind == K_GRID then
			return gridToNonGrid(gA, gB)
		elseif gB.kind == K_GRID then
			local d, nx, ny = gridToNonGrid(gB, gA)
			return d, -nx, -ny
		end
		return distanceNonGrid(gA, gB)
	end

	local function evaluateDistance(colliderDataA, mA, colliderDataB, mB, s)
		local ax, ay = mA.x0 + mA.dx * s, mA.y0 + mA.dy * s
		local bx, by = mB.x0 + mB.dx * s, mB.y0 + mB.dy * s
		fillGeometry(geomA, colliderDataA, ax, ay, mA.rot0 + mA.dr * s)
		fillGeometry(geomB, colliderDataB, bx, by, mB.rot0 + mB.dr * s)
		return geometryDistance(geomA, geomB)
	end

	local function supportPoint(geom, dirX, dirY)
		local kind = geom.kind
		if kind == K_CIRCLE then
			return geom.cx + geom.radius * dirX, geom.cy + geom.radius * dirY
		elseif kind == K_POINT then
			return geom.cx, geom.cy
		elseif kind == K_LINE then
			local d1 = geom.x[1] * dirX + geom.y[1] * dirY
			local d2 = geom.x[2] * dirX + geom.y[2] * dirY
			if d2 > d1 then
				return geom.x[2], geom.y[2]
			end
			return geom.x[1], geom.y[1]
		elseif kind == K_GRID then
			local best = -math_huge
			local bestX, bestY = geom.gridOriginX, geom.gridOriginY
			local cells = geom.gridCells
			local cols = geom.gridCols
			for row = 0, geom.gridRows - 1 do
				local base = row * cols
				for col = 0, cols - 1 do
					if cells[base + col + 1] then
						fillGridCellPolygon(geom, row, col, cellGeomA)
						local px, py = cellGeomA.x, cellGeomA.y
						for i = 1, 4 do
							local d = px[i] * dirX + py[i] * dirY
							if d > best then
								best = d
								bestX, bestY = px[i], py[i]
							end
						end
					end
				end
			end
			return bestX, bestY
		end
		local gx, gy = geom.x, geom.y
		local best = -math_huge
		local bestX, bestY = gx[1], gy[1]
		for i = 1, geom.count do
			local px, py = gx[i], gy[i]
			local d = px * dirX + py * dirY
			if d > best then
				best = d
				bestX, bestY = px, py
			end
		end
		return bestX, bestY
	end

	local function closingRate(mA, mB, s, nx, ny)
		local ax, ay = mA.x0 + mA.dx * s, mA.y0 + mA.dy * s
		local bx, by = mB.x0 + mB.dx * s, mB.y0 + mB.dy * s
		local pax, pay = supportPoint(geomA, nx, ny)
		local pbx, pby = supportPoint(geomB, -nx, -ny)
		local vax = mA.dx - mA.dr * (pay - ay)
		local vay = mA.dy + mA.dr * (pax - ax)
		local vbx = mB.dx - mB.dr * (pby - by)
		local vby = mB.dy + mB.dr * (pbx - bx)
		return (vax - vbx) * nx + (vay - vby) * ny
	end

	local function sweepPhase(colliderDataA, colliderDataB, skin)
		local shapeA = colliderDataA[COLLIDER_DATA_SHAPE]
		local shapeB = colliderDataB[COLLIDER_DATA_SHAPE]
		local shapeType = TLP2D.Shape.Type
		local zeroAreaA = shapeA == shapeType.Point or shapeA == shapeType.Line
		local zeroAreaB = shapeB == shapeType.Point or shapeB == shapeType.Line
		if zeroAreaA and zeroAreaB then
			return nil
		end
		local rmaxA = colliderRMax(colliderDataA)
		local rmaxB = colliderRMax(colliderDataB)
		local rate = math_sqrt(motionA.dx * motionA.dx + motionA.dy * motionA.dy)
			+ math_abs(motionA.dr) * rmaxA
			+ math_sqrt(motionB.dx * motionB.dx + motionB.dy * motionB.dy)
			+ math_abs(motionB.dr) * rmaxB
		if rate <= 1e-15 then
			return nil
		end
		local s = 0
		local dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, 0)
		if dist <= 0 then
			-- Already overlapping or resting in the slop band. Let the contact
			-- solver resolve it; only extreme approach motion is clamped by CCD.
			local closing = closingRate(motionA, motionB, 0, nx, ny)
			if closing > math_max(0.5, skin * 8) then
				return 0, nx, ny
			end
			return nil
		end

		local contact = dist <= HIT_TOL * 2
		local iter = 0
		while not contact and iter < MAX_ITER do
			iter = iter + 1
			local step = (dist - HIT_TOL) / rate
			if step <= 0 then
				contact = true
				break
			end
			if s + step >= 1 then
				if dist - rate * (1 - s) > HIT_TOL * 2 then
					return nil
				end
				s = 1
				dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, s)
				if dist <= HIT_TOL * 2 then
					contact = true
				end
				break
			end
			s = s + step
			dist, nx, ny = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, s)
			if dist <= HIT_TOL * 2 then
				contact = true
			end
		end
		if not contact then
			if dist <= HIT_TOL * 8 then
				contact = true
			else
				return nil
			end
		end
		if skin <= 0 then
			if s == 0 then
				if dist <= 0 then
					return nil
				end
				local closing = closingRate(motionA, motionB, s, nx, ny)
				if closing <= 1e-12 then
					return nil
				end
			end
			return s, nx, ny
		end
		if dist <= 0 then
			return s, nx, ny
		end
		local closing = closingRate(motionA, motionB, s, nx, ny)
		if closing <= 1e-12 then
			return nil
		end
		local curS, curDist = s, dist
		local curNx, curNy = nx, ny
		local attempts = 0
		while attempts < 6 do
			attempts = attempts + 1
			local extra = (curDist + skin) / closing
			if extra < 0 then
				extra = 0
			end
			local nextS = curS + extra
			if nextS > 1 then
				nextS = 1
			end
			local d2, n2x, n2y = evaluateDistance(colliderDataA, motionA, colliderDataB, motionB, nextS)
			if d2 <= -skin * 0.25 then
				return nextS
			end
			if nextS >= 1 then
				if d2 <= 0 then
					return nextS, n2x, n2y
				end
				return nil
			end
			curS, curDist = nextS, d2
			curNx, curNy = n2x, n2y
			closing = closingRate(motionA, motionB, curS, curNx, curNy)
			if closing <= 1e-12 then
				if curDist <= 0 then
					return curS, curNx, curNy
				end
				return nil
			end
		end
		if curDist <= 0 then
			return curS, curNx, curNy
		end
		return nil
	end

	local function setMotion(motion, bodyID, g0, g1, f)
		local t0 = g0 < f and g0 or f
		local t1 = g1 < f and g1 or f
		local x0 = startX[bodyID] + deltaX[bodyID] * t0
		local y0 = startY[bodyID] + deltaY[bodyID] * t0
		local rot0 = startRot[bodyID] + deltaRot[bodyID] * t0
		local x1 = startX[bodyID] + deltaX[bodyID] * t1
		local y1 = startY[bodyID] + deltaY[bodyID] * t1
		local rot1 = startRot[bodyID] + deltaRot[bodyID] * t1
		motion.x0, motion.y0, motion.rot0 = x0, y0, rot0
		motion.dx, motion.dy, motion.dr = x1 - x0, y1 - y0, rot1 - rot0
	end

	local function sweepBodies(colliderDataA, bodyIDA, colliderDataB, bodyIDB, skin)
		local fA, fB = fraction[bodyIDA], fraction[bodyIDB]
		local n = 2
		phaseTimes[1], phaseTimes[2] = 0, 1
		if fA > 0 and fA < 1 then
			n = n + 1
			phaseTimes[n] = fA
		end
		if fB > 0 and fB < 1 then
			n = n + 1
			phaseTimes[n] = fB
		end
		for i = 2, n do
			local value = phaseTimes[i]
			local j = i - 1
			while j >= 1 and phaseTimes[j] > value do
				phaseTimes[j + 1] = phaseTimes[j]
				j = j - 1
			end
			phaseTimes[j + 1] = value
		end
		local rmaxA = colliderRMax(colliderDataA)
		local rmaxB = colliderRMax(colliderDataB)
		for i = 1, n - 1 do
			local g0, g1 = phaseTimes[i], phaseTimes[i + 1]
			if g1 > g0 + 1e-12 then
				setMotion(motionA, bodyIDA, g0, g1, fA)
				setMotion(motionB, bodyIDB, g0, g1, fB)
				local maxArc = math_max(math_abs(motionA.dr) * rmaxA, math_abs(motionB.dr) * rmaxB)
				local subCount = 1
				if maxArc > MAX_ARC_STEP then
					subCount = math_ceil(maxArc / MAX_ARC_STEP)
					if subCount > 128 then
						subCount = 128
					end
				end
				for sub = 0, subCount - 1 do
					local subG0 = g0 + (g1 - g0) * sub / subCount
					local subG1 = g0 + (g1 - g0) * (sub + 1) / subCount
					setMotion(motionA, bodyIDA, subG0, subG1, fA)
					setMotion(motionB, bodyIDB, subG0, subG1, fB)
					local s, hnx, hny = sweepPhase(colliderDataA, colliderDataB, skin)
					if s then
						return subG0 + (subG1 - subG0) * s, hnx, hny
					end
				end
			end
		end
		return nil
	end

	local function clearScratch()
		for i = 1, #scratchMaps do
			local map = scratchMaps[i]
			for k in pairs(map) do
				map[k] = nil
			end
		end
		for i = 1, #phaseTimes do
			phaseTimes[i] = 0
		end
		scratchDirty = false
	end
	worldInternal.clearCCDScratch = clearScratch

	-- Index full-step swept intervals on the axis with the wider spread. The
	-- solver only shortens paths, so the index stays conservative on retries.
	-- Indices refer to scratchMovers positions to preserve original pair order.
	local order, lo, hi, prefix, matches = {}, {}, {}, {}, {}
	local useX, indexed
	local function earlier(i, j)
		if lo[i] == lo[j] then
			return i < j
		end
		return lo[i] < lo[j]
	end

	local function indexSweeps(count, ccdCount)
		indexed = count >= 16 and ccdCount >= 4
		if not indexed then
			return
		end
		local left, right, bottom, top = math_huge, -math_huge, math_huge, -math_huge
		for i = 1, count do
			local id = scratchMovers[i]
			left, right = math_min(left, startX[id]), math_max(right, startX[id])
			bottom, top = math_min(bottom, startY[id]), math_max(top, startY[id])
		end
		useX = right - left >= top - bottom
		local starts, deltas = useX and startX or startY, useX and deltaX or deltaY
		for i = #order, count + 1, -1 do
			order[i] = nil
		end
		for i = 1, count do
			local id = scratchMovers[i]
			local a, b = starts[id], starts[id] + deltas[id]
			order[i] = i
			lo[i] = math_min(a, b) - bodyRMax[id]
			hi[i] = math_max(a, b) + bodyRMax[id]
		end
		table_sort(order, earlier)
		local farthest = -math_huge
		for i = 1, count do
			farthest = math_max(farthest, hi[order[i]])
			prefix[i] = farthest
		end
	end

	local function collectSweeps(world, n, minX, minY, maxX, maxY, cid, stamp, count)
		local first, last = 1, n
		if indexed then
			local low, high = useX and minX or minY, useX and maxX or maxY
			local after = n + 1
			while first < after do
				local mid = math_floor((first + after) / 2)
				if prefix[mid] < low then
					first = mid + 1
				else
					after = mid
				end
			end
			local found = 0
			for i = first, n do
				local rank = order[i]
				if lo[rank] > high then
					break
				end
				if hi[rank] >= low then
					found = found + 1
					matches[found] = rank
				end
			end
			for i = #matches, found + 1, -1 do
				matches[i] = nil
			end
			if found > 1 then
				table_sort(matches)
			end
			last = found
		end
		for i = 1, last do
			local id = scratchMovers[indexed and matches[i] or i]
			local x, y, r = startX[id], startY[id], bodyRMax[id]
			local ex, ey = x + deltaX[id], y + deltaY[id]
			if
				minX <= math_max(x, ex) + r
				and math_min(x, ex) - r <= maxX
				and minY <= math_max(y, ey) + r
				and math_min(y, ey) - r <= maxY
			then
				local ids = world.bodyCaches[id].colliderIDs
				for k = 1, #ids do
					count = addCCDCandidate(ids[k], cid, stamp, count, world.collidersData, world.colliderCaches)
				end
			end
		end
		return count
	end

	local function step(worldData, deltaTime)
		if scratchDirty then
			clearScratch()
		end
		local bodiesData = worldData.bodiesData
		local bodyCaches = worldData.bodyCaches
		local collidersData = worldData.collidersData
		local colliderCaches = worldData.colliderCaches
		stampCounter = stampCounter + 1
		local stamp = stampCounter
		local moverCount = 0
		local movers = scratchMovers
		local dynamicBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
		for i = 1, #dynamicBodyIDs do
			local bodyID = dynamicBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyData[BODY_DATA_CCD] == true and bodyCache.awake == true then
				if
					(
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
						or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
						or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
					) and physicsInternal.bodyHasShapedCollider(bodyCache)
				then
					prepareBody(worldData, bodyID, deltaTime, stamp)
					moverStamp[bodyID] = stamp
					moverCount = moverCount + 1
					movers[moverCount] = bodyID
				end
			end
		end
		local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
		for i = 1, #kinematicBodyIDs do
			local bodyID = kinematicBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyData[BODY_DATA_CCD] == true then
				if
					(
						bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
						or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
						or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
					) and physicsInternal.bodyHasShapedCollider(bodyCache)
				then
					prepareBody(worldData, bodyID, deltaTime, stamp)
					moverStamp[bodyID] = stamp
					moverCount = moverCount + 1
					movers[moverCount] = bodyID
				end
			end
		end
		if moverCount == 0 then
			return
		end
		scratchDirty = true
		-- Include the swept bounds of other moving bodies. Querying only their
		-- final AABBs misses perpendicular crossings within the same step.
		local movingCount = moverCount
		for group = 1, 2 do
			local ids = group == 1 and dynamicBodyIDs or kinematicBodyIDs
			for i = 1, #ids do
				local id = ids[i]
				local data = bodiesData[id]
				if
					moverStamp[id] ~= stamp
					and (data[BODY_DATA_LINEAR_VELOCITY_X] ~= 0 or data[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0 or data[BODY_DATA_ANGULAR_VELOCITY] ~= 0)
					and physicsInternal.bodyHasShapedCollider(bodyCaches[id])
				then
					prepareBody(worldData, id, deltaTime, stamp)
					movingCount = movingCount + 1
					movers[movingCount] = id
				end
			end
		end
		indexSweeps(movingCount, moverCount)
		local skin = math_max(1e-4, worldData.penetrationSlop * 0.25)
		for _ = 1, 4 do
			local changed = false
			for mi = 1, moverCount do
				local bodyIDA = movers[mi]
				if fraction[bodyIDA] > 0 then
					local bodyDataA = bodiesData[bodyIDA]
					local bodyCacheA = bodyCaches[bodyIDA]
					local collidersA = bodyCacheA.colliderIDs
					for ca = 1, #collidersA do
						local colliderIDA = collidersA[ca]
						local colliderDataA = collidersData[colliderIDA]
						local colliderCacheA = colliderCaches[colliderIDA]
						if
							colliderDataA
							and colliderCacheA
							and physicsInternal.colliderIsAttachedShaped(colliderDataA, colliderCacheA)
						then
							local fA = fraction[bodyIDA]
							local aEndX = startX[bodyIDA] + deltaX[bodyIDA] * fA
							local aEndY = startY[bodyIDA] + deltaY[bodyIDA] * fA
							local rA = bodyRMax[bodyIDA]
							local aMinX = math_min(startX[bodyIDA], aEndX) - rA
							local aMinY = math_min(startY[bodyIDA], aEndY) - rA
							local aMaxX = math_max(startX[bodyIDA], aEndX) + rA
							local aMaxY = math_max(startY[bodyIDA], aEndY) + rA
							candidateStampCounter = candidateStampCounter + 1
							local cstamp = candidateStampCounter
							local candidateCount = 0
							local queryCount = physicsInternal.dynTreeQueryInto(
								worldData.broadphaseTree,
								aMinX,
								aMinY,
								aMaxX,
								aMaxY,
								worldData.queryStack,
								worldData.queryResults
							)
							for q = 1, queryCount do
								candidateCount = addCCDCandidate(
									worldData.queryResults[q].customData,
									colliderIDA,
									cstamp,
									candidateCount,
									collidersData,
									colliderCaches
								)
								worldData.queryResults[q] = nil
							end
							queryCount = physicsInternal.spatialHashMapQueryInto(
								worldData.spatialHashMap,
								aMinX,
								aMinY,
								aMaxX,
								aMaxY,
								worldData.spatialQueryScratch,
								worldData.queryResults
							)
							for q = 1, queryCount do
								candidateCount = addCCDCandidate(
									worldData.queryResults[q].customData,
									colliderIDA,
									cstamp,
									candidateCount,
									collidersData,
									colliderCaches
								)
								worldData.queryResults[q] = nil
							end
							candidateCount = collectSweeps(
								worldData,
								movingCount,
								aMinX,
								aMinY,
								aMaxX,
								aMaxY,
								colliderIDA,
								cstamp,
								candidateCount
							)
							for ci = 1, candidateCount do
								local colliderIDB = ccdCandidateList[ci]
								if colliderIDB ~= colliderIDA then
									local colliderDataB = collidersData[colliderIDB]
									local colliderCacheB = colliderCaches[colliderIDB]
									if
										colliderDataB
										and colliderCacheB
										and physicsInternal.colliderIsAttachedShaped(colliderDataB, colliderCacheB)
									then
										local bodyIDB = colliderDataB[COLLIDER_DATA_BODY]
										if
											bodyIDB ~= bodyIDA
											and physicsInternal.jointsAllowCollision(worldData, bodyIDA, bodyIDB)
										then
											local otherIsMover = moverStamp[bodyIDB] == stamp
											if (not otherIsMover) or bodyIDB > bodyIDA then
												if
													physicsInternal.pairAllowed(
														worldData,
														"collider",
														colliderIDA,
														colliderIDB,
														colliderDataA[COLLIDER_DATA_LAYER_MASK],
														colliderDataB[COLLIDER_DATA_LAYER_MASK]
													)
												then
													prepareBody(worldData, bodyIDB, deltaTime, stamp)
													local fB = fraction[bodyIDB]
													local bEndX = startX[bodyIDB] + deltaX[bodyIDB] * fB
													local bEndY = startY[bodyIDB] + deltaY[bodyIDB] * fB
													local rB = bodyRMax[bodyIDB]
													local bMinX = math_min(startX[bodyIDB], bEndX) - rB
													local bMinY = math_min(startY[bodyIDB], bEndY) - rB
													local bMaxX = math_max(startX[bodyIDB], bEndX) + rB
													local bMaxY = math_max(startY[bodyIDB], bEndY) + rB
													if
														aMinX <= bMaxX
														and bMinX <= aMaxX
														and aMinY <= bMaxY
														and bMinY <= aMaxY
													then
														local hasDynamic = bodyDataA[BODY_DATA_TYPE]
																== TLP2D_Body_Type_Dynamic
															or bodiesData[bodyIDB][BODY_DATA_TYPE]
																== TLP2D_Body_Type_Dynamic
														local hit, hnx, hny = sweepBodies(
															colliderDataA,
															bodyIDA,
															colliderDataB,
															bodyIDB,
															hasDynamic and skin or 0
														)
														if hit then
															if hit < fraction[bodyIDA] then
																fraction[bodyIDA] = hit
																hitNX[bodyIDA], hitNY[bodyIDA] = hnx or 0, hny or 0
																changed = true
															end
															if hit < fraction[bodyIDB] then
																fraction[bodyIDB] = hit
																hitNX[bodyIDB], hitNY[bodyIDB] =
																	-(hnx or 0), -(hny or 0)
																changed = true
															end
														end
													end
												end
											end
										end
									end
								end
							end
						end
					end
				end
			end
			if not changed then
				break
			end
		end
		for mi = 1, movingCount do
			local bodyID = movers[mi]
			local f = fraction[bodyID]
			if f < 1 then
				local bodyData = bodiesData[bodyID]
				local bodyCache = bodyCaches[bodyID]
				bodyData[BODY_DATA_POSITION_X] = startX[bodyID] + deltaX[bodyID] * f
				bodyData[BODY_DATA_POSITION_Y] = startY[bodyID] + deltaY[bodyID] * f
				bodyData[BODY_DATA_ROTATION] = startRot[bodyID] + deltaRot[bodyID] * f
				if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
					local nx, ny = hitNX[bodyID], hitNY[bodyID]
					if nx ~= 0 or ny ~= 0 then
						local vx, vy = bodyData[BODY_DATA_LINEAR_VELOCITY_X], bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
						local closing = vx * nx + vy * ny
						if closing > 0 then
							bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx - nx * closing
							bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy - ny * closing
						end
					end
				end
				physicsInternal.markBodyChildrenDirty(bodyCache)
			end
		end
	end

	physicsInternal.ccdStep = step
end)()
--#endregion

function worldInternal.physicsStep(worldData, deltaTime, consumeForces)
	worldData.stepIndex = worldData.stepIndex + 1
	worldData.lastStepDeltaTime = deltaTime
	local stepIndex = worldData.stepIndex
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local awakeBodyIDs = worldData.awakeDynamicBodyIDs or worldData.dynamicBodyIDs
	local kinematicBodyIDs = worldData.movingKinematicBodyIDs or worldData.kinematicBodyIDs
	local gravityX, gravityY = worldData.gravityX, worldData.gravityY
	local gravityDeltaX, gravityDeltaY = gravityX * deltaTime, gravityY * deltaTime
	for i = 1, #awakeBodyIDs do
		local bodyID = awakeBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if bodyCache.awake then
			bodyCache.broadphaseActive = false
			bodyCache.boundaryMinX = false
			bodyCache.boundaryMaxX = false
			bodyCache.boundaryMinY = false
			bodyCache.boundaryMaxY = false
			bodyCache.positionCorrectionMagnitude = 0
			bodyCache.sleepBlocked = false
			if bodyCache.forceX ~= 0 or bodyCache.forceY ~= 0 or bodyCache.torque ~= 0 then
				bodyCache.sleepBlocked = true
			end
			if gravityDeltaX ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + gravityDeltaX
			end
			if gravityDeltaY ~= 0 then
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + gravityDeltaY
			end
			physicsInternal.bodyApplyForces(bodyData, bodyCache, deltaTime)
			physicsInternal.bodyUpdate(bodyData, bodyCache, deltaTime)
		end
	end
	for i = 1, #kinematicBodyIDs do
		local bodyID = kinematicBodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		bodyCache.broadphaseActive = false
		bodyCache.boundaryMinX = false
		bodyCache.boundaryMaxX = false
		bodyCache.boundaryMinY = false
		bodyCache.boundaryMaxY = false
		physicsInternal.bodyUpdate(bodyData, bodyCache, deltaTime)
	end
	worldInternal.syncDirtyColliders(worldData)
	physicsInternal.ccdStep(worldData, deltaTime)
	local boundary = worldData.boundary
	local boundaryBodyIDs = worldData.boundaryBodyIDs
	if not boundaryBodyIDs then
		boundaryBodyIDs = {}
		worldData.boundaryBodyIDs = boundaryBodyIDs
	end
	local boundaryBodyCount = 0
	if boundary then
		local minX, minY, maxX, maxY = boundary[1], boundary[2], boundary[3], boundary[4]
		for i = 1, #awakeBodyIDs do
			local bodyID = awakeBodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyCache.awake and physicsInternal.bodyHasShapedCollider(bodyCache) then
				worldInternal.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
				if
					bodyCache.boundaryMinX
					or bodyCache.boundaryMaxX
					or bodyCache.boundaryMinY
					or bodyCache.boundaryMaxY
				then
					boundaryBodyCount = boundaryBodyCount + 1
					boundaryBodyIDs[boundaryBodyCount] = bodyID
				end
			end
		end
	end
	for i = #boundaryBodyIDs, boundaryBodyCount + 1, -1 do
		boundaryBodyIDs[i] = nil
	end
	worldInternal.syncDirtyColliders(worldData)
	worldInternal.broadphase(worldData, stepIndex)
	worldInternal.pruneContacts(worldData, stepIndex)
	worldInternal.updateIslandsAndWake(worldData)
	physicsInternal.prepareContacts(worldData)
	physicsInternal.warmStartContacts(worldData)
	physicsInternal.jointsPrepare(worldData)
	physicsInternal.jointsWarmStart(worldData)
	physicsInternal.solveVelocityIterations(worldData)
	physicsInternal.solvePositionIterations(worldData)
	worldInternal.updateSleep(worldData, deltaTime)
	-- Retire only forces already integrated. An event can queue a force for
	-- the next step even when this is the final substep of a tick.
	if consumeForces then
		worldInternal.clearPendingForces(worldData)
	end
	physicsInternal.eventStep(worldData)
end

function worldInternal.advance(worldData, deltaTime, consumeForces)
	worldInternal.assertCollidersHaveMaterials(worldData)
	local subSteps = worldData.subSteps
	local subDeltaTime = deltaTime / subSteps
	for i = 1, subSteps do
		worldInternal.physicsStep(worldData, subDeltaTime, consumeForces and i == subSteps)
	end
end

function worldInternal.validateDeltaTime(deltaTime)
	if type(deltaTime) ~= "number" then
		error("bad argument #2 'deltaTime': number expected got " .. type(deltaTime), 3)
	elseif not isNumber(deltaTime) then
		error("bad argument #2 'deltaTime': finite number expected", 3)
	end
end

--- Set a world-local, non-serialized collision filter. Return nil to use the
--- built-in mask rule. The discrete pass filters an overlapping AABB pair
--- at most once per substep. CCD and triggers run their own checks.
--- Do not mutate the world during a filter callback.
---@param worldID TLP2D.WorldID
---@param filter? fun(worldID:integer, kind:string, id:integer, colliderID:integer):boolean?
function TLP2D.World.setCollisionFilter(worldID, filter)
	local worldData = worldInternal.getDataOrError(worldID)
	if filter ~= nil and type(filter) ~= "function" then
		error("bad argument #2 'filter': function or nil expected", 2)
	end
	if worldData.collisionFilter == filter then
		return
	end
	worldData.collisionFilter = filter
	worldInternal.wakeAllDynamic(worldData)
end

--- Advance the simulation using the fixed-timestep accumulator. deltaTime
--- seconds are accumulated; up to maxSubSteps fixed steps are executed and
--- whole-step backlog beyond the cap is dropped while keeping the fractional
--- remainder. When fixed stepping is disabled with World.setFixedStep(id, nil)
--- tick advances directly by deltaTime through subSteps and returns 1.
--- Non-positive deltaTime does not advance and returns 0.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
---@param beforeStep? fun(worldID:integer, dt:number) Called once before each actual fixed step. Forces are consumed per step when supplied.
---@return integer stepsFixed Number of fixed steps executed.
function TLP2D.World.tick(worldID, deltaTime, beforeStep)
	if beforeStep ~= nil and type(beforeStep) ~= "function" then
		error("bad argument #3 'beforeStep': function or nil expected", 2)
	end
	worldInternal.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return 0
	end
	local worldData = worldInternal.getDataOrError(worldID)
	local fixedStep = worldData.fixedStep
	if not fixedStep then
		if beforeStep then
			beforeStep(worldID, deltaTime)
		end
		worldInternal.advance(worldData, deltaTime, true)
		return 1
	end
	local accumulator = worldData.accumulator + deltaTime
	local maxSubSteps = worldData.maxSubSteps
	local steps = 0
	while accumulator >= fixedStep and steps < maxSubSteps do
		accumulator = accumulator - fixedStep
		steps = steps + 1
		if beforeStep then
			beforeStep(worldID, fixedStep)
		end
		local consume = beforeStep ~= nil or accumulator < fixedStep or steps == maxSubSteps
		worldInternal.advance(worldData, fixedStep, consume)
	end
	if accumulator >= fixedStep then
		accumulator = accumulator - math_floor(accumulator / fixedStep) * fixedStep
		if accumulator >= fixedStep then
			accumulator = 0
		end
	end
	worldData.accumulator = accumulator
	return steps
end

--- Advance directly by deltaTime seconds, split into subSteps equal physics
--- steps. Bypasses the fixed-step accumulator; non-positive deltaTime does
--- nothing.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
function TLP2D.World.step(worldID, deltaTime)
	worldInternal.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return
	end
	local worldData = worldInternal.getDataOrError(worldID)
	worldInternal.advance(worldData, deltaTime, true)
end

--- Get the number of active cached contacts, including sleeping contacts.
---@param worldID TLP2D.WorldID World ID.
---@return integer count Active contact count.
function TLP2D.World.getContactCount(worldID)
	return #worldInternal.getDataOrError(worldID).contacts
end

--- Return fresh detached debug snapshots of all active contacts, including
--- body/collider IDs, canonical normal, depth, point count and per-point
--- position, depth, feature ID and accumulated normal/tangent impulses.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.ContactSnapshot[] contacts Active contact snapshots.
function TLP2D.World.getContacts(worldID)
	local contacts = worldInternal.getDataOrError(worldID).contacts
	local result = {}
	for i = 1, #contacts do
		local contact = contacts[i]
		local pointSnapshots = {}
		for p = 1, contact.pointCount do
			local point = contact.points[p]
			pointSnapshots[p] = {
				x = point.x,
				y = point.y,
				depth = point.depth,
				featureID = point.featureID,
				gridCellA = point.gridCellA or 0,
				gridCellB = point.gridCellB or 0,
				gridLocal = point.gridLocal or 0,
				normalImpulse = point.normalImpulse,
				tangentImpulse = point.tangentImpulse,
			}
		end
		result[i] = {
			colliderID1 = contact.colliderID1,
			colliderID2 = contact.colliderID2,
			bodyID1 = contact.bodyID1,
			bodyID2 = contact.bodyID2,
			normalX = contact.normalX,
			normalY = contact.normalY,
			depth = contact.depth,
			pointCount = contact.pointCount,
			solve = contact.solve == true,
			points = pointSnapshots,
		}
	end
	return result
end

--- Copy active cached contact snapshots into a reusable table to avoid
--- allocating fresh snapshot tables on every call. Entries and point tables
--- already present in `out` are reused in place and stale trailing entries
--- are removed; the returned table has the same layout as getContacts().
---@param worldID TLP2D.WorldID World ID.
---@param out TLP2D.ContactSnapshot[] Destination table.
---@return TLP2D.ContactSnapshot[] out The same destination table.
function TLP2D.World.getContactsInto(worldID, out)
	if type(out) ~= "table" then
		error("bad argument #2 'out': table expected", 2)
	end
	local contacts = worldInternal.getDataOrError(worldID).contacts
	local oldLength = #out
	for i = 1, #contacts do
		local contact = contacts[i]
		local snapshot = out[i]
		if type(snapshot) ~= "table" then
			snapshot = {
				colliderID1 = 0,
				colliderID2 = 0,
				bodyID1 = 0,
				bodyID2 = 0,
				normalX = 0,
				normalY = 0,
				depth = 0,
				pointCount = 0,
				solve = false,
				points = {},
			}
			out[i] = snapshot
		end
		local pointSnapshots = snapshot.points
		if type(pointSnapshots) ~= "table" then
			pointSnapshots = {}
			snapshot.points = pointSnapshots
		end
		for p = 1, contact.pointCount do
			local point = contact.points[p]
			local pointSnapshot = pointSnapshots[p]
			if type(pointSnapshot) ~= "table" then
				pointSnapshot = {
					x = 0,
					y = 0,
					depth = 0,
					featureID = 0,
					gridCellA = 0,
					gridCellB = 0,
					gridLocal = 0,
					normalImpulse = 0,
					tangentImpulse = 0,
				}
				pointSnapshots[p] = pointSnapshot
			end
			pointSnapshot.x = point.x
			pointSnapshot.y = point.y
			pointSnapshot.depth = point.depth
			pointSnapshot.featureID = point.featureID
			pointSnapshot.gridCellA = point.gridCellA or 0
			pointSnapshot.gridCellB = point.gridCellB or 0
			pointSnapshot.gridLocal = point.gridLocal or 0
			pointSnapshot.normalImpulse = point.normalImpulse
			pointSnapshot.tangentImpulse = point.tangentImpulse
		end
		for p = contact.pointCount + 1, #pointSnapshots do
			pointSnapshots[p] = nil
		end
		snapshot.colliderID1 = contact.colliderID1
		snapshot.colliderID2 = contact.colliderID2
		snapshot.bodyID1 = contact.bodyID1
		snapshot.bodyID2 = contact.bodyID2
		snapshot.normalX = contact.normalX
		snapshot.normalY = contact.normalY
		snapshot.depth = contact.depth
		snapshot.pointCount = contact.pointCount
		snapshot.solve = contact.solve == true
	end
	for i = #contacts + 1, oldLength do
		out[i] = nil
	end
	return out
end

--#region World Serialization

function worldInternal.restoreFail(message)
	error("cannot deserialize world: " .. message, 0)
end

function worldInternal.restoreFinite(value, label)
	if not isNumber(value) then
		worldInternal.restoreFail(label .. " must be a finite number")
	end
	return value
end

function worldInternal.restoreInteger(value, label, minimum)
	if not isInteger(value) or value < minimum then
		worldInternal.restoreFail(label .. " must be an integer >= " .. tostring(minimum))
	end
	return value
end

function worldInternal.restoreBoolean(value, label)
	if type(value) ~= "boolean" then
		worldInternal.restoreFail(label .. " must be a boolean")
	end
	return value
end

function worldInternal.restoreWorld(worldData, envelope, flags)
	if worldInternal.clearCCDScratch then
		worldInternal.clearCCDScratch()
	end
	local function fail(message)
		worldInternal.restoreFail(message)
	end
	local hasFlag = physicsInternal.serializerHasFlag
	local ws = envelope.world
	local iterations, positionIterations, positionCorrection, penetrationSlop, restitutionThreshold
	local subSteps, fixedStep, maxSubSteps, accumulator, gravityX, gravityY, sleepingEnabled, sleepingStayEvents
	local sleepLinearThreshold, sleepAngularThreshold, sleepTimeThreshold, restoredBoundary, gridSize, maximumCells, broadphase
	if hasFlag(flags, 1) then
		iterations = worldInternal.restoreInteger(ws.velocityIterations, "world.velocityIterations", 1)
		positionIterations = worldInternal.restoreInteger(ws.positionIterations, "world.positionIterations", 1)
		positionCorrection = worldInternal.restoreFinite(ws.positionCorrection, "world.positionCorrection")
		if positionCorrection < 0 or positionCorrection > 1 then
			fail("world.positionCorrection must be between 0 and 1")
		end
		penetrationSlop = worldInternal.restoreFinite(ws.penetrationSlop, "world.penetrationSlop")
		if penetrationSlop < 0 then
			fail("world.penetrationSlop must be non-negative")
		end
		restitutionThreshold = worldInternal.restoreFinite(ws.restitutionThreshold, "world.restitutionThreshold")
		if restitutionThreshold < 0 then
			fail("world.restitutionThreshold must be non-negative")
		end
		subSteps = worldInternal.restoreInteger(ws.subSteps, "world.subSteps", 1)
		local fixedValue = ws.fixedStep
		if fixedValue == false or fixedValue == nil then
			fixedStep = nil
		else
			fixedStep = worldInternal.restoreFinite(fixedValue, "world.fixedStep")
			if fixedStep <= 0 then
				fail("world.fixedStep must be greater than 0 or false")
			end
		end
		maxSubSteps = worldInternal.restoreInteger(ws.maxSubSteps, "world.maxSubSteps", 1)
		accumulator = worldInternal.restoreFinite(ws.accumulator, "world.accumulator")
		if accumulator < 0 then
			fail("world.accumulator must be non-negative")
		end
		gravityX = worldInternal.restoreFinite(ws.gravityX, "world.gravityX")
		gravityY = worldInternal.restoreFinite(ws.gravityY, "world.gravityY")
		sleepingEnabled = worldInternal.restoreBoolean(ws.sleepingEnabled, "world.sleepingEnabled")
		if ws.sleepingStayEvents == nil then
			sleepingStayEvents = false
		else
			sleepingStayEvents = worldInternal.restoreBoolean(ws.sleepingStayEvents, "world.sleepingStayEvents")
		end
		sleepLinearThreshold = worldInternal.restoreFinite(ws.sleepLinearThreshold, "world.sleepLinearThreshold")
		sleepAngularThreshold = worldInternal.restoreFinite(ws.sleepAngularThreshold, "world.sleepAngularThreshold")
		sleepTimeThreshold = worldInternal.restoreFinite(ws.sleepTimeThreshold, "world.sleepTimeThreshold")
		if sleepLinearThreshold < 0 or sleepAngularThreshold < 0 or sleepTimeThreshold < 0 then
			fail("world sleep thresholds must be non-negative")
		end
		local boundaryValue = ws.boundary
		if boundaryValue ~= nil and boundaryValue ~= false then
			if type(boundaryValue) ~= "table" then
				fail("world.boundary must be an array of 4 numbers or absent")
			end
			local boundaryCount = 0
			for key in pairs(boundaryValue) do
				if not isInteger(key) or key < 1 or key > 4 then
					fail("world.boundary must be an array of 4 numbers")
				end
				boundaryCount = boundaryCount + 1
			end
			if boundaryCount ~= 4 then
				fail("world.boundary must contain exactly 4 numbers")
			end
			local minX = worldInternal.restoreFinite(boundaryValue[1], "world.boundary[1]")
			local minY = worldInternal.restoreFinite(boundaryValue[2], "world.boundary[2]")
			local maxX = worldInternal.restoreFinite(boundaryValue[3], "world.boundary[3]")
			local maxY = worldInternal.restoreFinite(boundaryValue[4], "world.boundary[4]")
			if minX >= maxX or minY >= maxY then
				fail("world.boundary requires minX < maxX and minY < maxY")
			end
			restoredBoundary = { minX, minY, maxX, maxY }
		end
		gridSize = worldInternal.restoreFinite(ws.gridSize, "world.gridSize")
		if gridSize <= 0 then
			fail("world.gridSize must be greater than 0")
		end
		maximumCells = worldInternal.restoreInteger(ws.maximumCells, "world.maximumCells", 1)
		broadphase = ws.broadphase
		if broadphase ~= "hybrid" and broadphase ~= "hash" and broadphase ~= "tree" then
			fail("world.broadphase must be 'hybrid', 'hash' or 'tree'")
		end
	else
		iterations = worldData.iterations
		positionIterations = worldData.positionIterations
		positionCorrection = worldData.positionCorrection
		penetrationSlop = worldData.penetrationSlop
		restitutionThreshold = worldData.restitutionThreshold
		subSteps = worldData.subSteps
		fixedStep = worldData.fixedStep
		maxSubSteps = worldData.maxSubSteps
		accumulator = worldData.accumulator
		gravityX = worldData.gravityX
		gravityY = worldData.gravityY
		sleepingEnabled = worldData.sleepingEnabled
		sleepingStayEvents = worldData.sleepingStayEvents == true
		sleepLinearThreshold = worldData.sleepLinearThreshold
		sleepAngularThreshold = worldData.sleepAngularThreshold
		sleepTimeThreshold = worldData.sleepTimeThreshold
		local targetBoundary = worldData.boundary
		if targetBoundary then
			restoredBoundary = { targetBoundary[1], targetBoundary[2], targetBoundary[3], targetBoundary[4] }
		end
		gridSize = worldData.spatialHashMap:getGridSize()
		maximumCells = worldData.spatialHashMap:getMaximumCells()
		broadphase = worldData.broadphase
	end
	local newBodiesData, newBodyCaches, newBodyIDs = {}, {}, {}
	local newSerialBodiesSet, newSerialBodyIDs = {}, {}
	local maxBodyID = 0
	if hasFlag(flags, 2) then
		local bodyRecords = envelope.bodies
		for index = 1, #bodyRecords do
			local record = bodyRecords[index]
			if type(record) ~= "table" then
				fail("body record #" .. index .. " must be a table")
			end
			local bodyID = record.id
			if not isInteger(bodyID) or bodyID < 1 then
				fail("body record #" .. index .. " has an invalid id")
			end
			local context = "body " .. tostring(bodyID)
			if newBodiesData[bodyID] then
				fail(context .. " is duplicated")
			end
			local bodyType = record.bodyType
			if
				bodyType ~= TLP2D_Body_Type_Static
				and bodyType ~= TLP2D_Body_Type_Kinematic
				and bodyType ~= TLP2D_Body_Type_Dynamic
			then
				fail(context .. " has an invalid bodyType")
			end
			local x = worldInternal.restoreFinite(record.x, context .. ".x")
			local y = worldInternal.restoreFinite(record.y, context .. ".y")
			local vx = worldInternal.restoreFinite(record.vx, context .. ".vx")
			local vy = worldInternal.restoreFinite(record.vy, context .. ".vy")
			local rotation = worldInternal.restoreFinite(record.rotation, context .. ".rotation")
			local angularVelocity = worldInternal.restoreFinite(record.angularVelocity, context .. ".angularVelocity")
			local ccd = worldInternal.restoreBoolean(record.ccd, context .. ".ccd")
			local awake = worldInternal.restoreBoolean(record.awake, context .. ".awake")
			local sleepTime = worldInternal.restoreFinite(record.sleepTime, context .. ".sleepTime")
			if sleepTime < 0 then
				fail(context .. ".sleepTime must be non-negative")
			end
			local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
			bodyData[BODY_DATA_POSITION_X] = x
			bodyData[BODY_DATA_POSITION_Y] = y
			bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx
			bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy
			bodyData[BODY_DATA_ROTATION] = rotation
			bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
			bodyData[BODY_DATA_CCD] = ccd
			if bodyType == TLP2D_Body_Type_Dynamic then
				bodyCache.awake = awake
				bodyCache.sleepTime = sleepTime
			else
				bodyCache.awake = true
				bodyCache.sleepTime = 0
			end
			newBodiesData[bodyID] = bodyData
			newBodyCaches[bodyID] = bodyCache
			newBodyIDs[#newBodyIDs + 1] = bodyID
			newSerialBodiesSet[bodyID] = true
			newSerialBodyIDs[#newSerialBodyIDs + 1] = bodyID
			if bodyID > maxBodyID then
				maxBodyID = bodyID
			end
		end
		if envelope.latestBodyID < maxBodyID then
			fail("latestBodyID is smaller than body id " .. tostring(maxBodyID))
		end
	else
		local oldIDs = worldData.bodyIDs
		local oldData = worldData.bodiesData
		local oldCaches = worldData.bodyCaches
		local oldSerial = worldData.serializableBodiesSet or {}
		for i = 1, #oldIDs do
			local bodyID = oldIDs[i]
			local sourceData = oldData[bodyID]
			local sourceCache = oldCaches[bodyID]
			local bodyType = sourceData[BODY_DATA_TYPE]
			local bodyData, bodyCache = physicsInternal.createBody(bodyID, bodyType, worldData)
			for f = 1, 9 do
				bodyData[f] = sourceData[f]
			end
			if bodyType == TLP2D_Body_Type_Dynamic then
				bodyCache.awake = sourceCache and sourceCache.awake == true or false
				bodyCache.sleepTime = sourceCache and sourceCache.sleepTime or 0
			else
				bodyCache.awake = true
				bodyCache.sleepTime = 0
			end
			newBodiesData[bodyID] = bodyData
			newBodyCaches[bodyID] = bodyCache
			newBodyIDs[#newBodyIDs + 1] = bodyID
			if oldSerial[bodyID] then
				newSerialBodiesSet[bodyID] = true
				newSerialBodyIDs[#newSerialBodyIDs + 1] = bodyID
			end
			if bodyID > maxBodyID then
				maxBodyID = bodyID
			end
		end
	end
	local tempWorld = { bodiesData = newBodiesData, bodyCaches = newBodyCaches }
	for i = 1, #newBodyIDs do
		newBodyCaches[newBodyIDs[i]].worldData = tempWorld
	end
	local newHashMap = TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	local newTree = TLP2D.DynAABBTree.new()
	local newCollidersData, newColliderCaches, newColliderIDs = {}, {}, {}
	local newSerialCollidersSet, newSerialColliderIDs = {}, {}
	local maxColliderID = 0
	if hasFlag(flags, 4) then
		local colliderRecords = envelope.colliders
		for index = 1, #colliderRecords do
			local record = colliderRecords[index]
			if type(record) ~= "table" then
				fail("collider record #" .. index .. " must be a table")
			end
			local colliderID = record.id
			if not isInteger(colliderID) or colliderID < 1 then
				fail("collider record #" .. index .. " has an invalid id")
			end
			local context = "collider " .. tostring(colliderID)
			if newCollidersData[colliderID] then
				fail(context .. " is duplicated")
			end
			local bodyID = record.bodyID
			if not isInteger(bodyID) or bodyID < 0 then
				fail(context .. ".bodyID must be a non-negative integer")
			end
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(context .. " references unknown body " .. tostring(bodyID))
			end
			local localX = worldInternal.restoreFinite(record.localX, context .. ".localX")
			local localY = worldInternal.restoreFinite(record.localY, context .. ".localY")
			local localRotation = worldInternal.restoreFinite(record.localRotation, context .. ".localRotation")
			local okShape, normalizedShape, normalizedShapeData =
				pcall(worldInternal.parseShape, record.shape, record.shapeData, 4, 5, "shapeData")
			if not okShape then
				fail(context .. ": " .. tostring(normalizedShape))
			end
			local materialRecord = record.material
			local materialID = 0
			if materialRecord ~= 0 then
				if type(materialRecord) ~= "string" or materialRecord == "" then
					fail(context .. " has an invalid material reference")
				end
				local materialData = materials[materialRecord]
				if not materialData then
					fail(context .. " references unknown material '" .. materialRecord .. "'")
				end
				materialID = materialData.id
			elseif normalizedShape ~= TLP2D_Shape_Type_None then
				fail(context .. " has a shape but no material")
			end
			local rawMask = record.layerMask
			if rawMask == nil then
				rawMask = 4294967295
			end
			local okMask, normalizedMask = pcall(physicsInternal.layerNormalizeMask, rawMask, 1, "layerMask", 1)
			if not okMask then
				fail(context .. ": " .. tostring(normalizedMask))
			end
			local serializable = record.serializable
			if serializable == nil then
				serializable = true
			end
			if type(serializable) ~= "boolean" then
				fail(context .. ".serializable must be a boolean")
			end
			local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
			colliderData[COLLIDER_DATA_BODY] = bodyID
			colliderData[COLLIDER_DATA_LOCAL_X] = localX
			colliderData[COLLIDER_DATA_LOCAL_Y] = localY
			colliderData[COLLIDER_DATA_LOCAL_ROTATION] = localRotation
			colliderData[COLLIDER_DATA_SHAPE] = normalizedShape
			colliderData[COLLIDER_DATA_SHAPE_DATA] = normalizedShapeData
			colliderData[COLLIDER_DATA_LAYER_MASK] = normalizedMask
			colliderData[COLLIDER_DATA_SERIALIZABLE] = serializable
			colliderCache.worldData = tempWorld
			colliderCache.needUpdateTransform = true
			colliderCache.spatialHashDirty = true
			colliderCache.broadphasePlacement = 0
			colliderCache.spatialHashMapElementID = newHashMap:addElement(colliderID)
			colliderCache.treeElementID = newTree:addElement(colliderID)
			newCollidersData[colliderID] = colliderData
			newColliderCaches[colliderID] = colliderCache
			newColliderIDs[#newColliderIDs + 1] = colliderID
			if colliderID > maxColliderID then
				maxColliderID = colliderID
			end
		end
		if envelope.latestColliderID < maxColliderID then
			fail("latestColliderID is smaller than collider id " .. tostring(maxColliderID))
		end
	else
		local oldIDs = worldData.colliderIDs
		local oldData = worldData.collidersData
		for i = 1, #oldIDs do
			local colliderID = oldIDs[i]
			local sourceData = oldData[colliderID]
			local bodyID = sourceData[COLLIDER_DATA_BODY]
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(
					"collider "
						.. tostring(colliderID)
						.. " references body "
						.. tostring(bodyID)
						.. " that is not present after restoring bodies"
				)
			end
			local shape = sourceData[COLLIDER_DATA_SHAPE]
			local shapeData = physicsInternal.cloneShapeData(shape, sourceData[COLLIDER_DATA_SHAPE_DATA])
			local materialID = sourceData[COLLIDER_DATA_MATERIAL]
			local colliderData, colliderCache = physicsInternal.createCollider(colliderID, materialID, worldData)
			colliderData[COLLIDER_DATA_BODY] = bodyID
			colliderData[COLLIDER_DATA_LOCAL_X] = sourceData[COLLIDER_DATA_LOCAL_X]
			colliderData[COLLIDER_DATA_LOCAL_Y] = sourceData[COLLIDER_DATA_LOCAL_Y]
			colliderData[COLLIDER_DATA_LOCAL_ROTATION] = sourceData[COLLIDER_DATA_LOCAL_ROTATION]
			colliderData[COLLIDER_DATA_SHAPE] = shape
			colliderData[COLLIDER_DATA_SHAPE_DATA] = shapeData
			colliderData[COLLIDER_DATA_LAYER_MASK] =
				physicsInternal.layerCloneMask(sourceData[COLLIDER_DATA_LAYER_MASK])
			colliderData[COLLIDER_DATA_SERIALIZABLE] = sourceData[COLLIDER_DATA_SERIALIZABLE] == true
			colliderCache.worldData = tempWorld
			colliderCache.needUpdateTransform = true
			colliderCache.spatialHashDirty = true
			colliderCache.broadphasePlacement = 0
			colliderCache.spatialHashMapElementID = newHashMap:addElement(colliderID)
			colliderCache.treeElementID = newTree:addElement(colliderID)
			newCollidersData[colliderID] = colliderData
			newColliderCaches[colliderID] = colliderCache
			newColliderIDs[#newColliderIDs + 1] = colliderID
			if colliderID > maxColliderID then
				maxColliderID = colliderID
			end
		end
	end
	tempWorld.collidersData = newCollidersData
	tempWorld.colliderCaches = newColliderCaches
	tempWorld.triggersData = {}
	tempWorld.triggerCaches = {}
	local newTriggersData, newTriggerCaches, newTriggerIDs = {}, {}, {}
	local newSerialTriggersSet, newSerialTriggerIDs = {}, {}
	local maxTriggerID = 0
	if hasFlag(flags, 8) then
		local triggerRecords = envelope.triggers
		for index = 1, #triggerRecords do
			local record = triggerRecords[index]
			if type(record) ~= "table" then
				fail("trigger record #" .. index .. " must be a table")
			end
			local triggerID = record.id
			if not isInteger(triggerID) or triggerID < 1 then
				fail("trigger record #" .. index .. " has an invalid id")
			end
			local context = "trigger " .. tostring(triggerID)
			if newTriggersData[triggerID] then
				fail(context .. " is duplicated")
			end
			local bodyID = record.bodyID
			if not isInteger(bodyID) or bodyID < 0 then
				fail(context .. ".bodyID must be a non-negative integer")
			end
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(context .. " references unknown body " .. tostring(bodyID))
			end
			local localX = worldInternal.restoreFinite(record.localX, context .. ".localX")
			local localY = worldInternal.restoreFinite(record.localY, context .. ".localY")
			local localRotation = worldInternal.restoreFinite(record.localRotation, context .. ".localRotation")
			local okShape, normalizedShape, normalizedShapeData =
				pcall(worldInternal.parseShape, record.shape, record.shapeData, 4, 5, "shapeData")
			if not okShape then
				fail(context .. ": " .. tostring(normalizedShape))
			end
			local rawMask = record.layerMask
			if rawMask == nil then
				rawMask = 4294967295
			end
			local okMask, normalizedMask = pcall(physicsInternal.layerNormalizeMask, rawMask, 1, "layerMask", 1)
			if not okMask then
				fail(context .. ": " .. tostring(normalizedMask))
			end
			local serializable = record.serializable
			if serializable == nil then
				serializable = true
			end
			if type(serializable) ~= "boolean" then
				fail(context .. ".serializable must be a boolean")
			end
			local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
			triggerData[TRIGGER_DATA_BODY] = bodyID
			triggerData[TRIGGER_DATA_LOCAL_X] = localX
			triggerData[TRIGGER_DATA_LOCAL_Y] = localY
			triggerData[TRIGGER_DATA_LOCAL_ROTATION] = localRotation
			triggerData[TRIGGER_DATA_SHAPE] = normalizedShape
			triggerData[TRIGGER_DATA_SHAPE_DATA] = normalizedShapeData
			triggerData[TRIGGER_DATA_LAYER_MASK] = normalizedMask
			triggerData[TRIGGER_DATA_SERIALIZABLE] = serializable
			triggerCache.worldData = tempWorld
			triggerCache.needUpdateTransform = true
			newTriggersData[triggerID] = triggerData
			newTriggerCaches[triggerID] = triggerCache
			newTriggerIDs[#newTriggerIDs + 1] = triggerID
			if triggerID > maxTriggerID then
				maxTriggerID = triggerID
			end
		end
		if envelope.latestTriggerID < maxTriggerID then
			fail("latestTriggerID is smaller than trigger id " .. tostring(maxTriggerID))
		end
	else
		local oldIDs = worldData.triggerIDs
		local oldData = worldData.triggersData
		for i = 1, #oldIDs do
			local triggerID = oldIDs[i]
			local sourceData = oldData[triggerID]
			local bodyID = sourceData[TRIGGER_DATA_BODY]
			if bodyID ~= 0 and not newBodiesData[bodyID] then
				fail(
					"trigger "
						.. tostring(triggerID)
						.. " references body "
						.. tostring(bodyID)
						.. " that is not present after restoring bodies"
				)
			end
			local shape = sourceData[TRIGGER_DATA_SHAPE]
			local shapeData = physicsInternal.cloneShapeData(shape, sourceData[TRIGGER_DATA_SHAPE_DATA])
			local triggerData, triggerCache = physicsInternal.createTrigger(triggerID, worldData)
			triggerData[TRIGGER_DATA_BODY] = bodyID
			triggerData[TRIGGER_DATA_LOCAL_X] = sourceData[TRIGGER_DATA_LOCAL_X]
			triggerData[TRIGGER_DATA_LOCAL_Y] = sourceData[TRIGGER_DATA_LOCAL_Y]
			triggerData[TRIGGER_DATA_LOCAL_ROTATION] = sourceData[TRIGGER_DATA_LOCAL_ROTATION]
			triggerData[TRIGGER_DATA_SHAPE] = shape
			triggerData[TRIGGER_DATA_SHAPE_DATA] = shapeData
			triggerData[TRIGGER_DATA_LAYER_MASK] = physicsInternal.layerCloneMask(sourceData[TRIGGER_DATA_LAYER_MASK])
			triggerData[TRIGGER_DATA_SERIALIZABLE] = sourceData[TRIGGER_DATA_SERIALIZABLE] == true
			triggerCache.worldData = tempWorld
			triggerCache.needUpdateTransform = true
			newTriggersData[triggerID] = triggerData
			newTriggerCaches[triggerID] = triggerCache
			newTriggerIDs[#newTriggerIDs + 1] = triggerID
			if triggerID > maxTriggerID then
				maxTriggerID = triggerID
			end
		end
	end
	tempWorld.triggersData = newTriggersData
	tempWorld.triggerCaches = newTriggerCaches
	local newJointsData, newJointIDs = {}, {}
	local maxJointID = 0
	tempWorld.jointsData = newJointsData
	tempWorld.jointIDs = newJointIDs
	if hasFlag(flags, 16) then
		local jointRecords = envelope.joints
		if type(jointRecords) ~= "table" then
			fail("joints must be an array")
		end
		for index = 1, #jointRecords do
			local record = jointRecords[index]
			local rawID = type(record) == "table" and record.id or nil
			local context = "joint " .. tostring(rawID or index)
			local ok, params = pcall(jointInternal.validateSerializedParams, tempWorld, record, context)
			if not ok then
				fail(tostring(params))
			end
			local jointID = params.id
			if newJointsData[jointID] then
				fail(context .. " is duplicated")
			end
			jointInternal.install(tempWorld, jointID, params)
			if jointID > maxJointID then
				maxJointID = jointID
			end
		end
		if envelope.latestJointID < maxJointID then
			fail("latestJointID is smaller than joint id " .. tostring(maxJointID))
		end
	else
		local oldIDs = worldData.jointIDs or {}
		local oldData = worldData.jointsData or {}
		for i = 1, #oldIDs do
			local jointID = oldIDs[i]
			local sourceJoint = oldData[jointID]
			if sourceJoint then
				local context = "joint " .. tostring(jointID)
				local okExport, record = pcall(jointInternal.exportRecord, sourceJoint, context)
				if not okExport then
					fail(tostring(record))
				end
				local ok, params = pcall(jointInternal.validateSerializedParams, tempWorld, record, context)
				if not ok then
					fail(tostring(params))
				end
				jointInternal.install(tempWorld, jointID, params)
				if jointID > maxJointID then
					maxJointID = jointID
				end
			end
		end
	end
	table_sort(newBodyIDs)
	table_sort(newColliderIDs)
	table_sort(newTriggerIDs)
	for i = 1, #newColliderIDs do
		local colliderID = newColliderIDs[i]
		local colliderData = newCollidersData[colliderID]
		local colliderCache = newColliderCaches[colliderID]
		if colliderData[COLLIDER_DATA_SERIALIZABLE] == true then
			newSerialCollidersSet[colliderID] = true
			newSerialColliderIDs[#newSerialColliderIDs + 1] = colliderID
		end
		local bodyID = colliderData[COLLIDER_DATA_BODY]
		if bodyID ~= 0 then
			local attached = newBodyCaches[bodyID].colliderIDs
			attached[#attached + 1] = colliderID
		end
		if physicsInternal.colliderIsAttachedShaped(colliderData, colliderCache) then
			local aabb = physicsInternal.colliderEnsureTransform(colliderData, colliderCache)
			local bodyData = newBodiesData[bodyID]
			local kind = 2
			if broadphase == "hash" then
				kind = 1
			elseif broadphase == "tree" then
				kind = 2
			elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static then
				kind = 1
			end
			if kind == 1 then
				newHashMap:updateElement(colliderCache.spatialHashMapElementID, aabb[1], aabb[2], aabb[3], aabb[4])
			else
				newTree:updateElement(colliderCache.treeElementID, aabb[1], aabb[2], aabb[3], aabb[4])
			end
			colliderCache.broadphasePlacement = kind
		end
		colliderCache.spatialHashDirty = false
		colliderCache.needUpdateTransform = false
	end
	for i = 1, #newTriggerIDs do
		local triggerID = newTriggerIDs[i]
		local triggerData = newTriggersData[triggerID]
		if triggerData[TRIGGER_DATA_SERIALIZABLE] == true then
			newSerialTriggersSet[triggerID] = true
			newSerialTriggerIDs[#newSerialTriggerIDs + 1] = triggerID
		end
		local bodyID = triggerData[TRIGGER_DATA_BODY]
		if bodyID ~= 0 then
			local attached = newBodyCaches[bodyID].triggerIDs
			attached[#attached + 1] = triggerID
		end
	end
	table_sort(newSerialBodyIDs)
	table_sort(newSerialColliderIDs)
	table_sort(newSerialTriggerIDs)
	local latestBodyID
	if hasFlag(flags, 1) then
		latestBodyID = envelope.latestBodyID
	else
		latestBodyID = worldData.bodyLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 2)) and latestBodyID < maxBodyID then
		latestBodyID = maxBodyID
	end
	local latestColliderID
	if hasFlag(flags, 1) then
		latestColliderID = envelope.latestColliderID
	else
		latestColliderID = worldData.colliderLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 4)) and latestColliderID < maxColliderID then
		latestColliderID = maxColliderID
	end
	local latestTriggerID
	if hasFlag(flags, 1) then
		latestTriggerID = envelope.latestTriggerID
	else
		latestTriggerID = worldData.triggerLatestID
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 8)) and latestTriggerID < maxTriggerID then
		latestTriggerID = maxTriggerID
	end
	local latestJointID
	if hasFlag(flags, 1) then
		latestJointID = envelope.latestJointID or 0
	else
		latestJointID = worldData.jointLatestID or 0
	end
	if (hasFlag(flags, 1) or hasFlag(flags, 16)) and latestJointID < maxJointID then
		latestJointID = maxJointID
	end
	worldData.bodiesData = newBodiesData
	worldData.bodyCaches = newBodyCaches
	worldData.bodyIDs = newBodyIDs
	worldData.collidersData = newCollidersData
	worldData.colliderCaches = newColliderCaches
	worldData.colliderIDs = newColliderIDs
	worldData.triggersData = newTriggersData
	worldData.triggerCaches = newTriggerCaches
	worldData.triggerIDs = newTriggerIDs
	worldData.jointsData = newJointsData
	worldData.jointIDs = newJointIDs
	worldData.bodyLatestID = latestBodyID
	worldData.colliderLatestID = latestColliderID
	worldData.triggerLatestID = latestTriggerID
	worldData.jointLatestID = latestJointID
	worldData.serializableBodyIDs = newSerialBodyIDs
	worldData.serializableBodiesSet = newSerialBodiesSet
	worldData.serializableColliderIDs = newSerialColliderIDs
	worldData.serializableCollidersSet = newSerialCollidersSet
	worldData.serializableTriggerIDs = newSerialTriggerIDs
	worldData.serializableTriggersSet = newSerialTriggersSet
	worldData.spatialHashMap = newHashMap
	worldData.broadphaseTree = newTree
	worldData.queryStack = {}
	worldData.queryResults = {}
	worldData.spatialQueryScratch = { seen = {}, stamp = 0 }
	worldData.stepIndex = 0
	worldData.contacts = {}
	worldData.contactCache = {}
	worldData.freeContacts = {}
	worldData.event = physicsInternal.eventNewState()
	worldData.scratchManifold = {
		normalX = 0,
		normalY = 0,
		depth = 0,
		pointCount = 0,
		referenceSide = 0,
		referenceEdge = 0,
		incidentEdge = 0,
		points = {
			{ x = 0, y = 0, depth = 0, featureID = 0 },
			{ x = 0, y = 0, depth = 0, featureID = 0 },
		},
	}
	worldData.iterations = iterations
	worldData.positionIterations = positionIterations
	worldData.positionCorrection = positionCorrection
	worldData.penetrationSlop = penetrationSlop
	worldData.restitutionThreshold = restitutionThreshold
	worldData.subSteps = subSteps
	worldData.fixedStep = fixedStep
	worldData.maxSubSteps = maxSubSteps
	worldData.accumulator = accumulator
	worldData.gravityX = gravityX
	worldData.gravityY = gravityY
	worldData.sleepingEnabled = sleepingEnabled
	worldData.sleepingStayEvents = sleepingStayEvents == true
	worldData.sleepLinearThreshold = sleepLinearThreshold
	worldData.sleepAngularThreshold = sleepAngularThreshold
	worldData.sleepTimeThreshold = sleepTimeThreshold
	worldData.boundary = restoredBoundary
	worldData.broadphase = broadphase
	for i = 1, #newBodyIDs do
		newBodyCaches[newBodyIDs[i]].worldData = worldData
	end
	for i = 1, #newColliderIDs do
		newColliderCaches[newColliderIDs[i]].worldData = worldData
	end
	for i = 1, #newTriggerIDs do
		newTriggerCaches[newTriggerIDs[i]].worldData = worldData
	end
	local newDynamicBodyIDs, newKinematicBodyIDs = {}, {}
	for i = 1, #newBodyIDs do
		local bodyID = newBodyIDs[i]
		local bodyType = newBodiesData[bodyID][BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Dynamic then
			newDynamicBodyIDs[#newDynamicBodyIDs + 1] = bodyID
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			newKinematicBodyIDs[#newKinematicBodyIDs + 1] = bodyID
		end
	end
	worldData.dynamicBodyIDs = newDynamicBodyIDs
	worldData.kinematicBodyIDs = newKinematicBodyIDs
	worldData.staticShapedColliderIDs = {}
	worldData.staticShapedIndex = {}
	worldData.staticShapedColliderCount = 0
	worldData.dirtyColliderIDs = {}
	worldData.dirtyColliderIDsSpare = {}
	worldData.activeColliderIDs = {}
	worldData.boundaryBodyIDs = {}
	worldData.awakeDynamicBodyIDs = {}
	worldData.awakeDynamicIndex = {}
	worldData.movingKinematicBodyIDs = {}
	worldData.movingKinematicIndex = {}
	worldData.pendingForceBodyIDs = {}
	worldData.pendingForceSet = {}
	worldData.activeContactRecords = {}
	worldData.solveContactRecords = {}
	worldData.activeContactStampCounter = 0
	worldData.activeJointRecords = {}
	worldData.activeJointStamp = {}
	worldData.solveJointCount = 0
	worldData.motorJointIDs = {}
	worldData.motorJointSet = {}
	for i = 1, #newBodyIDs do
		local bodyID = newBodyIDs[i]
		local bodyData = newBodiesData[bodyID]
		local bodyCache = newBodyCaches[bodyID]
		local bodyType = bodyData[BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Dynamic then
			if not sleepingEnabled then
				bodyCache.awake, bodyCache.sleepTime = true, 0
			end
			if bodyCache.awake == true then
				worldInternal.addAwakeBody(worldData, bodyID)
			end
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			if
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			then
				worldInternal.addMovingKinematic(worldData, bodyID)
			end
		end
	end
	for jointID in pairs(newJointsData) do
		local joint = newJointsData[jointID]
		if joint.motorEnabled then
			worldData.motorJointSet[jointID] = true
			worldData.motorJointIDs[#worldData.motorJointIDs + 1] = jointID
		end
	end
	worldData.materialValidationDirty = true
	worldData.materialsRevision = nil
	for i = 1, #newColliderIDs do
		local colliderID = newColliderIDs[i]
		local colliderCache = newColliderCaches[colliderID]
		if colliderCache then
			colliderCache.dirtyQueued = false
			colliderCache.contactList = {}
		end
		worldInternal.refreshStaticShapedCollider(worldData, colliderID)
	end
end

--- Serialize a world into a snapshot string using the active serializer backend.
--- Only bodies, colliders, triggers and joints marked serializable are included.
---@param worldID TLP2D.WorldID World ID.
---@param flags? integer Bit mask matching TLP2D.Serializer.WorldFlags (default 31).
---@return string buffer Serialized snapshot.
function TLP2D.World.serialize(worldID, flags)
	local worldData = worldInternal.getDataOrError(worldID)
	flags = physicsInternal.serializerValidateFlags(flags, 2, 2)
	return physicsInternal.serializerEncodeWorld(worldData, flags)
end

--- Restore a world from a snapshot produced by World.serialize. Validation and
--- construction complete before the world is modified, so invalid snapshots
--- leave the target world untouched. Contacts are cleared and idle contacts
--- are discarded; sleep state is restored from the snapshot.
---@param worldID TLP2D.WorldID World ID.
---@param buffer string Serialized snapshot.
---@param flags? integer Bit mask matching TLP2D.Serializer.WorldFlags selecting which saved sections to restore.
---@return integer flags Sections restored.
function TLP2D.World.deserialize(worldID, buffer, flags)
	local worldData = worldInternal.getDataOrError(worldID)
	local requestedFlags
	if flags ~= nil then
		requestedFlags = physicsInternal.serializerValidateFlags(flags, 3, 2)
	end
	local ok, envelope = pcall(physicsInternal.serializerDecodeWorld, buffer)
	if not ok then
		error(tostring(envelope), 2)
	end
	local effectiveFlags = envelope.flags
	if requestedFlags ~= nil then
		local hasFlag = physicsInternal.serializerHasFlag
		local missing = 0
		if hasFlag(requestedFlags, 1) and not hasFlag(envelope.flags, 1) then
			missing = missing + 1
		end
		if hasFlag(requestedFlags, 2) and not hasFlag(envelope.flags, 2) then
			missing = missing + 2
		end
		if hasFlag(requestedFlags, 4) and not hasFlag(envelope.flags, 4) then
			missing = missing + 4
		end
		if hasFlag(requestedFlags, 8) and not hasFlag(envelope.flags, 8) then
			missing = missing + 8
		end
		if hasFlag(requestedFlags, 16) and not hasFlag(envelope.flags, 16) then
			missing = missing + 16
		end
		if missing ~= 0 then
			error(
				"cannot deserialize world: snapshot was not saved with requested flags "
					.. tostring(missing)
					.. " (saved flags "
					.. tostring(envelope.flags)
					.. ")",
				2
			)
		end
		effectiveFlags = requestedFlags
	end
	worldInternal.restoreWorld(worldData, envelope, effectiveFlags)
	return effectiveFlags
end

--#endregion
--#region Forces and joints public API
do
	local JOINT_TYPE_DISTANCE = TLP2D.Joint.Type.Distance
	local JOINT_TYPE_REVOLUTE = TLP2D.Joint.Type.Revolute
	local JOINT_TYPE_PRISMATIC = TLP2D.Joint.Type.Prismatic

	local function wakeWithForce(worldData, bodyID, bodyCache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyCache.sleepBlocked = true
	end

	local function prepareImpulseBody(bodyData, bodyCache)
		local _, invMass = physicsInternal.bodyGetMass(bodyData, bodyCache)
		local _, invAngular = physicsInternal.bodyGetAngularMass(bodyData, bodyCache)
		return invMass or 0, invAngular or 0
	end

	local function getJointOrError(worldID, jointID, extraLevel)
		local worldData = worldInternal.getDataOrError(worldID, 1 + (extraLevel or 0))
		local joint = worldData.jointsData and worldData.jointsData[jointID]
		if not joint then
			error(
				string_format("bad argument #2 'jointID': joint %s not found", tostring(jointID)),
				3 + (extraLevel or 0)
			)
		end
		return joint, worldData
	end

	local function expectJointType(joint, jointType, typeName)
		if joint.type ~= jointType then
			error(
				string_format("bad argument #2 'jointID': joint %s is not a %s joint", tostring(joint.id), typeName),
				4
			)
		end
	end

	local function resetJointSolveState(joint)
		joint.lastSolvedStep = -1
	end

	local function getJointBodyRotation(worldData, bodyID)
		if bodyID == 0 then
			return 0
		end
		return worldData.bodiesData[bodyID][BODY_DATA_ROTATION]
	end

	local function getJointBodyData(worldData, bodyID)
		if bodyID == 0 then
			return nil
		end
		return worldData.bodiesData[bodyID]
	end

	--- Apply a force to a dynamic body for the next physics step. Force is
	--- accumulated and cleared after the next World.tick/World.step that runs
	--- at least one physics step. Non-dynamic bodies are ignored.
	function TLP2D.World.applyForce(worldID, bodyID, forceX, forceY)
		assertFiniteNumber(forceX, 3, "forceX", 1)
		assertFiniteNumber(forceY, 4, "forceY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		cache.forceX = cache.forceX + forceX
		cache.forceY = cache.forceY + forceY
		if forceX ~= 0 or forceY ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyTorque(worldID, bodyID, torque)
		assertFiniteNumber(torque, 3, "torque", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		cache.torque = cache.torque + torque
		if torque ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyForceAtPoint(worldID, bodyID, forceX, forceY, pointX, pointY)
		assertFiniteNumber(forceX, 3, "forceX", 1)
		assertFiniteNumber(forceY, 4, "forceY", 1)
		assertFiniteNumber(pointX, 5, "pointX", 1)
		assertFiniteNumber(pointY, 6, "pointY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local rx = pointX - bodyData[BODY_DATA_POSITION_X]
		local ry = pointY - bodyData[BODY_DATA_POSITION_Y]
		local torque = rx * forceY - ry * forceX
		cache.forceX = cache.forceX + forceX
		cache.forceY = cache.forceY + forceY
		cache.torque = cache.torque + torque
		if forceX ~= 0 or forceY ~= 0 or torque ~= 0 then
			worldInternal.markPendingForce(worldData, bodyID)
			wakeWithForce(worldData, bodyID, cache)
		end
	end

	function TLP2D.World.applyImpulse(worldID, bodyID, impulseX, impulseY)
		assertFiniteNumber(impulseX, 3, "impulseX", 1)
		assertFiniteNumber(impulseY, 4, "impulseY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		if impulseX == 0 and impulseY == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local invMass = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass
	end

	function TLP2D.World.applyAngularImpulse(worldID, bodyID, impulse)
		assertFiniteNumber(impulse, 3, "impulse", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		if impulse == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local _, invAngular = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + impulse * invAngular
	end

	function TLP2D.World.applyImpulseAtPoint(worldID, bodyID, impulseX, impulseY, pointX, pointY)
		assertFiniteNumber(impulseX, 3, "impulseX", 1)
		assertFiniteNumber(impulseY, 4, "impulseY", 1)
		assertFiniteNumber(pointX, 5, "pointX", 1)
		assertFiniteNumber(pointY, 6, "pointY", 1)
		local bodyData, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
			return
		end
		local rx = pointX - bodyData[BODY_DATA_POSITION_X]
		local ry = pointY - bodyData[BODY_DATA_POSITION_Y]
		local torque = rx * impulseY - ry * impulseX
		if impulseX == 0 and impulseY == 0 and torque == 0 then
			return
		end
		local cache = worldData.bodyCaches[bodyID]
		local invMass, invAngular = prepareImpulseBody(bodyData, cache)
		worldInternal.wakeForForce(worldData, bodyID)
		bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass
		bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + torque * invAngular
	end

	function TLP2D.World.clearBodyForces(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		local cache = worldData.bodyCaches[bodyID]
		cache.forceX = 0
		cache.forceY = 0
		cache.torque = 0
		worldInternal.removePendingForce(worldData, bodyID)
	end

	function TLP2D.World.clearForces(worldID)
		worldInternal.clearPendingForces(worldInternal.getDataOrError(worldID, 1))
	end

	function TLP2D.World.getBodyForce(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		local cache = worldData.bodyCaches[bodyID]
		return cache.forceX, cache.forceY
	end

	function TLP2D.World.getBodyTorque(worldID, bodyID)
		local _, worldData = worldInternal.getBodyDataOrError(worldID, bodyID)
		return worldData.bodyCaches[bodyID].torque
	end

	function TLP2D.World.createJoint(worldID, jointType, bodyID1, bodyID2, options)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		local params = jointInternal.validateCreate(worldData, jointType, bodyID1, bodyID2, options, 4)
		worldData.jointLatestID = worldData.jointLatestID + 1
		local jointID = worldData.jointLatestID
		local joint = jointInternal.install(worldData, jointID, params)
		jointInternal.wakeConnected(worldData, joint)
		if not joint.collideConnected and joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
		return jointID
	end

	function TLP2D.World.destroyJoint(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		jointInternal.remove(worldData, joint.id)
		if joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
	end

	function TLP2D.World.hasJoint(worldID, jointID)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		return worldData.jointsData[jointID] ~= nil
	end

	function TLP2D.World.getJointType(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.type
	end

	function TLP2D.World.iterateJointIDs(worldID)
		local worldData = worldInternal.getDataOrError(worldID, 1)
		return ipairs(worldData.jointIDs)
	end

	function TLP2D.World.getJointBodies(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.bodyID1, joint.bodyID2
	end

	function TLP2D.World.getJointAnchor1(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		return jointInternal.jointWorldAnchor(
			getJointBodyData(worldData, joint.bodyID1),
			joint.bodyID1,
			joint.localAnchor1X,
			joint.localAnchor1Y
		)
	end

	function TLP2D.World.getJointAnchor2(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		return jointInternal.jointWorldAnchor(
			getJointBodyData(worldData, joint.bodyID2),
			joint.bodyID2,
			joint.localAnchor2X,
			joint.localAnchor2Y
		)
	end

	function TLP2D.World.getJointCollideConnected(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		return joint.collideConnected == true
	end

	function TLP2D.World.setJointCollideConnected(worldID, jointID, collideConnected)
		if type(collideConnected) ~= "boolean" then
			error("bad argument #3 'collideConnected': boolean expected got " .. type(collideConnected), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		joint.collideConnected = collideConnected
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
		if not collideConnected and joint.bodyID1 ~= 0 and joint.bodyID2 ~= 0 then
			worldInternal.deactivatePairContacts(worldData, joint.bodyID1, joint.bodyID2)
		end
	end

	-- Distance joint accessors
	function TLP2D.World.getDistanceJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_DISTANCE, "distance")
		return joint.minLength, joint.maxLength
	end

	function TLP2D.World.setDistanceJointLimits(worldID, jointID, minLength, maxLength)
		assertFiniteNumber(minLength, 3, "minLength", 1)
		assertFiniteNumber(maxLength, 4, "maxLength", 1)
		if minLength < 0 or maxLength < 0 then
			error("bad argument #3 'minLength': distance limits must be non-negative", 2)
		end
		if minLength > maxLength then
			error("bad argument #3 'minLength': must not exceed maxLength", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_DISTANCE, "distance")
		joint.minLength = minLength
		joint.maxLength = maxLength
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	-- Revolute joint accessors
	function TLP2D.World.getRevoluteJointReferenceAngle(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.referenceAngle
	end

	function TLP2D.World.getRevoluteJointAngle(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		local rot1 = getJointBodyRotation(worldData, joint.bodyID1)
		local rot2 = getJointBodyRotation(worldData, joint.bodyID2)
		return rot2 - rot1 - joint.referenceAngle
	end

	function TLP2D.World.getRevoluteJointLimitEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.limitEnabled == true
	end

	function TLP2D.World.setRevoluteJointLimitEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.limitEnabled = enabled
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.lowerAngle, joint.upperAngle
	end

	function TLP2D.World.setRevoluteJointLimits(worldID, jointID, lowerAngle, upperAngle)
		assertFiniteNumber(lowerAngle, 3, "lowerAngle", 1)
		assertFiniteNumber(upperAngle, 4, "upperAngle", 1)
		if lowerAngle > upperAngle then
			error("bad argument #3 'lowerAngle': must not exceed upperAngle", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.lowerAngle = lowerAngle
		joint.upperAngle = upperAngle
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointMotorEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.motorEnabled == true
	end

	function TLP2D.World.setRevoluteJointMotorEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.motorEnabled = enabled
		jointInternal.updateMotorList(worldData, joint)
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getRevoluteJointMotor(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		return joint.motorSpeed, joint.maxMotorTorque
	end

	function TLP2D.World.setRevoluteJointMotor(worldID, jointID, motorSpeed, maxMotorTorque)
		assertFiniteNumber(motorSpeed, 3, "motorSpeed", 1)
		assertFiniteNumber(maxMotorTorque, 4, "maxMotorTorque", 1)
		if maxMotorTorque < 0 then
			error("bad argument #4 'maxMotorTorque': must be non-negative", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_REVOLUTE, "revolute")
		joint.motorSpeed = motorSpeed
		joint.maxMotorTorque = maxMotorTorque
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	-- Prismatic joint accessors
	function TLP2D.World.getPrismaticJointAxis(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		local rotation = getJointBodyRotation(worldData, joint.bodyID1)
		local c, s = math_cos(rotation), math_sin(rotation)
		return joint.localAxisX * c - joint.localAxisY * s, joint.localAxisX * s + joint.localAxisY * c
	end

	function TLP2D.World.getPrismaticJointTranslation(worldID, jointID)
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		local rotation = getJointBodyRotation(worldData, joint.bodyID1)
		local c, s = math_cos(rotation), math_sin(rotation)
		local axisX = joint.localAxisX * c - joint.localAxisY * s
		local axisY = joint.localAxisX * s + joint.localAxisY * c
		local a1x, a1y = jointInternal.jointWorldAnchor(
			getJointBodyData(worldData, joint.bodyID1),
			joint.bodyID1,
			joint.localAnchor1X,
			joint.localAnchor1Y
		)
		local a2x, a2y = jointInternal.jointWorldAnchor(
			getJointBodyData(worldData, joint.bodyID2),
			joint.bodyID2,
			joint.localAnchor2X,
			joint.localAnchor2Y
		)
		return (a2x - a1x) * axisX + (a2y - a1y) * axisY - joint.referenceTranslation
	end

	function TLP2D.World.getPrismaticJointLimitEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.limitEnabled == true
	end

	function TLP2D.World.setPrismaticJointLimitEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.limitEnabled = enabled
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointLimits(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.lowerTranslation, joint.upperTranslation
	end

	function TLP2D.World.setPrismaticJointLimits(worldID, jointID, lowerTranslation, upperTranslation)
		assertFiniteNumber(lowerTranslation, 3, "lowerTranslation", 1)
		assertFiniteNumber(upperTranslation, 4, "upperTranslation", 1)
		if lowerTranslation > upperTranslation then
			error("bad argument #3 'lowerTranslation': must not exceed upperTranslation", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.lowerTranslation = lowerTranslation
		joint.upperTranslation = upperTranslation
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointMotorEnabled(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.motorEnabled == true
	end

	function TLP2D.World.setPrismaticJointMotorEnabled(worldID, jointID, enabled)
		if type(enabled) ~= "boolean" then
			error("bad argument #3 'enabled': boolean expected got " .. type(enabled), 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.motorEnabled = enabled
		jointInternal.updateMotorList(worldData, joint)
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end

	function TLP2D.World.getPrismaticJointMotor(worldID, jointID)
		local joint = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		return joint.motorSpeed, joint.maxMotorForce
	end

	function TLP2D.World.setPrismaticJointMotor(worldID, jointID, motorSpeed, maxMotorForce)
		assertFiniteNumber(motorSpeed, 3, "motorSpeed", 1)
		assertFiniteNumber(maxMotorForce, 4, "maxMotorForce", 1)
		if maxMotorForce < 0 then
			error("bad argument #4 'maxMotorForce': must be non-negative", 2)
		end
		local joint, worldData = getJointOrError(worldID, jointID)
		expectJointType(joint, JOINT_TYPE_PRISMATIC, "prismatic")
		joint.motorSpeed = motorSpeed
		joint.maxMotorForce = maxMotorForce
		resetJointSolveState(joint)
		jointInternal.wakeConnected(worldData, joint)
	end
end
--#endregion
--#region Raycast queries

(function()
	local layerMaskOverlap = physicsInternal.layerMaskOverlap
	local layerNormalizeMask = physicsInternal.layerNormalizeMask
	local colliderEnsureTransform = physicsInternal.colliderEnsureTransform
	local triggerEnsureTransform = physicsInternal.triggerEnsureTransform
	local dynTreeQueryInto = physicsInternal.dynTreeQueryInto

	local function newWorkspace()
		local ws = {
			hitOrder = {},
			inUse = false,
			stack = {},
			results = {},
			hitIDs = {},
			hitFracs = {},
			hitKinds = {},
			hitX = {},
			hitY = {},
			hitNX = {},
			hitNY = {},
			hitCount = 0,
			dedupeSeen = {},
			dedupeStamp = 0,
			spatialScratch = { seen = {}, stamp = 0 },
		}
		-- Compare indices so both result formats share the same total order.
		function ws.less(i, j)
			local d, ids = ws.hitFracs, ws.hitIDs
			if d[i] ~= d[j] then
				return d[i] < d[j]
			end
			if ids[i] ~= ids[j] then
				return ids[i] < ids[j]
			end
			return ws.hitKinds[i] < ws.hitKinds[j]
		end
		return ws
	end

	local function sortedIndices(ws)
		local order, n = ws.hitOrder, ws.hitCount
		for i = #order, n + 1, -1 do
			order[i] = nil
		end
		for i = 1, n do
			order[i] = i
		end
		if n > 1 then
			table_sort(order, ws.less)
		end
		return order
	end

	local function workspaceFor(worldData)
		local ws = worldData.rayWorkspace
		if not ws then
			ws = newWorkspace()
			worldData.rayWorkspace = ws
		end
		if ws.inUse then
			ws = newWorkspace()
		end
		ws.inUse = true
		return ws
	end

	local function resetWorkspace(ws)
		-- Hit arrays are parallel scratch storage; only hitCount bounds valid entries.
		-- Keeping the array slots avoids table regrowth (allocations) on every query.
		ws.hitCount = 0
	end

	local function rayCircle(ox, oy, dx, dy, maxT, cx, cy, radius)
		local mx, my = ox - cx, oy - cy
		local c = mx * mx + my * my - radius * radius
		if c <= 0 then
			local l = math_sqrt(mx * mx + my * my)
			if l > 1e-12 then
				return 0, mx / l, my / l
			end
			return 0, -dx, -dy
		end
		local b = mx * dx + my * dy
		local disc = b * b - c
		if disc < 0 then
			return nil
		end
		local t = -b - math_sqrt(disc)
		if t < 0 or t > maxT then
			return nil
		end
		local hx, hy = ox + dx * t, oy + dy * t
		local l = math_sqrt((hx - cx) * (hx - cx) + (hy - cy) * (hy - cy))
		if l <= 1e-12 then
			return nil
		end
		return t, (hx - cx) / l, (hy - cy) / l
	end

	local function rayConvexPolygon(ox, oy, dx, dy, maxT, vertices, count)
		local tEnter, tExit = 0, maxT
		local nx, ny = 0, 0
		local inside = true
		for i = 1, count do
			local a = vertices[i]
			local b = vertices[i == count and 1 or i + 1]
			local ex, ey = b[1] - a[1], b[2] - a[2]
			-- CCW edges keep the interior on the left: cross(edge, p-a) >= 0.
			local s0 = ex * (oy - a[2]) - ey * (ox - a[1])
			if s0 < 0 then
				inside = false
			end
			local sd = ex * dy - ey * dx
			if math_abs(sd) <= 1e-14 then
				if s0 < -1e-9 then
					return nil
				end
			else
				local t = -s0 / sd
				if sd > 0 then
					if t > tEnter then
						tEnter = t
						local l = math_sqrt(ex * ex + ey * ey)
						nx, ny = ey / l, -ex / l
					end
				else
					if t < tExit then
						tExit = t
					end
				end
				if tEnter > tExit + 1e-12 then
					return nil
				end
			end
		end
		if inside then
			return 0, -dx, -dy
		end
		if nx == 0 and ny == 0 then
			return nil
		end
		if tEnter < 0 then
			tEnter = 0
		end
		if tEnter > maxT or tEnter > tExit + 1e-9 then
			return nil
		end
		return tEnter, nx, ny
	end

	local function raySegment(ox, oy, dx, dy, maxT, x1, y1, x2, y2)
		local sx, sy = x2 - x1, y2 - y1
		local den = dx * sy - dy * sx
		if math_abs(den) <= 1e-14 then
			-- Collinear overlap: report the nearest point on the segment.
			local cross = sx * (oy - y1) - sy * (ox - x1)
			if math_abs(cross) > 1e-9 * math_max(1, math_sqrt(sx * sx + sy * sy)) then
				return nil
			end
			local t = (x1 - ox) * dx + (y1 - oy) * dy
			local t2 = (x2 - ox) * dx + (y2 - oy) * dy
			local lo, hi = math_min(t, t2), math_max(t, t2)
			if hi < 0 or lo > maxT then
				return nil
			end
			if lo < 0 then
				lo = 0
			end
			return lo, -dx, -dy
		end
		local qx, qy = x1 - ox, y1 - oy
		local t = (qx * sy - qy * sx) / den
		local u = (qx * dy - qy * dx) / den
		if t < 0 or t > maxT or u < -1e-9 or u > 1 + 1e-9 then
			return nil
		end
		local l = math_sqrt(sx * sx + sy * sy)
		if l <= 1e-12 then
			return nil
		end
		-- Face the ray origin for stable double-sided line queries.
		local nx, ny = -sy / l, sx / l
		if nx * dx + ny * dy > 0 then
			nx, ny = -nx, -ny
		end
		return t, nx, ny
	end

	local function slabRay(ox, oy, dx, dy, maxT, minX, minY, maxX, maxY)
		local tEnter, tExit = 0, maxT
		local nx, ny = 0, 0
		if math_abs(dx) <= 1e-14 then
			if ox < minX or ox > maxX then
				return nil
			end
		else
			local t1, t2 = (minX - ox) / dx, (maxX - ox) / dx
			if t1 > t2 then
				t1, t2 = t2, t1
			end
			if t1 > tEnter then
				tEnter = t1
				nx, ny = dx > 0 and -1 or 1, 0
			end
			if t2 < tExit then
				tExit = t2
			end
			if tEnter > tExit + 1e-12 then
				return nil
			end
		end
		if math_abs(dy) <= 1e-14 then
			if oy < minY or oy > maxY then
				return nil
			end
		else
			local t1, t2 = (minY - oy) / dy, (maxY - oy) / dy
			if t1 > t2 then
				t1, t2 = t2, t1
			end
			if t1 > tEnter then
				tEnter = t1
				nx, ny = 0, dy > 0 and -1 or 1
			end
			if t2 < tExit then
				tExit = t2
			end
			if tEnter > tExit + 1e-12 then
				return nil
			end
		end
		if tEnter < 0 then
			tEnter = 0
		end
		if tEnter > maxT or tExit < 0 then
			return nil
		end
		if nx == 0 and ny == 0 then
			nx, ny = -dx, -dy
		end
		return tEnter, nx, ny
	end

	local function rayGrid(shapeData, cache, ox, oy, dx, dy, maxT)
		local width, height = shapeData.width, shapeData.height
		local rows, cols, cells = shapeData.rows, shapeData.cols, shapeData.cells
		local cosR, sinR = math_cos(cache.worldRotation), math_sin(cache.worldRotation)
		local rx, ry = ox - cache.worldX, oy - cache.worldY
		local lox, loy = rx * cosR + ry * sinR, -rx * sinR + ry * cosR
		local ldx, ldy = dx * cosR + dy * sinR, -dx * sinR + dy * cosR
		local halfW, halfH = width * 0.5, height * 0.5
		local gridHit = slabRay(lox, loy, ldx, ldy, maxT, -halfW, -halfH, halfW, halfH)
		if not gridHit then
			return nil
		end
		-- Limit the candidate window to the part of the ray inside the grid AABB.
		local gx = lox + ldx * maxT
		local gy = loy + ldy * maxT
		if maxT == math_huge then
			-- Compute the exit t from the slab bounds for an unbounded ray.
			local tx = math_huge
			local ty = math_huge
			if math_abs(ldx) > 1e-14 then
				tx = (ldx > 0 and halfW or -halfW) - lox
				tx = tx / ldx
			end
			if math_abs(ldy) > 1e-14 then
				ty = (ldy > 0 and halfH or -halfH) - loy
				ty = ty / ldy
			end
			local endT = math_min(tx, ty)
			if endT < 0 then
				endT = 0
			end
			if endT == math_huge then
				endT = 0
			end
			gx, gy = lox + ldx * endT, loy + ldy * endT
		end
		local minX, maxX = math_min(lox, gx), math_max(lox, gx)
		local minY, maxY = math_min(loy, gy), math_max(loy, gy)
		local cw, ch = width / cols, height / rows
		local c0 = math_max(0, math.floor((minX + halfW) / cw))
		local c1 = math_min(cols - 1, math.floor((maxX + halfW) / cw))
		local topY, bottomY = halfH - minY, halfH - maxY
		local r0 = math_max(0, math.floor(bottomY / ch))
		local r1 = math_min(rows - 1, math.floor(topY / ch))
		if c1 < c0 or r1 < r0 then
			return nil
		end
		local bestT, bestNX, bestNY = nil, nil, nil
		local bestLX, bestLY = nil, nil
		for r = r0, r1 do
			local cellTop = halfH - r * ch
			local cellBottom = cellTop - ch
			for c = c0, c1 do
				if cells[r * cols + c + 1] then
					local cellLeft = -halfW + c * cw
					local cellRight = cellLeft + cw
					local t, nx, ny = slabRay(lox, loy, ldx, ldy, maxT, cellLeft, cellBottom, cellRight, cellTop)
					if t and (not bestT or t < bestT - 1e-12) then
						bestT, bestNX, bestNY = t, nx, ny
						bestLX, bestLY = lox + ldx * t, loy + ldy * t
						if t <= 0 then
							break
						end
					end
				end
			end
			if bestT and bestT <= 0 then
				break
			end
		end
		if not bestT then
			return nil
		end
		local wnx = bestNX * cosR - bestNY * sinR
		local wny = bestNX * sinR + bestNY * cosR
		local wx = cache.worldX + bestLX * cosR - bestLY * sinR
		local wy = cache.worldY + bestLX * sinR + bestLY * cosR
		return bestT, wnx, wny, wx, wy
	end

	local function rayShape(shape, shapeData, cache, ox, oy, dx, dy, maxT)
		local shapeType = TLP2D.Shape.Type
		if shape == shapeType.Circle then
			if type(shapeData) ~= "number" or shapeData <= 0 then
				return nil
			end
			local t, nx, ny = rayCircle(ox, oy, dx, dy, maxT, cache.worldX, cache.worldY, shapeData)
			if not t then
				return nil
			end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Point then
			local px, py = cache.worldX, cache.worldY
			local vx, vy = px - ox, py - oy
			local t = vx * dx + vy * dy
			if t < 0 or t > maxT then
				return nil
			end
			local cross = math_abs(vx * dy - vy * dx)
			if cross > 1e-9 * math_max(1, t) then
				return nil
			end
			return t, -dx, -dy, px, py
		elseif shape == shapeType.Line then
			local v = cache.transformedVertices
			if not v[1] or not v[2] then
				return nil
			end
			local t, nx, ny = raySegment(ox, oy, dx, dy, maxT, v[1][1], v[1][2], v[2][1], v[2][2])
			if not t then
				return nil
			end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Rectangle or shape == shapeType.Polygon then
			local v = cache.transformedVertices
			local count = #v
			if count < 3 then
				return nil
			end
			local t, nx, ny = rayConvexPolygon(ox, oy, dx, dy, maxT, v, count)
			if not t then
				return nil
			end
			return t, nx, ny, ox + dx * t, oy + dy * t
		elseif shape == shapeType.Grid then
			if type(shapeData) ~= "table" then
				return nil
			end
			return rayGrid(shapeData, cache, ox, oy, dx, dy, maxT)
		end
		return nil
	end

	local function maskAllows(queryMask, queryAll, targetMask)
		if queryAll then
			return true
		end
		return layerMaskOverlap(queryMask, targetMask)
	end

	local function rayConsider(ws, t, nx, ny, hx, hy, kind, id, needAll)
		if t == nil then
			return
		end
		if needAll then
			local n = ws.hitCount + 1
			ws.hitCount = n
			ws.hitIDs[n] = id
			ws.hitFracs[n] = t
			ws.hitKinds[n] = kind
			ws.hitX[n] = hx
			ws.hitY[n] = hy
			ws.hitNX[n] = nx
			ws.hitNY[n] = ny
		end
		if not ws.bestT or t < ws.bestT - 1e-12 then
			ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID = t, nx, ny, hx, hy, kind, id
		end
	end

	local function rayConsiderElement(
		ws,
		element,
		collidersData,
		colliderCaches,
		queryMask,
		queryAll,
		ox,
		oy,
		dx,
		dy,
		maxT,
		needAll,
		stamp
	)
		local colliderID = element.customData
		local seen = ws.dedupeSeen
		if seen[colliderID] == stamp then
			return 0
		end
		seen[colliderID] = stamp
		local colliderData = collidersData[colliderID]
		if colliderData then
			local bodyID = colliderData[COLLIDER_DATA_BODY]
			local shape = colliderData[COLLIDER_DATA_SHAPE]
			if
				bodyID ~= 0
				and shape ~= TLP2D.Shape.Type.None
				and maskAllows(queryMask, queryAll, colliderData[COLLIDER_DATA_LAYER_MASK])
			then
				local cache = colliderCaches[colliderID]
				if cache then
					colliderEnsureTransform(colliderData, cache)
					local hit, nx, ny, hx, hy =
						rayShape(shape, colliderData[COLLIDER_DATA_SHAPE_DATA], cache, ox, oy, dx, dy, maxT)
					if hit then
						rayConsider(ws, hit, nx, ny, hx, hy, "collider", colliderID, needAll)
					end
				end
			end
		end
		return 1
	end

	-- The implementation above is split into query engine functions to keep
	-- each helper small and avoid temporary per-hit tables.
	local function queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, collideColliders, collideTriggers, needAll)
		worldInternal.syncDirtyColliders(worldData)
		local queryAll = queryMask == -1
		local queryT = maxT == math_huge and 1e30 or maxT
		local ws = workspaceFor(worldData)
		resetWorkspace(ws)
		ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID = nil, nil, nil, nil, nil, nil, nil

		if collideColliders then
			local tree = worldData.broadphaseTree
			local spatialHashMap = worldData.spatialHashMap
			local ex, ey = ox + dx * queryT, oy + dy * queryT
			local minX, maxX = math_min(ox, ex), math_max(ox, ex)
			local minY, maxY = math_min(oy, ey), math_max(oy, ey)
			local hashQueryUsable = false
			if spatialHashMap then
				local inv = spatialHashMap._invGridSize or 1
				local gx0, gx1 = math_floor(minX * inv), math_floor(maxX * inv)
				local gy0, gy1 = math_floor(minY * inv), math_floor(maxY * inv)
				local span = (gx1 - gx0 + 1) * (gy1 - gy0 + 1)
				if isNumber(span) and span >= 0 and span <= (spatialHashMap._maximumCells or 0) then
					hashQueryUsable = true
				end
			end
			local collidersData = worldData.collidersData
			local colliderCaches = worldData.colliderCaches
			ws.dedupeStamp = ws.dedupeStamp + 1
			local stamp = ws.dedupeStamp
			local seen = ws.dedupeSeen
			local considered = 0
			if tree then
				local count = dynTreeQueryInto(tree, minX, minY, maxX, maxY, ws.stack, ws.results)
				for i = 1, count do
					local element = ws.results[i]
					ws.results[i] = nil
					considered = considered
						+ rayConsiderElement(
							ws,
							element,
							collidersData,
							colliderCaches,
							queryMask,
							queryAll,
							ox,
							oy,
							dx,
							dy,
							maxT,
							needAll,
							stamp
						)
					if not needAll and ws.bestT and ws.bestT <= 0 then
						break
					end
				end
			end
			if spatialHashMap and hashQueryUsable and (needAll or not ws.bestT or ws.bestT > 0) then
				-- Hybrid worlds keep static colliders only in the spatial hash;
				-- always query both structures so a tree hit cannot hide statics.
				local count = physicsInternal.spatialHashMapQueryInto(
					spatialHashMap,
					minX,
					minY,
					maxX,
					maxY,
					ws.spatialScratch,
					ws.results
				)
				for i = 1, count do
					local element = ws.results[i]
					ws.results[i] = nil
					considered = considered
						+ rayConsiderElement(
							ws,
							element,
							collidersData,
							colliderCaches,
							queryMask,
							queryAll,
							ox,
							oy,
							dx,
							dy,
							maxT,
							needAll,
							stamp
						)
					if not needAll and ws.bestT and ws.bestT <= 0 then
						break
					end
				end
			end
			if not hashQueryUsable and (not tree or worldData.broadphase ~= "tree") then
				-- Minimal fallback for worlds whose broadphase structures are absent.
				local colliderIDs = worldData.colliderIDs
				for i = 1, #colliderIDs do
					local colliderID = colliderIDs[i]
					local colliderData = collidersData[colliderID]
					if colliderData and seen[colliderID] ~= stamp then
						seen[colliderID] = stamp
						local cache = colliderCaches[colliderID]
						if cache then
							colliderEnsureTransform(colliderData, cache)
							local aabb = cache.transformedAABB
							if aabb[3] >= minX and aabb[1] <= maxX and aabb[4] >= minY and aabb[2] <= maxY then
								considered = considered + 1
								local shape = colliderData[COLLIDER_DATA_SHAPE]
								if
									colliderData[COLLIDER_DATA_BODY] ~= 0
									and shape ~= TLP2D.Shape.Type.None
									and maskAllows(queryMask, queryAll, colliderData[COLLIDER_DATA_LAYER_MASK])
								then
									local hit, nx, ny, hx, hy = rayShape(
										shape,
										colliderData[COLLIDER_DATA_SHAPE_DATA],
										cache,
										ox,
										oy,
										dx,
										dy,
										maxT
									)
									if hit then
										rayConsider(ws, hit, nx, ny, hx, hy, "collider", colliderID, needAll)
									end
								end
							end
						end
					end
				end
			end
		end

		if collideTriggers and (needAll or not ws.bestT or ws.bestT > 0) then
			local triggerIDs = worldData.triggerIDs
			for i = 1, #triggerIDs do
				local triggerID = triggerIDs[i]
				local triggerData = worldData.triggersData[triggerID]
				if
					triggerData
					and triggerData[TRIGGER_DATA_BODY] ~= 0
					and triggerData[TRIGGER_DATA_SHAPE] ~= TLP2D.Shape.Type.None
					and maskAllows(queryMask, queryAll, triggerData[TRIGGER_DATA_LAYER_MASK])
				then
					local cache = worldData.triggerCaches[triggerID]
					if cache then
						triggerEnsureTransform(triggerData, cache)
						local aabb = cache.transformedAABB
						local ex, ey = ox + dx * queryT, oy + dy * queryT
						local minX, maxX = math_min(ox, ex), math_max(ox, ex)
						local minY, maxY = math_min(oy, ey), math_max(oy, ey)
						if aabb[3] >= minX and aabb[1] <= maxX and aabb[4] >= minY and aabb[2] <= maxY then
							local hit, nx, ny, hx, hy = rayShape(
								triggerData[TRIGGER_DATA_SHAPE],
								triggerData[TRIGGER_DATA_SHAPE_DATA],
								cache,
								ox,
								oy,
								dx,
								dy,
								maxT
							)
							if hit then
								rayConsider(ws, hit, nx, ny, hx, hy, "trigger", triggerID, needAll)
							end
						end
					end
				end
			end
		end

		ws.inUse = false
		return ws, ws.bestT, ws.bestNX, ws.bestNY, ws.bestHX, ws.bestHY, ws.bestKind, ws.bestID
	end

	local function validateQuery(
		worldID,
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers,
		argOffset
	)
		local worldData = worldInternal.getDataOrError(worldID)
		assertFiniteNumber(x, 2 + argOffset, "x")
		assertFiniteNumber(y, 3 + argOffset, "y")
		assertFiniteNumber(directionX, 4 + argOffset, "directionX")
		assertFiniteNumber(directionY, 5 + argOffset, "directionY")
		local length = math_sqrt(directionX * directionX + directionY * directionY)
		if length <= 1e-15 then
			error("bad argument #4 'directionX': nonzero direction vector expected", 3)
		end
		if distance == nil then
			distance = math_huge
		end
		if
			type(distance) ~= "number"
			or distance ~= distance
			or distance < 0
			or (distance ~= math_huge and distance == -math_huge)
		then
			error("bad argument #6 'distance': non-negative number or math.huge expected", 3)
		end
		if layerMask == nil then
			layerMask = -1
		end
		local queryMask = layerMask
		if queryMask ~= -1 then
			queryMask = layerNormalizeMask(layerMask, 7 + argOffset, "layerMask", 2)
		end
		if collideColliders == nil then
			collideColliders = true
		end
		if collideTriggers == nil then
			collideTriggers = false
		end
		if type(collideColliders) ~= "boolean" then
			error("bad argument #8 'collideColliders': boolean expected", 3)
		end
		if type(collideTriggers) ~= "boolean" then
			error("bad argument #9 'collideTriggers': boolean expected", 3)
		end
		return worldData,
			x,
			y,
			directionX / length,
			directionY / length,
			distance,
			queryMask,
			collideColliders,
			collideTriggers
	end

	function TLP2D.World.testRay(
		worldID,
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers
	)
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(
			worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			0
		)
		local ws, bestT = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, false)
		resetWorkspace(ws)
		return bestT ~= nil
	end

	function TLP2D.World.castRayClosest(
		worldID,
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers
	)
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(
			worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			0
		)
		local ws, bestT, nx, ny, hx, hy, kind, id = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, false)
		resetWorkspace(ws)
		if not bestT then
			return false
		end
		local fraction = (maxT == 0 or maxT == math_huge) and 0 or bestT / maxT
		return true, bestT, fraction, hx, hy, nx, ny, kind, id
	end

	function TLP2D.World.castRay(
		worldID,
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers,
		results
	)
		if results ~= nil and type(results) ~= "table" then
			error("bad argument #10 'results': table expected", 2)
		end
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(
			worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			0
		)
		if results == nil then
			results = {}
		end
		local ws = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, true)
		local n = ws.hitCount
		local order = sortedIndices(ws)
		for i = 1, n do
			results[#results + 1] = ws.hitIDs[order[i]]
		end
		resetWorkspace(ws)
		return results
	end

	function TLP2D.World.castRayHits(
		worldID,
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers,
		results
	)
		if results ~= nil and type(results) ~= "table" then
			error("bad argument #10 'results': table expected", 2)
		end
		local worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct = validateQuery(
			worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			0
		)
		if results == nil then
			results = {}
		end
		local ws = queryRay(worldData, ox, oy, dx, dy, maxT, queryMask, cc, ct, true)
		local n = ws.hitCount
		local ids, fracs, kinds = ws.hitIDs, ws.hitFracs, ws.hitKinds
		local order = sortedIndices(ws)
		for rank = 1, n do
			local i = order[rank]
			local hit = {
				kind = kinds[i],
				id = ids[i],
				fraction = (maxT == 0 or maxT == math_huge) and 0 or fracs[i] / maxT,
				distance = fracs[i],
				x = ws.hitX[i],
				y = ws.hitY[i],
				nx = ws.hitNX[i],
				ny = ws.hitNY[i],
			}
			results[#results + 1] = hit
		end
		resetWorkspace(ws)
		return results
	end

	function TLP2D.World.castRayToPoint(
		worldID,
		startX,
		startY,
		endX,
		endY,
		layerMask,
		collideColliders,
		collideTriggers
	)
		if startX == endX and startY == endY then
			worldInternal.getDataOrError(worldID)
			assertFiniteNumber(startX, 2, "startX")
			assertFiniteNumber(startY, 3, "startY")
			return false
		end
		local dx, dy = endX - startX, endY - startY
		local distance = math_sqrt(dx * dx + dy * dy)
		return TLP2D.World.castRayClosest(
			worldID,
			startX,
			startY,
			dx,
			dy,
			distance,
			layerMask,
			collideColliders,
			collideTriggers
		)
	end
end)()

--#endregion
--#region Object Oriented

local OBJECT_SENTINEL_KEY = {}
local setObjectMetatable
if env == "LuaJIT-WOS" then
	setObjectMetatable = function(object, index, gc)
		return require("system.utils.Proxy").setMetatable(object, {
			__index = index,
			-- WOS's Proxy forwards the userdata sentinel to __gc, not the
			-- object table. Close over the object so finalizers receive it.
			__gc = function()
				if gc then
					gc(object)
				end
			end,
		})
	end
elseif env == "LuaJIT" or env == "Lua 5.1" or env == "Luau" then
	-- Lua 5.1 / LuaJIT only honour __gc on userdata, not on tables. A tiny
	-- newproxy() sentinel is stored in the object and finalizes it when the
	-- object (and therefore the sentinel) becomes unreachable. The public
	-- object stays a normal table, which keeps the API consistent.
	-- newproxy/getmetatable are unavailable in restricted environments;
	-- acquire them defensively so loading never reads a missing global.
	local newproxyFunction = select(
		2,
		pcall(function()
			---@diagnostic disable-next-line: deprecated, undefined-field
			return _G.newproxy
		end)
	)
	if type(newproxyFunction) == "function" then
		local getmetatableFunction = select(
			2,
			pcall(function()
				return _G.getmetatable
			end)
		)
		setObjectMetatable = function(object, index, gc)
			local sentinel = newproxyFunction(true)
			local sentinelMetatable = getmetatableFunction(sentinel)
			sentinelMetatable.__gc = function()
				if gc then
					gc(object)
				end
			end
			object[OBJECT_SENTINEL_KEY] = sentinel
			return setmetatable(object, { __index = index })
		end
	end
elseif env == "Lua 5.2" or env == "Lua 5.3" or env == "Lua 5.4" or env == "Lua 5.5" then
	setObjectMetatable = function(object, index, gc)
		return setmetatable(object, {
			__index = index,
			__gc = gc,
		})
	end
end

if setObjectMetatable == nil and env == "Luau" then
	setObjectMetatable = function(object, index, gc)
		return setmetatable(object, {
			__index = index,
			__gc = gc,
		})
	end
end

--- Whether the object-oriented API (WorldObject, BodyObject, ColliderObject
--- and TriggerObject) is available in this environment.
---@type boolean
TLP2D.Object = setObjectMetatable ~= nil

if setObjectMetatable then
	local function removeWrapper(list, wrapper)
		if list then
			TLP2D.Utils.listFastRemoveFirst(list, wrapper)
		end
	end

	--#region World Object
	TLP2D.WorldObject = {}
	local function invalidateChildren(worldObject)
		local bodies, colliders, triggers = worldObject._bodies, worldObject._colliders, worldObject._triggers
		local joints = worldObject._joints or {}
		worldObject._bodies, worldObject._colliders, worldObject._triggers = {}, {}, {}
		worldObject._joints = {}
		for i = 1, #bodies do
			bodies[i]._bodyID = 0
		end
		for i = 1, #colliders do
			colliders[i]._colliderID = 0
		end
		for i = 1, #triggers do
			triggers[i]._triggerID = 0
		end
		for i = 1, #joints do
			joints[i]._jointID = 0
		end
	end
	local function newWorldBody(worldObject, bodyType)
		local factory = "createDynamicBody"
		if bodyType == TLP2D.Body.Type.Static then
			factory = "createStaticBody"
		elseif bodyType == TLP2D.Body.Type.Kinematic then
			factory = "createKinematicBody"
		end
		local bodyID = TLP2D.World[factory](worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _bodyID = bodyID }, TLP2D.BodyObject, nil)
		worldObject._bodies[#worldObject._bodies + 1] = object
		return object
	end
	local function newWorldCollider(worldObject)
		local colliderID = TLP2D.World.createCollider(worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _colliderID = colliderID }, TLP2D.ColliderObject, nil)
		worldObject._colliders[#worldObject._colliders + 1] = object
		return object
	end
	local function newWorldTrigger(worldObject)
		local triggerID = TLP2D.World.createTrigger(worldObject._worldID)
		local object = setObjectMetatable({ _world = worldObject, _triggerID = triggerID }, TLP2D.TriggerObject, nil)
		worldObject._triggers[#worldObject._triggers + 1] = object
		return object
	end
	local function finalizeWorldObject(worldObject)
		local worldID = worldObject._worldID
		if worldID ~= 0 and TLP2D.World.exists(worldID) then
			TLP2D.World.destroy(worldID)
		end
		worldObject._worldID = 0
		invalidateChildren(worldObject)
	end
	local function pruneDeadChildren(worldObject)
		local bodies = worldObject._bodies
		for i = #bodies, 1, -1 do
			local wrapper = bodies[i]
			if not wrapper:exists() then
				wrapper._bodyID = 0
				table.remove(bodies, i)
			end
		end
		local colliders = worldObject._colliders
		for i = #colliders, 1, -1 do
			local wrapper = colliders[i]
			if not wrapper:exists() then
				wrapper._colliderID = 0
				table.remove(colliders, i)
			end
		end
		local triggers = worldObject._triggers
		for i = #triggers, 1, -1 do
			local wrapper = triggers[i]
			if not wrapper:exists() then
				wrapper._triggerID = 0
				table.remove(triggers, i)
			end
		end
		local joints = worldObject._joints
		if joints then
			for i = #joints, 1, -1 do
				local wrapper = joints[i]
				if not wrapper:exists() then
					wrapper._jointID = 0
					table.remove(joints, i)
				end
			end
		end
	end
	local function validateBodyObjectArgument(worldObject, bodyObject)
		if bodyObject ~= nil and (type(bodyObject) ~= "table" or bodyObject._world ~= worldObject) then
			error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 3)
		end
	end
	function TLP2D.WorldObject.new(options)
		local worldID = TLP2D.World.create(options)
		return setObjectMetatable(
			{ _worldID = worldID, _bodies = {}, _colliders = {}, _triggers = {}, _joints = {} },
			TLP2D.WorldObject,
			finalizeWorldObject
		)
	end
	--- Advance the fixed-step accumulator, optionally running a pre-step input callback.
	---@param deltaTime number
	---@param beforeStep? fun(worldID:integer, dt:number)
	---@return integer
	function TLP2D.WorldObject:tick(deltaTime, beforeStep)
		return TLP2D.World.tick(self._worldID, deltaTime, beforeStep)
	end
	--- Set this world's category filter. A nil decision uses the layer masks.
	---@param filter? fun(worldID:integer, kind:string, id:integer, colliderID:integer):boolean?
	function TLP2D.WorldObject:setCollisionFilter(filter)
		TLP2D.World.setCollisionFilter(self._worldID, filter)
	end
	--- Advance the world directly without the fixed-timestep accumulator.
	function TLP2D.WorldObject:step(deltaTime)
		return TLP2D.World.step(self._worldID, deltaTime)
	end
	function TLP2D.WorldObject:getVelocityIterations()
		return TLP2D.World.getVelocityIterations(self._worldID)
	end
	function TLP2D.WorldObject:setVelocityIterations(iterations)
		return TLP2D.World.setVelocityIterations(self._worldID, iterations)
	end
	function TLP2D.WorldObject:getSubSteps()
		return TLP2D.World.getSubSteps(self._worldID)
	end
	function TLP2D.WorldObject:setSubSteps(subSteps)
		return TLP2D.World.setSubSteps(self._worldID, subSteps)
	end
	function TLP2D.WorldObject:getPositionIterations()
		return TLP2D.World.getPositionIterations(self._worldID)
	end
	function TLP2D.WorldObject:setPositionIterations(iterations)
		return TLP2D.World.setPositionIterations(self._worldID, iterations)
	end
	function TLP2D.WorldObject:getPositionCorrection()
		return TLP2D.World.getPositionCorrection(self._worldID)
	end
	function TLP2D.WorldObject:setPositionCorrection(correction)
		return TLP2D.World.setPositionCorrection(self._worldID, correction)
	end
	function TLP2D.WorldObject:getPenetrationSlop()
		return TLP2D.World.getPenetrationSlop(self._worldID)
	end
	function TLP2D.WorldObject:setPenetrationSlop(slop)
		return TLP2D.World.setPenetrationSlop(self._worldID, slop)
	end
	function TLP2D.WorldObject:getRestitutionThreshold()
		return TLP2D.World.getRestitutionThreshold(self._worldID)
	end
	function TLP2D.WorldObject:setRestitutionThreshold(threshold)
		return TLP2D.World.setRestitutionThreshold(self._worldID, threshold)
	end
	function TLP2D.WorldObject:getFixedStep()
		return TLP2D.World.getFixedStep(self._worldID)
	end
	function TLP2D.WorldObject:setFixedStep(fixedDeltaTime, maxSubSteps)
		return TLP2D.World.setFixedStep(self._worldID, fixedDeltaTime, maxSubSteps)
	end
	function TLP2D.WorldObject:getGravity()
		return TLP2D.World.getGravity(self._worldID)
	end
	function TLP2D.WorldObject:setGravity(gx, gy)
		return TLP2D.World.setGravity(self._worldID, gx, gy)
	end
	function TLP2D.WorldObject:getSleepingEnabled()
		return TLP2D.World.getSleepingEnabled(self._worldID)
	end
	function TLP2D.WorldObject:setSleepingEnabled(enabled)
		return TLP2D.World.setSleepingEnabled(self._worldID, enabled)
	end
	function TLP2D.WorldObject:getSleepSettings()
		return TLP2D.World.getSleepSettings(self._worldID)
	end
	function TLP2D.WorldObject:setSleepSettings(linearThreshold, angularThreshold, timeThreshold)
		return TLP2D.World.setSleepSettings(self._worldID, linearThreshold, angularThreshold, timeThreshold)
	end
	function TLP2D.WorldObject:getBoundary()
		return TLP2D.World.getBoundary(self._worldID)
	end
	function TLP2D.WorldObject:setBoundary(minX, minY, maxX, maxY)
		return TLP2D.World.setBoundary(self._worldID, minX, minY, maxX, maxY)
	end
	function TLP2D.WorldObject:getGridSize()
		return TLP2D.World.getGridSize(self._worldID)
	end
	function TLP2D.WorldObject:setGridSize(size)
		return TLP2D.World.setGridSize(self._worldID, size)
	end
	function TLP2D.WorldObject:getSpatialHashMapMaximumCells()
		return TLP2D.World.getSpatialHashMapMaximumCells(self._worldID)
	end
	function TLP2D.WorldObject:setSpatialHashMapMaximumCells(maximumCells)
		return TLP2D.World.setSpatialHashMapMaximumCells(self._worldID, maximumCells)
	end
	function TLP2D.WorldObject:getBroadphase()
		return TLP2D.World.getBroadphase(self._worldID)
	end
	function TLP2D.WorldObject:setBroadphase(mode)
		return TLP2D.World.setBroadphase(self._worldID, mode)
	end
	function TLP2D.WorldObject:getContactCount()
		return TLP2D.World.getContactCount(self._worldID)
	end
	function TLP2D.WorldObject:getContacts()
		return TLP2D.World.getContacts(self._worldID)
	end

	function TLP2D.WorldObject:getContactsInto(out)
		return TLP2D.World.getContactsInto(self._worldID, out)
	end
	function TLP2D.WorldObject:getSleepingStayEvents()
		return TLP2D.World.getSleepingStayEvents(self._worldID)
	end
	function TLP2D.WorldObject:setSleepingStayEvents(enabled)
		return TLP2D.World.setSleepingStayEvents(self._worldID, enabled)
	end
	function TLP2D.WorldObject:serialize(flags)
		return TLP2D.World.serialize(self._worldID, flags)
	end

	function TLP2D.WorldObject:getID()
		return self._worldID
	end
	function TLP2D.WorldObject:testRay(
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers
	)
		return TLP2D.World.testRay(
			self._worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers
		)
	end

	function TLP2D.WorldObject:castRay(
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers,
		results
	)
		return TLP2D.World.castRay(
			self._worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			results
		)
	end

	function TLP2D.WorldObject:castRayHits(
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers,
		results
	)
		return TLP2D.World.castRayHits(
			self._worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers,
			results
		)
	end
	function TLP2D.WorldObject:castRayClosest(
		x,
		y,
		directionX,
		directionY,
		distance,
		layerMask,
		collideColliders,
		collideTriggers
	)
		return TLP2D.World.castRayClosest(
			self._worldID,
			x,
			y,
			directionX,
			directionY,
			distance,
			layerMask,
			collideColliders,
			collideTriggers
		)
	end

	function TLP2D.WorldObject:castRayToPoint(startX, startY, endX, endY, layerMask, collideColliders, collideTriggers)
		return TLP2D.World.castRayToPoint(
			self._worldID,
			startX,
			startY,
			endX,
			endY,
			layerMask,
			collideColliders,
			collideTriggers
		)
	end
	function TLP2D.WorldObject:exists()
		local worldID = self._worldID
		return worldID ~= 0 and TLP2D.World.exists(worldID)
	end
	function TLP2D.WorldObject:delete()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			self._worldID = 0
			invalidateChildren(self)
			return false
		end
		self._worldID = 0
		invalidateChildren(self)
		TLP2D.World.destroy(worldID)
		return true
	end
	function TLP2D.WorldObject:clearBodies()
		TLP2D.World.clearBodies(self._worldID)
		invalidateChildren(self)
	end
	--- Replace selected sections. Fetch new wrappers through the world iterators.
	---@param buffer string Serialized world snapshot.
	---@param flags? integer Requested sections, defaulting to those in the snapshot.
	---@return integer flags Sections restored.
	function TLP2D.WorldObject:deserialize(buffer, flags)
		local effectiveFlags = TLP2D.World.deserialize(self._worldID, buffer, flags)
		if physicsInternal.serializerHasFlag(effectiveFlags, 2) then
			for i = 1, #self._bodies do
				self._bodies[i]._bodyID = 0
			end
			self._bodies = {}
			for _, id in TLP2D.World.iterateBodyIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _bodyID = id }, TLP2D.BodyObject, nil)
				self._bodies[#self._bodies + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 4) then
			for i = 1, #self._colliders do
				self._colliders[i]._colliderID = 0
			end
			self._colliders = {}
			for _, id in TLP2D.World.iterateColliderIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _colliderID = id }, TLP2D.ColliderObject, nil)
				self._colliders[#self._colliders + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 8) then
			for i = 1, #self._triggers do
				self._triggers[i]._triggerID = 0
			end
			self._triggers = {}
			for _, id in TLP2D.World.iterateTriggerIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _triggerID = id }, TLP2D.TriggerObject, nil)
				self._triggers[#self._triggers + 1] = object
			end
		end
		if physicsInternal.serializerHasFlag(effectiveFlags, 16) then
			for i = 1, #self._joints do
				self._joints[i]._jointID = 0
			end
			self._joints = {}
			for _, id in TLP2D.World.iterateJointIDs(self._worldID) do
				local object = setObjectMetatable({ _world = self, _jointID = id }, TLP2D.JointObject, nil)
				self._joints[#self._joints + 1] = object
			end
		end
		pruneDeadChildren(self)
		return effectiveFlags
	end
	function TLP2D.WorldObject:newStaticBody()
		return newWorldBody(self, TLP2D.Body.Type.Static)
	end
	function TLP2D.WorldObject:newKinematicBody()
		return newWorldBody(self, TLP2D.Body.Type.Kinematic)
	end
	function TLP2D.WorldObject:newDynamicBody()
		return newWorldBody(self, TLP2D.Body.Type.Dynamic)
	end
	function TLP2D.WorldObject:getBodyCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateBodyIDs(worldID) do
			count = count + 1
		end
		return count
	end
	--- Iterate numeric body IDs, positions, angles and types in creation order.
	--- The values match World.iterateBodyPoses, independent of wrapper lifetimes.
	function TLP2D.WorldObject:iterateBodyPoses()
		return TLP2D.World.iterateBodyPoses(self._worldID)
	end
	--- Iterate numeric collider IDs, world bounds, owners, shapes and angles.
	--- The values match World.iterateColliderBounds in creation order.
	function TLP2D.WorldObject:iterateColliderBounds()
		return TLP2D.World.iterateColliderBounds(self._worldID)
	end
	function TLP2D.WorldObject:iterateBodies()
		pruneDeadChildren(self)
		return ipairs(self._bodies)
	end
	function TLP2D.WorldObject:getColliderCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateColliderIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateColliders()
		pruneDeadChildren(self)
		return ipairs(self._colliders)
	end
	function TLP2D.WorldObject:getTriggerCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateTriggerIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateTriggers()
		pruneDeadChildren(self)
		return ipairs(self._triggers)
	end
	--- Create a collider wrapper, optionally attached to a body of this world.
	function TLP2D.WorldObject:newCollider(bodyObject)
		validateBodyObjectArgument(self, bodyObject)
		local collider = newWorldCollider(self)
		if bodyObject ~= nil then
			collider:setBody(bodyObject)
		end
		return collider
	end
	--- Create a trigger wrapper, optionally attached to a body of this world.
	function TLP2D.WorldObject:newTrigger(bodyObject)
		validateBodyObjectArgument(self, bodyObject)
		local trigger = newWorldTrigger(self)
		if bodyObject ~= nil then
			trigger:setBody(bodyObject)
		end
		return trigger
	end
	--- Clear all pending forces and torques in this world.
	function TLP2D.WorldObject:clearForces()
		return TLP2D.World.clearForces(self._worldID)
	end
	--- Create a joint between two body wrappers or a body and a world anchor.
	--- Pass nil for either body to attach that endpoint to a fixed world anchor.
	function TLP2D.WorldObject:createJoint(jointType, bodyObject1, bodyObject2, options)
		local function bodyID(bodyObject)
			if bodyObject == nil then
				return nil
			end
			if type(bodyObject) ~= "table" or bodyObject._world ~= self or bodyObject._bodyID == 0 then
				error("bad argument #2 'bodyObject': BodyObject of the same world or nil expected", 3)
			end
			return bodyObject._bodyID
		end
		local id1 = bodyID(bodyObject1)
		local id2 = bodyID(bodyObject2)
		local jointID = TLP2D.World.createJoint(self._worldID, jointType, id1, id2, options)
		local object = setObjectMetatable({ _world = self, _jointID = jointID }, TLP2D.JointObject, nil)
		self._joints[#self._joints + 1] = object
		return object
	end
	function TLP2D.WorldObject:getJointCount()
		local worldID = self._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return 0
		end
		local count = 0
		for _ in TLP2D.World.iterateJointIDs(worldID) do
			count = count + 1
		end
		return count
	end
	function TLP2D.WorldObject:iterateJoints()
		pruneDeadChildren(self)
		return ipairs(self._joints)
	end
	function TLP2D.WorldObject:hasJoint(jointID)
		if self._worldID == 0 or not TLP2D.World.exists(self._worldID) then
			return false
		end
		return TLP2D.World.hasJoint(self._worldID, jointID)
	end
	--#endregion

	--#region Joint Object
	TLP2D.JointObject = {}
	function TLP2D.JointObject:getID()
		return self._jointID
	end
	function TLP2D.JointObject:getWorld()
		return self._world
	end
	function TLP2D.JointObject:exists()
		local jointID = self._jointID
		if jointID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.hasJoint(worldID, jointID)
	end
	function TLP2D.JointObject:delete()
		local jointID = self._jointID
		if jointID == 0 then
			return false
		end
		self._jointID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._joints, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.hasJoint(worldID, jointID) then
				TLP2D.World.destroyJoint(worldID, jointID)
			end
		end
		return true
	end
	function TLP2D.JointObject:getType()
		return TLP2D.World.getJointType(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getBody1()
		local bodyID = TLP2D.World.getJointBodies(self._world._worldID, self._jointID)
		if bodyID == 0 then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local body = bodies[i]
			if body._bodyID == bodyID and body:exists() then
				return body
			end
		end
		return nil
	end
	function TLP2D.JointObject:getBody2()
		local _, bodyID = TLP2D.World.getJointBodies(self._world._worldID, self._jointID)
		if bodyID == 0 then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local body = bodies[i]
			if body._bodyID == bodyID and body:exists() then
				return body
			end
		end
		return nil
	end
	function TLP2D.JointObject:getAnchor1()
		return TLP2D.World.getJointAnchor1(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getAnchor2()
		return TLP2D.World.getJointAnchor2(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getCollideConnected()
		return TLP2D.World.getJointCollideConnected(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:setCollideConnected(collideConnected)
		return TLP2D.World.setJointCollideConnected(self._world._worldID, self._jointID, collideConnected)
	end
	function TLP2D.JointObject:getLimits()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Distance then
			return TLP2D.World.getDistanceJointLimits(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointLimits(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointLimits(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:setLimits(lower, upper)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Distance then
			return TLP2D.World.setDistanceJointLimits(worldID, jointID, lower, upper)
		elseif jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointLimits(worldID, jointID, lower, upper)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointLimits(worldID, jointID, lower, upper)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:isLimitEnabled()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointLimitEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointLimitEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Distance then
			return true
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limits", 2)
	end
	function TLP2D.JointObject:setLimitEnabled(enabled)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointLimitEnabled(worldID, jointID, enabled)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointLimitEnabled(worldID, jointID, enabled)
		end
		if jointType == TLP2D.Joint.Type.Distance then
			error("joint " .. tostring(jointID) .. " distance limits are always enabled; use setLimits", 2)
		end
		error("joint " .. tostring(jointID) .. " is a weld joint and has no limit switch", 2)
	end
	function TLP2D.JointObject:isMotorEnabled()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointMotorEnabled(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointMotorEnabled(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:setMotorEnabled(enabled)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointMotorEnabled(worldID, jointID, enabled)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointMotorEnabled(worldID, jointID, enabled)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:getMotor()
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.getRevoluteJointMotor(worldID, jointID)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.getPrismaticJointMotor(worldID, jointID)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:setMotor(speed, maxForceOrTorque)
		local worldID, jointID = self._world._worldID, self._jointID
		local jointType = TLP2D.World.getJointType(worldID, jointID)
		if jointType == TLP2D.Joint.Type.Revolute then
			return TLP2D.World.setRevoluteJointMotor(worldID, jointID, speed, maxForceOrTorque)
		elseif jointType == TLP2D.Joint.Type.Prismatic then
			return TLP2D.World.setPrismaticJointMotor(worldID, jointID, speed, maxForceOrTorque)
		end
		error("joint " .. tostring(jointID) .. " is not a motor joint", 2)
	end
	function TLP2D.JointObject:getAngle()
		return TLP2D.World.getRevoluteJointAngle(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getReferenceAngle()
		return TLP2D.World.getRevoluteJointReferenceAngle(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getTranslation()
		return TLP2D.World.getPrismaticJointTranslation(self._world._worldID, self._jointID)
	end
	function TLP2D.JointObject:getAxis()
		return TLP2D.World.getPrismaticJointAxis(self._world._worldID, self._jointID)
	end
	--#endregion

	--#region Body Object
	TLP2D.BodyObject = {}
	function TLP2D.BodyObject:getType()
		return TLP2D.World.getBodyType(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getPosition()
		return TLP2D.World.getBodyPosition(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setPosition(x, y)
		return TLP2D.World.setBodyPosition(self._world._worldID, self._bodyID, x, y)
	end
	function TLP2D.BodyObject:changePosition(dx, dy)
		return TLP2D.World.changeBodyPosition(self._world._worldID, self._bodyID, dx, dy)
	end
	function TLP2D.BodyObject:getVelocity()
		return TLP2D.World.getBodyVelocity(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setVelocity(vx, vy)
		return TLP2D.World.setBodyVelocity(self._world._worldID, self._bodyID, vx, vy)
	end
	function TLP2D.BodyObject:changeVelocity(dvx, dvy)
		return TLP2D.World.changeBodyVelocity(self._world._worldID, self._bodyID, dvx, dvy)
	end
	function TLP2D.BodyObject:getRotation()
		return TLP2D.World.getBodyRotation(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setRotation(rotation)
		return TLP2D.World.setBodyRotation(self._world._worldID, self._bodyID, rotation)
	end
	function TLP2D.BodyObject:changeRotation(deltaRotation)
		return TLP2D.World.changeBodyRotation(self._world._worldID, self._bodyID, deltaRotation)
	end
	function TLP2D.BodyObject:getAngularVelocity()
		return TLP2D.World.getBodyAngularVelocity(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setAngularVelocity(angularVelocity)
		return TLP2D.World.setBodyAngularVelocity(self._world._worldID, self._bodyID, angularVelocity)
	end
	function TLP2D.BodyObject:changeAngularVelocity(deltaAngularVelocity)
		return TLP2D.World.changeBodyAngularVelocity(self._world._worldID, self._bodyID, deltaAngularVelocity)
	end
	function TLP2D.BodyObject:applyForce(forceX, forceY)
		return TLP2D.World.applyForce(self._world._worldID, self._bodyID, forceX, forceY)
	end
	function TLP2D.BodyObject:applyTorque(torque)
		return TLP2D.World.applyTorque(self._world._worldID, self._bodyID, torque)
	end
	function TLP2D.BodyObject:applyForceAtPoint(forceX, forceY, pointX, pointY)
		return TLP2D.World.applyForceAtPoint(self._world._worldID, self._bodyID, forceX, forceY, pointX, pointY)
	end
	function TLP2D.BodyObject:applyImpulse(impulseX, impulseY)
		return TLP2D.World.applyImpulse(self._world._worldID, self._bodyID, impulseX, impulseY)
	end
	function TLP2D.BodyObject:applyAngularImpulse(impulse)
		return TLP2D.World.applyAngularImpulse(self._world._worldID, self._bodyID, impulse)
	end
	function TLP2D.BodyObject:applyImpulseAtPoint(impulseX, impulseY, pointX, pointY)
		return TLP2D.World.applyImpulseAtPoint(self._world._worldID, self._bodyID, impulseX, impulseY, pointX, pointY)
	end
	function TLP2D.BodyObject:clearForces()
		return TLP2D.World.clearBodyForces(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getForce()
		return TLP2D.World.getBodyForce(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getTorque()
		return TLP2D.World.getBodyTorque(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAABB()
		return TLP2D.World.getBodyAABB(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getMass()
		return TLP2D.World.getBodyMass(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAngularMass()
		return TLP2D.World.getBodyAngularMass(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getSleepTime()
		return TLP2D.World.getBodySleepTime(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getLinearDrag()
		return TLP2D.World.getBodyLinearDrag(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getAngularDrag()
		return TLP2D.World.getBodyAngularDrag(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getColliderIDs()
		return TLP2D.World.getBodyColliderIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getTriggerIDs()
		return TLP2D.World.getBodyTriggerIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getJointIDs()
		return TLP2D.World.getBodyJointIDs(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:isAwake()
		return TLP2D.World.isBodyAwake(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:wake()
		return TLP2D.World.wakeBody(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:sleep()
		return TLP2D.World.sleepBody(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:getCCD()
		return TLP2D.World.getBodyCCD(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setCCD(enabled)
		return TLP2D.World.setBodyCCD(self._world._worldID, self._bodyID, enabled)
	end
	function TLP2D.BodyObject:isSerializable()
		return TLP2D.World.getBodySerializable(self._world._worldID, self._bodyID)
	end
	function TLP2D.BodyObject:setSerializable(serializable)
		return TLP2D.World.setBodySerializable(self._world._worldID, self._bodyID, serializable)
	end
	function TLP2D.BodyObject:getID()
		return self._bodyID
	end
	function TLP2D.BodyObject:getWorld()
		return self._world
	end
	function TLP2D.BodyObject:exists()
		local bodyID = self._bodyID
		if bodyID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.hasBody(worldID, bodyID)
	end
	function TLP2D.BodyObject:delete()
		local bodyID = self._bodyID
		if bodyID == 0 then
			return false
		end
		self._bodyID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._bodies, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.hasBody(worldID, bodyID) then
				TLP2D.World.destroyBody(worldID, bodyID)
			end
			pruneDeadChildren(worldObject)
		end
		return true
	end
	function TLP2D.BodyObject:createCollider()
		local collider = newWorldCollider(self._world)
		collider:setBody(self)
		return collider
	end
	function TLP2D.BodyObject:createTrigger()
		local trigger = newWorldTrigger(self._world)
		trigger:setBody(self)
		return trigger
	end
	--#endregion

	--#region Collider Object
	TLP2D.ColliderObject = {}
	function TLP2D.ColliderObject:getShape()
		return TLP2D.World.getColliderShape(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShape(shape, shapeData)
		return TLP2D.World.setColliderShape(self._world._worldID, self._colliderID, shape, shapeData)
	end
	function TLP2D.ColliderObject:getShapeData()
		return TLP2D.World.getColliderShapeData(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeCircle(radius)
		return TLP2D.World.setColliderShapeCircle(self._world._worldID, self._colliderID, radius)
	end
	function TLP2D.ColliderObject:setShapeRectangle(width, height)
		return TLP2D.World.setColliderShapeRectangle(self._world._worldID, self._colliderID, width, height)
	end
	function TLP2D.ColliderObject:setShapePolygon(vertices)
		return TLP2D.World.setColliderShapePolygon(self._world._worldID, self._colliderID, vertices)
	end
	function TLP2D.ColliderObject:setShapePoint()
		return TLP2D.World.setColliderShapePoint(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeLine(x1, y1, x2, y2)
		return TLP2D.World.setColliderShapeLine(self._world._worldID, self._colliderID, x1, y1, x2, y2)
	end
	function TLP2D.ColliderObject:getRadius()
		return TLP2D.World.getColliderRadius(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getVertices()
		return TLP2D.World.getColliderVertices(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getPoint()
		return TLP2D.World.getColliderPoint(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getLineEndpoints()
		return TLP2D.World.getColliderLineEndpoints(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setShapeGrid(width, height, rows, cols, cells)
		return TLP2D.World.setColliderShapeGrid(
			self._world._worldID,
			self._colliderID,
			width,
			height,
			rows,
			cols,
			cells
		)
	end
	function TLP2D.ColliderObject:setShapePredefinedGrid(width, height, predefGrid)
		return TLP2D.World.setColliderShapePredefinedGrid(
			self._world._worldID,
			self._colliderID,
			width,
			height,
			predefGrid
		)
	end
	function TLP2D.ColliderObject:getGrid()
		return TLP2D.World.getColliderGrid(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getAABB()
		return TLP2D.World.getColliderAABB(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getMaterial()
		return TLP2D.World.getColliderMaterial(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setMaterial(material)
		return TLP2D.World.setColliderMaterial(self._world._worldID, self._colliderID, material)
	end
	function TLP2D.ColliderObject:getLayer()
		return TLP2D.World.getColliderLayer(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLayer(layerIDOrName)
		return TLP2D.World.setColliderLayer(self._world._worldID, self._colliderID, layerIDOrName)
	end
	function TLP2D.ColliderObject:getLayerMask()
		return TLP2D.World.getColliderLayerMask(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLayerMask(layerMask)
		return TLP2D.World.setColliderLayerMask(self._world._worldID, self._colliderID, layerMask)
	end
	function TLP2D.ColliderObject:getLocalPosition()
		return TLP2D.World.getColliderLocalPosition(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLocalPosition(x, y)
		return TLP2D.World.setColliderLocalPosition(self._world._worldID, self._colliderID, x, y)
	end
	function TLP2D.ColliderObject:getLocalRotation()
		return TLP2D.World.getColliderLocalRotation(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setLocalRotation(rotation)
		return TLP2D.World.setColliderLocalRotation(self._world._worldID, self._colliderID, rotation)
	end
	function TLP2D.ColliderObject:isSerializable()
		return TLP2D.World.getColliderSerializable(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:setSerializable(serializable)
		return TLP2D.World.setColliderSerializable(self._world._worldID, self._colliderID, serializable)
	end
	function TLP2D.ColliderObject:getRadiusOrVertices()
		return TLP2D.World.getColliderShapeRadiusOrVertices(self._world._worldID, self._colliderID)
	end
	function TLP2D.ColliderObject:getID()
		return self._colliderID
	end
	function TLP2D.ColliderObject:getWorld()
		return self._world
	end
	function TLP2D.ColliderObject:exists()
		local colliderID = self._colliderID
		if colliderID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.containsCollider(worldID, colliderID)
	end
	function TLP2D.ColliderObject:delete()
		local colliderID = self._colliderID
		if colliderID == 0 then
			return false
		end
		self._colliderID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._colliders, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.containsCollider(worldID, colliderID) then
				TLP2D.World.destroyCollider(worldID, colliderID)
			end
		end
		return true
	end
	function TLP2D.ColliderObject:getBody()
		local bodyID = TLP2D.World.getColliderBody(self._world._worldID, self._colliderID)
		if bodyID == nil then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local bodyObject = bodies[i]
			if bodyObject._bodyID == bodyID and bodyObject:exists() then
				return bodyObject
			end
		end
		return nil
	end
	function TLP2D.ColliderObject:setBody(bodyObject, localX, localY, localRotation)
		local bodyID = nil
		if bodyObject ~= nil then
			if type(bodyObject) ~= "table" or bodyObject._world ~= self._world then
				error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 2)
			end
			bodyID = bodyObject._bodyID
			if bodyID == 0 then
				bodyID = nil
			end
		end
		TLP2D.World.setColliderBody(self._world._worldID, self._colliderID, bodyID, localX, localY, localRotation)
	end
	--#endregion

	--#region Trigger Object
	TLP2D.TriggerObject = {}
	function TLP2D.TriggerObject:getShape()
		return TLP2D.World.getTriggerShape(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShape(shape, shapeData)
		return TLP2D.World.setTriggerShape(self._world._worldID, self._triggerID, shape, shapeData)
	end
	function TLP2D.TriggerObject:getShapeData()
		return TLP2D.World.getTriggerShapeData(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeCircle(radius)
		return TLP2D.World.setTriggerShapeCircle(self._world._worldID, self._triggerID, radius)
	end
	function TLP2D.TriggerObject:setShapeRectangle(width, height)
		return TLP2D.World.setTriggerShapeRectangle(self._world._worldID, self._triggerID, width, height)
	end
	function TLP2D.TriggerObject:setShapePolygon(vertices)
		return TLP2D.World.setTriggerShapePolygon(self._world._worldID, self._triggerID, vertices)
	end
	function TLP2D.TriggerObject:setShapePoint()
		return TLP2D.World.setTriggerShapePoint(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeLine(x1, y1, x2, y2)
		return TLP2D.World.setTriggerShapeLine(self._world._worldID, self._triggerID, x1, y1, x2, y2)
	end
	function TLP2D.TriggerObject:getRadius()
		return TLP2D.World.getTriggerRadius(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getVertices()
		return TLP2D.World.getTriggerVertices(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getPoint()
		return TLP2D.World.getTriggerPoint(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getLineEndpoints()
		return TLP2D.World.getTriggerLineEndpoints(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setShapeGrid(width, height, rows, cols, cells)
		return TLP2D.World.setTriggerShapeGrid(self._world._worldID, self._triggerID, width, height, rows, cols, cells)
	end
	function TLP2D.TriggerObject:setShapePredefinedGrid(width, height, predefGrid)
		return TLP2D.World.setTriggerShapePredefinedGrid(
			self._world._worldID,
			self._triggerID,
			width,
			height,
			predefGrid
		)
	end
	function TLP2D.TriggerObject:getGrid()
		return TLP2D.World.getTriggerGrid(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getAABB()
		return TLP2D.World.getTriggerAABB(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getLayer()
		return TLP2D.World.getTriggerLayer(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLayer(layerIDOrName)
		return TLP2D.World.setTriggerLayer(self._world._worldID, self._triggerID, layerIDOrName)
	end
	function TLP2D.TriggerObject:getLayerMask()
		return TLP2D.World.getTriggerLayerMask(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLayerMask(layerMask)
		return TLP2D.World.setTriggerLayerMask(self._world._worldID, self._triggerID, layerMask)
	end
	function TLP2D.TriggerObject:getLocalPosition()
		return TLP2D.World.getTriggerLocalPosition(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLocalPosition(x, y)
		return TLP2D.World.setTriggerLocalPosition(self._world._worldID, self._triggerID, x, y)
	end
	function TLP2D.TriggerObject:getLocalRotation()
		return TLP2D.World.getTriggerLocalRotation(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setLocalRotation(rotation)
		return TLP2D.World.setTriggerLocalRotation(self._world._worldID, self._triggerID, rotation)
	end
	function TLP2D.TriggerObject:isSerializable()
		return TLP2D.World.getTriggerSerializable(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:setSerializable(serializable)
		return TLP2D.World.setTriggerSerializable(self._world._worldID, self._triggerID, serializable)
	end
	function TLP2D.TriggerObject:getRadiusOrVertices()
		return TLP2D.World.getTriggerShapeRadiusOrVertices(self._world._worldID, self._triggerID)
	end
	function TLP2D.TriggerObject:getID()
		return self._triggerID
	end
	function TLP2D.TriggerObject:getWorld()
		return self._world
	end
	function TLP2D.TriggerObject:exists()
		local triggerID = self._triggerID
		if triggerID == 0 then
			return false
		end
		local worldObject = self._world
		if not worldObject then
			return false
		end
		local worldID = worldObject._worldID
		if worldID == 0 or not TLP2D.World.exists(worldID) then
			return false
		end
		return TLP2D.World.containsTrigger(worldID, triggerID)
	end
	function TLP2D.TriggerObject:delete()
		local triggerID = self._triggerID
		if triggerID == 0 then
			return false
		end
		self._triggerID = 0
		local worldObject = self._world
		if worldObject then
			removeWrapper(worldObject._triggers, self)
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.containsTrigger(worldID, triggerID) then
				TLP2D.World.destroyTrigger(worldID, triggerID)
			end
		end
		return true
	end
	function TLP2D.TriggerObject:getBody()
		local bodyID = TLP2D.World.getTriggerBody(self._world._worldID, self._triggerID)
		if bodyID == nil then
			return nil
		end
		local bodies = self._world._bodies
		for i = 1, #bodies do
			local bodyObject = bodies[i]
			if bodyObject._bodyID == bodyID and bodyObject:exists() then
				return bodyObject
			end
		end
		return nil
	end
	function TLP2D.TriggerObject:setBody(bodyObject, localX, localY, localRotation)
		local bodyID = nil
		if bodyObject ~= nil then
			if type(bodyObject) ~= "table" or bodyObject._world ~= self._world then
				error("bad argument #1 'bodyObject': BodyObject of the same world or nil expected", 2)
			end
			bodyID = bodyObject._bodyID
			if bodyID == 0 then
				bodyID = nil
			end
		end
		TLP2D.World.setTriggerBody(self._world._worldID, self._triggerID, bodyID, localX, localY, localRotation)
	end
	--#endregion
end

--#endregion

return TLP2D
