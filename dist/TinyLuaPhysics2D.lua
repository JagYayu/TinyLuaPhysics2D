-- TinyLuaPhysics2D v0.6.1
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
-- Material, Shape, Body, Serializer, World and optional Object Oriented API.
---@class TLP2D
local TLP2D = {}

-- Private implementation namespace shared by the source parts. Functions stored
-- here are never exported as public members of a TLP2D module.
local physicsInternal = {}

--- Semantic version of the library.
---@type string
TLP2D.version = "0.6.1"

--#region Public type definitions

--- Identifier of a physics world. Zero is reserved for deleted/invalid
--- object-oriented wrappers and never identifies a live world.
---@alias TLP2D.WorldID integer

--- Identifier of a body inside one world. Body IDs are positive and
--- monotonic within a world; zero marks an invalid/deleted OO wrapper.
---@alias TLP2D.BodyID integer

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
---@field normalImpulse number Accumulated normal impulse from the last step.
---@field tangentImpulse number Accumulated friction/tangent impulse from the last step.

--- Fresh persistent-contact snapshot returned by World.getContacts().
---@class TLP2D.ContactSnapshot
---@field bodyID1 TLP2D.BodyID Lower body ID (canonical contact order bodyID1 < bodyID2).
---@field bodyID2 TLP2D.BodyID Higher body ID.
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
				parts[count] = "[" .. utilsEncodeNumber(key) .. "]=" .. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
			end
			for i = 1, #stringKeys do
				local key = stringKeys[i]
				count = count + 1
				parts[count] = "[" .. utilsEncodeString(key) .. "]=" .. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
			end
			for i = 1, #booleanKeys do
				local key = booleanKeys[i]
				count = count + 1
				parts[count] = "[" .. (key and "true" or "false") .. "]=" .. utilsEncodeLiteralImpl(value[key], depth + 1, stack)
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
	return 2 * ((node.maxX - node.minX) + (node.maxY - node.minY))
end

local function dynNodeUnionPerimeter(node, minX, minY, maxX, maxY)
	local uMinX = node.minX < minX and node.minX or minX
	local uMinY = node.minY < minY and node.minY or minY
	local uMaxX = node.maxX > maxX and node.maxX or maxX
	local uMaxY = node.maxY > maxY and node.maxY or maxY
	return 2 * ((uMaxX - uMinX) + (uMaxY - uMinY))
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
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) - dynNodePerimeter(left) + inheritanceCost
		else
			costLeft = dynNodeUnionPerimeter(left, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) + inheritanceCost
		end
		local costRight
		if right.left then
			costRight = dynNodeUnionPerimeter(right, leaf.minX, leaf.minY, leaf.maxX, leaf.maxY) - dynNodePerimeter(right) + inheritanceCost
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
			string_format("bad argument #%d '%s': positive integer expected got %s", argIndex, argName, tostring(maximumCells)),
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
		_gridMap = {},
	}
	return setmetatable(spatialHashMap, spatialHashMapMetatable)
end

--- Remove all elements and grid buckets. Element IDs stay monotonic so stale
--- identifiers can never refer to newly added elements.
function TLP2D.SpatialHashMap:clearElements()
	-- IDs stay monotonic so old IDs/iterators never alias newly inserted elements.
	self._elements = {}
	self._gridMap = {}
end

--- Remove empty grid buckets left in the internal cell map.
function TLP2D.SpatialHashMap:clearCaches()
	for hashKey, grid in pairs(self._gridMap) do
		if not grid.list[1] then
			self._gridMap[hashKey] = nil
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

local function spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local invGridSize = self._invGridSize
	local minGridX = math_floor(minX * invGridSize)
	local minGridY = math_floor(minY * invGridSize)
	local maxGridX = math_floor(maxX * invGridSize)
	local maxGridY = math_floor(maxY * invGridSize)
	local width = maxGridX - minGridX + 1
	local height = maxGridY - minGridY + 1
	if width <= 0 or height <= 0 or not isNumber(width) or not isNumber(height) or width * height > self._maximumCells then
		error("argument bounds span too many spatial hash cells", 0)
	end
	return minGridX, minGridY, maxGridX, maxGridY
end

local function spatialHashMapEmplaceElement(self, elementID, element, minX, minY, maxX, maxY)
	minX, minY, maxX, maxY = spatialHashMapValidateBounds(minX, minY, maxX, maxY, 2)
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local hashKeyList = element.hashKeyList
	local hashKeySet = element.hashKeySet
	local gridMap = self._gridMap

	element.minX, element.minY, element.maxX, element.maxY = minX, minY, maxX, maxY

	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local hashKey = self:hashGrid(gx, gy)
			if not hashKeySet[hashKey] then
				local index = #hashKeyList + 1
				hashKeyList[index] = hashKey
				hashKeySet[hashKey] = index
				local grid = gridMap[hashKey]
				if not grid then
					grid = { list = {}, set = {} }
					gridMap[hashKey] = grid
				end
				local listIndex = #grid.list + 1
				grid.list[listIndex] = element
				grid.set[elementID] = listIndex
			end
		end
	end
end

local function spatialHashMapEraseElement(self, elementID, element)
	local gridMap = self._gridMap
	local hashKeyList = element.hashKeyList

	for i = #hashKeyList, 1, -1 do
		local hashKey = hashKeyList[i]
		local grid = gridMap[hashKey]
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
				gridMap[hashKey] = nil
			end
		end
		hashKeyList[i] = nil
	end

	element.hashKeySet = {}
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
		hashKeyList = {},
		hashKeySet = {},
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
	local hashKey = self:hashGrid(gridX, gridY)
	local grid = self._gridMap[hashKey]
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
	local hashKey = self:hashGrid(gridX, gridY)
	local grid = self._gridMap[hashKey]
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
	local gridMap = self._gridMap
	local seen = {}
	local results = {}
	local resultCount = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local grid = gridMap[self:hashGrid(gx, gy)]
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
	local minGridX, minGridY, maxGridX, maxGridY = spatialHashMapGetCellRange(self, minX, minY, maxX, maxY)
	local gridMap = self._gridMap
	local stamp = scratch.stamp + 1
	scratch.stamp = stamp
	local seen = scratch.seen
	local count = 0
	for gy = minGridY, maxGridY do
		for gx = minGridX, maxGridX do
			local grid = gridMap[self:hashGrid(gx, gy)]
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
	self._gridMap = {}
	for _, element in pairs(self._elements) do
		element.hashKeyList = {}
		element.hashKeySet = {}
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
		area2 = area2 + (vertex1[1] * vertex2[2] - vertex1[2] * vertex2[1])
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
					if math_abs(overlap - bestDepth) <= tolerance and math_abs(axisX * preferredX + axisY * preferredY) > math_abs(bestAxisX * preferredX + bestAxisY * preferredY) then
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
		local pointX, pointY, sqDist = TLP2D_Vector_findClosestPointToSegment(
			x,
			y,
			vertex1[1],
			vertex1[2],
			vertex2[1],
			vertex2[2]
		)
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
	return radius - distance, (circleX - closestX) / distance, (circleY - closestY) / distance, edgeIndex, closestX, closestY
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
	local depth, normalX, normalY, edgeIndex, closestX, closestY = collisionCircleWithPolygon(vertices, circleX, circleY, radius)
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
		local separation, normalX, normalY = physicsInternal.polygonFaceSeparation(
			vertices1,
			count1,
			edgeIndex,
			winding1,
			vertices2,
			count2
		)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = separation, 1, edgeIndex, normalX, normalY
			end
		end
	end
	for edgeIndex = 1, count2 do
		local separation, normalX, normalY = physicsInternal.polygonFaceSeparation(
			vertices2,
			count2,
			edgeIndex,
			winding2,
			vertices1,
			count1
		)
		if separation then
			if separation >= 0 then
				return false
			end
			if separation > bestSeparation then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = separation, 2, edgeIndex, normalX, normalY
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
			if prevSeparation and prevSeparation < 0 and prevSeparation >= bestSeparation - physicsInternal.axisHysteresis then
				bestSeparation, bestSide, bestEdge, bestNormalX, bestNormalY = prevSeparation, previousSide, previousEdge, prevNX, prevNY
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
		local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(otherVertices, otherCount, edgeIndex, otherWinding)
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
			local normalX, normalY, valid = physicsInternal.polygonEdgeNormal(otherVertices, otherCount, previousIncidentEdge, otherWinding)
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

local function materialValidate(name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)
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

--- Set the default material used for new bodies. Also synchronizes
--- TLP2D.Body.DefaultMaterial when the Body module exists.
---@param materialIDOrName TLP2D.MaterialRef Material ID, name or record table.
---@return TLP2D.MaterialID defaultMaterialID ID of the new default material.
function TLP2D.Material.setDefaultMaterial(materialIDOrName)
	local materialData = materialGetOrError(materialIDOrName)
	materialDefault = materialData
	if TLP2D.Body then
		TLP2D.Body.DefaultMaterial = materialData.id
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
--- TLP2D.Body.DefaultMaterial becomes 0. New bodies can still be created and
--- report material ID 0 (meaning "no material"), but simulating a world that
--- contains a body without a registered material raises an error until a
--- material is assigned with TLP2D.World.setBodyMaterial or a new default is
--- registered with Material.register + Material.setDefaultMaterial. IDs
--- restart from 1; existing body material IDs are not remapped.
---@param withoutDefaultMaterials? boolean True to leave the registry empty.
function TLP2D.Material.reset(withoutDefaultMaterials)
	if withoutDefaultMaterials ~= nil and type(withoutDefaultMaterials) ~= "boolean" then
		error(
			"bad argument #1 'withoutDefaultMaterials': boolean expected got " .. type(withoutDefaultMaterials),
			2
		)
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

	if TLP2D.Body then
		TLP2D.Body.DefaultMaterial = materialDefault and materialDefault.id or 0
	end
end

TLP2D.Material.reset()

--#endregion

--#region Shape

--- Shape type enum and predefined-polygon registry. Polygon inputs must be
--- convex, non-degenerate and are normalized to counter-clockwise order.
TLP2D.Shape = {}

--- Shape type identifiers stored on bodies.
---@enum TLP2D.BodyShape
TLP2D.Shape.Type = {
	None = 0, -- no collision shape
	Circle = 1, -- circle with radius stored in shape data
	Rectangle = 2, -- rectangle with {width, height} shape data
	Polygon = 3, -- convex local-space vertex list
}

local TLP2D_Shape_Type_None = TLP2D.Shape.Type.None
local TLP2D_Shape_Type_Circle = TLP2D.Shape.Type.Circle
local TLP2D_Shape_Type_Rectangle = TLP2D.Shape.Type.Rectangle
local TLP2D_Shape_Type_Polygon = TLP2D.Shape.Type.Polygon

local shapePredefinedPolygons = {}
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
		error(string_format("bad argument #%d '%s': polygon vertices number must be at least 3", argIndex, argName), level)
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
		if cross * windingSign < -polygonEpsilon then
			error(
				string_format("bad argument #%d '%s': polygon must be convex and have no self-intersections", argIndex, argName),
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
	shapePredefinedPolygons = {}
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
		string_format(
			"bad argument #1 'predefPolygon': predefined polygon %s does not exist",
			tostring(predefPolygon)
		),
		2
	)
end

--#endregion
--#region Body

--- Body type enum and the active default material field. Bodies are created
--- via TLP2D.World (or WorldObject) and are identified by positive body IDs.
TLP2D.Body = {}

local BODY_DATA_ID = 1
local BODY_DATA_TYPE = 2
local BODY_DATA_POSITION_X = 3
local BODY_DATA_POSITION_Y = 4
local BODY_DATA_LINEAR_VELOCITY_X = 5
local BODY_DATA_LINEAR_VELOCITY_Y = 6
local BODY_DATA_ROTATION = 7
local BODY_DATA_ANGULAR_VELOCITY = 8
local BODY_DATA_MATERIAL = 9
local BODY_DATA_SHAPE = 10
local BODY_DATA_SHAPE_DATA = 11

--- Body simulation type identifiers.
---@enum TLP2D.BodyType
TLP2D.Body.Type = {
	Static = 1, -- infinite mass, never moves, participates in collisions
	Kinematic = 2, -- infinite mass, follows prescribed velocity/angular velocity
	Dynamic = 3, -- finite mass, affected by gravity, drag, collisions and boundary
}
local TLP2D_Body_Type_Static = TLP2D.Body.Type.Static
local TLP2D_Body_Type_Kinematic = TLP2D.Body.Type.Kinematic
local TLP2D_Body_Type_Dynamic = TLP2D.Body.Type.Dynamic

--- ID of the active default material. Kept in sync by
--- TLP2D.Material.setDefaultMaterial() and TLP2D.Material.reset(). Zero means
--- no default material (after Material.reset(true)); bodies created in that
--- state have material ID 0 and must be assigned a material before simulation.
---@type TLP2D.MaterialID
TLP2D.Body.DefaultMaterial = materialDefault and materialDefault.id or 0

local function TLP2D_Body_create(bodyID, bodyType, materialID, shape, shapeData)
	local bodyData = {
		bodyID,
		bodyType,
		0,
		0,
		0,
		0,
		0,
		0,
		materialID,
		shape,
		shapeData,
	}
	local bodyCache = {
		needUpdateTransform = true,
		transformedVertices = {},
		transformedAABB = { 0, 0, 0, 0 },
		needUpdateMass = true,
		mass = 0,
		invMass = 0,
		needUpdateAngularMass = true,
		angularMass = 0,
		invAngularMass = 0,
		spatialHashMapElementID = nil,
		treeElementID = nil,
		broadphasePlacement = 0,
		spatialHashDirty = false,
		awake = true,
		sleepTime = 0,
		islandParent = bodyID,
		islandRank = 1,
		islandAwake = false,
		islandCanSleep = false,
		islandMinSleep = 0,
		sleepBlocked = false,
		broadphaseActive = false,
		positionCorrectionMagnitude = 0,
	}
	return bodyData, bodyCache
end

local function bodyMaterial(bodyData)
	return materials[bodyData[BODY_DATA_MATERIAL]]
end

local function bodyResetTransformedVertices(vertices)
	for i = #vertices, 1, -1 do
		vertices[i] = nil
	end
end

local function bodyUpdatePolygonTransformedAABBCache(aabb, vertices, count)
	if count == nil then
		count = #vertices
	end
	if count <= 0 then
		aabb[1], aabb[2], aabb[3], aabb[4] = 0, 0, 0, 0
		return
	end
	local minX = math_huge
	local minY = math_huge
	local maxX = -math_huge
	local maxY = -math_huge
	for i = 1, count do
		local vertex = vertices[i]
		local x = vertex[1]
		local y = vertex[2]
		if x < minX then
			minX = x
		end
		if x > maxX then
			maxX = x
		end
		if y < minY then
			minY = y
		end
		if y > maxY then
			maxY = y
		end
	end
	aabb[1], aabb[2], aabb[3], aabb[4] = minX, minY, maxX, maxY
end

local function bodyUpdateCircleTransform(bodyData, bodyCache)
	bodyResetTransformedVertices(bodyCache.transformedVertices)
	local aabb = bodyCache.transformedAABB
	local positionX = bodyData[BODY_DATA_POSITION_X]
	local positionY = bodyData[BODY_DATA_POSITION_Y]
	local radius = bodyData[BODY_DATA_SHAPE_DATA]
	if not isNumber(radius) or radius < 0 then
		radius = 0
	end
	aabb[1] = positionX - radius
	aabb[2] = positionY - radius
	aabb[3] = positionX + radius
	aabb[4] = positionY + radius
end

local function bodyUpdateRectangleTransform(bodyData, bodyCache)
	local vertices = bodyCache.transformedVertices
	for i = #vertices, 5, -1 do
		vertices[i] = nil
	end
	for i = 1, 4 do
		if not vertices[i] then
			vertices[i] = { 0, 0 }
		end
	end
	local positionX = bodyData[BODY_DATA_POSITION_X]
	local positionY = bodyData[BODY_DATA_POSITION_Y]
	local rotation = bodyData[BODY_DATA_ROTATION]
	local cos, sin = math_cos(rotation), math_sin(rotation)
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	local width = type(shapeData) == "table" and shapeData[1] or 0
	local height = type(shapeData) == "table" and shapeData[2] or 0
	if not isNumber(width) then
		width = 0
	end
	if not isNumber(height) then
		height = 0
	end
	local halfWidth = width * 0.5
	local halfHeight = height * 0.5
	local signsX = { 1, -1, -1, 1 }
	local signsY = { 1, 1, -1, -1 }
	for i = 1, 4 do
		local localX = signsX[i] * halfWidth
		local localY = signsY[i] * halfHeight
		local vertex = vertices[i]
		vertex[1] = positionX + localX * cos - localY * sin
		vertex[2] = positionY + localX * sin + localY * cos
	end
	bodyUpdatePolygonTransformedAABBCache(bodyCache.transformedAABB, vertices, 4)
end

local function bodyUpdatePolygonTransform(bodyData, bodyCache)
	local vertices = bodyCache.transformedVertices
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	local count = type(shapeData) == "table" and #shapeData or 0
	for i = #vertices, count + 1, -1 do
		vertices[i] = nil
	end
	local positionX = bodyData[BODY_DATA_POSITION_X]
	local positionY = bodyData[BODY_DATA_POSITION_Y]
	local rotation = bodyData[BODY_DATA_ROTATION]
	local cos, sin = math_cos(rotation), math_sin(rotation)
	for i = 1, count do
		local localVertex = shapeData[i]
		local x = localVertex[1]
		local y = localVertex[2]
		local vertex = vertices[i]
		if not vertex then
			vertex = { 0, 0 }
			vertices[i] = vertex
		end
		vertex[1] = positionX + x * cos - y * sin
		vertex[2] = positionY + x * sin + y * cos
		vertices[i] = vertex
	end
	bodyUpdatePolygonTransformedAABBCache(bodyCache.transformedAABB, vertices, count)
end

local bodyUpdateTransformFunctions = {
	bodyUpdateCircleTransform, -- Circle
	bodyUpdateRectangleTransform, -- Rectangle
	bodyUpdatePolygonTransform, -- Polygon
}

local function bodyUpdateTransform(bodyData, bodyCache)
	bodyCache.needUpdateTransform = false
	local updateTransform = bodyUpdateTransformFunctions[bodyData[BODY_DATA_SHAPE]]
	if updateTransform then
		updateTransform(bodyData, bodyCache)
	else
		bodyResetTransformedVertices(bodyCache.transformedVertices)
		local aabb = bodyCache.transformedAABB
		aabb[1], aabb[2], aabb[3], aabb[4] = 0, 0, 0, 0
	end
end

local function TLP2D_Body_getTransformedVertices(bodyData, bodyCache)
	if bodyCache.needUpdateTransform then
		bodyUpdateTransform(bodyData, bodyCache)
	end
	return bodyCache.transformedVertices
end

local function TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
	if bodyCache.needUpdateTransform then
		bodyUpdateTransform(bodyData, bodyCache)
	end
	return bodyCache.transformedAABB
end

--- True when the body has a valid, collidable shape. Empty polygon/polygon
--- with fewer than 3 vertices and shape None return false.
local function bodyHasCollisionShape(bodyData)
	local shape = bodyData[BODY_DATA_SHAPE]
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	if shape == TLP2D_Shape_Type_Circle then
		return isNumber(shapeData) and shapeData > 0
	elseif shape == TLP2D_Shape_Type_Rectangle then
		return type(shapeData) == "table"
			and isNumber(shapeData[1])
			and shapeData[1] > 0
			and isNumber(shapeData[2])
			and shapeData[2] > 0
	elseif shape == TLP2D_Shape_Type_Polygon then
		return type(shapeData) == "table" and #shapeData >= 3
	end
	return false
end

local function bodyClearMassCache(bodyCache)
	bodyCache.mass = 0
	bodyCache.invMass = 0
	bodyCache.needUpdateMass = false
	bodyCache.angularMass = 0
	bodyCache.invAngularMass = 0
	bodyCache.needUpdateAngularMass = false
end

local function bodyUpdateMassCircleShape(bodyData, bodyCache)
	local radius = bodyData[BODY_DATA_SHAPE_DATA]
	if not isNumber(radius) or radius <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	local density = bodyMaterial(bodyData).density
	if not isNumber(density) or density <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	local mass = math_pi * radius * radius * density
	if not isNumber(mass) or mass <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	bodyCache.mass = mass
	bodyCache.invMass = 1 / mass
end

local function bodyUpdateMassRectangleShape(bodyData, bodyCache)
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	if type(shapeData) ~= "table" then
		bodyClearMassCache(bodyCache)
		return
	end
	local width, height = shapeData[1], shapeData[2]
	if not isNumber(width) or not isNumber(height) or width <= 0 or height <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	local density = bodyMaterial(bodyData).density
	if not isNumber(density) or density <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	local mass = width * height * density
	if not isNumber(mass) or mass <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	bodyCache.mass = mass
	bodyCache.invMass = 1 / mass
end

local function bodyUpdateMassPolygonShape(bodyData, bodyCache)
	local vertices = bodyData[BODY_DATA_SHAPE_DATA]
	if type(vertices) ~= "table" or #vertices < 3 then
		bodyClearMassCache(bodyCache)
		return
	end
	local area = math_abs(collisionPolygonArea2(vertices)) * 0.5
	local density = bodyMaterial(bodyData).density
	if not isNumber(area) or area <= epsilon or not isNumber(density) or density <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	local mass = area * density
	if not isNumber(mass) or mass <= 0 then
		bodyClearMassCache(bodyCache)
		return
	end
	bodyCache.mass = mass
	bodyCache.invMass = 1 / mass
end

local bodyUpdateMassFunctions = {
	bodyUpdateMassCircleShape, -- Circle
	bodyUpdateMassRectangleShape, -- Rectangle
	bodyUpdateMassPolygonShape, -- Polygon
}

local function bodyUpdateMass(bodyData, bodyCache)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		bodyCache.mass = 0
		bodyCache.invMass = 0
		return
	end
	local func = bodyUpdateMassFunctions[bodyData[BODY_DATA_SHAPE]]
	if func then
		if not bodyMaterial(bodyData) then
			error(
				string_format(
					"body %s has no material; assign one with World.setBodyMaterial before using its mass",
					tostring(bodyData[BODY_DATA_ID])
				),
				0
			)
		end
		func(bodyData, bodyCache)
	else
		bodyCache.mass = 0
		bodyCache.invMass = 0
	end
end

local function TLP2D_Body_getMass(bodyData, bodyCache)
	if bodyCache.needUpdateMass then
		-- Update before clearing the dirty flag: if the update raises (for example
		-- a dynamic shaped body without a material), the cache must stay dirty
		-- so a later call retries instead of returning stale zeros.
		bodyUpdateMass(bodyData, bodyCache)
		bodyCache.needUpdateMass = false
		bodyCache.needUpdateAngularMass = true
	end
	return bodyCache.mass, bodyCache.invMass
end

local function bodyUpdateAngularMassCircleShape(bodyData, bodyCache)
	local mass = TLP2D_Body_getMass(bodyData, bodyCache)
	local radius = bodyData[BODY_DATA_SHAPE_DATA]
	if mass <= 0 or not isNumber(radius) or radius <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	local angularMass = 0.5 * mass * radius * radius
	if not isNumber(angularMass) or angularMass <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	bodyCache.angularMass = angularMass
	bodyCache.invAngularMass = 1 / angularMass
end

local function bodyUpdateAngularMassRectangleShape(bodyData, bodyCache)
	local mass = TLP2D_Body_getMass(bodyData, bodyCache)
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	if type(shapeData) ~= "table" then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	local width, height = shapeData[1], shapeData[2]
	if mass <= 0 or not isNumber(width) or not isNumber(height) or width <= 0 or height <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	local angularMass = (1 / 12) * mass * (width * width + height * height)
	if not isNumber(angularMass) or angularMass <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	bodyCache.angularMass = angularMass
	bodyCache.invAngularMass = 1 / angularMass
end

local function bodyUpdateAngularMassPolygonShape(bodyData, bodyCache)
	local mass = TLP2D_Body_getMass(bodyData, bodyCache)
	local vertices = bodyData[BODY_DATA_SHAPE_DATA]
	local count = type(vertices) == "table" and #vertices or 0
	if count < 3 or mass <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	local area2 = 0
	local inertiaAboutOrigin = 0
	for i = 1, count do
		local j = i == count and 1 or i + 1
		local xi, yi = vertices[i][1], vertices[i][2]
		local xj, yj = vertices[j][1], vertices[j][2]
		local cross = xi * yj - xj * yi
		area2 = area2 + cross
		inertiaAboutOrigin = inertiaAboutOrigin
			+ cross
				* (
					xi * xi + xi * xj + xj * xj
					+ yi * yi + yi * yj + yj * yj
				)
	end
	local area = math_abs(area2) * 0.5
	if not isNumber(area) or area <= epsilon or not isNumber(inertiaAboutOrigin) then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	-- Density = mass / area. The area moment of inertia about the body origin
	-- is |sum| / 12. The solver rotates around the body origin (position).
	local angularMass = (mass / area) * (math_abs(inertiaAboutOrigin) / 12)
	if not isNumber(angularMass) or angularMass <= 0 then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	bodyCache.angularMass = angularMass
	bodyCache.invAngularMass = 1 / angularMass
end

local bodyUpdateAngularMassFunctions = {
	bodyUpdateAngularMassCircleShape, -- Circle
	bodyUpdateAngularMassRectangleShape, -- Rectangle
	bodyUpdateAngularMassPolygonShape, -- Polygon
}

local function bodyUpdateAngularMass(bodyData, bodyCache)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
		return
	end
	local func = bodyUpdateAngularMassFunctions[bodyData[BODY_DATA_SHAPE]]
	if func then
		func(bodyData, bodyCache)
	else
		bodyCache.angularMass = 0
		bodyCache.invAngularMass = 0
	end
end

local function TLP2D_Body_getAngularMass(bodyData, bodyCache)
	if bodyCache.needUpdateAngularMass then
		-- Make sure mass is fresh before clearing the angular dirty flag, so
		-- getMass does not mark angular mass dirty again during this update.
		if bodyCache.needUpdateMass then
			TLP2D_Body_getMass(bodyData, bodyCache)
		end
		bodyUpdateAngularMass(bodyData, bodyCache)
		bodyCache.needUpdateAngularMass = false
	end
	return bodyCache.angularMass, bodyCache.invAngularMass
end

local function TLP2D_Body_update(bodyData, bodyCache, deltaTime)
	local bodyType = bodyData[BODY_DATA_TYPE]

	if bodyType == TLP2D_Body_Type_Static then
		return
	end

	local needUpdateTransform = false

	if bodyType == TLP2D_Body_Type_Kinematic then
		-- Kinematic bodies follow their prescribed velocity exactly. They are
		-- never damped, accelerated by gravity, or deflected by collisions.
		local lvx = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local lvy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		if lvx ~= 0 or lvy ~= 0 then
			bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + lvx * deltaTime
			bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + lvy * deltaTime
			needUpdateTransform = true
		end
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		if angularVelocity ~= 0 then
			bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + angularVelocity * deltaTime
			needUpdateTransform = true
		end
	else
		-- Dynamic bodies: apply material drag and integrate.
		local material = bodyMaterial(bodyData)
		local lvx = bodyData[BODY_DATA_LINEAR_VELOCITY_X]
		local lvy = bodyData[BODY_DATA_LINEAR_VELOCITY_Y]
		if lvx ~= 0 or lvy ~= 0 then
			local drag = math_exp(-(material.linearDrag or 0) * deltaTime)
			lvx = lvx * drag
			lvy = lvy * drag
			bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + lvx * deltaTime
			bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + lvy * deltaTime
			bodyData[BODY_DATA_LINEAR_VELOCITY_X] = lvx
			bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = lvy
			needUpdateTransform = true
		end
		local angularVelocity = bodyData[BODY_DATA_ANGULAR_VELOCITY]
		if angularVelocity ~= 0 then
			local angularDrag = math_exp(-(material.angularDrag or 0) * deltaTime)
			angularVelocity = angularVelocity * angularDrag
			bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + angularVelocity * deltaTime
			bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
			needUpdateTransform = true
		end
	end

	if needUpdateTransform then
		bodyCache.needUpdateTransform = true
		bodyCache.spatialHashDirty = true
	end
end

--- Friction combination is order independent: the highest-priority combine mode
--- among both materials decides (Multiply > Maximum > Minimum > Average).
local function bodyGetCombinedFrictions(bodyData1, bodyData2)
	local material1 = bodyMaterial(bodyData1)
	local material2 = bodyMaterial(bodyData2)
	local combine = material1.frictionCombine
	if material2.frictionCombine > combine then
		combine = material2.frictionCombine
	end
	if combine == TLP2D_Material_FrictionCombine_Average then
		return (material1.staticFriction + material2.staticFriction) * 0.5, (material1.dynamicFriction + material2.dynamicFriction) * 0.5
	elseif combine == TLP2D_Material_FrictionCombine_Minimum then
		return math_min(material1.staticFriction, material2.staticFriction), math_min(material1.dynamicFriction, material2.dynamicFriction)
	elseif combine == TLP2D_Material_FrictionCombine_Maximum then
		return math_max(material1.staticFriction, material2.staticFriction), math_max(material1.dynamicFriction, material2.dynamicFriction)
	elseif combine == TLP2D_Material_FrictionCombine_Multiply then
		return material1.staticFriction * material2.staticFriction, material1.dynamicFriction * material2.dynamicFriction
	end
	return 0, 0
end

local function bodyGetCombinedRestitution(bodyData1, bodyData2)
	local material1 = bodyMaterial(bodyData1)
	local material2 = bodyMaterial(bodyData2)
	return math_min(material1.restitution, material2.restitution)
end

--- Prepare every active contact for one physics step: combined material
--- properties, inverse masses, constraint effective masses, anchor points and
--- the restitution target velocity. Velocity bias is computed once per contact
--- point from the pre-solve relative velocity, and restitution is applied only
--- when a contact is new or re-activated after separation. A sustained contact
--- that stays in touch across steps is treated as resting: otherwise gravity
--- added to the normal approach speed every step would inject bounce energy
--- into resting stacks (especially at high gravity or large world scales).
function physicsInternal.prepareContacts(worldData)
	local contacts = worldData.contacts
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
				-- Do not warm start from a contact that missed one or more steps
				-- (sleeping island wake-up, or a pair that briefly separated).
				local isNewContact = contact.lastSolvedStep ~= stepIndex - 1
				if isNewContact then
					for i = 1, contact.pointCount do
						local point = contact.points[i]
						point.normalImpulse = 0
						point.tangentImpulse = 0
					end
				end
				local _, invMass1 = TLP2D_Body_getMass(bodyData1, cache1)
				local _, invMass2 = TLP2D_Body_getMass(bodyData2, cache2)
				local _, invAngularMass1 = TLP2D_Body_getAngularMass(bodyData1, cache1)
				local _, invAngularMass2 = TLP2D_Body_getAngularMass(bodyData2, cache2)
				contact.invMass1 = invMass1
				contact.invMass2 = invMass2
				contact.invAngularMass1 = invAngularMass1
				contact.invAngularMass2 = invAngularMass2
				local staticFriction, dynamicFriction = bodyGetCombinedFrictions(bodyData1, bodyData2)
				contact.staticFriction = staticFriction
				contact.dynamicFriction = dynamicFriction
				local restitution = bodyGetCombinedRestitution(bodyData1, bodyData2)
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
					local normalDenominator = invMass1 + invMass2
						+ rn1 * rn1 * invAngularMass1
						+ rn2 * rn2 * invAngularMass2
					if normalDenominator > 0 then
						point.normalMass = 1 / normalDenominator
					else
						point.normalMass = 0
					end
					local rt1 = rx1 * tangentY - ry1 * tangentX
					local rt2 = rx2 * tangentY - ry2 * tangentX
					local tangentDenominator = invMass1 + invMass2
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
					-- Position anchors: polygons use a rotating local-space anchor;
					-- circles keep the initial radial world offset so spinning a circle
					-- never drags its contact point around.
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
end

--- Apply cached accumulated impulses before the iteration loop (warm starting).
function physicsInternal.warmStartContacts(worldData)
	local contacts = worldData.contacts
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
						bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
						bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
					end
					if invAngularMass1 ~= 0 then
						bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
							- (point.rx1 * impulseY - point.ry1 * impulseX) * invAngularMass1
					end
					if invMass2 ~= 0 then
						bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
						bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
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

--- True sequential-impulse Gauss-Seidel iterations over the cached contact
--- manifolds. Solver iterations never rerun broadphase, narrowphase, transforms
--- or allocations; they only revisit the prepared contact points.
function physicsInternal.solveVelocityIterations(worldData)
	local contacts = worldData.contacts
	local solverIterations = worldData.iterations
	local bodyIDs = worldData.bodyIDs
	local bodyCaches = worldData.bodyCaches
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
								bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
								bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
							end
							if invAngularMass1 ~= 0 then
								bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
									- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
							end
							if invMass2 ~= 0 then
								bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
								bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
							end
							if invAngularMass2 ~= 0 then
								bodyData2[BODY_DATA_ANGULAR_VELOCITY] = bodyData2[BODY_DATA_ANGULAR_VELOCITY]
									+ (rx2 * impulseY - ry2 * impulseX) * invAngularMass2
							end
						end
						if point.tangentMass > 0 and point.normalImpulse > 0 then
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
									bodyData1[BODY_DATA_LINEAR_VELOCITY_X] = bodyData1[BODY_DATA_LINEAR_VELOCITY_X] - impulseX * invMass1
									bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] - impulseY * invMass1
								end
								if invAngularMass1 ~= 0 then
									bodyData1[BODY_DATA_ANGULAR_VELOCITY] = bodyData1[BODY_DATA_ANGULAR_VELOCITY]
										- (rx1 * impulseY - ry1 * impulseX) * invAngularMass1
								end
								if invMass2 ~= 0 then
									bodyData2[BODY_DATA_LINEAR_VELOCITY_X] = bodyData2[BODY_DATA_LINEAR_VELOCITY_X] + impulseX * invMass2
									bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] + impulseY * invMass2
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
		-- Boundary planes participate in the velocity solve so stacks resting
		-- on the world boundary receive support impulses and can sleep. They are
		-- frictionless translational constraints; position clamping stays in
		-- worldState.resolveBoundary and only the normal axis is affected.
		for b = 1, #bodyIDs do
			local bodyID = bodyIDs[b]
			local cache = bodyCaches[bodyID]
			if cache.boundaryMinX or cache.boundaryMaxX or cache.boundaryMinY or cache.boundaryMaxY then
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

--- Position solver using stored local/world anchors. It applies a fraction of
--- the penetration beyond the slop each pass and includes angular correction
--- through the effective mass at each contact point. Positions move only here,
--- never inside narrowphase.
function physicsInternal.solvePositionIterations(worldData)
	local contacts = worldData.contacts
	local positionIterations = worldData.positionIterations
	local correction = worldData.positionCorrection
	local slop = worldData.penetrationSlop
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
						local denominator = invMass1 + invMass2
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
								cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude + math_abs(move1X) + math_abs(move1Y)
							end
							if invAngularMass1 ~= 0 then
								bodyData1[BODY_DATA_ROTATION] = rot1 - moveRot1
								cache1.positionCorrectionMagnitude = cache1.positionCorrectionMagnitude + math_abs(moveRot1)
							end
							if invMass2 ~= 0 then
								bodyData2[BODY_DATA_POSITION_X] = pos2X + move2X
								bodyData2[BODY_DATA_POSITION_Y] = pos2Y + move2Y
								cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude + math_abs(move2X) + math_abs(move2Y)
							end
							if invAngularMass2 ~= 0 then
								bodyData2[BODY_DATA_ROTATION] = rot2 + moveRot2
								cache2.positionCorrectionMagnitude = cache2.positionCorrectionMagnitude + math_abs(moveRot2)
							end
							if invMass1 ~= 0 or invAngularMass1 ~= 0 then
								cache1.needUpdateTransform = true
								cache1.spatialHashDirty = true
							end
							if invMass2 ~= 0 or invAngularMass2 ~= 0 then
								cache2.needUpdateTransform = true
								cache2.spatialHashDirty = true
							end
						end
					end
				end
			end
		end
	end
end

--#endregion
--#region Serializer

--- The serializer can be replaced by users. The default implementation is a
--- safe, pure-Lua literal encoder/decoder: it never runs load()/loadstring()
--- on saved data and validates the complete payload before returning it.
--- A serialized body keeps its material by name, so custom materials must be
--- registered before deserializing.
---@class TLP2D.SerializerModule
---@field type "Default"|"LJBuffer" Active backend name: pure-Lua literal text or native LJBuffer binary.
TLP2D.Serializer = {}

local function serializerBuildEnvelope(latestBodyID, bodiesData)
	if not isInteger(latestBodyID) or latestBodyID < 0 then
		error("bad argument #1 'latestBodyID': non-negative integer expected got " .. tostring(latestBodyID), 0)
	end
	if type(bodiesData) ~= "table" then
		error("bad argument #2 'bodiesData': table expected got " .. type(bodiesData), 0)
	end
	local bodyIDs = {}
	for bodyID in pairs(bodiesData) do
		if not isInteger(bodyID) or bodyID < 1 then
			error("bodiesData contains invalid body id " .. tostring(bodyID), 0)
		end
		bodyIDs[#bodyIDs + 1] = bodyID
	end
	table_sort(bodyIDs)

	local records = {}
	local maxBodyID = 0
	for index = 1, #bodyIDs do
		local bodyID = bodyIDs[index]
		local bodyData = bodiesData[bodyID]
		if bodyID > maxBodyID then
			maxBodyID = bodyID
		end
		local context = "body " .. tostring(bodyID)
		if type(bodyData) ~= "table" then
			error(context .. ": body data must be a table", 0)
		end
		if bodyData[BODY_DATA_ID] ~= bodyID then
			error(context .. ": bodyID field does not match its table key", 0)
		end
		local bodyType = bodyData[BODY_DATA_TYPE]
		if
			bodyType ~= TLP2D_Body_Type_Static
			and bodyType ~= TLP2D_Body_Type_Kinematic
			and bodyType ~= TLP2D_Body_Type_Dynamic
		then
			error(context .. ": invalid body type " .. tostring(bodyType), 0)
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
			error(context .. ": one or more numeric state fields are not finite numbers", 0)
		end
		local materialData = materials[bodyData[BODY_DATA_MATERIAL]]
		if not materialData then
			if bodyData[BODY_DATA_MATERIAL] == 0 then
				error(context .. ": has no material; assign one with World.setBodyMaterial before serializing", 0)
			end
			error(context .. ": unknown material id " .. tostring(bodyData[BODY_DATA_MATERIAL]), 0)
		end
		local shape = bodyData[BODY_DATA_SHAPE]
		local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
		local exportedShapeData
		if shape == TLP2D_Shape_Type_None then
			exportedShapeData = 0
		elseif shape == TLP2D_Shape_Type_Circle then
			if not isNumber(shapeData) or shapeData <= 0 then
				error(context .. ": invalid circle radius", 0)
			end
			exportedShapeData = shapeData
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
			exportedShapeData = { shapeData[1], shapeData[2] }
		elseif shape == TLP2D_Shape_Type_Polygon then
			local ok, normalized = pcall(shapeNormalizePolygonVertices, shapeData, 3, "shapeData", 1)
			if not ok then
				error(context .. ": invalid polygon shape data: " .. tostring(normalized), 0)
			end
			exportedShapeData = normalized
		else
			error(context .. ": invalid shape type " .. tostring(shape), 0)
		end
		records[#records + 1] = {
			id = bodyID,
			bodyType = bodyType,
			x = x,
			y = y,
			vx = vx,
			vy = vy,
			rotation = rotation,
			angularVelocity = angularVelocity,
			material = materialData.name,
			shape = shape,
			shapeData = exportedShapeData,
		}
	end
	if maxBodyID > latestBodyID then
		error("latestBodyID is smaller than the largest body id " .. tostring(maxBodyID), 0)
	end
	local envelope = {
		version = 1,
		latestBodyID = latestBodyID,
		bodies = records,
	}
	return envelope
end

local function serializerResolveEnvelope(envelope)
	if type(envelope) ~= "table" then
		error("serialized data must contain a table envelope", 0)
	end
	if envelope.version ~= 1 then
		error("unsupported serialized data version " .. tostring(envelope.version), 0)
	end
	local latestBodyID = envelope.latestBodyID
	if not isInteger(latestBodyID) or latestBodyID < 0 then
		error("serialized latestBodyID must be a non-negative integer", 0)
	end
	local records = envelope.bodies
	if type(records) ~= "table" then
		error("serialized bodies must be an array", 0)
	end
	local recordCount = 0
	for key in pairs(records) do
		if not isInteger(key) or key < 1 then
			error("serialized bodies must be an array", 0)
		end
		recordCount = recordCount + 1
	end
	if recordCount ~= #records then
		error("serialized bodies array is sparse", 0)
	end
	local bodiesData = {}
	local maxBodyID = 0
	for index = 1, #records do
		local record = records[index]
		local context = "serialized body #" .. tostring(index)
		if type(record) ~= "table" then
			error(context .. " must be a table", 0)
		end
		local bodyID = record.id
		if not isInteger(bodyID) or bodyID < 1 then
			error(context .. " has invalid id " .. tostring(bodyID), 0)
		end
		context = "serialized body " .. tostring(bodyID)
		if bodiesData[bodyID] then
			error(context .. " is duplicated", 0)
		end
		if bodyID > maxBodyID then
			maxBodyID = bodyID
		end
		local bodyType = record.bodyType
		if
			bodyType ~= TLP2D_Body_Type_Static
			and bodyType ~= TLP2D_Body_Type_Kinematic
			and bodyType ~= TLP2D_Body_Type_Dynamic
		then
			error(context .. " has invalid body type " .. tostring(bodyType), 0)
		end
		local x, y = record.x, record.y
		local vx, vy = record.vx, record.vy
		local rotation, angularVelocity = record.rotation, record.angularVelocity
		if
			not isNumber(x)
			or not isNumber(y)
			or not isNumber(vx)
			or not isNumber(vy)
			or not isNumber(rotation)
			or not isNumber(angularVelocity)
		then
			error(context .. " has a non-finite numeric state field", 0)
		end
		local materialName = record.material
		if type(materialName) ~= "string" then
			error(context .. " has invalid material name " .. tostring(materialName), 0)
		end
		local materialData = materials[materialName]
		if not materialData then
			error(context .. " references unknown material '" .. materialName .. "'", 0)
		end
		local shape = record.shape
		local shapeData = record.shapeData
		local normalizedShapeData
		if shape == TLP2D_Shape_Type_None then
			normalizedShapeData = 0
		elseif shape == TLP2D_Shape_Type_Circle then
			if not isNumber(shapeData) or shapeData <= 0 then
				error(context .. " has invalid circle radius", 0)
			end
			normalizedShapeData = shapeData
		elseif shape == TLP2D_Shape_Type_Rectangle then
			if
				type(shapeData) ~= "table"
				or not isNumber(shapeData[1])
				or shapeData[1] <= 0
				or not isNumber(shapeData[2])
				or shapeData[2] <= 0
			then
				error(context .. " has invalid rectangle shape data", 0)
			end
			normalizedShapeData = { shapeData[1], shapeData[2] }
		elseif shape == TLP2D_Shape_Type_Polygon then
			local shapeOK, normalized = pcall(shapeNormalizePolygonVertices, shapeData, 3, "shapeData", 1)
			if not shapeOK then
				error(context .. " has invalid polygon shape data: " .. tostring(normalized), 0)
			end
			normalizedShapeData = normalized
		else
			error(context .. " has invalid shape type " .. tostring(shape), 0)
		end
		bodiesData[bodyID] = {
			bodyID,
			bodyType,
			x,
			y,
			vx,
			vy,
			rotation,
			angularVelocity,
			materialData.id,
			shape,
			normalizedShapeData,
		}
	end
	if latestBodyID < maxBodyID then
		error("serialized latestBodyID is smaller than body id " .. tostring(maxBodyID), 0)
	end
	return latestBodyID, bodiesData
end

local function serializerUseDefault()
	TLP2D.Serializer.type = "Default"

	--- Serialize world body data into a deterministic pure-Lua literal string.
	--- Material names (not IDs) are stored so snapshots survive registry changes.
	---@param latestBodyID integer Non-negative highest body ID allocated by the world.
	---@param bodiesData table<integer, any> Internal body arrays keyed by positive body ID.
	---@return string buffer Serialized snapshot text.
	function TLP2D.Serializer.serialize(latestBodyID, bodiesData)
		return utilsEncodeLiteral(serializerBuildEnvelope(latestBodyID, bodiesData))
	end

	--- Parse and validate a snapshot produced by serialize(). Never executes Lua
	--- code; malformed or semantically invalid input raises an error.
	---@param buffer string Serialized snapshot text.
	---@return integer latestBodyID Highest allocated body ID stored in the snapshot.
	---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
	function TLP2D.Serializer.deserialize(buffer)
		if type(buffer) ~= "string" then
			error("serialized buffer must be a string", 0)
		end
		local ok, envelope = pcall(utilsParseLiteral, buffer)
		if not ok then
			error("malformed serialized data: " .. tostring(envelope), 0)
		end
		return serializerResolveEnvelope(envelope)
	end

	--- Parse a snapshot and return only its body data map.
	---@param bodiesDataBuffer string Serialized snapshot text.
	---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
	function TLP2D.Serializer.deserializeBodiesData(bodiesDataBuffer)
		local _, bodiesData = TLP2D.Serializer.deserialize(bodiesDataBuffer)
		return bodiesData
	end
end

if env == "LuaJIT-WOS" then
	local ok, LJBuffer = pcall(require, "system.utils.serial.LJBuffer")
	if ok and type(LJBuffer) == "table" and type(LJBuffer.encode) == "function" and type(LJBuffer.decode) == "function" then
		TLP2D.Serializer.type = "LJBuffer"
		local encode, decode = LJBuffer.encode, LJBuffer.decode

		--- Serialize world body data with WOS LJBuffer encoding.
		---@param latestBodyID integer Non-negative highest body ID allocated by the world.
		---@param bodiesData table<integer, any> Internal body arrays keyed by positive body ID.
		---@return string buffer Encoded binary snapshot.
		function TLP2D.Serializer.serialize(latestBodyID, bodiesData)
			return encode(serializerBuildEnvelope(latestBodyID, bodiesData))
		end

		--- Decode and validate a WOS LJBuffer snapshot.
		---@param buffer string Encoded binary snapshot.
		---@return integer latestBodyID Highest allocated body ID stored in the snapshot.
		---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
		function TLP2D.Serializer.deserialize(buffer)
			if type(buffer) ~= "string" then
				error("serialized buffer must be a string", 2)
			end
			local okDecode, tbl = pcall(decode, buffer)
			if not okDecode or type(tbl) ~= "table" then
				error("failed to deserialize buffer: " .. tostring(tbl), 2)
			end
			return serializerResolveEnvelope(tbl)
		end

		--- Decode a WOS LJBuffer snapshot and return only its body data map.
		---@param buffer string Encoded binary snapshot.
		---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
		function TLP2D.Serializer.deserializeBodiesData(buffer)
			local _, bodiesData = TLP2D.Serializer.deserialize(buffer)
			return bodiesData
		end
	else
		serializerUseDefault()
	end
elseif env == "LuaJIT" then
	local ok, stringBuffer = pcall(require, "string.buffer")
	if ok and type(stringBuffer) == "table" and type(stringBuffer.encode) == "function" and type(stringBuffer.decode) == "function" then
		TLP2D.Serializer.type = "LJBuffer"
		local encode, decode = stringBuffer.encode, stringBuffer.decode

		--- Serialize world body data with LuaJIT string.buffer encoding.
		---@param latestBodyID integer Non-negative highest body ID allocated by the world.
		---@param bodiesData table<integer, any> Internal body arrays keyed by positive body ID.
		---@return string buffer Encoded binary snapshot.
		function TLP2D.Serializer.serialize(latestBodyID, bodiesData)
			return encode(serializerBuildEnvelope(latestBodyID, bodiesData))
		end

		--- Decode and validate a LuaJIT string.buffer snapshot.
		---@param buffer string Encoded binary snapshot.
		---@return integer latestBodyID Highest allocated body ID stored in the snapshot.
		---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
		function TLP2D.Serializer.deserialize(buffer)
			if type(buffer) ~= "string" then
				error("serialized buffer must be a string", 2)
			end
			local okDecode, tbl = pcall(decode, buffer)
			if not okDecode or type(tbl) ~= "table" then
				error("failed to deserialize buffer: " .. tostring(tbl), 2)
			end
			return serializerResolveEnvelope(tbl)
		end

		--- Decode a LuaJIT string.buffer snapshot and return only its body data map.
		---@param buffer string Encoded binary snapshot.
		---@return table<integer, any> bodiesData Detached body arrays keyed by body ID.
		function TLP2D.Serializer.deserializeBodiesData(buffer)
			local _, bodiesData = TLP2D.Serializer.deserialize(buffer)
			return bodiesData
		end
	else
		serializerUseDefault()
	end
else
	serializerUseDefault()
end

--#endregion
--#region World

-- Private world state and helpers live on this local table, never on the public
-- TLP2D.World module. This keeps helper calls out of the public surface and
-- avoids adding top-level locals to the Lua 5.1 main chunk.
local worldState = { latestID = 0, worlds = {} }

--- World module: creates independent physics worlds and exposes body, solver,
--- timestep, sleep, boundary, spatial-hash and serialization APIs. Worlds are
--- referenced by positive IDs created by TLP2D.World.create().
---@class TLP2D.World
TLP2D.World = {}

--- Default velocity-solver iterations per physics substep.
---@type integer
TLP2D.World.DefaultSolverIterations = 8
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

function worldState.getDataOrError(worldID, extraLevel)
	local worldData = worldState.worlds[worldID]
	if worldData then
		return worldData
	end
	error(
		string_format("bad argument #1 'worldID': world %s is not a physics world", tostring(worldID)),
		3 + (extraLevel or 0)
	)
end

function worldState.markBodyGeometryDirty(bodyCache)
	bodyCache.needUpdateTransform = true
	bodyCache.spatialHashDirty = true
	bodyCache.needUpdateMass = true
	bodyCache.needUpdateAngularMass = true
end

function worldState.markBodyMassDirty(bodyCache)
	bodyCache.needUpdateMass = true
	bodyCache.needUpdateAngularMass = true
end

function worldState.copyShapeData(shape, shapeData)
	if shape == TLP2D_Shape_Type_Rectangle then
		if type(shapeData) == "table" then
			return { shapeData[1], shapeData[2] }
		end
		return {}
	elseif shape == TLP2D_Shape_Type_Polygon then
		if type(shapeData) == "table" then
			return shapeCloneVertices(shapeData)
		end
		return {}
	end
	return shapeData
end

function worldState.copyVertices(vertices)
	return shapeCloneVertices(vertices)
end

function worldState.wakeBodyCache(bodyCache)
	bodyCache.awake = true
	bodyCache.sleepTime = 0
end

function worldState.wakeBody(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyData and bodyCache and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	end
end

function worldState.wakeAllDynamic(worldData)
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyIDs = worldData.bodyIDs
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		if bodyData and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
			worldState.wakeBodyCache(bodyCaches[bodyID])
		end
	end
end

function worldState.syncBodyBroadphase(worldData, bodyID)
	local bodyData = worldData.bodiesData[bodyID]
	local bodyCache = worldData.bodyCaches[bodyID]
	if not bodyData or not bodyCache then
		return
	end
	local mode = worldData.broadphase
	local bodyType = bodyData[BODY_DATA_TYPE]
	local targetKind
	if mode == "tree" then
		targetKind = 2
	elseif mode == "hash" then
		targetKind = 1
	elseif bodyType == TLP2D_Body_Type_Static then
		targetKind = 1
	else
		targetKind = 2
	end
	if not bodyHasCollisionShape(bodyData) then
		targetKind = 0
	end
	local currentKind = bodyCache.broadphasePlacement or 0
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	if currentKind ~= targetKind then
		if currentKind == 1 then
			if spatialHashMap and bodyCache.spatialHashMapElementID then
				spatialHashMap:updateElement(bodyCache.spatialHashMapElementID)
			end
		elseif currentKind == 2 then
			if broadphaseTree and bodyCache.treeElementID then
				broadphaseTree:updateElement(bodyCache.treeElementID)
			end
		end
		bodyCache.broadphasePlacement = targetKind
	end
	if targetKind == 1 then
		if spatialHashMap and bodyCache.spatialHashMapElementID then
			local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
			spatialHashMap:updateElement(
				bodyCache.spatialHashMapElementID,
				aabb[1],
				aabb[2],
				aabb[3],
				aabb[4]
			)
		end
	elseif targetKind == 2 then
		if broadphaseTree and bodyCache.treeElementID then
			local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
			broadphaseTree:updateElement(
				bodyCache.treeElementID,
				aabb[1],
				aabb[2],
				aabb[3],
				aabb[4]
			)
		end
	end
	bodyCache.spatialHashDirty = false
end

function worldState.syncAllBroadphase(worldData)
	local bodyIDs = worldData.bodyIDs
	for i = 1, #bodyIDs do
		worldState.syncBodyBroadphase(worldData, bodyIDs[i])
	end
end

function worldState.resetContacts(worldData)
	worldData.contacts = {}
	worldData.contactCache = {}
end

function worldState.assertBodiesHaveMaterials(worldData)
	local bodiesData = worldData.bodiesData
	local bodyIDs = worldData.bodyIDs
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		if bodyData then
			local materialID = bodyData[BODY_DATA_MATERIAL]
			if not materials[materialID] then
				if materialID == 0 then
					error(
						string_format(
							"cannot simulate: body %d has no material; assign one with World.setBodyMaterial(worldID, bodyID, material) or Material.setDefaultMaterial before stepping",
							bodyID
						),
						0
					)
				end
				error(
					string_format(
						"cannot simulate: body %d references unknown material id %s; assign a registered material with World.setBodyMaterial",
						bodyID,
						tostring(materialID)
					),
					0
				)
			end
		end
	end
end

function worldState.createBody(worldID, bodyType)
	local worldData = worldState.getDataOrError(worldID, 1)
	local bodyID = worldData.bodyLatestID + 1
	worldData.bodyLatestID = bodyID
	worldData.bodyIDs[#worldData.bodyIDs + 1] = bodyID
	local bodyData, bodyCache = TLP2D_Body_create(
		bodyID,
		bodyType,
		materialDefault and materialDefault.id or 0,
		TLP2D_Shape_Type_None,
		0
	)
	worldData.bodiesData[bodyID] = bodyData
	worldData.bodyCaches[bodyID] = bodyCache
	if worldData.spatialHashMap then
		bodyCache.spatialHashMapElementID = worldData.spatialHashMap:addElement(bodyID)
	end
	if worldData.broadphaseTree then
		bodyCache.treeElementID = worldData.broadphaseTree:addElement(bodyID)
	end
	return bodyID
end

function worldState.getBodyDataOrError(worldID, bodyID)
	local worldData = worldState.getDataOrError(worldID, 1)
	local bodyData = worldData.bodiesData[bodyID]
	if bodyData then
		return bodyData, worldData
	end
	error(string_format("bad argument #2 'bodyID': body %s not found", tostring(bodyID)), 3)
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
	local worldID = worldState.latestID + 1
	worldState.latestID = worldID
	local worldData = {
		id = worldID,
		iterations = TLP2D.World.DefaultSolverIterations,
		subSteps = TLP2D.World.DefaultSubSteps,
		fixedStep = TLP2D.World.DefaultFixedTimeStep,
		maxSubSteps = TLP2D.World.DefaultMaxSubSteps,
		accumulator = 0,
		gravityX = 0,
		gravityY = 0,
		sleepingEnabled = true,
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
		boundary = nil,
		broadphase = "hybrid",
		spatialHashMap = spatialHashMap,
		broadphaseTree = TLP2D.DynAABBTree.new(),
		queryStack = {},
		queryResults = {},
		spatialQueryScratch = { seen = {}, stamp = 0 },
		freeBodyIDList = {},
		stepIndex = 0,
		contacts = {},
		contactCache = {},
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
	worldState.worlds[worldID] = worldData
	return worldID
end

--- Test whether a world ID refers to a live world.
---@param worldID TLP2D.WorldID World ID to test.
---@return boolean exists True when the world exists.
function TLP2D.World.exists(worldID)
	return worldState.worlds[worldID] ~= nil
end

--- Destroy a world and all of its bodies and cached contacts. Raises when
--- worldID is not a live world.
---@param worldID TLP2D.WorldID World ID to destroy.
function TLP2D.World.destroy(worldID)
	if worldState.worlds[worldID] then
		worldState.worlds[worldID] = nil
		return
	end
	if worldID == 0 then
		error("bad argument #1 'worldID': world 0 is not a physics world (already destroyed or never created)", 2)
	end
	error(string_format("bad argument #1 'worldID': world %s does not exist", tostring(worldID)), 2)
end

--- Remove every body and contact from a world while keeping the world ID,
--- settings and monotonic body ID counter (IDs are never reused).
---@param worldID TLP2D.WorldID World ID.
function TLP2D.World.clearBodies(worldID)
	local worldData = worldState.getDataOrError(worldID)
	worldData.bodiesData = {}
	worldData.bodyCaches = {}
	worldData.bodyIDs = {}
	worldData.freeBodyIDList = {}
	if worldData.spatialHashMap then
		worldData.spatialHashMap:clearElements()
	end
	if worldData.broadphaseTree then
		worldData.broadphaseTree:clearElements()
	end
	worldState.resetContacts(worldData)
end

--- Test whether a world currently contains a body with the given ID.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to test.
---@return boolean exists True when the body exists.
function TLP2D.World.hasBody(worldID, bodyID)
	local worldData = worldState.getDataOrError(worldID)
	return worldData.bodiesData[bodyID] ~= nil
end

--- Create a static body at (0, 0) with zero rotation/velocity, no collision
--- shape and the current default material.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createStaticBody(worldID)
	return worldState.createBody(worldID, TLP2D_Body_Type_Static)
end

--- Create a kinematic body at (0, 0) with zero rotation/velocity, no
--- collision shape and the current default material.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createKinematicBody(worldID)
	return worldState.createBody(worldID, TLP2D_Body_Type_Kinematic)
end

--- Create a dynamic body at (0, 0) with zero rotation/velocity, no
--- collision shape and the current default material.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.BodyID bodyID Positive ID of the new body.
function TLP2D.World.createDynamicBody(worldID)
	return worldState.createBody(worldID, TLP2D_Body_Type_Dynamic)
end

--- Remove a body, its spatial-hash element and all of its cached contacts.
--- Raises when worldID or bodyID is invalid.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID to remove.
function TLP2D.World.destroyBody(worldID, bodyID)
	local worldData = worldState.getDataOrError(worldID)
	local bodiesData = worldData.bodiesData
	if not bodiesData[bodyID] then
		error(string_format("body %s does not exist in world %s", tostring(bodyID), tostring(worldID)), 2)
	end
	local bodyCache = worldData.bodyCaches[bodyID]
	if bodyCache and bodyCache.spatialHashMapElementID and worldData.spatialHashMap then
		worldData.spatialHashMap:removeElement(bodyCache.spatialHashMapElementID)
		bodyCache.spatialHashMapElementID = nil
	end
	if bodyCache and bodyCache.treeElementID and worldData.broadphaseTree then
		worldData.broadphaseTree:removeElement(bodyCache.treeElementID)
		bodyCache.treeElementID = nil
	end
	bodiesData[bodyID] = nil
	worldData.bodyCaches[bodyID] = nil
	TLP2D.Utils.listFastRemoveFirst(worldData.bodyIDs, bodyID)
	worldState.resetContacts(worldData)
end
--- Get a body's simulation type.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.BodyType bodyType Static, Kinematic or Dynamic.
function TLP2D.World.getBodyType(worldID, bodyID)
	return worldState.getBodyDataOrError(worldID, bodyID)[BODY_DATA_TYPE]
end

--- Get a body's position in world units.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number x Position X.
---@return number y Position Y.
function TLP2D.World.getBodyPosition(worldID, bodyID)
	local bodyData = worldState.getBodyDataOrError(worldID, bodyID)
	return bodyData[BODY_DATA_POSITION_X], bodyData[BODY_DATA_POSITION_Y]
end

--- Teleport a body to (x, y). Validates finite numbers, marks transforms dirty
--- and wakes the body (or all dynamic bodies when bodyID is non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param x number New position X.
---@param y number New position Y.
function TLP2D.World.setBodyPosition(worldID, bodyID, x, y)
	assertFiniteNumber(x, 3, "x", 1)
	assertFiniteNumber(y, 4, "y", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_POSITION_X] = x
	bodyData[BODY_DATA_POSITION_Y] = y
	local bodyCache = worldData.bodyCaches[bodyID]
	bodyCache.needUpdateTransform = true
	bodyCache.spatialHashDirty = true
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Translate a body by (dx, dy), validating finite deltas and waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param dx number Position delta X.
---@param dy number Position delta Y.
function TLP2D.World.changeBodyPosition(worldID, bodyID, dx, dy)
	assertFiniteNumber(dx, 3, "dx", 1)
	assertFiniteNumber(dy, 4, "dy", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_POSITION_X] = bodyData[BODY_DATA_POSITION_X] + dx
	bodyData[BODY_DATA_POSITION_Y] = bodyData[BODY_DATA_POSITION_Y] + dy
	local bodyCache = worldData.bodyCaches[bodyID]
	bodyCache.needUpdateTransform = true
	bodyCache.spatialHashDirty = true
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Get a body's rotation in radians.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number rotation Rotation angle in radians.
function TLP2D.World.getBodyRotation(worldID, bodyID)
	return worldState.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ROTATION]
end

--- Set a body's rotation in radians, waking it and refreshing geometry.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param rotation number New rotation angle in radians.
function TLP2D.World.setBodyRotation(worldID, bodyID, rotation)
	assertFiniteNumber(rotation, 3, "rotation", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ROTATION] = rotation
	local bodyCache = worldData.bodyCaches[bodyID]
	bodyCache.needUpdateTransform = true
	bodyCache.spatialHashDirty = true
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Add deltaRotation radians to a body's rotation, waking it.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaRotation number Rotation delta in radians.
function TLP2D.World.changeBodyRotation(worldID, bodyID, deltaRotation)
	assertFiniteNumber(deltaRotation, 3, "deltaRotation", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ROTATION] = bodyData[BODY_DATA_ROTATION] + deltaRotation
	local bodyCache = worldData.bodyCaches[bodyID]
	bodyCache.needUpdateTransform = true
	bodyCache.spatialHashDirty = true
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Get a body's linear velocity in units per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number vx Velocity X.
---@return number vy Velocity Y.
function TLP2D.World.getBodyVelocity(worldID, bodyID)
	local bodyData = worldState.getBodyDataOrError(worldID, bodyID)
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
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = vx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = vy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if vx ~= 0 or vy ~= 0 then worldState.wakeAllDynamic(worldData) end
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
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + dvx
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + dvy
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if dvx ~= 0 or dvy ~= 0 then worldState.wakeAllDynamic(worldData) end
	end
end

--- Get a body's angular velocity in radians per second.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularVelocity Angular velocity in radians per second.
function TLP2D.World.getBodyAngularVelocity(worldID, bodyID)
	return worldState.getBodyDataOrError(worldID, bodyID)[BODY_DATA_ANGULAR_VELOCITY]
end

--- Set a body's angular velocity in radians per second, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param angularVelocity number Angular velocity in radians per second.
function TLP2D.World.setBodyAngularVelocity(worldID, bodyID, angularVelocity)
	assertFiniteNumber(angularVelocity, 3, "angularVelocity", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = angularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if angularVelocity ~= 0 then worldState.wakeAllDynamic(worldData) end
	end
end

--- Add deltaAngularVelocity radians/second to a body, waking a dynamic body.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param deltaAngularVelocity number Angular velocity delta in radians per second.
function TLP2D.World.changeBodyAngularVelocity(worldID, bodyID, deltaAngularVelocity)
	assertFiniteNumber(deltaAngularVelocity, 3, "deltaAngularVelocity", 1)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = bodyData[BODY_DATA_ANGULAR_VELOCITY] + deltaAngularVelocity
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	elseif bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Kinematic then
		if deltaAngularVelocity ~= 0 then worldState.wakeAllDynamic(worldData) end
	end
end

--- Get the ID of a body's material.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.MaterialID materialID Registered material ID.
function TLP2D.World.getBodyMaterial(worldID, bodyID)
	return worldState.getBodyDataOrError(worldID, bodyID)[BODY_DATA_MATERIAL]
end

--- Assign a material by ID, name or record. Recomputes mass on demand and
--- wakes the body (or all dynamics for non-dynamic bodies). Raises when the
--- material does not exist.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param material TLP2D.MaterialRef Material ID, registered name or record.
function TLP2D.World.setBodyMaterial(worldID, bodyID, material)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	local materialData = materials[material]
	if not materialData then
		error("bad argument #3 'material': material " .. tostring(material) .. " does not exist", 2)
	end
	bodyData[BODY_DATA_MATERIAL] = materialData.id
	worldState.markBodyMassDirty(worldData.bodyCaches[bodyID])
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Get a body's shape type.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.BodyShape shape None, Circle, Rectangle or Polygon.
function TLP2D.World.getBodyShape(worldID, bodyID)
	return worldState.getBodyDataOrError(worldID, bodyID)[BODY_DATA_SHAPE]
end

--- Return a detached copy of the body's shape data: a number for circles,
--- a fresh { width, height } table for rectangles, a deep-copied vertex list
--- for polygons and 0 for bodies without a shape.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.ShapeData shapeData Copy of the shape payload.
function TLP2D.World.getBodyData(worldID, bodyID)
	local bodyData = worldState.getBodyDataOrError(worldID, bodyID)
	return worldState.copyShapeData(bodyData[BODY_DATA_SHAPE], bodyData[BODY_DATA_SHAPE_DATA])
end

function worldState.setBodyShape(worldID, bodyID, shape, shapeData)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	bodyData[BODY_DATA_SHAPE] = shape
	bodyData[BODY_DATA_SHAPE_DATA] = shapeData
	local bodyCache = worldData.bodyCaches[bodyID]
	worldState.markBodyGeometryDirty(bodyCache)
	worldState.resetContacts(worldData)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(bodyCache)
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Replace a body's shape with a circle, refreshing bounds, mass and
--- contacts and waking the body (or all dynamics if non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param radius number Circle radius; finite number greater than 0.
function TLP2D.World.setBodyShapeCircle(worldID, bodyID, radius)
	if not isNumber(radius) or radius <= 0 then
		error("bad argument #3 'radius': finite number greater than 0 expected", 2)
	end
	worldState.setBodyShape(worldID, bodyID, TLP2D_Shape_Type_Circle, radius)
end

--- Replace a body's shape with a rectangle, refreshing bounds, mass and
--- contacts and waking the body (or all dynamics if non-dynamic).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param width number Full rectangle width; finite number greater than 0.
---@param height number Full rectangle height; finite number greater than 0.
function TLP2D.World.setBodyShapeRectangle(worldID, bodyID, width, height)
	if not isNumber(width) or width <= 0 then
		error("bad argument #3 'width': finite number greater than 0 expected", 2)
	end
	if not isNumber(height) or height <= 0 then
		error("bad argument #4 'height': finite number greater than 0 expected", 2)
	end
	worldState.setBodyShape(worldID, bodyID, TLP2D_Shape_Type_Rectangle, { width, height })
end

--- Replace a body's shape with a convex polygon. Vertices are validated,
--- cloned and normalized to counter-clockwise winding; bounds, mass and
--- contacts are refreshed and the body (or all dynamics) is woken.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@param vertices TLP2D.Vertex[] Convex polygon vertices in body-local space.
function TLP2D.World.setBodyShapePolygon(worldID, bodyID, vertices)
	local normalized = shapeNormalizePolygonVertices(vertices, 3, "vertices", 1)
	worldState.setBodyShape(worldID, bodyID, TLP2D_Shape_Type_Polygon, normalized)
end

--- Get the radius of a circle body, or 0 for any other shape.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number radius Circle radius, or 0 when the body is not a circle.
function TLP2D.World.getBodyRadius(worldID, bodyID)
	local bodyData = worldState.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return bodyData[BODY_DATA_SHAPE_DATA]
	end
	return 0
end

--- Return a detached copy of the body's transformed world-space vertices
--- (4 for rectangles, N for polygons, empty for circles and shapeless bodies).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return TLP2D.Vertex[] vertices World-space vertex copies.
function TLP2D.World.getBodyVertices(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	return worldState.copyVertices(TLP2D_Body_getTransformedVertices(bodyData, worldData.bodyCaches[bodyID]))
end

--- Return the circle radius for circle bodies, otherwise a detached copy of
--- the transformed world-space vertices (empty for shapeless bodies).
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertex copies.
function TLP2D.World.getBodyShapeRadiusOrVertices(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_SHAPE] == TLP2D_Shape_Type_Circle then
		return bodyData[BODY_DATA_SHAPE_DATA]
	end
	return worldState.copyVertices(TLP2D_Body_getTransformedVertices(bodyData, worldData.bodyCaches[bodyID]))
end

--- Get the body's world-space axis-aligned bounding box.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number minX Minimum X.
---@return number minY Minimum Y.
---@return number maxX Maximum X.
---@return number maxY Maximum Y.
function TLP2D.World.getBodyAABB(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	local aabb = TLP2D_Body_getTransformedAABB(bodyData, worldData.bodyCaches[bodyID])
	return aabb[1], aabb[2], aabb[3], aabb[4]
end

--- Get a body's mass and inverse mass. Static and kinematic bodies are
--- treated as infinite mass and return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number mass Mass (0 for static/kinematic).
---@return number inverseMass Inverse mass (0 for static/kinematic).
function TLP2D.World.getBodyMass(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	return TLP2D_Body_getMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Get a body's rotational inertia about its origin and its inverse.
--- Static and kinematic bodies return 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return number angularMass Rotational inertia about the body origin.
---@return number inverseAngularMass Inverse rotational inertia.
function TLP2D.World.getBodyAngularMass(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	return TLP2D_Body_getAngularMass(bodyData, worldData.bodyCaches[bodyID])
end

--- Iterate the IDs of all live bodies in world creation order using the
--- generic-for triple returned by ipairs().
---@param worldID TLP2D.WorldID World ID.
---@return fun(tbl: TLP2D.BodyID[], index: integer): TLP2D.BodyID
---@return TLP2D.BodyID[]
---@return integer
function TLP2D.World.iterateBodyIDs(worldID)
	return ipairs(worldState.getDataOrError(worldID).bodyIDs)
end
--- Get the number of velocity-solver iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Solver iteration count.
function TLP2D.World.getSolverIterations(worldID)
	return worldState.getDataOrError(worldID).iterations
end

--- Set velocity-solver iterations per physics substep. Positive values are
--- floored and clamped to at least 1; zero or negative values reset to
--- TLP2D.World.DefaultSolverIterations. Non-numbers and non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param iterations number Solver iteration count.
function TLP2D.World.setSolverIterations(worldID, iterations)
	if type(iterations) ~= "number" then
		error("bad argument #2 'iterations': number expected got " .. type(iterations), 2)
	elseif not isNumber(iterations) then
		error("bad argument #2 'iterations': finite number expected", 2)
	elseif iterations > 0 then
		iterations = math_floor(iterations)
		if iterations < 1 then
			iterations = 1
		end
	else
		iterations = TLP2D.World.DefaultSolverIterations
	end
	worldState.getDataOrError(worldID).iterations = iterations
end

--- Get how many equal physics substeps each direct step/fixed tick is split into.
---@param worldID TLP2D.WorldID World ID.
---@return integer subSteps Physics substeps per advance.
function TLP2D.World.getSubSteps(worldID)
	return worldState.getDataOrError(worldID).subSteps
end

--- Set the number of equal physics substeps per direct step/fixed tick.
--- Positive values are floored and clamped to at least 1; zero or negative
--- values reset to TLP2D.World.DefaultSubSteps. Non-finite values raise.
---@param worldID TLP2D.WorldID World ID.
---@param subSteps number Physics substep count.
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
	worldState.getDataOrError(worldID).subSteps = subSteps
end

--- Get the number of position-correction iterations per physics substep.
---@param worldID TLP2D.WorldID World ID.
---@return integer iterations Position iteration count.
function TLP2D.World.getPositionIterations(worldID)
	return worldState.getDataOrError(worldID).positionIterations
end

--- Set position-correction iterations per physics substep. Positive values
--- are floored and clamped to at least 1; zero or negative values reset to
--- TLP2D.World.DefaultPositionIterations. Non-finite values raise.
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
	worldState.getDataOrError(worldID).positionIterations = iterations
end

--- Get the fraction of remaining penetration corrected per position iteration.
---@param worldID TLP2D.WorldID World ID.
---@return number correction Position-correction factor in [0, 1].
function TLP2D.World.getPositionCorrection(worldID)
	return worldState.getDataOrError(worldID).positionCorrection
end

--- Set the fraction of remaining penetration corrected per position
--- iteration. Must be a finite number between 0 and 1 inclusive.
---@param worldID TLP2D.WorldID World ID.
---@param correction number Position-correction factor in [0, 1].
function TLP2D.World.setPositionCorrection(worldID, correction)
	if type(correction) ~= "number" then
		error("bad argument #2 'positionCorrection': number expected got " .. type(correction), 2)
	elseif not isNumber(correction) or correction < 0 or correction > 1 then
		error("bad argument #2 'positionCorrection': finite number between 0 and 1 expected", 2)
	end
	worldState.getDataOrError(worldID).positionCorrection = correction
end

--- Get the penetration depth tolerated by the position solver.
---@param worldID TLP2D.WorldID World ID.
---@return number slop Non-negative penetration slop.
function TLP2D.World.getPenetrationSlop(worldID)
	return worldState.getDataOrError(worldID).penetrationSlop
end

--- Set the penetration depth tolerated by the position solver (non-negative
--- finite number).
---@param worldID TLP2D.WorldID World ID.
---@param slop number Non-negative penetration slop.
function TLP2D.World.setPenetrationSlop(worldID, slop)
	worldState.assertNonNegative(slop, 2, "penetrationSlop")
	worldState.getDataOrError(worldID).penetrationSlop = slop
end

--- Get the approach-speed threshold below which restitution is suppressed.
---@param worldID TLP2D.WorldID World ID.
---@return number threshold Non-negative restitution velocity threshold.
function TLP2D.World.getRestitutionThreshold(worldID)
	return worldState.getDataOrError(worldID).restitutionThreshold
end

--- Set the approach-speed threshold below which collisions are inelastic
--- (non-negative finite number).
---@param worldID TLP2D.WorldID World ID.
---@param threshold number Non-negative restitution velocity threshold.
function TLP2D.World.setRestitutionThreshold(worldID, threshold)
	worldState.assertNonNegative(threshold, 2, "restitutionThreshold")
	worldState.getDataOrError(worldID).restitutionThreshold = threshold
end

--- Configure the fixed-timestep accumulator used by World.tick(). Passing
--- nil for fixedDeltaTime disables fixed stepping and resets the accumulator.
--- maxSubSteps (optional, default keeps the current value) caps fixed steps
--- per tick, is floored to an integer and must be at least 1. Validation is
--- atomic: invalid arguments leave the world unchanged.
---@param worldID TLP2D.WorldID World ID.
---@param fixedDeltaTime? number Fixed step in seconds (> 0), or nil to disable.
---@param maxSubSteps? number Maximum fixed steps per tick (>= 1).
function TLP2D.World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps)
	local worldData = worldState.getDataOrError(worldID)
	local newMaxSubSteps = worldData.maxSubSteps
	if maxSubSteps ~= nil then
		if type(maxSubSteps) ~= "number" then
			error("bad argument #3 'maxSubSteps': number expected got " .. type(maxSubSteps), 2)
		elseif not isNumber(maxSubSteps) then
			error("bad argument #3 'maxSubSteps': finite number expected", 2)
		elseif maxSubSteps < 1 then
			error("bad argument #3 'maxSubSteps': positive integer expected", 2)
		end
		newMaxSubSteps = math_floor(maxSubSteps)
		if newMaxSubSteps < 1 then
			newMaxSubSteps = 1
		end
	end
	if fixedDeltaTime ~= nil then
		if type(fixedDeltaTime) ~= "number" then
			error("bad argument #2 'fixedDeltaTime': number expected got " .. type(fixedDeltaTime), 2)
		elseif not isNumber(fixedDeltaTime) then
			error("bad argument #2 'fixedDeltaTime': finite number expected", 2)
		elseif fixedDeltaTime <= 0 then
			error("bad argument #2 'fixedDeltaTime': finite number greater than 0 expected", 2)
		end
	end
	worldData.maxSubSteps = newMaxSubSteps
	worldData.fixedStep = fixedDeltaTime
	worldData.accumulator = 0
end

--- Get the fixed-timestep configuration and current fractional accumulator.
---@param worldID TLP2D.WorldID World ID.
---@return number? fixedDeltaTime Fixed step in seconds, or nil when disabled.
---@return integer maxSubSteps Maximum fixed steps per tick.
---@return number accumulator Unconsumed fractional time in seconds.
function TLP2D.World.getFixedStep(worldID)
	local worldData = worldState.getDataOrError(worldID)
	return worldData.fixedStep, worldData.maxSubSteps, worldData.accumulator
end

--- Set world gravity acceleration in units per second squared. Gravity is
--- added to awake dynamic bodies every physics substep. Changing either
--- component wakes all dynamic bodies; setting the same values is a no-op.
---@param worldID TLP2D.WorldID World ID.
---@param gx number Gravity acceleration X.
---@param gy number Gravity acceleration Y.
function TLP2D.World.setGravity(worldID, gx, gy)
	if type(gx) ~= "number" then
		error("bad argument #2 'gx': number expected got " .. type(gx), 2)
	elseif not isNumber(gx) then
		error("bad argument #2 'gx': finite number expected", 2)
	end
	if type(gy) ~= "number" then
		error("bad argument #3 'gy': number expected got " .. type(gy), 2)
	elseif not isNumber(gy) then
		error("bad argument #3 'gy': finite number expected", 2)
	end
	local worldData = worldState.getDataOrError(worldID)
	if worldData.gravityX ~= gx or worldData.gravityY ~= gy then
		worldData.gravityX = gx
		worldData.gravityY = gy
		worldState.wakeAllDynamic(worldData)
	end
end

--- Get world gravity acceleration in units per second squared.
---@param worldID TLP2D.WorldID World ID.
---@return number gx Gravity acceleration X.
---@return number gy Gravity acceleration Y.
function TLP2D.World.getGravity(worldID)
	local worldData = worldState.getDataOrError(worldID)
	return worldData.gravityX, worldData.gravityY
end

--- Test whether a body is awake. Static and kinematic bodies always report
--- true; dynamic bodies report false while sleeping.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
---@return boolean awake True when the body is awake (or non-dynamic).
function TLP2D.World.isBodyAwake(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return true
	end
	return worldData.bodyCaches[bodyID].awake == true
end

--- Wake a sleeping dynamic body and reset its sleep timer. If bodyID refers
--- to a static or kinematic body, all dynamic bodies in the world are woken.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.wakeBody(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
		worldState.wakeBodyCache(worldData.bodyCaches[bodyID])
	else
		worldState.wakeAllDynamic(worldData)
	end
end

--- Put a dynamic body to sleep immediately, zeroing its velocities. Has no
--- effect on static or kinematic bodies.
---@param worldID TLP2D.WorldID World ID.
---@param bodyID TLP2D.BodyID Body ID.
function TLP2D.World.sleepBody(worldID, bodyID)
	local bodyData, worldData = worldState.getBodyDataOrError(worldID, bodyID)
	if bodyData[BODY_DATA_TYPE] ~= TLP2D_Body_Type_Dynamic then
		return
	end
	local bodyCache = worldData.bodyCaches[bodyID]
	bodyCache.awake = false
	bodyCache.sleepTime = 0
	bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
	bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
	bodyData[BODY_DATA_ANGULAR_VELOCITY] = 0
end

--- Enable or disable automatic sleeping. Disabling sleeping wakes every
--- dynamic body; enabling it lets islands fall asleep again over time.
---@param worldID TLP2D.WorldID World ID.
---@param enabled boolean True to allow sleeping, false to keep bodies awake.
function TLP2D.World.setSleepingEnabled(worldID, enabled)
	if type(enabled) ~= "boolean" then
		error("bad argument #2 'enabled': boolean expected got " .. type(enabled), 2)
	end
	local worldData = worldState.getDataOrError(worldID)
	worldData.sleepingEnabled = enabled
	if not enabled then
		worldState.wakeAllDynamic(worldData)
	end
end

--- Test whether automatic sleeping is enabled.
---@param worldID TLP2D.WorldID World ID.
---@return boolean enabled True when sleeping is enabled.
function TLP2D.World.getSleepingEnabled(worldID)
	return worldState.getDataOrError(worldID).sleepingEnabled == true
end

function worldState.assertNonNegative(value, argIndex, argName)
	if type(value) ~= "number" then
		error(string_format("bad argument #%d '%s': number expected got %s", argIndex, argName, type(value)), 3)
	elseif not isNumber(value) or value < 0 then
		error(string_format("bad argument #%d '%s': non-negative finite number expected", argIndex, argName), 3)
	end
	return value
end

--- Set the sleep thresholds. A dynamic body counts as low-motion while its
--- linear speed is below linearThreshold and its angular speed is below
--- angularThreshold; an island sleeps after timeThreshold seconds of
--- continuous low motion. All values must be non-negative finite numbers.
---@param worldID TLP2D.WorldID World ID.
---@param linearThreshold number Linear speed threshold.
---@param angularThreshold number Angular speed threshold.
---@param timeThreshold number Seconds of low motion required before sleeping.
function TLP2D.World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)
	worldState.assertNonNegative(linearThreshold, 2, "linearThreshold")
	worldState.assertNonNegative(angularThreshold, 3, "angularThreshold")
	worldState.assertNonNegative(timeThreshold, 4, "timeThreshold")
	local worldData = worldState.getDataOrError(worldID)
	worldData.sleepLinearThreshold = linearThreshold
	worldData.sleepAngularThreshold = angularThreshold
	worldData.sleepTimeThreshold = timeThreshold
	worldState.wakeAllDynamic(worldData)
end

--- Get linear, angular and time sleep thresholds.
---@param worldID TLP2D.WorldID World ID.
---@return number linearThreshold Linear speed threshold.
---@return number angularThreshold Angular speed threshold.
---@return number timeThreshold Seconds of low motion required before sleeping.
function TLP2D.World.getSleepSettings(worldID)
	local worldData = worldState.getDataOrError(worldID)
	return worldData.sleepLinearThreshold, worldData.sleepAngularThreshold, worldData.sleepTimeThreshold
end

--- Get the world's rectangular boundary. When no boundary is set returns
--- nil, 0, 0, 0.
---@param worldID TLP2D.WorldID World ID.
---@return number? minX Minimum X, or nil when disabled.
---@return number minY Minimum Y (0 when disabled).
---@return number maxX Maximum X (0 when disabled).
---@return number maxY Maximum Y (0 when disabled).
function TLP2D.World.getBoundary(worldID)
	local boundary = worldState.getDataOrError(worldID).boundary
	if boundary then
		return boundary[1], boundary[2], boundary[3], boundary[4]
	end
	return nil, 0, 0, 0
end

--- Set the rectangular world boundary (minX, minY, maxX, maxY). Passing no
--- arguments (or all nil) removes the boundary and wakes all dynamic bodies.
--- Partial or invalid arguments raise; minX < maxX and minY < maxY are required.
---@param worldID TLP2D.WorldID World ID.
---@param minX? number Minimum X, or nil to clear.
---@param minY? number Minimum Y, or nil to clear.
---@param maxX? number Maximum X, or nil to clear.
---@param maxY? number Maximum Y, or nil to clear.
function TLP2D.World.setBoundary(worldID, minX, minY, maxX, maxY)
	local worldData = worldState.getDataOrError(worldID)
	if minX == nil and minY == nil and maxX == nil and maxY == nil then
		worldData.boundary = nil
		worldState.wakeAllDynamic(worldData)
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
	worldState.wakeAllDynamic(worldData)
end

--- Get the spatial-hash cell size in world units.
---@param worldID TLP2D.WorldID World ID.
---@return number gridSize Positive cell size.
function TLP2D.World.getGridSize(worldID)
	return worldState.getDataOrError(worldID).spatialHashMap:getGridSize()
end

--- Change the spatial-hash cell size and rebuild all existing placements.
--- Invalid sizes raise without modifying the world.
---@param worldID TLP2D.WorldID World ID.
---@param size number Positive finite cell size.
function TLP2D.World.setGridSize(worldID, size)
	local worldData = worldState.getDataOrError(worldID)
	worldData.spatialHashMap:setGridSize(size)
	worldState.syncAllBroadphase(worldData)
end

--- Get the spatial-hash maximum cell footprint.
---@param worldID TLP2D.WorldID World ID.
---@return integer maximumCells Positive integer cell limit.
function TLP2D.World.getSpatialHashMapMaximumCells(worldID)
	return worldState.getDataOrError(worldID).spatialHashMap:getMaximumCells()
end

--- Set the spatial-hash maximum cell footprint (positive integer). Lowering
--- the limit below an existing element footprint raises without changes.
---@param worldID TLP2D.WorldID World ID.
---@param maximumCells integer Positive integer cell limit.
function TLP2D.World.setSpatialHashMapMaximumCells(worldID, maximumCells)
	local worldData = worldState.getDataOrError(worldID)
	worldData.spatialHashMap:setMaximumCells(maximumCells)
end

--- Get the active broadphase backend mode.
---@param worldID TLP2D.WorldID World ID.
---@return "hybrid"|"hash"|"tree" mode Active broadphase mode.
function TLP2D.World.getBroadphase(worldID)
	return worldState.getDataOrError(worldID).broadphase
end

--- Select the broadphase backend. "hybrid" stores dynamic and kinematic
--- bodies in DynAABBTree and static bodies in SpatialHashMap; "hash" stores
--- every body in SpatialHashMap; "tree" stores every body in DynAABBTree.
--- Switching modes re-buckets every placed body without resetting contacts.
---@param worldID TLP2D.WorldID World ID.
---@param mode "hybrid"|"hash"|"tree" Broadphase backend mode.
function TLP2D.World.setBroadphase(worldID, mode)
	if mode ~= "hybrid" and mode ~= "hash" and mode ~= "tree" then
		error(
			"bad argument #2 'mode': 'hybrid', 'hash' or 'tree' expected got " .. tostring(mode),
			2
		)
	end
	local worldData = worldState.getDataOrError(worldID)
	if worldData.broadphase == mode then
		return
	end
	worldData.broadphase = mode
	worldState.syncAllBroadphase(worldData)
end
function worldState.createContactRecord(worldData, lowerID, higherID)
	local contact = {
		bodyID1 = lowerID,
		bodyID2 = higherID,
		bodyData1 = worldData.bodiesData[lowerID],
		bodyData2 = worldData.bodiesData[higherID],
		cache1 = worldData.bodyCaches[lowerID],
		cache2 = worldData.bodyCaches[higherID],
		active = false,
		seenStep = 0,
		lastSolvedStep = -1,
		solve = false,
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
	local cache = worldData.contactCache
	local lowerCache = cache[lowerID]
	if not lowerCache then
		lowerCache = {}
		cache[lowerID] = lowerCache
	end
	lowerCache[higherID] = contact
	return contact
end

function worldState.activateContact(worldData, contact)
	if not contact.active then
		local contacts = worldData.contacts
		local index = #contacts + 1
		contacts[index] = contact
		contact.active = true
		contact.contactIndex = index
	end
end

function worldState.deactivateContact(worldData, contact)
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
	end
end

function worldState.mergeManifold(worldData, contact, manifold)
	local oldID1, oldNormal1, oldTangent1 = nil, 0, 0
	local oldID2, oldNormal2, oldTangent2 = nil, 0, 0
	if contact.active then
		local oldPoint1 = contact.points[1]
		if oldPoint1 then
			oldID1, oldNormal1, oldTangent1 = oldPoint1.featureID, oldPoint1.normalImpulse, oldPoint1.tangentImpulse
		end
		if contact.pointCount >= 2 then
			local oldPoint2 = contact.points[2]
			oldID2, oldNormal2, oldTangent2 = oldPoint2.featureID, oldPoint2.normalImpulse, oldPoint2.tangentImpulse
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
	for i = pointCount + 1, 2 do
		local target = points[i]
		target.normalImpulse = 0
		target.tangentImpulse = 0
	end
	worldState.activateContact(worldData, contact)
end

function worldState.buildManifold(contact, manifold, bodyData1, bodyCache1, bodyData2, bodyCache2)
	local shape1 = bodyData1[BODY_DATA_SHAPE]
	local shape2 = bodyData2[BODY_DATA_SHAPE]
	local isCircle1 = shape1 == TLP2D_Shape_Type_Circle
	local isCircle2 = shape2 == TLP2D_Shape_Type_Circle
	contact.isCircle1 = isCircle1
	contact.isCircle2 = isCircle2
	local pos1X = bodyData1[BODY_DATA_POSITION_X]
	local pos1Y = bodyData1[BODY_DATA_POSITION_Y]
	local pos2X = bodyData2[BODY_DATA_POSITION_X]
	local pos2Y = bodyData2[BODY_DATA_POSITION_Y]
	if isCircle1 and isCircle2 then
		return physicsInternal.buildCircleCircleManifold(
			pos1X,
			pos1Y,
			bodyData1[BODY_DATA_SHAPE_DATA],
			pos2X,
			pos2Y,
			bodyData2[BODY_DATA_SHAPE_DATA],
			manifold
		)
	elseif isCircle1 then
		local vertices2 = TLP2D_Body_getTransformedVertices(bodyData2, bodyCache2)
		return physicsInternal.buildCirclePolygonManifold(
			pos1X,
			pos1Y,
			bodyData1[BODY_DATA_SHAPE_DATA],
			vertices2,
			manifold
		)
	elseif isCircle2 then
		local vertices1 = TLP2D_Body_getTransformedVertices(bodyData1, bodyCache1)
		local hit = physicsInternal.buildCirclePolygonManifold(
			pos2X,
			pos2Y,
			bodyData2[BODY_DATA_SHAPE_DATA],
			vertices1,
			manifold
		)
		if hit then
			manifold.normalX = -manifold.normalX
			manifold.normalY = -manifold.normalY
		end
		return hit
	else
		local vertices1 = TLP2D_Body_getTransformedVertices(bodyData1, bodyCache1)
		local vertices2 = TLP2D_Body_getTransformedVertices(bodyData2, bodyCache2)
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

function worldState.tryPair(worldData, bodyID, otherBodyID, stepIndex)
	if otherBodyID == bodyID then
		return
	end
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyData = bodiesData[bodyID]
	local otherBodyData = bodiesData[otherBodyID]
	if not bodyData or not otherBodyData then
		return
	end
	local bodyCache = bodyCaches[bodyID]
	local otherBodyCache = bodyCaches[otherBodyID]
	if not bodyCache or not otherBodyCache then
		return
	end
	local bodyType = bodyData[BODY_DATA_TYPE]
	local otherType = otherBodyData[BODY_DATA_TYPE]
	if bodyType ~= TLP2D_Body_Type_Dynamic and otherType ~= TLP2D_Body_Type_Dynamic then
		return
	end
	local lowerID, higherID = bodyID, otherBodyID
	if otherBodyID < bodyID then
		lowerID, higherID = otherBodyID, bodyID
	end
	local lowerCache = worldData.contactCache[lowerID]
	local record = lowerCache and lowerCache[higherID] or nil
	if not bodyHasCollisionShape(bodyData) or not bodyHasCollisionShape(otherBodyData) then
		if record and record.active then
			worldState.deactivateContact(worldData, record)
		end
		return
	end
	local aabb1 = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
	local aabb2 = TLP2D_Body_getTransformedAABB(otherBodyData, otherBodyCache)
	if not TLP2D_Collision_checkAABB(aabb1, aabb2) then
		if record and record.active then
			worldState.deactivateContact(worldData, record)
		end
		return
	end
	if not record then
		record = worldState.createContactRecord(worldData, lowerID, higherID)
	end
	if record.seenStep == stepIndex then
		return
	end
	record.seenStep = stepIndex
	local lowerData = bodiesData[lowerID]
	local higherData = bodiesData[higherID]
	local lowerBodyCache = bodyCaches[lowerID]
	local higherBodyCache = bodyCaches[higherID]
	local manifold = worldData.scratchManifold
	local hit = worldState.buildManifold(record, manifold, lowerData, lowerBodyCache, higherData, higherBodyCache)
	if hit then
		worldState.mergeManifold(worldData, record, manifold)
	elseif record.active then
		worldState.deactivateContact(worldData, record)
	end
end

function worldState.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
	bodyCache.boundaryMinX = false
	bodyCache.boundaryMaxX = false
	bodyCache.boundaryMinY = false
	bodyCache.boundaryMaxY = false
	local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
	local width = aabb[3] - aabb[1]
	local height = aabb[4] - aabb[2]
	local boundaryWidth = maxX - minX
	local boundaryHeight = maxY - minY
	local correctionX, correctionY = 0, 0
	local hitX, hitY = false, false
	if width >= boundaryWidth then
		correctionX = (minX + maxX) * 0.5 - (aabb[1] + aabb[3]) * 0.5
		hitX = true
		bodyCache.boundaryMinX = true
		bodyCache.boundaryMaxX = true
	elseif aabb[1] < minX then
		correctionX = minX - aabb[1]
		hitX = true
		bodyCache.boundaryMinX = true
	elseif aabb[3] > maxX then
		correctionX = maxX - aabb[3]
		hitX = true
		bodyCache.boundaryMaxX = true
	end
	if height >= boundaryHeight then
		correctionY = (minY + maxY) * 0.5 - (aabb[2] + aabb[4]) * 0.5
		hitY = true
		bodyCache.boundaryMinY = true
		bodyCache.boundaryMaxY = true
	elseif aabb[2] < minY then
		correctionY = minY - aabb[2]
		hitY = true
		bodyCache.boundaryMinY = true
	elseif aabb[4] > maxY then
		correctionY = maxY - aabb[4]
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
		bodyCache.needUpdateTransform = true
		bodyCache.spatialHashDirty = true
	end
end

function worldState.broadphase(worldData, stepIndex)
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyIDs = worldData.bodyIDs
	local mode = worldData.broadphase
	local spatialHashMap = worldData.spatialHashMap
	local broadphaseTree = worldData.broadphaseTree
	local queryStack = worldData.queryStack
	local queryResults = worldData.queryResults
	local spatialQueryScratch = worldData.spatialQueryScratch
	local activeCount = 0
	local staticCount = 0
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if bodyData and bodyCache then
			local bodyType = bodyData[BODY_DATA_TYPE]
			if bodyType == TLP2D_Body_Type_Static then
				if bodyHasCollisionShape(bodyData) then
					staticCount = staticCount + 1
				end
			else
				local active = false
				if bodyType == TLP2D_Body_Type_Dynamic then
					active = bodyCache.awake == true
				elseif bodyType == TLP2D_Body_Type_Kinematic then
					active = bodyData[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
						or bodyData[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
						or bodyData[BODY_DATA_ANGULAR_VELOCITY] ~= 0
				end
				if active and bodyHasCollisionShape(bodyData) then
					bodyCache.broadphaseActive = true
					activeCount = activeCount + 1
				end
			end
		end
	end
	if activeCount == 0 then
		return
	end
	-- Hybrid static pass: when there are few static bodies relative to active
	-- bodies, query the dynamic tree once per static AABB instead of querying
	-- the spatial hash once per active body. Hits are buffered per active body
	-- and reported before that body's tree results, so static contacts keep the
	-- deterministic body-order discovery of the hash backend while broadphase
	-- work stays proportional to the smaller side.
	local useStaticPass = mode == "hybrid" and staticCount > 0 and staticCount * 4 <= activeCount
	if useStaticPass then
		for i = 1, #bodyIDs do
			local bodyID = bodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if bodyData and bodyCache and bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Static
				and bodyHasCollisionShape(bodyData) then
				local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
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
					local otherCache = bodyCaches[otherID]
					if otherCache and otherCache.broadphaseActive then
						local hits = otherCache.broadphaseStaticHits
						if not hits then
							hits = {}
							otherCache.broadphaseStaticHits = hits
						end
						hits[#hits + 1] = bodyID
					end
					queryResults[c] = nil
				end
			end
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		if bodyData and bodyCache and bodyCache.broadphaseActive then
			local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
			if useStaticPass then
				local hits = bodyCache.broadphaseStaticHits
				if hits then
					for h = 1, #hits do
						worldState.tryPair(worldData, bodyID, hits[h], stepIndex)
						hits[h] = nil
					end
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
					worldState.tryPair(worldData, bodyID, queryResults[c].customData, stepIndex)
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
					worldState.tryPair(worldData, bodyID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			else
				-- Hybrid fallback: many static bodies relative to active bodies.
				-- Query the hash (statics) first and the tree (dynamic/kinematic)
				-- second, keeping static contacts ahead of dynamic contacts.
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
					worldState.tryPair(worldData, bodyID, queryResults[c].customData, stepIndex)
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
					worldState.tryPair(worldData, bodyID, queryResults[c].customData, stepIndex)
					queryResults[c] = nil
				end
			end
		end
	end
end

function worldState.pruneContacts(worldData, stepIndex)
	local contacts = worldData.contacts
	local i = #contacts
	while i >= 1 do
		local contact = contacts[i]
		if contact.seenStep ~= stepIndex then
			local cache1, cache2 = contact.cache1, contact.cache2
			if cache1.broadphaseActive or cache2.broadphaseActive then
				worldState.deactivateContact(worldData, contact)
			end
		end
		i = i - 1
	end
end
function worldState.findIslandRoot(worldData, bodyID)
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

function worldState.unionIslands(worldData, bodyID1, bodyID2)
	local root1 = worldState.findIslandRoot(worldData, bodyID1)
	local root2 = worldState.findIslandRoot(worldData, bodyID2)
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

function worldState.updateIslandsAndWake(worldData)
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyIDs = worldData.bodyIDs
	local contacts = worldData.contacts
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
			local cache = bodyCaches[bodyID]
			cache.islandParent = bodyID
			cache.islandRank = 1
			cache.islandAwake = false
		end
	end
	for c = 1, #contacts do
		local contact = contacts[c]
		local bodyData1, bodyData2 = contact.bodyData1, contact.bodyData2
		local type1, type2 = bodyData1[BODY_DATA_TYPE], bodyData2[BODY_DATA_TYPE]
		local cache1, cache2 = contact.cache1, contact.cache2
		if type1 == TLP2D_Body_Type_Dynamic and type2 == TLP2D_Body_Type_Dynamic then
			worldState.unionIslands(worldData, contact.bodyID1, contact.bodyID2)
		elseif type1 == TLP2D_Body_Type_Dynamic and type2 == TLP2D_Body_Type_Kinematic then
			if
				bodyData2[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData2[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData2[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			then
				cache1.sleepBlocked = true
				cache1.awake = true
				cache1.sleepTime = 0
			end
		elseif type2 == TLP2D_Body_Type_Dynamic and type1 == TLP2D_Body_Type_Kinematic then
			if
				bodyData1[BODY_DATA_LINEAR_VELOCITY_X] ~= 0
				or bodyData1[BODY_DATA_LINEAR_VELOCITY_Y] ~= 0
				or bodyData1[BODY_DATA_ANGULAR_VELOCITY] ~= 0
			then
				cache2.sleepBlocked = true
				cache2.awake = true
				cache2.sleepTime = 0
			end
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local cache = bodyCaches[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache.awake then
			local root = worldState.findIslandRoot(worldData, bodyID)
			bodyCaches[root].islandAwake = true
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local cache = bodyCaches[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and not cache.awake then
			local root = worldState.findIslandRoot(worldData, bodyID)
			if bodyCaches[root].islandAwake then
				cache.awake = true
				cache.sleepTime = 0
			end
		end
	end
end

function worldState.updateSleep(worldData, deltaTime)
	if not worldData.sleepingEnabled then
		return
	end
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyIDs = worldData.bodyIDs
	local linearThreshold = worldData.sleepLinearThreshold
	local linearThresholdSq = linearThreshold * linearThreshold
	local angularThreshold = worldData.sleepAngularThreshold
	local timeThreshold = worldData.sleepTimeThreshold
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic then
			local cache = bodyCaches[bodyID]
			cache.islandCanSleep = true
			cache.islandMinSleep = math_huge
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local cache = bodyCaches[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache.awake then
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
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local cache = bodyCaches[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache.awake then
			local root = worldState.findIslandRoot(worldData, bodyID)
			local rootCache = bodyCaches[root]
			if cache.sleepTime <= 0 or cache.sleepBlocked then
				rootCache.islandCanSleep = false
			end
			if cache.sleepTime < rootCache.islandMinSleep then
				rootCache.islandMinSleep = cache.sleepTime
			end
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local cache = bodyCaches[bodyID]
		if bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic and cache.awake then
			local root = worldState.findIslandRoot(worldData, bodyID)
			local rootCache = bodyCaches[root]
			if rootCache.islandCanSleep and rootCache.islandMinSleep >= timeThreshold then
				cache.awake = false
				cache.sleepTime = 0
				bodyData[BODY_DATA_LINEAR_VELOCITY_X] = 0
				bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = 0
				bodyData[BODY_DATA_ANGULAR_VELOCITY] = 0
			end
		end
	end
end

function worldState.physicsStep(worldData, deltaTime)
	worldData.stepIndex = worldData.stepIndex + 1
	local stepIndex = worldData.stepIndex
	local bodiesData = worldData.bodiesData
	local bodyCaches = worldData.bodyCaches
	local bodyIDs = worldData.bodyIDs
	local gravityX, gravityY = worldData.gravityX, worldData.gravityY
	local gravityDeltaX, gravityDeltaY = gravityX * deltaTime, gravityY * deltaTime
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyData = bodiesData[bodyID]
		local bodyCache = bodyCaches[bodyID]
		bodyCache.broadphaseActive = false
		bodyCache.boundaryMinX = false
		bodyCache.boundaryMaxX = false
		bodyCache.boundaryMinY = false
		bodyCache.boundaryMaxY = false
		local bodyType = bodyData[BODY_DATA_TYPE]
		if bodyType == TLP2D_Body_Type_Dynamic then
			bodyCache.positionCorrectionMagnitude = 0
			bodyCache.sleepBlocked = false
			if bodyCache.awake then
				if gravityDeltaX ~= 0 then
					bodyData[BODY_DATA_LINEAR_VELOCITY_X] = bodyData[BODY_DATA_LINEAR_VELOCITY_X] + gravityDeltaX
				end
				if gravityDeltaY ~= 0 then
					bodyData[BODY_DATA_LINEAR_VELOCITY_Y] = bodyData[BODY_DATA_LINEAR_VELOCITY_Y] + gravityDeltaY
				end
				TLP2D_Body_update(bodyData, bodyCache, deltaTime)
			end
		elseif bodyType == TLP2D_Body_Type_Kinematic then
			TLP2D_Body_update(bodyData, bodyCache, deltaTime)
		end
	end
	local boundary = worldData.boundary
	if boundary then
		local minX, minY, maxX, maxY = boundary[1], boundary[2], boundary[3], boundary[4]
		for i = 1, #bodyIDs do
			local bodyID = bodyIDs[i]
			local bodyData = bodiesData[bodyID]
			local bodyCache = bodyCaches[bodyID]
			if
				bodyData[BODY_DATA_TYPE] == TLP2D_Body_Type_Dynamic
				and bodyCache.awake
				and bodyHasCollisionShape(bodyData)
				then
				worldState.resolveBoundary(bodyData, bodyCache, minX, minY, maxX, maxY)
			end
		end
	end
	for i = 1, #bodyIDs do
		local bodyID = bodyIDs[i]
		local bodyCache = bodyCaches[bodyID]
		if bodyCache.spatialHashDirty or bodyCache.needUpdateTransform then
			worldState.syncBodyBroadphase(worldData, bodyID)
		end
	end
	worldState.broadphase(worldData, stepIndex)
	worldState.pruneContacts(worldData, stepIndex)
	worldState.updateIslandsAndWake(worldData)
	physicsInternal.prepareContacts(worldData)
	physicsInternal.warmStartContacts(worldData)
	physicsInternal.solveVelocityIterations(worldData)
	physicsInternal.solvePositionIterations(worldData)
	worldState.updateSleep(worldData, deltaTime)
end

function worldState.advance(worldData, deltaTime)
	worldState.assertBodiesHaveMaterials(worldData)
	local subSteps = worldData.subSteps
	local subDeltaTime = deltaTime / subSteps
	for _ = 1, subSteps do
		worldState.physicsStep(worldData, subDeltaTime)
	end
end

function worldState.validateDeltaTime(deltaTime)
	if type(deltaTime) ~= "number" then
		error("bad argument #2 'deltaTime': number expected got " .. type(deltaTime), 3)
	elseif not isNumber(deltaTime) then
		error("bad argument #2 'deltaTime': finite number expected", 3)
	end
end

--- Advance the simulation using the fixed-timestep accumulator. deltaTime
--- seconds are accumulated; up to maxSubSteps fixed steps are executed and
--- whole-step backlog beyond the cap is dropped while keeping the fractional
--- remainder. When fixed stepping is disabled with World.setFixedStep(id, nil)
--- tick advances directly by deltaTime through subSteps and returns 1.
--- Non-positive deltaTime does not advance and returns 0.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
---@return integer stepsFixed Number of fixed steps executed.
function TLP2D.World.tick(worldID, deltaTime)
	worldState.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return 0
	end
	local worldData = worldState.getDataOrError(worldID)
	local fixedStep = worldData.fixedStep
	if not fixedStep then
		worldState.advance(worldData, deltaTime)
		return 1
	end
	local accumulator = worldData.accumulator + deltaTime
	local maxSubSteps = worldData.maxSubSteps
	local steps = 0
	while accumulator >= fixedStep and steps < maxSubSteps do
		accumulator = accumulator - fixedStep
		steps = steps + 1
		worldState.advance(worldData, fixedStep)
	end
	if accumulator >= fixedStep then
		-- Dropped whole fixed steps retain only the fractional remainder so a
		-- slow frame cannot build an unbounded spiral backlog.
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
--- nothing. Deterministic for direct stepping or external fixed-step loops.
---@param worldID TLP2D.WorldID World ID.
---@param deltaTime number Elapsed time in seconds.
function TLP2D.World.step(worldID, deltaTime)
	worldState.validateDeltaTime(deltaTime)
	if deltaTime <= 0 then
		return
	end
	local worldData = worldState.getDataOrError(worldID)
	worldState.advance(worldData, deltaTime)
end

--- Get the number of active cached contacts, including sleeping contacts.
---@param worldID TLP2D.WorldID World ID.
---@return integer count Active contact count.
function TLP2D.World.getContactCount(worldID)
	return #worldState.getDataOrError(worldID).contacts
end

--- Return fresh detached debug snapshots of all active contacts, including
--- body IDs, canonical normal, depth, point count and per-point position,
--- depth, feature ID and accumulated normal/tangent impulses. Each snapshot
--- and point table is newly allocated.
---@param worldID TLP2D.WorldID World ID.
---@return TLP2D.ContactSnapshot[] contacts Active contact snapshots.
function TLP2D.World.getContacts(worldID)
	local contacts = worldState.getDataOrError(worldID).contacts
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
				normalImpulse = point.normalImpulse,
				tangentImpulse = point.tangentImpulse,
			}
		end
		result[i] = {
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
--- Serialize all bodies in the world to a snapshot string (materials are
--- recorded by name). Raises when a body is in an invalid state.
---@param worldID TLP2D.WorldID World ID.
---@return string buffer Serialized snapshot.
function TLP2D.World.serialize(worldID)
	local worldData = worldState.getDataOrError(worldID)
	return TLP2D.Serializer.serialize(worldData.bodyLatestID, worldData.bodiesData)
end

function worldState.validateRestoreBody(bodyID, bodyData)
	local context = "serialized body " .. tostring(bodyID)
	if type(bodyData) ~= "table" then
		error(context .. " data must be a table", 0)
	end
	if bodyData[BODY_DATA_ID] ~= bodyID then
		error(context .. " bodyID field does not match its key", 0)
	end
	local bodyType = bodyData[BODY_DATA_TYPE]
	if
		bodyType ~= TLP2D_Body_Type_Static
		and bodyType ~= TLP2D_Body_Type_Kinematic
		and bodyType ~= TLP2D_Body_Type_Dynamic
	then
		error(context .. " has an invalid body type", 0)
	end
	for _, index in ipairs({
		BODY_DATA_POSITION_X,
		BODY_DATA_POSITION_Y,
		BODY_DATA_LINEAR_VELOCITY_X,
		BODY_DATA_LINEAR_VELOCITY_Y,
		BODY_DATA_ROTATION,
		BODY_DATA_ANGULAR_VELOCITY,
	}) do
		if not isNumber(bodyData[index]) then
			error(context .. " has a non-finite numeric state field", 0)
		end
	end
	local materialData = materials[bodyData[BODY_DATA_MATERIAL]]
	if not materialData then
		error(context .. " references an unknown material", 0)
	end
	local shape = bodyData[BODY_DATA_SHAPE]
	local shapeData = bodyData[BODY_DATA_SHAPE_DATA]
	local normalizedShapeData
	if shape == TLP2D_Shape_Type_None then
		normalizedShapeData = 0
	elseif shape == TLP2D_Shape_Type_Circle then
		if not isNumber(shapeData) or shapeData <= 0 then
			error(context .. " has an invalid circle radius", 0)
		end
		normalizedShapeData = shapeData
	elseif shape == TLP2D_Shape_Type_Rectangle then
		if
			type(shapeData) ~= "table"
			or not isNumber(shapeData[1])
			or shapeData[1] <= 0
			or not isNumber(shapeData[2])
			or shapeData[2] <= 0
		then
			error(context .. " has invalid rectangle shape data", 0)
		end
		normalizedShapeData = { shapeData[1], shapeData[2] }
	elseif shape == TLP2D_Shape_Type_Polygon then
		local ok, normalized = pcall(shapeNormalizePolygonVertices, shapeData, 3, "shapeData", 1)
		if not ok then
			error(context .. " has invalid polygon shape data: " .. tostring(normalized), 0)
		end
		normalizedShapeData = normalized
	else
		error(context .. " has an invalid shape type", 0)
	end
	return {
		bodyID,
		bodyType,
		bodyData[BODY_DATA_POSITION_X],
		bodyData[BODY_DATA_POSITION_Y],
		bodyData[BODY_DATA_LINEAR_VELOCITY_X],
		bodyData[BODY_DATA_LINEAR_VELOCITY_Y],
		bodyData[BODY_DATA_ROTATION],
		bodyData[BODY_DATA_ANGULAR_VELOCITY],
		materialData.id,
		shape,
		normalizedShapeData,
	}
end

function worldState.buildBodiesFromDeserialized(latestBodyID, bodiesData, gridSize, maximumCells, broadphase)
	if not isInteger(latestBodyID) or latestBodyID < 0 then
		error("latestBodyID must be a non-negative integer", 0)
	end
	if type(bodiesData) ~= "table" then
		error("bodies data must be a table", 0)
	end
	local validated = {}
	local maxBodyID = 0
	for rawBodyID, bodyData in pairs(bodiesData) do
		if not isInteger(rawBodyID) or rawBodyID < 1 then
			error("invalid body id " .. tostring(rawBodyID), 0)
		end
		if rawBodyID > maxBodyID then
			maxBodyID = rawBodyID
		end
		validated[#validated + 1] = worldState.validateRestoreBody(rawBodyID, bodyData)
	end
	if latestBodyID < maxBodyID then
		error("latestBodyID is smaller than the largest body id " .. tostring(maxBodyID), 0)
	end
	table_sort(validated, function(a, b)
		return a[1] < b[1]
	end)
	local newBodiesData = {}
	local newBodyCaches = {}
	local newBodyIDs = {}
	local newSpatialHashMap = TLP2D.SpatialHashMap.new(gridSize, maximumCells)
	local newBroadphaseTree = TLP2D.DynAABBTree.new()
	for i = 1, #validated do
		local validatedBody = validated[i]
		local bodyID = validatedBody[1]
		local bodyData, bodyCache = TLP2D_Body_create(
			bodyID,
			validatedBody[2],
			validatedBody[9],
			validatedBody[10],
			validatedBody[11]
		)
		for index = 1, 11 do
			bodyData[index] = validatedBody[index]
		end
		bodyCache.spatialHashMapElementID = newSpatialHashMap:addElement(bodyID)
		bodyCache.treeElementID = newBroadphaseTree:addElement(bodyID)
		worldState.markBodyGeometryDirty(bodyCache)
		newBodiesData[bodyID] = bodyData
		newBodyCaches[bodyID] = bodyCache
		newBodyIDs[#newBodyIDs + 1] = bodyID
		if bodyHasCollisionShape(bodyData) then
			local aabb = TLP2D_Body_getTransformedAABB(bodyData, bodyCache)
			local bodyType = bodyData[BODY_DATA_TYPE]
			local kind
			if broadphase == "tree" then
				kind = 2
			elseif broadphase == "hash" then
				kind = 1
			elseif bodyType == TLP2D_Body_Type_Static then
				kind = 1
			else
				kind = 2
			end
			if kind == 1 then
				newSpatialHashMap:updateElement(
					bodyCache.spatialHashMapElementID,
					aabb[1],
					aabb[2],
					aabb[3],
					aabb[4]
				)
			else
				newBroadphaseTree:updateElement(bodyCache.treeElementID, aabb[1], aabb[2], aabb[3], aabb[4])
			end
			bodyCache.broadphasePlacement = kind
		end
		bodyCache.spatialHashDirty = false
	end
	return {
		latestBodyID = latestBodyID,
		bodiesData = newBodiesData,
		bodyCaches = newBodyCaches,
		bodyIDs = newBodyIDs,
		spatialHashMap = newSpatialHashMap,
		broadphaseTree = newBroadphaseTree,
	}
end

--- Replace the bodies in worldID with a serialized snapshot. The payload is
--- completely decoded and validated before anything changes, so malformed
--- input raises and leaves the world untouched. Existing body IDs and
--- wrappers are invalidated on success. World boundary, timestep, gravity,
--- sleep and solver settings and grid size are preserved; contact caches are
--- rebuilt from scratch and restored bodies start awake.
---@param worldID TLP2D.WorldID World ID.
---@param bodiesBuffer string Snapshot produced by serialize().
function TLP2D.World.deserialize(worldID, bodiesBuffer)
	local worldData = worldState.getDataOrError(worldID)
	if type(bodiesBuffer) ~= "string" then
		error("bad argument #2 'bodiesBuffer': string expected got " .. type(bodiesBuffer), 2)
	end
	local ok, latestBodyID, bodiesData = pcall(TLP2D.Serializer.deserialize, bodiesBuffer)
	if not ok then
		error("bad argument #2 'bodiesBuffer': failed to deserialize bodies: " .. tostring(latestBodyID), 2)
	end
	local gridSize = worldData.spatialHashMap:getGridSize()
	local maximumCells = worldData.spatialHashMap:getMaximumCells()
	local broadphase = worldData.broadphase
	local buildOK, built = pcall(
		worldState.buildBodiesFromDeserialized,
		latestBodyID,
		bodiesData,
		gridSize,
		maximumCells,
		broadphase
	)
	if not buildOK then
		error("bad argument #2 'bodiesBuffer': invalid serialized bodies: " .. tostring(built), 2)
	end
	worldData.bodyLatestID = built.latestBodyID
	worldData.bodiesData = built.bodiesData
	worldData.bodyCaches = built.bodyCaches
	worldData.bodyIDs = built.bodyIDs
	worldData.spatialHashMap = built.spatialHashMap
	worldData.broadphaseTree = built.broadphaseTree
	worldData.freeBodyIDList = {}
	worldData.contacts = {}
	worldData.contactCache = {}
end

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
	local newproxyFunction = select(2, pcall(function()
		---@diagnostic disable-next-line: deprecated, undefined-field
		return _G.newproxy
	end))
	if type(newproxyFunction) == "function" then
 		local getmetatableFunction = select(2, pcall(function()
 			return _G.getmetatable
 		end))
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
	-- Luau builds without newproxy can rely on the native table __gc hook.
	setObjectMetatable = function(object, index, gc)
		return setmetatable(object, {
			__index = index,
			__gc = gc,
		})
	end
end

--- Whether the object-oriented API (TLP2D.WorldObject / TLP2D.BodyObject) is
--- available in this environment (requires proxy finalizers or table __gc).
---@type boolean
TLP2D.Object = setObjectMetatable ~= nil

if setObjectMetatable then
	--#region Body Object

	--- Body object: a lightweight OO wrapper around a body ID and its owning
	--- WorldObject. Methods delegate to TLP2D.World. Use exists() to test
	--- validity and delete() to destroy the underlying body; other body
	--- methods raise through the World API after deletion or world destruction.
	---@class TLP2D.BodyObject
	---@field _world TLP2D.WorldObject Owning world wrapper.
	---@field _bodyID TLP2D.BodyID Body ID (0 after deletion).
	TLP2D.BodyObject = {}

	--- Delete the live body from its world and remove this wrapper from the
	--- world's wrapper list. Safe to call more than once; returns true only when
	--- a live body was actually deleted, false for an already deleted wrapper.
	---@return boolean deleted True when a live body was destroyed.
	function TLP2D.BodyObject:delete()
		local bodyID = self._bodyID
		if bodyID == 0 then
			return false
		end
		self._bodyID = 0
		local worldObject = self._world
		if worldObject then
			local bodies = worldObject._bodies
			if bodies then
				TLP2D.Utils.listFastRemoveFirst(bodies, self)
			end
			local worldID = worldObject._worldID
			if worldID ~= 0 and TLP2D.World.exists(worldID) and TLP2D.World.hasBody(worldID, bodyID) then
				TLP2D.World.destroyBody(worldID, bodyID)
			end
		end
		return true
	end

	--- Get this wrapper's body ID (0 after deletion).
	---@return TLP2D.BodyID bodyID Body ID, or 0 when deleted.
	function TLP2D.BodyObject:getID()
		return self._bodyID
	end

	--- Get the WorldObject that owns this body wrapper.
	---@return TLP2D.WorldObject worldOwner Owning world wrapper.
	function TLP2D.BodyObject:getWorld()
		return self._world
	end

	--- Test whether the underlying body still exists in a live world.
	---@return boolean exists True when the body is alive.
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

	--- Get the body's simulation type.
	---@return TLP2D.BodyType bodyType Static, Kinematic or Dynamic.
	function TLP2D.BodyObject:getType()
		return TLP2D.World.getBodyType(self._world._worldID, self._bodyID)
	end

	--- Get the body's position in world units.
	---@return number x Position X.
	---@return number y Position Y.
	function TLP2D.BodyObject:getPosition()
		return TLP2D.World.getBodyPosition(self._world._worldID, self._bodyID)
	end

	--- Teleport the body to (x, y), validating finite values and waking it.
	---@param x number New position X.
	---@param y number New position Y.
	function TLP2D.BodyObject:setPosition(x, y)
		TLP2D.World.setBodyPosition(self._world._worldID, self._bodyID, x, y)
	end

	--- Translate the body by (dx, dy), validating finite deltas and waking it.
	---@param dx number Position delta X.
	---@param dy number Position delta Y.
	function TLP2D.BodyObject:changePosition(dx, dy)
		TLP2D.World.changeBodyPosition(self._world._worldID, self._bodyID, dx, dy)
	end

	--- Get the body's linear velocity in units per second.
	---@return number vx Velocity X.
	---@return number vy Velocity Y.
	function TLP2D.BodyObject:getVelocity()
		return TLP2D.World.getBodyVelocity(self._world._worldID, self._bodyID)
	end

	--- Set the body's linear velocity in units per second and wake it.
	---@param vx number Velocity X.
	---@param vy number Velocity Y.
	function TLP2D.BodyObject:setVelocity(vx, vy)
		TLP2D.World.setBodyVelocity(self._world._worldID, self._bodyID, vx, vy)
	end

	--- Add (dvx, dvy) to the body's linear velocity and wake it.
	---@param dvx number Velocity delta X.
	---@param dvy number Velocity delta Y.
	function TLP2D.BodyObject:changeVelocity(dvx, dvy)
		TLP2D.World.changeBodyVelocity(self._world._worldID, self._bodyID, dvx, dvy)
	end

	--- Get the body's rotation in radians.
	---@return number rotation Rotation angle in radians.
	function TLP2D.BodyObject:getRotation()
		return TLP2D.World.getBodyRotation(self._world._worldID, self._bodyID)
	end

	--- Set the body's rotation in radians, waking it and refreshing geometry.
	---@param rotation number New rotation angle in radians.
	function TLP2D.BodyObject:setRotation(rotation)
		TLP2D.World.setBodyRotation(self._world._worldID, self._bodyID, rotation)
	end

	--- Add deltaRotation radians to the body's rotation and wake it.
	---@param deltaRotation number Rotation delta in radians.
	function TLP2D.BodyObject:changeRotation(deltaRotation)
		TLP2D.World.changeBodyRotation(self._world._worldID, self._bodyID, deltaRotation)
	end

	--- Get the body's angular velocity in radians per second.
	---@return number angularVelocity Angular velocity in radians per second.
	function TLP2D.BodyObject:getAngularVelocity()
		return TLP2D.World.getBodyAngularVelocity(self._world._worldID, self._bodyID)
	end

	--- Set the body's angular velocity in radians per second and wake it.
	---@param angularVelocity number Angular velocity in radians per second.
	function TLP2D.BodyObject:setAngularVelocity(angularVelocity)
		TLP2D.World.setBodyAngularVelocity(self._world._worldID, self._bodyID, angularVelocity)
	end

	--- Add deltaAngularVelocity radians per second to the body and wake it.
	---@param deltaAngularVelocity number Angular velocity delta in radians per second.
	function TLP2D.BodyObject:changeAngularVelocity(deltaAngularVelocity)
		TLP2D.World.changeBodyAngularVelocity(self._world._worldID, self._bodyID, deltaAngularVelocity)
	end

	--- Get the ID of the body's material.
	---@return TLP2D.MaterialID materialID Registered material ID.
	function TLP2D.BodyObject:getMaterial()
		return TLP2D.World.getBodyMaterial(self._world._worldID, self._bodyID)
	end

	--- Assign a material by ID, name or record. Recomputes mass on demand and
	--- wakes the body; raises when the material does not exist.
	---@param material TLP2D.MaterialRef Material ID, registered name or record.
	function TLP2D.BodyObject:setMaterial(material)
		TLP2D.World.setBodyMaterial(self._world._worldID, self._bodyID, material)
	end

	--- Get the body's shape type.
	---@return TLP2D.BodyShape shape None, Circle, Rectangle or Polygon.
	function TLP2D.BodyObject:getShape()
		return TLP2D.World.getBodyShape(self._world._worldID, self._bodyID)
	end

	--- Get a detached copy of the body's shape payload (circle radius number,
	--- rectangle { width, height }, polygon vertex list or 0 when shapeless).
	---@return TLP2D.ShapeData shapeData Copy of the shape payload.
	function TLP2D.BodyObject:getShapeData()
		return TLP2D.World.getBodyData(self._world._worldID, self._bodyID)
	end

	--- Get the circle radius, or 0 for non-circle shapes.
	---@return number radius Circle radius or 0.
	function TLP2D.BodyObject:getRadius()
		return TLP2D.World.getBodyRadius(self._world._worldID, self._bodyID)
	end

	--- Get a detached copy of the transformed world-space vertices (empty for
	--- circles and shapeless bodies).
	---@return TLP2D.Vertex[] vertices World-space vertex copies.
	function TLP2D.BodyObject:getVertices()
		return TLP2D.World.getBodyVertices(self._world._worldID, self._bodyID)
	end

	--- Get the circle radius, or otherwise a detached copy of the world-space
	--- vertices (empty for shapeless bodies).
	---@return number|TLP2D.Vertex[] shapeRadiusOrVertices Circle radius or world-space vertices.
	function TLP2D.BodyObject:getRadiusOrVertices()
		return TLP2D.World.getBodyShapeRadiusOrVertices(self._world._worldID, self._bodyID)
	end

	--- Get the body's world-space AABB.
	---@return number minX Minimum X.
	---@return number minY Minimum Y.
	---@return number maxX Maximum X.
	---@return number maxY Maximum Y.
	function TLP2D.BodyObject:getAABB()
		return TLP2D.World.getBodyAABB(self._world._worldID, self._bodyID)
	end

	--- Get mass and inverse mass (0, 0 for static/kinematic bodies).
	---@return number mass Mass.
	---@return number invMass Inverse mass.
	function TLP2D.BodyObject:getMass()
		return TLP2D.World.getBodyMass(self._world._worldID, self._bodyID)
	end

	--- Get rotational inertia about the body origin and its inverse.
	---@return number angularMass Rotational inertia.
	---@return number invAngularMass Inverse rotational inertia.
	function TLP2D.BodyObject:getAngularMass()
		return TLP2D.World.getBodyAngularMass(self._world._worldID, self._bodyID)
	end

	--- Test whether the body is awake (non-dynamic bodies always report true).
	---@return boolean awake True when awake.
	function TLP2D.BodyObject:isAwake()
		return TLP2D.World.isBodyAwake(self._world._worldID, self._bodyID)
	end

	--- Wake the dynamic body and reset its sleep timer. For a static or
	--- kinematic body all dynamic bodies in the world are woken.
	function TLP2D.BodyObject:wake()
		TLP2D.World.wakeBody(self._world._worldID, self._bodyID)
	end

	--- Put the dynamic body to sleep immediately, zeroing its velocities.
	--- No-op for static or kinematic bodies.
	function TLP2D.BodyObject:sleep()
		TLP2D.World.sleepBody(self._world._worldID, self._bodyID)
	end

	--- Replace the shape with a circle, refreshing bounds, mass and contacts
	--- and waking the body. Radius must be a finite number greater than 0.
	---@param radius number Circle radius.
	function TLP2D.BodyObject:setShapeCircle(radius)
		TLP2D.World.setBodyShapeCircle(self._world._worldID, self._bodyID, radius)
	end

	--- Replace the shape with a convex polygon (validated, cloned and normalized
	--- to counter-clockwise winding), refreshing bounds, mass and contacts.
	---@param vertices TLP2D.Vertex[] Convex polygon vertices in body-local space.
	function TLP2D.BodyObject:setShapePolygon(vertices)
		TLP2D.World.setBodyShapePolygon(self._world._worldID, self._bodyID, vertices)
	end

	--- Replace the shape with a rectangle, refreshing bounds, mass and contacts
	--- and waking the body. Width and height must be finite numbers greater than 0.
	---@param width number Full rectangle width.
	---@param height number Full rectangle height.
	function TLP2D.BodyObject:setShapeRectangle(width, height)
		TLP2D.World.setBodyShapeRectangle(self._world._worldID, self._bodyID, width, height)
	end

	--#endregion

	--#region World Object

	--- World object: an OO wrapper owning one physics world and every body
	--- wrapper created through it. Methods delegate to TLP2D.World. Use
	--- exists() to test validity and delete() to destroy the world; world
	--- methods raise through the World API after deletion.
	---@class TLP2D.WorldObject
	---@field _worldID TLP2D.WorldID World ID (0 after deletion).
	---@field _bodies TLP2D.BodyObject[] Body wrappers owned by this world.
	TLP2D.WorldObject = {}

	--- Create a new WorldObject wrapping a fresh physics world. Accepts the
	--- same optional options table as TLP2D.World.create(options).
	---@param options? { gridSize?: number, maximumCells?: integer } Optional spatial-hash configuration.
	---@return TLP2D.WorldObject worldObject New world wrapper.
	function TLP2D.WorldObject.new(options)
		local worldObject = {
			_worldID = TLP2D.World.create(options),
			_bodies = {},
		}
		setObjectMetatable(worldObject, TLP2D.WorldObject, TLP2D.WorldObject.delete)
		return worldObject
	end

	--- Destroy the underlying world and invalidate every body wrapper owned by
	--- this world. Safe to call more than once; later calls are no-ops.
	function TLP2D.WorldObject:delete()
		local worldID = self._worldID
		if worldID == 0 then
			return
		end
		local bodies = self._bodies
		self._bodies = {}
		for i = 1, #bodies do
			bodies[i]._bodyID = 0
		end
		self._worldID = 0
		if TLP2D.World.exists(worldID) then
			TLP2D.World.clearBodies(worldID)
			TLP2D.World.destroy(worldID)
		end
	end

	--- Get the underlying world ID (0 after deletion).
	---@return TLP2D.WorldID worldID World ID, or 0 when deleted.
	function TLP2D.WorldObject:getID()
		return self._worldID
	end

	--- Test whether the underlying physics world is still alive.
	---@return boolean exists True when the world exists.
	function TLP2D.WorldObject:exists()
		return self._worldID ~= 0 and TLP2D.World.exists(self._worldID)
	end

	local function newBodyObject(worldObject, create)
		local bodyObject = {
			_world = worldObject,
			_bodyID = create(worldObject._worldID),
		}
		setObjectMetatable(bodyObject, TLP2D.BodyObject, TLP2D.BodyObject.delete)
		worldObject._bodies[#worldObject._bodies + 1] = bodyObject
		return bodyObject
	end

	--- Create and wrap a new static body in this world.
	---@return TLP2D.BodyObject bodyObject New static body wrapper.
	function TLP2D.WorldObject:newStaticBody()
		return newBodyObject(self, TLP2D.World.createStaticBody)
	end

	--- Create and wrap a new kinematic body in this world.
	---@return TLP2D.BodyObject bodyObject New kinematic body wrapper.
	function TLP2D.WorldObject:newKinematicBody()
		return newBodyObject(self, TLP2D.World.createKinematicBody)
	end

	--- Create and wrap a new dynamic body in this world.
	---@return TLP2D.BodyObject bodyObject New dynamic body wrapper.
	function TLP2D.WorldObject:newDynamicBody()
		return newBodyObject(self, TLP2D.World.createDynamicBody)
	end

	--- Get the number of live body wrappers owned by this world.
	---@return integer count Body wrapper count.
	function TLP2D.WorldObject:getBodyCount()
		return #self._bodies
	end

	--- Iterate live body wrappers in creation order using the generic-for
	--- triple returned by ipairs().
	---@return fun(tbl: TLP2D.BodyObject[], index: integer): TLP2D.BodyObject
	---@return TLP2D.BodyObject[]
	---@return integer
	function TLP2D.WorldObject:iterateBodies()
		return ipairs(self._bodies)
	end

	--- Remove all bodies from the underlying world, clear cached contacts and
	--- invalidate every body wrapper owned by this world.
	function TLP2D.WorldObject:clearBodies()
		local bodies = self._bodies
		self._bodies = {}
		for i = 1, #bodies do
			bodies[i]._bodyID = 0
		end
		TLP2D.World.clearBodies(self._worldID)
	end

	--- Get the world's rectangular boundary; returns nil, 0, 0, 0 when disabled.
	---@return number? minX Minimum X, or nil when disabled.
	---@return number minY Minimum Y.
	---@return number maxX Maximum X.
	---@return number maxY Maximum Y.
	function TLP2D.WorldObject:getBoundary()
		return TLP2D.World.getBoundary(self._worldID)
	end

	--- Set the rectangular boundary (minX, minY, maxX, maxY), or pass no
	--- arguments/all nil to remove it and wake all dynamic bodies.
	---@param minX? number Minimum X, or nil to clear.
	---@param minY? number Minimum Y, or nil to clear.
	---@param maxX? number Maximum X, or nil to clear.
	---@param maxY? number Maximum Y, or nil to clear.
	function TLP2D.WorldObject:setBoundary(minX, minY, maxX, maxY)
		TLP2D.World.setBoundary(self._worldID, minX, minY, maxX, maxY)
	end

	--- Get the spatial-hash cell size in world units.
	---@return number gridSize Positive cell size.
	function TLP2D.WorldObject:getGridSize()
		return TLP2D.World.getGridSize(self._worldID)
	end

	--- Change the spatial-hash cell size and rebuild existing placements.
	---@param size number Positive finite cell size.
	function TLP2D.WorldObject:setGridSize(size)
		TLP2D.World.setGridSize(self._worldID, size)
	end

	--- Get the spatial-hash maximum cell footprint.
	---@return integer maximumCells Positive integer cell limit.
	function TLP2D.WorldObject:getSpatialHashMapMaximumCells()
		return TLP2D.World.getSpatialHashMapMaximumCells(self._worldID)
	end

	--- Set the spatial-hash maximum cell footprint (positive integer).
	---@param maximumCells integer Positive integer cell limit.
	function TLP2D.WorldObject:setSpatialHashMapMaximumCells(maximumCells)
		TLP2D.World.setSpatialHashMapMaximumCells(self._worldID, maximumCells)
	end

	--- Get the broadphase backend mode.
	---@return "hybrid"|"hash"|"tree" mode Active broadphase mode.
	function TLP2D.WorldObject:getBroadphase()
		return TLP2D.World.getBroadphase(self._worldID)
	end

	--- Select the broadphase backend: "hybrid", "hash" or "tree".
	---@param mode "hybrid"|"hash"|"tree" Broadphase mode.
	function TLP2D.WorldObject:setBroadphase(mode)
		TLP2D.World.setBroadphase(self._worldID, mode)
	end

	--- Advance the simulation through the fixed-timestep accumulator. Returns
	--- the number of fixed steps executed (see TLP2D.World.tick).
	---@param deltaTime number Elapsed time in seconds.
	---@return integer stepsFixed Number of fixed steps executed.
	function TLP2D.WorldObject:tick(deltaTime)
		return TLP2D.World.tick(self._worldID, deltaTime)
	end

	--- Advance directly by deltaTime seconds without the fixed-step accumulator,
	--- split into the world's current subSteps equal physics steps.
	---@param deltaTime number Elapsed time in seconds.
	function TLP2D.WorldObject:step(deltaTime)
		TLP2D.World.step(self._worldID, deltaTime)
	end

	--- Get velocity-solver iterations per physics substep.
	---@return integer iterations Solver iteration count.
	function TLP2D.WorldObject:getSolverIterations()
		return TLP2D.World.getSolverIterations(self._worldID)
	end

	--- Set velocity-solver iterations per physics substep (positive values are
	--- floored and clamped to at least 1; <= 0 resets to the default).
	---@param iterations number Solver iteration count.
	function TLP2D.WorldObject:setSolverIterations(iterations)
		TLP2D.World.setSolverIterations(self._worldID, iterations)
	end

	--- Get the number of equal physics substeps per direct step/fixed tick.
	---@return integer subSteps Physics substep count.
	function TLP2D.WorldObject:getSubSteps()
		return TLP2D.World.getSubSteps(self._worldID)
	end

	--- Set the number of equal physics substeps per direct step/fixed tick.
	---@param subSteps number Physics substep count.
	function TLP2D.WorldObject:setSubSteps(subSteps)
		TLP2D.World.setSubSteps(self._worldID, subSteps)
	end

	--- Get position-correction iterations per physics substep.
	---@return integer iterations Position iteration count.
	function TLP2D.WorldObject:getPositionIterations()
		return TLP2D.World.getPositionIterations(self._worldID)
	end

	--- Set position-correction iterations per physics substep.
	---@param iterations number Position iteration count.
	function TLP2D.WorldObject:setPositionIterations(iterations)
		TLP2D.World.setPositionIterations(self._worldID, iterations)
	end

	--- Get the penetration-correction factor in [0, 1].
	---@return number correction Position-correction factor.
	function TLP2D.WorldObject:getPositionCorrection()
		return TLP2D.World.getPositionCorrection(self._worldID)
	end

	--- Set the penetration-correction factor (finite number in [0, 1]).
	---@param correction number Position-correction factor between 0 and 1.
	function TLP2D.WorldObject:setPositionCorrection(correction)
		TLP2D.World.setPositionCorrection(self._worldID, correction)
	end

	--- Get the penetration depth tolerated by the position solver.
	---@return number slop Non-negative penetration slop.
	function TLP2D.WorldObject:getPenetrationSlop()
		return TLP2D.World.getPenetrationSlop(self._worldID)
	end

	--- Set the penetration depth tolerated by the position solver.
	---@param slop number Non-negative penetration slop.
	function TLP2D.WorldObject:setPenetrationSlop(slop)
		TLP2D.World.setPenetrationSlop(self._worldID, slop)
	end

	--- Get the approach-speed threshold below which restitution is suppressed.
	---@return number threshold Non-negative velocity threshold.
	function TLP2D.WorldObject:getRestitutionThreshold()
		return TLP2D.World.getRestitutionThreshold(self._worldID)
	end

	--- Set the approach-speed threshold below which collisions are inelastic.
	---@param threshold number Non-negative velocity threshold.
	function TLP2D.WorldObject:setRestitutionThreshold(threshold)
		TLP2D.World.setRestitutionThreshold(self._worldID, threshold)
	end


	--- Configure the fixed timestep used by tick(). Pass nil for fixedDeltaTime
	--- to disable fixed stepping and reset the accumulator. maxSubSteps is
	--- optional and must be at least 1 when provided.
	---@param fixedDeltaTime? number Fixed step in seconds (> 0), or nil to disable.
	---@param maxSubSteps? number Maximum fixed steps per tick (>= 1).
	function TLP2D.WorldObject:setFixedStep(fixedDeltaTime, maxSubSteps)
		TLP2D.World.setFixedStep(self._worldID, fixedDeltaTime, maxSubSteps)
	end

	--- Get fixedDeltaTime (nil when disabled), maxSubSteps and the fractional
	--- accumulator value.
	---@return number? fixedDeltaTime Fixed step in seconds, or nil when disabled.
	---@return integer maxSubSteps Maximum fixed steps per tick.
	---@return number accumulator Unconsumed fractional time in seconds.
	function TLP2D.WorldObject:getFixedStep()
		return TLP2D.World.getFixedStep(self._worldID)
	end

	--- Set gravity acceleration in units per second squared, applied to awake
	--- dynamic bodies every physics substep. Changing the value wakes all dynamics.
	---@param gx number Gravity acceleration X.
	---@param gy number Gravity acceleration Y.
	function TLP2D.WorldObject:setGravity(gx, gy)
		TLP2D.World.setGravity(self._worldID, gx, gy)
	end

	--- Get gravity acceleration in units per second squared.
	---@return number gx Gravity acceleration X.
	---@return number gy Gravity acceleration Y.
	function TLP2D.WorldObject:getGravity()
		return TLP2D.World.getGravity(self._worldID)
	end

	--- Enable or disable automatic sleeping. Disabling wakes every dynamic body.
	---@param enabled boolean True to allow sleeping.
	function TLP2D.WorldObject:setSleepingEnabled(enabled)
		TLP2D.World.setSleepingEnabled(self._worldID, enabled)
	end

	--- Test whether automatic sleeping is enabled.
	---@return boolean enabled True when sleeping is enabled.
	function TLP2D.WorldObject:getSleepingEnabled()
		return TLP2D.World.getSleepingEnabled(self._worldID)
	end

	--- Set linear, angular and time sleep thresholds (non-negative finite numbers).
	---@param linearThreshold number Linear speed threshold.
	---@param angularThreshold number Angular speed threshold.
	---@param timeThreshold number Seconds of low motion required before sleeping.
	function TLP2D.WorldObject:setSleepSettings(linearThreshold, angularThreshold, timeThreshold)
		TLP2D.World.setSleepSettings(self._worldID, linearThreshold, angularThreshold, timeThreshold)
	end

	--- Get the linear, angular and time sleep thresholds.
	---@return number linearThreshold Linear speed threshold.
	---@return number angularThreshold Angular speed threshold.
	---@return number timeThreshold Seconds of low motion required before sleeping.
	function TLP2D.WorldObject:getSleepSettings()
		return TLP2D.World.getSleepSettings(self._worldID)
	end

	--- Get the number of active cached contacts (including sleeping contacts).
	---@return integer count Active contact count.
	function TLP2D.WorldObject:getContactCount()
		return TLP2D.World.getContactCount(self._worldID)
	end

	--- Get fresh detached snapshots of all active contacts for debugging and tests.
	---@return TLP2D.ContactSnapshot[] contacts Active contact snapshots.
	function TLP2D.WorldObject:getContacts()
		return TLP2D.World.getContacts(self._worldID)
	end

	--- Serialize all bodies in this world to a snapshot string (materials stored
	--- by name).
	---@return string buffer Serialized snapshot.
	function TLP2D.WorldObject:serialize()
		return TLP2D.World.serialize(self._worldID)
	end

	--- Replace the world bodies from a snapshot. Existing body objects are
	--- invalidated only when deserialization succeeds; on error the world and
	--- all body objects stay untouched. World settings are preserved.
	---@param bodiesBuffer string Snapshot produced by serialize().
	function TLP2D.WorldObject:deserialize(bodiesBuffer)
		TLP2D.World.deserialize(self._worldID, bodiesBuffer)
		local bodies = self._bodies
		self._bodies = {}
		for i = 1, #bodies do
			bodies[i]._bodyID = 0
		end
	end

	--#endregion
end

--#endregion

return TLP2D
