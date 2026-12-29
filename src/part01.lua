-- TinyLuaPhysics2D v1.0.3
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
TLP2D.version = "1.0.3"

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
