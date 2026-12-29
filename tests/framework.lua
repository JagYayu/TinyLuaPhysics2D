-- Tiny test framework for TinyLuaPhysics. No external dependencies.
local T = {}
local tests = {}
local suiteName = "(root)"

function T.suite(name)
	suiteName = tostring(name)
end

function T.test(name, fn)
	tests[#tests + 1] = { name = suiteName .. " :: " .. tostring(name), fn = fn }
end

local function formatValue(value)
	if type(value) == "string" then
		return string.format("%q", value)
	elseif type(value) == "table" then
		return "<table>"
	else
		return tostring(value)
	end
end

function T.fail(message, level)
	error(message or "test assertion failed", (level or 1) + 1)
end

function T.assertTrue(value, message)
	if not value then
		T.fail(message or ("expected truthy value, got " .. formatValue(value)), 2)
	end
	return value
end

function T.assertFalse(value, message)
	if value then
		T.fail(message or ("expected falsy value, got " .. formatValue(value)), 2)
	end
	return value
end

function T.assertEqual(actual, expected, message)
	if actual ~= expected then
		T.fail((message or "values differ") .. ": expected " .. formatValue(expected) .. ", got " .. formatValue(actual), 2)
	end
	return actual
end

function T.assertNotEqual(actual, unexpected, message)
	if actual == unexpected then
		T.fail((message or "values should differ") .. ": got " .. formatValue(actual), 2)
	end
	return actual
end

function T.assertNear(actual, expected, tolerance, message)
	tolerance = tolerance or 1e-9
	if type(actual) ~= "number" or actual ~= actual then
		T.fail((message or "not a number") .. ": got " .. tostring(actual), 2)
	end
	if math.abs(actual - expected) > tolerance then
		T.fail((message or "values differ") .. ": expected " .. tostring(expected) .. " +/- " .. tostring(tolerance) .. ", got " .. tostring(actual) .. " (diff " .. tostring(math.abs(actual - expected)) .. ")", 2)
	end
	return actual
end

function T.assertBetween(actual, low, high, message)
	if type(actual) ~= "number" or actual ~= actual or math.abs(actual) == math.huge or low ~= low or high ~= high or actual < low or actual > high then
		T.fail((message or "out of range") .. ": expected " .. tostring(low) .. ".." .. tostring(high) .. ", got " .. tostring(actual), 2)
	end
	return actual
end

function T.assertType(value, expectedType, message)
	if type(value) ~= expectedType then
		T.fail((message or "type mismatch") .. ": expected " .. expectedType .. ", got " .. type(value), 2)
	end
	return value
end

function T.assertNil(value, message)
	if value ~= nil then
		T.fail((message or "expected nil") .. ", got " .. formatValue(value), 2)
	end
end

function T.assertNotNil(value, message)
	if value == nil then
		T.fail(message or "expected non-nil value", 2)
	end
	return value
end

local function deepEqual(a, b, seen)
	if a == b then
		return true
	end
	if type(a) ~= "table" or type(b) ~= "table" then
		return false
	end
	seen = seen or {}
	if seen[a] and seen[a] == b then
		return true
	end
	seen[a] = b
	for key, value in pairs(a) do
		if not deepEqual(value, b[key], seen) then
			return false
		end
	end
	for key in pairs(b) do
		if a[key] == nil then
			return false
		end
	end
	return true
end

function T.assertDeepEqual(actual, expected, message)
	if not deepEqual(actual, expected) then
		T.fail(message or "tables differ", 2)
	end
	return actual
end

--- Runs callback and requires it to raise. When pattern is given the
--- error message must contain it as plain text.
function T.assertError(fn, pattern, message)
	local ok, err = pcall(fn)
	if ok then
		T.fail((message or "expected an error") .. ", but call succeeded", 2)
	end
	if pattern ~= nil and string.find(tostring(err), pattern, 1, true) == nil then
		T.fail((message or "error message mismatch") .. ": expected substring " .. tostring(pattern) .. ", got " .. tostring(err), 2)
	end
	return err
end

function T.assertFinite(value, message)
	if type(value) ~= "number" or value ~= value or value == math.huge or value == -math.huge then
		T.fail((message or "expected finite number") .. ", got " .. tostring(value), 2)
	end
	return value
end

local skipped = {}
function T.skip(reason)
	skipped.reason = reason
	error(skipped, 0)
end

--- Run all registered tests. Skipped cases are reported separately.
function T.run()
	local passed, failed, skipCount = 0, 0, 0
	local failures = {}
	for i = 1, #tests do
		local test = tests[i]
		local ok, err = pcall(test.fn)
		if ok then
			passed = passed + 1
		elseif err == skipped then
			skipCount = skipCount + 1
			print("SKIP " .. test.name .. " :: " .. tostring(skipped.reason))
		else
			failed = failed + 1
			local line = test.name .. " :: " .. tostring(err)
			failures[#failures + 1] = line
			print("FAIL " .. line)
		end
	end
	return passed, failed, table.concat(failures, "\n"), skipCount
end

return T
