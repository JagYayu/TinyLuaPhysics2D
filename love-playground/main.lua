-- LOVE entry point for TinyLuaPhysics2D Physics Playground.
local game = nil
local runner = nil
local options = { smoke = false, selftest = false, engine = "standard" }

local function parseArguments(arguments)
	local parsed = { smoke = false, selftest = false, engine = "standard", engineExplicit = false }
	for _, value in ipairs(arguments or {}) do
		if value == "--smoke" then
			parsed.smoke = true
		elseif value == "--selftest" then
			parsed.selftest = true
		elseif value == "--minified" or value == "--engine=minified" then
			parsed.engine = "minified"
			parsed.engineExplicit = true
		elseif value == "--standard" or value == "--engine=standard" then
			parsed.engine = "standard"
			parsed.engineExplicit = true
		end
	end
	return parsed
end

local function writeCrashLog(text)
	pcall(love.filesystem.write, "crash.log", text .. "\n")
	if io and io.open then
		local ok, source = pcall(love.filesystem.getSource)
		if ok and type(source) == "string" and source:sub(-1) ~= ".love" then
			pcall(function()
				local f = io.open(source .. "/crash.log", "w")
				if f then f:write(text .. "\n"); f:close() end
			end)
		end
	end
end

local function traceback(err)
	if debug and debug.traceback then return debug.traceback(tostring(err), 2) end
	return tostring(err)
end

local function guarded(label, fn)
	local ok, err = xpcall(fn, traceback)
	if not ok then
		print(label .. " error: " .. tostring(err))
		writeCrashLog(label .. " error: " .. tostring(err))
		love.event.quit(1)
		return false
	end
	return true
end

function love.load(arguments)
	options = parseArguments(arguments)
	if options.selftest or options.smoke then
		-- Select empty, private storage before loading any app module. Selftest also
		-- uses love.filesystem directly and repeatedly resets Savedir.
		local id = love.filesystem.getIdentity()
		if not id:match("^TLP2D%-test%-") or love.filesystem.getInfo("test-session.txt") then
			print("Cannot isolate test storage")
			love.event.quit(1)
			return
		end
		local savedir = require("savedir")
		savedir.isolated = true
		local ready, err = savedir.ensureDirectory(love.filesystem.getSaveDirectory())
		if ready then ready, err = love.filesystem.write("test-session.txt", id) end
		if not ready then
			print("Cannot initialize test storage: " .. tostring(err))
			love.event.quit(1)
			return
		end
		arguments = {}
	end
	if options.smoke then
		local ok, err = xpcall(function()
			local Smoke = require("smoke")
			local passed = Smoke.run({ engine = options.engine })
			love.event.quit(passed and 0 or 1)
		end, traceback)
		if not ok then
			print("smoke error: " .. tostring(err))
			writeCrashLog("smoke error: " .. tostring(err))
			love.event.quit(1)
		end
		return
	end
	guarded("startup", function()
		local App = require("playground")
		game = App.new({ engine = options.engine, engineExplicit = options.engineExplicit, args = arguments, disableProfile = options.selftest })
		if options.selftest then
			local SelfTest = require("selftest")
			runner = SelfTest.new(game, options.engine)
		end
	end)
end

function love.update(dt)
	if runner then
		if runner.done then return end
		guarded("selftest", function() runner:update(dt) end)
	elseif game then
		guarded("update", function() game:update(dt) end)
	end
end

function love.draw()
	if game then guarded("draw", function() game:draw() end) end
end

function love.mousepressed(x, y, button, istouch, presses)
	if game and not runner then game:mousepressed(x, y, button) end
end

function love.mousemoved(x, y, dx, dy, istouch)
	if game and not runner then game:mousemoved(x, y, dx, dy) end
end

function love.mousereleased(x, y, button, istouch, presses)
	if game and not runner then game:mousereleased(x, y, button) end
end

function love.wheelmoved(x, y)
	if game and not runner then game:wheelmoved(x, y) end
end

function love.keypressed(key, scancode, isrepeat)
	if game and not runner then game:keypressed(key) end
end

function love.textinput(text)
	if game and not runner then game:textinput(text) end
end

-- A display mode change can invalidate a canvas even at the same size.
function love.resize()
	if game then require("render").releaseLayers(game) end
end

function love.focus(focused)
	if game and not runner and game.focus then game:focus(focused) end
end

function love.quit()
	if game and not runner and game.shutdown then
		guarded("shutdown", function() game:shutdown() end)
	end
	return false
end
