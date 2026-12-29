-- Optional, runs only inside tools/test_playground.py.
local function run()
	assert(love.filesystem.getIdentity():match("^TLP2D%-tlp%-check%-"))
	love.filesystem.setIdentity("TLP2D-profile-" .. BUILD)
	require("savedir").isolated = true
	local mode = { resizable = true, minwidth = 1100, minheight = 680 }
	assert(love.window.updateMode(2200, 1360, mode))
	assert(love.graphics.getWidth() == 2200 and love.graphics.getHeight() == 1360)
	local app = require("playground").new({ disableProfile = true, engine = BUILD, engineExplicit = true })
	app:loadPreset("Performance")
	local W, w = app.T.World, app.worldID
	local now = love.timer.getTime
	app.running = true
	app:storeActiveSession()
	app:draw()
	local v = app.layout.viewport
	app.camera.x, app.camera.y = 0, -20
	app.camera.zoom = math.min(v.w / 52, v.h / 65) / require("ui").scale
	local snapshot = W.serialize(w)
	assert(#app.bodyList == 10240 and #app.dynamicBodyList == 240)
	local function reset()
		W.deserialize(w, snapshot)
		app:clearOverlaps()
		for k in pairs(app.eventCounts) do app.eventCounts[k] = 0 end
		app.statRefreshTimer = 0
		app:refreshLists()
		app:refreshStats()
		for i = 1, 3 do app:draw() end
		love.graphics.flushBatch()
		collectgarbage("collect")
	end
	-- Read back state outside the timed pass. Include order as well as counts
	-- so a change to contact processing or warm-start impulses is visible.
	local contacts, parts = {}, {}
	local function signature()
		local pack = love.data.pack
		local counts = app.eventCounts
		local n = 1
		parts[n] = pack("string", "<I4I4I4", counts.colliderBegin, counts.collider, counts.colliderEnd)
		for _, id in ipairs(app.dynamicBodyList) do
			local x, y = W.getBodyPosition(w, id)
			local vx, vy = W.getBodyVelocity(w, id)
			n = n + 1
			parts[n] = pack("string", "<I4ddddddB", id, x, y, W.getBodyRotation(w, id), vx, vy,
				W.getBodyAngularVelocity(w, id), W.isBodyAwake(w, id) and 1 or 0)
		end
		W.getContactsInto(w, contacts)
		for _, c in ipairs(contacts) do
			n = n + 1
			parts[n] = pack("string", "<I4I4dddBB", c.colliderID1, c.colliderID2,
				c.normalX, c.normalY, c.depth, c.pointCount, c.solve and 1 or 0)
			for _, point in ipairs(c.points) do
				n = n + 1
				parts[n] = pack("string", "<ddddd", point.x, point.y, point.depth,
					point.normalImpulse, point.tangentImpulse)
			end
		end
		return love.data.hash("sha256", table.concat(parts, "", 1, n))
	end

	local refresh = 0
	local refreshLists = app.refreshLists
	function app:refreshLists()
		local start = now()
		refreshLists(self)
		refresh = refresh + now() - start
	end

	-- All three windows have even sample counts.
	local function summary(values)
		table.sort(values)
		local n = #values
		return string.format("%.3f/%.3f", (values[n / 2] + values[n / 2 + 1]) * 0.5, values[math.ceil(n * 0.95)])
	end
	local dt = 1 / 60
	local trace, measured = {}, {}
	local function measure(first, last)
		local update, physics, draw, total = {}, {}, {}, {}
		local peak, growth, drops = 0, 0, 0
		refresh = 0
		for step = first, last do
			local i = step - first + 1
			local before = collectgarbage("count")
			local start = now()
			app:update(dt)
			local ready = now()
			app:draw()
			love.graphics.flushBatch()
			local done = now()
			-- Positive heap changes include compiler activity and undercount
			-- allocations in frames that also collect memory.
			local change = collectgarbage("count") - before
			update[i], physics[i] = (ready - start) * 1000, app.lastPhysicsMs
			draw[i], total[i] = (done - ready) * 1000, (done - start) * 1000
			local count = W.getContactCount(w)
			measured[step] = count
			peak = math.max(peak, count)
			if change < 0 then drops = drops + 1 else growth = growth + change end
			assert(app.stats.lastSteps == 1)
			assert(app.renderStats.cachedColliders == 10000 and app.renderStats.cachedBodies == 10000)
		end
		local n = last - first + 1
		print(string.format("steps %d-%d contacts<=%d physics %s update %s draw %s total %s refresh %.3f growth %.1f KiB drops %d",
			first, last, peak, summary(physics), summary(update), summary(draw), summary(total),
			refresh * 1000 / n, growth / n, drops))
	end

	reset()
	print(string.format("profile %s window %dx%d viewport %dx%d median/p95 ms", BUILD, app.layout.width,
		app.layout.height, v.w, v.h))
	measure(1, 30)
	measure(31, 90)
	measure(91, 180)
	local final = signature()
	reset()
	for i = 1, 180 do
		app:update(dt)
		assert(measured[i] == W.getContactCount(w), "contact count changed on replay at step " .. i)
		trace[i] = signature()
	end
	assert(final == trace[180], "drawing changed the final state")
	print("trajectory " .. love.data.encode("string", "hex", love.data.hash("sha256", table.concat(trace))))
	app:shutdown()
	print("profile OK " .. BUILD)
end

function love.load()
	local ok, trace = xpcall(run, debug.traceback)
	if not ok then print(trace) end
	love.event.quit(ok and 0 or 1)
end

function love.errorhandler(msg)
	print(debug.traceback(msg))
	return function() return 1 end
end
