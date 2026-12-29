-- Runtime dispatch, mounts and the editor share the active session's script state.
local UI = require("ui")
local I18n = require("i18n")
local Scripts = require("scripts")
local Utf8 = require("utf8util")

return function(App, clamp, trim)
	function App:dispatchScriptEvent(worldID, callbackName, event)
		local session = self.sessionByWorldID and self.sessionByWorldID[worldID]
		if not session then return end
		local mounts = session.scriptMounts
		if not mounts or #mounts == 0 then return end
		local t0 = self.performance and self:now() or nil
		local runtimes = session.scriptRuntimes or {}
		for i = 1, #mounts do
			local name = mounts[i]
			local runtime = runtimes[name]
			if runtime then
				local ok, err = Scripts.dispatch(runtime, callbackName, event)
				if not ok then
					self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, callbackName, tostring(err)), UI.theme.red)
				end
			end
		end
		if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
	end

	function App:dispatchScriptUpdate(session, dt)
		if not session then return end
		local mounts = session.scriptMounts
		if not mounts or #mounts == 0 then return end
		local W = self.T.World
		if not (session.worldID and W.exists(session.worldID)) then return end
		local runtimes = session.scriptRuntimes or {}
		local t0 = self.performance and self:now() or nil
		for i = 1, #mounts do
			local name = mounts[i]
			local runtime = runtimes[name]
			if runtime then
				local ok, err = Scripts.dispatch(runtime, "update", dt)
				if not ok then self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, "update", tostring(err)), UI.theme.red) end
			end
		end
		if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
	end

	function App:dispatchScriptRender(session)
		if not session then return end
		local mounts = session.scriptMounts
		if not mounts or #mounts == 0 then return end
		local runtimes = session.scriptRuntimes or {}
		local t0 = self.performance and self:now() or nil
		for i = 1, #mounts do
			local name = mounts[i]
			local runtime = runtimes[name]
			if runtime and runtime.callbacks.render and not runtime.disabled then
				local ok, err = Scripts.dispatch(runtime, "render")
				if not ok then self:addSessionLog(session, I18n.t("Script '%s' error in %s: %s", name, "render", tostring(err)), UI.theme.red) end
			end
		end
		if self.performance and t0 then self.performance:addScript((self:now() - t0) * 1000) end
	end

	function App:refreshScriptList()
		self.scripts = Scripts.list()
		return self.scripts
	end

	function App:scriptMounted(name)
		local session = self.session
		return session ~= nil and session.scriptRuntimes ~= nil and session.scriptRuntimes[name] ~= nil
	end

	function App:mountScript(name)
		local session = self.session
		if not session or not self.worldID then return false end
		local source, readErr = Scripts.read(name)
		if not source then
			self:addLog(I18n.t("Script mount failed: %s", tostring(readErr)), UI.theme.red)
			return false, readErr
		end
		local runtime, err = Scripts.newRuntime(self, session, name, source)
		if not runtime then
			self:addLog(I18n.t("Script mount failed: %s", tostring(err)), UI.theme.red)
			return false, err
		end
		local mounts = session.scriptMounts
		local runtimes = session.scriptRuntimes
		if not mounts[name] then
			local exists = false
			for i = 1, #mounts do if mounts[i] == name then exists = true break end end
			if not exists then mounts[#mounts + 1] = name end
		end
		runtimes[name] = runtime
		self.scriptMounts = mounts
		self.scriptRuntimes = runtimes
		self:addLog(I18n.t("Mounted script '%s'.", name), UI.theme.green)
		return true
	end

	function App:unmountScript(name, silent)
		local session = self.session
		if not session then return false end
		local mounts = session.scriptMounts or {}
		local runtimes = session.scriptRuntimes or {}
		local removed = false
		for i = #mounts, 1, -1 do
			if mounts[i] == name then table.remove(mounts, i); removed = true end
		end
		if runtimes[name] then runtimes[name] = nil; removed = true end
		if removed and not silent then self:addLog(I18n.t("Unmounted script '%s'.", name), UI.theme.muted) end
		return removed
	end

	function App:reloadScript(name, fromEditor)
		local session = self.session
		if not session then return false end
		local source, err = Scripts.read(name)
		if not source then
			self:addLog(I18n.t("Script reload failed: %s", tostring(err)), UI.theme.red)
			return false, err
		end
		-- Compile the replacement before touching the live runtime so a syntax or
		-- load error leaves the previously running script mounted.
		local wasMounted = self:scriptMounted(name)
		local replacement
		if wasMounted then
			local runtime, runtimeErr = Scripts.newRuntime(self, session, name, source)
			if not runtime then
				self:addLog(I18n.t("Script reload failed: %s", tostring(runtimeErr)), UI.theme.red)
				return false, runtimeErr
			end
			replacement = runtime
		end
		if self.scriptEditorOpen and self.scriptEditor.name == name and not fromEditor then
			self:scriptEditorLoad(name, source)
		end
		if replacement then
			self:unmountScript(name, true)
			session.scriptMounts[#session.scriptMounts + 1] = name
			session.scriptRuntimes[name] = replacement
			self:addLog(I18n.t("Mounted script '%s'.", name), UI.theme.green)
		else
			self:addLog(I18n.t("Reloaded script '%s'.", name), UI.theme.muted)
		end
		return true
	end

	function App:clearMountedScripts()
		local session = self.session
		if not session then return end
		self.forceHold = nil
		local mounts = session.scriptMounts or {}
		local runtimes = session.scriptRuntimes or {}
		for i = #mounts, 1, -1 do mounts[i] = nil end
		for key in pairs(runtimes) do runtimes[key] = nil end
	end

	local function splitScriptLines(source)
		source = tostring(source or ""):gsub("\r\n", "\n"):gsub("\r", "\n")
		local lines = {}
		local start = 1
		while true do
			local pos = source:find("\n", start, true)
			if not pos then lines[#lines + 1] = source:sub(start); break end
			lines[#lines + 1] = source:sub(start, pos - 1)
			start = pos + 1
		end
		if #lines == 0 then lines[1] = "" end
		return lines
	end

	local function copyLines(lines)
		local out = {}
		for i = 1, #lines do out[i] = lines[i] end
		return out
	end

	function App:scriptEditorSource()
		return table.concat(self.scriptEditor.lines, "\n")
	end

	function App:scriptEditorLoad(name, source)
		local ed = self.scriptEditor
		ed.name = name or "script_1"
		ed.source = source or ""
		ed.lines = splitScriptLines(ed.source)
		ed.cursorRow, ed.cursorCol = 1, 1
		ed.anchorRow, ed.anchorCol = nil, nil
		ed.scroll = 0
		ed.dirty = false
		ed.focus = "code"
		ed.status = ""
		ed.undo, ed.redo = {}, {}
	end

	function App:openScriptEditor(name)
		self.layerEditorOpen = false
		if self.ui and self.ui.activeField then self.ui:commitField() end
		self:refreshScriptList()
		if not name then
			if self.scripts and #self.scripts > 0 then name = self.scripts[1].name else name = "script_1" end
		end
		if self.scriptEditorOpen and self.scriptEditor.name == name then return true end
		if self.scriptEditorOpen and self.scriptEditor.dirty then
			self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
			return false
		end
		local source, err = Scripts.read(name)
		if not source then
			if name == "script_1" or not Scripts.exists(name) then
				source = "-- " .. name .. "\n-- Callbacks: update(dt), render(), colliderBegin(e), collider(), colliderEnd(e), triggerBegin(e), trigger(), triggerEnd(e)\n"
			else
				self:addLog(I18n.t("Script reload failed: %s", tostring(err)), UI.theme.red)
				return false
			end
		end
		self:scriptEditorLoad(name, source)
		self.scriptEditorOpen = true
		self.scriptEditorOpenName = name
		self:addLog(I18n.t("Editing script '%s'.", name), UI.theme.muted)
		return true
	end

	function App:closeScriptEditor()
		if self.ui and self.ui.activeField then self.ui:commitField() end
		if self.scriptEditor.dirty then
			self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
			return false
		end
		self.scriptEditorOpen = false
		self.scriptEditor.rect = nil
		return true
	end

	function App:newScript()
		if self.scriptEditorOpen and self.scriptEditor.dirty then
			self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
			return nil
		end
		self:refreshScriptList()
		local existing = {}
		for _, rec in ipairs(self.scripts or {}) do existing[rec.name] = true end
		local index = 1
		while existing["script_" .. index] do index = index + 1 end
		local name = "script_" .. index
		local source = "-- " .. name .. "\n-- Callbacks: update(dt), render(), colliderBegin(e), collider(), colliderEnd(e), triggerBegin(e), trigger(), triggerEnd(e)\n-- Controls the selected world through 'world' (kinematic bodies, forces, queries) and draws with 'draw'.\n"
		self:scriptEditorLoad(name, source)
		self.scriptEditor.dirty = false
		self.scriptEditor.isNew = true
		self.scriptEditorOpen = true
		self.scriptEditorOpenName = name
		return name
	end

	function App:setScriptEditorName(text)
		local ed = self.scriptEditor
		local name = trim(text or "")
		if not Scripts.isValidName(name) then
			self:addLog(I18n.t("Script save failed: %s", I18n.t("script names may contain letters, digits, '_' and '-' (max 48)")), UI.theme.red)
			return false
		end
		if name ~= ed.name and Scripts.exists(name) then
			self:addLog(I18n.t("Script save failed: %s", I18n.t("a script with that name already exists")), UI.theme.red)
			return false
		end
		ed.name = name
		ed.dirty = true
		ed.status = ""
		return true
	end

	function App:saveScript()
		local ed = self.scriptEditor
		if not Scripts.isValidName(ed.name) then
			self:addLog(I18n.t("Script save failed: %s", I18n.t("invalid script name")), UI.theme.red)
			return false
		end
		local source = self:scriptEditorSource()
		local ok, err = Scripts.save(ed.name, source)
		if not ok then
			self:addLog(I18n.t("Script save failed: %s", tostring(err)), UI.theme.red)
			ed.status = I18n.t("Save failed")
			return false
		end
		ed.source = source
		ed.dirty = false
		ed.isNew = false
		ed.status = I18n.t("Saved")
		self:refreshScriptList()
		self:addLog(I18n.t("Saved script '%s'.", ed.name), UI.theme.green)
		return true
	end

	function App:saveAndMountScript()
		if not self:saveScript() then return false end
		return self:mountScript(self.scriptEditor.name)
	end

	function App:deleteScriptFile()
		local ed = self.scriptEditor
		if ed.dirty then
			self:addLog(I18n.t("Save or reload the current script before switching."), UI.theme.yellow)
			return false
		end
		if not Scripts.exists(ed.name) then
			self:addLog(I18n.t("Script delete failed: %s", I18n.t("script is not saved")), UI.theme.yellow)
			return false
		end
		self:unmountScript(ed.name, true)
		local ok, err = Scripts.remove(ed.name)
		if not ok then
			self:addLog(I18n.t("Script delete failed: %s", tostring(err)), UI.theme.red)
			return false
		end
		self:refreshScriptList()
		self:addLog(I18n.t("Deleted script '%s'.", ed.name), UI.theme.muted)
		local nextName = self.scripts and #self.scripts > 0 and self.scripts[1].name or nil
		if nextName then
			local source = Scripts.read(nextName)
			self:scriptEditorLoad(nextName, source or "")
		else
			self:newScript()
		end
		return true
	end

	function App:scriptSelectionRange()
		local ed = self.scriptEditor
		if not ed.anchorRow then return nil end
		local ar, ac, cr, cc = ed.anchorRow, ed.anchorCol, ed.cursorRow, ed.cursorCol
		if ar > cr or (ar == cr and ac > cc) then ar, ac, cr, cc = cr, cc, ar, ac end
		if ar == cr and ac == cc then return nil end
		return ar, ac, cr, cc
	end

	function App:scriptPushUndo()
		local ed = self.scriptEditor
		ed.undo = ed.undo or {}
		ed.undo[#ed.undo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
		if #ed.undo > 100 then table.remove(ed.undo, 1) end
		ed.redo = {}
	end

	function App:scriptDeleteSelectionRaw()
		local ar, ac, cr, cc = self:scriptSelectionRange()
		if not ar then return false end
		local ed = self.scriptEditor
		local lines = ed.lines
		if ar == cr then
			lines[ar] = lines[ar]:sub(1, ac - 1) .. lines[ar]:sub(cc)
		else
			local first = lines[ar]:sub(1, ac - 1)
			local last = lines[cr]:sub(cc)
			lines[ar] = first .. last
			for i = cr, ar + 1, -1 do table.remove(lines, i) end
		end
		ed.cursorRow, ed.cursorCol = ar, ac
		ed.anchorRow, ed.anchorCol = nil, nil
		ed.dirty = true
		return true
	end

	function App:scriptInsertText(text)
		local ed = self.scriptEditor
		text = tostring(text or ""):gsub("\r\n", "\n"):gsub("\r", "\n")
		if text == "" then return end
		self:scriptPushUndo()
		if self:scriptSelectionRange() then self:scriptDeleteSelectionRaw() end
		local lines = ed.lines
		local row, col = ed.cursorRow, ed.cursorCol
		local parts = splitScriptLines(text)
		local before = lines[row]:sub(1, col - 1)
		local after = lines[row]:sub(col)
		if #parts == 1 then
			lines[row] = before .. parts[1] .. after
			ed.cursorCol = col + #parts[1]
		else
			local replacement = {}
			replacement[1] = before .. parts[1]
			for i = 2, #parts do replacement[#replacement + 1] = parts[i] end
			replacement[#replacement] = replacement[#replacement] .. after
			table.remove(lines, row)
			for i = #replacement, 1, -1 do table.insert(lines, row, replacement[i]) end
			ed.cursorRow = row + #parts - 1
			ed.cursorCol = #parts[#parts] + 1
		end
		ed.dirty = true
		ed.status = ""
	end

	function App:scriptBackspace()
		local ed = self.scriptEditor
		if self:scriptSelectionRange() then self:scriptPushUndo(); self:scriptDeleteSelectionRaw(); return end
		local row, col = ed.cursorRow, ed.cursorCol
		if col > 1 then
			self:scriptPushUndo()
			local line = ed.lines[row]
			local prev = Utf8.prevIndex(line, col)
			ed.lines[row] = line:sub(1, prev - 1) .. line:sub(col)
			ed.cursorCol = prev
			ed.dirty = true
		elseif row > 1 then
			self:scriptPushUndo()
			local previous = ed.lines[row - 1]
			ed.lines[row - 1] = previous .. ed.lines[row]
			table.remove(ed.lines, row)
			ed.cursorRow = row - 1
			ed.cursorCol = #previous + 1
			ed.dirty = true
		end
		ed.status = ""
	end

	function App:scriptDeleteForward()
		local ed = self.scriptEditor
		if self:scriptSelectionRange() then self:scriptPushUndo(); self:scriptDeleteSelectionRaw(); return end
		local row, col = ed.cursorRow, ed.cursorCol
		local line = ed.lines[row]
		if col <= #line then
			self:scriptPushUndo()
			local nxt = Utf8.nextIndex(line, col)
			ed.lines[row] = line:sub(1, col - 1) .. line:sub(nxt)
			ed.dirty = true
		elseif row < #ed.lines then
			self:scriptPushUndo()
			ed.lines[row] = line .. ed.lines[row + 1]
			table.remove(ed.lines, row + 1)
			ed.dirty = true
		end
		ed.status = ""
	end

	function App:scriptMoveCursor(dRow, dCol, extend)
		local ed = self.scriptEditor
		if extend then
			if not ed.anchorRow then ed.anchorRow, ed.anchorCol = ed.cursorRow, ed.cursorCol end
		else
			ed.anchorRow, ed.anchorCol = nil, nil
		end
		if dCol and dCol ~= 0 then
			local row, col = ed.cursorRow, ed.cursorCol
			local steps = math.abs(dCol)
			for _ = 1, steps do
				local line = ed.lines[row]
				if dCol > 0 then
					if col <= #line then
						col = Utf8.nextIndex(line, col)
					elseif row < #ed.lines then
						row = row + 1; col = 1
					else
						break
					end
				else
					if col > 1 then
						col = Utf8.prevIndex(line, col)
					elseif row > 1 then
						row = row - 1; col = #ed.lines[row] + 1
					else
						break
					end
				end
			end
			ed.cursorRow = row
			ed.cursorCol = col
		end
		if dRow and dRow ~= 0 then
			ed.cursorRow = clamp(ed.cursorRow + dRow, 1, #ed.lines)
			ed.cursorCol = clamp(ed.cursorCol, 1, #ed.lines[ed.cursorRow] + 1)
		end
		self:scriptEditorEnsureVisible()
	end

	function App:scriptEditorEnsureVisible()
		local ed = self.scriptEditor
		local rect = ed.rect
		if not rect then return end
		local visible = rect.rows or 10
		if ed.cursorRow < ed.scroll + 1 then ed.scroll = ed.cursorRow - 1 end
		if ed.cursorRow > ed.scroll + visible then ed.scroll = ed.cursorRow - visible end
		if ed.scroll < 0 then ed.scroll = 0 end
	end

	function App:scriptUndo()
		local ed = self.scriptEditor
		local item = ed.undo and ed.undo[#ed.undo]
		if not item then return end
		table.remove(ed.undo)
		ed.redo = ed.redo or {}
		ed.redo[#ed.redo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
		ed.lines = item.lines
		ed.cursorRow, ed.cursorCol = item.row, item.col
		ed.anchorRow, ed.anchorCol = nil, nil
		ed.dirty = true
		self:scriptEditorEnsureVisible()
	end

	function App:scriptRedo()
		local ed = self.scriptEditor
		local item = ed.redo and ed.redo[#ed.redo]
		if not item then return end
		table.remove(ed.redo)
		ed.undo = ed.undo or {}
		ed.undo[#ed.undo + 1] = { lines = copyLines(ed.lines), row = ed.cursorRow, col = ed.cursorCol }
		ed.lines = item.lines
		ed.cursorRow, ed.cursorCol = item.row, item.col
		ed.anchorRow, ed.anchorCol = nil, nil
		ed.dirty = true
		self:scriptEditorEnsureVisible()
	end

	function App:scriptCopySelection()
		local ar, ac, cr, cc = self:scriptSelectionRange()
		if not ar then return false end
		local ed = self.scriptEditor
		local out = {}
		if ar == cr then
			out[1] = ed.lines[ar]:sub(ac, cc - 1)
		else
			out[#out + 1] = ed.lines[ar]:sub(ac)
			for i = ar + 1, cr - 1 do out[#out + 1] = ed.lines[i] end
			out[#out + 1] = ed.lines[cr]:sub(1, cc - 1)
		end
		local ok = pcall(love.system.setClipboardText, table.concat(out, "\n"))
		return ok
	end

	function App:scriptCutSelection()
		if not self:scriptSelectionRange() then return false end
		self:scriptCopySelection()
		self:scriptPushUndo()
		self:scriptDeleteSelectionRaw()
		return true
	end

	function App:scriptPaste()
		local ok, text = pcall(love.system.getClipboardText)
		if ok and type(text) == "string" and text ~= "" then self:scriptInsertText(text) end
	end

	function App:scriptEditorClick(x, y)
		local ed = self.scriptEditor
		local rect = ed.rect
		if not rect then return end
		if not (x >= rect.codeX and x <= rect.codeX + rect.codeW and y >= rect.codeY and y <= rect.codeY + rect.codeH) then return end
		local row = math.floor((y - rect.codeY + ed.scroll) / rect.lineH) + 1
		row = clamp(row, 1, #ed.lines)
		local line = ed.lines[row]
		local col = 1
		local font = self.ui.fonts.mono
		local len = #line
		while col <= len do
			local nxt = Utf8.nextIndex(line, col)
			local w = font:getWidth(line:sub(1, nxt - 1))
			if rect.codeX + w > x then break end
			col = nxt
		end
		ed.cursorRow, ed.cursorCol = row, clamp(col, 1, #line + 1)
		ed.anchorRow, ed.anchorCol = nil, nil
		ed.focus = "code"
		self:scriptEditorEnsureVisible()
	end

	function App:scriptEditorKey(key)
		local ed = self.scriptEditor
		if self.ui and self.ui.activeField then return self.ui:keypressed(key) end
		local ctrl = love.keyboard.isDown("lctrl", "rctrl", "lgui", "rgui")
		local shift = love.keyboard.isDown("lshift", "rshift")
		if ctrl then
			if key == "s" then self:saveScript(); return true end
			if key == "z" then if shift then self:scriptRedo() else self:scriptUndo() end; return true end
			if key == "y" then self:scriptRedo(); return true end
			if key == "c" then self:scriptCopySelection(); return true end
			if key == "x" then self:scriptCutSelection(); return true end
			if key == "v" then self:scriptPaste(); return true end
			if key == "a" then
				ed.anchorRow, ed.anchorCol = 1, 1
				ed.cursorRow = #ed.lines
				ed.cursorCol = #ed.lines[#ed.lines] + 1
				return true
			end
		end
		if key == "escape" then self:closeScriptEditor(); return true end
		if key == "return" or key == "kpenter" then
			local line = ed.lines[ed.cursorRow]
			local indent = line:match("^%s*") or ""
			self:scriptInsertText("\n" .. indent)
			return true
		end
		if key == "tab" then self:scriptInsertText("  "); return true end
		if key == "backspace" then self:scriptBackspace(); return true end
		if key == "delete" then self:scriptDeleteForward(); return true end
		if key == "left" then self:scriptMoveCursor(0, -1, shift); return true end
		if key == "right" then self:scriptMoveCursor(0, 1, shift); return true end
		if key == "up" then self:scriptMoveCursor(-1, 0, shift); return true end
		if key == "down" then self:scriptMoveCursor(1, 0, shift); return true end
		if key == "home" then
			ed.cursorCol = 1
			if not shift then ed.anchorRow, ed.anchorCol = nil, nil end
			self:scriptEditorEnsureVisible()
			return true
		end
		if key == "end" then
			ed.cursorCol = #ed.lines[ed.cursorRow] + 1
			if not shift then ed.anchorRow, ed.anchorCol = nil, nil end
			self:scriptEditorEnsureVisible()
			return true
		end
		if key == "pageup" then self:scriptMoveCursor(-(ed.rect and ed.rect.rows or 10), 0, shift); return true end
		if key == "pagedown" then self:scriptMoveCursor(ed.rect and ed.rect.rows or 10, 0, shift); return true end
		return false
	end
end
