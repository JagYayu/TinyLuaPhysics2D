-- Keep the legacy slot filenames. Until the journal is removed, the undo
-- copies describe the whole previous generation, even after an interrupted rollback.
local FS = require("savedir")
local Store = {}
Store.extensions = { ".world", ".material", ".shape", ".layer", ".layerMatrix", ".meta", ".names", ".scripts", ".userdata" }

local function cleanup(root, prefix)
	for _, ext in ipairs(Store.extensions) do
		FS.remove(root, prefix .. ext .. ".undo")
	end
end

function Store.recover(root, prefix)
	local journal = prefix .. ".txn"
	local exists, probeErr = FS.exists(root, journal)
	if exists == nil then return nil, probeErr end
	if not exists then return true end
	local present, err = FS.read(root, journal)
	if not present or #present ~= #Store.extensions or present:find("[^01]") then
		return nil, err or "invalid slot recovery journal"
	end
	for i, ext in ipairs(Store.extensions) do
		local name = prefix .. ext
		local ok, message
		if present:sub(i, i) == "1" then
			local bytes, readErr = FS.read(root, name .. ".undo")
			if not bytes then return nil, readErr end
			ok, message = FS.write(root, name, bytes)
		else
			ok, message = FS.remove(root, name)
		end
		if not ok then return nil, message end
	end
	local ok, message = FS.remove(root, journal)
	if not ok then return nil, message end
	cleanup(root, prefix)
	return true
end

function Store.write(root, prefix, files)
	local ok, err = Store.recover(root, prefix)
	if not ok then return nil, err end
	local present = {}
	for i, ext in ipairs(Store.extensions) do
		assert(files[i][1] == ext and type(files[i][2]) == "string", "incomplete save slot")
		local name = prefix .. ext
		present[i] = "0"
		local exists, probeErr = FS.exists(root, name)
		if exists == nil then return nil, probeErr end
		if exists then
			local bytes, readErr = FS.read(root, name)
			if not bytes then return nil, readErr end
			ok, err = FS.write(root, name .. ".undo", bytes)
			if not ok then return nil, err end
			present[i] = "1"
		end
	end
	local journal = prefix .. ".txn"
	ok, err = FS.write(root, journal, table.concat(present))
	if not ok then return nil, err end
	for _, file in ipairs(files) do
		ok, err = FS.write(root, prefix .. file[1], file[2])
		if not ok then break end
	end
	if ok then ok, err = FS.remove(root, journal) end
	if not ok then
		local restored, restoreErr = Store.recover(root, prefix)
		if not restored then return nil, tostring(err) .. " / recovery pending: " .. tostring(restoreErr) end
		return nil, err
	end
	cleanup(root, prefix)
	return true
end

return Store
