# Physics Playground — Script Editor and Scripting API

[简体中文](SCRIPTING_ZhCn.md) · [Playground README](README.md)

The Physics Playground can mount sandboxed Lua scripts per world session. Scripts
can read and control bodies through a read-only-style `world` facade, draw custom
overlays through `draw`, and react to engine callback events. Scripts never get
the engine module table itself.

## Opening the editor

- Open **World** tab → **Script editor**, or the **Script editor (N)** button
  shown in the World tab after the solver settings. The editor is a modal overlay.
- Scripts live in `<active save directory>/scripts/<name>.lua`. Sample scripts
  are bundled in the application's `scripts/` folder and are read-only copies.
  Saving a script under the same name overrides the bundled copy.
- **Save** writes the editor buffer (Ctrl+S). **Mount** executes the script once
  and registers its callbacks on the active world. **Reload** re-reads the file
  and remounts it. **Unload** removes callbacks without deleting the file.
  **Delete** removes a user script (bundled scripts cannot be deleted).
  **New script** creates the next free `script_N` name.
  **Open scripts folder** opens the folder in the system file manager.
- Script names use letters, digits, `_` and `-` (1–48 chars). Maximum file
  size is 512 KiB. The reader, editor save path and runtime loader all enforce it.
- The editor supports line numbers, selection (Shift+arrows, Home/End,
  PageUp/PageDown), undo/redo (Ctrl+Z / Ctrl+Y), copy/cut/paste, select all,
  Tab insertion (two spaces), Enter auto-indent, and mouse positioning. Use an
  external editor such as VS Code for larger scripts, then press **Reload**.

## Script lifecycle

1. When a script is mounted, the whole chunk is executed once inside a fresh
   sandbox. It may define callbacks as globals inside the sandbox or return a
   table of callbacks.
2. A callback error prints a `Script '<name>' error in <callback>` log entry and
   disables that script until you press Reload or remount it. Other scripts and
   the physics world continue running.
3. Scripts belong to one world session. Switching worlds/loading presets
   unmounts them from that session's runtime; duplicate-world copies script
   mount names. Save slots keep the mounted script names in the slot's
   `.scripts` sidecar.

## Callbacks

| Callback | When | Arguments |
| --- | --- | --- |
| `update(dt)` | Once per actual physics step, before integration. `dt` is the step duration in seconds. A display frame can run zero or several updates. | number |
| `render()` | After the world viewport is drawn, clipped to the viewport | none |
| `colliderBegin(event)` | A collider pair starts touching | event table |
| `collider()` | A collider pair stays touching (subject to stay-event sleep rules) | none |
| `colliderEnd(event)` | A collider pair stops touching | event table |
| `triggerBegin(event)` | A body overlaps a trigger | event table |
| `trigger()` | A body stays inside a trigger | none |
| `triggerEnd(event)` | A body leaves a trigger | event table |

Collider events contain `worldID`, `bodyID1`, `colliderID1`, `bodyID2`,
`colliderID2`. Trigger events contain `worldID`, `triggerBodyID`, `triggerID`,
`otherBodyID`, `colliderID`.

The Debug tab toggle **Stay events while sleeping** controls whether stay callbacks
also fire for sleeping pairs. It maps to `World.setSleepingStayEvents`, is stored in
world snapshots, and affects only event callbacks — not physics. By default stay
events are skipped while no Dynamic body in the pair is awake; begin/end events
still fire. Use `world.setSleepingStayEvents(true)` from a script to restore the
old always-fire behavior for that world.

## Sandbox environment

Inside a script you can use the standard `assert, error, ipairs, next, pairs,
pcall, xpcall, select, tonumber, tostring, type, unpack, rawget, rawset,
rawequal` functions and private copies of `math`,
`string`, `table`, `utf8` and `bit`. `env._G` points to the script environment.

The following are intentionally **not** available: `os`, `io`, `debug`,
`require`, `load`/`loadstring`, `package`, `coroutine`, `love`, `setmetatable`,
`getmetatable`, and the engine module table `TLP2D`. Libraries are copies, so modifying them cannot affect the
host. Use only `world.*`, `draw.*`, `log`/`print` and the callbacks.

Use scripts from trusted sources. LuaJIT runs scripts in interpreter mode with
a budget of 400,000 instructions at mount time and 120,000 per callback. The
host restores the instruction hook afterwards. A callback error disables the
script until reload. The budget does not measure memory or time in host calls.

Each session accepts 300 script log messages per second across all mounts.
Extra messages are skipped. The editor shows the skipped count for the mounted
script. Host errors remain visible. The event log retains the last 300 entries.

## `world` API

All world functions target the script's own world ID; IDs refer to that world.

**Types and IDs**

```lua
world.BodyType          -- Static / Kinematic / Dynamic
world.ShapeType         -- None / Circle / Rectangle / Polygon / Point / Line / Grid
world.getBodyIDs() / getColliderIDs() / getTriggerIDs() / getJointIDs()
world.hasBody(id)
world.getBodyType(id) / getBodyTypeName(id)
world.getName(kind, id) / getUserData(kind, id)   -- kind: "body","collider","trigger","joint"
```

`getName` returns the custom name (or `nil`), and `getUserData` returns a deep
copy of the object's evaluated userdata table (or `nil`). Userdata sources are
edited in the Inspector and must start with `return` and produce a table; they
are evaluated in the same safe sandbox.

**Bodies, forces and motion**

```lua
world.getBodyPosition(id) / setBodyPosition(id, x, y)
world.getBodyRotation(id) / setBodyRotation(id, radians)
world.getBodyVelocity(id) / setBodyVelocity(id, vx, vy)
world.getBodyAngularVelocity(id) / setBodyAngularVelocity(id, omega)
world.getBodyAABB(id) / getBodyMass(id) / getBodyAngularMass(id)
world.isBodyAwake(id) / wakeBody(id) / sleepBody(id)
world.getBodyCCD(id) / setBodyCCD(id, enabled)
world.applyForce(id, fx, fy) / applyTorque(id, torque)
world.applyForceAtPoint(id, fx, fy, px, py)
world.applyImpulse(id, ix, iy) / applyAngularImpulse(id, ai)
world.applyImpulseAtPoint(id, ix, iy, px, py)
world.clearBodyForces(id) / getBodyForce(id) / getBodyTorque(id)
world.getBodySleepTime(id) / getBodyLinearDrag(id) / getBodyAngularDrag(id)
world.getBodyColliderIDs(id) / getBodyTriggerIDs(id) / getBodyJointIDs(id)
```

Forces and torques persist until the next top-level tick/step that advances the
world, then clear automatically; impulses apply immediately. Only Dynamic bodies
are affected; non-dynamic bodies ignore forces after validation. Most read
getters return fresh tables/copies where applicable.

**World settings and events**

```lua
world.worldID
world.getSleepingStayEvents() / setSleepingStayEvents(enabled)
world.getGravity() / setGravity(x, y)
world.getIterations() / setIterations(n)
world.getFixedStep() / getBoundary() / setBoundary(minX, minY, maxX, maxY)
world.getContacts()        -- copy of current contacts array
```

**Ray casting**

```lua
world.testRay(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?)
world.castRayClosest(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?)
-- -> false, or true, hitDistance, fraction, hitX, hitY, normalX, normalY, kind, id
world.castRay(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?, results?)
world.castRayToPoint(startX, startY, endX, endY, layerMask?, collideColliders?, collideTriggers?)
```

`castRay` appends unique numeric collider/trigger IDs to `results` (or a new table) in nearest-first order; `kind` is `'collider'` or `'trigger'`. Defaults are infinite distance, all layers, colliders on and triggers off. Circle, Polygon/Rectangle, Point, Line and Grid solid cells are supported; the Raycast preset's `ray_sensors` script is a complete example.

**Colliders and triggers**

```lua
world.getColliderBody(id) / getColliderShape(id) / getColliderShapeData(id)
world.getColliderLocalPosition(id) / setColliderLocalPosition(id, x, y)
world.getColliderLocalRotation(id) / setColliderLocalRotation(id, radians)
world.getColliderAABB(id) / getColliderVertices(id)
world.setColliderShapePoint(id)
world.setColliderShapeLine(id, x1, y1, x2, y2)
world.getColliderPoint(id) / getColliderLineEndpoints(id)
world.setColliderShapeGrid(id, width, height, rows, cols, cells)
world.setColliderShapePredefinedGrid(id, width, height, predefGrid)
world.getColliderGrid(id)   -- width, height, rows, cols, cells(copy)

world.getTriggerBody(id) / getTriggerShape(id) / getTriggerShapeData(id)
world.getTriggerAABB(id)
world.setTriggerShapePoint(id)
world.setTriggerShapeLine(id, x1, y1, x2, y2)
world.getTriggerPoint(id) / getTriggerLineEndpoints(id)
world.setTriggerShapeGrid(id, width, height, rows, cols, cells)
world.setTriggerShapePredefinedGrid(id, width, height, predefGrid)
world.getTriggerGrid(id)
```

**Joints**

```lua
world.getJointType(id) / getJointBodies(id)
world.getJointAnchor1(id) / getJointAnchor2(id)
```

**Logging**

```lua
log("hello", value)     -- print is an alias
```

Messages appear in the Event Log with a `[script:name]` prefix.

## `draw` API

Coordinates are world units; rendering uses the active camera zoom. Colours can
be a `"#rrggbb"` string, a `{r, g, b[, a]}` table, or a named entry from
`draw.color` (the current theme viewport palette). `render()` drawing is clipped
to the viewport.

```lua
draw.line(x1, y1, x2, y2, color, width)
draw.circle(x, y, radius, color, filled)
draw.rect(x, y, width, height, color, filled, rotation)
draw.polygon(points, color, filled)   -- points = { {x, y}, ... }
draw.text(text, x, y, size, color)    -- size in logical pixels
draw.color                              -- viewport colour map
```

## Examples

```lua
-- event_logger.lua: count collisions and show text.
local total = 0
function update(dt) end
function colliderBegin(event)
  total = total + 1
  log("hit body " .. event.bodyID1 .. " <-> " .. event.bodyID2)
end
function render()
  draw.text("hits: " .. total, -6, 8.5, 14, "#2563eb")
end
```

```lua
-- kinematic_patrol.lua: drive Kinematic bodies with sine motion.
local time = 0
local base = {}
function update(dt)
  time = time + (dt or 0)
  for _, id in ipairs(world.getBodyIDs()) do
    if world.getBodyType(id) == world.BodyType.Kinematic then
      if not base[id] then
        local x, y = world.getBodyPosition(id)
        base[id] = { x = x, y = y }
      end
      local b = base[id]
      world.setBodyPosition(id, b.x + math.sin(time) * 1.5, b.y)
      world.setBodyVelocity(id, math.cos(time) * 1.5, 0)
    end
  end
end
```

```lua
-- sleep_watch.lua: track sleeping bodies and show a marker for awake ones.
local wasAwake = {}
function update(dt)
  for _, id in ipairs(world.getBodyIDs()) do
    if world.getBodyType(id) == world.BodyType.Dynamic then
      local awake = world.isBodyAwake(id)
      if wasAwake[id] ~= nil and wasAwake[id] ~= awake then
        log("body " .. id .. (awake and " woke up" or " fell asleep"))
      end
      wasAwake[id] = awake
    end
  end
end
function render()
  for id, awake in pairs(wasAwake) do
    if awake then
      local x, y = world.getBodyPosition(id)
      draw.circle(x, y, 0.15, "#f97316", true)
    end
  end
end
```

Bundled files: `scripts/kinematic_patrol.lua`, `scripts/event_logger.lua`,
`scripts/custom_draw.lua`, `scripts/sleep_watch.lua`, `scripts/ray_sensors.lua`.

## Notes and limitations

- Scripts are bound to one world session and are not copied into custom presets
  or save slots as source; only the mounted script names are saved. Keep script
  files in the save directory's `scripts/` folder or keep them with your project.
- Script callbacks run on the playground's main thread. Keep per-frame `update`
  and `render` work small, especially in the Perf Test preset.
- For engine-level callbacks outside the playground use `TLP2D.Event` directly
  from your host application (see [../docs/API.md](../docs/API.md)).
