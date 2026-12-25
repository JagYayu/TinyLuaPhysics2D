<div align="center">

<img src="docs/Banner.png" alt="TinyLuaPhysics2D banner" width="100%" />

# TinyLuaPhysics2D

**A lightweight, zero-dependency 2D rigid-body physics engine written in pure Lua.**

[![Version](https://img.shields.io/badge/version-1.0.1-2563eb.svg)](docs/CHANGELOG.md)
[![Lua](https://img.shields.io/badge/Lua-5.1%20%7C%205.2%20%7C%205.3%20%7C%205.4%20%7C%205.5%20%7C%20LuaJIT%20%7C%20Luau-2d79c7.svg)](#compatibility-and-verification)
[![License](https://img.shields.io/badge/license-WTFPL-16a34a.svg)](LICENSE)
[![Tests](https://img.shields.io/badge/tests-5976%20passing-22c55e.svg)](#compatibility-and-verification)

**English** · [简体中文](README_ZhCn.md)

</div>

---

TinyLuaPhysics2D ships as a single pure-Lua file and is designed for games and simulations that need a compact, embeddable physics core — including the sandboxed Lua environment of Crypt of the NecroDancer (WOS) mods — and runs on LuaJIT, Lua 5.1–5.5 and Luau. Current version: **1.0.1**, released under the [WTFPL](LICENSE).

## Try the Playground first

The fastest way to explore the engine is the **standalone Windows desktop app**, which bundles the LOVE 11.5 runtime and both pure-Lua engine builds. No separate LOVE installation is required:

- [`dist/TinyLuaPhysics2D-Playground-win64.zip`](dist/TinyLuaPhysics2D-Playground-win64.zip) — download the standalone Windows folder as a ZIP, extract it, and run `TinyLuaPhysics2D-Playground.exe`.
- After running `python tools/package_playground.py` locally, the extracted build is in `dist/TinyLuaPhysics2D-Playground-win64/` (generated output, ignored by git).
- On macOS/Linux, run `love love-playground` from the repository with LOVE 11.5.

The Playground includes presets for stacks, joints, sensors, CCD and a Performance preset (10,000 static + 240 dynamic bodies, with viewport culling and virtualized lists); Point/Line/Grid shape editing and a Grid preset; a HUD with mouse world coordinates and Dynamic-only Awake count; editable tool strength fields; a dimmed in-page eight-chart Performance Monitor overlay (script callbacks, engine physics, frame time, FPS, Lua memory MB, allocation delta, engine allocation and GC reclaim graphs, with Min/Avg/Max/All modes and sampling interval); a persistent profile.json (debug overlays, tool, tabs, sessions, scale, theme); left-panel Worlds/Presets/Objects tabs; read-only belonging-body details below collider/trigger/joint inspectors; Kinematic drag that writes velocity (Static teleports); sleeping-aware stay events with bodyAwake/bodySleep and a sleep_watch sample script; a Raycast preset with the ray_sensors sample script (visible ray sensors casting through colliders and triggers); dynamic joint creation in the Objects tab and Clone Body; presets that never change debug overlays; Select (default) / Move / Rotate / Scale / Drag / Torque tools; hold-to-apply forces; a custom layer and collision matrix editor; a sandboxed script editor with `scripts/` and the callbacks `update`, `render`, `colliderBegin`, `collider`, `colliderEnd`, `triggerBegin`, `trigger`, `triggerEnd`; joint list/filter, viewport picking, inspector editing, custom names and slot persistence; reliable Open save/scripts folder actions that create missing directories; English/Simplified Chinese localization; themes with custom fonts and UI scaling; and a configurable save directory (`--save-dir`, redirect, reset and slot deletion). See [love-playground/README.md](love-playground/README.md) for controls and details. For embedding the library into your own game or mod, use the Lua engine quick start below.

## Features

**Simulation model**
- **Bodies, colliders and triggers** — Static, Kinematic and Dynamic bodies hold pose/motion/CCD and own any number of colliders and triggers. A **collider** has its own body-local pose, shape, material and layer mask; a **trigger** is a detect-only volume with its own shape and layer mask. Shapes: circle, rectangle, convex polygon (named predefined polygons supported), **Point (point mass)**, **Line (zero-thickness segment, equivalent to a rectangle with zero width)** and **Grid** (centered width × height block filled with equal rows × cols cells, each a solid/empty flag; predefined names or inline data). Point and Line never collide with each other; Point mass equals density, Line mass equals density × length and Grid mass/inertia sums the solid cells. CCD covers Point, Line and Grid shapes; Point/Line zero-area pairs still never collide.
- **Materials** — eight built-in materials and custom materials with density, restitution, static/dynamic friction, a friction-combine rule and linear/angular drag. Contact restitution uses the **higher** of the two materials, so a bouncy ball still bounces off a low-restitution floor. `Material.reset(true)` starts with an empty registry; a Dynamic shaped collider without a material raises an explicit error when mass is queried, stepped or serialized.
- **Layers** — named layer registry with up to 32 integer bit layers plus named-only layers (hybrid masks). Integer-only masks use a fast integer filtering path; hybrid masks fall back automatically. Colliders and triggers have independent masks.
- **Events** — global `TLP2D.Event` callbacks (`colliderBegin`, `collider`, `colliderEnd`, `triggerBegin`, `trigger`, `triggerEnd`, plus Dynamic transition callbacks `bodyAwake` and `bodySleep`) with persistent begin/stay/end detection, canonical collider ordering, per-substep dispatch and safe callback-driven world mutation. By default stay events (`collider`/`trigger`) are skipped while no Dynamic body of the pair is awake; begin/end still fire. `World.setSleepingStayEvents(world, true)` restores the old always-stay behavior per world.
- **Ray casting** — `World.testRay`, `World.castRayClosest`, `World.castRay` and `World.castRayToPoint` use the broadphase and a reusable per-world workspace to test colliders and (optionally) triggers against Circle, Polygon, Point, Line and Grid solid cells. `testRay` returns a boolean; `castRayClosest` returns the nearest hit with distance, fraction, hit point, surface normal and kind (`'collider'`/`'trigger'`) and ID; `castRay` appends unique numeric IDs in nearest-first order to an optional results table without clearing it; `castRayToPoint` casts a finite segment between two points. Defaults: infinite distance, all layers, colliders on, triggers off; validation covers direction, distance and layer masks. Steady-state calls allocate no per-call tables on Lua runtimes with `collectgarbage`.
- **Broadphase** — worlds combine `DynAABBTree` and `SpatialHashMap` in the default `'hybrid'` mode (static bodies in the hash, dynamic/kinematic bodies in the tree), with selectable `'hash'` and `'tree'` modes. Grid size and maximum cells are configurable per world and through the public `SpatialHashMap.DefaultGridSize` / `DefaultMaximumCells` defaults.
- **Continuous collision detection (CCD)** — per-body toggle (`getBodyCCD`/`setBodyCCD`, Dynamic and Kinematic) using swept-AABB pruning, exact conservative advancement / time of impact, rotational arc sub-sweeps and layer-aware queries. Covers every shape (Circle, Polygon, Point, Line, Grid); zero-area Point/Line pairs never collide; default off.
- **Forces and impulses** — per-step force/torque accumulators (`World.applyForce`, `applyTorque`, `applyForceAtPoint`, `getBodyForce`, `getBodyTorque`, `clearBodyForces`, `clearForces`) applied on every substep and cleared after the next top-level tick/step that advances; immediate `applyImpulse`, `applyAngularImpulse` and `applyImpulseAtPoint`. Nonzero forces wake Dynamic bodies and block sleep.
- **Joints and constraints** — Distance/rope (fixed length or min/max range), Revolute/hinge (angle limits and motor), Weld (locks relative pose) and Prismatic slider (axis, translation limits and motor), connecting two bodies or one body to a world anchor. Sequential-impulse joint solver with warm starting, island integration, `collideConnected` contact suppression, cascade cleanup and serialization (`WorldFlags.Joints`).

**Stability & performance**
- **Collision detection** — AABB, circle-circle, circle-polygon, SAT convex-polygon, and strict point/line vs circle/convex-polygon tests (line-polygon clipping; zero-area shape pairs never collide) with strict overlap semantics, polygon/edge clipping and persistent feature IDs.
- **Stable solver** — persistent contact manifolds with warm starting, configurable sequential-impulse velocity iterations (8 default, 8–12 recommended for stacks), restitution threshold (fresh impacts bounce; sustained resting contacts are inelastic), static/dynamic friction, penetration slop and configurable position-correction iterations/fraction.
- **Time stepping** — fixed-timestep accumulator in `World.tick` with a configurable catch-up cap, deterministic direct stepping with `World.step`, configurable sub-steps, world gravity and frictionless world boundary constraints.
- **Sleeping** — island-based sleeping and wake propagation through active contacts, motion thresholds and configurable timing; sleeping bodies skip integration, broadphase queries and solving. Moving kinematic bodies wake dynamics they touch. Moving, rotating, scaling, applying forces/impulses to a sleeping Dynamic body, moving Static/Kinematic bodies or editing collider geometry wakes only the affected connected contact/joint islands (far sleepers stay asleep), so stacked bodies cannot float in mid-air. Read-only getters expose `getBodySleepTime`, `getBodyLinearDrag`, `getBodyAngularDrag`, `getBodyColliderIDs`, `getBodyTriggerIDs` and `getBodyJointIDs`.

**Integration**
- **Serialization** — versioned snapshots with section flags (`WorldFlags`: world settings, bodies, colliders, triggers, joints), included silently for sleeping/awake state, CCD, layer masks and serializable toggles. Snapshot format v3; v2 snapshots remain readable. Safe deterministic text backend (never executes code) and an `LJBuffer` backend on LuaJIT 2.1 / WOS. Material, Shape and Layer registries each have validated, conflict-checked `serialize`/`deserialize` merge APIs.
- **Two APIs** — functional `TLP2D.World` calls and OO wrappers `WorldObject`, `BodyObject`, `ColliderObject`, `TriggerObject`, `JointObject` with safe finalizers where supported.
- **Sandbox-safe** — automatic environment detection, zero global writes and only sandbox-whitelisted global reads on Lua 5.1–5.5, LuaJIT 2.0/2.1, Luau and the default WOS mod sandbox.
- **Performance-oriented** — cached transforms, masses and combined contact data, numeric contact caches, warm starting, sleep-aware broadphase queries, lazily allocated CCD state, defensive getters and full LuaLS type annotations.
- **Physics Playground** — standalone Windows app (recommended first stop) with Grid and Performance presets (10,000 static + 240 dynamic bodies), Point/Line/Grid shape editing, a dedicated Performance Monitor overlay (script callbacks, engine physics, frame total, Lua memory MB, allocation and GC reclaim), tool-specific Drag/Torque spring and damping settings, Kinematic drag-to-move that pushes Dynamic bodies (Static remains teleport-only), read-only body summaries in collider/trigger/joint inspectors, mouse world coordinates in the HUD, viewport culling and virtualized object lists; (bundled LOVE 11.5, also runnable from source with LOVE 11.5) with a Joints preset, joint overlay, a Raycast preset with the ray_sensors sample script, dynamic joint creation and Clone Body in the Objects tab, six editing tools (Select default, Move, Rotate, Scale, Drag, Torque), hold-to-apply forces and torque with keyboard control, a layer manager and editable collision matrix, a sandboxed script runtime and editor (`scripts/`, eight callbacks per world), larger SemiBold/Bold typography, light/dark JSON themes with font selection/font scale/theme UI scale plus an independent global UI scale, font discovery from `fonts/`, an in-app theme designer and export, bundled English/Simplified Chinese localization, vector icons, multi-world sessions with simultaneous stepping, object naming/search, collider/trigger lists with type filters, debug material labels, a configurable save directory (`--save-dir`, in-app redirect, reset, per-slot/bulk deletion) and a high-resolution physics timer. See [love-playground/README.md](love-playground/README.md).

## Files

| Path | Description |
| --- | --- |
| [`dist/TinyLuaPhysics2D.lua`](dist/TinyLuaPhysics2D.lua) | Standard single-file library (UTF-8, LF, no BOM). Load with `dofile("dist/TinyLuaPhysics2D.lua")`, or add `dist/?.lua` to `package.path` and use `require("TinyLuaPhysics2D")`. Works as a drop-in `TinyLuaPhysics2D.lua` in NecroDancer/WOS mods. |
| [`dist/TinyLuaPhysics2DMinified.lua`](dist/TinyLuaPhysics2DMinified.lua) | Minified build generated by the build step with the VS Code Lua Minify extension (`luamin`). |
| `dist/TinyLuaPhysics2D-Playground-win64/` | Locally generated standalone Windows playground (fused LOVE 11.5 executable with embedded app icon, DLLs and README); ignored by git. Build it with `python tools/package_playground.py`. |
| [`dist/TinyLuaPhysics2D-Playground-win64.zip`](dist/TinyLuaPhysics2D-Playground-win64.zip) | Release ZIP of the standalone Windows playground (tracked in git). |
| [`docs/API.md`](docs/API.md) | Complete API reference for 1.0.1. |
| [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md) | Full benchmark tables across eight runtimes. |
| [`docs/Banner.png`](docs/Banner.png) | Project banner used in this README (redrawn together with [`docs/Icon.png`](docs/Icon.png); the original artwork is kept as [`docs/Icon-legacy.png`](docs/Icon-legacy.png)). |
| [`docs/AUDIT.md`](docs/AUDIT.md) | 1.0.0 engineering audit report, resolved findings and accepted limitations. |
| [`src/`](src/) | Engine source parts (`src/part01.lua` … `src/part06.lua` plus `part04b/05a/05b/05c/05d`). Edit these, never `dist/`. |
| [`tests/`](tests/) | Lua test suites and `run_tests.py`/`run_luau.mjs` runners (Lupa + Node). |
| [`tools/`](tools/) | Build, minify, globals/rules audit, README examples, benchmarks and playground packaging scripts. |
| [`.github/workflows/ci.yml`](.github/workflows/ci.yml) | CI: build, artifact freshness, bytecode audit, full engine suite and README examples. |

## Development

Requirements: Python 3.10+ with `pip install -r requirements-dev.txt` (installs Lupa and the bundled Lua 5.1–5.5/LuaJIT/Luau runtimes), Node.js 22+ with `npm install` (provides `luamin` and `luau-web`), and StyLua 2.x (or set `STYLUA`). Build and verify from the repository root:

```sh
python tools/build.py                 # src/ -> dist/TinyLuaPhysics2D.lua + minified
python tools/check_code_rules.py
python tools/check_globals.py         # bytecode audit: zero global writes
python tests/run_tests.py             # 18 runtime/build configs, 37 test files
python tools/check_readme_examples.py # compile/run README Lua snippets
```

Optional: `python tools/benchmark.py --output benchmarks/RESULTS.md`, `python tools/package_playground.py`, `love love-playground --selftest` (LOVE 11.5). Local caches such as `.tools/` and `.planning/` are ignored by git.

## Quick start

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local World = TLP2D.World

local world = World.create({ gridSize = 2 })     -- wide default-grid world, 2-unit hash cells
World.setGravity(world, 0, -9.8)                 -- gravity in units/s^2
World.setVelocityIterations(world, 8)            -- velocity solver iterations (8-12 recommended)

-- A static floor body with one rectangle collider.
local floor = World.createStaticBody(world)
local floorCollider = World.createCollider(world)
World.setColliderShapeRectangle(world, floorCollider, 40, 2)
World.setColliderMaterial(world, floorCollider, "Steel")
World.setColliderBody(world, floorCollider, floor)
World.setBodyPosition(world, floor, 0, -1)       -- floor top at y = 0

-- A dynamic box body with one rectangle collider.
local box = World.createDynamicBody(world)
local boxCollider = World.createCollider(world)
World.setColliderShapeRectangle(world, boxCollider, 2, 2)
World.setColliderMaterial(world, boxCollider, "Wood")
World.setColliderBody(world, boxCollider, box)
World.setBodyPosition(world, box, 0, 5)

for _ = 1, 600 do
	World.tick(world, 1 / 60) -- fixed-step accumulator; returns steps executed
end

local x, y = World.getBodyPosition(world, box)
local vx, vy = World.getBodyVelocity(world, box)
print(TLP2D.version, x, y, vx, vy, World.isBodyAwake(world, box))

World.destroy(world)
```

### Object-oriented API

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")

local w = TLP2D.WorldObject.new({ gridSize = 2 })
w:setGravity(0, -9.8)

local floor = w:newStaticBody()
local floorCollider = w:newCollider(floor)
floorCollider:setShapeRectangle(40, 2)
floorCollider:setMaterial("Steel")
floor:setPosition(0, -1)

local box = w:newDynamicBody()
local boxCollider = box:createCollider()
boxCollider:setShapeRectangle(2, 2)
boxCollider:setMaterial("Wood")
box:setPosition(0, 5)

-- Optional sensor trigger attached to the floor.
local sensor = w:newTrigger(floor)
sensor:setShapeRectangle(6, 1)
sensor:setLocalPosition(0, 2)
TLP2D.Event.triggerBegin = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
	print("trigger", triggerID, "hit body", otherBodyID, "collider", colliderID)
end

for _ = 1, 600 do
	w:tick(1 / 60)
end
print(box:isAwake(), box:getMass(), box:getAABB())
w:delete()
```

### Layers, events and serialization

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local World, Material, Layer, Event = TLP2D.World, TLP2D.Material, TLP2D.Layer, TLP2D.Event

local world = World.create()
local ground = Layer.register("Ground")   -- ID 1 (bit layer)
local player = Layer.register("Player")   -- ID 2 (bit layer)
local enemy = Layer.register("Enemy")     -- ID 3 (bit layer)

-- Only colliders whose masks overlap collide: give the player and ground masks
-- that contain each other's layer, and leave the enemy without Player.
local function addBox(bodyType, materialName, width, height, layerID, x, y)
	local factory = bodyType == 1 and World.createStaticBody or World.createDynamicBody
	local body = factory(world)
	local collider = World.createCollider(world)
	World.setColliderShapeRectangle(world, collider, width, height)
	World.setColliderMaterial(world, collider, materialName)
	World.setColliderBody(world, collider, body)
	World.setBodyPosition(world, body, x, y)
	if layerID then World.setColliderLayer(world, collider, layerID) end
	return body, collider
end

-- Ground mask: Ground + Player (so players can stand on it).
local floorBody, floorCollider = addBox(1, "Steel", 40, 2, nil, 0, -1)
World.setColliderLayerMask(world, floorCollider, { "Ground", "Player", Ground = true, Player = true })
local heroBody, heroCollider = addBox(3, "Wood", 2, 2, nil, 0, 5)
World.setColliderLayerMask(world, heroCollider, { "Player", "Ground", Player = true, Ground = true })

Event.colliderBegin = function(worldID, body1, collider1, body2, collider2)
	print("collision began", collider1, collider2)
end

local registry = {
	materials = Material.serialize(),
	shapes = TLP2D.Shape.serialize(),
	layers = Layer.serialize(),
}
local snapshot = World.serialize(world, TLP2D.Serializer.WorldFlags.World + TLP2D.Serializer.WorldFlags.Bodies + TLP2D.Serializer.WorldFlags.Colliders)

-- In a fresh Lua state: load the library, merge the registries, then restore.
Material.deserialize(registry.materials)
TLP2D.Shape.deserialize(registry.shapes)
Layer.deserialize(registry.layers)
local restored = World.create()
World.deserialize(restored, snapshot)
local function countIDs(iter, worldID)
	local n = 0
	for _, id in iter(worldID) do n = n + 1 end
	return n
end
print(countIDs(World.iterateBodyIDs, restored), countIDs(World.iterateColliderIDs, restored), TLP2D.version)
World.destroy(restored)
World.destroy(world)
```

### Custom material

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local Material = TLP2D.Material

local clayID = Material.register(
	"Clay",                           -- unique name (used in serialized snapshots)
	1.8,                              -- density > 0 (mass per unit area)
	0.05,                             -- restitution in [0, 1]
	0.6,                              -- static friction in [0, 1]
	0.5,                              -- dynamic friction in [0, 1]
	Material.FrictionCombine.Average, -- combination rule
	0.2,                              -- linear drag >= 0
	0.1                               -- angular drag >= 0
)

local world = TLP2D.World.create()
local body = TLP2D.World.createDynamicBody(world)
local collider = TLP2D.World.createCollider(world)
TLP2D.World.setColliderShapeCircle(world, collider, 1)
TLP2D.World.setColliderMaterial(world, collider, clayID) -- or "Clay"
TLP2D.World.setColliderBody(world, collider, body)
TLP2D.World.destroy(world)
```

Custom materials must be registered (or merged with `Material.deserialize`) before restoring a snapshot that references them, because world snapshots store material names. World snapshots never embed the Material, Shape or Layer registries.

## Core concepts

- **Coordinates and units**: world units are arbitrary (metres, pixels, tiles — stay consistent); gravity is an acceleration; rotations are radians, positive rotation +X toward +Y. Circles store radius; rectangles store full `width` and `height`; polygons store convex vertices and are normalized to counter-clockwise order.
- **Bodies, colliders and triggers**: body factories (`createStaticBody`/`createKinematicBody`/`createDynamicBody`) create a body at `(0, 0)` with no shape. Create colliders/triggers separately, give them shapes and attach them with `setColliderBody`/`setTriggerBody` (local offset/rotation allowed). Static and Kinematic bodies have infinite mass; Kinematic moves by its prescribed velocity without gravity/drag/collision response. Dynamic bodies receive gravity, drag, collision impulses, boundary constraints and sleeping. Colliders on the same body do not self-collide.
- **Materials, layers and mass**: each shaped Dynamic collider needs a registered material (for mass/inertia and contact properties). New shaped colliders copy `Collider.DefaultMaterial` (Wood initially; 0 after `Material.reset(true)`). Layer masks filter collider-collider and trigger-collider overlap; masks are integer bitmasks or hybrid name tables from `Layer`.
- **Events**: `TLP2D.Event` holds six global callbacks. Collider events use canonical `colliderID1 < colliderID2`; trigger events put the trigger's body and ID first. Persistent detection fires begin once, stay each substep while overlapping, end once on separation. Callbacks run after each physics substep and may mutate the world safely.
- **Time stepping**: `World.tick(worldID, dt)` accumulates elapsed time and runs whole fixed steps (default 1/60 s, at most 8 per call), dropping excessive whole-step backlog. `World.step(worldID, dt)` advances directly for deterministic tests or your own loop. `subSteps` splits one advance into multiple physics steps; `velocityIterations` controls solver iterations against cached contacts. `World.setFixedStep(worldID, nil)` disables the accumulator.
- **Solver**: velocity iterations default 8 (8–12 recommended for stacks). Position correction (4 iterations, 0.8 fraction, slop 0.005) resolves residual overlap. `restitutionThreshold` (0.5 default) applies only to new/re-activated contacts approaching faster than the threshold. CCD is opt-in per body (`setBodyCCD(worldID, bodyID, true)`), covers all its colliders and works for Dynamic/Kinematic movers.
- **Broadphase**: `hybrid` (default) places static-body colliders in the `SpatialHashMap` and dynamic/kinematic-body colliders in the `DynAABBTree`; `setBroadphase` switches to `'hash'` or `'tree'` without changing poses/contacts/sleep. `World.create({gridSize=..., maximumCells=...})` and the setter APIs configure the spatial hash.
- **Sleeping**: dynamic bodies connected by active contacts form islands. Low-motion islands sleep after the configured time threshold and stop consuming solver/broadphase work; setters, moving kinematic bodies and collisions with moving bodies wake them. Sleep is enabled by default; `isBodyAwake`/`wakeBody`/`sleepBody` and `get/setSleepSettings` control it.
- **Serialization**: `World.serialize(worldID, flags?)` / `World.deserialize(worldID, buffer, flags?)` save and restore the selected sections (`WorldFlags`: World, Bodies, Colliders, Triggers) with full validation and atomic restore. Omitted sections keep target entities/settings; restored worlds reset cached contacts/event state and preserve restored sleeping state. Registries use `Material/Shape/Layer.serialize()` and `.deserialize(buffer)` (validated merges with conflict detection).

## Documentation

| English | 中文 |
| --- | --- |
| [README](README.md) | [简体中文](README_ZhCn.md) |
| [API Reference](docs/API.md) | [API 参考](docs/API_ZhCn.md) |
| [Benchmark Results](docs/BENCHMARKS.md) | [基准测试结果](docs/BENCHMARKS_ZhCn.md) |
| [Changelog](docs/CHANGELOG.md) | [更新日志](docs/CHANGELOG_ZhCn.md) |
| [Coding Style](docs/CODING_STYLE.md) | [编码风格](docs/CODING_STYLE.md) |
| [Physics Playground](love-playground/README.md) | [物理游乐场](love-playground/README_ZhCn.md) |
| [Playground Design System](love-playground/DESIGN.md) | UI tokens, components and DPI rules (English). |

## Compatibility and verification

- Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0/2.1, Luau and the strict WOS/NecroDancer mod sandbox; environment detection is automatic and safe in restricted sandboxes.
- Verified by **5976 tests** across **37 test files** and **18 runtime configurations** (standard and minified builds on all nine runtimes listed above, including Luau via the `luau-web` WASM runtime and the strict WOS sandbox), plus a bytecode audit of both builds enforcing zero global writes and only sandbox-whitelisted global reads.
- The LOVE 11.5 Physics Playground passes **45 smoke checks** and **2745 selftest checks** on the standard and minified pure-Lua builds, covering JSON/theme round-trips and export, theme typography and live font/UI scaling, font discovery, configurable/redirection-safe save directories with slot and bulk deletion, Bounce preset rebound, vector icons, bundled CJK glyphs, English/Simplified Chinese switching, object renaming/search, saved names, multi-world sessions with simultaneous stepping and warnings, and debug material labels, with a DPI-aware, contrast-verified design system documented in [`love-playground/DESIGN.md`](love-playground/DESIGN.md).
- Full LuaLS annotations on the standard build (sumneko.lua 3.19.4 reports no diagnostics at Hint level).
- Benchmarks cover stack stability/throughput, crowds, broadphase modes, serialization, CCD, events and layer masks on eight runtimes; see [BENCHMARKS.md](docs/BENCHMARKS.md).
- Written for performance: cached transforms, masses and combined contact data, numeric contact caches, warm-started persistent manifolds, sleep-aware broadphase queries, lazily allocated CCD state, defensive getters and safe finalizers.

## Maintenance

TinyLuaPhysics2D is maintained by JagYayu. The original engine (v0.3) was written and maintained by him; since v0.4.0, ongoing development is directed and maintained by JagYayu with AI assisting in implementation, testing, documentation, and benchmarking.

## License

[WTFPL](LICENSE) — free to use, modify and distribute.
