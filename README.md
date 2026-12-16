# TinyLuaPhysics2D

**English** | [简体中文](README_ZhCn.md)

<img src="docs/Icon.png" width="120" alt="TinyLuaPhysics2D icon" />

TinyLuaPhysics2D is a lightweight, zero-dependency 2D rigid-body physics engine written in pure Lua. It ships as a single file and is designed for games and simulations that need a compact, embeddable physics core, including the sandboxed Lua environment of Crypt of the NecroDancer (WOS) mods.

Current version: **0.5.1**. TinyLuaPhysics was originally created and maintained by JagYayu (v0.3). Subsequent versions are maintained by JagYayu under the TinyLuaPhysics2D name, with AI assisting in implementation, testing, and documentation under his direction. Released under the WTFPL license.

## Features

- **Pure Lua, single file** — no native modules or external dependencies. Runs on Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0/2.1 and inside the default WOS mod sandbox.
- **Rigid-body simulation** — Static, Kinematic and Dynamic bodies with circle, rectangle and convex-polygon shapes; mass and rotational inertia derived from density and area.
- **Materials** — eight built-in materials plus custom materials with density, restitution, static/dynamic friction, friction combine rule, and linear/angular drag.
- **Broadphase** — built-in `SpatialHashMap` (the default world broadphase) and a dynamic `DynAABBTree`.
- **Collision detection** — AABB, circle-circle, circle-convex-polygon and SAT convex-polygon tests; strict overlap semantics (touching is not a collision); stable reference/incident-face polygon clipping with persistent feature IDs.
- **Stable solver** — persistent contact manifolds, warm starting, sequential-impulse velocity solver with configurable iterations, slop/fraction-based position correction, restitution threshold, friction, substeps and boundary constraints.
- **Time stepping** — fixed-timestep accumulator in `World.tick` with configurable step and catch-up cap, plus direct deterministic `World.step`, world gravity and the legacy `applyGravity` velocity-delta helper.
- **Sleeping** — island-based sleeping, wake propagation, velocity thresholds and configurable timers; sleeping bodies are skipped by the solver and broadphase until woken.
- **Serialization** — safe deterministic text format by default (never executes code), optional `LJBuffer` backend on LuaJIT 2.1 / WOS; materials are stored by name and snapshots are validated before replacing a world.
- **Object-oriented API** — optional `WorldObject` / `BodyObject` wrappers with safe finalizers on every supported runtime.
- **Developer-friendly** — full LuaLS type annotations and public API documentation; deterministic, allocation-conscious hot paths; OO and functional APIs share the same engine.

## Files

| File | Purpose |
|---|---|
| `TinyLuaPhysics.lua` | Single-file library (UTF-8 without BOM). Load with `require("TinyLuaPhysics")` or `dofile("TinyLuaPhysics.lua")`. |
| `dist/TinyLuaPhysics2D.lua` | Same library with UTF-8 BOM + CRLF line endings, ready to drop into a NecroDancer/WOS mod as `TinyLuaPhysics2D.lua`. |
| [docs/API.md](docs/API.md) | Complete API reference, module guides and examples (English). |
| [docs/BENCHMARKS.md](docs/BENCHMARKS.md) | Benchmark methodology and detailed results (English). |
| [docs/CHANGELOG.md](docs/CHANGELOG.md) | Version history (English). |

Chinese documentation: [README_ZhCn.md](README_ZhCn.md), [docs/API_ZhCn.md](docs/API_ZhCn.md), [docs/BENCHMARKS_ZhCn.md](docs/BENCHMARKS_ZhCn.md), [docs/CHANGELOG_ZhCn.md](docs/CHANGELOG_ZhCn.md).

## Quick start

```lua
local TLP2D = require("TinyLuaPhysics")
local World = TLP2D.World

local world = World.create()
World.setGravity(world, 0, -9.8)                 -- gravity in units/s^2
World.setIterations(world, 8)                    -- velocity solver iterations (8-12 recommended)
World.setBoundary(world, -100, -100, 100, 100)   -- optional invisible boundary

local floor = World.createStaticBody(world)
World.setBodyShapeRectangle(world, floor, 200, 2) -- full width and height
World.setBodyMaterial(world, floor, "Steel")
World.setBodyPosition(world, floor, 0, -10)       -- floor top at y = -9

local ball = World.createDynamicBody(world)
World.setBodyShapeCircle(world, ball, 1)
World.setBodyMaterial(world, ball, "Rubber")
World.setBodyPosition(world, ball, 0, 5)

local dt = 1 / 60
for _ = 1, 600 do
	World.tick(world, dt) -- fixed-step accumulator; returns the number of steps executed
end

local x, y = World.getBodyPosition(world, ball)
local vx, vy = World.getBodyVelocity(world, ball)
print(TLP2D.version, x, y, vx, vy)

World.destroy(world)
```

Object-oriented style:

```lua
local TLP2D = require("TinyLuaPhysics")

local w = TLP2D.WorldObject.new()
w:setGravity(0, -9.8)

local floor = w:newStaticBody()
floor:setShapeRectangle(40, 2)
floor:setMaterial("Steel")
floor:setPosition(0, -1)

local box = w:newDynamicBody()
box:setShapeRectangle(2, 2)
box:setMaterial("Wood")
box:setPosition(0, 5)

for _ = 1, 600 do
	w:tick(1 / 60)
end
print(box:isAwake(), box:getPosition())
w:delete()
```

## Adding a custom material

```lua
local Material = TLP2D.Material

local clayID = Material.register(
	"Clay",                           -- unique name (also usable in serialized snapshots)
	1.8,                              -- density > 0 (mass per unit area)
	0.05,                             -- restitution in [0, 1]
	0.6,                              -- static friction in [0, 1]
	0.5,                              -- dynamic friction in [0, 1]
	Material.FrictionCombine.Average, -- combination rule
	0.2,                              -- linear drag >= 0
	0.1                               -- angular drag >= 0
)

-- Assign by ID, name or material record.
World.setBodyMaterial(world, ball, clayID) -- or "Clay"
```

Custom materials must be registered before restoring a snapshot that references them, because snapshots store material names. You can also call `Material.setDefaultMaterial("Clay")` before creating bodies to make it the default material, and `World.setBodyMaterial(world, body, "Clay")` after creation. See [docs/API.md](docs/API.md) for the full material guide and built-in material properties.

## Concepts at a glance

- **Coordinates and units**: world units are arbitrary (meters, pixels, tiles — choose one convention); gravity is a world acceleration; rotations are in radians; positive rotation follows the standard math convention (+X towards +Y). Circle shapes store a radius; rectangles store full `width` and `height` centered on the body origin; polygons store convex local-space vertices and are normalized to counter-clockwise order.
- **Bodies**: Static and Kinematic bodies behave as infinite mass. Kinematic bodies move by their prescribed velocity without gravity, drag or collision response. Dynamic bodies receive gravity, drag, collision impulses, boundary constraints and sleeping. New bodies have no shape until you assign one.
- **Time stepping**: `World.tick(worldID, dt)` accumulates elapsed time and runs whole fixed steps (default 1/60 s, at most 8 per call), dropping excessive backlog. `World.step(worldID, dt)` advances directly and is useful for deterministic tests or your own loop. `subSteps` splits one advance into multiple physics steps; `iterations` controls solver iterations against cached contacts.
- **Shapes and materials**: use `World.setBodyShapeCircle/Rectangle/Polygon` and `World.setBodyMaterial` on a body; keep references to the IDs returned by creation calls. Shapes and materials trigger mass/AABB/contact updates automatically.
- **Sleeping**: dynamic bodies connected by active contacts form islands. Low-motion islands sleep after the configured time threshold and stop consuming solver/broadphase work; setters, collisions with moving bodies and kinematic motion wake them. Sleep is enabled by default.
- **Serialization**: `World.serialize(worldID)` / `World.deserialize(worldID, buffer)` save and restore bodies, shape data, state and material names; world settings (gravity, timestep, solver, sleep, boundary, grid) are preserved by deserialization.

## Documentation

- [API Reference (English)](docs/API.md) · [API 参考（简体中文）](docs/API_ZhCn.md)
- [Benchmark Results (English)](docs/BENCHMARKS.md) · [基准测试结果（简体中文）](docs/BENCHMARKS_ZhCn.md)
- [Changelog (English)](docs/CHANGELOG.md) · [更新日志（简体中文）](docs/CHANGELOG_ZhCn.md)
- [Chinese README](README_ZhCn.md)

## Compatibility and verification

- Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0/2.1 and the strict WOS/NecroDancer mod sandbox; environment detection is automatic and safe in restricted sandboxes.
- Full LuaLS annotations (sumneko.lua 3.19.4 reports no diagnostics at Hint level on both built files).
- Verified by a strict suite of 1160 tests across 8 runtime configurations (Lua 5.1–5.5, LuaJIT 2.0/2.1 and a strict WOS sandbox), plus a bytecode audit that enforces zero global writes and only sandbox-whitelisted global reads.
- Written with performance in mind: cached transforms/masses, numeric contact-pair caches, warm-started persistent manifolds, sleep-aware broadphase queries, defensive getters and safe finalizers.

## Maintenance

TinyLuaPhysics2D is maintained by JagYayu. The original engine (v0.3) was written and maintained by him; since v0.4.0, ongoing development is directed and maintained by JagYayu with AI assisting in implementation, testing, documentation, and benchmarking.

## License

[WTFPL](LICENSE) — free to use, modify and distribute.
