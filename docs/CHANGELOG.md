# TinyLuaPhysics2D Changelog

**English** | [简体中文](CHANGELOG_ZhCn.md) · [README](../README.md)

All notable versions of TinyLuaPhysics2D. The library is a single pure-Lua file with no external dependencies; the version is also exposed at runtime as `TLP2D.version`.

Maintenance: TinyLuaPhysics was originally created and maintained by JagYayu (v0.3). Since v0.4.0, TinyLuaPhysics2D has been directed and maintained by JagYayu, with AI assisting in implementation, testing, documentation, and benchmarking.

## 0.6.1

### Fixed

- **Resting contacts no longer inject restitution energy.** The restitution velocity bias is now computed only when a contact is new or re-activated after separation (new and deactivated contacts use the `-1` last-solved-step sentinel). Previously the bias was recomputed from the post-gravity relative velocity every step, so whenever gravity added more normal speed per step than `restitutionThreshold`, a sustained resting contact was given restitution on every step. With high gravity (for example the NecroDancer playground's `0.981 * 60` acceleration at a 1/60 s fixed step), a stack of Wood bars never slept and could enter a one-point-contact limit cycle with horizontal twitching even at very high solver iteration counts. Fresh impacts still bounce above the threshold; a sustained contact is inelastic until it separates and re-forms.
- **Regression coverage.** `test_stability.lua` covers the NecroDancer PhysicsPlayground geometry (world size 5000, four Wood bars, high gravity) with sleeping enabled and disabled, all three broadphase modes, high solver iterations, the WorldObject/tick flow, single high-gravity boxes (Wood/Rubber) and fresh-impact bouncing. Total suite: **3150 tests** across 18 configurations.

## 0.6.0

### Added

- **Hybrid broadphase.** `World` now uses both broadphase structures together: static bodies live in the `SpatialHashMap` and dynamic/kinematic bodies live in the `DynAABBTree`. `World.setBroadphase(worldID, mode)` / `World.getBroadphase(worldID)` select `'hybrid'` (default), `'hash'` or `'tree'`; switching modes moves placements without changing positions, contacts, feature IDs, accumulated impulses or sleep state. OO wrappers `world:setBroadphase` / `world:getBroadphase` are provided.
- **Configurable spatial hash defaults.** `SpatialHashMap.DefaultGridSize` (50) and `SpatialHashMap.DefaultMaximumCells` (100000) are public mutable defaults; each hash can override them via `SpatialHashMap.new(gridSize, maximumCells)` or `map:setMaximumCells(maximumCells)`. Worlds accept `World.create({gridSize=..., maximumCells=...})` (and `WorldObject.new(options)`), validate unknown options, allocate the world ID only after validation succeeds, and expose `World.getSpatialHashMapMaximumCells` / `World.setSpatialHashMapMaximumCells` (plus OO wrappers). Existing footprints are validated before mutations and errors are atomic.
- **Materialless startup mode.** `Material.reset(withoutDefaultMaterials)` accepts an optional boolean. With `true` no built-in materials are registered, the registry is empty, the default material is `nil`, `TLP2D.Body.DefaultMaterial` is 0 and material IDs restart at 1 on future registration. A Dynamic shaped body without a material (or with an unknown ID) raises a descriptive error on mass queries, `World.step`/`tick` and `serialize`; `World.setBodyMaterial` or `Material.setDefaultMaterial` restores validity. Static/Kinematic and shapeless bodies can still be stepped.
- **Luau support.** The engine now recognizes Luau automatically and runs in the Lua 5.1-compatible subset (no `load`, `require`, `collectgarbage` or `bit` usage). The OO layer uses a `newproxy` sentinel when available and falls back to table `__gc`; `Serializer.type` is `"Default"`. A Node.js `luau-web` WASM test harness (`tests/run_luau.mjs`) runs the full suite on both builds and is part of the default `run_tests.py` runtime set.
- **Hybrid broadphase optimizations.** When static bodies are few relative to active bodies, each static AABB queries the dynamic tree once and its hits are buffered per active body (reported before that body's tree results) instead of querying the spatial hash per active body. The default sleep time threshold is now 0.25 s (faster resting response and more consistent resting behavior between broadphase modes).
- **New test suites.** `test_config.lua`, `test_broadphase.lua` and `test_material.lua` cover configurable defaults, world options, per-mode physics/contacts/sleep/deserialization equivalence and materialless behavior. Total suite: **3024 tests** across 18 configurations (standard + minified on Lua 5.1–5.5, LuaJIT 2.0/2.1, Luau and the strict WOS sandbox).

### Changed

- World stepping and solving use the hybrid broadphase by default; sleeping bodies are still retained in their configured structure so moving bodies can find and wake them. `World.deserialize` preserves the target world's broadphase mode, grid size and maximum cells.
- The spatial-hash defaults are no longer hard-coded inside the module: they live only on `TLP2D.SpatialHashMap` (`DefaultGridSize`, `DefaultMaximumCells`) and are read when a hash or world is created.
- The active default-material field remains `TLP2D.Body.DefaultMaterial`; solver iteration tuning is exposed as `TLP2D.World.DefaultSolverIterations` together with `getSolverIterations` / `setSolverIterations`.
- Tests now also run under Luau (via `luau-web` WASM) and minified builds; `collectgarbage`-dependent finalizer tests are skipped where the runtime does not expose or execute finalizers.

### Removed

- Removed legacy `World.applyGravity` (and `world:applyGravity`) — use `World.setGravity` / `world:setGravity` for per-step gravity acceleration.
- Removed `World.getIterations` / `World.setIterations` and OO aliases; use `World.getSolverIterations` / `World.setSolverIterations`. Removed `World.DefaultIterations`.
- Removed `World.DefaultGridSize`; spatial-hash defaults now live on `SpatialHashMap`. Removed `World.getBodyShapeData` (use `World.getBodyData`).
- Removed all legacy `TLP2D.Body.Default*` constants except `DefaultMaterial`.
- Removed compatibility-only parameters from `Collision.intersectPolygonWithCircle`, `Collision.contactPolygonWithCircle` and `Collision.contactPolygonWithPolygon`.
- Removed the legacy `docs/README_ZH_CN.md` redirect and stale development doc fragments; documentation now describes only the current API.

### Benchmarks and verification

- Both standard and minified builds pass the runtime test matrix, the strict WOS sandbox pass, the bytecode global audit (zero global writes, only whitelisted global reads) and the LuaLS Hint-level check.
- Updated benchmark tooling adds broadphase-mode measurements (`hybrid` / `hash` / `tree`) and runs on LuaJIT/Lua 5.1–5.5 plus Luau; see [BENCHMARKS.md](BENCHMARKS.md).

## 0.5.2

### Added

- **Minified build.** Each build now also emits `dist/TinyLuaPhysics2DMinified.lua`, generated from the standard library with the VS Code Lua Minify extension's bundled `luamin` engine. The minified file is about 38% of the standard build's size and preserves identical behavior.
- **Minified-build verification.** The test runner now exercises both the standard and minified builds across all eight runtime configurations (Lua 5.1–5.5, LuaJIT 2.0/2.1 and the strict WOS sandbox), and the bytecode global audit covers both builds.
- Version updated to **0.5.2**.

## 0.5.1

### Fixed

- **Collision regression in strictly sandboxed Lua environments (including Crypt of the NecroDancer: Synchrony mods).** The friction branch of the velocity solver wrote `impulseX` and `impulseY` without `local`, unintentionally creating global variables. Standard Lua silently allows this, but the game's mod sandbox rejects writes to undeclared globals. The resulting error occurred on the first nonzero friction impulse and aborted collision solving, so bodies moved but no longer collided. Both temporaries are now local, and a sliding-friction regression test asserts nonzero tangent impulses and speed reduction.
- **Sandbox-safe environment detection and object finalizers.** Removed top-level references to privileged globals (`newproxy`, `getmetatable`, `rawget`, `jit`) and replaced them with guarded probes, so the engine loads with the default mod permissions and detects LuaJIT-WOS automatically. On LuaJIT-WOS the object finalizer now ignores the proxy sentinel argument, which previously caused finalizer errors; Lua 5.1/LuaJIT sentinel acquisition no longer depends on unguarded globals.
- **Serializer backend detection** now uses literal environment names, so `Serializer.type` is selected correctly on all runtimes.

### Added

- Strict WOS-style sandbox test pass (`wos-luajit21`) alongside the seven standard Lua/LuaJIT runtimes, with a global whitelist, throwing global access, Proxy-finalizer checking and `LJBuffer` stubs.
- Bytecode audit in the development toolchain: zero global stores and only whitelisted global reads in the compiled engine.
- `dist/TinyLuaPhysics2D.lua`: UTF-8 BOM + CRLF build for direct use in NecroDancer mods (the root `TinyLuaPhysics.lua` remains BOM-free/LF).

### Documentation

- Full LuaDoc comments and LuaLS type annotations for every public module, function, field and enum; zero Hint-level LuaLS diagnostics on both builds.
- Added the bilingual API reference, benchmark results and this changelog in separate English and Chinese files.

### Repository

- Integrated the original repository history and assets: the WTFPL `LICENSE` file and `docs/Icon.png` are retained.
- The legacy root `TinyLuaPhysics2D.lua` (v0.3) is superseded by `TinyLuaPhysics.lua` and the WOS-ready `dist/TinyLuaPhysics2D.lua` build; `docs/README_ZH_CN.md` now redirects to `README_ZhCn.md`.

## 0.5.0

This is the physics overhaul. It changes the meaning of `World.setIterations` and the default stepping behavior.

### Added

- **Fixed timestep.** `World.tick(world, deltaTime)` now feeds a fixed-step accumulator (default 1/60 s, at most 8 steps per call, excess whole steps dropped) and returns the number of steps executed. `World.step(world, deltaTime)` advances directly with the configured sub-steps. Use `setFixedStep` / `getFixedStep` and `setSubSteps` / `getSubSteps` to configure them.
- **Persistent contact manifolds with warm starting.** Contacts are cached per body pair in numeric tables and reused across frames; accumulated normal and tangent impulses are applied at the start of each solve. `getContactCount` / `getContacts` expose read-only debug snapshots.
- **True solver iterations.** `setIterations` / `getIterations` (aliases `setSolverIterations` / `getSolverIterations`) now control sequential-impulse velocity iterations; the default is 8, and 8–12 is recommended for stacks.
- **Stable polygon clipping and feature IDs.** Polygon-polygon contacts use reference/incident face clipping with adjacent-face hysteresis and persistent contact feature IDs, improving continuity of contact points across frames.
- **Sleeping and islands.** Bodies connected through active dynamic contacts form islands. Islands that stay below configurable linear/angular velocity thresholds for long enough go to sleep and skip integration, broadphase queries and solving. Moving bodies and moving kinematic bodies wake sleeping islands. APIs: `isBodyAwake`, `wakeBody`, `sleepBody`, `setSleepingEnabled`, `getSleepingEnabled`, `setSleepSettings`, `getSleepSettings`.
- **Gravity API.** `setGravity` / `getGravity` store an acceleration applied to awake dynamic bodies once per physics step. The legacy `applyGravity` still adds a velocity delta per call (useful with frame-rate-independent `g * dt`).
- **Position and restitution tuning.** `setPositionIterations` / `getPositionIterations`, `setPositionCorrection` / `getPositionCorrection`, `setPenetrationSlop` / `getPenetrationSlop` and `setRestitutionThreshold` / `getRestitutionThreshold`. Position correction now includes angular response and a penetration slop; restitution is applied only above the threshold velocity.
- **Body accessors.** `getBodyVelocity`, `setBodyVelocity`, `changeBodyVelocity`, `getBodyAABB`, `getBodyMass`, `getBodyAngularMass`, plus `getBodyShapeData` alias.
- **OO API coverage.** `WorldObject` and `BodyObject` wrappers expose all new stepping, solver, gravity, sleeping, tuning, contact and serialization APIs, and wrappers now exist for all body mutators.

### Changed

- `World.tick` uses fixed-step accumulation by default and only advances when a full fixed step has accumulated; `World.step` is the deterministic single-call advance for tests and custom loops.
- `World.setIterations` sets solver iterations rather than step subdivisions; defaults are `DefaultIterations = 8`, `DefaultSubSteps = 1`, `DefaultFixedTimeStep = 1/60`, `DefaultMaxSubSteps = 8`, `DefaultPositionIterations = 4`, `DefaultPositionCorrection = 0.8`, `DefaultPenetrationSlop = 0.005`, `DefaultRestitutionThreshold = 0.5`, `DefaultSleepLinearThreshold = 0.05`, `DefaultSleepAngularThreshold = 0.05`, `DefaultSleepTimeThreshold = 0.5`.
- Position correction uses the configured slop and correction fraction, so tiny resting penetration remains instead of fully projecting bodies apart every step.
- Boundary planes are frictionless translational constraints and are projected every velocity iteration while touching; use static bodies when friction against a floor is required.
- Restored worlds start with awake bodies and cleared contacts. World settings and grid size are preserved across `deserialize`.
- Serializer backend selection is determined from the runtime environment (`LJBuffer` on LuaJIT 2.1 where `string.buffer` is available, otherwise the safe `Default` text backend).

### Fixed

- Stack jitter, drift and solver instability under high iteration counts caused by one-pass solving, repeated full penetration projection and non-persistent contact points.
- Friction is now angle-independent in application (order-independent material combine rules were already applied); the solver handles restitution threshold and static/dynamic friction clamping per contact.
- Serializer backend detection constants that could leave LuaJIT on the wrong backend.
- Boundary-resting stacks could be pushed back into the floor by warm-started contact impulses; contact solving now alternates with boundary velocity projection.

## 0.4.0

### Added

- `DynAABBTree` (dynamic AABB tree) and `SpatialHashMap` (uniform grid broadphase) modules with validated APIs and deterministic element IDs; `World` uses a spatial hash broadphase by default (grid size 50, configurable with `setGridSize`).
- Safe pure-Lua `Serializer` backend (no `load`/`loadstring`), using a deterministic literal format that stores materials by name and validates the whole snapshot; LuaJIT/WOS can use a buffer backend when available.
- Atomic, fully validated `World.deserialize`: any error leaves the world untouched.
- Monotonic body and material IDs, defensive copies from getters and `iterate*` functions, input validation with descriptive error messages throughout.
- Complete collision API: strict touching semantics, SAT polygon intersection, polygon/polygon clipping contact generation, circle/polygon and circle/circle contact helpers, AABB tests.
- `World.getBodyVelocity` / `setBodyVelocity`, `getBodyAABB`, `getBodyMass`, `getBodyAngularMass`, `getBodyShapeData` and OO wrappers for them.
- `Material.register` custom materials with validation, built-in material registry, `getDefaultMaterial` / `setDefaultMaterial`, and friction combine modes (`Average`, `Minimum`, `Maximum`, `Multiply`).
- `Shape.predefinePolygon` for reusable convex polygons, with vertex validation and counter-clockwise normalization.

### Changed

- Rebuilt the implementation around a consistent inverse-mass solver: static and kinematic bodies have infinite mass and are never moved by gravity, collisions or boundaries; only dynamic bodies receive gravity, drag, collisions and boundary constraints.
- Kinematic bodies integrate their prescribed linear/angular velocity without drag; dynamic bodies apply exponential drag (`exp(-drag * dt)`) before integration.
- Unified environment detection for Lua 5.1–5.5, LuaJIT 2.x and LuaJIT-WOS; `TLP2D.Object` availability no longer depends on the module name passed to `require`.
- Polygon inertia is computed about the body origin using absolute area; mass uses the absolute polygon area.
- `Material.iterate` returns defensive copies; material names are unique; `Shape.predefinePolygon` requires unique string names.
- Object-oriented wrappers are finalized safely on every runtime (proxy sentinels on Lua 5.1/LuaJIT and WOS, table `__gc` on Lua 5.2+); worlds own their body wrappers.

### Fixed

- Vector normalization, segment closest-point degeneracy, `Utils.copyArray` (depth handling, cycles) and number-array serialization.
- Collision detection edge cases: contained vertices, touching shapes, degenerate polygons, normal orientation, polygon orientation.
- Mass/inertia recalculation and dirty flags after shape or material changes; setters now always invalidate caches.
- Spatial hash key collisions and duplicate broadphase queries; empty grid cells are removed; updating or removing elements is safe.
- Boundary collision handling for oversized bodies, velocity zeroing on the corrected axis, and rotation/velocity setter edge cases.
- Serializer and world restore edge cases (material name mapping, shape validation, ID validation, malformed payloads).
- Removed private helper exports from public modules.

## 0.3.0

- Original pure-Lua 2D physics engine (`TinyLuaPhysics.lua`) by JagYayu. Baseline for the versions above; the original file is kept unchanged as a historical reference.
