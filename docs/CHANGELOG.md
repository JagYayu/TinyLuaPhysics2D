# TinyLuaPhysics2D Changelog

## 1.1.0

- Undo cached friction when a contact's normal impulse drops to zero. This prevents rolling balls from accelerating up walls after hitting a Grid corner.
- Preserve evaluation order in tree perimeter and polygon area calculations. Compare syntax trees during the build to catch floating-point reassociation.
- Process each candidate pair once per discrete substep and reject separated bounds before filtering. Reuse up to 128 idle contact records per world.
- Add `World.iterateBodyPoses` and `World.iterateColliderBounds` with corresponding object methods for reading poses and bounds in creation order.
- Keep contact changes local when support, shape or mask edits wake sleeping bodies. Dispatch sleep and wake transitions in order. Preserve forces submitted by the last substep's events.
- Add optional `World.tick(w, dt, beforeStep)` and `World.setCollisionFilter(w, filter)` with matching object methods. CCD respects joint exclusions and tests swept paths of both movers when one enables CCD.
- Synchronize ray queries after edits, deduplicate fallback hits, sort both result formats consistently and handle zero distance. Validate polygon convexity and reject oversized hash placements before changing geometry.
- Reject orphaned snapshot references on export. Deserialization returns the restored section mask. OO iterators replace affected wrappers. Invalidate cached masses after registry resets.
- Avoid retaining near-miss contacts. Index large sets of swept paths and add focused query benchmarks. Split world source files while preserving single-file delivery.
- Stage both engine outputs before publication. Add a dependency lock, local verification, isolated LÖVE suites and explicit release manifests. See [Playground changes](../love-playground/CHANGELOG.md).
- Ran 376 tests across 18 build and runtime combinations. 6,764 executions passed, none failed and four were skipped because Luau lacks `collectgarbage`.

## 1.0.3

### Added

- **Playground JIT compiler switch.** The LOVE Playground Debug → Performance section now has a **JIT compiler** toggle. It calls LuaJIT `jit.off()` / `jit.on()` immediately and flushes compiled traces so interpreter-vs-JIT comparisons and JIT-specific diagnostics work without restarting. The switch state is stored as `jitEnabled` in `profile.json` and restored on startup; runtimes without LuaJIT show a notice instead. The engine library and its public API are unchanged from 1.0.2.

### Tests

- Engine suite unchanged from 1.0.2: **6192 passed / 0 failed** across 18 runtime configurations x 38 test files. LOVE 11.5 smoke **45** and selftest **2771** checks on standard and minified builds (new JIT toggle/profile checks); packaged .love and fused standalone executable re-verified.

## 1.0.2

### Changed

- **Incremental active-body and contact/joint caches.** The World now maintains awake dynamic bodies, moving kinematic bodies, pending-force bodies, per-collider contact adjacency, and active/solve contact and joint record lists. Sleeping bodies, their contacts and their joints are no longer traversed by integration, CCD, broadphase, islands, solver iterations, event stays or force clearing. Kinematic bodies with zero velocity are skipped, and kinematic motion lists update from the velocity setters. Wake/sleep, create/destroy, island sleep, restore and deserialize keep the lists consistent, while serialization output is unchanged.
- **Explicit event lifecycle.** Collider begin/end are queued from contact activation/deactivation and event stay callbacks iterate only active contact pairs (or all cached pairs with World.setSleepingStayEvents(worldID, true)). Body awake/sleep events are dispatched from the same queues, so sleeping pairs produce no stay callbacks by default and resume without duplicate begin events.
- **CCD broadphase candidate queries.** CCD sweep no longer scans every collider in the world for each mover: it queries the spatial hash and DynAABBTree with the swept AABB, deduplicates candidates, and still wakes sleeping or static colliders in the path.
- **Solver and force early exits.** Velocity/position iterations use the active/solve lists and skip entirely when only sleeping contacts remain; pending forces are cleared only for bodies that have forces.

### Fixed

- **Degenerate DynAABBTree under mixed awake/sleeping workloads.** Inserting leaves in descending order could grow the tree by one level per update until the periodic rebuild ran several times per step. Insertion now performs local AVL-style rotations along the parent chain (dynBalancePath). Mixed-scene height stays stable instead of growing from 11 to 31 over 200 updates, and the new regression test checks balance, placement and queries.
- **Performance when many bodies sleep but a few collide.** On Lupa LuaJIT 2.1 at 60 Hz, the tracked benchmark (10,000 sleepers plus a 10,000-collider static field) now steps in about 0.005 ms; the v1.0.1 all-sleeping baseline (10,000 sleepers without the field) was about 3.36 ms. With 10,000 sleepers, adding 20 / 100 / 300 awake boxes costs about 0.14 / 0.85 / 1.87 ms per step in that run (baseline 4.97 / 8.82 / 10.82 ms), and sleepers stay asleep. The Playground Perf Test preset uses the same incremental path.

### Tests

- Engine suite **6192 passed / 0 failed** across **18 runtime configurations** (standard and minified builds x Lua 5.1-5.5, LuaJIT 2.0/2.1, Luau WASM, strict WOS sandbox) and **38 test files**; new tests/test_active_cache.lua covers list invariants, kinematic motion, sleeping stay events, explicit end events, pending forces, motor joints, CCD candidates, island quiescence, deserialize rebuild, wake propagation and balanced tree updates.
- LOVE 11.5 Physics Playground smoke **45** and selftest **2745** checks on standard and minified builds; packaged .love and fused standalone executable re-verified. Benchmarks regenerated in benchmarks/RESULTS.md and docs/BENCHMARKS*.md.

## 1.0.1

### Added

- **Reusable contact snapshots.** `World.getContactsInto(worldID, out)` (and OO `WorldObject:getContactsInto(out)`) copies the same debug snapshots as `getContacts` into a caller-owned table, reusing existing entry and point tables and trimming stale trailing entries. Rendering debug views and tools can call it every frame without creating snapshot tables.

### Fixed

- **Playground frame-time / GC pressure under the Performance preset when bodies are awake and colliding.** `Render.worldToScreen` recomputed `Layout.compute` on every call (six new tables per call, called thousands of times per frame for visible colliders and bodies), allocating several MB per frame. The renderer now reuses the frame layout viewport (with a dimension-checked fallback), reuses a polygon scratch table and rectangular drawing path, and draws contact points from reusable snapshots. In the LOVE benchmark scene (10,240 colliders, 240 awake dynamics) per-frame draw allocations dropped from about 5.5 MB to about 0.13 MB, and viewport allocations from about 3.8 MB to about 0.08 MB.
- **Engine contact and CCD hot paths.** Ordinary (non-Grid) contacts use the fast feature-ID warm-start merge path and skip grid-tuple bookkeeping; CCD scratch maps and the mover list are reused between steps and only cleared when dirty. The Playground skips per-event log string formatting when logging is quiet, avoids script dispatch timing checks when no scripts are mounted, and caches dynamic body IDs for the awake counter.

### Tests

- Engine suite **5976 passed / 0 failed** across **18 runtime configurations** (standard and minified builds × Lua 5.1–5.5, LuaJIT 2.0/2.1, Luau WASM, strict WOS sandbox) and **37 test files** (new `tests/test_v101.lua` covers snapshot reuse, validation, trimming and Grid-to-Rectangle contact field cleanup).
- LOVE 11.5 Physics Playground smoke **45** and selftest **2745** checks on standard and minified builds; packaged `.love` and fused standalone executable re-verified.

## 1.0.0

### Added

- **Full audit pass and release engineering.** Tracked the engine source in `src/` (ten parts), tests in `tests/`, tooling in `tools/` and benchmark data in `benchmarks/`; added `requirements-dev.txt`, `package.json` (development-only luamin/luau-web), `.github/workflows/ci.yml` and [docs/AUDIT.md](AUDIT.md) / [docs/AUDIT_ZhCn.md](AUDIT_ZhCn.md) with the 1.0.0 audit findings, resolved items and deferred work.
- **Detailed ray hits.** `World.castRayHits` (plus OO `WorldObject:castRayHits` and the script `world.castRayHits`) appends `{ kind, id, fraction, distance, x, y, nx, ny }` tables for every hit, sorted nearest-first (ties by ID, then kind), without clearing the caller's results table.

### Changed

- **Ray casting robustness and zero allocation.** Broadphase ray queries now query both `DynAABBTree` and `SpatialHashMap` and deduplicate collider hits, skip unusable hash spans safely (including infinite distance) and keep a reusable per-world workspace without regrowing hit scratch arrays. After warm-up, `testRay`, `castRayClosest` and `castRay` allocate no per-call tables on LuaJIT and Lua with `collectgarbage` (verified across all 18 runtime/build configurations).
- **`World.deserialize`** additionally returns the effective section flags (additive; callers ignoring extra returns are unchanged). OO `WorldObject:deserialize` invalidates only wrappers belonging to restored sections and prunes dead body wrappers.
- **Strict static CCD.** `World.setBodyCCD` on a Static body now raises `static bodies cannot use CCD`; `getBodyCCD` returns false for Static bodies.

### Fixed

- **Joint solver warm starting** no longer applies stale limit or distance impulses after a limit/motor is disabled or re-enabled (limitMode/distanceMode checked and the corresponding impulse reset).
- **Grid-grid contact feature IDs** include the cell tuple, so identical cell feature numbers in different cell pairs no longer alias during warm starting. `Shape.deserialize` validates every polygon and Grid record before committing, so invalid snapshots cannot partially mutate the registry. CCD scratch is cleared after each step and on world destroy/restore.
- **OO joint getters** are consistent: Distance limit queries report limits as enabled and `setLimitEnabled` points to `setLimits`; Weld reports that it has no limits or motor; `isMotorEnabled` rejects non-motor joints with a clear error.
- **Physics Playground audit fixes:** script sandbox uses safe pcall/xpcall wrappers and saves/restores instruction-hook state, and no longer exposes `getmetatable`/`setmetatable` to scripts or userdata source; atomic save-directory writes with backup/rollback, native Win32 directory creation/listing without shell fallback, quoted POSIX commands and a guarded Windows explorer fallback; time-based Performance Monitor sampling uses interval averages and carries the remainder; the profile follows the active save root and reconciles live sessions on root/profile reload; search/filter resets object scroll to the top; UTF-8-safe field and script-editor editing; script editor dirty guards and compile-before-swap reload; atomic slot writes with validation/rollback for slots, duplicate session and clone body; custom presets ignore legacy debug overlays and validate settings; held forces stop on pause/tool/selection/focus/delete; trigger overlap sets and visible-collider culling are cached per frame; remaining dynamic playground logs are localized in English and Simplified Chinese.

### Tests

- Engine suite **5922 passed / 0 failed** across **18 runtime configurations** (standard and minified builds × Lua 5.1–5.5, LuaJIT 2.0/2.1, Luau WASM, strict WOS sandbox) and **36 test files**.
- LOVE 11.5 Physics Playground smoke **45** and selftest **2745** checks on standard and minified builds (also verified through the packaged `.love` and fused standalone executable).
- Static gates: code-rule check, bytecode globals audit (zero GSET, whitelisted GGET), StyLua format check, README example runner (English + Chinese) and rockspec lint.

### Notes for upgraders

- `profile.json` now lives under the active save directory (`<save root>/profile.json`), so changing the save directory also switches profiles.
- The script sandbox intentionally omits `getmetatable`/`setmetatable`; use plain tables and the provided `world`/`draw` APIs.
- Snapshot format remains v3 with unchanged `WorldFlags`; no migration is required for engine snapshots, profiles or custom presets.

## 0.14.1

### Removed

- **Experimental native accelerator removed.** The project is pure Lua again: `native/` sources, `dist/TinyLuaPhysics2DNative.dll`, `dist/TinyLuaPhysics2DNative.lua`, the `TLP2D.Native` API surface and Playground `--engine=native`/`--native` options are gone. The Playground Build button cycles only standard and minified pure-Lua builds.
- **Safe legacy migration.** `profile.json` profiles and custom presets that reference `engine: "native"` load as `standard`; unknown engine values are still rejected.

### Tests

- Engine suite **5778 passed / 0 failed** across 18 runtime/build configurations and 35 test files (the native-kernel test file was removed with the accelerator).
- LOVE smoke 45 and selftest **2696** on both standard and minified pure-Lua builds, including engine toggle and legacy profile/preset migration checks. The standalone package is rebuilt without the native DLL/wrapper.

## 0.14.0

### Added

- **Broadphase ray casting.** `World.testRay`, `World.castRayClosest`, `World.castRay` and `World.castRayToPoint` support Circle, Rectangle/Polygon, Point, Line and Grid solid cells, optional triggers, layer masks and unique nearest-first hit IDs with a reusable per-world workspace. OO `WorldObject` delegates and the script `world` facade expose the same functions.
- **Playground Raycast preset.** A new Raycast preset combines a pillar, tilted box, Grid platform, kinematic probe, dynamic target and trigger; its bundled `ray_sensors` script casts nine rays per update, logs hit summaries and draws rays/hit dots.
- **Joint creator and Clone Body.** The Objects tab can create Distance/Revolute/Weld/Prismatic joints from two bodies (or world anchors), with anchors, limits, motor and collision options; the selected body Inspector Actions adds **Clone Body**, which deep-copies the body, its colliders/triggers/shapes/materials/layers/masks/names/userdata/velocity and CCD without joints.

### Changed

- **Toolbar and presets.** The Playground toolbar order is now Select (default), Move, Rotate, Scale, Drag, Torque; presets never change debug overlay states (custom presets no longer store debug settings).

### Fixed

- **Grid-corner CCD.** Grid vs polygon sweeps now use an exact cell-to-convex distance when separated, and at a time of impact the inward normal velocity component of a Dynamic body is removed. A 45-degree rotated box hitting a Grid cell corner rolls off instead of freezing while velocity grows without bound.
- Raycast tests guard the allocation assertion on runtimes without `collectgarbage` (Luau).

### Tests

- Engine suite **5832 passed / 0 failed** across 18 runtime/build configurations and 36 test files (adds `test_ccd_grid.lua` and `test_raycast.lua`).
- LOVE smoke 45 and selftest **2687** on standard/minified builds (**2689** with the native accelerator).

## 0.13.0

- Engine stays 0.13.0 API/serialization compatible. New C++17 native accelerator `dist/TinyLuaPhysics2DNative.dll` + LuaJIT FFI wrapper `dist/TinyLuaPhysics2DNative.lua` (native spatial grid, circle-circle/circle-AABB/convex SAT/AABB-pair kernels); LOVE Playground gains `--engine=native`, with safe fallback on non-LuaJIT runtimes. World orchestration, solver and callbacks remain Lua in this release.
- Playground: tool-specific Tool Strength, last-step Force/Torque caching in BODY INFO, stable fixed-width monitor chart buckets with editable Sample (ms), large bold headings/dividers, all Markdown documents shipped unchanged and unversioned standalone ZIP.
- Tests: engine 5598 across 18 configs / 34 files; LOVE smoke 45 / selftest 2548 (native 2550).

**English** | [简体中文](CHANGELOG_ZhCn.md) · [README](../README.md)

All notable versions of TinyLuaPhysics2D. The library is a single pure-Lua file with no external dependencies; the version is also exposed at runtime as `TLP2D.version`.

Maintenance: TinyLuaPhysics was originally created and maintained by JagYayu (v0.3). Since v0.4.0, TinyLuaPhysics2D has been directed and maintained by JagYayu, with AI assisting in implementation, testing, documentation, and benchmarking.

## 0.12.2

### Added

- **Profile config.** `profile.json` in the active save directory stores debug overlays, current tool, right/left tabs, sessions with running state, time scale, tool strength, theme, font, language and Performance Monitor settings (sampling interval, stat mode, paused). It validates every field, auto-saves every 60 seconds and on exit, and can be manually saved, loaded, cleared or enabled/disabled from the Save tab.
- **Reset-to-defaults buttons** for Debug overlays, Inspector tool strength and World solver settings.
- **Playground documentation split.** Release highlights moved to `love-playground/CHANGELOG.md` / `CHANGELOG_ZhCn.md`; the complete script editor, sandbox, `world.*`, `draw.*` and callback reference is in `love-playground/SCRIPTING.md` / `SCRIPTING_ZhCn.md`.

### Changed

- **HUD and left panel.** HUD row 3 shows only camera/zoom (redundant Tool and World segments removed); the left panel is split into Worlds, Presets and Objects tabs with independent scroll offsets. The Push tool is labelled Drag and the Performance preset displays as Perf Test.
- **Performance Monitor.** Dimmed in-page overlay with eight charts (script callbacks, engine physics, frame total, FPS, Lua memory MB, per-frame memory delta, engine allocation MB/frame, GC-reclaimed MB/s), Min/Avg/Max/All curve modes, configurable sampling interval (0 = every frame; >0 = time-based sampling, intermediate frames discarded), MB units and `~` axis ranges.
- **Typography and Inspector.** Noto Sans SC Bold is used for title/subtitle/heading text; clearer dividers and bold headings separate the selected object, its linked body and BODY INFO.
- **Localization.** All script-editor controls (Reload, Unload, Mount, New script, Open scripts folder, Scripts) are localized in English and Simplified Chinese; the editor hint recommends VS Code or another external editor.

### Fixed

- Debug stay-events hint now states that the setting is stored in world snapshots and affects event callbacks only, not physics.
- The Performance preset display name no longer collides with custom preset naming (both "Performance" and "Perf Test" are reserved).

### Tests

- LOVE smoke 45 and selftest **2475** pass on standard and minified builds (and packaged/fused builds). Engine suite unchanged: **5544 tests** across 18 runtime/build configurations and 33 files.

## 0.12.1

### Added

- **Engine CCD for every shape.** Point, Line and Grid colliders and triggers now participate in conservative-advancement TOI sweeps, including Point/Line vs Circle/Polygon, Grid vs Grid and dynamic Grid vs polygon. Zero-area Point/Line pairs remain non-colliding and never produce a TOI.
- **Playground Inspector linkage.** Selecting a Collider, Trigger or Joint appends an editable belonging-body editor (Name, Userdata, transform, dynamics, wake/sleep, flags) and a read-only BODY INFO summary (combined material details, mass, angular mass, linear/angular drag, collider/trigger/joint IDs, force, torque, sleep time). Divider rules separate Tool Strength, the selected object and the linked body.
- **Object names and userdata.** Every Body, Collider, Trigger and Joint supports a Name and a Userdata source that must start with `return` and return a table. Sources are validated in a safe sandbox (no os/io/love/TLP2D) and exposed to scripts as deep copies via `world.get<Kind>Name` / `world.get<Kind>UserData`. Userdata is saved with slots (`.userdata`).
- **Custom presets.** Save the current scene as a named preset from the left panel; `presetstore.lua` stores validated snapshots under `presets/<id>.json` in the active save directory. Presets reload at startup, can be overwritten by name or deleted, and are validated in a fresh engine module before replacing the live world. Built-in presets cannot be overwritten or deleted.
- **Performance Monitor expansion.** The monitor is now a dimmed in-page overlay with six charts (script callbacks, engine physics, frame total, Lua memory MB, allocation delta MB/frame, GC-reclaimed MB/s) and a summary strip (FPS, engine average/share, peak memory, GC reclaimed, GC events, uptime).

### Changed

- **Performance preset sleeping.** The Performance preset now enables sleeping by default; quiet event logging is retained.
- **Inspector navigation and scrolling.** A single click preserves the Inspector scroll position; double-clicking an object or list row locates it by centering the camera. Left, right, layer-matrix and script-editor scrollbars are draggable.
- **Engine garbage reduction.** SpatialHashMap cell lookups use allocation-free nested integer maps (no string keys in hot paths) and the dirty-collider queue reuses two tables; steady-state LuaJIT garbage on the 10,000-static / 240-dynamic workload drops from roughly 8.2 KB/step to about 2.5 KB/step (most steps near zero).

### Tests

- New `test_v121.lua` (8 tests) covers CCD for Point/Line/Grid against polygon, circle and grid walls plus zero-area pair and empty-cell controls.
- LOVE smoke 45 and selftest **2314** pass on standard, minified, packaged and fused builds. Engine suite: **5544 tests** across 18 runtime/build configurations and 33 files.

## 0.12.0

### Added

- **Grid shape.** `Shape.Type.Grid = 6` adds a centered width × height block of equal rows × cols cells with per-cell solid/empty booleans (row-major, top row first). Predefine reusable grids with `Shape.predefineGrid(name, rows, cols, cells)` plus `getPredefinedGridDimensions` / `getPredefinedGridCells`; use them via `World.setColliderShapeGrid` / `setColliderShapePredefinedGrid` (and trigger equivalents), inspect with `getColliderGrid` / `getTriggerGrid`. Mass and inertia sum solid cell areas about the collider origin; solid cells collide/trigger against every other shape; zero-area pairs still never collide. Shape serialization now includes `grids` and Grid works through OO wrappers, the script facade and snapshot v3. Grid CCD sweeps are skipped.
- **Sleep events and quiet stays.** `Event.bodyAwake(worldID, bodyID)` and `Event.bodySleep(worldID, bodyID)` fire on Dynamic transitions (queued and dispatched at the end of the substep, before collider/trigger events). By default `collider` / `trigger` stay callbacks are skipped while no Dynamic body in the pair is awake; begin/end and pair tracking are unchanged. `World.get/setSleepingStayEvents` opts a world back into the old always-stay behavior.
- **Read-only body inspection APIs.** `getBodySleepTime`, `getBodyLinearDrag`, `getBodyAngularDrag`, `getBodyColliderIDs`, `getBodyTriggerIDs`, `getBodyJointIDs` plus OO and script-facade equivalents.
- **Restricted island wake propagation.** Moving/rotating/scaling a sleeping Dynamic body, applying forces or impulses to it, moving a Static/Kinematic body or editing geometry now wakes only the affected connected contact/joint islands (including old/new overlaps); far sleepers stay asleep. Already-awake Dynamic edits skip the full island scan.

### Fixed

- **Line vs polygon corner jitter.** `collisionLineWithPolygon` now performs a strict supporting-line separation test, computes per-contact depths relative to the selected polygon face, filters boundary-only points and prefers the previous normal on ties (hysteresis). The 45-degree line hitting a box corner no longer ejects sideways or jitters.
- Playground stay events no longer rescan sleeping pairs by default, and the sleep_watch sample script demonstrates manual sleep/wake callback management.

### Playground

- HUD: removed the redundant speed multiplier, Awake counts only Dynamic bodies, and the mouse world position is shown (or `Mouse --` outside the viewport).
- New **Performance Monitor** overlay (top/left Monitor button): four line charts with current/avg/max for script callbacks, engine physics, total frame time and Lua memory KB (`collectgarbage("count")`, no forced GC), with pause and clear.
- Inspector: editable Tool Strength fields (Push X/Y, Torque, drag/torque spring and damping) used by hold forces and Push/Torque drags; collider, trigger and joint inspectors show a read-only BODY INFO summary below (belonging body, type, combined material summary, mass, angular mass, linear/angular drag, collider/trigger/joint IDs, force, torque, sleep time, awake state).
- Kinematic Move/Rotate dragging now writes velocity/angular velocity (cleared on release) so Kinematic bodies push Dynamic bodies; Static bodies remain teleport-only, with explanatory notes in the Inspector.
- Grid shape rendering/editing/picking/scaling, a **Grid** preset with solid/empty cells, and Grid fields in the Inspector.
- Debug tab: stay-events-while-sleeping toggle with explanation plus a Monitor shortcut; left panel has Script editor and Monitor buttons.

### Tests

- New `test_v120.lua` (8 tests) for Grid validation/predefs/transforms/mass, solid/empty/concave behavior, trigger events, serialization, OO wrappers and the 45-degree line corner fix; new `test_sleep_v120.lua` (7 tests) for bodyAwake/bodySleep, stay skipping/opt-in, new getters and restricted wake propagation (pose/velocity/force/joint/static/kinematic). Updated line-clipping and wake expectations.
- Engine suite: **5400 tests** across 18 runtime/build configurations and 32 files. LOVE smoke 45 and selftest **2195** pass on standard, minified and packaged builds.

## 0.11.4

### Changed

- **Large-world performance.** Removed per-step scans over every body and collider. Dynamic and Kinematic bodies, shaped Static colliders, boundary-hit bodies, dirty colliders and active broadphase colliders are now maintained in incremental index lists; only awake dynamics and moving kinematics are integrated/queried/calculated, static colliders are broadcast from a cached list, trigger sync runs only for dirty colliders, material validation is invalidated by a Material registry revision instead of scanning colliders every substep, and pending forces are cleared only from Dynamic bodies. Behaviour and public APIs are unchanged.
- On a 10,000-static / 240-dynamic synthetic preset (LuaJIT 2.1, 8 velocity / 4 position iterations, fixed 1/60), old v0.11.3 averaged **45.9 ms/step** awake and **21.2 ms/step** with all dynamics manually asleep; v0.11.4 averages **12.1 ms/step** awake and **0.13 ms/step** asleep, with zero-dynamics worlds at **0.02 ms/step**. Build time drops from ~2.4 s to ~0.2 s.

### Tests

- New test_world_optimization.lua (5 tests): large static field with sleeping dynamics stays quiescent and in contact; dirty collider/trigger sync; dynamic/kinematic body list removal and re-add; material revision cache invalidation; deserialize rebuilds all tracking lists.
- Engine suite: 5130 tests across 18 runtime/build configurations and 30 files. LOVE smoke 45 checks and selftest 2057 checks pass for standard, minified and packaged builds.

## 0.11.3

### Added

- **Point and Line shapes.** `Shape.Type` now includes `Point = 4` (point mass, payload `0`) and `Line = 5` (zero-thickness segment from two collider-local endpoints). New World APIs: `setColliderShapePoint`, `setColliderShapeLine`, `getColliderPoint`, `getColliderLineEndpoints`, plus `setTriggerShapePoint`, `setTriggerShapeLine`, `getTriggerPoint`, `getTriggerLineEndpoints`. ColliderObject/TriggerObject wrappers and the playground script facade expose matching helpers.
- **Strict point/line collision rules.** Point and Line collide with circles and convex polygons/rectangles using strict overlap and clipped manifolds; Point–Point, Point–Line and Line–Line never collide or trigger. Point mass equals density (inertia = mass × offset²); Line mass equals density × length (inertia includes L²/12 and center offset²). Serialization supports both shapes in snapshot v3; CCD sweeps are skipped for Point/Line colliders while regular narrowphase still applies.
- **Physics Playground Point/Line editing.** Shape sections expose Point and Line buttons; Line endpoints have four editable local fields; Inspector, viewport picking, rendering, scale tool and trigger shapes support Point/Line.
- **Performance preset and large-scene UI.** New Performance preset with 10,000 static bodies (100×100 grid) and 240 dynamic bodies (circles + boxes), deterministic layout, 60 Hz fixed step, 8 velocity iterations and event-log quiet mode. The renderer culls offscreen colliders, triggers, debug AABBs, material labels and body markers; the left object list is virtualized to visible rows; automatic list/stat refresh is throttled; HUD exposes render counts.
- **Geometry-edit wake propagation.** Changing a collider's shape (including Rect → Hexagon on a resting stack), local position/rotation, or owner body now wakes sleeping Dynamic bodies in the old and new AABB plus their contact/joint islands, preventing upper boxes from remaining asleep in mid-air. Far unrelated sleepers stay asleep; trigger edits remain non-waking.
- **Folder opening fixed.** `platform.lua` loads `shell32` with `ffi.load` before calling `ShellExecuteW` (with a reliable explorer fallback) and resolves the required symbols without opening anything. Open save folder / Open scripts folder create missing directories recursively, use the working opener, and report localized errors.

### Fixed

- Rect → Hexagon collider edit on a sleeping stack now wakes the affected boxes.
- Open save/scripts folder no longer fails with `cannot resolve symbol 'ShellExecuteW'`.
- Left object list renders only visible rows for large worlds; viewport draw calls are culled to the visible world bounds.

### Tests

- Engine suite: 5040 tests across 18 runtime/build configurations (29 files), including `test_point_line.lua` and `test_wake_v113.lua`.
- LOVE smoke 45 checks and selftest 2057 checks pass for standard and minified builds and for the packaged `.love` / fused standalone executable.
- Static checks: code rules, globals audit (zero global writes, whitelisted reads), StyLua, README examples and rockspec lint.

## 0.11.2

### Added

- **Joint editor in the Physics Playground.** Joints now appear in the left object list (filter chip, search, custom names), can be picked directly in the viewport, and open a dedicated inspector with connection anchors, distance limits, revolute/prismatic limit and motor controls, `collideConnected`, and Delete. Joint names and settings persist in save slots and when duplicating worlds.
- **Application icon embedded in the standalone executable.** The packaged `TinyLuaPhysics2D-Playground.exe` now carries the project icon (seven sizes, 16–256 px) as Windows PE icon resources.

### Changed

- The generated standalone folder `dist/TinyLuaPhysics2D-Playground-win64/` is now ignored by git; the versioned release ZIP stays tracked. READMEs recommend downloading/extracting the ZIP or regenerating the folder with `python .tools/dev/tools/package_playground.py`.
- Quickstart bundled with the package documents the default save directory `%APPDATA%\TinyLuaPhysicsPlayground` (bundled fonts/locales/themes/sample scripts are read-only defaults; your files live in the active save directory).

### Fixed

- **Open save/scripts folder actions.** Both buttons now create missing directories recursively (Unicode-safe `CreateDirectoryW` on Windows) and open them with `ShellExecuteW`, instead of relying on a console `explorer` command that could pop up a failing prompt. Script open no longer leaves a `.keep` file behind.

### Tests

- LOVE smoke 45 checks and selftest 1946 checks pass for standard and minified builds and for the packaged `.love`; the fused standalone executable passes smoke/selftest with the embedded icon. Engine suite: 4788 tests across 18 runtime/build configurations (27 files).

## 0.11.1

### Added

- **Physics Playground tools and physics interaction.** Move, Rotate, Push, Torque and Scale tools (`M` / `E` / `P` / `H` / `X`). Push and Torque apply spring/damper forces/torques while dragging; Scale resizes every collider of the dragged body with mass/inertia recomputation. Inspector force fields (Force X/Y, Torque) and hold-to-apply directional/spin buttons; keyboard arrows and `[` / `]` apply force/torque while simulating.
- **Layer manager and collision matrix.** World → Layers & collision matrix lets you add custom named layers, toggle symmetric collisions, apply masks to matching objects and reset the matrix; persisted in `layers.json` and `.layerMatrix` sidecars.
- **Object list filters and trigger picking.** All/Bodies/Colliders/Triggers chips in the left panel; colliders and triggers selectable in the viewport without debug overlays.
- **Sandboxed script system and editor.** Scripts live under `<save dir>/scripts/` with bundled samples (`kinematic_patrol`, `event_logger`, `custom_draw`). Editor supports create/edit/save/mount/reload/unload/delete, line numbers, selection, undo/redo, clipboard, auto-indent, Tab, navigation and Ctrl+S. Callbacks: `update(dt)` before each world tick, `render()` after tick inside the viewport, `colliderBegin`, `collider`, `colliderEnd`, `triggerBegin`, `trigger`, `triggerEnd`. Scripts receive a read-only `world` facade (including kinematic setters), `draw`, `log`/`print`; TLP2D, os, io, debug, require, load, love are hidden, libraries are private copies, and an instruction budget prevents runaway loops. Save slots store mounted scripts in a `.scripts` sidecar.
- **Standalone Windows release package.** `dist/TinyLuaPhysics2D-Playground-win64/TinyLuaPhysics2D-Playground.exe` bundles LOVE 11.5 and both engine builds; `dist/TinyLuaPhysics2D-Playground-win64-v0.11.1.zip` is the release ZIP. READMEs now recommend the packaged app first. Built by `python .tools/dev/tools/package_playground.py`.

### Changed

- Default playground font switched to Noto Sans SC SemiBold; preset gravity is now −9.81 (engine default remains 0,0).
- Top bar responsive segmentation supports five tools; right-panel tabs size to full labels.

### Fixed

- **Save tab could not save on a fresh machine** when `%APPDATA%\LOVE` did not exist. Nested directories are now created with Win32 Unicode `CreateDirectoryW` (or `mkdir -p`), write probes use unique names and always clean up, and friendly error messages replace raw probe path errors.
- **LuaJIT instruction budget hang** in the script sandbox: script chunks and callbacks now have JIT compilation disabled (`jit.off(chunk, true)`) so count hooks stop infinite loops.
- Script editor layer-matrix header overlap, UTF-8-safe text fitting, and localized script/editor footer hints.

### Tests

- Engine suite: 4788 tests across 18 runtime/build configurations (27 files); LOVE smoke 45 checks and selftest 1839 checks for both standard and minified builds; standalone fused executable verified with smoke/selftest.

## 0.11.0

### Added

- **Forces, torques and impulses on bodies.** `World.applyForce`, `applyTorque`, `applyForceAtPoint`, `applyImpulse`, `applyAngularImpulse`, `applyImpulseAtPoint`, `clearBodyForces`, `clearForces`, `getBodyForce` and `getBodyTorque`, mirrored by `BodyObject` methods (`applyForce`, `applyTorque`, `applyForceAtPoint`, `applyImpulse`, `applyAngularImpulse`, `applyImpulseAtPoint`, `clearForces`, `getForce`, `getTorque`) and `WorldObject:clearForces`. Forces and torques are Box2D-style accumulators applied each physics substep after gravity and cleared after the next top-level `World.tick`/`World.step` that advances at least one step; impulses apply immediately. Nonzero forces/impulses wake Dynamic bodies and pending force/torque blocks sleep. Pending values are transient and are not serialized.
- **Joints and constraints.** New `TLP2D.Joint.Type` with `Distance` (rod or min/max rope), `Revolute` (hinge with angle limits and motor), `Weld` (locks relative position and angle) and `Prismatic` (slider with translation limits and motor). Supports two bodies or a fixed world anchor (`nil`/`0` body ID), world-space creation anchors stored locally, `collideConnected` (default false suppresses collider contacts between the connected pair while triggers still work), wake/island propagation, active motors blocking sleep, and cascade removal when a body is destroyed or `clearBodies` is called. Public API: `World.createJoint`, `destroyJoint`, `hasJoint`, `getJointType`, `iterateJointIDs`, `getJointBodies`, `getJointAnchor1/2`, `getCollideConnected`/`setCollideConnected`, distance/revolute/prismatic limit and motor accessors, plus `JointObject`, `WorldObject:createJoint/hasJoint/getJointCount/iterateJoints` and `clearBodies` cascade behavior. Joint IDs stay monotonic.
- **Serialization v3.** World snapshots now include `latestJointID` and a validated `joints` section. `Serializer.WorldFlags` adds `Joints = 16` and `All = 31` (now the default). Version-2 snapshots without joints are still accepted; restoring without the `Joints` flag preserves and validates existing live joints against restored bodies. Forces/torques are not serialized.
- **Physics Playground integration.** Added a Joints preset (distance pendulum, revolute motor wheel, prismatic slider, welded pair on floor), joint rendering with a Debug toggle, joint count in the HUD/Debug/Save flags, Inspector force buttons (Push right, Push up, Spin) for selected Dynamic bodies, save-slot/duplicate support for joints and localized strings (English and Simplified Chinese). The LOVE selftest now covers 1695 checks.

### Changed

- Engine test suite expanded to 4788 tests across 27 test files (18 runtime/build configurations), including new forces, joints, OO v0.11 and serialization coverage. Version bumped to 0.11.0; rockspec renamed to `tinyluaphysics2d-0.11.0-1.rockspec`.
## 0.10.4

### Fixed

- **Bouncy surfaces now bounce off low-restitution materials.** Combined contact restitution previously took the smaller of the two material values, so Bouncy (0.95) hitting Stone (0.1) behaved as 0.1. It now takes the **larger** value, so the Bounce preset's Bouncy ball rebounds strongly off the Stone floor and walls (verified by engine physics tests, the OO bounce regression and the playground Bounce selftest).
- **Playground Save tab could not write when the LOVE save directory was unwritable.** Saves now go through a configurable save root (`Savedir`) with direct Lua file I/O, absolute-path validation, writability checks and an atomic-write fallback, so writable locations outside the default LOVE path work. The Save tab can redirect, browse for, apply and reset the directory, shows the writable state and storage warnings, and supports deleting one slot or all save slots (two-click confirmation; only `playground_slot_<n>.<ext>` files are removed). The active root is stored in `playground_settings.json`; startup precedence is `--save-dir=<path>` > persisted config > LOVE default; invalid or corrupt config falls back safely.
- **Font/UI scale overflow and panel state.** The top bar is responsive (full, compact, title-only and icon-only layouts), panel scroll positions reset when the interface metrics change, and the minimum 1100x680 window remains usable with the new larger type.

### Added

- **Larger default typography.** Logical font sizes raised to small 13, normal 16, subtitle 18, title 20, heading 22 and mono 13, paired with proportionally larger controls and rebuilt layout metrics.
- **Font discovery and theme typography.** Bundled fonts moved to `love-playground/fonts/` and are scanned at startup (`.ttf`/`.otf`; Noto Sans SC stays bundled). Themes now include optional `typography {font, fontScale, uiScale}` with validation (fontScale 0.75–2.0, uiScale 0.75–1.5), live preview in the **Theme** tab font list and fields, copy/reset support, and export to `theme/<id>.json`.
- **Global interface scale.** An independent global UI scale (0.75–1.5) in the Theme tab scales the whole interface on top of DPI and theme scale; it persists in `playground_settings.json` and can be reset.
- **Playground verification.** Selftest expanded from 1371 to **1627 checks** per build, covering JSON/theme round-trips, theme typography validation and export, font scanning/fallback, live font/font-scale/UI-scale application, compact toolbar hit targets, configurable save directories (redirect, CLI override, corrupt-config fallback, writable failure handling), slot delete and delete-all with file-type safety, custom-root theme overrides, and Bounce rebound. Smoke remains 45 checks.

### Changed

- LuaRocks rockspec renamed to `tinyluaphysics2d-0.10.4-1.rockspec` (source tag `v0.10.4`); engine API is unchanged apart from restitution combination now using the maximum.
- Coding style, playground READMEs (EN/ZH) and `love-playground/DESIGN.md` document fonts, typography/scaling, save-directory management and the new selftest count.

## 0.10.3

### Fixed

- **Hybrid table masks no longer crash collision filtering.** With only integer layers registered (the playground default), enabling a table mask such as `{[0]=mask}` made `layerMaskOverlap` call the integer fast path and fail with `bad argument #2 to 'band' (number expected, got table)`. The dispatcher now uses the hybrid path whenever either mask is not a number. Engine regression `test_layer_hybrid_table.lua` (table masks before hybrid mode, trigger masks and round-trips) brings the engine suite to **4356 tests / 24 files / 18 runtime configurations**.
- **Playground keyboard shortcuts and timer feedback.** `S`, `R` and `Delete` now respond reliably: paused frames keep the last physics time/step count instead of overwriting them with zeros (so `S`/Step visibly increments Steps), `Delete` edits the active field when one is focused and deletes the selection otherwise, and preset loads, selection changes and focus loss commit or clear the active field. Physics timing uses `love.timer.getTime()` with three decimal places of milliseconds.
- **Playground icon/label overlap and UTF-8 truncation.** Vector icon stroke widths are now scaled correctly, arrow heads are geometrically consistent, button labels align after the icon, and `UI:fitText` / `UI:wrapText` are UTF-8 safe (no decoder crash with Chinese text and proper CJK wrapping).
- **Save-slot names JSON.** Numeric object-name keys are converted to strings before encoding the `.names` sidecar, so multi-slot saves work.

### Added

- **Brand refresh.** New generated icon (`docs/Icon.png`, `love-playground/assets/icon.png`) and README banner (`docs/Banner.png`, embedded at the top of both READMEs); the original artwork is kept as `docs/Icon-legacy.png`. The window title is now **TinyLuaPhysics2D - Playground** with the new icon.
- **Theme system.** Pure-Lua JSON codec (`json.lua`), `theme/light.json` and `theme/dark.json` (40 interface + 29 viewport colours), startup loading of bundled and save-directory themes, live in-place theme application, and a fifth right-panel **Theme** tab to browse themes, edit every colour, rename/change the ID, reset and export `theme/<id>.json` into the LOVE save directory. Light stays the default; dark is fully rendered.
- **Localization.** Startup-loaded locale catalogs `locale/en.json` and `locale/zh_cn.json` (284 keys, bundled only, not user-editable), English default, top-bar language toggle, translated panels/HUD/empty states/log levels, and a bundled OFL-licensed Noto Sans SC font so Chinese renders with real glyphs.
- **Playground workflow features.** Open save folder button (injectable opener for tests), body/collider/trigger renaming (48-character limit) with case-insensitive search/filter, `.names` sidecar saved with slots, multi-world sessions (new, duplicate, switch, close, run all, pause all, simultaneous stepping, event/log routing per world, warning when more than two sessions are open or running, engine build switch blocked while multiple worlds are open), debug **Materials** overlay that draws every collider's material name, and a vector icon set used across the toolbar, tabs, panels and empty states.
- **Playground verification.** Selftest expanded from 763 to **1371 checks** per build (standard and minified), covering JSON, icons, fonts, themes and export, save-directory opener, renaming/search, saved names, sessions, localization and UTF-8 text fitting; smoke remains 45 checks.

### Changed

- LuaRocks rockspec renamed to `tinyluaphysics2d-0.10.3-1.rockspec` (source tag `v0.10.3`); engine public API is unchanged apart from the layer-mask fix.
- Coding style, playground READMEs (EN/ZH) and `love-playground/DESIGN.md` document themes, JSON rules, locales, icons, sessions and naming.

## 0.10.2

### Fixed

- **Physics Playground active-field crash.** Double-clicking or clicking an already active input field no longer raises `ui.lua: attempt to index field 'activeField' (a nil value)`. `UI:addHit` now preserves field metadata (`isField`) and `UI:fieldRow` captures the previous text defensively before committing, so `App:mousepressed` no longer commits the field that is being activated. A regression is covered by the LOVE selftest and by a real-mouse check.
- **Blurry high-DPI rendering on Windows.** LOVE 11.5 ignored `highdpi/usedpiscale` here, so the 1440x900 window was bitmap-upscaled 2x on a 200% display. `conf.lua` / `dpi.lua` now opt into DPI awareness and scale the window, layout, fonts, viewport camera math and hit rectangles by the system scale, keeping text and vector shapes sharp from 100% to 400%.
- **Truncated right-panel tabs and clipped small-window controls.** Tabs use compact padding so `Inspector` fits, panels scroll with clip-aware hit testing, and the HUD/help strip fit their text at the 1100x680 minimum size.

### Changed

- **Physics Playground rebuilt with the refactoring-ui design system.** Light neutral canvas with generated cool-neutral, primary, danger, success, warning and violet ramps; semantic and viewport colour tokens with verified WCAG contrast (body/muted text >= 4.5:1); unified type scale (12/14/16/18/20 logical px); spacing, control-size, radius, border and shadow tokens; single primary Run/Pause action with secondary/subtle/ghost/danger/segment variants; focus-ring fields; switches with knob-position cues; tab/list active bars; empty states; shape-coded body markers; selection halo and corner handles; status-pill HUD; text-prefixed event log levels; and a crisp light viewport. Full reference: [`love-playground/DESIGN.md`](../love-playground/DESIGN.md).
- **Playground selftest expanded to 763 checks per build** (both standard and minified): adds active-field double-click/keep-focus regression and DPI-aware auto-scrolling for clipped list/inspector hits. Coding style guide adds the playground UI/design-system rules; playground READMEs (EN/ZH) document the design system, DPI scaling and field commit keys.
- LuaRocks rockspec renamed to `tinyluaphysics2d-0.10.2-1.rockspec` (source tag `v0.10.2`); engine physics API and engine test totals are unchanged.

## 0.10.1

### Changed

- **Flatter internal modules and helper reuse.** Nested `physicsInternal.*` helper tables (`serializer`, `bodyCore`, `ccd`, `event`, etc.) were flattened into single-level private functions, `worldState` was renamed to `worldInternal` to make its privacy explicit, and duplicate thin wrappers were removed in favor of the existing `shapeCloneVertices` / `cloneShapeData` / `utils` helpers. No public API changed from this cleanup.
- **Explicit OO methods.** The runtime method-binding generators (`bindWorldMethods`, `bindObjectMethods`, `bindMappedMethods`) were removed; every `WorldObject`, `BodyObject`, `ColliderObject` and `TriggerObject` method is now an explicit function with LuaDoc annotations. `WorldObject:createCollider` / `createTrigger` were removed in favor of `WorldObject:newCollider` / `newTrigger` (BodyObject keeps `createCollider` / `createTrigger`).
- **Standard distribution formatting.** `dist/TinyLuaPhysics2D.lua` is now formatted by StyLua (config in `stylua.toml`; the minified build is generated from the formatted standard file).
- **Physics Playground moved to `love-playground/`.** The tracked LOVE 11.5 playground no longer bundles engine copies: `love-playground/engine.lua` loads `../dist/TinyLuaPhysics2D.lua` or `../dist/TinyLuaPhysics2DMinified.lua` relative to the project (with an optional `engine/<name>.lua` fallback), and both English and Chinese READMEs explain launching and playing.
- Coding style guide updated with the 0.10.1 rules (flat internals, explicit OO methods, helper reuse, StyLua build, code-rule checks); API/reference docs and READMEs updated.

### Fixed

- Event trigger layer filtering no longer captures the fast integer mask-overlap function before hybrid string layers are registered; a regression test covers toggling between integer and hybrid masks.

## 0.10.0

### Added

- **Continuous collision detection (CCD).** Per-body `World.getBodyCCD` / `World.setBodyCCD` (default `false`, effective for Dynamic and Kinematic bodies, applies to every attached shaped collider). Motion sweeps use swept-AABB pruning, exact conservative advancement with circle/SAT distance functions, rotational arc sub-sweeps (0.5 rad per sub-sweep, capped at 128 per phase) and layer-mask filtering. Dynamic-involved pairs stop with a small skin overlap for the discrete solver; kinematic-vs-static pairs stop at a positive gap. The non-CCD path only pays a single flag check and allocates no sweep state.
- **CCD coverage and benchmarks.** `test_ccd.lua` covers high-speed circles and polygons against thin static walls, rotating kinematic rods, kinematic movers, multi-collider bodies, layer masks, dynamic–dynamic and moving-target impacts, bouncy CCD contacts, and CCD stacks remaining stable/sleeping. The benchmark suite adds a CCD sweep row plus Events and Layer-mask rows, generated across eight runtimes into [BENCHMARKS.md](BENCHMARKS.md).

### Changed

- Version 0.10.0; complete API reference rewritten for the collider/trigger architecture, event callbacks, layer masks, partial world snapshots, registry merges and CCD; README and changelog updated.
- LuaRocks rockspec renamed to `tinyluaphysics2d-0.10.0-1.rockspec` (source tag `v0.10.0`).

## 0.9.0

### Added

- **Partial world snapshots with flags.** `TLP2D.Serializer.WorldFlags = { World = 1, Bodies = 2, Colliders = 4, Triggers = 8 }`; `World.serialize(worldID, flags?)` encodes only selected sections and `World.deserialize(worldID, buffer, flags?)` restores selected sections atomically. Omitted `flags` uses all sections (serialize) or the snapshot's flags (deserialize); requesting sections not present in the snapshot raises. Omitted World settings and omitted entity sections are preserved from the target world; kept colliders/triggers are revalidated against restored bodies. Snapshot version 2 includes `flags`, latest IDs, world settings, CCD, sleep state and layer masks.
- **Registry serialization and merges.** `Material.serialize`/`Material.deserialize`, `Shape.serialize`/`Shape.deserialize` and `Layer.serialize`/`Layer.deserialize` produce versioned literal snapshots and merge them with conflict/property validation. Existing entries must match exactly (or agree on ID/name); new entries keep their snapshot IDs/properties; failures are atomic. Material defaults are adopted only when the current state has no default. Registries are not embedded in world snapshots and must be loaded/merged before restoring a world.
- **Interactive Physics Playground (development tool, not shipped in `dist/`).** A LÖVE 11.5 editor with standard/minified engine switching, body/collider/trigger inspectors, live simulation, layer masks, events counters, registry/save/load, debug overlays and scripted smoke/selftest runs. Verified on both builds: smoke 45 checks, selftest 723 checks.
- **Serialization and registry test suites** (`test_serialize_v07.lua`, `test_registry_v07.lua`) covering all 16 flag combinations, tampering/atomicity, partial counters/entities, sleep/hybrid-mask round trips, registry conflicts and default rules.

### Changed

- Restored Dynamic bodies keep their snapshot awake/sleepTime state; Static/Kinematic bodies restore awake. Restored worlds clear cached contacts and event pair state, and re-point collider caches to the restored world.

## 0.8.0

### Added

- **Collision and trigger events.** `TLP2D.Event` provides six global callbacks with no-op defaults: `colliderBegin`, `collider`, `colliderEnd`, `triggerBegin`, `trigger`, `triggerEnd`. Collider events pass `(worldID, bodyID1, colliderID1, bodyID2, colliderID2)` in canonical `colliderID1 < colliderID2` order; trigger events pass `(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)`. Detection is persistent (begin once, stay per substep, end once), layer-aware, includes sleeping bodies, ignores trigger–trigger and same-body pairs, and dispatches after each physics substep.
- **Safe callback dispatch.** Queued events are validated against live entities and recorded body bindings before calling; callbacks may destroy entities/worlds, clear bodies or deserialize. `World.clearBodies` and `World.deserialize` reset event pair state silently; errors raised by callbacks propagate to the caller of `step`/`tick`.
- **Trigger test suite and OO integration** (`test_event.lua`): canonical ordering, trigger geometry/layer filtering, sleeping-body detection, substep cadence, callback mutation safety, reset/deserialize behavior and wrapper dispatch.

## 0.7.0

This release redesigns entities around separate bodies, colliders and triggers and removes the legacy body-shape/material API.

### Added

- **Colliders and triggers as first-class entities.** Bodies store only pose/motion/CCD and own lists of colliders/triggers. Colliders carry local offset/rotation, shape, material, layer mask and a serializable flag; triggers mirror them without material or physics response. IDs are monotonic and independent per entity kind. Body factories now take only `worldID`; bodies start at `(0, 0)` with no shape. Add/remove/bind APIs: `createCollider`, `containsCollider`, `destroyCollider`, `setColliderBody`, local position/rotation, shape setters, material, layer/mask, serialization flags, and symmetric trigger APIs. Destroying a body cascades to its colliders/triggers; same-body colliders/triggers never pair.
- **Per-collider mass, inertia, drag and combined material properties.** Dynamic mass sums collider density × area; inertia is computed about the body origin from every collider; bodies with no shaped collider have zero mass. `getBodyAABB` returns the union of attached shaped colliders. Static/kinematic bodies remain infinite mass; drag is applied per Dynamic body from combined collider materials.
- **Named layers and hybrid masks.** `TLP2D.Layer` provides `register`, `getCount`, `getNames`, `contains`, `getMask`, `reset`, `serialize` and `deserialize`. Layers 1–32 map to integer bits; layers 33+ use hybrid name tables. Integer-only masks use a fast integer overlap test; hybrid masks switch the whole filter to a slower but complete path. Mask setting validates/clones atomically; `getColliderLayer`/`getTriggerLayer` dynamically match masks back to registered layers. Bit operations support `bit32` (Luau), `bit` (LuaJIT/Lua 5.2) and pure-Lua fallback.
- **Body CCD flag plumbing and serialization** (`getBodyCCD`/`setBodyCCD`, snapshots, OO) ahead of the 0.10.0 solver sweep.
- **New test suites** for collider lifecycle/mass, trigger behavior, layers, OO wrappers and v2 serialization; legacy regression suites are adapted through a development-only shim.

### Changed

- `TLP2D.Collider.DefaultMaterial` replaces `TLP2D.Body.DefaultMaterial`; new shaped colliders copy the current default material. `Material.reset(true)` clears built-ins and leaves material ID 0; shaped Dynamic colliders without a registered material raise on mass queries, stepping/ticking and serialization.
- Serializer now only exposes `type` and `WorldFlags`; indirect world encoding is done by `World.serialize`/`deserialize`. World snapshot version 2 stores bodies, colliders, triggers, settings, CCD and sleep state by material name.
- World and OO wrappers expose per-entity counts/iterators and `World.setBodySerializable` / collider / trigger toggles; OO wrappers manage their owned bodies/colliders/triggers and prune dead child wrappers.

### Removed

- Legacy `TLP2D.Body` shape/material/default-shape APIs and `TLP2D.Body.DefaultMaterial`; legacy `World.setBodyShape*`, `getBodyShape*`, `setBodyMaterial`, `getBodyMaterial`, `getBodyData`, `getBodyRadius`, `getBodyVertices`, `getBodyShapeRadiusOrVertices`, `World.getIterations`/`setIterations` and the old `getSolverIterations`/`setSolverIterations` aliases (use `getVelocityIterations`/`setVelocityIterations` and the collider APIs).

### Fixed

- Serializer environment checks compare literal environment names (`"LuaJIT"`, `"LuaJIT-WOS"`) so `LJBuffer` is selected correctly.
- Object wrappers for colliders/triggers report deleted entities safely and validate cross-world body arguments before creating entities.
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
