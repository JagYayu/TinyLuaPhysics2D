# TinyLuaPhysics2D Coding Style and Performance Rules

This document records the conventions already used by the project and the rules
for future changes. Read it before editing anything under `src/`.
The files under `dist/` are build artifacts: edit the numbered source parts and
rebuild with `python tools/build.py`.

## 1. Source layout and build

- Source lives in `src/part01.lua`, `part02.lua`, `part03.lua`, `part04.lua`, `part04b.lua`, `part05a.lua`, `part05b.lua`, `part05c.lua`, `part05d.lua`, `part06.lua`;
  `tools/build.py` concatenates the parts in order into
  `dist/TinyLuaPhysics2D.lua` (UTF-8, LF, no BOM), generates
  `dist/TinyLuaPhysics2DMinified.lua` with the Lua Minify VS Code extension's
  bundled `luamin` engine (via `tools/minify_lua.js`, fed from
  standard input so no intermediate copy is left in `dist/`). The same
  `dist/TinyLuaPhysics2D.lua` is the only standard artifact and remains a
  drop-in WOS mod script.
- Building requires Node.js and `luamin`: install it with `npm install` (the
  minifier prefers repository `node_modules/luamin`), or set `LUA_MINIFY_EXT_DIR`
  to a VS Code Lua Minify extension directory. Tests requiring Lupa and Luau use
  either `pip install -r requirements-dev.txt` + `npm install` or the local
  ignored `.tools/py` and `.tools/luau-web` fallbacks. The minified build must stay behaviorally identical to the standard
  build and is exercised by the same test suite and bytecode audit.
- Building also requires StyLua 2.x. `build.py` looks for `STYLUA`, then
  `.tools/stylua/stylua.exe` (or `stylua`), formats the freshly concatenated
  `dist/TinyLuaPhysics2D.lua` with `stylua.toml` (run twice so `stylua --check`
  converges), and minifies that formatted text. Only the built standard file is
  formatted; never hand-edit `dist/` and never reformat the source parts as a
  side effect of a change. `stylua.toml` pins Lua 5.1 syntax, trailing commas
  compatible with all runtimes, tabs and LF line endings.
- The LOVE 11.5 example lives in the tracked `love-playground/` folder. It keeps
  no engine copy: `love-playground/engine.lua` loads `../dist/` relative to
  `love.filesystem.getSource()` (with an optional `engine/<build>.lua` fallback
  for standalone copies). Update `love-playground/README*.md` when controls,
  panels or launch commands change.
- Keep the deliverable a single pure-Lua file with no external dependencies.
- Tabs indent blocks. No UTF-8 BOM in source files. Use Unix or Windows line
  endings consistently with the part being edited; do not add mixed endings.
- Use `--#region Name` / `--#endregion` to delimit modules and large sections.
- Keep module order: header/initialization, Vector, Utils, DynAABBTree,
  SpatialHashMap, Collision, Material, Shape, Layer, Body/Collider/Trigger core,
  Serializer, World (including Event and CCD internals), OO. Each module is
  delimited by `--#region` / `--#endregion` markers.
- Public API documentation comments use `---` LuaDoc blocks with LuaLS
  annotations above the public function, field or table (see section 3a).
  Every public function/field must have a clear description, parameter types,
  return types and units/conventions where relevant. Inline comments use `--`
  and explain *why*, not *what*.
- Do not hand-edit anything in `dist/`; regenerate it from the source parts.
- `docs/CODING_STYLE.md` is the public copy of this file; keep the two in sync.

## 2. Lua compatibility

* Support Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0/2.1, LuaJIT-WOS and Luau.
- Lua 5.1 and LuaJIT allow at most 200 local variables in a function. The main
  chunk is already close to that limit: do not add top-level `local` declarations
  casually. Put new private functions inside the existing `do ... end` module
  blocks, inside the function that uses them, or as a single-level field of
  `physicsInternal` / `worldInternal` when another module needs them.
- Localize standard-library lookups at the top of the file (`math_abs`,
  `string_format`, ...) and use them in hot paths.
- Lua 5.1 has no `//`, `goto`, bitwise operators, or table `__gc`. Avoid them.
- LuaJIT-only optimizations must fall back cleanly on the other runtimes.
* Luau has no `load`/`loadstring`, `require`, `collectgarbage` or `bit` (`bit32`
  is the available bit library). Do not rely on `table` `__gc` finalizers under
  Luau: `luau-web` accepts a `__gc` metatable field but does not run it, so
  tests must guard `collectgarbage` and wrappers must still expose explicit
  `delete()`/`destroy()` methods as the deterministic cleanup path. Syntax must
  stay in the Lua 5.1-compatible subset shared by all supported runtimes; do
  not introduce Luau-only syntax or library calls.

### Luau test harness
- `tests/run_tests.py` includes the `luau` runtime by default. It invokes
  `tests/run_luau.mjs` (Node.js + the ignored `.tools/luau-web` package) with a
  single combined chunk containing the engine, framework and one test file.
  Never load the engine separately and pass its table back through the JS
  bridge: bridge-created table proxies are read-only for Luau writes and hide
  real mutation behavior. The engine chunk is wrapped in a vararg function
  because top-level environment detection reads `...`.

### WOS / NecroDancer mod sandbox rules

- WOS mod scripts run with default permissions: only `assert`, `error`,
  `ipairs`, `next`, `pairs`, `pcall`, `select`, `setmetatable`, `tonumber`,
  `tostring`, `type`, `unpack`, `xpcall`, the libraries `string`, `utf8`, `math`,
  `table`, `bit`, plus `require`, `print`, `script`, `log`, `_G` are readable.
  Privileged globals (`newproxy`, `getmetatable`, `rawget`, `rawset`, `load`,
  `collectgarbage`, ...) and libraries (`string.buffer`, `os`, `debug`, `jit`, ...)
  throw when read. Never alias or even probe them at top level; use `_G.foo`
  inside `pcall` when a probe is unavoidable.
- **Never assign to an undeclared global.** WOS raises on unknown global writes,
  which aborts `World.tick`/`step` mid-solver (the game's `try.catch` then hides
  the error and only integration keeps running). Every temporary must be `local`.
  This applies to solver branches that are easy to miss (e.g. friction tangent
  impulses). `python tools/check_globals.py` enforces zero `GSET`
  instructions and only WOS-whitelisted `GGET` names in both built bytecode
  variants; `python tests/run_tests.py`
  runs the full suite inside a strict WOS-like sandbox (`wos-luajit21`).
- WOS `require` is limited to `system.*`. `system.utils.Proxy` uses `newproxy`
  sentinels whose `__gc` receives the sentinel userdata, not the object table.
  The OO layer must ignore the argument and close over the wrapper in the
  finalizer closure (and must not index the sentinel). Lua 5.1/LuaJIT fallback
  code acquires `newproxy`/`getmetatable` through pcall-safe `_G` lookups.
- Environment detection must stay pcall-safe: an explicit recognized env string
  wins, then a `_G.script` table with string `fullName` plus `log` detects
  `LuaJIT-WOS`, then `_G.jit`, then `_G._VERSION`, then `Lua 5.1`.

## 3. Naming

- Public tables and functions: `TLP2D.Module`, `TLP2D.Module.publicFunction`.
  Public function names are lowerCamelCase (`getBodyAABB`, `setBodyVelocity`).
- Public enums/constants: PascalCase table with PascalCase keys
  (`TLP2D.Body.Type.Static`, `TLP2D.SpatialHashMap.DefaultGridSize`).
- Public fields read from objects use `self._field` only in the OO wrappers.
- Private local helpers use a module-prefixed lowerCamelCase name:
  `bodyUpdateMass`, `syncColliderBroadphase`, `collisionPolygonArea2`, or the
  `TLP2D_<Module>_<name>` form for low-level helpers such as
  `TLP2D_DynAABBTree_allocateNode`.
- **Never export a private function as a member of a public module.** In
  particular, do not write `function TLP2D.DynAABBTree:_allocateNode()` or
  `TLP2D.World._helper`; write a local function or an entry in the module's
  private Internal table (`physicsInternal`, `worldInternal`, or a module-local
  local) instead. This keeps the public surface small and avoids a hash lookup on
  every private call. `tests/test_core.lua` asserts that no public module has
  members starting with `_` or `TLP2D_`.
- **Flat private internals only.** `physicsInternal` is a flat table of
  single-level fields (for example `physicsInternal.cloneShapeData`,
  `physicsInternal.eventStep`, `physicsInternal.serializerEncodeWorld`,
  `physicsInternal.layerMaskOverlap`). Do not add namespace objects such as
  `physicsInternal.serializer.encodeWorld`, `physicsInternal.bodyCore`,
  `physicsInternal.ccd` or `physicsInternal.event`; module state belongs in a
  `do ... end` block and only genuinely cross-module helpers are published as
  one flat field each. `worldInternal` (renamed from the old `worldState`) holds
  the World module's private state and helpers in the same flat style.
- **Explicit OO methods only.** Every method of `WorldObject`, `BodyObject`,
  `ColliderObject` and `TriggerObject` is written out explicitly as
  `function TLP2D.X:name(args) ... end` with a LuaDoc comment and named
  parameters forwarding to the functional API. Never generate methods at
  runtime with loops or binder helpers (the old `bindWorldMethods`,
  `bindObjectMethods`, `bindMappedMethods` were removed): explicit definitions
  are faster to call, visible to LuaLS/autocomplete and searchable in source.
- **World-level OO factory names.** `WorldObject` exposes only explicit
  `newCollider(bodyObject?)` and `newTrigger(bodyObject?)`; there are no
  `WorldObject:createCollider`/`createTrigger` methods or aliases. `BodyObject`
  keeps explicit `createCollider()`/`createTrigger()` (attached in one call). The
  functional API still uses `World.createCollider`/`World.createTrigger`.
- **Reuse helpers instead of cloning them.** Search the existing helpers before
  adding one: use `TLP2D_Utils_emptyFunction` instead of a local `noop`; use
  `shapeCloneVertices` for vertex copies and `physicsInternal.cloneShapeData`
  for shape payload copies (the old `worldInternal.copyVertices` and
  `worldInternal.copyShapeData` wrappers were removed); keep one `hasFlag`
  implementation and one stable `maskOverlap` dispatcher (so hybrid string masks
  keep working after `Layer.register`). Remove thin one-call wrappers and dead
  helpers. If two similar helpers differ in hot-path semantics, document why.
- **No legacy API shims.** v0.7 removed the old body-shape/material API and
  old iteration aliases. Do not re-add deprecated wrappers, compatibility-only
  parameters or unused aliases. Update callers, tests and docs instead.
- Booleans start with `is`, `has`, `need` or `can` (`needUpdateTransform`,
  `hasCollisionShape`, `islandAwake`). Counters end in `Count` or `ID`.
- Body data is stored in flat arrays with `BODY_DATA_*` indices; contact points
  and caches use named fields where clarity matters and flat numeric loops where
  the path is hot.

## 3a. LuaLS annotations and public documentation

- The project targets VS Code sumneko.lua (LuaLS 3.19.4). The built
  `dist/TinyLuaPhysics2D.lua` must report **zero**
  diagnostics at `--checklevel=Hint` (warnings, hints and syntax errors alike).
  Keep generated diagnostics clean instead of adding broad disables.
- Public type aliases and classes live in the `Public type definitions`
  region near the top of `src/part01.lua`. Use the canonical names
  everywhere: `TLP2D.WorldID`, `TLP2D.BodyID`, `TLP2D.ColliderID`, `TLP2D.TriggerID`,
  `TLP2D.MaterialID`, `TLP2D.MaterialName`, `TLP2D.MaterialData`,
  `TLP2D.MaterialRef`, `TLP2D.LayerID`, `TLP2D.LayerMask`, `TLP2D.Vertex`,
  `TLP2D.ShapeType`, `TLP2D.ShapeData`, `TLP2D.AABB`,
  `TLP2D.ContactSnapshot`/`TLP2D.ContactPoint`, `TLP2D.PointContact`,
  `TLP2D.PolygonContact`, `TLP2D.BodyType`, `TLP2D.FrictionCombineMode`,
  `TLP2D.SerializerModule`, `TLP2D.World`, `TLP2D.WorldObject`,
  `TLP2D.BodyObject`, `TLP2D.ColliderObject`, `TLP2D.TriggerObject`.
- Polygons and points are plain two-element arrays: annotate them as
  `TLP2D.Vertex[]`, never as a `TLP2D.Vector[]` class (the module table
  `TLP2D.Vector` is not a point class). Rectangles store `{width, height}`.
- Use `---@class` with `---@field` for public data structures and classes;
  use `---@enum` for enum tables; use `---@alias` for scalar/union aliases.
  A type-only `---@class`/`---@alias` block must not be left directly above an
  unrelated `local` statement, or LuaLS attaches the type to that local.
  Keep them grouped in the type-definitions region.
- Document each parameter with `---@param name type Description.` and each
  return value with a **separate** `---@return type name Description.` line.
  For functions returning the `ipairs` triple (e.g. `iterateBodyIDs`,
  `iterateColliderIDs`, `iterateTriggerIDs`, `iterateBodies`, `Material.iterate`),
  write the iterator function type,
  the table and the index as three separate return tags, e.g.
  `---@return fun(tbl: T[], index: integer): T`,
  `---@return T[]`, `---@return integer`.
- Optional parameters use `type?`; nil-returning getters use `type?` on the
  return tag; multi-return functions must document every return value.
- Untyped helper functions can make inferred locals unstable in LuaLS. When
  LuaLS reports `cast-local-type` inside a numeric algorithm, annotate the
  helper's parameters/returns (preferred) or initialize provisional locals
  with floating-point literals (`0.0`); use `---@cast` only for values already
  validated by runtime code. Diagnostics may only be suppressed with a narrowly
  scoped `---@diagnostic disable-next-line: <rule>` when the host environment
  makes the access unavoidable (for example pcall-guarded `_G` compatibility
  probes or `_G.newproxy`).
- Keep signatures and parameter names stable. Do not keep compatibility-only
  parameters, legacy aliases or deprecated shims: remove obsolete API surface
  and update every caller, test and document instead. If a parameter is removed,
  also remove its annotation, description and any `unused-local` helper.
- Delete dead private helpers/aliases instead of leaving unused-local or
  unused-function hints in the build.
- All public modules and OO classes must be fully documented: module purpose,
  every public function (params, returns, validation/errors and semantics),
  every public field/enum value, and every OO method. This includes aliases;
  for table-function aliases use plain comments describing the signature
  instead of `@param` tags (the tags would attach to an assignment).

## 4. Validation and errors

- Use the existing helpers: `isNumber`, `isInteger`, `assertFiniteNumber`,
  `assertInteger`.
- Argument errors follow the existing exact wording pattern:
  `bad argument #N 'name': finite number expected`, `number expected got TYPE`,
  or a domain-specific message. Include the argument number and name.
- Validate before mutating state. Multi-field setters must leave the previous
  value untouched when validation fails (e.g. `setBoundary`, `setGridSize`,
  `World.deserialize`).
- Check for missing world/body/material with the existing error messages so
  callers and tests can rely on them.

## 5. Performance-first rules

Performance is a feature. Prefer spending memory on caches and precomputation
over recomputing values in hot loops.

- **No allocations in per-step hot paths.** Reuse contact records, manifold
  scratch tables, point tables, arrays and iterators. Do not create closures,
  strings, or tables inside `tick`/`step` loops where a reusable field will do.
- **Use numeric keys for caches.** Contact/pair caches, broadphase marks and
  feature IDs must use numbers, not `tostring(a) .. ':' .. tostring(b)`.
- **Localize lookups.** At the top of a hot function assign `local x = table.x`
  for repeated field lookups; locals are cheaper than hash lookups in Lua 5.1/5.2.
- **Use internal locals, not public members.** Private functions/constants are
  upvalues or single-level fields of `physicsInternal`/`worldInternal`, never
  exported API.
- **Prefer arrays and numeric `for` loops** over `pairs` in hot paths. Use `ipairs`
  only when iteration order/iterator semantics are needed.
- **Persist and cache.** Cache transformed vertices/AABBs, mass/inertia, combined
  friction/restitution, valid contact manifolds, feature IDs and accumulated
  impulses across steps. Invalidate explicitly with dirty flags when user input
  changes geometry/material.
- **Avoid redundant work.** Do not recompute narrowphase for unchanged/sleeping
  pairs. Do not update a spatial-hash element when its AABB did not change. Do not
  rerun collision detection for solver iterations.
- **Space for time.** Dense tables, preallocated slot arrays, memoized geometry
  and per-body/per-contact caches are preferred over repeated arithmetic or
  allocation when the cache is bounded by world objects/contacts.
- **Keep it pure Lua.** No FFI, no external modules, no optional native libraries
  in the deliverable.
- **Keep hot code readable.** Optimize only after profiling or when the hot path is
  obvious; write a short comment for non-obvious caching/invalidation.
- **Determinism.** Avoid iteration over hash tables in physics results where order
  matters; use numeric body/contact order and stable feature matching.

## 6. Physics/algorithm conventions

- **Entity model.** Bodies carry pose/motion/CCD and own collider/trigger lists;
  colliders carry local transform, shape, material, layer mask and serializable
  flag; triggers mirror colliders without material or physical response. Bodies
  have no shape/material and factories take only `worldID`. Collider/trigger
  IDs are independent monotonic sequences; body destruction cascades. Same-body
  colliders/triggers and trigger-trigger pairs never collide/event.
- Canonical contact pair order: `colliderID1 < colliderID2`; the manifold normal
  points from collider 1 to collider 2. Contacts also cache owning body IDs;
  sleeping islands union Dynamic bodies through active Dynamic–Dynamic contacts.
  Always keep this convention when adding a shape pair.
- Static and kinematic bodies have zero inverse mass/inertia; kinematic bodies
  move by prescribed velocity, are never deflected by collisions and are not
  affected by drag or gravity. Only Dynamic bodies receive gravity, boundary
  constraints, collisions and sleeping.
- Contact solver: sequential impulses with accumulated normal/tangent impulses;
  clamp normal impulse `>= 0`, clamp friction to static/dynamic limits; warm start
  from persisted feature IDs; apply restitution once via a velocity bias computed
  before iterations. Apply restitution bias only to a new or re-activated contact
  (`lastSolvedStep ~= stepIndex - 1`); new/deactivated contacts use the `-1`
  sentinel. A contact that stays touching across steps is resting and must not
  receive restitution, otherwise gravity injects bounce energy every step at high
  gravity or large world scales.
- Polygon-polygon manifolds are generated by reference/incident face clipping with
  feature IDs; do not go back to computing contacts by tangent extremes every
  frame. Use previous manifold metadata for axis/face hysteresis.
- Position correction uses slop and a fraction of penetration; never directly
  teleport bodies in narrowphase.
- World physics steps: increment `stepIndex` -> gravity/drag/integrate -> CCD
  sweep (only when a body has CCD) -> boundary -> sync broadphase -> broadphase
  -> narrowphase/persistent contacts -> prune -> islands/wake -> prepare/warm
  start -> velocity iterations (with boundary projection) -> position iterations
  -> sleep update -> `Event.step` dispatch. Keep `velocityIterations` separate
  from `subSteps`; events fire once per physics substep.
- CCD is per-body (`getBodyCCD`/`setBodyCCD`, default false for Dynamic and
  Kinematic movers, applies to all attached shaped colliders). Do not allocate
  sweep state when no CCD body exists. Sweep phases use conservative advancement
  with signed/SAT distance, swept-AABB pair pruning, layer filtering and
  rotational arc sub-sweeps (MAX_ARC_STEP 0.5 rad, cap 128). Dynamic-involved
  TOI pairs stop at a small skin overlap for the discrete solver; pairs without
  a Dynamic body stop at a positive gap.
- Collision callbacks live on `TLP2D.Event` (six global fields, no-op defaults).
  Detection builds queued snapshot pairs per substep: collider pairs in
  canonical collider order; trigger pairs with trigger body/ID first. Detection
  is persistent (begin once, stay per substep, end once), layer-mask aware and
  includes sleeping bodies. Dispatch validates entity liveness/bindings before
  invoking each callback, skips stale entries, and aborts remaining entries when
  the world's event state is reset or the world is destroyed. Never wrap
  callbacks in pcall; their errors propagate.
- The world boundary is clamped to the body AABB in `worldInternal.resolveBoundary`
  and also projected as a frictionless translational constraint at the end of each
  velocity iteration. Keep those flags on the body cache (`boundaryMinX`, etc.)
  and do not add tangential boundary impulses; use a static body when friction is
  required. Resting stacks on the boundary rely on this to receive support and
  sleep.
- Sleeping is island-based. Sleeping bodies are skipped by integration/solver but
  remain in the spatial hash so moving bodies can find and wake them.
- Broadphase is selectable per world via `setBroadphase(worldID, 'hybrid' | 'hash'
  | 'tree')`; `hybrid` (the default) places static-body colliders in the spatial
  hash and dynamic/kinematic-body colliders in the dynamic AABB tree. Use
  `worldInternal.syncColliderBroadphase(worldData, colliderID)` /
  `worldInternal.syncAllBroadphase(worldData)` when placement changes. Spatial-hash defaults live only in
  `TLP2D.SpatialHashMap.DefaultGridSize` / `DefaultMaximumCells` and may be
  overridden per instance, per `World.create(options)` or via world setters.
- Materials are optional on colliders at creation, but an attached shaped
  Dynamic collider with no material (or an unknown material ID) makes
  mass/step/serialize fail with an explicit error. `Material.reset(true)` clears
  the registry and built-ins; `TLP2D.Collider.DefaultMaterial` is the single
  active default-material field and is kept in sync by `Material.setDefaultMaterial`
  and `Material.reset`.
- Layers: register names in `TLP2D.Layer`; first 32 IDs map to integer bits,
  later layers use hybrid masks `{[0]=bits, "Name", Name=true}`. Keep the
  integer-only filter fast path free of table allocations; switch to the hybrid
  path only once any string mask is used. Layer masks are validated/cloned before
  assignment; collider mask setters clear contacts for that collider.
- Serialization: world snapshots are version-3 tables with `flags`,
  `latestBodyID/ColliderID/TriggerID/JointID`, world settings, bodies, colliders,
  triggers and joints (materials by name, layer masks, CCD, awake/sleepTime,
  serializable flags, joint body references/options/stored local anchors).
  Version-2 snapshots without joints are still accepted; adding `Joints = 16`
  raised `All` to 31 and made it the default. Pending forces and torques are
  transient and are never serialized. `World.serialize(worldID, flags?)` / `World.deserialize(worldID, buffer,
  flags?)` use `Serializer.WorldFlags` bits; an omitted section preserves target
  entities/settings, a selected section replaces them, and kept entities are
  revalidated against restored bodies. Decode and validate the whole envelope
  before mutating, then swap atomically. `Material`/`Shape`/`Layer` snapshots are
  separate merges with conflict detection and no partial mutation.
- Forces and joints: force/torque accumulators live on the body cache, are
  validated before the body lookup, wake/blocks sleep while nonzero only for
  Dynamic bodies, apply each physics substep after gravity and before drag /
  integration, and are cleared only after a top-level `World.tick`/`World.step`
  that advanced at least one step. Impulses are immediate. Joints store
  world-space creation anchors as body-local anchor pairs, live in
  `worldData.jointsData/jointIDs` with monotonic IDs, join island/wake graph,
  warm-start sequential impulses in velocity/position iterations, and suppress
  collider contacts between connected bodies when `collideConnected` is false.
  Destroying a body or clearing bodies cascades to joints. Keep all joint
  options validated fully before mutating.
- `TLP2D.Serializer` only exposes `type` and `WorldFlags`; backend codecs live in
  the flat `physicsInternal.serializerEncodeWorld`/`serializerDecodeWorld`
  functions. Default text serialization never executes code and only handles
  finite numbers/strings/booleans/tables.

## 7. Testing and verification

- Build, check code rules and check globals:
  `python tools/build.py && python tools/check_code_rules.py && python tools/check_globals.py`
  (the bytecode audit covers global reads/writes on both standard and minified
  builds). `stylua --check dist/TinyLuaPhysics2D.lua` must pass after building.
  `check_code_rules.py` forbids nested `physicsInternal.*.*` access, `worldState`,
  runtime OO method generators, the removed `WorldObject:create*` factories and
  the removed thin copy wrappers.
- Run all tests on both engine builds and all runtimes, including the strict WOS
  sandbox pass (`wos-luajit21`) and the Luau pass (`luau`, needs Node.js and the
  ignored `.tools/luau-web` package): `python tests/run_tests.py`
  (requires the Lupa files under `.tools/py`). For focused work use
  `--engine standard --runtime lua54 --test test_physics` or
  `--runtime wos-luajit21`; `--engine standard|minified|both` is accepted.
- Run the LuaLS check on the standard built artifact after changing source:
  copy `dist/TinyLuaPhysics2D.lua` into a scratch
  directory and run the LuaLS 3.19.4 server with
  `--check=<directory> --checklevel=Hint --check_format=pretty --logpath=.tools/luals-log`.
  The check must report no problems. Keep the scratch copy under `.tools/`
  (ignored) and record the command/result in `progress.md`.
- Add or update tests for every public API/behavior change. Tests live in
  `tests/test_*.lua` and use the local `T` framework only.
- New solver features need stability tests (sleeping, stacks, drift/jitter) and
  feature-level tests (fixed timestep accumulator, warm-start persistence, feature
  IDs, wake behavior). Resting-contact tests must exercise high gravity (where the
  per-step gravity velocity increment exceeds the restitution threshold) with
  sleeping both enabled and disabled; fresh-impact tests alone do not catch
  restitution energy injection into persistent contacts.
- Run `python tools/benchmark.py` before delivery and record results in
  `benchmarks/RESULTS.md` (`--output benchmarks/RESULTS.md`
  for all runtimes, or `--runtime lua54` for a quick pass), then regenerate the
  public bilingual benchmark docs with `python tools/make_benchmark_docs.py`.
  Benchmarks must not silently
  regress from the previous release. Compare drift/sleep-step metadata as well as
  timing; timing is only comparable within one runtime on one machine.
- Keep the plan (`.planning/task_plan.md`), findings
  (`.planning/findings.md`) and session log
  (`.planning/progress.md`) current.
- Interactive playground tests (from the repository root):
  `.tools/love/lovec.exe love-playground --smoke --engine=standard|minified` and
  `--selftest --engine=standard|minified` (set `APPDATA` to a writable workspace
  directory under the sandbox). The playground reads `dist/` directly, so no
 copy/sync step is needed after building. Keep smoke at 45 checks and selftest
  at 2745 checks. When adding public World/Body/Collider/Trigger/Joint APIs, expose
  OO wrappers and playground controls if applicable.
- New API changes require updating `tests/` suites (`test_collider.lua`,
  `test_trigger.lua`, `test_layer.lua`, `test_event.lua`, `test_serialize_v07.lua`,
  `test_registry_v07.lua`, `test_ccd.lua` or new focused files), the API docs
  (`docs/API*.md`), README and CHANGELOG (EN + ZH), and the version in
  `src/part01.lua` + `tests/test_core.lua` + rockspec when releasing.

## 7a. Physics Playground UI and design system

- **Design tokens are the only source of visuals.** Colours, font sizes, spacing,
  control sizes, radii, borders, focus widths and shadows live in
  `love-playground/ui.lua` (`UI.theme`, `UI.tokens`, `UI.fonts`). Panels and
  `render.lua` reference semantic roles (`theme.textMuted`, `viewport.dynamic`,
  `space.md`, `size.controlSm`, `radius.md`, `UI.px(n)`); do not add raw hex
  colours, ad-hoc pixel offsets or new one-off palettes outside `ui.lua`.
  `love-playground/DESIGN.md` documents the palette, type scale and component
  states; update it whenever tokens or component conventions change.
- **Logical pixels and DPI.** Author every metric in logical pixels and convert
  through `UI.px(value)` (round to physical pixels). `dpi.lua` / `conf.lua` opt
  into Windows DPI awareness and scale the window; `UI.scale` is the physical
  pixels per logical pixel. Floor coordinates in draw calls (`ui:rect`,
  `ui:print` already do this). `camera.zoom` stays in logical pixels per world
  unit; `Render.worldToScreen` / `screenToWorld` multiply by `UI.scale`, and
  direct world-size math in `render.lua` (radii, grid, markers) must do the same.
- **Components, not one-off widgets.** Build interactions with `UI:button`
  (variants `primary`, `secondary`, `ghost`, `subtle`, `danger`, `segment`,
  `tab`, `list`), `UI:toggle`, `UI:field`, `UI:fieldRow`, `UI:emptyState` and
  `UI:badge`. Keep hit names stable (`opts.name` or the label), pass `isField`
  through `UI:addHit`, and never remove a widget's `addHit` registration.
- **State cannot rely on colour alone.** Active tabs/segments/lists carry an
  underline/bar or fill, switches move the knob, body types use different
  marker shapes, log levels print `ERR/WARN/OK/INFO/LOG`, selection adds a halo
  and corner handles, and the HUD prints `Running`/`Paused` as text. When adding
  state, provide a text, shape or position cue in addition to colour.
- **Accessibility budget.** Body text and muted labels must stay at 4.5:1
  contrast or better against their surface (3:1 for large text and focus
  indicators). `UI.theme` was checked with the refactoring-ui contrast script;
  if you introduce a colour pairing, compute its contrast and record it in
  `findings.md`. Disabled controls still need legible labels.
- **Clipped panels scroll and hit-test consistently.** List/inspector panels
  register hits with their clip rect; when layout grows, verify
  `selftest.lua`'s `clickHit` auto-scroll still brings every target into view
  and keep the selection/details text inside the panel at 1100x680.
- **Verify UI changes with LOVE, not just code review.** Run
  `--smoke` and `--selftest` on standard and minified builds, then start the
  real window (`.tools/love/lovec.exe love-playground --engine=standard`),
  check 1440x900 and 1100x680 layouts and exercise double-click/field editing,
  buttons, tabs, toggles and viewport drag with real input when desktop
  automation is available. Do not leave `crash.log`, `selftest.log` or
  `smoke.log` in `love-playground/` after testing.
- **Themes are data; roles are the API.** Theme JSON files live in
  `love-playground/theme/` (version 1, id, name, all 40 `colors` and 29
  `viewport` keys as `#rrggbb`, plus optional `typography {font, fontScale,
  uiScale}`). `UI.applyTheme` must mutate `UI.theme`, `UI.theme.viewport` and
  metric tables in place so cached module locals stay valid. Widgets read
  semantic roles only; never hardcode hex values or palette shades in panels.
  Theme exports go to `<active save root>/theme/<id>.json` through validated
  serialization; sanitize ids and keep light as the default.
- **Fonts and layered scale.** Fonts are discovered only through
  `love-playground/fonts.lua` from `love-playground/fonts/` (`.ttf`/`.otf`;
  Noto Sans SC remains bundled with its OFL license); never reference
  `assets/fonts/` directly. Base logical font sizes are 13/16/18/20/22/13.
  Effective `UI.scale` = display DPI × theme `uiScale` × global `uiScale`
  (global 0.75–1.5 persisted in `playground_settings.json`); theme fontScale is
  0.75–2.0. Update metrics through `UI.rebuildMetrics()`/`Layout.setScale()`, not
  by recreating theme/token tables. The top bar must remain fully hit-testable
  at 1100x680 and at maximum scale; verify with a real window capture.
- **Configurable save root.** All save-slot and theme-export file access goes
  through `love-playground/savedir.lua` (`Savedir.read/write/exists/remove/
  listDir/getRoot`), never direct `love.filesystem.write` for user saves. Roots
  are absolute validated paths; startup priority is `--save-dir`, persisted
  `playground_settings.json`, then the LOVE save directory. Writes use the
  temp-file plus direct-overwrite fallback; reset checks writability before
  switching. Deletion only removes `playground_slot_<n>.<ext>` files and uses
  two-click confirmation. Keep external openers and folder pickers injectable
  (`saveDirOpener`, `saveDirPicker`, `dryRun`) for headless tests.
- **Localization keys are the English source strings.** All visible text goes
  through `t` / `I18n.t` and must exist in both `locale/en.json` and
  `locale/zh_cn.json` (bundled at startup; users cannot add locales). Keep hit
  names stable English identifiers even when the visible label is translated.
  Pass preformatted strings with `raw=true`, use `%s`/`%d` placeholders for
  dynamic values, and never slice UTF-8 by bytes — use `UI:fitText` /
  `UI:wrapText`; CJK glyphs rely on the bundled Noto Sans SC font and its OFL
  license.
- **Icons are vector painters.** Register new icons in `icons.lua` in a 0..1
  coordinate space rendered under `love.graphics.scale(size, size)`; pass
  `Icons.draw(name, x, y, size, color)` from widgets and keep strokes/arrow
  heads proportional to the local unit space (never clamp sub-pixel stroke
  widths to 1 in local units).
- **JSON and sidecar files.** `json.lua` rejects non-finite numbers, cycles and
  non-string object keys; convert numeric keys (for example object ids in
  `.names`) to strings before encoding. Theme and save metadata are validated
  on load; shell/opener actions must be injectable (`saveDirOpener`/`dryRun`)
  so selftests never launch external processes.
- **Multi-world sessions and names.** `App.sessions` owns the engine worlds;
  active-session fields on `App` are kept in sync by `storeActiveSession`/
  `activateSession`. Route engine event callbacks through
  `App.sessionByWorldID[worldID]` so logs/counters stay per session. Custom
  object names live in `session.names` (trimmed, max 48 UTF-8 characters), are
  saved in the `.names` sidecar, and default labels are localized. Use
  `app.SESSION_WARNING_THRESHOLD` for the >2 sessions warning and block engine
  switching while more than one world is open.

### Playground scripts, layers, joints and packaging (v0.11.2)

- Folder-opening actions go through `platform.lua` (`Platform.openDirectory`): ensure the directory exists first (recursive Win32 Unicode creation), then use `ShellExecuteW` on Windows or the platform command elsewhere. Never open a raw console command for a missing path; log localized errors.
- Joints are editor objects like bodies/colliders/triggers: keep `jointList`, `names.joint`, filter chip `joint`, `object_joint_<id>` hits, viewport picking priority before colliders, per-type inspector fields and save-slot `.names` persistence in sync. Selected joints must draw even when `debug.joints` is off.
- Standalone packages: embed the icon into the fused exe before appending the `.love` archive; the generated `dist/TinyLuaPhysics2D-Playground-win64/` folder is ignored by git, while the versioned ZIP is tracked. Verify packaged `.love` and fused exe with smoke/selftest (`cmd /c start "" /wait exe --selftest --engine=standard`).

- **Script sandbox.** Scripts live under `<save root>/scripts/`; storage goes
  through `scripts.lua` and `Savedir`. `makeEnv` copies safe standard libraries
  into a private environment and exposes only the `world`, `draw`, `log`/`print`
  facades — never raw `TLP2D`, `love`, `os`, `io`, `debug`, `require` or `load`.
  Script chunks and callbacks must have LuaJIT JIT compilation disabled
  (`jit.off(fn, true)`) so `debug.sethook` instruction budgets can interrupt
  tight loops; always clear the hook after a call. Callback errors disable the
  runtime and record `lastError`; only an explicit reload re-enables it.
- **Callbacks.** Dispatch `update(dt)` before each world tick, `render()` after
  tick inside the viewport clip with `love.graphics.push("all")`/`pop`, and
  collider/trigger begin/stay/end events with per-world routing through
  `sessionByWorldID`. Mounted lists persist in `.scripts` sidecars per slot.
- **Layers config.** `layers.lua` owns names, the symmetric collision matrix
  and `layers.json` / `.layerMatrix` persistence. Engine registries are kept in
  sync with `Layers.ensureEngine(T)`/`syncNamesFromEngine(T)`; masks are built
  through `Layers.maskFor(name)` (integer up to 32 layers, hybrid tables beyond).
  Never use Lua `and/or` for boolean JSON fields — test them explicitly.
- **Modal editing.** Layer and script modals set an explicit open flag handled at
  the top of mouse, wheel and key handlers (background clicks blocked, wheel
  scrolls the modal's own scroll field, Escape closes). Commit any active UI
  field when opening a modal. Drawing order: backdrop → modal → hits added last.
- **Standalone package.** `python tools/package_playground.py` stages
  love-playground plus `engine/standard.lua`/`engine/minified.lua` into a `.love`,
  fuses it with `.tools/love/love.exe` (+ runtime DLLs) into
  `dist/TinyLuaPhysics2D-Playground-win64/TinyLuaPhysics2D-Playground.exe`, and
  zips that folder. Never hand-edit staged package files; rebuild after code/docs
  changes. On Windows, launch fused GUI executables through `cmd /c start "" /wait`
  when a test needs to wait for exit (PowerShell `&` detaches GUI processes).

## 8. Quick checklist for a change

1. Edit the relevant `src/partNN.lua`, not any generated file.
2. Public function? Add detailed LuaDoc + LuaLS types, validation, error wording,
   OO wrapper if relevant; update the public type-definitions region when new
   types/fields are introduced.
3. Private helper? Local function or internal table entry; never a public member.
   No nested `physicsInternal` namespaces; use flat fields or `do ... end` locals.
4. Hot path? Check allocations, lookups, cache reuse and numeric keys.
5. New OO method? Write it explicitly with LuaDoc (never a runtime binder); keep
   `WorldObject:newCollider`/`newTrigger` as the only world-level factories and
   reuse existing helpers instead of adding thin wrappers.
6. Rebuild (StyLua runs inside `build.py`), run `check_code_rules.py` and
   `check_globals.py`, verify `stylua --check`, run the focused tests, then all
   tests, playground smoke/selftest and benchmarks; run the LuaLS check on the
   built file (0 diagnostics at Hint level).
7. Update README/CHANGELOG notes, `docs/CODING_STYLE.md` (sync from the dev copy),
   findings and task plan.
8. Changing playground UI? Use existing tokens/components, keep logical-pixel
   scaling and non-colour state cues, update `DESIGN.md` if the system changes,
   and re-run both builds' smoke/selftest plus a real-window check.

### Large-world incremental tracking (v0.11.4)

- Maintain per-world index lists instead of scanning every body/collider: dynamicBodyIDs, kinematicBodyIDs, shaped Static collider list (staticShapedColliderIDs + index), dirtyColliderIDs, activeColliderIDs, and boundaryBodyIDs. Keep them in sync in create/destroy/clear/restore/attach/remove/shape changes.
- Queue a collider only when its transform/AABB changes (markShapeCacheDirty(cache, worldData, colliderID) with dirtyQueued guard); sync the queue at the start of broadphase/trigger events and never allocate a new list per step.
- Cache material validation behind physicsInternal.materialsRevision and worldData.materialValidationDirty; bump the revision in Material.register/reset/deserialize and mark the world dirty on collider material/attach/shape changes.
- Regression coverage lives in tests/test_world_optimization.lua; behaviour must remain identical to full scans. Verification gates: 5544 engine tests across 18 configs and 33 files.

### Point/Line shapes, geometry wake and large-scene UI (v0.11.3)

- Shapes: `Point = 4` (payload `0`, point mass = density, inertia = mass × offset²) and `Line = 5` (`{x1,y1,x2,y2}`, mass = density × length, inertia includes L²/12 and center offset²). Zero-area pairs (Point–Point, Point–Line, Line–Line) never collide or trigger. CCD skips Point/Line colliders; regular narrowphase still runs.
- Any collider geometry mutation (shape, local position/rotation, rebind) must collect the old AABB, current contact/joint islands and the new AABB, wake the Dynamic bodies in that set, then reset contacts. Trigger mutations never wake colliders. Keep the helper logic on `worldInternal` (no new top-level locals; Lua 5.1 has a ~200-local main-chunk limit).
- Playground large scenes: never build per-frame full lists of object hit buttons. `panels.lua` `drawList` creates only visible rows and records `app.listVirtualStats`; `render.lua` culls by visible world bounds and records `app.renderStats`. Throttle automatic refresh (`App:refreshLists`/`refreshStats` at most every 0.15 s) and keep `logQuiet` event classes counting without logging.
- File opening on Windows must load `shell32` with `ffi.load` before calling `ShellExecuteW` and resolve symbols in `Platform.checkWindowsOpener()`; keep the `explorer.exe` fallback. `openDirectory` remains injectable (`opener`, `dryRun`) for tests.
- Verification gates: LOVE smoke 45 / selftest 2548 both builds and packaged `.love`/fused exe; engine suite 5544 tests across 18 configs and 33 files; globals audit GSET=0; StyLua check; README examples; rockspec lint.
- Planning: use the planning-with-files skill. Initialize with `powershell.exe -NoProfile -ExecutionPolicy Bypass -File <skill>/scripts/init-session.ps1 "<task>"` (execution policy blocks direct `&` in this environment); validate with `check-complete.ps1 -Validate -PlanFile <abs path>`; keep `.planning/` untracked/local.


### Grid shape, sleep events and restricted wake (v0.12.0)

- **Grid shape.** `Shape.Type.Grid = 6`; payload `{width, height, rows, cols, cells}` with contiguous boolean cells in row-major order (top row first), `rows * cols <= 65536` and equal cell size `width/cols` × `height/rows`. Keep predefined grids in the Shape registry and serialize them alongside polygons (`grids` is optional when reading older Shape snapshots). Solid cells are independent convex blocks: mass = density × solid area, inertia sums each solid cell's area moment about the collider origin. Grid CCD sweeps are skipped; strict zero-area rules stay unchanged.
- **Events.** Add `Event.bodyAwake` / `Event.bodySleep` for Dynamic transitions, queued and dispatched before collider/trigger events at the end of the substep. Stay callbacks (`collider`/`trigger`) default to skipping pairs with no awake Dynamic member; keep pair tracking so wake resumes stay without duplicate begin. Per-world `setSleepingStayEvents(true)` restores the old behavior. `shapeOverlap` must implement Grid via the same strict rules for triggers.
- **Wake propagation.** Before mutating a body pose/rotation/velocity, force/impulse, Static/Kinematic pose or collider geometry, collect the affected sleeping island (old/new AABB overlaps plus contact/joint BFS). An already-awake Dynamic body returns an empty wake set immediately; Static/Kinematic edits wake touching/joint-connected sleepers. Keep helper logic in `worldInternal`/do-blocks (no new top-level locals).
- **Line-polygon contacts.** `collisionLineWithPolygon` performs a strict supporting-line separation test, computes per-clipped-point depth relative to the selected face, drops boundary-only points, and prefers the prior normal on depth ties. Both manifold builders and hysteresis inputs live on `physicsInternal`; regression tests cover 45-degree corners, reversed collider order and resting/sliding.
- **Playground.** Keep HUD Awake Dynamic-only, show mouse world coordinates, and remove the redundant speed multiplier. The Performance Monitor is an overlay in `performance.lua` with ring buffers; never force GC. Tool Strength fields feed the same `forceSettings` used by hold forces and Push/Torque drags. Kinematic Move/Rotate dragging writes velocity/angular velocity and clears it on release; Static stays teleport-only. Collider/trigger/joint inspectors append a read-only BODY INFO summary. `scripts/sleep_watch.lua` is the reference sleep-event sample.
- **Verification gates.** Engine suite 5544 tests across 18 configurations and 33 files; LOVE smoke 45 / selftest 2548 for standard, minified and packaged builds; globals audit GSET=0; StyLua check; README examples; rockspec lint.
- **Planning.** Use the planning-with-files skill. Initialize with `powershell.exe -NoProfile -ExecutionPolicy Bypass -File <skill>/scripts/init-session.ps1 "<task>"` (execution policy blocks direct `&` in this environment); validate with `check-complete.ps1 -Validate -PlanFile <abs path>`; keep `.planning/` untracked/local.

### Inspector linkage, userdata and custom presets (v0.12.1)

- **Panel decomposition.** Keep the Inspector built from `divider`, `drawBodyEditor`, `drawBodySummary` and per-kind sections; linked body fields use explicit hit prefixes (`linked_`, `linked1_`, `linked2_`) while the selected body keeps its original names so existing hit contracts survive.
- **Selection.** `App:clickSelect` owns double-click detection; single click preserves scroll, double click locates. Scrollbars are `drawScrollbar` hits with drag state handled in `App:mousepressed/mousemoved/mousereleased` via `setScrollValue`. Never add ad-hoc scroll math in panels.
- **Userdata.** `Scripts.loadUserdata` requires a `return` prefix, runs in the safe env with `jit.off(chunk, true)` and an instruction budget, and requires a table result. Scripts always get deep copies through `world.get<Kind>UserData`; mutating them must not affect stored data.
- **Custom presets.** `presetstore.lua` owns validation/storage under `presets/<id>.json`. `App:applyCustomPreset` must validate the complete snapshot in a fresh engine module before touching the live scene; built-in ids/names are reserved. Saves include world flags 31, registries, layer matrix, names, userdata, scripts, camera, settings and debug.
- **Performance monitor.** `performance.lua` is an in-page dimmed overlay; metrics use ms/MB, GC memory is `collectgarbage("count")/1024`, GC is never forced. Keep `perf_backdrop/perf_close/perf_pause/perf_clear` hit names stable.
- **Engine allocation rules.** SpatialHashMap hot paths use nested integer cell tables (no string keys) with recycled buckets; per-step queues reuse two tables instead of allocating new ones. CCD supports Point, Line and Grid with zero-area pair guards.
- **Verification gates.** Engine suite 5544 tests across 18 configurations and 33 files; LOVE smoke 45 / selftest 2548 for standard, minified and packaged builds; globals audit GSET=0; StyLua check; README examples; rockspec lint.

### Left tabs, profile, 8-chart monitor and typography (v0.12.2)

- **Left panel tabs.** Worlds, Presets and Objects are separate tabs (`left_tab_worlds/presets/objects`) with independent `leftScrollTabs` offsets. Never append preset/create/list content into one long scroll column. Script editor lives in the World tab (`scripts_open`); Performance Monitor opens from Debug (`perf_open_debug`).
- **Profile config.** Keep `profile.json` separate from `playground_settings.json` and save slots; `profile.lua` owns validation via `sanitize`, and writes go through `Savedir.writeFileDirect` (atomic temp + rename). Autosave every 60 s and in `love.quit` (`App:shutdown`), silently; manual Save logs. Preserve `enabled` so disabling stops loading and writing. Profile sessions store preset ids/names/running/timeScale; restore through `App:applyProfileState`.
- **Defaults.** UI reset buttons restore `App.DEBUG_DEFAULTS`, `App.TOOL_DEFAULTS`, `App.SOLVER_DEFAULTS` constants; keep them as the single source of truth. `resetSolverDefaults` reapplies engine settings and syncs boundary inputs.
- **Performance Monitor.** `performance.lua` keeps 8 ring-buffer series (script, engine, frame, fps, memory, alloc, engineAlloc, gcRate) in ms/MB; stat modes all/min/avg/max; time-based sampling (`sampleMs > 0`) accumulates and discards intermediate frames; never force GC. Axis ranges use `~` and overlay/backdrop hit names (`perf_backdrop`, `perf_close`, `perf_pause`, `perf_clear`, `perf_stat_*`, `perf_sample_ms`) stay stable.
- **Naming.** Visible label Push is now Drag (Chinese 拖拽); keep internal tool id `push` for saved profiles. Preset Performance keeps key `Performance` but displays `Perf Test`; `saveCurrentAsPreset` rejects built-in ids and every localized label from `I18n.strings`.
- **Typography.** `Fonts.boldFor(file)` maps SemiBold/Regular to `NotoSansSC-Bold.ttf` for subtitle/title/heading fonts; use `boldHeading` for section headings (BODY INFO, linked body) and keep the divider between the selected object, linked body and summary.
- **HUD.** Row 3 only `Camera ... | Zoom ...`; row 4 mouse world coordinates (or `Mouse --`); Awake counts Dynamic bodies only.
- **Verification gates.** Engine suite 5544 tests across 18 configurations and 33 files; LOVE smoke 45 / selftest 2548 for standard, minified and packaged builds; globals audit GSET=0; StyLua check; README examples; rockspec lint.

## Pure-Lua builds (v1.0.0)

- The project is intentionally pure Lua only. Do not add FFI, DLLs, native wrappers, C/C++ sources or optional accelerator build modes. Playground engine selection is limited to `standard` and `minified`; legacy profile/preset engine `"native"` values migrate to `"standard"`.
- Keep release packaging free of native binaries; the standalone app ships only the LOVE runtime and pure-Lua engines.
- Standalone ZIP is unversioned `dist/TinyLuaPhysics2D-Playground-win64.zip` and includes every tracked Markdown file unchanged with relative paths.


### Ray casting, Grid CCD and Playground v0.14.0

- **Ray queries.** World ray APIs take `worldID` first; workspace tables live per world and reuse parallel hit arrays; do not allocate per call on the hot path. `castRay` appends unique numeric IDs nearest-first without clearing `results`; `castRayClosest` returns details in the order `true, hitDistance, fraction, hitX, hitY, normalX, normalY, kind, hitID` (or `false`). Triggers default off, colliders on, distance infinite, layer mask all; validate finite non-negative distance and non-zero direction.
- **CCD Grid corners.** Keep exact cell-to-convex distance when separated and remove only the inward normal velocity component at TOI; do not reintroduce the old persistent corner overlap behavior. New CCD regression tests live in `test_ccd_grid.lua`.
- **Playground tool defaults.** Select is first and the default tool (`App.tool = "select"`, profile default select, key `V`); toolbar order is Select, Move, Rotate, Scale, Drag, Torque. Preset loading, custom preset save/apply and reset paths must never modify debug overlay flags.
- **Joint creator and cloning.** Joint drafts validate matching `World.createJoint` options; world anchors require anchor fields. `App:cloneBody` deep-copies colliders/triggers/shapes/materials/layers/masks/names/userdata/velocity/CCD and never copies joints; select the clone after creation.
- **Raycast sample.** `love-playground/scripts/ray_sensors.lua` is auto-mounted by the Raycast preset, throttles logs and uses the script `world.castRayClosest` facade. Keep script callbacks non-blocking.
- **Verification gates.** Engine suite 5976 tests across 18 configurations and 37 files; LOVE smoke 45 / selftest 2745 for standard and minified builds plus packaged/fused runs; globals audit GSET=0, only whitelisted GGET; StyLua check; README examples; rockspec lint.


### 1.0.0 audit rules and repository layout

- **Tracked layout.** Engine sources are in `src/`, tests in `tests/`, developer tools in `tools/`, benchmark inputs/results in `benchmarks/`, docs in `docs/`. `.tools/` is ignored and must never be required for a normal build/test (it is only a local fallback cache). `requirements-dev.txt` and `package.json` pin the developer dependencies; `.github/workflows/ci.yml` runs build, artifact freshness, audits, tests and README examples.
- **Ray cast hot path.** Query both broadphases (DynAABBTree + SpatialHashMap), deduplicate collider IDs, and never clear reusable hit scratch arrays to nil. `castRayHits` is the only API allowed to allocate per-hit tables. Workspace state lives per world and is reset without allocation.
- **Solver warm start.** Always zero `limitImpulse`/`distanceImpulse` when the matching mode is zero and guard warm-start application with the mode, so re-enabling limits/motors starts clean. Grid-grid/manifold feature identity must include the cell tuple (`gridCellA`, `gridCellB`, `gridLocal`) so different cells never alias.
- **Atomic state.** `Shape.deserialize`, slot loads, duplicate sessions, cloned bodies and custom preset application validate/commit with rollback or pre-validation; never mutate the live scene/registry before every input is validated. `World.setBodyCCD` must reject Static bodies.
- **Playground sandbox/storage.** Scripts and userdata source run without `getmetatable`/`setmetatable`; budget errors must not be caught by script `pcall`/`xpcall`; save writes are atomic (temp + backup + rename), directory creation/listing avoids shell injection, and POSIX commands are single-quote escaped. UI editing must handle UTF-8 by code point; script switches require saving/reloading dirty edits; script reloads compile before replacing the active runtime.
- **Verification gates (1.0.0).** Build from tracked sources works in a fresh clone (with dev dependencies); `check_code_rules.py`, `check_globals.py` (GSET=0, whitelisted GGET only), StyLua, README examples, rockspec lint; engine suite 5976 tests / 37 files / 18 configs; LOVE smoke 45 / selftest 2745 on standard, minified, packaged `.love` and fused exe.

### 1.0.1 performance hot-path rules

- **Never compute `Layout.compute` inside per-object render loops.** `Render.worldToScreen`/`screenToWorld` reuse `app.layout.viewport` when its cached `width`/`height` match `love.graphics.getDimensions()` and fall back to a checked compute (stored on `app.layout`). Add new render helpers to use these functions instead of recomputing layout tables.
- **Reuse scratch tables in steady-state draw code.** Polygon vertex arrays (`Render.polygonScratch`), rectangle drawing, and contact debug drawing (`app.contactScratch` with `World.getContactsInto`) must not allocate fresh tables per visible object or per contact. Keep `getContacts` for detached snapshots; use `getContactsInto` only for caller-owned reusable destinations.
- **Keep engine hot paths contact-shape-aware.** Non-Grid contacts use direct feature-ID warm-start matching and skip grid-tuple fields; Grid/non-Grid transitions must clear stale `gridContact`/`gridCell*` fields. CCD scratch maps and mover storage are reused across steps and cleared only when dirty.
- **Quiet playground paths stay quiet.** Event logging checks `logQuiet` before `string.format`; script dispatch returns before timing/validity work when no scripts are mounted; body-type lookups for the awake count use the refresh-time cache, invalidated after any deserialize/restore.
- **Verification gates (1.0.1).** Engine suite 5976 tests / 37 files / 18 configs; LOVE smoke 45 / selftest 2745 for standard, minified, packaged `.love` and fused exe; performance benchmark scene (10,240 colliders + 240 awake dynamics) reports draw allocations well under 0.2 MB/frame and viewport under 0.1 MB/frame.

### 1.0.2 active-cache hot-path rules

- **Single source of truth for awake state.** Dynamic bodies enter or leave `worldData.awakeDynamicBodyIDs` only through `worldInternal.wakeBodyByID`, `sleepBodyByID`, `wakeAllDynamic` or the rebuild during `restoreWorld`/deserialize. Never assign `bodyCache.awake` directly in ordinary code paths; joint wake hooks must call `physicsInternal.wakeJointBodies` / `worldInternal.wakeJointBodies`. Keep `awakeDynamicIndex` in sync with the list.
- **Keep moving and pending lists beside the state they describe.** Kinematic velocity setters call `updateKinematicMotion`; nonzero forces/torques call `markPendingForce`; `clearBodyForces` and `clearPendingForces` remove entries. Create/destroy/clear/restore paths must prune the awake, moving, pending, active-contact, active-joint and motor-joint lists.
- **Per-step work is proportional to active state.** `physicsStep`, CCD, broadphase, island/sleep passes, solver iterations, event detection and force clearing iterate awake dynamics, moving kinematics, `activeContactRecords`, `solveContactRecords` and `activeJointRecords`. Never reintroduce scans over every dynamic body, contact or joint in the default path; `World.setSleepingStayEvents(worldID, true)` is the only opt-in full-stay mode.
- **Adjacency and event hooks live in one place.** `activateContact`/`deactivateContact` update both colliders' `contactList` (swap-remove plus stored indices) and queue explicit collider end events; `resetContacts` clears adjacency and queues ends for existing pairs. `prepareContacts` builds active/solve record lists; `jointPrepare` builds joint records from awake bodies, motor joints and joints touching moving kinematics.
- **CCD queries candidates, not the whole world.** Use the swept AABB against `SpatialHashMap` and `DynAABBTree`, deduplicate by collider ID with a reusable stamp scratch, and wake any dynamic body in the path. `clearScratch` must reset all reused maps.
- **Rebalance the dynamic tree on insertion.** `TLP2D_DynAABBTree_insertLeaf` calls `dynBalancePath`; do not remove those rotations or the periodic rebuild will run several times per step under descending/LIFO update order. Keep the descending-update regression in `tests/test_active_cache.lua`.
- **Verification gates (1.0.2).** Engine suite **6192 tests / 38 files / 18 configurations**; LOVE smoke **45** / selftest **2745** on standard, minified, packaged `.love` and fused exe; `tools/benchmark.lua` Active caches table plus `benchmarks/RESULTS.md`/`docs/BENCHMARKS*.md` regenerated; globals audit GSET=0, whitelisted GGET only; StyLua, README examples and rockspec lint pass.
