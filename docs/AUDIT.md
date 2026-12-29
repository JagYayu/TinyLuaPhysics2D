# TinyLuaPhysics2D 1.0.0 Engineering Audit

> **Historical record.** The CI setup, tools and limitations below describe 1.0.0. See the [verification guide](CODING_STYLE.md#7-testing-and-verification) for the current workflow.

This document summarizes the full-repository audit performed before the 1.0.0
release, the fixes applied, and the remaining accepted limitations. It is a
companion to [CHANGELOG.md](CHANGELOG.md) and [CODING_STYLE.md](CODING_STYLE.md).

## Scope and method

- Read the engine parts (`src/part01.lua` … `src/part06.lua` and the
  `part04b/05a/05b/05c/05d` parts), the LOVE 11.5 Physics Playground, tests,
  tools, packaging scripts, documentation and licensing.
- Ran static checks (Lua syntax via Lupa `lua54`, code rules, bytecode global
  audit, StyLua, LuaLS, rockspec lint), the complete engine suite on all 18
  runtime/build configurations, the LOVE smoke/selftest suites on standard,
  minified, packaged and fused runs, and allocation/memory probes for ray casts
  and the solver hot paths.
- Classified findings into correctness, memory/performance, engineering
  structure and documentation. All P0/P1 items were fixed for 1.0.0; P2 items
  are listed below as accepted limitations or future work.

## Repository and tooling findings

- **Source was hidden under `.tools/dev/`.** Engine sources, tests, tools and
  benchmark inputs are now tracked in `src/`, `tests/`, `tools/` and
  `benchmarks/`; `.tools/` remains only a local (ignored) cache for Lupa,
  StyLua, LOVE and LuaLS. Requirements are explicit in `requirements-dev.txt`
  and `package.json`; CI is defined in `.github/workflows/ci.yml`.
- **Tooling paths were hard-coded to the developer machine.** Build, checks,
  README examples, benchmark docs and tests resolve paths relative to the
  repository root and can use either local `.tools` runtimes or standard
  installed tools.
- **Minifier discovery.** `tools/minify_lua.js` now prefers `luamin` in the
  repository's `node_modules`, then `LUA_MINIFY_EXT_DIR`, then the VS Code
  extension, so a plain `npm install` is enough in CI.
- **LICENSE** (WTFPL) is present and referenced consistently; third-party LOVE
  runtime licenses are copied into the standalone package by
  `tools/package_playground.py`.
- **Documentation split.** Playground release highlights live in
  `love-playground/CHANGELOG*.md`; script APIs, callbacks, sandbox rules and
  examples are documented in `love-playground/SCRIPTING*.md`. READMEs link to
  both instead of duplicating changelog text.

## Engine findings fixed in 1.0.0

- **Ray casting over hybrid broadphase.** Ray queries previously used only the
  tree (or a fallback scan); they now query both `DynAABBTree` and
  `SpatialHashMap`, deduplicate collider IDs, safely skip oversized hash spans
  (including `math.huge` distances), and use a reusable per-world workspace.
  `testRay`, `castRayClosest` and `castRay` allocate no per-call tables after
  warm-up across all runtimes in the suite. Added `World.castRayHits` (with OO
  and script facade) returning full hit records sorted nearest-first.
- **Joint warm-start aliasing.** Limit and distance impulses could be applied
  after a limit/motor was disabled or re-enabled even though `limitMode` or
  `distanceMode` was zero. Preparation now resets those impulses and warm start
  checks the modes. Grid-grid contact feature matching now includes the cell
  tuple so per-cell feature numbers cannot collide.
- **Atomic registry restore.** `Shape.deserialize` validates every polygon and
  Grid record before committing, so an invalid snapshot cannot partially mutate
  predefined shapes/grids.
- **CCD scratch lifecycle.** Per-step CCD scratch is cleared at the start of a
  CCD step and on world destroy/restore.
- **Static CCD.** `World.setBodyCCD` now rejects Static bodies explicitly
  instead of silently ignoring the request; `getBodyCCD` is always false for
  Static.
- **OO consistency.** `WorldObject:deserialize` returns the effective flags,
  invalidates only wrappers for restored sections, and prunes dead bodies while
  iterating. Joint OO getters match functional behaviour (Distance limits are
  always enabled, Weld has no limits/motor, `isMotorEnabled` rejects
  non-motor joints).
- **Allocation discipline.** SpatialHashMap uses nested integer cell buckets;
  step queues reuse tables; ray hit scratch arrays are not cleared to nil every
  query (which caused array regrowth on LuaJIT).

## Physics Playground findings fixed in 1.0.0

- **Script sandbox hardening.** Scripts and userdata source run with safe
  `pcall`/`xpcall` wrappers that cannot swallow the instruction-budget error;
  the instruction hook is saved/restored; `getmetatable`/`setmetatable` are
  no longer exposed. The sandbox is a robustness/anti-accident boundary, not a
  security boundary; keep untrusted code out of the desktop app.
- **Storage hardening.** Atomic writes with backup/rollback, checked write/close,
  FFI-based Windows directory creation/listing (no shell `mkdir`) and
  single-quote-escaped POSIX commands. The Windows explorer fallback refuses
  shell metacharacters.
- **Script editor.** UTF-8-safe editing/cursor/backspace/delete, dirty guards on
  close/switch, compile-before-swap reload that keeps the old runtime on error,
  and localized editor labels/hints.
- **Atomic scene operations.** Slot writes stage files and roll back on failure;
  slot loads pre-validate sidecars and restore a snapshot on error; duplicated
  sessions and cloned bodies roll back on failure.
- **Profiles and presets.** `profile.json` is stored under the active save root
  and profiles reconcile live multi-world sessions on reload; custom presets
  ignore legacy debug overlays, validate settings, and apply via snapshot
  rollback.
- **Rendering and input.** Trigger overlap sets and visible collider bounds are
  computed once per frame; control changes (pause, tool, selection, focus loss,
  delete) stop held forces; search/filter returns the object list to the top;
  remaining dynamic log messages are localized in English and Chinese.

## Audit additions for the 1.0.0 release

- **CI** (`.github/workflows/ci.yml`): installs Python + Lupa and Node + luamin,
  builds from tracked sources, checks generated artifacts are current, runs the
  engine suite and README examples.
- **Developer requirements**: `requirements-dev.txt` and `package.json`.
- **Audit report**: this document (English and Chinese).
- **API documentation**: `castRayHits`, `World.deserialize` effective flags,
  Static CCD rejection, atomic `Shape.deserialize`, and OO joint accessor
  semantics.

## Accepted limitations and suggested future work (post-1.0.0)

- **No network/replication layer or deterministic floating-point guarantee**
  across architectures; determinism is only as portable as IEEE-754 arithmetic
  and the Lua runtime.
- **No breakable joints, soft bodies, concave polygon decomposition, gear/pulley
  joints, per-shape materials or friction against the world boundary.**
- **Grid shapes** are axis-aligned in collider-local space and limited to 65,536
  cells; each solid cell participates as a convex block (no automatic merging of
  adjacent solid cells). CCD sweeps are skipped for zero-area shapes and Grids
  (regular narrowphase/CCD for other shapes still applies).
- **Script sandbox** is not a security sandbox; it limits APIs and memory
  accidents, not adversarial Lua bytecode. Users should treat scripts and
  userdata source as trusted content.
- **No native/FFI accelerator.** The project intentionally remains pure Lua;
  performance work should stay in the Lua domain (caching, broadphase,
  allocation reduction).
- **LuaRocks distribution** ships the engine module; the Playground is a LOVE
  application distributed through the GitHub release ZIP.
