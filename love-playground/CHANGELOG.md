# TinyLuaPhysics2D Physics Playground Changelog

Release highlights for versions before v0.12.2 were moved from [README.md](README.md).

## v1.1.0 highlights

- Read poses and bounds in batches and raise the Playground LuaJIT cache limits to reduce recompilation during impacts. Compare both builds over a 180-step replay.
- Reuse static rectangles and body markers in dense scenes while preserving draw order. Redraw changed layers immediately and fall back to direct drawing if a canvas cannot be allocated.
- Enforce the 512 KiB source limit on read and mount. Limit script logs to 300 messages per session per second and show the skipped count. Reuse culling bounds when drawing axis-aligned rectangles.
- Isolate self-tests from regular saves. Validate full snapshots and recover interrupted nine-file slot updates on the next access. Preserve live objects after failed loads and keep unrelated metadata during partial restores.
- Keep dirty text on reselect. Migrate scenes when switching builds, block lossy switches, isolate custom preset loading, refresh body types and preserve per-session pause and time scale.
- Align script updates and held forces with actual physics steps. Apply the collision matrix to contacts, CCD and triggers. Keep raw shared masks available.
- Fit controls to small windows, keep UTF-8 names intact, correct translated force messages and compute elapsed time, allocation totals and FPS independently of the sample interval.
- Source and `.love` archives passed 45 smoke checks and 2,772 self-tests on both builds. Source checks covered save and interaction regressions, 29 rendering cases and matching trajectories over 180 steps.

## v1.0.3 highlights

- **JIT compiler switch:** Debug → Performance now has a **JIT compiler** toggle that turns LuaJIT compilation on/off immediately and flushes traces; the choice is saved in `profile.json` (`jitEnabled`) and restored at startup. Runtimes without LuaJIT show a notice.
- **Verification:** engine suite 6192 passed / 0 failed across 18 runtime configurations and 38 test files; LOVE smoke 45 and selftest 2771 checks on standard and minified builds, packaged .love and fused exe.

## v1.0.2 highlights

- **Engine active-cache fast path:** sleeping bodies, their contacts and their joints are now skipped by per-step physics work; the Perf Test preset no longer pays for thousands of resting bodies while a few collide. Mixed scenes avoid degenerate DynAABBTree rebuilds, and CCD queries broadphase candidates instead of scanning every collider. No Playground UI or script API changed.
- **Verification:** engine suite 6192 passed / 0 failed across 18 runtime configurations and 38 test files; LOVE smoke 45 and selftest 2745 on standard and minified builds, packaged .love and fused exe.

## v1.0.1 highlights

- **Awake-collision performance:** the frame renderer now reuses the layout viewport instead of allocating from every `worldToScreen` call, draws rectangles through a scratch fast path, and reads contact debug snapshots into a reusable table (`World.getContactsInto`). In the 10,240-collider / 240-awake-dynamics benchmark, per-frame draw allocations fell from about 5.5 MB to about 0.13 MB.
- **Quieter hot paths:** event logging skips string formatting when a session is quiet, script dispatch exits immediately without mounted scripts, and dynamic body IDs are cached for the awake counter (cache invalidated after deserializing).
- **Verification:** engine suite 5976 passed / 37 test files / 18 runtime configurations; LOVE smoke 45 and selftest 2745 on standard and minified builds.

## v1.0.0 highlights

- **Audit hardening**: UTF-8-safe script editor and field editing; dirty-editor switch/close guards; reload compiles the new script before swapping (failures keep the old runtime); slot/session/clone operations roll back on failure; corrupt sidecars are rejected before changing the live scene; time-sampled Performance Monitor uses interval averages; profile lives under the active save root and reconciles sessions; trigger overlays and culling are cached per frame; remaining dynamic log messages are localized.
- **Script sandbox**: no `getmetatable`/`setmetatable` in script or userdata-source environments; instruction-hook state is isolated and restored; pcall/xpcall cannot swallow the budget error.
- **Custom presets**: legacy debug overlay fields are ignored, settings are validated, and invalid presets cannot partially change the current scene.
- **Verification**: LOVE smoke 45 / selftest 2745 on standard and minified builds (also packaged `.love` and fused exe); engine suite 5922 tests across 18 configurations and 36 files.

## v0.14.1 highlights

- **Pure-Lua only**: removed the experimental native accelerator, DLL/wrapper and `--engine=native`; the Build button now cycles standard -> minified -> standard.
- **Legacy migration**: saved profiles and custom presets referencing the removed `native` engine load as `standard`.
- **Verification**: LOVE smoke 45 / selftest 2696 on standard and minified builds; engine suite 5778 tests across 18 configurations and 35 files.

## v0.14.0 highlights

- **Select-first toolbar**: order is Select (default) / Move / Rotate / Scale / Drag / Torque; Select only picks objects and clicking it never starts a drag. Presets and custom presets no longer change debug overlay states.
- **Raycast preset**: new preset with a pillar, tilted box, Grid platform, kinematic probe, dynamic target and trigger, auto-mounting the bundled `ray_sensors` script which casts nine rays per update, logs hits and draws rays/hit dots. The engine adds `World.testRay`, `castRayClosest`, `castRay` and `castRayToPoint`.
- **Joint creator and Clone Body**: Objects tab collapsible joint creator for Distance/Revolute/Weld/Prismatic with anchor/limit/motor/collision fields; selected body Actions adds **Clone Body** deep-copying colliders, triggers, shapes, materials, layers, masks, names, userdata, velocity and CCD without joints.
- **Engine fixes**: Grid-corner CCD no longer freezes or accumulates runaway velocity; raycast queries reuse a per-world workspace.
- **Verification**: LOVE smoke 45 / selftest 2687 (native 2689), engine suite 5832 tests across 18 configurations and 36 files.

## v0.13.0 highlights

- **Toolbar and Tool Strength**: toolbar order is Move / Rotate / Select / Scale / Drag / Torque; Select only picks objects; Tool Strength shows only Drag spring/damping or Torque spring/damping for the active tool. Reset tool defaults lives inside that section.
- **Inspector**: Force/Torque rows show the last simulated step (cached before World.tick clears pending forces); major Save/Debug headings use large bold headings and dividers.
- **Performance Monitor**: fixed-width time buckets with independent Min/Avg/Max curves, editable Sample (ms) field, stable auto-scaling and `~` axis ranges.
- **Native engine build**: `Engine.load('native')` / `--engine=native` attaches `dist/TinyLuaPhysics2DNative.dll` through LuaJIT FFI (`TLP2D.Native` exposes the C++ spatial grid and collision kernels). Other runtimes fall back safely.
- **Packaging**: release folder and unversioned `dist/TinyLuaPhysics2D-Playground-win64.zip` include every tracked Markdown document unchanged with relative paths; generated README-Playground files are gone. Verification: LOVE smoke 45 / selftest 2548 (native 2550), engine suite 5598 tests across 18 configurations and 34 files.


## v0.12.2 highlights

- **HUD cleanup and tabs.** HUD row 3 now shows only camera and zoom (the redundant Tool and World segments are gone); the left panel is split into Worlds, Presets and Objects tabs, each with its own scroll offset. The Push tool is labelled Drag, and the Performance preset displays as Perf Test.
- **Performance Monitor upgrade.** The dimmed in-page overlay now has eight charts (script callbacks, engine physics, frame total, FPS, Lua memory MB, per-frame memory delta, engine allocation MB/frame and GC reclaimed MB/s), Min/Avg/Max/All stat modes, a configurable sampling interval (0 = every frame; >0 uses time-based sampling and drops intermediate frames), MB units and `~` axis ranges.
- **Profile config.** `profile.json` in the save directory stores debug overlays, current tool, right/left tabs, sessions and running state, time scale, tool strength, theme, font, language and Performance Monitor settings. It auto-saves every 60 s and on exit; Save tab buttons manually Save, Load, Clear or Enable/Disable it.
- **Reset defaults and Inspector polish.** Debug overlays, Inspector tool strength and World solver settings each get a reset-to-defaults button. True bold Noto Sans SC Bold headings and clearer dividers separate the selected object from the linked body and BODY INFO.
- **Localization and docs.** All script-editor controls (including Reload, Unload, Mount, New script, Open scripts folder and Scripts) are localized in English and Chinese; hints recommend VS Code or another external editor. Playground release highlights moved to CHANGELOG.md, and the full script editor/API reference lives in SCRIPTING.md.

## v0.12.1 highlights

- **Inspector linkage**: selecting a Collider, Trigger or Joint appends an editable **belonging body** editor (name, userdata, transform, dynamics, wake/sleep, flags) followed by a read-only **BODY INFO** summary; divider rules separate Tool Strength, the object and the linked body.
- **Click vs locate**: a single click preserves the Inspector scroll position; double-click a viewport object or list row to locate it and center the camera. Left, right, layer matrix and script editor scrollbars can be dragged.
- **Object userdata**: each Body, Collider, Trigger and Joint has a Name and a Userdata source beginning with `return` and returning a table. Sources run in a safe sandbox and mounted scripts read deep copies via `world.get<Kind>UserData`.
- **Custom presets**: the Presets section gains Preset name/description fields plus Save preset and Delete preset. Custom presets are stored as `presets/<id>.json` under the active save directory, reload from disk, and validate completely before replacing the live scene.
- **Performance Monitor overlay**: dimmed in-page panel with six charts — Script callbacks, Engine physics, Frame total, Lua memory (MB), allocation delta (MB/frame) and GC reclaimed (MB/s) — plus FPS, peak memory, GC events and uptime summary. Pause, Clear and Escape still work.
- **Performance preset and engine**: the Performance preset enables sleeping by default; CCD now supports Point, Line and Grid shapes; SpatialHashMap and the dirty-collider queue were made allocation-free in steady state.

## v0.12.0 highlights

- **Grid shape**: predefine or inline solid/empty cell grids on colliders and triggers, with rendering, picking, scaling and Grid fields in the Inspector; a new **Grid** preset demonstrates holes and stacked bodies. Mass/inertia sum solid cells; Grid CCD sweeps are skipped.
- **Sleep events and stay skipping**: `Event.bodyAwake` / `Event.bodySleep` callbacks, default skipping of `collider`/`trigger` stay events while no Dynamic member of a pair is awake, and a per-world `setSleepingStayEvents(true)` opt-in. The new `scripts/sleep_watch.lua` sample shows how to manage sleeping objects manually.
- **Performance Monitor**: a dedicated overlay with four live line charts (script callbacks, engine physics, total frame time, Lua memory KB) and current/avg/max values, Pause and Clear.
- **Editable tools**: Push X/Y, Torque and drag/spin spring and damping strengths in the Inspector; Kinematic Move/Rotate dragging writes velocity/angular velocity and pushes Dynamic bodies while Static stays teleport-only.
- **Inspector body summary**: selecting a collider, trigger or joint shows read-only belonging-body details (combined material summary, mass, angular mass, linear/angular drag, collider/trigger/joint IDs, force, torque, sleep time, awake state).
- **HUD**: mouse world coordinates, Dynamic-only Awake count, no redundant speed multiplier.
- **Line corner fix**: 45-degree Line vs box-corner contacts use strict supporting-line separation, per-contact depths and normal hysteresis, eliminating sideways ejection and jitter.

## v0.11.4 highlights

- **Large-world speed**: incremental Dynamic/Kinematic/Static-collider index lists, dirty-collider sync, cached material validation and active-list broadphase. On the Performance preset a synthetic LuaJIT benchmark improved from 45.9 ms/step awake and 21.2 ms/step with all dynamics asleep to 12.1 ms/step awake and 0.13 ms/step asleep; behaviour is unchanged.

## v0.11.3 highlights

- **Point and Line shapes** for colliders and triggers (Point point mass, Line zero-thickness segment with four local endpoint fields); picking, rendering, scale tool and inspector all support them.
- **Geometry-edit wake propagation**: changing a collider shape (for example Rect → Hexagon in a sleeping stack), local position/rotation or owner body wakes sleeping bodies in the old/new AABB and contact/joint islands so upper boxes never stay asleep in mid-air.
- **Performance preset**: 10,000 static bodies + 240 dynamic bodies, with viewport culling, virtualized left lists, throttled list/stat refresh, quiet event logging and HUD render counts.
- **Folder actions fixed**: `platform.lua` loads `shell32` with `ffi.load` before calling `ShellExecuteW` and keeps an explorer fallback; Open save/scripts folder create missing directories recursively.

## v0.11.2 highlights

- **Joints are first-class objects.** The left panel lists joints (filter chip,
  search, custom names), joints are picked in the viewport, and the Inspector edits
  connection anchors, Distance limits, Revolute/Prismatic limits and motors,
  `collideConnected`, and deletion. Joint names/settings persist in save slots and
  across duplicated worlds.
- **Folder buttons work on fresh machines.** Open save folder / Open scripts folder
  create missing directories recursively and launch Explorer through `ShellExecuteW`;
  no failing console prompt and no leftover `.keep` file.
- **Branded standalone executable.** The packaged `TinyLuaPhysics2D-Playground.exe`
  embeds the project icon. The generated standalone folder is ignored by git; download
  the release ZIP or rebuild it with the packaging script.

## v0.11.1 highlights

- **Bolder typography and physics tools.** The default font is Noto Sans SC SemiBold
  with larger logical sizes. The top bar has Move, Rotate, Push, Torque and Scale
  tools (`M`, `E`, `P`, `H`, `X`). Push and Torque are spring/damper interactions
  driven by physics; Scale resizes every collider of the dragged body while keeping
  local offsets and recomputing mass/inertia. Rotate remains direct rotation; use
  Torque for angular physics.
- **Hold-to-apply forces.** In the Inspector, select a Dynamic body, set Force X,
  Force Y and Torque, then hold the right/left/up/down force buttons or the two spin
  buttons. While simulating, arrow keys and `[` / `]` apply forces/torque to the
  selected Dynamic body (`World.applyForce` / `applyTorque`).
- **Presets use gravity −9.81.** The engine default remains `(0, 0)`; playground
  presets and the World tab show −9.81 (the CCD preset keeps zero gravity).
- **Layers & collision matrix.** World → **Layers & collision matrix** opens a modal
  to add custom named layers (up to 64 total), toggle symmetric collisions between
  any pair, apply masks to objects whose masks still match layer defaults, or reset
  the matrix. Layer names and matrices persist in `layers.json` and in each slot's
  `.layerMatrix` sidecar. Objects choose their layer in the Inspector; masks update
  automatically (integer masks up to 32 layers, hybrid masks beyond).
- **Object lists and filters.** The left panel lists bodies, colliders and triggers
  with All / Bodies / Colliders / Triggers filter chips. Colliders and triggers can
  be selected in the viewport or the list; trigger picking no longer needs the debug overlay.
- **Sandboxed scripts and editor.** **Script editor** creates, edits, saves, mounts,
  reloads, unloads and deletes scripts under `<save directory>/scripts/` (bundled
  samples: `kinematic_patrol`, `event_logger`, `custom_draw`). A mounted script runs
  callbacks `update(dt)` (before the world tick), `render()` (after tick, clipped to
  the viewport, using the `draw` API), `colliderBegin(event)`, `collider()`,
  `colliderEnd(event)`, `triggerBegin(event)`, `trigger()` and `triggerEnd(event)`.
  It gets a read-only `world` facade (including position/velocity setters for
  kinematic control), `draw`, and `log`/`print`. `TLP2D`, `os`, `io`, `debug`,
  `require`, `load` and `love` are hidden; libraries are private copies and scripts
  run in the LuaJIT interpreter under an instruction budget. Scripts may call
  world/draw functions and must not try to modify engine module variables or shared
  globals; an error disables that script until reloaded. The editor has line numbers,
  selection, undo/redo, copy/cut/paste, auto-indent, Tab, Home/End, PageUp/PageDown
  and Ctrl+S; for large edits use VS Code or another external editor (Open scripts
  folder) and press Reload. Mounted scripts are stored per world and in each slot's
  `.scripts` sidecar.
- **Save directory fix.** The old probe failed when `%APPDATA%\LOVE` did not exist.
  The save root now creates nested directories with the Win32 Unicode `CreateDirectoryW`
  API (or `mkdir -p` elsewhere), uses unique probe names and always removes them.
  The Save tab shows Writable: yes/no, redirects via the folder field/browse button,
  resets to the LOVE default, opens the folder, and deletes one slot or all saves
  with two-click confirmation. `--save-dir=<path>` overrides for one session.
- **Standalone release package.** `python .tools/dev/tools/package_playground.py`
  builds `dist/TinyLuaPhysics2D-Playground-win64/` (fused
  `TinyLuaPhysics2D-Playground.exe` plus LOVE DLLs, README, license) and
  `dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip`. The `.love` archive includes
  `engine/standard.lua` and `engine/minified.lua` fallbacks; the source folder
  keeps no separate engine copy.
