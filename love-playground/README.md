# TinyLuaPhysics2D Physics Playground

A small, self-contained [LOVE 11.5](https://love2d.org/) desktop playground for
TinyLuaPhysics2D. Inspect, edit, build live demo scenes, drag bodies, toggle
sleeping/CCD/broadphase modes, watch contacts, triggers and events, and save or
load snapshots without writing a line of Lua.
It also includes larger default typography, light and dark JSON themes with an
in-app theme designer, font/font-scale/UI-scale controls per theme and a global
interface scale, font discovery from `fonts/`, bundled English and Simplified
Chinese localization, a vector icon set, multi-world sessions, object renaming
and search, a configurable save directory with slot deletion, debug material
labels, Joints and Grid presets with overlays, five editing tools, hold-to-apply
forces, editable tool strength/spring/damping fields, a layer/collision-matrix
editor, a sandboxed script runtime and editor, a dedicated Performance Monitor
overlay, read-only body summaries for selected colliders/triggers/joints, a HUD
with mouse world coordinates and Dynamic-only Awake counts, and sleeping-aware
stay events with a sleep_watch sample script.

> **Recommended distribution:** download
> [`../dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip`](../dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip),
> extract it, and run `TinyLuaPhysics2D-Playground.exe`; it bundles the LOVE 11.5
> runtime and both engine builds, so no LOVE installation is needed. Running
> `python .tools/dev/tools/package_playground.py` locally generates the extracted
> `../dist/TinyLuaPhysics2D-Playground-win64/` folder (ignored by git). The source
> instructions below are for development and for macOS/Linux users.

The playground contains **no copy of the engine**. At startup `engine.lua`
resolves `../dist/TinyLuaPhysics2D.lua` (standard build) or
`../dist/TinyLuaPhysics2DMinified.lua` (minified build) relative to the folder
that contains `main.lua`. Rebuild the distributions with
`python .tools/dev/tools/build.py` and the playground picks them up on the next
launch (or press the build button in the toolbar).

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

## Requirements

- LOVE 11.5 (32/64-bit desktop). Older 11.x releases generally work, but 11.5
  is the tested target.
- The repository layout must keep `love-playground/` next to `dist/`.

## Launch

From the repository root:

```sh
love love-playground
```

On Windows with a default LOVE install:

```powershell
& "C:\Program Files\LOVE\love.exe" love-playground
```

You can also start it from inside this folder with `love .` — the loader walks
to the sibling `../dist/` automatically. If you only have the source files and
not the repository layout, place a self-contained copy at
`love-playground/engine/standard.lua` (or `minified.lua`) as a fallback.

The window title is **TinyLuaPhysics2D - Playground**. The top bar shows the
engine version and current build, and the **Build: standard/minified** button reloads the same scene
with the other distribution so you can compare speed and behavior.

## Design and high-DPI rendering

The playground uses a light, accessible design system built from tokens in
`ui.lua` (colour ramps, semantic roles, type scale, spacing, radii, shadows).
Controls use a single blue primary action, clear secondary/subtle/ghost/danger
variants, focus rings and non-colour state cues (switch knobs, tab/list bars,
selection handles, shape-coded body markers, log level prefixes). On Windows
high-DPI displays `conf.lua` and `dpi.lua` opt the process into DPI awareness
and scale the window, fonts, panels, viewport and input by the display scale, so
text and vector shapes stay pixel-sharp instead of being bitmap upscaled.
See [`DESIGN.md`](DESIGN.md) for the full token table, component recipes and
contrast measurements.

**Themes, typography and fonts (v0.10.4).** The interface ships with
`theme/light.json` (default) and `theme/dark.json`; every colour is a semantic
token loaded at startup, and themes placed in the save directory under `theme/`
are loaded too. Fonts are discovered at startup from `fonts/` (`.ttf`/`.otf`; the
bundled Noto Sans SC stays first-class). Each theme has an optional
`typography { font, fontScale, uiScale }` block (`fontScale` 0.75–2.0,
`uiScale` 0.75–1.5), editable live in the **Theme** tab together with all 69
colours and exported as validated JSON to `theme/<id>.json`. A separate global
interface scale (0.75–1.5) persists in `playground_settings.json`. Visible text
is translated through `I18n.t` using the bundled `locale/en.json` and
`locale/zh_cn.json` catalogs (English is the default; the top-bar globe button
switches to Simplified Chinese). Toolbar, tabs, panels and empty states use the
vector icon set in `icons.lua`.

## What is in the window?

- **Top bar** — Run/Pause, Step, Reset scene, Move/Rotate/Push/Torque/Scale tools,
  time scale,
  engine build switch, Fit view and the language toggle (EN / 中文).
- **Left panel** — scene presets (`Stack`, `Pyramid`, `Pile`, `Bounce`,
  `Joints`, `Sensors`, `CCD`, `Grid`, `Performance`), creation buttons, **Script
  editor** and **Monitor** buttons, object search and the
  body/collider/trigger/joint list with All/Bodies/Colliders/Triggers/Joints
  filters. The
  **Worlds** section creates, duplicates, switches, renames, runs/pauses or
  closes sessions; a warning appears when more than two sessions are open or
  running. The **Search objects** field filters the lists by custom or default
  name.
- **Viewport** — live scene with optional overlays (grid, AABBs, contacts and
  normals, feature IDs, triggers, sleep markers, CCD sweeps, velocity arrows).
  Drag objects directly when the Move or Rotate tool is active.
- **Right panel** — five tabs:
  - **Inspector** — edit the selected body, collider or trigger: type, transform,
    velocity, CCD and serializable flags, sleep state, shape, material, layer or
    hybrid layer mask, local transform, and a custom **Name** (up to 48 UTF-8
    characters). A selected Dynamic body also shows a **Forces** section: Force X/Y
    and Torque fields plus hold-to-apply right/left/up/down force and spin buttons
    (keyboard: arrow keys and `[` / `]`). **Tool Strength** fields at the top edit
    Push X/Y, Torque and drag/spin spring and damping strengths. Selecting a
    collider, trigger or joint shows a read-only **BODY INFO** summary below.
    Shape choices include Grid with width, height, rows, cols and cells fields.
  - **World** — solver and timestep tuning (gravity, velocity/position
    iterations, substeps, position correction, penetration slop, restitution
    threshold, fixed timestep, sleeping thresholds, boundary, broadphase mode,
    grid size, maximum hash cells, Wake all / Sleep all) and a
    **Layers & collision matrix** button.
  - **Debug** — overlay toggles (including **Joints**, which draws joint anchors and
    type markers, and **Materials**, which labels every collider with its material
    name), a stay-events-while-sleeping toggle, a Monitor shortcut, performance
    numbers (FPS, high-resolution physics ms/step, Dynamic-only awake count),
    event counters and reset. The **Monitor** overlay charts script callbacks,
    engine physics, total frame time and Lua memory KB with current/avg/max.
  - **Theme** — browse loaded themes; edit the theme name/ID; choose a discovered
    font, font scale (0.75–2.0) and theme UI scale (0.75–1.5); rescan `fonts/`;
    set the independent global interface scale; edit all interface and viewport
    colour tokens with live preview; reset or export the theme to
    `<save directory>/theme/<id>.json`.
  - **Save** — shows the active save directory and writable state; redirect via
    the folder field, browse for a folder, apply or reset to the LOVE default;
    choose `WorldFlags` sections (including `Joints`); save/load three snapshot
    slots (world, registries, `.names`, `.layerMatrix` and `.scripts` sidecars); delete one slot or all saves with
    two-click confirmation; open the save folder in the system file manager.

### Controls

| Input | Action |
| --- | --- |
| Left mouse | Select/drag a collider, trigger or joint anchor |
| Right/middle mouse drag | Pan the camera |
| Mouse wheel | Zoom |
| `Space` | Run/pause simulation |
| `S` | Single physics step |
| `R` | Reload current preset |
| `Delete` / `Backspace` | Delete selection |
| `M` / `E` (or `T`) | Move / rotate tool (direct transform) |
| `P` / `H` / `X` | Push / Torque / Scale tool (physics interactions) |
| Arrow keys, `[` / `]` | Apply force / torque to the selected Dynamic body while simulating |
| `F` | Frame all bodies |
| `G` | Toggle grid overlay |
| `Escape` | Deselect |
| Hold `Shift` while dragging/rotating | Snap to grid / 15-degree steps |
| `Enter` / `Tab` in a field | Commit the edited value (`Escape` cancels) |

Presets are designed to show specific engine features: stacking stability and
sleeping (Stack/Pyramid/Pile), restitution (Bounce), Distance/Revolute/Prismatic/
Weld joints with motors and limits (Joints), trigger begin/stay/end and
kinematic overlap (Sensors), and CCD swept collisions through a thin wall (CCD).
The Joints preset contains seven bodies and four joints: a pendulum circle on a
Distance joint anchored to the ceiling, a motorized revolute wheel, a motorized
prismatic slider, and a welded pair resting on the floor.

## Files

| File | Purpose |
| --- | --- |
| `main.lua`, `conf.lua` | LOVE entry point, window config, CLI flags (`--smoke`, `--selftest`, `--engine=standard|minified`) |
| `dpi.lua`, `DESIGN.md` | DPI scale helper (logical to physical pixels) and the UI design system reference |
| `engine.lua` | Resolves and loads the engine from `../dist/` (fallback `engine/<build>.lua`) |
| `playground.lua` | App state, presets, editing tools/forces, scripting host, layers, save slots |
| `layers.lua`, `scripts.lua` | Layer names/collision matrix persistence and sandboxed script runtime/storage |
| `scripts/` | Bundled sample scripts (`kinematic_patrol`, `event_logger`, `custom_draw`) |
| `panels.lua`, `layout.lua`, `ui.lua` | Panels, layout and immediate-mode widgets |
| `json.lua`, `theme.lua`, `theme/*.json` | Pure-Lua JSON codec, validated light/dark theme files and theme typography/loading/export |
| `i18n.lua`, `locale/*.json` | Startup-loaded interface catalogs (English, Simplified Chinese) |
| `fonts.lua`, `fonts/` | Font discovery from `fonts/` (`.ttf`/`.otf`), bundled Noto Sans SC and OFL license |
| `performance.lua`, `scripts/sleep_watch.lua` | Performance Monitor overlay and sleep-event sample script |
| `savedir.lua`, `ui.lua` | Configurable save root with validation/writability/atomic writes; dynamic DPI/theme/global scale metrics |
| `icons.lua`, `assets/` | Vector icon painters and app icon |
| `render.lua` | World drawing, picking helpers and debug overlays |
| `smoke.lua`, `selftest.lua` | Headless smoke and UI self-test drivers |

## Automated checks

Both builds pass 45 smoke checks and **2314 selftest checks** (including JSON and
theme round-trips/export, theme typography and live font/font-scale/UI-scale
application, font discovery and fallback, configurable save directories with
redirect/CLI-override/corrupt-config fallback, slot and bulk deletion, Bounce
rebound, every icon painting pixels, Latin and CJK glyph coverage, live theme
switching, language switching and UTF-8 text fitting, the save-directory opener,
object renaming/search, saved names, multi-world sessions and simultaneous
stepping, session warnings, debug material labels, the Joints preset motion and
joint overlay, held forces and tool physics, layer modal/adding/matrix/persistence,
script sandbox/callbacks/error isolation/instruction budget/editor, script save slots,
object filters, the fixed save-dir probe and standalone package runs).

Headless runs from the repository root (Windows commands shown):

```powershell
& ".tools\love\lovec.exe" love-playground --smoke --engine=standard
& ".tools\love\lovec.exe" love-playground --smoke --engine=minified
& ".tools\love\lovec.exe" love-playground --selftest --engine=standard
& ".tools\love\lovec.exe" love-playground --selftest --engine=minified
```

If your environment blocks LOVE from creating its save directory (for example a
restricted CI sandbox), point `APPDATA` at a writable folder before running the
Save-tab self-test, e.g.
`$env:APPDATA = "$PWD\.tools\love_appdata"`. At runtime the Save tab can
redirect saves to any absolute writable folder, or start with
`love love-playground --save-dir="D:\My Saves\TinyLuaPhysics"`.

## Troubleshooting

- **"cannot load TinyLuaPhysics2D ... engine"** — the loader lists every path it
  tried. Run from the repository root (or keep the `love-playground/` and
  `dist/` folders as siblings). For a standalone copy, put the built engine at
  `love-playground/engine/standard.lua` / `minified.lua`.
- **"Could not set write directory"** — LOVE cannot create its default save
  folder. Open the **Save** tab and redirect to a writable absolute folder,
  launch with `--save-dir=<path>`, or set `APPDATA` to a local folder for the
  session.
- **Window opens but shows an older version** — rebuild with
  `python .tools/dev/tools/build.py`; the playground loads files from
  `dist/` on each launch or when you click the build switch.
- **Engine error in the message area** — the full traceback is also written to
  `crash.log` in the LOVE save directory (and next to `main.lua` when running
  from a source folder).
