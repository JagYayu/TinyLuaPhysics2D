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
labels, Joints, Grid and Raycast presets with overlays, six editing tools (Select
default, Move, Rotate, Scale, Drag, Torque), hold-to-apply forces, tool-specific
tool strength/spring/damping fields, a layer/collision-matrix editor, a sandboxed
script runtime and editor, a dimmed eight-chart Performance Monitor overlay with
sampling and stat modes, a persistent profile.json, read-only body summaries for
selected colliders/triggers/joints, a HUD with mouse world coordinates and
Dynamic-only Awake counts, sleeping-aware stay events with a sleep_watch sample
script, a Raycast preset with the ray_sensors sample script, dynamic joint
creation in the Objects tab, Clone Body, and presets that never change debug
overlays.

> **Recommended distribution:** download
> [`../dist/TinyLuaPhysics2D-Playground-win64.zip`](../dist/TinyLuaPhysics2D-Playground-win64.zip),
> extract it, and run `TinyLuaPhysics2D-Playground.exe`; it bundles the LOVE 11.5
> runtime and both pure-Lua engine builds, so no
> LOVE installation is needed. Running
> `python tools/package_playground.py` locally generates the extracted
> `../dist/TinyLuaPhysics2D-Playground-win64/` folder (ignored by git). The source
> instructions below are for development and for macOS/Linux users.

The playground contains **no copy of the engine**. At startup `engine.lua`
resolves `../dist/TinyLuaPhysics2D.lua` (standard build) or
`../dist/TinyLuaPhysics2DMinified.lua` (minified build) relative to the folder
that contains `main.lua`. Rebuild the distributions with
`python tools/build.py` and the playground picks them up on the next
launch (or press the build button in the toolbar).


## Changelog

Release highlights for older versions live in [CHANGELOG.md](CHANGELOG.md).

- [TinyLuaPhysics2D Physics Playground Changelog（English）](CHANGELOG.md) | [简体中文](CHANGELOG_ZhCn.md)
- Full scripting guide: [SCRIPTING.md](SCRIPTING.md) | [SCRIPTING_ZhCn.md](SCRIPTING_ZhCn.md)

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
engine version and current build; the **Build: standard/minified** button cycles the pure-Lua engine build (standard → minified → standard).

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

- **Top bar** — Run/Pause, Step, Reset scene, Select (default) / Move / Rotate / Scale / Drag / Torque tools, time scale, engine build switch, Fit view and the language toggle (EN / 中文).
- **Left panel** — three tabs, each remembering its own scroll offset:
  - **Worlds** creates, duplicates, switches, renames, runs/pauses or closes
    sessions; a warning appears when more than two sessions are open or running.
  - **Presets** lists built-in presets (`Stack`, `Pyramid`, `Pile`, `Bounce`,
    `Joints`, `Sensors`, `CCD`, `Grid`, `Raycast`, `Perf Test`) plus custom preset
    name/description fields, **Save preset** and **Delete preset**.
  - **Objects** holds creation buttons, a collapsible **Joint creator** (type,
    bodies, anchors/axis, limits/motor and **Create joint**), **Search objects**, the
    All/Bodies/Colliders/Triggers/Joints filter chips and the
    body/collider/trigger/joint lists.
- **Viewport** — live scene with optional overlays (grid, AABBs, contacts and
  normals, feature IDs, triggers, sleep markers, CCD sweeps, velocity arrows).
  Select only picks objects; Move, Rotate and Scale drag directly (Kinematic Move/Rotate writes velocity and clears it on release so it pushes Dynamic bodies, while Static teleports); Drag and Torque apply spring-damper forces. Presets never alter debug overlay states.
- **Right panel** — five tabs:
  - **Inspector** — edit the selected body, collider, trigger or joint: type,
    transform, velocity, CCD and serializable flags, sleep state, shape, material,
    layer or hybrid layer mask, local transform, a custom **Name** (up to 48 UTF-8
    characters) and **Userdata**. A selected Dynamic body shows **Clone Body** in
    Actions (deep-copies the body, its colliders/triggers/shapes/materials/layers/
    masks/names/userdata/velocity/CCD without joints and selects the clone) and a
    **Forces** section: Force X/Y and Torque fields (bound to the Drag/Torque tool
    settings) plus hold-to-apply right/left/up/down force and spin buttons
    (keyboard: arrow keys and `[` / `]`). **Tool Strength** at the top appears only
    for Drag (spring/damping) or Torque (spin spring/damping), with a **Reset tool
    defaults** button. Selecting a collider, trigger or joint shows its editable
    linked body and a read-only **BODY INFO** summary below, separated by bold
    headings and divider rules. Shapes include Point, Line and Grid (width, height,
    rows, cols, cells fields); the summary includes last-step Force/Torque.
  - **World** — solver and timestep tuning (gravity, velocity/position
    iterations, substeps, position correction, penetration slop, restitution
    threshold, fixed timestep, sleeping thresholds, boundary, broadphase mode,
    grid size, maximum hash cells, Wake all / Sleep all), a **Reset solver
defaults** button, a **Script editor** button and a
    **Layers & collision matrix** button.
  - **Debug** — includes a **JIT compiler** switch (immediate LuaJIT on/off with trace flush, persisted in `profile.json`), overlay toggles (including **Joints**, which draws joint anchors and
    type markers, and **Materials**, which labels every collider with its material
    name), a stay-events-while-sleeping toggle (explained as a snapshot-serialized,
    callback-only setting), an **Open Performance Monitor** button, performance
    numbers (FPS, high-resolution physics ms/step, Dynamic-only awake count),
    event counters, and **Reset debug defaults** / **Reset event counters**.
    The **Performance Monitor** overlay charts script callbacks, engine physics,
    frame total, FPS, Lua memory MB, per-frame memory delta, engine allocation
    MB/frame and GC-reclaimed MB/s; choose Min/Avg/Max/All curves and a sampling
    interval (0 = every frame) and pause or clear samples.
  - **Theme** — browse loaded themes; edit the theme name/ID; choose a discovered
    font, font scale (0.75–2.0) and theme UI scale (0.75–1.5); rescan `fonts/`;
    set the independent global interface scale; edit all interface and viewport
    colour tokens with live preview; reset or export the theme to
    `<save directory>/theme/<id>.json`.
  - **Save** — shows the active save directory and writable state; redirect via
    the folder field, browse for a folder, apply or reset to the LOVE default,
    open the folder, delete slots, and manage the **PROFILE** panel (enable/
    disable autosave, Save, Load, Clear);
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
| `V` | Select tool (click-only selection) |
| `M` / `E` (or `T`) | Move / rotate tool (direct transform) |
| `P` / `H` / `X` | Drag / Torque / Scale tool (physics interactions) |
| Arrow keys, `[` / `]` | Apply force / torque to the selected Dynamic body while simulating |
| `F` | Frame all bodies |
| `G` | Toggle grid overlay |
| `Escape` | Deselect |
| Hold `Shift` while dragging/rotating | Snap to grid / 15-degree steps |
| `Enter` / `Tab` in a field | Commit the edited value (`Escape` cancels) |

Presets are designed to show specific engine features: stacking stability and
sleeping (Stack/Pyramid/Pile), restitution (Bounce), Distance/Revolute/Prismatic/
Weld joints with motors and limits (Joints), trigger begin/stay/end and
kinematic overlap (Sensors), CCD swept collisions through a thin wall (CCD), a
Grid platform with solid/empty cells (Grid), and the Raycast preset, where the
ray_sensors script sweeps nine rays per update against colliders and triggers and
logs hit counts; its rays are drawn in the viewport while the preset runs.
The Joints preset contains seven bodies and four joints: a pendulum circle on a
Distance joint anchored to the ceiling, a motorized revolute wheel, a motorized
prismatic slider, and a welded pair resting on the floor.

## Files

| File | Purpose |
| --- | --- |
| `main.lua`, `conf.lua` | LOVE entry point, window config, CLI flags (`--smoke`, `--selftest`, `--engine=standard|minified`) |
| `dpi.lua`, `DESIGN.md` | DPI scale helper (logical to physical pixels) and the UI design system reference |
| `engine.lua` | Resolves and loads the engine from `../dist/` (fallback `engine/<build>.lua`) |
| `playground.lua` | App state, presets, editing tools/forces, scripting host, layers, save slots, profile/reset actions |
| `profile.lua` | Validated `profile.json` UI/session preferences, 60-second autosave and exit save |
| `performance.lua` | Performance Monitor ring buffers, 8 series, sampling/stat modes and overlay |
| `layers.lua`, `scripts.lua` | Layer names/collision matrix persistence and sandboxed script runtime/storage |
| `scripts/` | Bundled sample scripts (`kinematic_patrol`, `event_logger`, `custom_draw`, `sleep_watch`, `ray_sensors`) |
| `panels.lua`, `layout.lua`, `ui.lua` | Panels (left tabs, bold headings, reset/profile controls), layout and immediate-mode widgets |
| `json.lua`, `theme.lua`, `theme/*.json` | Pure-Lua JSON codec, validated light/dark theme files and theme typography/loading/export |
| `i18n.lua`, `locale/*.json` | Startup-loaded interface catalogs (English, Simplified Chinese) |
| `fonts.lua`, `fonts/` | Font discovery from `fonts/` (`.ttf`/`.otf`), bundled Noto Sans SC and OFL license |
| `scripts/sleep_watch.lua`, `scripts/ray_sensors.lua` | Sleep-event and raycast sensor sample scripts |
| `savedir.lua`, `ui.lua` | Configurable save root with validation/writability/atomic writes; dynamic DPI/theme/global scale metrics |
| `icons.lua`, `assets/` | Vector icon painters and app icon |
| `render.lua` | World drawing, picking helpers and debug overlays |
| `smoke.lua`, `selftest.lua` | Headless smoke and UI self-test drivers |

## Automated checks

Standard and minified builds pass 45 smoke checks and **2771 selftest checks**, including JSON and
theme round-trips/export, theme typography and live font/font-scale/UI-scale
application, font discovery and fallback, configurable save directories with
redirect/CLI-override/corrupt-config fallback, slot and bulk deletion, Bounce
rebound, every icon painting pixels, Latin and CJK glyph coverage, live theme
switching, language switching and UTF-8 text fitting, the save-directory opener,
object renaming/search, saved names, multi-world sessions and simultaneous
stepping, session warnings, debug material labels, the Joints preset motion and
joint overlay, held forces and tool physics, layer modal/adding/matrix/persistence,
script sandbox/callbacks/error isolation/instruction budget/editor, script save slots,
object filters, the fixed save-dir probe, left tabs, profile config, 8-series
monitor sampling, reset defaults, bold fonts, Select-first toolbar and preset debug isolation, Raycast preset and ray_sensors callbacks/logs, dynamic joint creator fields and creation, Clone Body deep-copy checks, CCD Grid-corner settling, and standalone package runs, plus the v1.0.0 audit hardening checks: UTF-8-safe script editing, dirty-editor guards, compile-before-swap reload, corrupt slot rejection without changing the live scene, profile/save-root switching, legacy preset debug isolation, held-force cleanup and sandbox/pcall hardening).

See [SCRIPTING.md](SCRIPTING.md) for the complete script editor, sandbox and
API reference, and [CHANGELOG.md](CHANGELOG.md) for older release highlights.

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
  `python tools/build.py`; the playground loads files from
  `dist/` on each launch or when you click the build switch.
- **Engine error in the message area** — the full traceback is also written to
  `crash.log` in the LOVE save directory (and next to `main.lua` when running
  from a source folder).
