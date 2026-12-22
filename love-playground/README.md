# TinyLuaPhysics2D Physics Playground

A small, self-contained [LOVE 11.5](https://love2d.org/) desktop playground for
TinyLuaPhysics2D. Inspect, edit, build live demo scenes, drag bodies, toggle
sleeping/CCD/broadphase modes, watch contacts, triggers and events, and save or
load snapshots without writing a line of Lua.

The playground contains **no copy of the engine**. At startup `engine.lua`
resolves `../dist/TinyLuaPhysics2D.lua` (standard build) or
`../dist/TinyLuaPhysics2DMinified.lua` (minified build) relative to the folder
that contains `main.lua`. Rebuild the distributions with
`python .tools/dev/tools/build.py` and the playground picks them up on the next
launch (or press the build button in the toolbar).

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

The window title shows the engine version and current build (standard/minified)
in the top bar. The **Build: standard/minified** button reloads the same scene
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

## What is in the window?

- **Top bar** — Run/Pause, Step, Reset scene, Move/Rotate tools, time scale,
  engine build switch, Fit view.
- **Left panel** — scene presets (`Stack`, `Pyramid`, `Pile`, `Bounce`,
  `Sensors`, `CCD`), creation buttons, and the body/collider/trigger list.
- **Viewport** — live scene with optional overlays (grid, AABBs, contacts and
  normals, feature IDs, triggers, sleep markers, CCD sweeps, velocity arrows).
  Drag objects directly when the Move or Rotate tool is active.
- **Right panel** — four tabs:
  - **Inspector** — edit the selected body, collider or trigger: type, transform,
    velocity, CCD and serializable flags, sleep state, shape, material, layer or
    hybrid layer mask, and local transform.
  - **World** — solver and timestep tuning (gravity, velocity/position
    iterations, substeps, position correction, penetration slop, restitution
    threshold, fixed timestep, sleeping thresholds, boundary, broadphase mode,
    grid size, maximum hash cells, Wake all / Sleep all).
  - **Debug** — overlay toggles, performance numbers (FPS, physics ms/step,
    bodies/colliders/triggers/contacts/awake count), event counters and reset.
  - **Save** — choose `WorldFlags` sections, save/load three local snapshot slots
    (world plus material/shape/layer registries), and see the LOVE save directory.

### Controls

| Input | Action |
| --- | --- |
| Left mouse | Select/drag a collider or trigger |
| Right/middle mouse drag | Pan the camera |
| Mouse wheel | Zoom |
| `Space` | Run/pause simulation |
| `S` | Single physics step |
| `R` | Reload current preset |
| `Delete` / `Backspace` | Delete selection |
| `M` / `E` (or `T`) | Move / rotate tool |
| `F` | Frame all bodies |
| `G` | Toggle grid overlay |
| `Escape` | Deselect |
| Hold `Shift` while dragging/rotating | Snap to grid / 15-degree steps |
| `Enter` / `Tab` in a field | Commit the edited value (`Escape` cancels) |

Presets are designed to show specific engine features: stacking stability and
sleeping (Stack/Pyramid/Pile), restitution (Bounce), trigger begin/stay/end and
kinematic overlap (Sensors), and CCD swept collisions through a thin wall (CCD).

## Files

| File | Purpose |
| --- | --- |
| `main.lua`, `conf.lua` | LOVE entry point, window config, CLI flags (`--smoke`, `--selftest`, `--engine=standard|minified`) |
| `dpi.lua`, `DESIGN.md` | DPI scale helper (logical to physical pixels) and the UI design system reference |
| `engine.lua` | Resolves and loads the engine from `../dist/` (fallback `engine/<build>.lua`) |
| `playground.lua` | App state, presets, editing actions, save slots |
| `panels.lua`, `layout.lua`, `ui.lua` | Panels, layout and immediate-mode widgets |
| `render.lua` | World drawing, picking helpers and debug overlays |
| `smoke.lua`, `selftest.lua` | Headless smoke and UI self-test drivers |

## Automated checks

Both builds pass 45 smoke checks and 763 selftest checks (including active-field
double-click regression, DPI-aware hit visibility and all panel/tab interactions).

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
`$env:APPDATA = "$PWD\.tools\love_appdata"`.

## Troubleshooting

- **"cannot load TinyLuaPhysics2D ... engine"** — the loader lists every path it
  tried. Run from the repository root (or keep the `love-playground/` and
  `dist/` folders as siblings). For a standalone copy, put the built engine at
  `love-playground/engine/standard.lua` / `minified.lua`.
- **"Could not set write directory"** — LOVE cannot write to its save folder.
  Choose a writable save directory or set `APPDATA` to a local folder for the
  session.
- **Window opens but shows an older version** — rebuild with
  `python .tools/dev/tools/build.py`; the playground loads files from
  `dist/` on each launch or when you click the build switch.
- **Engine error in the message area** — the full traceback is also written to
  `crash.log` in the LOVE save directory (and next to `main.lua` when running
  from a source folder).
