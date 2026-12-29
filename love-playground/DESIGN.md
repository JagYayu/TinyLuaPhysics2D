# Physics Playground Design System

This document is the visual contract for the LOVE 11.5 Physics Playground in
`love-playground/`. It records the design tokens and component rules introduced
in v0.10.2 with the `refactoring-ui` skill, so future panels and overlays stay
consistent without adding dependencies.

## Principles

- **One visual language, light and calm.** Off-white and white surfaces, thin
  cool-grey borders, dark slate text, a single blue action colour and reserved
  semantic accents for success, warning, danger and triggers.
- **Hierarchy before decoration.** Section labels are small muted uppercase,
  panel titles are dark 20 px, body text is 16 px and metadata is 13 px. Only
  one primary action exists on screen at a time (the blue Run/Pause button).
- **Logical pixels, physical sharpness.** All metrics are authored in logical
  pixels and scaled by the display DPI through `UI.px()`; fonts are created at
  physical sizes and draw coordinates are floored so text and 1 px strokes are
  crisp at 100%-400% scaling.
- **State is never colour-only.** Selection, active tabs, toggles, sleeping
  bodies, triggers, contact states and log levels have shape, position, text or
  weight cues in addition to colour.
- **No new dependencies.** Only LOVE 11.5 primitives and the bundled OFL
  Noto Sans SC font (with a system-font fallback) are used; DPI awareness uses
  LuaJIT FFI on Windows with a scale-1 fallback.

## v0.10.3 themes, locales and workspace

- **Themes are data.** `UI.theme` and `UI.theme.viewport` remain the only
  colour roles widgets read. `theme/light.json` (default) and `theme/dark.json`
  define 40 interface and 29 viewport colours as 6-digit hex; `Theme.lua`
  validates every key and `UI.applyTheme(data)` updates the live tables in place
  so module-level `local theme = UI.theme` caches stay valid. Users can edit
  colours live in the **Theme** tab and export a validated theme to
  `<save directory>/theme/<id>.json`; startup loads bundled and user themes.
- **Localization is bundled and loaded at startup.** `i18n.lua` reads
  `locale/en.json` and `locale/zh_cn.json` (284 keys each); English is the
  default and the top-bar globe button switches languages. Translation keys are
  the English source strings; dynamic strings are formatted through `I18n.t`.
  Hit-test names stay stable English identifiers. `UI:fitText` and
  `UI:wrapText` operate on UTF-8 sequences so Chinese text wraps and truncates
  without splitting code points.
- **Icons are vector painters.** `icons.lua` draws 24 icons in a 0..1 coordinate
  space under `love.graphics.scale(size, size)`; buttons reserve icon space
  before measuring and left-align the icon+label pair. Noto Sans SC supplies
  Chinese glyphs without relying on OS fonts.
- **Workspace density.** The left panel adds a **Worlds** session list,
  scene presets (including **Joints**) and object search; right-panel tabs are
  Inspector / World / Debug / Theme / Save.
  Sessions show a visible warning above two open or running worlds, and the HUD
  repeats the warning. Theme-tab fields are ordinary token-styled fields; the
  layout scrolls at the 1100x680 minimum.

## v0.11.0 joints and applied forces

- **Joints.** The Joints preset demonstrates four constraint types: a Distance
  pendulum anchored to the ceiling, a motorized Revolute wheel, a motorized
  Prismatic slider with limits, and a Weld pair on the floor. `render.lua`'s
  `drawJoints` draws joint anchor points, connecting lines and midpoint markers
  when the Debug **Joints** toggle is enabled; joints use viewport role colours
  (`selectionHalo`, `dynamic`, `kinematic`, `contactActive`) and are countable
  from the HUD/Debug/Save flag surfaces.
- **Applied forces.** Selecting a Dynamic body in the Inspector shows a
  **Forces** section with Push right, Push up and Spin buttons. These call
  `World.applyImpulse` / `applyAngularImpulse` directly; Static/Kinematic
  selections explain that a dynamic body is required. There is no continuous
  explosion UI in this version; use the engine force APIs for continuous forces.
- **Tests.** Selftest covers the Joints preset motion/length/weld, the joint
  overlay toggle, force buttons and non-dynamic rejection, joint save flags,
  Save-tab joint toggle and session duplication with joints (1695 checks).

## v0.11.1 fonts, tools, layers and scripts

- **Typography:** the bundled default font is `NotoSansSC-SemiBold.ttf` (variable
  Regular is kept for comparison); base sizes remain small 13 / normal 16 /
  subtitle 18 / title 20 / heading 22 / mono 13 logical px, multiplied by the
  theme font scale and interface scale. Right tabs size themselves to full labels
  (`Inspector` no longer truncates); the top bar shows the full version subtitle
  when space permits and otherwise falls back to a title-only header.
- **Tools:** the top bar carries Move (`M`), Rotate (`E`/`T`), Push (`P`), Torque
  (`H`) and Scale (`X`). Push/Torque use spring/damper forces (`push force = 45 * mass`,
  angular `60 * angularMass`, damping 9 / 8) targeting the cursor; Scale resizes
  colliders uniformly while preserving local offsets. Physics-relevant changes
  recompute mass/inertia and wake the body.
- **Hold forces:** Inspector `FORCES` has Force X/Y, Torque fields and six hold
  buttons (right, left, up, down, CCW, CW) using `app.forceHold`; arrow keys and
  `[` / `]` add force/torque while simulating with a Dynamic body selected. Release,
  deselect or pause clears the pending hold.
- **Layer modal:** `LAYERS & COLLISION MATRIX` opens a centered modal with a name
  field, Add layer, Apply matrix to all, Reset matrix, a scrollable symmetric
  matrix (check-mark cells), and Close. Header cells use ghost buttons; no
  overlapping header print. The modal traps background clicks, scrolls with the
  wheel and closes on Escape/backdrop.
- **Script modal:** `Script editor` opens a large modal with toolbar (Save visual
  primary, Mount, Reload, Unload, Delete danger, New script, Open scripts folder),
  bundled/saved file list, Name field, line-numbered monospace code area with
  selection and caret, scrollbar, status line and sandbox warning footer. Footer
  shows mounted/error state, Ctrl+S / undo / clipboard hints, and recommends VS
  Code for larger edits.
- **Save directory:** nested directory creation through Win32 `CreateDirectoryW`
  with unique `.tlp_write_*` probes, always removed. Save tab shows Writable
  status, warnings, slot controls and delete confirmations.
- **Object filters:** left panel All / Bodies / Colliders / Triggers chips keep
  hit names (`filter_all`, `filter_body`, `filter_collider`, `filter_trigger`).
- **Verification:** standard and minified selftests pass 1839 checks each (v0.11.1); the
  standalone fused executable was verified with smoke and selftest.

## v0.10.4 typography, scaling and save directories

- **Larger baseline type.** Logical font roles are small 13, normal 16,
  subtitle 18, title 20, heading 22 and mono 13; control, field, row and header
  metrics in `UI.tokens.size` scale with them. `UI.px()` remains the only
  conversion from logical to physical pixels.
- **Fonts are discovered; themes choose typography.** `love-playground/fonts/`
  holds bundled `.ttf`/`.otf` files (Noto Sans SC plus its OFL license).
  `fonts.lua` scans that directory at startup and provides deterministic
  filenames; `Theme` stores optional `typography { font, fontScale, uiScale }`
  (fontScale 0.75–2.0, uiScale 0.75–1.5) in each theme JSON. `UI.applyTheme`
  updates colours and typography in place, and `UI.reloadFonts()` rebuilds the
  font cache only when requested; the Theme tab exposes the font list, rescan
  button and both scale fields.
- **Layered live scaling.** Effective `UI.scale` is display DPI × theme
  `uiScale` × global `uiScale`; font sizes additionally multiply by theme
  `fontScale`. `UI.rebuildMetrics()` mutates `space`/`size`/`radius`/`shadow`
  and `UI.tokens.fontPx` tables in place so cached panel references and
  `Layout.setScale()` stay in sync. The top bar chooses a full, compact or
  icon-only layout by measured width; keep every control hit-testable at
  1100x680 and at high scale. The global UI scale persists in
  `playground_settings.json`.
- **Save directories are configurable.** `savedir.lua` validates absolute
  paths, creates directories, probes writability and writes files through a
  temp-file plus direct-overwrite fallback. Priority is `--save-dir=<path>`,
  persisted `playground_settings.json`, then the LOVE save directory. The Save
  tab shows the root and writable state and offers browse/apply/reset, open,
  per-slot delete and delete-all with two-click confirmation; deletion only
  touches `playground_slot_<n>.<ext>` files. Theme export and load use the same
  active root.

## Colour system

Palette ramps were generated with the skill's `generate_palette.py` and
verified with `check_contrast.py`. Shade keys are numeric (`palette.neutral[700]`).

| Ramp | 50 | 100 | 200 | 300 | 400 | 500 | 600 | 700 | 800 | 900 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| neutral | `#fafdff` | `#f6fbfd` | `#d3dee4` | `#b1c0c8` | `#919eac` | `#707a8f` | `#5c6479` | `#494e62` | `#35394c` | `#222435` |
| primary | `#f6fcff` | `#ebf8ff` | `#b4e5ff` | `#7ecfff` | `#4b9efb` | `#2563eb` | `#1246d5` | `#052cb8` | `#001994` | `#000d6b` |
| danger | `#fff9f6` | `#fff1eb` | `#ffcbb1` | `#ffa477` | `#ef724d` | `#dc2626` | `#c41818` | `#aa0d0d` | - | - |
| success | `#f6fffc` | `#ebfff9` | `#9effe2` | `#64edbf` | `#32d385` | `#16a34a` | `#10963c` | `#0a882f` | `#047b22` | - |
| warning | `#fffef6` | `#fffceb` | `#fff3a8` | `#ffd965` | `#faaf28` | `#d97706` | `#c25a00` | `#a54100` | `#882c00` | - |
| violet | `#fcf6ff` | `#f9ebff` | `#eabaff` | `#d689ff` | `#ae5cfc` | `#7c3aed` | `#581ddb` | `#390ebb` | - | - |

### Semantic roles (`UI.theme`)

| Role | Token | Use |
| --- | --- | --- |
| Canvas | `canvas` neutral 100 | Top bar/panel separation lines and deep background |
| Surface | `surface` white | Top bar, panels, cards, fields |
| Subtle / sunken | `surfaceSubtle`, `surfaceSunken` | Empty-state cards, fields, hover chips |
| Interaction | `action`, `actionHover`, `actionPressed`, `actionSubtle`, `actionText` | Primary button, focus ring, active tab/list accent |
| Text | `text`, `textSecondary`, `textMuted`, `textDisabled`, `textInverse` | Three-level text hierarchy; muted labels still pass 4.5:1 |
| Lines | `border`, `borderStrong`, `focusRing`, `borderFocus` | Hairlines, field borders, focus ring |
| Success | `success` (800), `successBg` (50), `successBorder` (300) | Running pill, begin logs, positive hints |
| Warning | `warning` (700), `warningBg` (100), `warningBorder` (300) | Paused pill, warnings |
| Danger | `danger`, `dangerText`, `dangerBg`, `dangerSoft`, `dangerBorder` | Delete buttons, error logs, overlapping colliders |
| Violet | `violet`, `violetText`, `violetBg` | Trigger badges and sensor overlays |

Backward-compatible alias keys (`bg`, `panel`, `panelAlt`, `toolbar`, `muted`,
`dim`, `accent`, `green`, `yellow`, `red`, `magenta`, `field`, `fieldActive`,
`logBackground`, etc.) remain on `UI.theme` so editor code does not need raw
palette access.

### Viewport roles (`UI.theme.viewport`)

| Role | Value | Notes |
| --- | --- | --- |
| `background` | `#f3f8fb` | Pale blue-grey canvas |
| `grid` / `axis` | `#d9e5ed` / `#b7c8d4` | Subtle grid, slightly stronger origin axes |
| `static` / `kinematic` / `dynamic` | neutral 700 / warning 700 / primary 600 | Shape-coded markers reinforce colour |
| `sleeping` | neutral 500 | Plus the `zZ` tag when sleep overlay is enabled |
| `trigger` / `triggerActive` | violet 600 / violet 700 | Dashed sensor outline; active adds an inner solid outline |
| `selection`, `selectionHalo`, `selectionFill` | primary 800 / 500 / 100 | Dark outline, wide halo, light fill, white corner handles |
| `overlap`, `boundary` | danger 600 | Trigger overlap highlight and dashed world boundary |
| `contactActive` / `contactIdle` | primary 700 / neutral 500 | Filled active dots, hollow idle dots; labels `f<featureID>` |
| `normal` | success 800 | Contact normals and velocity arrows |
| `aabb` / `triggerAabb` | primary 500 / violet 500 | Debug overlays |

### Contrast verification

Measured from the sRGB ramps with the WCAG relative-luminance formula:

| Pair | Ratio |
| --- | --- |
| text / surface | 15.31 |
| textSecondary / surface | 8.24 |
| textMuted / surface | 5.91 |
| textMuted / canvas | 5.67 |
| white / action (button label) | 7.34 |
| actionText / actionSubtle (active tab/row) | 9.42 |
| success 800 / surface | 5.44 |
| warning 700 / warning 100 (paused pill) | 6.07 |
| danger 700 / surface | 7.57 |
| white / danger 600 (danger hover) | 6.02 |
| violet 700 / violet 100 | 9.39 |
| textDisabled / disabledBg | 5.67 |

All normal text pairings are at or above 4.5:1 (large text and focus
indicators at or above 3:1).

## Typography

Fonts come from the discovered font list (Noto Sans SC by default) and are loaded per role at physical pixel sizes (`fontScale` and effective UI scale applied):

| Font role | Logical px | Physical (`UI.px`) | Use |
| --- | --- | --- | --- |
| `small` | 13 | 26 @ 200% | Section labels, metadata, log lines, pills, hints |
| `normal` | 16 | 32 @ 200% | Body text, buttons, fields, list rows |
| `subtitle` | 18 | 36 @ 200% | Empty-state titles, log header |
| `title` | 20 | 40 @ 200% | App title, panel headers |
| `heading` | 22 | 44 @ 200% | Reserved for dialogs |
| `mono` | 13 | 26 @ 200% | Log message text |

Rules: no other base font sizes; theme `fontScale` and the global/theme UI
scale multiply these roles. Only two weights exist in the bundled font, so
hierarchy comes from size, colour tier and spacing rather than extra weights.
Custom fonts added under `fonts/` are scanned at startup and may render slightly
wider; verify the top bar and 1100x680 layout when adding one.

## Spacing, sizes and depth

- **Space scale (logical px):** 2 (`xxs`), 4 (`xs`), 8 (`sm`), 12 (`md`), 16
  (`lg`), 24 (`xl`), 32 (`xxl`). Panels use 16 px padding; compact rows use 8-12.
- **Control sizes (logical px):** button heights 30 (`controlSm`), 34
  (`controlMd`), 38 (`controlLg`); fields 30; toggle rows scale with `size`;
  tabs 36 logical content height; list rows 30; scrollbar 6; selection handles 7.
  Exact values live in `UI.tokens.size` and are rebuilt when scale changes.
- **Padding:** buttons 12 px horizontal (8 px compact/tabs); fields 8 px;
  panel 16 px; compact cards 12 px; section gap 20 px.
- **Corners:** radius scale 4 / 6 / 10 / pill (999) logical px. Fields and
  buttons use 6; cards, HUD and empty states use 10; tiny indication bars use
  4/pill.
- **Borders:** 1 logical px hairline (`tokens.borderWidth`); focus uses a 2 px
  `focusWidth` ring. Cards generally use a subtle background plus 1 px border
  instead of heavy outlines.
- **Shadows:** `sm` for the floating HUD (two soft layers), `md` reserved for
  larger overlays; colour `viewport.shadow` at low alpha. Shadows are excluded
  from clipped panels.
- **Layout:** top bar 56, left panel 288, right panel 384, bottom log 160,
  panel headers 48, log header 40 logical px. Window 1440x900 logical,
  minimum 1100x680 logical; both scale with DPI.

## DPI and pixel snapping

LÖVE 11.5 on Windows ignores `highdpi/usedpiscale` in this environment, so
`conf.lua` calls `SetProcessDPIAware` and reads `GetDpiForSystem` through FFI
before creating the window. `dpi.lua` exposes the same scale (`DPI.scale`,
clamped 1-4) and `DPI.px(value) = floor(value * scale + 0.5)`. At 200% the
window is 2880x1800 physical, rendered 1:1 without bitmap upscaling.

- `layout.lua` builds every panel rect in physical pixels with `Layout.DPI.px`.
- `ui.lua` creates fonts and all widget metrics from logical tokens via
  `UI.px();` primitives floor their coordinates; clip rects and scissor use
  floored physical pixels.
- `render.lua` converts world/screen coordinates with `camera.zoom * UI.scale`
  and multiplies world-space radii and grid spacing by `UI.scale`. `camera.zoom`
  remains a logical zoom (HUD shows 42.0, not 84.0).
- Input callbacks receive physical pixels, matching hit rectangles directly.
- On platforms without FFI (or non-Windows), scale falls back to 1 and the
  same token system renders at 1440x900.

## Component recipes

### Buttons (`UI:button`)

| Variant | Use | Rest | Hover | Active/pressed |
| --- | --- | --- | --- | --- |
| `primary` | Run/Pause (the single primary action in the top bar) | action 600 fill, white text | action 700 | action 800 |
| `secondary` | Step, Fit, Wake/Sleep, inspect actions | white surface, border, text | surfaceHover + borderStrong | surfacePressed |
| `subtle` | Create actions, preset buttons inline | surfaceSubtle | surfaceHover + border | surfacePressed |
| `ghost` | Reset, Clear log, low-emphasis actions | no fill/border, secondary text | surfaceHover | surfacePressed |
| `danger` | Delete collider/trigger/body | dangerBg + dangerBorder + dangerText | danger fill + white text | danger 700 |
| `segment` | Mutually exclusive tools/presets/shape modes | transparent, secondary text | surface tint | active gets borderStrong + actionText + 2 px underline |
| `tab` | Right-panel tabs | transparent | surfaceHover | active gets actionText + 2 px underline |
| `list` | Body/collider/trigger list rows | transparent, text | surfaceHover | active gets actionSubtle fill + actionText + 3 px left bar |

Disabled buttons use `disabledBg`, `disabledBorder` and `textDisabled` and do
not register hit actions. Labels are fitted with `UI:fitText` (`...`) rather
than overflowing; compact padding keeps all four right tabs unclipped.

### Fields (`UI:field` / `UI:fieldRow`)

- Stacked label (12 px, secondary) above a 28 px inset field (or inline label
  plus field on the same row).
- Rest: `surfaceSubtle` fill with `border` hairline; hover: white/surfaceHover
  with stronger border; active: 2 px `borderFocus` border plus a `focusRing`
  outer ring, blinking caret and trailing truncation for long values.
- Interaction contract: clicking a field commits the previously active field
  only if it is a *different* field; clicking the already-active field keeps
  it active with its current text (double-click safe). Clicking another
  control or the viewport commits once. `Enter`/`Tab` commit, `Escape` cancels.
  `UI:addHit` carries `isField` and `cursor` so `App:mousepressed` can make this
  decision without dereferencing a nil `activeField`.

### Switches (`UI:toggle`)

Rows are 26 px high; the track is 34x18 logical px with a 14 px white knob
that slides left/right. Checked uses action fill with the knob on the right;
unchecked uses neutral 300 with the knob on the left, so state is readable
without colour. Label is 12 px on compact grids and normal weight otherwise.

### Empty states (`UI:emptyState`)

Compact cards show a small blue icon tile, a 16 px title, a wrapped 12 px
description in muted text, subtle fill and 10 px corners. The inspector uses
a larger card plus QUICK TIPS and SHORTCUTS lists; every list explains what to
do instead of leaving blank space.

### Event log

Header with title, compact run counters (`Collisions a/b/c`, `Triggers a/b/c`)
and a ghost Clear log button. Every row prints a text level prefix (`ERR`,
`WARN`, `OK`, `INFO`, `LOG`) in its semantic colour followed by monospaced
text in secondary colour. Empty logs show a one-line explanation.

### Viewport and HUD

- Colliders: 1.5 logical px colour outline + 16% tint fill; sleeping bodies
  use muted colour and 8% fill; trigger overlap uses danger outline/fill.
- Triggers: dashed violet outline + 9% fill; active triggers gain 18% fill and
  a solid inner outline. Selected objects draw a 6 px halo, 2.5 px dark
  outline and four white corner handles on the world AABB.
- Body markers: static square, kinematic diamond, dynamic circle (outlined
  in white for contrast on fills), plus a rotation direction ray, selected
  halo ring, sleep `zZ` pill, CCD ring/swept box and velocity arrows.
- Contacts: filled active dots vs hollow idle dots, feature IDs shown on
  small white plates when the overlay is enabled, normals as green arrows.
- HUD card (top-left of the viewport): white surface, hairline border, soft
  shadow, status pill `Running`/`Paused`, FPS/physics/step readout and two
  metadata rows (`Bodies/Colliders/Triggers/Contacts/Awake`, `Tool/Camera/
  Zoom/time scale`). Fits the viewport at 1100x680 by fitting text.
- Help strip (bottom-left): white translucent plate listing the core mouse and
  keyboard shortcuts, fitted with ellipsis at narrow widths.

### Dense scenes

The renderer reads poses and bounds through `World.iterateBodyPoses` and
`World.iterateColliderBounds`. It still checks visible objects each frame. In each of the collider
and marker passes, it caches only the longest consecutive run of at least 256
eligible items. Colliders must be axis-aligned static rectangles with zero net
rotation. Static markers qualify when the velocity overlay is off. Items before
and after the run, triggers, handles and debug overlays keep their original order.

The first frame draws directly. A second matching frame builds the canvas.
Later frames can reuse it while geometry, IDs, order, appearance, selection,
overlaps, world and view match. A whole-pixel drag can reuse the original image
if the same items remain visible and the canvas still covers the viewport.
A fractional pan, zoom or edit redraws the affected layer immediately.

Each pass holds at most one window-sized canvas. Matching the projection keeps
subpixel line coverage consistent. Windows above 8,388,608 pixels use direct
drawing, limiting the two RGBA8 textures to 64 MiB combined. Smaller scenes
release the canvases. Allocation failure leaves the direct renderer active.
`app.renderStats.cachedColliders` and `cachedBodies` count items actually reused.

In the Playground process, `playground.lua` asks LuaJIT for up to 8,192 traces
and 8 MiB of machine code to reduce recompilation during dense collisions.
This is optional on runtimes without `jit.opt`. The engine file leaves compiler
settings to the host. The Debug switch and script instruction limits still apply.

## Audit resolutions (v0.10.2)

| Prior finding | Resolution |
| --- | --- |
| Blurry, tiny text (200% Windows DPI upscaling) | Process DPI awareness, scale-aware window/layout/fonts/viewport, physical-pixel fonts and floored coordinates |
| Low-contrast muted/dim text (2.5-3.9:1) | New neutral ramp, three verified text tiers, all >= 4.5:1 |
| Many competing primary fills / saturated buttons | One primary Run/Pause button; secondary/subtle/ghost/danger/segment variants |
| Ad-hoc colours, radii, spacing and 2-3 px radius inconsistency | Central semantic tokens and scales in `ui.lua`; panels/render use roles only |
| Selection and log state colour-only | Selection halo + outline + handles; list/tab bars; log text prefixes; shape-coded markers; status pill text; switch knob position |
| Missing empty states | Compact list/inspector empty states and log empty message |
| Truncated right tab label and clipped small-window controls | 8 px tab padding, scrollable panels with clip-aware hit testing, fitted HUD/help text; verified at 1100x680 |
| Double-click / re-click active field crash | `UI:addHit` preserves `isField`; field activation reads previous text defensively; regression in selftest and real mouse test |

## Files

| File | Responsibility |
| --- | --- |
| `dpi.lua`, `conf.lua` | DPI awareness, logical-to-physical scale, window sizing/minimums |
| `ui.lua` | Palette/ramps, semantic and viewport tokens, fonts, primitives and widgets |
| `layout.lua` | Physical-pixel regions derived from logical constants |
| `panels.lua` | Top bar, left worlds/presets/create/lists, right inspector/world/debug/theme/save, event log |
| `render.lua`, `staticlayer.lua` | World drawing, ordered static layers, overlays, selection handles, HUD/help strip |
| `playground.lua` | Application state, input handling, presets, tools/forces, script host, layers, serialization slots |
| `layers.lua`, `scripts.lua` | Layer collision matrix persistence; sandboxed script runtime, storage and editor support |
| `scripts/` | Bundled sample scripts (`kinematic_patrol`, `event_logger`, `custom_draw`) |
| `json.lua`, `theme.lua` | Pure-Lua JSON encode/decode, validated light/dark theme loading/export, theme typography |
| `i18n.lua`, `locale/*.json` | Bundled English and Simplified Chinese interface catalogs |
| `fonts.lua`, `fonts/` | Font discovery from `.ttf`/`.otf`, bundled Noto Sans SC font + OFL license |
| `savedir.lua` | Configurable save root, path validation, writability probes, atomic-write fallback, config |
| `icons.lua`, `assets/` | Vector icons and app icon |
| `selftest.lua`, `smoke.lua` | Automated LOVE checks; selftest 2771 checks across standard/minified pure-Lua builds |

## Verification

Use [isolated Playground checks](../docs/CODING_STYLE.md#isolated-playground-checks)
for both builds. The Save suite deletes slots. Give each run fresh storage.

Manual verification in v0.10.2 used real Win32 mouse/keyboard input on the
live window: selecting colliders and bodies from the viewport/list, dragging
a body to topple the stack, double-clicking `Position X` and committing a new
value with Enter, clicking Reset and Pause, switching to the World tab, and
checking screenshots at 1440x900 and 1100x680 on a 200% DPI display.

In v0.10.3 the live window was additionally verified in English and Simplified
Chinese (all panels, HUD, log prefixes and bundled CJK glyphs), the dark theme
switched from the Theme tab, the real keyboard shortcuts S/R/Delete checked
while paused, and the new top bar / five-tab layout inspected at 1440x900 and
1100x680. Automated selftest covers the new theme, locale, icon, naming,
session and debug-material behaviour on both builds.

In v0.10.4 the live window was verified at default and 1.4 global UI scale
(compact top bar, larger 16 px body text, fonts and vector icons); the
Bounce preset rebound was checked in selftest, and real-window `--save-dir`
startup was verified to create the chosen root. Automated selftest covers
font scanning, theme typography, live scaling, save-root redirection,
slot/bulk deletion and corruption fallbacks on both builds.

## v0.11.2 joint editor, folder actions and app icon

- **Joint list and inspector.** Joints join the left object list with the same type filter chips, search and custom naming as bodies/colliders/triggers. Viewport picking prefers joints at their anchor segment/midpoint. The Inspector exposes read-only connection values (Body 1/2, Anchor 1/2), `collideConnected`, Distance min/max length, Revolute angle limits and motor (max torque), Prismatic axis/translation/limits/motor (max force), and Delete Joint. Selected joints render even when the debug overlay is off.
- **Folder actions.** `platform.lua` centralizes opening directories: create the directory recursively (`Savedir.ensureDirectory`), then use Win32 Unicode `ShellExecuteW` on Windows (fallback `open`/`xdg-open`). Opening `scripts/` no longer creates a `.keep` marker. Errors are logged with localized messages.
- **Packaging.** `pe_icon.py` embeds the 16–256 px icon set into the fused LOVE executable before the `.love` archive is appended. The generated `dist/TinyLuaPhysics2D-Playground-win64/` folder is git-ignored; the versioned ZIP is the tracked release artifact.
- **Verification.** LOVE smoke 45 / selftest 1946 for standard, minified and packaged `.love`; fused executable smoke/selftest; icon resources checked with pefile and by extracting the associated icon.

## v0.11.4 large-world performance tracking

The engine tracks Dynamic and Kinematic bodies, shaped Static colliders, boundary-hit bodies, dirty colliders and active broadphase colliders in maintained lists instead of scanning every body/collider each substep. The Playground needs no UI changes for this release; its Performance preset benefits directly. Verification: engine suite 5130 tests across 30 files; LOVE smoke 45 + selftest 2057 both builds and packaged builds.

## v0.11.3 point/line shapes, performance preset and wake propagation

- **Point/Line shapes.** Shape sections offer None/Circle/Rect/Poly/Point/Line in a two-row grid. Point renders as a dot with a crosshair; Line renders as a segment with endpoint handles, and the Inspector edits `line_x1`, `line_y1`, `line_x2`, `line_y2` in collider-local coordinates. Picking computes point distance and segment distance with screen-space tolerances.
- **Performance preset.** 10,000 static bodies in a 100×100 grid and 240 dynamic bodies; viewport culling uses `app.renderBounds` for colliders, triggers, debug AABBs, material labels and body markers, and the renderer records `app.renderStats`. Left object lists are virtualized to visible rows using `app.listVirtualStats`; list and stat refresh is throttled during simulation. Event logging can be quieted while counts still increment.
- **Wake propagation.** Collider geometry changes (shape, local pose, owner rebind) wake Dynamic bodies in the old/new AABB plus contact/joint islands before resetting contacts. Trigger edits do not wake bodies.
- **Folder actions.** `platform.lua` loads `shell32` and `kernel32` with `ffi.load` and resolves symbols before any open action, with an explorer fallback.
- **Verification.** LOVE smoke 45 / selftest 2057 for standard, minified, packaged `.love` and fused executable; engine suite 5130 tests (30 files).


## v0.12.0 grid shapes, sleep events and the performance monitor

- **HUD** — the redundant speed multiplier is removed; **Awake** counts only Dynamic bodies (Static/Kinematic always report awake in the engine but are not shown as awake); a fourth row shows the mouse world position, or `Mouse --` when the pointer is outside the viewport. The HUD width is responsive (`min(px(580), viewport width)`).
- **Performance Monitor overlay** (`performance.lua`) — a dedicated full-screen overlay opened from the left-panel **Monitor** button or the Debug tab. Four large line charts show Script callbacks, Engine physics, Frame total and Lua memory KB (from `collectgarbage("count")`, never forced GC) with current/avg/max values, 240-sample ring buffers, and localized Clear/Pause/Close buttons. The overlay runs the same theme tokens as the rest of the window and blocks scene input while open.
- **Tool Strength** — the Inspector top section exposes Push X/Y, Torque, drag spring/damping and spin spring/damping fields. Hold-to-apply buttons, arrow-key forces and the Push/Torque drag tools all read the same `app.forceSettings` values, so strength is editable live without recompiling constants.
- **Grid shape UI** — the Shape section has None/Circle/Rect/Poly/Point/Line/Grid in a three-column grid; Grid rows show width, height, rows, cols and a comma-separated cells field (row-major, top row first). Solid cells render as filled cell quads; triggers render dashed cells; picking tests the cell under the pointer; the Scale tool scales the footprint. The **Grid** preset demonstrates holes, ledges and stacked bodies.
- **Body summary** — selecting a collider, trigger or joint shows a read-only **BODY INFO** section under the editable properties: belonging body, type, combined material summary, mass, angular mass, linear/angular drag, collider IDs, trigger IDs, joint IDs, force, torque, sleep time and awake state. Static/Kinematic notes explain that Static teleports on tool drags while Kinematic writes velocity/angular velocity and pushes Dynamic bodies.
- **Sleep-aware events** — the Debug tab exposes a **Stay events while sleeping** toggle (calls `World.setSleepingStayEvents`). Default stay callbacks skip pairs with no awake Dynamic body; begin/end still fire and resume stay after wake without a duplicate begin. `scripts/sleep_watch.lua` demonstrates polling sleeping bodies in `update` and drawing badges in `render`.
- **Verification** — LOVE smoke 45 / selftest 2314 for standard, minified and packaged builds; engine suite 5544 tests across 18 configurations and 33 files.

## v0.12.1 inspector linkage, userdata, custom presets and monitor overlay

- **Inspector structure.** Tool Strength is followed by a divider, then the selected object section, then a divider and the linked belonging-body section with its editable fields, then a divider and the read-only **BODY INFO** summary. Collider, trigger and joint inspectors reuse `drawBodyEditor` with hit prefixes (`linked_`, `linked1_`, `linked2_`); selected body fields keep their original hit names. Material properties are listed per unique material (density, restitution, friction values, combine rule, linear/angular drag) in wrapped rows.
- **Double-click locate.** Single click selection keeps the right panel scroll offset. `App:clickSelect` detects a second click on the same object within 0.4 s, selects, centers the camera with `App:locateObject` and resets the Inspector scroll. List rows and viewport picks share this path.
- **Draggable scrollbars.** `drawScrollbar` adds a `scroll` hit (target, track/thumb geometry, current/max scroll). Pressing outside the thumb jumps to that position; dragging updates the scroll value through `App:setScrollValue` on mouse move until release. Left, right, layer-matrix and script-editor scrollbars use this component.
- **Userdata fields.** Each object has a Name field (48-character cap) and a Userdata source field. The source must begin with `return` and evaluate to a table inside a sandbox with only safe base/math/string/table/utf8 helpers (no os/io/love/TLP2D/require/load/debug), with an instruction budget and LuaJIT JIT disabled for the chunk. Scripts receive deep copies through `world.get<Kind>Name` / `world.get<Kind>UserData`; mutating the copy never changes stored data. Slots and custom presets persist raw sources.
- **Custom preset panel and store.** The Presets list shows built-ins and custom entries; below it are Preset name, Preset description, Save preset and Delete preset (enabled only for custom presets). `presetstore.lua` validates id/name/description/snapshot sections/camera/settings/scripts and caps files at 8 MB. `App:applyCustomPreset` validates the full snapshot in a fresh engine module (registries, world deserialize, userdata, script existence) before committing; errors leave the live world untouched. Built-ins can never be overwritten or deleted.
- **Performance overlay.** `performance.lua` draws a dimmed scrim plus centered rounded panel over the editor (never an opaque replacement page). Six cards use Ms/MB units: Script callbacks, Engine physics, Frame total, Lua memory (MB), Allocation delta (MB/frame) and GC reclaimed (MB/s). Summary strip shows FPS, engine average/share, peak memory, GC reclaimed, GC events and uptime. Memory values convert `collectgarbage("count")` KB to MB; GC is never forced.
- **Engine allocation changes and CCD.** SpatialHashMap stores cells in nested integer tables with recycled buckets; dirty collider lists swap between two buffers. CCD geometry support covers Point, Line and Grid via support/axis-separation distance clauses. Performance preset now sleeps by default.
- **Verification.** LOVE smoke 45 / selftest 2314 for standard, minified, packaged and fused builds; engine suite 5544 tests across 18 configurations and 33 files.

## v0.13.0 left tabs, profile, 8-chart monitor and bold headings

- **HUD**: row 3 is only `Camera (x, y)  |  Zoom z`; row 4 is `Mouse (x, y)` or `Mouse --`. Awake counts Dynamic bodies only.
- **Left panel tabs**: Worlds / Presets / Objects (`left_tab_worlds`, `left_tab_presets`, `left_tab_objects`) own independent scroll offsets (`leftScrollTabs`). The Script editor button lives in the World tab (`scripts_open`); the Performance Monitor button lives in the Debug tab (`perf_open_debug`).
- **Tool naming**: the Push tool is displayed as **Drag** (Chinese 拖拽) while its internal tool id remains `push`. The Performance preset displays as **Perf Test** (内部键仍为 `Performance`); custom preset names reject built-in ids and every localized display label.
- **Performance Monitor**: dimmed in-page overlay with 8 charts (script callbacks, engine physics, frame total, FPS, Lua memory MB, memory delta MB/frame, engine allocation MB/frame, GC-reclaimed MB/s), a Min/Avg/Max/All curve selector, a sampling interval field (`perf_sample_ms`, 0 = every frame; >0 = time-based sampling, intermediate frames discarded), a summary strip with engine allocation, and MB units everywhere. Axis labels use `~` as the range separator. GC is observed via `collectgarbage("count")`, never forced.
- **Profile config**: `profile.json` is a separate file from `playground_settings.json` (save directory / UI scale) and slot files. It stores enabled/engine/language/themeId/font/tool/rightTab/leftTab/objectFilter/debug/toolStrength/timeScale/activeSessionName/activeSessionIndex/sessions/performance. Autosave runs every 60 s and on exit; the Save tab **PROFILE** section has enable/disable, Save, Load and Clear controls. Invalid or corrupt files are rejected safely.
- **Defaults and typography**: **Reset tool defaults** (Inspector), **Reset solver defaults** (World) and **Reset debug defaults** (Debug) restore `App.TOOL_DEFAULTS`, `App.SOLVER_DEFAULTS` and `App.DEBUG_DEFAULTS`. Title/subtitle/heading and BODY INFO headings use Noto Sans SC Bold via `Fonts.boldFor` / `UI:reloadFonts`; bold headings and dividers separate Tool Strength, the selected object, the linked body and BODY INFO.
- **Localization and docs**: Script editor toolbar labels (Reload, Unload, Mount, New script, Open scripts folder, Scripts) are catalog entries; hints recommend VS Code or another external editor. Older highlights live in `CHANGELOG.md` / `CHANGELOG_ZhCn.md`; the script editor/API guide is `SCRIPTING.md` / `SCRIPTING_ZhCn.md`.
- **Verification** — LOVE smoke 45 / selftest 2548 for standard, minified and packaged builds; engine suite 5544 tests across 18 configurations and 33 files.


## v0.14.0 Select-first toolbar, Raycast preset, joint creator and Clone Body

- **Toolbar order and default.** The top bar lists Select, Move, Rotate, Scale, Drag, Torque. Select is the default tool in `App.new`, profile defaults and reset paths; key `V` selects it. Select click-only styling keeps the cursor and viewport clean, while Move/Rotate/Scale drag bodies and Drag/Torque apply spring-damper forces. Tool Strength stays conditional (Drag spring/damping, Torque spin spring/damping).
- **Preset isolation.** `App:loadPreset`, custom preset save/apply and profile/preset settings never read or write debug overlay flags; debug state belongs to the user/session/profile only.
- **Raycast preset.** New built-in `Raycast` preset (before `Perf Test`) contains a circular pillar, tilted box, Grid platform, kinematic probe, dynamic target and trigger. It auto-mounts the bundled `ray_sensors` script: nine rays per 0.5 s sweep, hit/miss lines and dots in the viewport, throttled summary logs. The script editor recommends VS Code or another external editor; full API in SCRIPTING.md.
- **Joint creator.** Objects tab collapsible panel with type segment, body slots/pick buttons, anchor fields, collision toggle, limits, motor and axis fields, and Create joint. Validation mirrors `World.createJoint`; errors are logged and the draft survives failures.
- **Clone Body.** Selected body Actions adds Clone Body before Delete Body. It deep-copies pose, velocities, CCD, serializable flag, names/userdata and all colliders/triggers including local transforms, shapes, materials, masks and layer labels; joints are not copied and the clone is selected.
- **Grid-corner CCD feedback.** Exact cell-to-convex distance avoids false early hits at cell corners and TOI velocity projection removes the inward normal component, preventing stuck corners and unbounded speed. Raycasting uses a per-world workspace and reuses broadphase queries; steady-state calls avoid per-call tables on runtimes with collectgarbage.
- **Verification.** LOVE smoke 45 / selftest 2687 (native 2689) for standard, minified, native, packaged and fused builds; engine suite 5832 tests across 18 configurations and 36 files.


## v1.0.0 audit hardening and pure-Lua builds only

- The experimental native accelerator, its DLL/wrapper and the UI/CLI native build mode were removed. `engine.lua`, the top bar Build button, profiles and custom presets support only `standard` and `minified`.
- Legacy `profile.json` and custom presets with `engine = "native"` migrate to `standard`; unknown engine values are rejected.
- Verification: LOVE smoke 45 / selftest 2745 on standard and minified builds; engine suite 5922 tests across 18 configurations and 36 files.
- **Audit hardening:** UTF-8-safe field and script-editor editing (`utf8util.lua`); dirty-editor guards on close/switch/new/delete; script reload compiles the replacement before swapping (failures keep the old runtime); script sandbox removes `setmetatable`/`getmetatable` and protects budget errors; atomic slot writes with validation/rollback and corrupt-sidecar pre-checks before changing the live scene; duplicate session and clone body roll back on failure; profile lives under the active save root and reconciles live sessions; time-sampled Performance Monitor uses interval averages; trigger overlays and culling are cached per frame; held forces stop on pause/tool/selection/focus/delete; remaining dynamic logs are localized.

## v1.0.1 performance patch

- `Render.worldToScreen` / `screenToWorld` reuse the current frame's `Layout.compute` result (with a width/height check and fallback). `Layout.compute` now records `width` and `height` alongside `viewport`.
- Visible rectangle colliders use a direct scratch-buffer path (`drawWorldRectangle`); polygons reuse `Render.polygonScratch`; contact points are drawn from a reusable snapshot buffer via `World.getContactsInto(worldID, app.contactScratch)`.
- Playground event logging formats strings only when a session is not quiet; script dispatch returns before timing checks when no scripts are mounted; `App:refreshLists` caches body types for the awake counter and invalidates that cache after deserialize/restore.
- Verification: engine suite 5976 tests / 37 files / 18 configurations; LOVE smoke 45 / selftest 2745 on standard, minified, packaged `.love` and fused exe.


## v1.0.3 — Playground JIT switch

The Debug → Performance section exposes a **JIT compiler** switch (`jit_toggle`) when the runtime provides LuaJIT. It calls `jit.off()` / `jit.on()` immediately and flushes compiled traces. The state is persisted as `jitEnabled` in `profile.json` and applied when the profile loads. Runtimes without LuaJIT show an unavailable notice instead. No engine API or layout tokens changed in this release.

## v1.0.2 active-cache engine optimization

- **No UI changes.** Tabs, tools, profile, presets and selftests stay identical. The visible effect is in the Performance Monitor and Perf Test preset: asleep bodies, their contacts and their joints are retained in the scene but skipped by per-step physics work.
- **What changes in the engine:** awake dynamic, moving kinematic and pending-force lists; per-collider contact adjacency; active/solve contact and joint record lists; event begin/end hooks; CCD broadphase candidate queries; solver early exits; and local AVL-style rebalancing in DynAABBTree.
- **Measured effect (Lupa LuaJIT 2.1, 60 Hz):** The tracked benchmark (10,000 sleepers plus a 10,000-collider static field) steps in about 0.005 ms; the v1.0.1 all-sleeping baseline was about 3.36 ms. With 10,000 sleepers, adding 20/100/300 awake boxes costs about 0.14/0.85/1.87 ms per step in that run (baseline 4.97/8.82/10.82 ms). The Perf Test preset shows the same reduction once its dynamics sleep or while only a few collide.
- **Verification:** LOVE smoke 45 / selftest 2745 on standard and minified builds, packaged and fused; engine suite 6192 tests across 18 configurations and 38 files.
