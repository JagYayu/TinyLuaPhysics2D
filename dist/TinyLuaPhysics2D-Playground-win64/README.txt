TinyLuaPhysics2D Physics Playground v0.11.1 (Windows 64-bit, standalone)
=====================================================================

Double-click TinyLuaPhysics2D-Playground.exe to start. LOVE 11.5 is bundled;
no separate LOVE installation is required.

The same folder also contains the standard/minified TinyLuaPhysics2D engine inside
the executable archive. The engine source files remain in the repository dist/ folder:
  dist/TinyLuaPhysics2D.lua
  dist/TinyLuaPhysics2DMinified.lua

Save directory
--------------
By default saves, themes, scripts and playground_settings.json live in:
  %APPDATA%\LOVE\TinyLuaPhysicsPlayground
Use the Save tab to redirect, reset or open the save folder. You can also launch with:
  TinyLuaPhysics2D-Playground.exe --save-dir=C:\path\to\folder

Tools and shortcuts
-------------------
Move / Rotate / Push / Torque / Scale tools are in the top bar (M / E / P / H / X).
Hold the force buttons in the Inspector, or hold arrow keys / [ ] while a dynamic body
is selected. Space pauses, S steps one frame, R resets the preset, F fits the view,
G toggles the grid, Esc deselects, Delete deletes the selection.

Scripts
-------
Open the Script editor in the left panel. Scripts live under scripts/ in the active
save directory and are sandboxed: they call world.* and draw.* callbacks (update, render,
colliderBegin/Stay/End, triggerBegin/Stay/End) and cannot access TLP2D, os, io or debug.
For larger edits, use VS Code or another external editor and reload the script.

Layers
------
Open World -> Layers & collision matrix to add custom layers and choose which layers
collide with each other. Objects can pick their layer in the Inspector.

Source: https://github.com/JagYayu/TinyLuaPhysics2D
License: WTFPL (see LICENSE). LOVE 11.5 is distributed under the zlib license (LOVE-license.txt).
