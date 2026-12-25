# TinyLuaPhysics2DNative

Native C++17 accelerator for TinyLuaPhysics2D, loaded through LuaJIT FFI.

## What is native in v0.13.0

The public Lua engine keeps its full API, serialization format and callbacks. The
`TinyLuaPhysics2DNative.dll` library provides native implementations of:

- Spatial hash grid (insert, update, remove, resize, cell-candidate queries).
- Circle-circle, circle-AABB and convex SAT collision kernels, plus AABB pair sweep.
- Native metadata through `TLP2D.Native` (`available`, `version`, `dll`, kernels, grid).

The World loop, constraints, solver orchestration, serialization and script
callbacks still run in Lua in this release; the native library is an opt-in
accelerator surface, not a full C++ rewrite of World.step. Runtimes without
LuaJIT FFI fall back to the standard Lua engine when `native` is requested.

## Build

Open a Visual Studio x64 developer prompt (or edit the vcvars path in the batch
file) and run `native\build_msvc.bat`. Output is `dist\TinyLuaPhysics2DNative.dll`.
The script uses MSVC 14.51 / C++17 / /O2 and also passes with newer MSVC toolsets.

## Lua usage

```lua
local Native = assert(loadfile("dist/TinyLuaPhysics2DNative.lua"))()
local depth, nx, ny = Native.collideCircleCircle(0, 0, 2, 3, 0, 2)
local grid = Native.newGrid(10)
grid:insert(1, -5, -5, 5, 5)
local ids = grid:query(-2, -2, 2, 2) -- candidates from overlapping cells
```

In LOVE Playground choose `--engine=native` (or cycle Build to native). The DLL
is looked up beside the wrapper/exe, in `dist/`, or via `TLP_NATIVE_DLL`.

## Tests

```sh
python .tools/dev/tests/run_tests.py --runtime luajit21 --test native
```

Kernel parity tests compare native circle-circle and grid queries with the Lua
implementations. Native acceleration requires LuaJIT; other runtimes skip the
native kernels and still pass the suite.
