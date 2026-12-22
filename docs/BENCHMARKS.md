# TinyLuaPhysics2D Benchmark Results

Version: **0.10.0**  
**English** | [简体中文](BENCHMARKS_ZhCn.md) · [README](../README.md)

Benchmarks were generated on **2026-12-22T21:33:28+08:00** (Windows host, CPU **Intel Core i5-10400F**) by embedding Lua 5.1, 5.2, 5.3, 5.4, 5.5 and LuaJIT 2.0/2.1 through Lupa 2.8, plus Luau through the `luau-web` WASM runtime in Node.js. All timings are Lua `os.clock()` CPU time measured inside each runtime process. Use these numbers to compare solver iteration counts, body counts, broadphase modes and runtimes relative to each other on one machine — they are not absolute hardware scores. Deterministic simulation metrics (steps to sleep, drift, tilt, penetration depth, contact counts and serialized byte sizes) should match across runtimes for the same deterministic workload; the full tables are preserved below.

## Summary

- **Runtime comparison at 8 solver iterations.** Throughput is from the sleeping-disabled 10-box stack (302-step measurement); crowd values are the 160-body bounded scene; the broadphase columns use the same 10-box stack in each mode; serialization is the 300-body snapshot:

| Runtime | Serializer | 10-box 8-iter ms/step | Crowd settle step | Crowd active ms/step | Crowd resting ms/step | Hybrid broadphase ms/step | Hash broadphase ms/step | Tree broadphase ms/step | CCD 8-body ms/step | Events off ms/step | Events on ms/step | Layer integer ms/step | Layer hybrid ms/step | Serialize ms | Deserialize ms | Buffer bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| lua51 | Default | 0.7933 | 660 | 14.2242 | 0.8700 | 0.8113 | 0.8411 | 0.8179 | 0.4433 | 1.3600 | 1.9033 | 3.3933 | 3.4833 | 24.700 | 50.100 | 98665 |
| lua52 | Default | 1.0633 | 660 | 12.7394 | 0.8967 | 0.7219 | 0.8940 | 0.7517 | 0.4567 | 1.3933 | 2.0267 | 3.1033 | 3.2100 | 28.400 | 51.200 | 98665 |
| lua53 | Default | 0.7500 | 660 | 11.9394 | 0.7800 | 0.6755 | 0.7914 | 0.7252 | 0.4133 | 1.1967 | 1.6700 | 2.7500 | 2.6233 | 29.800 | 52.900 | 98665 |
| lua54 | Default | 0.4933 | 660 | 9.9500 | 0.5633 | 0.5265 | 0.6954 | 0.5099 | 0.3533 | 0.9667 | 1.3967 | 2.1500 | 2.2667 | 25.300 | 49.900 | 98665 |
| lua55 | Default | 0.5133 | 660 | 9.3136 | 0.6433 | 0.5364 | 0.6424 | 0.5596 | 0.3367 | 1.0100 | 1.4633 | 2.5833 | 3.1733 | 24.000 | 45.800 | 98665 |
| luajit20 | Default | 0.1333 | 660 | 15.2197 | 0.1433 | 0.2053 | 0.1854 | 0.2351 | 0.1867 | 0.8133 | 1.6433 | 0.7467 | 0.7467 | 12.700 | 21.000 | 98665 |
| luajit21 | LJBuffer | 0.1667 | 660 | 2.9667 | 0.1500 | 0.2185 | 0.2053 | 0.1656 | 0.0433 | 0.2867 | 0.2667 | 0.4633 | 0.5333 | 0.400 | 5.500 | 103866 |
| luau | Default | 0.7524 | 660 | 12.2992 | 0.8914 | 0.7242 | 0.8308 | 0.7231 | 0.5063 | 1.4544 | 2.3786 | 3.8151 | 4.7785 | 22.409 | 48.973 | 98665 |

  In this run the lowest 10-box, 8-iteration throughput time is **0.1333 ms/step** on `luajit20`. Times are only comparable within one runtime on one machine.

- **Stack stability (10 boxes, 8 solver iterations, default settings).**

| Runtime | 10-box steps to sleep | 10-box peak drift | 10-box final max depth |
|---|---:|---:|---:|
| lua51 | 88 | 0.09121 | 0.01743 |
| lua52 | 88 | 0.09121 | 0.01743 |
| lua53 | 88 | 0.09121 | 0.01743 |
| lua54 | 88 | 0.09121 | 0.01743 |
| lua55 | 88 | 0.09121 | 0.01743 |
| luajit20 | 88 | 0.09121 | 0.01743 |
| luajit21 | 88 | 0.09121 | 0.01743 |
| luau | 88 | 0.09121 | 0.01743 |

## Methodology

- **Host**: Windows, CPU Intel Core i5-10400F; Lua 5.1–5.5 and LuaJIT 2.0/2.1 embedded through Lupa 2.8, Luau via `luau-web` WASM in Node.js. All runtimes ran on the same machine, so timings reflect this CPU and the bundled runtime versions. Luau timings come from a WASM runtime inside Node.js and are expected to be slower than native LuaJIT/Lua builds.
- **Stack stability**: a vertical stack of 2, 5 or 10 boxes (2×2 units, friction-enabled) drops/rests on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap; boxes use a friction-enabled benchmark material. Metrics are peak horizontal drift, peak tilt (radians), final maximum penetration depth, remaining awake bodies and finiteness. CPU time includes all simulation and the per-step sleep check. Solver iterations tested: 1, 4, 8 and 12.
- **Stack throughput**: same stacks with sleeping disabled, 302 steps per measurement (including 2 warm-up steps) at 60 Hz `World.step`; reports ms/step, final drift/tilt/depth, active contacts and finiteness.
- **Crowd**: 120 circles (r = 0.4) + 40 boxes (0.8×0.8) using `Wood`, falling onto a static floor inside a bounded 40×40 world, grid size 2, 8 solver iterations, sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap), followed by 300 additional steps to measure the resting cost.
- **Broadphase modes**: the 10-box, 8-iteration stack with sleeping disabled is measured in `hybrid` (default), `hash` and `tree` modes selected through `World.setBroadphase`; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`.
- **Serialization**: 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize`; deserialize time includes validation, broadphase rebuild and contact reset.
- **CCD**: 8 dynamic circles (r = 0.3) bouncing between two thin static walls (0.2×12) with restitution 1, friction 0 and zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`, comparing CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled. `Escaped bodies` counts circles whose center leaves the wall region (|x| > 4.2); without CCD the fast circles tunnel through the thin walls, so those rows measure the non-CCD fast path.
- **Events**: 36 dynamic circles (r = 0.35) falling through four wide static trigger rectangles (18×0.4) onto a floor, sleeping disabled, boundary ±12, grid size 2, 8 solver iterations, 302 steps per measurement (2 warm-up) at 60 Hz `World.step`; compares default no-op callbacks with counting callbacks on all six `TLP2D.Event` hooks. Callback totals cover the 300 timed steps.
- **Layer masks**: 72 dynamic circles (r = 0.4) settling on a static floor in a bounded ±15 world, sleeping disabled, grid size 2, 8 solver iterations, 302 steps per measurement (2 warm-up) at 60 Hz `World.step`; compares the integer-only fast bit path (`layerMask = 1`, before any string layer exists) with the hybrid path after registering 33 layers where every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`. The hybrid filter stays active for the rest of the process.
- Raw results were generated by the development benchmark harness; this document preserves the full per-runtime tables. CPU times are rounded/noisy at the 0.01 ms level in these Lua `os.clock` measurements, so focus on orders of magnitude and relative comparisons.

## Full results

### Runtime `lua51` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 171.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 12.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 283.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 161.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 78.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 69.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1100 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1233 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1400 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1600 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2567 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2933 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3600 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4233 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5233 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6200 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7933 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8767 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 9388.00 | 14.2242 | 0 | 338 | 0.01524 | 0.00000 | 0.8700 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.8113 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8411 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.8179 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 24.700 | 50.100 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1167 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2967 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4433 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.3600 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.9033 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.3933 | 72 | 0.01176 | yes |
| hybrid | 3.4833 | 72 | 0.01176 | yes |

### Runtime `lua52` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 164.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 10.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 11.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 12.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 278.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 207.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 73.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 69.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1233 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1600 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1600 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1900 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2800 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3167 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3667 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4600 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5733 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6667 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 1.0633 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 1.0767 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 8408.00 | 12.7394 | 0 | 338 | 0.01524 | 0.00000 | 0.8967 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7219 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8940 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7517 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 28.400 | 51.200 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1333 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3100 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4567 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.3933 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.0267 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.1033 | 72 | 0.01176 | yes |
| hybrid | 3.2100 | 72 | 0.01176 | yes |

### Runtime `lua53` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 143.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 8.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 7.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 8.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 245.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 148.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 69.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 62.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1033 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1500 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1333 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1567 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2533 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3200 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3433 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3767 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5233 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6733 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7500 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8033 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 7880.00 | 11.9394 | 0 | 338 | 0.01524 | 0.00000 | 0.7800 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6755 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7914 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7252 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 29.800 | 52.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1067 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2933 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4133 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.1967 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.6700 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.7500 | 72 | 0.01176 | yes |
| hybrid | 2.6233 | 72 | 0.01176 | yes |

### Runtime `lua54` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 112.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 7.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 6.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 6.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 192.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 111.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 42.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 43.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0933 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0933 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1067 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1167 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1800 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2033 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2400 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2767 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3600 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4233 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.4933 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.5700 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 6567.00 | 9.9500 | 0 | 338 | 0.01524 | 0.00000 | 0.5633 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5265 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.6954 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5099 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 25.300 | 49.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0767 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2167 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.3533 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.9667 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.3967 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.1500 | 72 | 0.01176 | yes |
| hybrid | 2.2667 | 72 | 0.01176 | yes |

### Runtime `lua55` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 121.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 6.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 5.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 8.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 215.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 122.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 46.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 46.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0833 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0933 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1067 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1267 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1833 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2133 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2467 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2933 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3767 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4433 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5133 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.6900 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 6147.00 | 9.3136 | 0 | 338 | 0.01524 | 0.00000 | 0.6433 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5364 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.6424 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5596 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 24.000 | 45.800 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0967 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2133 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.3367 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.0100 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.4633 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.5833 | 72 | 0.01176 | yes |
| hybrid | 3.1733 | 72 | 0.01176 | yes |

### Runtime `luajit20` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 7.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 6.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 1.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 94.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 2.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 5.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 2.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 159.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 55.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 44.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 17.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0700 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0300 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0300 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0333 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0767 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0600 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0667 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0800 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.1833 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1533 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1333 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.1500 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 10045.00 | 15.2197 | 0 | 338 | 0.01524 | 0.00000 | 0.1433 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2053 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1854 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.2351 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 12.700 | 21.000 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0233 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1167 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.1867 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.8133 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.6433 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.7467 | 72 | 0.01176 | yes |
| hybrid | 0.7467 | 72 | 0.01176 | yes |

### Runtime `luajit21` — TLP2D 0.10.0, serializer `LJBuffer`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 14.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 7.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 6.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 46.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 4.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 2.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 2.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 85.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 25.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 14.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 12.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0167 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0133 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0133 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0167 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0367 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0500 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0533 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0667 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.0800 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1100 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1667 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.1700 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 1958.00 | 2.9667 | 0 | 338 | 0.01524 | 0.00000 | 0.1500 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2185 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.2053 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.1656 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 103866 | 0.400 | 5.500 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0133 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.0467 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.0433 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.2867 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.2667 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.4633 | 72 | 0.01176 | yes |
| hybrid | 0.5333 | 72 | 0.01176 | yes |

### Runtime `luau` — TLP2D 0.10.0, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 4.79 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.42 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.92 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.18 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 183.64 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 13.82 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 9.01 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.68 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 337.82 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 192.76 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 67.68 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 69.56 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1307 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1287 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1611 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1781 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3408 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3101 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3906 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4417 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5969 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.8014 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7524 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8158 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 8117.45 | 12.2992 | 0 | 338 | 0.01524 | 0.00000 | 0.8914 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7242 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8308 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7231 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98665 | 22.409 | 48.973 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1270 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3609 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5063 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.4544 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.3786 | 7182 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.8151 | 72 | 0.01176 | yes |
| hybrid | 4.7785 | 72 | 0.01176 | yes |
