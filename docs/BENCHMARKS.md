# TinyLuaPhysics2D Benchmark Results

Version: **1.0.3**  
**English** | [简体中文](BENCHMARKS_ZhCn.md) · [README](../README.md)

Benchmarks were generated on **2026-12-26T02:57:49+08:00** (Windows host, CPU **Intel Core i5-10400F**) by embedding Lua 5.1, 5.2, 5.3, 5.4, 5.5 and LuaJIT 2.0/2.1 through Lupa 2.8, plus Luau through the `luau-web` WASM runtime in Node.js. All timings are Lua `os.clock()` CPU time measured inside each runtime process. Use these numbers to compare solver iteration counts, body counts, broadphase modes and runtimes relative to each other on one machine — they are not absolute hardware scores. Deterministic simulation metrics (steps to sleep, drift, tilt, penetration depth, contact counts and serialized byte sizes) should match across runtimes for the same deterministic workload; the full tables are preserved below.

## Summary

- **Runtime comparison at 8 solver iterations.** Throughput is from the sleeping-disabled 10-box stack (302-step measurement); crowd values are the 160-body bounded scene; the broadphase columns use the same 10-box stack in each mode; serialization is the 300-body snapshot:

| Runtime | Serializer | 10-box 8-iter ms/step | Crowd settle step | Crowd active ms/step | Crowd resting ms/step | Hybrid broadphase ms/step | Hash broadphase ms/step | Tree broadphase ms/step | CCD 8-body ms/step | Events off ms/step | Events on ms/step | Layer integer ms/step | Layer hybrid ms/step | Serialize ms | Deserialize ms | Buffer bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| lua51 | Default | 0.7167 | 780 | 13.4064 | 0.0067 | 0.7185 | 0.8477 | 0.7848 | 0.5833 | 1.4033 | 1.7733 | 3.0300 | 3.1533 | 25.100 | 48.700 | 98728 |
| lua52 | Default | 0.7033 | 780 | 11.8026 | 0.0067 | 0.7053 | 0.8113 | 0.7152 | 0.5733 | 1.2433 | 1.6500 | 2.8833 | 2.9100 | 24.500 | 43.700 | 98728 |
| lua53 | Default | 0.6767 | 780 | 11.2333 | 0.0033 | 0.6490 | 0.7252 | 0.6589 | 0.5200 | 1.1233 | 1.4767 | 2.6033 | 2.5967 | 24.100 | 42.600 | 98728 |
| lua54 | Default | 0.4867 | 780 | 7.9192 | 0.0033 | 0.4834 | 0.5728 | 0.4901 | 0.4133 | 0.8200 | 1.0767 | 1.8867 | 1.8933 | 21.000 | 37.800 | 98728 |
| lua55 | Default | 0.5067 | 780 | 8.2154 | 0.0033 | 0.5099 | 0.5828 | 0.5132 | 0.4200 | 0.8500 | 1.1300 | 1.9667 | 1.9833 | 21.300 | 37.900 | 98728 |
| luajit20 | Default | 0.3033 | 720 | 12.7431 | 0.0067 | 0.4570 | 0.1457 | 0.3013 | 0.1933 | 0.3367 | 0.5767 | 0.6233 | 0.4667 | 11.500 | 18.100 | 98728 |
| luajit21 | LJBuffer | 0.1800 | 780 | 4.7731 | 0.0000 | 0.2781 | 0.1490 | 0.1755 | 0.2300 | 0.3400 | 0.2967 | 0.5067 | 0.4767 | 0.500 | 3.500 | 103917 |
| luau | Default | 0.6999 | 720 | 9.3910 | 0.0046 | 0.6980 | 0.7469 | 0.7152 | 0.6099 | 1.2945 | 1.7633 | 2.9490 | 2.9444 | 20.326 | 38.768 | 98728 |

  In this run the lowest 10-box, 8-iteration throughput time is **0.1800 ms/step** on `luajit21`. Times are only comparable within one runtime on one machine.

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
- **Joints**: 20 dynamic bodies driven by 20 joints — 12 Distance pendulums (length 2, gravity -10, initial horizontal velocity 1), 4 motorized Revolute wheels (speed 2 rad/s, max torque 5) and 4 motorized Prismatic sliders (limits ±2, speed 1, max force 10) attached to fixed world anchors; sleeping disabled, default solver iterations (8), 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint drift over the timed run.
- **Active caches**: incremental awake/contact/joint caches (v1.0.2). Frictionless zero-drag boxes in zero gravity; static 20000x2 floor; sleeper rows are manually put to sleep; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. World.step at 60 Hz with 8/4 solver iterations. Sleeping cost stays flat as sleeper count grows; awake cost scales with awake bodies only; Awake sleepers must stay 0.
- Raw results were generated by the development benchmark harness; this document preserves the full per-runtime tables. CPU times are rounded/noisy at the 0.01 ms level in these Lua `os.clock` measurements, so focus on orders of magnitude and relative comparisons.

## Full results

### Runtime `lua51` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 178.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 14.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 9.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 10.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 287.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 205.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 61.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 68.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1067 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1267 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1400 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1600 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2800 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3133 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3633 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4100 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5367 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6133 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7167 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8267 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 10457.00 | 13.4064 | 0 | 341 | 0.01334 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7185 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8477 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7848 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 25.100 | 48.700 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1233 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3500 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5833 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.4033 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.7733 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.0300 | 72 | 0.01176 | yes |
| hybrid | 3.1533 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6325 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9417 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.4333 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 13.3000 | yes |

### Runtime `lua52` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 168.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 9.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 10.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 274.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 157.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 61.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 61.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1067 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1200 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1400 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1600 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2767 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3100 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3600 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4067 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5267 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6033 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7033 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8033 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 9206.00 | 11.8026 | 0 | 341 | 0.01334 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7053 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8113 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7152 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 24.500 | 43.700 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1167 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3267 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5733 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.2433 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.6500 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.8833 | 72 | 0.01176 | yes |
| hybrid | 2.9100 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6325 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9667 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 5.0083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 15.8000 | yes |

### Runtime `lua53` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 167.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 10.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 294.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 155.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 56.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 59.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1367 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1133 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1367 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1467 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2600 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2900 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3400 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3967 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5233 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.5733 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.6767 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8133 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 8762.00 | 11.2333 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6490 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7252 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.6589 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 24.100 | 42.600 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1033 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2933 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5200 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.1233 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.4767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.6033 | 72 | 0.01176 | yes |
| hybrid | 2.5967 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.5662 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.8917 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.9667 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 11.8500 | yes |

### Runtime `lua54` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 1.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 118.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 7.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 6.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 189.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 109.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 43.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 43.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0800 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0900 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1033 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1167 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1933 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2167 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2467 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2800 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3667 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4167 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.4867 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.5500 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 6177.00 | 7.9192 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.4834 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5728 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.4901 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 21.000 | 37.800 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0800 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2300 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4133 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.8200 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.0767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 1.8867 | 72 | 0.01176 | yes |
| hybrid | 1.8933 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4073 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.6250 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 2.8917 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 8.5833 | yes |

### Runtime `lua55` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 1.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 122.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 7.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 6.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 200.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 114.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 45.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 45.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0833 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0933 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1033 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1167 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2000 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2267 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2567 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2967 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3800 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4367 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5067 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.5800 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 6408.00 | 8.2154 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5099 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5828 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5132 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 21.300 | 37.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0833 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2367 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4200 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.8500 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.1300 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 1.9667 | 72 | 0.01176 | yes |
| hybrid | 1.9833 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4338 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0000 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.6500 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.0083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 8.9500 | yes |

### Runtime `luajit20` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 10.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 1.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 46.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 20.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 5.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 4.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 224.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 131.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 20.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 29.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1100 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0300 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0333 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0367 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0767 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0667 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.1333 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0933 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3633 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.2400 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.3033 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.4167 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 720 | 9175.00 | 12.7431 | 0 | 340 | 0.01299 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.4570 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1457 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.3013 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 11.500 | 18.100 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0200 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.0900 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.1933 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.3367 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.5767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.6233 | 72 | 0.01176 | yes |
| hybrid | 0.4667 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.1689 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0000 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.1500 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 0.7083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 2.2167 | yes |

### Runtime `luajit21` — TLP2D 1.0.3, serializer `LJBuffer`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 11.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 4.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 5.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 53.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 3.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 2.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 2.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 144.00 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 48.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 19.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 15.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0367 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0300 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0333 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0367 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0733 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0733 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0767 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0900 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.2800 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1567 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1800 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.3433 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 3723.00 | 4.7731 | 0 | 341 | 0.01334 | 0.00000 | 0.0000 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2781 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1490 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.1755 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 103917 | 0.500 | 3.500 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0367 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1300 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.2300 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.3400 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.2967 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.5067 | 72 | 0.01176 | yes |
| hybrid | 0.4767 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.2781 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.1417 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 0.8500 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 1.8667 | yes |

### Runtime `luau` — TLP2D 1.0.3, serializer `Default`

Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.45 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.38 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.53 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.93 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 199.33 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 10.39 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.61 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.81 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 302.83 | 17.28603 | 5.56031 | 0.00808 | 2 | yes |
| 10 | 4 | 259 | 162.92 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 60.83 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 59.46 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1074 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1220 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1363 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1524 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3053 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3291 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3675 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4037 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5651 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6273 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.6999 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.7770 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 720 | 6761.51 | 9.3910 | 0 | 356 | 0.01552 | 0.00000 | 0.0046 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6980 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7469 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7152 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 20.326 | 38.768 |

CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1286 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3644 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.6099 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.2945 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.7633 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ "BenchLayer33", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.9490 | 72 | 0.01176 | yes |
| hybrid | 2.9444 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6893 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0048 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 1.1067 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.8602 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 13.4558 | yes |
