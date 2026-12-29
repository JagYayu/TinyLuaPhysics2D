# TinyLuaPhysics benchmarks

Generated: 2026-12-29T15:29:05+08:00
CPU: Intel(R) Core(TM) i5-10400F CPU @ 2.90GHz
Platform: Windows-10-10.0.19045-SP0 | Python 3.14.5 | Lupa 2.8
Engine SHA-256: 4829996a3f08dcd1d0d0334512f7319939f23dd70e14df51fd96d243ad885583

Command: `python tools/benchmark.py --runtime lua51 --runtime lua52 --runtime lua53 --runtime lua54 --runtime lua55 --runtime luajit20 --runtime luajit21 --runtime luau`

Times are Lua `os.clock()` CPU time inside each runtime process: Lua 5.1–5.5 and LuaJIT 2.0/2.1 are embedded through Lupa, and Luau runs in the `luau-web` WASM runtime inside Node.js. They are only comparable within one runtime on one machine. Peak drift/tilt are measured in a second deterministic run so metric collection does not pollute the timed run. Use these tables to compare solver iteration counts, body counts, broadphase modes and runtimes, not as absolute hardware scores. Results depend on the host CPU and the bundled runtime versions.
### Runtime `lua51` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 6.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 186.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 10.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 386.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 171.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 72.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 64.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1067 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1200 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1533 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1633 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2800 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3400 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3867 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4133 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5467 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.6133 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7133 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8200 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 9335.00 | 14.1439 | 0 | 356 | 0.01426 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7848 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7748 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7417 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 26.200 | 48.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1233 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3533 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5467 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.3233 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.8933 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.4400 | 72 | 0.01176 | yes |
| hybrid | 3.3000 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6523 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9750 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.4250 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 14.4000 | yes |


### Runtime `lua52` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 172.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 9.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 10.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 317.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 164.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 61.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 61.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1033 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1200 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1367 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1567 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2733 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3100 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3767 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4833 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5867 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.6400 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7533 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8667 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 8687.00 | 13.1621 | 0 | 356 | 0.01426 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7020 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.6556 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7086 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 25.500 | 46.000 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1233 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3500 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5233 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.2633 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.7167 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.6467 | 72 | 0.01176 | yes |
| hybrid | 3.3133 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6556 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.8917 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 5.1083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 15.2333 | yes |


### Runtime `lua53` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 153.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 8.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 291.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 143.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 56.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 58.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1033 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1167 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1500 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1700 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2500 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3033 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3600 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4133 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.4933 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.5567 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7267 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.7500 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 7493.00 | 11.3530 | 0 | 356 | 0.01426 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6424 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5993 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.6589 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 27.700 | 54.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1100 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3067 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4833 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.1267 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.5033 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.7233 | 72 | 0.01176 | yes |
| hybrid | 3.1100 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.5828 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9167 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.1167 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 13.9833 | yes |


### Runtime `lua54` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 1.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 1.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 124.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 7.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 6.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 239.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 120.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 43.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 47.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0800 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0867 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1067 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1133 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1900 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2200 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2500 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2833 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.3633 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.4133 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.4767 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.5733 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 6135.00 | 9.2955 | 0 | 356 | 0.01426 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5331 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.4834 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5298 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 25.700 | 48.400 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1000 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2800 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4100 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.0467 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.1967 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.0600 | 72 | 0.01176 | yes |
| hybrid | 2.0133 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.5232 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0100 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0100 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.6000 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.1500 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 11.8500 | yes |


### Runtime `lua55` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 139.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 8.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 7.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 244.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 128.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 59.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 61.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0933 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1100 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1333 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1533 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3000 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3000 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3033 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3600 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5000 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.6833 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.6067 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8000 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 7326.00 | 11.1000 | 0 | 356 | 0.01426 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6391 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5232 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.6755 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 35.000 | 64.600 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1333 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3600 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.6133 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.3133 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.6967 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.5100 | 72 | 0.01176 | yes |
| hybrid | 2.4200 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.5364 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.7167 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.6750 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 12.4333 | yes |


### Runtime `luajit20` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 15.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 96.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 4.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 2.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 216.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 93.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 53.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 19.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0300 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0300 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0367 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0433 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1733 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0967 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0967 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.1067 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.2433 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.3333 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1700 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.3167 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 11168.00 | 16.9212 | 0 | 356 | 0.01426 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.4768 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1821 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.3709 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 14.300 | 22.600 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0333 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1967 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.8233 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.4533 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.6200 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.9867 | 72 | 0.01176 | yes |
| hybrid | 0.7167 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4868 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0100 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.1833 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 2.6833 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 2.5833 | yes |


### Runtime `luajit21` — TLP2D 1.1.0, serializer `LJBuffer`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 12.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 54.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 4.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 5.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 3.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 147.00 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 46.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 17.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 17.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0733 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0267 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0333 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0400 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0800 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0767 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.1000 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.1033 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.1467 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.1433 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1833 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.2300 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 6069.00 | 9.1955 | 0 | 356 | 0.01426 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2384 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.2185 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.1887 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 103917 | 0.500 | 5.300 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0367 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1700 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.1733 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.3000 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.3000 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.5167 | 72 | 0.01176 | yes |
| hybrid | 0.5933 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.1954 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.4583 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 1.0000 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 2.8000 | yes |


### Runtime `luau` — TLP2D 1.1.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 5.04 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.65 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.50 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.59 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 263.13 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 12.69 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 10.26 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 12.08 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 389.48 | 15.61093 | 4.61661 | 0.01030 | 7 | yes |
| 10 | 4 | 259 | 200.56 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 104.03 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 73.43 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1339 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1632 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1555 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.2251 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.4308 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3936 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3982 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4597 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.6495 | 1.98901 | 0.05176 | 0.02693 | 10 | yes |
| 10 | 4 | 0.7140 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7996 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8656 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 10649.75 | 16.1360 | 0 | 356 | 0.01426 | 0.00000 | 0.0053 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7980 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8392 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.9171 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 28.886 | 52.024 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1969 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.5472 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.7579 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.7018 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.1064 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.9013 | 72 | 0.01176 | yes |
| hybrid | 4.2982 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.8948 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0082 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0049 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 1.1167 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 5.0878 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 16.8317 | yes |

