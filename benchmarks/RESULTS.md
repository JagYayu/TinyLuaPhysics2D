# TinyLuaPhysics benchmarks

Generated: 2026-12-23T13:50:51+08:00
CPU: Intel Core i5-10400F

Command: `python .tools/dev/tools/benchmark.py --runtime lua51 --runtime lua52 --runtime lua53 --runtime lua54 --runtime lua55 --runtime luajit20 --runtime luajit21 --runtime luau`

Times are Lua `os.clock()` CPU time inside each runtime process: Lua 5.1–5.5 and LuaJIT 2.0/2.1 are embedded through Lupa 2.8, and Luau runs in the `luau-web` WASM runtime inside Node.js. They are only comparable within one runtime on one machine. Peak drift/tilt are measured in a second deterministic run so metric collection does not pollute the timed run. Use these tables to compare solver iteration counts, body counts, broadphase modes and runtimes, not as absolute hardware scores. Results depend on the host CPU (default label `Intel Core i5-10400F`) and the bundled runtime versions.
### Runtime `lua51` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 178.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 10.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 10.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 13.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 323.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 198.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 70.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 68.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1300 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1300 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1533 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1800 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3033 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3500 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3967 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4700 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.6533 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.7400 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7500 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8467 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 9187.00 | 13.9197 | 0 | 338 | 0.01524 | 0.00000 | 1.0700 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.8046 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.9702 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7914 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 30.300 | 57.100 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1333 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3333 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5367 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.6500 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.1833 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.3867 | 72 | 0.01176 | yes |
| hybrid | 3.3600 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.7185 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `lua52` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 174.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 15.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 12.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 14.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 316.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 177.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 69.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 65.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1167 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1333 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1567 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1733 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3333 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3467 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.4033 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4767 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.6067 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.7133 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.8200 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.9733 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 10163.00 | 15.3985 | 0 | 338 | 0.01524 | 0.00000 | 1.2833 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.8278 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 1.0364 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.8675 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 29.000 | 56.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1467 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3433 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5300 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.6000 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.2567 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.6200 | 72 | 0.01176 | yes |
| hybrid | 3.9100 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.8212 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `lua53` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 3.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 4.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 159.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 9.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 7.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 274.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 158.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 65.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 66.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1100 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1367 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1467 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1900 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2867 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2967 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3433 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3867 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5033 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.5733 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.6800 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.7967 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 8424.00 | 12.7636 | 0 | 338 | 0.01524 | 0.00000 | 0.7400 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6954 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8377 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.6987 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 27.500 | 54.800 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1200 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2767 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4333 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.3067 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.9600 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.2167 | 72 | 0.01176 | yes |
| hybrid | 3.2000 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6523 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `lua54` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 125.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 6.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 6.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 7.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 255.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 140.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 51.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 49.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0967 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1000 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1167 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1400 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1933 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2600 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3233 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3133 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.4333 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.5067 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5667 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.6267 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 5920.00 | 8.9697 | 0 | 338 | 0.01524 | 0.00000 | 0.6667 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5795 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7020 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5430 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 26.900 | 51.400 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1033 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2200 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.3400 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.0167 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.5633 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.3967 | 72 | 0.01176 | yes |
| hybrid | 2.4433 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4702 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `lua55` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 2.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 131.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 8.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 8.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 8.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 211.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 117.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 44.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 45.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0933 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1033 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1133 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1267 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2100 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2267 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2667 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3167 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.4533 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4567 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5667 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.6500 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 6283.00 | 9.5197 | 0 | 338 | 0.01524 | 0.00000 | 0.6567 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5530 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.6921 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5530 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 26.800 | 50.200 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0900 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2367 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.3500 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.9900 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.4100 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.1600 | 72 | 0.01176 | yes |
| hybrid | 2.1800 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4636 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `luajit20` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 9.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 35.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 4.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 3.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 4.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 162.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 55.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 18.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 11.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0267 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0233 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0400 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0367 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0767 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0467 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0600 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0733 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.2067 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1067 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1500 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.2733 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 10984.00 | 16.6424 | 0 | 338 | 0.01524 | 0.00000 | 0.1700 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.1921 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.2152 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.2748 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 12.300 | 20.700 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0267 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1100 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.0633 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.5700 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.2800 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 1.1600 | 72 | 0.01176 | yes |
| hybrid | 1.0800 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.2020 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `luajit21` — TLP2D 0.11.0, serializer `LJBuffer`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 9.00 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 6.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 4.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 67.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 5.00 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 4.00 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 4.00 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 94.00 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 29.00 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 12.00 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 15.00 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0333 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0233 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0367 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0367 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0633 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0600 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0700 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.1033 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.1167 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1300 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1700 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.1667 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 2075.00 | 3.1439 | 0 | 338 | 0.01524 | 0.00000 | 0.1833 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2285 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1589 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.1523 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 103897 | 0.600 | 6.200 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0167 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.0633 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.1233 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.2567 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.2833 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.4833 | 72 | 0.01176 | yes |
| hybrid | 0.5800 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.1291 | 0.000004 | 0.238 | 0.00000 | 0 | yes |


### Runtime `luau` — TLP2D 0.11.0, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 23 | 4.73 | 0.00348 | 0.00014 | 0.00856 | 0 | yes |
| 2 | 4 | 18 | 2.39 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 17 | 2.96 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 17 | 2.88 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 190.38 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 31 | 9.61 | 0.01526 | 0.00094 | 0.01184 | 0 | yes |
| 5 | 8 | 23 | 7.99 | 0.00793 | 0.00071 | 0.01214 | 0 | yes |
| 5 | 12 | 24 | 9.45 | 0.00708 | 0.00069 | 0.01220 | 0 | yes |
| 10 | 1 | >600 | 374.76 | 15.01864 | 5.37794 | 0.00811 | 1 | yes |
| 10 | 4 | 259 | 178.73 | 0.28679 | 0.00752 | 0.01779 | 0 | yes |
| 10 | 8 | 88 | 63.84 | 0.09121 | 0.00598 | 0.01743 | 0 | yes |
| 10 | 12 | 78 | 65.90 | 0.07160 | 0.00550 | 0.01740 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1101 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1402 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1579 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1625 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.3176 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3303 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3665 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4190 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5912 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.7442 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7844 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8494 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 8482.59 | 12.8524 | 0 | 338 | 0.01524 | 0.00000 | 0.8902 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7305 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8392 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7929 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98699 | 23.495 | 48.372 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1351 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3632 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5529 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.6290 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 2.3270 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.3888 | 72 | 0.01176 | yes |
| hybrid | 4.0029 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.7812 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

