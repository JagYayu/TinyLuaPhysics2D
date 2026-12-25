# TinyLuaPhysics benchmarks

Generated: 2026-12-26T02:57:49+08:00
CPU: Intel Core i5-10400F

Command: `python tools/benchmark.py --runtime lua51 --runtime lua52 --runtime lua53 --runtime lua54 --runtime lua55 --runtime luajit20 --runtime luajit21 --runtime luau`

Times are Lua `os.clock()` CPU time inside each runtime process: Lua 5.1–5.5 and LuaJIT 2.0/2.1 are embedded through Lupa 2.8, and Luau runs in the `luau-web` WASM runtime inside Node.js. They are only comparable within one runtime on one machine. Peak drift/tilt are measured in a second deterministic run so metric collection does not pollute the timed run. Use these tables to compare solver iteration counts, body counts, broadphase modes and runtimes, not as absolute hardware scores. Results depend on the host CPU (default label `Intel Core i5-10400F`) and the bundled runtime versions.
### Runtime `lua51` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 10457.00 | 13.4064 | 0 | 341 | 0.01334 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7185 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8477 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7848 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 25.100 | 48.700 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1233 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3500 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5833 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.4033 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.7733 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 3.0300 | 72 | 0.01176 | yes |
| hybrid | 3.1533 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6325 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9417 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.4333 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 13.3000 | yes |


### Runtime `lua52` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 9206.00 | 11.8026 | 0 | 341 | 0.01334 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.7053 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.8113 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7152 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 24.500 | 43.700 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1167 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3267 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5733 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.2433 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.6500 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.8833 | 72 | 0.01176 | yes |
| hybrid | 2.9100 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6325 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.9667 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 5.0083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 15.8000 | yes |


### Runtime `lua53` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 8762.00 | 11.2333 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6490 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7252 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.6589 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 24.100 | 42.600 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1033 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2933 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.5200 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.1233 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.4767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.6033 | 72 | 0.01176 | yes |
| hybrid | 2.5967 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.5662 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.8917 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.9667 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 11.8500 | yes |


### Runtime `lua54` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 6177.00 | 7.9192 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.4834 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5728 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.4901 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 21.000 | 37.800 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0800 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2300 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4133 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.8200 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.0767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 1.8867 | 72 | 0.01176 | yes |
| hybrid | 1.8933 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4073 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.6250 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 2.8917 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 8.5833 | yes |


### Runtime `lua55` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 6408.00 | 8.2154 | 0 | 341 | 0.01334 | 0.00000 | 0.0033 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.5099 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.5828 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.5132 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 21.300 | 37.900 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0833 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.2367 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.4200 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.8500 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.1300 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 1.9667 | 72 | 0.01176 | yes |
| hybrid | 1.9833 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.4338 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0000 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.6500 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 3.0083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 8.9500 | yes |


### Runtime `luajit20` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 720 | 9175.00 | 12.7431 | 0 | 340 | 0.01299 | 0.00000 | 0.0067 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.4570 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1457 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.3013 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 11.500 | 18.100 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0200 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.0900 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.1933 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.3367 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.5767 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.6233 | 72 | 0.01176 | yes |
| hybrid | 0.4667 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.1689 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0033 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0000 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.1500 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 0.7083 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 2.2167 | yes |


### Runtime `luajit21` — TLP2D 1.0.2, serializer `LJBuffer`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 780 | 3723.00 | 4.7731 | 0 | 341 | 0.01334 | 0.00000 | 0.0000 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.2781 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.1490 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.1755 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 103917 | 0.500 | 3.500 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.0367 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.1300 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.2300 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 0.3400 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 0.2967 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 0.5067 | 72 | 0.01176 | yes |
| hybrid | 0.4767 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.2781 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0067 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 0.1417 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 0.8500 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 1.8667 | yes |


### Runtime `luau` — TLP2D 1.0.2, serializer `Default`

Stack stability — friction boxes on a floor, gravity -10, sleeping enabled, 60 Hz World.step, 600-step cap. Times include the per-step sleep check.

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

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), World.step at 60 Hz.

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

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in Wood material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz World.step. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 720 | 6761.51 | 9.3910 | 0 | 356 | 0.01552 | 0.00000 | 0.0046 | 0 | yes |

Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, World.setBroadphase set to each mode; 302 steps per measurement (2 warm-up), 60 Hz World.step. hybrid stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.

| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| hybrid | 0.6980 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| hash | 0.7469 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |
| tree | 0.7152 | 0.02349 | 0.00377 | 0.01739 | 10 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through World.serialize / World.deserialize (validation, broadphase rebuild and contact reset included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 98728 | 20.326 | 38.768 |

CCD — 8 dynamic circles (r=0.3) bouncing between two thin static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz World.step. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 circles CCD-enabled. Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.

| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |
|---:|---:|---:|---:|---:|---:|:---:|
| 0 | 8 | 0.1286 | 8 | 0 | 180.000 | yes |
| 4 | 8 | 0.3644 | 4 | 0 | 180.000 | yes |
| 8 | 8 | 0.6099 | 0 | 0 | 180.000 | yes |

Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The two rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six TLP2D.Event hooks (events enabled). Callback counts are totals over the 300 timed steps; the active row includes trigger broadphase queries and callback dispatch.

| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| disabled (no-op defaults) | 4 | 1.2945 | 0 | 0 | 36 | yes |
| enabled (counting) | 4 | 1.7633 | 7164 | 999 | 36 | yes |

Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. The integer row uses layerMask = 1 while no string layer exists (fast bit path, bit32/bit or pure-Lua fallback). The hybrid row runs after registering 33 layers; every collider uses the string-only mask { "BenchLayer33", BenchLayer33 = true }, so filtering goes through the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.

| Mask path | ms/step | Active contacts | Final max depth | Finite |
|---|---:|---:|---:|:---:|
| integer | 2.9490 | 72 | 0.01176 | yes |
| hybrid | 2.9444 | 72 | 0.01176 | yes |

Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz World.step. Max pendulum length error measures distance-joint position drift over the timed run.

| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 12 | 4 | 4 | 20 | 0.6893 | 0.000004 | 0.238 | 0.00000 | 0 | yes |

Active caches — v1.0.2 incremental awake/contact/joint caches. Boxes use a frictionless, zero-drag material in zero gravity. The floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody. The 10k-sleeper scenarios include a 10,000-collider static field that never touches anything. Awake boxes move at 1 unit/s far from the sleepers. Scenario columns show requested awake dynamics and how many supposed sleepers woke up (must stay 0). Sleep per step should stay flat as the sleeper count grows; cost should grow with awake bodies, not with total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations.

| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |
|---|---:|---:|---:|---:|---:|:---:|
| all sleeping 1k | 1001 | 1000 | 0 | 0 | 0.0048 | yes |
| all sleeping 10k + 10k static | 10002 | 10000 | 0 | 0 | 0.0050 | yes |
| 10k sleeping + 20 awake | 10022 | 10000 | 20 | 0 | 1.1067 | yes |
| 10k sleeping + 100 awake | 10102 | 10000 | 100 | 0 | 4.8602 | yes |
| 10k sleeping + 300 awake | 10302 | 10000 | 300 | 0 | 13.4558 | yes |

