# TinyLuaPhysics2D Benchmark Results

Version: **0.5.2**  
**English** | [简体中文](BENCHMARKS_ZhCn.md) · [README](../README.md)

Benchmarks were generated on **2026-12-17T02:25:09+08:00** (Windows host, CPU **Intel Core i5-10400F**) by embedding Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0 and LuaJIT 2.1 through Lupa 2.8. All timings are Lua `os.clock()` CPU time measured inside the Lupa process. Use these numbers to compare solver iteration counts, body counts and runtimes relative to each other on one machine — they are not absolute hardware scores. Deterministic simulation metrics (steps to sleep, drift, tilt, penetration depth, contact counts and serialized byte sizes) were measured in a separate deterministic run and are identical across runtimes unless explicitly noted below.

## Summary

- **Stack stability (8 solver iterations, default settings).** Deterministic metrics are identical on all seven runtimes:

| Boxes | Steps to sleep | Peak drift | Peak tilt (rad) | Final max depth |
|---:|---:|---:|---:|---:|
| 2 | 32 | 0.00032 | 0.00010 | 0.00860 |
| 5 | 38 | 0.00793 | 0.00071 | 0.01183 |
| 10 | 276 | 0.09127 | 0.00598 | 0.01754 |

  One solver iteration is insufficient for stacks of 5 or 10 boxes (no sleep within the 600-step cap; the 10-box stack topples, with peak tilt about 5.32 rad). Four iterations is marginal: the 10-box stack sleeps at step 274 with peak drift 0.287 and peak tilt 0.00752 rad. Eight (default) and twelve iterations give stable stacks that sleep in 32–38 steps for 2/5 boxes and 276–403 steps for 10 boxes. Eight iterations provides the best balance in this test.

- **Runtime comparison at 8 solver iterations.** Throughput is from the sleeping-disabled 10-box stack (302-step measurement); crowd values are the 160-body bounded scene; serialization is the 300-body snapshot:

| Runtime | Serializer | 10-box 8-iter ms/step | Crowd settle step | Crowd active ms/step | Crowd resting ms/step | Crowd contacts | Serialize ms | Deserialize ms | Buffer bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lua51 | Default | 0.7067 | 480 | 10.2104 | 0.6533 | 341 | 13.700 | 25.000 | 48487 |
| lua52 | Default | 0.7467 | 480 | 11.0729 | 0.6667 | 341 | 14.400 | 25.500 | 48487 |
| lua53 | Default | 0.7000 | 480 | 10.2625 | 0.6300 | 341 | 14.700 | 23.800 | 48487 |
| lua54 | Default | 0.5200 | 480 | 7.9667 | 0.4767 | 341 | 15.200 | 24.500 | 48487 |
| lua55 | Default | 0.5233 | 480 | 7.6438 | 0.4000 | 341 | 13.100 | 21.300 | 48487 |
| luajit20 | Default | 0.1733 | 660 | 3.5621 | 0.1233 | 360 | 8.300 | 9.700 | 48487 |
| luajit21 | LJBuffer | 0.1200 | 480 | 3.2188 | 0.2167 | 341 | 0.400 | 2.000 | 58651 |

  LuaJIT 2.1 is the fastest runtime in these embedded runs (0.12 ms/step for the 10-box stack, 3.22 ms/step active in the crowd, 0.4 ms serialize / 2.0 ms deserialize with `LJBuffer`). Lua 5.4/5.5 and Lua 5.1–5.3 are in the 0.52–0.75 ms/step range for the 10-box stack. LuaJIT 2.0 runs with the `Default` serializer in this environment, and its crowd settles one chunk later (step 660, 360 contacts, max depth 0.01752) than all other runtimes (step 480, 341 contacts, max depth 0.01827). All 160 bodies are asleep at settlement and remain asleep after 300 additional steps, with resting crowd cost dropping to 0.12–0.67 ms/step.

- **Serialization.** The 300-body snapshot is 48487 bytes in the deterministic `Default` text format on Lua 5.1–5.5 and LuaJIT 2.0. The LuaJIT 2.1 `LJBuffer` binary format is 58651 bytes; in this environment it is roughly 38× faster to serialize and 12× faster to deserialize than the Lua 5.4 `Default` backend. Binary buffers are runtime-specific and cannot be exchanged between backends.

## Methodology

- **Host**: Windows, CPU Intel Core i5-10400F; Lua 5.1–5.5 and LuaJIT 2.0/2.1 embedded through Lupa 2.8. All runtimes ran on the same machine, so timings reflect this CPU and the bundled runtime versions.
- **Stack stability**: a vertical stack of 2, 5 or 10 boxes (2×2 units, friction-enabled) drops/rests on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap; each box uses the built-in `Wood` material. Metrics are peak horizontal drift, peak tilt (radians), final maximum penetration depth, remaining awake bodies and finiteness. CPU time includes all simulation and the per-step sleep check. Solver iterations tested: 1, 4, 8 and 12.
- **Stack throughput**: same stacks with sleeping disabled, 302 steps per measurement (including 2 warm-up steps) at 60 Hz `World.step`; reports ms/step, final drift/tilt/depth, active contacts and finiteness.
- **Crowd**: 120 circles (r = 0.4) + 40 boxes (0.8×0.8) using `Wood`, falling onto a static floor inside a bounded 40×40 world, grid size 2, 8 solver iterations, sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap), followed by 300 additional steps to measure the resting cost.
- **Serialization**: 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize`; the deserialize time includes validation, spatial-hash rebuild and contact reset.
- Raw results were generated by the development benchmark harness; this document preserves the full per-runtime tables. CPU times are rounded/noisy at the 0.01 ms level in these Lua `os.clock` measurements, so focus on orders of magnitude and relative comparisons.

## Full results

### Runtime `lua51` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 3.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 4.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 4.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 5.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 173.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 15.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 15.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 18.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 310.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 175.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 198.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 326.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0967 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1067 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1367 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1367 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2533 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3000 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3400 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3700 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5433 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6200 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7067 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.9700 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 4901.00 | 10.2104 | 0 | 341 | 0.01827 | 0.00000 | 0.6533 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 13.700 | 25.000 |

### Runtime `lua52` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 5.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 5.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 7.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 6.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 181.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 22.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 21.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 16.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 330.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 178.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 207.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 343.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.1000 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1133 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1300 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1467 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2567 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.3067 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3467 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.4033 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5833 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6533 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7467 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8600 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 5315.00 | 11.0729 | 0 | 341 | 0.01827 | 0.00000 | 0.6667 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 14.400 | 25.500 |

### Runtime `lua53` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 6.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 6.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 4.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 7.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 170.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 13.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 13.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 15.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 273.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 171.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 208.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 326.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0933 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.1133 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.1267 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1467 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.2433 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2867 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.3400 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.3833 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.5900 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.6167 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.7000 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.8100 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 4926.00 | 10.2625 | 0 | 341 | 0.01827 | 0.00000 | 0.6300 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 14.700 | 23.800 |

### Runtime `lua54` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 3.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 4.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 3.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 3.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 121.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 10.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 10.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 11.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 234.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 178.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 179.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 241.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0900 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0833 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0933 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1000 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1967 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2200 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2367 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2633 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.4133 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4667 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5200 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.5700 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 3824.00 | 7.9667 | 0 | 341 | 0.01827 | 0.00000 | 0.4767 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 15.200 | 24.500 |

### Runtime `lua55` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 3.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 4.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 4.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 130.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 11.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 10.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 11.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 233.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 199.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 189.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 278.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0833 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0833 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0933 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.1133 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.1900 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.2133 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.2400 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.2700 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.4167 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.4867 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.5233 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.6233 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 3669.00 | 7.6438 | 0 | 341 | 0.01827 | 0.00000 | 0.4000 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 13.100 | 21.300 |

### Runtime `luajit20` — TLP2D 0.5.2, serializer `Default`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 10.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 3.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 2.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 1.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 50.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 4.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 4.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 7.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 121.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 61.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 46.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 78.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0200 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0233 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0267 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0333 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0533 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0633 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0733 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0900 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.1133 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1333 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1733 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.1933 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 660 | 2351.00 | 3.5621 | 0 | 360 | 0.01752 | 0.00000 | 0.1233 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| Default | 300 | 48487 | 8.300 | 9.700 |

### Runtime `luajit21` — TLP2D 0.5.2, serializer `LJBuffer`

Stack stability — boxes in a stack on a static floor (friction enabled), gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.

| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 38 | 11.00 | 0.00348 | 0.00014 | 0.00867 | 0 | yes |
| 2 | 4 | 33 | 2.00 | 0.00078 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 8 | 32 | 1.00 | 0.00032 | 0.00010 | 0.00860 | 0 | yes |
| 2 | 12 | 32 | 1.00 | 0.00019 | 0.00010 | 0.00860 | 0 | yes |
| 5 | 1 | >600 | 44.00 | 0.21495 | 0.00325 | 0.01208 | 5 | yes |
| 5 | 4 | 46 | 3.00 | 0.01526 | 0.00094 | 0.01195 | 0 | yes |
| 5 | 8 | 38 | 3.00 | 0.00793 | 0.00071 | 0.01183 | 0 | yes |
| 5 | 12 | 39 | 4.00 | 0.01011 | 0.00069 | 0.01185 | 0 | yes |
| 10 | 1 | >600 | 95.00 | 15.54933 | 5.32183 | 0.00814 | 3 | yes |
| 10 | 4 | 274 | 33.00 | 0.28734 | 0.00752 | 0.01771 | 0 | yes |
| 10 | 8 | 276 | 39.00 | 0.09127 | 0.00598 | 0.01754 | 0 | yes |
| 10 | 12 | 403 | 60.00 | 0.09822 | 0.00594 | 0.01714 | 0 | yes |

Stack throughput — same stack, sleeping disabled, 302 steps per measurement (including 2 warm-up steps), 60 Hz `World.step`.

| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2 | 1 | 0.0100 | 0.00170 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 4 | 0.0100 | 0.00056 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 8 | 0.0100 | 0.00024 | 0.00010 | 0.00860 | 2 | yes |
| 2 | 12 | 0.0133 | 0.00016 | 0.00010 | 0.00860 | 2 | yes |
| 5 | 1 | 0.0333 | 0.15944 | 0.00204 | 0.01219 | 5 | yes |
| 5 | 4 | 0.0667 | 0.00891 | 0.00049 | 0.01182 | 5 | yes |
| 5 | 8 | 0.0533 | 0.00725 | 0.00034 | 0.01185 | 5 | yes |
| 5 | 12 | 0.0833 | 0.00887 | 0.00034 | 0.01185 | 5 | yes |
| 10 | 1 | 0.0767 | 2.98601 | 0.10101 | 0.02651 | 10 | yes |
| 10 | 4 | 0.1167 | 0.24438 | 0.00508 | 0.01739 | 10 | yes |
| 10 | 8 | 0.1200 | 0.02337 | 0.00374 | 0.01740 | 10 | yes |
| 10 | 12 | 0.1367 | 0.08117 | 0.00553 | 0.01729 | 10 | yes |

Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).

| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 160 | 480 | 1545.00 | 3.2188 | 0 | 341 | 0.01827 | 0.00000 | 0.2167 | 0 | yes |

Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, spatial-hash rebuild and contact reset are included in deserialize).

| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |
|:---|---:|---:|---:|---:|
| LJBuffer | 300 | 58651 | 0.400 | 2.000 |
