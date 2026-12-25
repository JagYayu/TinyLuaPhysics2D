#!/usr/bin/env python3
"""Generate public bilingual benchmark docs from the raw benchmark report."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent.parent
RAW = ROOT / "benchmarks" / "RESULTS.md"
OUT_EN = ROOT / "docs" / "BENCHMARKS.md"
OUT_ZH = ROOT / "docs" / "BENCHMARKS_ZhCn.md"

text = RAW.read_text(encoding="utf-8")
generated_match = re.search(r"^Generated: (.+)$", text, re.M)
generated = generated_match.group(1).strip() if generated_match else "unknown"
cpu_match = re.search(r"^CPU: (.+)$", text, re.M)
cpu = cpu_match.group(1).strip() if cpu_match else "Intel Core i5-10400F"
version_match = re.search(r"TLP2D ([0-9.]+)", text)
version = version_match.group(1) if version_match else "0.10.0"
blocks = re.split(r"(?m)^### Runtime ", text)[1:]
if not blocks:
    raise SystemExit("no runtime blocks found in raw benchmark report")

KEYS = ["Stack stability", "Stack throughput", "Crowd", "Broadphase modes", "Serialization", "CCD", "Events", "Layer masks", "Joints", "Active caches"]

data = []
for block in blocks:
    lines = block.splitlines()
    match = re.match(r"`([^`]+)` — TLP2D ([^,]+), serializer `([^`]+)`", lines[0])
    if not match:
        raise SystemExit(f"cannot parse runtime header: {lines[0]}")
    runtime, block_version, serializer = match.groups()
    tables, current = [], []
    for line in lines[1:]:
        if line.startswith("|"):
            current.append(line)
        elif current:
            tables.append(current)
            current = []
    if current:
        tables.append(current)
    if len(tables) != len(KEYS):
        raise SystemExit(f"runtime {runtime}: expected {len(KEYS)} tables, found {len(tables)}")

    def rows(table):
        return [[cell.strip() for cell in row.strip("|").split("|")] for row in table[2:]]

    data.append({
        "runtime": runtime,
        "version": block_version,
        "serializer": serializer,
        "tables": [rows(t) for t in tables],
    })

EN_DESC = {
    "Stack stability": "Stack stability — friction boxes on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap. Times include the per-step sleep check.",
    "Stack throughput": "Stack throughput — same stack, sleeping disabled, 302 steps per measurement (2 warm-up), 60 Hz `World.step`.",
    "Crowd": "Crowd — 120 circles (r=0.4) + 40 boxes (0.8×0.8) using the built-in `Wood` material, falling onto a static floor inside a bounded 40×40 world, grid size 2, default solver iterations (8), sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap).",
    "Broadphase modes": "Broadphase modes — 10-box stack on a static floor, sleeping disabled, 8 solver iterations, `World.setBroadphase` set to each mode; 302 steps per measurement (2 warm-up), 60 Hz `World.step`. `hybrid` stores dynamic/kinematic bodies in the dynamic AABB tree and static bodies in the spatial hash; active bodies query the tree and, when static bodies are few relative to active bodies, each static AABB queries the tree once with hits buffered per active body.",
    "Serialization": "Serialization — 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize` (validation, broadphase rebuild and contact reset are included in deserialize).",
    "CCD": "CCD — 8 dynamic circles (r=0.3) bouncing between two static walls (0.2×12) with restitution 1 and friction 0 in zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Compares CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled; `Escaped bodies` counts circles whose center leaves the walls (|x| > 4.2). Without CCD the fast circles tunnel through the thin walls, so the CCD-off rows measure the non-CCD fast path.",
    "Events": "Events — 36 dynamic circles (r=0.35) falling under gravity -10 through four wide static trigger rectangles (18×0.4) and onto a floor, with sleeping disabled, boundary ±12, grid size 2 and default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Both rows use the same scene: default no-op callbacks (events disabled) and counting callbacks for all six `TLP2D.Event` hooks (events enabled). Callback totals cover the 300 timed steps; the enabled row includes trigger broadphase queries and callback dispatch.",
    "Joints": "Joints — 20 dynamic bodies (floor excluded) driven by 20 joints: 12 Distance pendulums (length 2, gravity -10), 4 Revolute motor wheels (speed 2, max torque 5) and 4 Prismatic motor sliders (limits ±2, speed 1, max force 10) with fixed world anchors; sleeping disabled; default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint position drift over the timed run.",
    "Layer masks": "Layer masks — 72 dynamic circles (r=0.4) settling on a static floor in a bounded ±15 world, gravity -10, sleeping disabled, grid size 2, default solver iterations (8); 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. The `integer` row uses layerMask = 1 before any string layer exists (fast bit path via bit32/bit or the pure-Lua fallback). The `hybrid` row runs after registering 33 layers; every collider uses the string-only mask `{ \"BenchLayer33\", BenchLayer33 = true }`, so filtering uses the hybrid bit + string-set path. Layer registration is global and the hybrid filter stays active for the rest of the process.",
}
ZH_DESC = {
    "Stack stability": "堆叠稳定性 —— 静态地面上的摩擦箱子堆叠，重力 -10，启用休眠，60 Hz `World.step`，上限 600 步。时间包含每步休眠检查开销。",
    "Stack throughput": "堆叠吞吐量 —— 相同堆叠，禁用休眠，每次测量 302 步（含 2 步预热），60 Hz `World.step`。",
    "Crowd": "人群场景 —— 120 个圆（半径 0.4）+ 40 个箱子（0.8×0.8），使用内置 `Wood` 材质，在 40×40 有边界世界中落到静态地面；网格大小 2，默认求解迭代（8），启用休眠，60 Hz `World.step`。活跃时间按每 60 步分块计时，直到全部刚体休眠（上限 1800 步）。",
    "Broadphase modes": "宽相模式 —— 静态地面上的 10 箱堆叠，禁用休眠，8 次求解迭代，使用 `World.setBroadphase` 分别设置为各模式；每次测量 302 步（含 2 步预热），60 Hz `World.step`。`hybrid` 将动态/Kinematic 刚体存入动态 AABB 树、静态刚体存入空间哈希；活跃刚体查询动态树，当静态体相对活跃体较少时，每个静态 AABB 只查询一次动态树，命中结果按活跃体缓冲。",
    "Serialization": "序列化 —— 300 个混合刚体（圆、矩形、三角形），通过 `World.serialize` / `World.deserialize` 往返 10 轮（反序列化包含校验、宽相重建与重置接触）。",
    "CCD": "连续碰撞检测（CCD）—— 8 个动态圆（半径 0.3）在零重力下于两面薄静态墙（0.2×12）之间弹跳，恢复系数 1、摩擦 0；禁用休眠；每次测量 302 步（含 2 步预热），60 Hz `World.step`。对比禁用 CCD、8 个圆中启用 4 个以及全部 8 个启用 CCD；`逃逸刚体数` 统计中心离开墙范围的圆（|x| > 4.2）。禁用 CCD 时高速圆会穿过薄墙，因此“0 CCD”一行衡量的是非 CCD 快速路径。",
    "Events": "事件 —— 36 个动态圆（半径 0.35）在重力 -10 下穿过四个宽静态触发器矩形（18×0.4）并落到地面，禁用休眠，边界 ±12，网格大小 2，默认求解迭代（8）；每次测量 302 步（含 2 步预热），60 Hz `World.step`。两行使用同一场景：默认空回调（事件关闭）以及为全部六个 `TLP2D.Event` 钩子计数（事件开启）。回调统计覆盖 300 个计时步；开启行包含触发器宽相查询与回调派发开销。",
    "Joints": "关节 —— 20 个动态刚体（不含地面）由 20 个关节驱动：12 个 Distance 摆（长度 2，重力 -10）、4 个 Revolute 马达轮（速度 2，最大力矩 5）和 4 个 Prismatic 马达滑块（限制 ±2，速度 1，最大力 10），均连接固定世界锚点；禁用休眠；默认求解迭代（8）；每次测量 302 步（含 2 步预热），60 Hz `World.step`。最大摆长误差衡量计时运行中距离关节的位置漂移。",
    "Layer masks": "图层掩码 —— 72 个动态圆（半径 0.4）在 ±15 有边界世界中落到静态地面，重力 -10，禁用休眠，网格大小 2，默认求解迭代（8）；每次测量 302 步（含 2 步预热），60 Hz `World.step`。`integer` 行在未注册字符串图层时使用 layerMask = 1（bit32/bit 或纯 Lua 回退的快速位路径）。`hybrid` 行在注册 33 个图层后运行；所有 Collider 使用纯字符串掩码 `{ \"BenchLayer33\", BenchLayer33 = true }`，因此过滤走混合位 + 字符串集合路径。图层注册是全局的，混合过滤在进程后续时间保持启用。",
}
EN_DESC["Active caches"] = "Active caches -- v1.0.2 incremental awake/contact/joint caches. Frictionless zero-drag boxes in zero gravity; floor is a static 20000x2 rectangle; sleeper rows are manually put to sleep with World.sleepBody; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. Awake sleepers must remain 0. Sleeping cost stays flat as the sleeper count grows and awake cost grows with awake bodies, not total bodies. World.step at 60 Hz, 8 velocity / 4 position iterations."
EN_HEADERS = [
    "| Boxes | Solver iters | Steps to sleep | CPU ms | Peak drift | Peak tilt (rad) | Final max depth | Awake at end | Finite |",
    "| Boxes | Solver iters | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |",
    "| Bodies | Steps to all asleep | Active CPU ms | Active ms/step | Awake at settlement | Contacts | Max depth | Max final speed | Next 300 steps ms/step | Awake after 300 more | Finite |",
    "| Broadphase | ms/step | Final drift | Final tilt (rad) | Final max depth | Contacts | Finite |",
    "| Serializer | Bodies restored | Buffer bytes | Serialize ms | Deserialize ms |",
    "| CCD bodies | Total bodies | ms/step | Escaped bodies | Active contacts | Max speed | Finite |",
    "| Event callbacks | Sensors | ms/step | Collider callbacks | Trigger callbacks | Active contacts | Finite |",
    "| Mask path | ms/step | Active contacts | Final max depth | Finite |",
    "| Distance | Revolute | Prismatic | Total joints | ms/step | Max length error | Max speed | Max contact depth | Contacts | Finite |",
    "| Scenario | Total bodies | Sleeping | Awake | Awake sleepers | ms/step | Finite |",
]
ZH_DESC["Active caches"] = "活跃缓存 -- v1.0.2 增量清醒/接触/关节缓存。无摩擦、零阻尼箱子，零重力；地面为静态 20000x2 矩形；休眠行通过 World.sleepBody 手动休眠；10k 休眠场景包含 10,000 个互不接触的静态碰撞体；清醒箱子在远离休眠体处以 1 单位/秒移动。原本应休眠的刚体必须保持 0 个清醒。休眠开销随休眠体数量增长保持平稳，清醒开销只随清醒刚体数量增长。60 Hz World.step，8 次速度 / 4 次位置迭代。"
ZH_HEADERS = [
    "| 箱子数 | 求解迭代 | 休眠所需步数 | CPU 毫秒 | 峰值漂移 | 峰值倾角 (rad) | 最终最大穿透深度 | 结束时清醒数 | 数值有限 |",
    "| 箱子数 | 求解迭代 | 毫秒/步 | 最终漂移 | 最终倾角 (rad) | 最终最大穿透深度 | 接触数 | 数值有限 |",
    "| 刚体数 | 全部休眠所需步数 | 活跃阶段 CPU 毫秒 | 活跃阶段毫秒/步 | 稳定时清醒数 | 接触数 | 最大穿透深度 | 最终最大速度 | 随后 300 步毫秒/步 | 再跑 300 步后清醒数 | 数值有限 |",
    "| 宽相 | 毫秒/步 | 最终漂移 | 最终倾角 (rad) | 最终最大穿透深度 | 接触数 | 数值有限 |",
    "| 序列化器 | 恢复刚体数 | 缓冲区字节数 | 序列化毫秒 | 反序列化毫秒 |",
    "| 启用 CCD 刚体数 | 刚体总数 | 毫秒/步 | 逃逸刚体数 | 活跃接触数 | 最大速度 | 数值有限 |",
    "| 事件回调 | 传感器数 | 毫秒/步 | Collider 回调数 | Trigger 回调数 | 活跃接触数 | 数值有限 |",
    "| 掩码路径 | 毫秒/步 | 活跃接触数 | 最终最大穿透深度 | 数值有限 |",
    "| Distance | Revolute | Prismatic | 关节总数 | 毫秒/步 | 最大长度误差 | 最大速度 | 最大接触深度 | 接触数 | 数值有限 |",
    "| 场景 | 刚体总数 | 休眠 | 清醒 | 休眠被唤醒数 | 毫秒/步 | 数值有限 |",
]
SEPARATORS = [
    "|---:|---:|---:|---:|---:|---:|---:|---:|:---:|",
    "|---:|---:|---:|---:|---:|---:|---:|:---:|",
    "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|",
    "|---|---:|---:|---:|---:|---:|:---:|",
    "|:---|---:|---:|---:|---:|",
    "|---:|---:|---:|---:|---:|---:|:---:|",
    "|---|---:|---:|---:|---:|---:|:---:|",
    "|---|---:|---:|---:|:---:|",
    "|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|",
    "|---|---:|---:|---:|---:|---:|:---:|",
]

def display_cell(cell, zh):
    if zh:
        return {"yes": "是", "NO": "否"}.get(cell, cell)
    return cell

def render_block_runtime(item, lang):
    zh = lang == "zh"
    lines = []
    if zh:
        lines.append(f"### 运行时 `{item['runtime']}` —— TLP2D {item['version']}，序列化器 `{item['serializer']}`")
    else:
        lines.append(f"### Runtime `{item['runtime']}` — TLP2D {item['version']}, serializer `{item['serializer']}`")
    lines.append("")
    desc_map = ZH_DESC if zh else EN_DESC
    headers = ZH_HEADERS if zh else EN_HEADERS
    for index, key in enumerate(KEYS):
        lines.append(desc_map[key])
        lines.append("")
        lines.append(headers[index])
        lines.append(SEPARATORS[index])
        for row in item["tables"][index]:
            lines.append("| " + " | ".join(display_cell(cell, zh) for cell in row) + " |")
        lines.append("")
    return "\n".join(lines)

def summary_rows():
    rows = []
    for item in data:
        t = item["tables"]
        throughput10 = next((r for r in t[1] if r[0] == "10" and r[1] == "8"), None)
        crowd = t[2][0] if t[2] else None
        modes = {r[0]: r for r in t[3]}
        ser = t[4][0] if t[4] else None
        ccd8 = next((r for r in t[5] if r[0] == "8"), None) if len(t) > 5 else None
        events_t = t[6] if len(t) > 6 else []
        events_off = next((r for r in events_t if r and r[0].startswith("disabled")), None)
        events_on = next((r for r in events_t if r and r[0].startswith("enabled")), None)
        layer_rows = {r[0]: r for r in t[7]} if len(t) > 7 else {}
        layer_fast = layer_rows.get("integer")
        layer_hybrid = layer_rows.get("hybrid")
        stability10 = [r for r in t[0] if r[0] == "10" and r[1] == "8"]
        rows.append({
            "runtime": item["runtime"],
            "serializer": item["serializer"],
            "th_ms": throughput10[2] if throughput10 else "n/a",
            "crowd_steps": crowd[1] if crowd else "n/a",
            "crowd_ms": crowd[3] if crowd else "n/a",
            "crowd_rest": crowd[8] if crowd else "n/a",
            "hybrid_ms": modes.get("hybrid", ["", "n/a"])[1],
            "hash_ms": modes.get("hash", ["", "n/a"])[1],
            "tree_ms": modes.get("tree", ["", "n/a"])[1],
            "serialize_ms": ser[3] if ser else "n/a",
            "deserialize_ms": ser[4] if ser else "n/a",
            "bytes": ser[2] if ser else "n/a",
            "ccd_ms": ccd8[2] if ccd8 else "n/a",
            "ccd_escaped": ccd8[3] if ccd8 else "n/a",
            "events_off_ms": events_off[2] if events_off else "n/a",
            "events_on_ms": events_on[2] if events_on else "n/a",
            "layer_fast_ms": layer_fast[1] if layer_fast else "n/a",
            "layer_hybrid_ms": layer_hybrid[1] if layer_hybrid else "n/a",
            "stab10_steps": stability10[0][2] if stability10 else "n/a",
            "stab10_drift": stability10[0][4] if stability10 else "n/a",
            "stab10_pen": stability10[0][6] if stability10 else "n/a",
        })
    return rows

summary = summary_rows()

def runtime_table(lang):
    zh = lang == "zh"
    if zh:
        out = [
            "| 运行时 | 序列化器 | 10 箱 8 迭代 毫秒/步 | 人群全部休眠步数 | 人群活跃阶段毫秒/步 | 人群静置阶段毫秒/步 | 宽相 hybrid 毫秒/步 | 宽相 hash 毫秒/步 | 宽相 tree 毫秒/步 | 8 个 CCD 圆 毫秒/步 | 事件关闭 毫秒/步 | 事件开启 毫秒/步 | Layer 整数 毫秒/步 | Layer 混合 毫秒/步 | 序列化毫秒 | 反序列化毫秒 | 缓冲区字节数 |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    else:
        out = [
            "| Runtime | Serializer | 10-box 8-iter ms/step | Crowd settle step | Crowd active ms/step | Crowd resting ms/step | Hybrid broadphase ms/step | Hash broadphase ms/step | Tree broadphase ms/step | CCD 8-body ms/step | Events off ms/step | Events on ms/step | Layer integer ms/step | Layer hybrid ms/step | Serialize ms | Deserialize ms | Buffer bytes |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    for row in summary:
        out.append("| " + " | ".join([
            row["runtime"], row["serializer"], row["th_ms"], row["crowd_steps"], row["crowd_ms"],
            row["crowd_rest"], row["hybrid_ms"], row["hash_ms"], row["tree_ms"],
            row["ccd_ms"], row["events_off_ms"], row["events_on_ms"],
            row["layer_fast_ms"], row["layer_hybrid_ms"],
            row["serialize_ms"], row["deserialize_ms"], row["bytes"],
        ]) + " |")
    return "\n".join(out)

def stability_table(lang):
    zh = lang == "zh"
    if zh:
        out = [
            "| 运行时 | 10 箱休眠所需步数 | 10 箱峰值漂移 | 10 箱最终最大穿透深度 |",
            "|---|---:|---:|---:|",
        ]
    else:
        out = [
            "| Runtime | 10-box steps to sleep | 10-box peak drift | 10-box final max depth |",
            "|---|---:|---:|---:|",
        ]
    for row in summary:
        out.append("| " + " | ".join([row["runtime"], row["stab10_steps"], row["stab10_drift"], row["stab10_pen"]]) + " |")
    return "\n".join(out)

fastest = min(
    (r for r in summary if r["th_ms"] != "n/a"),
    key=lambda r: float(r["th_ms"]),
    default=None,
)
fastest_line_en = (
    f"  In this run the lowest 10-box, 8-iteration throughput time is **{fastest['th_ms']} ms/step** on `{fastest['runtime']}`. "
    "Times are only comparable within one runtime on one machine."
    if fastest else ""
)
fastest_line_zh = (
    f"  本次运行中 10 箱、8 次迭代的最小吞吐时间为 **`{fastest['runtime']}` 上的 {fastest['th_ms']} 毫秒/步**。"
    "这些时间仅适合在同一台机器的同一运行时内部比较。"
    if fastest else ""
)

en_header = f"""# TinyLuaPhysics2D Benchmark Results

Version: **{version}**  
**English** | [简体中文](BENCHMARKS_ZhCn.md) · [README](../README.md)

Benchmarks were generated on **{generated}** (Windows host, CPU **{cpu}**) by embedding Lua 5.1, 5.2, 5.3, 5.4, 5.5 and LuaJIT 2.0/2.1 through Lupa 2.8, plus Luau through the `luau-web` WASM runtime in Node.js. All timings are Lua `os.clock()` CPU time measured inside each runtime process. Use these numbers to compare solver iteration counts, body counts, broadphase modes and runtimes relative to each other on one machine — they are not absolute hardware scores. Deterministic simulation metrics (steps to sleep, drift, tilt, penetration depth, contact counts and serialized byte sizes) should match across runtimes for the same deterministic workload; the full tables are preserved below.

## Summary

- **Runtime comparison at 8 solver iterations.** Throughput is from the sleeping-disabled 10-box stack (302-step measurement); crowd values are the 160-body bounded scene; the broadphase columns use the same 10-box stack in each mode; serialization is the 300-body snapshot:

{runtime_table("en")}

{fastest_line_en}

- **Stack stability (10 boxes, 8 solver iterations, default settings).**

{stability_table("en")}

## Methodology

- **Host**: Windows, CPU {cpu}; Lua 5.1–5.5 and LuaJIT 2.0/2.1 embedded through Lupa 2.8, Luau via `luau-web` WASM in Node.js. All runtimes ran on the same machine, so timings reflect this CPU and the bundled runtime versions. Luau timings come from a WASM runtime inside Node.js and are expected to be slower than native LuaJIT/Lua builds.
- **Stack stability**: a vertical stack of 2, 5 or 10 boxes (2×2 units, friction-enabled) drops/rests on a static floor, gravity -10, sleeping enabled, 60 Hz `World.step`, 600-step cap; boxes use a friction-enabled benchmark material. Metrics are peak horizontal drift, peak tilt (radians), final maximum penetration depth, remaining awake bodies and finiteness. CPU time includes all simulation and the per-step sleep check. Solver iterations tested: 1, 4, 8 and 12.
- **Stack throughput**: same stacks with sleeping disabled, 302 steps per measurement (including 2 warm-up steps) at 60 Hz `World.step`; reports ms/step, final drift/tilt/depth, active contacts and finiteness.
- **Crowd**: 120 circles (r = 0.4) + 40 boxes (0.8×0.8) using `Wood`, falling onto a static floor inside a bounded 40×40 world, grid size 2, 8 solver iterations, sleeping enabled, 60 Hz `World.step`. Active time is measured in 60-step chunks until all bodies sleep (1800-step cap), followed by 300 additional steps to measure the resting cost.
- **Broadphase modes**: the 10-box, 8-iteration stack with sleeping disabled is measured in `hybrid` (default), `hash` and `tree` modes selected through `World.setBroadphase`; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`.
- **Serialization**: 300 mixed bodies (circles, rectangles, triangles), 10 rounds through `World.serialize` / `World.deserialize`; deserialize time includes validation, broadphase rebuild and contact reset.
- **CCD**: 8 dynamic circles (r = 0.3) bouncing between two thin static walls (0.2×12) with restitution 1, friction 0 and zero gravity; sleeping disabled; 302 steps per measurement (2 warm-up) at 60 Hz `World.step`, comparing CCD disabled, 4 of 8 circles CCD-enabled and all 8 CCD-enabled. `Escaped bodies` counts circles whose center leaves the wall region (|x| > 4.2); without CCD the fast circles tunnel through the thin walls, so those rows measure the non-CCD fast path.
- **Events**: 36 dynamic circles (r = 0.35) falling through four wide static trigger rectangles (18×0.4) onto a floor, sleeping disabled, boundary ±12, grid size 2, 8 solver iterations, 302 steps per measurement (2 warm-up) at 60 Hz `World.step`; compares default no-op callbacks with counting callbacks on all six `TLP2D.Event` hooks. Callback totals cover the 300 timed steps.
- **Layer masks**: 72 dynamic circles (r = 0.4) settling on a static floor in a bounded ±15 world, sleeping disabled, grid size 2, 8 solver iterations, 302 steps per measurement (2 warm-up) at 60 Hz `World.step`; compares the integer-only fast bit path (`layerMask = 1`, before any string layer exists) with the hybrid path after registering 33 layers where every collider uses the string-only mask `{{ "BenchLayer33", BenchLayer33 = true }}`. The hybrid filter stays active for the rest of the process.
- **Joints**: 20 dynamic bodies driven by 20 joints — 12 Distance pendulums (length 2, gravity -10, initial horizontal velocity 1), 4 motorized Revolute wheels (speed 2 rad/s, max torque 5) and 4 motorized Prismatic sliders (limits ±2, speed 1, max force 10) attached to fixed world anchors; sleeping disabled, default solver iterations (8), 302 steps per measurement (2 warm-up) at 60 Hz `World.step`. Max pendulum length error measures distance-joint drift over the timed run.
- **Active caches**: incremental awake/contact/joint caches (v1.0.2). Frictionless zero-drag boxes in zero gravity; static 20000x2 floor; sleeper rows are manually put to sleep; the 10k-sleeper scenarios include a 10,000-collider static field that never touches anything; awake boxes move at 1 unit/s far from sleepers. World.step at 60 Hz with 8/4 solver iterations. Sleeping cost stays flat as sleeper count grows; awake cost scales with awake bodies only; Awake sleepers must stay 0.
- Raw results were generated by the development benchmark harness; this document preserves the full per-runtime tables. CPU times are rounded/noisy at the 0.01 ms level in these Lua `os.clock` measurements, so focus on orders of magnitude and relative comparisons.

## Full results

"""

zh_header = f"""# TinyLuaPhysics2D 基准测试结果

版本：**{version}**  
[English](BENCHMARKS.md) | **简体中文** · [README](../README_ZhCn.md)

基准测试生成于 **{generated}**（Windows 主机，CPU：**{cpu}**），通过 Lupa 2.8 嵌入 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0 与 LuaJIT 2.1，并通过 Node.js 中的 `luau-web` WASM 运行时运行 Luau。所有时间均为各运行时进程内测得的 Lua `os.clock()` CPU 时间。这些数据用于在同一台机器上比较求解迭代次数、刚体数量、宽相模式与不同运行时之间的相对表现，不是绝对硬件性能分数。同一确定性负载的模拟指标（休眠所需步数、漂移、倾角、穿透深度、接触数与序列化字节数）应在不同运行时之间保持一致；完整表格保留在下方。

## 结果摘要

- **8 次求解迭代下的运行时对比。** 吞吐量来自禁用休眠的 10 箱堆叠（302 步测量）；人群场景为 160 个刚体的有边界场景；宽相各列为相同 10 箱堆叠在对应模式下的结果；序列化为 300 个刚体的快照：

{runtime_table("zh")}

{fastest_line_zh}

- **堆叠稳定性（10 箱、8 次求解迭代、默认设置）。**

{stability_table("zh")}

## 测试方法

- **测试主机**：Windows，CPU {cpu}；Lua 5.1–5.5 与 LuaJIT 2.0/2.1 通过 Lupa 2.8 嵌入，Luau 通过 Node.js 中的 `luau-web` WASM 运行。所有运行时都在同一台机器上运行，因此耗时反映的是该 CPU 与对应运行时版本的表现。Luau 的耗时来自 Node.js 内的 WASM 运行时，预期会慢于原生 LuaJIT/Lua 构建。
- **堆叠稳定性**：2、5 或 10 个箱子（2×2 单位，启用摩擦）垂直堆叠，落到/静止于静态地面，重力 -10，启用休眠，60 Hz `World.step`，上限 600 步；箱子使用启用摩擦的基准测试材质。指标包括峰值水平漂移、峰值倾角（弧度）、最终最大穿透深度、剩余清醒刚体数以及数值是否有限。CPU 时间包含全部模拟和每步休眠检查。测试求解迭代次数：1、4、8、12。
- **堆叠吞吐量**：相同堆叠但禁用休眠，每次测量 302 步（含 2 步预热），60 Hz `World.step`；输出毫秒/步、最终漂移/倾角/穿透深度、活跃接触数和数值有限性。
- **人群场景**：120 个圆（r = 0.4）+ 40 个箱子（0.8×0.8），使用 `Wood`，在 40×40 有边界世界中落到静态地面；网格大小 2，8 次求解迭代，启用休眠，60 Hz `World.step`。活跃时间按 60 步分块计时直到全部刚体休眠（上限 1800 步），之后额外运行 300 步测量静置成本。
- **宽相模式**：相同的 10 箱、8 次求解迭代堆叠，禁用休眠，通过 `World.setBroadphase` 分别设置为 `hybrid`（默认）、`hash` 与 `tree` 模式；每次测量 302 步（含 2 步预热），60 Hz `World.step`。
- **序列化**：300 个混合刚体（圆、矩形、三角形）通过 `World.serialize` / `World.deserialize` 往返 10 轮；反序列化时间包含校验、宽相重建与接触重置。
- **CCD**：8 个动态圆（半径 0.3）在零重力下于两面薄静态墙（0.2×12）之间弹跳，恢复系数 1、摩擦 0；禁用休眠；每次测量 302 步（含 2 步预热），60 Hz `World.step`，对比禁用 CCD、8 个圆中启用 4 个以及全部 8 个启用 CCD。`逃逸刚体数` 统计中心离开墙范围的圆（|x| > 4.2）；禁用 CCD 时高速圆会穿过薄墙，因此这些行衡量的是非 CCD 快速路径。
- **事件**：36 个动态圆（半径 0.35）穿过四个宽静态触发器矩形（18×0.4）落到地面，禁用休眠，边界 ±12，网格大小 2，8 次求解迭代；每次测量 302 步（含 2 步预热），60 Hz `World.step`；对比默认空回调与为全部六个 `TLP2D.Event` 钩子计数。回调总数覆盖 300 个计时步。
- **图层掩码**：72 个动态圆（半径 0.4）在 ±15 有边界世界中落到静态地面，禁用休眠，网格大小 2，8 次求解迭代；每次测量 302 步（含 2 步预热），60 Hz `World.step`；对比仅整数快速位路径（`layerMask = 1`，未注册任何字符串图层）与注册 33 个图层后的混合路径（所有 Collider 使用纯字符串掩码 `{{ "BenchLayer33", BenchLayer33 = true }}`）。混合过滤在进程后续时间保持启用。
- **关节**：20 个动态刚体由 20 个关节驱动 —— 12 个 Distance 摆（长度 2，重力 -10，初始水平速度 1）、4 个 Revolute 马达轮（速度 2 rad/s，最大力矩 5）与 4 个 Prismatic 马达滑块（限制 ±2，速度 1，最大力 10），均连接固定世界锚点；禁用休眠，默认求解迭代（8），每次测量 302 步（含 2 步预热），60 Hz `World.step`。最大摆长误差衡量计时运行中距离关节的漂移。
- **活跃缓存**：v1.0.2 增量清醒/接触/关节缓存。无摩擦、零阻尼箱子，零重力；静态 20000x2 地面；休眠行手动休眠；10k 休眠场景包含 10,000 个互不接触的静态碰撞体；清醒箱子在远离休眠体处以 1 单位/秒移动。60 Hz World.step，8/4 次求解迭代。休眠开销随休眠体数量增长保持平稳；清醒开销仅随清醒刚体数量增长；休眠被唤醒数必须保持 0。
- 原始结果由开发用基准测试工具生成；本文档保留各运行时的完整表格。这些 Lua `os.clock` 测量的 CPU 时间在 0.01 毫秒数量级上存在取整/波动，请关注数量级与相对比较。

## 完整结果

"""

OUT_EN.write_text(en_header + "\n".join(render_block_runtime(item, "en") for item in data).rstrip() + "\n", encoding="utf-8", newline="\n")
OUT_ZH.write_text(zh_header + "\n".join(render_block_runtime(item, "zh") for item in data).rstrip() + "\n", encoding="utf-8", newline="\n")
print("wrote", OUT_EN, "runtimes:", len(data))
print("wrote", OUT_ZH)
