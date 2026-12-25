<div align="center">

<img src="docs/Banner.png" alt="TinyLuaPhysics2D 横幅" width="100%" />

# TinyLuaPhysics2D

**轻量、零依赖、纯 Lua 实现的 2D 刚体物理引擎。**

[![Version](https://img.shields.io/badge/version-1.0.0-2563eb.svg)](docs/CHANGELOG_ZhCn.md)
[![Lua](https://img.shields.io/badge/Lua-5.1%20%7C%205.2%20%7C%205.3%20%7C%205.4%20%7C%205.5%20%7C%20LuaJIT%20%7C%20Luau-2d79c7.svg)](#兼容性与验证)
[![License](https://img.shields.io/badge/license-WTFPL-16a34a.svg)](LICENSE)
[![Tests](https://img.shields.io/badge/tests-5922%20passing-22c55e.svg)](#兼容性与验证)

[English](README.md) · **简体中文**

</div>

---

TinyLuaPhysics2D 以单个纯 Lua 文件交付，适合需要紧凑、易于嵌入的物理核心的游戏与模拟项目，也可以直接运行在 Crypt of the NecroDancer（WOS）模组的受限 Lua 沙箱中，并支持 LuaJIT、Lua 5.1–5.5 与 Luau。当前版本：**1.0.0**，基于 [WTFPL](LICENSE) 许可证发布。

## 先试试游乐场（推荐）

最快体验引擎的方式是 **Windows 独立桌面应用**——它已经内置 LOVE 11.5 运行时与两个纯 Lua 引擎构建，无需另外安装 LOVE：

- [`dist/TinyLuaPhysics2D-Playground-win64.zip`](dist/TinyLuaPhysics2D-Playground-win64.zip) — 下载 Windows 独立文件夹压缩包，解压后运行 `TinyLuaPhysics2D-Playground.exe`。
- 在本地运行 `python tools/package_playground.py` 后，解压好的构建位于 `dist/TinyLuaPhysics2D-Playground-win64/`（生成产物，已被 git 忽略）。
- macOS/Linux 可在仓库中使用 LOVE 11.5 运行 `love love-playground`。

游乐场包含堆叠、关节、传感器、CCD 与 Performance 性能预设（10,000 个静态 + 240 个动态刚体，带视口裁剪和对象列表虚拟化）；Point/Line/Grid 形状编辑与 Grid 预设；HUD 显示鼠标世界坐标且 Awake 仅统计 Dynamic 刚体；按工具显示的可编辑 Drag/Torque 弹簧与阻尼设置；带遮罩的 8 张图性能监测浮层（脚本回调、引擎物理、帧总耗时、FPS、Lua 内存、每帧增量、引擎分配与 GC 回收，支持最小/平均/最大/全部模式与采样间隔）；持久化 profile.json 配置档案（调试叠加、工具、标签页、会话、缩放与主题）；左侧世界/预设/对象标签页；碰撞体/触发器/关节检查器下方只读显示所属刚体信息；Kinematic 拖动写入速度（Static 为瞬移）；感知休眠的 stay 事件、bodyAwake/bodySleep 事件与 sleep_watch 示例脚本；带 ray_sensors 示例脚本的 Raycast 预设（在碰撞体与触发器之间投射可见射线传感器）；对象标签页中的动态关节创建与 Clone Body（克隆刚体）；不改变调试叠加状态的预设；默认 Select 的 Select / Move / Rotate / Scale / Drag / Torque 工具栏；按住持续施加力/力矩；自定义层与碰撞矩阵编辑器；带 `scripts/` 的沙盒脚本编辑器，支持 `update`、`render`、`colliderBegin`、`collider`、`colliderEnd`、`triggerBegin`、`trigger`、`triggerEnd` 回调；关节列表、筛选、视口拾取、检查器编辑、自定义名称与槽位持久化；自动创建缺失目录的存档/脚本文件夹打开按钮；英文/简体中文本地化；支持自定义字体与界面缩放的主题；以及可配置的存档目录（`--save-dir`、重定向、重置、删除存档槽位）。操作和细节见 [love-playground/README_ZhCn.md](love-playground/README_ZhCn.md)。如果要把库嵌入自己的游戏或模组，请使用下方的 Lua 引擎快速开始。

## 特点

**模拟模型**
- **刚体、碰撞体与触发器** —— Static、Kinematic、Dynamic 刚体保存位姿/运动/CCD，并可拥有任意数量的碰撞体与触发器。**碰撞体**拥有刚体局部位姿、形状、材质与层掩码；**触发器**是仅有检测功能的体积，拥有独立形状与层掩码。形状：圆形、矩形、凸多边形（支持命名预定义多边形）、**Point（点质量）**、**Line（零厚度线段，等价于宽度为 0 的矩形）**与 **Grid（以宽×高为中心的矩形网格，划分为等大的行×列单元，每格为实心/空心的布尔标志；支持预定义与内联数据）**。Point 与 Line 彼此之间永不碰撞；Point 质量等于密度、Line 质量等于密度 × 长度，Grid 质量与转动惯量按实心单元格累加。CCD 支持 Point、Line 与 Grid 形状；常规窄相与触发器重叠检测照常工作。
- **材质** —— 内置 8 种材质及自定义材质，支持密度、恢复系数、静/动摩擦、摩擦组合规则和线性/角阻力。两个材质接触时的恢复系数取**较大值**，因此高弹性球撞到低弹性地面仍会明显反弹。`Material.reset(true)` 让注册表从空开始；没有材质的 Dynamic 有形状碰撞体在查询质量、步进或序列化时会抛出明确错误。
- **层** —— 命名层注册表：前 32 层使用整数位层，之后为命名层（混合掩码）。纯整数掩码走整数快速过滤路径；一旦使用混合掩码自动切换到混合路径。碰撞体与触发器各自拥有独立掩码。
- **事件** —— 全局 `TLP2D.Event` 回调（`colliderBegin`、`collider`、`colliderEnd`、`triggerBegin`、`trigger`、`triggerEnd`，以及 Dynamic 状态转换的 `bodyAwake`/`bodySleep`），支持持久 begin/stay/end 检测、规范化碰撞体顺序、逐物理子步分发，以及在回调中安全修改世界。默认当一对对象中没有任何清醒的 Dynamic 刚体时跳过 stay 事件（`collider`/`trigger`），begin/end 照常触发；`World.setSleepingStayEvents(world, true)` 可按世界恢复旧的始终发送 stay 行为。
- **射线检测** —— `World.testRay`、`World.castRayClosest`、`World.castRay` 与 `World.castRayToPoint` 复用宽相和每世界可重用工作区，对 Circle、Polygon、Point、Line 以及 Grid 实心单元格进行碰撞体与（可选）触发器射线查询。`testRay` 返回布尔值；`castRayClosest` 返回最近命中及距离、比例、命中点、表面法线、类型（`'collider'`/`'trigger'`）与 ID；`castRay` 将去重后的数字 ID 按由近到远追加到可选结果表且不清空原表；`castRayToPoint` 用于两点之间的有限线段。默认无限距离、全部层、检测碰撞体、不检测触发器；会校验方向、距离与层掩码。在提供 `collectgarbage` 的 Lua 运行时中，稳定状态调用不会创建每调用临时表。
- **宽相** —— 世界在默认 `'hybrid'` 模式下组合使用 `DynAABBTree` 与 `SpatialHashMap`（Static 刚体放入哈希，Dynamic/Kinematic 刚体放入动态树），还可选择 `'hash'` 或 `'tree'` 模式。网格大小和最大单元数可按世界配置，也可通过公开的 `SpatialHashMap.DefaultGridSize` / `DefaultMaximumCells` 默认值修改。
- **连续碰撞检测（CCD）** —— 逐刚体开关（`getBodyCCD`/`setBodyCCD`，Dynamic 与 Kinematic），使用扫掠 AABB 剪枝、精确保守推进/碰撞时间、旋转弧长子扫掠和感知层的查询；作用于刚体全部碰撞体，默认关闭。
- **力与冲量** —— 逐物理步累积的力/力矩（`World.applyForce`、`applyTorque`、`applyForceAtPoint`、`getBodyForce`、`getBodyTorque`、`clearBodyForces`、`clearForces`），每个子步施加并在下一次实际推进的顶层 tick/step 后清零；另有立即生效的 `applyImpulse`、`applyAngularImpulse`、`applyImpulseAtPoint`。非零力会唤醒 Dynamic 刚体并阻止休眠。
- **关节与约束** —— Distance/绳索（固定长度或最小/最大范围）、Revolute/铰链（角度限制与马达）、Weld/焊接（锁定相对位姿）、Prismatic/滑动关节（轴、位移限制与马达），可连接两个刚体或一个刚体与世界锚点。顺序冲量关节求解器支持暖启动、岛屿传播、`collideConnected` 接触抑制、级联清理与序列化（`WorldFlags.Joints`）。

**稳定性与性能**
- **碰撞检测** —— AABB、圆-圆、圆-多边形、SAT 凸多边形，以及点/线段与圆、凸多边形的严格重叠检测（线段-多边形裁剪、零面积形状对永不碰撞）；严格重叠语义、多边形/边裁剪与持久特征 ID。
- **稳定求解器** —— 带暖启动的持久接触流形、可配置的顺序冲量速度迭代次数（默认 8，堆叠推荐 8–12）、恢复系数阈值（新撞击反弹，持续静止接触按非弹性处理）、静/动摩擦、穿透容差与可配置的位置修正迭代/比例。
- **时间步进** —— `World.tick` 固定步长累加器与可配置追赶上限、`World.step` 确定性直接步进、可配置子步、世界重力和无摩擦世界边界约束。
- **休眠** —— 基于岛屿的休眠与经活跃接触的唤醒传播、运动阈值与可配置时长；休眠刚体跳过积分、宽相查询与求解。运动的 Kinematic 会唤醒其接触到的 Dynamic 刚体。移动/旋转/缩放、给休眠 Dynamic 施力或冲量、移动 Static/Kinematic 刚体或编辑碰撞体几何时，只会唤醒受影响的接触/关节连通岛屿（远处休眠体保持休眠），避免堆叠物体悬空。只读 getter 提供 `getBodySleepTime`、`getBodyLinearDrag`、`getBodyAngularDrag`、`getBodyColliderIDs`、`getBodyTriggerIDs` 与 `getBodyJointIDs`。

**集成**
- **序列化** —— 带区段标志（`WorldFlags`：世界设置、刚体、碰撞体、触发器、关节）的版本化快照，包含睡眠/唤醒状态、CCD、层掩码和可序列化开关。快照格式为 v3，同时兼容读取 v2。安全确定性文本后端（永不执行代码），LuaJIT 2.1 / WOS 上使用 `LJBuffer` 后端。Material、Shape、Layer 注册表各有经过校验、检测冲突的 `serialize`/`deserialize` 合并 API。
- **两套 API** —— 函数式 `TLP2D.World` 调用，以及 `WorldObject`、`BodyObject`、`ColliderObject`、`TriggerObject`、`JointObject` 包装器（运行时支持时带安全终结器）。
- **沙箱安全** —— 自动检测运行环境；在 Lua 5.1–5.5、LuaJIT 2.0/2.1、Luau 与 WOS 默认 Mod 沙箱中零全局写入，仅读取沙箱白名单内的全局变量。
- **注重性能** —— 缓存变换、质量与组合接触数据，数字接触缓存、暖启动、感知休眠的宽相查询、惰性分配的 CCD 状态、防御性 getter 与完整的 LuaLS 类型标注。
- **物理游乐场** —— Windows 独立应用（推荐先试），提供 Grid 与 Performance 性能预设（10,000 个静态 + 240 个动态刚体）、Point/Line/Grid 形状编辑、独立性能监测浮层（脚本回调、引擎物理、帧总耗时、Lua 内存 MB、分配增量与 GC 回收）、按工具显示的可编辑 Drag/Torque 弹簧与阻尼设置、拖动 Kinematic 写入速度以推动 Dynamic 刚体（Static 仍为瞬移）、碰撞体/触发器/关节检查器内的只读刚体摘要、HUD 鼠标世界坐标、视口裁剪与对象列表虚拟化；独立应用（内置 LOVE 11.5，也可用 LOVE 11.5 从源码运行），提供关节预设与叠加显示、带 ray_sensors 示例脚本的 Raycast 预设、对象标签页中的动态关节创建与 Clone Body、不改变调试叠加状态的预设、默认 Select 的 Select/Move/Rotate/Scale/Drag/Torque 六种编辑工具、可按住持续施力/力矩并支持键盘控制、层管理器与可编辑碰撞矩阵、沙盒脚本运行时与编辑器（`scripts/`，每个世界八个回调）、更大的 SemiBold/Bold 字体、支持字体/字号/主题界面缩放的亮/暗 JSON 主题与独立全局界面缩放、从 `fonts/` 自动发现字体、应用内主题编辑器与导出、英文/简体中文本地化、矢量图标、多世界会话并行步进、对象命名/搜索、带类型筛选的碰撞体/触发器列表、调试材质标签、可配置存档目录（`--save-dir`、重定向、重置、单槽位/批量删除）以及高精度物理计时器。详见 [love-playground/README_ZhCn.md](love-playground/README_ZhCn.md)。

## 文件说明

| 路径 | 说明 |
| --- | --- |
| [`dist/TinyLuaPhysics2D.lua`](dist/TinyLuaPhysics2D.lua) | 标准单文件引擎（UTF-8、LF、无 BOM）。通过 `dofile("dist/TinyLuaPhysics2D.lua")` 加载，或把 `dist/?.lua` 加入 `package.path` 后使用 `require("TinyLuaPhysics2D")`。也可直接作为 `TinyLuaPhysics2D.lua` 放入 NecroDancer/WOS 模组。 |
| [`dist/TinyLuaPhysics2DMinified.lua`](dist/TinyLuaPhysics2DMinified.lua) | 构建步骤使用 VS Code Lua Minify 插件（`luamin`）生成的压缩版本。 |
| `dist/TinyLuaPhysics2D-Playground-win64/` | 本地生成的 Windows 独立游乐场（带应用图标的融合 LOVE 11.5 exe、DLL 与 README）；已被 git 忽略，使用 `python tools/package_playground.py` 构建。 |
| [`dist/TinyLuaPhysics2D-Playground-win64.zip`](dist/TinyLuaPhysics2D-Playground-win64.zip) | Windows 独立游乐场发布压缩包（随 git 跟踪）。 |
| [`docs/API_ZhCn.md`](docs/API_ZhCn.md) | 1.0.0 完整 API 参考。 |
| [`docs/BENCHMARKS_ZhCn.md`](docs/BENCHMARKS_ZhCn.md) | 八种运行时的完整基准测试表格。 |
| [`docs/Banner.png`](docs/Banner.png) | 本 README 使用的项目横幅（与 [`docs/Icon.png`](docs/Icon.png) 一同重绘；原始图标保留为 [`docs/Icon-legacy.png`](docs/Icon-legacy.png)）。 |
| [`docs/AUDIT_ZhCn.md`](docs/AUDIT_ZhCn.md) | 1.0.0 工程审查报告、已修复问题与已接受限制。 |
| [`src/`](src/) | 引擎源码部分（`src/part01.lua` 至 `src/part06.lua` 以及 `part04b/05a/05b/05c/05d`）。请编辑这些文件，不要直接改 `dist/`。 |
| [`tests/`](tests/) | Lua 测试套件与 `run_tests.py`/`run_luau.mjs` 运行器（Lupa + Node）。 |
| [`tools/`](tools/) | 构建、压缩、全局变量/规范检查、README 示例、基准与游乐场打包脚本。 |
| [`.github/workflows/ci.yml`](.github/workflows/ci.yml) | CI：构建、产物一致性、字节码审计、完整引擎测试与 README 示例。 |

## 开发

依赖：Python 3.10+ 并执行 `pip install -r requirements-dev.txt`（安装 Lupa 及内置 Lua 5.1–5.5/LuaJIT/Luau 运行时）、Node.js 22+ 并执行 `npm install`（提供 `luamin` 与 `luau-web`），以及 StyLua 2.x（或设置 `STYLUA`）。在仓库根目录构建并验证：

```sh
python tools/build.py                 # src/ -> dist/TinyLuaPhysics2D.lua 与压缩版
python tools/check_code_rules.py
python tools/check_globals.py         # 字节码审计：零全局写入
python tests/run_tests.py             # 18 种运行时/构建配置，36 个测试文件
python tools/check_readme_examples.py # 编译/运行 README 中的 Lua 示例
```

可选：`python tools/benchmark.py --output benchmarks/RESULTS.md`、`python tools/package_playground.py`、`love love-playground --selftest`（LOVE 11.5）。本地缓存如 `.tools/`、`.planning/` 已被 git 忽略。

## 快速开始

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local World = TLP2D.World

local world = World.create({ gridSize = 2 })     -- 2 单位网格单元
World.setGravity(world, 0, -9.8)                 -- 重力加速度，单位/秒^2
World.setVelocityIterations(world, 8)            -- 速度求解迭代次数（推荐 8-12）

-- 带一个矩形碰撞体的静态地面刚体。
local floor = World.createStaticBody(world)
local floorCollider = World.createCollider(world)
World.setColliderShapeRectangle(world, floorCollider, 40, 2)
World.setColliderMaterial(world, floorCollider, "Steel")
World.setColliderBody(world, floorCollider, floor)
World.setBodyPosition(world, floor, 0, -1)       -- 地面上表面在 y = 0

-- 带一个矩形碰撞体的动态箱体刚体。
local box = World.createDynamicBody(world)
local boxCollider = World.createCollider(world)
World.setColliderShapeRectangle(world, boxCollider, 2, 2)
World.setColliderMaterial(world, boxCollider, "Wood")
World.setColliderBody(world, boxCollider, box)
World.setBodyPosition(world, box, 0, 5)

for _ = 1, 600 do
	World.tick(world, 1 / 60) -- 固定步长累加器；返回执行的步数
end

local x, y = World.getBodyPosition(world, box)
local vx, vy = World.getBodyVelocity(world, box)
print(TLP2D.version, x, y, vx, vy, World.isBodyAwake(world, box))

World.destroy(world)
```

### 面向对象 API

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")

local w = TLP2D.WorldObject.new({ gridSize = 2 })
w:setGravity(0, -9.8)

local floor = w:newStaticBody()
local floorCollider = w:newCollider(floor)
floorCollider:setShapeRectangle(40, 2)
floorCollider:setMaterial("Steel")
floor:setPosition(0, -1)

local box = w:newDynamicBody()
local boxCollider = box:createCollider()
boxCollider:setShapeRectangle(2, 2)
boxCollider:setMaterial("Wood")
box:setPosition(0, 5)

-- 可选：绑定到地面的传感器触发器。
local sensor = w:newTrigger(floor)
sensor:setShapeRectangle(6, 1)
sensor:setLocalPosition(0, 2)
TLP2D.Event.triggerBegin = function(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)
	print("trigger", triggerID, "hit body", otherBodyID, "collider", colliderID)
end

for _ = 1, 600 do
	w:tick(1 / 60)
end
print(box:isAwake(), box:getMass(), box:getAABB())
w:delete()
```

### 层、事件与序列化

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local World, Material, Layer, Event = TLP2D.World, TLP2D.Material, TLP2D.Layer, TLP2D.Event

local world = World.create()
local ground = Layer.register("Ground")   -- ID 1（位层）
local player = Layer.register("Player")   -- ID 2（位层）
local enemy = Layer.register("Enemy")     -- ID 3（位层）

-- 仅当两个碰撞体的掩码互相包含对方层时才可能接触：
-- 让玩家与地面的掩码互相包含，敌人掩码中不含 Player。
local function addBox(bodyType, materialName, width, height, layerID, x, y)
	local factory = bodyType == 1 and World.createStaticBody or World.createDynamicBody
	local body = factory(world)
	local collider = World.createCollider(world)
	World.setColliderShapeRectangle(world, collider, width, height)
	World.setColliderMaterial(world, collider, materialName)
	World.setColliderBody(world, collider, body)
	World.setBodyPosition(world, body, x, y)
	if layerID then World.setColliderLayer(world, collider, layerID) end
	return body, collider
end

-- 地面掩码：Ground + Player（玩家可以站上去）。
local floorBody, floorCollider = addBox(1, "Steel", 40, 2, nil, 0, -1)
World.setColliderLayerMask(world, floorCollider, { "Ground", "Player", Ground = true, Player = true })
local heroBody, heroCollider = addBox(3, "Wood", 2, 2, nil, 0, 5)
World.setColliderLayerMask(world, heroCollider, { "Player", "Ground", Player = true, Ground = true })

Event.colliderBegin = function(worldID, body1, collider1, body2, collider2)
	print("collision began", collider1, collider2)
end

local registry = {
	materials = Material.serialize(),
	shapes = TLP2D.Shape.serialize(),
	layers = Layer.serialize(),
}
local flags = TLP2D.Serializer.WorldFlags
local snapshot = World.serialize(world, flags.World + flags.Bodies + flags.Colliders)

-- 在全新的 Lua 状态中：加载库，先合并注册表，再恢复世界。
Material.deserialize(registry.materials)
TLP2D.Shape.deserialize(registry.shapes)
Layer.deserialize(registry.layers)
local restored = World.create()
World.deserialize(restored, snapshot)
local function countIDs(iter, worldID)
	local n = 0
	for _, id in iter(worldID) do n = n + 1 end
	return n
end
print(countIDs(World.iterateBodyIDs, restored), countIDs(World.iterateColliderIDs, restored), TLP2D.version)
World.destroy(restored)
World.destroy(world)
```

### 自定义材质

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local Material = TLP2D.Material

local clayID = Material.register(
	"Clay",                           -- 唯一名称（序列化快照中使用）
	1.8,                              -- 密度 > 0（单位面积质量）
	0.05,                             -- 恢复系数 [0, 1]
	0.6,                              -- 静摩擦 [0, 1]
	0.5,                              -- 动摩擦 [0, 1]
	Material.FrictionCombine.Average, -- 组合规则
	0.2,                              -- 线性阻力 >= 0
	0.1                               -- 角阻力 >= 0
)

local world = TLP2D.World.create()
local body = TLP2D.World.createDynamicBody(world)
local collider = TLP2D.World.createCollider(world)
TLP2D.World.setColliderShapeCircle(world, collider, 1)
TLP2D.World.setColliderMaterial(world, collider, clayID) -- 或 "Clay"
TLP2D.World.setColliderBody(world, collider, body)
TLP2D.World.destroy(world)
```

恢复引用了自定义材质的世界快照前，必须先注册或通过 `Material.deserialize` 合并这些材质，因为世界快照按材质名保存。世界快照不内嵌 Material、Shape、Layer 注册表。

## 核心概念

- **坐标与单位**：世界单位任意（米、像素、瓦片——保持一致即可）；重力为加速度；旋转单位为弧度，正方向把 +X 转向 +Y。圆形保存半径；矩形保存完整 `width`、`height`；多边形保存凸顶点并规范化为逆时针。
- **刚体、碰撞体与触发器**：刚体工厂（`createStaticBody`/`createKinematicBody`/`createDynamicBody`）在 `(0, 0)` 创建无形状刚体。碰撞体/触发器另行创建、设置形状，再用 `setColliderBody`/`setTriggerBody` 绑定（可带局部偏移与旋转）。Static 与 Kinematic 为无限质量；Kinematic 按给定速度运动，无重力/阻力/碰撞响应。Dynamic 受重力、阻力、碰撞冲量、边界约束与休眠影响。同一刚体上的碰撞体不自碰撞。
- **材质、层与质量**：每个有形状的 Dynamic 碰撞体都需要已注册材质（用于质量/惯量与接触属性）。新有形状碰撞体复制 `Collider.DefaultMaterial`（初始为 Wood，`Material.reset(true)` 后为 0）。层掩码过滤碰撞体-碰撞体及触发器-碰撞体重叠；掩码为整数位掩码或来自 `Layer` 的命名混合表。
- **事件**：`TLP2D.Event` 保存六个全局回调。碰撞体事件使用规范顺序 `colliderID1 < colliderID2`；触发器事件先给触发器所属刚体与 ID。持久检测在重叠开始时触发一次 begin，持续每物理子步 stay，分离时触发一次 end。回调在每个物理子步后运行，可安全修改世界。
- **时间步进**：`World.tick(worldID, dt)` 累加真实时间并执行完整固定步（默认 1/60 秒，每次最多 8 步），丢弃过多整步积压。`World.step(worldID, dt)` 直接推进，适合确定性测试或自定义循环。`subSteps` 把一次推进分成多个物理步；`velocityIterations` 控制对缓存接触的求解迭代。`World.setFixedStep(worldID, nil)` 禁用累加器。
- **求解器**：速度迭代默认 8（堆叠推荐 8–12）。位置修正（4 次迭代、比例 0.8、slop 0.005）处理残余重叠。`restitutionThreshold`（默认 0.5）只作用于接近速度超过阈值的新建/重新激活接触。CCD 逐刚体开启（`setBodyCCD(worldID, bodyID, true)`），覆盖其全部碰撞体，适用于 Dynamic/Kinematic 运动体。
- **宽相**：`hybrid`（默认）把 Static 刚体的碰撞体放入 `SpatialHashMap`，Dynamic/Kinematic 刚体的碰撞体放入 `DynAABBTree`；`setBroadphase` 可切换到 `'hash'` 或 `'tree'`，不改变位姿/接触/休眠。`World.create({gridSize=..., maximumCells=...})` 及 setter API 配置空间哈希。
- **休眠**：通过活跃接触相连的 Dynamic 刚体组成岛。低运动岛在配置时长后休眠并停止消耗求解器/宽相资源；setter、运动中的 Kinematic 刚体及与运动刚体的碰撞会唤醒它们。休眠默认开启；`isBodyAwake`/`wakeBody`/`sleepBody` 与 `get/setSleepSettings` 提供控制。
- **序列化**：`World.serialize(worldID, flags?)` / `World.deserialize(worldID, buffer, flags?)` 保存/恢复选中的区段（`WorldFlags`：World、Bodies、Colliders、Triggers），完整校验并原子恢复。省略区段保留目标实体/设置；恢复后的世界会重置缓存接触/事件状态并保留恢复的休眠状态。注册表使用 `Material/Shape/Layer.serialize()` 与 `.deserialize(buffer)`（校验合并并检测冲突）。

## 文档

| 简体中文 | English |
| --- | --- |
| [简体中文](README_ZhCn.md) | [README](README.md) |
| [API 参考](docs/API_ZhCn.md) | [API Reference](docs/API.md) |
| [基准测试结果](docs/BENCHMARKS_ZhCn.md) | [Benchmark Results](docs/BENCHMARKS.md) |
| [更新日志](docs/CHANGELOG_ZhCn.md) | [Changelog](docs/CHANGELOG.md) |
| [编码风格](docs/CODING_STYLE.md) | [Coding Style](docs/CODING_STYLE.md) |
| [物理游乐场](love-playground/README_ZhCn.md) | [Physics Playground](love-playground/README.md) |
| [界面设计系统](love-playground/DESIGN.md) | UI token、组件规范与 DPI 规则（英文） |

## 兼容性与验证

- 支持 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0/2.1、Luau 以及严格的 WOS/NecroDancer 模组沙箱；环境检测自动完成且在受限沙箱中安全。
- 通过 **5922 项测试**，覆盖 **36 个测试文件** 与 **18 种运行时配置**（标准版与压缩版分别运行在上述全部九种运行时上，包括通过 `luau-web` WASM 运行时测试的 Luau 和严格 WOS 沙箱），并对两个构建产物执行字节码审计，确保零全局写入、全局读取全部位于沙箱白名单内。
- LOVE 11.5 Physics Playground 在标准版与压缩版两个纯 Lua 构建上均通过 **45 项 smoke 检查**与 **2745 项 selftest 检查**，覆盖 JSON/主题往返与导出、主题字体与实时字号/界面缩放、字体发现、可重定向且安全写入的存档目录与单槽位/批量删除、Bounce 预设反弹、矢量图标、内置中日韩字形、英文/简体中文切换、对象重命名/搜索、名称存档、多世界会话并行步进与警告、调试材质标签、带力与旋转控件的 Joints 预设，以及复制会话时保留关节；DPI 感知、经过对比度验证的设计系统记录于 [`love-playground/DESIGN.md`](love-playground/DESIGN.md)。
- 标准版包含完整的 LuaLS 类型标注（sumneko.lua 3.19.4 在 Hint 级别检查下无任何诊断）。
- 基准测试覆盖八种运行时上的堆叠稳定性/吞吐、群体、宽相模式、序列化、CCD、事件与层掩码；见 [BENCHMARKS_ZhCn.md](docs/BENCHMARKS_ZhCn.md)。
- 注重性能：缓存变换、质量与组合接触数据，数字接触缓存，暖启动持久流形，感知休眠的宽相查询，惰性分配的 CCD 状态，防御性 getter 与安全终结器。

## 维护

TinyLuaPhysics2D 由 JagYayu 维护。原始引擎（v0.3）由他编写并维护；自 v0.4.0 起，后续开发由 JagYayu 主导和维护，AI 协助完成实现、测试、文档与基准测试工作。

## 许可证

[WTFPL](LICENSE) —— 可自由使用、修改和分发。
