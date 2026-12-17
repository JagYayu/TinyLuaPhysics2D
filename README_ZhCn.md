<div align="center">

<img src="docs/Icon.png" width="128" alt="TinyLuaPhysics2D 图标" />

# TinyLuaPhysics2D

**轻量、零依赖、纯 Lua 实现的 2D 刚体物理引擎。**

[![Version](https://img.shields.io/badge/version-0.6.1-2563eb.svg)](docs/CHANGELOG_ZhCn.md)
[![Lua](https://img.shields.io/badge/Lua-5.1%20%7C%205.2%20%7C%205.3%20%7C%205.4%20%7C%205.5%20%7C%20LuaJIT%20%7C%20Luau-2d79c7.svg)](#兼容性与验证)
[![License](https://img.shields.io/badge/license-WTFPL-16a34a.svg)](LICENSE)
[![Tests](https://img.shields.io/badge/tests-3150%20passing-22c55e.svg)](#兼容性与验证)

[English](README.md) · **简体中文**

</div>

---

TinyLuaPhysics2D 以单个纯 Lua 文件交付，适合需要紧凑、易于嵌入的物理核心的游戏与模拟项目，也可以直接运行在 Crypt of the NecroDancer（WOS）模组的受限 Lua 沙箱中，并支持 LuaJIT、Lua 5.1–5.5 与 Luau。当前版本：**0.6.1**，基于 [WTFPL](LICENSE) 许可证发布。

## 特点

**模拟**
- **刚体** —— 支持 Static、Kinematic、Dynamic 三种刚体，质量与转动惯量由形状和密度自动推导。
- **形状** —— 圆形、矩形、凸多边形，以及具名的预定义多边形。
- **材质** —— 内置 8 种材质，并支持自定义密度、恢复系数、静/动摩擦系数、摩擦力组合规则和线性/角阻尼。`Material.reset(true)` 可以清空内置材质，供只使用自有材质的应用从空注册表开始；没有材质的 Dynamic 有形状刚体在查询质量、模拟或序列化时会抛出明确错误。
- **宽相** —— 世界在默认 `'hybrid'` 模式下组合使用动态 `DynAABBTree` 与 `SpatialHashMap`（Static 刚体放入哈希，Dynamic/Kinematic 刚体放入动态树），也可切换为 `'hash'` 或 `'tree'`。空间哈希的网格大小与最大单元数可按实例/世界配置，也可通过公开的 `SpatialHashMap.DefaultGridSize` / `DefaultMaximumCells` 默认值修改。

**稳定性与性能**
- **碰撞检测** —— AABB、圆-圆、圆-凸多边形和 SAT 凸多边形检测；严格重叠语义与稳定的参考面/入射面裁剪。
- **稳定求解器** —— 带持久 feature ID 的接触流形、热启动、可配置的顺序冲量迭代次数、恢复系数阈值（新撞击会反弹，持续静止接触按完全非弹性处理）、摩擦、带穿透容差/修正比例的位置修正与子步。
- **时间步进** —— `World.tick` 提供固定步长累加器与可配置的追赶上限；`World.step` 支持确定性直接步进；另有世界重力和边界约束。
- **休眠** —— 基于岛屿的休眠与唤醒传播；休眠刚体会跳过宽相与求解器，直到被唤醒。

**集成**
- **序列化** —— 默认使用安全、确定性的文本格式（永不执行代码）；LuaJIT 2.1 / WOS 上可使用 `LJBuffer` 后端。材质按名称保存，快照在替换世界前会完整校验。
- **两套 API** —— 函数式 `TLP2D.World` / `TLP2D.Body` 风格调用，以及可选的 `WorldObject` / `BodyObject` 包装器（带安全终结器）。
- **沙箱安全** —— 自动检测运行环境；在 Lua 5.1–5.5、LuaJIT 2.0/2.1、Luau 与 WOS 默认 Mod 沙箱中零全局写入，仅读取沙箱白名单内的全局变量。
- **注重性能** —— 缓存变换与质量、数字接触对缓存、感知休眠的宽相查询、防御性 getter 与完整的 LuaLS 类型标注。

## 文件说明

| 路径 | 说明 |
| --- | --- |
| [`dist/TinyLuaPhysics2D.lua`](dist/TinyLuaPhysics2D.lua) | 标准单文件引擎（UTF-8、LF、无 BOM）。通过 `dofile("dist/TinyLuaPhysics2D.lua")` 加载，或把 `dist/?.lua` 加入 `package.path` 后使用 `require("TinyLuaPhysics2D")`。也可直接作为 `TinyLuaPhysics2D.lua` 放入 NecroDancer/WOS 模组。 |
| [`dist/TinyLuaPhysics2DMinified.lua`](dist/TinyLuaPhysics2DMinified.lua) | 构建步骤使用 VS Code Lua Minify 插件（`luamin`）生成的压缩版本。 |

## 快速开始

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local World = TLP2D.World

local world = World.create()
World.setGravity(world, 0, -9.8)                 -- 重力加速度，单位/秒^2
World.setSolverIterations(world, 8)              -- 速度求解迭代次数（推荐 8-12）
World.setBoundary(world, -100, -100, 100, 100)   -- 可选：世界边界

local floor = World.createStaticBody(world)
World.setBodyShapeRectangle(world, floor, 200, 2) -- 参数为完整宽高
World.setBodyMaterial(world, floor, "Steel")
World.setBodyPosition(world, floor, 0, -10)       -- 地面上表面位于 y = -9

local ball = World.createDynamicBody(world)
World.setBodyShapeCircle(world, ball, 1)
World.setBodyMaterial(world, ball, "Rubber")
World.setBodyPosition(world, ball, 0, 5)

local dt = 1 / 60
for _ = 1, 600 do
	World.tick(world, dt) -- 固定步长累加器；返回实际执行的步数
end

local x, y = World.getBodyPosition(world, ball)
local vx, vy = World.getBodyVelocity(world, ball)
print(TLP2D.version, x, y, vx, vy)

World.destroy(world)
```

### 面向对象 API

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")

local w = TLP2D.WorldObject.new()
w:setGravity(0, -9.8)

local floor = w:newStaticBody()
floor:setShapeRectangle(40, 2)
floor:setMaterial("Steel")
floor:setPosition(0, -1)

local box = w:newDynamicBody()
box:setShapeRectangle(2, 2)
box:setMaterial("Wood")
box:setPosition(0, 5)

for _ = 1, 600 do
	w:tick(1 / 60)
end
print(box:isAwake(), box:getPosition())
w:delete()
```

### 自定义材质

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
local Material = TLP2D.Material

local clayID = Material.register(
	"Clay",                           -- 唯一名称（序列化快照也使用该名称）
	1.8,                              -- 密度 > 0（单位面积质量）
	0.05,                             -- 恢复系数，范围 [0, 1]
	0.6,                              -- 静摩擦系数，范围 [0, 1]
	0.5,                              -- 动摩擦系数，范围 [0, 1]
	Material.FrictionCombine.Average, -- 摩擦力组合规则
	0.2,                              -- 线性阻尼 >= 0
	0.1                               -- 角阻尼 >= 0
)

local world = TLP2D.World.create()
local ball = TLP2D.World.createDynamicBody(world)
-- 可按 ID、名称或材质记录表指定。
TLP2D.World.setBodyMaterial(world, ball, clayID) -- 或 "Clay"
TLP2D.World.destroy(world)
```

快照按材质名称保存，因此恢复包含自定义材质的世界之前必须先注册对应材质。也可以在创建刚体前调用 `Material.setDefaultMaterial("Clay")` 将其设为默认材质，创建后再用 `World.setBodyMaterial(world, body, "Clay")` 指定。完整材质说明和内置材质属性见 [API 参考](docs/API_ZhCn.md)。

## 核心概念

- **坐标与单位**：世界单位可自定义（米、像素、瓦片等，保持统一即可）；重力是世界加速度；旋转使用弧度；正旋转遵循标准数学约定（+X 朝 +Y 方向）。圆形保存半径；矩形保存以刚体原点为中心的完整 `width` 和 `height`；多边形保存刚体局部空间中的凸顶点，并会归一化为逆时针顺序。
- **刚体类型**：Static 与 Kinematic 视为无限质量。Kinematic 按给定速度/角速度运动，不受重力、阻尼或碰撞响应影响。Dynamic 受重力、阻尼、碰撞冲量、边界约束与休眠影响。新建刚体默认没有碰撞形状，需要自行设置。
- **时间步进**：`World.tick(worldID, dt)` 累加经过时间并按完整固定步执行（默认 1/60 秒、每次最多 8 步），超出上限的整步积压会被丢弃；`World.step(worldID, dt)` 绕过累加器直接推进，适合确定性测试或自建循环。`subSteps` 将一次推进拆成多个物理步；`iterations` 控制缓存接触上的求解器迭代次数。
- **形状与材质**：通过 `World.setBodyShapeCircle/Rectangle/Polygon` 和 `World.setBodyMaterial` 设置；请保存创建刚体时返回的 ID。修改形状或材质会自动刷新质量、AABB 与接触。新刚体复制当前默认材质；`Material.reset(true)` 会清空内置材质并让新建刚体没有材质（ID 0）。没有材质的 Dynamic 有形状刚体在查询质量、推进世界或序列化时会以明确错误失败，直到用 `World.setBodyMaterial` 分配已注册材质。
- **宽相**：`World.create({gridSize=..., maximumCells=...})` 可在创建世界时配置空间哈希；之后可用 `World.setGridSize` / `World.setSpatialHashMapMaximumCells` 修改。`World.setBroadphase(worldID, 'hybrid' | 'hash' | 'tree')` 可切换宽相后端，不会移动刚体或唤醒休眠刚体。
- **休眠**：通过活跃接触相连的动态刚体组成岛屿。低运动岛屿持续超过时间阈值后会整体休眠，不再消耗求解与宽相开销；setter、移动刚体碰撞或运动学刚体都会唤醒它们。默认启用休眠。
- **序列化**：`World.serialize(worldID)` / `World.deserialize(worldID, buffer)` 保存并恢复刚体、形状数据、状态与材质名称；反序列化会保留目标世界的设置（重力、时间步、求解器、休眠、边界、宽相模式、网格大小与最大单元数）。

## 文档

| 简体中文 | English |
| --- | --- |
| [简中自述.md](README_ZhCn.md) | [README](README.md) |
| [API 参考](docs/API_ZhCn.md) | [API Reference](docs/API.md) |
| [基准测试结果](docs/BENCHMARKS_ZhCn.md) | [Benchmark Results](docs/BENCHMARKS.md) |
| [更新日志](docs/CHANGELOG_ZhCn.md) | [Changelog](docs/CHANGELOG.md) |

## 兼容性与验证

- 支持 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0/2.1、Luau 以及严格的 WOS/NecroDancer 模组沙箱；环境检测自动完成且在受限沙箱中安全。
- 通过 **3150 项测试**，覆盖 18 种运行时配置（标准版与压缩版分别运行在 Lua 5.1–5.5、LuaJIT 2.0/2.1、通过 `luau-web` WASM 运行时测试的 Luau 和严格 WOS 沙箱上），并对两个构建产物执行字节码审计，确保零全局写入、全局读取全部位于沙箱白名单内。
- 标准版包含完整的 LuaLS 类型标注（sumneko.lua 3.19.4 在 Hint 级别检查下无任何诊断）。
- 注重性能：缓存变换与质量、数字接触对缓存、热启动持久流形、感知休眠的宽相查询、防御性 getter 与安全终结器。

## 维护

TinyLuaPhysics2D 由 JagYayu 维护。原始引擎（v0.3）由他编写并维护；自 v0.4.0 起，后续开发由 JagYayu 主导和维护，AI 协助完成实现、测试、文档与基准测试工作。

## 许可证

[WTFPL](LICENSE) —— 可自由使用、修改和分发。
