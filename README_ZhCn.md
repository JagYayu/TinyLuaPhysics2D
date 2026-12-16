# TinyLuaPhysics2D

[English](README.md) | **简体中文**

<img src="docs/Icon.png" width="120" alt="TinyLuaPhysics2D 图标" />

TinyLuaPhysics2D 是一个零依赖、纯 Lua 实现的轻量级 2D 刚体物理引擎。它以单文件形式交付，适合需要紧凑、易于嵌入的物理核心的游戏与模拟项目，也可直接运行在 Crypt of the NecroDancer（WOS）模组的受限 Lua 沙箱中。

当前版本：**0.5.1**。TinyLuaPhysics 最初由 JagYayu 创建并维护（v0.3）。后续版本由 JagYayu 以 TinyLuaPhysics2D 名称继续维护，AI 在其指导下协助完成实现、测试与文档工作。本项目在 WTFPL 许可证下发布。

## 特点

- **纯 Lua 单文件** —— 无原生模块、无外部依赖。支持 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0/2.1，以及 WOS 默认模组沙箱。
- **刚体模拟** —— Static、Kinematic、Dynamic 三种刚体，支持圆形、矩形和凸多边形；质量和转动惯量由密度与面积自动计算。
- **材质系统** —— 内置 8 种材质，并支持自定义材质：密度、恢复系数、静/动摩擦系数、摩擦力组合规则、线性/角阻尼。
- **宽相** —— 内置 `SpatialHashMap`（世界默认宽相）和动态 `DynAABBTree`。
- **碰撞检测** —— AABB、圆-圆、圆-凸多边形和 SAT 凸多边形检测；严格重叠语义（相切不算碰撞）；带持久 feature ID 的参考面/入射面裁剪流形。
- **稳定的求解器** —— 持久接触流形、热启动、可配置迭代次数的顺序冲量速度求解器、带穿透容差/修正比例的位置求解器、恢复系数速度阈值、摩擦、子步和边界约束。
- **时间步进** —— `World.tick` 提供固定时间步累加器（可配置步长与追赶上限）；`World.step` 用于确定性直接步进；支持世界重力加速度和旧版 `applyGravity` 速度增量接口。
- **休眠系统** —— 基于岛屿的休眠、唤醒传播、速度阈值与可配置计时器；休眠刚体跳过求解与宽相，直到被唤醒。
- **序列化** —— 默认使用安全、确定性的文本格式（永不执行代码），在 LuaJIT 2.1 / WOS 下可使用 `LJBuffer` 后端；材质按名称保存，反序列化前会完整校验，成功后原子替换世界刚体。
- **面向对象 API** —— 可选的 `WorldObject` / `BodyObject` 包装器，在所有支持的运行时上都带有安全终结器。
- **对开发者友好** —— 完整的 LuaLS 类型标注与公开 API 文档；注重确定性与低分配的热路径；面向对象与函数式 API 共用同一套引擎。

## 文件说明

| 文件 | 用途 |
|---|---|
| `TinyLuaPhysics.lua` | 单文件引擎（UTF-8，无 BOM）。通过 `require("TinyLuaPhysics")` 或 `dofile("TinyLuaPhysics.lua")` 加载。 |
| `dist/TinyLuaPhysics2D.lua` | 同一引擎的 UTF-8 BOM + CRLF 版本，可直接作为 `TinyLuaPhysics2D.lua` 放入 NecroDancer/WOS 模组。 |
| [docs/API_ZhCn.md](docs/API_ZhCn.md) | 完整 API 参考、模块详解与示例（中文）。 |
| [docs/BENCHMARKS_ZhCn.md](docs/BENCHMARKS_ZhCn.md) | 基准测试方法与详细结果（中文）。 |
| [docs/CHANGELOG_ZhCn.md](docs/CHANGELOG_ZhCn.md) | 版本更新日志（中文）。 |

英文文档：[README.md](README.md)、[docs/API.md](docs/API.md)、[docs/BENCHMARKS.md](docs/BENCHMARKS.md)、[docs/CHANGELOG.md](docs/CHANGELOG.md)。

## 快速开始

```lua
local TLP2D = require("TinyLuaPhysics")
local World = TLP2D.World

local world = World.create()
World.setGravity(world, 0, -0.981)               -- 重力加速度，单位/秒^2
World.setIterations(world, 8)                    -- 速度求解迭代次数（推荐 8-12）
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

面向对象写法：

```lua
local TLP2D = require("TinyLuaPhysics")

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

## 添加自定义材质

```lua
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

-- 可按 ID、名称或材质记录表指定。
World.setBodyMaterial(world, ball, clayID) -- 或 "Clay"
```

快照按材质名称保存，因此恢复包含自定义材质的世界之前必须先注册对应材质。也可以在创建刚体前调用 `Material.setDefaultMaterial("Clay")` 将其设为默认材质，创建后再用 `World.setBodyMaterial(world, body, "Clay")` 指定。完整材质说明和内置材质属性见 [docs/API_ZhCn.md](docs/API_ZhCn.md)。

## 核心概念速览

- **坐标与单位**：世界单位可自定义（米、像素、瓦片等，保持统一即可）；重力是世界加速度；旋转使用弧度；正旋转遵循标准数学约定（+X 朝 +Y 方向）。圆形保存半径；矩形保存以刚体原点为中心的完整 `width` 和 `height`；多边形保存刚体局部空间中的凸顶点，并会归一化为逆时针顺序。
- **刚体类型**：Static 与 Kinematic 视为无限质量。Kinematic 按给定速度/角速度运动，不受重力、阻尼或碰撞响应影响。Dynamic 受重力、阻尼、碰撞冲量、边界约束与休眠影响。新建刚体默认没有碰撞形状，需要自行设置。
- **时间步进**：`World.tick(worldID, dt)` 累加经过时间并按完整固定步执行（默认 1/60 秒、每次最多 8 步），超出上限的整步积压会被丢弃；`World.step(worldID, dt)` 绕过累加器直接推进，适合确定性测试或自建循环。`subSteps` 将一次推进拆成多个物理步；`iterations` 控制缓存接触上的求解器迭代次数。
- **形状与材质**：通过 `World.setBodyShapeCircle/Rectangle/Polygon` 和 `World.setBodyMaterial` 设置；请保存创建刚体时返回的 ID。修改形状或材质会自动刷新质量、AABB 与接触。
- **休眠**：通过活跃接触相连的动态刚体组成岛屿。低运动岛屿持续超过时间阈值后会整体休眠，不再消耗求解与宽相开销；setter、移动刚体碰撞或运动学刚体都会唤醒它们。默认启用休眠。
- **序列化**：`World.serialize(worldID)` / `World.deserialize(worldID, buffer)` 保存并恢复刚体、形状数据、状态与材质名称；反序列化会保留目标世界的设置（重力、时间步、求解器、休眠、边界、网格大小）。

## 文档

- [API 参考（简体中文）](docs/API_ZhCn.md) · [API Reference (English)](docs/API.md)
- [基准测试结果（简体中文）](docs/BENCHMARKS_ZhCn.md) · [Benchmark Results (English)](docs/BENCHMARKS.md)
- [更新日志（简体中文）](docs/CHANGELOG_ZhCn.md) · [Changelog (English)](docs/CHANGELOG.md)
- [English README](README.md)

## 兼容性与验证

- 支持 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0/2.1 以及严格的 WOS/NecroDancer 模组沙箱；环境检测自动完成且在受限沙箱中安全。
- 完整的 LuaLS 类型标注（sumneko.lua 3.19.4 在两个构建产物上以 Hint 级别检查均为 0 条诊断）。
- 通过严格的 1160 项测试，覆盖 8 种运行时配置（Lua 5.1–5.5、LuaJIT 2.0/2.1 和严格 WOS 沙箱），并通过字节码审计确保零全局写入、全局读取全部位于沙箱白名单内。
- 注重性能：缓存变换/质量、数字接触对缓存、热启动持久流形、感知休眠的宽相查询、防御性 getter 与安全终结器。

## 维护

TinyLuaPhysics2D 由 JagYayu 维护。原始引擎（v0.3）由他编写并维护；自 v0.4.0 起，后续开发由 JagYayu 主导和维护，AI 协助完成实现、测试、文档与基准测试工作。

## 许可证

[WTFPL](LICENSE) —— 可自由使用、修改和分发。
