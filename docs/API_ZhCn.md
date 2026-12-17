# TinyLuaPhysics2D API 参考

版本：**0.6.1**  
[English](API.md) | **简体中文** · [README](../README_ZhCn.md)

本文档完整介绍 TinyLuaPhysics2D 的所有公开模块、字段与函数，包括可选的面向对象封装层。引擎以单个表加载：

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
-- 或把 dist/?.lua 加入 package.path 后使用：local TLP2D = require("TinyLuaPhysics2D")
-- 压缩版：local TLP2D = dofile("dist/TinyLuaPhysics2DMinified.lua")
```

两种方式都会返回 `TLP2D` 模块表。所有功能都可通过函数式 API（`TLP2D.World`、`TLP2D.Material` 等）使用；`TLP2D.WorldObject` / `TLP2D.BodyObject` 只是其上的可选封装。标准版与压缩版均支持 Lua 5.1–5.5、LuaJIT 2.0/2.1、WOS 模组沙箱和 Luau。

## 1. 约定与类型

### 坐标、单位与形状

- 世界坐标是二维数值 `(x, y)`。单位可自由选择，只要全局保持一致即可（例如米或瓦片）。
- 旋转与角速度使用弧度、弧度每秒。正旋转遵循标准数学约定：局部 +X 方向转向 +Y（当 +Y 朝上时表现为逆时针）。
- 重力是世界加速度，单位为 单位/秒²；引擎不预设方向，常用 `World.setGravity(0, -9.8)`。
- 圆形保存正数 `radius`。矩形保存以刚体原点为中心的完整 `width` 与 `height`（不是半宽/半高）。多边形保存刚体局部空间中的凸顶点；输入绕序会被归一化为逆时针。
- 顶点和点使用两元素数组 `{x, y}`，通过 `v[1]`、`v[2]` 读取。碰撞辅助函数接收的多边形顶点必须是**世界空间**顶点（例如 `World.getBodyVertices` 的返回值）；`World.setBodyShapePolygon` 接收的是**刚体局部空间**顶点。
- 刚体局部原点 `(0, 0)` 是位置、旋转和转动惯量的参考点。多边形转动惯量围绕刚体原点 `(0, 0)` 计算。
- 动态刚体质量 = `密度 × 面积`；Static 与 Kinematic 视为无限质量（质量/逆质量、转动惯量/逆转动惯量返回 0）。

### 公开类型

| 类型 | 定义 / 含义 |
|---|---|
| `TLP2D.WorldID` | 标识存活世界的正整数；0 表示无效/已删除的 OO 包装器。 |
| `TLP2D.BodyID` | 世界内刚体的正整数单调 ID；0 表示无效/已删除的 OO 包装器。 |
| `TLP2D.MaterialID` | `Material.register` 返回的正整数 ID。 |
| `TLP2D.MaterialName` | 唯一的材质注册名称（区分大小写）。 |
| `TLP2D.MaterialData` | 材质记录：`id, name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag`。 |
| `TLP2D.MaterialRef` | 所有可作为材质引用的形式：`MaterialID | MaterialName | MaterialData`。 |
| `TLP2D.Vertex` | 点/顶点数组 `{x, y}`。 |
| `TLP2D.AABB` | 四元数组 `{minX, minY, maxX, maxY}`。 |
| `TLP2D.ShapeData` | 圆形半径（数字）、矩形 `{width, height}`、多边形 `TLP2D.Vertex[]`，或无形状时为 0。 |
| `TLP2D.BodyType` | 刚体类型枚举：`Static = 1`、`Kinematic = 2`、`Dynamic = 3`。 |
| `TLP2D.BodyShape` | 形状类型枚举：`None = 0`、`Circle = 1`、`Rectangle = 2`、`Polygon = 3`。 |
| `TLP2D.FrictionCombineMode` | 摩擦力组合规则枚举：`Average = 1`、`Minimum = 2`、`Maximum = 3`、`Multiply = 4`。 |
| `TLP2D.ContactPoint` | 调试接触点：`x, y, depth, featureID, normalImpulse, tangentImpulse`。 |
| `TLP2D.ContactSnapshot` | 调试接触：`bodyID1, bodyID2, normalX, normalY, depth, pointCount, solve, points`。 |
| `TLP2D.PointContact` | `{count, list}`，每个列表项为 `{x, y}`；`count` 为 0 或 1。 |
| `TLP2D.PolygonContact` | `{count, list}`，每个点为 `{x, y, featureID, depth}`。 |
| `TLP2D.DynAABBTreeElement` | AABB 树元素记录：`elementID, customData, placed, minX, minY, maxX, maxY`。 |
| `TLP2D.SpatialHashMapElement` | 空间哈希元素记录：`elementID, customData, minX, minY, maxX, maxY`。 |
| `TLP2D.SerializerModule` | 序列化模块表，带字段 `type`。 |

### 校验与所有权

- 数值 setter 会校验参数为有限数字，并执行文档中说明的范围检查（例如 `> 0` 或 `[0, 1]`）。非法输入会抛出错误，且之前的状态保持不变。
- 操作世界/刚体/材质的函数在 ID 或引用不存在时会报错；`World.exists`、`World.hasBody`、`Material.contains` 提供不会抛错的检查方式。
- getter 返回数字或表/顶点列表的独立副本；修改返回数据不会影响引擎状态。
- 正常创建与 `World.clearBodies` 期间，同一世界内刚体 ID 单调递增，已销毁的 ID 永不复用。`World.deserialize` 在替换世界刚体时会恢复快照中的 `latestBodyID`（以及刚体 ID）。
- 被销毁/清空的刚体会使其 OO 包装器失效；调用这些包装器的其他 `BodyObject` 方法会通过底层 World API 报错。

## 2. TLP2D 顶层字段

| 字段 | 类型 | 说明 |
|---|---|---|
| `TLP2D.version` | string | 库语义化版本，当前为 `"0.6.1"`。 |
| `TLP2D.Object` | boolean | 当前运行时是否提供面向对象 API（`WorldObject` / `BodyObject`）。 |
| `TLP2D.Vector` | table | 标量向量数学辅助函数（第 3 节）。 |
| `TLP2D.Utils` | table | 数组复制与序列化工具（第 4 节）。 |
| `TLP2D.DynAABBTree` | table | 动态 AABB 树宽相容器（第 5 节）。 |
| `TLP2D.SpatialHashMap` | table | 均匀网格空间哈希及世界使用的公开默认设置（第 6 节）。 |
| `TLP2D.Collision` | table | 底层重叠、相交与接触辅助函数（第 7 节）。 |
| `TLP2D.Material` | table | 材质注册表与属性访问函数（第 8 节）。 |
| `TLP2D.Shape` | table | 形状类型枚举与预定义多边形注册表（第 9 节）。 |
| `TLP2D.Body` | table | 刚体类型枚举与当前默认材质字段（第 10 节）。 |
| `TLP2D.Serializer` | table | 快照编码/解码函数（第 11 节）。 |
| `TLP2D.World` | table | 世界创建、刚体、求解器/时间步/休眠设置、步进与序列化（第 12 节）。 |
| `TLP2D.WorldObject`、`TLP2D.BodyObject` | tables | 可选 OO 包装器（第 13 节）；当 `TLP2D.Object` 为 true 时存在。 |

## 3. TLP2D.Vector

所有函数都是纯标量辅助函数，不分配表。向量以独立的 `x, y` 数字传入。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Vector.cross(x1, y1, x2, y2)` | number | 二维叉积的 z 分量 `x1 * y2 - y1 * x2`。 |
| `Vector.distance(x1, y1, x2, y2)` | number | 两点欧氏距离。 |
| `Vector.dot(x1, y1, x2, y2)` | number | 点积 `x1 * x2 + y1 * y2`。 |
| `Vector.magnitude(x, y)` | number | 欧氏长度 `sqrt(x² + y²)`。 |
| `Vector.normalize(x, y)` | `nx, ny` | 单位向量。零向量或非有限输入返回 `TLP2D.Vector.normalizeFallback`（默认 `{1, 0}`）。对很大/很小的模长会先缩放，避免溢出/下溢。 |
| `Vector.squareDistance(x1, y1, x2, y2)` | number | 平方距离（避免开方）。 |
| `Vector.squareMagnitude(x, y)` | number | 平方长度。 |
| `Vector.findClosestPointToSegment(x, y, x1, y1, x2, y2)` | `px, py, distSq` | 线段 `(x1,y1)-(x2,y2)` 上离 `(x,y)` 最近的点及其平方距离。零长度线段返回其端点。 |

`TLP2D.Vector.normalizeFallback` 是两数字表 `{ x, y }`（默认 `{1, 0}`），供 `normalize` 在零/非有限向量时返回；需要时可赋予新表来修改回退值。

## 4. TLP2D.Utils

| 函数 | 返回 | 说明 |
|---|---|---|
| `Utils.clamp(min, value, max)` | number | 将 `value` 限制在闭区间 `[min, max]`。 |
| `Utils.copyArray(list, depth?)` | table | 复制 `list` 的数组部分。`depth` 默认 0（仅外层数组）并向下取整；深度 N 表示最多递归复制 N 层嵌套表。会保留共享引用，且能在不无限递归的情况下复制循环表。 |
| `Utils.listFastRemoveFirst(list, value)` | integer? | 以 O(n) 方式删除第一个 `== value` 的元素：把末尾元素移入该位置（不保持顺序）。返回被删除的索引，不存在则返回 `nil`。 |
| `Utils.serializeNumberArray(array)` | string | 使用安全编解码器把由有限数字组成的嵌套数组序列化为确定性 Lua 字面量字符串（永不执行代码）。稀疏数组、非数字项和非有限数字会报错。 |
| `Utils.deserializeNumberArray(arrayBuffer)` | table | 解析并校验 `serializeNumberArray` 产生的文本，返回独立的嵌套数组。 |
| `Utils.emptyFunction()` | — | 供只读代理使用的共享空回调。 |
| `Utils.emptyTable` | table | 共享空表；对其写入新键会被静默忽略（空迭代器使用）。 |

## 5. TLP2D.DynAABBTree

用于二维 AABB 的动态包围盒层次树。元素通过 `addElement` / `insertElement` 分配的单调整数 ID 标识，ID 永不复用（包括 `clearElements` 之后）。查询列表均为新分配。

```lua
local Tree = TLP2D.DynAABBTree
local tree = Tree.new()                    -- 冒号方法作用于 tree 实例
local id = tree:insertElement(-1, -1, 1, 1, { name = "box" })
local hits = tree:queryAABB(-2, -2, 2, 2)  -- 元素记录数组
for i = 1, #hits do print(hits[i].elementID, hits[i].customData.name) end
tree:removeElement(id)
```

| 方法 | 返回 | 说明 |
|---|---|---|
| `DynAABBTree.new()` | tree | 创建空动态 AABB 树。 |
| `tree:addElement(customData)` | integer | 分配一个未放入树中的元素 ID 并保存任意调用方数据；树不会修改 `customData`。 |
| `tree:insertElement(minX, minY, maxX, maxY, customData)` | integer | 分配并放置元素。边界必须有限；min/max 顺序颠倒时会自动归一化。 |
| `tree:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | 移动已有元素。四个边界全部传 `nil` 时将其移出层次树但保留 ID。ID 不存在时返回 `false`。 |
| `tree:removeElement(elementID)` | boolean | 从树中移除元素并释放 ID；仅当元素存在时返回 `true`。 |
| `tree:containsElement(elementID)` | boolean | ID 当前是否已分配。 |
| `tree:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | 已放置元素的边界；不存在或未放置时全部返回 `nil`。 |
| `tree:getElementCount()` | integer | 已分配元素总数（含未放置元素）。 |
| `tree:getPlacedCount()` | integer | 已放置元素数量。 |
| `tree:getHeight()` | integer | 当前层次树高度（边数计，空树为 0）。 |
| `tree:queryAABB(minX, minY, maxX, maxY)` | `DynAABBTreeElement[]` | 新列表，包含与查询 AABB 重叠（含相切）的已放置元素；顺序不保证。 |
| `tree:clearElements()` | — | 移除所有元素并重置树节点；元素 ID 从之前的最大值继续递增。 |
| `tree:clearCaches()` | — | 为 API 对称性保留的空操作；动态树没有延迟缓存。 |
| `DynAABBTree.query(tree, minX, minY, maxX, maxY)` | `DynAABBTreeElement[]` | `tree:queryAABB(...)` 的静态别名，便于作为回调使用。 |

元素记录字段：`elementID`、`customData`、`placed`、`minX/minY/maxX/maxY`（未放置时为 `nil`）。

## 6. TLP2D.SpatialHashMap

均匀网格空间哈希。元素的 AABB 覆盖一个或多个网格单元；单元键由向下取整的网格坐标精确生成字符串。元素 ID 单调递增且永不复用（包括 `clearElements` 之后）。单个放置覆盖的单元数超过该实例配置的 `maximumCells`（默认 100000）时会报错。

公开默认值 `SpatialHashMap.DefaultGridSize = 50` 与 `SpatialHashMap.DefaultMaximumCells = 100000` 可修改：在创建哈希表/世界前修改它们，可以为当前 Lua 状态设置新的默认值。构造参数、`World.create(options)` 与实例 setter 会覆盖默认值而不修改默认值本身；修改默认值不会影响已存在的实例。

```lua
local HashMap = TLP2D.SpatialHashMap
local map = HashMap.new(4, 5000)           -- 可选网格大小 / 最大单元数（默认 50 / 100000）
local id = map:insertElement(0, 0, 3, 3, "crate")
for _, element in map:iteratePosition(1, 1) do print(element.customData) end
local found = map:queryAABB(-1, -1, 10, 10) -- 去重后的新列表
```

| 方法 | 返回 | 说明 |
|---|---|---|
| `SpatialHashMap.new(gridSize?, maximumCells?)` | map | 创建空哈希表。`gridSize` 是正有限的世界单位单元大小（默认取当前 `SpatialHashMap.DefaultGridSize`，初始为 50）；`maximumCells` 是单个元素允许覆盖的最大单元数，必须为正整数（默认取当前 `SpatialHashMap.DefaultMaximumCells`，初始为 100000）。非法参数会报错且不创建哈希表。 |
| `map:addElement(customData)` | integer | 分配元素 ID，但不放入任何单元。 |
| `map:insertElement(minX, minY, maxX, maxY, customData)` | integer | 分配并放置覆盖给定世界空间 AABB 的元素（校验边界并归一化 min/max 顺序）。 |
| `map:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | 更新放置。四个边界全为 `nil` 时只移出单元但保留 ID。非法边界会在不改变现有放置的情况下报错。未知 ID 返回 `false`。 |
| `map:removeElement(elementID)` | boolean | 移除元素并从所有占用的单元中擦除；仅当元素存在时返回 `true`。 |
| `map:containsElement(elementID)` | boolean | ID 当前是否已分配。 |
| `map:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | 已放置元素边界；不存在/未放置时全部返回 `nil`。 |
| `map:getElementCount()` | integer | 已分配元素总数（含未放置）。 |
| `map:queryAABB(minX, minY, maxX, maxY)` | `SpatialHashMapElement[]` | 新列表，包含所在单元与查询 AABB 重叠的元素（已去重）。 |
| `map:iterateGrid(gridX, gridY)` | iterator, list, index | 遍历向下取整后的网格单元内元素的泛型 for 三元组（类似 `ipairs`）。空单元返回空迭代器且不分配。 |
| `map:iteratePosition(posX, posY)` | iterator, list, index | 同上，但使用世界坐标所在单元。 |
| `map:getGridSize()` | number | 当前单元大小（世界单位）。 |
| `map:setGridSize(gridSize)` | — | 修改单元大小并重新分桶所有已放置元素。会先按实例的 `maximumCells` 校验所有元素在新大小下的占用，再原子更新；出错时哈希表保持不变。 |
| `map:getMaximumCells()` | integer | 当前单个元素允许覆盖的最大单元数。 |
| `map:setMaximumCells(maximumCells)` | — | 设置单元素单元占用上限（正整数）。会先校验所有已放置元素的占用；若任一元素超过新上限，则报错 `new maximumCells is smaller than an existing element footprint` 且不做任何修改。 |
| `map:reducePosition(x, y)` | `gridX, gridY` | 整数单元坐标：`floor(x / gridSize)`、`floor(y / gridSize)`。 |
| `map:unwrapPosition(gridX, gridY)` | `posX, posY` | 单元原点的世界坐标：`gridX * gridSize`、`gridY * gridSize`。 |
| `map:hashGrid(gridX, gridY)` | string | 无碰撞的精确单元键；网格坐标无需预先取整。 |
| `map:hashPosition(posX, posY)` | string | 世界坐标所在单元的键。 |
| `map:clearElements()` | — | 移除所有元素与分桶项；ID 保持单调。 |
| `map:clearCaches()` | — | 清理内部单元表中残留的空桶。 |

元素记录字段：`elementID`、`customData`、`minX`、`minY`、`maxX`、`maxY`。

公开默认字段：`SpatialHashMap.DefaultGridSize`（正有限数字，初始 50）与 `SpatialHashMap.DefaultMaximumCells`（正整数，初始 100000）。`new` 读取时会校验它们；赋予非法值会让构造失败，而不是静默回退。

## 7. TLP2D.Collision

底层碰撞辅助函数。所有多边形函数都接收世界空间凸多边形 `Vertex[]`，且不修改输入。`check`/相交测试采用**严格重叠**语义：仅边或点相切不算碰撞。非法多边形（顶点少于 3 个、退化/零面积、坐标非有限）在检查函数中视为不碰撞，在相交函数中返回无命中；接触函数返回 `count = 0`。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Collision.checkAABB(aabb1, aabb2)` | boolean | 两个 `{minX, minY, maxX, maxY}` 盒子的严格重叠测试；边/角相切不算重叠。 |
| `Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)` | boolean | 两个半径为正的圆是否严格重叠。 |
| `Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)` | `depth?, normalX, normalY` | 圆-圆穿透深度及从圆 1 指向圆 2 的单位法线。分离、相切或非法时返回 `nil, 0, 0`。 |
| `Collision.checkPolygonWithPolygon(vertices1, vertices2)` | boolean | 两个世界空间凸多边形的 SAT 严格重叠测试。 |
| `Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)` | `depth?, normalX, normalY` | SAT 重叠深度与从多边形 1 指向多边形 2 的单位法线。`x1,y1,x2,y2` 是参考位置，仅在两个多边形中心重合时作为确定性方向平局裁决。分离或非法时返回 `nil, 0, 0`。 |
| `Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)` | `depth?, normalX, normalY` | 多边形-圆重叠深度与**从多边形指向圆**的单位法线。圆心位于多边形内部时，会把圆沿最近边界点推出。分离、相切、非法或 `r2 <= 0` 时返回 `nil, 0, 0`。 |
| `Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)` | `PointContact` | 圆 1 边界上朝向圆 2 圆心的新接触点：`{count = 1, list = {{x, y}, {0, 0}}}`。该辅助函数不检查重叠。 |
| `Collision.contactPolygonWithPolygon(vertices1, vertices2)` | `PolygonContact` | 两个重叠凸多边形的新参考面/入射面裁剪接触。每个点为 `{x, y, featureID, depth}`；`featureID` 在同一裁剪顶点/边对持续活跃期间保持稳定。分离/非法时 count 为 0。 |
| `Collision.contactPolygonWithCircle(vertices1, x2, y2)` | `PointContact` | 多边形边界上离圆心最近的点，返回 `{count = 1, list = {{x, y}, {0, 0}}}`；非法或空多边形返回 `count = 0`。该辅助函数不检查重叠。 |

求解器实际使用的持久接触调试快照请参见 `World.getContacts`。
## 8. TLP2D.Material

材质保存密度、碰撞响应参数与阻尼。刚体保存一个材质 ID；若存在默认材质，新刚体使用当前默认材质（初始为 Wood）。材质引用（`MaterialRef`）可以是 ID、已注册名称，或一个能通过其 `id`/名称解析到已注册材质的材质记录表。刚体可以合法地没有材质（材质 ID 0）：创建仍会成功，Static/Kinematic 或无形状刚体也可以参与模拟；但没有材质的 Dynamic 有形状刚体在查询质量、推进世界（`tick`/`step`）或序列化时会抛出明确的错误。请用 `World.setBodyMaterial` 分配材质，或在推进前设置默认材质。

### 参数与规则

| 属性 | 范围 | 含义 |
|---|---|---|
| `name` | 唯一非空字符串 | 区分大小写的标识名称；快照中保存该名称。传给 `register` 的数字会用 `tostring` 转换。 |
| `density` | 有限 `> 0` | 单位面积质量。动态刚体质量 = 密度 × 形状面积。 |
| `restitution` | `[0, 1]` | 弹性/恢复系数。两材质配对的有效恢复系数为 `min(r1, r2)`。 |
| `staticFriction` | `[0, 1]` | 静摩擦系数（物体开始滑动前使用）。 |
| `dynamicFriction` | `[0, 1]` | 动（滑动）摩擦系数（滑动时使用）。 |
| `frictionCombine` | `TLP2D.FrictionCombineMode`（1..4） | 组合两个材质摩擦系数的规则。 |
| `linearDrag` | 有限 `>= 0` | 动态刚体线性阻尼率。 |
| `angularDrag` | 有限 `>= 0` | 动态刚体角阻尼率。 |

`TLP2D.Material.FrictionCombine` 包含 `Average = 1`、`Minimum = 2`、`Maximum = 3`、`Multiply = 4`。组合与参数顺序无关：比较两个材质的 `frictionCombine`，采用枚举值更高的规则（Multiply > Maximum > Minimum > Average）。所选规则同时作用于静摩擦与动摩擦系数。

阻尼只作用于动态刚体，每个物理步在积分前按 `exp(-drag × dt)` 分别衰减线速度和角速度。Kinematic 按给定速度运动，不受阻尼影响。刚体只使用自身材质的阻尼，不与接触对象平均。

### 内置材质

`Material.reset()`（模块加载时也会执行）按以下顺序以 ID 1–8 注册八种材质，并将 **Wood** 设为默认。传入 `Material.reset(true)` 时不会注册任何内置材质：注册表清空、没有默认材质（`Material.getDefaultMaterial()` 返回 `nil`，`Material.count()` 返回 0，`TLP2D.Body.DefaultMaterial` 变为 0），之后注册材质时 ID 重新从 1 开始：

| 材质 | 密度 | 恢复系数 | 静摩擦 | 动摩擦 | 组合规则 | 线性阻尼 | 角阻尼 |
|---|---:|---:|---:|---:|---|---:|---:|
| Glass | 2.5 | 0.10 | 0.30 | 0.25 | Average | 0.06 | 0.02 |
| Ice | 0.9 | 0.05 | 0.05 | 0.01 | Average | 0.03 | 0.01 |
| Lead | 11.3 | 0.05 | 0.30 | 0.28 | Average | 0.03 | 0.05 |
| Plastic | 1.2 | 0.40 | 0.40 | 0.35 | Average | 0.12 | 0.06 |
| Rubber | 1.1 | 0.80 | 0.90 | 0.75 | Average | 0.30 | 0.20 |
| Steel | 7.8 | 0.03 | 0.35 | 0.30 | Average | 0.06 | 0.03 |
| Stone | 2.4 | 0.10 | 0.45 | 0.40 | Average | 0.15 | 0.04 |
| Wood | 0.6 | 0.30 | 0.50 | 0.45 | Average | 0.25 | 0.08 |

### 函数

| 函数 | 返回 | 说明 |
|---|---|---|
| `Material.register(materialName, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)` | `MaterialID` | 注册新材质（校验名称唯一性与全部参数范围）。名称重复会报错且不消耗 ID。 |
| `Material.contains(materialIDOrName)` | boolean | 材质引用当前是否已注册。 |
| `Material.getDefaultMaterial()` | `MaterialData?` | 当前默认材质的独立副本；未设置默认材质时（例如 `Material.reset(true)` 之后）返回 `nil`。 |
| `Material.setDefaultMaterial(materialIDOrName)` | `MaterialID` | 设置新刚体使用的默认材质，并同步 `TLP2D.Body.DefaultMaterial`。 |
| `Material.getID(material)` | `MaterialID` | 将任意材质引用解析为数字 ID；未知时抛错。 |
| `Material.getName(material)` | string | 将任意材质引用解析为注册名称。 |
| `Material.getDensity(material)` | number | 密度（> 0）。 |
| `Material.getRestitution(material)` | number | 恢复系数 [0, 1]。 |
| `Material.getStaticFriction(material)` | number | 静摩擦系数 [0, 1]。 |
| `Material.getDynamicFriction(material)` | number | 动摩擦系数 [0, 1]。 |
| `Material.getFrictionCombine(material)` | `FrictionCombineMode` | 摩擦力组合规则（1..4）。 |
| `Material.getLinearDrag(material)` | number | 非负线性阻尼系数。 |
| `Material.getAngularDrag(material)` | number | 非负角阻尼系数。 |
| `Material.iterate()` | iterator, list, index | 按注册顺序遍历所有已注册材质**独立副本**的泛型 for 三元组。 |
| `Material.count()` | integer | 已注册材质数量。 |
| `Material.reset(withoutDefaultMaterials?)` | — | 重建注册表并把材质 ID 重置为从 1 开始。`withoutDefaultMaterials` 为 `false` 或 `nil` 时注册八种内置材质（ID 1–8）并设 Wood 为默认；为 `true`（必须是布尔值）时不注册任何内置材质，注册表为空且清除默认材质（`Body.DefaultMaterial = 0`）。不会重新映射已有刚体的材质 ID；若刚体 ID 无法再解析，在重新分配材质前，推进/质量查询/序列化会以明确错误失败。 |

### 指南：添加并使用自定义材质

1. **检查参数。** 密度必须大于 0；恢复系数与两个摩擦系数在 `[0, 1]`；`frictionCombine` 取 `Material.FrictionCombine` 中的值；阻尼为非负有限数字。所有数值必须有限。
2. **只注册一次并保存返回的 ID。** 名称必须唯一；重复注册会报错且不消耗 ID。`Material.register` 接受数字名称并用 `tostring` 转换。
3. **把材质分配给刚体。** 创建刚体后调用 `World.setBodyMaterial(worldID, bodyID, ref)`，`ref` 可以是返回的 ID、注册名称或材质记录。若希望新建刚体直接使用该材质，可在创建刚体前调用 `Material.setDefaultMaterial(ref)`。修改刚体材质会使其质量与接触缓存失效并唤醒刚体。
4. **按玩法调参。** 恢复系数控制弹性，配对取较小值；恢复系数偏置只在接触新建或分离后重新激活时施加，持续静止的接触按完全非弹性处理，因此重力不会每一步都向静止堆叠注入反弹能量；摩擦力组合取两者中更高优先级的规则（Multiply > Maximum > Minimum > Average）。阻尼只作用于动态刚体且每步生效；较高阻尼有助于静止物体沉降并更快入睡，但也会减慢主动运动。高密度会降低相同力/冲量下的加速度，并提升对抗较轻物体时的碰撞稳定性。
5. **安全序列化。** 快照按材质**名称**保存。在 `World.deserialize` 前必须用相同名称注册所有自定义材质；缺失材质会使反序列化失败且不修改世界。`Material.reset()` 会以内置材质重新占用 ID 1–8 且不迁移已有刚体，因此不要在存在自定义材质或现存世界时随意调用。
6. **无默认材质模式。** `Material.reset(true)` 适合只注册自己材质的应用。若刚体没有材质（ID 0）且是 Dynamic 有形状刚体，质量查询、`step`/`tick` 与序列化都会报错，直到重新分配材质；Static/Kinematic 与无形状刚体仍可推进。`World.setBodyMaterial` 与 `Material.setDefaultMaterial` 都需要已注册的材质。完整行为矩阵见 `tests/test_material.lua`。

```lua
local TLP2D = require("TinyLuaPhysics2D")
local Material = TLP2D.Material

-- 注册一种较重、低弹性、高摩擦的材质。
local clayID = Material.register(
	"Clay",                            -- 快照中保存的名称
	1.8,                               -- 密度
	0.05,                              -- 恢复系数
	0.6,                               -- 静摩擦
	0.5,                               -- 动摩擦
	Material.FrictionCombine.Average,  -- 组合规则
	0.2,                               -- 线性阻尼
	0.1                                -- 角阻尼
)

local world = TLP2D.World.create()
local body = TLP2D.World.createDynamicBody(world)
TLP2D.World.setBodyShapeCircle(world, body, 1)
TLP2D.World.setBodyMaterial(world, body, clayID) -- "Clay"、clayID 或材质记录均可
TLP2D.World.setBodyPosition(world, body, 0, 3)

-- 在创建刚体前修改默认材质：
Material.setDefaultMaterial("Clay")
local another = TLP2D.World.createDynamicBody(world) -- 自动使用 "Clay"
```

## 9. TLP2D.Shape

`TLP2D.Shape.Type` 是形状枚举：`None = 0`、`Circle = 1`、`Rectangle = 2`、`Polygon = 3`。模块还维护可复用命名凸多边形的注册表。预定义多边形保存经过校验并归一化（逆时针）的**局部空间**顶点列表；通过 `World.setBodyShapePolygon(worldID, bodyID, Shape.getPredefinedPolygonVertices(name))` 应用到刚体（刚体会保存自己的副本）。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Shape.reset()` | — | 移除所有预定义多边形并重置预定义多边形 ID。 |
| `Shape.predefinePolygon(name, vertices)` | integer | 用唯一非空字符串名称注册凸多边形，返回正预定义 ID。输入会校验（至少 3 个顶点、每个 `{x, y}` 坐标有限、点不重复、面积非零、具有一致转向的凸性，允许共线边），随后克隆并归一化为逆时针绕序。名称重复会报错且不消耗 ID。 |
| `Shape.getPredefinedPolygonVertices(predefPolygon)` | `Vertex[]` | 按已注册名称或数字预定义 ID 查找，返回逆时针顶点的独立副本；找不到时报错。 |

```lua
local Shape = TLP2D.Shape
local triID = Shape.predefinePolygon("Wedge", { {0, 0}, {1, 0}, {0, 1} })
local verts = Shape.getPredefinedPolygonVertices("Wedge") -- 或 triID
TLP2D.World.setBodyShapePolygon(worldID, bodyID, verts)
```

多边形规则：

- 至少三个顶点；坐标必须有限；不允许重复点。
- 有符号面积必须非零（拒绝退化/零面积多边形）；不允许非有限顶点。
- 多边形必须为凸：所有非共线拐角方向一致。允许连续共线边和顺时针输入（输出归一化为逆时针）。
- 顶点位于刚体局部空间；局部 `(0, 0)` 是刚体原点，转动惯量围绕该点计算。
- 非法多边形永远无法设置到刚体上；`World.setBodyShapePolygon` 会校验一份新副本。

## 10. TLP2D.Body

`TLP2D.Body.Type` 是刚体类型枚举：`Static = 1`、`Kinematic = 2`、`Dynamic = 3`。

### 刚体类型

- **Static** —— 无限质量，永不移动，不受重力、阻尼、碰撞或边界约束影响。它作为不可移动障碍物与动态刚体以及运动的 Kinematic 刚体碰撞。Static 永不休眠，并始终参与来自运动刚体的宽相查询。
- **Kinematic** —— 无限质量，只按给定线速度/角速度移动。不受重力、阻尼、碰撞响应或位置修正影响，也永不休眠。运动的 Kinematic 会与动态刚体碰撞并唤醒它们；静止的 Kinematic 在接触中相当于静态障碍物，但当速度非零时仍会积分位置/旋转。Kinematic 不要求世界中存在动态刚体，但只有至少包含一个动态刚体的配对才会保留接触。
- **Dynamic** —— 根据当前材质密度与形状得到有限质量/逆质量与转动惯量/逆转动惯量；受世界重力、阻尼、碰撞冲量、位置修正、边界约束和休眠影响。

动态刚体的质量与转动惯量公式（密度 `ρ`，质量 `m = ρ × 面积`）：

| 形状 | 面积 | 绕刚体原点的转动惯量 |
|---|---|---|
| 圆形（半径 `r`） | `π r²` | `0.5 × m × r²` |
| 矩形（宽 `w`、高 `h`） | `w × h` | `m × (w² + h²) / 12` |
| 凸多边形 | `|带符号面积|`（由归一化顶点计算） | 由 `ρ × |面积|` 与多边形顶点绕局部原点 `(0, 0)` 计算（包含相对原点的平行轴项）。 |

Static 与 Kinematic 刚体的质量、逆质量、转动惯量、逆转动惯量均返回 0。新建刚体没有形状（`None`，数据 `0`）、位置 `(0, 0)`、旋转 0、速度/角速度 0、使用当前默认材质，并获得新的单调 ID。请通过 World setter 显式设置状态。

### 默认材质

`TLP2D.Body.DefaultMaterial` 是 `TLP2D.Body` 上唯一的默认状态常量。它保存当前默认材质的 ID（初始为 Wood 的 ID 8，由 `Material.setDefaultMaterial` 同步），没有默认材质时（`Material.reset(true)` 之后）为 `0`。新刚体在创建时复制该 ID。不存在其他 `Body.Default*` 字段。

## 11. TLP2D.Serializer

`TLP2D.Serializer` 负责编码/解码世界刚体快照。大多数应用应使用 `World.serialize(worldID)` 与 `World.deserialize(worldID, buffer)`，它们在此之上提供完整校验与原子替换世界状态。

| 字段 / 函数 | 返回 | 说明 |
|---|---|---|
| `Serializer.type` | string | 当前后端：`"Default"` 或 `"LJBuffer"`。 |
| `Serializer.serialize(latestBodyID, bodiesData)` | string | 根据世界的最新刚体 ID 与其内部刚体数据映射（世界持有的值）编码快照。ID 非法、刚体没有材质（`has no material` 错误）、材质未知、形状非法或状态非有限时报错。 |
| `Serializer.deserialize(buffer)` | `latestBodyID, bodiesData` | 解析并校验快照，返回按刚体 ID 为键的新刚体数据映射以及保存的最新刚体 ID。格式错误、非有限、语义非法或材质未知时报错。 |
| `Serializer.deserializeBodiesData(buffer)` | `bodiesData` | 执行与 `deserialize` 相同的校验，只返回刚体数据映射。 |

### 后端

- **Default** —— 确定性的纯 Lua 字面量文本格式，永不加载或执行代码（不使用 `load`/`loadstring`）。字典键按排序输出；数字只输出有限值；解析期间拒绝格式错误或越界数据。适用于所有支持的 Lua 运行时，是推荐的跨平台格式。
- **LJBuffer** —— 在带 `string.buffer` 的 LuaJIT 2.1 以及带 `system.utils.serial.LJBuffer` 的 WOS 上自动启用，把 Lua 值编码为紧凑二进制缓冲区。二进制缓冲与运行时/后端相关：不要把某个后端的缓冲交给另一个运行时或后端读取。后端不可用时会回退到 `"Default"`。

### 快照内容与安全性

快照保存信封字段 `version = 1`、`latestBodyID` 和 `bodies` 数组。每个刚体记录包含 ID、刚体类型、位置、线速度、旋转、角速度、材质**名称**、形状类型与形状数据（圆形半径、矩形宽高或归一化凸多边形顶点）。接触、冲量、休眠计时器、缓存 AABB 等运行时数据以及世界设置不属于快照；`World.deserialize` 会保留目标世界的设置（包括宽相模式、空间哈希网格大小与最大单元数），清空接触，成功后使旧的刚体 ID/包装器失效，并以全新缓存唤醒状态恢复所有刚体。

所有校验在修改任何目标世界状态之前完成：非法信封、不支持的版本、非整数/负数 `latestBodyID`、重复或非正刚体 ID、非有限数字、非法刚体类型、未注册的材质名称、格式错误的形状/顶点，以及 `latestBodyID` 小于最大刚体 ID，都会报错并保持世界不变。要恢复使用自定义材质的刚体，请先注册同名材质。
## 12. TLP2D.World

一个世界拥有刚体、缓存的接触、求解器/时间步/休眠设置、重力、可选的矩形边界、`DynAABBTree` 与 `SpatialHashMap` 宽相。默认宽相模式为 `'hybrid'`：Static 刚体放在空间哈希中，Dynamic/Kinematic 刚体放在动态 AABB 树中；`'hash'` 把所有刚体放入空间哈希，`'tree'` 把所有刚体放入动态树。世界 ID 在 Lua 状态生命周期内唯一。

### 默认值与常量

`World.create()` 用以下设置初始化每个世界；对应的 `Default*` 常量导出在 `TLP2D.World` 上：

| 设置 | 默认值 | 常量 / setter |
|---|---:|---|
| 重力 | `(0, 0)` | `setGravity` |
| 速度求解迭代次数 | 8 | `DefaultSolverIterations = 8`，`getSolverIterations` / `setSolverIterations` |
| 每次推进的物理子步数 | 1 | `DefaultSubSteps = 1`，`setSubSteps` |
| 位置求解迭代次数 | 4 | `DefaultPositionIterations = 4`，`setPositionIterations` |
| 位置修正比例 | 0.8 | `DefaultPositionCorrection = 0.8`，`setPositionCorrection` |
| 穿透容差（slop） | 0.005 | `DefaultPenetrationSlop = 0.005`，`setPenetrationSlop` |
| 恢复系数速度阈值 | 0.5 | `DefaultRestitutionThreshold = 0.5`，`setRestitutionThreshold` |
| 固定时间步 | 1/60 秒 | `DefaultFixedTimeStep = 1/60`，`setFixedStep` |
| 每次 tick 最大固定步数 | 8 | `DefaultMaxSubSteps = 8`，`setFixedStep` |
| 休眠 | 启用 | `setSleepingEnabled` |
| 休眠线速度阈值 | 0.05 | `DefaultSleepLinearThreshold = 0.05`，`setSleepSettings` |
| 休眠角速度阈值 | 0.05 | `DefaultSleepAngularThreshold = 0.05`，`setSleepSettings` |
| 休眠时间阈值 | 0.25 秒 | `DefaultSleepTimeThreshold = 0.25`，`setSleepSettings` |
| 空间哈希网格大小 | 当前 `SpatialHashMap.DefaultGridSize`（50） | `SpatialHashMap.DefaultGridSize`、`setGridSize`、`World.create({gridSize=...})` |
| 空间哈希单元素最大单元数 | 当前 `SpatialHashMap.DefaultMaximumCells`（100000） | `SpatialHashMap.DefaultMaximumCells`、`setSpatialHashMapMaximumCells`、`World.create({maximumCells=...})` |
| 宽相模式 | `'hybrid'` | `setBroadphase` / `getBroadphase` |
| 边界 | 无 | `setBoundary` |
| 刚体 ID / 最新刚体 ID | 从 0 开始，首刚体为 1 | 单调，永不复用 |
| 固定步累加器 | 0 | `getFixedStep` |

### 物理步执行顺序

推进前，`tick`/`step` 会检查每个刚体是否引用已注册的材质；否则直接报错且不推进。每个物理步（一次固定 tick，或 `World.step` 的 `subSteps` 之一）随后按以下顺序执行：

1. 持久步计数器递增；积分清醒的 Dynamic 刚体（先加重力加速度，再乘指数材质阻尼，最后按速度积分），并按给定速度积分 Kinematic 刚体。
2. 对有形状且清醒的 Dynamic 刚体执行世界边界约束（按 AABB 分别在 X、Y 方向无摩擦位置钳制，并清零被修正的速度分量）。
3. 为发生变化的刚体刷新变换/AABB 与宽相放置（`setBroadphase`、`setGridSize` 及脏刚体会被同步）。
4. 宽相：每个有形状的清醒 Dynamic 刚体以及每个有形状且正在运动的 Kinematic 刚体查询当前配置的宽相。默认 `'hybrid'` 模式中 Static 刚体存放在空间哈希、Dynamic/Kinematic 刚体存放在动态 AABB 树；活跃刚体查询动态树，当静态体相对活跃体较少时改为每个静态 AABB 查询一次动态树（命中按活跃刚体缓冲，并在该刚体自身的树结果之前处理）。否则 hybrid 用哈希查询静态体、用树查询 Dynamic/Kinematic 刚体。`'hash'` 只查询空间哈希，`'tree'` 只查询动态树。每步每个无序对只测试一次，且只有至少包含一个 Dynamic 刚体的配对才能产生接触。
5. 刷新或停用缓存接触：本步未被看到且任一端点参与宽相查询的接触会停用；休眠/静态缓存接触保留。新接触使用参考面/入射面裁剪并带持久 feature ID。
6. 根据活跃 Dynamic–Dynamic 接触重建岛屿、传播唤醒状态，并唤醒被运动 Kinematic 接触到的 Dynamic 刚体。
7. 准备接触（组合摩擦/恢复系数、有效质量、仅为新建或重新激活的接触一次性计算速度偏置、锚点；过期冲量清零）。跨步持续接触不会获得恢复系数偏置。
8. 热启动：施加缓存的法向/切向冲量。
9. 对活跃接触执行 `iterations` 次速度求解迭代（顺序冲量、静/动摩擦、新建/重新激活接触高于阈值的恢复系数），并把缓存的边界平面作为无摩擦平动约束投影（将法向速度分量钳制为零）。
10. 执行 `positionIterations` 次位置修正迭代，应用 slop 与修正比例；位置修正会通过接触点的有效质量同时包含角修正。
11. 更新休眠计时器，让低运动岛屿进入休眠（速度清零）。

禁用休眠时 Dynamic 始终清醒；非 Dynamic 始终视为清醒。调用刚体 setter、形状/材质修改、重力变化（数值不同时）、休眠设置修改、边界修改以及禁用休眠时，会按各函数说明唤醒目标动态刚体或全部动态刚体。

### 世界生命周期

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.create(options?)` | `WorldID` | 创建独立世界并返回正整数 ID。可选 `options` 表只接受 `gridSize`（正有限单元大小）与 `maximumCells`（正整数的单元素单元上限）；未知选项或非法值会在分配世界 ID 之前报错。 |
| `World.exists(worldID)` | boolean | `worldID` 是否为存活世界。 |
| `World.destroy(worldID)` | — | 销毁世界、全部刚体与缓存接触。世界不存在时报错（错误信息区分世界 0 / 从未创建或已销毁）。 |
| `World.clearBodies(worldID)` | — | 移除所有刚体与缓存接触，同时保留世界、设置与单调刚体 ID 计数器。OO 刚体包装器失效。 |
| `World.hasBody(worldID, bodyID)` | boolean | 存活世界是否包含该刚体。世界非法时报错；刚体不存在返回 false。 |

### 刚体

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.createStaticBody(worldID)` | `BodyID` | 在 `(0, 0)` 创建 Static 刚体，旋转/速度 0、形状 None、使用当前默认材质 ID（没有默认材质时为 0）。 |
| `World.createKinematicBody(worldID)` | `BodyID` | 创建相同初始状态的 Kinematic 刚体。 |
| `World.createDynamicBody(worldID)` | `BodyID` | 创建相同初始状态的 Dynamic 刚体。 |
| `World.destroyBody(worldID, bodyID)` | — | 移除刚体、其空间哈希与动态树元素，以及所有与它相关的缓存接触。世界或刚体非法时报错。 |
| `World.getBodyType(worldID, bodyID)` | `BodyType` | Static（1）、Kinematic（2）或 Dynamic（3）。 |
| `World.iterateBodyIDs(worldID)` | iterator, list, index | 按世界创建顺序遍历存活刚体 ID 的泛型 for 三元组（类似 `ipairs`）。迭代过程中不要增删刚体。 |

### 位姿与运动（setter 会唤醒刚体）

位置、旋转、速度与角速度 setter 校验有限数字，并在目标是 Dynamic 时唤醒它；当 `bodyID` 为 Static/Kinematic 时唤醒世界内全部 Dynamic 刚体。形状/材质修改也会唤醒刚体（见下节）。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getBodyPosition(worldID, bodyID)` | `x, y` | 世界坐标位置。 |
| `World.setBodyPosition(worldID, bodyID, x, y)` | — | 传送到 `(x, y)`，标记变换/AABB 需更新。 |
| `World.changeBodyPosition(worldID, bodyID, dx, dy)` | — | 平移 `(dx, dy)`。 |
| `World.getBodyRotation(worldID, bodyID)` | number | 旋转弧度。 |
| `World.setBodyRotation(worldID, bodyID, rotation)` | — | 设置旋转弧度并刷新几何。 |
| `World.changeBodyRotation(worldID, bodyID, deltaRotation)` | — | 增加 `deltaRotation` 弧度。 |
| `World.getBodyVelocity(worldID, bodyID)` | `vx, vy` | 线速度（单位/秒）。 |
| `World.setBodyVelocity(worldID, bodyID, vx, vy)` | — | 设置线速度（单位/秒）。 |
| `World.changeBodyVelocity(worldID, bodyID, dvx, dvy)` | — | 给线速度增加 `(dvx, dvy)`。 |
| `World.getBodyAngularVelocity(worldID, bodyID)` | number | 角速度（弧度/秒）。 |
| `World.setBodyAngularVelocity(worldID, bodyID, angularVelocity)` | — | 设置角速度（弧度/秒）。 |
| `World.changeBodyAngularVelocity(worldID, bodyID, deltaAngularVelocity)` | — | 增加角速度（弧度/秒）。 |
| `World.getBodyAABB(worldID, bodyID)` | `minX, minY, maxX, maxY` | 当前世界空间轴对齐包围盒（基于缓存的变换/质量数据，必要时更新）。无形状刚体的包围盒为引擎计算的退化/零尺寸盒。 |

### 材质、形状与质量

修改刚体材质或形状会唤醒刚体（或当目标是非 Dynamic 时唤醒全部 Dynamic 刚体），使缓存的质量/惯量/AABB 数据失效，并清除该刚体的缓存接触。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getBodyMaterial(worldID, bodyID)` | `MaterialID` | 刚体材质 ID（没有材质时为 0）。 |
| `World.setBodyMaterial(worldID, bodyID, material)` | — | 按 ID、注册名称或记录设置材质；未知材质报错。 |
| `World.getBodyShape(worldID, bodyID)` | `BodyShape` | None(0)、Circle(1)、Rectangle(2) 或 Polygon(3)。 |
| `World.getBodyData(worldID, bodyID)` | `ShapeData` | 形状负载的独立副本：圆形半径（数字）、矩形 `{width, height}` 副本、多边形深拷贝顶点，或无形状时 `0`。 |
| `World.setBodyShapeCircle(worldID, bodyID, radius)` | — | 将形状替换为圆形；`radius` 必须是有限数字且 > 0。 |
| `World.setBodyShapeRectangle(worldID, bodyID, width, height)` | — | 将形状替换为以刚体原点为中心的矩形；完整 `width`/`height` 必须是有限数字且 > 0。 |
| `World.setBodyShapePolygon(worldID, bodyID, vertices)` | — | 将形状替换为**刚体局部空间**凸多边形；顶点会校验、克隆并归一化为逆时针（规则见第 9 节）。 |
| `World.getBodyRadius(worldID, bodyID)` | number | 圆形返回半径，其他形状返回 `0`。 |
| `World.getBodyVertices(worldID, bodyID)` | `Vertex[]` | 变换后世界空间顶点的独立副本：矩形 4 个、多边形 N 个、圆形/无形状为空。 |
| `World.getBodyShapeRadiusOrVertices(worldID, bodyID)` | number 或 `Vertex[]` | 圆形返回半径；其他返回世界空间顶点副本（无形状为空）。 |
| `World.getBodyMass(worldID, bodyID)` | `mass, inverseMass` | 由密度 × 面积计算的质量与逆质量；Static/Kinematic 与无形状刚体返回 `0, 0`。Dynamic 有形状刚体没有材质（或材质未知）时报错。 |
| `World.getBodyAngularMass(worldID, bodyID)` | `angularMass, inverseAngularMass` | 绕刚体原点的转动惯量及其倒数；Static/Kinematic 与无形状刚体返回 `0, 0`。Dynamic 有形状刚体没有材质（或材质未知）时报错。 |

### 求解器、时间步与重力设置

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getSolverIterations(worldID)` | integer | 每个物理步的速度求解迭代次数。 |
| `World.setSolverIterations(worldID, iterations)` | — | 设置速度求解迭代次数。正数向下取整且至少为 1；`<= 0` 重置为 `DefaultSolverIterations`（8）。非数字/非有限报错。 |
| `World.getSubSteps(worldID)` | integer | 每次直接步进或固定 tick 的等长物理子步数。 |
| `World.setSubSteps(worldID, subSteps)` | — | 正数向下取整且至少为 1；`<= 0` 重置为 `DefaultSubSteps`（1）。 |
| `World.getPositionIterations(worldID)` | integer | 每个物理步的位置修正迭代次数。 |
| `World.setPositionIterations(worldID, iterations)` | — | 正数向下取整且至少为 1；`<= 0` 重置为 `DefaultPositionIterations`（4）。 |
| `World.getPositionCorrection(worldID)` | number | 每次位置迭代修正剩余穿透的比例，范围 [0, 1]。 |
| `World.setPositionCorrection(worldID, correction)` | — | 有限数字，闭区间 [0, 1]。 |
| `World.getPenetrationSlop(worldID)` | number | 位置求解器容忍的穿透深度。 |
| `World.setPenetrationSlop(worldID, slop)` | — | 非负有限数字。 |
| `World.getRestitutionThreshold(worldID)` | number | 抑制恢复系数偏置的接近速度阈值（仅对新撞击或重新激活的接触生效）。 |
| `World.setRestitutionThreshold(worldID, threshold)` | — | 非负有限数字。 |
| `World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps?)` | — | 配置 `World.tick`。`fixedDeltaTime` 为有限数字且 > 0，或传 `nil` 禁用固定步并重置累加器。可选 `maxSubSteps`（默认保持当前值）会向下取整且必须 >= 1。校验是原子的：非法输入不会改变任何设置。 |
| `World.getFixedStep(worldID)` | `fixedDeltaTime, maxSubSteps, accumulator` | 当前固定步长（秒，禁用时为 `nil`）、每次 tick 最大固定步数、未消费的小数累加时间（秒）。 |
| `World.setGravity(worldID, gx, gy)` | — | 设置世界重力加速度（单位/秒²），每个物理步在阻尼/积分前作用于清醒的 Dynamic 刚体。任一数值改变时唤醒所有 Dynamic 刚体；数值相同则不做任何事。 |
| `World.getGravity(worldID)` | `gx, gy` | 当前重力加速度。 |

### 休眠

Static 与 Kinematic 始终报告清醒，不能休眠。通过活跃 Dynamic–Dynamic 接触相连的 Dynamic 刚体组成岛屿：只有当所有成员线速度不高于线速度阈值、角速度绝对值不高于角速度阈值，并持续至少 `timeThreshold` 秒时，整个岛屿才进入休眠。休眠会清零速度，并跳过这些刚体的积分、宽相查询与求解；它们的接触保留在缓存中且 `solve = false`。唤醒其中一个成员会通过活跃接触唤醒整个岛屿。运动的 Kinematic 接触休眠 Dynamic 时会将其唤醒（在其持续运动期间阻止休眠）。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.isBodyAwake(worldID, bodyID)` | boolean | Static/Kinematic 始终 true；Dynamic 休眠时为 false。 |
| `World.wakeBody(worldID, bodyID)` | — | 唤醒休眠的 Dynamic 刚体（重置休眠计时器；唤醒会在下一步通过岛屿传播）。对 Static/Kinematic 调用会唤醒所有 Dynamic 刚体。 |
| `World.sleepBody(worldID, bodyID)` | — | 立即让 Dynamic 刚体休眠并清零速度；对 Static/Kinematic 无效。 |
| `World.setSleepingEnabled(worldID, enabled)` | — | 布尔值。禁用休眠会唤醒所有 Dynamic 刚体；启用后低运动岛屿会随时间再次入睡。 |
| `World.getSleepingEnabled(worldID)` | boolean | 当前自动休眠开关。 |
| `World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)` | — | 设置非负有限休眠阈值并唤醒所有 Dynamic 刚体。线速度阈值比较速度（非平方值）；角速度阈值比较角速度绝对值；时间阈值单位为秒。 |
| `World.getSleepSettings(worldID)` | `linearThreshold, angularThreshold, timeThreshold` | 当前休眠阈值。 |

### 边界与宽相配置

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getBoundary(worldID)` | `minX?, minY, maxX, maxY` | 未启用时返回 `nil, 0, 0, 0`；否则返回四个边界数值。 |
| `World.setBoundary(worldID, minX?, minY?, maxX?, maxY?)` | — | 设置矩形边界（`minX < maxX`、`minY < maxY`、全部有限）并唤醒所有 Dynamic 刚体。不传参数或四个参数全为 `nil` 会移除边界并唤醒所有 Dynamic 刚体。部分参数或非法参数报错。边界是有形状 Dynamic 刚体的无摩擦位置约束：按 AABB 在 X、Y 方向依次钳制到边界内，并清零被修正的速度分量；在每次速度求解迭代中，碰到的边界平面还会作为无摩擦平动约束投影，使静止堆叠获得支撑并可以休眠。需要摩擦、反弹、旋转或接触力时请使用 Static 刚体。 |
| `World.getGridSize(worldID)` | number | 空间哈希单元大小（世界单位）。 |
| `World.setGridSize(worldID, size)` | — | 设置正有限单元大小并重建所有放置。非法大小（或已有元素占用超过最大单元数上限）会报错且不改变世界。 |
| `World.getSpatialHashMapMaximumCells(worldID)` | integer | 当前单元素空间哈希单元占用上限。 |
| `World.setSpatialHashMapMaximumCells(worldID, maximumCells)` | — | 设置上限（正整数）。会先按新上限校验所有已放置元素的占用；出错时不改变上限与放置。 |
| `World.getBroadphase(worldID)` | string | 当前宽相模式：`'hybrid'`、`'hash'` 或 `'tree'`。 |
| `World.setBroadphase(worldID, mode)` | — | 切换宽相模式（默认 `'hybrid'`，也可 `'hash'`、`'tree'`）。把现有有形状刚体的放置迁移到新的结构，不改变刚体位置、接触或休眠状态。非法模式报错 `bad argument #2 'mode': 'hybrid', 'hash' or 'tree' expected got ...`。 |

### 步进

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.tick(worldID, deltaTime)` | integer | 固定时间步入口。校验 `deltaTime` 为有限数字（否则报错）。非正数不推进并返回 0。启用固定步（默认）时，把 `deltaTime` 加入累加器，最多执行 `maxSubSteps` 个固定步（每个固定步再拆成 `subSteps` 个物理步）。若达到上限后仍有完整步积压，会丢弃积压（只保留小数余量）。返回实际执行的固定步数。若之前用 `setFixedStep(worldID, nil)` 禁用了固定步，则直接按 `deltaTime` 经 `subSteps` 推进并返回 1。 |
| `World.step(worldID, deltaTime)` | — | 直接步进入口。校验 `deltaTime` 为有限数字（非正数不做任何事且无返回值），绕过固定步累加器，把 `deltaTime` 按 `subSteps` 等分为多个物理步推进。具有确定性，适合测试或自建固定步循环。 |

使用建议：

- 实时游戏每帧调用一次 `World.tick(worldID, frameDeltaTime)`；累加器吸收可变帧时间并按 1/60 秒固定步运行。若慢帧导致追赶尖峰，可降低 `maxSubSteps` 或增大 `fixedDeltaTime`。
- 自己掌控计时循环或需要精确确定性步进时，使用 `World.step(worldID, dt)`（或禁用固定步后调用 `tick`）。
- 求解器 `iterations`（默认 8，堆叠通常 8–12）是每个物理步内对缓存接触的迭代次数。`subSteps` 把一次推进拆成更多更小的物理步（比增加迭代更昂贵，适用于速度极大或交互非常刚硬的情况）。性能调优时优先提高迭代次数/位置修正质量，再考虑增加子步。

### 接触调试接口

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getContactCount(worldID)` | integer | 活跃缓存接触数量（包含休眠接触）。 |
| `World.getContacts(worldID)` | `ContactSnapshot[]` | 活跃接触的全新独立调试快照。字段包括 `bodyID1 < bodyID2`、`normalX, normalY`（从 body 1 指向 body 2 的单位法线）、`depth`、`pointCount`、`solve`（休眠/不参与求解的接触为 false）和 `points`。每个点包含 `x, y`（世界空间接触位置）、`depth`、稳定 `featureID` 以及累计 `normalImpulse` / `tangentImpulse`。每次调用都新分配表。 |

```lua
for _, contact in ipairs(TLP2D.World.getContacts(worldID)) do
	print(contact.bodyID1, contact.bodyID2, contact.normalX, contact.normalY, contact.depth, contact.pointCount)
end
```

### 序列化

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.serialize(worldID)` | string | 把世界全部刚体序列化为快照字符串；材质按名称保存，使用当前 `Serializer` 后端。刚体状态非法时报错。 |
| `World.deserialize(worldID, bodiesBuffer)` | — | 完整解码并校验快照后，原子替换世界的刚体。非法输入报错且不修改世界。保留设置（重力、时间步/求解器/休眠、边界、宽相模式、网格大小、最大单元数）；接触从头重建；成功后旧的刚体 ID 与 OO 包装器失效；恢复的刚体从清醒状态开始，不保存清醒/休眠状态。 |

```lua
local snapshot = TLP2D.World.serialize(worldID)
TLP2D.Material.register("Clay", 1.8, 0.05, 0.6, 0.5, TLP2D.Material.FrictionCombine.Average, 0.2, 0.1)
TLP2D.World.deserialize(worldID, snapshot) -- 自定义 "Clay" 材质必须先注册
```
## 13. 面向对象 API

当 `TLP2D.Object` 为 true（所有支持的运行时，包括 WOS 与 Luau）时，`TLP2D.WorldObject` 与 `TLP2D.BodyObject` 提供围绕函数式 API 的轻量表封装。它们保存世界/刚体 ID，并把每个操作委托给 `TLP2D.World`；行为与报错与函数式函数一致。

```lua
local w = TLP2D.WorldObject.new()
local floor = w:newStaticBody()
floor:setShapeRectangle(40, 2)
floor:setPosition(0, -1)

local ball = w:newDynamicBody()
ball:setShapeCircle(1)
ball:setMaterial("Rubber")
ball:setPosition(0, 5)

w:setGravity(0, -9.8)
w:tick(1 / 60)

for _, body in w:iterateBodies() do
	print(body:getID(), body:exists())
end
w:delete()
```

### 包装器生命周期与所有权

- `WorldObject.new(options?)` 创建使用可选 `{gridSize, maximumCells}`（与 `World.create` 相同）的新世界并返回其包装器。包装器字段：`_worldID`（删除后为 0）与 `_bodies`（其拥有的刚体包装器）。刚体包装器字段：`_world`（所属 WorldObject）与 `_bodyID`（删除后为 0）。
- 世界强引用其全部刚体包装器。刚体包装器在其被删除、调用 `world:clearBodies()`、`world:deserialize()` 成功、刚体通过函数式 API 销毁、或世界被删除/销毁时不再指向存活刚体。通过 OO API 删除或被 clear/delete/deserialize 失效的包装器报告 `getID() == 0`；通过函数式 API 直接销毁刚体的包装器保留旧 ID、`exists() == false`，其他方法会抛错。失效包装器的 `delete()` 是安全空操作并返回 `false`（`WorldObject:delete` 无返回值）；其他方法委托给 World API 因此会报错。
- 终结器支持自动清理：被回收的存活 WorldObject 会删除其世界，被回收的存活 BodyObject 会删除其刚体。由于世界强引用其刚体包装器，通常世界与刚体包装器会一起被回收，终结器在它们不可达时运行。Lua 5.1/LuaJIT 与 Luau（若 `newproxy` 可用）使用存放在包装器中的小型 newproxy 哨兵；Lua 5.2+（以及没有 `newproxy` 的 Luau）使用表 `__gc`；WOS 使用 `system.utils.Proxy.setMetatable`。部分嵌入运行时（包括 `luau-web` WASM 测试运行时）不会运行终结器；不要把终结器时机用于玩法逻辑——不再使用时请显式调用 `delete()`。

### BodyObject 方法

| 方法 | 返回 | 说明 |
|---|---|---|
| `body:delete()` | boolean | 销毁世界中的存活刚体并将此包装器移出世界的包装器列表。可重复调用；仅实际删除存活刚体时返回 true。 |
| `body:getID()` | `BodyID` | 刚体 ID，删除后为 0。 |
| `body:getWorld()` | `WorldObject` | 所属世界包装器。 |
| `body:exists()` | boolean | 底层刚体是否在存活世界中存在。 |
| `body:getType()` | `BodyType` | Static、Kinematic 或 Dynamic。 |
| `body:getPosition()` | `x, y` | 位置。 |
| `body:setPosition(x, y)` | — | 传送（校验有限值并唤醒）。 |
| `body:changePosition(dx, dy)` | — | 平移（校验有限增量并唤醒）。 |
| `body:getVelocity()` | `vx, vy` | 线速度。 |
| `body:setVelocity(vx, vy)` | — | 设置线速度（唤醒）。 |
| `body:changeVelocity(dvx, dvy)` | — | 增加速度增量（唤醒）。 |
| `body:getRotation()` | number | 旋转弧度。 |
| `body:setRotation(rotation)` | — | 设置旋转（唤醒并刷新几何）。 |
| `body:changeRotation(deltaRotation)` | — | 增加旋转增量（唤醒）。 |
| `body:getAngularVelocity()` | number | 角速度（弧度/秒）。 |
| `body:setAngularVelocity(angularVelocity)` | — | 设置角速度（唤醒）。 |
| `body:changeAngularVelocity(deltaAngularVelocity)` | — | 增加角速度增量（唤醒）。 |
| `body:getMaterial()` | `MaterialID` | 当前材质 ID。 |
| `body:setMaterial(material)` | — | 按 ID、名称或记录设置材质（唤醒并刷新质量/接触）。 |
| `body:getShape()` | `BodyShape` | 形状枚举值。 |
| `body:getShapeData()` | `ShapeData` | 形状负载的独立副本。 |
| `body:getRadius()` | number | 圆形半径，其他形状为 0。 |
| `body:getVertices()` | `Vertex[]` | 世界空间顶点的独立副本。 |
| `body:getRadiusOrVertices()` | number 或 `Vertex[]` | 圆形返回半径，否则返回世界空间顶点。 |
| `body:getAABB()` | `minX, minY, maxX, maxY` | 世界空间 AABB。 |
| `body:getMass()` | `mass, inverseMass` | 质量与逆质量（非 Dynamic 返回 0, 0）。 |
| `body:getAngularMass()` | `angularMass, inverseAngularMass` | 绕原点的转动惯量及其倒数。 |
| `body:isAwake()` | boolean | 是否清醒（非 Dynamic 始终 true）。 |
| `body:wake()` | — | 唤醒动态刚体并重置休眠计时器；对非 Dynamic 调用会唤醒全部动态刚体。 |
| `body:sleep()` | — | 立即让动态刚体休眠并清零速度；对非 Dynamic 无效。 |
| `body:setShapeCircle(radius)` | — | 将形状替换为圆形（半径 > 0 且有限）。 |
| `body:setShapePolygon(vertices)` | — | 将形状替换为局部空间凸多边形（校验并归一化为逆时针）。 |
| `body:setShapeRectangle(width, height)` | — | 将形状替换为居中矩形（完整宽高 > 0 且有限）。 |

### WorldObject 方法

| 方法 | 返回 | 说明 |
|---|---|---|
| `TLP2D.WorldObject.new(options?)` | `WorldObject` | 创建包装新世界的包装器；`options` 与 `World.create` 一样接受 `{gridSize, maximumCells}`（用点号调用，不是冒号）。 |
| `world:delete()` | — | 销毁底层世界并使所有拥有的刚体包装器失效。可重复调用（后续为空操作）。 |
| `world:getID()` | `WorldID` | 底层世界 ID，删除后为 0。 |
| `world:exists()` | boolean | 底层世界是否存活。 |
| `world:newStaticBody()` | `BodyObject` | 创建并包装 Static 刚体。 |
| `world:newKinematicBody()` | `BodyObject` | 创建并包装 Kinematic 刚体。 |
| `world:newDynamicBody()` | `BodyObject` | 创建并包装 Dynamic 刚体。 |
| `world:getBodyCount()` | integer | 世界包装器列表中当前的刚体包装器数量。通常等于通过包装器创建且存活的刚体数；通过函数式 API 直接销毁的刚体，其包装器会留在列表中直到被删除。 |
| `world:iterateBodies()` | iterator, list, index | 按创建顺序遍历世界刚体包装器的泛型 for 三元组（类似 `ipairs`）。若可能通过函数式 API 销毁过刚体，请用 `body:exists()` 检查。 |
| `world:clearBodies()` | — | 移除世界所有刚体/接触并使所有拥有的包装器失效。 |
| `world:getBoundary()` | `minX?, minY, maxX, maxY` | 边界数值，未启用时为 `nil, 0, 0, 0`。 |
| `world:setBoundary(minX?, minY?, maxX?, maxY?)` | — | 设置边界，或不传参数/全 nil 清除。 |
| `world:getSolverIterations()` | integer | 速度求解迭代次数。 |
| `world:setSolverIterations(iterations)` | — | 设置速度求解迭代次数（`<= 0` 重置为默认）。 |
| `world:getSubSteps()` | integer | 每次推进的物理子步数。 |
| `world:setSubSteps(subSteps)` | — | 设置物理子步数（`<= 0` 重置为默认）。 |
| `world:getPositionIterations()` | integer | 位置修正迭代次数。 |
| `world:setPositionIterations(iterations)` | — | 设置位置修正迭代次数（`<= 0` 重置为默认）。 |
| `world:getPositionCorrection()` | number | [0, 1] 内的位置修正比例。 |
| `world:setPositionCorrection(correction)` | — | 设置 [0, 1] 内的位置修正比例。 |
| `world:getPenetrationSlop()` | number | 穿透容差。 |
| `world:setPenetrationSlop(slop)` | — | 设置非负穿透容差。 |
| `world:getRestitutionThreshold()` | number | 恢复系数速度阈值。 |
| `world:setRestitutionThreshold(threshold)` | — | 设置非负恢复系数速度阈值。 |
| `world:setFixedStep(fixedDeltaTime, maxSubSteps?)` | — | 配置固定步；`fixedDeltaTime = nil` 禁用并重置累加器。 |
| `world:getFixedStep()` | `fixedDeltaTime?, maxSubSteps, accumulator` | 固定步配置与累加器。 |
| `world:setGravity(gx, gy)` | — | 设置重力加速度。 |
| `world:getGravity()` | `gx, gy` | 当前重力加速度。 |
| `world:setSleepingEnabled(enabled)` | — | 启用/禁用自动休眠。 |
| `world:getSleepingEnabled()` | boolean | 是否启用休眠。 |
| `world:setSleepSettings(linearThreshold, angularThreshold, timeThreshold)` | — | 设置休眠阈值（唤醒全部动态刚体）。 |
| `world:getSleepSettings()` | `linearThreshold, angularThreshold, timeThreshold` | 当前休眠阈值。 |
| `world:getContactCount()` | integer | 活跃缓存接触数量。 |
| `world:getContacts()` | `ContactSnapshot[]` | 全新独立的接触调试快照。 |
| `world:serialize()` | string | 序列化全部刚体（材质按名称保存）。 |
| `world:deserialize(bodiesBuffer)` | — | 校验并原子替换全部刚体；拥有的刚体包装器仅在成功后失效。 |
| `world:getGridSize()` | number | 空间哈希单元大小。 |
| `world:setGridSize(size)` | — | 修改单元大小并重建放置。 |
| `world:getSpatialHashMapMaximumCells()` | integer | 单元素空间哈希单元占用上限。 |
| `world:setSpatialHashMapMaximumCells(maximumCells)` | — | 设置上限（按现有占用原子校验）。 |
| `world:getBroadphase()` | string | 当前宽相模式。 |
| `world:setBroadphase(mode)` | — | 设置宽相模式（`'hybrid'`、`'hash'`、`'tree'`）。 |
| `world:tick(deltaTime)` | integer | 固定时间步推进；返回执行的固定步数（见 `World.tick`）。 |
| `world:step(deltaTime)` | — | 经子步直接推进（见 `World.step`）。 |

## 14. 调参、运行时说明与限制

### 性能与稳定性调参

| 参数 | 默认值 | 实用建议 |
|---|---:|---|
| `iterations` / `setSolverIterations` | 8 | 堆叠和刚性堆积使用 8–12；更高迭代能让接触更好收敛。优先提高它，再考虑增加 `subSteps`。 |
| `subSteps` | 1 | 将一次推进拆成多个更小的物理步，适用于速度很快的运动或外部计时循环；CPU 开销大致线性增长。 |
| `positionIterations` | 4 | 通常 3–6 足够；每次迭代修正超出 slop 的穿透。 |
| `positionCorrection` | 0.8 | 每次位置迭代修正的剩余穿透比例；常用 0.5–0.8，设为 0 禁用位置修正。 |
| `penetrationSlop` | 0.005 | 允许的小幅重叠，用于防止抖动；更小的值让堆叠更紧，但需要更多修正工作。 |
| `restitutionThreshold` | 0.5 | 新建/重新激活的接触接近速度高于该值才反弹，低于该值按非弹性处理；持续静止的接触不会获得恢复系数。 |
| `fixedStep` / `maxSubSteps` | 1/60 秒 / 8 | 调整 `maxSubSteps` 限制慢帧时追赶计算的开销；过多积压会被丢弃，只保留小数余量。 |
| `gridSize` | 50 | 空间哈希单元大小（默认来自 `TLP2D.SpatialHashMap.DefaultGridSize`）。接近典型刚体尺寸：太小会让单个刚体占很多单元，太大则候选变多。 |
| `maximumCells` | 100000 | 单元素单元占用安全上限（默认来自 `TLP2D.SpatialHashMap.DefaultMaximumCells`）。合法巨型刚体占用更多单元时可调高；调低可尽早发现错误的网格设置。 |
| `broadphase` | `'hybrid'` | `'hybrid'` 将 Static 刚体放在空间哈希、Dynamic/Kinematic 刚体放在动态 AABB 树；`'hash'` 与 `'tree'` 强制只使用单一结构。 |
| 休眠设置 | 0.05 / 0.05 / 0.25 秒 | 调高阈值/时间可更积极休眠；降低它们可让堆叠保持更灵敏、保持清醒。 |
| 材质 | 见第 8 节 | 恢复系数取两者较小值；摩擦采用优先级最高的组合规则。阻尼每步以指数形式作用于动态刚体，有助于沉降。 |

### 确定性步进

- 需要可复现模拟时，使用 `World.step(worldID, fixedDt)`（或在 `World.setFixedStep(worldID, nil)` 后调用 `World.tick`），避免依赖真实帧时间。刚体 ID 单调分配、接触缓存与 feature ID 是确定性的，材质遍历按注册顺序进行。
- 对于相同的 `deltaTime` 输入序列，默认固定步模式下的 `World.tick` 也是确定性的。
- `Serializer.type == "Default"` 的快照缓冲是确定性文本；`LJBuffer` 缓冲是与运行时相关的二进制数据。

### 运行时与沙箱说明

- 环境检测先检查显式环境参数（如果提供），再通过 `pcall` 探测 WOS 脚本标记、LuaJIT，最后使用 `_VERSION`（Lua 各版本与 `Luau`）。引擎顶层不需要写入全局变量，也不需要读取特权库，因此可以在受限沙箱中干净加载；编译后的引擎已通过验证：零全局写入，全局读取全部位于沙箱白名单内。
- WOS/NecroDancer：把 `dist/TinyLuaPhysics2D.lua`（UTF-8、LF、无 BOM，可在 Lua 5.1–5.5 与 LuaJIT 上用 `require` 加载）直接作为 `TinyLuaPhysics2D.lua` 模组脚本使用。WOS 上序列化在可用时使用 `system.utils.serial.LJBuffer`；对象终结器使用 `system.utils.Proxy`。
- LuaJIT 2.1 在可用时使用 `string.buffer` 作为 `LJBuffer` 序列化后端；其他运行时全部使用可移植的 `Default` 后端。
- Luau：库源码保持在 Lua 5.1 兼容子集内，可在 Luau（使用 `luau-web` WASM 运行时测试）中运行。Luau 没有 `load`、`require`、`collectgarbage` 或 `bit`；库在运行时完全不使用它们（字节码审计同时覆盖标准版与压缩版），`Serializer.type` 为 `"Default"`。`TLP2D.Object` 为 true；有 `newproxy` 时用作包装器终结器哨兵，否则安装表 `__gc`（注意 `luau-web` 不会运行终结器，请显式调用 `delete()`）。
- LuaLS（sumneko.lua）可通过 `dist/TinyLuaPhysics2D.lua` 中的类型标注理解所有公开类型、字段与方法；`TLP2D.WorldID`、`TLP2D.BodyID`、`TLP2D.MaterialRef`、`TLP2D.ShapeData`、`TLP2D.ContactSnapshot` 等别名均已在文件中定义。

### 已知限制

- 没有接触之外的关节/约束（仅有接触、无摩擦世界边界与重力）；没有连续碰撞检测（高速/小尺寸物体请使用更小的固定步或子步）；没有碰撞层/掩码、传感器或碰撞回调/事件。
- 位置修正通过接触点有效质量同时进行线性和角修正；极端质量比和初始深穿透可能需要更多位置/速度迭代或更小步长。
- 世界边界是无摩擦、仅平动的约束；需要摩擦、旋转或反弹的地面/墙壁请使用 Static 刚体。
- 序列化只保存刚体及其状态/形状/材质名称；不保存世界设置、清醒/休眠状态、接触缓存、冲量、关节或自定义应用数据。恢复的刚体从清醒状态开始；恢复前需按名称重新注册自定义材质。
- 世界设置、材质与预定义形状是全局注册表/模块表；`Material.reset()` / `Shape.reset()` 不会迁移已有刚体/世界。
