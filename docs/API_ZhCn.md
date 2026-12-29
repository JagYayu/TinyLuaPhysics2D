# TinyLuaPhysics2D API 参考

[English](API.md) | **简体中文** · [README](../README_ZhCn.md) · [基准测试](BENCHMARKS_ZhCn.md) · [更新日志](CHANGELOG_ZhCn.md)

本参考对应 TinyLuaPhysics2D **1.1.0**。本库是单文件纯 Lua 实现，无外部依赖。所有公开模块都挂在 `require` 返回的表上（直接加载文件时即全局 `TLP2D`）。

## 1. 约定与类型

### 坐标、单位与形状

- 世界坐标为二维 `(x, y)`。单位任意，只要保持一致（例如米或瓦片）。
- 旋转与角速度使用弧度、弧度/秒。正方向把局部 +X 转向 +Y（+Y 朝上时为逆时针）。
- 重力为加速度，单位/秒²。引擎不假定方向；常用 `World.setGravity(worldID, 0, -9.8)`。
- 圆形保存正 `radius`。矩形保存完整 `width` 与 `height`，以碰撞体/触发器原点为中心（不是半宽高）。多边形保存凸顶点；输入绕序会规范化为逆时针。
- 顶点与点为两元素数组 `{x, y}`（`v[1]`、`v[2]`）。`Collision` 辅助函数接收**世界空间**顶点；`setColliderShapePolygon` / `setTriggerShapePolygon` 接收**碰撞体/触发器局部**顶点，随后由碰撞体/触发器位姿及其所属刚体位姿变换到世界空间。
- 碰撞体/触发器拥有独立位姿：`世界位姿 = 刚体位姿 + rotate(局部偏移, 刚体旋转)`，再加自身 `localRotation`。圆形忽略旋转。局部变换默认为 `(0, 0, 0)`。
- Dynamic 质量 = `密度 × 面积`；Static/Kinematic 质量为无穷大（质量/逆质量与转动惯量/逆惯量均返回 `0, 0`）。转动惯量按刚体原点计算。
- **刚体**保存位姿、运动状态、CCD 标志以及附属的**碰撞体**和**触发器**列表。刚体本身没有形状和材质。只有已绑定且有形状的碰撞体参与碰撞；触发器只产生事件，不影响运动。
- 碰撞对中至少一方必须是 Dynamic。通过碰撞体接触相连的刚体组成同一个休眠岛。同一刚体上的碰撞体互不碰撞，也不与同一刚体上的触发器触发事件。

### 公开类型

| 类型 | 定义 / 含义 |
|---|---|
| `TLP2D.WorldID` | 存活世界的正整数 ID；0 表示已删除 OO 包装 |
| `TLP2D.BodyID` | 世界内单调递增的正整数刚体 ID；0 表示已删除包装 |
| `TLP2D.ColliderID` | 世界内单调递增的正整数碰撞体 ID，与刚体 ID 独立 |
| `TLP2D.TriggerID` | 世界内单调递增的正整数触发器 ID，与刚体/碰撞体 ID 独立 |
| `TLP2D.MaterialID` | `Material.register` 返回的正整数 ID |
| `TLP2D.MaterialName` | 唯一、区分大小写的材质名 |
| `TLP2D.MaterialData` | `id, name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag` |
| `TLP2D.MaterialRef` | 材质函数接受的 `MaterialID | MaterialName | MaterialData` |
| `TLP2D.Vertex` | 点/顶点数组 `{x, y}` |
| `TLP2D.ShapeType` | `TLP2D.Shape.Type`：`None = 0`、`Circle = 1`、`Rectangle = 2`、`Polygon = 3`、`Point = 4`、`Line = 5`、`Grid = 6` |
| `TLP2D.ShapeData` | 圆半径（number）、矩形 `{width, height}`、多边形 `Vertex[]`，或表示无形状的 `0` |
| `TLP2D.BodyType` | `TLP2D.Body.Type`：`Static = 1`、`Kinematic = 2`、`Dynamic = 3` |
| `TLP2D.FrictionCombineMode` | `TLP2D.Material.FrictionCombine`：`Average = 1`、`Minimum = 2`、`Maximum = 3`、`Multiply = 4` |
| `TLP2D.LayerMask` | 整数位掩码（位 0–31），或命名层（ID 33+）混合表 `{ [0] = bits, "LayerName", LayerName = true, ... }` |
| `TLP2D.ContactPoint` | 调试接触点：`x, y, depth, featureID, normalImpulse, tangentImpulse` |
| `TLP2D.ContactSnapshot` | 调试接触：`colliderID1, colliderID2, bodyID1, bodyID2, normalX, normalY, depth, pointCount, solve, points` |
| `TLP2D.PointContact` | `{count, list}`，每项 `{x, y}`，`count` 为 0 或 1 |
| `TLP2D.PolygonContact` | `{count, list}`，每项 `{x, y, featureID, depth}` |

### 校验与所有权

- 数值 setter 校验有限数值及文档化范围（`> 0`、`[0, 1]` 等）。无效输入抛错且不改变状态。
- 对不存在世界/刚体/碰撞体/触发器/材质调用函数会抛错。不抛错的检查：`World.exists`、`World.hasBody`、`World.containsCollider`、`World.containsTrigger`、`Material.contains`、`Layer.contains`、OO `:exists()`。
- getter 返回数值或表/顶点/掩码的独立副本，修改返回值不会改变引擎状态。
- 同一世界内 ID 单调递增。`clearBodies` 清空实体但不重置最大 ID 计数器；恢复快照会恢复快照的 ID 与计数器。
- 被销毁/清空的实体会使相关 OO 包装失效，其方法经由函数式 API 抛错。

## 2. TLP2D 顶层字段

| 字段 | 类型 | 说明 |
|---|---|---|
| `TLP2D.version` | string | 语义版本号，当前 `"0.11.3"` |
| `TLP2D.Object` | boolean | OO API 是否可用（所有支持的运行时均为 true） |
| `TLP2D.Vector` | table | 标量向量数学（第 3 节） |
| `TLP2D.Utils` | table | 数组/复制/编码工具（第 4 节） |
| `TLP2D.DynAABBTree` | table | 动态 AABB 树宽相容器（第 5 节） |
| `TLP2D.SpatialHashMap` | table | 均匀网格空间哈希（第 6 节） |
| `TLP2D.Collision` | table | 底层重叠/相交/接触辅助函数（第 7 节） |
| `TLP2D.Material` | table | 材质注册表（第 8 节） |
| `TLP2D.Shape` | table | 形状枚举与预定义多边形注册表（第 9 节） |
| `TLP2D.Layer` | table | 碰撞/触发层注册表（第 10 节） |
| `TLP2D.Body` | table | `Body.Type` 枚举（第 11 节） |
| `TLP2D.Joint` | table | `Joint.Type` 枚举（Distance/Revolute/Weld/Prismatic；第 14 节） |
| `TLP2D.Collider` | table | `Collider.DefaultMaterial`（第 11 节） |
| `TLP2D.Trigger` | table | 触发器类型标记表（第 11 节） |
| `TLP2D.Event` | table | 八个全局碰撞/触发/休眠回调（第 12 节） |
| `TLP2D.Serializer` | table | `Serializer.type` 与 `Serializer.WorldFlags`（第 13 节） |
| `TLP2D.World` | table | 世界、实体、求解器设置、步进与序列化（第 14 节） |
| `TLP2D.WorldObject`, `BodyObject`, `ColliderObject`, `TriggerObject`, `JointObject` | tables | OO 包装（第 15 节） |

## 3. TLP2D.Vector

纯标量辅助函数，不分配表；向量以独立 `x, y` 数值传入。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Vector.cross(x1, y1, x2, y2)` | number | 二维叉积 z 分量 `x1 * y2 - y1 * x2` |
| `Vector.distance(x1, y1, x2, y2)` | number | 欧氏距离 |
| `Vector.dot(x1, y1, x2, y2)` | number | 点积 |
| `Vector.magnitude(x, y)` | number | 欧氏长度 |
| `Vector.normalize(x, y)` | `nx, ny` | 单位向量；零/非有限输入返回 `Vector.normalizeFallback`（默认 `{1, 0}`），缩放以避免上溢/下溢 |
| `Vector.squareDistance(x1, y1, x2, y2)` | number | 距离平方 |
| `Vector.squareMagnitude(x, y)` | number | 长度平方 |
| `Vector.findClosestPointToSegment(x, y, x1, y1, x2, y2)` | `px, py, distSq` | 线段上最近点及距离平方；零长线段返回端点 |

`TLP2D.Vector.normalizeFallback` 是退化向量使用的 `{x, y}` 表；可赋新表替换。

## 4. TLP2D.Utils

| 函数 | 返回 | 说明 |
|---|---|---|
| `Utils.clamp(min, value, max)` | number | 将 `value` 限制到闭区间 `[min, max]` |
| `Utils.copyArray(list, depth?)` | table | 复制数组部分；depth 默认 0（仅外层），depth N 递归复制到 N 层；保留共享引用并处理循环引用 |
| `Utils.listFastRemoveFirst(list, value)` | integer? | O(n) 删除首个 `== value` 的元素，把末尾元素移入空位（不保序）；返回被删除下标或 nil |
| `Utils.serializeNumberArray(array)` | string | 将有限数值嵌套数组编码为确定性文本字面量（安全编解码，不执行代码）；稀疏/非数值/非有限输入抛错 |
| `Utils.deserializeNumberArray(buffer)` | table | 解析并校验 `serializeNumberArray` 文本，返回独立数组 |
| `Utils.emptyFunction()` | — | 共享空回调 |
| `Utils.emptyTable` | table | 忽略新键的共享空表（空迭代器使用） |

## 5. TLP2D.DynAABBTree

用于二维 AABB 的动态包围盒层次结构。元素 ID 为单调递增整数，永不复用（`clearElements` 之后亦然）。查询结果是新分配列表。

```lua
local Tree = TLP2D.DynAABBTree
local tree = Tree.new()
local id = tree:insertElement(-1, -1, 1, 1, { name = "box" })
local hits = tree:queryAABB(-2, -2, 2, 2)
for i = 1, #hits do print(hits[i].elementID, hits[i].customData.name) end
tree:removeElement(id)
```

| 方法 | 返回 | 说明 |
|---|---|---|
| `DynAABBTree.new()` | tree | 新建空树 |
| `tree:addElement(customData)` | integer | 分配未放置元素 ID，附带任意负载 |
| `tree:insertElement(minX, minY, maxX, maxY, customData)` | integer | 分配并放置元素；边界须有限，交换的 min/max 会被规范化 |
| `tree:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | 移动元素；四个值全为 nil 时移除放置但保留 ID；未知 ID 返回 false；无效边界原子抛错 |
| `tree:removeElement(elementID)` | boolean | 移除放置并释放 ID |
| `tree:containsElement(elementID)` | boolean | ID 是否已分配 |
| `tree:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | 已放置元素的边界；不存在/未放置返回全 nil |
| `tree:getElementCount()` | integer | 已分配元素总数（含未放置） |
| `tree:getPlacedCount()` | integer | 已放置元素数 |
| `tree:getHeight()` | integer | 树高（边数，空树 0） |
| `tree:queryAABB(minX, minY, maxX, maxY)` | element[] | 返回与查询 AABB 重叠（含边界接触）的已放置元素新列表，顺序未定义 |
| `tree:clearElements()` | — | 清空元素/节点，ID 继续单调递增 |
| `tree:clearCaches()` | — | 为 API 对称性的无操作 |
| `DynAABBTree.query(tree, minX, minY, maxX, maxY)` | element[] | `tree:queryAABB(...)` 的静态别名 |

元素记录字段：`elementID`、`customData`、`placed`、`minX/minY/maxX/maxY`（未放置时为 nil）。世界在默认 `hybrid` 宽相中用本结构保存 Dynamic/Kinematic 碰撞体，在 `tree` 模式中保存全部碰撞体。

## 6. TLP2D.SpatialHashMap

均匀网格空间哈希。单元键由向下取整的网格坐标生成精确字符串。元素 ID 单调递增永不复用（含 `clearElements` 后）。单个放置跨越的单元数超过实例 `maximumCells` 时抛错。

公开默认值 `SpatialHashMap.DefaultGridSize = 50` 与 `SpatialHashMap.DefaultMaximumCells = 100000` 可变：创建哈希/世界前修改它们可设置新默认值。构造参数、`World.create(options)` 与实例 setter 覆盖默认值但不修改公开默认值；修改默认值不影响已有实例。

| 方法 | 返回 | 说明 |
|---|---|---|
| `SpatialHashMap.new(gridSize?, maximumCells?)` | map | 新建空哈希；`gridSize` 为正有限数，`maximumCells` 为正整数；默认值取自公开默认字段 |
| `map:addElement(customData)` | integer | 分配未放置元素 ID |
| `map:insertElement(minX, minY, maxX, maxY, customData)` | integer | 分配并放置元素（校验并规范化边界） |
| `map:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | 更新放置；四个值全为 nil 仅移除放置；无效边界抛错且不改变状态 |
| `map:removeElement(elementID)` | boolean | 移除元素并从所有占用单元擦除 |
| `map:containsElement(elementID)` | boolean | ID 是否已分配 |
| `map:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | 边界，或全 nil |
| `map:getElementCount()` | integer | 已分配元素数（含未放置） |
| `map:queryAABB(minX, minY, maxX, maxY)` | element[] | 返回单元与查询重叠的去重新列表 |
| `map:iterateGrid(gridX, gridY)` | iterator, list, index | 遍历指定取整网格单元内元素的泛型 for 三元组 |
| `map:iteratePosition(posX, posY)` | iterator, list, index | 同上，按世界位置所在单元 |
| `map:getGridSize()` | number | 当前单元大小 |
| `map:setGridSize(gridSize)` | — | 修改单元大小并重新分桶；所有新占用先校验，出错不修改状态 |
| `map:getMaximumCells()` | integer | 单元素单元数上限 |
| `map:setMaximumCells(maximumCells)` | — | 设置上限（正整数）；先校验已有占用，出错不改状态 |
| `map:reducePosition(x, y)` | `gridX, gridY` | `floor(x / gridSize), floor(y / gridSize)` |
| `map:unwrapPosition(gridX, gridY)` | `posX, posY` | `gridX * gridSize, gridY * gridSize` |
| `map:hashGrid(gridX, gridY)` | string | 精确无冲突单元键（坐标无需预先取整） |
| `map:hashPosition(posX, posY)` | string | 位置所在单元的键 |
| `map:clearElements()` | — | 清空所有元素与桶；ID 保持单调 |
| `map:clearCaches()` | — | 清除单元表中的空桶 |

元素记录字段：`elementID`、`customData`、`minX`、`minY`、`maxX`、`maxY`。世界在 `hybrid` 模式用本结构保存 Static 刚体的碰撞体，在 `hash` 模式保存全部碰撞体。

## 7. TLP2D.Collision

底层辅助函数。所有多边形函数接收世界空间凸多边形 `Vertex[]`，不修改输入。检测/相交使用**严格重叠**：仅在边或点接触不算碰撞。畸形多边形（顶点少于 3、面积为零、非有限坐标）视为不碰撞，接触函数返回 `count = 0`。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Collision.checkAABB(aabb1, aabb2)` | boolean | 两个 `{minX, minY, maxX, maxY}` 的严格重叠 |
| `Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)` | boolean | 两个正半径圆的严格重叠 |
| `Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)` | `depth?, nx, ny` | 圆穿透深度与单位法线 **圆1 -> 圆2**；分离/接触/无效返回 `nil, 0, 0` |
| `Collision.checkPolygonWithPolygon(vertices1, vertices2)` | boolean | 两个凸多边形的 SAT 严格重叠测试 |
| `Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)` | `depth?, nx, ny` | SAT 深度与法线 **多边形1 -> 多边形2**；参考位置用于方向平局判定 |
| `Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)` | `depth?, nx, ny` | 多边形-圆深度与法线 **多边形 -> 圆**；圆心在多边形内部时经最近边界点推出 |
| `Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)` | `PointContact` | 圆1边界上朝圆2圆心的一点；不检查重叠 |
| `Collision.contactPolygonWithPolygon(vertices1, vertices2)` | `PolygonContact` | 两凸多边形的新裁剪接触（包含顶点 + 边交点，最多保留两个切向极值点）；点为 `{x, y, featureID, depth}`，`depth` 为沿分离法线的重叠量 |
| `Collision.contactPolygonWithCircle(vertices1, x2, y2)` | `PointContact` | 多边形边界上距圆心最近的点；畸形/空多边形返回 `count = 0`；不检查重叠 |

## 8. TLP2D.Material

注册物理材质。注册顺序决定 ID。加载时 `Material.reset()` 生成 8 个内置材质：

| ID | 名称 | 密度 | 恢复系数 | 静摩擦 | 动摩擦 | 组合 | 线性阻力 | 角阻力 |
|---|---|---|---|---|---|---|---|---|
| 1 | Glass | 2.5 | 0.1 | 0.3 | 0.25 | Average | 0.06 | 0.02 |
| 2 | Ice | 0.9 | 0.05 | 0.05 | 0.01 | Average | 0.03 | 0.01 |
| 3 | Lead | 11.3 | 0.05 | 0.3 | 0.28 | Average | 0.03 | 0.05 |
| 4 | Plastic | 1.2 | 0.4 | 0.4 | 0.35 | Average | 0.12 | 0.06 |
| 5 | Rubber | 1.1 | 0.8 | 0.9 | 0.75 | Average | 0.3 | 0.2 |
| 6 | Steel | 7.8 | 0.03 | 0.35 | 0.30 | Average | 0.06 | 0.03 |
| 7 | Stone | 2.4 | 0.1 | 0.45 | 0.40 | Average | 0.15 | 0.04 |
| 8 | Wood | 0.6 | 0.3 | 0.5 | 0.45 | Average | 0.25 | 0.08 |

Wood（ID 8）为初始默认材质。`TLP2D.Collider.DefaultMaterial` 镜像默认材质 ID（无默认时为 0），创建带形状碰撞体时使用。内置精确数值可通过 getter 或运行时读取确认。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Material.register(name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)` | `MaterialID` | 校验并注册材质；重名抛错；`density > 0`；恢复系数与摩擦在 `[0, 1]`；`frictionCombine` 为 1–4；阻力有限且 `>= 0` |
| `Material.contains(materialRef)` | boolean | ID、名称或记录是否对应已注册材质 |
| `Material.getDefaultMaterial()` | `MaterialData?` | 当前默认材质副本，或 nil |
| `Material.setDefaultMaterial(material)` | — | 校验后设置默认材质（ID/名称/记录），并更新 `Collider.DefaultMaterial` |
| `Material.getID(materialRef)` / `getName` / `getDensity` / `getRestitution` / `getStaticFriction` / `getDynamicFriction` / `getFrictionCombine` / `getLinearDrag` / `getAngularDrag` | value | 属性访问器，接受材质引用；未知材质抛错 |
| `Material.iterate()` | iterator, list, index | 遍历所有已注册材质记录副本的泛型 for 三元组 |
| `Material.count()` | integer | 已注册材质数 |
| `Material.reset(withoutDefaultMaterials?)` | — | 重新注册 8 个内置材质并重置注册表。`withoutDefaultMaterials == true` 时不注册任何材质：注册表为空、默认材质 nil、`Collider.DefaultMaterial` 为 0，之后注册 ID 从 1 开始 |
| `Material.serialize()` | string | 版本化字面量 `{version = 1, materials = {...}, defaultMaterial = 名称 | false}`，按注册顺序保存全部材质及当前默认名称 |
| `Material.deserialize(buffer)` | — | 解析并**合并**材质快照：已有 ID/名称必须一致（含属性），否则原子抛错；新 ID/名称按快照 ID/属性加入并推进 `latestID`。当前无默认材质而快照有默认时采用快照默认（同步更新 `Collider.DefaultMaterial`），否则保留当前默认。相同记录幂等。错误前缀 `cannot deserialize materials:` |

两材质摩擦组合按最高枚举优先级：`Multiply (4) > Maximum (3) > Minimum (2) > Average (1)`；恢复系数取较大值。修改默认材质不会追溯修改已有碰撞体。

```lua
local clayID = TLP2D.Material.register("Clay", 1.8, 0.05, 0.6, 0.5, TLP2D.Material.FrictionCombine.Average, 0.2, 0.1)
TLP2D.Material.getDefaultMaterial()
```

**无材质世界**　`Material.reset(true)` 后，创建的有形状碰撞体可能使用材质 ID 0。所有已绑定且有形状的碰撞体都要有有效材质，包括 Static 和 Kinematic。先注册材质，再用 `World.setColliderMaterial(w, colliderID, material)` 给已有碰撞体逐一赋值。修改默认材质只影响后续创建。重置前先处理共用注册表的所有世界，旧数字 ID 可能指向重建后的其他材质。

## 9. TLP2D.Shape

| 字段 / 函数 | 返回 | 说明 |
|---|---|---|
| `Shape.Type` | `ShapeType` 枚举 | `None = 0`、`Circle = 1`、`Rectangle = 2`、`Polygon = 3`、`Point = 4`、`Line = 5`、`Grid = 6` |
| `Shape.predefinePolygon(name, vertices)` | `integer` | 注册命名可复用凸多边形。`name` 为唯一非空字符串；顶点校验（至少 3 个不同点、有限、非零面积、凸、允许共线），克隆并规范化为逆时针。返回单调预定义多边形 ID |
| `Shape.getPredefinedPolygonVertices(predefPolygon)` | `Vertex[]` | 返回预定义 ID 或名称对应的顶点副本 |
| `Shape.predefineGrid(name, rows, cols, cells)` | `integer` | 注册命名可复用的实心/空心网格。`name` 为唯一非空字符串；`rows`/`cols` 为正整数且 `rows * cols <= 65536`；`cells` 是按行优先（首行为顶部）排列的 `rows * cols` 个布尔值数组。返回单调预定义网格 ID |
| `Shape.getPredefinedGridDimensions(predefGrid)` | `rows, cols` | 按预定义网格 ID 或名称获取行列数 |
| `Shape.getPredefinedGridCells(predefGrid)` | `boolean[]` | 返回行优先实心标志的副本 |
| `Shape.reset()` | — | 清除全部预定义多边形与网格并重置两个 ID 计数器 |
| `Shape.serialize()` | string | 版本化字面量 `{version = 1, polygons = {{id, name, vertices}, ...}, grids = {{id, name, rows, cols, cells}, ...}}`，按 ID 排序；旧快照中的 `grids` 可省略 |
| `Shape.deserialize(buffer)` | — | 先完整解析并校验整个快照（预定义多边形与 Grid 定义），再**合并**；已有 ID/名称必须一致且数据完全相同，否则原子抛错且不修改注册表（`cannot deserialize shapes: ...`）；新条目按快照 ID 追加 |

预定义多边形可直接以名称或 ID 作为多边形参数传给 `setColliderShapePolygon` / `setTriggerShapePolygon`，也可传给 `Shape.getPredefinedPolygonVertices`。

预定义网格可按名称或 ID 传给 `setColliderShapePredefinedGrid` / `setTriggerShapePredefinedGrid`。内联网格数据为 `{width, height, rows, cols, cells}`；每个单元格尺寸为 `width / cols` × `height / rows`。`true` 单元格参与碰撞/触发，`false` 单元格为空。质量 = 材质密度 × 实心单元面积；转动惯量按各实心单元绕碰撞体原点的面积矩求和。每个实心单元作为独立凸块处理；Grid 在碰撞体局部空间中轴对齐。

## 10. TLP2D.Layer

命名碰撞/触发层。前 32 个注册层映射到位 0–31（掩码 `2^(id-1)`）；ID 33 及之后为命名层，保存在混合掩码中。注册为 Lua 状态内全局；ID 顺序分配，`Layer.reset()` 会清空注册表并让 ID 从 1 重新开始。

| 函数 | 返回 | 说明 |
|---|---|---|
| `Layer.register(layerName)` | `integer` | 注册唯一非空层名，返回正整数 ID；重名抛错 |
| `Layer.getCount()` | integer | 已注册层数 |
| `Layer.getNames()` | `string[]` | 按 ID 顺序返回名称数组副本 |
| `Layer.contains(layerIDOrName)` | boolean | 层 ID 或名称是否存在 |
| `Layer.getMask(layerIDOrName)` | `LayerMask` | 返回新掩码：层 1–32 为整数；层 33+ 为 `{ [0] = 0, name, [name] = true }` |
| `Layer.reset()` | — | 清空注册表（ID 从 1 重新开始）。已有碰撞体/触发器掩码保持不变，可能失效；混合过滤状态保留 |
| `Layer.serialize()` | string | 版本化字面量 `{version = 1, layers = {name1, ...}}` |
| `Layer.deserialize(buffer)` | — | 解析并**合并**层名：已有 ID/名称必须一致，否则原子抛错；新层按顺序追加并保留 ID |

碰撞体/触发器可通过 `setColliderLayerMask` / `setTriggerLayerMask` 指定层掩码（或用 `setColliderLayer` / `setTriggerLayer` 使用某层默认掩码）。两碰撞体仅当掩码有交集时才可能接触：A 的掩码包含 B 的至少一个层且 B 的掩码包含 A 的至少一个层。默认掩码为整数 `0xFFFFFFFF`（全部 32 个位层）。只要所有掩码都是整数且未使用字符串层，分发走纯整数快速路径；一旦使用任何混合掩码/字符串层，所有过滤改用混合路径。

```lua
local ground = TLP2D.Layer.register("Ground")   -- ID 1
local player = TLP2D.Layer.register("Player")   -- ID 2
TLP2D.World.setColliderLayerMask(worldID, floorCollider, TLP2D.Layer.getMask(ground))
TLP2D.World.setColliderLayer(worldID, playerCollider, player)
```

位运算依次尝试 `bit32`（含 Luau）、LuaJIT/5.2 `bit`、纯 Lua 回退；不要求存在全局位运算库。

## 11. 刚体、碰撞体与触发器

- `Body.Type`：`Static = 1`、`Kinematic = 2`、`Dynamic = 3`。
- Static 与 Kinematic 为无限质量；Kinematic 按给定速度/角速度积分且无阻力，不受碰撞/重力推动；Static 不积分。Dynamic 受重力、阻力、碰撞与休眠影响。
- 创建刚体只生成刚体本身：位姿 `(0, 0)`、旋转 0、速度 `(0, 0)`、角速度 0、CCD 为 false、唤醒。用 `setColliderBody` / `setTriggerBody` 另行创建并绑定碰撞体/触发器。
- 碰撞体/触发器位姿为刚体局部。`setColliderShape*`：圆半径 > 0；矩形完整宽高 > 0；多边形接受碰撞体/触发器局部顶点列表、预定义多边形名称或预定义 ID，按与 `Shape.predefinePolygon` 相同的规则校验、克隆并规范化逆时针。
- 未绑定的碰撞体/触发器不参与碰撞、事件、质量、AABB（返回 0,0,0,0）或宽相放置。绑定/重绑、局部变换修改和形状修改会重算变换/缓存；碰撞体变更会清除涉及它的接触并唤醒相关刚体。
- 移动/旋转刚体会在下次变换刷新时更新附属碰撞体/触发器。`World.setBodyPosition/Rotation` 清除该刚体的缓存接触。
- 同一刚体上的碰撞体互不碰撞。不同刚体的碰撞体在至少一方为 Dynamic 且层掩码允许时碰撞。触发器不与刚体/碰撞体发生物理碰撞。
- `TLP2D.Collider.DefaultMaterial` 是新带有形状碰撞体使用的材质 ID（0 表示无）。使用 `World.setColliderMaterial`（ID、名称或记录）设置材质。

## 12. TLP2D.Event

八个全局回调（所有世界共享），默认空操作。赋值为函数启用；赋值为 nil、非函数或原始空操作可禁用。回调在每个物理子步结束后（休眠更新后）调用一次，由 `World.step`/`World.tick` 触发。

| 字段 | 签名 | 触发时机 |
|---|---|---|
| `Event.colliderBegin` | `(worldID, bodyID1, colliderID1, bodyID2, colliderID2)` | 碰撞体对变为激活（存在持久接触） |
| `Event.collider` | 同上 | 碰撞体对保持激活（stay），每子步一次 |
| `Event.colliderEnd` | 同上 | 之前激活的碰撞体对不再碰撞 |
| `Event.triggerBegin` | `(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)` | 碰撞体开始与触发器重叠 |
| `Event.trigger` | 同上 | 重叠保持（stay），每子步一次 |
| `Event.triggerEnd` | 同上 | 重叠结束 |
| `Event.bodyAwake` | `(worldID, bodyID)` | Dynamic 刚体由休眠转为清醒 |
| `Event.bodySleep` | `(worldID, bodyID)` | Dynamic 刚体由清醒转为休眠 |

- 碰撞体事件对采用规范顺序 `colliderID1 < colliderID2`；参数给出各碰撞体所属刚体（`bodyID1, colliderID1, bodyID2, colliderID2`）。
- 触发器事件先给触发器所属刚体（`triggerBodyID, triggerID`），再给另一刚体/碰撞体。只有触发器-碰撞体对产生触发事件：触发器-触发器和同刚体对忽略。
- 重叠是持久的：开始时触发一次 begin，持续每子步 stay，结束时触发一次 end。检测使用碰撞体/触发器层掩码与严格形状重叠；休眠刚体也会被检测。
- 默认当一对对象中没有任何清醒的 Dynamic 刚体时，跳过 `collider`/`trigger` 的 stay 回调（begin/end 与配对跟踪不变）；刚体唤醒后 stay 恢复且不会重复 begin。调用 `World.setSleepingStayEvents(worldID, true)` 可让休眠对也接收 stay 事件（0.12 之前的行为）。`bodyAwake`/`bodySleep` 在状态转换时入队，并在与碰撞事件相同的子步末分发（下一次 `step`/`tick` 可见），先于碰撞体/触发器事件；回调内再次入队的转换会在同一子步继续分发。只有 Dynamic 刚体会触发这两个事件。
- 回调队列是当前子步的快照。回调可以安全修改世界（销毁实体、清空、重置事件状态、反序列化）；已不存在或绑定不再匹配的排队条目会跳过，重置世界事件状态会停止该步剩余分发。回调抛出的错误会传播到 `step`/`tick` 调用方。
- `World.clearBodies` 与 `World.deserialize` 静默重置世界的配对状态（不发 end 事件）；之后重新形成的活跃对会再次触发 `begin`。
- 触发器检测针对已绑定、有形状的触发器与已绑定、有形状的碰撞体；未绑定/无形状或同刚体实体不触发。

```lua
TLP2D.Event.colliderBegin = function(worldID, body1, collider1, body2, collider2)
	print("hit", worldID, body1, collider1, body2, collider2)
end
TLP2D.Event.colliderEnd = function(worldID, body1, collider1, body2, collider2)
	print("separated", collider1, collider2)
end
```

## 13. TLP2D.Serializer

`TLP2D.Serializer` 暴露两个公开字段：

- `Serializer.type`：LuaJIT 2.1 且 `string.buffer` 可用、或 LuaJIT-WOS 可 `require("system.utils.serial.LJBuffer")` 时为 `"LJBuffer"`，否则为 `"Default"`。Default 是安全确定性 Lua 字面量编解码器，不调用 `load`/`loadstring`，解析有深度限制并校验整个快照。
- `Serializer.WorldFlags`：`{ World = 1, Bodies = 2, Colliders = 4, Triggers = 8, Joints = 16, All = 31 }`，供 `World.serialize`/`World.deserialize` 使用；默认值为 `All`（31）。

世界快照格式（版本 3；两后端编码同一逻辑结构，仍兼容读取不含关节的版本 2 快照）：

```lua
{
	version = 3, flags = 31,
	latestBodyID = 0, latestColliderID = 0, latestTriggerID = 0, latestJointID = 0,
	world = { velocityIterations, positionIterations, positionCorrection, penetrationSlop,
		restitutionThreshold, subSteps, fixedStep = true/false, maxSubSteps, accumulator,
		gravityX, gravityY, sleepingEnabled, sleepLinearThreshold, sleepAngularThreshold,
		sleepTimeThreshold, boundary = {minX, minY, maxX, maxY} 或省略,
		gridSize, maximumCells, broadphase = "hybrid" },
	bodies = { { id, bodyType, x, y, vx, vy, rotation, angularVelocity, ccd, awake, sleepTime }, ... },
	colliders = { { id, bodyID, localX, localY, localRotation, shape, shapeData,
		material = "Wood" 或 0, layerMask = 整数|混合表, serializable = true }, ... },
	triggers = { { id, bodyID, localX, localY, localRotation, shape, shapeData,
		layerMask = ..., serializable = true }, ... },
	joints = { { id, type, bodyID1, bodyID2, collideConnected,
		localAnchor1X, localAnchor1Y, localAnchor2X, localAnchor2Y,
		minLength, maxLength, referenceAngle, limitEnabled, lowerAngle, upperAngle,
		motorEnabled, motorSpeed, maxMotorTorque, localAxisX, localAxisY,
		referenceTranslation, lowerTranslation, upperTranslation, maxMotorForce }, ... },
}
```

- 只写入可序列化实体（默认 true；`serializable = false` 排除）。碰撞体/触发器按材质**名称**保存（只有无形状碰撞体允许 0）。自定义材质、预定义多边形名称和层名不内嵌于世界快照：请先注册/合并（`Material.deserialize`、`Shape.deserialize`、`Layer.deserialize` 或注册 API）。
- 同时导出刚体和子实体时，`World.serialize` 会拒绝引用已排除刚体的碰撞体、触发器或关节。请一并排除相关对象。单独导出子区段时，接收世界需要已有匹配的刚体。
- `World.serialize(worldID, flags?)` 只写 `flags` 选中的区段（默认 31 全部）。`World.deserialize(worldID, buffer, flags?)` 要求快照包含请求的所有位；省略 `flags` 时使用快照自身标志。若恢复时未选择 `Joints`（16），现有存活关节会保留并针对恢复后的刚体校验（与碰撞体/触发器约定一致）；若其引用的刚体被移除，恢复会原子地失败。待处理的力/力矩属于瞬态，不会序列化。恢复后关节 ID 仍保持单调。

## 14. TLP2D.World

### 默认值与常量

| 常量 | 默认 | 含义 |
|---|---|---|
| `World.DefaultVelocityIterations` | 8 | 每个物理子步的速度求解迭代次数（堆叠推荐 8–12） |
| `World.DefaultSubSteps` | 1 | 每次 `step`/固定刻度的物理子步数 |
| `World.DefaultFixedTimeStep` | 1/60 | 默认固定刻度时长（秒） |
| `World.DefaultMaxSubSteps` | 8 | 每次 `tick` 最多执行的固定步数 |
| `World.DefaultSleepLinearThreshold` | 0.05 | 线速度休眠阈值（单位/秒） |
| `World.DefaultSleepAngularThreshold` | 0.05 | 角速度休眠阈值（弧度/秒） |
| `World.DefaultSleepTimeThreshold` | 0.25 | 持续低运动时间（秒） |
| `World.DefaultPositionIterations` | 4 | 每子步位置修正迭代次数 |
| `World.DefaultPositionCorrection` | 0.8 | 每次位置迭代修正的穿透比例 |
| `World.DefaultPenetrationSlop` | 0.005 | 容忍的穿透深度 |
| `World.DefaultRestitutionThreshold` | 0.5 | 施加恢复系数的最小接近速度 |

### 生命周期与选项

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.create(options?)` | `WorldID` | 创建世界。`options` 可含 `gridSize`（正有限数）与/或 `maximumCells`（正整数）；未知键或无效值在分配世界 ID 前抛错。默认值来自 `SpatialHashMap` 公开默认。默认：速度迭代 8、subSteps 1、fixedStep 1/60、maxSubSteps 8、accumulator 0、重力 0,0、休眠开启且阈值 0.05/0.05/0.25、位置迭代 4、修正 0.8、slop 0.005、恢复阈值 0.5、宽相 `'hybrid'`、无边界 |
| `World.destroy(worldID)` | — | 销毁世界；从未创建或已销毁时抛错 |
| `World.exists(worldID)` | boolean | 世界 ID 是否存活 |
| `World.clearBodies(worldID)` | — | 销毁所有刚体、碰撞体、触发器、接触、事件配对状态和宽相放置；最大 ID 保持单调 |

### 刚体

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.createStaticBody(worldID)` / `createKinematicBody` / `createDynamicBody` | `BodyID` | 创建空刚体：`(0, 0)`、旋转 0、速度 0、CCD false、唤醒。碰撞体/触发器另行创建 |
| `World.destroyBody(worldID, bodyID)` | — | 销毁刚体并级联销毁其附属碰撞体与触发器 |
| `World.hasBody(worldID, bodyID)` | boolean | 存活刚体是否存在 |
| `World.getBodyType(worldID, bodyID)` | `BodyType` | Static (1)、Kinematic (2)、Dynamic (3) |
| `World.iterateBodyIDs(worldID)` | iterator, list, index | 按创建顺序遍历存活刚体 ID 的泛型 for 三元组。请使用 `for _, bodyID in World.iterateBodyIDs(worldID) do`（第二个值才是 ID） |
| `World.iterateBodyPoses(worldID)` | iterator, worldID, 0 | 按创建顺序返回 `index, bodyID, x, y, rotation, bodyType`。位置用世界单位，角度用弧度。循环内不要增删对象或读档。 |
| `World.getBodyPosition(worldID, bodyID)` | `x, y` | 位置 |
| `World.setBodyPosition(worldID, bodyID, x, y)` | — | 传送；清除该刚体缓存接触并唤醒刚体 |
| `World.changeBodyPosition(worldID, bodyID, dx, dy)` | — | 平移 `(dx, dy)` |
| `World.getBodyRotation(worldID, bodyID)` | number | 旋转（弧度） |
| `World.setBodyRotation(worldID, bodyID, rotation)` | — | 设置旋转；清除该刚体缓存接触 |
| `World.changeBodyRotation(worldID, bodyID, delta)` | — | 增加旋转 |
| `World.getBodyVelocity(worldID, bodyID)` | `vx, vy` | 线速度 |
| `World.setBodyVelocity(worldID, bodyID, vx, vy)` | — | 设置线速度 |
| `World.changeBodyVelocity(worldID, bodyID, dvx, dvy)` | — | 增加线速度 |
| `World.getBodyAngularVelocity(worldID, bodyID)` | number | 角速度 |
| `World.setBodyAngularVelocity(worldID, bodyID, av)` | — | 设置角速度 |
| `World.changeBodyAngularVelocity(worldID, bodyID, delta)` | — | 增加角速度 |
| `World.getBodyCCD(worldID, bodyID)` | boolean | CCD 标志 |
| `World.setBodyCCD(worldID, bodyID, enabled)` | — | 开关 CCD（布尔，默认 false）。仅对 Dynamic 与 Kinematic 生效，作用于全部附属有形状碰撞体；Static 不使用 CCD，设置时会抛出 `static bodies cannot use CCD` |
| `World.getBodyAABB(worldID, bodyID)` | `minX, minY, maxX, maxY` | 附属有形状碰撞体的联合世界 AABB；没有时返回 `0, 0, 0, 0` |
| `World.getBodyMass(worldID, bodyID)` | `mass, inverseMass` | Dynamic 质量 = 碰撞体密度 × 面积之和；Static/Kinematic 或无有形状碰撞体返回 `0, 0`。Dynamic 有形状碰撞体无有效材质时抛错 |
| `World.getBodyAngularMass(worldID, bodyID)` | `angularMass, inverseAngularMass` | 关于刚体原点的转动惯量；Static/Kinematic 为 `0, 0` |
| `World.getBodySerializable` / `setBodySerializable` | boolean / — | 是否被 `World.serialize` 包含 |

位置/旋转/速度/CCD/材质/形状/绑定 setter 会唤醒受影响的 Dynamic 刚体（作用于 Static/Kinematic 刚体时唤醒所有 Dynamic 刚体）。

### 力与冲量

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.applyForce(worldID, bodyID, forceX, forceY)` | — | 对 Dynamic 刚体累积世界空间力（参数校验后对 Static/Kinematic 为空操作）。非零力唤醒刚体并在待处理期间阻止休眠。 |
| `World.applyTorque(worldID, bodyID, torque)` | — | 累积力矩（每秒角冲量）。非零力矩唤醒刚体。 |
| `World.applyForceAtPoint(worldID, bodyID, forceX, forceY, pointX, pointY)` | — | 累积力及作用点产生的力矩：`(pointX - x) * forceY - (pointY - y) * forceX`。 |
| `World.applyImpulse(worldID, bodyID, impulseX, impulseY)` | — | 立即施加线冲量（`dv = impulse * inverseMass`）。非零冲量唤醒刚体。 |
| `World.applyAngularImpulse(worldID, bodyID, angularImpulse)` | — | 立即施加角冲量（`dw = angularImpulse * inverseAngularMass`）。非零冲量唤醒刚体。 |
| `World.applyImpulseAtPoint(worldID, bodyID, impulseX, impulseY, pointX, pointY)` | — | 在世界空间点立即施加线冲量与角冲量。 |
| `World.clearBodyForces(worldID, bodyID)` | — | 清除单个刚体的待处理力与力矩。 |
| `World.clearForces(worldID)` | — | 清除世界中所有刚体的待处理力与力矩。 |
| `World.getBodyForce(worldID, bodyID)` | `forceX, forceY` | 当前累积力（Static/Kinematic 为 0）。 |
| `World.getBodyTorque(worldID, bodyID)` | number | 当前累积力矩。 |

力与力矩在每个物理子步施加。常规 `tick` 的输入持续到本次调用的最后一步。带 `beforeStep` 回调时，每个固定步单独消耗一次输入。`step` 直接消耗一次输入。没有推进时保留输入。已消耗的力在最后一个子步的事件分发前清除，所以事件中新增的力可以参与下一次积分。冲量立即生效。待处理力和力矩不写入快照。参数必须是有限数，非 Dynamic 刚体忽略施力。

### 关节与约束

`TLP2D.Joint.Type` 包含 `Distance = 1`（刚性杆或最小/最大绳索）、`Revolute = 2`（带限制和马达的铰链）、`Weld = 3`（锁定相对位置与角度）、`Prismatic = 4`（沿单轴的滑动关节，带限制和马达）。关节连接两个不同刚体；另一端为 `nil` 或 `0` 时表示连接到固定世界锚点。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.createJoint(worldID, jointType, bodyID1, bodyID2, options?)` | `jointID` | 创建单调递增 ID 的关节。至少有一个端点是刚体、两端不同、不能两端都是 `nil`/`0`。锚点用**世界坐标**传入并转换为刚体局部坐标；刚体端锚点默认刚体原点，世界端必填。`collideConnected` 默认 `false`。 |
| `World.destroyJoint(worldID, jointID)` | — | 销毁关节并唤醒相连刚体。 |
| `World.hasJoint(worldID, jointID)` | boolean | 存活关节是否存在。 |
| `World.getJointType(worldID, jointID)` | `JointType` | 关节类型枚举。 |
| `World.iterateJointIDs(worldID)` | iterator, list, index | 遍历存活关节 ID 的泛型 for 三元组（`for _, jointID in World.iterateJointIDs(worldID) do`）。 |
| `World.getJointBodies(worldID, jointID)` | `bodyID1, bodyID2` | 相连刚体 ID；`0` 表示世界。 |
| `World.getJointAnchor1/2(worldID, jointID)` | `x, y` | 当前世界空间锚点位置。 |
| `World.getJointCollideConnected(worldID, jointID)` / `setJointCollideConnected(worldID, jointID, boolean)` | boolean / — | 两个相连刚体的碰撞体是否仍可碰撞。设为 `false` 时清除该对缓存接触。 |

`World.createJoint` 的 `options`：

- 通用：`anchor1X`、`anchor1Y`、`anchor2X`、`anchor2Y`（有限世界坐标，成对出现）、`collideConnected`（布尔，默认 `false`）。
- **Distance**：`length`（非负固定杆长）或 `minLength`/`maxLength`（非负；使用 `minLength` 时必须提供 `maxLength`，且 `minLength <= maxLength`）；同时提供 `length` 与 `minLength`/`maxLength` 会报错。都不提供时使用当前锚点距离。只给 `maxLength` 即为绳索（`minLength` 默认 0）。
- **Revolute**：`enableLimit`（默认 false）、`lowerAngle`/`upperAngle`（相对创建姿态的弧度，`lowerAngle <= upperAngle`，默认 0）、`enableMotor`（默认 false）、`motorSpeed`（弧度/秒，默认 0）、`maxMotorTorque`（非负，默认 0）。
- **Weld**：锁定创建时的相对位置与相对角度。
- **Prismatic**：`axisX`/`axisY`（世界空间方向，必须成对；会归一化；默认 `1, 0`；零向量报错；存入 body1 局部坐标系）、`enableLimit`（默认 false）、`lowerTranslation`/`upperTranslation`（默认 0，`lowerTranslation <= upperTranslation`）、`enableMotor`（默认 false）、`motorSpeed`（默认 0）、`maxMotorForce`（非负，默认 0）。创建时位移为 0。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getDistanceJointLimits(worldID, jointID)` / `setDistanceJointLimits(worldID, jointID, minLength, maxLength)` | `minLength, maxLength` / — | 距离约束；两者相等为刚性杆，范围限制为绳索。 |
| `World.getRevoluteJointReferenceAngle(worldID, jointID)` | number | 创建时记录的相对参考角。 |
| `World.getRevoluteJointAngle(worldID, jointID)` | number | 相对参考角的当前关节角度。 |
| `World.getRevoluteJointLimitEnabled` / `setRevoluteJointLimitEnabled(worldID, jointID, boolean)` | boolean / — | 角度限制开关。 |
| `World.getRevoluteJointLimits` / `setRevoluteJointLimits(worldID, jointID, lowerAngle, upperAngle)` | `lowerAngle, upperAngle` / — | 角度限制（弧度，相对值），`lowerAngle <= upperAngle`。 |
| `World.getRevoluteJointMotorEnabled` / `setRevoluteJointMotorEnabled(worldID, jointID, boolean)` | boolean / — | 铰链马达开关。 |
| `World.getRevoluteJointMotor` / `setRevoluteJointMotor(worldID, jointID, motorSpeed, maxMotorTorque)` | `motorSpeed, maxMotorTorque` / — | 马达目标角速度（弧度/秒）与非负力矩上限。 |
| `World.getPrismaticJointAxis(worldID, jointID)` | `axisX, axisY` | 当前世界空间滑动轴。 |
| `World.getPrismaticJointTranslation(worldID, jointID)` | number | 相对创建姿态沿轴的当前位移。 |
| `World.getPrismaticJointLimitEnabled` / `setPrismaticJointLimitEnabled(worldID, jointID, boolean)` | boolean / — | 位移限制开关。 |
| `World.getPrismaticJointLimits` / `setPrismaticJointLimits(worldID, jointID, lowerTranslation, upperTranslation)` | `lowerTranslation, upperTranslation` / — | 位移限制，`lowerTranslation <= upperTranslation`。 |
| `World.getPrismaticJointMotorEnabled` / `setPrismaticJointMotorEnabled(worldID, jointID, boolean)` | boolean / — | 滑动马达开关。 |
| `World.getPrismaticJointMotor` / `setPrismaticJointMotor(worldID, jointID, motorSpeed, maxMotorForce)` | `motorSpeed, maxMotorForce` / — | 马达目标线速度与非负力上限。 |

所有 setter 先校验参数再修改关节，唤醒相连 Dynamic 刚体并重置累积关节冲量。类型专属访问器在错误类型上抛错（如 `joint 3 is not a prismatic joint`）。关节参与岛屿连通与唤醒传播；启用的马达阻止休眠，运动的 Kinematic 刚体会唤醒相连 Dynamic 刚体。`collideConnected` 为 false 时抑制相连碰撞体之间的接触（触发器不受影响）。销毁刚体或 `clearBodies` 会级联销毁关节；关节 ID 保持单调。序列化区段见第 13 节。


### 碰撞体

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.createCollider(worldID)` | `ColliderID` | 创建未绑定、无形状碰撞体：局部变换 `(0,0,0)`、材质 `Collider.DefaultMaterial`、层掩码全部位（`0xFFFFFFFF`）、serializable true |
| `World.containsCollider(worldID, colliderID)` / `destroyCollider(worldID, colliderID)` | boolean / — | 存在检查 / 移除碰撞体及其接触 |
| `World.iterateColliderIDs(worldID)` | iterator, list, index | 按创建顺序遍历（`for _, id in ...`） |
| `World.iterateColliderBounds(worldID)` | iterator, worldID, 0 | 按创建顺序返回 `index, colliderID, minX, minY, maxX, maxY, bodyID, bodyType, shape, rotation`。边界和角度为世界坐标与弧度。未绑定时刚体 ID 和类型为 `nil`。未绑定或无形状时边界与角度为 0。循环内不要增删对象或读档。 |
| `World.getColliderBody(worldID, colliderID)` | `BodyID?` | 附属刚体 ID，未绑定为 nil |
| `World.setColliderBody(worldID, colliderID, bodyID?, localX?, localY?, localRotation?)` | — | 绑定、重绑（nil 解绑）并可选更新局部变换；省略的变换分量保持原值；先校验全部参数再修改 |
| `World.getColliderLocalPosition` / `setColliderLocalPosition` | `x, y` / — | 局部偏移 |
| `World.getColliderLocalRotation` / `setColliderLocalRotation` | number / — | 局部旋转（弧度） |
| `World.getColliderShape(worldID, colliderID)` | `ShapeType` | 形状类型枚举 |
| `World.getColliderShapeData(worldID, colliderID)` | `ShapeData` | 形状载荷副本（半径、`{width, height}`、顶点列表或 0） |
| `World.setColliderShape(worldID, colliderID, shapeType, shapeData?)` | — | 用 `Shape.Type` + 载荷设置形状（半径、`{width, height}` 或顶点；None 省略载荷） |
| `World.setColliderShapeCircle(worldID, colliderID, radius)` | — | 圆，半径 > 0 |
| `World.setColliderShapeRectangle(worldID, colliderID, width, height)` | — | 居中矩形，完整宽高 > 0 |
| `World.setColliderShapePolygon(worldID, colliderID, vertices)` | — | 碰撞体局部顶点或预定义多边形名称/ID 的凸多边形 |
| `World.setColliderShapeGrid(worldID, colliderID, width, height, rows, cols, cells)` | — | 以宽×高为中心的网格，划分为等大的 rows×cols 单元（正数/正整数，`rows * cols <= 65536`，连续布尔数组）；`cells` 会被复制 |
| `World.setColliderShapePredefinedGrid(worldID, colliderID, width, height, predefGrid)` | — | 使用按名称/ID 指定的预定义网格及给定尺寸 |
| `World.getColliderGrid(worldID, colliderID)` | `width, height, rows, cols, cells` 或 nil | 形状为 Grid 时返回网格数据副本 |
| `World.getColliderRadius(worldID, colliderID)` | number | 圆半径，否则 0 |
| `World.getColliderVertices(worldID, colliderID)` | `Vertex[]` | 世界空间顶点副本（矩形 4、多边形 N、线段 2 个端点，圆/点/无形状/未绑定为空） |
| `World.setColliderShapePoint(worldID, colliderID)` | — | 点质量形状（载荷为 `0`） |
| `World.setColliderShapeLine(worldID, colliderID, x1, y1, x2, y2)` | — | 碰撞体局部端点定义的零厚度线段，长度必须非零 |
| `World.getColliderPoint(worldID, colliderID)` | `x, y` 或 `nil` | 形状为 Point 时返回世界空间点位置 |
| `World.getColliderLineEndpoints(worldID, colliderID)` | `x1, y1, x2, y2` 或 `nil` | 形状为 Line 时返回世界空间端点 |
| `World.getColliderShapeRadiusOrVertices(worldID, colliderID)` | number 或 `Vertex[]` | 圆返回半径，否则世界空间顶点 |
| `World.getColliderAABB(worldID, colliderID)` | `minX, minY, maxX, maxY` | 世界 AABB；未绑定/无形状返回 `0, 0, 0, 0` |
| `World.getColliderMaterial(worldID, colliderID)` | `MaterialID` | 材质 ID（无材质为 0） |
| `World.setColliderMaterial(worldID, colliderID, materialRef)` | — | 按 ID/名称/记录设置材质；未知材质抛错 |
| `World.getColliderLayer(worldID, colliderID)` | `LayerID?` | 默认掩码与当前掩码相同的已注册层，或自定义掩码返回 nil |
| `World.setColliderLayer(worldID, colliderID, layerIDOrName)` | — | 将掩码设为该层默认掩码 |
| `World.getColliderLayerMask(worldID, colliderID)` | `LayerMask` | 掩码副本（整数或混合表） |
| `World.setColliderLayerMask(worldID, colliderID, layerMask)` | — | 校验并克隆整数或混合掩码；清除该碰撞体接触 |
| `World.getColliderSerializable` / `setColliderSerializable` | boolean / — | 是否纳入快照 |

`World.setColliderShape` 接收形状枚举与载荷（圆半径、`{width, height}`、顶点、Point 的 `0`、Line 的 `{x1, y1, x2, y2}`、或 Grid 的 `{width, height, rows, cols, cells}`）；类型/载荷无效时抛错并保留原形状。形状、局部位置/旋转以及重新绑定刚体时会清除该碰撞体接触，并唤醒受影响的相邻休眠 Dynamic 刚体（旧/新 AABB 重叠与接触/关节岛屿），避免几何修改后上层堆叠物体仍悬空休眠。Point 与 Line 是可运动形状：Point 质量 = 密度（转动惯量 = 质量 × 偏移²），Line 质量 = 密度 × 长度（转动惯量含 L²/12 与中心偏移²）。Point–Point、Point–Line、Line–Line 永不碰撞或触发。Line-多边形接触使用严格支撑线分离判定、相对于所选多边形面的逐接触点深度与沿用上一法线的滞后机制，避免角点误判与抖动。Point、Line 与 Grid 碰撞体同样支持 CCD 扫掠（Point/Line 的零面积组合仍永不碰撞）。触发器对应提供 `setTriggerShapePoint`、`setTriggerShapeLine`、`getTriggerPoint`、`getTriggerLineEndpoints`、`setTriggerShapeGrid`、`setTriggerShapePredefinedGrid`、`getTriggerGrid`；触发器形状使用同样的严格重叠规则。

### 触发器

触发器与碰撞体对应，但没有材质与物理响应。提供 `createTrigger`、`containsTrigger`、`destroyTrigger`、`iterateTriggerIDs`、`getTriggerBody`/`setTriggerBody`、`getTriggerLocalPosition`/`setTriggerLocalPosition`、`getTriggerLocalRotation`/`setTriggerLocalRotation`、`getTriggerShape`、`getTriggerShapeData`、`setTriggerShape`、`setTriggerShapeCircle`、`setTriggerShapeRectangle`、`setTriggerShapePolygon`、`getTriggerRadius`、`getTriggerVertices`、`getTriggerShapeRadiusOrVertices`、`getTriggerAABB`、`getTriggerLayer`/`setTriggerLayer`、`getTriggerLayerMask`/`setTriggerLayerMask`、`getTriggerSerializable`/`setTriggerSerializable`，语义、校验和默认值相同（未绑定、无形状、全位掩码）；`setTriggerShapePolygon` 接受触发器局部顶点。触发器对掩码允许的碰撞体产生 `TLP2D.Event.trigger*` 回调；触发器-触发器与同刚体对忽略。销毁刚体级联销毁其触发器。

### 求解器、时间步与重力设置

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getVelocityIterations(worldID)` | integer | 每个物理子步的序列冲量速度迭代次数 |
| `World.setVelocityIterations(worldID, iterations)` | — | 正数向下取整且 >= 1；`<= 0` 重置为 8；非数值/非有限抛错 |
| `World.getSubSteps` / `setSubSteps` | integer / — | 每次 `step` 或固定刻度的等分物理子步数；正数向下取整 >= 1；`<= 0` 重置为 1 |
| `World.getPositionIterations` / `setPositionIterations` | integer / — | 每子步位置修正迭代次数；`<= 0` 重置为 4 |
| `World.getPositionCorrection` / `setPositionCorrection` | number / — | 每次位置迭代修正穿透的比例，`[0, 1]` |
| `World.getPenetrationSlop` / `setPenetrationSlop` | number / — | 容忍穿透，有限且 `>= 0` |
| `World.getRestitutionThreshold` / `setRestitutionThreshold` | number / — | 恢复系数速度阈值，有限且 `>= 0` |
| `World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps?)` | — | 配置 `tick`。`fixedDeltaTime` 为有限 > 0，或 nil 禁用固定步进并清零累加器。可选 `maxSubSteps`（向下取整 >= 1）省略时默认 `DefaultMaxSubSteps` (8)。校验原子 |
| `World.getFixedStep(worldID)` | `fixedDeltaTime?, maxSubSteps, accumulator` | 固定步长（禁用为 nil）、每次 tick 最大固定步数、待处理累加秒数 |
| `World.setGravity(worldID, gx, gy)` | — | 重力加速度（单位/秒²），每物理子步在阻力/积分前对唤醒的 Dynamic 刚体施加一次；数值变化唤醒全部 Dynamic 刚体 |
| `World.getGravity(worldID)` | `gx, gy` | 当前重力加速度 |

### 休眠与岛

Static 与 Kinematic 永远报告唤醒。通过活跃 Dynamic–Dynamic 接触相连的 Dynamic 刚体组成岛。若岛内所有成员连续 `timeThreshold` 秒保持线速度与角速度幅值不超过阈值（且未被运动的 Kinematic 接触阻止），整岛进入休眠。休眠会清零速度，跳过积分、宽相查询与求解，并保留缓存接触且 `solve = false`。唤醒任一成员会在下一步唤醒整岛。运动中的 Kinematic 会唤醒接触到的休眠 Dynamic 刚体。

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.isBodyAwake(worldID, bodyID)` | boolean | 仅休眠的 Dynamic 刚体返回 false |
| `World.wakeBody(worldID, bodyID)` | — | 唤醒刚体（重置休眠计时，下一步经接触传播）；对 Static/Kinematic 调用会唤醒全部 Dynamic 刚体 |
| `World.sleepBody(worldID, bodyID)` | — | 立即令 Dynamic 刚体休眠并清零速度；对 Static/Kinematic 无效果 |
| `World.setSleepingEnabled` / `getSleepingEnabled` | — / boolean | 自动休眠开关；禁用会唤醒全部 Dynamic 刚体 |
| `World.setSleepSettings` / `getSleepSettings` | — / 三个数值 | 非负有限阈值（线速度、角速度、秒）；设置时唤醒全部 Dynamic 刚体 |
| `World.getSleepingStayEvents` / `setSleepingStayEvents` | boolean / — | 按世界选择休眠对是否仍发送 stay 事件（默认 false = 无清醒 Dynamic 成员时跳过） |
| `World.getBodySleepTime(worldID, bodyID)` | number | 刚体低于运动阈值已持续的秒数（唤醒后立即为 0） |
| `World.getBodyLinearDrag` / `getBodyAngularDrag` | number / number | 当前碰撞体/材质下面积加权的有效阻力 |
| `World.getBodyColliderIDs` / `getBodyTriggerIDs` / `getBodyJointIDs` | `ID[]` | 已绑定碰撞体、触发器与关节 ID 列表的副本 |

移动、旋转、缩放、给休眠 Dynamic 施力/冲量、移动 Static/Kinematic 刚体或编辑碰撞体几何时，只唤醒受影响的接触/关节连通休眠岛屿（包括旧/新 AABB 重叠）；无关的休眠体保持休眠。已清醒 Dynamic 刚体的位姿/速度/力编辑无需全岛扫描；Static/Kinematic 的编辑总是唤醒接触或关节相连的休眠体。快照会保存 `sleepingStayEvents` 世界标志。

### 边界、宽相与空间哈希

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getBoundary(worldID)` | `minX?, minY, maxX, maxY` | 禁用时 `nil, 0, 0, 0`，否则四个数值 |
| `World.setBoundary(worldID, minX?, minY?, maxX?, maxY?)` | — | 设置矩形边界（`minX < maxX`、`minY < maxY`、有限）并唤醒全部 Dynamic 刚体；无参数/全 nil 清除。部分或无效参数抛错。边界是作用于已绑定有形状 Dynamic 碰撞体的无摩擦位置约束：按 AABB 先 X 后 Y 夹紧并清零被修正轴速度，每个速度迭代都投影被触及的边界平面。需要摩擦、反弹或旋转时请使用 Static 刚体 |
| `World.getGridSize` / `setGridSize` | number / — | 空间哈希单元大小（正有限数）；重建前校验所有占用，保证原子 |
| `World.getSpatialHashMapMaximumCells` / `setSpatialHashMapMaximumCells` | integer / — | 单元素单元数上限（正整数）；原子校验 |
| `World.getBroadphase(worldID)` | string | `'hybrid'`（默认）、`'hash'` 或 `'tree'` |
| `World.setBroadphase(worldID, mode)` | — | 切换宽相模式并迁移现有碰撞体放置，不改变位姿、接触、特征 ID、累计冲量或休眠状态。Hybrid 将 Static 刚体碰撞体放入 `SpatialHashMap`，Dynamic/Kinematic 刚体碰撞体放入 `DynAABBTree` |

### 步进

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.tick(worldID, deltaTime, beforeStep?)` | integer | 固定时间步入口（用于帧循环）。校验 `deltaTime` 有限；`<= 0` 不推进并返回 0。启用固定步进（默认）时把 `deltaTime` 加入累加器，最多执行 `maxSubSteps` 个固定步（每步再分成 `subSteps` 个物理子步）；超出上限的整步被丢弃，保留小数余量。返回执行的固定步数。禁用固定步进时直接按 `deltaTime` 经 `subSteps` 推进并返回 1 |
| `World.setCollisionFilter(worldID, filter?)` | — | `filter(worldID, kind, id, colliderID)` 对碰撞体配对、CCD 和触发器生效。`kind` 是首个 ID 的类型 `"collider"` 或 `"trigger"`。返回布尔值覆盖掩码判定，返回 `nil` 回退到共享掩码位。传入 `nil` 移除过滤器。过滤器只读，按世界保存，不写入快照，不改变关节禁碰或射线查询。 离散检测在包围盒重叠时，每个子步对同一对碰撞体最多调用一次。CCD 和触发器另行检查。 |
| `World.step(worldID, deltaTime)` | — | 直接步进入口：校验有限 `deltaTime`；`<= 0` 不做事；绕过累加器，把 `deltaTime` 分成 `subSteps` 个等分物理子步。确定性，适合测试或自定义循环 |

每个物理子步依次执行：步序号递增 → 唤醒刚体的重力、阻力与积分 → CCD 精确扫掠（启用 CCD 的刚体） → 边界约束 → 宽相同步与查询 → 窄相、持久流形更新与特征 ID 刷新 → 接触清理 → 并查集岛与唤醒 → 材质组合/摩擦/恢复准备、按特征锚点的暖启动 → 速度求解迭代（含边界投影） → 位置求解迭代（slop + 角度修正） → 休眠更新 → `TLP2D.Event` 分发。

`beforeStep(worldID, dt)` 在每个实际固定步前调用一次，零步时不调用。关闭固定步进后，每次正时间推进调用一次。回调只提交本步输入，避免在其中递归推进、替换或销毁当前世界。`world:tick(dt, beforeStep)` 和 `world:setCollisionFilter(filter)` 使用相同约定。

建议：实时游戏每帧调用一次 `World.tick(worldID, frameDeltaTime)`；确定性循环调用 `World.step`。`velocityIterations`（默认 8，堆叠推荐 8–12）在单个物理子步内对缓存接触迭代；`subSteps` 把一次推进分成多个完整物理子步（更昂贵，适合极端速度）。

### 射线检测

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.testRay(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?)` | 布尔值 | 命中任意符合条件的碰撞体（当 `collideTriggers` 为 true 时也包括触发器）时返回 true。 |
| `World.castRayClosest(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?)` | 未命中返回 `false`，否则 `true, hitDistance, fraction, hitX, hitY, normalX, normalY, kind, hitID` | 最近命中。`directionX, directionY` 无需是单位向量；`hitDistance` 沿归一化方向按世界单位计算。`fraction = hitDistance / distance`，距离为 0 或省略（无限）时为 0。`normalX, normalY` 为朝向射线起点的单位表面法线，`kind` 为 `'collider'` 或 `'trigger'`，`hitID` 为碰撞体/触发器 ID。 |
| `World.castRay(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?, results?)` | `results` | 每对 `(kind, id)` 只计一次，碰撞体和触发器可能同号。将命中 ID 按由近到远（同时命中时较小 ID 优先）追加到 `results`（省略时新建表），不清空原有内容。 |
| `World.castRayHits(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?, results?)` | `results` 表 | `castRay` 的详细版本：向 `results` 追加每条命中表 `{ kind, id, fraction, distance, x, y, nx, ny }`，按由近到远排序（距离相同按 ID、再按 kind），不清空 `results`，并返回 `results`。零距离或无限距离查询的 `fraction` 为 0。 |
| `World.castRayToPoint(worldID, startX, startY, endX, endY, layerMask?, collideColliders?, collideTriggers?)` | 同 `castRayClosest` | 便捷的有限线段射线；零长度线段永不命中。 |

默认：`distance` 为 nil 表示无限距离；`layerMask` 为 nil 表示全部层；`collideColliders` 默认 true；`collideTriggers` 默认 false。`layerMask` 支持整数位掩码或混合层掩码表，并采用引擎的对称层重叠规则。方向必须有限且非零，距离必须有限且非负，层掩码位必须是合法整数。支持 Circle、Rectangle/Polygon、Point、Line 与 Grid 实心单元格（Grid 仅检测实心单元格）。射线起点位于形状内部时命中距离为 0。查询同时使用世界的两个宽相结构（DynAABBTree 与 SpatialHashMap 的碰撞体结果会去重），必要时回退到碰撞体 ID 遍历，并使用每世界可重用工作区；在提供 `collectgarbage` 的运行时中，稳定状态的 `testRay`、`castRayClosest`、`castRay` 不创建每调用临时表（仅 `castRayHits` 会为每条命中创建结果表）。

### 接触调试访问

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.getContactCount(worldID)` | integer | 活跃缓存接触数（含休眠接触） |
| `World.getContacts(worldID)` | `ContactSnapshot[]` | 新分配的独立快照。`colliderID1 < colliderID2`；`bodyID1`/`bodyID2` 为所属刚体 ID。`normalX, normalY` 是从碰撞体1指向碰撞体2的单位法线；`depth` 为流形参考深度；休眠/禁用接触的 `solve` 为 false。每个点含世界坐标 `x, y`、`depth`、稳定 `featureID` 及累计 `normalImpulse`/`tangentImpulse` |
| `World.getContactsInto(worldID, out)` | `ContactSnapshot[]` | 与 `getContacts` 相同的数据，但写入调用方提供的目标表：已存在的条目表与点表原地复用，末尾过期条目被移除，并返回 `out`。适合每帧渲染与调试显示，避免重复分配快照表 |

```lua
for _, contact in ipairs(TLP2D.World.getContacts(worldID)) do
	print(contact.colliderID1, contact.colliderID2, contact.normalX, contact.normalY, contact.depth, contact.pointCount)
end
```

### 序列化

| 函数 | 返回 | 说明 |
|---|---|---|
| `World.serialize(worldID, flags?)` | string | 用当前后端编码选中区段（默认全部位 31；见 `Serializer.WorldFlags`）。格式见第 13 节。碰撞体材质名称必须有效；有形状但无材质的碰撞体会抛错 |
| `World.deserialize(worldID, buffer, flags?)` | integer | 完整解码、校验后原子恢复选中区段；任何错误都不修改世界。`flags` 必须是快照已保存位的子集，否则抛错 `cannot deserialize world: snapshot was not saved with requested flags <missing> (saved flags <n>)`。省略 `flags` 使用快照标志。返回实际恢复的区段位掩码。 |

部分恢复规则：

- **包含 World 位：** 从快照恢复全部世界设置（求解器、固定步长/累加器、重力、休眠、边界、网格大小/上限、宽相）。**不包含 World 位：** 保留目标世界设置。
- **包含区段位：** 快照列表替换目标该类别列表，恢复记录、标志（`serializable`、层掩码、CCD、休眠状态）以及快照该类别最大 ID。
- **不包含区段位：** 保留目标该类别实体并用新缓存重建；若保留的碰撞体/触发器引用了选中刚体恢复后不存在的刚体 ID，整个反序列化原子失败。
- 最大 ID 计数器：对应区段位或 World 位存在时取自快照（必要时提升到恢复实体的最大 ID）；未触碰区段保留目标计数器。
- 成功后，缓存接触、宽相放置/哈希、接触事件配对状态与步序号会重建/重置；休眠 Dynamic 刚体保留恢复的 awake/sleepTime 状态；Static/Kinematic 为唤醒。被恢复区段的旧 OO 包装失效。
- 注册表（`Material`、`Shape`、`Layer`）**不属于**世界快照，`deserialize` 从不修改它们；请在恢复前用各自 `serialize`/`deserialize` 或注册函数准备。

```lua
local registry = {
	materials = TLP2D.Material.serialize(),
	shapes = TLP2D.Shape.serialize(),
	layers = TLP2D.Layer.serialize(),
}
local snapshot = TLP2D.World.serialize(worldID)
-- 之后在已加载/合并相同注册表的新 Lua 状态中：
TLP2D.World.deserialize(worldID, snapshot)
-- 或只恢复选中区段：
local bodiesOnly = TLP2D.World.serialize(worldID, TLP2D.Serializer.WorldFlags.Bodies)
TLP2D.World.deserialize(worldID, bodiesOnly)
```

## 15. 面向对象 API

所有支持的运行时上 `TLP2D.Object` 均为 true。`WorldObject`、`BodyObject`、`ColliderObject`、`TriggerObject`、`JointObject` 是保存 ID 并委托给 `TLP2D.World` 的轻量表包装；行为与错误和函数式 API 完全相同。使用 `:method(...)` 语法。

```lua
local world = TLP2D.WorldObject.new({ gridSize = 2 })
local ground = world:newStaticBody()
local floor = world:newCollider(ground)
floor:setShapeRectangle(40, 2)
local box = world:newDynamicBody()
local collider = box:createCollider()
collider:setShapeRectangle(2, 2)
box:setPosition(0, 4)
world:setGravity(0, -10)
for _ = 1, 240 do world:step(1 / 60) end
print(box:isAwake(), box:getMass())
world:delete()
```

### 包装生命周期

- `WorldObject.new(options?)` 创建新世界并返回包装。`world:getID()` 返回世界 ID；`world:exists()`；`world:delete()` 销毁世界并使其失效。
- `WorldObject` 持有其 `BodyObject`、`ColliderObject`、`TriggerObject`、`JointObject` 包装列表。`world:newStaticBody()`、`newKinematicBody()`、`newDynamicBody()`、`newCollider(bodyObject?)`、`newTrigger(bodyObject?)` 返回包装。传入 `bodyObject` 会把新碰撞体/触发器绑定到它（必须是同世界的存活 `BodyObject`）。`body:createCollider()` / `body:createTrigger()` 一步创建并绑定。
- `world:deserialize(buffer, flags?)` 返回实际恢复的区段位掩码。只替换已恢复区段的包装对象，其余仍有效。用 `iterateBodies`、`iterateColliders`、`iterateTriggers`、`iterateJoints` 取得新包装。
- 被销毁的包装 `:exists() == false`，后续操作经由底层 API 抛错。`iterateColliders`/`iterateTriggers` 清理失效包装。Lua 5.2+ 与 Lua 5.1/LuaJIT/WOS 上未使用包装在运行时支持终结器时会安全终结；Luau 不执行终结器，请确定性调用 `:delete()`/`world:delete()`。

### WorldObject 公共方法

显式转发到函数式 API（隐式 `self` 后传相同参数）：`tick`、`setCollisionFilter`、`step`、`getID`、`exists`、`delete`、`clearBodies`、`getVelocityIterations`、`setVelocityIterations`、`getSubSteps`、`setSubSteps`、`getPositionIterations`、`setPositionIterations`、`getPositionCorrection`、`setPositionCorrection`、`getPenetrationSlop`、`setPenetrationSlop`、`getRestitutionThreshold`、`setRestitutionThreshold`、`setFixedStep`、`getFixedStep`、`getGravity`、`setGravity`、`getSleepingEnabled`、`setSleepingEnabled`、`getSleepSettings`、`setSleepSettings`、`getBoundary`、`setBoundary`、`getGridSize`、`setGridSize`、`getSpatialHashMapMaximumCells`、`setSpatialHashMapMaximumCells`、`getBroadphase`、`setBroadphase`、`getContactCount`、`getContacts`、`getContactsInto`、`serialize`、`deserialize`、`getBodyCount`、`iterateBodyPoses`、`iterateColliderBounds`、`iterateBodies`、`getColliderCount`、`iterateColliders`、`getTriggerCount`、`iterateTriggers`、`newStaticBody`、`newKinematicBody`、`newDynamicBody`、`newCollider`、`newTrigger`、`createJoint`、`testRay`、`castRay`、`castRayClosest`、`castRayHits`、`castRayToPoint`、`hasJoint`、`getJointCount`、`iterateJoints`、`clearForces`、`getSleepingStayEvents`、`setSleepingStayEvents`。

`world:iterateBodyPoses()` 和 `world:iterateColliderBounds()` 直接返回上表的数值和 ID。需要包装对象时使用 `world:iterateBodies()` 或 `world:iterateColliders()`。

### BodyObject 方法

`getID`、`getWorld`、`exists`、`delete`、`getType`、`getPosition`、`setPosition`、`changePosition`、`getVelocity`、`setVelocity`、`changeVelocity`、`getRotation`、`setRotation`、`changeRotation`、`getAngularVelocity`、`setAngularVelocity`、`changeAngularVelocity`、`applyForce`、`applyTorque`、`applyForceAtPoint`、`applyImpulse`、`applyAngularImpulse`、`applyImpulseAtPoint`、`clearForces`、`getForce`、`getTorque`、`getAABB`、`getMass`、`getAngularMass`、`isAwake`、`wake`、`sleep`、`getSleepTime`、`getLinearDrag`、`getAngularDrag`、`getColliderIDs`、`getTriggerIDs`、`getJointIDs`、`getCCD`、`setCCD`、`isSerializable`、`setSerializable`、`createCollider`、`createTrigger`。

`getWorld()` 返回所属 `WorldObject`；`createCollider`/`createTrigger` 返回已绑定到该刚体的碰撞体/触发器包装。

### ColliderObject 与 TriggerObject 方法

ColliderObject：`getID`、`getWorld`、`exists`、`delete`、`getBody`、`setBody(bodyObject?, localX?, localY?, localRotation?)`、`getLocalPosition`、`setLocalPosition`、`getLocalRotation`、`setLocalRotation`、`getShape`、`setShape`、`getShapeData`、`setShapeCircle`、`setShapeRectangle`、`setShapePolygon`、`setShapePoint`、`setShapeLine`、`setShapeGrid`、`setShapePredefinedGrid`、`getPoint`、`getLineEndpoints`、`getGrid`、`getRadius`、`getVertices`、`getRadiusOrVertices`、`getAABB`、`getMaterial`、`setMaterial`、`getLayer`、`setLayer`、`getLayerMask`、`setLayerMask`、`isSerializable`、`setSerializable`。

TriggerObject：除材质方法外与 ColliderObject 相同：`getID`、`getWorld`、`exists`、`delete`、`getBody`、`setBody`、`getLocalPosition`、`setLocalPosition`、`getLocalRotation`、`setLocalRotation`、`getShape`、`setShape`、`getShapeData`、`setShapeCircle`、`setShapeRectangle`、`setShapePolygon`、`setShapePoint`、`setShapeLine`、`setShapeGrid`、`setShapePredefinedGrid`、`getPoint`、`getLineEndpoints`、`getGrid`、`getRadius`、`getVertices`、`getRadiusOrVertices`、`getAABB`、`getLayer`、`setLayer`、`getLayerMask`、`setLayerMask`、`isSerializable`、`setSerializable`。

### JointObject 方法

`getID`、`getWorld`、`exists`、`delete`、`getType`、`getBody1`、`getBody2`、`getAnchor1`、`getAnchor2`、`getCollideConnected`、`setCollideConnected`、`getLimits`、`setLimits`、`isLimitEnabled`、`setLimitEnabled`、`isMotorEnabled`、`setMotorEnabled`、`getMotor`、`setMotor`、`getAngle`、`getReferenceAngle`、`getTranslation`、`getAxis`。

`world:createJoint(jointType, bodyObject1, bodyObject2, options?)` 接受同世界的存活 `BodyObject` 或 `nil`（世界端，不能两端都是 nil）；非法包装抛错 `bad argument #2 'bodyObject': BodyObject of the same world or nil expected`。`world:iterateJoints()` 返回 `JointObject` 包装的 `ipairs` 列表（`for _, joint in world:iterateJoints() do`）；`world:hasJoint(jointID)`、`world:getJointCount()` 和 `joint:delete()` 与函数式 API 对应。`joint:getBody1/2()` 返回缓存的包装，世界端返回 nil。`getLimits/setLimits`、`isLimitEnabled/setLimitEnabled`、`isMotorEnabled/setMotorEnabled`、`getMotor/setMotor` 按关节类型分派；Weld 访问限制或非马达关节访问马达会抛错。

`getBody()` 返回所属 `BodyObject` 或 nil；`setBody` 接受同世界的 `BodyObject` 或 nil（解绑）；类型/世界无效抛错 `bad argument #1 'bodyObject': BodyObject of the same world or nil expected`。`ColliderObject:setBody` 可同时转发可选局部变换值。`WorldObject:newCollider(bodyObject?)` 与 `WorldObject:newTrigger(bodyObject?)` 在创建前校验 body 参数，且这是世界级仅有的碰撞体/触发器工厂方法（不存在 `WorldObject.createCollider` 与 `WorldObject.createTrigger`）。

## 16. 调优、运行时说明与限制

### 求解器与时间步调优

- `velocityIterations`：默认 8；更高堆叠推荐 8–12。过低（1–4）可能使堆叠发软或抖动。
- `positionIterations` / `positionCorrection` / `penetrationSlop`：速度求解后修正残余重叠。默认 `correction = 0.8`、`slop = 0.005` 会留下少量静止穿透。`positionCorrection = 0` 关闭位置修正。
- `restitutionThreshold`：仅当新建或重新激活接触的接近速度超过阈值时施加恢复系数；持续静止接触不会反复注入恢复能量。
- 固定步进：`World.tick` 累加真实时间并执行 `fixedStep`（默认 1/60）固定步，每次最多 `maxSubSteps`（默认 8）步；多余整步丢弃，保留小数余量。用 `setFixedStep(worldID, nil)` 禁用后 `tick` 直接推进，或直接调用 `World.step`。
- `subSteps`：把一次 `step`/固定刻度分成 N 个更小的完整物理步（每步都做积分+求解+事件）。刚度优先靠迭代次数；极端速度或需要更细事件时序时使用子步。

### CCD

- 按刚体开启：`World.setBodyCCD(worldID, bodyID, true)`（默认 false）。对 Dynamic 与 Kinematic 及其全部附属有形状碰撞体生效；Static 不能使用 CCD，设置会被拒绝，`getBodyCCD` 返回 false。
- 精确保守推进，分段处理：扫掠 AABB 剪枝，带符号距离/SAT 距离函数求最早碰撞时间，旋转用弧长细分处理（每个子扫掠最多 0.5 弧度，每阶段最多 128 次子扫掠）。遵守层掩码。涉及 Dynamic 的 TOI 对会停在极小重叠（skin），由常规离散求解器处理接触；不含 Dynamic 的对（Kinematic 撞 Static）停在正间隙。
- CCD 支持所有形状：Circle、Polygon/Rectangle、Point、Line 与 Grid（Grid-Grid 逐实心单元对扫掠）。Point–Point、Point–Line 与 Line–Line 永不碰撞，也不会产生 TOI。CCD 可防止高速穿墙/穿杆，但不是所有旋转角落情形的完整解；极端角速度仍受子扫掠预算限制。关闭 CCD 只有一次标志检查的开销；启用 CCD 的刚体承担扫掠成本。
- Grid 与凸多边形分离时使用精确的单元格到凸多边形距离；碰撞时刻会移除 Dynamic 刚体的向内法线速度分量，因此旋转方块撞到 Grid 角点会自然滚落，而不是卡死或速度无限增长。

### 运行时与沙箱兼容

- 已在 Lua 5.1、5.2、5.3、5.4、5.5、LuaJIT 2.0/2.1、Luau 以及严格 LuaJIT-WOS（NecroDancer）模组沙箱上测试，覆盖标准版与压缩版。
- 环境检测支持显式传入可识别环境名 vararg，也支持自动检测（`_G.script`/log 探测 → `LuaJIT-WOS`，`_G.jit` → `LuaJIT`，`_G._VERSION` → Lua 版本，回退 Lua 5.1）。所有特权探测均带 pcall 保护。
- WOS 模组兼容：默认权限不提供 `newproxy`、`getmetatable`、`rawget`、`collectgarbage`、`os`、`debug`、`jit`、`string.buffer`、`load`；引擎无需这些即可加载，可用时通过 `require("system.utils.serial.LJBuffer")` 与 `require("system.utils.Proxy")` 接入，从不写未声明全局变量，并通过字节码审计（零全局写入、仅白名单全局读取）。
- 序列化后端：支持缓冲区的 LuaJIT 2.1/WOS 使用 `LJBuffer`，否则安全字面量 `Default`；`Serializer.type` 报告当前后端。
- Luau：无 `load`、`require`、`collectgarbage`、`bit`；OO 包装在可用时使用哨兵/`newproxy`，回退到表 `__gc`；Luau 不执行 `__gc`，请显式 delete。

### 已知限制

- 仅二维；仅凸多边形（不做凹多边形分解）；碰撞体/触发器形状为圆、矩形、凸多边形、Point、Line 与 Grid。Grid 在碰撞体局部空间中轴对齐且最多 65536 个单元格；每个实心单元作为独立凸块处理，实心单元的质量/惯量与接触均精确。
- 关节为刚性约束（Distance/Revolute/Weld/Prismatic），不是可断裂关节或软体弹簧；不支持齿轮/齿条/滑轮关节；除触发器外无传感器（触发器只产生事件，不产生力）；无逐碰撞体休眠/CCD 覆盖；世界边界无摩擦。
- 关节选项是创建时的世界空间锚点；之后移动刚体位置/旋转会按预期移动相连锚点（用关节访问器查询当前世界锚点）。关节马达与限制使用带暖启动的顺序冲量，并参与岛屿休眠。
- 事件为全局八个回调（不是逐世界/逐对订阅）；触发重叠使用严格形状检测和碰撞体/触发器层掩码，触发器之间不触发。除非世界通过 `setSleepingStayEvents(true)` 选择接收，休眠对的 stay 事件会被跳过。
- 两个刚体之间除非至少一方启用 CCD，否则不做连续碰撞检测；CCD 扫掠依据上次积分得到的刚体运动，每个子步在首次撞击处停止。
- 世界快照按名称保存材质，不内嵌材质/形状/层注册表；恢复前需确保这些注册表已有引用项。
- `Serializer.Default` 仅支持有限数、布尔、字符串与表；任意 userdata/函数不能序列化。

## 17. 迁移说明（0.6.x → 1.1.0）

- **1.1.0**　`World.tick` 新增可选的 `beforeStep` 回调。新增 `setCollisionFilter`、`iterateBodyPoses` 和 `iterateColliderBounds`，均有对应对象方法。导出快照时，若排除刚体，也要排除引用它的碰撞体、触发器和关节。修正接触摩擦后，同一输入在新旧版本中可能产生不同轨迹。
- **1.0.3 Playground JIT 开关。** 引擎库 API 不变。LOVE Playground 在 **调试 → 性能** 中新增 **JIT 编译** 开关，可立即开启/关闭 LuaJIT 编译并刷新已编译的跟踪记录；选择以 `jitEnabled` 保存在 `profile.json` 中并在启动时恢复。非 LuaJIT 运行环境会显示提示。
- **1.0.2 性能修复。** 无公共 API 变化。运行时活跃列表（清醒动态刚体、运动学运动刚体、待处理力刚体）、每个碰撞体的接触邻接表以及活跃/求解接触与关节记录列表，使每步开销随清醒刚体和运动学刚体数量增长，而不是随全部刚体/接触数量增长。休眠刚体不再参与积分、CCD、岛屿、求解器迭代、事件 stay 与力矩清除；唤醒/休眠辅助函数及销毁/恢复会同步维护这些列表。事件投递和序列化输出保持不变。`DynAABBTree` 在插入时会做局部 AVL 式旋转，避免重复降序更新导致树退化并触发频繁整树重建。详见 `docs/CHANGELOG_ZhCn.md` 与 `benchmarks/RESULTS.md`。
- **1.0.1 性能修复。** 新增 `World.getContactsInto` / `WorldObject:getContactsInto` 以复用接触快照表。Playground 渲染器复用每帧布局的视口表（避免每次 `worldToScreen` 都调用 `Layout.compute` 分配新表）、复用多边形临时数组与接触快照；引擎热路径让普通接触跳过仅 Grid 需要的单元格字段处理，并在步与步之间复用 CCD 临时存储。引擎 API 语义与序列化格式保持不变。
- **1.0.0 审查发布。** 引擎 API 与 0.14.1 向后兼容。新增：`World.castRayHits` / `WorldObject:castRayHits`；`World.deserialize` 额外返回生效的标志位掩码（忽略多余返回值的旧调用不受影响）。行为加固：对 Static 刚体调用 `World.setBodyCCD(worldID, bodyID, true)` 现在会报错而非静默忽略；`Shape.deserialize` 在提交前完整校验所有多边形与 Grid 记录；OO `Distance` 的限制查询报告为启用，`setLimitEnabled` 提示改用 `setLimits`，Weld 则报告没有限制/马达；Grid-Grid 接触特征 ID 现包含单元格元组以保持稳定匹配；射线检测对全部宽相结果去重，预热后除 `castRayHits` 的结果表外不再为每次调用分配内存。序列化快照仍为 v3，`WorldFlags` 不变。仓库源码现在位于 `src/`，测试位于 `tests/`，工具位于 `tools/`，基准数据位于 `benchmarks/`（原先隐藏在 `.tools/dev/`）。详见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md) 与 [AUDIT_ZhCn.md](AUDIT_ZhCn.md)。

- 刚体不再携带形状或材质。创建碰撞体（`World.createCollider(worldID)`），设置形状/材质/层，再用 `World.setColliderBody(worldID, colliderID, bodyID, ...)` 绑定。刚体工厂只接收 `worldID` 并在 `(0, 0)` 创建；用 `setBodyPosition`/`setBodyRotation` 设置位姿。旧 `setBodyShape*`、`getBodyShape*`、`setBodyMaterial`、`getBodyMaterial`、`getBodyData`、`getBodyRadius`、`getBodyVertices`、`getBodyShapeRadiusOrVertices` 已移除。
- `TLP2D.Body.DefaultMaterial` → `TLP2D.Collider.DefaultMaterial`。`Material.reset(true)` 移除内置材质并令默认材质为 nil（推进有形状 Dynamic 碰撞体前需先创建/注册材质）。
- `World.getSolverIterations` / `setSolverIterations` → `World.getVelocityIterations` / `setVelocityIterations`；`World.DefaultSolverIterations` 移除（使用 `World.DefaultVelocityIterations` / `World.setVelocityIterations`）。
- `World.serialize(worldID)` / `deserialize(worldID, buffer)` 现使用带 flags 的版本 2 信封，包含刚体、碰撞体、触发器、设置、CCD、休眠状态与层掩码。`TLP2D.Serializer.serialize` / `deserialize` 公开函数已移除；使用 `Serializer.type` / `Serializer.WorldFlags` 及注册表各自的 `serialize`/`deserialize`。
- 移除 `World.getBodyShapeData`；改用 `World.getColliderShapeData(worldID, colliderID)`。`getBodyAABB` 现返回刚体附属有形状碰撞体的联合 AABB。
- OO API：`BodyObject` 的形状/材质方法被 `ColliderObject` / `TriggerObject` 包装及刚体 `createCollider`/`createTrigger` 取代。`WorldObject:deserialize(buffer, flags)` 支持 flags。
- 新增触发器与层 API、`TLP2D.Event` 回调、混合宽相（默认 `hybrid`）和逐刚体 CCD（`getCCD`/`setCCD`）。0.7.0–0.10.0 详情见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。
- 0.10.1 中移除了 `WorldObject:createCollider` / `createTrigger`，改用 `WorldObject:newCollider` / `newTrigger`（`BodyObject` 仍保留 `createCollider` / `createTrigger`）。OO 方法改为显式定义，不再在加载时生成；内部嵌套的 `physicsInternal.*` 辅助表已展平；标准版分发文件由 StyLua 格式化。
- 0.10.2 以 DPI 感知的设计 token 系统重构了 Physics Playground 界面，并修复输入框双击/再次点击时的崩溃；引擎物理 API 未变。详见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md) 与 [love-playground/DESIGN.md](../love-playground/DESIGN.md)。
- 0.11.0 为刚体和关节新增力/冲量接口（`World.applyForce`、`applyTorque`、`applyForceAtPoint`、`applyImpulse`、`applyAngularImpulse`、`applyImpulseAtPoint`、`clearBodyForces`、`clearForces`、`getBodyForce`、`getBodyTorque`）以及四种关节（`TLP2D.Joint.Type`：Distance、Revolute、Weld、Prismatic）的 `World.createJoint`/`destroyJoint`/访问器、`JointObject` 和 BodyObject 力方法。快照升级为版本 3，`WorldFlags.Joints = 16`（默认 flags 31 表示全部）；仍可读取旧 v2 快照。`World.clearBodies` 与 `destroyBody` 会级联清理关节。0.11.0 以增补为主；Physics Playground 新增 Joints 预设、关节叠加显示、推力/旋转控件及关节存档/复制支持。详见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。
- 0.11.4 的 Physics Playground/引擎不再在每个物理步扫描所有刚体与碰撞体：Dynamic/Kinematic 刚体、有形状的 Static 碰撞体、边界命中、脏碰撞体与活跃宽相碰撞体都维护在增量索引列表中；触发器同步只处理脏碰撞体；材质校验与静态广播缓存改为增量更新。公开 API 与行为不变，但大型世界（例如 10,000 静态体的 Performance 预设）在刚体静止/休眠时快得多。引擎测试：30 个文件、5130 项。
- 0.11.3 引擎新增 Point（点质量）与 Line（零厚度线段）形状（`Shape.Type.Point = 4`、`Shape.Type.Line = 5`），带碰撞体/触发器 setter、getter、OO 包装器、脚本门面与序列化支持（仍为快照 v3），并遵循严格零面积碰撞规则。几何编辑（形状、局部位置/旋转、碰撞体重新绑定刚体）现在会通过旧/新 AABB 与接触/关节岛屿唤醒相邻休眠 Dynamic 刚体。游乐场修复了打开存档/脚本文件夹按钮（通过加载 `shell32.ShellExecuteW`），新增 Performance 性能预设（10,000 个静态 + 240 个动态刚体）、视口裁剪、对象列表虚拟化与 Point/Line 形状编辑。生成的打包文件夹仍被 git 忽略；其余引擎 API 保持增补兼容。
- 0.11.2 的引擎 API 与 0.11.1 保持一致，本版本主要更新 Physics Playground：关节列表与筛选、视口关节拾取、关节检查器编辑、自定义关节名称与槽位持久化、自动创建缺失目录的文件夹打开修复，以及独立可执行文件内嵌应用图标。生成的独立文件夹 `dist/TinyLuaPhysics2D-Playground-win64/` 已被 git 忽略，发布压缩包仍随 git 跟踪。
- 0.11.1 的引擎 API 与 0.11.0 保持一致，本版本主要更新 Physics Playground（SemiBold 默认字体、预设重力 −9.81、Move/Rotate/Push/Torque/Scale 工具、按住持续施力、碰撞体/触发器列表筛选、自定义层与碰撞矩阵编辑、沙盒脚本与编辑器、修复嵌套存档目录创建、在 `dist/` 中提供 Windows 独立发布包）。
- 0.10.4 将两个材质接触时的恢复系数改为取**较大值**（此前取较小值），因此 Bouncy（0.95）撞到 Stone（0.1）无论顺序如何都会明显反弹。Physics Playground 增大默认字号，新增主题字体/字号/界面缩放与独立全局界面缩放、从 `fonts/` 发现字体、可配置存档目录和槽位/全部删除，并修复 Bounce 预设。详见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。
- 0.10.3 修复了仅注册整数层时使用混合表掩码的崩溃：引擎层掩码快速路径遇到表掩码会自动回退到混合处理；Physics Playground 新增主题、本地化、图标、多世界会话、对象命名/搜索和调试材质标签，引擎 API 未变。详见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。

- 0.12.0 引擎新增 **Grid** 形状（`Shape.Type.Grid = 6`），支持预定义/内联实心单元网格、碰撞体/触发器 setter 与 getter、OO/脚本门面与序列化（快照仍为 v3）；新增休眠事件 `Event.bodyAwake`/`Event.bodySleep`、按世界的 `get/setSleepingStayEvents`、只读刚体 getter（`getBodySleepTime`、`getBodyLinearDrag`、`getBodyAngularDrag`、`getBodyColliderIDs`、`getBodyTriggerIDs`、`getBodyJointIDs`）以及针对位姿/速度/力/关节/Static/Kinematic 编辑的受限岛屿唤醒。Line-多边形接触重写（严格支撑线分离、逐接触点深度与法线滞后）以消除角点/45° 抖动。Playground 新增 Grid 编辑/预设、只统计 Dynamic 的 Awake HUD、鼠标世界坐标、性能监测浮层、可编辑的工具力度/阻尼、Kinematic 拖动速度、碰撞体/触发器/关节检查器中的刚体摘要，以及默认跳过休眠 stay 事件与 sleep_watch 示例脚本。引擎测试：33 个文件共 5544 项。
- 0.13.0 的引擎 API 与序列化格式不变；游乐场新增左侧世界/预设/对象标签页、带最小/平均/最大/全部模式与采样间隔的 8 图性能监测浮层、每 60 秒与退出时自动保存的 `profile.json` 配置档案、重置默认值按钮、粗体标题与更清晰的检查器分割线。`World.setSleepingStayEvents` 随世界快照保存且仅影响回调，不影响物理。脚本编辑器与脚本 API 参考见 `love-playground/SCRIPTING_ZhCn.md`。0.13.0 引入的原生加速库已在 1.0.0 中彻底移除。
- 0.14.0 新增基于宽相的射线检测（`World.testRay`、`castRayClosest`、`castRay`、`castRayToPoint`）与每世界可重用工作区，修复 Grid 角点 CCD 冻结/速度失控，并将 Select 设为默认的第一个工具栏工具。序列化格式不变。预设不再改变调试叠加状态；游乐场新增带 `ray_sensors` 示例脚本的 Raycast 预设、对象标签页中的动态关节创建与 Clone Body。
- 1.0.0 彻底移除实验性原生加速器：不再提供 `TLP2D.Native`、`dist/TinyLuaPhysics2DNative.dll`、`dist/TinyLuaPhysics2DNative.lua`、`native/` 源码以及 Playground 的 `--engine=native`/`--native`；仅保留 standard 与 minified 两个纯 Lua 构建。旧 `profile.json` 与自定义预设中的 `engine: "native"` 会安全迁移为 `standard`。引擎 API 与序列化格式保持不变。

### 当前 API 快速对照

| 需求 | 用法 |
|---|---|
| 创建碰撞方块 | `body = World.createDynamicBody(w); c = World.createCollider(w); World.setColliderShapeRectangle(w, c, 2, 2); World.setColliderBody(w, c, body); World.setBodyPosition(w, body, 0, 4)` |
| 创建后改形状 | `World.getColliderBody` → `World.setColliderShape*(worldID, colliderID, ...)` |
| 读取质量/惯量 | `World.getBodyMass(worldID, bodyID)` / `getBodyAngularMass` |
| 监听碰撞 | `TLP2D.Event.colliderBegin/collider/colliderEnd` |
| 传感器区域 | `tr = World.createTrigger(w); setTriggerShape*; setTriggerBody; Event.trigger*` |
| 层过滤 | `Layer.register`、`World.setColliderLayer/LayerMask`、`setTriggerLayer/LayerMask` |
| CCD 子弹 | `World.setBodyCCD(worldID, bodyID, true)` |
| 注册表迁移 | 先 `Material/Shape/Layer.serialize` + `.deserialize`，再 `World.deserialize` |
| 推/旋转动态刚体 | `World.applyImpulse(w, body, ix, iy)` / `World.applyAngularImpulse(w, body, ai)`（或 BodyObject 方法） |
| 每步持续施力 | 在 `World.step` 前调用 `World.applyForce` / `applyTorque`（步进后清零） |
| 连接两个刚体 | `World.createJoint(w, TLP2D.Joint.Type.Revolute, bodyA, bodyB, { anchor1X=..., anchor1Y=..., anchor2X=..., anchor2Y=..., enableMotor=true, motorSpeed=2, maxMotorTorque=10 })` |
