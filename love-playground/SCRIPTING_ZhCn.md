# 物理游乐场 — 脚本编辑器与脚本 API

[English](SCRIPTING.md) · [游乐场说明](README_ZhCn.md)

物理游乐场可以为每个世界会话挂载沙盒中的 Lua 脚本。脚本通过 `world` 门面
读写刚体、通过 `draw` 绘制自定义叠加内容，并响应引擎回调事件；脚本永远
拿不到引擎模块表本身。

## 打开编辑器

- 右侧 **World（世界）** 标签页中的 **脚本编辑器** 按钮即可打开模态编辑器。
- 脚本保存在 `<当前存档目录>/scripts/<名称>.lua`。应用内 `scripts/` 附带的示例脚本
  是只读的；保存同名脚本会覆盖并优先加载用户版本。
- **保存** 写入编辑缓冲区（Ctrl+S）；**挂载** 执行一次脚本并注册回调；
  **重新加载** 重新读取文件并挂载；**卸载** 仅移除回调；**删除** 删除用户脚本
  （内置示例不可删除）；**新建脚本** 创建 `script_N`；**打开脚本文件夹** 在系统
  文件管理器中打开目录。
- 脚本名称仅可包含字母、数字、`_`、`-`（1–48 个字符），文件最大 512 KiB。读取、编辑器保存和加载运行时都会检查该上限。
- 编辑器支持行号、选择（Shift+方向键、Home/End、PageUp/PageDown）、撤销/重做
  （Ctrl+Z / Ctrl+Y）、复制/剪切/粘贴、全选、Tab 插入两个空格、回车自动缩进、
  鼠标定位。较长的脚本建议使用 VS Code 等外部编辑器编辑后点击**重新加载**。

## 生命周期

1. 挂载时在全新沙盒中执行整个脚本块一次。可以把回调定义为沙盒全局函数，也可以
   `return` 一个回调表。
2. 回调出错会在事件日志记录 `Script '<名称>' error in <回调>`，并禁用该脚本直到
   重新加载或重新挂载；其他脚本和世界继续运行。
3. 脚本属于一个世界会话；切换世界或加载预设会卸载该会话的运行实例；复制世界会
   复制挂载脚本名称。存档槽位的 `.scripts` 附属文件保存挂载名称。

## 回调

| 回调 | 调用时机 | 参数 |
| --- | --- | --- |
| `update(dt)` | 每个实际物理步积分前调用一次，`dt` 是本步的秒数。同一显示帧可能调用零次或多次 | 数字 |
| `render()` | 世界视口绘制完成后，裁剪到视口内 | 无 |
| `colliderBegin(event)` | 碰撞体对开始接触 | 事件表 |
| `collider()` | 碰撞体对持续接触（受休眠 stay 规则影响） | 无 |
| `colliderEnd(event)` | 碰撞体对结束接触 | 事件表 |
| `triggerBegin(event)` | 刚体进入触发器 | 事件表 |
| `trigger()` | 刚体停留在触发器内 | 无 |
| `triggerEnd(event)` | 刚体离开触发器 | 事件表 |

碰撞事件字段为 `worldID`、`bodyID1`、`colliderID1`、`bodyID2`、`colliderID2`；
触发器事件字段为 `worldID`、`triggerBodyID`、`triggerID`、`otherBodyID`、`colliderID`。

Debug 标签页的**休眠时仍发送 stay 事件**开关对应
`World.setSleepingStayEvents`，会随世界快照序列化，且只影响事件回调而不影响物理。
默认在一对对象没有清醒的 Dynamic 刚体时跳过 stay 事件，begin/end 仍正常触发；
脚本也可以调用 `world.setSleepingStayEvents(true)` 恢复该世界的旧行为。

## 沙盒环境

脚本可用标准函数：`assert, error, ipairs, next, pairs, pcall, xpcall, select,
tonumber, tostring, type, unpack, rawget, rawset, rawequal`，以及 `math`、`string`、`table`、`utf8`、`bit` 的私有副本。
`env._G` 指向脚本环境。

以下内容**不可用**：`os`、`io`、`debug`、`require`、`load`/`loadstring`、
`package`、`coroutine`、`love`、`setmetatable`、`getmetatable` 以及引擎模块表 `TLP2D`。由于库都是副本，修改它们
不会影响宿主。请只使用 `world.*`、`draw.*`、`log`/`print` 与回调。

请只运行来源可信的脚本。LuaJIT 以解释模式执行脚本，挂载时最多执行 400,000 条指令，每次回调最多 120,000 条，之后恢复宿主的指令钩子。回调出错会停用脚本，直到重新加载。指令预算无法限制内存用量和宿主调用的耗时。

每个会话下的全部脚本每秒共享 300 条日志额度。超出的消息会被跳过，编辑器显示当前脚本累计跳过的条数。宿主报错仍会显示，事件日志保留最近 300 条。

## `world` API

所有函数作用于脚本所属世界，ID 均指该世界的对象。

```lua
world.BodyType          -- Static / Kinematic / Dynamic
world.ShapeType         -- None / Circle / Rectangle / Polygon / Point / Line / Grid
world.getBodyIDs() / getColliderIDs() / getTriggerIDs() / getJointIDs()
world.hasBody(id)
world.getBodyType(id) / getBodyTypeName(id)
world.getName(kind, id) / getUserData(kind, id)   -- kind: "body","collider","trigger","joint"
```

`getName` 返回自定义名称（或 nil），`getUserData` 返回用户数据表的深拷贝
（或 nil）。用户数据源码在 Inspector 中编辑，必须以 `return` 开头并返回表，
并在同一安全沙盒中求值。

```lua
-- 刚体、力与运动
world.getBodyPosition(id) / setBodyPosition(id, x, y)
world.getBodyRotation(id) / setBodyRotation(id, radians)
world.getBodyVelocity(id) / setBodyVelocity(id, vx, vy)
world.getBodyAngularVelocity(id) / setBodyAngularVelocity(id, omega)
world.getBodyAABB(id) / getBodyMass(id) / getBodyAngularMass(id)
world.isBodyAwake(id) / wakeBody(id) / sleepBody(id)
world.getBodyCCD(id) / setBodyCCD(id, enabled)
world.applyForce(id, fx, fy) / applyTorque(id, torque)
world.applyForceAtPoint(id, fx, fy, px, py)
world.applyImpulse(id, ix, iy) / applyAngularImpulse(id, ai)
world.applyImpulseAtPoint(id, ix, iy, px, py)
world.clearBodyForces(id) / getBodyForce(id) / getBodyTorque(id)
world.getBodySleepTime(id) / getBodyLinearDrag(id) / getBodyAngularDrag(id)
world.getBodyColliderIDs(id) / getBodyTriggerIDs(id) / getBodyJointIDs(id)

-- 世界设置与事件
world.worldID
world.getSleepingStayEvents() / setSleepingStayEvents(enabled)
world.getGravity() / setGravity(x, y)
world.getIterations() / setIterations(n)
world.getFixedStep() / getBoundary() / setBoundary(minX, minY, maxX, maxY)
world.getContacts()        -- 当前接触表的拷贝
```

**射线检测**

```lua
world.testRay(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?)
world.castRayClosest(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?)
-- -> 未命中返回 false，否则 true, hitDistance, fraction, hitX, hitY, normalX, normalY, kind, id
world.castRay(x, y, dx, dy, distance?, layerMask?, collideColliders?, collideTriggers?, results?)
world.castRayToPoint(startX, startY, endX, endY, layerMask?, collideColliders?, collideTriggers?)
```

`castRay` 将去重后的数字碰撞体/触发器 ID 按由近到远追加到 `results`（省略时新建表）；`kind` 为 `'collider'` 或 `'trigger'`。默认无限距离、全部层、检测碰撞体、不检测触发器。支持 Circle、Polygon/Rectangle、Point、Line 与 Grid 实心单元格；Raycast 预设的 `ray_sensors` 脚本是完整示例。

```lua
-- 碰撞体与触发器
world.getColliderBody(id) / getColliderShape(id) / getColliderShapeData(id)
world.getColliderLocalPosition(id) / setColliderLocalPosition(id, x, y)
world.getColliderLocalRotation(id) / setColliderLocalRotation(id, radians)
world.getColliderAABB(id) / getColliderVertices(id)
world.setColliderShapePoint(id)
world.setColliderShapeLine(id, x1, y1, x2, y2)
world.getColliderPoint(id) / getColliderLineEndpoints(id)
world.setColliderShapeGrid(id, width, height, rows, cols, cells)
world.setColliderShapePredefinedGrid(id, width, height, predefGrid)
world.getColliderGrid(id)   -- width, height, rows, cols, cells(copy)

world.getTriggerBody(id) / getTriggerShape(id) / getTriggerShapeData(id)
world.getTriggerAABB(id)
world.setTriggerShapePoint(id)
world.setTriggerShapeLine(id, x1, y1, x2, y2)
world.getTriggerPoint(id) / getTriggerLineEndpoints(id)
world.setTriggerShapeGrid(id, width, height, rows, cols, cells)
world.setTriggerShapePredefinedGrid(id, width, height, predefGrid)
world.getTriggerGrid(id)

-- 关节
world.getJointType(id) / getJointBodies(id)
world.getJointAnchor1(id) / getJointAnchor2(id)

-- 日志
log("hello", value)     -- print 为别名
```

力和力矩持续到下一次推进世界的顶层 tick/step 后自动清零；冲量立即生效。只有
Dynamic 刚体受影响，非 Dynamic 刚体通过参数校验后会被忽略。读取函数在适用时返回
新表/拷贝。日志以 `[script:名称]` 前缀出现在事件日志。

## `draw` API

坐标为世界单位，渲染使用当前相机缩放；`render()` 绘制会裁剪到视口。
颜色可为 `"#rrggbb"` 字符串、`{r, g, b[, a]}` 表，或 `draw.color` 中的主题
视口调色板项。

```lua
draw.line(x1, y1, x2, y2, color, width)
draw.circle(x, y, radius, color, filled)
draw.rect(x, y, width, height, color, filled, rotation)
draw.polygon(points, color, filled)   -- points = { {x, y}, ... }
draw.text(text, x, y, size, color)    -- size 为逻辑像素
draw.color                              -- 视口颜色表
```

## 示例

```lua
-- event_logger.lua：统计碰撞并显示文本
local total = 0
function colliderBegin(event)
  total = total + 1
  log("hit body " .. event.bodyID1 .. " <-> " .. event.bodyID2)
end
function render()
  draw.text("hits: " .. total, -6, 8.5, 14, "#2563eb")
end
```

```lua
-- kinematic_patrol.lua：用正弦运动驱动 Kinematic 刚体
local time = 0
local base = {}
function update(dt)
  time = time + (dt or 0)
  for _, id in ipairs(world.getBodyIDs()) do
    if world.getBodyType(id) == world.BodyType.Kinematic then
      if not base[id] then
        local x, y = world.getBodyPosition(id)
        base[id] = { x = x, y = y }
      end
      local b = base[id]
      world.setBodyPosition(id, b.x + math.sin(time) * 1.5, b.y)
      world.setBodyVelocity(id, math.cos(time) * 1.5, 0)
    end
  end
end
```

```lua
-- sleep_watch.lua：追踪休眠状态并为清醒刚体画标记
local wasAwake = {}
function update(dt)
  for _, id in ipairs(world.getBodyIDs()) do
    if world.getBodyType(id) == world.BodyType.Dynamic then
      local awake = world.isBodyAwake(id)
      if wasAwake[id] ~= nil and wasAwake[id] ~= awake then
        log("body " .. id .. (awake and " woke up" or " fell asleep"))
      end
      wasAwake[id] = awake
    end
  end
end
function render()
  for id, awake in pairs(wasAwake) do
    if awake then
      local x, y = world.getBodyPosition(id)
      draw.circle(x, y, 0.15, "#f97316", true)
    end
  end
end
```

内置示例：`scripts/kinematic_patrol.lua`、`scripts/event_logger.lua`、
`scripts/custom_draw.lua`、`scripts/sleep_watch.lua`、`scripts/ray_sensors.lua`。

## 说明与限制

- 脚本绑定到一个世界会话；自定义预设和存档槽位只记录挂载脚本名称，不保存源码。
  请将脚本文件保留在存档目录的 `scripts/` 中或随项目保存。
- 回调运行在游乐场主线程上；在性能测试预设中请保持每次 `update`/`render` 轻量。
- 若需在游乐场之外使用引擎级回调，请直接使用 `TLP2D.Event`（见
  [../docs/API_ZhCn.md](../docs/API_ZhCn.md)）。
