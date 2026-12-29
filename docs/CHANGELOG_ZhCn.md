# TinyLuaPhysics2D 更新日志

## 1.1.0

- 接触点的法向冲量降为零时，撤销已经施加的摩擦冲量，修复球滚入网格墙角后沿墙异常加速上冲的问题。
- 固定碰撞树周长和多边形面积的运算顺序。构建时检查压缩前后的语法树，防止浮点重排改变模拟轨迹。
- 每个离散子步对一个碰撞体组合只处理一次，提前跳过不相交的包围盒。每个世界最多复用 128 条空闲接触记录。
- 新增 `World.iterateBodyPoses` 和 `World.iterateColliderBounds` 及对应对象方法，可按创建顺序读取姿态和边界。
- 修改支撑、形状或掩码时，只更新受影响的接触与休眠岛。按产生顺序派发睡眠和唤醒事件，保留最后一个子步的事件中新加的力。
- 增加可选的 `World.tick(w, dt, beforeStep)` 回调、`World.setCollisionFilter(w, filter)` 及对应对象方法。CCD 遵守关节禁碰，在一方开启时检测双方扫过的轨迹。
- 射线查询同步刚修改的几何体，回退路径去重，两种返回格式共享排序，并处理零距离。验证多边形凸性，在修改几何体前拒绝超限哈希放置。
- 导出时拒绝无主引用。反序列化返回恢复的区段位掩码，OO 迭代器重建受影响的包装。重置注册表后重新计算质量。
- 避免长期保留未碰撞候选对，给大量高速物体的扫掠范围建立索引，增加查询专项基准。按职责拆分世界模块，保持单文件交付。
- 两份引擎先暂存再替换。增加依赖锁、本地验证入口、隔离的 LÖVE 测试和发布清单。另见[游乐场改动](../love-playground/CHANGELOG_ZhCn.md)。
- 在 18 种构建与运行时组合中执行 376 项用例，6,764 次通过，0 次失败，4 次因 Luau 缺少 `collectgarbage` 而跳过。

## 1.0.3

### 新增

- **Playground JIT 编译器开关。** LOVE Playground 的调试 → 性能区域新增 **JIT 编译** 开关，立即调用 LuaJIT `jit.off()` / `jit.on()` 并刷新已编译的跟踪记录，无需重启即可对比解释器与 JIT 性能或诊断 JIT 相关问题。开关状态以 `jitEnabled` 保存到 `profile.json` 并在启动时恢复；非 LuaJIT 运行环境会显示提示。引擎库及其公共 API 与 1.0.2 相同。

### 测试

- 引擎测试与 1.0.2 相同：**6192 通过 / 0 失败**，覆盖 18 种运行配置 × 38 个测试文件。LOVE 11.5 smoke **45** 与 selftest **2771** 项检查在标准版和压缩版上通过（新增 JIT 开关/配置档案检查）；打包的 .love 与融合独立可执行文件已重新验证。

## 1.0.2

### 变更

- **增量活跃刚体与接触/关节缓存。** World 现在维护清醒动态刚体、运动中的运动学刚体、待处理力刚体、每个碰撞体的接触邻接表，以及活跃/求解接触和关节记录列表。休眠刚体及其接触、关节不再参与积分、CCD、宽相、岛屿、求解器迭代、事件 stay 和力清除。速度为零的运动学刚体被跳过，运动学列表随速度设置器更新。唤醒/休眠、创建/销毁、岛屿休眠、恢复和反序列化都会保持列表一致，且序列化输出不变。
- **显式事件生命周期。** 碰撞体 begin/end 由接触激活/停用时入队；事件 stay 只遍历活跃接触对（或当 World.setSleepingStayEvents(worldID, true) 时遍历全部缓存对）。刚体 awake/sleep 事件也由同一队列派发，因此休眠接触对默认不会产生 stay 回调，唤醒后恢复且不会重复 begin。
- **CCD 宽相候选查询。** CCD 扫掠不再为每个移动体遍历世界中的所有碰撞体：它用扫掠 AABB 查询空间哈希和 DynAABBTree，对候选去重，并仍然会唤醒路径上的休眠或静态碰撞体。
- **求解器与力的提前退出。** 速度/位置迭代使用活跃/求解列表，在只剩休眠接触时直接跳过；待处理力只为真正有力/力矩的刚体清除。

### 修复

- **混合清醒/休眠工作负载下退化的 DynAABBTree。** 按降序插入叶子时树高可能每次更新增加一级，直到周期性重建每步执行多次。插入现在会沿父链做局部 AVL 式旋转（dynBalancePath）。混合场景树高保持稳定，不再在 200 次更新中从 11 增长到 31，新回归测试检查平衡、放置和查询。
- **大量刚体休眠而少量碰撞时的性能。** 在 Lupa LuaJIT 2.1、60 Hz 下，基准测试（10,000 个休眠体加 10,000 个静态碰撞体区域）目前每步约 0.005 毫秒；v1.0.1 全休眠基线（10,000 个休眠体、不含静态区域）约 3.36 毫秒。10,000 个休眠体加 20 / 100 / 300 个清醒箱子在该次运行中每步约 0.14 / 0.85 / 1.87 毫秒（基线 4.97 / 8.82 / 10.82 毫秒），且休眠体保持休眠。Playground 的 Perf Test 预设使用同一增量路径。

### 测试

- 引擎测试 **6192 通过 / 0 失败**，覆盖 **18 种运行时配置**（标准版与压缩版 x Lua 5.1-5.5、LuaJIT 2.0/2.1、Luau WASM、严格 WOS 沙箱）与 **38 个测试文件**；新增 tests/test_active_cache.lua 覆盖列表不变量、运动学运动、休眠 stay 事件、显式 end 事件、待处理力、马达关节、CCD 候选、岛屿静默、反序列化重建、唤醒传播和树平衡更新。
- LOVE 11.5 Physics Playground 在标准版与压缩版上通过 smoke **45** 项与 selftest **2745** 项；重新验证打包后的 .love 与融合独立可执行文件。基准测试结果已在 benchmarks/RESULTS.md 与 docs/BENCHMARKS*.md 中重新生成。

## 1.0.1

### 新增

- **可复用接触快照。** `World.getContactsInto(worldID, out)`（以及 OO `WorldObject:getContactsInto(out)`）将 `getContacts` 的调试快照写入调用方拥有的表中，原地复用已有条目表与点表并移除末尾过期条目。渲染调试视图和工具每帧调用时不再创建大量快照表。

### 修复

- **Performance 预设刚体唤醒并相互碰撞时 Playground 帧耗时与 GC 压力过高。** `Render.worldToScreen` 每次调用都会重新执行 `Layout.compute`（每次新建六张表，而可见碰撞体与刚体每帧要调用数千次），造成每帧数 MB 的分配。渲染器现在复用每帧布局的视口表（带尺寸校验的回退）、复用多边形临时数组并使用矩形绘制快速路径，接触点改从可复用快照绘制。在 LOVE 基准场景（10,240 个碰撞体、240 个唤醒的动态刚体）中，每帧绘制分配从约 5.5 MB 降至约 0.13 MB，视口分配从约 3.8 MB 降至约 0.08 MB。
- **引擎接触与 CCD 热路径。** 普通（非 Grid）接触使用特征 ID 热启动快速路径并跳过 Grid 单元格元组维护；CCD 临时映射与运动体列表在步之间复用，仅在脏状态下清理。Playground 在静默日志时不格式化事件字符串，没有挂载脚本时跳过脚本分发计时，并缓存动态刚体 ID 用于唤醒计数。

### 测试

- 引擎测试 **5976 通过 / 0 失败**，覆盖 **18 种运行时配置**（标准版与压缩版 × Lua 5.1–5.5、LuaJIT 2.0/2.1、Luau WASM、严格 WOS 沙箱）与 **37 个测试文件**（新增 `tests/test_v101.lua` 覆盖快照复用、参数校验、裁剪与 Grid 切换回 Rectangle 后的接触字段清理）。
- LOVE 11.5 Physics Playground 在标准版与压缩版上通过 smoke **45** 项与 selftest **2745** 项；重新验证打包后的 `.love` 与融合独立可执行文件。

## 1.0.0

### 新增

- **完整审查与发布工程化。** 引擎源码迁入 `src/`（十个部分），测试迁入 `tests/`，工具迁入 `tools/`，基准数据迁入 `benchmarks/`；新增 `requirements-dev.txt`、`package.json`（仅开发用的 luamin/luau-web）、`.github/workflows/ci.yml`，以及 [docs/AUDIT.md](AUDIT.md) / [docs/AUDIT_ZhCn.md](AUDIT_ZhCn.md)，记录 1.0.0 审查发现、已修复项与后续事项。
- **详细射线命中。** `World.castRayHits`（以及 OO `WorldObject:castRayHits` 与脚本 `world.castRayHits`）为每条命中追加 `{ kind, id, fraction, distance, x, y, nx, ny }` 表，按由近到远排序（距离相同按 ID、再按 kind），不清空调用方的结果表。

### 变更

- **射线检测健壮性与零分配。** 宽相射线查询同时查询 `DynAABBTree` 与 `SpatialHashMap` 并对碰撞体结果去重，安全跳过不可用的哈希跨度（含无限距离），并复用每世界工作区且不再反复收缩/增长命中数组。预热后，在支持 `collectgarbage` 的 LuaJIT 与 Lua 运行时中，`testRay`、`castRayClosest`、`castRay` 不会创建每调用临时表（已在全部 18 种运行时/构建配置中验证）。
- **`World.deserialize`** 额外返回生效的标志位段（向后兼容；忽略额外返回值的调用方不受影响）。OO `WorldObject:deserialize` 仅使对应恢复段的包装器失效，并清理已结束刚体的包装器。
- **Static 严格禁止 CCD。** 对 Static 刚体调用 `World.setBodyCCD` 会抛出 `static bodies cannot use CCD`；`getBodyCCD` 对 Static 返回 false。

### 修复

- **关节求解热启动**在限制/马达被禁用或重新启用后不再施加过期的限制或距离冲量（检查 limitMode/distanceMode 并重置对应冲量）。
- **Grid-Grid 接触特征 ID** 现包含单元格元组，不同单元格对中的相同局部特征编号不会在热启动时混淆。`Shape.deserialize` 先校验全部多边形与 Grid 记录再提交，无效快照不会部分修改注册表。CCD 临时数据在每步结束后及世界销毁/恢复时清理。
- **OO 关节访问器**行为统一：Distance 的限制查询报告为启用，`setLimitEnabled` 指引改用 `setLimits`；Weld 明确报告没有限制或马达；`isMotorEnabled` 对非马达关节抛出清晰错误。
- **Physics Playground 审查修复：** 脚本沙箱使用安全的 pcall/xpcall 包装并保存/恢复指令钩子状态，不再向脚本或用户数据源码暴露 `getmetatable`/`setmetatable`；存档目录写入原子化（备份回滚），Win32 目录创建/列举不再依赖 shell 命令，POSIX 命令使用引号转义，Windows explorer 回退拒绝危险字符；性能监测的时间采样改为区间平均值并保留余量；配置文件跟随当前存档根目录，重载时协调多世界会话；搜索/筛选后对象列表回到顶部；输入栏与脚本编辑器按 UTF-8 字符编辑；脚本编辑器具备未保存保护，并先编译新版本再替换运行中的脚本；槽位写入、复制会话与克隆刚体均为原子/可回滚，损坏的附属文件在变更前被拒绝；自定义预设忽略旧调试叠加状态并校验设置；暂停/切换工具/选择/失焦/删除时停止持续施力；触发器重叠集合与可见碰撞体裁剪每帧缓存；剩余的动态日志已补齐英文与简体中文本地化。

### 测试

- 引擎测试 **5922 通过 / 0 失败**，覆盖 **18 种运行时配置**（标准版与压缩版 × Lua 5.1–5.5、LuaJIT 2.0/2.1、Luau WASM、严格 WOS 沙箱）与 **36 个测试文件**。
- LOVE 11.5 Physics Playground 在标准版与压缩版上通过 smoke **45** 项与 selftest **2745** 项（同时验证打包后的 `.love` 与融合独立可执行文件）。
- 静态检查：代码规范检查、字节码全局变量审计（GSET 为零、GGET 全在白名单）、StyLua 格式检查、README 示例运行（中英文）与 rockspec lint。

### 升级说明

- `profile.json` 现位于当前存档目录（`<存档根目录>/profile.json`），切换存档目录也会切换配置档案。
- 脚本沙箱有意移除 `getmetatable`/`setmetatable`；请使用普通表与提供的 `world`/`draw` API。
- 序列化格式仍为 v3，`WorldFlags` 不变；引擎快照、配置档案与自定义预设无需迁移。

## 0.14.1

### 移除

- **彻底移除实验性原生加速器。** 项目回归纯 Lua：删除 `native/` 源码、`dist/TinyLuaPhysics2DNative.dll`、`dist/TinyLuaPhysics2DNative.lua`、`TLP2D.Native` API 表面以及 Playground 的 `--engine=native`/`--native` 选项。Playground 的构建按钮只在 standard 与 minified 两个纯 Lua 构建之间切换。
- **安全迁移旧配置。** 引用 `engine: "native"` 的 `profile.json` 与自定义预设会作为 `standard` 加载；未知引擎值仍会被拒绝。

### 测试

- 引擎测试 **5778 通过 / 0 失败**，覆盖 18 种运行时/构建配置与 35 个测试文件（原生内核测试文件随加速器一并删除）。
- LOVE smoke 45，standard 与 minified 两个纯 Lua 构建的 selftest 均为 **2696** 项，包含构建切换与旧配置/自定义预设迁移检查；独立发布包不再包含原生 DLL 与包装器。

## 0.14.0

### 新增

- **基于宽相的射线检测。** `World.testRay`、`World.castRayClosest`、`World.castRay` 与 `World.castRayToPoint` 支持 Circle、Rectangle/Polygon、Point、Line 与 Grid 实心单元格，可选检测触发器、层掩码，`castRay` 按由近到远追加去重 ID，并使用每世界可重用工作区；OO `WorldObject` 与脚本 `world` 接口同步提供。
- **Playground Raycast 预设。** 新预设包含圆柱、倾斜方块、Grid 平台、运动学探针、动态目标与触发器；内置 `ray_sensors` 脚本每次 update 投射 9 条射线，记录命中摘要并绘制射线与命中点。
- **关节创建器与 Clone Body。** 对象标签页可基于两个刚体（或世界锚点）创建 Distance/Revolute/Weld/Prismatic 关节，支持锚点、限制、马达与碰撞选项；选中刚体的检查器 Actions 新增 **Clone Body**，深拷贝刚体及其碰撞体/触发器/形状/材质/层/掩码/名称/用户数据/速度与 CCD，不复制关节。

### 变更

- **工具栏与预设。** Playground 工具栏顺序改为选择（默认）、移动、旋转、缩放、拖拽、力矩；预设不再改变调试叠加状态（自定义预设不再保存调试设置）。

### 修复

- **Grid 角点 CCD。** Grid 与凸多边形分离时使用精确的单元格到凸多边形距离；碰撞时刻移除 Dynamic 刚体沿法线向内的速度分量。45 度旋转方块撞到 Grid 单元格角点会自然滚落，不再卡死且速度无限增长。
- 射线检测分配测试在无 `collectgarbage` 的运行时（Luau）上跳过。

### 测试

- 引擎测试 **5832 通过 / 0 失败**，覆盖 18 种运行时/构建配置与 36 个测试文件（新增 `test_ccd_grid.lua` 与 `test_raycast.lua`）。
- LOVE smoke 45，selftest 标准/压缩版 **2687**（原生加速版 **2689**）。

## 0.13.0

- 引擎版本 0.13.0，API 与序列化格式不变；新增 C++17 原生加速库 `dist/TinyLuaPhysics2DNative.dll` 与 LuaJIT FFI 包装 `dist/TinyLuaPhysics2DNative.lua`（空间哈希网格、圆-圆/圆-AABB/凸多边形 SAT/AABB 对内核），Playground 支持 `--engine=native`，其余运行时自动回退。
- Playground：工具栏与工具强度按工具显示、最后一步力/力矩缓存、稳定的监测分桶与可编辑采样输入、大标题与分割线、发布包携带全部 Markdown 与统一压缩包名。
- 测试：引擎测试 5598 项（18 配置、34 文件）；LOVE smoke 45 / selftest 2548（native 2550）。

[English](CHANGELOG.md) | **简体中文** · [README](../README_ZhCn.md)

TinyLuaPhysics2D 的重要版本记录。本库是单个纯 Lua 文件，无外部依赖；运行时版本号也可通过 `TLP2D.version` 读取。

维护说明：TinyLuaPhysics 最初由 JagYayu 创建并维护（v0.3）。自 v0.4.0 起，TinyLuaPhysics2D 由 JagYayu 主导并维护，AI 协助完成实现、测试、文档与基准测试工作。

## 0.12.2

### 新增

- **配置档案**：活动存档目录中的 `profile.json` 保存调试叠加、当前工具、右侧/左侧标签页、会话与运行状态、时间倍率、工具强度、主题、字体、语言及性能监测设置（采样间隔、统计模式、暂停状态）。所有字段都会校验，每 60 秒与退出时自动保存，并可在 Save 标签页手动保存、加载、清除或启用/禁用。
- **重置默认值按钮**：调试叠加、检查器工具强度与世界求解器设置均可一键恢复默认。
- **游乐场文档拆分**：历史更新要点移至 `love-playground/CHANGELOG_ZhCn.md`；完整脚本编辑器、沙盒、`world.*`、`draw.*` 与回调参考位于 `love-playground/SCRIPTING_ZhCn.md`。

### 变更

- **HUD 与左侧面板**：HUD 第三行仅保留相机/缩放；左侧面板拆分为世界、预设、对象三个标签页并独立记忆滚动位置。Push 工具改名为拖拽，Performance 预设显示为性能测试。
- **性能监测**：页内遮罩浮层包含 8 张图（脚本回调、引擎物理、帧总耗时、FPS、Lua 内存 MB、每帧内存增量、引擎分配 MB/帧与 GC 回收 MB/s），支持最小/平均/最大/全部曲线、可配置采样间隔（0 为逐帧，大于 0 按时间采样并丢弃未采样帧）、MB 单位与 `~` 范围分隔符。
- **字体与检查器**：标题/副标题/小标题使用 Noto Sans SC Bold 粗体；更清晰的分割线与粗体标题区分当前对象、联动所属刚体与 BODY INFO。
- **本地化**：脚本编辑器全部控件（重新加载、卸载、挂载、新建脚本、打开脚本文件夹、脚本）均有中英文；编辑器提示推荐 VS Code 等外部编辑器。

### 修复

- Debug 中 stay 事件开关的说明已明确：该设置随世界快照序列化，仅影响事件回调，不影响物理。
- 性能预设的显示名称不再与自定义预设命名冲突（"Performance" 与 "性能测试" 均保留）。

### 测试

- LOVE 的 smoke 45 与 selftest **2475** 在标准版与压缩版（以及打包版/融合 exe）上全部通过。引擎测试保持 **5544 项**，覆盖 18 种运行时/构建配置与 33 个文件。

## 0.12.1

### 新增

- **全形状引擎 CCD。** Point、Line 与 Grid 碰撞体和触发器现参与保守推进 TOI 扫掠，包括 Point/Line 对 Circle/Polygon、Grid 对 Grid 以及动态 Grid 对多边形。Point/Line 零面积组合仍不碰撞且不会产生 TOI。
- **Playground 检查器联动。** 选中碰撞体、触发器或关节后，下方追加可编辑的所属刚体区域（名称、用户数据、变换、动力学、唤醒/休眠、标志）和只读 BODY INFO 摘要（组合材质详情、质量、角质量、线性/角阻力、碰撞体/触发器/关节 ID、力、力矩、休眠时长）。分割线区分工具强度、当前对象与所属刚体。
- **对象名称与用户数据。** 刚体、碰撞体、触发器、关节都支持 Name 和 Userdata 源码；源码必须以 `return` 开头并返回表，在安全沙箱中校验（无 os/io/love/TLP2D），并以深拷贝形式通过 `world.get<Kind>Name` / `world.get<Kind>UserData` 暴露给脚本。用户数据随存档槽保存（`.userdata`）。
- **自定义预设。** 左侧面板可将当前场景保存为命名预设；`presetstore.lua` 将经校验的快照写入活动存档目录的 `presets/<id>.json`。启动时重新加载，可按名称覆盖或删除，并在替换当前世界前于全新的引擎模块中完整校验。内置预设不可覆盖或删除。
- **性能监测扩展。** 监测器现为带遮罩的页内浮层，包含六张图（脚本回调、引擎物理、帧总耗时、Lua 内存 MB、每帧分配增量 MB、GC 回收 MB/s）及汇总栏（FPS、引擎平均/占比、峰值内存、GC 回收量、GC 次数、运行时间）。

### 变更

- **Performance 预设休眠。** Performance 预设默认启用休眠，并保留静默事件日志。
- **检查器导航与滚动。** 单击保持检查器滚动位置；双击对象或列表行通过居中相机定位。左侧、右侧、层矩阵与脚本编辑器滚动条均可拖动。
- **引擎垃圾减少。** SpatialHashMap 单元查询改用无分配的嵌套整数映射（热路径无字符串键），脏碰撞体队列复用两张表；在 10,000 静态 + 240 动态工作负载上，LuaJIT 稳态每步垃圾从约 8.2 KB 降至约 2.5 KB（多数步接近零）。

### 测试

- 新增 `test_v121.lua`（8 项）覆盖 Point/Line/Grid 对多边形、圆、网格墙的 CCD 以及零面积组合与空格控制。
- LOVE smoke 45 项与 selftest **2314** 项在 standard、minified、打包与融合构建上通过。引擎套件：**5544 项测试**，覆盖 18 种运行时/构建配置与 33 个文件。

## 0.12.0

### 新增

- **Grid 形状。** `Shape.Type.Grid = 6` 新增以宽×高为中心、划分为等大行×列单元格的网格形状，每格为实心/空心布尔标志（行优先，首行为顶部）。可用 `Shape.predefineGrid(name, rows, cols, cells)` 预定义可复用网格，并用 `getPredefinedGridDimensions` / `getPredefinedGridCells` 查询；通过 `World.setColliderShapeGrid` / `setColliderShapePredefinedGrid`（以及触发器对应接口）使用，用 `getColliderGrid` / `getTriggerGrid` 读取。质量与转动惯量按实心单元面积绕碰撞体原点累加；实心单元可与其他任意形状碰撞/触发；零面积形状对仍永不碰撞。Shape 序列化包含 `grids`，Grid 支持 OO 包装、脚本门面与快照 v3。Grid 跳过 CCD 扫掠。
- **休眠事件与静默 stay。** `Event.bodyAwake(worldID, bodyID)` 与 `Event.bodySleep(worldID, bodyID)` 在 Dynamic 状态转换时触发（入队并在子步末分发，先于碰撞体/触发器事件）。默认一对对象中没有任何清醒 Dynamic 刚体时跳过 `collider` / `trigger` 的 stay 回调；begin/end 与配对跟踪不变。`World.get/setSleepingStayEvents` 可按世界恢复旧的始终发送 stay 行为。
- **只读刚体查询 API。** `getBodySleepTime`、`getBodyLinearDrag`、`getBodyAngularDrag`、`getBodyColliderIDs`、`getBodyTriggerIDs`、`getBodyJointIDs`，以及 OO 与脚本门面对应接口。
- **受限岛屿唤醒传播。** 移动/旋转/缩放休眠 Dynamic 刚体、对其施力或冲量、移动 Static/Kinematic 刚体或编辑几何时，只唤醒受影响的接触/关节连通岛屿（包括旧/新 AABB 重叠）；远处休眠体保持休眠。已清醒 Dynamic 刚体的编辑无需完整岛屿扫描。

### 修复

- **Line 与多边形角点抖动。** `collisionLineWithPolygon` 现在执行严格支撑线分离判定、相对于所选多边形面计算每个接触点的深度、过滤仅位于边界上的点，并在深度并列时优先沿用上一法线（滞后）。45° 线段撞击方块角点时不再横向弹飞或抖动。
- Playground 默认不再为休眠对扫描 stay 事件；sleep_watch 示例脚本演示如何手动管理休眠/唤醒回调。

### 游乐场

- HUD：移除冗余的速度倍率，Awake 只统计 Dynamic 刚体，并显示鼠标世界坐标（视口外显示 `Mouse --`）。
- 新增 **Performance Monitor** 性能监测浮层（顶栏/左侧 Monitor 按钮）：四条折线图及当前/平均/最大值，分别显示脚本回调、引擎物理、帧总耗时与 Lua 内存 KB（`collectgarbage("count")`，不强制 GC），支持暂停与清空。
- 检查器：新增可编辑的 Tool Strength 字段（Push X/Y、Torque、拖动/旋转弹簧与阻尼），供按住施力与 Push/Torque 拖动共同使用；碰撞体、触发器与关节检查器下方新增只读 BODY INFO 摘要（所属刚体、类型、组合材质摘要、质量、角质量、线性/角阻力、碰撞体/触发器/关节 ID、力、力矩、休眠时长、清醒状态）。
- Kinematic 的 Move/Rotate 拖动改为写入速度/角速度（松开时清零），因此 Kinematic 刚体能推动 Dynamic 刚体；Static 仍为瞬移，并在检查器中给出说明。
- Grid 形状的渲染/编辑/拾取/缩放、带实心/空心单元的 **Grid** 预设以及检查器中的 Grid 字段。
- Debug 标签页：新增休眠时仍发送 stay 事件的开关与说明，以及 Monitor 快捷按钮；左侧面板提供 Script editor 与 Monitor 按钮。

### 测试

- 新增 `test_v120.lua`（8 项测试）覆盖 Grid 校验/预定义/变换/质量、实心/空心/凹形行为、触发事件、序列化、OO 包装以及 45° 线段角点修复；新增 `test_sleep_v120.lua`（7 项测试）覆盖 bodyAwake/bodySleep、stay 跳过/选择恢复、新 getter 与受限唤醒传播（位姿/速度/力/关节/Static/Kinematic）。更新线段裁剪与唤醒相关断言。
- 引擎套件：**5400 项测试**，覆盖 18 种运行时/构建配置与 32 个测试文件。LOVE smoke 45 项与 selftest **2195** 项在 standard、minified 与打包构建上通过。

## 0.11.4

### 变更

- **大世界性能。** 移除了每个物理步遍历全部刚体与碰撞体的全量扫描。Dynamic/Kinematic 刚体、有形状的 Static 碰撞体、边界命中刚体、脏碰撞体与活跃宽相碰撞体现在维护在增量索引列表中；只对清醒动态刚体与移动运动学刚体执行积分/查询/岛屿计算，静态碰撞体从缓存列表广播，触发器仅同步脏碰撞体，材质校验通过 Material 注册表 revision 失效而不是每子步扫描碰撞体，待处理力只从 Dynamic 刚体清空。公开 API 与行为保持不变。
- 在 10,000 静态体 / 240 动态体的合成性能预设上（LuaJIT 2.1，8 次速度 / 4 次位置迭代，固定 1/60），旧版 v0.11.3 平均 **45.9 ms/步**（全部清醒）与 **21.2 ms/步**（全部动态刚体手动休眠）；v0.11.4 平均 **12.1 ms/步**（清醒）与 **0.13 ms/步**（休眠），无动态刚体的世界为 **0.02 ms/步**。构建时间从约 2.4 秒降至约 0.2 秒。

### 测试

- 新增 test_world_optimization.lua（5 项测试）：大型静态场中休眠动态刚体保持静止并维持接触；脏碰撞体/触发器同步；Dynamic/Kinematic 刚体从活动列表移除后再加入；材质 revision 缓存失效；反序列化重建全部追踪列表。
- 引擎套件：18 种运行时/构建配置、30 个测试文件共 5130 项测试。LOVE smoke 45 项与 selftest 2057 项在 standard、minified 与打包构建上通过。

## 0.11.3

### 新增

- **Point 与 Line 形状。** `Shape.Type` 新增 `Point = 4`（点质量，载荷 `0`）与 `Line = 5`（两个碰撞体局部端点定义的零厚度线段）。新增 World API：`setColliderShapePoint`、`setColliderShapeLine`、`getColliderPoint`、`getColliderLineEndpoints`，以及触发器对应的 `setTriggerShapePoint`、`setTriggerShapeLine`、`getTriggerPoint`、`getTriggerLineEndpoints`。ColliderObject/TriggerObject 包装器与游乐场脚本门面也提供同名辅助方法。
- **严格的点/线碰撞规则。** Point 与 Line 可与圆、凸多边形/矩形发生严格重叠碰撞并生成裁剪流形；Point–Point、Point–Line、Line–Line 永不碰撞或触发。Point 质量等于密度（惯量 = 质量 × 偏移²）；Line 质量等于密度 × 长度（惯量含 L²/12 与中心偏移²）。序列化在快照 v3 中支持两种形状；Point/Line 碰撞体跳过 CCD 扫掠，但常规窄相仍生效。
- **游乐场 Point/Line 编辑。** 形状区提供 Point 与 Line 按钮；Line 端点提供四个可编辑局部字段；检查器、视口拾取、渲染、缩放工具与触发器形状均支持 Point/Line。
- **性能预设与大场景 UI。** 新增 Performance 预设：10,000 个静态刚体（100×100 网格）+ 240 个动态刚体（圆与方块），确定性布局、60 Hz 固定步长、8 次速度迭代、事件日志静默模式。渲染器裁剪视口外的碰撞体、触发器、调试 AABB、材质标签与刚体标记；左侧对象列表仅渲染可见行；自动列表/统计刷新被节流；HUD 显示渲染统计。
- **几何编辑唤醒传播。** 修改碰撞体形状（例如休眠堆叠中的 Rect → Hexagon）、局部位置/旋转或重新绑定刚体时，会唤醒旧/新 AABB 内以及接触/关节岛屿中的休眠 Dynamic 刚体，防止上层方块悬空休眠；远处无关休眠体保持休眠，触发器编辑不会唤醒。
- **文件夹打开修复。** `platform.lua` 在调用 `ShellExecuteW` 前用 `ffi.load` 加载 `shell32`（并提供可靠的 explorer 回退），可在不打开任何窗口的前提下检查所需符号。打开存档/脚本文件夹会递归创建缺失目录、调用可用的打开方式并记录本地化错误。

### 修复

- 休眠堆叠中 Rect → Hexagon 碰撞体编辑现在会唤醒受影响的方块。
- 打开存档/脚本文件夹不再因 `cannot resolve symbol 'ShellExecuteW'` 失败。
- 大型世界中左侧对象列表只渲染可见行；视口绘制按可见世界边界裁剪。

### 测试

- 引擎套件：18 种运行时/构建配置、29 个测试文件共 5040 项测试，包含 `test_point_line.lua` 与 `test_wake_v113.lua`。
- LOVE smoke 45 项、selftest 2057 项在 standard/minified 构建、打包 `.love` 及独立融合 exe 上通过。
- 静态检查：代码规则、全局变量审计（零全局写入、白名单读取）、StyLua、README 示例与 rockspec lint 通过。

## 0.11.2

### 新增

- **Physics Playground 关节编辑器**：关节现在显示在左侧对象列表中（支持筛选标签、搜索、自定义名称），可直接在视口拾取，并打开专用检查器编辑连接锚点、Distance 限长、Revolute/Prismatic 限制与马达、`collideConnected` 以及删除。关节名称与设置在存档槽位及复制世界时保持持久化。
- **独立可执行文件内嵌应用图标**：打包的 `TinyLuaPhysics2D-Playground.exe` 现包含项目图标（16–256 px 共 7 种尺寸的 Windows PE 图标资源）。

### 变更

- 生成的独立文件夹 `dist/TinyLuaPhysics2D-Playground-win64/` 现已被 git 忽略；版本化发布压缩包仍随 git 跟踪。README 建议下载并解压 ZIP，或用 `python .tools/dev/tools/package_playground.py` 重新生成该文件夹。
- 发布包内的快速开始说明默认存档目录为 `%APPDATA%\TinyLuaPhysicsPlayground`（内置字体/语言包/主题/示例脚本是可读的默认资源；你的文件保存在当前存档目录中）。

### 修复

- **打开存档/脚本文件夹按钮**：两个按钮现在会递归创建缺失目录（Windows 使用支持 Unicode 的 `CreateDirectoryW`），并通过 `ShellExecuteW` 打开资源管理器，不再依赖可能弹出失败提示的控制台 `explorer` 命令；打开脚本目录后也不再留下 `.keep` 文件。

### 测试

- LOVE smoke 45 项与 selftest 1946 项在 standard/minified 及打包的 `.love` 上通过；融合独立可执行文件通过带内嵌图标的 smoke/selftest 验证。引擎套件：18 种运行时/构建配置、27 个测试文件共 4788 项测试。

## 0.11.1

### 新增

- **Physics Playground 工具与物理交互**：新增 Move、Rotate、Push、Torque、Scale 工具（`M` / `E` / `P` / `H` / `X`）。Push 与 Torque 拖动时施加弹簧/阻尼力与力矩；Scale 调整被拖动刚体的全部碰撞体并重新计算质量/惯量。检查器新增 Force X/Y、Torque 字段与可按住持续施力的方向/旋转按钮；模拟运行时方向键和 `[` / `]` 也可对选中动态刚体施力/力矩。
- **层管理器与碰撞矩阵**：World → Layers & collision matrix 可添加自定义命名层、切换对称碰撞、将掩码应用到匹配对象并重置矩阵；配置保存在 `layers.json` 与 `.layerMatrix` 伴随文件。
- **对象列表筛选与触发器拾取**：左侧面板提供 All/Bodies/Colliders/Triggers 筛选；碰撞体与触发器可直接在视口选中，不再依赖调试叠加。
- **沙盒脚本系统与编辑器**：脚本位于 `<存档目录>/scripts/`，内置 `kinematic_patrol`、`event_logger`、`custom_draw` 示例。编辑器支持新建/编辑/保存/挂载/重新加载/卸载/删除，以及行号、选择、撤销/重做、剪贴板、自动缩进、Tab、导航与 Ctrl+S。回调包括每次世界 tick 前的 `update(dt)`、tick 后在视口内的 `render()`，以及 `colliderBegin`、`collider`、`colliderEnd`、`triggerBegin`、`trigger`、`triggerEnd`。脚本获得只读 `world` 门面（含运动学设置接口）、`draw`、`log`/`print`；TLP2D、os、io、debug、require、load、love 均不可见，标准库为私有副本，并受指令预算限制。存档槽位通过 `.scripts` 伴随文件记录挂载脚本。
- **Windows 独立发布包**：`dist/TinyLuaPhysics2D-Playground-win64/TinyLuaPhysics2D-Playground.exe` 内置 LOVE 11.5 与两份引擎构建；`dist/TinyLuaPhysics2D-Playground-win64-v0.11.1.zip` 为发布压缩包。README 现已推荐优先使用独立包。由 `python .tools/dev/tools/package_playground.py` 构建。

### 变更

- 游乐场默认字体改为 Noto Sans SC SemiBold；预设重力改为 −9.81（引擎默认仍为 0,0）。
- 顶栏响应式分段支持五种工具；右侧面板标签按完整文字宽度排版。

### 修复

- **新机器上 Save 页面无法保存**：此前 `%APPDATA%\LOVE` 不存在时创建目录/探测失败。现改用 Win32 Unicode `CreateDirectoryW`（其他平台 `mkdir -p`）递归创建目录，探测文件使用唯一名称并总会清理，错误信息改为友好提示。
- **脚本沙盒在 LuaJIT 下指令预算挂起**：脚本块与回调现在关闭 JIT 编译（`jit.off(chunk, true)`），计数钩子可终止死循环。
- 修复脚本编辑器层矩阵表头重叠、UTF-8 文本适配以及脚本/编辑器页脚本地化提示。

### 测试

- 引擎套件：18 种运行时/构建配置、27 个测试文件共 4788 项测试；LOVE smoke 45 项与 selftest 1839 项（standard/minified 均通过）；独立融合 exe 已通过 smoke/selftest 验证。

## 0.11.0

### 新增

- **刚体力、力矩与冲量。** 新增 `World.applyForce`、`applyTorque`、`applyForceAtPoint`、`applyImpulse`、`applyAngularImpulse`、`applyImpulseAtPoint`、`clearBodyForces`、`clearForces`、`getBodyForce`、`getBodyTorque`，以及对应的 `BodyObject` 方法（`applyForce`、`applyTorque`、`applyForceAtPoint`、`applyImpulse`、`applyAngularImpulse`、`applyImpulseAtPoint`、`clearForces`、`getForce`、`getTorque`）和 `WorldObject:clearForces`。力和力矩采用 Box2D 风格累加器，在每个物理子步重力之后施加，并在下一次实际推进至少一步的顶层 `World.tick`/`World.step` 后清零；冲量立即生效。非零力/冲量会唤醒 Dynamic 刚体，待处理力/力矩会阻止休眠；它们属于瞬态状态，不参与序列化。
- **关节与约束。** 新增 `TLP2D.Joint.Type`：`Distance`（刚性杆或最小/最大绳索）、`Revolute`（带角度限制与马达的铰链）、`Weld`（锁定相对位置与角度）、`Prismatic`（带位移限制与马达的滑动关节）。支持连接两个刚体或固定世界锚点（刚体 ID 为 `nil`/`0`），创建时用世界坐标锚点并转为局部坐标；`collideConnected` 默认 false，抑制相连碰撞体之间的接触（触发器不受影响）；支持唤醒/岛屿传播、启用的马达阻止休眠、销毁刚体或 `clearBodies` 时级联删除。公共 API 包括 `World.createJoint`、`destroyJoint`、`hasJoint`、`getJointType`、`iterateJointIDs`、`getJointBodies`、`getJointAnchor1/2`、`get/setJointCollideConnected`，距离/铰链/滑动关节的限制与马达访问器，以及 `JointObject`、`WorldObject:createJoint/hasJoint/getJointCount/iterateJoints`。关节 ID 保持单调递增。
- **序列化版本 3。** 世界快照新增 `latestJointID` 与经过校验的 `joints` 区段。`Serializer.WorldFlags` 增加 `Joints = 16` 与 `All = 31`（现为默认值）。仍可读取不含关节的版本 2 快照；恢复时若不含 `Joints` 标志，会保留现有存活关节并针对恢复后的刚体校验。力/力矩不序列化。
- **Physics Playground 集成。** 新增 Joints 预设（距离摆、铰链马达轮、滑动关节滑块、焊接刚体对）、关节渲染与调试开关、HUD/调试/存档标志中的关节计数、Inspector 中对选中 Dynamic 刚体的施力按钮（右推、上推、旋转），存档与复制会话支持关节，并更新英文和简体中文本地化。LOVE 自测现覆盖 1695 项检查。

### 变更

- 引擎测试扩展到 4788 项、27 个测试文件（18 种运行时/构建组合），新增力、关节、OO v0.11 与序列化覆盖。版本升至 0.11.0，rockspec 重命名为 `tinyluaphysics2d-0.11.0-1.rockspec`。
## 0.10.4

### 修复

- **高弹性材质撞到低弹性材质时不再失去弹性。** 此前的组合恢复系数取两个材质中的较小值，导致 Bouncy（0.95）撞到 Stone（0.1）时按 0.1 处理。现在改为取**较大值**，Bounce 预设中的高弹性球撞到 Stone 地面和墙壁会明显反弹（已由引擎物理测试、OO 反弹回归和游乐场 Bounce 自测验证）。
- **LOVE 默认存档目录不可写时 Save 页面无法保存。** 存档现在通过可配置的存档根目录（`Savedir`）与传统 Lua 文件 I/O 完成，包含绝对路径校验、可写性探测和原子写入回退，因此默认目录之外的任意可写位置都能保存。Save 页面可重定向、浏览选择、应用和重置存档目录，显示可写状态与存储警告，并支持删除单个槽位或全部槽位（需二次点击确认；只删除 `playground_slot_<n>.<ext>` 文件）。当前根目录保存在 `playground_settings.json`，启动优先级为 `--save-dir=<path>` > 已保存配置 > LOVE 默认目录；无效或损坏的配置会安全回退。
- **字号/界面缩放后的溢出与面板状态。** 顶栏改为自适应布局（完整、紧凑、仅标题和仅图标四种模式），界面度量变化时重置面板滚动位置，最小 1100x680 窗口在更大字号下仍可正常使用。

### 新增

- **更大的默认字号。** 逻辑字号提高为 small 13、normal 16、subtitle 18、title 20、heading 22、mono 13，并同步增大控件和重新计算布局度量。
- **字体发现与主题字体排版。** 内置字体移动到 `love-playground/fonts/` 并在启动时扫描其中的 `.ttf`/`.otf`（仍内置 Noto Sans SC）。主题新增可选 `typography {font, fontScale, uiScale}`，经过校验（fontScale 0.75–2.0，uiScale 0.75–1.5），在 **主题** 标签页提供字体列表与输入框实时预览、复制/重置支持，并可随主题导出到 `theme/<id>.json`。
- **全局界面缩放。** 主题标签页新增独立于 DPI 和主题缩放的全局界面缩放（0.75–1.5），作用于整个界面，保存在 `playground_settings.json` 中并可重置。
- **游乐场验证。** 每种构建的 selftest 从 1371 项增加到 **1627 项**，覆盖 JSON/主题往返、主题字体校验与导出、字体扫描/回退、字体/字号/界面缩放实时应用、紧凑工具栏命中目标、可配置存档目录（重定向、命令行覆盖、损坏配置回退、不可写处理）、带文件类型保护的槽位删除与全部删除、自定义根目录主题覆盖，以及 Bounce 反弹。smoke 仍为 45 项。

### 变更

- LuaRocks rockspec 更名为 `tinyluaphysics2d-0.10.4-1.rockspec`（源码标签 `v0.10.4`）；除恢复系数改为取最大值外，引擎 API 未变。
- 编码风格指南、游乐场 README（中英文）与 `love-playground/DESIGN.md` 补充字体、字号与缩放、存档目录管理以及新的 selftest 数量。

## 0.10.3

### 修复

- **混合表掩码不再导致碰撞过滤崩溃。** 仅注册整数层（游乐场默认）时，启用 `{[0]=mask}` 形式的表掩码会让 `layerMaskOverlap` 走整数快速路径，并抛出 `bad argument #2 to 'band' (number expected, got table)`。现在只要任一掩码不是数字就自动走混合路径。引擎回归测试 `test_layer_hybrid_table.lua`（混合模式前的表掩码、触发器掩码与往返）使引擎测试总数达到 **4356 项 / 24 个文件 / 18 种运行时配置**。
- **游乐场快捷键与计时反馈。** `S`、`R` 与 `Delete` 现在可靠响应：暂停帧保留上一次物理耗时/步数而不再每帧清零（`S`/单步会立即可见地增加步数），聚焦输入框时 `Delete` 删除字符、否则删除选中对象，加载预设、切换选择和失去焦点时会提交或清除活动输入框。物理计时改用 `love.timer.getTime()`，毫秒保留三位小数。
- **游乐场图标/文字重叠与 UTF-8 截断。** 矢量图标线宽缩放与箭头几何已修正，按钮文字在图标之后正确对齐；`UI:fitText` / `UI:wrapText` 改为 UTF-8 安全实现（中文不再触发解码崩溃，并正确换行）。
- **存档名称 JSON。** 编码 `.names` 附属文件前把数字对象 ID 键转换为字符串，多存档槽位保存恢复正常。

### 新增

- **品牌刷新。** 重新生成图标（`docs/Icon.png`、`love-playground/assets/icon.png`）与 README 横幅（`docs/Banner.png`，已嵌入中英文 README 顶部）；原始图标保留为 `docs/Icon-legacy.png`。窗口标题改为 **TinyLuaPhysics2D - Playground** 并使用新图标。
- **主题系统。** 纯 Lua JSON 编解码器（`json.lua`）、`theme/light.json` 与 `theme/dark.json`（40 个界面颜色 + 29 个视口颜色）、启动时加载内置及存档目录中的主题、原地实时应用主题，以及右侧第五个 **主题** 标签页：浏览主题、编辑全部颜色、重命名/修改 ID、重置并导出 `theme/<id>.json` 到 LOVE 存档目录。默认仍为浅色，深色主题完整可用。
- **本地化。** 启动时加载 `locale/en.json` 与 `locale/zh_cn.json`（284 个键，仅随程序提供，不可自定义），默认英文，顶部栏一键切换语言；面板、HUD、空状态、日志级别均已翻译，并内置 OFL 许可的 Noto Sans SC 字体以正确显示中文。
- **游乐场工作流。** 打开存档文件夹按钮（测试可注入打开函数）、刚体/碰撞体/触发器重命名（48 字符上限）与大小写不敏感搜索过滤、随存档槽位保存的 `.names` 附属文件、多世界会话（新建、复制、切换、关闭、全部运行、全部暂停、并行步进、按世界路由事件与日志、打开或运行超过两个会话时警告、存在多个世界时禁止切换引擎构建）、调试 **材质** 叠加层（在每个碰撞体上绘制材质名），以及用于工具栏、标签页、面板与空状态的矢量图标集。
- **游乐场验证。** 每种构建的 selftest 从 763 项扩展到 **1371 项**（标准版与压缩版），覆盖 JSON、图标、字体、主题与导出、打开存档目录、重命名/搜索、名称存档、会话、本地化与 UTF-8 文本适配；smoke 仍为 45 项。

### 变更

- LuaRocks rockspec 更名为 `tinyluaphysics2d-0.10.3-1.rockspec`（源码标签 `v0.10.3`）；除层掩码修复外引擎公开 API 未变。
- 编码风格指南、游乐场 README（中英文）与 `love-playground/DESIGN.md` 补充主题、JSON 规则、本地化、图标、会话与命名说明。

## 0.10.2

### 修复

- **Physics Playground 输入框激活状态崩溃。** 双击输入框或再次点击已经激活的输入框不再触发 `ui.lua: attempt to index field 'activeField' (a nil value)`。`UI:addHit` 现在保留字段元数据（`isField`），`UI:fieldRow` 在提交前防御性保存旧文本，使 `App:mousepressed` 不会把正要激活的字段提前提交。该回归由 LOVE selftest 与真实鼠标操作验证。
- **Windows 高 DPI 渲染模糊。** 此环境下 LOVE 11.5 会忽略 `highdpi/usedpiscale`，1440x900 窗口在 200% 缩放的显示器上被系统位图放大 2 倍。`conf.lua` / `dpi.lua` 现启用进程 DPI 感知，并按系统缩放同步放大窗口、布局、字体、视口相机换算与命中矩形，使文字和矢量图形在 100%–400% 缩放下保持清晰。
- **右侧标签文字截断与小窗口控件裁切。** 标签改用紧凑内边距使 `Inspector` 完整显示；面板可滚动且命中检测感知裁剪区域；HUD 与底部帮助条在 1100x680 最小窗口下自动适配文本。

### 变更

- **使用 refactoring-ui 设计系统重构 Physics Playground 界面。** 浅色中性画布搭配生成的冷中性色、主色、危险色、成功色、警告色与紫色色阶；语义色与视口 token 均经 WCAG 对比度验证（正文/弱化文字 >= 4.5:1）；统一字号层级（12/14/16/18/20 逻辑像素）；间距、控件尺寸、圆角、边框与阴影 token；仅保留一个主操作按钮（运行/暂停）并区分 secondary / subtle / ghost / danger / segment 变体；焦点环输入框；带滑块位置提示的开关；标签/列表激活指示条；空状态；按类型区分形状的刚体标记；选中光晕与控制点；状态胶囊 HUD；带文字级别前缀的事件日志；清晰的浅色视口。完整规范见 [`love-playground/DESIGN.md`](../love-playground/DESIGN.md)。
- **Playground selftest 扩展至每种构建 763 项检查**（标准版与压缩版均通过）：新增输入框双击/保持焦点回归，以及适配 DPI 的列表/检查器裁剪区域自动滚动点击。编码风格指南补充游乐场 UI/设计系统规则；中英文游乐场 README 补充设计系统、DPI 缩放与输入框提交按键说明。
- LuaRocks rockspec 更名为 `tinyluaphysics2d-0.10.2-1.rockspec`（源码标签 `v0.10.2`）；引擎物理 API 与引擎测试总数不变。

## 0.10.1

### 变更

- **内部模块展平与辅助函数复用。** 嵌套的 `physicsInternal.*` 辅助表（`serializer`、`bodyCore`、`ccd`、`event` 等）展平为单层私有函数，`worldState` 重命名为 `worldInternal` 以明确私有性，并移除重复的薄封装，改用现有的 `shapeCloneVertices` / `cloneShapeData` / `utils` 辅助函数。此次清理不改变公开 API。
- **显式定义 OO 方法。** 移除运行时方法绑定生成器（`bindWorldMethods`、`bindObjectMethods`、`bindMappedMethods`）；`WorldObject`、`BodyObject`、`ColliderObject` 与 `TriggerObject` 的每个方法现在都是带 LuaDoc 注解的显式函数。移除 `WorldObject:createCollider` / `createTrigger`，改用 `WorldObject:newCollider` / `newTrigger`（`BodyObject` 仍保留 `createCollider` / `createTrigger`）。
- **标准版分发文件格式化。** `dist/TinyLuaPhysics2D.lua` 现由 StyLua 格式化（配置见 `stylua.toml`；压缩版基于格式化后的标准版生成）。
- **Physics Playground 移至 `love-playground/`。** 纳入版本控制的 LOVE 11.5 游乐场不再内置引擎副本：`love-playground/engine.lua` 相对项目路径加载 `../dist/TinyLuaPhysics2D.lua` 或 `../dist/TinyLuaPhysics2DMinified.lua`（可选 `engine/<name>.lua` 回退），英文与中文 README 说明启动与游玩方法。
- 编码风格指南补充 0.10.1 规则（内部结构展平、显式 OO 方法、辅助函数复用、StyLua 构建、代码规则检查）；更新 API/参考文档与 README。

### 修复

- 触发器事件层过滤不再在注册混合字符串层之前缓存纯整数掩码交集函数；新增回归测试覆盖整数掩码与混合掩码之间的切换。

## 0.10.0

### 新增

- **连续碰撞检测（CCD）。** 逐刚体 `World.getBodyCCD` / `World.setBodyCCD`（默认 `false`，作用于 Dynamic 与 Kinematic，覆盖其全部已绑定有形状碰撞体）。运动扫掠使用扫掠 AABB 剪枝、带圆/SAT 距离函数的精确保守推进、旋转弧长子扫掠（每次子扫掠 0.5 弧度，每阶段最多 128 次）和层掩码过滤。涉及 Dynamic 的碰撞对停在小 skin 重叠处交由离散求解器处理；Kinematic 对 Static 停在正间隙。关闭 CCD 的路径只多一次标志检查，不分配扫掠状态。
- **CCD 测试与基准。** `test_ccd.lua` 覆盖高速圆/多边形撞薄静态墙、旋转 Kinematic 长杆、Kinematic 运动体、多碰撞体刚体、层掩码、Dynamic–Dynamic 与运动目标碰撞、带弹性的 CCD 接触，以及启用 CCD 的堆叠保持稳定并进入休眠。基准套件新增 CCD 扫掠、事件与层掩码数据，并在八种运行时上生成 [BENCHMARKS_ZhCn.md](BENCHMARKS_ZhCn.md)。

### 变更

- 版本 0.10.0；针对碰撞体/触发器架构、事件回调、层掩码、部分世界快照、注册表合并和 CCD 全面重写 API 参考；更新 README 与更新日志。
- LuaRocks rockspec 更名为 `tinyluaphysics2d-0.10.0-1.rockspec`（源码标签 `v0.10.0`）。

## 0.9.0

### 新增

- **带标志的部分世界快照。** `TLP2D.Serializer.WorldFlags = { World = 1, Bodies = 2, Colliders = 4, Triggers = 8 }`；`World.serialize(worldID, flags?)` 只编码选中区段，`World.deserialize(worldID, buffer, flags?)` 原子恢复选中区段。省略 `flags` 时序列化使用全部区段、反序列化使用快照自身标志；请求快照中不存在的区段会抛错。省略的 World 设置与省略的实体区段保留目标世界内容；保留的碰撞体/触发器会针对恢复后的刚体重新校验。快照版本 2 包含 `flags`、最大 ID、世界设置、CCD、休眠状态与层掩码。
- **注册表序列化与合并。** `Material.serialize`/`Material.deserialize`、`Shape.serialize`/`Shape.deserialize`、`Layer.serialize`/`Layer.deserialize` 生成版本化字面量快照，并在合并时校验冲突/属性。已有条目必须完全一致（或 ID/名称一致）；新条目保留快照 ID/属性；失败保持原子性。仅当当前没有默认材质时才采用快照默认材质。注册表不内嵌世界快照，恢复世界前需先加载/合并。
- **交互式 Physics Playground（开发工具，不随 `dist/` 发布）。** LÖVE 11.5 编辑器，支持标准版/压缩版引擎切换、刚体/碰撞体/触发器检查器、实时模拟、层掩码、事件计数、注册表/存档读档、调试叠加层及脚本化 smoke/selftest。两个构建均通过：smoke 45 项、selftest 723 项检查。
- **序列化与注册表测试套件**（`test_serialize_v07.lua`、`test_registry_v07.lua`）覆盖全部 16 种标志组合、篡改/原子失败、部分计数器/实体、休眠与混合掩码往返、注册表冲突及默认值规则。

### 变更

- 恢复的 Dynamic 刚体保留快照的 awake/sleepTime 状态；Static/Kinematic 恢复为唤醒。恢复的世界清除缓存接触与事件配对状态，并将碰撞体缓存重新指向恢复后的世界。

## 0.8.0

### 新增

- **碰撞与触发事件。** `TLP2D.Event` 提供六个默认空操作的全局回调：`colliderBegin`、`collider`、`colliderEnd`、`triggerBegin`、`trigger`、`triggerEnd`。碰撞体事件按规范顺序 `colliderID1 < colliderID2` 传入 `(worldID, bodyID1, colliderID1, bodyID2, colliderID2)`；触发事件传入 `(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)`。检测是持久的（开始一次、每子步 stay、结束一次）、感知层、包含休眠刚体、忽略触发器-触发器与同刚体对，并在每个物理子步结束后分发。
- **安全回调分发。** 排队事件在调用前针对存活实体与记录的刚体绑定重新校验；回调可销毁实体/世界、清空刚体或反序列化。`World.clearBodies` 与 `World.deserialize` 静默重置事件配对状态；回调抛出的错误传播到 `step`/`tick` 调用方。
- **触发器测试套件与 OO 集成**（`test_event.lua`）：规范顺序、触发几何/层过滤、休眠刚体检测、子步节奏、回调修改安全性、重置/反序列化行为与包装转发。

## 0.7.0

本版本围绕独立刚体、碰撞体和触发器重构实体模型，并移除旧的刚体形状/材质 API。

### 新增

- **碰撞体与触发器成为一等实体。** 刚体只保存位姿/运动/CCD，并拥有碰撞体/触发器列表。碰撞体带有局部偏移/旋转、形状、材质、层掩码和序列化标志；触发器除材质与物理响应外与之对应。各类实体 ID 单调递增且相互独立。刚体工厂只接收 `worldID`；刚体在 `(0, 0)` 以无形状状态创建。新增 API：`createCollider`、`containsCollider`、`destroyCollider`、`setColliderBody`、局部位置/旋转、形状 setter、材质、层/掩码、序列化标志及对应触发器 API。销毁刚体级联销毁其碰撞体/触发器；同刚体碰撞体/触发器不配对。
- **逐碰撞体质量、惯量、阻力与组合材质属性。** Dynamic 质量累加各碰撞体密度 × 面积；惯量按刚体原点针对全部碰撞体计算；没有有形状碰撞体的刚体质量为零。`getBodyAABB` 返回附属有形状碰撞体的联合 AABB。Static/Kinematic 保持无限质量；Dynamic 刚体阻力来自其碰撞体材质组合。
- **命名层与混合掩码。** `TLP2D.Layer` 提供 `register`、`getCount`、`getNames`、`contains`、`getMask`、`reset`、`serialize`、`deserialize`。层 1–32 映射到整数位；层 33+ 使用命名混合表。纯整数掩码使用快速整数重叠测试；使用混合掩码后整个过滤切换到较慢但完整的路径。掩码设置原子校验/克隆；`getColliderLayer`/`getTriggerLayer` 动态将掩码匹配回已注册层。位运算支持 `bit32`（Luau）、`bit`（LuaJIT/Lua 5.2）和纯 Lua 回退。
- **刚体 CCD 标志管线与序列化**（`getBodyCCD`/`setBodyCCD`、快照、OO），为 0.10.0 的求解器扫掠做准备。
- **新增测试套件** 覆盖碰撞体生命周期/质量、触发器行为、层、OO 包装与版本 2 序列化；旧回归套件通过仅开发用的兼容层适配。

### 变更

- `TLP2D.Collider.DefaultMaterial` 取代 `TLP2D.Body.DefaultMaterial`；新有形状碰撞体复制当前默认材质。`Material.reset(true)` 清除内置材质并令材质 ID 为 0；没有已注册材质的有形状 Dynamic 碰撞体在质量查询、步进与序列化时抛错。
- Serializer 仅公开 `type` 与 `WorldFlags`；世界编码/解码通过 `World.serialize`/`deserialize` 间接完成。世界快照版本 2 按材质名保存刚体、碰撞体、触发器、设置、CCD 与休眠状态。
- World 与 OO 包装公开逐实体数量/迭代器和 `World.setBodySerializable`/碰撞体/触发器开关；OO 包装管理其拥有的刚体/碰撞体/触发器并清理失效子包装。

### 移除

- 移除旧 `TLP2D.Body` 形状/材质/默认形状 API 与 `TLP2D.Body.DefaultMaterial`；旧 `World.setBodyShape*`、`getBodyShape*`、`setBodyMaterial`、`getBodyMaterial`、`getBodyData`、`getBodyRadius`、`getBodyVertices`、`getBodyShapeRadiusOrVertices`、`World.getIterations`/`setIterations` 以及旧 `getSolverIterations`/`setSolverIterations` 别名（使用 `getVelocityIterations`/`setVelocityIterations` 与碰撞体 API）。

### 修复

- Serializer 环境判断改为比较字面量环境名（`"LuaJIT"`、`"LuaJIT-WOS"`），正确选择 `LJBuffer`。
- 碰撞体/触发器 OO 包装对已删除实体安全返回，并在创建实体前校验跨世界 body 参数。
## 0.6.1

### 修复

- **持续接触不再反复注入恢复系数能量。** 恢复系数速度偏置现在只在接触新建或分离后重新激活时计算（新建与停用接触的 lastSolvedStep 哨兵值为 `-1`）。此前每个物理步都会用重力积分后的相对速度重新计算偏置，因此只要重力每步增加的法向速度超过 `restitutionThreshold`，持续静止的接触就会每一步都被施加恢复系数。在高重力下（例如 NecroDancer playground 的 `0.981 * 60` 加速度与 1/60 秒固定步长），一摞 Wood 长条永远无法休眠，并可能进入单点接触极限环、左右抽搐，即使把求解器迭代次数调得非常高也无济于事。新撞击在超过阈值时仍会反弹；持续接触在分离并重新形成之前按非弹性处理。
- **回归测试覆盖。** 新增 `test_stability.lua`，覆盖 NecroDancer PhysicsPlayground 场景（世界尺寸 5000、四根 Wood 长条、高重力）在开启/关闭休眠、三种宽相模式、高求解器迭代次数和 WorldObject/tick 流程下的表现，以及单个高重力方块（Wood/Rubber）和新撞击反弹。测试总数为 **3150 项**，覆盖 18 种配置。

## 0.6.0

### 新增

- **混合宽相。** `World` 现在组合使用两套宽相结构：Static 刚体放入 `SpatialHashMap`，Dynamic/Kinematic 刚体放入 `DynAABBTree`。`World.setBroadphase(worldID, mode)` / `World.getBroadphase(worldID)` 可选择 `'hybrid'`（默认）、`'hash'` 或 `'tree'`；切换模式会迁移放置，但不改变位置、接触、feature ID、累计冲量或休眠状态。同时提供 OO 方法 `world:setBroadphase` / `world:getBroadphase`。
- **可配置的空间哈希默认值。** `SpatialHashMap.DefaultGridSize`（50）与 `SpatialHashMap.DefaultMaximumCells`（100000）成为公开可修改的默认值；每个哈希可通过 `SpatialHashMap.new(gridSize, maximumCells)` 或 `map:setMaximumCells(maximumCells)` 覆盖。世界支持 `World.create({gridSize=..., maximumCells=...})`（以及 `WorldObject.new(options)`），拒绝未知选项，并在校验成功后才分配世界 ID；提供 `World.getSpatialHashMapMaximumCells` / `World.setSpatialHashMapMaximumCells`（及 OO 包装）。修改前会校验现有占用，出错时保持原子性。
- **无默认材质模式。** `Material.reset(withoutDefaultMaterials)` 接受可选布尔参数。传 `true` 时不注册任何内置材质，注册表为空，默认材质为 `nil`，`TLP2D.Body.DefaultMaterial` 为 0，之后注册新材质时 ID 从 1 开始。没有材质（或 ID 未知）的 Dynamic 有形状刚体在查询质量、`World.step`/`tick` 与 `serialize` 时会抛出明确错误；通过 `World.setBodyMaterial` 或 `Material.setDefaultMaterial` 可恢复有效状态。Static/Kinematic 与无形状刚体仍可推进。
- **Luau 支持。** 引擎现可自动识别 Luau，并保持在 Lua 5.1 兼容子集内（不使用 `load`、`require`、`collectgarbage` 或 `bit`）。OO 层在 `newproxy` 可用时使用哨兵，否则回退到表 `__gc`；`Serializer.type` 为 `"Default"`。新增 Node.js `luau-web` WASM 测试运行器（`tests/run_luau.mjs`），在标准版与压缩版上运行完整测试，并默认纳入 `run_tests.py`。
- **混合宽相优化。** 当静态体相对活跃体较少时，每个静态 AABB 只查询一次动态树，命中结果按活跃体缓冲（在该活跃体自身的树结果之前报告），不再为每个活跃体查询空间哈希。默认休眠时间阈值调整为 0.25 秒（静止响应更快，不同宽相位模式的静止行为更一致）。
- **新增测试套件。** `test_config.lua`、`test_broadphase.lua` 与 `test_material.lua` 覆盖可配置默认值、世界选项、各宽相模式的物理/接触/休眠/反序列化等价性，以及无材质行为。测试总数为 **3024 项**，覆盖 18 种配置（Lua 5.1–5.5、LuaJIT 2.0/2.1、Luau 与严格 WOS 沙箱上的标准版和压缩版）。

### 变更

- 世界步进与求解默认使用混合宽相；休眠刚体仍保留在配置的结构中，便于运动刚体找到并唤醒它们。`World.deserialize` 会保留目标世界的宽相模式、网格大小与最大单元数。
- 空间哈希默认值不再写死在模块内部，只保存在 `TLP2D.SpatialHashMap`（`DefaultGridSize`、`DefaultMaximumCells`）上，并在创建哈希/世界时读取。
- 当前默认材质字段仍为 `TLP2D.Body.DefaultMaterial`；求解器迭代调参统一为 `TLP2D.World.DefaultSolverIterations` 与 `getSolverIterations` / `setSolverIterations`。
- 测试现同样覆盖 Luau（通过 `luau-web` WASM）与压缩版；在运行时不提供或不执行终结器的环境中，依赖 `collectgarbage` 的终结器测试会被跳过。

### 移除

- 移除遗留的 `World.applyGravity`（及 `world:applyGravity`）——请使用 `World.setGravity` / `world:setGravity` 提供每步重力加速度。
- 移除 `World.getIterations` / `World.setIterations` 及 OO 别名；请使用 `World.getSolverIterations` / `World.setSolverIterations`。移除 `World.DefaultIterations`。
- 移除 `World.DefaultGridSize`；空间哈希默认值改由 `SpatialHashMap` 管理。移除 `World.getBodyShapeData`（请使用 `World.getBodyData`）。
- 移除除 `DefaultMaterial` 之外的旧版 `TLP2D.Body.Default*` 常量。
- 移除 `Collision.intersectPolygonWithCircle`、`Collision.contactPolygonWithCircle` 与 `Collision.contactPolygonWithPolygon` 上仅用于兼容的参数。
- 移除遗留的 `docs/README_ZH_CN.md` 重定向与过时的开发文档片段；文档现在只描述当前 API。

### 基准与验证

- 标准版与压缩版均通过运行时测试矩阵、严格 WOS 沙箱测试、字节码全局变量审计（零全局写入、仅读取白名单全局变量）与 LuaLS Hint 级别检查。
- 更新后的基准工具新增宽相模式测量（`hybrid` / `hash` / `tree`），并支持 LuaJIT、Lua 5.1–5.5 与 Luau；详见 [BENCHMARKS_ZhCn.md](BENCHMARKS_ZhCn.md)。

## 0.5.2

### 新增

- **压缩构建版本。** 每次构建现在还会生成 `dist/TinyLuaPhysics2DMinified.lua`，使用 VS Code 的 Lua Minify 插件内置 `luamin` 引擎从标准库生成。压缩文件大小约为标准版的 38%，行为完全一致。
- **压缩版验证。** 测试运行器现在会在全部 8 种运行时配置（Lua 5.1–5.5、LuaJIT 2.0/2.1 和严格 WOS 沙箱）上同时测试标准版与压缩版；字节码全局变量审计也覆盖两个构建。
- 版本更新到 **0.5.2**。

## 0.5.1

### 修复

- **严格沙箱环境中的碰撞回归（包括《节奏地牢：同步》Crypt of the NecroDancer: Synchrony 的 Mod）。** 速度求解器的摩擦分支在给 `impulseX` 与 `impulseY` 赋值时漏写了 `local`，无意中创建了全局变量。标准 Lua 会静默允许这种写法，但游戏的 Mod 沙箱会拒绝向未声明的全局变量写入。错误在第一个非零摩擦冲量处触发，并中断碰撞求解，导致物体仍在移动却不再相互碰撞。现在两个临时变量都是局部的，并新增了滑动摩擦回归测试，断言切向冲量非零且速度下降。
- **沙箱安全的运行环境检测与对象终结器。** 移除了对特权全局变量（`newproxy`、`getmetatable`、`rawget`、`jit`）的顶层引用，改为带保护的探测，使引擎在默认 Mod 权限下可以正常加载并自动识别 LuaJIT-WOS。在 LuaJIT-WOS 上，对象终结器现在会忽略代理哨兵参数，此前这会导致终结器报错；Lua 5.1/LuaJIT 获取哨兵也不再依赖未加保护的全局变量。
- **序列化后端检测** 现在使用字面量环境名称，`Serializer.type` 在所有运行时上都能正确选择。

### 新增

- 在七种标准 Lua/LuaJIT 运行时之外新增严格的 WOS 风格沙箱测试通道（`wos-luajit21`），包含全局白名单、访问即报错的全局环境、Proxy 终结器检查和 `LJBuffer` 桩。
- 开发工具链新增字节码审计：编译后的引擎零全局写入，只读取白名单内的全局变量。
- 新增 `dist/TinyLuaPhysics2D.lua`：UTF-8 BOM + CRLF 构建版本，可直接用于节奏地牢 Mod（仓库根目录的 `TinyLuaPhysics.lua` 保持无 BOM/LF）。

### 文档

- 为所有公开模块、函数、字段和枚举补充完整的 LuaDoc 注释与 LuaLS 类型标注；两个构建文件均无 Hint 级别的 LuaLS 诊断。
- 新增中英文分文件的双语 API 参考、基准测试结果与本更新日志。

### 仓库

- 整合原有仓库历史与资源：保留 WTFPL `LICENSE` 文件与 `docs/Icon.png` 图标。
- 旧版根目录 `TinyLuaPhysics2D.lua`（v0.3）由单文件库 `TinyLuaPhysics.lua` 与可直接用于 WOS 的 `dist/TinyLuaPhysics2D.lua` 取代；`docs/README_ZH_CN.md` 现在重定向到 `README_ZhCn.md`。

## 0.5.0

本次是物理部分的大幅重做版本。它改变了 `World.setIterations` 的含义以及默认步进行为。

### 新增

- **固定时间步。** `World.tick(world, deltaTime)` 现在把时间送入固定步长累加器（默认 1/60 秒，每次调用最多执行 8 步，超出部分的整步会被丢弃），并返回实际执行的步数。`World.step(world, deltaTime)` 按配置的子步数直接推进。可通过 `setFixedStep` / `getFixedStep` 与 `setSubSteps` / `getSubSteps` 配置。
- **持久接触流形与热启动。** 接触信息按刚体对缓存在数值表中并跨帧复用；每次求解开始时应用上一帧累积的法向和切向冲量。`getContactCount` / `getContacts` 可获取只读调试快照。
- **真正的求解器迭代。** `setIterations` / `getIterations`（别名 `setSolverIterations` / `getSolverIterations`）现在控制顺序冲量速度迭代次数；默认为 8，堆叠场景建议 8–12。
- **稳定的多边形裁剪与特征 ID。** 多边形与多边形的接触使用参考面/入射面裁剪与相邻面滞回，并带有跨帧保持的接触特征 ID，改善接触点在帧间的一致性。
- **休眠与岛屿。** 通过活动动态接触相连的刚体组成岛屿。低于可配置线速度/角速度阈值并持续足够长时间的岛屿会进入休眠，休眠后跳过积分、宽相查询和求解。运动中的刚体及运动学刚体会唤醒休眠岛屿。API：`isBodyAwake`、`wakeBody`、`sleepBody`、`setSleepingEnabled`、`getSleepingEnabled`、`setSleepSettings`、`getSleepSettings`。
- **重力 API。** `setGravity` / `getGravity` 存储加速度，并在每个物理步对醒着的动态刚体施加一次。旧接口 `applyGravity` 仍按调用追加一次速度增量（配合与帧率无关的 `g * dt` 使用）。
- **位置修正与恢复系数调节。** `setPositionIterations` / `getPositionIterations`、`setPositionCorrection` / `getPositionCorrection`、`setPenetrationSlop` / `getPenetrationSlop` 与 `setRestitutionThreshold` / `getRestitutionThreshold`。位置修正现在包含角向响应与穿透容差；恢复系数只在超过阈值速度时生效。
- **刚体访问接口。** 新增 `getBodyVelocity`、`setBodyVelocity`、`changeBodyVelocity`、`getBodyAABB`、`getBodyMass`、`getBodyAngularMass`，以及 `getBodyShapeData` 别名。
- **面向对象 API 覆盖。** `WorldObject` 与 `BodyObject` 包装器覆盖所有新增的步进、求解器、重力、休眠、调节、接触与序列化接口，并为全部刚体修改接口补齐包装器。

### 变更

- `World.tick` 默认使用固定步长累加，只有累积满一个固定步长才会推进；`World.step` 是用于测试和自定义循环的确定性单次推进接口。
- `World.setIterations` 设置的是求解器迭代次数而非步进细分数；默认值为 `DefaultIterations = 8`、`DefaultSubSteps = 1`、`DefaultFixedTimeStep = 1/60`、`DefaultMaxSubSteps = 8`、`DefaultPositionIterations = 4`、`DefaultPositionCorrection = 0.8`、`DefaultPenetrationSlop = 0.005`、`DefaultRestitutionThreshold = 0.5`、`DefaultSleepLinearThreshold = 0.05`、`DefaultSleepAngularThreshold = 0.05`、`DefaultSleepTimeThreshold = 0.5`。
- 位置修正使用配置的穿透容差与修正比例，静止时保留极小的穿透量，而不再每步把刚体完全推开。
- 边界平面是无摩擦的平移约束，接触期间在每个速度迭代中投影；需要地面摩擦时应使用静态刚体。
- 反序列化恢复的世界中，刚体初始为醒着状态且接触已清空；`deserialize` 会保留世界设置与网格大小。
- 序列化后端根据运行环境选择（LuaJIT 2.1 上存在 `string.buffer` 时使用 `LJBuffer`，否则使用安全的 `Default` 文本后端）。

### 修复

- 修复求解器单次迭代、每步完全投影穿透以及接触点不持久所造成的堆叠抖动、漂移和需要极高迭代次数才稳定的问题。
- 摩擦力的施加与角度无关（材质组合规则本来就与顺序无关）；求解器对每个接触分别处理恢复系数阈值以及静摩擦/动摩擦钳制。
- 修复可能导致 LuaJIT 选错后端的序列化检测常量。
- 修复边界上静止的堆叠可能被热启动接触冲量重新推入地面的问题；现在接触求解与边界速度投影交替进行。

## 0.4.0

### 新增

- 新增 `DynAABBTree`（动态 AABB 树）与 `SpatialHashMap`（均匀网格宽相）模块，API 带校验和确定性的元素 ID；`World` 默认使用空间哈希宽相（网格大小 50，可通过 `setGridSize` 配置）。
- 新增安全的纯 Lua `Serializer` 后端（不使用 `load`/`loadstring`），使用确定性字面量格式，按材质名称存储并校验整个快照；LuaJIT/WOS 在可用时可使用缓冲后端。
- 原子且完整校验的 `World.deserialize`：任何错误都不会改动原世界。
- 刚体与材质 ID 单调递增，读取接口与 `iterate*` 函数返回防御性拷贝，所有输入都有带说明的错误校验。
- 完整碰撞 API：严格接触语义、SAT 多边形相交、多边形/多边形裁剪接触生成、圆/多边形及圆/圆接触辅助函数、AABB 检测。
- 新增 `World.getBodyVelocity` / `setBodyVelocity`、`getBodyAABB`、`getBodyMass`、`getBodyAngularMass`、`getBodyShapeData` 及其面向对象包装器。
- `Material.register` 支持带校验的自定义材质、内置材质注册表、`getDefaultMaterial` / `setDefaultMaterial`，以及摩擦组合模式（`Average`、`Minimum`、`Maximum`、`Multiply`）。
- `Shape.predefinePolygon` 支持可复用的凸多边形，带顶点校验和逆时针规范化。

### 变更

- 围绕一致的逆质量求解器重构实现：静态与运动学刚体具有无限质量，不会被重力、碰撞或边界移动；只有动态刚体受重力、阻尼、碰撞与边界约束影响。
- 运动学刚体按其指定线速度/角速度积分且不施加阻尼；动态刚体在积分前施加指数阻尼（`exp(-drag * dt)`）。
- 统一支持 Lua 5.1–5.5、LuaJIT 2.x 与 LuaJIT-WOS 的环境检测；`TLP2D.Object` 是否可用不再受传给 `require` 的模块名影响。
- 多边形转动惯量以刚体原点为参考并使用绝对面积计算；质量使用多边形面积的绝对值。
- `Material.iterate` 返回防御性拷贝；材质名称唯一；`Shape.predefinePolygon` 要求唯一字符串名称。
- 面向对象包装器在所有运行时上都能安全终结（Lua 5.1/LuaJIT 与 WOS 使用代理哨兵，Lua 5.2+ 使用表 `__gc`）；世界强引用其刚体包装器。

### 修复

- 向量归一化、线段最近点退化情况、`Utils.copyArray`（深度处理、循环引用）以及数字数组序列化。
- 碰撞检测边界情况：包含的顶点、刚好接触的形状、退化多边形、法线方向和 polygon 朝向。
- 形状或材质变化后的质量/惯量重算与脏标记；设置接口现在总是使缓存失效。
- 空间哈希键冲突与宽相重复查询；空网格单元会被清理；更新或移除元素更安全。
- 超出边界尺寸的刚体的边界碰撞处理、修正轴上的速度清零，以及旋转/速度设置接口的边界情况。
- 序列化与世界恢复的边界情况（材质名称映射、形状校验、ID 校验、损坏的载荷）。
- 移除公开模块中导出的私有辅助函数。

## 0.3.0

- JagYayu 编写的原始纯 Lua 2D 物理引擎（`TinyLuaPhysics.lua`）。以上版本的基线；原始文件作为历史参考保持不变。
