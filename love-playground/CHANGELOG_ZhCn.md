# TinyLuaPhysics2D 物理游乐场更新日志

v0.12.2 之前的历史更新要点从 [README_ZhCn.md](README_ZhCn.md) 移入本文件。

## v0.14.1 更新要点

- **仅保留纯 Lua**：移除实验性原生加速库、DLL/包装器与 `--engine=native`；构建按钮现在只在 standard 与 minified 之间循环切换。
- **旧配置迁移**：引用已移除 `native` 引擎的配置档案与自定义预设会作为 `standard` 加载。
- **验证**：LOVE smoke 45 / selftest 2696（standard 与 minified）；引擎测试 5778 项（18 配置、35 文件）。

## v0.14.0 更新要点

- **默认选择优先的工具栏**：顺序为 选择（默认）/ 移动 / 旋转 / 缩放 / 拖拽 / 力矩；选择工具只选中对象且不会开始拖动。预设与自定义预设不再改变调试叠加状态。
- **Raycast 预设**：新预设包含圆柱、倾斜方块、Grid 平台、运动学探针、动态目标与触发器，自动挂载内置 `ray_sensors` 脚本，每次 update 投射 9 条射线、记录命中并绘制射线/命中点。引擎新增 `World.testRay`、`castRayClosest`、`castRay` 与 `castRayToPoint`。
- **关节创建器与 Clone Body**：对象标签页新增可折叠关节创建器（Distance/Revolute/Weld/Prismatic，支持锚点/限制/马达/碰撞字段）；选中刚体 Actions 新增 **Clone Body**，深拷贝碰撞体、触发器、形状、材质、层、掩码、名称、用户数据、速度与 CCD，不复制关节。
- **引擎修复**：Grid 角点 CCD 不再冻结或速度失控；射线检测复用每世界工作区。
- **验证**：LOVE smoke 45 / selftest 2687（原生加速版 2689），引擎测试 5832 项（18 配置、36 文件）。

## v0.13.0 更新要点

- **工具栏与工具强度**：工具栏顺序改为 移动 / 旋转 / 选择 / 缩放 / 拖拽 / 力矩；选择工具只选中不拖动；检查器仅在选择拖拽或力矩时显示对应的弹力/阻尼或旋转弹力/阻尼。
- **检查器信息与分割线**：力/力矩显示最后一步缓存值；标题使用真正的粗体与分割线。
- **性能监测**：稳定的固定宽度分桶、独立最小/平均/最大曲线、采样间隔输入框可编辑、`~` 范围；原生引擎构建（`--engine=native`）使用 LuaJIT FFI 加载 C++ 加速库。
- **发布包**：包含仓库内全部 Markdown 文档（保持原始内容与相对路径），移除生成版 README-Playground 文件，压缩包统一为 `dist/TinyLuaPhysics2D-Playground-win64.zip`；验证 45 smoke / 2548 selftest（native 2550）。


## v0.12.2 更新要点

- **HUD 与左侧标签页**：HUD 第三行仅保留相机与缩放（移除冗余的 Tool/World 段）；左侧面板拆分为世界、预设、对象三个标签页，各自保留滚动位置。Push 工具改名为拖拽，Performance 预设显示为性能测试。
- **性能监测升级**：页内遮罩浮层新增至 8 张图（脚本回调、引擎物理、帧总耗时、FPS、Lua 内存 MB、每帧内存增量、引擎分配 MB/帧与 GC 回收 MB/s），支持最小/平均/最大/全部统计模式与采样间隔设置（0 表示逐帧，大于 0 时按时间采样并丢弃未采样帧），统一使用 MB 与 `~` 范围分隔符。
- **配置档案**：存档目录中的 `profile.json` 保存调试叠加、当前工具、右侧/左侧标签页、会话与运行状态、时间倍率、工具强度、主题、字体、语言及性能监测设置；每 60 秒与退出时自动保存，Save 标签页可手动保存、加载、清除或启用/禁用。
- **重置默认值与检查器细节**：调试叠加、检查器工具强度、世界求解器设置均新增重置默认值按钮；使用真正的 Noto Sans SC Bold 粗体标题，并以清晰分割线区分选中对象、所属刚体与 BODY INFO。
- **本地化与文档**：脚本编辑器全部控件（重新加载、卸载、挂载、新建脚本、打开脚本文件夹、脚本等）已提供中英文；提示建议使用 VS Code 等外部编辑器。游乐场历史更新日志已移至 CHANGELOG_ZhCn.md，完整脚本编辑器/API 参考见 SCRIPTING_ZhCn.md。

## v0.12.1 更新要点

- **检查器联动**：选中碰撞体、触发器或关节后，下方新增可编辑的**所属刚体**区域（名称、用户数据、变换、动力学、唤醒/休眠、标志），其后是只读 **BODY INFO** 摘要；分割线区分工具强度、当前对象与所属刚体。
- **单击定位分离**：单击保持检查器滚动位置；双击视口对象或列表行定位并居中相机。左侧、右侧、层矩阵与脚本编辑器滚动条可拖动。
- **对象用户数据**：刚体、碰撞体、触发器、关节都支持 Name 与 Userdata 源码（以 `return` 开头并返回表）；源码在安全沙箱中运行，脚本通过 `world.get<Kind>UserData` 读取深拷贝。
- **自定义预设**：预设区域新增名称/描述输入框以及保存、删除预设按钮；自定义预设保存在活动存档目录的 `presets/<id>.json`，可重新加载，并在替换当前场景前完成全部校验。
- **性能监测浮层**：带遮罩的页内浮动面板，六张图分别显示脚本回调、引擎物理、帧总耗时、Lua 内存（MB）、每帧内存增量（MB/帧）与 GC 回收（MB/s），并显示 FPS、峰值内存、GC 次数与运行时间汇总；保留暂停、清空与 Esc 关闭。
- **Performance 预设与引擎**：Performance 预设默认启用休眠；CCD 支持 Point、Line 与 Grid 形状；SpatialHashMap 与脏碰撞体队列在稳态下不再产生额外垃圾。

## v0.12.0 更新要点

- **Grid 形状**：碰撞体与触发器可使用预定义或内联的实心/空心网格，支持渲染、拾取、缩放以及检查器中的 Grid 字段；新增 **Grid** 预设展示孔洞与堆叠刚体。质量/惯量按实心单元累加，Grid 跳过 CCD 扫掠。
- **休眠事件与 stay 跳过**：新增 `Event.bodyAwake` / `Event.bodySleep` 回调；默认当一对对象无清醒 Dynamic 成员时跳过 `collider`/`trigger` 的 stay 事件，并可通过 `setSleepingStayEvents(true)` 按世界恢复；新增 `scripts/sleep_watch.lua` 示例演示手动管理休眠对象。
- **性能监测浮层**：独立全屏浮层，四张实时折线图（脚本回调、引擎物理、帧总耗时、Lua 内存 KB）及当前/平均/最大值，支持暂停和清空。
- **可编辑工具**：检查器顶部可编辑 Push X/Y、Torque 与拖动/旋转弹簧和阻尼强度；Kinematic 的 Move/Rotate 拖动写入速度/角速度并推动 Dynamic 刚体，Static 保持瞬移。
- **检查器刚体摘要**：选中碰撞体、触发器或关节时，下方只读显示所属刚体信息（组合材质摘要、质量、角质量、线性/角阻力、碰撞体/触发器/关节 ID、力、力矩、休眠时长、清醒状态）。
- **HUD**：显示鼠标世界坐标、Awake 仅统计 Dynamic 刚体，移除冗余速度倍率。
- **Line 角点修复**：45° 线段撞击方块角点时使用严格支撑线分离、逐接触点深度与法线滞后，消除横向弹飞和抖动。

## v0.11.4 更新要点

- **大世界性能**：增量维护 Dynamic/Kinematic/Static 碰撞体索引列表、脏碰撞体同步、材质校验缓存与活跃宽相列表。在 Performance 预设的合成 LuaJIT 基准中，全部清醒从 45.9 ms/步降到 12.1 ms/步，全部动态刚体休眠从 21.2 ms/步降到 0.13 ms/步；行为保持不变。

## v0.11.3 更新要点

- **Point 与 Line 形状**：碰撞体与触发器都可切换到 Point（点质量）或 Line（零厚度线段），Line 可编辑四个局部端点坐标；视口拾取、渲染、缩放工具和检查器均支持。
- **物理几何编辑唤醒**：在休眠堆叠中修改碰撞体形状（如 Rect → Hexagon）、局部位置/旋转或重新绑定刚体，会唤醒旧/新 AABB 与接触/关节岛屿内的休眠刚体，上层方块不会悬空。
- **Performance 性能预设**：10,000 个静态刚体 + 240 个动态刚体；新增视口裁剪、左侧列表虚拟化、刷新节流与事件日志静默；HUD 显示渲染统计。
- **文件夹按钮修复**：`platform.lua` 通过 `ffi.load` 加载 `shell32` 后调用 `ShellExecuteW`，并保留 explorer 回退；打开存档/脚本文件夹会递归创建目录。

## v0.11.2 更新要点

- **关节成为一等对象**：左侧面板列出关节（筛选标签、搜索、自定义名称），可在视口直接
  拾取，检查器可编辑连接锚点、Distance 限长、Revolute/Prismatic 限制与马达、
  `collideConnected` 以及删除。关节名称与设置在存档槽位和复制世界时持久化。
- **文件夹按钮在全新机器上可用**：打开存档文件夹 / 打开脚本文件夹会递归创建缺失目录，
  并通过 `ShellExecuteW` 启动资源管理器；不再出现失败的命令行提示，也不会残留 `.keep` 文件。
- **带品牌的独立可执行文件**：打包的 `TinyLuaPhysics2D-Playground.exe` 内嵌项目图标。
  生成的独立文件夹已被 git 忽略；请下载发布压缩包或使用打包脚本重新生成。

## v0.11.1 更新要点

- **更粗字体与物理工具**：默认字体改为 Noto Sans SC SemiBold 并加大字号。顶栏提供
  Move、Rotate、Push、Torque、Scale 五种工具（快捷键 `M`、`E`、`P`、`H`、`X`）。
  Push 与 Torque 通过弹簧/阻尼力与力矩进行物理交互；Scale 缩放被拖动刚体的所有碰撞体，
  保留局部偏移并重新计算质量/转动惯量。Rotate 仍为直接旋转；需要物理力矩时请用 Torque。
- **按住持续施力**：在检查器选择动态刚体并设置 Force X、Force Y、Torque 后，按住
  右/左/上/下施力按钮或两个旋转按钮即可持续施加；模拟运行时方向键与 `[` / `]` 也
  会对选中的动态刚体施力/力矩（通过 `World.applyForce`/`applyTorque` 累加）。
- **预设默认重力为 −9.81**（引擎默认仍为 `(0,0)`；CCD 预设保持零重力）。
- **层与碰撞矩阵**：World → **Layers & collision matrix** 打开层管理窗口，可添加自定义
  命名层（最多 64 层）、切换任意两层间的对称碰撞、将矩阵遮罩应用到所有仍使用默认遮罩
  的对象，或重置矩阵。层配置保存在 `layers.json` 与存档槽位 `.layerMatrix` 中；
  对象可在检查器中选择层，掩码自动更新（前 32 层用整数掩码，之后自动使用混合掩码）。
- **对象列表与筛选**：左侧列表显示刚体、碰撞体、触发器，并提供 All/Bodies/Colliders/Triggers
  筛选标签；可直接在视口或列表中选中碰撞体与触发器，触发器拾取不再依赖调试叠加显示。
- **沙盒脚本与编辑器**：左侧 **Script editor** 可新建、编辑、保存、挂载、重新加载、
  卸载与删除 `<存档目录>/scripts/` 中的脚本（内置示例：`kinematic_patrol`、`event_logger`、
  `custom_draw`）。挂载脚本支持回调：`update(dt)`（每次世界 tick 前）、`render()`（tick 后，
  裁剪到视口，使用 `draw` API）、`colliderBegin(event)`、`collider()`、`colliderEnd(event)`、
  `triggerBegin(event)`、`trigger()`、`triggerEnd(event)`。脚本可访问只读 `world` 门面
  （含运动学刚体的位置/速度设置）、`draw` 以及 `log`/`print`；`TLP2D`、`os`、`io`、`debug`、
  `require`、`load`、`love` 不可见，标准库为私有副本，脚本在 LuaJIT 解释器中受指令预算限制。
  脚本只能调用 world/draw 接口，不能也不会修改引擎模块变量或共享全局；脚本报错后会被停用，
  重新加载后恢复。编辑器支持行号、选择、撤销/重做、复制/剪切/粘贴、自动缩进、Tab、
  Home/End、PageUp/PageDown 与 Ctrl+S；较大改动建议用 VS Code 等外部编辑器（打开脚本目录）
  并点击 Reload。挂载列表按世界保存，并写入存档 `.scripts` 伴随文件。
- **存档目录修复**：此前 `%APPDATA%\LOVE` 不存在时创建目录/探测失败。现在使用 Win32
  Unicode `CreateDirectoryW` 递归创建目录（其他平台用 `mkdir -p`），探测文件名唯一且总会清理。
  Save 页显示“可写入：是/否”，支持文件夹输入/浏览重定向、重置为 LOVE 默认目录、打开目录，
  以及二次确认删除单个或全部存档；`--save-dir=<路径>` 可单次启动覆盖。
- **独立发布包**：运行 `python .tools/dev/tools/package_playground.py` 生成
  `dist/TinyLuaPhysics2D-Playground-win64/`（融合 LOVE 11.5 的 `TinyLuaPhysics2D-Playground.exe`、
  DLL、README 与许可证）以及 `dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip`。
  `.love` 归档内置 `engine/standard.lua` 与 `engine/minified.lua` 回退副本；源码目录不额外放置引擎副本。
