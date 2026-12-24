# TinyLuaPhysics2D 物理游乐场（Physics Playground）

一个自包含的 [LOVE 11.5](https://love2d.org/) 桌面小程序，用来直观体验和调试
TinyLuaPhysics2D：查看与编辑实体、拖动刚体、调节求解器与固定步长、切换睡眠/CCD/宽相模式、
观察接触与触发器事件，并把快照保存/加载到本地槽位。
同时提供更大的默认字号、亮/暗 JSON 主题、应用内主题编辑器与导出、每个主题的
字体/字号缩放/界面缩放与独立全局界面缩放、从 `fonts/` 自动发现字体、内置英文/
简体中文本地化、矢量图标、多世界会话、对象重命名与搜索、可配置存档目录与槽位
删除、调试材质标签、Joints 与 Grid 预设及叠加显示、五种编辑工具、按住持续施力、
可编辑的工具栏力度/弹簧/阻尼强度、层与碰撞矩阵编辑器、沙盒脚本运行时与编辑器、
独立的性能监测浮层、选中碰撞体/触发器/关节时的只读所属刚体摘要、显示鼠标世界
坐标和仅统计 Dynamic 的 Awake HUD，以及感知休眠的 stay 事件与 sleep_watch 示例脚本。

> **推荐使用方式：** 下载 [`../dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip`](../dist/TinyLuaPhysics2D-Playground-win64-v0.12.1.zip)，
> 解压后运行 `TinyLuaPhysics2D-Playground.exe` 即可；它已内置 LOVE 11.5 运行时与两份引擎构建，
> 无需安装 LOVE。在本地运行 `python .tools/dev/tools/package_playground.py` 会生成解压好的
> `../dist/TinyLuaPhysics2D-Playground-win64/` 文件夹（已被 git 忽略）。下方的源码启动方式
> 供开发以及 macOS/Linux 用户使用。

游乐场**不内置引擎副本**。启动时 `engine.lua` 会以包含 `main.lua` 的目录为基准，
读取仓库里的 `../dist/TinyLuaPhysics2D.lua`（standard 构建）或
`../dist/TinyLuaPhysics2DMinified.lua`（minified 构建）。重新执行
`python .tools/dev/tools/build.py` 后，重启游乐场或点击工具栏里的构建切换按钮即可加载最新版本。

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

## 环境要求

- LOVE 11.5（桌面版，32/64 位均可；更早的 11.x 一般也能运行，但只在 11.5 上验证）。
- 保持仓库目录结构：`love-playground/` 与 `dist/` 同级。

## 启动方式

在仓库根目录运行：

```sh
love love-playground
```

Windows 默认安装路径示例：

```powershell
& "C:\Program Files\LOVE\love.exe" love-playground
```

也可以进入本目录后运行 `love .`，引擎加载器会自动找到上级的 `../dist/`。
如果把本目录单独打包/分发，可把自包含的引擎放到
`love-playground/engine/standard.lua`（或 `minified.lua`）作为回退。

窗口标题为 **TinyLuaPhysics2D - Playground**；顶栏显示引擎版本与当前构建，点击
**Build: standard/minified** 会用另一份分发文件重新载入当前场景，便于比较性能和行为。

Windows 用户也可以直接运行 `dist/TinyLuaPhysics2D-Playground-win64/TinyLuaPhysics2D-Playground.exe`，
该独立包已内置 LOVE 11.5 与两份引擎构建，无需安装 LOVE。

## 设计与高 DPI 渲染

游乐场使用基于 `ui.lua` 设计 token 的浅色可访问界面（调色板、语义色、字号、间距、
圆角与阴影）。控件以单一蓝色主操作按钮为核心，区分 secondary / subtle / ghost /
danger 等变体，并提供焦点环与非颜色状态提示（开关滑块位置、标签/列表指示条、选中
控制点、按刚体类型区分的标记形状、日志级别文字前缀）。在 Windows 高 DPI 显示器上，
`conf.lua` 与 `dpi.lua` 会启用进程 DPI 感知，并按显示缩放同步放大窗口、字体、面板、
视口与输入坐标，使文字和矢量图形保持清晰，而不再被系统位图放大。完整的 token 表、
组件规范与对比度实测见 [`DESIGN.md`](DESIGN.md)。

**主题、字体排版与字体（v0.10.4）。** 界面内置 `theme/light.json`（默认）与
`theme/dark.json`；全部颜色都是启动时加载的语义 token，放在存档目录 `theme/`
下的主题也会被加载。启动时扫描 `fonts/` 中的 `.ttf`/`.otf` 字体（内置的 Noto Sans SC
仍保留）。每个主题可带 `typography { font, fontScale, uiScale }`（fontScale
0.75–2.0，uiScale 0.75–1.5），可在 **主题** 标签页与全部 69 个颜色一起实时编辑，
并导出校验后的 JSON 到 `theme/<id>.json`。另有独立的全局界面缩放（0.75–1.5），
保存在 `playground_settings.json` 中。可见文字通过 `I18n.t` 使用随程序提供的
`locale/en.json` 与 `locale/zh_cn.json` 翻译（默认英文，顶栏地球按钮切换简体中文）；
工具栏、标签页、面板与空状态使用 `icons.lua` 中的矢量图标。

## 界面说明

- **顶栏**：运行/暂停、单步、重置场景、移动/旋转工具、时间倍率、构建切换、适配视图、语言切换（EN / 中文）。
- **左侧面板**：内置场景预设（`Stack`、`Pyramid`、`Pile`、`Bounce`、
  `Sensors`、`CCD`）、新建按钮，以及刚体/碰撞体/触发器列表。**世界** 区域可新建、复制、
  切换、重命名、运行/暂停或关闭会话；打开或运行的会话超过两个时会显示警告。
  **搜索对象** 输入框按自定义名或默认名过滤列表。
- **视口**：实时场景与叠加显示（网格、AABB、接触点/法线、特征 ID、触发器、睡眠标记、
  CCD 扫掠、速度箭头）。在 Move 或 Rotate 工具下可直接拖拽对象。
- **右侧面板**：五个标签页：
  - **Inspector（检查器）**：编辑选中刚体/碰撞体/触发器的类型、位姿、速度、CCD 与可序列化
    标记、睡眠状态、形状、材质、层或混合层掩码、局部变换，以及自定义 **名称**（最多 48 个 UTF-8 字符）。
  - **World（世界）**：求解器与时间步调参（重力、速度/位置迭代、子步、位置修正、穿透容差、
    恢复系数阈值、固定步长、睡眠阈值、边界、宽相模式、网格大小、哈希单元上限、全部唤醒/睡眠）。
  - **Debug（调试）**：叠加开关（新增 **材质** 开关，在每个碰撞体上绘制其材质名）、性能数据
    （FPS、高精度每步物理耗时、实体数/接触数/唤醒数）、事件计数器与重置按钮。
  - **Theme（主题）**：浏览已加载主题，编辑主题名称/ID，选择从 `fonts/` 发现的字体、
    字号缩放（0.75–2.0）和主题界面缩放（0.75–1.5），重新扫描字体，设置独立的全局
    界面缩放，编辑全部界面与视口颜色 token 并实时预览、重置更改，或把主题导出到
    `<存档目录>/theme/<id>.json`。
  - **Save（保存）**：显示当前存档目录与可写状态，可通过输入框重定向、浏览选择目录、
    应用或重置为 LOVE 默认目录；选择 `WorldFlags` 分区，将世界、注册表及 `.names`
    附属文件保存到三个槽位或从中加载，二次点击确认删除单个槽位或全部存档，并可在
    系统文件管理器中打开存档目录。

### 操作方式

| 输入 | 功能 |
| --- | --- |
| 鼠标左键 | 选择/拖动碰撞体或触发器 |
| 鼠标右键/中键拖动 | 平移视角 |
| 滚轮 | 缩放 |
| `Space` | 运行/暂停模拟 |
| `S` | 单步物理更新 |
| `R` | 重新载入当前预设 |
| `Delete` / `Backspace` | 删除选中对象 |
| `M` / `E`（或 `T`） | 移动 / 旋转工具 |
| `F` | 聚焦显示全部刚体 |
| `G` | 切换网格叠加 |
| `Escape` | 取消选择 |
| 拖动/旋转时按住 `Shift` | 吸附网格 / 15 度步进 |
| 输入框内 `Enter` / `Tab` | 提交编辑值（`Escape` 取消） |

预设分别演示：堆叠稳定性与睡眠（Stack/Pyramid/Pile）、恢复系数（Bounce）、带马达
与限制的距离/铰链/滑动/焊接关节（Joints）、触发器 begin/stay/end 与运动学重叠
（Sensors）、高速物体穿过薄墙时的 CCD 扫掠（CCD）。Joints 预设包含 7 个刚体与
4 个关节：天花板距离关节摆球、马达铰链轮、马达滑块以及放在地面上的焊接刚体对。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `main.lua`、`conf.lua` | LOVE 入口、窗口配置、命令行参数（`--smoke`、`--selftest`、`--engine=standard|minified`） |
| `dpi.lua`、`DESIGN.md` | DPI 缩放辅助（逻辑像素到物理像素）与界面设计系统参考 |
| `engine.lua` | 从 `../dist/` 定位并加载引擎（失败时回退 `engine/<build>.lua`） |
| `playground.lua` | 应用状态、预设、编辑工具/力、脚本宿主、层配置与存档槽位 |
| `layers.lua`、`scripts.lua` | 层名称/碰撞矩阵持久化，以及沙盒脚本运行时与存储 |
| `scripts/` | 内置示例脚本（`kinematic_patrol`、`event_logger`、`custom_draw`） |
| `panels.lua`、`layout.lua`、`ui.lua` | 面板、布局与即时模式控件 |
| `json.lua`、`theme.lua`、`theme/*.json` | 纯 Lua JSON 编解码器、经过校验的亮/暗主题文件与主题字体排版/加载/导出 |
| `i18n.lua`、`locale/*.json` | 启动时加载的界面语言目录（英文、简体中文） |
| `fonts.lua`、`fonts/` | 从 `fonts/` 发现字体（`.ttf`/`.otf`），内置 Noto Sans SC 与 OFL 许可 |
| `savedir.lua`、`ui.lua` | 可配置存档根目录（校验/可写性/原子写入）；DPI、主题与全局缩放的动态度量 |
| `icons.lua`、`assets/` | 矢量图标绘制函数与应用图标 |
| `render.lua` | 场景绘制、拾取辅助与调试叠加 |
| `smoke.lua`、`selftest.lua` | 无头冒烟测试与界面自测驱动 |

## 自动检查

两种构建均通过 45 项 smoke 检查与 **2314 项 selftest 检查**（包含 JSON 与主题往返/导出、
主题字体与实时字体/字号/界面缩放应用、字体发现与回退、可配置存档目录及其重定向/命令行
覆盖/损坏配置回退、槽位与批量删除、Bounce 反弹、全部图标绘制检查、拉丁与中日韩字形
覆盖、主题实时切换、语言切换与 UTF-8 文本适配、打开存档目录、对象重命名/搜索、名称存档、
多世界会话与并行步进、会话警告、调试材质标签、Joints 预设运动与关节叠加、
检查器施力/旋转、按住施力与工具物理、层窗口/添加/矩阵/保存、脚本沙盒/回调/错误隔离/指令预算/编辑器、
脚本存档、对象筛选、修复后的存档目录探测与独立包运行）。

在仓库根目录执行（以 Windows 为例）：

```powershell
& ".tools\love\lovec.exe" love-playground --smoke --engine=standard
& ".tools\love\lovec.exe" love-playground --smoke --engine=minified
& ".tools\love\lovec.exe" love-playground --selftest --engine=standard
& ".tools\love\lovec.exe" love-playground --selftest --engine=minified
```

如果运行环境禁止 LOVE 写入默认存档目录（例如受限 CI），请在运行 Save 页自测前把
`APPDATA` 指向可写目录，例如：
`$env:APPDATA = "$PWD\.tools\love_appdata"`。运行时可在 Save 页把存档重定向到任意
可写的绝对路径目录，也可启动时指定
`love love-playground --save-dir="D:\我的存档\TinyLuaPhysics"`。

## 常见问题

- **提示无法加载 TinyLuaPhysics2D 引擎**：错误信息会列出所有尝试过的路径。请从仓库根目录启动，
  或保持 `love-playground/` 与 `dist/` 同级；若单独分发本目录，可把构建产物放到
  `love-playground/engine/standard.lua` / `minified.lua`。
- **提示无法设置写入目录（Could not set write directory）**：LOVE 无法创建默认存档目录。
  可在 **保存** 标签页把存档重定向到任意可写绝对路径、启动时加 `--save-dir=<路径>`，或在当前会话把 `APPDATA` 指向本地可写目录。
- **界面显示的版本过旧**：执行 `python .tools/dev/tools/build.py` 重新构建；游乐场每
  次启动或切换构建时都会从 `dist/` 重新读取。
- **界面提示引擎错误**：完整堆栈同时写入 LOVE 存档目录下的 `crash.log`（源码目录运行时
  也会写到 `main.lua` 旁边）。
