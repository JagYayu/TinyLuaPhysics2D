# TinyLuaPhysics2D 物理游乐场（Physics Playground）

一个自包含的 [LOVE 11.5](https://love2d.org/) 桌面小程序，用来直观体验和调试
TinyLuaPhysics2D：查看与编辑实体、拖动刚体、调节求解器与固定步长、切换睡眠/CCD/宽相模式、
观察接触与触发器事件，并把快照保存/加载到本地槽位。
同时提供更大的默认字号、亮/暗 JSON 主题、应用内主题编辑器与导出、每个主题的
字体/字号缩放/界面缩放与独立全局界面缩放、从 `fonts/` 自动发现字体、内置英文/
简体中文本地化、矢量图标、多世界会话、对象重命名与搜索、可配置存档目录与槽位
删除、调试材质标签、Joints/Grid/Raycast 预设及叠加显示、六种编辑工具（默认 Select、
Move、Rotate、Scale、Drag、Torque）、按住持续施力、按工具显示的弹簧/阻尼设置、层与碰撞矩阵
编辑器、沙盒脚本运行时与编辑器、独立的性能监测浮层、选中碰撞体/触发器/关节时的只读
所属刚体摘要、显示鼠标世界坐标和仅统计 Dynamic 的 Awake HUD，以及感知休眠的 stay 事件与
sleep_watch 示例脚本；另含带 ray_sensors 示例脚本的 Raycast 预设、对象标签页中的动态关节
创建、Clone Body 与“预设不改变调试叠加状态”。

> **推荐使用方式：** 下载 [`../dist/TinyLuaPhysics2D-Playground-win64.zip`](../dist/TinyLuaPhysics2D-Playground-win64.zip)，
> 解压后运行 `TinyLuaPhysics2D-Playground.exe` 即可；它已内置 LOVE 11.5 运行时、引擎构建与原生加速库，
> 无需安装 LOVE。在本地运行 `python .tools/dev/tools/package_playground.py` 会生成解压好的
> `../dist/TinyLuaPhysics2D-Playground-win64/` 文件夹（已被 git 忽略）。下方的源码启动方式
> 供开发以及 macOS/Linux 用户使用。

游乐场**不内置引擎副本**。启动时 `engine.lua` 会以包含 `main.lua` 的目录为基准，
读取仓库里的 `../dist/TinyLuaPhysics2D.lua`（standard 构建）或
`../dist/TinyLuaPhysics2DMinified.lua`（minified 构建）。重新执行
`python .tools/dev/tools/build.py` 后，重启游乐场或点击工具栏里的构建切换按钮即可加载最新版本。


## 更新记录

历史版本更新要点见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。

- [TinyLuaPhysics2D 物理游乐场更新日志（English）](CHANGELOG.md) | [简体中文](CHANGELOG_ZhCn.md)
- Full scripting guide: [SCRIPTING.md](SCRIPTING.md) | [SCRIPTING_ZhCn.md](SCRIPTING_ZhCn.md)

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
**Build: standard/minified/native** 会循环切换引擎构建（standard → minified → native → standard），便于比较性能和行为；`--engine=native` 或 `--native` 在 LuaJIT FFI 可用时加载原生加速库（说明见 [`../native/README.md`](../native/README.md)）。

Windows 用户也可以直接运行 `dist/TinyLuaPhysics2D-Playground-win64/TinyLuaPhysics2D-Playground.exe`，
该独立包已内置 LOVE 11.5、引擎构建与原生加速库，无需安装 LOVE。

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

- **顶栏**：运行/暂停、单步、重置场景、选择（默认）/移动/旋转/缩放/拖拽/扭矩工具、时间倍率、构建切换、适配视图、语言切换（EN / 中文）。
- **左侧面板**：三个标签页，各自保留滚动位置：
  - **世界**：新建、复制、切换、重命名、运行/暂停或关闭会话；打开或运行的会话超过两个时显示警告。
- **预设**：内置预设（`Stack`、`Pyramid`、`Pile`、`Bounce`、`Joints`、`Sensors`、`CCD`、`Grid`、`Raycast`、`性能测试`）与自定义预设名称/描述、**保存预设**、**删除预设**按钮。
- **对象**：新建按钮、可折叠的**关节创建器**（类型、刚体、锚点/轴、限制/马达与**创建关节**）、**搜索对象**、全部/刚体/碰撞体/触发器/关节筛选与各类对象列表。
- **视口**：实时场景与叠加显示（网格、AABB、接触点/法线、特征 ID、触发器、睡眠标记、
选择工具仅选中对象；Move/Rotate/Scale 直接编辑（Kinematic 的 Move/Rotate 写入速度并在释放时清零以推动 Dynamic，Static 为瞬移）；Drag/Torque 施加弹簧阻尼力。预设不会改变调试叠加状态。
- **右侧面板**：五个标签页：
- **Inspector（检查器）**：编辑选中刚体、碰撞体、触发器或关节的类型、位姿、速度、CCD 与可序列化标记、睡眠状态、形状、材质、层或混合层掩码、局部变换、自定义 **名称**（最多 48 个 UTF-8 字符）与用户数据；形状包含 Point、Line 与 Grid（宽、高、行、列、单元格字段）。
检查器顶部仅在选择 Drag（弹簧/阻尼）或 Torque（旋转弹簧/阻尼）时显示对应的**工具强度**及**重置工具默认值**；选中刚体时 Actions 提供 **Clone Body**（深拷贝刚体及其碰撞体/触发器/形状/材质/层/掩码/名称/用户数据/速度/CCD，不复制关节并选中副本）。选中碰撞体/触发器/关节时在下方联动显示可编辑的所属刚体与只读 **BODY INFO** 摘要（含最后一步力/力矩）。
  - **World（世界）**：求解器与时间步调参（重力、速度/位置迭代、子步、位置修正、穿透容差、
    恢复系数阈值、固定步长、睡眠阈值、边界、宽相模式、网格大小、哈希单元上限、全部唤醒/睡眠）、**重置求解器默认值**、**脚本编辑器**与层/碰撞矩阵入口。
  - **Debug（调试）**：叠加开关（含**材质**标签与 **Joints**）、休眠时仍发送 stay 事件开关（说明其由快照序列化且仅影响回调）、**打开性能监测**、性能数据、事件计数器、**重置调试默认值**与重置事件计数器。性能监测浮层显示脚本回调、引擎物理、帧总耗时、FPS、Lua 内存 MB、每帧内存增量、引擎分配 MB/帧与 GC 回收 MB/s 共 8 张图，支持最小/平均/最大/全部曲线、采样间隔（0 为逐帧）、暂停与清空。
  - **Theme（主题）**：浏览已加载主题，编辑主题名称/ID，选择从 `fonts/` 发现的字体、
    字号缩放（0.75–2.0）和主题界面缩放（0.75–1.5），重新扫描字体，设置独立的全局
    界面缩放，编辑全部界面与视口颜色 token 并实时预览、重置更改，或把主题导出到
    `<存档目录>/theme/<id>.json`。
  - **Save（保存）**：显示当前存档目录与可写状态，可通过输入框重定向、浏览选择目录、
    应用或重置为 LOVE 默认目录，打开存档文件夹，删除单个/全部槽位；**配置档案**区域可启用/禁用自动保存、手动保存/加载/清除配置档案；选择 `WorldFlags` 分区，将世界、注册表及附属文件保存到三个槽位或从中加载。

### 操作方式

| 输入 | 功能 |
| --- | --- |
| 鼠标左键 | 选择/拖动碰撞体、触发器或关节（选择工具仅单击选中） |
| 鼠标右键/中键拖动 | 平移视角 |
| 滚轮 | 缩放 |
| `Space` | 运行/暂停模拟 |
| `S` | 单步物理更新 |
| `R` | 重新载入当前预设 |
| `Delete` / `Backspace` | 删除选中对象 |
| `V` | 选择工具（仅单击选中） |
| `M` / `E`（或 `T`） / `P` / `H` / `X` | 移动 / 旋转 / 拖拽 / 扭矩 / 缩放工具 |
| `F` | 聚焦显示全部刚体 |
| `G` | 切换网格叠加 |
| `Escape` | 取消选择 |
| 拖动/旋转时按住 `Shift` | 吸附网格 / 15 度步进 |
| 输入框内 `Enter` / `Tab` | 提交编辑值（`Escape` 取消） |

预设分别演示：堆叠稳定性与睡眠（Stack/Pyramid/Pile）、恢复系数（Bounce）、带马达
与限制的距离/铰链/滑动/焊接关节（Joints）、触发器 begin/stay/end 与运动学重叠
（Sensors）、高速物体穿过薄墙时的 CCD 扫掠（CCD）、带实心/空心单元格的 Grid 平台（Grid），
以及 Raycast 预设：其 ray_sensors 脚本每次 update 向碰撞体与触发器投射 9 条射线并记录命中数，射线在视口中可见。
Joints 预设包含 7 个刚体与 4 个关节：天花板距离关节摆球、马达铰链轮、马达滑块以及放在地面上的焊接刚体对。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `main.lua`、`conf.lua` | LOVE 入口、窗口配置、命令行参数（`--smoke`、`--selftest`、`--engine=standard|minified|native`） |
| `dpi.lua`、`DESIGN.md` | DPI 缩放辅助（逻辑像素到物理像素）与界面设计系统参考 |
| `engine.lua` | 从 `../dist/` 定位并加载引擎（失败时回退 `engine/<build>.lua`） |
| `playground.lua` | 应用状态、预设、编辑工具/力、脚本宿主、层配置与存档槽位 |
| `layers.lua`、`scripts.lua` | 层名称/碰撞矩阵持久化，以及沙盒脚本运行时与存储 |
| `scripts/` | 内置示例脚本（`kinematic_patrol`、`event_logger`、`custom_draw`、`sleep_watch`、`ray_sensors`） |
| `profile.lua` | 经过校验的 `profile.json` 界面/会话配置、每 60 秒与退出自动保存 |
| `panels.lua`、`layout.lua`、`ui.lua` | 面板（左侧标签页、粗体标题、重置与配置档案控件）、布局与即时模式控件 |
| `json.lua`、`theme.lua`、`theme/*.json` | 纯 Lua JSON 编解码器、经过校验的亮/暗主题文件与主题字体排版/加载/导出 |
| `i18n.lua`、`locale/*.json` | 启动时加载的界面语言目录（英文、简体中文） |
| `fonts.lua`、`fonts/` | 从 `fonts/` 发现字体（`.ttf`/`.otf`），内置 Noto Sans SC 与 OFL 许可 |
| `savedir.lua`、`ui.lua` | 可配置存档根目录（校验/可写性/原子写入）；DPI、主题与全局缩放的动态度量 |
| `icons.lua`、`assets/` | 矢量图标绘制函数与应用图标 |
| `render.lua` | 场景绘制、拾取辅助与调试叠加 |
| `smoke.lua`、`selftest.lua` | 无头冒烟测试与界面自测驱动 |

## 自动检查

标准版与压缩版均通过 45 项 smoke 检查与 **2687 项 selftest 检查**（原生加速版通过 **2689 项**），覆盖 JSON 与主题往返/导出、
主题字体与实时字体/字号/界面缩放应用、字体发现与回退、可配置存档目录及其重定向/命令行
覆盖/损坏配置回退、槽位与批量删除、Bounce 反弹、全部图标绘制检查、拉丁与中日韩字形
覆盖、主题实时切换、语言切换与 UTF-8 文本适配、打开存档目录、对象重命名/搜索、名称存档、
多世界会话与并行步进、会话警告、调试材质标签、Joints 预设运动与关节叠加、
检查器施力/旋转、按住施力与工具物理、层窗口/添加/矩阵/保存、脚本沙盒/回调/错误隔离/指令预算/编辑器、
脚本存档、对象筛选、修复后的存档目录探测、左侧标签页、配置档案、8 系列性能采样、重置默认值、粗体字体、
默认 Select 与预设不改变调试叠加、Raycast 预设与 ray_sensors 回调/日志、动态关节创建、Clone Body 深拷贝检查、
CCD Grid 角点稳定以及独立包运行）

完整脚本编辑器、沙盒与 API 参考见 [SCRIPTING_ZhCn.md](SCRIPTING_ZhCn.md)，历史版本更新见 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)。

在仓库根目录执行（以 Windows 为例）：

```powershell
& ".tools\love\lovec.exe" love-playground --smoke --engine=standard
& ".tools\love\lovec.exe" love-playground --smoke --engine=minified
& ".tools\love\lovec.exe" love-playground --selftest --engine=standard
& ".tools\love\lovec.exe" love-playground --selftest --engine=minified
& ".tools\love\lovec.exe" love-playground --selftest --engine=native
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
