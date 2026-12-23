# TinyLuaPhysics2D 物理游乐场（Physics Playground）

一个自包含的 [LOVE 11.5](https://love2d.org/) 桌面小程序，用来直观体验和调试
TinyLuaPhysics2D：查看与编辑实体、拖动刚体、调节求解器与固定步长、切换睡眠/CCD/宽相模式、
观察接触与触发器事件，并把快照保存/加载到本地槽位。
同时提供更大的默认字号、亮/暗 JSON 主题、应用内主题编辑器与导出、每个主题的
字体/字号缩放/界面缩放与独立全局界面缩放、从 `fonts/` 自动发现字体、内置英文/
简体中文本地化、矢量图标、多世界会话、对象重命名与搜索、可配置存档目录与槽位
删除、调试材质标签、关节（Joints）预设与叠加显示，以及检查器中对动态刚体的
推力/旋转控件。

游乐场**不内置引擎副本**。启动时 `engine.lua` 会以包含 `main.lua` 的目录为基准，
读取仓库里的 `../dist/TinyLuaPhysics2D.lua`（standard 构建）或
`../dist/TinyLuaPhysics2DMinified.lua`（minified 构建）。重新执行
`python .tools/dev/tools/build.py` 后，重启游乐场或点击工具栏里的构建切换按钮即可加载最新版本。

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
| `playground.lua` | 应用状态、预设、编辑操作与存档槽位 |
| `panels.lua`、`layout.lua`、`ui.lua` | 面板、布局与即时模式控件 |
| `json.lua`、`theme.lua`、`theme/*.json` | 纯 Lua JSON 编解码器、经过校验的亮/暗主题文件与主题字体排版/加载/导出 |
| `i18n.lua`、`locale/*.json` | 启动时加载的界面语言目录（英文、简体中文） |
| `fonts.lua`、`fonts/` | 从 `fonts/` 发现字体（`.ttf`/`.otf`），内置 Noto Sans SC 与 OFL 许可 |
| `savedir.lua`、`ui.lua` | 可配置存档根目录（校验/可写性/原子写入）；DPI、主题与全局缩放的动态度量 |
| `icons.lua`、`assets/` | 矢量图标绘制函数与应用图标 |
| `render.lua` | 场景绘制、拾取辅助与调试叠加 |
| `smoke.lua`、`selftest.lua` | 无头冒烟测试与界面自测驱动 |

## 自动检查

两种构建均通过 45 项 smoke 检查与 **1695 项 selftest 检查**（包含 JSON 与主题往返/导出、
主题字体与实时字体/字号/界面缩放应用、字体发现与回退、可配置存档目录及其重定向/命令行
覆盖/损坏配置回退、槽位与批量删除、Bounce 反弹、全部图标绘制检查、拉丁与中日韩字形
覆盖、主题实时切换、语言切换与 UTF-8 文本适配、打开存档目录、对象重命名/搜索、名称存档、
多世界会话与并行步进、会话警告、调试材质标签、Joints 预设运动与关节叠加、
检查器推力/旋转按钮、关节存档标志与会话复制、输入框双击回归、DPI 感知的点击
可见性处理及全部面板/标签交互）。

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
