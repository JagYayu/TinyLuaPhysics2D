# TinyLuaPhysics2D 1.0.0 工程审查报告

> **历史记录**　以下 CI、工具链和功能限制以 1.0.0 发布时为准。当前工作流见[开发入口](../AGENTS.md)与[验证说明](CODING_STYLE.md#7-testing-and-verification)。

本文总结 1.0.0 发布前对仓库进行的全面审查、已完成的修复以及仍然接受为已知限制的后续事项，
并与 [CHANGELOG_ZhCn.md](CHANGELOG_ZhCn.md)、[CODING_STYLE.md](CODING_STYLE.md) 配套阅读。

## 审查范围与方法

- 通读引擎各源码部分（`src/part01.lua` 至 `src/part06.lua` 以及
  `part04b/05a/05b/05c/05d`）、LOVE 11.5 Physics Playground、测试、工具、打包脚本、文档与许可证。
- 执行静态检查（Lupa `lua54` 语法检查、代码规范检查、字节码全局变量审计、StyLua、LuaLS、rockspec lint），
  在全部 18 种运行时/构建配置上运行完整引擎测试，在 standard、minified、打包 `.love` 与融合 exe 上运行
  LOVE smoke/selftest，并用内存探针测量射线检测与求解器热路径的分配。
- 将发现分为正确性、内存/性能、工程结构与文档四类。所有 P0/P1 项均已在 1.0.0 中修复；P2 项如下列为
  已接受限制或后续工作。

## 仓库与工具发现

- **源码此前隐藏在 `.tools/dev/`。** 引擎源码、测试、工具与基准输入已迁入受版本控制的
  `src/`、`tests/`、`tools/`、`benchmarks/`；`.tools/` 仅保留为本地（被忽略的）Lupa、StyLua、
  LOVE 与 LuaLS 缓存。依赖在 `requirements-dev.txt` 与 `package.json` 中显式列出；
  CI 定义于 `.github/workflows/ci.yml`。
- **工具路径曾硬编码为开发机路径。** 构建、检查、README 示例、基准文档与测试现在都相对仓库根目录
  解析路径，并可使用本地 `.tools` 运行时或系统安装的工具。
- **压缩器发现。** `tools/minify_lua.js` 优先使用仓库 `node_modules` 中的 `luamin`，其次
  `LUA_MINIFY_EXT_DIR`，最后是 VS Code 扩展，因此 CI 中执行 `npm install` 即可。
- **LICENSE**（WTFPL）存在且在各处引用一致；`tools/package_playground.py` 会把 LOVE 运行时
  第三方许可证复制进独立发布包。
- **文档拆分。** 游乐场更新要点位于 `love-playground/CHANGELOG*.md`；脚本 API、回调、沙箱规则与
  示例记录在 `love-playground/SCRIPTING*.md`；README 只保留链接，不再重复更新日志。

## 1.0.0 修复的引擎问题

- **混合宽相射线检测。** 此前射线查询只使用树（或回退遍历）；现在同时查询 `DynAABBTree` 与
  `SpatialHashMap`，对碰撞体 ID 去重，安全跳过过大的哈希跨度（包括 `math.huge` 距离），并使用
  可复用的每世界工作区。预热后 `testRay`、`castRayClosest`、`castRay` 在测试覆盖的全部运行时中
  不分配每调用临时表。新增 `World.castRayHits`（含 OO 与脚本门面），按距近到远返回完整命中记录。
- **关节热启动串扰。** 限制/马达被禁用或重新启用后，过期的限制或距离冲量仍可能被施加，即使
  `limitMode` 或 `distanceMode` 为零。准备阶段现在会重置这些冲量，热启动会检查模式。
  Grid-Grid 接触特征匹配现包含单元格元组，避免不同单元格的局部特征编号冲突。
- **注册表原子恢复。** `Shape.deserialize` 在提交前校验全部多边形与 Grid 记录，无效快照不会部分
  修改预定义形状/网格。
- **CCD 临时数据生命周期。** 每步 CCD 开始时以及世界销毁/恢复时清理 CCD 临时数据。
- **Static 禁止 CCD。** `World.setBodyCCD` 对 Static 刚体现在显式报错，而不是静默忽略；
  `getBodyCCD` 对 Static 恒为 false。
- **OO 一致性。** `WorldObject:deserialize` 返回生效段标志位，仅使已恢复段的包装器失效，并在遍历时
  清理已结束刚体的包装器。关节 OO 访问器与函数式行为一致（Distance 限制始终启用、Weld 没有限制/马达、
  `isMotorEnabled` 对非马达关节报错）。
- **内存分配纪律。** SpatialHashMap 使用嵌套整数单元格桶；步进队列复用表；射线命中临时数组不再每次
  查询都设为 nil（这会在 LuaJIT 上导致数组反复扩容）。

## 1.0.0 修复的 Physics Playground 问题

- **脚本沙箱加固。** 脚本与用户数据源码使用安全的 `pcall`/`xpcall` 包装，无法吞掉指令预算错误；
  指令钩子会保存/恢复；不再暴露 `getmetatable`/`setmetatable`。该沙箱用于防误操作/健壮性，
  不是安全边界；不要把不受信任的代码当作可信脚本运行。
- **存储加固。** 原子写入并带备份回滚、检查 write/close、基于 FFI 的 Windows 目录创建/列举
  （不再使用 shell `mkdir`）以及 POSIX 单引号转义命令；Windows explorer 回退会拒绝 shell 元字符。
- **脚本编辑器。** UTF-8 安全的编辑/光标/退格/删除、关闭/切换未保存保护、先编译再替换的重载
  （失败时保留旧运行时），以及中英文编辑器标签与提示。
- **原子场景操作。** 槽位写入先暂存、失败回滚；槽位读取先校验附属文件并在失败时恢复快照；
  复制会话与克隆刚体失败时回滚。
- **配置档案与预设。** `profile.json` 保存在当前存档根目录，重载时协调多世界会话；自定义预设忽略旧
  调试叠加、校验设置并在快照回滚保护下应用。
- **渲染与输入。** 触发器重叠集合与可见碰撞体边界每帧只计算一次；暂停、切换工具、选择、失焦、删除
  都会停止持续施力；搜索/筛选后对象列表回到顶部；剩余动态日志补齐中英文。

## 为 1.0.0 发布新增的内容

- **CI**（`.github/workflows/ci.yml`）：安装 Python + Lupa 与 Node + luamin，从受控源码构建，
  检查生成产物是否最新，运行引擎测试与 README 示例。
- **开发依赖**：`requirements-dev.txt` 与 `package.json`。
- **审查报告**：本文件（中英文）。
- **API 文档**：`castRayHits`、`World.deserialize` 生效标志位、Static CCD 拒绝、原子
  `Shape.deserialize` 以及 OO 关节访问器语义。

## 已接受限制与后续建议（1.0.0 之后）

- **没有网络/复制层，也不承诺跨架构浮点确定性**；确定性仅限 IEEE-754 算术与运行时本身。
- **不支持可断裂关节、软体、凹多边形分解、齿轮/滑轮关节、逐形状材质或与世界边界的摩擦。**
- **Grid 形状** 在碰撞体局部空间中轴对齐，最多 65,536 格；每个实心格作为独立凸块参与计算
  （不会自动合并相邻实心格）。零面积形状与 Grid 不进行 CCD 扫掠（其余形状仍正常进行常规窄相与 CCD）。
- **脚本沙箱不是安全沙箱**；它限制 API 与意外内存操作，不能防御恶意 Lua 字节码。请将脚本与用户数据
  源码视为可信内容。
- **不提供原生/FFI 加速。** 项目坚持纯 Lua；性能优化应继续在 Lua 层完成（缓存、宽相、减少分配）。
- **LuaRocks 分发** 提供引擎模块；Playground 是 LOVE 应用，通过 GitHub Release ZIP 分发。
