# TinyLuaPhysics2D 开发入口

从仓库根目录工作。先用 `git status --short --branch` 和 `git log -1 --oneline` 确认实际基线。发布记录见 [更新日志](docs/CHANGELOG_ZhCn.md)，对外行为查 [API](docs/API_ZhCn.md)，修改引擎前读 [编码规范](docs/CODING_STYLE.md)。旧版审查、截图和计划中的测试计数只说明当时的结果。

## 去哪里改

| 任务 | 首选入口 | 需要一起核对 |
| --- | --- | --- |
| 类型、环境、向量、空间索引 | `src/part01.lua`、`part02.lua` | Lua 5.1 语法、WOS 全局白名单、树与哈希的一致性 |
| 碰撞、材质、形状、层 | `src/part03.lua`、`part04.lua` | 质量、变换和接触缓存的失效范围 |
| 关节、力、步进、事件、CCD | `src/part04b.lua`、`part05b.lua`（世界、编辑、事件）、`part05_contacts.lua`、`part05_ccd.lua`、`part05_step.lua`、`part05c.lua` | 休眠岛、过滤、事件顺序、各子步与清力时机 |
| 快照、射线、面向对象接口 | `src/part05a.lua`、`part05_restore.lua`、`part05d.lua`、`part06.lua` | 完整与部分往返、失败后保留原状态、两套 API 行为 |
| 游乐场会话、存档、脚本 | `love-playground/playground.lua`、`saveslots.lua`、`slotstore.lua`、`scenestore.lua`、`savedir.lua`、`profile.lua`、`builtinpresets.lua`、`presetstore.lua`、`scripts.lua`、`scripteditor.lua` | 多世界切换、未保存编辑、损坏输入、同 ID 重用 |
| 界面与交互 | [设计文档](love-playground/DESIGN.md)、`panels.lua`、`layout.lua`、`render.lua`、`staticlayer.lua`、`ui.lua` | 双语文本与占位符、窗口下限、DPI、主题和全局缩放叠加 |
| 构建、测试、基准、打包 | `tools/parts.py`、`tools/`、`tests/`、`benchmarks/` | 当前工作树、两种构建、依赖来源、发布清单 |

`tools/parts.py` 决定拼接顺序。压缩前后运算分组不一致时，`tools/minify_lua.js` 会报告标准版行号。可在对应源码中用局部变量保留运算顺序。引擎保持单文件纯 Lua，编辑 `src/` 后重新构建。`dist/` 是交付物，`.tools/` 中的工具和旧副本仅供本地使用。普通构建所需依赖见 [开发说明](README_ZhCn.md)。`.planning/` 和 `.plan-mode/` 都是可选的本地历史，克隆后可以不存在。若使用 `.planning/.active_plan`，先核对其目录、任务状态和当前需求，完成的发布任务无需重跑。工作区内标明禁止访问的私人目录不参与搜索、拷贝或打包。

## 如何验证

- 修改引擎后先 `python tools/build.py`，再 `python tools/verify.py --quick`。单测可选 `python tests/run_tests.py --engine standard --runtime lua54 --test test_raycast`。工具会读取 `dist/`。完整验证用 `python tools/verify.py --luals`。依赖和可选项见[完整检查](docs/CODING_STYLE.md#7-testing-and-verification)。区分独立用例、重复执行、模拟宿主和跳过。
- Windows 下 `python tools/test_playground.py` 在[隔离副本](docs/CODING_STYLE.md#isolated-playground-checks)中运行源码。`--suite render` 对照缓存与直接绘制的像素，`--suite regression` 包含万物体计时。`--suite profile` 重放 180 步并核对两构建轨迹。`--archive` 在临时 `.love` 上运行 smoke 和 selftest。新增运行时文件时同步 `tools/playground_files.txt`，发布文档见 `tools/release_files.txt`。
- `python tools/package_playground.py --check` 校验临时 Windows 包，省略 `--check` 才会替换本地发布物。分开记录源码、归档、包内容与独立程序实际运行。已发布 v1.0.3 的自测会写入、删除槽位，避免使用日常存档。启动可能弹窗的发行程序前说明影响，遇到系统警告或取消就停止该项。
- 文档修改核对中英文、路径和命令。README 示例用 `python tools/check_readme_examples.py`。只改文档无需为此覆盖已发布 ZIP。
- 报告写清版本、命令、结果、未覆盖范围和仍能复现的问题。把容易丢数据的操作写在复现步骤前。归档记录保留原始时间与结论，后续修正单独注明。
