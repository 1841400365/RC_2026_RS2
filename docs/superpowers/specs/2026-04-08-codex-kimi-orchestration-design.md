# Codex Kimi 自动联动设计

## 目标

在当前仓库内建立一套可复用的 `Codex -> Kimi` 自动联动链路：

- `Codex` 负责分析、约束边界、生成 handoff。
- `Kimi Code CLI` 只负责按 handoff 执行，不允许自行扩 scope。
- 每次自动执行前都先做备份，并留下可追溯的运行记录。
- 执行完成后，结果能被 `Codex` 二次审查。

## 设计边界

- 本次实现只覆盖协作脚本、文档模板、运行记录目录和基础测试。
- 本次不修改 `.ioc`、`Core/`、`Drivers/`、`RC/`、`RS/` 中的固件逻辑。
- 本次不尝试把“Codex 自动复审”做成独立 agent；复审仍由主线程 Codex 按规则完成。

## 方案选择

### 方案 A：严格 handoff 驱动

- `Codex` 先写 handoff 文件。
- 启动脚本校验 handoff 是否包含完整边界。
- 启动脚本自动备份当前工作区状态。
- 启动脚本把 handoff 包装成严格提示词，通过 stdin 交给 `kimi`。
- `kimi` 只返回执行结果，不做二次规划。

优点：

- 风险最低，最符合“不允许 Kimi 扩 scope”的要求。
- 每次执行都能复盘“当时让 Kimi 干了什么”。
- 适合 STM32 这类对 `.ioc`、生成区和构建链路都敏感的项目。

缺点：

- handoff 模板要写得足够完整，否则执行器会频繁阻塞。

### 方案 B：半结构化 prompt 驱动

- `Codex` 只提供目标、允许修改目录和验证命令。
- `kimi` 自己补齐小范围计划后执行。

优点：

- handoff 写起来更短。

缺点：

- 边界容易被“顺手修一下”冲穿。
- 与当前项目的安全约束不匹配。

### 方案 C：命令队列驱动

- `Codex` 直接生成一串 shell 命令让 `kimi` 执行。

优点：

- 实现最简单。

缺点：

- 只能做机械操作，无法承载“读文件后再局部实现”的常见场景。
- 一旦命令粒度过粗，审查价值会下降。

## 选择结果

采用方案 A。

原因：

- 它把 `Kimi` 固定成“受控执行器”，而不是二次决策者。
- 它同时满足备份、追踪、边界控制和后续复审四个要求。
- 它对当前仓库已有的 `scripts/`、`docs/` 结构侵入最小。

## 文件布局

- `scripts/codex_kimi_handoff.ps1`
  - 命令入口。
  - 负责 handoff 校验、备份、运行目录创建、调用 `kimi`、保存输出。
- `scripts/lib/CodexKimiOrchestrator.ps1`
  - 放可测试的辅助函数。
  - 负责 handoff 校验、提示词拼装、运行目录名生成等纯逻辑。
- `scripts/tests/CodexKimiOrchestrator.Tests.ps1`
  - 使用 Pester 验证关键逻辑。
- `docs/Codex-Kimi自动联动指南.md`
  - 说明 handoff 写法、调用方式、输出目录和常见约束。
- `docs/kimi_handoff_template.md`
  - 统一 handoff 模板。
- `docs/agent_runs/`
  - 每次自动联动的运行记录目录。

## Handoff 结构

handoff 文件统一使用 Markdown，并要求至少包含以下章节：

- `# Kimi Handoff`
- `## Goal`
- `## Scope`
- `## Allowed Files`
- `## Forbidden Files`
- `## IOC Sync`
- `## Validation Commands`
- `## Execution Rules`
- `## Report Format`

这样设计的原因是：

- 既方便人读，也方便脚本做最低限度校验。
- 允许 `Codex` 在 handoff 中写非常细的限制条件，而不必设计额外 DSL。

## 执行流程

1. `Codex` 在仓库中生成 handoff 文件。
2. 启动脚本读取 handoff，并检查必要章节是否存在。
3. 启动脚本在 `docs/agent_runs/<timestamp>_<name>/` 下创建运行目录。
4. 启动脚本先写入备份信息：
   - `HEAD.txt`
   - `status.txt`
   - `working.diff`
   - `handoff.md`
   - `prompt.txt`
5. 启动脚本通过 stdin 把严格提示词交给 `kimi`。
6. `kimi` 输出写入 `kimi_stdout.txt`。
7. 启动脚本写出 `run_summary.json`，记录退出码和关键路径。
8. `Codex` 再根据这些记录做审查。

## 风险控制

- 通过 handoff 必填章节，减少模糊指令。
- 通过严格提示词，明确要求 `kimi`：
  - 不得扩大修改范围。
  - 不得擅自修改 `.ioc` 和未授权文件。
  - 一旦必须越界才能完成任务，应立即停止并汇报。
- 通过运行目录保留 prompt、输出和 diff，便于后续追责与回放。

## 测试策略

本次以脚本逻辑测试为主，重点验证：

- handoff 缺少必要章节时会被拒绝。
- 生成的 prompt 中包含“禁止扩 scope”的约束。
- 运行目录名会带时间戳和 slug。

## 与项目规则的关系

- 本次修改只落在 `scripts/` 与 `docs/`，属于独立用户模块与项目文档，不涉及 `CubeMX 生成区` 和 `USER CODE` 外设安全区。
- 本次不修改 `.ioc`，因此不存在 `.ioc` 同步问题。
- 本次是自动化任务，已在实施前创建 `.codex_backups/` 备份快照。
