# Codex Kimi 自动联动指南

## 目标

这套流程用于把 `Codex` 固定为“分析者/审查者/方案制定者”，把 `Kimi Code CLI` 固定为“受控执行器”。

核心原则只有一条：

- `Kimi` 只能执行 handoff 中明写的内容，不允许自行扩 scope。

## 文件组成

- `scripts/codex_kimi_handoff.ps1`
  - 自动联动入口。
- `scripts/lib/CodexKimiOrchestrator.ps1`
  - handoff 校验和 prompt 拼装逻辑。
- `scripts/tests/CodexKimiOrchestrator.Tests.ps1`
  - Pester 测试。
- `docs/kimi_handoff_template.md`
  - handoff 模板。
- `docs/agent_runs/`
  - 每次联动的运行记录目录。

## 推荐工作流

1. 先让 Codex 完成分析，明确任务边界。
2. 由 Codex 生成一份 handoff 文件。
3. 运行脚本把 handoff 自动交给 `Kimi`。
4. `Kimi` 执行后，Codex 再做复审。

## 使用方法

### 1. 准备 handoff

最简单的方式是复制 [docs/kimi_handoff_template.md](/E:/project/stm32/TWO/RC_2026_RS2/docs/kimi_handoff_template.md)，填成一份真实任务。

例如：

```markdown
# Kimi Handoff

## Goal

修复 CAN 诊断打印中的空指针保护。

## Scope

只修复单个空指针保护，不做重构。

## Allowed Files

- RC/src/motor_ctrl.cpp
- RC/inc/motor_ctrl.h

## Forbidden Files

- RC_2026_RS2.ioc
- Core/Src/main.c

## IOC Sync

本次不允许修改 .ioc。

## Validation Commands

- cmake --build --preset Debug --target RC_2026_RS2 -j 12

## Execution Rules

- 不允许扩 scope。
- 如果必须越界才能完成任务，立即停止并汇报。

## Report Format

- 改了什么
- 跑了哪些验证
- 是否阻塞
```

### 2. 执行自动联动

```powershell
powershell -ExecutionPolicy Bypass -File "E:\project\stm32\TWO\RC_2026_RS2\scripts\codex_kimi_handoff.ps1" `
  -HandoffFile "E:\project\stm32\TWO\RC_2026_RS2\docs\kimi_handoff_template.md" `
  -DryRun
```

第一次建议先用 `-DryRun`：

- 会创建运行目录。
- 会保存 handoff、prompt、git 快照。
- 不会真正调用 `kimi`。

确认 prompt 没问题后，再去掉 `-DryRun`。

### 3. 真正调用 Kimi

```powershell
powershell -ExecutionPolicy Bypass -File "E:\project\stm32\TWO\RC_2026_RS2\scripts\codex_kimi_handoff.ps1" `
  -HandoffFile "E:\project\stm32\TWO\RC_2026_RS2\docs\my_task_handoff.md"
```

如果要指定模型，可额外传入：

```powershell
-Model "<kimi 模型名>"
```

## 运行记录

每次运行都会在 [docs/agent_runs](/E:/project/stm32/TWO/RC_2026_RS2/docs/agent_runs) 下生成一个目录，内容至少包括：

- `HEAD.txt`
- `status.txt`
- `working.diff`
- `handoff.md`
- `prompt.txt`
- `kimi_stdout.txt`
- `run_summary.json`

这样做的原因是：

- 自动化任务开始前先留备份。
- 后续复审时能还原“Codex 当时交给 Kimi 的精确输入”。

## 适用范围

适合：

- 单一功能点修复
- 小范围脚本/文档/模块实现
- 有明确允许修改文件列表的任务

不适合：

- 需求还没分析清楚的任务
- 需要大范围重构的任务
- 涉及 `.ioc`、CubeMX 生成区和跨模块策略权衡，但 handoff 还没写清楚的任务

## 为什么这样设计

- 对 STM32 项目来说，最怕的是执行代理“顺手多改一点”。
- handoff 把边界写死后，`Kimi` 的职责就被压缩成纯执行。
- `Codex` 留在分析和复审位置，能把风险关口前移和后移。
