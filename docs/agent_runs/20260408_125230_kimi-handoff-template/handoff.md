# Kimi Handoff

使用说明：

- 本文件由 Codex 生成并交给 `scripts/codex_kimi_handoff.ps1`。
- `Kimi` 只允许执行这里明确授权的任务，不允许自行扩 scope。
- 交给 `Kimi` 前，先把尖括号占位内容替换成真实任务信息。

## Goal

<一句话描述本次唯一目标。>

## Scope

<说明本次任务边界，只允许完成哪些内容。>

## Allowed Files

- <允许修改的文件 1>
- <允许修改的文件 2>

## Forbidden Files

- RC_2026_RS2.ioc
- <禁止修改的文件或目录>

## IOC Sync

<如果允许改 .ioc，就明确写“允许修改 .ioc，并说明为什么”；否则写“本次不允许修改 .ioc”。>

## Validation Commands

- <验证命令 1>
- <验证命令 2>

## Execution Rules

- 不允许扩 scope。
- 不允许修改未授权文件。
- 如果必须越界才能完成任务，立即停止并汇报。
- 不能把“顺手优化”“顺手重构”当成允许事项。
- 如果验证命令无法执行，必须说明原因。

## Report Format

- 改了什么
- 修改了哪些文件
- 跑了哪些验证以及结果
- 是否触发阻塞
- 是否存在风险或需 Codex 复审的点
