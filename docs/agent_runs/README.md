# Agent Runs

本目录用于保存每次 `Codex -> Kimi` 自动联动的运行记录。

## 每次运行会留下什么

- `HEAD.txt`
  - 运行前仓库的 `HEAD`
- `status.txt`
  - 运行前工作区状态
- `working.diff`
  - 运行前未提交改动快照
- `handoff.md`
  - 本次交给 `Kimi` 的 handoff
- `prompt.txt`
  - 脚本包装后的严格执行提示词
- `kimi_stdout.txt`
  - `Kimi` 的输出
- `run_summary.json`
  - 本次运行的摘要信息

## 为什么要保留这些文件

- 满足项目中“自动化任务先备份”的规则。
- 便于 `Codex` 在执行后做复审。
- 便于回看某次自动联动到底改了什么、为什么这样改。
