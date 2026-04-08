# Codex Kimi Orchestration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在仓库内落地一套受控的 `Codex -> Kimi` 自动联动脚本、模板、文档和基础测试。

**Architecture:** 通过一个可测试的 PowerShell 辅助脚本承载纯逻辑，一个命令入口脚本负责备份与调用 `kimi`，再配套 handoff 模板、指南文档和运行记录目录。所有执行都以 handoff 为唯一输入边界。

**Tech Stack:** PowerShell 5, Pester, Git, Kimi Code CLI, Markdown

---

### Task 1: 写出失败测试并固定纯逻辑接口

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\scripts\lib\CodexKimiOrchestrator.ps1`

- [ ] **Step 1: 写失败测试，约束 handoff 校验和 prompt 拼装行为**

```powershell
Describe "Codex Kimi Orchestrator" {
    BeforeAll {
        . "$PSScriptRoot\..\lib\CodexKimiOrchestrator.ps1"
    }

    It "rejects a handoff missing required headings" {
        $content = @"
# Kimi Handoff

## Goal
test
"@

        $result = Test-CodexKimiHandoffContent -Content $content

        $result.IsValid | Should Be $false
        $result.MissingHeadings | Should Contain "## Scope"
    }

    It "builds a prompt that forbids scope expansion" {
        $prompt = New-CodexKimiPrompt -HandoffContent "# Kimi Handoff`n`n## Goal`nTest"

        $prompt | Should Match "不允许扩 scope"
        $prompt | Should Match "如果必须越界才能完成"
    }
}
```

- [ ] **Step 2: 运行测试，确认按预期失败**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
```

Expected: FAIL，提示找不到 `Test-CodexKimiHandoffContent` 或 `New-CodexKimiPrompt`

- [ ] **Step 3: 实现最小辅助函数**

```powershell
function Test-CodexKimiHandoffContent {
    param([string]$Content)

    $required = @(
        "# Kimi Handoff",
        "## Goal",
        "## Scope",
        "## Allowed Files",
        "## Forbidden Files",
        "## IOC Sync",
        "## Validation Commands",
        "## Execution Rules",
        "## Report Format"
    )

    $missing = @($required | Where-Object { -not $Content.Contains($_) })

    [pscustomobject]@{
        IsValid         = ($missing.Count -eq 0)
        MissingHeadings = $missing
    }
}

function New-CodexKimiPrompt {
    param([string]$HandoffContent)

    return @"
你是本仓库的实现执行器。
不允许扩 scope。
如果必须越界才能完成任务，立即停止并汇报。

$HandoffContent
"@
}
```

- [ ] **Step 4: 再次运行测试，确认转绿**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
```

Expected: PASS

### Task 2: 实现运行目录和命令入口

**Files:**
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\scripts\lib\CodexKimiOrchestrator.ps1`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\scripts\codex_kimi_handoff.ps1`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1`

- [ ] **Step 1: 增加失败测试，固定运行目录命名和 handoff 校验报错**

```powershell
It "creates a timestamped run directory name" {
    $name = New-CodexKimiRunName -Timestamp ([datetime]"2026-04-08 13:00:00") -HandoffPath "E:\project\stm32\TWO\RC_2026_RS2\docs\handoffs\fix-can.md"

    $name | Should Be "20260408_130000_fix-can"
}

It "throws when the handoff content is incomplete" {
    { Assert-CodexKimiHandoffContent -Content "# Kimi Handoff`n`n## Goal`nOnly" } | Should Throw
}
```

- [ ] **Step 2: 运行测试，确认失败原因正确**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
```

Expected: FAIL，提示找不到 `New-CodexKimiRunName` 或 `Assert-CodexKimiHandoffContent`

- [ ] **Step 3: 实现最小运行目录逻辑和主入口**

```powershell
function New-CodexKimiRunName {
    param(
        [datetime]$Timestamp,
        [string]$HandoffPath
    )

    $slug = [System.IO.Path]::GetFileNameWithoutExtension($HandoffPath).ToLowerInvariant()
    $slug = ($slug -replace '[^a-z0-9]+', '-').Trim('-')
    if ([string]::IsNullOrWhiteSpace($slug)) {
        $slug = "handoff"
    }

    return "{0}_{1}" -f $Timestamp.ToString("yyyyMMdd_HHmmss"), $slug
}

function Assert-CodexKimiHandoffContent {
    param([string]$Content)

    $result = Test-CodexKimiHandoffContent -Content $Content
    if (-not $result.IsValid) {
        throw ("handoff 缺少必要章节: " + ($result.MissingHeadings -join ", "))
    }
}
```

```powershell
param(
    [Parameter(Mandatory = $true)]
    [string]$HandoffFile
)

. "$PSScriptRoot\lib\CodexKimiOrchestrator.ps1"

$content = [System.IO.File]::ReadAllText($HandoffFile, [System.Text.UTF8Encoding]::new($false))
Assert-CodexKimiHandoffContent -Content $content
```

- [ ] **Step 4: 运行测试，确认通过**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
```

Expected: PASS

### Task 3: 补齐备份、`kimi` 调用和运行记录

**Files:**
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\scripts\codex_kimi_handoff.ps1`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\scripts\lib\CodexKimiOrchestrator.ps1`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1`

- [ ] **Step 1: 增加失败测试，固定严格 prompt 和输出元数据**

```powershell
It "includes report requirements in the prompt" {
    $prompt = New-CodexKimiPrompt -HandoffContent $validHandoff

    $prompt | Should Match "只汇报实际执行结果"
    $prompt | Should Match "如果必须越界才能完成任务"
}
```

- [ ] **Step 2: 运行测试，确认失败**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
```

Expected: FAIL，提示 prompt 文本不完整

- [ ] **Step 3: 在主入口中加入备份、记录和 `kimi` 调用**

```powershell
$runName = New-CodexKimiRunName -Timestamp (Get-Date) -HandoffPath $resolvedHandoff
$runDir = Join-Path $RunsRoot $runName
New-Item -ItemType Directory -Path $runDir -Force | Out-Null

git rev-parse HEAD | Out-File -FilePath (Join-Path $runDir "HEAD.txt") -Encoding utf8
git status --short --branch | Out-File -FilePath (Join-Path $runDir "status.txt") -Encoding utf8
git diff | Out-File -FilePath (Join-Path $runDir "working.diff") -Encoding utf8

$content | Out-File -FilePath (Join-Path $runDir "handoff.md") -Encoding utf8
$prompt = New-CodexKimiPrompt -HandoffContent $content
$prompt | Out-File -FilePath (Join-Path $runDir "prompt.txt") -Encoding utf8

$output = $prompt | & kimi --print --final-message --input-format text -w $WorkspaceRoot 2>&1 | Out-String
$output | Out-File -FilePath (Join-Path $runDir "kimi_stdout.txt") -Encoding utf8
```

- [ ] **Step 4: 运行测试并手工做一次 `-WhatIf` / `-DryRun` 验证**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
powershell -ExecutionPolicy Bypass -File "E:\project\stm32\TWO\RC_2026_RS2\scripts\codex_kimi_handoff.ps1" -HandoffFile "E:\project\stm32\TWO\RC_2026_RS2\docs\kimi_handoff_template.md" -DryRun
```

Expected: Pester PASS，且 DryRun 仅创建运行记录目录和 prompt 文件，不真正调用 `kimi`

### Task 4: 写用户文档并接入现有文档结构

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\docs\Codex-Kimi自动联动指南.md`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\docs\kimi_handoff_template.md`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\docs\agent_runs\README.md`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\docs\README.md`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\docs\项目待办.md`

- [ ] **Step 1: 写文档内容前先明确目录职责**

```text
指南文档：告诉用户怎么用
handoff 模板：告诉 Codex 每次该怎么写边界
agent_runs README：告诉用户每次运行目录里会有什么
```

- [ ] **Step 2: 更新文档和待办**

Run:
```powershell
git diff -- "E:\project\stm32\TWO\RC_2026_RS2\docs"
```

Expected: 能看到新增的指南、模板、README 和待办项状态变化

- [ ] **Step 3: 运行最终验证**

Run:
```powershell
Invoke-Pester -Script "E:\project\stm32\TWO\RC_2026_RS2\scripts\tests\CodexKimiOrchestrator.Tests.ps1" -EnableExit
git status --short
```

Expected: 测试通过，变更范围只落在 `docs/`、`scripts/` 和运行记录目录
