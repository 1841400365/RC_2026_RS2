Set-StrictMode -Version Latest

Describe "Codex Kimi Orchestrator" {
    BeforeAll {
        . "$PSScriptRoot\..\lib\CodexKimiOrchestrator.ps1"

        $script:validHandoff = @"
# Kimi Handoff

## Goal

Implement one scoped task only.

## Scope

Only implement the single task described in this handoff.

## Allowed Files

- RC/src/example.c

## Forbidden Files

- RC_2026_RS2.ioc
- Core/Src/main.c

## IOC Sync

Do not modify the .ioc file in this run.

## Validation Commands

- cmake --build --preset Debug --target RC_2026_RS2 -j 12

## Execution Rules

- Do not expand scope.
- If out-of-scope work is required, stop and report it.

## Report Format

- What changed
- What validations ran
- Whether the task is blocked
"@
    }

    It "rejects a handoff missing required headings" {
        $content = @"
# Kimi Handoff

## Goal

test
"@

        $result = Test-CodexKimiHandoffContent -Content $content

        $result.IsValid | Should Be $false
        ($result.MissingHeadings -contains "## Scope") | Should Be $true
        ($result.MissingHeadings -contains "## Validation Commands") | Should Be $true
    }

    It "accepts a complete handoff" {
        $result = Test-CodexKimiHandoffContent -Content $validHandoff

        $result.IsValid | Should Be $true
        $result.MissingHeadings.Count | Should Be 0
    }

    It "builds a prompt that forbids scope expansion" {
        $prompt = New-CodexKimiPrompt -HandoffContent $validHandoff

        $prompt | Should Match "SCOPE_BOUNDARY"
        $prompt | Should Match "DO NOT EXPAND SCOPE"
        $prompt | Should Match "REPORT_ONLY_ACTUAL_RESULTS"
        $prompt.Contains($validHandoff.Trim()) | Should Be $true
    }

    It "creates a timestamped run directory name" {
        $name = New-CodexKimiRunName -Timestamp ([datetime]"2026-04-08 13:00:00") -HandoffPath "E:\project\stm32\TWO\RC_2026_RS2\docs\handoffs\fix-can-task.md"

        $name | Should Be "20260408_130000_fix-can-task"
    }

    It "throws when the handoff content is incomplete" {
        { Assert-CodexKimiHandoffContent -Content "# Kimi Handoff`n`n## Goal`nOnly" } | Should Throw
    }
}
