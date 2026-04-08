param(
    [Parameter(Mandatory = $true)]
    [string]$HandoffFile,
    [string]$WorkspaceRoot,
    [string]$RunsRoot,
    [string]$KimiCommand = "kimi",
    [string]$Model,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

function New-Utf8NoBomEncoding {
    return New-Object System.Text.UTF8Encoding($false)
}

function Read-Utf8File {
    param(
        [Parameter(Mandatory = $true)]
        [string]$Path
    )

    return [System.IO.File]::ReadAllText($Path, (New-Utf8NoBomEncoding))
}

function Write-Utf8File {
    param(
        [Parameter(Mandatory = $true)]
        [string]$Path,
        [Parameter(Mandatory = $true)]
        [string]$Content
    )

    [System.IO.File]::WriteAllText($Path, $Content, (New-Utf8NoBomEncoding))
}

function Invoke-GitCapture {
    param(
        [Parameter(Mandatory = $true)]
        [string[]]$Arguments
    )

    $gitCommand = (Get-Command git -ErrorAction Stop | Select-Object -ExpandProperty Source)
    $stdoutPath = [System.IO.Path]::GetTempFileName()
    $stderrPath = [System.IO.Path]::GetTempFileName()
    try {
        $process = Start-Process -FilePath $gitCommand `
            -ArgumentList (@("-C", $resolvedWorkspaceRoot) + $Arguments) `
            -Wait `
            -NoNewWindow `
            -PassThru `
            -RedirectStandardOutput $stdoutPath `
            -RedirectStandardError $stderrPath

        $output = [System.IO.File]::ReadAllText($stdoutPath, (New-Utf8NoBomEncoding)).TrimEnd()
        $stderr = [System.IO.File]::ReadAllText($stderrPath, (New-Utf8NoBomEncoding)).TrimEnd()

        if ($process.ExitCode -ne 0) {
            $message = "git command failed: git -C `"$resolvedWorkspaceRoot`" " + ($Arguments -join " ")
            if ($stderr) {
                $message += "`n$stderr"
            }

            throw $message
        }

        return $output
    }
    finally {
        Remove-Item -LiteralPath $stdoutPath -Force -ErrorAction SilentlyContinue
        Remove-Item -LiteralPath $stderrPath -Force -ErrorAction SilentlyContinue
    }
}

if (-not $WorkspaceRoot) {
    $WorkspaceRoot = Split-Path -Parent $PSScriptRoot
}

if (-not $RunsRoot) {
    $RunsRoot = Join-Path $WorkspaceRoot "docs\agent_runs"
}

$resolvedWorkspaceRoot = (Resolve-Path $WorkspaceRoot).Path
$resolvedHandoff = (Resolve-Path $HandoffFile).Path
$resolvedRunsRoot = $RunsRoot
if (Test-Path $RunsRoot) {
    $resolvedRunsRoot = (Resolve-Path $RunsRoot).Path
}

. (Join-Path $PSScriptRoot "lib\CodexKimiOrchestrator.ps1")

$handoffContent = Read-Utf8File -Path $resolvedHandoff
Assert-CodexKimiHandoffContent -Content $handoffContent

New-Item -ItemType Directory -Path $resolvedRunsRoot -Force | Out-Null

$runName = New-CodexKimiRunName -Timestamp (Get-Date) -HandoffPath $resolvedHandoff
$runDir = Join-Path $resolvedRunsRoot $runName
New-Item -ItemType Directory -Path $runDir -Force | Out-Null

$prompt = New-CodexKimiPrompt -HandoffContent $handoffContent

Write-Utf8File -Path (Join-Path $runDir "handoff.md") -Content $handoffContent
Write-Utf8File -Path (Join-Path $runDir "prompt.txt") -Content $prompt
Write-Utf8File -Path (Join-Path $runDir "HEAD.txt") -Content (Invoke-GitCapture -Arguments @("rev-parse", "HEAD"))
Write-Utf8File -Path (Join-Path $runDir "status.txt") -Content (Invoke-GitCapture -Arguments @("status", "--short", "--branch"))
Write-Utf8File -Path (Join-Path $runDir "working.diff") -Content (Invoke-GitCapture -Arguments @("diff"))

$resolvedKimiCommand = ""
$kimiArgs = @()
$kimiOutput = ""
$kimiExitCode = 0

if ($DryRun) {
    $kimiOutput = "DRY RUN: kimi was not executed. Handoff, prompt, and git snapshot files were generated."
    Write-Utf8File -Path (Join-Path $runDir "kimi_stdout.txt") -Content $kimiOutput
}
else {
    $resolvedKimiCommand = (Get-Command $KimiCommand -ErrorAction Stop | Select-Object -ExpandProperty Source)
    $kimiArgs = @("--print", "--final-message", "--input-format", "text", "-w", $resolvedWorkspaceRoot)
    if ($Model) {
        $kimiArgs += @("-m", $Model)
    }

    $kimiOutput = ($prompt | & $resolvedKimiCommand @kimiArgs 2>&1 | Out-String).TrimEnd()
    $kimiExitCode = $LASTEXITCODE
    Write-Utf8File -Path (Join-Path $runDir "kimi_stdout.txt") -Content $kimiOutput

    if ($kimiExitCode -ne 0) {
        throw ("kimi command failed with exit code: $kimiExitCode")
    }
}

$summary = [pscustomobject]@{
    handoffFile      = $resolvedHandoff
    workspaceRoot    = $resolvedWorkspaceRoot
    runDir           = $runDir
    dryRun           = [bool]$DryRun
    kimiCommand      = $resolvedKimiCommand
    kimiArgs         = $kimiArgs
    kimiExitCode     = $kimiExitCode
    generatedAt      = (Get-Date).ToString("yyyy-MM-dd HH:mm:ss")
    backupFiles      = @("HEAD.txt", "status.txt", "working.diff", "handoff.md", "prompt.txt", "kimi_stdout.txt")
}

Write-Utf8File -Path (Join-Path $runDir "run_summary.json") -Content ($summary | ConvertTo-Json -Depth 4)

Write-Output "Run directory: $runDir"
if ($DryRun) {
    Write-Output "DryRun: kimi not executed."
}
else {
    Write-Output "Kimi command: $resolvedKimiCommand"
}
