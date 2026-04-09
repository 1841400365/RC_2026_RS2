param(
    [switch]$NoWrite
)

$ErrorActionPreference = "Stop"

function New-Utf8NoBomEncoding {
    return New-Object System.Text.UTF8Encoding($false)
}

function Read-Utf8File {
    param([string]$Path)
    return [System.IO.File]::ReadAllText($Path, (New-Utf8NoBomEncoding))
}

function Write-Utf8File {
    param(
        [string]$Path,
        [string]$Content
    )
    [System.IO.File]::WriteAllText($Path, $Content, (New-Utf8NoBomEncoding))
}

function Join-Name {
    param([int[]]$Codes)
    return (-join ($Codes | ForEach-Object { [char]$_ }))
}

function Test-FileContains {
    param(
        [string]$Path,
        [string]$Pattern
    )

    if (-not (Test-Path $Path)) {
        return $false
    }

    $content = Read-Utf8File -Path $Path
    return $content.Contains($Pattern)
}

function Test-FileMatches {
    param(
        [string]$Path,
        [string]$Pattern
    )

    if (-not (Test-Path $Path)) {
        return $false
    }

    $content = Read-Utf8File -Path $Path
    return $content -match $Pattern
}

function Test-MainCallsCanInit {
    param([string]$Path)

    if (-not (Test-Path $Path)) {
        return $false
    }

    $content = Read-Utf8File -Path $Path
    return $content.Contains("MX_CAN1_Init();") -or $content.Contains("MX_CAN_Init();")
}

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$projectRoot = Split-Path -Parent $scriptDir
$docsRoot = Join-Path $projectRoot "docs"

$todoName = (Join-Name @(39033,30446,24453,21150)) + ".md"
$planName = (Join-Name @(39033,30446,35268,21010)) + ".md"
$reportName = (Join-Name @(39033,30446,21551,21160,26816,26597,25253,21578)) + ".md"
$codexGuideName = Join-Name @(67,111,100,101,120,21327,20316,25552,25928,25351,21335,46,109,100)
$codexPromptJuniorName = Join-Name @(67,111,100,101,120,26032,25163,25552,38382,27169,26495,46,109,100)
$codexPromptSeniorName = Join-Name @(67,111,100,101,120,39640,25163,25552,38382,27169,26495,46,109,100)
$memoryName = Join-Name @(39033,30446,35760,24518,46,109,100)

$projectName = "RC_2026_RS2"
$iocFileName = "$projectName.ioc"
$elfPath = Join-Path $projectRoot "build\Debug\$projectName.elf"

$paths = @{
    Agents = Join-Path $projectRoot "AGENTS.md"
    CodexGuide = Join-Path $docsRoot $codexGuideName
    CodexPromptJunior = Join-Path $docsRoot $codexPromptJuniorName
    CodexPromptSenior = Join-Path $docsRoot $codexPromptSeniorName
    Gemini = Join-Path $projectRoot "GEMINI.md"
    Todo = Join-Path $docsRoot $todoName
    Memory = Join-Path $docsRoot $memoryName
    Plan = Join-Path $docsRoot $planName
    Ioc = Join-Path $projectRoot $iocFileName
    CMake = Join-Path $projectRoot "CMakeLists.txt"
    Presets = Join-Path $projectRoot "CMakePresets.json"
    MainC = Join-Path $projectRoot "Core\Src\main.c"
    HalConf = Join-Path $projectRoot "Core\Inc\stm32f4xx_hal_conf.h"
    CanH = Join-Path $projectRoot "Core\Inc\can.h"
    CanC = Join-Path $projectRoot "Core\Src\can.c"
    RsDir = Join-Path $projectRoot "RS"
    RsHeader = Join-Path $projectRoot "RS\Robstride.h"
    RsSource = Join-Path $projectRoot "RS\Robstride01.cpp"
    Config = Join-Path $projectRoot "config\F4.cfg"
    Workspace = Join-Path $projectRoot ".idea\workspace.xml"
    Report = Join-Path $docsRoot $reportName
}

$checks = @(
    @{ Name = "AGENTS.md exists"; Done = Test-Path $paths.Agents },
    @{ Name = "Codex efficiency guide exists"; Done = Test-Path $paths.CodexGuide },
    @{ Name = "Codex junior prompt template exists"; Done = Test-Path $paths.CodexPromptJunior },
    @{ Name = "Codex senior prompt template exists"; Done = Test-Path $paths.CodexPromptSenior },
    @{ Name = "GEMINI.md exists"; Done = Test-Path $paths.Gemini },
    @{ Name = "Project memory file exists"; Done = Test-Path $paths.Memory },
    @{ Name = "Todo file exists"; Done = Test-Path $paths.Todo },
    @{ Name = "Plan file exists"; Done = Test-Path $paths.Plan },
    @{ Name = "IOC file exists"; Done = Test-Path $paths.Ioc },
    @{ Name = "OpenOCD config exists"; Done = Test-Path $paths.Config },
    @{ Name = "CMake target name matches project"; Done = Test-FileContains -Path $paths.CMake -Pattern "set(CMAKE_PROJECT_NAME $projectName)" },
    @{ Name = "CMake preset Debug exists"; Done = Test-FileContains -Path $paths.Presets -Pattern '"name": "Debug"' },
    @{ Name = "RS directory exists"; Done = Test-Path $paths.RsDir },
    @{ Name = "RS header exists"; Done = Test-Path $paths.RsHeader },
    @{ Name = "RS source exists"; Done = Test-Path $paths.RsSource },
    @{ Name = "CMake can build CXX"; Done = (Test-FileContains -Path $paths.CMake -Pattern "enable_language(C CXX ASM)") -or (Test-FileMatches -Path $paths.CMake -Pattern '(?m)^\s*project\s*\([^)]*\)\s*$') -or (Test-FileMatches -Path $paths.CMake -Pattern '(?m)^\s*set\s*\(\s*CMAKE_CXX_STANDARD\s+\d+') },
    @{ Name = "CMake includes RS source"; Done = Test-FileContains -Path $paths.CMake -Pattern "RS/Robstride01.cpp" },
    @{ Name = "CMake includes RS headers"; Done = Test-FileMatches -Path $paths.CMake -Pattern '(?ms)target_include_directories\s*\([^)]*\bRS\b' },
    @{ Name = "can.h exists"; Done = Test-Path $paths.CanH },
    @{ Name = "can.c exists"; Done = Test-Path $paths.CanC },
    @{ Name = "HAL CAN enabled"; Done = Test-FileContains -Path $paths.HalConf -Pattern "#define HAL_CAN_MODULE_ENABLED" },
    @{ Name = "main.c calls CAN init entry"; Done = Test-MainCallsCanInit -Path $paths.MainC }
)

$skillA = Join-Path $projectRoot "skills\clion-cubemx-stlink-stm32\references\commands.json"
$skillB = Join-Path $projectRoot "skills\stlink-only-openocd-stm32\references\commands.json"
$skillsAligned = $false
if ((Test-Path $skillA) -and (Test-Path $skillB)) {
    $a = Read-Utf8File -Path $skillA
    $b = Read-Utf8File -Path $skillB
    $skillsAligned = $a.Contains($projectName) -and $b.Contains($projectName) -and $a.Contains("config/F4.cfg") -and $b.Contains("config/F4.cfg")
}

$buildDebug = Join-Path $projectRoot "build\Debug"
$singleBuildDir = Test-Path $buildDebug
$elfBuilt = Test-Path $elfPath

$workspaceContent = ""
if (Test-Path $paths.Workspace) {
    $workspaceContent = Read-Utf8File -Path $paths.Workspace
}

$workspaceOpenOcdOk = $false
$workspaceTargetOk = $false

if ($workspaceContent.Length -gt 0) {
    $workspaceOpenOcdOk = $workspaceContent.Contains("config\F4.cfg") -or $workspaceContent.Contains("config/F4.cfg")
    $workspaceTargetOk = $workspaceContent.Contains("TARGET_NAME=""$projectName""") -or $workspaceContent.Contains($projectName)
}

$checks += @(
    @{ Name = "workspace.xml exists"; Done = Test-Path $paths.Workspace },
    @{ Name = "CLion OpenOCD path looks aligned"; Done = $workspaceOpenOcdOk },
    @{ Name = "CLion target mentions current project"; Done = $workspaceTargetOk },
    @{ Name = "Debug build directory exists"; Done = $singleBuildDir },
    @{ Name = "ELF exists in build/Debug"; Done = $elfBuilt },
    @{ Name = "Project skills are aligned"; Done = $skillsAligned }
)

if (Test-Path $paths.Todo) {
    $todoContent = Read-Utf8File -Path $paths.Todo
    $todoLines = $todoContent -split "`r?`n"

    for ($i = 0; $i -lt $todoLines.Count; $i++) {
        $line = $todoLines[$i]
        if ($line -match '^- \[( |x)\] (.+)$') {
            $taskText = $Matches[2]
            $done = $null

            if (($taskText -like "*$projectName.ioc*") -and ($taskText -like "*CAN*")) {
                $done = (Test-Path $paths.Ioc) -and (Test-Path $paths.CanH) -and (Test-Path $paths.CanC) -and (Test-MainCallsCanInit -Path $paths.MainC)
            }
            elseif (($taskText -like "*RS*") -and ($taskText -like "*头文件*")) {
                $done = (Test-Path $paths.RsHeader) -and (Test-Path $paths.RsSource) -and (Test-FileContains -Path $paths.CMake -Pattern "RS/Robstride01.cpp")
            }
            elseif (($taskText -like "*can.h*") -and ($taskText -like "*can.c*")) {
                $done = (Test-Path $paths.CanH) -and (Test-Path $paths.CanC)
            }
            elseif (($taskText -like "*stm32f4xx_hal_conf.h*") -and ($taskText -like "*HAL*")) {
                $done = Test-FileContains -Path $paths.HalConf -Pattern "#define HAL_CAN_MODULE_ENABLED"
            }
            elseif ($taskText -like "*MX_CAN_Init()*") {
                $done = Test-MainCallsCanInit -Path $paths.MainC
            }
            elseif (($taskText -like "*C++/C*") -or ($taskText -like "*Robstride01.cpp*")) {
                $done = ((Test-FileContains -Path $paths.CMake -Pattern "enable_language(C CXX ASM)") -or (Test-FileMatches -Path $paths.CMake -Pattern '(?m)^\s*project\s*\([^)]*\)\s*$') -or (Test-FileMatches -Path $paths.CMake -Pattern '(?m)^\s*set\s*\(\s*CMAKE_CXX_STANDARD\s+\d+')) -and (Test-FileContains -Path $paths.CMake -Pattern "RS/Robstride01.cpp")
            }
            elseif (($taskText -like "*CLion*") -or ($taskText -like "*OpenOCD*")) {
                $done = (Test-Path $paths.Config) -and $workspaceOpenOcdOk
            }
            elseif ($taskText -like "*skill*") {
                $done = $skillsAligned
            }

            if ($null -ne $done) {
                if ($done) {
                    $todoLines[$i] = "- [x] $taskText"
                } else {
                    $todoLines[$i] = "- [ ] $taskText"
                }
            }
        }
    }

    $updatedTodo = ($todoLines -join "`r`n")
    if (-not $NoWrite) {
        Write-Utf8File -Path $paths.Todo -Content $updatedTodo
    }
}

$report = @()
$report += "# Project Start Check Report"
$report += ""
$report += "- Time: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
$report += "- Root: $projectRoot"
$report += "- Write mode: $(if ($NoWrite) { 'No (check only)' } else { 'Yes' })"
$report += ""
$report += "## Checks"
$report += ""
foreach ($check in $checks) {
    $mark = if ($check.Done) { "[x]" } else { "[ ]" }
    $report += "- $mark $($check.Name)"
}
$report += ""
$report += "## Notes"
$report += ""
$report += "- This script only auto-checks tasks that can be verified from files and configuration."
$report += "- Hardware bring-up, control performance, gait quality, and competition readiness still require manual confirmation."

$reportText = $report -join "`r`n"

if (-not $NoWrite) {
    Write-Utf8File -Path $paths.Report -Content $reportText
}

Write-Output $reportText
