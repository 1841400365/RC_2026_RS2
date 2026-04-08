Set-StrictMode -Version Latest

function Get-CodexKimiRequiredHeadings {
    return @(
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
}

function Test-CodexKimiHandoffContent {
    param(
        [Parameter(Mandatory = $true)]
        [string]$Content
    )

    $missingHeadings = @(
        Get-CodexKimiRequiredHeadings |
            Where-Object { -not $Content.Contains($_) }
    )

    return [pscustomobject]@{
        IsValid         = ($missingHeadings.Count -eq 0)
        MissingHeadings = $missingHeadings
    }
}

function Assert-CodexKimiHandoffContent {
    param(
        [Parameter(Mandatory = $true)]
        [string]$Content
    )

    $result = Test-CodexKimiHandoffContent -Content $Content
    if (-not $result.IsValid) {
        throw ("handoff 缺少必要章节: " + ($result.MissingHeadings -join ", "))
    }
}

function New-CodexKimiPrompt {
    param(
        [Parameter(Mandatory = $true)]
        [string]$HandoffContent
    )

    return @"
You are Kimi Code CLI acting only as the implementation executor for this repository.

SCOPE_BOUNDARY: DO NOT EXPAND SCOPE.
SCOPE_BOUNDARY: DO NOT MODIFY ANY FILE OUTSIDE THE AUTHORIZED FILE LIST.
SCOPE_BOUNDARY: IF OUT-OF-SCOPE WORK IS REQUIRED, STOP IMMEDIATELY AND REPORT THE BLOCKER.
REPORT_ONLY_ACTUAL_RESULTS.

Rules:
1. Execute only the task described in the handoff.
2. Do not invent follow-up refactors.
3. Do not change .ioc unless the handoff explicitly allows it.
4. Run the validation commands exactly as written when possible.
5. If a command cannot run, report the reason directly.
6. Final report must only include actual edits, validations, blockers, and risks.

Handoff begins below.

$HandoffContent
"@
}

function New-CodexKimiRunName {
    param(
        [Parameter(Mandatory = $true)]
        [datetime]$Timestamp,
        [Parameter(Mandatory = $true)]
        [string]$HandoffPath
    )

    $slug = [System.IO.Path]::GetFileNameWithoutExtension($HandoffPath).ToLowerInvariant()
    $slug = ($slug -replace '[^a-z0-9]+', '-').Trim('-')
    if ([string]::IsNullOrWhiteSpace($slug)) {
        $slug = "handoff"
    }

    return "{0}_{1}" -f $Timestamp.ToString("yyyyMMdd_HHmmss"), $slug
}
