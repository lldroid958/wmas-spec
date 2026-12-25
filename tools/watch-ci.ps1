param(
    [Parameter(Mandatory)][ValidateRange(1,2147483647)][int]$Pr,
    [ValidateRange(1,1440)][int]$TimeoutMinutes = 120
)
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')
$null = New-Item -ItemType Directory -Force build
$log = Join-Path $PWD "build/ci-$Pr-$PID.log"
$clock = [Diagnostics.Stopwatch]::StartNew()
$limit = 60 * $TimeoutMinutes
$head = $null
$env:GH_PROMPT_DISABLED = '1'
$env:GH_HTTP_TIMEOUT = '30'
while ($clock.Elapsed.TotalSeconds -lt $limit) {
    $start = $clock.Elapsed.TotalSeconds
    # Windows PowerShell maps native stderr (including gh hints) to error records.
    $ErrorActionPreference = 'Continue'
    $raw = gh pr view $Pr --json headRefOid,state,statusCheckRollup 2>> $log
    $code = $LASTEXITCODE
    $ErrorActionPreference = 'Stop'
    Add-Content -Path $log -Value @((Get-Date -Format o), ($raw -join "`n")) -Encoding utf8
    if ($code -ne 0) { throw "gh failed ($code). See $log" }
    try { $view = ($raw -join "`n") | ConvertFrom-Json }
    catch { throw "Invalid gh response. See $log" }
    if (!$view.headRefOid -or $view.state -ne 'OPEN' -or ($head -and $head -ne $view.headRefOid)) {
        throw "PR closed, invalid or revision changed. See $log"
    }
    $head = $view.headRefOid
    $waiting = !$view.statusCheckRollup
    $skips = @()
    $issues = @()
    foreach ($check in $view.statusCheckRollup) {
        $name = if ($check.name) { $check.name } else { $check.context }
        $result = if ($check.conclusion) { $check.conclusion } elseif ($check.status) { $check.status } else { $check.state }
        if ($result -eq 'SUCCESS') { continue }
        if ($result -eq 'SKIPPED') { $skips += $name; continue }
        if ($result -in 'PENDING','IN_PROGRESS','QUEUED','REQUESTED','WAITING','EXPECTED') {
            $waiting = $true
            continue
        }
        $issues += "$name $result $($check.detailsUrl) $($check.targetUrl)"
    }
    if ($issues.Count) {
        Write-Output "PR #$Pr $head needs investigation. See $log"
        $issues
        exit 1
    }
    if (!$waiting) {
        Write-Output "PR #$Pr $head complete. See $log"
        foreach ($name in $skips) { Write-Output "Review skip: $name" }
        exit 0
    }
    $period = if ($start -lt 180) { 60 } else { 180 }
    $next = [Math]::Min([double]$limit, $start + $period)
    $delay = $next - $clock.Elapsed.TotalSeconds
    if ($delay -gt 0) { Start-Sleep -Milliseconds ([Math]::Ceiling(1000 * $delay)) }
}
Write-Output "PR #$Pr timed out. See $log"
exit 124
