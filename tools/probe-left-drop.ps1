#requires -Version 5.1
<#
  Left-wrist drop probe for the 8092 hardware console (POS_VEL).

  The probe is ONE console job: the arm starts at the piano origin, rises to the
  sweep plane, runs G3<->D3 for each delay, then makes one slow vertical descent
  to the floor and returns. Heights are offsets above the origin, so the plan
  never goes below the plane the arm is already on.

    powershell -ExecutionPolicy Bypass -File tools\probe-left-drop.ps1 -DryRun
    powershell -ExecutionPolicy Bypass -File tools\probe-left-drop.ps1
    powershell -ExecutionPolicy Bypass -File tools\probe-left-drop.ps1 -Delays 0.3,1.0
    powershell -ExecutionPolicy Bypass -File tools\probe-left-drop.ps1 -Journal logs\openarm\monitor\hardware-abc.jsonl

  -DryRun only prints the plan and the clearance check; nothing is sent.
#>
[CmdletBinding()]
param(
    [double[]]$Delays = @(0.15, 0.3, 0.6, 1.0),
    [double]$SweepMM = 22,
    [double]$FloorMM = 6,
    [double]$HoldSeconds = 3,
    [int]$Port = 8092,
    [string]$Journal = '',
    [switch]$Regenerate,
    [switch]$AllowVirtual,
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$python = Join-Path $root 'openarm\.venv\Scripts\python.exe'
$config = Join-Path $root 'configs\openarm_drop_probe.json'
$base = "http://127.0.0.1:$Port"
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$probeDir = Join-Path $root 'logs\openarm\probe'
New-Item -ItemType Directory -Force -Path $probeDir | Out-Null
$runLog = Join-Path $probeDir "$stamp-run.txt"
$inv = [System.Globalization.CultureInfo]::InvariantCulture

function Write-Run([string]$text) {
    Write-Host $text
    Add-Content -Path $runLog -Value $text -Encoding UTF8
}

function New-ClientToken {
    -join (1..32 | ForEach-Object { '{0:x}' -f (Get-Random -Maximum 16) })
}

$client = New-ClientToken
# Host is derived from the URL by .NET and must not be set here.
$headers = @{
    'X-OpenArm-Client' = $client
    'Origin'           = $base
}

function Invoke-Console([string]$path, $body) {
    if ($null -eq $body) {
        return Invoke-RestMethod -Uri "$base$path" -Headers $headers -Method Get -TimeoutSec 20
    }
    $json = $body | ConvertTo-Json -Depth 8 -Compress
    return Invoke-RestMethod -Uri "$base$path" -Headers $headers -Method Post `
        -ContentType 'application/json' -Body $json -TimeoutSec 30
}

# 1. poses (offline, no CAN). Poses are baked from the point table by IK.
if ($Regenerate -or -not (Test-Path $config)) {
    & $python -B 'apps/openarm_piano_drop_steps.py' 'config' --out $config `
        --sweep-mm $SweepMM.ToString($inv) --floor-mm $FloorMM.ToString($inv) `
        --hold-s $HoldSeconds.ToString($inv)
    if ($LASTEXITCODE -ne 0) { throw 'pose generation failed' }
}
$probe = Get-Content -Raw -Encoding UTF8 $config | ConvertFrom-Json
Write-Run ("probe {0}->{1} from {2}@{3:N2} mm  sweep +{4:N1} floor +{5:N1} hold {6:N1}s" -f `
        $probe.point, $probe.goal, $probe.origin, $probe.origin_z_mm, `
        $probe.sweep_mm, $probe.floor_mm, $probe.hold_s)

# 2. clearance check: the same plan, replayed offline, wrist Z per segment.
Write-Run "`n--- clearance (offline replay) ---"
& $python -B 'apps/openarm_piano_drop_steps.py' 'check' --config $config
if ($LASTEXITCODE -ne 0) { throw 'clearance check failed; plan dips below the origin' }

if ($DryRun) {
    Write-Run "`ndry run finished; nothing sent to the console"
    return
}

# 3. console readiness
$status = Invoke-Console '/api/status' $null
if (-not $status.can_prepare) {
    throw "console not ready (can_prepare=false); press Stop in the page or wait for feedback"
}
Write-Run "`nconsole instance $($status.instance)  mode $($status.mode)  drive $($status.drive_mode)"
if ($status.mode -ne 'hardware' -and -not $AllowVirtual) {
    throw "console is in $($status.mode) mode; start hardware console first (or pass -AllowVirtual)"
}
if ($status.drive_mode -ne 'POS_VEL') {
    Write-Run "WARN drive mode is $($status.drive_mode), expected POS_VEL"
}
Write-Run ("delays: " + (($Delays | ForEach-Object { $_.ToString('0.###', $inv) }) -join ' '))

# 4. one job for the whole probe
$job = Invoke-Console '/api/probe/drop' @{ delays = @($Delays) }
$rid = $job.request_id
Write-Run ("job {0}  {1:N1}s  {2} axes" -f $rid, $job.duration_s, $job.target_deg.left.Count)

$deadline = (Get-Date).AddSeconds([double]$job.duration_s + 40)
$state = ''
$last = ''
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Milliseconds 250
    $st = Invoke-Console '/api/status' $null
    $run = $st.run
    if ($null -eq $run) { $state = 'NONE'; break }
    $state = [string]$run.state
    if ($state -ne $last) { Write-Run ("  [{0}] {1}" -f (Get-Date -Format 'HH:mm:ss'), $state); $last = $state }
    if ($state -in @('COMPLETED', 'CANCELLED', 'FAULT', 'STOP_UNCONFIRMED', 'HOLDING_TARGET')) { break }
}

if ($state -notin @('COMPLETED', 'HOLDING_TARGET')) {
    Write-Run "ABORT state=$state"
} else {
    Write-Run "probe finished; the arm is holding the sweep plane"
}

# 5. offline analysis of this job only
if ($Journal) { $journal = $Journal }
else { $journal = Join-Path $root ("logs\openarm\monitor\{0}-{1}.jsonl" -f $status.mode, $status.instance) }
$report = Join-Path $probeDir "$stamp-analysis.json"
Write-Run "`n--- analysis ---"
& $python -B 'apps/openarm_piano_drop_steps.py' 'analyze' --log $journal --config $config `
    --request-ids $rid --json $report
Write-Run "journal $journal"
Write-Run "report  $report"
Write-Run "arms still holding; press Stop in the page to disable"
