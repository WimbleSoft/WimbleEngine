# The Chaos comparison of the physics: the same scene files in both engines, the same judge. Rules:
# docs/physics-details.md, "Chaos". tools/build.ps1 -Preset release must have run first. Downloads nothing and does not
# change the engine folder.
#   -Only 'S1-*', 'S3-chaos-*': a part of the sweep. Names are S1-wimble-<substeps>, S1-chaos-<iterations>-<partition>
#     and with motion checks S1-chaos-8-0-ccd2, S1-chaos-8-0-macd
#   -Quick: one setting per engine and one round in Unreal, only shows that the chain works
param(
    [string]$Engine = 'D:\Epic Games\UE_5.9',
    [string[]]$Only = '*',
    [switch]$SkipBuild,
    [switch]$Quick
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$work = Join-Path $root 'build\unreal'
$project = Join-Path $work 'project'
$runs = Join-Path $work 'physics'
$wimble = Join-Path $root 'build\release\wimble_bench.exe'
$judge = Join-Path $root 'build\release\wimble_physics_judge.exe'
$unreal = Join-Path $work 'package\Windows\CrowdBench\Binaries\Win64\CrowdBench-Win64-Shipping.exe'
$inv = [Globalization.CultureInfo]::InvariantCulture
$allCores = [Diagnostics.Process]::GetCurrentProcess().ProcessorAffinity
$threads = 7
$coreMask = 0x1555 # the first 7 physical cores of the first L3 group. In Unreal RunPhysics picks the same ones
$busy = 0

. "$PSScriptRoot\common.ps1"
. "$PSScriptRoot\physics_report.ps1"

# Runs one setting and passes it through the judge. The returned row has all of the judge's measures.
function Invoke-Case($Case, [int]$Rounds, [int]$Pace, [string]$Phase, [string]$Role) {
    $scene = Join-Path $runs "$($Case.scene).scene"
    $base = Join-Path $runs "$($Case.name)-$Phase"
    Remove-Item "$base.record", "$base.record.json", "$base.judge.json" -ErrorAction SilentlyContinue
    if ($Case.engine -eq 'wimble') {
        $exe = $wimble
        # The round count is fixed in the program, 5.
        $list = @('--physics-run', '--scene', "`"$scene`"", '--threads', $threads, '--substeps', $Case.level, '--out', "`"$base.record`"")
        if ($Pace) { $list += '--pace', $Pace }
    } else {
        $exe = $unreal
        $list = @('-bench=physics', "-scene=`"$scene`"", "-out=`"$base.record`"", "-threads=$threads", "-iterations=$($Case.level)",
            '-velocity=2', '-projection=1', "-partition=$($Case.partition)", "-ccd=$($Case.ccd)", "-rounds=$Rounds", "-pace=$Pace",
            '-nullrhi', '-nosound', '-unattended', '-nosplash')
        if ($Case.macd) { $list += '-macd' }
    }
    Wait-QuietCpu
    # wimble places itself inside the given mask. Unreal sets its own mask.
    $self = [Diagnostics.Process]::GetCurrentProcess()
    if ($Case.engine -eq 'wimble') { $self.ProcessorAffinity = [IntPtr]$coreMask }
    try {
        $p = Start-Process -FilePath $exe -ArgumentList $list -PassThru -NoNewWindow -RedirectStandardOutput "$base.out.txt" -RedirectStandardError "$base.err.txt"
    } finally { $self.ProcessorAffinity = $allCores }
    $null = $p.Handle
    if (-not $p.WaitForExit(1800000)) { $p.Kill(); throw "Timeout: $base" }
    $side = $null
    if (Test-Path "$base.record.json") { $side = [IO.File]::ReadAllText("$base.record.json") | ConvertFrom-Json }
    if ($p.ExitCode) { throw "Exit code $($p.ExitCode): $base $(if ($side) { $side.error })" }
    if ($Case.engine -eq 'chaos' -and -not $side.shipping) { throw 'Not a shipping build.' }

    $p = Start-Process -FilePath $judge -ArgumentList '--scene', "`"$scene`"", '--out', "`"$base.judge.json`"", "`"$base.record`"" `
        -PassThru -NoNewWindow -Wait -RedirectStandardError "$base.judge.txt"
    if ($p.ExitCode) { throw "The judge could not read the record: $base.judge.txt" }
    $result = @(([IO.File]::ReadAllText("$base.judge.json") | ConvertFrom-Json).records)[0]
    if ($Phase -eq 'sweep') { Remove-Item "$base.record" }
    # An old package would silently skip the new options.
    if ($Case.engine -eq 'chaos' -and $result.settings -notlike "*ccd=$($Case.ccd) macd=$([int]$Case.macd) *") {
        throw "The record was written with another setting ($($result.settings)): $base"
    }

    $row = [ordered]@{ name = $Case.name; scene = $Case.scene; phase = $Phase; role = $Role }
    foreach ($property in $result.PSObject.Properties) {
        if ($property.Name -ne 'file') { $row[$property.Name] = $property.Value }
    }
    # Only for Chaos: taking the result to the game side is not in the time, and the rounds may not match bit for bit.
    $row.update_ms = $side.update_ms
    $row.first_step_ms = $side.first_step_ms
    $row.rounds_identical = $side.rounds_identical
    $row = [pscustomobject]$row
    Write-Host (Format-Row $row)
    return $row
}

function Format-Number($Value, [string]$Format) {
    if ($null -eq $Value) { return '-' }
    return ([double]$Value).ToString($Format, $inv)
}

function Format-Row($Row) {
    return [string]::Format($inv, '{0,-19} {1,-7} {2,8} {3,8} {4,8} | {5,7} {6,7} {7,7} {8,7} {9,7} {10,7} {11,5} {12}', $Row.name, $Row.phase,
        (Format-Number $Row.mean_ms 'n3'), (Format-Number $Row.slowest_1_percent_ms 'n3'), (Format-Number $Row.worst_ms 'n3'),
        (Format-Number $Row.penetration_p99_mm 'n2'), (Format-Number $Row.penetration_max_mm 'n2'), (Format-Number $Row.drift_max_mm 'n2'),
        (Format-Number $Row.joint_gap_p99_mm 'n2'), (Format-Number $Row.joint_gap_max_mm 'n2'), (Format-Number $Row.median_speed_m_s 'n4'),
        $Row.fallen_bodies, $(if ($Row.passed) { 'passed' } else { 'FAILED' }))
}

function Write-Header {
    Write-Host ([string]::Format('{0,-19} {1,-7} {2,8} {3,8} {4,8} | {5,7} {6,7} {7,7} {8,7} {9,7} {10,7} {11,5}', 'setting', 'phase', 'mean ms', 'slow 1%',
        'worst', 'ov.99%', 'ov.max', 'drift', 'jt.99%', 'jt.max', 'speed', 'fell'))
}

$cases = @(Get-Cases $Quick | Where-Object { $name = $_.name; @($Only | Where-Object { $name -like $_ }).Count -gt 0 })
if (-not $cases.Count) { throw "No setting matches the selection: $Only" }

if (-not $SkipBuild) { Build-Project }
$null = New-Item -ItemType Directory -Force -Path $runs
& $wimble --physics-scenes $runs
if ($LASTEXITCODE) { throw 'The scenes could not be written.' }
$load = Measure-CpuLoad

Write-Header
$sweep = @(foreach ($case in $cases) { Invoke-Case $case 1 0 'sweep' })

$finals = @()
$finalRounds = $(if ($Quick) { 1 } else { 5 })
foreach ($group in $sweep | Group-Object scene, engine) {
    $picked = Select-Settings $group.Group
    if (-not $picked.best.passed) {
        Write-Host "$($picked.best.scene) $($picked.best.engine): no setting passed, the least excess is $($picked.best.name)."
    }
    # One setting of wimble is measured: both ratios are divided by its best setting.
    $roles = [ordered]@{ $picked.best.name = 'best' }
    if ($picked.cheapest.name -eq $picked.best.name) {
        $roles[$picked.best.name] = 'both'
    } elseif ($picked.best.engine -eq 'chaos') {
        $roles[$picked.cheapest.name] = 'cheapest'
    }
    foreach ($name in @($roles.Keys)) {
        $case = $cases | Where-Object { $_.name -eq $name }
        $finals += Invoke-Case $case $finalRounds 0 'back' $roles[$name]
        $finals += Invoke-Case $case $finalRounds 60 'paced' $roles[$name]
    }
}

$ratios = @(Get-Ratios $finals)
$summary = @(Get-Summary $ratios)

$notes = @(
    'Sweeps are always on in wimble. Chaos''s CCD is off in settings without ccd or macd in their name: this favors Chaos in time and works against it in stability with fast and thin bodies. The sweep tries both separately as well.'
    'Chaos runs without actors, UWorld, scene queries and collision events: the difference favors Chaos.'
    'Taking Chaos''s result to the game side (update_ms) is not in the time: the difference favors Chaos.'
    'Chaos''s first step also includes handing all bodies to the solver (first_step_ms), in wimble the bodies are set up before the step. So in both engines the first step is left out of the mean, the slowest 1% and the worst step.'
    'The ratio is given with two Chaos settings: best is the fastest of the passing ones, or the one with the least excess if none passes; cheapest is the cheapest one. Only scenes both engines pass enter the average.'
    'In the sweep Chaos has one round, wimble is the median of five. The final measurements have five rounds for both (with -Quick, one round for Chaos).'
)
# A partial run does not overwrite the full result.
$partial = $Quick -or "$Only" -ne '*'
$file = Join-Path $work $(if ($partial) { 'physics-results-partial.json' } else { 'physics-results.json' })
$content = [ordered]@{ threads = $threads; core_mask = ('0x{0:X}' -f $coreMask); cpu_load_before = $load; busy_runs = $busy; notes = $notes
    sweep = $sweep; finals = $finals; ratios = $ratios; summary = $summary }
[IO.File]::WriteAllText($file, ($content | ConvertTo-Json -Depth 4), (New-Object Text.UTF8Encoding $false))

Write-Host ''
Write-Header
$finals | ForEach-Object { Write-Host (Format-Row $_) }
foreach ($row in $finals | Where-Object { $_.engine -eq 'chaos' }) {
    Write-Host ([string]::Format($inv, '{0} {1}: UpdateGameThreadStructures {2:n3} ms, first step {3:n3} ms, final states of the rounds {4}', $row.name, $row.phase,
        $row.update_ms, $row.first_step_ms, $(if ($row.rounds_identical) { 'identical' } else { 'different' })))
}
$roleNames = @{ best = 'best setting'; cheapest = 'cheapest setting'; both = 'best and cheapest setting' }
foreach ($row in $ratios) {
    Write-Host ([string]::Format($inv, '{0} {1}: Chaos / wimble {2:n2}, {3} {4}; times the limit: Chaos {5:g3}, {6} {7:g3}{8}', $row.scene, $row.phase,
        $row.ratio, $roleNames[$row.role], $row.chaos, $row.chaos_excess, $row.wimble, $row.wimble_excess,
        $(if (-not $row.both_passed) { ' (not all passed, left out of the average)' })))
}
foreach ($row in $summary) {
    if ($row.scenes) {
        Write-Host ([string]::Format($inv, '{0}: geometric mean {1:n2}, {2} scenes passed by both engines', $row.phase, $row.geometric_mean, $row.scenes))
    } else {
        Write-Host "$($row.phase): no scene is passed by both engines, no mean was written."
    }
}
Write-Host "Result: $file"
