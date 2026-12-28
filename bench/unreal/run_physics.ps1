# Fiziğin Chaos karşılaştırması: aynı sahne dosyaları iki motorda, aynı hakem. Kurallar: docs/fizik-ayrinti.md, "Chaos"
# Önce tools/build.ps1 -Preset release çalışmış olmalı. Hiçbir şey indirmez, motor klasörünü değiştirmez.
#   -Only 'S1-*', 'S3-chaos-*': taramanın bir kısmı. Adlar S1-wimble-<alt adım>, S1-chaos-<yineleme>-<partition>
#   -Quick: motor başına tek ayar ve Unreal'da tek tur, yalnızca zincirin çalıştığını gösterir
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
$coreMask = 0x1555 # birinci L3 grubunun ilk 7 fiziksel çekirdeği. Unreal'da aynısını RunPhysics seçer
$busy = 0
# Hakemin sınırları (bench/physics_judge/judge.h), yalnızca hiçbir ayar geçmeyince en az aşanı seçmek için.
$limits = [ordered]@{ penetration_p99_mm = 10; penetration_max_mm = 30; drift_max_mm = 10; joint_gap_p99_mm = 5
    joint_gap_max_mm = 30; median_speed_m_s = 0.02 }

. "$PSScriptRoot\common.ps1"

function New-Case([string]$Scene, [string]$Motor, [int]$Level, [int]$Partition) {
    $name = "$Scene-$Motor-$Level"
    if ($Motor -eq 'chaos') { $name += "-$Partition" }
    [pscustomobject]@{ name = $name; scene = $Scene; engine = $Motor; level = $Level; partition = $Partition }
}

# Bir ayarı çalıştırır ve hakemden geçirir. Dönen satırda hakemin bütün ölçüleri var.
function Invoke-Case($Case, [int]$Rounds, [int]$Pace, [string]$Phase) {
    $scene = Join-Path $runs "$($Case.scene).scene"
    $base = Join-Path $runs "$($Case.name)-$Phase"
    Remove-Item "$base.record", "$base.record.json", "$base.judge.json" -ErrorAction SilentlyContinue
    if ($Case.engine -eq 'wimble') {
        $exe = $wimble
        # Tur sayısı programda sabit, 5.
        $list = @('--physics-run', '--scene', "`"$scene`"", '--threads', $threads, '--substeps', $Case.level, '--out', "`"$base.record`"")
        if ($Pace) { $list += '--pace', $Pace }
    } else {
        $exe = $unreal
        $list = @('-bench=physics', "-scene=`"$scene`"", "-out=`"$base.record`"", "-threads=$threads", "-iterations=$($Case.level)",
            '-velocity=2', '-projection=1', "-partition=$($Case.partition)", "-rounds=$Rounds", "-pace=$Pace",
            '-nullrhi', '-nosound', '-unattended', '-nosplash')
    }
    Wait-QuietCpu
    # wimble verilen maskenin içinde kendisi yerleşir. Unreal kendi maskesini kurar.
    $self = [Diagnostics.Process]::GetCurrentProcess()
    if ($Case.engine -eq 'wimble') { $self.ProcessorAffinity = [IntPtr]$coreMask }
    try {
        $p = Start-Process -FilePath $exe -ArgumentList $list -PassThru -NoNewWindow -RedirectStandardOutput "$base.out.txt" -RedirectStandardError "$base.err.txt"
    } finally { $self.ProcessorAffinity = $allCores }
    $null = $p.Handle
    if (-not $p.WaitForExit(1800000)) { $p.Kill(); throw "Zaman aşımı: $base" }
    $side = $null
    if (Test-Path "$base.record.json") { $side = [IO.File]::ReadAllText("$base.record.json") | ConvertFrom-Json }
    if ($p.ExitCode) { throw "Çıkış kodu $($p.ExitCode): $base $(if ($side) { $side.error })" }
    if ($Case.engine -eq 'chaos' -and -not $side.shipping) { throw 'Yayın derlemesi değil.' }

    $p = Start-Process -FilePath $judge -ArgumentList '--scene', "`"$scene`"", '--out', "`"$base.judge.json`"", "`"$base.record`"" `
        -PassThru -NoNewWindow -Wait -RedirectStandardError "$base.judge.txt"
    if ($p.ExitCode) { throw "Hakem kaydı okuyamadı: $base.judge.txt" }
    $result = @(([IO.File]::ReadAllText("$base.judge.json") | ConvertFrom-Json).records)[0]
    if ($Phase -eq 'sweep') { Remove-Item "$base.record" }

    $row = [ordered]@{ name = $Case.name; scene = $Case.scene; phase = $Phase }
    foreach ($property in $result.PSObject.Properties) {
        if ($property.Name -ne 'file') { $row[$property.Name] = $property.Value }
    }
    # Yalnızca Chaos'ta: sonucun oyun tarafına alınması süreye girmez, turlar bit bit aynı olmayabilir.
    $row.update_ms = $side.update_ms
    $row.first_step_ms = $side.first_step_ms
    $row.rounds_identical = $side.rounds_identical
    $row = [pscustomobject]$row
    Write-Host (Format-Row $row)
    return $row
}

# Sınırların en çok aşılanının kaç katı. Düşen gövde ya da ölçülemeyen kayıt her sınırdan kötüdür.
function Get-Excess($Row) {
    if (-not $Row.finite -or $Row.contacts -eq 0) { return 1e18 }
    if ($Row.fallen_bodies) { return 1e9 * $Row.fallen_bodies }
    $worst = 0.0
    foreach ($name in $limits.Keys) {
        if ($null -ne $Row.$name) { $worst = [Math]::Max($worst, $Row.$name / $limits[$name]) }
    }
    return $worst
}

function Format-Number($Value, [string]$Format) {
    if ($null -eq $Value) { return '-' }
    return ([double]$Value).ToString($Format, $inv)
}

function Format-Row($Row) {
    return [string]::Format($inv, '{0,-17} {1,-7} {2,8} {3,8} {4,8} | {5,7} {6,7} {7,7} {8,7} {9,7} {10,7} {11,5} {12}', $Row.name, $Row.phase,
        (Format-Number $Row.mean_ms 'n3'), (Format-Number $Row.slowest_1_percent_ms 'n3'), (Format-Number $Row.worst_ms 'n3'),
        (Format-Number $Row.penetration_p99_mm 'n2'), (Format-Number $Row.penetration_max_mm 'n2'), (Format-Number $Row.drift_max_mm 'n2'),
        (Format-Number $Row.joint_gap_p99_mm 'n2'), (Format-Number $Row.joint_gap_max_mm 'n2'), (Format-Number $Row.median_speed_m_s 'n4'),
        $Row.fallen_bodies, $(if ($Row.passed) { 'geçti' } else { 'KALDI' }))
}

function Write-Header {
    Write-Host ([string]::Format('{0,-17} {1,-7} {2,8} {3,8} {4,8} | {5,7} {6,7} {7,7} {8,7} {9,7} {10,7} {11,5}', 'ayar', 'evre', 'ort. ms', 'yavaş %1',
        'en kötü', 'göm.%99', 'göm.max', 'kayma', 'ek.%99', 'ek.max', 'hız', 'düşen'))
}

$cases = @()
foreach ($scene in 'S1', 'S2', 'S3', 'S4') {
    foreach ($substeps in $(if ($Quick) { 4 } else { 2, 4, 6, 8 })) { $cases += New-Case $scene 'wimble' $substeps 0 }
    foreach ($partition in $(if ($Quick) { 0 } else { 0, 1, 2 })) {
        foreach ($iterations in $(if ($Quick) { 8 } else { 4, 8, 12, 16, 24 })) { $cases += New-Case $scene 'chaos' $iterations $partition }
    }
}
$cases = @($cases | Where-Object { $name = $_.name; @($Only | Where-Object { $name -like $_ }).Count -gt 0 })
if (-not $cases.Count) { throw "Seçime uyan ayar yok: $Only" }

if (-not $SkipBuild) { Build-Project }
$null = New-Item -ItemType Directory -Force -Path $runs
& $wimble --physics-scenes $runs
if ($LASTEXITCODE) { throw 'Sahneler yazılamadı.' }
$load = Measure-CpuLoad

Write-Header
$sweep = @(foreach ($case in $cases) { Invoke-Case $case 1 0 'sweep' })

$finals = @()
$finalRounds = $(if ($Quick) { 1 } else { 5 })
foreach ($group in $sweep | Group-Object scene, engine) {
    $passed = @($group.Group | Where-Object { $_.passed })
    if ($passed.Count) {
        $best = @($passed | Sort-Object mean_ms)[0]
    } else {
        $best = @($group.Group | Sort-Object { Get-Excess $_ }, mean_ms)[0]
        Write-Host "$($best.scene) $($best.engine): hiçbir ayar geçmedi, sınırları en az aşan $($best.name)."
    }
    $case = $cases | Where-Object { $_.name -eq $best.name }
    $finals += Invoke-Case $case $finalRounds 0 'back'
    $finals += Invoke-Case $case $finalRounds 60 'paced'
}

# Chaos'un süresi bölü wimble'ınki, 1'den büyükse wimble hızlı.
$ratios = @(foreach ($group in $finals | Group-Object scene, phase) {
    $ours = $group.Group | Where-Object { $_.engine -eq 'wimble' }
    $theirs = $group.Group | Where-Object { $_.engine -eq 'chaos' }
    if ($ours -and $theirs) {
        [pscustomobject]@{ scene = $ours.scene; phase = $ours.phase; ratio = $theirs.mean_ms / $ours.mean_ms; both_passed = $ours.passed -and $theirs.passed }
    }
})

$notes = @(
    'Chaos''ta CCD kapalı, wimble''da süpürme hep açık: fark Chaos''un lehine.'
    'Chaos''ta actor, UWorld, sahne sorgusu ve çarpışma olayları yok: fark Chaos''un lehine.'
    'Chaos''un sonucu oyun tarafına alması (update_ms) süreye girmez: fark Chaos''un lehine.'
    'Chaos''un ilk adımı bütün gövdelerin çözücüye aktarılmasını da içerir (first_step_ms), wimble''da gövdeler adımdan önce kurulur: fark wimble''ın lehine, en kötü adımda görünür.'
    'Taramada Chaos bir tur, wimble beş turun ortancası. Son ölçümler ikisinde de beş tur (-Quick ile Chaos bir tur).'
)
# Kısmi çalıştırma tam sonucun üstüne yazmaz.
$partial = $Quick -or "$Only" -ne '*'
$file = Join-Path $work $(if ($partial) { 'physics-results-partial.json' } else { 'physics-results.json' })
$content = [ordered]@{ threads = $threads; core_mask = ('0x{0:X}' -f $coreMask); cpu_load_before = $load; busy_runs = $busy; notes = $notes
    sweep = $sweep; finals = $finals; ratios = $ratios }
[IO.File]::WriteAllText($file, ($content | ConvertTo-Json -Depth 4), (New-Object Text.UTF8Encoding $false))

Write-Host ''
Write-Header
$finals | ForEach-Object { Write-Host (Format-Row $_) }
foreach ($row in $finals | Where-Object { $_.engine -eq 'chaos' }) {
    Write-Host ([string]::Format($inv, '{0} {1}: UpdateGameThreadStructures {2:n3} ms, ilk adım {3:n3} ms, turların son durumu {4}', $row.name, $row.phase,
        $row.update_ms, $row.first_step_ms, $(if ($row.rounds_identical) { 'aynı' } else { 'farklı' })))
}
foreach ($group in $ratios | Group-Object phase) {
    $sum = 0.0
    foreach ($row in $group.Group) {
        $sum += [Math]::Log($row.ratio)
        Write-Host ([string]::Format($inv, '{0} {1}: Chaos / wimble {2:n2}{3}', $row.scene, $row.phase, $row.ratio, $(if (-not $row.both_passed) { ' (sınırdan geçmeyen var)' })))
    }
    Write-Host ([string]::Format($inv, '{0}: geometrik ortalama {1:n2}, {2} sahne', $group.Name, [Math]::Exp($sum / $group.Count), $group.Count))
}
Write-Host "Sonuç: $file"
