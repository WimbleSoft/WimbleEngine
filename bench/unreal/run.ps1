# Kalabalık ve hafif döngünün Unreal Engine karşılaştırması. Ne ölçtüğü: docs/unreal-karsilastirma.md
# Önce tools/build.ps1 -Preset release çalışmış olmalı. Hiçbir şey indirmez, motor klasörünü değiştirmez.
param(
    [string]$Engine = 'D:\Epic Games\UE_5.9',
    [int]$Rounds = 5,
    [string[]]$Only = '*',
    [switch]$SkipBuild
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$work = Join-Path $root 'build\unreal'
$project = Join-Path $work 'project'
$runs = Join-Path $work 'runs'
$wimble = Join-Path $root 'build\release\wimble_bench.exe'
$unreal = Join-Path $work 'package\Windows\CrowdBench\Binaries\Win64\CrowdBench-Win64-Shipping.exe'
$inv = [Globalization.CultureInfo]::InvariantCulture
$allCores = [Diagnostics.Process]::GetCurrentProcess().ProcessorAffinity.ToInt64()

function Build-Project {
    # Unreal ara dosyalarını projenin yanına yazar, bu yüzden derleme build/ altındaki kopyada yapılır.
    $null = New-Item -ItemType Directory -Force -Path $project
    Copy-Item -Path "$PSScriptRoot\CrowdBench.uproject", "$PSScriptRoot\Config", "$PSScriptRoot\Source" -Destination $project -Recurse -Force
    $module = Join-Path $project 'Source\CrowdBench'
    $null = New-Item -ItemType Directory -Force -Path "$module\Shared\crowd", "$module\Shared\wimble\core"
    Copy-Item "$root\bench\godot\extension\crowd_model.cpp" $module -Force
    Copy-Item "$root\bench\godot\extension\crowd_model.h" "$module\Shared" -Force
    Copy-Item "$root\samples\crowd\random.h" "$module\Shared\crowd" -Force
    Copy-Item "$root\engine\wimble\core\types.h" "$module\Shared\wimble\core" -Force
    $log = Join-Path $work 'uat.log'
    & "$Engine\Engine\Build\BatchFiles\RunUAT.bat" BuildCookRun "-project=$project\CrowdBench.uproject" -noP4 -platform=Win64 `
        -clientconfig=Shipping -build -cook -stage -pak -archive "-archivedirectory=$work\package" -unattended -utf8output -nodebuginfo |
        Out-File -Encoding utf8 $log
    if ($LASTEXITCODE) { throw "Unreal derlemesi başarısız, günlük: $log" }
}

function Get-Median($Values) {
    $v = @($Values | Sort-Object)
    return ($v[[Math]::Floor(($v.Count - 1) / 2)] + $v[[Math]::Floor($v.Count / 2)]) / 2
}

# 1 ve 8 thread tek L3 grubunda kalır. wimble verilen maskenin içinde kendisi yerleşir, maskesiz 8 worker'ı iki gruba böler.
# Unreal tarafında aynı işi PlaceThreads yapar, süreç maskesi onun worker'larını tutmaz.
function Set-WimbleMask([int]$Threads) {
    [Diagnostics.Process]::GetCurrentProcess().ProcessorAffinity = [IntPtr]$(if ($Threads -le 8) { 0xFFFF } else { $allCores })
}

# Bir ölçüm: ad, program ve parametreleri.
function New-Case([string]$Name, [string]$Variant, [int]$Agents, [int]$Threads, [string[]]$Extra = @()) {
    [pscustomobject]@{ name = "$Name-$Agents-$Threads"; variant = $Variant; agents = $Agents; threads = $Threads; extra = $Extra
        ms = @(); ratio = @(); json = $null }
}

function Test-Selected([string]$Name) { return @($Only | Where-Object { $Name -like $_ }).Count -gt 0 }

function Measure-CpuLoad {
    return [double](Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='_Total'").PercentProcessorTime
}

# Makinede başka iş varsa en çok iki dakika bekler. Ölçüm sırasında başlayan işe karşı turların ortancası alınır.
function Wait-QuietCpu {
    for ($i = 0; $i -lt 60 -and (Measure-CpuLoad) -gt 12; ++$i) { Start-Sleep 2 }
    if ($i -eq 60) { $script:busy++ }
}

function Invoke-Case($Case, [int]$Round) {
    Wait-QuietCpu
    $base = Join-Path $runs "$($Case.name)-$Round"
    Remove-Item "$base.json", "$base.bin" -ErrorAction SilentlyContinue
    if ($Case.variant -eq 'wimble') {
        $exe = $wimble
        $list = @('--crowd', '--agents', $Case.agents, '--threads', $Case.threads, '--out', "$base.json", '--state', "$base.bin") + $Case.extra
    } else {
        $exe = $unreal
        $list = @("-bench=$($Case.variant.Split('_')[0])", "-variant=$($Case.variant.Split('_')[1])", "-agents=$($Case.agents)",
            "-threads=$($Case.threads)", "-out=$base.json", '-nullrhi', '-nosound', '-unattended', '-nosplash') + $Case.extra
        # Durum dosyası karşılaştırma için, hafif döngüde yok.
        if ($Case.variant -like 'crowd_*') { $list += "-state=$base.bin" }
    }
    if ($Case.variant -eq 'wimble') { Set-WimbleMask $Case.threads }
    try {
        $p = Start-Process -FilePath $exe -ArgumentList $list -PassThru -NoNewWindow -RedirectStandardOutput "$base.out.txt" -RedirectStandardError "$base.err.txt"
    } finally { Set-WimbleMask 32 }
    $null = $p.Handle
    if (-not $p.WaitForExit(180000)) { $p.Kill(); throw "Zaman aşımı: $base" }
    if ($p.ExitCode) { throw "Çıkış kodu $($p.ExitCode): $base" }
    $json = [IO.File]::ReadAllText("$base.json") | ConvertFrom-Json
    if ($Case.variant -ne 'wimble' -and -not $json.shipping) { throw 'Yayın derlemesi değil.' }
    $median = Get-Median $json.step_ns
    $Case.ms += $median / 1e6
    if ($json.baseline_ns) { $Case.ratio += $median / (Get-Median $json.baseline_ns) }
    $json.step_ns = $null
    $Case.json = $json
}

# wimble'ın hafif döngüsü ayrı bir programdır, bütün boyutları tek çalıştırmada ölçer. İki maskeyle iki kez çalışır.
function Invoke-WimbleLight([int]$Round) {
    foreach ($threads in 8, 32) {
        $file = Join-Path $runs "light-wimble-$threads-$Round.json"
        Wait-QuietCpu
        Set-WimbleMask $threads
        try { & $wimble --filter ecs_iterate --json $file | Out-Null } finally { Set-WimbleMask 32 }
        if ($LASTEXITCODE) { throw 'wimble hafif döngü ölçümü başarısız.' }
        foreach ($result in ([IO.File]::ReadAllText($file) | ConvertFrom-Json).results) {
            $name = "light-wimble-$($result.count)-$($result.workers)"
            if (($result.workers -le 8) -ne ($threads -eq 8) -or -not (Test-Selected $name)) { continue }
            if (-not $light[$name]) { $light[$name] = New-Case 'light-wimble' 'wimble' $result.count $result.workers }
            $light[$name].ms += $result.median_ns * $result.count / 1e6
            $light[$name].ratio += $result.fields.ratio_median
        }
    }
}

if (-not $SkipBuild) { Build-Project }
$null = New-Item -ItemType Directory -Force -Path $runs

$tuned = '-chunk=16', '-balance'
$cases = @()
foreach ($agents in 1000, 10000, 100000) {
    $cases += New-Case 'crowd-actors' 'crowd_actors' $agents 1
    $cases += New-Case 'crowd-actors_batched' 'crowd_actors' $agents 1 '-batchticks'
    $cases += New-Case 'crowd-wimble' 'wimble' $agents 1
    $cases += New-Case 'crowd-flat' 'crowd_flat' $agents 1
    $cases += New-Case 'crowd-mass' 'crowd_mass' $agents 1
    foreach ($threads in 8, 16, 32) {
        $cases += New-Case 'crowd-wimble' 'wimble' $agents $threads
        $cases += New-Case 'crowd-flat' 'crowd_flat' $agents $threads '-balance'
        $cases += New-Case 'crowd-mass' 'crowd_mass' $agents $threads
        $cases += New-Case 'crowd-mass_tuned' 'crowd_mass' $agents $threads $tuned
    }
}
# 60 fps temposu: her karede uyanan worker'lar.
foreach ($agents in 10000, 100000) {
    $cases += New-Case 'paced-wimble' 'wimble' $agents 32 ('--pace', '60')
    $cases += New-Case 'paced-mass' 'crowd_mass' $agents 32 '-pace=60'
    $cases += New-Case 'paced-mass_tuned' 'crowd_mass' $agents 32 ($tuned + '-pace=60')
}
foreach ($agents in 100000, 1000000) {
    foreach ($threads in 1, 8, 16, 32) {
        $cases += New-Case 'light-mass' 'light_mass' $agents $threads
        $cases += New-Case 'light-mass_16kb' 'light_mass' $agents $threads '-chunk=16'
        if ($threads -gt 1) { $cases += New-Case 'light-mass_balanced' 'light_mass' $agents $threads '-balance' }
    }
}
$cases += New-Case 'light-actors' 'light_actors' 100000 1
$cases += New-Case 'light-actors_batched' 'light_actors' 100000 1 '-batchticks'
$cases = @($cases | Where-Object { Test-Selected $_.name })
# Denetimin karşılaştıracağı wimble durumları, seçimde olmasalar da baştan üretilir.
foreach ($agents in $cases | Where-Object { $_.variant -like 'crowd_*' } | ForEach-Object { $_.agents } | Sort-Object -Unique) {
    Invoke-Case (New-Case 'reference' 'wimble' $agents 1) 0
}

$light = @{}
$busy = 0
$loads = @()
for ($round = 1; $round -le $Rounds; ++$round) {
    $loads += Measure-CpuLoad
    # Turlar ters sırayla: yavaşlayan makine hep aynı sürümü cezalandırmasın.
    $order = @($cases)
    if ($round % 2 -eq 0) { [Array]::Reverse($order) }
    $lightSelected = Test-Selected 'light-wimble-100000-1'
    if ($lightSelected -and $round % 2 -eq 0) { Invoke-WimbleLight $round }
    foreach ($case in $order) { Invoke-Case $case $round }
    if ($lightSelected -and $round % 2) { Invoke-WimbleLight $round }
    Write-Host "Tur $round bitti, başındaki CPU yükü %$($loads[-1])."
}
$cases += @($light.Values)

# Aynı simülasyon mu: 60. adımdaki durumlar wimble'ınkiyle karşılaştırılır.
foreach ($case in $cases | Where-Object { $_.variant -like 'crowd_*' }) {
    $reference = "$runs\reference-$($case.agents)-1-0.bin"
    $check = & $wimble --crowd-compare $reference "$runs\$($case.name)-1.bin" | Out-String | ConvertFrom-Json
    if (-not $check.valid -or $check.deviating_agents) { throw "$($case.name) aynı simülasyonu yapmıyor: $($check | ConvertTo-Json -Compress)" }
}

$out = foreach ($case in $cases | Sort-Object name) {
    $bytes = $null
    if ($case.name -like 'crowd-*') {
        $bytes = $(if ($case.variant -eq 'wimble') { $case.json.private_end_bytes - $case.json.private_base_bytes } else { $case.json.bytes_after - $case.json.bytes_before }) / $case.agents
    }
    [pscustomobject]@{
        name = $case.name; agents = $case.agents; threads = $case.threads
        median_ms = Get-Median $case.ms; min_ms = ($case.ms | Measure-Object -Minimum).Minimum; max_ms = ($case.ms | Measure-Object -Maximum).Maximum
        flat_ratio = $(if ($case.ratio) { Get-Median $case.ratio } else { $null }); workers = $case.json.workers
        entities_per_chunk = $case.json.entities_per_chunk; empty_world_ns = $case.json.empty_world_ns; bytes_per_agent = $bytes
    }
}
$results = Join-Path $work 'results.json'
# Kısmi çalıştırma yalnızca ölçtüğü satırları değiştirir.
$measured = @($out)
if ((Test-Path $results) -and $Only -ne '*') {
    $names = $measured | ForEach-Object { $_.name }
    $kept = ([IO.File]::ReadAllText($results) | ConvertFrom-Json).results | Where-Object { $names -notcontains $_.name }
    $out = @($kept) + $measured | Sort-Object name
}
[IO.File]::WriteAllText($results, (@{ loads = $loads; busy_cases = $busy; results = $out } | ConvertTo-Json -Depth 4), (New-Object Text.UTF8Encoding $false))
$measured | ForEach-Object {
    [string]::Format($inv, '{0,-38} ortanca {1,9:n4} ms  en az {2,9:n4}  en çok {3,9:n4}  {4}', $_.name, $_.median_ms, $_.min_ms, $_.max_ms,
        $(if ($_.flat_ratio) { 'düz diziye oran ' + ([double]$_.flat_ratio).ToString('n2', $inv) }))
}
Write-Host "Sonuç: $results"
