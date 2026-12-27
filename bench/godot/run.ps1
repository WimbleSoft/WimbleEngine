# Kalabalik sahnesinin Godot surumlerini wimble ile karsilastirir, docs/godot-karsilastirma.md.
#
#   .\bench\godot\run.ps1                                     hepsi
#   .\bench\godot\run.ps1 -Agents 1000,10000 -Threads 1       bir bolumu
#   .\bench\godot\run.ps1 -SkipBuild -Variants wimble         derlemeden
#   .\bench\godot\run.ps1 -ReportOnly                         yalnizca rapor
#
# Her birlesim build\godot\runs altinda kendi dosyalarini yazar. Rapor orada bulunan butun birlesimlerden uretilir,
# bu yuzden olcum parca parca yapilabilir.
#
# Cikis kodu: raporda basarisiz ya da gecersiz birlesim varsa ya da derleme bozulduysa 1.
[CmdletBinding()]
param(
    [string]$GodotEditor,
    [string]$GodotTemplate,
    [string]$GodotCppDir,
    # Metin dizisi, cunku powershell -File "1000,10000" yazimini tek bir sayi sanir.
    [string[]]$Variants = @('wimble', 'nodes_gd', 'nodes_cpp', 'manager_gd', 'servers_cpp'),
    [string[]]$Agents = @('1000', '10000', '50000', '100000'),
    [string[]]$Threads = @('1', '8', '16', '32'),
    [switch]$SkipBuild,
    [switch]$ReportOnly
)

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$workDir = Join-Path $root 'build\godot'
$extensionBuildDir = Join-Path $workDir 'extension'
$projectDir = Join-Path $workDir 'project'
$exportDir = Join-Path $workDir 'export'
$runsDir = Join-Path $workDir 'runs'
$logsDir = Join-Path $workDir 'logs'
$appDataDir = Join-Path $workDir 'appdata'
$godotExe = Join-Path $exportDir 'crowd_bench.exe'
$wimbleExe = Join-Path $root 'build\release\wimble_bench.exe'

$allVariants = @('wimble', 'nodes_gd', 'nodes_cpp', 'manager_gd', 'servers_cpp')
$threadedVariants = @('wimble', 'servers_cpp')
$warmupSteps = 60
$lastStep = 360
$minMeasuredSteps = 30
$runTimeoutSec = 300 # programlarin kendi siniri 60 saniye, kurulum ve kapanis bunun disinda
$buildTimeoutSec = 180
$turkish = [Globalization.CultureInfo]::GetCultureInfo('tr-TR')

# Betik ASCII kalir, rapordaki Turkce harfler \uXXXX ile yazilir.
function T([string]$Escaped) {
    [regex]::Unescape($Escaped)
}

function Write-Text([string]$Path, [string]$Text) {
    [IO.File]::WriteAllText($Path, $Text, (New-Object Text.UTF8Encoding $false))
}

function Read-Json([string]$Path) {
    [IO.File]::ReadAllText($Path) | ConvertFrom-Json
}

function New-Directory([string]$Path) {
    $null = New-Item -ItemType Directory -Force -Path $Path
}

function Remove-Directory([string]$Path) {
    if (Test-Path -LiteralPath $Path) {
        Remove-Item -LiteralPath $Path -Recurse -Force
    }
}

# --- Surec ---

# Godot'nun Windows surumu GUI programidir, & ile cagrilinca beklenmez.
function Invoke-Program([string]$Exe, [string[]]$Arguments, [string]$LogBase, [int]$TimeoutSec) {
    $out = "$LogBase.out.txt"
    $err = "$LogBase.err.txt"
    # Start-Process bagimsiz degiskenleri tirnaklamadan birlestirir.
    $quoted = @($Arguments | ForEach-Object { if ($_ -match '\s') { '"' + $_ + '"' } else { $_ } })
    $p = Start-Process -FilePath $Exe -ArgumentList $quoted -PassThru -NoNewWindow -RedirectStandardOutput $out -RedirectStandardError $err
    # Okunmazsa cikis kodu bos gelir.
    $null = $p.Handle
    $finished = $p.WaitForExit($TimeoutSec * 1000)
    if (-not $finished) {
        # Editorun konsol surumu asil programi ayri bir surecte baslatir, ikisi de kapanmali.
        Start-Process -FilePath 'taskkill.exe' -ArgumentList '/PID', $p.Id, '/T', '/F' -NoNewWindow -Wait `
            -RedirectStandardOutput "$LogBase.kill.out.txt" -RedirectStandardError "$LogBase.kill.err.txt"
        $null = $p.WaitForExit(10000)
    }
    $failure = $null
    if (-not $finished) {
        $failure = (T 'zaman a\u015f\u0131m\u0131, {0} saniye') -f $TimeoutSec
    }
    elseif ($p.ExitCode -ne 0) {
        $failure = (T '\u00e7\u0131k\u0131\u015f kodu {0} (0x{0:X8})') -f $p.ExitCode
        $tail = Get-LogTail @($err, $out)
        if ($tail) {
            $failure = "${failure}: $tail"
        }
    }
    [pscustomobject]@{ ExitCode = $p.ExitCode; Finished = $finished; Failure = $failure; OutFile = $out }
}

# Bos olmayan ilk dosyanin son satirlari, tek satirda.
function Get-LogTail([string[]]$Paths) {
    foreach ($path in $Paths) {
        if (-not (Test-Path -LiteralPath $path)) {
            continue
        }
        $lines = @([IO.File]::ReadAllLines($path) | Where-Object { $_.Trim() } | Select-Object -Last 4)
        if ($lines.Count -gt 0) {
            return (($lines | ForEach-Object { $_.Trim() }) -join ' / ')
        }
    }
    return ''
}

function Invoke-Godot([string]$Exe, [string[]]$Arguments, [string]$LogBase, [int]$TimeoutSec) {
    $oldAppData = $env:APPDATA
    $oldLocalAppData = $env:LOCALAPPDATA
    try {
        $env:APPDATA = $appDataDir
        $env:LOCALAPPDATA = $appDataDir
        Invoke-Program $Exe $Arguments $LogBase $TimeoutSec
    }
    finally {
        $env:APPDATA = $oldAppData
        $env:LOCALAPPDATA = $oldLocalAppData
    }
}

function Set-OwnAffinity([IntPtr]$Mask) {
    [Diagnostics.Process]::GetCurrentProcess().ProcessorAffinity = $Mask
}

# 1 saniyedeki toplam CPU yuku, yuzde. Get-Counter kullanilmaz, sayac adlari Windows'un diline gore degisir.
function Measure-CpuLoad {
    if (-not ('CrowdBench.Native' -as [type])) {
        Add-Type -Namespace CrowdBench -Name Native -MemberDefinition @'
[DllImport("kernel32.dll", SetLastError = true)]
public static extern bool GetSystemTimes(out long idle, out long kernel, out long user);
'@
    }
    [long]$idle0 = 0; [long]$kernel0 = 0; [long]$user0 = 0
    [long]$idle1 = 0; [long]$kernel1 = 0; [long]$user1 = 0
    $first = [CrowdBench.Native]::GetSystemTimes([ref]$idle0, [ref]$kernel0, [ref]$user0)
    Start-Sleep -Milliseconds 1000
    $second = [CrowdBench.Native]::GetSystemTimes([ref]$idle1, [ref]$kernel1, [ref]$user1)
    if (-not ($first -and $second)) {
        throw 'GetSystemTimes failed'
    }
    # kernel, bos sureyi de icerir.
    $total = ($kernel1 - $kernel0) + ($user1 - $user0)
    if ($total -le 0) {
        return 0.0
    }
    [math]::Round(100.0 * ($total - ($idle1 - $idle0)) / $total, 1)
}

# --- Derleme ---

function Resolve-Tool([string]$Path, [string]$Default) {
    if (-not $Path) {
        $Path = Join-Path $root $Default
    }
    if (-not (Test-Path -LiteralPath $Path)) {
        throw "not found: $Path"
    }
    (Resolve-Path -LiteralPath $Path).ProviderPath
}

function Invoke-CMake([string[]]$Arguments) {
    # PowerShell 5.1, yerel programin stderr satirini hataya cevirebiliyor. Basariya cikis koduyla karar verilir.
    $ErrorActionPreference = 'Continue'
    & cmake.exe $Arguments | Out-Host
    if ($LASTEXITCODE -ne 0) {
        throw "cmake failed with exit code $LASTEXITCODE"
    }
}

function Write-PoolSize([int]$ThreadCount) {
    Write-Text (Join-Path $exportDir 'override.cfg') "[threading]`n`nworker_pool/max_threads=$ThreadCount`n"
}

function Get-GodotArguments([string]$Variant, [int]$AgentCount, [int]$ThreadCount, [string]$Base) {
    $path = $Base.Replace('\', '/')
    @('--headless', '--fixed-fps', '60', '--', "--variant=$Variant", "--agents=$AgentCount", "--threads=$ThreadCount",
        "--out=$path.json", "--state=$path.bin")
}

function Build-Everything {
    $editor = Resolve-Tool $GodotEditor '.tools\godot-4.8\Godot_v4.8-stable_win64_console.exe'
    $template = Resolve-Tool $GodotTemplate '.tools\godot-4.8-templates\windows_release_x86_64.exe'
    $godotCpp = Resolve-Tool $GodotCppDir '.tools\godot-cpp'

    # Ayni surecte calisir: yukledigi Visual Studio ortami asagidaki cmake icin de gecerli kalir.
    & (Join-Path $root 'tools\build.ps1') -Preset release | Out-Host
    if ($LASTEXITCODE -ne 0) {
        throw 'wimble_bench build failed'
    }

    Invoke-CMake @('-S', (Join-Path $PSScriptRoot 'extension'), '-B', $extensionBuildDir, '-G', 'Ninja',
        '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_CXX_COMPILER=cl', "-DGODOT_CPP_DIR=$($godotCpp.Replace('\', '/'))")
    Invoke-CMake @('--build', $extensionBuildDir, '-j', '20')

    Remove-Directory $projectDir
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'project') -Destination $projectDir -Recurse
    New-Directory (Join-Path $projectDir 'bin')
    Copy-Item -LiteralPath (Join-Path $extensionBuildDir 'crowd_bench.dll') -Destination (Join-Path $projectDir 'bin')
    $preset = @(
        '[preset.0]'
        ''
        'name="bench"'
        'platform="Windows Desktop"'
        'runnable=true'
        'export_filter="all_resources"'
        'include_filter=""'
        'exclude_filter=""'
        'export_path=""'
        ''
        '[preset.0.options]'
        ''
        "custom_template/release=`"$($template.Replace('\', '/'))`""
        'debug/export_console_wrapper=0'
        'binary_format/embed_pck=false'
        'binary_format/architecture="x86_64"'
        'codesign/enable=false'
        'application/modify_resources=false'
        ''
    ) -join "`n"
    Write-Text (Join-Path $projectDir 'export_presets.cfg') $preset

    Remove-Directory $exportDir
    New-Directory $exportDir
    $import = @('--headless', '--path', $projectDir, '--import')
    Write-Host 'Godot: import'
    # .godot klasoru yokken ilk ice aktarma isini bitirir, kapanirken coker. Sonucuna bakilmaz.
    $null = Invoke-Godot $editor $import (Join-Path $logsDir 'import-1') $buildTimeoutSec
    $second = Invoke-Godot $editor $import (Join-Path $logsDir 'import-2') $buildTimeoutSec
    if ($second.Failure) {
        throw "Godot import failed, $($second.Failure)"
    }
    Write-Host 'Godot: export'
    $export = Invoke-Godot $editor @('--headless', '--path', $projectDir, '--export-release', 'bench', $godotExe) `
        (Join-Path $logsDir 'export') $buildTimeoutSec
    if ($export.Failure) {
        throw "Godot export failed, $($export.Failure)"
    }
    foreach ($name in 'crowd_bench.exe', 'crowd_bench.pck', 'crowd_bench.dll') {
        if (-not (Test-Path -LiteralPath (Join-Path $exportDir $name))) {
            throw "Godot export did not write $name, see $logsDir"
        }
    }

    # Betik hatasi olan proje hic kapanmaz ve her birlesim zaman asimini beklerdi. Ana betik butun surumleri
    # yukledigi icin tek kisa calistirma yeter.
    $trial = Join-Path $logsDir 'trial'
    Remove-Item -Path "$trial.*" -Force
    Write-PoolSize 1
    $check = Invoke-Godot $godotExe (Get-GodotArguments 'nodes_gd' 100 1 $trial) $trial 60
    if ($check.Failure -or -not (Test-Path -LiteralPath "$trial.json")) {
        throw "the exported project does not run, $($check.Failure) $(Get-LogTail @("$trial.err.txt", "$trial.out.txt"))"
    }
}

# --- Olcum ---

# 1 ve 8 thread birinci L3 grubunda, fazlasi butun cekirdeklerde.
function Get-ProcessMask([int]$ThreadCount) {
    if ($ThreadCount -le 8) { [long]65535 } else { [long]4294967295 }
}

# Sonuc dosyasi istenen olcume ait degilse nedeni, aitse $null.
function Get-ResultProblem([string]$Base, [string]$Variant, [int]$AgentCount, [int]$ThreadCount) {
    if (-not (Test-Path -LiteralPath "$Base.json")) {
        return (T 'sonu\u00e7 dosyas\u0131 yok: ') + (Get-LogTail @("$Base.err.txt", "$Base.out.txt"))
    }
    $result = Read-Json "$Base.json"
    if ($result.variant -ne $Variant -or $result.agents -ne $AgentCount -or $result.threads -ne $ThreadCount) {
        return (T 'sonu\u00e7 ba\u015fka bir birle\u015fime ait')
    }
    if (-not $result.release_build) {
        return (T 'yay\u0131n derlemesi de\u011fil')
    }
    $mask = '0x{0:X}' -f (Get-ProcessMask $ThreadCount)
    if ($result.process_mask -ne $mask) {
        return (T '\u00e7ekirdek maskesi {0}, beklenen {1}') -f $result.process_mask, $mask
    }
    if ($result.steps_done -gt $warmupSteps -and -not (Test-Path -LiteralPath "$Base.bin")) {
        return (T 'durum dosyas\u0131 yok')
    }
    return $null
}

function Invoke-Combination([string]$Variant, [int]$AgentCount, [int]$ThreadCount) {
    $base = Join-Path $runsDir "$Variant-$AgentCount-$ThreadCount"
    # Yarida kalan calistirma eski sonucla karismasin.
    Remove-Item -Path "$base.*" -Force
    $load = $null
    $failure = $null
    try {
        if ($Variant -ne 'wimble') {
            Write-PoolSize $ThreadCount
        }
        $load = Measure-CpuLoad
        # Baslatilan surec maskeyi devralir, sonradan ayarlamak yarisli olurdu.
        Set-OwnAffinity ([IntPtr](Get-ProcessMask $ThreadCount))
        if ($Variant -eq 'wimble') {
            $run = Invoke-Program $wimbleExe @('--crowd', '--agents', "$AgentCount", '--threads', "$ThreadCount",
                '--out', "$base.json", '--state', "$base.bin") $base $runTimeoutSec
        }
        else {
            $run = Invoke-Godot $godotExe (Get-GodotArguments $Variant $AgentCount $ThreadCount $base) $base $runTimeoutSec
        }
        $failure = $run.Failure
        if (-not $failure) {
            $failure = Get-ResultProblem $base $Variant $AgentCount $ThreadCount
        }
    }
    catch {
        $failure = $_.Exception.Message
    }
    finally {
        Set-OwnAffinity $originalAffinity
    }
    $record = [ordered]@{
        variant = $Variant
        agents = $AgentCount
        threads = $ThreadCount
        measured_at = (Get-Date).ToString('yyyy-MM-ddTHH:mm:ss')
        cpu_load_percent = $load
        failure = $failure
    }
    Write-Text "$base.run.json" (ConvertTo-Json -InputObject $record)
    if ($failure) {
        Write-Host "  FAILED: $failure" -ForegroundColor Red
    }
}

# --- Rapor ---

# Tanimlar wimble_bench'inkilerle ayni (bench/bench.cpp).
function Get-Statistics([double[]]$Samples) {
    $sorted = [double[]]$Samples.Clone()
    [Array]::Sort($sorted)
    $n = $sorted.Length
    $middle = $sorted[[int][math]::Floor(($n - 1) / 2)] + $sorted[[int][math]::Floor($n / 2)]
    [pscustomobject]@{
        Median = $middle / 2
        P99 = $sorted[[int][math]::Floor(($n * 99 + 99) / 100) - 1]
        Min = $sorted[0]
    }
}

function Read-Rows {
    foreach ($file in @(Get-ChildItem -LiteralPath $runsDir -Filter '*.run.json')) {
        $run = Read-Json $file.FullName
        $name = $file.Name.Substring(0, $file.Name.Length - '.run.json'.Length)
        $row = [pscustomobject][ordered]@{
            name = $name
            variant = $run.variant
            agents = [int]$run.agents
            threads = [int]$run.threads
            measured_at = $run.measured_at
            status = 'failed' # ok, partial, skipped, failed
            reason = $run.failure
            steps_done = $null
            median_ms = $null
            p99_ms = $null
            min_ms = $null
            serial_median_ms = $null
            wimble_median_ms = $null # ayni thread sayisi, ayni adimlar
            wimble_ratio = $null
            fastest_wimble_threads = $null
            fastest_wimble_ratio = $null
            cpu_ms_per_step = $null
            private_base_bytes = $null
            private_bytes_per_agent = $null
            validity = 'unchecked' # reference, valid, invalid, unchecked
            deviating_ratio = $null
            max_deviation_m = $null
            goal_mismatches = $null
            cpu_load_percent = $run.cpu_load_percent
        }
        if (-not $run.failure) {
            $result = Read-Json (Join-Path $runsDir "$name.json")
            $samples = [double[]]@($result.step_ns)
            $row.steps_done = [int]$result.steps_done
            if ($samples.Length -lt $minMeasuredSteps) {
                $row.status = 'skipped'
                $row.reason = (T 's\u00fcre s\u0131n\u0131r\u0131nda {0} ad\u0131m tamamland\u0131, \u00f6l\u00e7\u00fclen {1}, en az {2} gerekli') -f
                    $row.steps_done, $samples.Length, $minMeasuredSteps
            }
            else {
                $row.status = 'partial'
                if ($row.steps_done -ge $lastStep) {
                    $row.status = 'ok'
                }
                $statistics = Get-Statistics $samples
                $row.median_ms = $statistics.Median / 1e6
                $row.p99_ms = $statistics.P99 / 1e6
                $row.min_ms = $statistics.Min / 1e6
                $row.cpu_ms_per_step = 1000.0 * $result.cpu_cycles / $result.cycles_per_second / $samples.Length
                $row.private_base_bytes = $result.private_base_bytes
                $row.private_bytes_per_agent = ($result.private_end_bytes - $result.private_base_bytes) / $row.agents
                if ($result.PSObject.Properties['serial_ns']) {
                    $row.serial_median_ms = (Get-Statistics ([double[]]@($result.serial_ns))).Median / 1e6
                }
                $stepSamples[$name] = $samples
            }
        }
        $row
    }
}

function Set-Validity($Measured) {
    $reference = $Measured | Where-Object { $_.variant -eq 'wimble' } | Sort-Object threads | Select-Object -First 1
    if (-not $reference -or -not (Test-Path -LiteralPath $wimbleExe)) {
        return
    }
    foreach ($row in $Measured) {
        if ($row.name -eq $reference.name) {
            $row.validity = 'reference'
            continue
        }
        $check = Invoke-Program $wimbleExe @('--crowd-compare', (Join-Path $runsDir "$($reference.name).bin"),
            (Join-Path $runsDir "$($row.name).bin")) (Join-Path $runsDir "$($row.name).compare") 60
        if (-not $check.Finished -or $check.ExitCode -notin 0, 1) {
            $row.status = 'failed'
            $row.reason = (T 'durum kar\u015f\u0131la\u015ft\u0131rmas\u0131 \u00e7al\u0131\u015fmad\u0131, ') + $check.Failure
            continue
        }
        $comparison = Read-Json $check.OutFile
        $row.validity = 'invalid'
        if ($check.ExitCode -eq 0) {
            $row.validity = 'valid'
        }
        $row.deviating_ratio = $comparison.deviating_ratio
        $row.max_deviation_m = $comparison.max_deviation_m
        $row.goal_mismatches = $comparison.goal_mismatches
    }
}

# Oranlar yalnizca gecerli sonuclar arasinda ve ayni adimlar uzerinden.
function Set-Ratios($Measured) {
    $trusted = @($Measured | Where-Object { $_.validity -in 'reference', 'valid' })
    $wimbleRows = @($trusted | Where-Object { $_.variant -eq 'wimble' })
    foreach ($row in $trusted) {
        $steps = $stepSamples[$row.name].Length
        $ownMedian = $row.median_ms
        $best = $null
        foreach ($wimbleRow in $wimbleRows) {
            $wimbleSamples = $stepSamples[$wimbleRow.name]
            if ($wimbleSamples.Length -lt $steps) {
                continue
            }
            $median = (Get-Statistics $wimbleSamples[0..($steps - 1)]).Median / 1e6
            if ($wimbleRow.threads -eq $row.threads) {
                $row.wimble_median_ms = $median
                $row.wimble_ratio = $ownMedian / $median
            }
            if ($null -eq $best -or $median -lt $best) {
                $best = $median
                $row.fastest_wimble_threads = $wimbleRow.threads
                $row.fastest_wimble_ratio = $ownMedian / $median
            }
        }
    }
}

function Format-Number($Value, [int]$Digits, [string]$Suffix = '') {
    if ($null -eq $Value) {
        return '-'
    }
    ([double]$Value).ToString("N$Digits", $turkish) + $Suffix
}

function Format-Validity($Row) {
    if ($Row.status -eq 'failed') { return (T 'ba\u015far\u0131s\u0131z') }
    if ($Row.status -eq 'skipped') { return (T 'atland\u0131') }
    switch ($Row.validity) {
        'reference' { return 'referans' }
        'valid' { return (T 'ge\u00e7erli, sapan %') + (Format-Number (100.0 * $Row.deviating_ratio) 2) }
        'invalid' { return (T '**ge\u00e7ersiz**') }
    }
    return (T 'denetlenmedi')
}

function Format-Partial($Row) {
    if ($Row.status -eq 'ok') { return (T 'hay\u0131r') }
    if ($Row.status -ne 'partial') { return '-' }
    $text = (T 'k\u0131smi, 61-{0}') -f $Row.steps_done
    if ($null -ne $Row.wimble_median_ms) {
        $text += (T ', ayn\u0131 ad\u0131mlarda `wimble` {0} ms') -f (Format-Number $Row.wimble_median_ms 3)
    }
    return $text
}

function Get-AgentSection([int]$AgentCount, $Rows) {
    "## $(Format-Number $AgentCount 0) ajan"
    ''
    T '| S\u00fcr\u00fcm | Thread | Ortanca (ms) | p99 (ms) | En d\u00fc\u015f\u00fck (ms) | `wimble`''a oran | En h\u0131zl\u0131 `wimble`''a oran | Ad\u0131m ba\u015f\u0131na CPU (ms) | Taban bellek (MB) | Ajan ba\u015f\u0131na bellek (bayt) | Ge\u00e7erlilik | K\u0131smi mi |'
    '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|'
    foreach ($row in $Rows) {
        $baseMegabytes = $null
        if ($null -ne $row.private_base_bytes) {
            $baseMegabytes = $row.private_base_bytes / 1MB
        }
        $fastest = Format-Number $row.fastest_wimble_ratio 2 'x'
        if ($null -ne $row.fastest_wimble_threads) {
            $fastest += " ($($row.fastest_wimble_threads) thread)"
        }
        $cells = @(
            ('`' + $row.variant + '`')
            "$($row.threads)"
            (Format-Number $row.median_ms 3)
            (Format-Number $row.p99_ms 3)
            (Format-Number $row.min_ms 3)
            (Format-Number $row.wimble_ratio 2 'x')
            $fastest
            (Format-Number $row.cpu_ms_per_step 3)
            (Format-Number $baseMegabytes 1)
            (Format-Number $row.private_bytes_per_agent 0)
            (Format-Validity $row)
            (Format-Partial $row)
        )
        '| ' + ($cells -join ' | ') + ' |'
    }
    ''
    $loads = @($Rows | Where-Object { $null -ne $_.cpu_load_percent } | Sort-Object cpu_load_percent -Descending)
    if ($loads.Count -gt 0) {
        (T '\u00d6l\u00e7\u00fcmden \u00f6nceki CPU y\u00fck\u00fcn\u00fcn en y\u00fckse\u011fi: %{0} (`{1}`, {2} thread).') -f
            (Format-Number $loads[0].cpu_load_percent 1), $loads[0].variant, $loads[0].threads
        ''
    }
    $serial = @($Rows | Where-Object { $_.threads -gt 1 -and $null -ne $_.serial_median_ms })
    if ($serial.Count -gt 0) {
        $parts = @($serial | ForEach-Object { (T '{0} thread''de {1} ms') -f $_.threads, (Format-Number $_.serial_median_ms 3) })
        (T '`servers_cpp` ad\u0131m\u0131n\u0131n havuza verilmeyen k\u0131sm\u0131, ortanca: {0}.') -f ($parts -join ', ')
        ''
    }
    $notes = @(
        foreach ($row in $Rows) {
            $label = '- `{0}`, {1} thread: ' -f $row.variant, $row.threads
            if ($row.reason) {
                $label + ($row.reason -replace '\s+', ' ')
            }
            elseif ($row.validity -eq 'invalid') {
                $label + ((T 'sim\u00fclasyon `wimble` ile ayn\u0131 de\u011fil. 1 mm''den fazla sapan %{0}, en b\u00fcy\u00fck sapma {1} m, uyu\u015fmayan hedef {2}.') -f
                    (Format-Number (100.0 * $row.deviating_ratio) 2), (Format-Number $row.max_deviation_m 4), $row.goal_mismatches)
            }
        }
    )
    if ($notes.Count -gt 0) {
        $notes
        ''
    }
}

# Butun birlesimlerin sorunsuz olup olmadigini doner.
function Write-Report {
    $script:stepSamples = @{}
    $rows = @(Read-Rows | Sort-Object { $_.agents }, { $_.threads }, { [Array]::IndexOf($allVariants, $_.variant) })
    if ($rows.Count -eq 0) {
        throw "no results in $runsDir"
    }
    $groups = @($rows | Group-Object agents | Sort-Object { [int]$_.Name })
    foreach ($group in $groups) {
        $measured = @($group.Group | Where-Object { $_.status -in 'ok', 'partial' })
        Set-Validity $measured
        Set-Ratios $measured
    }

    $lines = @(
        T '# Godot kar\u015f\u0131la\u015ft\u0131rmas\u0131, sonu\u00e7lar'
        ''
        (T '{0} tarihinde `bench/godot/run.ps1` yazd\u0131. \u00d6l\u00e7\u00fcm\u00fcn kurallar\u0131: `docs/godot-karsilastirma.md`.') -f (Get-Date).ToString('dd.MM.yyyy HH:mm')
        ''
        T '- Oran, s\u00fcr\u00fcm\u00fcn ortancas\u0131n\u0131n ayn\u0131 ad\u0131mlardaki `wimble` ortancas\u0131na b\u00f6l\u00fcm\u00fcd\u00fcr: 2x, `wimble` iki kat h\u0131zl\u0131 demek. \u0130lk oran ayn\u0131 thread say\u0131s\u0131yla.'
        T '- Oran yaln\u0131zca sim\u00fclasyonu `wimble` ile ayn\u0131 \u00e7\u0131kan s\u00fcr\u00fcmler i\u00e7in yaz\u0131l\u0131r.'
        T '- CPU s\u00fcresi b\u00fct\u00fcn thread''lerin toplam\u0131d\u0131r ve Godot''da ad\u0131mlar\u0131n aras\u0131ndaki motor i\u015fini de i\u00e7erir.'
        ''
        foreach ($group in $groups) {
            Get-AgentSection ([int]$group.Name) $group.Group
        }
    )
    Write-Text (Join-Path $workDir 'report.md') (($lines -join "`n").TrimEnd() + "`n")
    $summary = [ordered]@{
        generated_at = (Get-Date).ToString('yyyy-MM-ddTHH:mm:ss')
        runs_directory = $runsDir
        runs = [object[]]$rows
    }
    Write-Text (Join-Path $workDir 'results.json') (ConvertTo-Json -InputObject $summary -Depth 5)

    $bad = @($rows | Where-Object { $_.status -eq 'failed' -or $_.validity -eq 'invalid' })
    foreach ($row in $bad) {
        Write-Host "not usable: $($row.name) ($($row.status), $($row.validity))" -ForegroundColor Red
    }
    $bad.Count -eq 0
}

# --- Akis ---

$originalAffinity = [Diagnostics.Process]::GetCurrentProcess().ProcessorAffinity
$exitCode = 0
try {
    $variantNames = @($Variants | ForEach-Object { $_ -split ',' } | ForEach-Object { $_.Trim() } | Where-Object { $_ })
    $agentCounts = @($Agents | ForEach-Object { $_ -split ',' } | ForEach-Object { [int]$_.Trim() })
    $threadCounts = @($Threads | ForEach-Object { $_ -split ',' } | ForEach-Object { [int]$_.Trim() })
    foreach ($name in $variantNames) {
        if ($allVariants -notcontains $name) {
            throw "unknown variant '$name', expected: $($allVariants -join ', ')"
        }
    }
    foreach ($directory in $workDir, $runsDir, $logsDir, $appDataDir) {
        New-Directory $directory
    }

    if (-not $ReportOnly) {
        if (-not $SkipBuild) {
            Build-Everything
        }
        foreach ($exe in $wimbleExe, $godotExe) {
            if (-not (Test-Path -LiteralPath $exe)) {
                throw "not found: $exe, run without -SkipBuild"
            }
        }
        # Ayni ajan ve thread sayisindaki surumler art arda: makinenin o anki yuku hepsini benzer etkiler.
        foreach ($agentCount in $agentCounts) {
            foreach ($threadCount in $threadCounts) {
                foreach ($name in $variantNames) {
                    if ($threadCount -ne 1 -and $threadedVariants -notcontains $name) {
                        continue
                    }
                    Write-Host "$name, $agentCount agents, $threadCount threads"
                    Invoke-Combination $name $agentCount $threadCount
                }
            }
        }
    }

    if (-not (Write-Report)) {
        $exitCode = 1
    }
    Write-Host "report: $(Join-Path $workDir 'report.md')"
}
catch {
    Write-Host "run.ps1: $($_.Exception.Message)" -ForegroundColor Red
    $exitCode = 1
}
finally {
    Set-OwnAffinity $originalAffinity
}
exit $exitCode
