# Compares the Godot versions of the crowd scene with wimble, docs/godot-comparison.md.
#
#   .\bench\godot\run.ps1                                     everything
#   .\bench\godot\run.ps1 -Agents 1000,10000 -Threads 1       a part of it
#   .\bench\godot\run.ps1 -SkipBuild -Variants wimble         without building
#   .\bench\godot\run.ps1 -ReportOnly                         only the report
#
# Each combination writes its own files under build\godot\runs. The report is made from all combinations found there, so
# the measurement can be done piece by piece.
#
# Exit code: 1 if the report has a failed or invalid combination or if the build broke.
[CmdletBinding()]
param(
    [string]$GodotEditor,
    [string]$GodotTemplate,
    [string]$GodotCppDir,
    # A string array, because powershell -File takes "1000,10000" for a single number.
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
$runTimeoutSec = 300 # the programs have their own limit of 60 seconds, setup and shutdown are outside it
$buildTimeoutSec = 180
$culture = [Globalization.CultureInfo]::InvariantCulture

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

# --- Process ---

# The Windows version of Godot is a GUI program, & does not wait for it.
function Invoke-Program([string]$Exe, [string[]]$Arguments, [string]$LogBase, [int]$TimeoutSec) {
    $out = "$LogBase.out.txt"
    $err = "$LogBase.err.txt"
    # Start-Process joins the arguments without quoting them.
    $quoted = @($Arguments | ForEach-Object { if ($_ -match '\s') { '"' + $_ + '"' } else { $_ } })
    $p = Start-Process -FilePath $Exe -ArgumentList $quoted -PassThru -NoNewWindow -RedirectStandardOutput $out -RedirectStandardError $err
    # If it is not read the exit code comes back empty.
    $null = $p.Handle
    $finished = $p.WaitForExit($TimeoutSec * 1000)
    if (-not $finished) {
        # The console version of the editor starts the real program in a separate process, both must close.
        Start-Process -FilePath 'taskkill.exe' -ArgumentList '/PID', $p.Id, '/T', '/F' -NoNewWindow -Wait `
            -RedirectStandardOutput "$LogBase.kill.out.txt" -RedirectStandardError "$LogBase.kill.err.txt"
        $null = $p.WaitForExit(10000)
    }
    $failure = $null
    if (-not $finished) {
        $failure = ('timeout, {0} seconds') -f $TimeoutSec
    }
    elseif ($p.ExitCode -ne 0) {
        $failure = 'exit code {0} (0x{0:X8})' -f $p.ExitCode
        $tail = Get-LogTail @($err, $out)
        if ($tail) {
            $failure = "${failure}: $tail"
        }
    }
    [pscustomobject]@{ ExitCode = $p.ExitCode; Finished = $finished; Failure = $failure; OutFile = $out }
}

# The last lines of the first non-empty file, on one line.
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

# Total CPU load over 1 second, percent. Get-Counter is not used, counter names change with the language of Windows.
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
    # kernel also includes the idle time.
    $total = ($kernel1 - $kernel0) + ($user1 - $user0)
    if ($total -le 0) {
        return 0.0
    }
    [math]::Round(100.0 * ($total - ($idle1 - $idle0)) / $total, 1)
}

# --- Build ---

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
    # PowerShell 5.1 can turn a stderr line of a native program into an error. Success is decided by the exit code.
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

    # Runs in the same process: the Visual Studio environment it loads stays valid for the cmake below.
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
    # Without a .godot folder the first import finishes its work and crashes while closing. Its result is not looked at.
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

    # A project with a script error never closes and every combination would wait for the timeout. The main script loads
    # all versions, so one short run is enough.
    $trial = Join-Path $logsDir 'trial'
    Remove-Item -Path "$trial.*" -Force
    Write-PoolSize 1
    $check = Invoke-Godot $godotExe (Get-GodotArguments 'nodes_gd' 100 1 $trial) $trial 60
    if ($check.Failure -or -not (Test-Path -LiteralPath "$trial.json")) {
        throw "the exported project does not run, $($check.Failure) $(Get-LogTail @("$trial.err.txt", "$trial.out.txt"))"
    }
}

# --- Measurement ---

# 1 and 8 threads in the first L3 group, more than that on all cores.
function Get-ProcessMask([int]$ThreadCount) {
    if ($ThreadCount -le 8) { [long]65535 } else { [long]4294967295 }
}

# The reason if the result file does not belong to the requested measurement, $null if it does.
function Get-ResultProblem([string]$Base, [string]$Variant, [int]$AgentCount, [int]$ThreadCount) {
    if (-not (Test-Path -LiteralPath "$Base.json")) {
        return 'no result file: ' + (Get-LogTail @("$Base.err.txt", "$Base.out.txt"))
    }
    $result = Read-Json "$Base.json"
    if ($result.variant -ne $Variant -or $result.agents -ne $AgentCount -or $result.threads -ne $ThreadCount) {
        return 'the result belongs to another combination'
    }
    if (-not $result.release_build) {
        return 'not a release build'
    }
    $mask = '0x{0:X}' -f (Get-ProcessMask $ThreadCount)
    if ($result.process_mask -ne $mask) {
        return ('core mask {0}, expected {1}') -f $result.process_mask, $mask
    }
    if ($result.steps_done -gt $warmupSteps -and -not (Test-Path -LiteralPath "$Base.bin")) {
        return 'no state file'
    }
    return $null
}

function Invoke-Combination([string]$Variant, [int]$AgentCount, [int]$ThreadCount) {
    $base = Join-Path $runsDir "$Variant-$AgentCount-$ThreadCount"
    # An interrupted run must not be mixed with an old result.
    Remove-Item -Path "$base.*" -Force
    $load = $null
    $failure = $null
    try {
        if ($Variant -ne 'wimble') {
            Write-PoolSize $ThreadCount
        }
        $load = Measure-CpuLoad
        # The started process inherits the mask, setting it afterwards would be a race.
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

# --- Report ---

# The definitions are the same as those of wimble_bench (bench/bench.cpp).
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
            wimble_median_ms = $null # the same thread count, the same steps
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
                $row.reason = '{0} steps finished within the time limit, {1} measured, at least {2} needed' -f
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
            $row.reason = 'the state comparison did not run, ' + $check.Failure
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

# Ratios only between valid results and over the same steps.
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
    ([double]$Value).ToString("N$Digits", $culture) + $Suffix
}

function Format-Validity($Row) {
    if ($Row.status -eq 'failed') { return 'failed' }
    if ($Row.status -eq 'skipped') { return 'skipped' }
    switch ($Row.validity) {
        'reference' { return 'reference' }
        'valid' { return 'valid, ' + (Format-Number (100.0 * $Row.deviating_ratio) 2) + '% deviate' }
        'invalid' { return '**invalid**' }
    }
    return 'not checked'
}

function Format-Partial($Row) {
    if ($Row.status -eq 'ok') { return 'no' }
    if ($Row.status -ne 'partial') { return '-' }
    $text = 'partial, 61-{0}' -f $Row.steps_done
    if ($null -ne $Row.wimble_median_ms) {
        $text += ', `wimble` {0} ms in the same steps' -f (Format-Number $Row.wimble_median_ms 3)
    }
    return $text
}

function Get-AgentSection([int]$AgentCount, $Rows) {
    "## $(Format-Number $AgentCount 0) agents"
    ''
    '| Version | Threads | Median (ms) | p99 (ms) | Minimum (ms) | Ratio to `wimble` | Ratio to the fastest `wimble` | CPU per step (ms) | Base memory (MB) | Memory per agent (bytes) | Validity | Partial |'
    '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|'
    foreach ($row in $Rows) {
        $baseMegabytes = $null
        if ($null -ne $row.private_base_bytes) {
            $baseMegabytes = $row.private_base_bytes / 1MB
        }
        $fastest = Format-Number $row.fastest_wimble_ratio 2 'x'
        if ($null -ne $row.fastest_wimble_threads) {
            $fastest += " ($($row.fastest_wimble_threads) threads)"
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
        'The highest CPU load before a measurement: {0}% (`{1}`, {2} threads).' -f
            (Format-Number $loads[0].cpu_load_percent 1), $loads[0].variant, $loads[0].threads
        ''
    }
    $serial = @($Rows | Where-Object { $_.threads -gt 1 -and $null -ne $_.serial_median_ms })
    if ($serial.Count -gt 0) {
        $parts = @($serial | ForEach-Object { '{1} ms with {0} threads' -f $_.threads, (Format-Number $_.serial_median_ms 3) })
        'The part of the `servers_cpp` step not given to the pool, median: {0}.' -f ($parts -join ', ')
        ''
    }
    $notes = @(
        foreach ($row in $Rows) {
            $label = '- `{0}`, {1} thread: ' -f $row.variant, $row.threads
            if ($row.reason) {
                $label + ($row.reason -replace '\s+', ' ')
            }
            elseif ($row.validity -eq 'invalid') {
                $label + ('the simulation is not the same as `wimble`. {0}% deviate by more than 1 mm, largest deviation {1} m, goals that do not match {2}.' -f
                    (Format-Number (100.0 * $row.deviating_ratio) 2), (Format-Number $row.max_deviation_m 4), $row.goal_mismatches)
            }
        }
    )
    if ($notes.Count -gt 0) {
        $notes
        ''
    }
}

# Returns whether all combinations are free of problems.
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
        '# Godot comparison, results'
        ''
        'Written by `bench/godot/run.ps1` on {0}. The rules of the measurement: `docs/godot-comparison.md`.' -f (Get-Date).ToString('yyyy-MM-dd HH:mm')
        ''
        '- The ratio is the median of the version divided by the median of `wimble` in the same steps: 2x means `wimble` is twice as fast. The first ratio is with the same thread count.'
        '- The ratio is written only for versions whose simulation came out the same as `wimble`.'
        '- The CPU time is the total of all threads and in Godot also includes the engine work between the steps.'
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

# --- Flow ---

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
        # Versions with the same agent and thread count run one after another: the machine's load at that moment affects
        # them all alike.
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
