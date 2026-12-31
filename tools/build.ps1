[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('debug', 'release', 'asan', 'stress', 'arm64')]
    [string]$Preset,
    [switch]$Test,
    [switch]$Bench,
    [switch]$Clean
)

# PowerShell 5.1 can turn a stderr line of a native program into an error.
# So success is decided only by $LASTEXITCODE.
$ErrorActionPreference = 'Continue'

$root = Split-Path -Parent $PSScriptRoot
$buildDir = Join-Path $root "build\$Preset"
if ($Preset -eq 'arm64') {
    $arch = 'arm64'
    $component = 'Microsoft.VisualStudio.Component.VC.Tools.ARM64'
}
else {
    $arch = 'x64'
    $component = 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64'
}

function Import-VisualStudio {
    if ($env:VSCMD_ARG_TGT_ARCH -eq $arch -and (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
        return
    }
    $vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
    if (-not (Test-Path -LiteralPath $vswhere)) {
        throw "vswhere.exe not found: $vswhere"
    }
    $install = & $vswhere -latest -products '*' -requires $component -property installationPath |
        Select-Object -First 1
    if (-not $install) {
        throw "Visual Studio with the $arch C++ tools was not found (component $component)."
    }
    $bat = Join-Path $install 'Common7\Tools\VsDevCmd.bat'
    # If another architecture was loaded in the same session its PATH, LIB and INCLUDE values are cleared first.
    $reset = ''
    if ($env:VSCMD_ARG_TGT_ARCH) {
        $reset = "`"$bat`" -clean_env -no_logo >nul 2>nul & "
    }
    cmd /s /c "$reset`"$bat`" -arch=$arch -host_arch=x64 -no_logo >nul 2>nul && set" |
        ForEach-Object { if ($_ -match '^([^=]+)=(.*)$') { Set-Item -LiteralPath "Env:$($Matches[1])" -Value $Matches[2] } }
    foreach ($tool in 'cl.exe', 'cmake.exe', 'ninja.exe') {
        if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
            throw "$tool is not on PATH after loading $bat for $arch"
        }
    }
    # The compiler is at ...\bin\Hostx64\<target architecture>\cl.exe.
    $compiler = (Get-Command cl.exe).Source
    if ((Split-Path -Leaf (Split-Path -Parent $compiler)) -ne $arch) {
        throw "The $arch compiler is not installed: PATH has $compiler"
    }
}

function Assert-LastExit([string]$Step) {
    if ($LASTEXITCODE -ne 0) {
        throw "$Step failed with exit code $LASTEXITCODE"
    }
}

# The first one to read a newly built program waits for minutes, most likely because of the virus scan. Running it does
# not wait, but the DX12 debug layer reads the program's file and the tests would be stopped by the watchdog. Once it
# has been read there is no problem.
function Wait-ProgramsReadable([string[]]$Paths) {
    $noticeSeconds = 5
    $limitSeconds = 360
    # Opening the file can wait too, so a time limit can only be set with a separate process.
    $jobs = @(foreach ($path in $Paths) {
        Start-Job -Name (Split-Path -Leaf $path) -ArgumentList $path -ScriptBlock {
            param([string]$File)
            $ErrorActionPreference = 'Stop'
            $stream = [IO.File]::OpenRead($File)
            try { $stream.CopyTo([IO.Stream]::Null) } finally { $stream.Dispose() }
        }
    })
    $null = Wait-Job -Job $jobs -Timeout $noticeSeconds
    $waiting = @($jobs | Where-Object { $_.State -notin 'Completed', 'Failed' })
    if ($waiting) {
        Write-Host ('Waiting until {0} can be read, probably a virus scan of the new build (at most {1} minutes).' -f
            ($waiting.Name -join ', '), ($limitSeconds / 60))
        $null = Wait-Job -Job $jobs -Timeout ($limitSeconds - $noticeSeconds)
        $waiting = @($jobs | Where-Object { $_.State -notin 'Completed', 'Failed' })
        if ($waiting) {
            # The jobs are not stopped: a process waiting on the file cannot be ended, and Stop-Job would get stuck with
            # it.
            throw "$($waiting.Name -join ', ') could not be read in $($limitSeconds / 60) minutes, tests were not started."
        }
    }
    foreach ($job in $jobs) {
        if ($job.State -eq 'Failed') {
            throw "$($job.Name) cannot be read: $($job.ChildJobs[0].JobStateInfo.Reason.Message)"
        }
    }
    Remove-Job -Job $jobs
}

$exitCode = 0
Push-Location -LiteralPath $root
try {
    if ($Preset -eq 'arm64' -and ($Test -or $Bench)) {
        throw 'arm64 programs cannot run on this x64 machine, use -Preset arm64 without -Test and -Bench.'
    }

    Import-VisualStudio

    if ($Clean -and (Test-Path -LiteralPath $buildDir)) {
        Remove-Item -LiteralPath $buildDir -Recurse -Force -ErrorAction Stop
    }

    cmake --preset $Preset
    Assert-LastExit 'configure'

    cmake --build --preset $Preset
    Assert-LastExit 'build'

    if ($Test) {
        Wait-ProgramsReadable (Join-Path $buildDir 'wimble_tests.exe'), (Join-Path $buildDir 'wimble_viewer.exe')
        ctest --preset $Preset
        Assert-LastExit 'test'
    }

    if ($Bench) {
        $commit = git rev-parse --short HEAD
        Assert-LastExit 'git rev-parse'
        if (git status --porcelain) {
            $commit = "$commit-dirty"
        }
        $env:WIMBLE_COMMIT = $commit
        & (Join-Path $buildDir 'wimble_bench.exe') --json (Join-Path $buildDir 'bench.json')
        Assert-LastExit 'bench'
    }
}
catch {
    Write-Host "build.ps1: $($_.Exception.Message)" -ForegroundColor Red
    $exitCode = 1
}
finally {
    # If it stays in the session the next run by hand gets the old commit.
    Remove-Item Env:WIMBLE_COMMIT -ErrorAction SilentlyContinue
    Pop-Location
}
exit $exitCode
