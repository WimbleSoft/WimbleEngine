[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('debug', 'release', 'asan', 'stress', 'arm64')]
    [string]$Preset,
    [switch]$Test,
    [switch]$Bench,
    [switch]$Clean
)

# PowerShell 5.1, yerel programin stderr satirini hataya cevirebiliyor.
# Bu yuzden basariya yalnizca $LASTEXITCODE ile karar verilir.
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
    # Ayni oturumda baska bir mimari yuklenmisse onun PATH, LIB ve INCLUDE degerleri once temizlenir.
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
    # Derleyici ...\bin\Hostx64\<hedef mimari>\cl.exe yolunda durur.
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
    # Oturumda kalirsa sonraki elle calistirmaya eski commit yazilir.
    Remove-Item Env:WIMBLE_COMMIT -ErrorAction SilentlyContinue
    Pop-Location
}
exit $exitCode
