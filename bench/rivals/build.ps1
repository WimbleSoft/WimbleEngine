# Builds the PhysX and Box3D sides of the physics comparison into build\rivals. Downloads nothing: both repositories must
# already be on the computer. PhysX is built for the processor only, with AVX2, static libraries and without its own
# samples. Afterwards: python bench\rivals\sweep.py physx "--solver tgs --iterations 5" --scenes S4
param(
    [string]$PhysX = 'C:\Projects\PhysX',
    [string]$Box3D
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $Box3D) { $Box3D = Join-Path $root '.tools\box3d' }
$work = Join-Path $root 'build\rivals'
$physxBuild = Join-Path $root 'build\rivals-physx'
foreach ($folder in $PhysX, $Box3D) {
    if (-not (Test-Path -LiteralPath $folder)) { throw "Not found: $folder" }
}

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$install = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath |
    Select-Object -First 1
if (-not $install) { throw 'Visual Studio with the x64 C++ tools was not found.' }
cmd /s /c "`"$install\Common7\Tools\VsDevCmd.bat`" -arch=x64 -host_arch=x64 -no_logo >nul 2>nul && set" |
    ForEach-Object { if ($_ -match '^([^=]+)=(.*)$') { Set-Item -LiteralPath "Env:$($Matches[1])" -Value $Matches[2] } }

function Invoke-Tool([string]$Step, [string[]]$Arguments) {
    # A warning on stderr must not stop the script in PowerShell 5.1, success is the exit code.
    $ErrorActionPreference = 'Continue'
    & cmake.exe @Arguments | Out-File -Encoding utf8 -Append "$work.log"
    if ($LASTEXITCODE) { throw "$Step failed, log: $work.log" }
}

$null = New-Item -ItemType Directory -Force -Path (Join-Path $root 'build')
Set-Content -Encoding utf8 -Path "$work.log" -Value "$PhysX $Box3D"
$physxRoot = ($PhysX -replace '\\', '/') + '/physx'
$libraries = ($physxBuild -replace '\\', '/')
# PhysX fixes /arch:SSE2 in its own files. The compiler reads _CL_ last, so this wins without touching the source.
$env:_CL_ = '/arch:AVX2'
try {
    Invoke-Tool 'Configuring PhysX' @('-G', 'Ninja Multi-Config', '-S', "$physxRoot/compiler/public", '-B', $libraries,
        '-DCMAKE_CONFIGURATION_TYPES=release', "-DPHYSX_ROOT_DIR=$physxRoot", '-DTARGET_BUILD_PLATFORM=windows',
        '-DPX_OUTPUT_ARCH=x86', '-DPX_BUILDSNIPPETS=OFF', '-DPX_BUILDPVDRUNTIME=OFF', '-DPX_GENERATE_GPU_PROJECTS=OFF',
        '-DPX_GENERATE_STATIC_LIBRARIES=ON', '-DNV_USE_STATIC_WINCRT=ON', '-DNV_USE_DEBUG_WINCRT=OFF',
        '-DPX_FLOAT_POINT_PRECISE_MATH=OFF', "-DPX_OUTPUT_LIB_DIR=$libraries", "-DPX_OUTPUT_BIN_DIR=$libraries")
    Invoke-Tool 'Building PhysX' @('--build', $libraries, '--config', 'release')
} finally { Remove-Item Env:_CL_ }
$library = Get-ChildItem -LiteralPath $physxBuild -Recurse -Filter 'PhysX_static_64.lib' | Select-Object -First 1
if (-not $library) { throw 'The PhysX libraries were not found after the build.' }

Invoke-Tool 'Configuring the programs' @('-G', 'Ninja', '-S', $PSScriptRoot, '-B', $work, '-DCMAKE_BUILD_TYPE=Release',
    "-DBOX3D_DIR=$($Box3D -replace '\\', '/')", "-DPHYSX_DIR=$($PhysX -replace '\\', '/')",
    "-DPHYSX_LIB_DIR=$($library.DirectoryName -replace '\\', '/')")
Invoke-Tool 'Building the programs' @('--build', $work)
Get-Item -LiteralPath "$work\physx_bench.exe", "$work\box3d_bench.exe" | ForEach-Object { $_.FullName }
