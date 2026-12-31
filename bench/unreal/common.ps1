# Shared work of run.ps1 and run_physics.ps1. Not run on its own, it is loaded with $Engine, $root, $work and $project
# already defined.

function Build-Project {
    # Unreal writes its intermediate files next to the project, so the build happens in the copy under build/.
    $null = New-Item -ItemType Directory -Force -Path $project
    Copy-Item -Path "$PSScriptRoot\CrowdBench.uproject", "$PSScriptRoot\Config", "$PSScriptRoot\Source" -Destination $project -Recurse -Force
    $module = Join-Path $project 'Source\CrowdBench'
    $null = New-Item -ItemType Directory -Force -Path "$module\Shared\crowd", "$module\Shared\wimble\core"
    Copy-Item "$root\bench\godot\extension\crowd_model.cpp" $module -Force
    Copy-Item "$root\bench\godot\extension\crowd_model.h" "$module\Shared" -Force
    Copy-Item "$root\samples\crowd\random.h" "$module\Shared\crowd" -Force
    Copy-Item "$root\samples\physics\scene_format.h" "$module\Shared" -Force
    Copy-Item "$root\engine\wimble\core\types.h" "$module\Shared\wimble\core" -Force
    $log = Join-Path $work 'uat.log'
    & "$Engine\Engine\Build\BatchFiles\RunUAT.bat" BuildCookRun "-project=$project\CrowdBench.uproject" -noP4 -platform=Win64 `
        -clientconfig=Shipping -build -cook -stage -pak -archive "-archivedirectory=$work\package" -unattended -utf8output -nodebuginfo |
        Out-File -Encoding utf8 $log
    if ($LASTEXITCODE) { throw "The Unreal build failed, log: $log" }
}

function Measure-CpuLoad {
    return [double](Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='_Total'").PercentProcessorTime
}

# Waits at most two minutes if the machine has other work. Against work that starts during the measurement, the median
# of the rounds is taken.
function Wait-QuietCpu {
    for ($i = 0; $i -lt 60 -and (Measure-CpuLoad) -gt 12; ++$i) { Start-Sleep 2 }
    if ($i -eq 60) { $script:busy++ }
}
