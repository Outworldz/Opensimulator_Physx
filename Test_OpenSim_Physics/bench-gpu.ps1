# G5: PhysX on the CPU vs the NVIDIA GPU ([PhysX] UseGpu). Build first with run-tests.sh, and DreamPhysX with
# native/DreamPhysX/build.ps1 -Preset vc17win64-gpu so PhysXGpu_64.dll is beside it.
# 1. Rubble: welded walls (160 bricks each) hit hard. 2. Bowl drop: 1000 / 4000 bodies, 1 and 4 regions in one process.
param([int]$Seconds = 10, [string]$Out = "$PSScriptRoot\bench-gpu.csv")
Set-Location $PSScriptRoot
$env:PHYSX_DLL = (Resolve-Path "..\obj\test\OpenSim.Region.PhysicsModule.PhysX.dll").Path
$env:BENCH_SECONDS = $Seconds

function Run([string]$filter, [bool]$gpu) {
    $env:PHYSX_TEST_GPU = if ($gpu) { "1" } else { "0" }
    dotnet test -c Release --no-build --filter $filter --logger "console;verbosity=normal" |
        Select-String -Pattern "^\s*(rubble|PhysX-)" | ForEach-Object { Write-Host $_.Line.Trim() }
}

Set-Content $Out "# rubble: tag,bricks,ms_per_sim_s,max_frame_ms,slow_frames,joints_broken"
$env:BENCH_OUT = $Out
foreach ($walls in 1, 4) {
    $env:BENCH_WALLS = $walls
    foreach ($gpu in $false, $true) { $env:BENCH_TAG = "rubble$walls"; Run "FullyQualifiedName~WeldedRubbleBench" $gpu }
}

Add-Content $Out "# bowl: tag,regions,threads,bodies,region,ms_per_sim_s,max_frame_ms,sim_s,slow_frames,meanZ,balls_through,cubes_through,through_on_grid"
$env:BENCH_ENGINE = "PhysX"; $env:BENCH_THREADS = 0; $env:BENCH_DROPZ = 40
foreach ($case in @(@(1, 1000), @(1, 4000), @(4, 1000))) {
    $env:BENCH_SCENES = $case[0]; $env:BENCH_BODIES = $case[1]
    foreach ($gpu in $false, $true) {
        $env:BENCH_TAG = if ($gpu) { "GPU" } else { "CPU" }
        Run "FullyQualifiedName~PhysXBench" $gpu
    }
}
Remove-Item Env:PHYSX_TEST_GPU
Write-Host "done: $Out"
