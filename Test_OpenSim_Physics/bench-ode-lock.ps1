# ubODE with the process-wide static SimulationLock (lock) vs. one lock per region (nolock).
# Same bowl drop as bench-engines.ps1. Pass the two builds of OpenSim.Region.PhysicsModule.ubOde.dll.
param([string]$LockDll, [string]$NoLockDll, [int]$Seconds = 12, [int]$Repeats = 3, [string]$Out = "$PSScriptRoot\bench-ode-lock.csv")

Set-Content $Out "tag,regions,threads,bodies,region,ms_per_sim_s,max_frame_ms,sim_s,slow_frames,meanZ,balls_through,cubes_through,through_on_grid"
$env:BENCH_OUT = $Out; $env:BENCH_SECONDS = $Seconds; $env:BENCH_DROPZ = 40; $env:BENCH_ENGINE = "ubODE"; $env:BENCH_THREADS = 0

foreach ($rep in 1..$Repeats) {
    foreach ($v in @(@{tag = "lock"; dll = $LockDll }, @{tag = "nolock"; dll = $NoLockDll })) {
        foreach ($regions in 1, 4, 16) {
            $env:BENCH_UBODE_DLL = $v.dll; $env:BENCH_TAG = "$($v.tag)-$rep"; $env:BENCH_SCENES = $regions; $env:BENCH_BODIES = 1000
            Write-Host "$($v.tag) rep $rep regions $regions"
            dotnet test -c Release --no-build --filter "FullyQualifiedName~PhysXBench" | Select-String "Passed!|Failed!|error|Exception" | ForEach-Object { Write-Host "  $_" }
        }
    }
}
Write-Host "done: $Out"
