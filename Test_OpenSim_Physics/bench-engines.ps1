# Same bowl drop on PhysX, ubODE and BulletSim. WorkerThreads only applies to PhysX (others run with it ignored).
# Per engine: 1, 4, 16 regions in one instance (1000 bodies each); 1 region with 4000 bodies; 4 separate instances.
param([int]$Seconds = 12, [string]$Out = "$PSScriptRoot\bench-engines.csv")

Set-Content $Out "tag,regions,threads,bodies,region,ms_per_sim_s,max_frame_ms,sim_s,slow_frames,meanZ,balls_through,cubes_through,through_on_grid"
$env:BENCH_OUT = $Out; $env:BENCH_SECONDS = $Seconds; $env:BENCH_DROPZ = 40

function Run([string]$engine, [string]$tag, [int]$regions, [int]$threads, [int]$bodies) {
    $env:BENCH_ENGINE = $engine; $env:BENCH_TAG = $tag; $env:BENCH_SCENES = $regions; $env:BENCH_THREADS = $threads; $env:BENCH_BODIES = $bodies
    Write-Host "$engine $tag regions $regions WT $threads bodies $bodies"
    dotnet test -c Release --no-build --filter "FullyQualifiedName~PhysXBench" | Out-Null
}

foreach ($engine in "PhysX", "ubODE", "BulletSim") {
    $wts = if ($engine -eq "PhysX") { 0, 4 } else { 0 }
    foreach ($wt in $wts) {
        foreach ($regions in 1, 4, 16) { Run $engine "R" $regions $wt 1000 }
        Run $engine "D" 1 $wt 4000
    }
    $env:BENCH_ENGINE = $engine; $env:BENCH_TAG = "I4"; $env:BENCH_SCENES = 1; $env:BENCH_THREADS = 0; $env:BENCH_BODIES = 1000
    Write-Host "$engine 4 instances"
    1..4 | ForEach-Object { Start-Process dotnet -ArgumentList 'test -c Release --no-build --filter "FullyQualifiedName~PhysXBench"' -NoNewWindow -PassThru -RedirectStandardOutput "$env:TEMP\bench_$_.log" } | Wait-Process
}
Write-Host "done: $Out"
