# Heavier PhysX runs than bench.ps1, appended to the same csv.
# C: 8 and 16 regions in one instance (1000 bodies each). D: one region with 4000 bodies. E: 4 instances again.
param([int]$Seconds = 12, [string]$Out = "$PSScriptRoot\bench.csv")
$env:BENCH_OUT = $Out; $env:BENCH_SECONDS = $Seconds; $env:BENCH_DROPZ = 40

function Run([string]$tag, [int]$regions, [int]$threads, [int]$bodies) {
    $env:BENCH_TAG = $tag; $env:BENCH_SCENES = $regions; $env:BENCH_THREADS = $threads; $env:BENCH_BODIES = $bodies
    dotnet test -c Release --no-build --filter "FullyQualifiedName~PhysXBench" | Out-Null
}

foreach ($regions in 8, 16) { foreach ($threads in 0, 1, 4) { Write-Host "C: $regions regions, WT $threads"; Run "C" $regions $threads 1000 } }
foreach ($threads in 0, 1, 2, 4, 8) { Write-Host "D: 4000 bodies, WT $threads"; Run "D" 1 $threads 4000 }

$env:BENCH_BODIES = 1000; $env:BENCH_SCENES = 1
foreach ($threads in 0, 1) {
    Write-Host "E: 4 instances, WT $threads"
    $env:BENCH_TAG = "B4"; $env:BENCH_THREADS = $threads
    1..4 | ForEach-Object { Start-Process dotnet -ArgumentList 'test -c Release --no-build --filter "FullyQualifiedName~PhysXBench"' -NoNewWindow -PassThru -RedirectStandardOutput "$env:TEMP\bench_$_.log" } | Wait-Process
}
Write-Host "done"
