# Build DreamPhysX.dll. Usage: powershell -File build.ps1 [-Sdk <PhysX-SDK folder>] [-Preset vc18win64-cpu-only | vc17win64-gpu]
# Without -Sdk it looks for a folder named PhysX-SDK next to any parent folder of this script.
param([string]$Sdk = "", [string]$Preset = "vc18win64-cpu-only")
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

if (-not $Sdk) {
    $dir = $here
    while ($dir) {
        $try = Join-Path (Split-Path -Parent $dir) "PhysX-SDK"
        if (Test-Path (Join-Path $try "physx\include\PxPhysicsAPI.h")) { $Sdk = $try; break }
        $parent = Split-Path -Parent $dir
        if ($parent -eq $dir) { break }
        $dir = $parent
    }
}
if (-not $Sdk) { throw "PhysX SDK not found. Clone NVIDIA-Omniverse/PhysX as a folder named PhysX-SDK, or pass -Sdk." }
$physx = Join-Path $Sdk "physx"
$libs = Get-ChildItem (Join-Path $physx "bin") -Directory | Where-Object { $_.Name -like "win.x86_64.*.mt" } |
    ForEach-Object { Join-Path $_.FullName "release" } | Where-Object { Test-Path (Join-Path $_ "PhysX_static_64.lib") } |
    Select-Object -First 1
if (-not $libs) { throw "No PhysX static libs under $physx\bin. Build the SDK with preset $Preset first." }

# VS 2026's CMake knows the VS 2026 generator; an older cmake on PATH may not.
$vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -property installationPath
$cmake = Join-Path $vs "Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
if (-not (Test-Path $cmake)) { $cmake = "cmake" }

$build = Join-Path $here "build"
$gpu = if ($Preset -like "*cpu-only*") { "OFF" } else { "ON" }
& $cmake -S $here -B $build -A x64 "-DPHYSX_ROOT=$physx" "-DPHYSX_LIBS=$libs" "-DDREAMPHYSX_GPU=$gpu"
if ($LASTEXITCODE) { throw "cmake configure failed" }
& $cmake --build $build --config Release
if ($LASTEXITCODE) { throw "cmake build failed" }
$dll = Join-Path $build "Release\DreamPhysX.dll"
if ($gpu -eq "ON") {
    # DreamPhysX loads PhysXGpu_64.dll from its own folder: ship them side by side.
    $gpuDll = Join-Path $libs "PhysXGpu_64.dll"
    if (-not (Test-Path $gpuDll)) { throw "GPU build but no $gpuDll. Build the SDK with a GPU preset first." }
    Copy-Item $gpuDll (Join-Path $build "Release") -Force
}
Write-Host "Built $dll (GPU $gpu, PhysX libs: $libs)"
