# Test_OpenSim_Physics

Tests and a benchmark for OpenSim's physics engines: **PhysX** (this add-on), **ubODE** and **BulletSim**.
It needs no viewer, no database and no running region. Each test builds a physics scene the way a region does,
through the engine's own OpenSim module, and drives it directly.

It has two parts:

1. **PhysX unit tests**: the 30 NUnit 3 tests in `../Tests/PhysXSceneTests.cs`. They cover start-up, terrain,
   prims, avatars, vehicles, ray casts and more.
2. **Physics benchmark** (`PhysXBench.cs`): a "bowl drop" that runs on any of the three engines. It measures how
   much CPU physics costs and whether objects fall through the ground.

The project is not in `prebuild.xml`, so a normal OpenSim build does not compile it.
OpenSim's own test projects use NUnit 2.5.9, which current test runners can't drive, so this one uses NUnit 3.

## Requirements

- Windows x64 and the .NET 8 SDK (or newer).
- An OpenSim tree that has been built, so `bin/` holds the OpenSim assemblies, including
  `OpenSim.Region.PhysicsModule.PhysX.dll` (built from this add-on), `lib64/ubode.dll` and `lib64/BulletSim.dll`.

The project expects to sit at `addon-modules/PhysX/Test_OpenSim_Physics`, and finds `bin/` three folders up.
If your `bin` is somewhere else:

    dotnet build -c Release -p:OpenSimBin=D:\path\to\opensim\bin\

You can also set the `OPENSIM_BIN` environment variable, which wins at run time. Nothing is copied out of `bin`:
`BinResolver.cs` loads OpenSim's assemblies straight from it.

## Run the unit tests

    cd addon-modules\PhysX\Test_OpenSim_Physics
    dotnet build -c Release
    dotnet test -c Release --no-build

Expected: `Passed: 30`. It takes about 2 minutes.

## Run the benchmark

The benchmark test is marked `Explicit`, so a plain `dotnet test` skips it. Run it by name, and set what to test
with environment variables:

    $env:BENCH_ENGINE = "ubODE"      # PhysX (default), ubODE or BulletSim
    $env:BENCH_SCENES = 4            # regions in this one process, i.e. one OpenSim.exe
    dotnet test -c Release --no-build --filter "FullyQualifiedName~PhysXBench"

### What it does

Each region is 256 x 256 m with a bowl-shaped terrain. Half-metre balls and cubes are dropped into it from 40 m
and left to settle. Each region runs on its own thread, the way region heartbeats do, and calls `Simulate` every
0.0909 s, OpenSim's normal frame time. The time spent inside `Simulate` is measured.

### What the numbers mean

The main result is **ms of physics per simulated second**, for each region.

- 1000 means physics takes all of the region's time. Over 1000, the region can't keep up and slows down.
- Lower is better. A healthy region is well under 1000, because scripts and networking need time too.
- When regions in one process wait for each other (a shared lock), that waiting counts too.
  That is how this benchmark found ubODE's process-wide `SimulationLock`.

### Settings (environment variables)

| Variable | Default | Meaning |
|---|---|---|
| `BENCH_ENGINE` | PhysX | `PhysX`, `ubODE` or `BulletSim` |
| `BENCH_SCENES` | 1 | regions in one process |
| `BENCH_BODIES` | 1000 | balls and cubes per region |
| `BENCH_SECONDS` | 15 | simulated seconds |
| `BENCH_THREADS` | 1 | PhysX `WorkerThreads` (0 = step on the region's own thread). Ignored by the other engines |
| `BENCH_DROPZ` | 40 | drop height in metres |
| `BENCH_MESH` | 0 | 1 = every other cube is a hollow box or a cylinder, which ubODE collides as a triangle mesh |
| `BENCH_UBODE_DLL` | | path to another build of `OpenSim.Region.PhysicsModule.ubOde.dll`, to compare two builds |
| `BENCH_TAG` | | label written in the first CSV column |
| `BENCH_OUT` | | CSV file to append one row per region to |
| `BENCH_DUMP` | | CSV file listing every body that fell through the terrain |

BulletSim runs with `UseSeparatePhysicsThread = false`, so its step is timed inside `Simulate` like the others.

### CSV columns

`tag, regions, threads, bodies, region, ms_per_sim_s, max_frame_ms, sim_s, slow_frames, meanZ, balls_through, cubes_through, through_on_grid`

- `ms_per_sim_s`: the main result, explained above.
- `max_frame_ms`: the slowest single frame.
- `sim_s`: simulated seconds the region managed in the time it had. Lower than asked means it fell behind.
- `slow_frames`: frames that took longer than one frame time (90.9 ms).
- `meanZ`: the average height the bodies settled at. It should be the same for every run of the same terrain.
- `balls_through`, `cubes_through`: bodies that ended up under the terrain. Should be 0.
- `through_on_grid`: how many of those were dropped exactly on a whole metre (a terrain-seam check).

### Scripts

Run these from this folder after `dotnet build -c Release`. Each writes or appends to a CSV beside it.

| Script | What it runs |
|---|---|
| `bench.ps1` | PhysX: 1, 2, 4 regions in one process x WorkerThreads 0, 1, 2, 4; then 1, 2, 4 separate processes |
| `bench-stress.ps1` | PhysX: 8 and 16 regions, 4000 bodies in one region, 4 processes |
| `bench-engines.ps1` | PhysX, ubODE and BulletSim side by side: 1, 4, 16 regions, 4000 bodies, 4 processes |
| `bench-ode-lock.ps1 -LockDll a.dll -NoLockDll b.dll` | two builds of ubODE's managed module against each other at 1, 4, 16 regions |

The CSV files here are results from one 16-core Windows PC (November 2026). Use them to see the shape of the
results. Compare numbers only between runs made on the same machine.

## Results so far (16-core PC, 1000 bodies per region)

- PhysX, ubODE and BulletSim all keep up with one region. PhysX is the cheapest.
- ubODE with the stock `ubode.dll` (opensim-libs OS0.13.4) slowed badly with many regions in one process:
  16 regions cost 2700 to 2900 ms each, so the regions ran at 25 to 50% speed. The cause is one static
  `SimulationLock` for the whole process, which the native library needs because it shares state between ODE
  worlds. Removing the lock alone crashes in `dWorldQuickStep`.
- The fix is in `OpenSim/Region/PhysicsModules/ubOde/native/` (a native patch, a C# patch and build scripts).
  With it, 16 regions cost about 280 ms each, with no slow frames and no crashes.
  See `bench-ode-world-threading.csv`, and `native/README.md` there.
