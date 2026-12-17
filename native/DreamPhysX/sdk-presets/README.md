# PhysX SDK presets for DreamPhysX

Copy these into the PhysX SDK's `physx/buildtools/presets/public/` and run `generate_projects.bat <name>`.

- `vc18win64-cpu-only.xml`: VS 2026, CPU only (needs the local vc18 patch to the SDK's cmake_generate_projects.py).
- `vc17win64-gpu.xml`: VS 2022 Build Tools (v143) + CUDA 12.8, makes `PhysXGpu_64.dll` (sm 80-120: RTX 30xx and newer).
  CUDA only plugs into VS 2022, and the SDK's batch file does not find Build Tools on its own. Before generating, set
  `VS170COMNTOOLS=<BuildTools>\Common7\Tools\`, `CMAKE_GENERATOR_INSTANCE=<BuildTools>` and `CUDA_PATH_V12_8`.
  Then build `compiler\vc17win64-gpu\PhysXSDK.sln` (release, x64) with Build Tools' MSBuild (about 4 minutes),
  and `build.ps1 -Preset vc17win64-gpu`.
