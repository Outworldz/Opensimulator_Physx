#!/bin/sh
# Build the PhysX module into obj (never into the shared bin, which a running grid may be using)
# and run the test harness against that build. Usage: sh run-tests.sh [dotnet test filter]
set -e
here=$(cd "$(dirname "$0")" && pwd)
cd "$here"
# OutDir points the whole build at obj/testout: with only CopyBuildOutputToOutputDirectory=false the .pdb
# still went to bin and MSBuild's incremental clean DELETED bin's PhysX DLL (2026-12-11, PhysX regions dead).
dotnet build OpenSim.Region.PhysicsModule.PhysX.csproj -c Release -p:BuildProjectReferences=false \
    -p:OutDir="$here/obj/testout/" -v q -nologo | grep -E " error |Build succeeded"
dll="$(cd obj/Release && pwd -W)/OpenSim.Region.PhysicsModule.PhysX.dll"
cd Test_OpenSim_Physics
dotnet build -c Release -p:PhysXDll="$dll" -v q -nologo | grep -E " error |Build succeeded"
export PHYSX_DLL="$dll"
if [ -n "$1" ]; then
    dotnet test -c Release --no-build --filter "$1" --logger "console;verbosity=normal"
else
    dotnet test -c Release --no-build --logger "console;verbosity=normal"
fi
