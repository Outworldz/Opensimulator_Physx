# DreamPhysX: C API over NVIDIA PhysX 5 for the OpenSim PhysX module.
# Built by build.ps1, which finds the PhysX SDK and passes PHYSX_ROOT and PHYSX_LIBS.
cmake_minimum_required(VERSION 3.21)
project(DreamPhysX CXX)

set(PHYSX_ROOT "" CACHE PATH "The PhysX SDK's physx folder (has include/)")
set(PHYSX_LIBS "" CACHE PATH "The folder with PhysX's *_static_64.lib files")
option(DREAMPHYSX_GPU "PhysX was built with its GPU projects: use PhysXGpu_64.dll" OFF)
if(NOT EXISTS "${PHYSX_ROOT}/include/PxPhysicsAPI.h")
    message(FATAL_ERROR "PHYSX_ROOT does not point at the PhysX SDK physx folder: ${PHYSX_ROOT}")
endif()

add_library(DreamPhysX SHARED DreamPhysX.cpp DreamPhysX.h)
set_target_properties(DreamPhysX PROPERTIES
    CXX_STANDARD 17
    # /MT, like the PhysX libs: grid PCs need no VC++ runtime for this DLL.
    MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
target_include_directories(DreamPhysX PRIVATE "${PHYSX_ROOT}/include")
target_compile_definitions(DreamPhysX PRIVATE PX_PHYSX_STATIC_LIB DP_GPU=$<BOOL:${DREAMPHYSX_GPU}> $<$<NOT:$<CONFIG:Debug>>:NDEBUG>)
target_link_directories(DreamPhysX PRIVATE "${PHYSX_LIBS}")
target_link_libraries(DreamPhysX PRIVATE
    PhysXExtensions_static_64
    PhysXCharacterKinematic_static_64
    PhysX_static_64
    PhysXPvdSDK_static_64
    PhysXCooking_static_64
    PhysXCommon_static_64
    PhysXFoundation_static_64)
