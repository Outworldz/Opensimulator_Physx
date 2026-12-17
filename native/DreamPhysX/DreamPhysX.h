/*
 * DreamPhysX: a small C API over NVIDIA PhysX 5 for the OpenSim PhysX module.
 * One function per PhysXApi.cs method, so the C# side stays a thin P/Invoke layer.
 * Handles are opaque pointers. Vectors and quaternions are plain floats
 * (x, y, z) and (x, y, z, w), the same layout as OpenMetaverse's Vector3 and Quaternion.
 * BSD-3, see LICENSE in the repo root. PhysX is NVIDIA's, BSD-3.
 */
#pragma once
#include <stdint.h>

#ifdef DREAMPHYSX_EXPORTS
#define DP_API extern "C" __declspec(dllexport)
#else
#define DP_API extern "C" __declspec(dllimport)
#endif

typedef struct DpVec3 { float x, y, z; } DpVec3;
typedef struct DpQuat { float x, y, z, w; } DpQuat;

/* Scene query categories in PxFilterData.word0 (match PhysXApi.cs). */
#define DP_QUERY_SOLID 1u
#define DP_QUERY_PHANTOM 2u
#define DP_QUERY_VOLUME_DETECT 4u
#define DP_QUERY_AGENT 8u
#define DP_CATEGORY_TERRAIN 16u

typedef struct DpContact
{
    void* actor0;
    void* actor1;
    DpVec3 position;
    DpVec3 normal;
    float depth;
} DpContact;

typedef struct DpRayHit
{
    void* actor;
    DpVec3 position;
    DpVec3 normal;
    float distance;
} DpRayHit;

typedef void (*DpContactCallback)(void* user, const DpContact* contact);
typedef void (*DpTriggerCallback)(void* user, void* triggerActor, void* otherActor, int entered);

/* Version of this API; bump when a signature changes. */
DP_API int dp_api_version(void);
/* 1 if this DLL was built with the GPU loader (PhysXGpu_64.dll can be used). */
DP_API int dp_has_gpu_support(void);
/* The PhysX SDK version, e.g. 0x05090100 for 5.9.1. */
DP_API uint32_t dp_physx_version(void);

/* Scene. useGpu: try CUDA (GPU rigid bodies + GPU broad phase); falls back to the CPU.
   Returns NULL on failure. */
DP_API void* dp_scene_create(DpVec3 gravity, uint32_t workerThreads, int useGpu,
    DpContactCallback onContact, DpTriggerCallback onTrigger, void* user);
/* 1 when the scene really runs on the GPU. */
DP_API int dp_scene_gpu(void* scene);
/* The CUDA device name, or "" when not on the GPU. */
DP_API const char* dp_scene_gpu_name(void* scene);
DP_API void dp_scene_release(void* scene);
DP_API void dp_scene_step(void* scene, float dt);
DP_API uint32_t dp_scene_actor_count(void* scene);

/* Terrain: heights indexed [y * sizeX + x]. Returns the height scale (0 on failure). */
DP_API float dp_terrain_set(void* scene, const float* heights, int sizeX, int sizeY);
DP_API void dp_terrain_remove(void* scene);
DP_API void* dp_terrain_actor(void* scene);

/* Shapes. A new shape belongs to the caller until attached to an actor. */
DP_API void* dp_shape_box(void* scene, DpVec3 halfExtents);
DP_API void* dp_shape_sphere(void* scene, float radius);
DP_API void* dp_shape_trimesh(void* scene, const void* vertices, int vertexStride, int vertexCount,
    const void* indices, int triangleStride, int indexCount, int* triangleCount);
DP_API void* dp_shape_convex(void* scene, const void* vertices, int vertexStride, int vertexCount, int* hullVertexCount);
/* kind: 0 solid, 1 phantom, 2 volume detect. */
DP_API void dp_shape_set_kind(void* shape, int kind);
DP_API void dp_shape_set_material(void* scene, void* shape, float friction, float restitution);
DP_API void dp_shape_set_local_pose(void* shape, DpVec3 position, DpQuat rotation);
DP_API void dp_shape_release(void* shape);

/* Actors. */
DP_API void* dp_actor_static(void* scene, DpVec3 position, DpQuat rotation, void* shape);
DP_API void* dp_actor_dynamic(void* scene, DpVec3 position, DpQuat rotation, void* shape, float mass);
DP_API void* dp_actor_kinematic(void* scene, DpVec3 position, DpQuat rotation, void* shape);
DP_API void dp_actor_attach_shape(void* actor, void* shape, DpVec3 localPosition, DpQuat localRotation);
DP_API void dp_actor_remove(void* scene, void* actor);
DP_API void dp_actor_set_pose(void* actor, DpVec3 position, DpQuat rotation);
DP_API void dp_actor_get_pose(void* actor, DpVec3* position, DpQuat* rotation);
DP_API void dp_actor_reset_filtering(void* scene, void* actor);
DP_API void dp_kinematic_target(void* actor, DpVec3 position, DpQuat rotation);

/* Dynamic bodies. mode: 0 force, 1 impulse, 2 velocity change, 3 acceleration (PxForceMode). */
DP_API void dp_body_get_velocities(void* body, DpVec3* linear, DpVec3* angular);
DP_API void dp_body_set_linear_velocity(void* body, DpVec3 v);
DP_API void dp_body_set_angular_velocity(void* body, DpVec3 v);
DP_API int dp_body_is_sleeping(void* body);
DP_API void dp_body_wake(void* body);
DP_API void dp_body_add_force(void* body, DpVec3 force, int mode);
DP_API void dp_body_add_torque(void* body, DpVec3 torque, int mode);
DP_API void dp_body_add_force_at_local_pos(void* body, DpVec3 force, DpVec3 localPos);
DP_API void dp_body_set_mass(void* body, float mass);
DP_API void dp_body_set_angular_locks(void* body, uint8_t locks);
DP_API void dp_body_set_chain(void* body, uint32_t positionIterations, uint32_t velocityIterations,
    float linearDamping, float angularDamping);

/* Joints (D6). */
DP_API void* dp_joint_create(void* scene, void* actor0, DpVec3 pos0, DpQuat rot0, void* actor1, DpVec3 pos1, DpQuat rot1);
DP_API void dp_joint_set_limits(void* joint, float slack, float swing, float twist, float stiffness, float damping);
DP_API void dp_joint_set_break(void* joint, float force, float torque);
DP_API int dp_joint_is_broken(void* joint);
DP_API void dp_joint_get_force(void* joint, DpVec3* force, DpVec3* torque);
DP_API void dp_joint_release(void* joint);

/* Character controllers (Z-up capsules). */
DP_API void* dp_character_create(void* scene, DpVec3 position, float radius, float height, float stepOffset, float slopeLimit);
DP_API uint8_t dp_character_move(void* scene, void* character, DpVec3 displacement, float dt);
DP_API void dp_character_set_step_offset(void* character, float stepOffset);
DP_API void* dp_character_actor(void* character);
DP_API DpVec3 dp_character_get_position(void* character);
DP_API void dp_character_set_position(void* character, DpVec3 position);
DP_API void dp_character_resize(void* character, float radius, float height);
DP_API void dp_character_release(void* character);

/* Queries. Return the number of hits written. */
DP_API int dp_overlap_capsule(void* scene, DpVec3 center, float radius, float halfHeight, uint32_t categoryMask,
    void** hits, int maxHits);
/* Every shape along the ray, nearest first. */
DP_API int dp_raycast(void* scene, DpVec3 origin, DpVec3 direction, float length, uint32_t categoryMask,
    DpRayHit* hits, int maxHits);
