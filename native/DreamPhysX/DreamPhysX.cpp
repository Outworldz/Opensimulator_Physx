/*
 * DreamPhysX: C API over NVIDIA PhysX 5 for the OpenSim PhysX module (see DreamPhysX.h).
 * Each function mirrors one PhysXApi.cs method of the MagicPhysX version, so behaviour
 * stays the same; the new part is the optional GPU scene.
 * BSD-3, see LICENSE in the repo root.
 */
#define DREAMPHYSX_EXPORTS
#include "DreamPhysX.h"

#define NOMINMAX
#include <windows.h>
#include <cmath>
#include <mutex>
#include <map>
#include <string>
#include <algorithm>

#include "PxPhysicsAPI.h"
#if DP_GPU
#include "gpu/PxGpu.h"
#endif

using namespace physx;

namespace
{
    // ---- process-wide SDK, shared by every scene (one per region) ----
    PxDefaultAllocator g_allocator;
    PxDefaultErrorCallback g_errors;
    PxFoundation* g_foundation = nullptr;
    PxPhysics* g_physics = nullptr;
    int g_sceneCount = 0;
    std::mutex g_sdkLock;

#if DP_GPU
    // PhysXGpu_64.dll lives next to this DLL, not next to OpenSim.exe, so tell PhysX the full path.
    class GpuLoadHook : public PxGpuLoadHook
    {
    public:
        std::string path;
        const char* getPhysXGpuDllName() const override { return path.c_str(); }
    };
    GpuLoadHook g_gpuHook;
#endif

    std::string ThisDllFolder()
    {
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCSTR>(&ThisDllFolder), &self);
        char buf[MAX_PATH] = {};
        GetModuleFileNameA(self, buf, MAX_PATH);
        std::string p(buf);
        size_t slash = p.find_last_of("\\/");
        return slash == std::string::npos ? std::string() : p.substr(0, slash + 1);
    }

    inline PxVec3 V(const DpVec3& v) { return PxVec3(v.x, v.y, v.z); }
    inline DpVec3 D(const PxVec3& v) { return DpVec3{ v.x, v.y, v.z }; }
    inline PxQuat Q(const DpQuat& q) { return PxQuat(q.x, q.y, q.z, q.w); }
    inline PxTransform T(const DpVec3& p, const DpQuat& q) { return PxTransform(V(p), Q(q)); }

    // PhysX capsules lie along local X; this turns X into world Z.
    const PxQuat kCapsuleUpright(0.f, -0.70710678f, 0.f, 0.70710678f);
    // Height fields are Y-up locally: +90 degrees about X maps local Y to world +Z.
    const PxQuat kHeightFieldRotation(0.70710678f, 0.f, 0.f, 0.70710678f);

    /* A phantom touches only the land, as a physical phantom does in ubOde. Contact pairs ask for touch reports. */
    PxFilterFlags FilterShader(PxFilterObjectAttributes a0, PxFilterData d0, PxFilterObjectAttributes a1, PxFilterData d1,
        PxPairFlags& pairFlags, const void*, PxU32)
    {
        if (PxFilterObjectIsTrigger(a0) || PxFilterObjectIsTrigger(a1))
        {
            pairFlags = PxPairFlag::eTRIGGER_DEFAULT;
            return PxFilterFlag::eDEFAULT;
        }
        PxU32 categories = d0.word0 | d1.word0;
        if ((categories & DP_QUERY_PHANTOM) && !(categories & DP_CATEGORY_TERRAIN))
            return PxFilterFlag::eSUPPRESS;
        pairFlags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS
            | PxPairFlag::eNOTIFY_TOUCH_LOST | PxPairFlag::eNOTIFY_CONTACT_POINTS;
        return PxFilterFlag::eDEFAULT;
    }

    struct Scene;

    class Events : public PxSimulationEventCallback
    {
    public:
        Scene* scene = nullptr;
        void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
        void onWake(PxActor**, PxU32) override {}
        void onSleep(PxActor**, PxU32) override {}
        void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}
        void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 nbPairs) override;
        void onTrigger(PxTriggerPair* pairs, PxU32 count) override;
    };

    struct Scene
    {
        PxScene* scene = nullptr;
        PxDefaultCpuDispatcher* dispatcher = nullptr;
        PxCudaContextManager* cuda = nullptr;
        bool gpu = false;
        std::string gpuName;
        PxMaterial* defaultMaterial = nullptr;
        std::map<std::pair<float, float>, PxMaterial*> materials;
        PxHeightField* terrainField = nullptr;
        PxRigidStatic* terrainActor = nullptr;
        PxControllerManager* controllers = nullptr;
        PxFilterData controllerFilterData;
        PxControllerFilters controllerFilters;
        Events events;
        DpContactCallback onContact = nullptr;
        DpTriggerCallback onTrigger = nullptr;
        void* user = nullptr;

        PxCookingParams Cooking() const
        {
            PxCookingParams p(g_physics->getTolerancesScale());
            // GPU contact generation needs the GPU copy of meshes and hulls.
            p.buildGPUData = gpu;
            return p;
        }
    };

    void Events::onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 nbPairs)
    {
        if (!scene->onContact || nbPairs == 0)
            return;
        // One report per actor pair, from its first pair still touching (as the MagicPhysX version did).
        for (PxU32 i = 0; i < nbPairs; i++)
        {
            const PxContactPair& pair = pairs[i];
            if (!(pair.events & (PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS)))
                continue;       // touch lost: the empty-update cadence reports the end
            DpContact c = {};
            c.actor0 = header.actors[0];
            c.actor1 = header.actors[1];
            c.normal = DpVec3{ 0.f, 0.f, 1.f };
            PxContactPairPoint point;
            if (pair.extractContacts(&point, 1) > 0)
            {
                c.position = D(point.position);
                c.normal = D(point.normal);
                c.depth = -point.separation;
            }
            scene->onContact(scene->user, &c);
            return;
        }
    }

    void Events::onTrigger(PxTriggerPair* pairs, PxU32 count)
    {
        if (!scene->onTrigger)
            return;
        for (PxU32 i = 0; i < count; i++)
        {
            const PxTriggerPair& p = pairs[i];
            if (p.flags & (PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER | PxTriggerPairFlag::eREMOVED_SHAPE_OTHER))
                continue;
            bool entered = (p.status & PxPairFlag::eNOTIFY_TOUCH_FOUND);
            bool left = (p.status & PxPairFlag::eNOTIFY_TOUCH_LOST);
            if (entered || left)
                scene->onTrigger(scene->user, p.triggerActor, p.otherActor, entered ? 1 : 0);
        }
    }

    inline Scene* S(void* s) { return static_cast<Scene*>(s); }

    PxShape* NewShape(Scene* s, const PxGeometry& g)
    {
        return g_physics->createShape(g, *s->defaultMaterial, true,
            PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eSCENE_QUERY_SHAPE);
    }

    PxMaterial* Material(Scene* s, float friction, float restitution)
    {
        auto key = std::make_pair(friction, restitution);
        auto it = s->materials.find(key);
        if (it != s->materials.end())
            return it->second;
        PxMaterial* m = g_physics->createMaterial(friction, friction, restitution);
        // ubOde combines friction as sqrt(mu1 * mu2), so a frictionless side always wins.
        if (friction == 0.f)
            m->setFrictionCombineMode(PxCombineMode::eMIN);
        s->materials[key] = m;
        return m;
    }
}

DP_API int dp_api_version(void) { return 1; }
DP_API int dp_has_gpu_support(void) { return DP_GPU; }
DP_API uint32_t dp_physx_version(void) { return PX_PHYSICS_VERSION; }

// ---------------------------------------------------------------- scene

DP_API void* dp_scene_create(DpVec3 gravity, uint32_t workerThreads, int useGpu,
    DpContactCallback onContact, DpTriggerCallback onTrigger, void* user)
{
    {
        std::lock_guard<std::mutex> lock(g_sdkLock);
        if (g_sceneCount == 0)
        {
#if DP_GPU
            g_gpuHook.path = ThisDllFolder() + "PhysXGpu_64.dll";
            PxSetPhysXGpuLoadHook(&g_gpuHook);
#endif
            g_foundation = PxCreateFoundation(PX_PHYSICS_VERSION, g_allocator, g_errors);
            if (!g_foundation)
                return nullptr;
            g_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *g_foundation, PxTolerancesScale(), true, nullptr);
            if (!g_physics)
                return nullptr;
            PxInitExtensions(*g_physics, nullptr);
        }
        g_sceneCount++;
    }

    Scene* s = new Scene();
    s->onContact = onContact;
    s->onTrigger = onTrigger;
    s->user = user;
    s->events.scene = s;

    PxSceneDesc desc(g_physics->getTolerancesScale());
    desc.gravity = V(gravity);
    s->dispatcher = PxDefaultCpuDispatcherCreate(workerThreads);
    desc.cpuDispatcher = s->dispatcher;
    desc.filterShader = FilterShader;
    desc.simulationEventCallback = &s->events;
    desc.flags |= PxSceneFlag::eENABLE_PCM;

#if DP_GPU
    if (useGpu)
    {
        PxCudaContextManagerDesc cudaDesc;
        s->cuda = PxCreateCudaContextManager(*g_foundation, cudaDesc, PxGetProfilerCallback());
        if (s->cuda && !s->cuda->contextIsValid())
        {
            s->cuda->release();
            s->cuda = nullptr;
        }
        if (s->cuda)
        {
            desc.cudaContextManager = s->cuda;
            desc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
            desc.broadPhaseType = PxBroadPhaseType::eGPU;
            s->gpu = true;
            const char* name = s->cuda->getDeviceName();
            s->gpuName = name ? name : "CUDA";
        }
    }
#else
    (void)useGpu;   // this build has no GPU support: always the CPU
#endif

    s->scene = g_physics->createScene(desc);
    if (!s->scene && s->gpu)
    {
        // The GPU scene was refused: fall back to the CPU rather than no physics.
        desc.cudaContextManager = nullptr;
        desc.flags &= ~PxSceneFlags(PxSceneFlag::eENABLE_GPU_DYNAMICS);
        desc.broadPhaseType = PxBroadPhaseType::ePABP;
        s->gpu = false;
        s->gpuName.clear();
        s->scene = g_physics->createScene(desc);
    }
    s->defaultMaterial = g_physics->createMaterial(0.5f, 0.5f, 0.1f);
    if (!s->scene)
    {
        dp_scene_release(s);
        return nullptr;
    }
    return s;
}

DP_API int dp_scene_gpu(void* scene) { return S(scene)->gpu ? 1 : 0; }
DP_API const char* dp_scene_gpu_name(void* scene) { return S(scene)->gpuName.c_str(); }

DP_API void dp_scene_release(void* scene)
{
    Scene* s = S(scene);
    if (!s)
        return;
    if (s->scene)
    {
        if (s->controllers)
            s->controllers->release();     // before the scene
        s->controllers = nullptr;
        dp_terrain_remove(s);
        s->scene->release();
        s->scene = nullptr;
    }
    for (auto& m : s->materials)
        m.second->release();
    s->materials.clear();
    if (s->defaultMaterial)
        s->defaultMaterial->release();
    if (s->dispatcher)
        s->dispatcher->release();
    if (s->cuda)
        s->cuda->release();
    delete s;

    std::lock_guard<std::mutex> lock(g_sdkLock);
    if (--g_sceneCount == 0 && g_physics)
    {
        PxCloseExtensions();
        g_physics->release();
        g_physics = nullptr;
        g_foundation->release();
        g_foundation = nullptr;
    }
}

DP_API void dp_scene_step(void* scene, float dt)
{
    Scene* s = S(scene);
    s->scene->simulate(dt);
    s->scene->fetchResults(true);
}

DP_API uint32_t dp_scene_actor_count(void* scene)
{
    return S(scene)->scene->getNbActors(PxActorTypeFlag::eRIGID_STATIC | PxActorTypeFlag::eRIGID_DYNAMIC);
}

// ---------------------------------------------------------------- terrain

DP_API float dp_terrain_set(void* scene, const float* heights, int sizeX, int sizeY)
{
    Scene* s = S(scene);
    dp_terrain_remove(s);

    // S16 samples: 1 cm for ordinary terrain, coarser only when a point needs it.
    float maxAbs = 1.f;
    for (int i = 0; i < sizeX * sizeY; i++)
        maxAbs = std::max(maxAbs, std::fabs(heights[i]));
    float heightScale = std::max(0.01f, maxAbs / 32000.f);
    float inv = 1.f / heightScale;

    // Local X = row = world x; local Z = column; world y = (sizeY - 1) - column.
    PxHeightFieldSample* samples = new PxHeightFieldSample[(size_t)sizeX * sizeY]();
    for (int r = 0; r < sizeX; r++)
        for (int c = 0; c < sizeY; c++)
        {
            int y = sizeY - 1 - c;
            samples[(size_t)r * sizeY + c].height = (PxI16)std::lround(heights[(size_t)y * sizeX + r] * inv);
        }
    PxHeightFieldDesc hf;
    hf.nbRows = (PxU32)sizeX;
    hf.nbColumns = (PxU32)sizeY;
    hf.format = PxHeightFieldFormat::eS16_TM;
    hf.samples.stride = sizeof(PxHeightFieldSample);
    hf.samples.data = samples;
    s->terrainField = PxCreateHeightField(hf, g_physics->getPhysicsInsertionCallback());
    delete[] samples;
    if (!s->terrainField)
        return 0.f;

    PxHeightFieldGeometry geom(s->terrainField, PxMeshGeometryFlags(), heightScale, 1.f, 1.f);
    PxTransform pose(PxVec3(0.f, (float)(sizeY - 1), 0.f), kHeightFieldRotation);
    s->terrainActor = g_physics->createRigidStatic(pose);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*s->terrainActor, geom, *s->defaultMaterial,
        PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eSCENE_QUERY_SHAPE);
    if (shape)
    {
        dp_shape_set_kind(shape, 0);
        shape->setSimulationFilterData(PxFilterData(DP_CATEGORY_TERRAIN, 0, 0, 0));
    }
    s->scene->addActor(*s->terrainActor);
    return heightScale;
}

DP_API void dp_terrain_remove(void* scene)
{
    Scene* s = S(scene);
    if (s->terrainActor)
    {
        s->scene->removeActor(*s->terrainActor);
        s->terrainActor->release();
        s->terrainActor = nullptr;
    }
    if (s->terrainField)
    {
        s->terrainField->release();
        s->terrainField = nullptr;
    }
}

DP_API void* dp_terrain_actor(void* scene) { return S(scene)->terrainActor; }

// ---------------------------------------------------------------- shapes

DP_API void* dp_shape_box(void* scene, DpVec3 halfExtents)
{
    return NewShape(S(scene), PxBoxGeometry(halfExtents.x, halfExtents.y, halfExtents.z));
}

DP_API void* dp_shape_sphere(void* scene, float radius)
{
    return NewShape(S(scene), PxSphereGeometry(radius));
}

DP_API void* dp_shape_trimesh(void* scene, const void* vertices, int vertexStride, int vertexCount,
    const void* indices, int triangleStride, int indexCount, int* triangleCount)
{
    Scene* s = S(scene);
    *triangleCount = 0;
    PxTriangleMeshDesc desc;
    desc.points.data = vertices;
    desc.points.stride = (PxU32)vertexStride;
    desc.points.count = (PxU32)vertexCount;
    desc.triangles.data = indices;
    desc.triangles.stride = (PxU32)triangleStride;
    desc.triangles.count = (PxU32)(indexCount / 3);
    if (!desc.isValid())
        return nullptr;
    PxTriangleMesh* mesh = PxCreateTriangleMesh(s->Cooking(), desc, g_physics->getPhysicsInsertionCallback());
    if (!mesh)
        return nullptr;
    *triangleCount = (int)mesh->getNbTriangles();
    // Double-sided, as Bullet and ODE meshes are: a ground exported face-down still holds avatars.
    PxShape* shape = NewShape(s, PxTriangleMeshGeometry(mesh, PxMeshScale(), PxMeshGeometryFlag::eDOUBLE_SIDED));
    mesh->release();    // the shape holds its own reference
    return shape;
}

DP_API void* dp_shape_convex(void* scene, const void* vertices, int vertexStride, int vertexCount, int* hullVertexCount)
{
    Scene* s = S(scene);
    *hullVertexCount = 0;
    PxConvexMeshDesc desc;
    desc.points.data = vertices;
    desc.points.stride = (PxU32)vertexStride;
    desc.points.count = (PxU32)vertexCount;
    desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;
    if (s->gpu)
        desc.vertexLimit = 64;      // the GPU takes hulls of at most 64 vertices
    PxConvexMesh* mesh = PxCreateConvexMesh(s->Cooking(), desc, g_physics->getPhysicsInsertionCallback());
    if (!mesh)
        return nullptr;
    *hullVertexCount = (int)mesh->getNbVertices();
    PxShape* shape = NewShape(s, PxConvexMeshGeometry(mesh, PxMeshScale()));
    mesh->release();
    return shape;
}

DP_API void dp_shape_set_kind(void* shape, int kind)
{
    PxShape* sh = static_cast<PxShape*>(shape);
    PxU32 category;
    // A shape may not be both a simulation shape and a trigger: the flag going off goes first.
    if (kind == 2)
    {
        sh->setFlag(PxShapeFlag::eSIMULATION_SHAPE, false);
        sh->setFlag(PxShapeFlag::eTRIGGER_SHAPE, true);
        category = DP_QUERY_VOLUME_DETECT;
    }
    else
    {
        sh->setFlag(PxShapeFlag::eTRIGGER_SHAPE, false);
        sh->setFlag(PxShapeFlag::eSIMULATION_SHAPE, true);
        category = kind == 1 ? DP_QUERY_PHANTOM : DP_QUERY_SOLID;
    }
    PxFilterData fd(category, 0, 0, 0);
    sh->setQueryFilterData(fd);
    sh->setSimulationFilterData(fd);
}

DP_API void dp_shape_set_material(void* scene, void* shape, float friction, float restitution)
{
    PxMaterial* m = Material(S(scene), friction, restitution);
    static_cast<PxShape*>(shape)->setMaterials(&m, 1);
}

DP_API void dp_shape_set_local_pose(void* shape, DpVec3 position, DpQuat rotation)
{
    static_cast<PxShape*>(shape)->setLocalPose(T(position, rotation));
}

DP_API void dp_shape_release(void* shape)
{
    if (shape)
        static_cast<PxShape*>(shape)->release();
}

// ---------------------------------------------------------------- actors

DP_API void dp_actor_attach_shape(void* actor, void* shape, DpVec3 localPosition, DpQuat localRotation)
{
    PxShape* sh = static_cast<PxShape*>(shape);
    if (localPosition.x != 0.f || localPosition.y != 0.f || localPosition.z != 0.f
        || localRotation.x != 0.f || localRotation.y != 0.f || localRotation.z != 0.f || localRotation.w != 1.f)
        sh->setLocalPose(T(localPosition, localRotation));
    static_cast<PxRigidActor*>(actor)->attachShape(*sh);
    sh->release();      // the actor holds it now
}

static const DpVec3 kZero = { 0.f, 0.f, 0.f };
static const DpQuat kIdentity = { 0.f, 0.f, 0.f, 1.f };

DP_API void* dp_actor_static(void* scene, DpVec3 position, DpQuat rotation, void* shape)
{
    PxRigidStatic* a = g_physics->createRigidStatic(T(position, rotation));
    if (!a)
        return nullptr;
    dp_actor_attach_shape(a, shape, kZero, kIdentity);
    S(scene)->scene->addActor(*a);
    return a;
}

DP_API void* dp_actor_dynamic(void* scene, DpVec3 position, DpQuat rotation, void* shape, float mass)
{
    PxRigidDynamic* a = g_physics->createRigidDynamic(T(position, rotation));
    if (!a)
        return nullptr;
    dp_actor_attach_shape(a, shape, kZero, kIdentity);
    // Trigger shapes count too: a physical volume detect has no others.
    PxRigidBodyExt::setMassAndUpdateInertia(*a, mass, nullptr, true);
    a->setMaxDepenetrationVelocity(5.f);
    // Speculative CCD: a fast ball cannot pass the height field between two steps.
    a->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, true);
    S(scene)->scene->addActor(*a);
    return a;
}

DP_API void* dp_actor_kinematic(void* scene, DpVec3 position, DpQuat rotation, void* shape)
{
    PxRigidDynamic* a = g_physics->createRigidDynamic(T(position, rotation));
    if (!a)
        return nullptr;
    // Kinematic before the shape goes on: triangle meshes are allowed only on kinematic bodies.
    a->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
    dp_actor_attach_shape(a, shape, kZero, kIdentity);
    S(scene)->scene->addActor(*a);
    return a;
}

DP_API void dp_actor_remove(void* scene, void* actor)
{
    if (!actor)
        return;
    PxRigidActor* a = static_cast<PxRigidActor*>(actor);
    S(scene)->scene->removeActor(*a, true);
    a->release();
}

DP_API void dp_actor_set_pose(void* actor, DpVec3 position, DpQuat rotation)
{
    static_cast<PxRigidActor*>(actor)->setGlobalPose(T(position, rotation), true);
}

DP_API void dp_actor_get_pose(void* actor, DpVec3* position, DpQuat* rotation)
{
    PxTransform t = static_cast<PxRigidActor*>(actor)->getGlobalPose();
    *position = D(t.p);
    *rotation = DpQuat{ t.q.x, t.q.y, t.q.z, t.q.w };
}

DP_API void dp_actor_reset_filtering(void* scene, void* actor)
{
    S(scene)->scene->resetFiltering(*static_cast<PxActor*>(actor));
}

DP_API void dp_kinematic_target(void* actor, DpVec3 position, DpQuat rotation)
{
    static_cast<PxRigidDynamic*>(actor)->setKinematicTarget(T(position, rotation));
}

// ---------------------------------------------------------------- bodies

DP_API void dp_body_get_velocities(void* body, DpVec3* linear, DpVec3* angular)
{
    PxRigidBody* b = static_cast<PxRigidBody*>(body);
    *linear = D(b->getLinearVelocity());
    *angular = D(b->getAngularVelocity());
}

DP_API void dp_body_set_linear_velocity(void* body, DpVec3 v)
{
    static_cast<PxRigidDynamic*>(body)->setLinearVelocity(V(v), true);
}

DP_API void dp_body_set_angular_velocity(void* body, DpVec3 v)
{
    static_cast<PxRigidDynamic*>(body)->setAngularVelocity(V(v), true);
}

DP_API int dp_body_is_sleeping(void* body) { return static_cast<PxRigidDynamic*>(body)->isSleeping() ? 1 : 0; }
DP_API void dp_body_wake(void* body) { static_cast<PxRigidDynamic*>(body)->wakeUp(); }

DP_API void dp_body_add_force(void* body, DpVec3 force, int mode)
{
    static_cast<PxRigidBody*>(body)->addForce(V(force), (PxForceMode::Enum)mode, true);
}

DP_API void dp_body_add_torque(void* body, DpVec3 torque, int mode)
{
    static_cast<PxRigidBody*>(body)->addTorque(V(torque), (PxForceMode::Enum)mode, true);
}

DP_API void dp_body_add_force_at_local_pos(void* body, DpVec3 force, DpVec3 localPos)
{
    PxRigidBodyExt::addForceAtLocalPos(*static_cast<PxRigidBody*>(body), V(force), V(localPos), PxForceMode::eFORCE, true);
}

DP_API void dp_body_set_mass(void* body, float mass)
{
    PxRigidBodyExt::setMassAndUpdateInertia(*static_cast<PxRigidBody*>(body), mass, nullptr, true);
}

DP_API void dp_body_set_angular_locks(void* body, uint8_t locks)
{
    PxRigidDynamic* b = static_cast<PxRigidDynamic*>(body);
    b->setRigidDynamicLockFlag(PxRigidDynamicLockFlag::eLOCK_ANGULAR_X, (locks & 0x02) != 0);
    b->setRigidDynamicLockFlag(PxRigidDynamicLockFlag::eLOCK_ANGULAR_Y, (locks & 0x04) != 0);
    b->setRigidDynamicLockFlag(PxRigidDynamicLockFlag::eLOCK_ANGULAR_Z, (locks & 0x08) != 0);
}

DP_API void dp_body_set_chain(void* body, uint32_t positionIterations, uint32_t velocityIterations,
    float linearDamping, float angularDamping)
{
    PxRigidDynamic* b = static_cast<PxRigidDynamic*>(body);
    b->setSolverIterationCounts(positionIterations, velocityIterations);
    b->setLinearDamping(linearDamping);
    b->setAngularDamping(angularDamping);
}

// ---------------------------------------------------------------- joints

DP_API void* dp_joint_create(void*, void* actor0, DpVec3 pos0, DpQuat rot0, void* actor1, DpVec3 pos1, DpQuat rot1)
{
    return PxD6JointCreate(*g_physics, static_cast<PxRigidActor*>(actor0), T(pos0, rot0),
        static_cast<PxRigidActor*>(actor1), T(pos1, rot1));
}

DP_API void dp_joint_set_limits(void* joint, float slack, float swing, float twist, float stiffness, float damping)
{
    PxD6Joint* j = static_cast<PxD6Joint*>(joint);
    // A limit with any spring value is soft; with no stiffness, damping alone must leave it hard.
    PxSpring spring = stiffness > 0.f ? PxSpring(stiffness, damping) : PxSpring(0.f, 0.f);

    // Slack opens the gap along the chain only (the frame's X axis); sideways stays locked.
    j->setMotion(PxD6Axis::eX, slack > 0.f ? PxD6Motion::eLIMITED : PxD6Motion::eLOCKED);
    j->setMotion(PxD6Axis::eY, PxD6Motion::eLOCKED);
    j->setMotion(PxD6Axis::eZ, PxD6Motion::eLOCKED);
    if (slack > 0.f)
    {
        PxJointLinearLimitPair limit = stiffness > 0.f
            ? PxJointLinearLimitPair(0.f, slack, spring)
            : PxJointLinearLimitPair(PxTolerancesScale(1.f, 10.f), 0.f, slack);
        j->setLinearLimit(PxD6Axis::eX, limit);
    }

    const float MinAngle = 0.001f;
    if (twist <= 0.f)
        j->setMotion(PxD6Axis::eTWIST, PxD6Motion::eLOCKED);
    else if (twist >= PxPi)
        j->setMotion(PxD6Axis::eTWIST, PxD6Motion::eFREE);
    else
    {
        float t = std::max(twist, MinAngle);
        j->setTwistLimit(stiffness > 0.f ? PxJointAngularLimitPair(-t, t, spring) : PxJointAngularLimitPair(-t, t));
        j->setMotion(PxD6Axis::eTWIST, PxD6Motion::eLIMITED);
    }

    PxD6Motion::Enum swingMotion = swing <= 0.f ? PxD6Motion::eLOCKED : swing >= PxPi ? PxD6Motion::eFREE : PxD6Motion::eLIMITED;
    if (swingMotion == PxD6Motion::eLIMITED)
    {
        float sw = std::min(std::max(swing, MinAngle), PxPi * 0.99f);
        j->setSwingLimit(stiffness > 0.f ? PxJointLimitCone(sw, sw, spring) : PxJointLimitCone(sw, sw));
    }
    j->setMotion(PxD6Axis::eSWING1, swingMotion);
    j->setMotion(PxD6Axis::eSWING2, swingMotion);
}

DP_API void dp_joint_set_break(void* joint, float force, float torque)
{
    static_cast<PxJoint*>(joint)->setBreakForce(force > 0.f ? force : PX_MAX_F32, torque > 0.f ? torque : PX_MAX_F32);
}

DP_API int dp_joint_is_broken(void* joint)
{
    return (static_cast<PxJoint*>(joint)->getConstraintFlags() & PxConstraintFlag::eBROKEN) ? 1 : 0;
}

DP_API void dp_joint_get_force(void* joint, DpVec3* force, DpVec3* torque)
{
    PxVec3 f, t;
    static_cast<PxJoint*>(joint)->getConstraint()->getForce(f, t);
    *force = D(f);
    *torque = D(t);
}

DP_API void dp_joint_release(void* joint)
{
    if (joint)
        static_cast<PxJoint*>(joint)->release();
}

// ---------------------------------------------------------------- characters

DP_API void* dp_character_create(void* scene, DpVec3 position, float radius, float height, float stepOffset, float slopeLimit)
{
    Scene* s = S(scene);
    if (!s->controllers)
    {
        s->controllers = PxCreateControllerManager(*s->scene, false);
        // Avatars sweep against solid shapes and each other, as in ubOde.
        s->controllerFilterData = PxFilterData(DP_QUERY_SOLID | DP_QUERY_AGENT, 0, 0, 0);
        s->controllerFilters = PxControllerFilters(&s->controllerFilterData);
    }
    PxCapsuleControllerDesc desc;
    desc.radius = radius;
    desc.height = height;
    desc.upDirection = PxVec3(0.f, 0.f, 1.f);
    desc.position = PxExtendedVec3(position.x, position.y, position.z);
    desc.stepOffset = stepOffset;
    desc.slopeLimit = slopeLimit;
    desc.contactOffset = 0.05f;
    desc.material = s->defaultMaterial;
    if (!desc.isValid())
        return nullptr;
    PxController* c = s->controllers->createController(desc);
    if (c)
    {
        // Tag the capsule so ray casts can find avatars.
        PxShape* shape = nullptr;
        if (c->getActor()->getShapes(&shape, 1) == 1)
            shape->setQueryFilterData(PxFilterData(DP_QUERY_AGENT, 0, 0, 0));
    }
    return c;
}

DP_API uint8_t dp_character_move(void* scene, void* character, DpVec3 displacement, float dt)
{
    PxControllerCollisionFlags f = static_cast<PxController*>(character)->move(V(displacement), 0.001f, dt,
        S(scene)->controllerFilters);
    return (uint8_t)(PxU8)f;
}

DP_API void dp_character_set_step_offset(void* character, float stepOffset)
{
    static_cast<PxController*>(character)->setStepOffset(stepOffset);
}

DP_API void* dp_character_actor(void* character) { return static_cast<PxController*>(character)->getActor(); }

DP_API DpVec3 dp_character_get_position(void* character)
{
    const PxExtendedVec3& p = static_cast<PxController*>(character)->getPosition();
    return DpVec3{ (float)p.x, (float)p.y, (float)p.z };
}

DP_API void dp_character_set_position(void* character, DpVec3 position)
{
    static_cast<PxController*>(character)->setPosition(PxExtendedVec3(position.x, position.y, position.z));
}

DP_API void dp_character_resize(void* character, float radius, float height)
{
    PxCapsuleController* c = static_cast<PxCapsuleController*>(character);
    c->setRadius(radius);
    c->resize(height);
}

DP_API void dp_character_release(void* character)
{
    if (character)
        static_cast<PxController*>(character)->release();
}

// ---------------------------------------------------------------- queries

DP_API int dp_overlap_capsule(void* scene, DpVec3 center, float radius, float halfHeight, uint32_t categoryMask,
    void** hits, int maxHits)
{
    const int Buffer = 32;
    PxOverlapHit buffer[Buffer];
    int max = std::min(maxHits, Buffer);
    PxQueryFilterData filter(PxFilterData(categoryMask, 0, 0, 0), PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC);
    PxI32 count = PxSceneQueryExt::overlapMultiple(*S(scene)->scene, PxCapsuleGeometry(radius, halfHeight),
        PxTransform(V(center), kCapsuleUpright), buffer, (PxU32)max, filter);
    if (count < 0)
        count = max;        // overflow: the first max hits are valid
    for (int i = 0; i < count; i++)
        hits[i] = buffer[i].actor;
    return count;
}

DP_API int dp_raycast(void* scene, DpVec3 origin, DpVec3 direction, float length, uint32_t categoryMask,
    DpRayHit* hits, int maxHits)
{
    PxVec3 dir = V(direction);
    if (length <= 0.f || dir.magnitudeSquared() < 1e-12f)
        return 0;
    dir.normalize();
    const int Max = 64;
    PxRaycastHit buffer[Max];
    bool blocking = false;
    PxQueryFilterData filter(PxFilterData(categoryMask, 0, 0, 0),
        PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK);
    PxI32 count = PxSceneQueryExt::raycastMultiple(*S(scene)->scene, V(origin), dir, length,
        PxHitFlag::ePOSITION | PxHitFlag::eNORMAL, buffer, Max, blocking, filter);
    if (count < 0)
        count = Max;
    // Touching hits are not sorted: nearest first.
    std::sort(buffer, buffer + count, [](const PxRaycastHit& a, const PxRaycastHit& b) { return a.distance < b.distance; });
    int n = std::min((int)count, maxHits);
    for (int i = 0; i < n; i++)
    {
        hits[i].actor = buffer[i].actor;
        hits[i].position = D(buffer[i].position);
        hits[i].normal = D(buffer[i].normal);
        hits[i].distance = buffer[i].distance;
    }
    return n;
}
