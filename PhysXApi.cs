/*
 * Copyright (c) Contributors, http://opensimulator.org/
 * See CONTRIBUTORS.TXT for a full list of copyright holders.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the OpenSimulator Project nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE DEVELOPERS ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

using System;
using System.IO;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using OpenMetaverse;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// The only class that talks to native PhysX, through DreamPhysX.dll (our own C API
    /// over PhysX 5.9, source in native/DreamPhysX). Each instance owns one scene; the
    /// PxFoundation/PxPhysics inside the DLL are shared by every region in the process.
    /// A scene may run on an NVIDIA GPU ([PhysX] UseGpu); without one it runs on the CPU.
    /// </summary>
    internal unsafe sealed class PhysXApi : IDisposable
    {
        public const string NativeName = "DreamPhysX";

        // Scene query categories in PxFilterData.word0 (the same numbers as DreamPhysX.h).
        // Character sweeps and solid-only queries use SolidMask, so phantoms and volume
        // detects never block an avatar but can still be found by a ray that asks.
        public const uint QuerySolid = 1;
        public const uint QueryPhantom = 2;
        public const uint QueryVolumeDetect = 4;
        public const uint QueryAgent = 8;
        // Simulation filter only: lets the filter shader tell land from prims.
        public const uint CategoryTerrain = 16;

        public enum ShapeKind { Solid, Phantom, VolumeDetect }

        private IntPtr m_scene;
        private GCHandle m_self;

        static PhysXApi()
        {
            // DreamPhysX.dll ships in runtimes/<rid>/native, which OpenSim.exe's deps.json does not list.
            NativeLibrary.SetDllImportResolver(typeof(PhysXApi).Assembly, Resolve);
        }

        private static IntPtr Resolve(string name, Assembly assembly, DllImportSearchPath? path)
        {
            if (name != NativeName)
                return IntPtr.Zero;
            string file = NativePath();
            if (File.Exists(file) && NativeLibrary.TryLoad(file, out IntPtr handle))
                return handle;
            return IntPtr.Zero;     // fall back to the normal search (e.g. next to the exe)
        }

        /// <summary>runtimes/win-x64/native/DreamPhysX.dll under the application folder.</summary>
        public static string NativePath()
        {
            string os = RuntimeInformation.IsOSPlatform(OSPlatform.Windows) ? "win"
                : RuntimeInformation.IsOSPlatform(OSPlatform.OSX) ? "osx" : "linux";
            string ext = os == "win" ? ".dll" : os == "osx" ? ".dylib" : ".so";
            string prefix = os == "win" ? "" : "lib";
            string arch = RuntimeInformation.OSArchitecture == Architecture.Arm64 ? "arm64" : "x64";
            return Path.Combine(AppContext.BaseDirectory, "runtimes", os + "-" + arch, "native", prefix + NativeName + ext);
        }

        /// <summary>"5.9.1", from the DLL.</summary>
        public static string PhysXVersion()
        {
            uint v = dp_physx_version();
            return string.Format("{0}.{1}.{2}", v >> 24, (v >> 16) & 0xff, (v >> 8) & 0xff);
        }

        /// <summary>True if the DLL was built with the PhysX GPU loader.</summary>
        public static bool DllHasGpu() { return dp_has_gpu_support() != 0; }

        #region Contact and trigger reports

        /// <summary>Contact between two actors during the last step: actor0, actor1, position, normal, penetration.</summary>
        public delegate void ContactReport(IntPtr actor0, IntPtr actor1, Vector3 position, Vector3 normal, float depth);
        /// <summary>A shape entered (true) or left (false) a trigger.</summary>
        public delegate void TriggerReport(IntPtr triggerActor, IntPtr otherActor, bool entered);

        public ContactReport OnContactReport;
        public TriggerReport OnTriggerReport;

        [StructLayout(LayoutKind.Sequential)]
        private struct DpContact
        {
            public IntPtr Actor0;
            public IntPtr Actor1;
            public Vector3 Position;
            public Vector3 Normal;
            public float Depth;
        }

        /// <summary>Runs inside the step (fetchResults) on the simulation thread.</summary>
        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        private static void OnContact(IntPtr user, DpContact* c)
        {
            try
            {
                PhysXApi api = (PhysXApi)GCHandle.FromIntPtr(user).Target;
                api?.OnContactReport?.Invoke(c->Actor0, c->Actor1, c->Position, c->Normal, c->Depth);
            }
            catch
            {
                // never let an exception cross into native code
            }
        }

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        private static void OnTrigger(IntPtr user, IntPtr trigger, IntPtr other, int entered)
        {
            try
            {
                PhysXApi api = (PhysXApi)GCHandle.FromIntPtr(user).Target;
                api?.OnTriggerReport?.Invoke(trigger, other, entered != 0);
            }
            catch
            {
            }
        }

        #endregion

        public bool IsValid { get { return m_scene != IntPtr.Zero; } }

        /// <summary>True when this scene really runs on the GPU.</summary>
        public bool UsesGpu { get { return m_scene != IntPtr.Zero && dp_scene_gpu(m_scene) != 0; } }

        /// <summary>The GPU's name, or "" on the CPU.</summary>
        public string GpuName
        {
            get { return m_scene == IntPtr.Zero ? "" : Marshal.PtrToStringAnsi(dp_scene_gpu_name(m_scene)) ?? ""; }
        }

        public PhysXApi(Vector3 gravity, uint workerThreads, bool useGpu = false)
        {
            m_self = GCHandle.Alloc(this);
            m_scene = dp_scene_create(gravity, workerThreads, useGpu ? 1 : 0, &OnContact, &OnTrigger, GCHandle.ToIntPtr(m_self));
        }

        /// <summary>The terrain's actor, reported as localID 0 in contacts.</summary>
        public IntPtr TerrainActor { get { return dp_terrain_actor(m_scene); } }

        /// <summary>
        /// Replace the terrain with a height field built from an OpenSim
        /// heightmap indexed [y * sizeX + x]. Returns the height scale used.
        /// </summary>
        public float SetTerrain(float[] heightMap, int sizeX, int sizeY)
        {
            fixed (float* h = heightMap)
                return dp_terrain_set(m_scene, h, sizeX, sizeY);
        }

        public void RemoveTerrain()
        {
            if (m_scene != IntPtr.Zero)
                dp_terrain_remove(m_scene);
        }

        #region Shapes

        public IntPtr CreateBoxShape(Vector3 size) { return dp_shape_box(m_scene, size * 0.5f); }

        public IntPtr CreateSphereShape(float radius) { return dp_shape_sphere(m_scene, radius); }

        /// <summary>
        /// Cook a triangle mesh from pinned float vertices and int indices (strides in
        /// bytes) and wrap it in a shape. PhysX copies the data. IntPtr.Zero if cooking fails.
        /// </summary>
        public IntPtr CreateTriangleMeshShape(IntPtr vertices, int vertexStride, int vertexCount,
            IntPtr indices, int triStride, int indexCount, out int triangleCount)
        {
            int n;
            IntPtr shape = dp_shape_trimesh(m_scene, vertices, vertexStride, vertexCount, indices, triStride, indexCount, &n);
            triangleCount = n;
            return shape;
        }

        /// <summary>Cook a convex hull from pinned float vertices (stride in bytes). IntPtr.Zero if cooking fails.</summary>
        public IntPtr CreateConvexShape(IntPtr vertices, int vertexStride, int vertexCount, out int hullVertexCount)
        {
            int n;
            IntPtr shape = dp_shape_convex(m_scene, vertices, vertexStride, vertexCount, &n);
            hullVertexCount = n;
            return shape;
        }

        /// <summary>
        /// Make a shape solid, phantom (touches only the land, found only by queries
        /// that ask for phantoms) or a volume-detect trigger. For an attached shape call
        /// ResetFiltering afterwards so its pairs are filtered again.
        /// </summary>
        public void SetShapeKind(IntPtr shape, ShapeKind kind) { dp_shape_set_kind(shape, (int)kind); }

        /// <summary>
        /// Actors whose shapes overlap a Z-up capsule (radius, half height of the cylinder
        /// part) centred at center, limited to shapes whose query category is in categoryMask.
        /// </summary>
        public int OverlapCapsule(Vector3 center, float radius, float halfHeight, uint categoryMask, IntPtr[] hits)
        {
            fixed (IntPtr* h = hits)
                return dp_overlap_capsule(m_scene, center, radius, halfHeight, categoryMask, h, hits.Length);
        }

        /// <summary>Materials are shared, one per friction/restitution pair (inside the DLL).</summary>
        public void SetShapeMaterial(IntPtr shape, float friction, float restitution)
        {
            dp_shape_set_material(m_scene, shape, friction, restitution);
        }

        /// <summary>Lock rotation about the axes given in OpenSim's RotationAxisLocks bits (0x02 X, 0x04 Y, 0x08 Z).</summary>
        public void SetAngularLocks(IntPtr body, byte locks) { dp_body_set_angular_locks(body, locks); }

        public void ReleaseShape(IntPtr shape)
        {
            if (shape != IntPtr.Zero)
                dp_shape_release(shape);
        }

        #endregion

        #region Rigid actors

        public IntPtr CreateStaticActor(Vector3 position, Quaternion rotation, IntPtr shape)
        {
            return dp_actor_static(m_scene, position, rotation, shape);
        }

        /// <summary>A dynamic body with one shape (convex, box or sphere), its mass set.</summary>
        public IntPtr CreateDynamicActor(Vector3 position, Quaternion rotation, IntPtr shape, float mass)
        {
            return dp_actor_dynamic(m_scene, position, rotation, shape, mass);
        }

        /// <summary>A body moved only by SetKinematicTarget: it pushes dynamics and carries avatars.</summary>
        public IntPtr CreateKinematicActor(Vector3 position, Quaternion rotation, IntPtr shape)
        {
            return dp_actor_kinematic(m_scene, position, rotation, shape);
        }

        public void SetKinematicTarget(IntPtr actor, Vector3 position, Quaternion rotation)
        {
            dp_kinematic_target(actor, position, rotation);
        }

        public void SetActorPose(IntPtr actor, Vector3 position, Quaternion rotation)
        {
            dp_actor_set_pose(actor, position, rotation);
        }

        public void GetActorPose(IntPtr actor, out Vector3 position, out Quaternion rotation)
        {
            Vector3 p;
            Quaternion q;
            dp_actor_get_pose(actor, &p, &q);
            position = p;
            rotation = q;
        }

        public void GetBodyVelocities(IntPtr body, out Vector3 linear, out Vector3 angular)
        {
            Vector3 v, w;
            dp_body_get_velocities(body, &v, &w);
            linear = v;
            angular = w;
        }

        public void SetBodyLinearVelocity(IntPtr body, Vector3 velocity) { dp_body_set_linear_velocity(body, velocity); }

        public void SetBodyAngularVelocity(IntPtr body, Vector3 velocity) { dp_body_set_angular_velocity(body, velocity); }

        public Vector3 GetBodyLinearVelocity(IntPtr body)
        {
            Vector3 v, w;
            dp_body_get_velocities(body, &v, &w);
            return v;
        }

        public bool IsBodySleeping(IntPtr body) { return dp_body_is_sleeping(body) != 0; }

        public void WakeBody(IntPtr body) { dp_body_wake(body); }

        private const int ModeForce = 0, ModeImpulse = 1, ModeAcceleration = 3;

        /// <summary>Apply a force (N) or, with impulse, an instantaneous impulse (N s).</summary>
        public void AddBodyForce(IntPtr body, Vector3 force, bool impulse)
        {
            dp_body_add_force(body, force, impulse ? ModeImpulse : ModeForce);
        }

        public void AddBodyTorque(IntPtr body, Vector3 torque, bool impulse)
        {
            dp_body_add_torque(body, torque, impulse ? ModeImpulse : ModeForce);
        }

        /// <summary>A mass-free linear acceleration (m/s^2) for this step.</summary>
        public void AddBodyAcceleration(IntPtr body, Vector3 acceleration)
        {
            dp_body_add_force(body, acceleration, ModeAcceleration);
        }

        /// <summary>An inertia-free angular acceleration (rad/s^2, world frame) for this step.</summary>
        public void AddBodyAngularAcceleration(IntPtr body, Vector3 acceleration)
        {
            dp_body_add_torque(body, acceleration, ModeAcceleration);
        }

        /// <summary>A world-frame force (N) applied at a point given in the body's frame.</summary>
        public void AddBodyForceAtLocalPos(IntPtr body, Vector3 force, Vector3 localPos)
        {
            dp_body_add_force_at_local_pos(body, force, localPos);
        }

        public void SetBodyMass(IntPtr body, float mass) { dp_body_set_mass(body, mass); }

        /// <summary>Run the filter shader again for every pair of an actor whose shapes changed kind.</summary>
        public void ResetFiltering(IntPtr actor) { dp_actor_reset_filtering(m_scene, actor); }

        /// <summary>
        /// Attach a freshly created shape at a local pose and hand it to the actor, so
        /// releasing the actor frees the shape. The shape pointer stays valid while attached.
        /// </summary>
        public void AttachShape(IntPtr actor, IntPtr shape, Vector3 localPosition, Quaternion localRotation)
        {
            dp_actor_attach_shape(actor, shape, localPosition, localRotation);
        }

        public void SetShapeLocalPose(IntPtr shape, Vector3 localPosition, Quaternion localRotation)
        {
            dp_shape_set_local_pose(shape, localPosition, localRotation);
        }

        /// <summary>Remove the actor from the scene and release it and its shapes.</summary>
        public void RemoveActor(IntPtr actor)
        {
            if (actor != IntPtr.Zero)
                dp_actor_remove(m_scene, actor);
        }

        #endregion

        #region Joints

        /// <summary>
        /// A D6 joint between two actors, or between an actor and the world when one of
        /// them is zero. Each frame is in its own actor's frame (world space for the world
        /// side). The frame's X axis is the twist axis. Every axis starts locked.
        /// </summary>
        public IntPtr CreateJoint(IntPtr actor0, Vector3 pos0, Quaternion rot0, IntPtr actor1, Vector3 pos1, Quaternion rot1)
        {
            return dp_joint_create(m_scene, actor0, pos0, rot0, actor1, pos1, rot1);
        }

        /// <summary>
        /// slack: metres the two frames may drift apart (0 = a rigid pin).
        /// swing and twist: radians each way (0 = locked, pi or more = free).
        /// stiffness and damping soften the limits (0 = hard stops).
        /// </summary>
        public void SetJointLimits(IntPtr joint, float slack, float swing, float twist, float stiffness, float damping)
        {
            dp_joint_set_limits(joint, slack, swing, twist, stiffness, damping);
        }

        /// <summary>Force (N) and torque (N m) that break the joint; 0 = never.</summary>
        public void SetJointBreakForce(IntPtr joint, float force, float torque) { dp_joint_set_break(joint, force, torque); }

        public bool IsJointBroken(IntPtr joint) { return dp_joint_is_broken(joint) != 0; }

        /// <summary>The force and torque the joint applied in the last step.</summary>
        public void GetJointForce(IntPtr joint, out Vector3 force, out Vector3 torque)
        {
            Vector3 f, t;
            dp_joint_get_force(joint, &f, &t);
            force = f;
            torque = t;
        }

        public void ReleaseJoint(IntPtr joint)
        {
            if (joint != IntPtr.Zero)
                dp_joint_release(joint);
        }

        /// <summary>More solver passes for a body in a chain, and damping so a swinging chain settles.</summary>
        public void SetChainBody(IntPtr body, uint positionIterations, uint velocityIterations, float linearDamping, float angularDamping)
        {
            dp_body_set_chain(body, positionIterations, velocityIterations, linearDamping, angularDamping);
        }

        #endregion

        #region Character controllers

        /// <summary>
        /// A Z-up capsule controller centred on position; total height is height + 2 * radius.
        /// Returns an opaque handle for the other character calls, or IntPtr.Zero on failure.
        /// </summary>
        public IntPtr CreateCharacter(Vector3 position, float radius, float height, float stepOffset, float slopeLimit)
        {
            return dp_character_create(m_scene, position, radius, height, stepOffset, slopeLimit);
        }

        /// <summary>Sweep the controller by displacement. Returns the collision bits: 1 sides, 2 up, 4 down.</summary>
        public byte MoveCharacter(IntPtr handle, Vector3 displacement, float dt)
        {
            return dp_character_move(m_scene, handle, displacement, dt);
        }

        /// <summary>The highest ledge the controller steps up onto by itself.</summary>
        public void SetCharacterStepOffset(IntPtr handle, float stepOffset) { dp_character_set_step_offset(handle, stepOffset); }

        /// <summary>The kinematic actor PhysX moves for a controller, as seen in query results.</summary>
        public IntPtr GetCharacterActor(IntPtr handle) { return dp_character_actor(handle); }

        [StructLayout(LayoutKind.Sequential)]
        public struct RayHit
        {
            public IntPtr Actor;
            public Vector3 Position;
            public Vector3 Normal;
            public float Distance;
        }

        /// <summary>Every shape of the given query categories along a ray, nearest first, up to hits.Length.</summary>
        public int Raycast(Vector3 origin, Vector3 direction, float length, uint categoryMask, RayHit[] hits)
        {
            fixed (RayHit* h = hits)
                return dp_raycast(m_scene, origin, direction, length, categoryMask, h, hits.Length);
        }

        public Vector3 GetCharacterPosition(IntPtr handle) { return dp_character_get_position(handle); }

        public void SetCharacterPosition(IntPtr handle, Vector3 position) { dp_character_set_position(handle, position); }

        public void ResizeCharacter(IntPtr handle, float radius, float height) { dp_character_resize(handle, radius, height); }

        public void ReleaseCharacter(IntPtr handle)
        {
            if (handle != IntPtr.Zero)
                dp_character_release(handle);
        }

        #endregion

        /// <summary>Advance the scene by one fixed step and block until results are ready.</summary>
        public void Step(float dt) { dp_scene_step(m_scene, dt); }

        public uint ActorCount { get { return dp_scene_actor_count(m_scene); } }

        public void Dispose()
        {
            // Callers release their controllers first; the DLL releases the manager before the scene.
            if (m_scene != IntPtr.Zero)
            {
                dp_scene_release(m_scene);
                m_scene = IntPtr.Zero;
            }
            if (m_self.IsAllocated)
                m_self.Free();
        }

        #region DreamPhysX.dll

        [DllImport(NativeName)] private static extern int dp_has_gpu_support();
        [DllImport(NativeName)] private static extern uint dp_physx_version();
        [DllImport(NativeName)] private static extern IntPtr dp_scene_create(Vector3 gravity, uint workerThreads, int useGpu,
            delegate* unmanaged[Cdecl]<IntPtr, DpContact*, void> onContact,
            delegate* unmanaged[Cdecl]<IntPtr, IntPtr, IntPtr, int, void> onTrigger, IntPtr user);
        [DllImport(NativeName)] private static extern int dp_scene_gpu(IntPtr scene);
        [DllImport(NativeName)] private static extern IntPtr dp_scene_gpu_name(IntPtr scene);
        [DllImport(NativeName)] private static extern void dp_scene_release(IntPtr scene);
        [DllImport(NativeName)] private static extern void dp_scene_step(IntPtr scene, float dt);
        [DllImport(NativeName)] private static extern uint dp_scene_actor_count(IntPtr scene);
        [DllImport(NativeName)] private static extern float dp_terrain_set(IntPtr scene, float* heights, int sizeX, int sizeY);
        [DllImport(NativeName)] private static extern void dp_terrain_remove(IntPtr scene);
        [DllImport(NativeName)] private static extern IntPtr dp_terrain_actor(IntPtr scene);
        [DllImport(NativeName)] private static extern IntPtr dp_shape_box(IntPtr scene, Vector3 halfExtents);
        [DllImport(NativeName)] private static extern IntPtr dp_shape_sphere(IntPtr scene, float radius);
        [DllImport(NativeName)] private static extern IntPtr dp_shape_trimesh(IntPtr scene, IntPtr vertices, int vertexStride, int vertexCount,
            IntPtr indices, int triangleStride, int indexCount, int* triangleCount);
        [DllImport(NativeName)] private static extern IntPtr dp_shape_convex(IntPtr scene, IntPtr vertices, int vertexStride, int vertexCount, int* hullVertexCount);
        [DllImport(NativeName)] private static extern void dp_shape_set_kind(IntPtr shape, int kind);
        [DllImport(NativeName)] private static extern void dp_shape_set_material(IntPtr scene, IntPtr shape, float friction, float restitution);
        [DllImport(NativeName)] private static extern void dp_shape_set_local_pose(IntPtr shape, Vector3 position, Quaternion rotation);
        [DllImport(NativeName)] private static extern void dp_shape_release(IntPtr shape);
        [DllImport(NativeName)] private static extern IntPtr dp_actor_static(IntPtr scene, Vector3 position, Quaternion rotation, IntPtr shape);
        [DllImport(NativeName)] private static extern IntPtr dp_actor_dynamic(IntPtr scene, Vector3 position, Quaternion rotation, IntPtr shape, float mass);
        [DllImport(NativeName)] private static extern IntPtr dp_actor_kinematic(IntPtr scene, Vector3 position, Quaternion rotation, IntPtr shape);
        [DllImport(NativeName)] private static extern void dp_actor_attach_shape(IntPtr actor, IntPtr shape, Vector3 localPosition, Quaternion localRotation);
        [DllImport(NativeName)] private static extern void dp_actor_remove(IntPtr scene, IntPtr actor);
        [DllImport(NativeName)] private static extern void dp_actor_set_pose(IntPtr actor, Vector3 position, Quaternion rotation);
        [DllImport(NativeName)] private static extern void dp_actor_get_pose(IntPtr actor, Vector3* position, Quaternion* rotation);
        [DllImport(NativeName)] private static extern void dp_actor_reset_filtering(IntPtr scene, IntPtr actor);
        [DllImport(NativeName)] private static extern void dp_kinematic_target(IntPtr actor, Vector3 position, Quaternion rotation);
        [DllImport(NativeName)] private static extern void dp_body_get_velocities(IntPtr body, Vector3* linear, Vector3* angular);
        [DllImport(NativeName)] private static extern void dp_body_set_linear_velocity(IntPtr body, Vector3 v);
        [DllImport(NativeName)] private static extern void dp_body_set_angular_velocity(IntPtr body, Vector3 v);
        [DllImport(NativeName)] private static extern int dp_body_is_sleeping(IntPtr body);
        [DllImport(NativeName)] private static extern void dp_body_wake(IntPtr body);
        [DllImport(NativeName)] private static extern void dp_body_add_force(IntPtr body, Vector3 force, int mode);
        [DllImport(NativeName)] private static extern void dp_body_add_torque(IntPtr body, Vector3 torque, int mode);
        [DllImport(NativeName)] private static extern void dp_body_add_force_at_local_pos(IntPtr body, Vector3 force, Vector3 localPos);
        [DllImport(NativeName)] private static extern void dp_body_set_mass(IntPtr body, float mass);
        [DllImport(NativeName)] private static extern void dp_body_set_angular_locks(IntPtr body, byte locks);
        [DllImport(NativeName)] private static extern void dp_body_set_chain(IntPtr body, uint positionIterations, uint velocityIterations,
            float linearDamping, float angularDamping);
        [DllImport(NativeName)] private static extern IntPtr dp_joint_create(IntPtr scene, IntPtr actor0, Vector3 pos0, Quaternion rot0,
            IntPtr actor1, Vector3 pos1, Quaternion rot1);
        [DllImport(NativeName)] private static extern void dp_joint_set_limits(IntPtr joint, float slack, float swing, float twist, float stiffness, float damping);
        [DllImport(NativeName)] private static extern void dp_joint_set_break(IntPtr joint, float force, float torque);
        [DllImport(NativeName)] private static extern int dp_joint_is_broken(IntPtr joint);
        [DllImport(NativeName)] private static extern void dp_joint_get_force(IntPtr joint, Vector3* force, Vector3* torque);
        [DllImport(NativeName)] private static extern void dp_joint_release(IntPtr joint);
        [DllImport(NativeName)] private static extern IntPtr dp_character_create(IntPtr scene, Vector3 position, float radius, float height,
            float stepOffset, float slopeLimit);
        [DllImport(NativeName)] private static extern byte dp_character_move(IntPtr scene, IntPtr character, Vector3 displacement, float dt);
        [DllImport(NativeName)] private static extern void dp_character_set_step_offset(IntPtr character, float stepOffset);
        [DllImport(NativeName)] private static extern IntPtr dp_character_actor(IntPtr character);
        [DllImport(NativeName)] private static extern Vector3 dp_character_get_position(IntPtr character);
        [DllImport(NativeName)] private static extern void dp_character_set_position(IntPtr character, Vector3 position);
        [DllImport(NativeName)] private static extern void dp_character_resize(IntPtr character, float radius, float height);
        [DllImport(NativeName)] private static extern void dp_character_release(IntPtr character);
        [DllImport(NativeName)] private static extern int dp_overlap_capsule(IntPtr scene, Vector3 center, float radius, float halfHeight,
            uint categoryMask, IntPtr* hits, int maxHits);
        [DllImport(NativeName)] private static extern int dp_raycast(IntPtr scene, Vector3 origin, Vector3 direction, float length,
            uint categoryMask, RayHit* hits, int maxHits);

        #endregion
    }
}
