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
using MagicPhysX;
using OpenMetaverse;
using static MagicPhysX.NativeMethods;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// The only class that talks to the native PhysX SDK (through the
    /// MagicPhysX C binding). One PxFoundation/PxPhysics exists per process
    /// and is shared by every region; each instance of this class owns one
    /// PxScene. Keeping all native calls here means a different binding
    /// (for example a GPU-capable shim) replaces this file only.
    /// </summary>
    internal unsafe sealed class PhysXApi : IDisposable
    {
        private static readonly object s_sdkLock = new object();
        private static PxFoundation* s_foundation;
        private static PxPhysics* s_physics;
        private static int s_sceneCount;

        private PxDefaultCpuDispatcher* m_dispatcher;
        private PxScene* m_scene;

        public bool IsValid { get { return m_scene != null; } }

        public PhysXApi(Vector3 gravity, uint workerThreads)
        {
            lock (s_sdkLock)
            {
                if (s_sceneCount == 0)
                {
                    s_foundation = physx_create_foundation();
                    s_physics = physx_create_physics(s_foundation);
                    phys_PxInitExtensions(s_physics, null);
                }
                s_sceneCount++;
            }

            PxSceneDesc desc = PxSceneDesc_new(PxPhysics_getTolerancesScale(s_physics));
            desc.gravity = PxVec3_new_3(gravity.X, gravity.Y, gravity.Z);
            m_dispatcher = phys_PxDefaultCpuDispatcherCreate(workerThreads, null,
                PxDefaultCpuDispatcherWaitForWorkMode.WaitForWork, 0);
            desc.cpuDispatcher = (PxCpuDispatcher*)m_dispatcher;
            desc.filterShader = get_default_simulation_filter_shader();
            m_scene = PxPhysics_createScene_mut(s_physics, &desc);
        }

        /// <summary>
        /// Advance the scene by one fixed step and block until results are ready.
        /// </summary>
        public void Step(float dt)
        {
            uint error = 0;
            PxScene_simulate_mut(m_scene, dt, null, null, 0, true);
            PxScene_fetchResults_mut(m_scene, true, &error);
        }

        public uint ActorCount
        {
            get
            {
                return PxScene_getNbActors(m_scene,
                    PxActorTypeFlags.RigidStatic | PxActorTypeFlags.RigidDynamic);
            }
        }

        public void Dispose()
        {
            if (m_scene != null)
            {
                PxScene_release_mut(m_scene);
                m_scene = null;
            }
            if (m_dispatcher != null)
            {
                PxDefaultCpuDispatcher_release_mut(m_dispatcher);
                m_dispatcher = null;
            }

            lock (s_sdkLock)
            {
                s_sceneCount--;
                if (s_sceneCount == 0 && s_physics != null)
                {
                    phys_PxCloseExtensions();
                    PxPhysics_release_mut(s_physics);
                    PxFoundation_release_mut(s_foundation);
                    s_physics = null;
                    s_foundation = null;
                }
            }
        }
    }
}
