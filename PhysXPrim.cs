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
using System.Reflection;
using log4net;
using OpenMetaverse;
using OpenSim.Framework;
using OpenSim.Region.PhysicsModules.SharedBase;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// A prim. At this stage every prim is a static PhysX actor carrying one
    /// shape from PhysXShapes; IsPhysical is remembered but not acted on.
    /// Changes are applied directly under the scene's simulation lock.
    /// </summary>
    public class PhysXPrim : PhysicsActor
    {
        private static readonly ILog m_log = LogManager.GetLogger(MethodBase.GetCurrentMethod().DeclaringType);

        private readonly PhysXScene m_scene;
        private readonly PhysXApi m_api;

        private IntPtr m_actor;
        private IntPtr m_shape;

        private PrimitiveBaseShape m_pbs;
        private Vector3 m_position;
        private Vector3 m_size;
        private Quaternion m_orientation;
        private bool m_isPhysical;
        private bool m_isPhantom;
        private byte m_shapeType;
        private bool m_selected;
        private bool m_isVolumeDetect;
        private int m_vehicleType;
        private float m_density = 1000f;
        private float m_gravModifier = 1f;
        private float m_friction = 0.5f;
        private float m_restitution = 0.1f;
        private float m_buoyancy;

        internal PhysXPrim(string name, PhysXScene scene, PhysXApi api, PrimitiveBaseShape pbs, Vector3 position,
            Vector3 size, Quaternion rotation, bool isPhysical, bool isPhantom, byte shapeType, uint localID)
        {
            Name = name;
            m_scene = scene;
            m_api = api;
            m_pbs = pbs;
            m_position = position;
            m_size = size;
            m_orientation = IsFinite(rotation) ? rotation : Quaternion.Identity;
            m_isPhysical = isPhysical;
            m_isPhantom = isPhantom;
            m_shapeType = shapeType;
            m_baseLocalID = localID;

            BuildShape();
            if (m_shape != IntPtr.Zero)
                m_actor = m_api.CreateStaticActor(m_position, m_orientation, m_shape);
        }

        public bool IsValid { get { return m_actor != IntPtr.Zero; } }

        /// <summary>Called under the scene lock.</summary>
        private void BuildShape()
        {
            IntPtr newShape = PhysXShapes.Build(m_api, m_scene.Mesher, Name, m_pbs, m_size, m_shapeType == 2, out string kind);
            m_log.DebugFormat("[PHYSX] {0}: {1} {2}", Name, kind, m_size);

            if (m_actor != IntPtr.Zero)
                m_api.ReplaceActorShape(m_actor, m_shape, newShape);
            m_api.ReleaseShape(m_shape);
            m_shape = newShape;
        }

        internal void Release()
        {
            if (m_actor != IntPtr.Zero)
            {
                m_api.RemoveActor(m_actor);     // releases exclusive shapes with the actor
                m_actor = IntPtr.Zero;
                m_shape = IntPtr.Zero;
            }
            else if (m_shape != IntPtr.Zero)
            {
                m_api.ReleaseShape(m_shape);
                m_shape = IntPtr.Zero;
            }
        }

        #region PhysicsActor

        public override int PhysicsActorType
        {
            get { return (int)ActorTypes.Prim; }
            set { }
        }

        public override bool Stopped { get { return true; } }

        public override Vector3 Size
        {
            get { return m_size; }
            set
            {
                if (!value.IsFinite() || value == m_size)
                    return;
                lock (m_scene.SimLock)
                {
                    m_size = value;
                    BuildShape();
                }
            }
        }

        public override PrimitiveBaseShape Shape
        {
            set
            {
                lock (m_scene.SimLock)
                {
                    m_pbs = value;
                    BuildShape();
                }
            }
        }

        public override bool Grabbed { set { } }

        public override bool Selected
        {
            set { m_selected = value; }
        }

        public override void CrossingFailure() { }
        public override void link(PhysicsActor obj) { }
        public override void delink() { }
        public override void LockAngularMotion(byte axislocks) { }

        public override Vector3 Position
        {
            get { return m_position; }
            set
            {
                if (!value.IsFinite())
                    return;
                lock (m_scene.SimLock)
                {
                    m_position = value;
                    if (m_actor != IntPtr.Zero)
                        m_api.SetActorPose(m_actor, m_position, m_orientation);
                }
            }
        }

        private static bool IsFinite(Quaternion q)
        {
            return float.IsFinite(q.X) && float.IsFinite(q.Y) && float.IsFinite(q.Z) && float.IsFinite(q.W);
        }

        public override Quaternion Orientation
        {
            get { return m_orientation; }
            set
            {
                if (!IsFinite(value))
                    return;
                lock (m_scene.SimLock)
                {
                    m_orientation = value;
                    if (m_actor != IntPtr.Zero)
                        m_api.SetActorPose(m_actor, m_position, m_orientation);
                }
            }
        }

        public override float Mass
        {
            get { return m_density * m_size.X * m_size.Y * m_size.Z; }
        }

        public override Vector3 Force
        {
            get { return Vector3.Zero; }
            set { }
        }

        public override int VehicleType
        {
            get { return m_vehicleType; }
            set { m_vehicleType = value; }
        }

        public override void VehicleFloatParam(int param, float value) { }
        public override void VehicleVectorParam(int param, Vector3 value) { }
        public override void VehicleRotationParam(int param, Quaternion rotation) { }
        public override void VehicleFlags(int param, bool remove) { }

        public override void SetVolumeDetect(int param)
        {
            m_isVolumeDetect = param != 0;
        }

        public override bool IsVolumeDtc
        {
            get { return m_isVolumeDetect; }
            set { m_isVolumeDetect = value; }
        }

        public override Vector3 GeometricCenter { get { return m_position; } }
        public override Vector3 CenterOfMass { get { return m_position; } }

        public override Vector3 Velocity
        {
            get { return Vector3.Zero; }
            set { }
        }

        public override Vector3 Torque
        {
            get { return Vector3.Zero; }
            set { }
        }

        public override float CollisionScore
        {
            get { return 0f; }
            set { }
        }

        public override Vector3 Acceleration
        {
            get { return Vector3.Zero; }
            set { }
        }

        public override bool IsPhysical
        {
            get { return m_isPhysical; }
            set { m_isPhysical = value; }
        }

        public override bool Phantom
        {
            get { return m_isPhantom; }
            set { m_isPhantom = value; }
        }

        public override byte PhysicsShapeType
        {
            get { return m_shapeType; }
            set
            {
                if (value == m_shapeType)
                    return;
                lock (m_scene.SimLock)
                {
                    m_shapeType = value;
                    BuildShape();
                }
            }
        }

        public override bool Flying
        {
            get { return false; }
            set { }
        }

        public override bool SetAlwaysRun
        {
            get { return false; }
            set { }
        }

        public override bool ThrottleUpdates
        {
            get { return false; }
            set { }
        }

        public override bool IsColliding
        {
            get { return false; }
            set { }
        }

        public override bool CollidingGround
        {
            get { return false; }
            set { }
        }

        public override bool CollidingObj
        {
            get { return false; }
            set { }
        }

        public override Vector3 RotationalVelocity
        {
            get { return Vector3.Zero; }
            set { }
        }

        public override bool Kinematic
        {
            get { return false; }
            set { }
        }

        public override float Buoyancy
        {
            get { return m_buoyancy; }
            set { m_buoyancy = value; }
        }

        public override float Density
        {
            get { return m_density; }
            set { if (value > 0f) m_density = value; }
        }

        public override float GravModifier
        {
            get { return m_gravModifier; }
            set { m_gravModifier = value; }
        }

        public override float Friction
        {
            get { return m_friction; }
            set { m_friction = value; }
        }

        public override float Restitution
        {
            get { return m_restitution; }
            set { m_restitution = value; }
        }

        public override Vector3 PIDTarget { set { } }

        public override bool PIDActive
        {
            get { return false; }
            set { }
        }

        public override float PIDTau { set { } }

        public override bool PIDHoverActive
        {
            get { return false; }
            set { }
        }

        public override float PIDHoverHeight { set { } }
        public override PIDHoverType PIDHoverType { set { } }
        public override float PIDHoverTau { set { } }

        public override Quaternion APIDTarget { set { } }
        public override bool APIDActive { set { } }
        public override float APIDStrength { set { } }
        public override float APIDDamping { set { } }

        public override void AddForce(Vector3 force, bool pushforce) { }
        public override void AvatarJump(float forceZ) { }
        public override void AddAngularForce(Vector3 force, bool pushforce) { }
        public override void SetMomentum(Vector3 momentum) { }

        public override void SubscribeEvents(int ms) { }
        public override void UnSubscribeEvents() { }
        public override bool SubscribedEvents() { return false; }

        #endregion
    }
}
