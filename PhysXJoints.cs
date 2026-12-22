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
using System.Linq;
using System.Collections.Generic;
using System.Reflection;
using log4net;
using OpenMetaverse;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>How a joint may move. Angles in radians, lengths in metres, forces in newtons.</summary>
    public struct PhysXJointParams
    {
        public float Swing;         // bend each way about the two axes across the joint
        public float Twist;         // roll each way about the axis along the chain (0 = locked)
        public float Slack;         // how far the two ends may drift apart
        public float BreakForce;    // 0 = never breaks
        public float BreakTorque;   // 0 = never breaks
        public float Stiffness;     // 0 = hard limits
        public float Damping;       // limit damping, and the bodies' angular damping
        public float Sway;          // roll at a world anchor: how far a whole bridge swings sideways

        public static PhysXJointParams Default
        {
            get
            {
                return new PhysXJointParams
                {
                    // No roll: the joints sit on the centre line, so an avatar on top is a weight
                    // balanced above them. With 10 degrees a joint, a ten-plank bridge rolled over
                    // and tipped the avatar off. Planks still bend up, down and sideways.
                    Swing = 30f * MathF.PI / 180f,
                    Twist = 0f,
                    // ...but a whole bridge swings sideways about the line between its anchors,
                    // a pendulum, since it hangs below them; without it a blown bridge stayed bent.
                    Sway = 30f * MathF.PI / 180f,
                    Damping = 0.5f,
                };
            }
        }
    }

    /// <summary>
    /// One joint: two prims (B null = a fixed point in the world), where the
    /// joint sits in each prim's own frame, and how it may move. The native
    /// joint comes and goes with the prims' actors; the joint itself stays.
    /// </summary>
    public class PhysXJoint
    {
        public int Id;
        public PhysXPrim A;
        public PhysXPrim B;
        public Vector3 PosA;            // in A's frame
        public Quaternion RotA;
        public Vector3 PosB;            // in B's frame, or in the world when B is null
        public Quaternion RotB;
        public PhysXJointParams Params;
        public bool Broken;

        internal IntPtr Native;
        internal IntPtr ActorA;         // the actors the native joint was made on
        internal IntPtr ActorB;

        public bool Live { get { return Native != IntPtr.Zero; } }
    }

    /// <summary>
    /// A region's joints (rope bridges, chains). Prims rebuild their PhysX actor
    /// when selected, resized, linked and so on; the joints on the old actor are
    /// released first and made again on the new one. A joint is live while at
    /// least one end is a moving (dynamic) body. Every method runs under the
    /// scene's simulation lock.
    /// </summary>
    public class PhysXJointSet
    {
        private static readonly ILog m_log = LogManager.GetLogger(MethodBase.GetCurrentMethod().DeclaringType);

        // Chain bodies get more solver passes than the default 4/1, or a long chain stretches.
        private const uint PositionIterations = 16;
        private const uint VelocityIterations = 4;
        private const float LinearDamping = 0.05f;

        private readonly PhysXScene m_scene;
        private readonly PhysXApi m_api;
        private readonly Dictionary<int, PhysXJoint> m_joints = new Dictionary<int, PhysXJoint>();
        private int m_nextId = 1;

        /// <summary>Called when a joint snaps under its break force, after it is gone.</summary>
        public Action<PhysXJoint> OnBroken;

        internal PhysXJointSet(PhysXScene scene, PhysXApi api)
        {
            m_scene = scene;
            m_api = api;
        }

        public int Count { get { return m_joints.Count; } }

        public PhysXJoint Get(int id)
        {
            m_joints.TryGetValue(id, out PhysXJoint joint);
            return joint;
        }

        /// <summary>The joints on a prim, either end.</summary>
        public List<PhysXJoint> On(PhysXPrim prim)
        {
            List<PhysXJoint> found = new List<PhysXJoint>();
            foreach (PhysXJoint joint in m_joints.Values)
                if (joint.A == prim || joint.B == prim)
                    found.Add(joint);
            return found;
        }

        /// <summary>True when the prim, or the linkset it is in, is held by a joint.</summary>
        public bool IsJointed(PhysXPrim prim)
        {
            PhysXPrim root = prim.Root;
            foreach (PhysXJoint joint in m_joints.Values)
                if (joint.A.Root == root || (joint.B != null && joint.B.Root == root))
                    return true;
            return false;
        }

        #region Making joints

        /// <summary>
        /// Join two prims at the middle of the gap between them: each prim's box
        /// is left along the line between their centres, and the joint sits halfway
        /// between the two exit points. Its twist axis runs from A to B.
        /// </summary>
        public PhysXJoint Join(PhysXPrim a, PhysXPrim b, PhysXJointParams p)
        {
            if (a == null || b == null || a == b)
                return null;
            Vector3 pa = a.WorldPosition, pb = b.WorldPosition;
            Vector3 d = pb - pa;
            if (d.LengthSquared() < 1e-8f)
                return null;
            Vector3 exitA = pa + d * BoxExit(a, d);
            Vector3 exitB = pb - d * BoxExit(b, -d);
            Vector3 point = (exitA + exitB) * 0.5f;
            return Add(a, b, point, AlongX(d), p);
        }

        /// <summary>Fix a prim to a point in the world. The twist axis runs from the point to the prim.</summary>
        public PhysXJoint Anchor(PhysXPrim a, Vector3 point, PhysXJointParams p)
        {
            if (a == null)
                return null;
            Vector3 d = a.WorldPosition - point;
            if (d.LengthSquared() < 1e-8f)
                d = Vector3.UnitX * a.WorldRotation;
            return Add(a, null, point, AlongX(d), AtAnchor(p));
        }

        /// <summary>
        /// Fix the end of a chain to the world at its outer edge: where its box is
        /// left along the line from its neighbour through it.
        /// </summary>
        public PhysXJoint AnchorOuterEdge(PhysXPrim end, PhysXPrim neighbour, PhysXJointParams p)
        {
            if (end == null || neighbour == null || end == neighbour)
                return null;
            Vector3 d = end.WorldPosition - neighbour.WorldPosition;
            if (d.LengthSquared() < 1e-8f)
                return null;
            Vector3 edge = end.WorldPosition + d * BoxExit(end, d);
            return Add(end, null, edge, AlongX(-d), AtAnchor(p));
        }

        /// <summary>The most prims one weld may take (the neighbour search compares every pair).</summary>
        public const int MaxWeld = 256;

        /// <summary>
        /// Weld prims into one breakable piece: every two prims whose boxes share a face
        /// (within touch metres) get a locked joint, and with anchorBottom the lowest prims
        /// are also fixed to the world where they stand. Each joint snaps at p's break force
        /// or torque, so a hard enough hit knocks chunks loose. Returns the joints made.
        /// </summary>
        public List<PhysXJoint> Weld(IList<PhysXPrim> prims, PhysXJointParams p, bool anchorBottom, float touch = 0.05f)
        {
            var made = new List<PhysXJoint>();
            if (prims == null || prims.Count == 0 || prims.Count > MaxWeld)
                return made;
            p = Welded(p);

            int n = prims.Count;
            var min = new Vector3[n];
            var max = new Vector3[n];
            float lowest = float.MaxValue;
            for (int i = 0; i < n; i++)
            {
                WorldBox(prims[i], out min[i], out max[i]);
                lowest = Math.Min(lowest, min[i].Z);
            }

            for (int i = 0; i < n; i++)
                for (int j = i + 1; j < n; j++)
                {
                    if (prims[i] == prims[j] || prims[i].Root == prims[j].Root)
                        continue;       // the same actor needs no joint
                    if (!ShareAFace(min[i], max[i], min[j], max[j], touch))
                        continue;
                    PhysXJoint joint = Join(prims[i], prims[j], p);
                    if (joint != null)
                        made.Add(joint);
                }

            if (anchorBottom)
                for (int i = 0; i < n; i++)
                {
                    if (min[i].Z > lowest + touch)
                        continue;
                    Vector3 c = prims[i].WorldPosition;
                    PhysXJoint joint = Anchor(prims[i], new Vector3(c.X, c.Y, min[i].Z), p);
                    if (joint != null)
                        made.Add(joint);
                }
            return made;
        }

        /// <summary>A weld does not bend, twist, stretch or sway; only its break force and torque count.</summary>
        public static PhysXJointParams Welded(PhysXJointParams p)
        {
            p.Swing = 0f;
            p.Twist = 0f;
            p.Slack = 0f;
            p.Sway = 0f;
            p.Stiffness = 0f;
            return p;
        }

        /// <summary>The world axis-aligned box around a prim's turned box.</summary>
        public static void WorldBox(PhysXPrim prim, out Vector3 min, out Vector3 max)
        {
            Vector3 half = prim.Size * 0.5f;
            Quaternion r = prim.WorldRotation;
            Vector3 ax = new Vector3(half.X, 0f, 0f) * r;
            Vector3 ay = new Vector3(0f, half.Y, 0f) * r;
            Vector3 az = new Vector3(0f, 0f, half.Z) * r;
            Vector3 e = new Vector3(
                Math.Abs(ax.X) + Math.Abs(ay.X) + Math.Abs(az.X),
                Math.Abs(ax.Y) + Math.Abs(ay.Y) + Math.Abs(az.Y),
                Math.Abs(ax.Z) + Math.Abs(ay.Z) + Math.Abs(az.Z));
            Vector3 c = prim.WorldPosition;
            min = c - e;
            max = c + e;
        }

        /// <summary>
        /// Two boxes share a face: they meet (or are at most touch apart) on every axis and
        /// overlap by more than touch on at least two, so bricks that only meet at an edge
        /// or a corner are not welded.
        /// </summary>
        public static bool ShareAFace(Vector3 minA, Vector3 maxA, Vector3 minB, Vector3 maxB, float touch)
        {
            float ox = Math.Min(maxA.X, maxB.X) - Math.Max(minA.X, minB.X);
            float oy = Math.Min(maxA.Y, maxB.Y) - Math.Max(minA.Y, minB.Y);
            float oz = Math.Min(maxA.Z, maxB.Z) - Math.Max(minA.Z, minB.Z);
            if (ox < -touch || oy < -touch || oz < -touch)
                return false;
            int wide = (ox > touch ? 1 : 0) + (oy > touch ? 1 : 0) + (oz > touch ? 1 : 0);
            return wide >= 2;
        }

        /// <summary>The least swing at a world anchor whose joints may bend at all: 60 degrees.</summary>
        internal static readonly float AnchorSwing = 60f * MathF.PI / 180f;

        // A world anchor rolls by Sway (or Twist, if more).
        private static PhysXJointParams AtAnchor(PhysXJointParams p)
        {
            p.Twist = Math.Max(p.Twist, p.Sway);
            return p;
        }

        /// <summary>A joint at a world pose, stored in each prim's own frame.</summary>
        private PhysXJoint Add(PhysXPrim a, PhysXPrim b, Vector3 point, Quaternion frame, PhysXJointParams p)
        {
            PhysXJoint joint = new PhysXJoint { A = a, B = b, Params = p };
            ToLocal(a, point, frame, out joint.PosA, out joint.RotA);
            if (b == null)
            {
                joint.PosB = point;
                joint.RotB = frame;
            }
            else
                ToLocal(b, point, frame, out joint.PosB, out joint.RotB);
            return Restore(joint);
        }

        /// <summary>Add a joint whose frames are already known (made earlier, saved with the prims).</summary>
        public PhysXJoint Restore(PhysXJoint joint)
        {
            joint.Id = m_nextId++;
            m_joints[joint.Id] = joint;
            TryMake(joint);
            m_log.DebugFormat("[PHYSX] {0}: joint {1} {2} - {3}, {4}", m_scene.PhysicsSceneName, joint.Id,
                joint.A.Name, joint.B == null ? "world " + joint.PosB : joint.B.Name, joint.Live ? "live" : "waiting for a moving end");
            return joint;
        }

        public bool Remove(int id)
        {
            if (!m_joints.TryGetValue(id, out PhysXJoint joint))
                return false;
            Unmake(joint);
            m_joints.Remove(id);
            return true;
        }

        public int RemoveAll(PhysXPrim prim)
        {
            List<PhysXJoint> gone = On(prim);
            foreach (PhysXJoint joint in gone)
                Remove(joint.Id);
            return gone.Count;
        }

        // Twist axis X along d. Shortest arc from +X, so a level d keeps the frame's Z up.
        private static Quaternion AlongX(Vector3 d)
        {
            d = Vector3.Normalize(d);
            float dot = Math.Clamp(Vector3.Dot(Vector3.UnitX, d), -1f, 1f);
            if (dot > 0.99999f)
                return Quaternion.Identity;
            if (dot < -0.99999f)
                return Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI);
            Vector3 axis = Vector3.Normalize(Vector3.Cross(Vector3.UnitX, d));
            return Quaternion.CreateFromAxisAngle(axis, MathF.Acos(dot));
        }

        // How far along d (as a fraction of d) the ray from the prim's centre leaves its box.
        private static float BoxExit(PhysXPrim prim, Vector3 d)
        {
            Vector3 local = d * Quaternion.Inverse(prim.WorldRotation);
            Vector3 half = prim.Size * 0.5f;
            float t = 1f;
            if (Math.Abs(local.X) > 1e-6f) t = Math.Min(t, half.X / Math.Abs(local.X));
            if (Math.Abs(local.Y) > 1e-6f) t = Math.Min(t, half.Y / Math.Abs(local.Y));
            if (Math.Abs(local.Z) > 1e-6f) t = Math.Min(t, half.Z / Math.Abs(local.Z));
            return t;
        }

        // A world pose in a prim's own frame, the same way PhysXPrim keeps a child's local pose.
        private static void ToLocal(PhysXPrim prim, Vector3 point, Quaternion frame, out Vector3 pos, out Quaternion rot)
        {
            Quaternion inverse = Quaternion.Inverse(prim.WorldRotation);
            pos = (point - prim.WorldPosition) * inverse;
            rot = inverse * frame;
        }

        // A pose in a prim's frame moved into the frame of the actor that carries it (its root).
        private static void InActor(PhysXPrim prim, Vector3 pos, Quaternion rot, out Vector3 actorPos, out Quaternion actorRot)
        {
            if (prim.Root == prim)
            {
                actorPos = pos;
                actorRot = rot;
                return;
            }
            actorPos = prim.LocalPosition + pos * prim.LocalRotation;
            actorRot = prim.LocalRotation * rot;
        }

        #endregion

        #region Native joints follow the actors

        /// <summary>Make the native joint if both ends have an actor and one of them moves.</summary>
        private void TryMake(PhysXJoint joint)
        {
            if (joint.Live || joint.Broken)
                return;
            PhysXPrim rootA = joint.A.Root;
            PhysXPrim rootB = joint.B?.Root;
            IntPtr actorA = rootA.Actor;
            IntPtr actorB = rootB == null ? IntPtr.Zero : rootB.Actor;
            if (actorA == IntPtr.Zero || (rootB != null && actorB == IntPtr.Zero) || rootA == rootB)
                return;
            if (!rootA.IsDynamic && (rootB == null || !rootB.IsDynamic))
                return;

            InActor(joint.A, joint.PosA, joint.RotA, out Vector3 posA, out Quaternion rotA);
            Vector3 posB = joint.PosB;
            Quaternion rotB = joint.RotB;
            if (joint.B != null)
                InActor(joint.B, joint.PosB, joint.RotB, out posB, out rotB);

            IntPtr native = m_api.CreateJoint(actorA, posA, rotA, actorB, posB, rotB);
            if (native == IntPtr.Zero)
            {
                m_log.WarnFormat("[PHYSX] {0}: could not make joint {1} on {2}", m_scene.PhysicsSceneName, joint.Id, joint.A.Name);
                return;
            }
            PhysXJointParams p = joint.Params;
            // A world anchor's swing is measured from the line the chain was built along, usually level.
            // A hanging rope's end links are its steepest, so a small swing (a rope with the planks' 10
            // degrees) held them flat: the ends fought the limit, twitched, turned and came off first
            // (DreamLink Sandbox 2026-12-22). An anchor that may bend at all may bend AnchorSwing.
            float swing = joint.B == null && p.Swing > 0f ? Math.Max(p.Swing, AnchorSwing) : p.Swing;
            m_api.SetJointLimits(native, p.Slack, swing, p.Twist, p.Stiffness, p.Damping);
            m_api.SetJointBreakForce(native, p.BreakForce, p.BreakTorque);
            joint.Native = native;
            joint.ActorA = actorA;
            joint.ActorB = actorB;

            if (rootA.IsDynamic)
                m_api.SetChainBody(actorA, PositionIterations, VelocityIterations, LinearDamping, p.Damping);
            if (rootB != null && rootB.IsDynamic)
                m_api.SetChainBody(actorB, PositionIterations, VelocityIterations, LinearDamping, p.Damping);
        }

        private void Unmake(PhysXJoint joint)
        {
            if (!joint.Live)
                return;
            m_api.ReleaseJoint(joint.Native);
            joint.Native = IntPtr.Zero;
            joint.ActorA = IntPtr.Zero;
            joint.ActorB = IntPtr.Zero;
        }

        /// <summary>An actor is about to be released: release the native joints on it first.</summary>
        internal void ActorReleasing(IntPtr actor)
        {
            if (actor == IntPtr.Zero || m_joints.Count == 0)
                return;
            foreach (PhysXJoint joint in m_joints.Values)
                if (joint.Live && (joint.ActorA == actor || joint.ActorB == actor))
                    Unmake(joint);
        }

        /// <summary>A root (re)built its actor: make the joints on it, or on its linked parts, again.</summary>
        internal void ActorBuilt(PhysXPrim root)
        {
            if (m_joints.Count == 0)
                return;
            foreach (PhysXJoint joint in m_joints.Values)
            {
                if (joint.Live)
                {
                    // Still on an actor this prim no longer has (a dynamic end turned static, say): remake.
                    if (joint.A.Root.Actor == joint.ActorA && (joint.B == null || joint.B.Root.Actor == joint.ActorB))
                        continue;
                    Unmake(joint);
                }
                if (joint.A.Root == root || (joint.B != null && joint.B.Root == root))
                    TryMake(joint);
            }
            // A dynamic end that turned static leaves a static-static pair: it waits.
        }

        /// <summary>The prim left the scene (deleted, taken, crossed): its joints go too.</summary>
        internal void PrimGone(PhysXPrim prim)
        {
            if (m_joints.Count > 0)
                RemoveAll(prim);
        }

        /// <summary>After the steps of a frame: find joints that broke under their break force.</summary>
        internal void CheckBroken()
        {
            List<PhysXJoint> broken = null;
            foreach (PhysXJoint joint in m_joints.Values)
            {
                if (joint.Live && m_api.IsJointBroken(joint.Native))
                    (broken ??= new List<PhysXJoint>()).Add(joint);
            }
            if (broken == null)
                return;
            foreach (PhysXJoint joint in broken)
            {
                Unmake(joint);
                joint.Broken = true;
                m_joints.Remove(joint.Id);
                m_log.InfoFormat("[PHYSX] {0}: joint {1} between {2} and {3} broke", m_scene.PhysicsSceneName, joint.Id,
                    joint.A.Name, joint.B == null ? "the world" : joint.B.Name);
                OnBroken?.Invoke(joint);
            }
        }

        /// <summary>Break every joint on a body (its root's linkset), as if it had snapped.</summary>
        public int BreakAll(PhysXPrim prim, string why)
        {
            if (m_joints.Count == 0)
                return 0;
            PhysXPrim root = prim.Root;
            List<PhysXJoint> gone = new List<PhysXJoint>();
            foreach (PhysXJoint joint in m_joints.Values)
                if (joint.A.Root == root || (joint.B != null && joint.B.Root == root))
                    gone.Add(joint);
            foreach (PhysXJoint joint in gone)
            {
                Unmake(joint);
                joint.Broken = true;
                m_joints.Remove(joint.Id);
                m_log.InfoFormat("[PHYSX] {0}: joint {1} between {2} and {3} broke: {4} {5}", m_scene.PhysicsSceneName, joint.Id,
                    joint.A.Name, joint.B == null ? "the world" : joint.B.Name, prim.Name, why);
                OnBroken?.Invoke(joint);
            }
            return gone.Count;
        }

        /// <summary>
        /// Joints just came back from storage (a region start, say). Each prim was saved at its own
        /// moment while the chain swung, so the ends no longer meet, and the solver snapped them
        /// together so hard that bridges and ropes flew off the region. Put every chain touched by
        /// these joints back in the shape it was joined in, at rest: from its world anchors (or a
        /// still end) outwards, each moving body is placed so its joint meets the one before.
        /// </summary>
        public void Settle(IEnumerable<PhysXJoint> restored)
        {
            // Every root linked to the restored joints, and the joints between them.
            HashSet<PhysXPrim> roots = new HashSet<PhysXPrim>();
            Queue<PhysXPrim> grow = new Queue<PhysXPrim>();
            foreach (PhysXJoint joint in restored)
            {
                if (joint == null || joint.Broken)
                    continue;
                if (roots.Add(joint.A.Root)) grow.Enqueue(joint.A.Root);
                if (joint.B != null && roots.Add(joint.B.Root)) grow.Enqueue(joint.B.Root);
            }
            if (roots.Count == 0)
                return;
            List<PhysXJoint> chain = new List<PhysXJoint>();
            HashSet<int> seen = new HashSet<int>();
            while (grow.Count > 0)
            {
                PhysXPrim root = grow.Dequeue();
                foreach (PhysXJoint joint in m_joints.Values)
                {
                    if (joint.A.Root != root && (joint.B == null || joint.B.Root != root))
                        continue;
                    if (!seen.Add(joint.Id))
                        continue;
                    chain.Add(joint);
                    if (roots.Add(joint.A.Root)) grow.Enqueue(joint.A.Root);
                    if (joint.B != null && roots.Add(joint.B.Root)) grow.Enqueue(joint.B.Root);
                }
            }

            // Still bodies stay put; world anchors place their bodies first.
            HashSet<PhysXPrim> placed = new HashSet<PhysXPrim>();
            Queue<PhysXPrim> from = new Queue<PhysXPrim>();
            foreach (PhysXPrim root in roots)
                if (!root.IsDynamic)
                {
                    placed.Add(root);
                    from.Enqueue(root);
                }
            foreach (PhysXJoint joint in chain)
            {
                PhysXPrim a = joint.A.Root;
                if (joint.B != null || placed.Contains(a))
                    continue;
                PlaceToMeet(joint.A, joint.PosA, joint.RotA, joint.PosB, joint.RotB);
                placed.Add(a);
                from.Enqueue(a);
            }

            int moved = 0;
            while (true)
            {
                while (from.Count > 0)
                {
                    PhysXPrim done = from.Dequeue();
                    foreach (PhysXJoint joint in chain)
                    {
                        if (joint.B == null)
                            continue;
                        PhysXPrim a = joint.A.Root, b = joint.B.Root;
                        if (a == done && !placed.Contains(b))
                        {
                            Meet(joint.B, joint.PosB, joint.RotB, joint.A, joint.PosA, joint.RotA);
                            placed.Add(b);
                            from.Enqueue(b);
                            moved++;
                        }
                        else if (b == done && !placed.Contains(a))
                        {
                            Meet(joint.A, joint.PosA, joint.RotA, joint.B, joint.PosB, joint.RotB);
                            placed.Add(a);
                            from.Enqueue(a);
                            moved++;
                        }
                    }
                }
                // A chain with no anchor and no still end: it stays where it is, at rest.
                PhysXPrim loose = null;
                foreach (PhysXPrim root in roots)
                    if (!placed.Contains(root)) { loose = root; break; }
                if (loose == null)
                    break;
                loose.PlaceAtRest(loose.WorldPosition, loose.WorldRotation);
                placed.Add(loose);
                from.Enqueue(loose);
            }
            m_log.DebugFormat("[PHYSX] {0}: settled {1} joints, {2} bodies placed", m_scene.PhysicsSceneName, chain.Count, moved);
            m_watchStart = -1.0;    // watch the chains for a minute from the next step
        }

        // Diagnostics after a restore (2026-12-21: restored bridges still flew apart a few seconds after
        // the restart). Twice a second for WatchSeconds: the fastest jointed body and the widest joint gap.
        private const double WatchSeconds = 60.0;
        private const double WatchInterval = 0.5;
        private double m_watchStart = double.NaN;
        private double m_nextWatch;

        // Always on (2026-12-22: a rope "blew up" during a fresh build and the log had nothing): once a
        // second, if a jointed body is faster than AlarmSpeed or a joint is pulled AlarmGap apart, one WARN
        // line with the same facts as the watch, plus how many jointed bodies are held (selected or static).
        private const double AlarmInterval = 1.0;
        private const float AlarmSpeed = 20f;
        private const float AlarmGap = 1f;
        private double m_nextAlarm;

        private void WatchTick(double now)
        {
            bool watching = !double.IsNaN(m_watchStart);
            if (watching && m_watchStart < 0.0)
            {
                m_watchStart = now;
                m_nextWatch = now;
            }
            if (watching && now - m_watchStart > WatchSeconds)
            {
                m_watchStart = double.NaN;
                m_log.InfoFormat("[PHYSX] {0}: watch done", m_scene.PhysicsSceneName);
                watching = false;
            }
            if (watching ? now < m_nextWatch : now < m_nextAlarm)
                return;
            if (watching)
                m_nextWatch = now + WatchInterval;
            else
                m_nextAlarm = now + AlarmInterval;

            PhysXPrim fastest = null;
            Vector3 fastestV = Vector3.Zero;
            float fastestSpeed = -1f;
            PhysXJoint widest = null;
            float widestGap = -1f;
            int live = 0;
            var held = new HashSet<PhysXPrim>();
            foreach (PhysXJoint joint in m_joints.Values)
            {
                if (!joint.Live)
                    continue;
                live++;
                PhysXPrim ra = joint.A.Root;
                InActor(joint.A, joint.PosA, joint.RotA, out Vector3 pa, out _);
                Vector3 endA = ra.WorldPosition + pa * ra.WorldRotation;
                Vector3 endB = joint.PosB;
                if (joint.B != null)
                {
                    PhysXPrim rb = joint.B.Root;
                    InActor(joint.B, joint.PosB, joint.RotB, out Vector3 pb, out _);
                    endB = rb.WorldPosition + pb * rb.WorldRotation;
                }
                float gap = Vector3.Distance(endA, endB);
                if (!(gap <= widestGap))
                {
                    widestGap = gap;
                    widest = joint;
                }
                foreach (PhysXPrim r in new[] { ra, joint.B?.Root })
                {
                    if (r == null)
                        continue;
                    if (r.IsSelected || !r.IsDynamic)
                        held.Add(r);
                    if (!r.IsDynamic || r.Actor == IntPtr.Zero)
                        continue;
                    Vector3 v = m_api.GetBodyLinearVelocity(r.Actor);
                    float sp = v.Length();
                    if (!(sp <= fastestSpeed))
                    {
                        fastestSpeed = sp;
                        fastestV = v;
                        fastest = r;
                    }
                }
            }
            if (live == 0)
                return;
            if (!watching && fastestSpeed <= AlarmSpeed && widestGap <= AlarmGap)
                return;

            string heldNames = held.Count == 0 ? "none" : string.Join(", ", held.Take(3).Select(h => h.Name + (h.IsSelected ? " (selected)" : " (static)"))) + (held.Count > 3 ? ", ..." : "");
            string line = string.Format("[PHYSX] {0}: {1}, {2} live joints: fastest {3} {4:F2} m/s {5} at {6}, mass {7:F1} kg; widest gap {8:F3} m, joint {9} {10} - {11}; held {12}: {13}",
                m_scene.PhysicsSceneName, watching ? string.Format("watch +{0:F1}s", now - m_watchStart) : "ALARM", live,
                fastest?.Name ?? "-", fastestSpeed, fastestV, fastest?.WorldPosition, fastest?.Mass ?? 0f,
                widestGap, widest?.Id, widest?.A.Name, widest?.B == null ? "world" : widest.B.Name, held.Count, heldNames);
            if (watching)
                m_log.Debug(line);
            else
                m_log.Warn(line);
        }

        // Place the body carrying `prim` so its joint frame (pos, rot in prim's frame) meets `other`'s.
        private static void Meet(PhysXPrim prim, Vector3 pos, Quaternion rot, PhysXPrim other, Vector3 otherPos, Quaternion otherRot)
        {
            InActor(other, otherPos, otherRot, out Vector3 ap, out Quaternion ar);
            PhysXPrim otherRoot = other.Root;
            Vector3 point = otherRoot.WorldPosition + ap * otherRoot.WorldRotation;
            Quaternion frame = otherRoot.WorldRotation * ar;
            PlaceToMeet(prim, pos, rot, point, frame);
        }

        // Place the body carrying `prim` so its joint frame (pos, rot in prim's frame) sits at a world pose.
        private static void PlaceToMeet(PhysXPrim prim, Vector3 pos, Quaternion rot, Vector3 point, Quaternion frame)
        {
            PhysXPrim root = prim.Root;
            if (!root.IsDynamic)
                return;
            InActor(prim, pos, rot, out Vector3 ap, out Quaternion ar);
            Quaternion rootRot = Quaternion.Normalize(frame * Quaternion.Inverse(ar));
            Vector3 rootPos = point - ap * rootRot;
            root.PlaceAtRest(rootPos, rootRot);
        }

        public void GetForce(PhysXJoint joint, out Vector3 force, out Vector3 torque)
        {
            force = Vector3.Zero;
            torque = Vector3.Zero;
            if (joint.Live)
                m_api.GetJointForce(joint.Native, out force, out torque);
        }

        /// <summary>The scene is going: release every native joint before the actors.</summary>
        internal void Clear()
        {
            foreach (PhysXJoint joint in m_joints.Values)
                Unmake(joint);
            m_joints.Clear();
        }

        #endregion

        #region Wind

        // Air: 0.5 * density 1.2 kg/m3 * drag coefficient 1.2.
        private const float AirDrag = 0.72f;
        private const double WindSampleInterval = 0.5;
        private readonly Dictionary<PhysXPrim, Vector3> m_windAt = new Dictionary<PhysXPrim, Vector3>();
        private double m_nextWindSample;

        /// <summary>Wind (m/s) at a point in the region; null = no wind. The scene sets it from the wind module.</summary>
        public Func<Vector3, Vector3> WindAt;

        /// <summary>
        /// Gust level 0-100 of the region's GustyWind; null or 0 = no flutter. The wind itself only changes about
        /// once a second, so the quick 1-3 Hz flutter inside a gust is added here. Sampled with the wind.
        /// </summary>
        public Func<float> GustLevel;
        private float m_gustLevel;

        // How much the flutter adds at gust level 100: the push swings 25% either way.
        private const float TurbulenceShare = 0.25f;

        // The wind may push a body with at most this many times its own weight. A plank of tens
        // of kg never comes near it; a 1 kg rope link at JointWindScale 50 would get 20+ times its
        // weight, more than its joints can hold, and the rope thrashes (DreamLink Sandbox 2026-12-22).
        private const float MaxWindPerWeight = 1.5f;

        /// <summary>
        /// Flutter between -1 and 1: three sines at 1.1, 1.9 and 2.7 Hz, their phases taken from the position so
        /// planks a few metres apart do not move in step.
        /// </summary>
        public static float Turbulence(double now, Vector3 at)
        {
            double p = at.X * 0.37 + at.Y * 0.53 + at.Z * 0.29;
            double s = Math.Sin(2.0 * Math.PI * 1.1 * now + p)
                     + 0.7 * Math.Sin(2.0 * Math.PI * 1.9 * now + p * 1.7)
                     + 0.5 * Math.Sin(2.0 * Math.PI * 2.7 * now + p * 2.3);
            return (float)(s / 2.2);
        }

        /// <summary>
        /// Before each step: push every moving jointed body with the wind, drag =
        /// AirDrag * area facing the wind * |v| * v, v = wind - body velocity. The
        /// wind is sampled twice a second. Only jointed bodies: a bridge, not every crate.
        /// now is a clock in seconds.
        /// </summary>
        internal void ApplyWind(float scale, double now, float dt)
        {
            WatchTick(now);
            ClampSpeeds();
            if (WindAt == null || scale <= 0f || m_joints.Count == 0)
                return;

            if (now >= m_nextWindSample)
            {
                m_nextWindSample = now + WindSampleInterval;
                m_windAt.Clear();
                float level = GustLevel != null ? GustLevel() : 0f;
                m_gustLevel = float.IsNaN(level) ? 0f : Math.Clamp(level, 0f, 100f);
            }

            m_blown.Clear();
            foreach (PhysXJoint joint in m_joints.Values)
            {
                if (!joint.Live)
                    continue;
                Blow(joint.A.Root, scale, now, dt);
                if (joint.B != null)
                    Blow(joint.B.Root, scale, now, dt);
            }
        }

        /// <summary>The fastest a jointed body may move, m/s. Faster means the chain has gone wrong; a
        /// viewer sent a rope link at hundreds of m/s crashed (2026-12-22).</summary>
        internal const float MaxJointedSpeed = 50f;

        private void ClampSpeeds()
        {
            m_blown.Clear();
            foreach (PhysXJoint joint in m_joints.Values)
            {
                if (!joint.Live)
                    continue;
                Clamp(joint.A.Root);
                if (joint.B != null)
                    Clamp(joint.B.Root);
            }
        }

        private void Clamp(PhysXPrim root)
        {
            if (!root.IsDynamic || root.Actor == IntPtr.Zero || !m_blown.Add(root))
                return;
            Vector3 v = m_api.GetBodyLinearVelocity(root.Actor);
            float speed = v.Length();
            if (speed > MaxJointedSpeed && float.IsFinite(speed))
                m_api.SetBodyLinearVelocity(root.Actor, v * (MaxJointedSpeed / speed));
        }

        // Bodies already pushed this step: one push per body, however many joints it has.
        private readonly HashSet<PhysXPrim> m_blown = new HashSet<PhysXPrim>();

        private void Blow(PhysXPrim root, float scale, double now, float dt)
        {
            if (!root.IsDynamic || root.Actor == IntPtr.Zero || !m_blown.Add(root))
                return;

            if (!m_windAt.TryGetValue(root, out Vector3 wind))
            {
                wind = WindAt(root.WorldPosition);
                m_windAt[root] = wind;
            }
            // A wind module gone wrong must not put NaN into PhysX: skip the push.
            if (!float.IsFinite(wind.X) || !float.IsFinite(wind.Y) || !float.IsFinite(wind.Z))
                return;
            if (m_gustLevel > 0f)
                wind *= 1f + TurbulenceShare * (m_gustLevel / 100f) * Turbulence(now, root.WorldPosition);

            // The body's velocity now, not root.Velocity: that is copied once a frame
            // (up to 5 steps old) and reads zero while the prim thinks it is at rest.
            // A stale velocity keeps pushing a light rope link the same way and it
            // swings harder every step until it flies off (DreamLink Sandbox 2026-12-21).
            Vector3 relative = wind - m_api.GetBodyLinearVelocity(root.Actor);
            float speed = relative.Length();
            if (speed < 0.01f || !float.IsFinite(speed))
                return;

            // The box's area facing the wind, from the wind direction in the body's frame.
            Vector3 w = (relative / speed) * Quaternion.Inverse(root.WorldRotation);
            Vector3 size = root.Size;
            float area = Math.Abs(w.X) * size.Y * size.Z + Math.Abs(w.Y) * size.X * size.Z + Math.Abs(w.Z) * size.X * size.Y;
            float push = AirDrag * scale * area * speed;
            // Drag can slow a body to the wind's speed, never past it: in one step the
            // push may take away at most half of the speed difference. Without this a
            // big JointWindScale on a light body overshoots and grows each step.
            if (dt > 0f)
                push = Math.Min(push, 0.5f * root.Mass / dt);
            push = Math.Min(push, MaxWindPerWeight * 9.81f * root.Mass / speed);
            root.AddForceAtWorldPoint(relative * push, root.WorldPosition);
        }

        #endregion
    }
}
