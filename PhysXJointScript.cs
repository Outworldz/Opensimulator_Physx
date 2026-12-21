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
using System.Collections.Generic;
using System.Reflection;
using log4net;
using OpenMetaverse;
using OpenMetaverse.StructuredData;
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// The LSL side of PhysX joints (rope bridges, chains): physxJoin, physxAnchor,
    /// physxChain, physxUnjoin, physxUnjoinAll, physxJoints, physxJointInfo and
    /// physxSetPhysical, registered through the script comms module like BulletSim's
    /// ExtendedPhysics. A script may only join prims with the same owner as its own.
    ///
    /// Each joint is saved in its first prim (dynamic attributes, store PhysX/Joints),
    /// so it is back before the first physics step after a region restart: physical
    /// planks load before any script runs and would fall before a script could
    /// rebuild them. A copy of a jointed prim does not keep the joint.
    /// </summary>
    public class PhysXJointScript : IRegionModuleBase
    {
        // A region module only so the comms module takes it; PhysXModule creates and starts it.
        public string Name { get { return "PhysXJoints"; } }
        public Type ReplaceableInterface { get { return null; } }
        public void Initialise(Nini.Config.IConfigSource source) { }
        public void Close() { }
        public void AddRegion(Scene scene) { }
        public void RemoveRegion(Scene scene) { }
        public void RegionLoaded(Scene scene) { }

        private static readonly ILog m_log = LogManager.GetLogger(MethodBase.GetCurrentMethod().DeclaringType);

        private const string Namespace = "PhysX";
        private const string StoreName = "Joints";

        private readonly Scene m_scene;
        private readonly PhysXScene m_physics;
        private IScriptModuleComms m_comms;

        // Where each live joint is saved: the part that holds it and its key in the store.
        private readonly Dictionary<int, (UUID part, string key)> m_saved = new Dictionary<int, (UUID, string)>();
        // Saved joints whose other prim has not loaded yet.
        private readonly List<(SceneObjectPart part, string key, OSDMap entry)> m_pending =
            new List<(SceneObjectPart, string, OSDMap)>();

        #region Constants

        // Parameters for the list argument: [PHYSX_SWING, 45.0, PHYSX_SLACK, 0.05, ...]
        [ScriptConstant] public const int PHYSX_SWING = 1;          // degrees each way across the joint (0 locks, 180 frees)
        [ScriptConstant] public const int PHYSX_TWIST = 2;          // degrees each prim may roll against the next (0 = locked, the default)
        [ScriptConstant] public const int PHYSX_SLACK = 3;          // metres the gap may open along the chain
        [ScriptConstant] public const int PHYSX_BREAK_FORCE = 4;    // newtons; 0 = never breaks
        [ScriptConstant] public const int PHYSX_BREAK_TORQUE = 5;   // newton metres; 0 = never breaks
        [ScriptConstant] public const int PHYSX_STIFFNESS = 6;      // 0 = hard limits; more = springy limits
        [ScriptConstant] public const int PHYSX_DAMPING = 7;        // how fast swinging dies away (0.5 default)
        [ScriptConstant] public const int PHYSX_SWAY = 8;           // degrees a whole bridge may swing sideways at its anchors (30)

        // physxChain anchorEnds
        [ScriptConstant] public const int PHYSX_ANCHOR_FIRST = 1;
        [ScriptConstant] public const int PHYSX_ANCHOR_LAST = 2;

        // physxJointInfo state
        [ScriptConstant] public const int PHYSX_JOINT_GONE = 0;
        [ScriptConstant] public const int PHYSX_JOINT_LIVE = 1;
        [ScriptConstant] public const int PHYSX_JOINT_WAITING = 2;  // no end is physical yet

        // Errors (negative return values)
        [ScriptConstant] public const int PHYSX_ERR_NOT_FOUND = -1;
        [ScriptConstant] public const int PHYSX_ERR_NOT_OWNER = -2;
        [ScriptConstant] public const int PHYSX_ERR_NO_PHYSICS = -3;
        [ScriptConstant] public const int PHYSX_ERR_BAD_PARAMS = -4;

        #endregion

        internal PhysXJointScript(Scene scene, PhysXScene physics)
        {
            m_scene = scene;
            m_physics = physics;
        }

        internal void Start()
        {
            if (m_physics.Joints == null)
                return;
            m_comms = m_scene.RequestModuleInterface<IScriptModuleComms>();
            if (m_comms == null)
            {
                m_log.WarnFormat("[PHYSX] {0}: no script comms module, physx* joint functions are off", m_physics.PhysicsSceneName);
                return;
            }
            m_comms.RegisterScriptInvocations(this);
            m_comms.RegisterConstants(this);
            m_scene.EventManager.OnObjectAddedToScene += OnObjectAdded;
            m_physics.Joints.OnBroken += OnBroken;
        }

        internal void Stop()
        {
            m_scene.EventManager.OnObjectAddedToScene -= OnObjectAdded;
            if (m_physics.Joints != null)
                m_physics.Joints.OnBroken -= OnBroken;
        }

        #region LSL functions

        /// <summary>Join two prims where they face each other. Returns the joint id, or a PHYSX_ERR_ value.</summary>
        [ScriptInvocation]
        public int physxJoin(UUID hostID, UUID scriptID, UUID a, UUID b, object[] parms)
        {
            if (!ReadParams(parms, out PhysXJointParams p))
                return PHYSX_ERR_BAD_PARAMS;
            int err = Find(hostID, a, out SceneObjectPart partA, out PhysXPrim primA);
            if (err != 0)
                return err;
            err = Find(hostID, b, out SceneObjectPart partB, out PhysXPrim primB);
            if (err != 0)
                return err;
            lock (m_physics.SimLock)
            {
                PhysXJoint joint = m_physics.Joints.Join(primA, primB, p);
                if (joint == null)
                    return PHYSX_ERR_BAD_PARAMS;
                Save(partA, partB.UUID.ToString(), joint);
                return joint.Id;
            }
        }

        /// <summary>Fix a prim to a point in the region. Returns the joint id, or a PHYSX_ERR_ value.</summary>
        [ScriptInvocation]
        public int physxAnchor(UUID hostID, UUID scriptID, UUID a, Vector3 point, object[] parms)
        {
            if (!ReadParams(parms, out PhysXJointParams p))
                return PHYSX_ERR_BAD_PARAMS;
            int err = Find(hostID, a, out SceneObjectPart part, out PhysXPrim prim);
            if (err != 0)
                return err;
            lock (m_physics.SimLock)
            {
                PhysXJoint joint = m_physics.Joints.Anchor(prim, point, p);
                if (joint == null)
                    return PHYSX_ERR_BAD_PARAMS;
                Save(part, WorldKey, joint);
                return joint.Id;
            }
        }

        /// <summary>
        /// Join the prims in the list end to end, in order. anchorEnds (PHYSX_ANCHOR_FIRST |
        /// PHYSX_ANCHOR_LAST) also fixes the first and/or last to the world at its outer edge.
        /// Returns how many joints were made, or a PHYSX_ERR_ value (then none are made).
        /// </summary>
        [ScriptInvocation]
        public int physxChain(UUID hostID, UUID scriptID, object[] keys, int anchorEnds, object[] parms)
        {
            if (!ReadParams(parms, out PhysXJointParams p) || keys == null || keys.Length < 1)
                return PHYSX_ERR_BAD_PARAMS;
            var parts = new List<SceneObjectPart>();
            var prims = new List<PhysXPrim>();
            foreach (object k in keys)
            {
                if (!TryKey(k, out UUID id))
                    return PHYSX_ERR_BAD_PARAMS;
                int err = Find(hostID, id, out SceneObjectPart part, out PhysXPrim prim);
                if (err != 0)
                    return err;
                parts.Add(part);
                prims.Add(prim);
            }

            int made = 0;
            lock (m_physics.SimLock)
            {
                PhysXJointSet joints = m_physics.Joints;
                for (int i = 0; i + 1 < prims.Count; i++)
                {
                    PhysXJoint joint = joints.Join(prims[i], prims[i + 1], p);
                    if (joint != null)
                    {
                        Save(parts[i], parts[i + 1].UUID.ToString(), joint);
                        made++;
                    }
                }
                if (prims.Count > 1)
                {
                    int last = prims.Count - 1;
                    if ((anchorEnds & PHYSX_ANCHOR_FIRST) != 0)
                        made += AnchorEdge(parts[0], prims[0], prims[1], p);
                    if ((anchorEnds & PHYSX_ANCHOR_LAST) != 0)
                        made += AnchorEdge(parts[last], prims[last], prims[last - 1], p);
                }
            }
            m_log.InfoFormat("[PHYSX] {0}: chain of {1} prims, {2} joints", m_physics.PhysicsSceneName, prims.Count, made);
            return made;
        }

        /// <summary>
        /// Weld prims into one breakable piece (a wall, a pillar): every two of them that share
        /// a face get a rigid joint, and with anchorGround the lowest ones are fixed to the world.
        /// Only PHYSX_BREAK_FORCE and PHYSX_BREAK_TORQUE (and PHYSX_DAMPING) count in parms; a
        /// hit harder than that snaps joints and knocks chunks loose. Each prim must be its own
        /// object (not linked); weld them laid out non-physical, then physxSetPhysical.
        /// Returns how many joints were made, or a PHYSX_ERR_ value (then none are made).
        /// </summary>
        [ScriptInvocation]
        public int physxWeld(UUID hostID, UUID scriptID, object[] keys, int anchorGround, object[] parms)
        {
            if (!ReadParams(parms, out PhysXJointParams p) || keys == null || keys.Length < 1
                || keys.Length > PhysXJointSet.MaxWeld)
                return PHYSX_ERR_BAD_PARAMS;
            var parts = new List<SceneObjectPart>();
            var prims = new List<PhysXPrim>();
            var index = new Dictionary<PhysXPrim, int>();
            foreach (object k in keys)
            {
                if (!TryKey(k, out UUID id))
                    return PHYSX_ERR_BAD_PARAMS;
                int err = Find(hostID, id, out SceneObjectPart part, out PhysXPrim prim);
                if (err != 0)
                    return err;
                if (index.ContainsKey(prim))
                    continue;
                index[prim] = prims.Count;
                parts.Add(part);
                prims.Add(prim);
            }

            List<PhysXJoint> made;
            lock (m_physics.SimLock)
            {
                made = m_physics.Joints.Weld(prims, p, anchorGround != 0);
                foreach (PhysXJoint joint in made)
                {
                    SceneObjectPart self = parts[index[joint.A]];
                    Save(self, joint.B == null ? WorldKey : parts[index[joint.B]].UUID.ToString(), joint);
                }
            }
            m_log.InfoFormat("[PHYSX] {0}: welded {1} prims with {2} joints (break force {3} N, torque {4} N m)",
                m_physics.PhysicsSceneName, prims.Count, made.Count, p.BreakForce, p.BreakTorque);
            return made.Count;
        }

        private int AnchorEdge(SceneObjectPart part, PhysXPrim end, PhysXPrim neighbour, PhysXJointParams p)
        {
            PhysXJoint joint = m_physics.Joints.AnchorOuterEdge(end, neighbour, p);
            if (joint == null)
                return 0;
            Save(part, WorldKey, joint);
            return 1;
        }

        /// <summary>Remove one joint. Returns 1, or 0 if there was no such joint.</summary>
        [ScriptInvocation]
        public int physxUnjoin(UUID hostID, UUID scriptID, int jointId)
        {
            lock (m_physics.SimLock)
            {
                PhysXJoint joint = m_physics.Joints.Get(jointId);
                if (joint == null)
                    return 0;
                if (!OwnsPrim(hostID, joint.A) || (joint.B != null && !OwnsPrim(hostID, joint.B)))
                    return PHYSX_ERR_NOT_OWNER;
                Forget(jointId);
                return m_physics.Joints.Remove(jointId) ? 1 : 0;
            }
        }

        /// <summary>Remove every joint on a prim. Returns how many went, or a PHYSX_ERR_ value.</summary>
        [ScriptInvocation]
        public int physxUnjoinAll(UUID hostID, UUID scriptID, UUID a)
        {
            int err = Find(hostID, a, out _, out PhysXPrim prim);
            if (err != 0)
                return err;
            lock (m_physics.SimLock)
            {
                List<PhysXJoint> on = m_physics.Joints.On(prim);
                foreach (PhysXJoint joint in on)
                {
                    Forget(joint.Id);
                    m_physics.Joints.Remove(joint.Id);
                }
                return on.Count;
            }
        }

        /// <summary>The ids of the joints on a prim.</summary>
        [ScriptInvocation]
        public object[] physxJoints(UUID hostID, UUID scriptID, UUID a)
        {
            if (Find(hostID, a, out _, out PhysXPrim prim) != 0)
                return new object[0];
            lock (m_physics.SimLock)
            {
                List<PhysXJoint> on = m_physics.Joints.On(prim);
                object[] ids = new object[on.Count];
                for (int i = 0; i < on.Count; i++)
                    ids[i] = on[i].Id;
                return ids;
            }
        }

        /// <summary>[state, force N, torque N m, other prim key (NULL_KEY = the world)].</summary>
        [ScriptInvocation]
        public object[] physxJointInfo(UUID hostID, UUID scriptID, int jointId)
        {
            lock (m_physics.SimLock)
            {
                PhysXJoint joint = m_physics.Joints.Get(jointId);
                if (joint == null)
                    return new object[] { PHYSX_JOINT_GONE, 0f, 0f, UUID.Zero };
                m_physics.Joints.GetForce(joint, out Vector3 force, out Vector3 torque);
                SceneObjectPart other = joint.B == null ? null : m_scene.GetSceneObjectPart(joint.B.LocalID);
                return new object[] { joint.Live ? PHYSX_JOINT_LIVE : PHYSX_JOINT_WAITING, force.Length(), torque.Length(),
                    other == null ? UUID.Zero : other.UUID };
            }
        }

        /// <summary>
        /// Turn physics on or off for whole objects (each key's object). Lets a builder join
        /// planks laid out non-physical, then let them hang. Returns how many changed.
        /// </summary>
        [ScriptInvocation]
        public int physxSetPhysical(UUID hostID, UUID scriptID, object[] keys, int on)
        {
            int changed = 0;
            foreach (object k in keys ?? new object[0])
            {
                if (!TryKey(k, out UUID id))
                    continue;
                SceneObjectPart part = m_scene.GetSceneObjectPart(id);
                if (part == null || part.ParentGroup == null || part.ParentGroup.IsAttachment || !SameOwner(hostID, part))
                    continue;
                part.ParentGroup.ScriptSetPhysicsStatus(on != 0);
                changed++;
            }
            return changed;
        }

        #endregion

        #region Helpers

        private static bool TryKey(object k, out UUID id)
        {
            if (k is UUID u)
            {
                id = u;
                return true;
            }
            return UUID.TryParse(k as string ?? string.Empty, out id);
        }

        private bool SameOwner(UUID hostID, SceneObjectPart part)
        {
            SceneObjectPart host = m_scene.GetSceneObjectPart(hostID);
            return host != null && host.OwnerID == part.OwnerID;
        }

        private bool OwnsPrim(UUID hostID, PhysXPrim prim)
        {
            SceneObjectPart part = m_scene.GetSceneObjectPart(prim.LocalID);
            return part != null && SameOwner(hostID, part);
        }

        private int Find(UUID hostID, UUID id, out SceneObjectPart part, out PhysXPrim prim)
        {
            prim = null;
            part = m_scene.GetSceneObjectPart(id);
            if (part == null || part.ParentGroup == null || part.ParentGroup.IsAttachment)
                return PHYSX_ERR_NOT_FOUND;
            if (!SameOwner(hostID, part))
                return PHYSX_ERR_NOT_OWNER;
            prim = part.PhysActor as PhysXPrim;
            return prim == null ? PHYSX_ERR_NO_PHYSICS : 0;
        }

        private static float Number(object o)
        {
            return o switch
            {
                float f => f,
                int i => i,
                double d => (float)d,
                _ => float.NaN,
            };
        }

        /// <summary>An LSL parameter list [PHYSX_SWING, 45.0, ...] to joint settings; false when it is not valid.</summary>
        public static bool ReadParams(object[] parms, out PhysXJointParams p)
        {
            p = PhysXJointParams.Default;
            if (parms == null)
                return true;
            if (parms.Length % 2 != 0)
                return false;
            const float Deg = MathF.PI / 180f;
            for (int i = 0; i < parms.Length; i += 2)
            {
                if (parms[i] is not int code)
                    return false;
                float v = Number(parms[i + 1]);
                if (!float.IsFinite(v) || v < 0f)
                    return false;
                switch (code)
                {
                    case PHYSX_SWING: p.Swing = v * Deg; break;
                    case PHYSX_TWIST: p.Twist = v * Deg; break;
                    case PHYSX_SLACK: p.Slack = Math.Min(v, 10f); break;
                    case PHYSX_BREAK_FORCE: p.BreakForce = v; break;
                    case PHYSX_BREAK_TORQUE: p.BreakTorque = v; break;
                    case PHYSX_STIFFNESS: p.Stiffness = v; break;
                    case PHYSX_DAMPING: p.Damping = v; break;
                    case PHYSX_SWAY: p.Sway = v * Deg; break;
                    default: return false;
                }
            }
            return true;
        }

        // A prim has at most one world anchor: anchoring it again replaces it. A key with the
        // point in it gave a rebuilt (sagged) bridge a second anchor beside the restored one.
        private const string WorldKey = "world";

        #endregion

        #region Saving with the prims

        /// <summary>A joint as saved in its first prim. other is the second prim, or UUID.Zero for the world.</summary>
        public static OSDMap ToEntry(UUID self, UUID other, PhysXJoint joint)
        {
            PhysXJointParams p = joint.Params;
            OSDMap entry = new OSDMap
            {
                ["self"] = OSD.FromUUID(self),
                ["pa"] = OSD.FromVector3(joint.PosA),
                ["ra"] = OSD.FromQuaternion(joint.RotA),
                ["pb"] = OSD.FromVector3(joint.PosB),
                ["rb"] = OSD.FromQuaternion(joint.RotB),
                ["swing"] = OSD.FromReal(p.Swing),
                ["twist"] = OSD.FromReal(p.Twist),
                ["slack"] = OSD.FromReal(p.Slack),
                ["bf"] = OSD.FromReal(p.BreakForce),
                ["bt"] = OSD.FromReal(p.BreakTorque),
                ["stiff"] = OSD.FromReal(p.Stiffness),
                ["damp"] = OSD.FromReal(p.Damping),
            };
            if (other != UUID.Zero)
                entry["other"] = OSD.FromUUID(other);
            return entry;
        }

        /// <summary>A saved joint back on its prims (b null for the world); not yet added to the scene.</summary>
        public static PhysXJoint FromEntry(OSDMap entry, PhysXPrim a, PhysXPrim b)
        {
            return new PhysXJoint
            {
                A = a,
                B = b,
                PosA = entry["pa"].AsVector3(),
                RotA = entry["ra"].AsQuaternion(),
                PosB = entry["pb"].AsVector3(),
                RotB = entry["rb"].AsQuaternion(),
                Params = new PhysXJointParams
                {
                    Swing = (float)entry["swing"].AsReal(),
                    Twist = (float)entry["twist"].AsReal(),
                    Slack = (float)entry["slack"].AsReal(),
                    BreakForce = (float)entry["bf"].AsReal(),
                    BreakTorque = (float)entry["bt"].AsReal(),
                    Stiffness = (float)entry["stiff"].AsReal(),
                    Damping = (float)entry["damp"].AsReal(),
                },
            };
        }

        private void Save(SceneObjectPart part, string key, PhysXJoint joint)
        {
            OSDMap entry = ToEntry(part.UUID, key == WorldKey ? UUID.Zero : new UUID(key), joint);

            // A second joint between the same two prims (or at the same point) replaces the first.
            foreach (KeyValuePair<int, (UUID part, string key)> saved in new List<KeyValuePair<int, (UUID, string)>>(m_saved))
            {
                if (saved.Value.part == part.UUID && saved.Value.key == key && saved.Key != joint.Id)
                {
                    m_saved.Remove(saved.Key);
                    m_physics.Joints.Remove(saved.Key);
                }
            }

            // A prim that never stored custom data has no DynAttrs at all.
            part.DynAttrs ??= new DAMap();
            OSDMap store = part.DynAttrs.GetStore(Namespace, StoreName) ?? new OSDMap();
            store[key] = entry;
            part.DynAttrs.SetStore(Namespace, StoreName, store);
            part.ParentGroup.HasGroupChanged = true;
            m_saved[joint.Id] = (part.UUID, key);
        }

        /// <summary>Drop a joint from its prim's saved store. Under the scene lock.</summary>
        private void Forget(int jointId)
        {
            if (!m_saved.TryGetValue(jointId, out (UUID part, string key) saved))
                return;
            m_saved.Remove(jointId);
            SceneObjectPart part = m_scene.GetSceneObjectPart(saved.part);
            OSDMap store = part?.DynAttrs?.GetStore(Namespace, StoreName);
            if (store == null)
                return;
            store.Remove(saved.key);
            if (store.Count == 0)
                part.DynAttrs.RemoveStore(Namespace, StoreName);
            else
                part.DynAttrs.SetStore(Namespace, StoreName, store);
            part.ParentGroup.HasGroupChanged = true;
        }

        private void OnBroken(PhysXJoint joint)
        {
            Forget(joint.Id);   // called from CheckBroken, already under the scene lock
        }

        /// <summary>
        /// An object arrived (loaded at region start, rezzed, copied). Put back the joints
        /// saved in its prims, and any saved joint that was waiting for one of its prims.
        /// </summary>
        private void OnObjectAdded(SceneObjectGroup group)
        {
            lock (m_physics.SimLock)
            {
                foreach (SceneObjectPart part in group.Parts)
                {
                    if (part.DynAttrs == null || !part.DynAttrs.TryGetStore(Namespace, StoreName, out OSDMap store))
                        continue;
                    if (group.IsAttachment)
                        continue;
                    // Snapshot the keys: libomv's OSDMap.CopyTo throws NotImplemented,
                    // so new List<KeyValuePair>(store) failed and no saved joint came back.
                    foreach (string key in new List<string>(store.Keys))
                    {
                        if (store[key] is not OSDMap entry)
                            continue;
                        if (entry["self"].AsUUID() != part.UUID)
                        {
                            // A copy: the joint belongs to the original prim.
                            part.DynAttrs.RemoveStore(Namespace, StoreName);
                            break;
                        }
                        m_pending.Add((part, key, entry));
                    }
                }

                // Anything pending whose prims are now both here.
                List<PhysXJoint> restored = new List<PhysXJoint>();
                for (int i = m_pending.Count - 1; i >= 0; i--)
                {
                    (SceneObjectPart part, string key, OSDMap entry) = m_pending[i];
                    if (part.ParentGroup == null || part.ParentGroup.IsDeleted)
                    {
                        m_pending.RemoveAt(i);
                        continue;
                    }
                    PhysXPrim a = part.PhysActor as PhysXPrim;
                    PhysXPrim b = null;
                    if (entry.ContainsKey("other"))
                    {
                        SceneObjectPart other = m_scene.GetSceneObjectPart(entry["other"].AsUUID());
                        if (other == null)
                            continue;       // not loaded yet
                        b = other.PhysActor as PhysXPrim;
                        if (b == null)
                            continue;
                    }
                    m_pending.RemoveAt(i);
                    if (a == null)
                        continue;
                    PhysXJoint joint = FromEntry(entry, a, b);
                    m_physics.Joints.Restore(joint);
                    m_saved[joint.Id] = (part.UUID, key);
                    restored.Add(joint);
                }
                // Back in the shape they were joined in, at rest: saved as they swung, the ends no
                // longer met, and every bridge and rope in DreamLink Sandbox flew apart on a restart.
                if (restored.Count > 0)
                    m_physics.Joints.Settle(restored);
            }
        }

        #endregion
    }
}
