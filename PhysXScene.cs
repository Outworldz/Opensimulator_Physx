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
using Nini.Config;
using OpenMetaverse;
using OpenMetaverse.StructuredData;
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;
using OpenSim.Region.PhysicsModules.SharedBase;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// PhysicsScene backed by one NVIDIA PhysX PxScene. The simulation runs
    /// at a fixed step; Simulate() accumulates wall time and takes as many
    /// steps as fit, the same scheme ubOde uses.
    /// </summary>
    public class PhysXScene : PhysicsScene
    {
        private static readonly ILog m_log = LogManager.GetLogger(MethodBase.GetCurrentMethod().DeclaringType);

        private readonly Scene m_frameWorkScene;
        private readonly IConfigSource m_config;
        private readonly object m_simLock = new object();

        private PhysXApi m_api;
        private IMesher m_mesher;
        private readonly List<PhysXCharacter> m_characters = new List<PhysXCharacter>();
        private readonly List<PhysXPrim> m_prims = new List<PhysXPrim>();
        private readonly HashSet<PhysXPrim> m_activePrims = new HashSet<PhysXPrim>();
        private readonly HashSet<PhysXPrim> m_subscribedPrims = new HashSet<PhysXPrim>();
        private readonly HashSet<PhysXPrim> m_kinematicPrims = new HashSet<PhysXPrim>();

        /// <summary>Kinematic prims are watched so they can turn static again when idle. Called under the scene lock.</summary>
        internal void SetPrimKinematic(PhysXPrim prim, bool kinematic)
        {
            if (kinematic)
                m_kinematicPrims.Add(prim);
            else
                m_kinematicPrims.Remove(prim);
        }
        private readonly Dictionary<IntPtr, PhysXPrim> m_actorPrims = new Dictionary<IntPtr, PhysXPrim>();
        private float m_gravity = -9.8f;

        // Joints (rope bridges, chains), made by scripts through PhysXJointScript.
        private PhysXJointSet m_joints;
        // [PhysX] JointWindScale: how hard the region wind pushes jointed bodies (0 = off). 1 is real air;
        // a plank bridge then barely moves in a breeze, so the default is ten times that.
        private float m_jointWindScale = 10f;
        // [PhysX] UseGpu: run rigid bodies and the broad phase on an NVIDIA GPU (CUDA). Off by default;
        // without a usable GPU the scene runs on the CPU as usual.
        private bool m_useGpu = false;

        // [PhysX] AvatarWeight: an avatar standing on a jointed body pushes it down with its weight.
        private bool m_avatarWeight = true;

        /// <summary>The region's joints; null when the scene failed to start.</summary>
        public PhysXJointSet Joints { get { return m_joints; } }

        internal bool AvatarWeight { get { return m_avatarWeight; } }

        /// <summary>Native actor to prim, for query and contact results. Called under the scene lock.</summary>
        internal void RegisterActor(IntPtr actor, PhysXPrim prim)
        {
            m_actorPrims[actor] = prim;
        }

        internal void UnregisterActor(IntPtr actor)
        {
            m_actorPrims.Remove(actor);
        }

        internal PhysXPrim FindPrim(IntPtr actor)
        {
            return m_actorPrims.TryGetValue(actor, out PhysXPrim prim) ? prim : null;
        }

        // Bodies currently inside a volume detect (trigger actor, other actor).
        // PhysX reports only entry and exit; the prim must hear every interval.
        private readonly HashSet<(IntPtr, IntPtr)> m_triggerPairs = new HashSet<(IntPtr, IntPtr)>();

        /// <summary>From PhysXApi inside fetchResults, under the scene lock.</summary>
        private void OnContact(IntPtr actor0, IntPtr actor1, Vector3 position, Vector3 normal, float depth)
        {
            PhysXPrim prim0 = FindPrim(actor0);
            PhysXPrim prim1 = FindPrim(actor1);
            bool ground0 = actor0 == m_api.TerrainActor;
            bool ground1 = actor1 == m_api.TerrainActor;
            if ((prim0 == null && !ground0) || (prim1 == null && !ground1))
                return;                 // an avatar's controller: avatars report their own contacts

            if (prim0 != null)
                prim0.CollisionScore += 1f;
            if (prim1 != null)
                prim1.CollisionScore += 1f;

            // PhysX's normal points from actor1 towards actor0.
            if (prim0 != null)
                prim0.AddCollisionEvent(ground1 ? 0 : prim1.LocalID, new ContactPoint(position, -normal, depth, false));
            if (prim1 != null)
                prim1.AddCollisionEvent(ground0 ? 0 : prim0.LocalID, new ContactPoint(position, normal, depth, false));
        }

        private void OnTrigger(IntPtr triggerActor, IntPtr otherActor, bool entered)
        {
            if (entered)
                m_triggerPairs.Add((triggerActor, otherActor));
            else
                m_triggerPairs.Remove((triggerActor, otherActor));
        }

        /// <summary>A volume detect turned solid or phantom: nothing is inside it any more.</summary>
        internal void ForgetTriggerPairs(IntPtr triggerActor)
        {
            m_triggerPairs.RemoveWhere(pair => pair.Item1 == triggerActor);
        }

        private void ReportTriggerPairs()
        {
            if (m_triggerPairs.Count == 0)
                return;
            List<(IntPtr, IntPtr)> stale = null;
            foreach ((IntPtr trigger, IntPtr other) in m_triggerPairs)
            {
                PhysXPrim vd = FindPrim(trigger);
                PhysXPrim body = FindPrim(other);
                if (vd == null || body == null)
                {
                    (stale ??= new List<(IntPtr, IntPtr)>()).Add((trigger, other));
                    continue;
                }
                vd.AddVDTCCollisionEvent(body.LocalID, new ContactPoint(body.Position, Vector3.UnitZ, 0f, false));
            }
            if (stale != null)
                foreach ((IntPtr, IntPtr) pair in stale)
                    m_triggerPairs.Remove(pair);
        }

        internal void SetPrimSubscribed(PhysXPrim prim, bool subscribed)
        {
            if (subscribed)
                m_subscribedPrims.Add(prim);
            else
                m_subscribedPrims.Remove(prim);
        }

        /// <summary>Dynamic prims are polled after every step; statics are not. Called under the scene lock.</summary>
        internal void SetPrimActive(PhysXPrim prim, bool active)
        {
            if (active)
                m_activePrims.Add(prim);
            else
                m_activePrims.Remove(prim);
        }

        /// <summary>Taken for every native call outside Simulate.</summary>
        internal object SimLock { get { return m_simLock; } }

        /// <summary>The region's mesher (Meshmerizer or ubODEMeshmerizer), available after RegionLoaded.</summary>
        internal IMesher Mesher { get { return m_mesher; } }

        // Fixed step, matching ubOde's 50 Hz. Half a step of slack avoids
        // taking a step when the heartbeat arrives slightly early.
        private float m_fixedStep = 0.02f;
        private float m_halfStep;
        private float m_stepTime;
        private double m_lastFrame;
        private int m_frameCount;

        // Region water height; used for buoyancy and FloatOnWater, not a collider.
        private float m_waterLevel;

        // Optional sea waves on top of m_waterLevel ([PhysX] Waves = true), null when off.
        // The waves are asked in grid-wide metres at the time the current frame started.
        private PhysXWaves m_waves;
        private float m_waveHeight = 1f;
        private float m_waveStyle = 0.2f;
        private float m_waveDirection = 90f;
        // [PhysX] WaveSteepness: 0 = sine sea .. 0.95 = sharp peaked crests; negative = from WaveStyle (the original sea).
        private float m_waveSteepness = PhysXWaves.AutoSteepness;
        // [PhysX] WaveCount: component waves, 1..5; 4 is the original sea.
        private int m_waveCount = PhysXWaves.DefaultCount;
        private bool m_wavesFromEnvironment = true;
        private ISimulatorFeaturesModule m_simFeatures;

        // [RemoteAdmin] access_password: physx_set_waves must send it (PhysXWavesRpc).
        private string m_wavePassword = string.Empty;

        /// <summary>The generic message a patched viewer gets when the waves change live: height, style, direction.</summary>
        public const string WavesGenericMessage = "PhysXWaves";

        // [PhysX] WaveViewerWarning: on a waves region, a visitor whose viewer does not draw the waves gets a
        // popup with a download link, once per visit. A viewer draws them when its name holds one of
        // WaveViewerNames (DreamStorm reports "Firestorm-DreamStorm", the first build "Firestorm-Water").
        private bool m_viewerWarning = true;
        private string m_viewerUrl = "https://github.com/Outworldz/DreamStorm/releases";
        private string m_viewerMessage = "This region uses the DreamStorm viewer to make water. Download it here:";
        private string[] m_viewerNames = { "DreamStorm", "Water" };
        private readonly HashSet<UUID> m_viewerWarned = new HashSet<UUID>();
        private const int ViewerWarningDelayMs = 5000;

        // [PhysX] FloatByDensity: physical prims float or sink in water by their
        // density (Archimedes), against this water density in kg/m^3.
        private bool m_floatByDensity;
        private float m_waterDensity = 1025f;

        // [PhysX] Wakes: moving floating objects leave wakes and splashes that rock other objects
        // (PhysXWakeField). WakeScale multiplies their height (0 = off); WakeLife is how long a ring lasts.
        private PhysXWakeField m_wake;
        private float m_wakeScale = 1f;

        /// <summary>Seconds between the pings a moving object drops on the water.</summary>
        internal const float WakeInterval = 0.25f;

        /// <summary>
        /// The generic message a patched viewer gets with new wake pings, five times a second: one string per
        /// ping, "x y time k speed width amp life" (region metres, Unix seconds), invariant culture.
        /// </summary>
        public const string WakeGenericMessage = "PhysXWake";
        // Often enough that new rings near a boat arrive in small steps, not in visible jumps.
        private const double WakeSendInterval = 0.2;
        private const int WakePingsPerMessage = 64;
        private long m_wakeSentCursor;
        private double m_nextWakeSend;
        private double m_nextWakeLog;      // the log says what was sent at most once a minute
        private int m_wakePingsSent;
        private double m_wakeLongest, m_wakeShortest = double.MaxValue, m_wakeHighest;

        // [PhysX] ScriptWaterWaves: llWater returns the wave height instead of the flat
        // level. A test switch for wave diagnostics; SL content expects flat llWater.
        private bool m_scriptWaterWaves;
        private double m_nextWaveDirectionCheck;
        private double m_regionOriginX;
        private double m_regionOriginY;
        private double m_waveTime;

        // Copy of the last heightmap, indexed [y * sizeX + x], for height lookups.
        private float[] m_heightMap;
        private int m_heightMapSizeX;
        private int m_heightMapSizeY;

        /// <summary>Mean water height, without waves.</summary>
        internal float WaterLevel { get { return m_waterLevel; } }

        internal bool FloatByDensity { get { return m_floatByDensity; } }

        internal float WaterDensity { get { return m_waterDensity; } }

        /// <summary>Highest the water surface can be anywhere: the level plus the highest crest.</summary>
        // m_waves can be swapped or nulled by physx_set_waves on another thread: read it once into a local.
        internal bool HasWaves { get { return m_waves != null; } }

        internal float WaterTop
        {
            get
            {
                PhysXWaves waves = m_waves;
                float top = waves == null ? m_waterLevel : m_waterLevel + waves.MaxHeight;
                return m_wake == null ? top : top + m_wake.MaxHeight;
            }
        }

        /// <summary>The wakes on this region's water, or null when [PhysX] Wakes is off.</summary>
        internal PhysXWakeField Wake { get { return m_wake; } }

        internal float WakeScale { get { return m_wakeScale; } }

        /// <summary>Wave clock of the current frame, Unix seconds.</summary>
        internal double WaveTime { get { return m_waveTime; } }

        /// <summary>Grid-wide metres of a region x,y.</summary>
        internal double GridX(float x) { return m_regionOriginX + x; }

        internal double GridY(float y) { return m_regionOriginY + y; }

        /// <summary>Water surface height at a region x,y, waves and wakes included.</summary>
        public float WaterHeightAt(float x, float y)
        {
            return WaterHeightAt(x, y, 0);
        }

        /// <summary>
        /// Water surface height at a region x,y, leaving out the wake of the object with LocalID
        /// exclude, so a boat does not ride its own wake (0 = leave none out).
        /// </summary>
        public float WaterHeightAt(float x, float y, uint exclude)
        {
            PhysXWaves waves = m_waves;
            float h = m_waterLevel;
            if (waves != null)
                h += waves.HeightAt(m_regionOriginX + x, m_regionOriginY + y, m_waveTime);
            PhysXWakeField wake = m_wake;
            if (wake != null)
                h += wake.HeightAt(m_regionOriginX + x, m_regionOriginY + y, m_waveTime, exclude);
            return h;
        }

        /// <summary>Unit normal of the water surface at a region x,y; straight up on a flat calm sea.</summary>
        public Vector3 WaterNormalAt(float x, float y)
        {
            return WaterNormalAt(x, y, 0);
        }

        /// <summary>Unit normal of the water at a region x,y, without the wake of exclude.</summary>
        public Vector3 WaterNormalAt(float x, float y, uint exclude)
        {
            PhysXWaves waves = m_waves;
            Vector3 n = waves == null ? Vector3.UnitZ : waves.NormalAt(m_regionOriginX + x, m_regionOriginY + y, m_waveTime);
            PhysXWakeField wake = m_wake;
            if (wake == null || wake.Count == 0)
                return n;
            // The wake's slope, from heights half a metre either side, tips the sea's normal.
            double gx = m_regionOriginX + x, gy = m_regionOriginY + y;
            float sx = wake.HeightAt(gx + 0.5, gy, m_waveTime, exclude) - wake.HeightAt(gx - 0.5, gy, m_waveTime, exclude);
            float sy = wake.HeightAt(gx, gy + 0.5, m_waveTime, exclude) - wake.HeightAt(gx, gy - 0.5, m_waveTime, exclude);
            if (sx == 0f && sy == 0f)
                return n;
            n = new Vector3(n.X - sx * n.Z, n.Y - sy * n.Z, n.Z);
            n.Normalize();
            return n;
        }

        /// <summary>The region this physics scene belongs to.</summary>
        public UUID RegionID { get { return m_frameWorkScene.RegionInfo.RegionID; } }

        /// <summary>Wave height (m) and style (0..1) now in use; height 0 when the sea is flat.</summary>
        public float WaveHeight { get { return m_waves == null ? 0f : m_waveHeight; } }

        public float WaveStyle { get { return m_waveStyle; } }

        /// <summary>WaveSteepness as set: 0..0.95, or negative for "from the style".</summary>
        public float WaveSteepness { get { return m_waveSteepness; } }

        /// <summary>Number of component waves, 1..5.</summary>
        public int WaveCount { get { return m_waveCount; } }

        // True when steepness and count are the original sea's, which every wave viewer draws
        // from height, style and direction alone; then nothing new is sent to viewers.
        private bool WaveShapeIsDefault
        {
            get { return PhysXWaves.IsAuto(m_waveSteepness) && m_waveCount == PhysXWaves.DefaultCount; }
        }

        private PhysXWaves MakeWaves()
        {
            return new PhysXWaves(m_waveHeight, m_waveStyle, m_waveDirection, m_waveSteepness, m_waveCount);
        }

        /// <summary>True when password is this instance's non-empty [RemoteAdmin] access_password.</summary>
        internal bool WavePasswordMatches(string password)
        {
            return m_wavePassword.Length > 0 && password == m_wavePassword;
        }

        /// <summary>
        /// Change the sea waves while the region runs (physx_set_waves, DreamGrid's Water tab, LSL via
        /// DreamGrid). Height 0..10 m, 0 = flat; style 0 = swell .. 1 = choppy. Live only: a restart
        /// goes back to the ini. Viewers in the region with the wave patch are told at once.
        /// </summary>
        public void SetWaves(float height, float style)
        {
            SetWaves(height, style, m_waveSteepness, m_waveCount);
        }

        /// <summary>
        /// As SetWaves(height, style), also setting the steepness (0 = sine sea .. 0.95 = sharp peaked
        /// crests; negative or NaN = from the style, the original sea; above 0.95 is taken as 0.95)
        /// and the number of component waves (1..5, 4 = the original sea).
        /// </summary>
        public void SetWaves(float height, float style, float steepness, int count)
        {
            height = Math.Clamp(height, 0f, 10f);
            style = Math.Clamp(style, 0f, 1f);
            steepness = PhysXWaves.IsAuto(steepness) ? PhysXWaves.AutoSteepness : Math.Min(steepness, PhysXWaves.MaxSteepness);
            count = Math.Clamp(count, PhysXWaves.MinCount, PhysXWaves.MaxCount);
            PhysXWaves waves = new PhysXWaves(height, style, m_waveDirection, steepness, count);
            m_waveHeight = height;
            m_waveStyle = style;
            m_waveSteepness = steepness;
            m_waveCount = count;
            // One reference swap: the physics step sees the old sea or the new one, never half of each.
            m_waves = waves.Enabled ? waves : null;
            m_log.InfoFormat(System.Globalization.CultureInfo.InvariantCulture,
                "[PHYSX] {0}: waves now {1:F2} m, style {2:F2}, steepness {3:F2}{4}, {5} waves (live)",
                PhysicsSceneName, WaveHeight, m_waveStyle, waves.Steepness, PhysXWaves.IsAuto(steepness) ? " (from style)" : "", count);
            SendWavesToViewers();
        }

        /// <summary>
        /// Tell every viewer in or next to the region the new waves: generic message PhysXWaves with
        /// [height, style, direction] as invariant-culture text; height 0 = flat. When the steepness or
        /// wave count is not the original sea's, [steepness, count] follow (steepness -1 = from style);
        /// for the original sea the message stays three strings, as older wave viewers expect.
        /// Viewers without the wave patch ignore it; arrivals get the same numbers from SimulatorFeatures.
        /// </summary>
        private void SendWavesToViewers()
        {
            List<string> message = new List<string>
            {
                WaveHeight.ToString(System.Globalization.CultureInfo.InvariantCulture),
                m_waveStyle.ToString(System.Globalization.CultureInfo.InvariantCulture),
                m_waveDirection.ToString(System.Globalization.CultureInfo.InvariantCulture)
            };
            if (!WaveShapeIsDefault)
            {
                message.Add(m_waveSteepness.ToString(System.Globalization.CultureInfo.InvariantCulture));
                message.Add(m_waveCount.ToString(System.Globalization.CultureInfo.InvariantCulture));
            }
            try
            {
                // child agents too: a viewer next door draws this region's sea as well
                m_frameWorkScene.ForEachScenePresence(delegate (ScenePresence sp)
                {
                    if (!sp.IsNPC)
                        sp.ControllingClient.SendGenericMessage(WavesGenericMessage, UUID.Zero, message);
                });
            }
            catch (Exception e)
            {
                m_log.WarnFormat("[PHYSX] {0}: could not send the new waves to viewers: {1}", PhysicsSceneName, e.Message);
            }
        }

        /// <summary>
        /// New wake pings since the last call, as PhysXWake message strings, at most
        /// WakePingsPerMessage per list. Empty when nothing is new.
        /// </summary>
        public List<List<string>> TakeWakeMessages()
        {
            List<List<string>> messages = new List<List<string>>();
            PhysXWakeField wake = m_wake;
            if (wake == null)
                return messages;
            while (true)
            {
                List<PhysXWakeField.WakeRecord> pings = new List<PhysXWakeField.WakeRecord>();
                wake.CopySince(ref m_wakeSentCursor, pings, WakePingsPerMessage);
                if (pings.Count == 0)
                    break;
                List<string> message = new List<string>(pings.Count);
                foreach (PhysXWakeField.WakeRecord p in pings)
                {
                    message.Add(FormatWakePing(p, m_regionOriginX, m_regionOriginY, wake.Life));
                    double length = 2.0 * Math.PI / p.K;
                    m_wakeLongest = Math.Max(m_wakeLongest, length);
                    m_wakeShortest = Math.Min(m_wakeShortest, length);
                    m_wakeHighest = Math.Max(m_wakeHighest, p.Amp);
                }
                messages.Add(message);
                if (pings.Count < WakePingsPerMessage)
                    break;
            }
            return messages;
        }

        /// <summary>One PhysXWake string: "x y time k speed width amp life", x and y in region metres.</summary>
        public static string FormatWakePing(PhysXWakeField.WakeRecord p, double originX, double originY, float life)
        {
            return string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F2} {1:F2} {2:F3} {3:G6} {4:G6} {5:G6} {6:G6} {7:G6}",
                p.X - originX, p.Y - originY, p.Time, p.K, p.Speed, p.Width, p.Amp, life);
        }

        /// <summary>Send new wake pings to every viewer in or next to the region; viewers without the patch ignore them.</summary>
        private void SendWakeToViewers()
        {
            List<List<string>> messages = TakeWakeMessages();
            if (messages.Count == 0)
                return;
            try
            {
                int viewers = 0;
                m_frameWorkScene.ForEachScenePresence(delegate (ScenePresence sp)
                {
                    if (sp.IsNPC)
                        return;
                    viewers++;
                    foreach (List<string> message in messages)
                        sp.ControllingClient.SendGenericMessage(WakeGenericMessage, UUID.Zero, message);
                });
                foreach (List<string> message in messages)
                    m_wakePingsSent += message.Count;
                double now = Util.GetTimeStamp();
                if (now >= m_nextWakeLog)
                {
                    m_nextWakeLog = now + 60.0;
                    m_log.InfoFormat(System.Globalization.CultureInfo.InvariantCulture,
                        "[PHYSX] {0}: sent {1} wake pings to {2} viewer(s) (PhysXWake); waves {3:F1}..{4:F1} m long, ping height up to {5:F3} m",
                        PhysicsSceneName, m_wakePingsSent, viewers, m_wakeShortest, m_wakeLongest, m_wakeHighest);
                    m_wakePingsSent = 0;
                    m_wakeLongest = m_wakeHighest = 0;
                    m_wakeShortest = double.MaxValue;
                }
            }
            catch (Exception e)
            {
                m_log.WarnFormat("[PHYSX] {0}: could not send wakes to viewers: {1}", PhysicsSceneName, e.Message);
            }
        }

        /// <summary>llWater's height: the waves the physics uses, when ScriptWaterWaves is on.</summary>
        public override float ScriptWaterHeightAt(float x, float y)
        {
            if (!m_scriptWaterWaves || m_waves == null)
                return float.NaN;
            return WaterHeightAt(x, y);
        }

        internal float Gravity { get { return m_gravity; } }

        internal float FixedStep { get { return m_fixedStep; } }

        /// <summary>Terrain height at a world x,y from the last SetTerrain, or 0 if none.</summary>
        internal float TerrainHeightAt(float x, float y)
        {
            if (m_heightMap == null)
                return 0f;
            int ix = (int)Math.Clamp(x, 0, m_heightMapSizeX - 1);
            int iy = (int)Math.Clamp(y, 0, m_heightMapSizeY - 1);
            return m_heightMap[iy * m_heightMapSizeX + ix];
        }

        public PhysXScene(Scene pscene, IConfigSource psourceconfig, string pname, string pversion)
        {
            EngineType = pname;
            PhysicsSceneName = EngineType + "/" + pscene.RegionInfo.RegionName;
            EngineName = pname + " " + pversion;
            m_config = psourceconfig;
            m_frameWorkScene = pscene;

            Vector3 gravity = new Vector3(0f, 0f, -9.8f);
            uint workerThreads = 0;  // 0 = step on the region's own thread; beat 1 in every benchmark

            IConfig physicsconfig = m_config.Configs["PhysX"];
            if (physicsconfig != null)
            {
                m_fixedStep = physicsconfig.GetFloat("FixedTimeStep", m_fixedStep);
                gravity.Z = physicsconfig.GetFloat("Gravity", gravity.Z);
                // A plain cast turned -1 into 4294967295 threads. 0 is valid: PhysX then runs the step's tasks
                // on the thread that calls simulate.
                int wanted = physicsconfig.GetInt("WorkerThreads", (int)workerThreads);
                int clamped = Math.Clamp(wanted, 0, Environment.ProcessorCount);
                if (clamped != wanted)
                    m_log.WarnFormat("[PHYSX] {0}: WorkerThreads {1} is out of range 0..{2}, using {3}",
                        PhysicsSceneName, wanted, Environment.ProcessorCount, clamped);
                workerThreads = (uint)clamped;

                m_floatByDensity = physicsconfig.GetBoolean("FloatByDensity", m_floatByDensity);
                m_waterDensity = Math.Max(1f, physicsconfig.GetFloat("WaterDensity", m_waterDensity));
                m_scriptWaterWaves = physicsconfig.GetBoolean("ScriptWaterWaves", m_scriptWaterWaves);
                m_wakeScale = Math.Clamp(physicsconfig.GetFloat("WakeScale", m_wakeScale), 0f, 5f);
                m_jointWindScale = Math.Clamp(physicsconfig.GetFloat("JointWindScale", m_jointWindScale), 0f, 100f);
                m_avatarWeight = physicsconfig.GetBoolean("AvatarWeight", m_avatarWeight);
                m_useGpu = physicsconfig.GetBoolean("UseGpu", m_useGpu);
                if (physicsconfig.GetBoolean("Wakes", true) && m_wakeScale > 0f)
                    m_wake = new PhysXWakeField(physicsconfig.GetFloat("WakeLife", 20f));

                // Read even with Waves off: physx_set_waves can turn the sea on later.
                m_waveHeight = physicsconfig.GetFloat("WaveHeight", m_waveHeight);
                m_waveStyle = physicsconfig.GetFloat("WaveStyle", m_waveStyle);
                m_waveDirection = physicsconfig.GetFloat("WaveDirection", m_waveDirection);
                m_waveSteepness = physicsconfig.GetFloat("WaveSteepness", m_waveSteepness);
                m_waveSteepness = PhysXWaves.IsAuto(m_waveSteepness) ? PhysXWaves.AutoSteepness : Math.Min(m_waveSteepness, PhysXWaves.MaxSteepness);
                m_waveCount = Math.Clamp(physicsconfig.GetInt("WaveCount", m_waveCount), PhysXWaves.MinCount, PhysXWaves.MaxCount);
                m_wavesFromEnvironment = physicsconfig.GetBoolean("WavesFromEnvironment", m_wavesFromEnvironment);
                m_viewerWarning = physicsconfig.GetBoolean("WaveViewerWarning", m_viewerWarning);
                m_viewerUrl = physicsconfig.GetString("WaveViewerUrl", m_viewerUrl);
                m_viewerMessage = physicsconfig.GetString("WaveViewerMessage", m_viewerMessage);
                string names = physicsconfig.GetString("WaveViewerNames", string.Join(",", m_viewerNames));
                m_viewerNames = names.Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
                if (physicsconfig.GetBoolean("Waves", false))
                {
                    m_waves = MakeWaves();
                    if (!m_waves.Enabled)
                        m_waves = null;
                }
            }
            IConfig remoteAdmin = m_config.Configs["RemoteAdmin"];
            if (remoteAdmin != null)
                m_wavePassword = remoteAdmin.GetString("access_password", string.Empty) ?? string.Empty;
            m_regionOriginX = pscene.RegionInfo.WorldLocX;
            m_regionOriginY = pscene.RegionInfo.WorldLocY;
            m_waveTime = PhysXWaves.Now();
            m_halfStep = m_fixedStep * 0.5f;
            m_gravity = gravity.Z;

            m_api = new PhysXApi(gravity, workerThreads, m_useGpu);
            if (!m_api.IsValid)
            {
                m_log.ErrorFormat("[PHYSX] {0}: failed to create PxScene; physics disabled", PhysicsSceneName);
                m_api.Dispose();
                m_api = null;
                return;
            }

            if (m_useGpu)
            {
                if (m_api.UsesGpu)
                    m_log.InfoFormat("[PHYSX] {0}: running on the GPU ({1})", PhysicsSceneName, m_api.GpuName);
                else
                    m_log.WarnFormat("[PHYSX] {0}: UseGpu is on but no usable NVIDIA GPU (or no PhysXGpu_64.dll); running on the CPU",
                        PhysicsSceneName);
            }

            m_api.OnContactReport = OnContact;
            m_api.OnTriggerReport = OnTrigger;
            m_joints = new PhysXJointSet(this, m_api);

            m_frameWorkScene.RegisterModuleInterface<PhysicsScene>(this);
            m_lastFrame = Util.GetTimeStamp();
            m_log.InfoFormat("[PHYSX] {0}: scene created, step {1} s, {2} worker thread(s)",
                PhysicsSceneName, m_fixedStep, workerThreads);
            if (m_wake != null)
                m_log.InfoFormat("[PHYSX] {0}: wakes on, scale {1}, rings last {2} s", PhysicsSceneName, m_wakeScale, m_wake.Life);
            if (m_waves != null)
            {
                m_log.InfoFormat(System.Globalization.CultureInfo.InvariantCulture, "[PHYSX] {0}: sea waves on, crests up to {1} m, steepness {2:F2}, {3} waves",
                    PhysicsSceneName, m_waves.MaxHeight, m_waves.Steepness, m_waves.Count);
                if (m_scriptWaterWaves)
                    m_log.InfoFormat("[PHYSX] {0}: ScriptWaterWaves on: llWater returns the wave height (test switch)", PhysicsSceneName);
            }
        }

        public void RegionLoaded()
        {
            if (m_api == null)
                return;

            m_mesher = m_frameWorkScene.RequestModuleInterface<IMesher>();
            if (m_mesher == null)
            {
                m_log.ErrorFormat("[PHYSX] {0}: no mesher, module disabled", PhysicsSceneName);
                return;
            }

            // The terrain module only pushes edits; the engine pulls the initial
            // heightmap and water height itself, as ubOde and BulletSim do.
            RegionInfo info = m_frameWorkScene.RegionInfo;
            float[] heightMap = m_frameWorkScene.Heightmap != null
                ? m_frameWorkScene.Heightmap.GetFloatsSerialised()
                : new float[info.RegionSizeX * info.RegionSizeY];
            Initialise(m_frameWorkScene.PhysicsRequestAsset, heightMap, (float)info.RegionSettings.WaterHeight);
            UpdateWaveDirection();

            m_simFeatures = m_frameWorkScene.RequestModuleInterface<ISimulatorFeaturesModule>();
            if (m_simFeatures != null)
                m_simFeatures.OnSimulatorFeaturesRequest += OnSimulatorFeaturesRequest;

            // Hooked even with a flat sea: physx_set_waves can turn the waves on later.
            if (m_viewerWarning)
            {
                m_frameWorkScene.EventManager.OnMakeRootAgent += OnMakeRootAgent;
                m_frameWorkScene.EventManager.OnRemovePresence += OnRemovePresence;
            }

            IWindModule wind = m_frameWorkScene.RequestModuleInterface<IWindModule>();
            if (wind != null)
            {
                m_joints.WindAt = p => wind.WindSpeed((int)p.X, (int)p.Y, (int)p.Z);
                // GustyWind's gust level (also changed live by osSetWindParam); any other wind = no flutter
                m_joints.GustLevel = () =>
                {
                    try
                    {
                        return wind.WindActiveModelPluginName == "GustyWind" ? wind.WindParamGet("GustyWind", "gust_level") : 0f;
                    }
                    catch (Exception)
                    {
                        return 0f;
                    }
                };
            }

            PhysXWavesRpc.Add(this);
            m_frameWorkScene.PhysicsEnabled = true;
        }

        /// <summary>
        /// With WavesFromEnvironment, turn the waves to travel the way the region
        /// environment's water ripples do in the viewer. Checked at load and then
        /// every 30 s, so an environment change is picked up without a restart.
        /// </summary>
        private void UpdateWaveDirection()
        {
            m_nextWaveDirectionCheck = Util.GetTimeStamp() + 30.0;
            if (m_waves == null || !m_wavesFromEnvironment)
                return;
            IEnvironmentModule environment = m_frameWorkScene.RequestModuleInterface<IEnvironmentModule>();
            ViewerEnvironment viewerEnvironment = environment?.GetRegionEnvironment();
            if (viewerEnvironment == null)
                return;
            // RegionLightShareData's littleWaveDirection holds the viewer's wave1Dir,
            // which drives the big ripples.
            float direction = PhysXWaves.CompassFromViewerWaveDir(viewerEnvironment.ToLightShare().littleWaveDirection);
            if (float.IsNaN(direction))
                return;
            float turn = Math.Abs(direction - m_waveDirection) % 360f;
            if (Math.Min(turn, 360f - turn) < 1f)
                return;
            m_waveDirection = direction;
            m_waves = MakeWaves();
            m_log.InfoFormat("[PHYSX] {0}: waves travel {1:F0} degrees, from the region environment", PhysicsSceneName, m_waveDirection);
        }

        /// <summary>
        /// This region's waves for viewers, so a viewer with the sea-waves patch
        /// draws the same surface the physics uses: { Height, Style, Direction },
        /// the PhysXWaves constructor arguments, plus Steepness and Count when they are not the
        /// original sea's (Steepness -1 = from style). Null when the sea is flat.
        /// </summary>
        public OSDMap WaveFeatures()
        {
            if (m_waves == null)
                return null;
            OSDMap waves = new OSDMap();
            waves["Height"] = OSD.FromReal(m_waveHeight);
            waves["Style"] = OSD.FromReal(m_waveStyle);
            waves["Direction"] = OSD.FromReal(m_waveDirection);
            if (!WaveShapeIsDefault)
            {
                waves["Steepness"] = OSD.FromReal(m_waveSteepness);
                waves["Count"] = OSD.FromInteger(m_waveCount);
            }
            return waves;
        }

        /// <summary>
        /// True when the viewer string (e.g. "Firestorm-DreamStorm 7.2.5.81390") names a viewer that draws the
        /// waves. A blank string is unknown and gets the warning.
        /// </summary>
        public static bool ViewerDrawsWaves(string viewer, string[] names)
        {
            if (string.IsNullOrEmpty(viewer) || names == null)
                return false;
            foreach (string name in names)
            {
                if (viewer.IndexOf(name, StringComparison.OrdinalIgnoreCase) >= 0)
                    return true;
            }
            return false;
        }

        // An avatar arrived (login, teleport or border crossing). Wait for the viewer to settle, then warn once.
        private void OnMakeRootAgent(ScenePresence sp)
        {
            if (m_waves == null || sp == null || sp.IsNPC || sp.IsChildAgent)
                return;
            UUID agentID = sp.UUID;
            lock (m_viewerWarned)
            {
                if (!m_viewerWarned.Add(agentID))
                    return;
            }

            AgentCircuitData circuit = m_frameWorkScene.AuthenticateHandler.GetAgentCircuitData(agentID);
            string viewer = circuit?.Viewer ?? string.Empty;
            if (ViewerDrawsWaves(viewer, m_viewerNames))
                return;

            System.Threading.Tasks.Task.Delay(ViewerWarningDelayMs).ContinueWith(_ =>
            {
                try
                {
                    ScenePresence still = m_frameWorkScene.GetScenePresence(agentID);
                    if (still == null || still.IsChildAgent)
                        return;
                    IDialogModule dialog = m_frameWorkScene.RequestModuleInterface<IDialogModule>();
                    if (dialog == null)
                        return;
                    dialog.SendUrlToUser(agentID, "DreamGrid OceanMotion", UUID.Zero, UUID.Zero, false,
                        m_viewerMessage, m_viewerUrl);
                    m_log.InfoFormat("[PHYSX] {0}: told {1} ({2}) to get the wave viewer",
                        PhysicsSceneName, still.Name, viewer);
                }
                catch (Exception e)
                {
                    m_log.WarnFormat("[PHYSX] {0}: wave viewer warning failed: {1}", PhysicsSceneName, e.Message);
                }
            });
        }

        // Gone from this region: the next visit warns again.
        private void OnRemovePresence(UUID agentID)
        {
            lock (m_viewerWarned)
                m_viewerWarned.Remove(agentID);
        }

        // Sent to each viewer as SimulatorFeatures OpenSimExtras.PhysXWaves.
        private void OnSimulatorFeaturesRequest(UUID agentID, ref OSDMap features)
        {
            OSDMap waves = WaveFeatures();
            if (waves == null)
                return;
            if (!(features.TryGetValue("OpenSimExtras", out OSD extras) && extras is OSDMap))
            {
                extras = new OSDMap();
                features["OpenSimExtras"] = extras;
            }
            ((OSDMap)extras)["PhysXWaves"] = waves;
        }

        #region PhysicsScene

        public override PhysicsActor AddAvatar(string avName, Vector3 position, Vector3 velocity, Vector3 size, bool isFlying)
        {
            if (m_api == null)
                return PhysicsActor.Null;

            PhysXCharacter character;
            lock (m_simLock)
            {
                character = new PhysXCharacter(avName, this, m_api, position, size, isFlying);
                if (!character.IsValid)
                {
                    m_log.ErrorFormat("[PHYSX] {0}: could not create a controller for {1}", PhysicsSceneName, avName);
                    return PhysicsActor.Null;
                }
                m_characters.Add(character);
            }
            character.TargetVelocity = velocity;
            return character;
        }

        public override void RemoveAvatar(PhysicsActor actor)
        {
            if (actor is not PhysXCharacter character)
                return;

            lock (m_simLock)
            {
                m_characters.Remove(character);
                character.Release();
            }
        }

        public override PhysicsActor AddPrimShape(string primName, PrimitiveBaseShape pbs, Vector3 position,
                                                  Vector3 size, Quaternion rotation, bool isPhysical, uint localid)
        {
            return AddPrimShape(primName, pbs, position, size, rotation, isPhysical, false, 0, localid);
        }

        public override PhysicsActor AddPrimShape(string primName, PrimitiveBaseShape pbs, Vector3 position,
                                                  Vector3 size, Quaternion rotation, bool isPhysical, bool isPhantom, byte shapetype, uint localid)
        {
            if (m_api == null)
                return PhysicsActor.Null;

            PhysXPrim prim;
            lock (m_simLock)
            {
                prim = new PhysXPrim(primName, this, m_api, pbs, position, size, rotation, isPhysical, isPhantom, shapetype, localid);
                if (!prim.IsValid)
                {
                    m_log.ErrorFormat("[PHYSX] {0}: could not create an actor for {1}", PhysicsSceneName, primName);
                    prim.Release();
                    return PhysicsActor.Null;
                }
                m_prims.Add(prim);
            }
            return prim;
        }

        public override void RemovePrim(PhysicsActor actor)
        {
            if (actor is not PhysXPrim prim)
                return;

            lock (m_simLock)
            {
                m_prims.Remove(prim);
                m_subscribedPrims.Remove(prim);
                prim.Release();
            }
        }

        public override float Simulate(float reqTimeStep)
        {
            if (m_api == null)
                return 0;

            double now = Util.GetTimeStamp();
            m_stepTime += (float)(now - m_lastFrame);
            m_lastFrame = now;

            if (m_stepTime < m_halfStep)
                return 0;

            if (now > m_nextWaveDirectionCheck)
                UpdateWaveDirection();

            int steps = 0;
            lock (m_simLock)
            {
                // Never let a stall turn into a burst of catch-up steps.
                if (m_stepTime > 5f * m_fixedStep)
                    m_stepTime = 5f * m_fixedStep;

                m_waveTime = PhysXWaves.Now();
                m_wake?.Prune(m_waveTime);
                while (m_stepTime > m_halfStep)
                {
                    for (int i = 0; i < m_characters.Count; i++)
                        m_characters[i].Step(m_fixedStep, m_gravity);
                    foreach (PhysXPrim prim in m_activePrims)
                        prim.PreStep(m_fixedStep, m_gravity);
                    m_joints.ApplyWind(m_jointWindScale, now, m_fixedStep);

                    m_api.Step(m_fixedStep);
                    m_stepTime -= m_fixedStep;
                    steps++;
                }

                if (steps > 0 && m_activePrims.Count > 0)
                {
                    foreach (PhysXPrim prim in m_activePrims)
                        prim.UpdateFromBody(steps * m_fixedStep);
                }

                if (steps > 0)
                {
                    ReportTriggerPairs();
                    if (m_joints.Count > 0)
                        m_joints.CheckBroken();
                }

                if (steps > 0 && m_kinematicPrims.Count > 0)
                {
                    // Copy: an idle prim leaves the set as it turns static.
                    foreach (PhysXPrim prim in new List<PhysXPrim>(m_kinematicPrims))
                        prim.KinematicTick(steps);
                }

                if (steps > 0 && m_subscribedPrims.Count > 0)
                {
                    int elapsedMs = (int)(steps * m_fixedStep * 1000f);
                    // Copy: a script's collision handler may unsubscribe.
                    foreach (PhysXPrim prim in new List<PhysXPrim>(m_subscribedPrims))
                        prim.SendCollisions(elapsedMs);
                }
            }

            m_frameCount += steps;

            if (m_wake != null && now >= m_nextWakeSend)
            {
                m_nextWakeSend = now + WakeSendInterval;
                SendWakeToViewers();
            }

            // Same convention as ubOde: the fraction of the requested time
            // that was actually simulated, 1.0 when keeping up.
            return steps * m_fixedStep / reqTimeStep;
        }

        public override void SetTerrain(float[] heightMap)
        {
            if (m_api == null)
                return;

            int sizeX = (int)m_frameWorkScene.RegionInfo.RegionSizeX;
            int sizeY = (int)m_frameWorkScene.RegionInfo.RegionSizeY;
            if (heightMap == null || heightMap.Length < sizeX * sizeY)
            {
                m_log.ErrorFormat("[PHYSX] {0}: heightmap has {1} samples, region needs {2}x{3}",
                    PhysicsSceneName, heightMap == null ? 0 : heightMap.Length, sizeX, sizeY);
                return;
            }

            float scale;
            lock (m_simLock)
            {
                scale = m_api.SetTerrain(heightMap, sizeX, sizeY);
                m_heightMap = (float[])heightMap.Clone();
                m_heightMapSizeX = sizeX;
                m_heightMapSizeY = sizeY;
            }

            if (scale > 0f)
            {
                float min = float.MaxValue, max = float.MinValue;
                for (int i = 0; i < sizeX * sizeY; i++)
                {
                    if (heightMap[i] < min) min = heightMap[i];
                    if (heightMap[i] > max) max = heightMap[i];
                }
                m_log.DebugFormat("[PHYSX] {0}: terrain {1}x{2} height field built, height scale {3} m, heights {4:F2}..{5:F2}, centre {6:F2}",
                    PhysicsSceneName, sizeX, sizeY, scale, min, max, TerrainHeightAt(sizeX / 2, sizeY / 2));
            }
            else
                m_log.ErrorFormat("[PHYSX] {0}: height field cooking failed", PhysicsSceneName);
        }

        public override void SetWaterLevel(float baseheight)
        {
            m_waterLevel = baseheight;
            m_log.DebugFormat("[PHYSX] {0}: water level {1} m", PhysicsSceneName, m_waterLevel);
        }

        public override void DeleteTerrain()
        {
            if (m_api == null)
                return;

            lock (m_simLock)
            {
                m_api.RemoveTerrain();
            }
        }

        public override void Dispose()
        {
            if (m_frameWorkScene != null)
                PhysXWavesRpc.Remove(this);
            if (m_simFeatures != null)
            {
                m_simFeatures.OnSimulatorFeaturesRequest -= OnSimulatorFeaturesRequest;
                m_simFeatures = null;
            }
            if (m_frameWorkScene != null)
            {
                m_frameWorkScene.EventManager.OnMakeRootAgent -= OnMakeRootAgent;
                m_frameWorkScene.EventManager.OnRemovePresence -= OnRemovePresence;
            }
            lock (m_simLock)
            {
                if (m_api != null)
                {
                    foreach (PhysXCharacter character in m_characters)
                        character.Release();
                    m_characters.Clear();
                    m_joints.Clear();
                    foreach (PhysXPrim prim in m_prims)
                        prim.Release(false);
                    m_prims.Clear();
                    m_subscribedPrims.Clear();

                    m_api.Dispose();
                    m_api = null;
                    m_log.InfoFormat("[PHYSX] {0}: scene released after {1} steps", PhysicsSceneName, m_frameCount);
                }
            }
        }

        /// <summary>
        /// The 25 prims with the most contact reports since the last call,
        /// for the estate Top Colliders list; the counts then start again.
        /// </summary>
        public override Dictionary<uint, float> GetTopColliders()
        {
            Dictionary<uint, float> top = new Dictionary<uint, float>();
            lock (m_simLock)
            {
                List<PhysXPrim> scored = new List<PhysXPrim>();
                foreach (PhysXPrim prim in m_prims)
                {
                    if (prim.CollisionScore > 0f)
                        scored.Add(prim);
                }
                scored.Sort((a, b) => b.CollisionScore.CompareTo(a.CollisionScore));
                for (int i = 0; i < scored.Count && i < 25; i++)
                    top[scored[i].LocalID] = scored[i].CollisionScore;
                foreach (PhysXPrim prim in scored)
                    prim.CollisionScore = 0f;
            }
            return top;
        }

        #endregion

        #region Ray casts

        public override bool SupportsRayCast()
        {
            return true;
        }

        public override bool SupportsRaycastWorldFiltered()
        {
            return true;
        }

        public override void RaycastWorld(Vector3 position, Vector3 direction, float length, RaycastCallback retMethod)
        {
            if (retMethod == null)
                return;
            List<ContactResult> hits = CastRay(null, position, direction, length, 1, RayFilterFlags.AllPrims);
            if (hits.Count > 0)
                retMethod(true, hits[0].Pos, hits[0].ConsumerID, hits[0].Depth, hits[0].Normal);
            else
                retMethod(false, Vector3.Zero, 0, 999999999999f, Vector3.Zero);
        }

        public override void RaycastWorld(Vector3 position, Vector3 direction, float length, int Count, RayCallback retMethod)
        {
            retMethod?.Invoke(CastRay(null, position, direction, length, Count, RayFilterFlags.AllPrims));
        }

        public override List<ContactResult> RaycastWorld(Vector3 position, Vector3 direction, float length, int Count)
        {
            return CastRay(null, position, direction, length, Count, RayFilterFlags.AllPrims);
        }

        public override object RaycastWorld(Vector3 position, Vector3 direction, float length, int Count, RayFilterFlags filter)
        {
            return CastRay(null, position, direction, length, Count, filter);
        }

        public override List<ContactResult> RaycastActor(PhysicsActor actor, Vector3 position, Vector3 direction, float length, int Count, RayFilterFlags flags)
        {
            if (actor == null)
                return new List<ContactResult>();
            return CastRay(actor, position, direction, length, Count, RayFilterFlags.All);
        }

        /// <summary>
        /// Ray cast under the simulation lock, so it never overlaps a step.
        /// Hits are filtered by OpenSim's RayFilterFlags and reported nearest
        /// first with the hit prim's (or linkset root's) or avatar's localID;
        /// the terrain is localID 0. With only, keep hits on that actor.
        /// </summary>
        private List<ContactResult> CastRay(PhysicsActor only, Vector3 position, Vector3 direction, float length, int count, RayFilterFlags filter)
        {
            List<ContactResult> results = new List<ContactResult>();
            if (m_api == null || !position.IsFinite() || !direction.IsFinite())
                return results;

            uint mask = 0;
            if ((filter & (RayFilterFlags.land | RayFilterFlags.nonphysical | RayFilterFlags.physical)) != 0)
                mask |= PhysXApi.QuerySolid;
            if ((filter & RayFilterFlags.phantom) != 0)
                mask |= PhysXApi.QueryPhantom;
            if ((filter & RayFilterFlags.volumedtc) != 0)
                mask |= PhysXApi.QueryVolumeDetect;
            if ((filter & RayFilterFlags.agent) != 0)
                mask |= PhysXApi.QueryAgent;
            if (only != null)
                mask = PhysXApi.QuerySolid | PhysXApi.QueryPhantom | PhysXApi.QueryVolumeDetect | PhysXApi.QueryAgent;
            if (mask == 0)
                return results;

            if (count <= 0 || (filter & RayFilterFlags.ClosestHit) != 0)
                count = 1;

            lock (m_simLock)
            {
                if (m_api == null)
                    return results;
                PhysXApi.RayHit[] hits = new PhysXApi.RayHit[64];
                int n = m_api.Raycast(position, direction, length, mask, hits);
                for (int i = 0; i < n && results.Count < count; i++)
                {
                    uint id;
                    if (!ClassifyHit(hits[i].Actor, filter, only, out id))
                        continue;
                    results.Add(new ContactResult
                    {
                        Pos = hits[i].Position,
                        Normal = hits[i].Normal,
                        Depth = hits[i].Distance,
                        ConsumerID = id
                    });
                }
            }
            return results;
        }

        private bool ClassifyHit(IntPtr actor, RayFilterFlags filter, PhysicsActor only, out uint localID)
        {
            localID = 0;
            if (actor == m_api.TerrainActor)
                return only == null && (filter & RayFilterFlags.land) != 0;

            PhysXPrim prim = FindPrim(actor);
            if (prim != null)
            {
                localID = prim.LocalID;
                if (only != null)
                    return only == prim || only.ParentActor == prim;
                if (prim.IsVolumeDtc)
                    return (filter & RayFilterFlags.volumedtc) != 0;
                if (prim.Phantom)
                    return (filter & RayFilterFlags.phantom) != 0;
                return (filter & (prim.IsPhysical ? RayFilterFlags.physical : RayFilterFlags.nonphysical)) != 0;
            }

            foreach (PhysXCharacter character in m_characters)
            {
                if (character.Actor == actor)
                {
                    localID = character.LocalID;
                    return only != null ? only == character : (filter & RayFilterFlags.agent) != 0;
                }
            }
            return false;
        }

        #endregion
    }
}
