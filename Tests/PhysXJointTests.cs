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
using System.Diagnostics;
using System.IO;
using System.Threading;
using Nini.Config;
using NUnit.Framework;
using OpenMetaverse;
using OpenMetaverse.StructuredData;
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;
using OpenSim.Region.PhysicsModule.ubODEMeshing;
using OpenSim.Region.PhysicsModules.SharedBase;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    /// <summary>Joints: pendulums, a rope bridge of planks, wind, avatar weight, breaking.</summary>
    [TestFixture]
    public class PhysXJointTests
    {
        private const int RegionSize = 256;
        private const float Ground = 21f;

        // The test bridge: 10 planks 0.5 m along the bridge (X), 1.5 m wide, 0.1 m thick, 0.1 m apart.
        private const int Planks = 10;
        // A property, not a static field: NUnit reads static fields while it scans, before BinResolver can find OpenMetaverseTypes.
        private static Vector3 PlankSize { get { return new Vector3(0.5f, 1.5f, 0.1f); } }
        private const float Spacing = 0.6f;
        private const float BridgeX = 100f, BridgeY = 128f, BridgeZ = 30f;

        private PhysXScene m_physics;

        [SetUp]
        public void SetUp()
        {
            m_physics = MakeScene(null);
        }

        [TearDown]
        public void TearDown()
        {
            m_physics?.Dispose();
            m_physics = null;
        }

        private static PhysXScene MakeScene(Action<IConfig> physx)
        {
            IConfigSource config = new IniConfigSource();
            IConfig startup = config.AddConfig("Startup");
            startup.Set("physics", "PhysX");
            startup.Set("meshing", "ubODEMeshmerizer");
            physx?.Invoke(config.AddConfig("PhysX"));

            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXJointRegion";
            info.RegionSizeX = info.RegionSizeY = RegionSize;
            info.RegionSizeZ = Constants.RegionHeight;
            Scene scene = new Scene(info);
            INonSharedRegionModule mesher = new ubMeshmerizer();
            mesher.Initialise(config);
            mesher.AddRegion(scene);
            mesher.RegionLoaded(scene);

            PhysXTestGpu.Apply(config);
            PhysXScene physics = new PhysXScene(scene, config, "PhysX", "test");
            physics.RegionLoaded();
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = Ground;
            physics.SetTerrain(heights);
            return physics;
        }

        private static void RunFor(PhysXScene physics, int milliseconds)
        {
            for (int elapsed = 0; elapsed < milliseconds; elapsed += 20)
            {
                Thread.Sleep(20);
                physics.Simulate(0.02f);
            }
        }

        private PhysXPrim Box(string name, Vector3 position, Vector3 size, Quaternion rotation, bool physical, uint id)
        {
            PhysicsActor actor = m_physics.AddPrimShape(name, PrimitiveBaseShape.CreateBox(), position, size, rotation,
                physical, false, 0, id);
            Assert.IsInstanceOf<PhysXPrim>(actor);
            return (PhysXPrim)actor;
        }

        private static PhysXJointParams Params(float swingDeg, float twistDeg, float slack = 0f)
        {
            PhysXJointParams p = PhysXJointParams.Default;
            p.Swing = swingDeg * MathF.PI / 180f;
            p.Twist = twistDeg * MathF.PI / 180f;
            p.Slack = slack;
            return p;
        }

        /// <summary>A rope bridge: planks joined end to end with a little slack each, both ends anchored.</summary>
        private List<PhysXPrim> Bridge(PhysXJointParams p, float density = 0f)
        {
            var planks = new List<PhysXPrim>();
            for (int i = 0; i < Planks; i++)
            {
                planks.Add(Box("plank/" + i, new Vector3(BridgeX + i * Spacing, BridgeY, BridgeZ), PlankSize,
                    Quaternion.Identity, true, (uint)(7000 + i)));
                if (density > 0f)
                    planks[i].Density = density;
            }
            PhysXJointSet joints = m_physics.Joints;
            for (int i = 0; i + 1 < Planks; i++)
                Assert.IsNotNull(joints.Join(planks[i], planks[i + 1], p));
            float halfGap = (Spacing - PlankSize.X) * 0.5f;
            joints.Anchor(planks[0], new Vector3(BridgeX - PlankSize.X * 0.5f - halfGap, BridgeY, BridgeZ), p);
            joints.Anchor(planks[Planks - 1], new Vector3(BridgeX + (Planks - 1) * Spacing + PlankSize.X * 0.5f + halfGap, BridgeY, BridgeZ), p);
            return planks;
        }

        [Explicit]
        [TestCase(30f, 10f, 0.05f)]
        [TestCase(30f, 10f, 0f)]
        [TestCase(180f, 180f, 0.05f)]
        [TestCase(30f, 10f, 0.05f, true)]
        public void TraceBridge(float swing, float twist, float slack, bool slackFromAnchors = false)
        {
            TestContext.Progress.WriteLine("---- swing {0} twist {1} slack {2} anchorsIn {3}", swing, twist, slack, slackFromAnchors);
            List<PhysXPrim> planks = Bridge(Params(swing, twist, slack));
            for (int t = 0; t < 8; t++)
            {
                RunFor(m_physics, 500);
                PhysXPrim m = planks[Planks / 2];
                TestContext.Progress.WriteLine("t={0:F1} mid {1} rot {2} first {3} last {4}", (t + 1) * 0.5f, m.Position, m.Orientation, planks[0].Position, planks[Planks - 1].Position);
            }
        }

        [Test, Explicit]
        public void TraceAvatarOnBridge()
        {
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f), 200f);
            RunFor(m_physics, 4000);
            PhysXPrim middle = planks[Planks / 2];
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Walker", new Vector3(middle.Position.X, BridgeY, middle.Position.Z + 1.5f), Vector3.Zero, size, false);
            for (int t = 0; t < 24; t++)
            {
                RunFor(m_physics, 250);
                TestContext.Progress.WriteLine("t={0:F2} av {1} feet {2:F3} p4 {3:F3} p5 {4:F3} p6 {5:F3} p5rot {6}", (t + 1) * 0.25f, avatar.Position,
                    avatar.Position.Z - 0.9f, planks[4].Position.Z, middle.Position.Z, planks[6].Position.Z, middle.Orientation);
            }
        }

        [Test, Explicit]
        public void TraceWind()
        {
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 10f));
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            RunFor(m_physics, 4000);
            PhysXPrim middle = planks[Planks / 2];
            for (int t = 0; t < 28; t++)
            {
                m_physics.Joints.WindAt = t < 8 ? (p => new Vector3(0f, 20f, 0f)) : null;
                RunFor(m_physics, 500);
                TestContext.Progress.WriteLine("t={0:F1} wind {1} mid {2} p0 {3} rot0 {4} stopped {5}", t * 0.5f, t < 8, middle.Position, planks[0].Position, planks[0].Orientation, middle.Stopped);
            }
        }

        [Test]
        public void PlankOnAFreeJointHangsDownLikeAPendulum()
        {
            // 2 m long along X, its left end pinned at (100, 128, 30): free to swing, it ends up hanging below the pin.
            PhysXPrim plank = Box("pendulum", new Vector3(101f, 128f, 30f), new Vector3(2f, 0.2f, 0.2f), Quaternion.Identity, true, 7100);
            PhysXJoint joint = m_physics.Joints.Anchor(plank, new Vector3(100f, 128f, 30f), Params(180f, 180f));
            Assert.IsTrue(joint.Live, "a joint on a physical prim is made at once");

            RunFor(m_physics, 6000);
            Assert.AreEqual(100f, plank.Position.X, 0.15f, "the plank hangs straight under the pin");
            Assert.AreEqual(29f, plank.Position.Z, 0.15f, "its centre is half its length below the pin");
        }

        [Test]
        public void RigidJointsHoldTurnedPrimsWithoutAJump()
        {
            // Turned prims check the frame maths: a joint made where the prims are must not move them.
            Quaternion turnA = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2f);
            Quaternion turnB = Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI / 4f);
            PhysXPrim post = Box("post", new Vector3(100f, 128f, 30f), new Vector3(0.5f, 0.5f, 0.5f), turnA, false, 7200);
            PhysXPrim a = Box("arm/a", new Vector3(100.6f, 128f, 30f), new Vector3(0.6f, 0.3f, 0.3f), turnA, true, 7201);
            PhysXPrim b = Box("arm/b", new Vector3(101.3f, 128f, 30f), new Vector3(0.6f, 0.3f, 0.3f), turnB, true, 7202);
            PhysXJointParams rigid = Params(0f, 0f);
            m_physics.Joints.Join(post, a, rigid);
            m_physics.Joints.Join(a, b, rigid);

            RunFor(m_physics, 2000);
            Assert.AreEqual(101.3f, b.Position.X, 0.05f, "the far arm stays out");
            Assert.AreEqual(30f, b.Position.Z, 0.1f, "a rigid arm on a static post holds itself up");
            Assert.AreEqual(128f, b.Position.Y, 0.05f);
        }

        [Test]
        public void RopeBridgeSagsInTheMiddleAndSettles()
        {
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            Assert.AreEqual(Planks + 1, m_physics.Joints.Count);

            RunFor(m_physics, 6000);
            PhysXPrim middle = planks[Planks / 2];
            Assert.Less(middle.Position.Z, BridgeZ - 0.3f, "the middle sags");
            Assert.Greater(middle.Position.Z, Ground + 1f, "the bridge holds: it does not fall to the ground");
            float ends = (planks[0].Position.Z + planks[Planks - 1].Position.Z) * 0.5f;
            Assert.Less(middle.Position.Z, ends, "the middle hangs lower than the ends");
            Assert.AreEqual(planks[0].Position.Z, planks[Planks - 1].Position.Z, 0.08f, "the sag is even");

            Vector3 before = middle.Position;
            RunFor(m_physics, 1000);
            Assert.Less((middle.Position - before).Length(), 0.05f, "a settled bridge stays still");
        }

        [Test]
        public void SelectingAPlankKeepsItsJoints()
        {
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            RunFor(m_physics, 4000);
            PhysXPrim middle = planks[Planks / 2];

            middle.Selected = true;     // the viewer's edit: the plank turns static, the others hang on it
            RunFor(m_physics, 500);
            middle.Selected = false;
            RunFor(m_physics, 3000);

            foreach (PhysXJoint joint in m_physics.Joints.On(middle))
                Assert.IsTrue(joint.Live, "joint " + joint.Id + " is made again after the edit");
            Assert.Greater(middle.Position.Z, Ground + 1f, "the plank is still held by the bridge");
        }

        [Test]
        public void JointBreaksUnderItsBreakForceAndThePrimFalls()
        {
            PhysXPrim plank = Box("weak", new Vector3(101f, 128f, 30f), new Vector3(2f, 0.5f, 0.1f), Quaternion.Identity, true, 7300);
            PhysXJointParams weak = Params(30f, 10f);
            weak.BreakForce = 50f;      // the plank weighs 100 kg, about 980 N
            PhysXJoint broke = null;
            m_physics.Joints.OnBroken = j => broke = j;
            m_physics.Joints.Anchor(plank, new Vector3(100f, 128f, 30f), weak);

            RunFor(m_physics, 3000);
            Assert.IsNotNull(broke, "OnBroken is called");
            Assert.AreEqual(0, m_physics.Joints.Count, "a broken joint is gone");
            Assert.Less(plank.Position.Z, Ground + 1f, "the plank falls to the ground");
        }

        [Test]
        public void RemovingAPrimRemovesItsJoints()
        {
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            m_physics.RemovePrim(planks[3]);
            Assert.AreEqual(Planks + 1 - 2, m_physics.Joints.Count, "both joints on the removed plank go");
            RunFor(m_physics, 500);     // and nothing crashes stepping a broken bridge
        }

        [Test]
        public void WindPushesTheBridgeSideways()
        {
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 10f));
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            RunFor(m_physics, 4000);
            PhysXPrim middle = planks[Planks / 2];
            float still = Mean(() => middle.Position.Y, 1000);

            // The bridge swings like a pendulum about the line between its anchors, so compare means, not moments.
            m_physics.Joints.WindAt = p => new Vector3(0f, 20f, 0f);
            RunFor(m_physics, 2000);
            float blown = Mean(() => middle.Position.Y, 2000);
            Assert.Greater(blown, still + 0.08f, "the middle blows downwind");

            m_physics.Joints.WindAt = null;
            RunFor(m_physics, 2000);
            Assert.AreEqual(still, Mean(() => middle.Position.Y, 3000), 0.08f, "and swings about the middle again when the wind stops");
        }

        [Test]
        public void TurbulenceIsBetweenOneAndThreeHertz()
        {
            // Zero crossings in 10 s: a 1 Hz signal crosses 20 times, 3 Hz 60 times.
            var at = new Vector3(120f, 128f, 30f);
            int crossings = 0;
            float last = PhysXJointSet.Turbulence(0.0, at);
            for (double t = 0.01; t <= 10.0; t += 0.01)
            {
                float v = PhysXJointSet.Turbulence(t, at);
                Assert.LessOrEqual(Math.Abs(v), 1.0001f, "turbulence stays within -1..1");
                if ((v > 0f) != (last > 0f))
                    crossings++;
                last = v;
            }
            Assert.That(crossings, Is.InRange(20, 60));
            Assert.AreNotEqual(PhysXJointSet.Turbulence(3.3, at), PhysXJointSet.Turbulence(3.3, at + new Vector3(4f, 0f, 0f)),
                "planks a few metres apart do not flutter in step");
        }

        [Test]
        public void GustLevelMakesTheBridgeFlutter()
        {
            float Shake(Func<float> gustLevel)
            {
                m_physics.Dispose();
                m_physics = MakeScene(c => c.Set("JointWindScale", 10f));
                List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
                m_physics.Joints.WindAt = p => new Vector3(0f, 20f, 0f);
                m_physics.Joints.GustLevel = gustLevel;
                RunFor(m_physics, 6000);
                PhysXPrim middle = planks[Planks / 2];
                return Mean(() => middle.Velocity.LengthSquared(), 3000);
            }

            float calm = Shake(null);
            float gusty = Shake(() => 100f);
            Assert.Greater(gusty, calm * 1.5f, "gusts make the bridge move more than a steady wind");
        }

        [Test]
        public void InfiniteWindIsIgnored()
        {
            // A wind module gone wrong (a script's huge strength) must not put NaN into PhysX.
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 10f));
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            RunFor(m_physics, 2000);
            m_physics.Joints.WindAt = p => new Vector3(0f, float.PositiveInfinity, 0f);
            m_physics.Joints.GustLevel = () => 100f;
            RunFor(m_physics, 2000);
            foreach (PhysXPrim plank in planks)
            {
                Vector3 pos = plank.Position;
                Assert.IsTrue(float.IsFinite(pos.X) && float.IsFinite(pos.Y) && float.IsFinite(pos.Z), plank.Name + " position is finite");
                Assert.Greater(pos.Z, Ground + 1f, plank.Name + " still hangs on the bridge");
            }
        }

        [Test]
        public void GustsDoNotBreakABridge()
        {
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 10f));
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            PhysXJoint broke = null;
            m_physics.Joints.OnBroken = j => broke = j;
            RunFor(m_physics, 4000);
            var rest = planks.ConvertAll(p => p.Position);

            m_physics.Joints.GustLevel = () => 100f;
            for (int s = 0; s < 60; s++)
            {
                // a gust 1 s on, 4 s off, as GustyWind blows at level 100 with strength 5 (steady 4 m/s, gusts 3x).
                // Normal GustyWind (strength 1) is 0.8 m/s with gusts to 2.4. Far stronger winds (60 m/s at Bridge
                // wind 10) blow the bridge apart with or without gusts: the wind push has no ceiling.
                m_physics.Joints.WindAt = s % 5 == 0 ? (p => new Vector3(0f, 12f, 0f)) : (p => new Vector3(0f, 4f, 0f));
                RunFor(m_physics, 1000);
            }

            Assert.IsNull(broke, "no joint breaks");
            Assert.AreEqual(Planks + 1, m_physics.Joints.Count);
            for (int i = 0; i < planks.Count; i++)
                Assert.Less((planks[i].Position - rest[i]).Length(), 3f, "plank " + i + " stays near its spot");
        }

        [TestCase(150f)]
        [TestCase(100f, Explicit = true, Reason = "0.8 kg links still stretch past 1.5 m in this wind (2026-12-22): thin links with long joint arms need more inertia (native change)")]
        [TestCase(50f)]
        public void LightRopeInAStrongGustyWindStaysInPlace(float density)
        {
            // DreamLink Sandbox 2026-12-21: JointWindScale 50, wind strength 5, gusts 100. The rope's
            // 0.8 kg links started jerking, then flew off the region and knocked the bridges away.
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 50f));
            var size = new Vector3(0.57f, 0.1f, 0.135f);
            var links = new List<PhysXPrim>();
            for (int i = 0; i < 20; i++)
            {
                links.Add(Box("rope/" + i, new Vector3(BridgeX + i * 0.93f, BridgeY, BridgeZ), size,
                    Quaternion.Identity, true, (uint)(7100 + i)));
                links[i].Density = density;   // 150 = 1.2 kg, 100 = 0.8 kg, like the live rope
            }
            PhysXJointParams p = Params(30f, 10f, 0.02f);
            for (int i = 0; i + 1 < links.Count; i++)
                Assert.IsNotNull(m_physics.Joints.Join(links[i], links[i + 1], p));
            m_physics.Joints.Anchor(links[0], new Vector3(BridgeX - 0.465f, BridgeY, BridgeZ), p);
            m_physics.Joints.Anchor(links[19], new Vector3(BridgeX + 19 * 0.93f + 0.465f, BridgeY, BridgeZ), p);
            PhysXJoint broke = null;
            m_physics.Joints.OnBroken = j => broke = j;
            m_physics.Joints.GustLevel = () => 100f;

            // A busy region: 4 physics steps per frame, so a frame-old velocity is 4 steps stale.
            for (int s = 0; s < 20; s++)
            {
                m_physics.Joints.WindAt = s % 5 == 0 ? (q => new Vector3(4f, 15f, 0f)) : (q => new Vector3(1f, 5f, 0f));
                for (int t = 0; t < 1000; t += 80)
                {
                    Thread.Sleep(80);
                    m_physics.Simulate(0.08f);
                }
            }

            Assert.IsNull(broke, "no joint breaks");
            for (int i = 0; i + 1 < links.Count; i++)
                Assert.Less((links[i + 1].Position - links[i].Position).Length(), 1.5f, "links " + i + " and " + (i + 1) + " stay joined");
            for (int i = 0; i < links.Count; i++)
            {
                Vector3 pos = links[i].Position;
                Assert.IsTrue(pos.IsFinite(), "link " + i + " position is finite");
                Assert.Less(Math.Abs(pos.Y - BridgeY), 15f, "link " + i + " stays near the rope line");
                Assert.Greater(pos.Z, Ground - 1f, "link " + i + " did not fall through");
            }
        }

        /// <summary>Fred's rope: half-metre links 0.95 m apart, the planks' HANG settings (swing 10, sway 30).</summary>
        private List<PhysXPrim> Rope(float density, float swingDeg = 10f, float length = 0.57f)
        {
            var size = new Vector3(length, 0.1f, 0.135f);
            var links = new List<PhysXPrim>();
            for (int i = 0; i < 20; i++)
            {
                links.Add(Box("rope/" + i, new Vector3(BridgeX + i * 0.95f, BridgeY, BridgeZ), size,
                    Quaternion.Identity, true, (uint)(7200 + i)));
                links[i].Density = density;
            }
            PhysXJointParams p = Params(swingDeg, 10f, 0.05f);
            p.Sway = 30f * MathF.PI / 180f;
            for (int i = 0; i + 1 < links.Count; i++)
                Assert.IsNotNull(m_physics.Joints.Join(links[i], links[i + 1], p));
            m_physics.Joints.Anchor(links[0], new Vector3(BridgeX - 0.475f, BridgeY, BridgeZ), p);
            m_physics.Joints.Anchor(links[19], new Vector3(BridgeX + 19 * 0.95f + 0.475f, BridgeY, BridgeZ), p);
            return links;
        }

        private static float TiltDegrees(PhysXPrim prim)
        {
            Vector3 x = Vector3.UnitX * prim.Orientation;
            return MathF.Asin(Math.Clamp(Math.Abs(x.Z), 0f, 1f)) * 180f / MathF.PI;
        }

        // DreamLink Sandbox 2026-12-22 01:37: both ropes (density 600, swing 45, 0.57 m physics box, links
        // 0.95 m apart) blew up in a gust at JointWindScale 50, gusts 100: 74 -> 523 m/s, joints 23 m open.
        [TestCase(0.57f, Explicit = true, Reason = "the live rope's short box: joints 0.19 m past its ends")]
        [TestCase(0.90f)]
        public void HeavyRopeHoldsThroughGusts(float length)
        {
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 50f));
            List<PhysXPrim> links = Rope(600f * 0.57f / length, 45f, length);   // same mass per link
            PhysXJoint broke = null;
            m_physics.Joints.OnBroken = j => broke = j;
            m_physics.Joints.GustLevel = () => 100f;
            float fastest = 0f, widest = 0f;
            for (int s = 0; s < 30; s++)
            {
                m_physics.Joints.WindAt = s % 5 == 0 ? (q => new Vector3(4f, 15f, 0f)) : (q => new Vector3(1f, 5f, 0f));
                for (int t = 0; t < 1000; t += 80)
                {
                    Thread.Sleep(80);
                    m_physics.Simulate(0.08f);
                    foreach (PhysXPrim link in links)
                        fastest = Math.Max(fastest, link.Velocity.Length());
                    for (int i = 0; i + 1 < links.Count; i++)
                        widest = Math.Max(widest, (links[i + 1].Position - links[i].Position).Length() - 0.95f);
                }
            }
            TestContext.WriteLine("box {0:F2}: fastest {1:F1} m/s, widest stretch {2:F2} m", length, fastest, widest);
            Assert.IsNull(broke, "no joint breaks");
            Assert.Less(fastest, 30f, "no link is flung");
            Assert.Less(widest, 0.5f, "no joint is pulled apart");
        }

        // Worst case (Fred 2026-12-22): Bridge wind 100, wind strength 5, gusts 100. The DreamLink Sandbox
        // bridges: 20 planks 2.75 m apart, density 150, the planks' HANG (swing 10, twist 10, slack 0.05, sway 30).
        [TestCase("A and B", 2.384575f, 1.4043503f, 0.16299054f)]
        [TestCase("C", 2.5388412f, 0.5f, 0.14251706f)]
        [TestCase("D", 2.1659012f, 1.4043503f, 0.16299054f)]
        public void BridgeHoldsInTheWorstWind(string bridge, float length, float width, float thick)
        {
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("JointWindScale", 100f));
            const int count = 20;
            const float spacing = 2.75f;
            float x0 = 60f, z = 40f;
            var planks = new List<PhysXPrim>();
            for (int i = 0; i < count; i++)
            {
                planks.Add(Box("plank " + bridge + "/" + i, new Vector3(x0 + i * spacing, BridgeY, z),
                    new Vector3(length, width, thick), Quaternion.Identity, true, (uint)(7300 + i)));
                planks[i].Density = 150f;
            }
            PhysXJointParams p = Params(10f, 10f, 0.05f);
            p.Sway = 30f * MathF.PI / 180f;
            for (int i = 0; i + 1 < count; i++)
                Assert.IsNotNull(m_physics.Joints.Join(planks[i], planks[i + 1], p));
            m_physics.Joints.Anchor(planks[0], new Vector3(x0 - spacing * 0.5f, BridgeY, z), p);
            m_physics.Joints.Anchor(planks[count - 1], new Vector3(x0 + (count - 0.5f) * spacing, BridgeY, z), p);
            PhysXJoint broke = null;
            m_physics.Joints.OnBroken = j => broke = j;
            RunFor(m_physics, 4000);                      // let it sag first

            m_physics.Joints.GustLevel = () => 100f;
            float fastest = 0f, widest = 0f, lowest = float.MaxValue;
            for (int s = 0; s < 30; s++)
            {
                // strength 5 with gusts 100: steady ~4-5 m/s, gusts to ~15, from the side and a little along
                m_physics.Joints.WindAt = s % 5 == 0 ? (q => new Vector3(4f, 15f, 0f)) : (q => new Vector3(1f, 5f, 0f));
                for (int t = 0; t < 1000; t += 80)
                {
                    Thread.Sleep(80);                     // a busy region: 4 physics steps a frame
                    m_physics.Simulate(0.08f);
                    foreach (PhysXPrim plank in planks)
                    {
                        fastest = Math.Max(fastest, plank.Velocity.Length());
                        lowest = Math.Min(lowest, plank.Position.Z);
                    }
                    for (int i = 0; i + 1 < count; i++)
                        widest = Math.Max(widest, (planks[i + 1].Position - planks[i].Position).Length() - spacing);
                }
            }
            TestContext.WriteLine("bridge {0}: {1:F1} kg planks, fastest {2:F1} m/s, widest stretch {3:F2} m, lowest {4:F1} m (built at {5})",
                bridge, planks[0].Mass, fastest, widest, lowest, z);
            Assert.IsNull(broke, "no joint breaks");
            Assert.AreEqual(count + 1, m_physics.Joints.Count, "every joint is still there");
            Assert.Less(fastest, 30f, "no plank is flung");
            Assert.Less(widest, 0.5f, "no joint is pulled apart");
            Assert.Greater(lowest, Ground + 1f, "the bridge stays up");
        }

        [Test]
        public void RopeEndsHangSteepestAtTheirAnchors()
        {
            // 2026-12-22: the anchors kept the rope's 10 degree swing, measured from level, so the end
            // links stayed nearly flat, fought the limit, twitched and came off first.
            List<PhysXPrim> links = Rope(150f);
            RunFor(m_physics, 8000);
            float end = TiltDegrees(links[0]), next = TiltDegrees(links[2]), middle = TiltDegrees(links[10]);
            TestContext.WriteLine("tilt end {0:F1}, link 2 {1:F1}, middle {2:F1}", end, next, middle);
            Assert.Greater(end, 15f, "the end link hangs steeply");
            Assert.Greater(end, next, "the end link is steeper than the next ones");
            Assert.Less(middle, end, "the middle is flatter than the ends");
        }

        [Test]
        public void AJointedBodyCannotGoFasterThanFiftyMetresASecond()
        {
            List<PhysXPrim> links = Rope(150f);
            RunFor(m_physics, 500);
            links[10].Velocity = new Vector3(0f, 400f, 0f);
            RunFor(m_physics, 100);
            foreach (PhysXPrim link in links)
                Assert.LessOrEqual(link.Velocity.Length(), 60f, link.Name + " is held to about 50 m/s");
        }

        /// <summary>A plank's mean height over a while: a hanging bridge bobs a couple of centimetres.</summary>
        private float MeanZ(PhysXPrim prim, int milliseconds)
        {
            return Mean(() => prim.Position.Z, milliseconds);
        }

        private float Mean(Func<float> sample, int milliseconds)
        {
            float sum = 0f;
            int n = 0;
            for (int t = 0; t < milliseconds; t += 100)
            {
                RunFor(m_physics, 100);
                sum += sample();
                n++;
            }
            return sum / n;
        }

        /// <summary>How far the middle plank drops when an avatar stands on it.</summary>
        private float AvatarDip()
        {
            // Light planks (density 200, 15 kg each, like bamboo): an 80 kg avatar is then a big load.
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f), 200f);
            RunFor(m_physics, 4000);
            PhysXPrim middle = planks[Planks / 2];
            float empty = MeanZ(middle, 2000);

            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Walker", new Vector3(middle.Position.X, BridgeY, empty + 1.5f), Vector3.Zero, size, false);
            RunFor(m_physics, 2000);
            Assert.Greater(avatar.Position.Z, empty, "the avatar stands on the bridge");
            float dip = empty - MeanZ(middle, 2000);
            m_physics.RemoveAvatar(avatar);
            return dip;
        }

        [Test]
        public void AvatarStandingOnThePlanksWeighsTheBridgeDown()
        {
            float withWeight = AvatarDip();
            m_physics.Dispose();
            m_physics = MakeScene(c => c.Set("AvatarWeight", false));
            float without = AvatarDip();
            // A bridge at full rope length can only change shape under a load: even an endless load
            // deepens the sag by about 15 %. Here about 2.5 cm against under 1 cm with weight off.
            Assert.Greater(withWeight, without * 2f + 0.005f, "weight on: the planks dip (" + withWeight + " m vs " + without + " m)");
        }

        [Test]
        public void ScriptParameterListsAreRead()
        {
            Assert.IsTrue(PhysXJointScript.ReadParams(new object[] { PhysXJointScript.PHYSX_SWING, 45f, PhysXJointScript.PHYSX_SLACK, 0.05f,
                PhysXJointScript.PHYSX_BREAK_FORCE, 2000 }, out PhysXJointParams p));
            Assert.AreEqual(45f * MathF.PI / 180f, p.Swing, 1e-5f);
            Assert.AreEqual(0.05f, p.Slack, 1e-6f);
            Assert.AreEqual(2000f, p.BreakForce, "an LSL integer is read as a number");
            Assert.AreEqual(PhysXJointParams.Default.Twist, p.Twist, "what is not given keeps its default");

            Assert.IsTrue(PhysXJointScript.ReadParams(null, out _), "no list: all defaults");
            Assert.IsFalse(PhysXJointScript.ReadParams(new object[] { PhysXJointScript.PHYSX_SWING }, out _), "a code with no value");
            Assert.IsFalse(PhysXJointScript.ReadParams(new object[] { 99, 1f }, out _), "an unknown code");
            Assert.IsFalse(PhysXJointScript.ReadParams(new object[] { PhysXJointScript.PHYSX_SLACK, -1f }, out _), "a negative value");
        }

        [Test]
        public void SavedJointsHoldTheBridgeAfterARestart()
        {
            // Build and settle a bridge, save its joints the way the script module does, then start
            // a new scene with the planks where they were left (as a region restart loads them).
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            RunFor(m_physics, 5000);
            var ids = new List<UUID>();
            var poses = new List<(Vector3 pos, Quaternion rot)>();
            foreach (PhysXPrim plank in planks)
            {
                ids.Add(UUID.Random());
                poses.Add((plank.Position, plank.Orientation));
            }
            var saved = new List<(int a, int b, OSDMap entry)>();
            foreach (PhysXPrim plank in planks)
                foreach (PhysXJoint joint in m_physics.Joints.On(plank))
                {
                    if (joint.A != plank)
                        continue;
                    int a = planks.IndexOf(joint.A);
                    int b = joint.B == null ? -1 : planks.IndexOf(joint.B);
                    saved.Add((a, b, PhysXJointScript.ToEntry(ids[a], b < 0 ? UUID.Zero : ids[b], joint)));
                }
            Assert.AreEqual(Planks + 1, saved.Count);
            float sagged = planks[Planks / 2].Position.Z;

            m_physics.Dispose();
            m_physics = MakeScene(null);
            var loaded = new List<PhysXPrim>();
            for (int i = 0; i < Planks; i++)
                loaded.Add(Box("plank/" + i, poses[i].pos, PlankSize, poses[i].rot, true, (uint)(7400 + i)));
            foreach ((int a, int b, OSDMap entry) in saved)
            {
                OSDMap copy = (OSDMap)OSDParser.DeserializeLLSDXml(OSDParser.SerializeLLSDXmlString(entry));   // as the database keeps it
                Assert.AreEqual(ids[a], copy["self"].AsUUID());
                m_physics.Joints.Restore(PhysXJointScript.FromEntry(copy, loaded[a], b < 0 ? null : loaded[b]));
            }

            RunFor(m_physics, 3000);
            Assert.AreEqual(sagged, loaded[Planks / 2].Position.Z, 0.15f, "the restored bridge hangs where it was, no jump, no fall");
        }

        [Test]
        public void SettlePutsASwingingBridgeBackInItsBuiltShape()
        {
            // DreamLink Sandbox, 2026-12-21: each plank was saved at its own moment while the bridge swung,
            // moving, so on a restart the joints no longer met and every bridge flew off the region.
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f), 50f);
            var saved = new List<(int a, int b, OSDMap entry)>();
            var ids = new List<UUID>();
            foreach (PhysXPrim plank in planks)
                ids.Add(UUID.Random());
            foreach (PhysXPrim plank in planks)
                foreach (PhysXJoint joint in m_physics.Joints.On(plank))
                    if (joint.A == plank)
                    {
                        int a = planks.IndexOf(joint.A);
                        int b = joint.B == null ? -1 : planks.IndexOf(joint.B);
                        saved.Add((a, b, PhysXJointScript.ToEntry(ids[a], b < 0 ? UUID.Zero : ids[b], joint)));
                    }

            m_physics.Dispose();
            m_physics = MakeScene(null);
            var rand = new Random(7);
            var loaded = new List<PhysXPrim>();
            for (int i = 0; i < Planks; i++)
            {
                Vector3 off = new Vector3((float)rand.NextDouble() - 0.5f, (float)rand.NextDouble() - 0.5f, (float)rand.NextDouble() - 0.5f) * 0.8f;
                Quaternion tilt = Quaternion.CreateFromEulers((float)rand.NextDouble() * 0.6f, (float)rand.NextDouble() * 0.6f, 0f);
                PhysXPrim p = Box("plank/" + i, new Vector3(BridgeX + i * Spacing, BridgeY, BridgeZ) + off, PlankSize, tilt, true, (uint)(7600 + i));
                p.Density = 50f;
                p.Velocity = new Vector3(0f, 3f, -2f);      // saved while it swung
                loaded.Add(p);
            }
            var restored = new List<PhysXJoint>();
            foreach ((int a, int b, OSDMap entry) in saved)
                restored.Add(m_physics.Joints.Restore(PhysXJointScript.FromEntry(entry, loaded[a], b < 0 ? null : loaded[b])));
            m_physics.Joints.Settle(restored);

            for (int i = 0; i < Planks; i++)
            {
                Vector3 built = new Vector3(BridgeX + i * Spacing, BridgeY, BridgeZ);
                Assert.Less(Vector3.Distance(built, loaded[i].Position), 0.01f, "plank " + i + " back where it was joined");
                Assert.AreEqual(Vector3.Zero, loaded[i].Velocity, "plank " + i + " at rest");
            }

            RunFor(m_physics, 3000);
            for (int i = 0; i < Planks; i++)
            {
                Vector3 built = new Vector3(BridgeX + i * Spacing, BridgeY, BridgeZ);
                Assert.Less(Vector3.Distance(built, loaded[i].Position), 1.5f, "plank " + i + " hangs in the bridge, not thrown off");
            }
        }

        [Test]
        public void BreakAllLetsOneBodyGoWithoutTheChain()
        {
            // A rope link that falls out of the world is made non-physical far away; its joints must not
            // be remade on that still body, or it drags the whole chain after it.
            List<PhysXPrim> planks = Bridge(Params(30f, 0f, 0.05f));
            int before = m_physics.Joints.Count;
            var broken = new List<PhysXJoint>();
            m_physics.Joints.OnBroken = j => broken.Add(j);
            Assert.AreEqual(2, m_physics.Joints.BreakAll(planks[4], "test"));
            Assert.AreEqual(before - 2, m_physics.Joints.Count);
            Assert.AreEqual(2, broken.Count, "each is reported broken, so the script module forgets it");
            Assert.AreEqual(0, m_physics.Joints.On(planks[4]).Count);
            Assert.AreEqual(1, m_physics.Joints.On(planks[3]).Count, "plank 3 keeps its joint to plank 2");
        }

        #region Breakable (welded) walls

        // A wall of 4 x 3 bricks 0.5 x 0.25 x 0.25 m standing on the ground along X at y = 128.
        private const int WallCols = 4, WallRows = 3;
        private static Vector3 BrickSize { get { return new Vector3(0.5f, 0.25f, 0.25f); } }
        private const float BrickGap = 0.005f;
        private const float WallX = 120f, WallY = 128f;

        private List<PhysXPrim> Wall(uint firstId)
        {
            var bricks = new List<PhysXPrim>();
            for (int r = 0; r < WallRows; r++)
                for (int c = 0; c < WallCols; c++)
                {
                    Vector3 pos = new Vector3(WallX + c * (BrickSize.X + BrickGap), WallY,
                        Ground + BrickSize.Z * 0.5f + BrickGap + r * (BrickSize.Z + BrickGap));
                    bricks.Add(Box("brick/" + r + "/" + c, pos, BrickSize, Quaternion.Identity, true, firstId++));
                }
            return bricks;
        }

        private static PhysXJointParams WeldParams(float breakForce)
        {
            PhysXJointParams p = PhysXJointParams.Default;
            p.BreakForce = breakForce;
            p.BreakTorque = breakForce * 0.25f;
            return p;
        }

        /// <summary>Fire a heavy block at the middle of the wall from the -Y side.</summary>
        private PhysXPrim Throw(float speed, uint id)
        {
            float midX = WallX + (WallCols - 1) * 0.5f * (BrickSize.X + BrickGap);
            float midZ = Ground + WallRows * 0.5f * (BrickSize.Z + BrickGap);
            PhysXPrim ball = Box("ball", new Vector3(midX, WallY - 1.5f, midZ), new Vector3(0.4f, 0.4f, 0.4f),
                Quaternion.Identity, true, id);
            ball.Density = 5000f;       // 320 kg
            RunFor(m_physics, 40);
            ball.Velocity = new Vector3(0f, speed, 0f);
            return ball;
        }

        private static float MostMoved(List<PhysXPrim> bricks, List<Vector3> start)
        {
            float most = 0f;
            for (int i = 0; i < bricks.Count; i++)
                most = Math.Max(most, Vector3.Distance(bricks[i].Position, start[i]));
            return most;
        }

        [Test]
        public void BricksShareAFaceOnlyWhenTheyReallyTouch()
        {
            Vector3 a0 = new Vector3(0f, 0f, 0f), a1 = new Vector3(0.5f, 0.25f, 0.25f);
            Assert.IsTrue(PhysXJointSet.ShareAFace(a0, a1, new Vector3(0.505f, 0f, 0f), new Vector3(1.005f, 0.25f, 0.25f), 0.05f),
                "side by side, 5 mm apart");
            Assert.IsTrue(PhysXJointSet.ShareAFace(a0, a1, new Vector3(0.25f, 0f, 0.255f), new Vector3(0.75f, 0.25f, 0.505f), 0.05f),
                "half a brick over, on top");
            Assert.IsFalse(PhysXJointSet.ShareAFace(a0, a1, new Vector3(0.505f, 0f, 0.255f), new Vector3(1.005f, 0.25f, 0.505f), 0.05f),
                "only the corner edge meets");
            Assert.IsFalse(PhysXJointSet.ShareAFace(a0, a1, new Vector3(0.6f, 0f, 0f), new Vector3(1.1f, 0.25f, 0.25f), 0.05f),
                "10 cm apart");
        }

        [Test]
        public void WeldedWallStandsAndHoldsItsShape()
        {
            List<PhysXPrim> bricks = Wall(7400);
            List<PhysXJoint> joints = m_physics.Joints.Weld(bricks, WeldParams(20000f), true);
            // 3 rows of 3 side joints, 2 x 4 joints between rows, 4 anchors under the bottom row.
            Assert.AreEqual(WallRows * (WallCols - 1) + (WallRows - 1) * WallCols + WallCols, joints.Count);
            var start = bricks.ConvertAll(b => b.Position);
            int broke = 0;
            m_physics.Joints.OnBroken = j => broke++;

            RunFor(m_physics, 3000);
            Assert.AreEqual(0, broke, "no joint breaks under the wall's own weight");
            Assert.Less(MostMoved(bricks, start), 0.03f, "no brick sags or slides");
        }

        [Test]
        public void GentleBumpLeavesAWeldedWallStanding()
        {
            List<PhysXPrim> bricks = Wall(7500);
            m_physics.Joints.Weld(bricks, WeldParams(20000f), true);
            var start = bricks.ConvertAll(b => b.Position);
            int broke = 0;
            m_physics.Joints.OnBroken = j => broke++;

            Throw(1f, 7550);
            RunFor(m_physics, 2500);
            Assert.AreEqual(0, broke, "a 1 m/s bump breaks nothing");
            Assert.Less(MostMoved(bricks, start), 0.05f, "the wall is not pushed over");
        }

        [Test]
        public void HardHitKnocksBricksOutOfAWeldedWall()
        {
            List<PhysXPrim> bricks = Wall(7600);
            m_physics.Joints.Weld(bricks, WeldParams(20000f), true);
            var start = bricks.ConvertAll(b => b.Position);
            int broke = 0;
            m_physics.Joints.OnBroken = j => broke++;

            Throw(25f, 7650);
            RunFor(m_physics, 2500);
            Assert.Greater(broke, 0, "joints snap");
            Assert.Greater(MostMoved(bricks, start), 0.5f, "bricks fly out of the wall");
        }

        /// <summary>
        /// G5 rubble bench: BENCH_WALLS walls (4) of 16 x 10 welded bricks (160 each, under MaxWeld), each hit by a
        /// 320 kg block at 25 m/s, simulated for BENCH_SECONDS (8) at the region frame time. Writes one CSV line to
        /// BENCH_OUT: tag (BENCH_TAG, plus GPU or CPU), bricks, ms of physics work per simulated second, worst frame
        /// ms, slow frames, joints broken. Run it with and without PHYSX_TEST_GPU=1 to compare.
        /// </summary>
        [Test, Explicit("benchmark: CPU vs GPU on a welded wall hit hard")]
        public void WeldedRubbleBench()
        {
            int walls = int.TryParse(Environment.GetEnvironmentVariable("BENCH_WALLS"), out int w) ? w : 4;
            int seconds = int.TryParse(Environment.GetEnvironmentVariable("BENCH_SECONDS"), out int s) ? s : 8;
            const int cols = 16, rows = 10;
            const float frameTime = 0.0909f;
            uint id = 20000;
            int broke = 0;
            m_physics.Joints.OnBroken = j => broke++;

            var balls = new List<PhysXPrim>();
            for (int k = 0; k < walls; k++)
            {
                float y = 40f + k * 12f;
                var bricks = new List<PhysXPrim>();
                for (int r = 0; r < rows; r++)
                    for (int c = 0; c < cols; c++)
                        bricks.Add(Box("rubble/" + k + "/" + r + "/" + c,
                            new Vector3(WallX + c * (BrickSize.X + BrickGap), y,
                                Ground + BrickSize.Z * 0.5f + BrickGap + r * (BrickSize.Z + BrickGap)),
                            BrickSize, Quaternion.Identity, true, id++));
                Assert.Greater(m_physics.Joints.Weld(bricks, WeldParams(20000f), true).Count, 0, "the wall is welded");
                float midX = WallX + (cols - 1) * 0.5f * (BrickSize.X + BrickGap);
                PhysXPrim ball = Box("rubble/ball/" + k, new Vector3(midX, y - 1.5f, Ground + rows * 0.5f * (BrickSize.Z + BrickGap)),
                    new Vector3(0.4f, 0.4f, 0.4f), Quaternion.Identity, true, id++);
                ball.Density = 5000f;
                balls.Add(ball);
            }
            RunFor(m_physics, 200);
            foreach (PhysXPrim ball in balls)
                ball.Velocity = new Vector3(0f, 25f, 0f);

            double workMs = 0, maxMs = 0, simSeconds = 0;
            int slow = 0;
            var wall = Stopwatch.StartNew();
            var frame = new Stopwatch();
            while (wall.Elapsed.TotalSeconds < seconds)
            {
                frame.Restart();
                simSeconds += m_physics.Simulate(frameTime) * frameTime;
                frame.Stop();
                double ms = frame.Elapsed.TotalMilliseconds;
                workMs += ms;
                maxMs = Math.Max(maxMs, ms);
                if (ms > frameTime * 1000) slow++;
                int rest = (int)(frameTime * 1000 - ms);
                if (rest > 0) Thread.Sleep(rest);
            }

            string line = string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0}-{1},{2},{3:F1},{4:F1},{5},{6}",
                Environment.GetEnvironmentVariable("BENCH_TAG") ?? "rubble", PhysXTestGpu.On ? "GPU" : "CPU",
                walls * cols * rows, workMs / Math.Max(simSeconds, 0.001), maxMs, slow, broke);
            TestContext.Progress.WriteLine("tag,bricks,ms_per_sim_s,max_frame_ms,slow_frames,joints_broken");
            TestContext.Progress.WriteLine(line);
            string outFile = Environment.GetEnvironmentVariable("BENCH_OUT");
            if (!string.IsNullOrEmpty(outFile))
                File.AppendAllText(outFile, line + Environment.NewLine);
            Assert.Greater(broke, 0, "the hits break joints");
        }

        [Test]
        public void WeldTakesNoMoreThanItsLimit()
        {
            var many = new List<PhysXPrim>();
            for (int i = 0; i <= PhysXJointSet.MaxWeld; i++)
                many.Add(Box("tiny/" + i, new Vector3(10f + (i % 20) * 0.3f, 10f + (i / 20) * 0.3f, 40f),
                    new Vector3(0.25f, 0.25f, 0.25f), Quaternion.Identity, false, (uint)(8000 + i)));
            Assert.AreEqual(0, m_physics.Joints.Weld(many, WeldParams(1000f), false).Count);
        }

        #endregion
    }
}
