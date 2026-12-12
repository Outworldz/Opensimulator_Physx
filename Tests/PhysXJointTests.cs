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
    }
}
