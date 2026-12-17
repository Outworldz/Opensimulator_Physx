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
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;
using OpenSim.Region.PhysicsModule.ubODEMeshing;
using BulletMeshmerizer = OpenSim.Region.PhysicsModule.Meshing.Meshmerizer;
using OpenSim.Region.PhysicsModules.SharedBase;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    /// <summary>
    /// Builds a PhysX scene against a bare test Scene, the way the BulletS
    /// tests do, and checks that it creates, steps and takes terrain.
    /// </summary>
    [TestFixture]
    public class PhysXSceneTests
    {
        private const int RegionSize = 256;

        private Scene m_scene;
        private PhysXScene m_physics;

        [SetUp]
        public void SetUp()
        {
            IConfigSource config = new IniConfigSource();
            IConfig startup = config.AddConfig("Startup");
            startup.Set("physics", "PhysX");
            startup.Set("meshing", "ubODEMeshmerizer");

            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXTestRegion";
            info.RegionSizeX = info.RegionSizeY = RegionSize;
            info.RegionSizeZ = Constants.RegionHeight;
            m_scene = new Scene(info);

            INonSharedRegionModule mesher = new ubMeshmerizer();
            mesher.Initialise(config);
            mesher.AddRegion(m_scene);
            mesher.RegionLoaded(m_scene);

            PhysXTestGpu.Apply(config);
            m_physics = new PhysXScene(m_scene, config, "PhysX", "test");
            m_physics.RegionLoaded();
        }

        [TearDown]
        public void TearDown()
        {
            if (m_physics != null)
            {
                m_physics.Dispose();
                m_physics = null;
            }
        }

        [Test]
        public void SceneRegistersAndEnablesPhysics()
        {
            Assert.AreEqual("PhysX", m_physics.EngineType);
            Assert.AreEqual("PhysX/PhysXTestRegion", m_physics.PhysicsSceneName);
            Assert.AreSame(m_physics, m_scene.PhysicsScene);
            Assert.IsTrue(m_scene.PhysicsEnabled, "RegionLoaded should enable physics once the mesher is found");
        }

        [Test]
        public void SimulateTakesFixedSteps()
        {
            // Let real time pass so the fixed-step accumulator has work to do.
            Thread.Sleep(60);
            float simulated = m_physics.Simulate(0.05f);
            Assert.Greater(simulated, 0f, "Simulate should report time simulated after 60 ms of wall time");
        }

        [TestCase(-1)]
        [TestCase(0)]
        [TestCase(int.MaxValue)]
        public void WorkerThreadsOutOfRangeStillBuildsAScene(int workerThreads)
        {
            // -1 used to become 4294967295 threads through a plain uint cast
            IConfigSource config = new IniConfigSource();
            config.AddConfig("Startup").Set("meshing", "ubODEMeshmerizer");
            config.AddConfig("PhysX").Set("WorkerThreads", workerThreads);

            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXThreadsRegion";
            info.RegionSizeX = info.RegionSizeY = RegionSize;
            info.RegionSizeZ = Constants.RegionHeight;
            Scene scene = new Scene(info);
            INonSharedRegionModule mesher = new ubMeshmerizer();
            mesher.Initialise(config);
            mesher.AddRegion(scene);
            mesher.RegionLoaded(scene);

            PhysXTestGpu.Apply(config);
            PhysXScene physics = new PhysXScene(scene, config, "PhysX", "test");
            try
            {
                physics.RegionLoaded();
                Thread.Sleep(60);
                Assert.Greater(physics.Simulate(0.05f), 0f, "the scene must step with WorkerThreads = " + workerThreads);
            }
            finally
            {
                physics.Dispose();
            }
        }

        [Test]
        public void FastFallingBallsDoNotPassThroughTheLand()
        {
            // Without CCD a quarter of 1000 balls dropped from 40 m went through: whether a ball was caught
            // depended on where its last step before the land ended. Different heights cover those cases.
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            var balls = new List<PhysicsActor>();
            for (int i = 0; i < 50; i++)
                balls.Add(m_physics.AddPrimShape("ball/" + i, PrimitiveBaseShape.CreateSphere(),
                    new Vector3(100f + 2f * (i % 10), 100f + 2f * (i / 10), 60f + 0.37f * i),
                    new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, (uint)(3000 + i)));

            RunFor(5000);
            for (int i = 0; i < balls.Count; i++)
                Assert.Greater(balls[i].Position.Z, 20.5f, "ball " + i + " fell through the land");

            foreach (PhysicsActor ball in balls)
                m_physics.RemovePrim(ball);
        }

        [Test]
        public void TerrainBuildsForFlatHeightmap()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;

            Assert.DoesNotThrow(() => m_physics.SetTerrain(heights));
            Assert.DoesNotThrow(() => m_physics.SetTerrain(heights), "rebuilding terrain must release the old one cleanly");
            Assert.DoesNotThrow(() => m_physics.DeleteTerrain());
        }

        [Test]
        public void TerrainRejectsWrongSize()
        {
            // Too small for a 256x256 region: logged and ignored, never thrown.
            Assert.DoesNotThrow(() => m_physics.SetTerrain(new float[16]));
        }

        [Test]
        public void AvatarFallsOntoTerrainAndStands()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Test Avatar", new Vector3(128f, 128f, 25f), Vector3.Zero, size, false);
            Assert.IsInstanceOf<PhysXCharacter>(avatar);

            // About two seconds of wall time; a 4 m drop takes under one.
            for (int i = 0; i < 100; i++)
            {
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
            }

            Assert.IsTrue(avatar.CollidingGround, "avatar should report ground contact");
            Assert.AreEqual(21f + size.Z / 2f, avatar.Position.Z, 0.1f, "capsule centre should rest half its height above the terrain");
            Assert.AreEqual(128f, avatar.Position.X, 0.01f);
            Assert.AreEqual(128f, avatar.Position.Y, 0.01f);

            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void FlyingAvatarHoversThenFallsWhenFlightEnds()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Flyer", new Vector3(128f, 128f, 30f), Vector3.Zero, size, true);

            RunFor(1000);
            Assert.AreEqual(30f, avatar.Position.Z, 0.05f, "a flying avatar with no input must hold its height");
            Assert.IsFalse(avatar.CollidingGround);

            avatar.Flying = false;
            RunFor(2500);
            Assert.IsTrue(avatar.CollidingGround, "after flight ends the avatar must land");
            Assert.AreEqual(21f + size.Z / 2f, avatar.Position.Z, 0.1f);

            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void StandingAvatarJumpsAboutOneMetre()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Jumper", new Vector3(128f, 128f, 22f), Vector3.Zero, size, false);
            RunFor(1000);
            float standingZ = avatar.Position.Z;
            Assert.IsTrue(avatar.CollidingGround);

            avatar.AvatarJump(9.4f);      // the figure ScenePresenceAnimator sends
            float peak = standingZ;
            for (int i = 0; i < 60; i++)
            {
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
                peak = Math.Max(peak, avatar.Position.Z);
            }

            Assert.Greater(peak - standingZ, 0.6f, "jump must leave the ground");
            Assert.Less(peak - standingZ, 1.6f, "jump must stay a hop, not a leap");
            Assert.IsTrue(avatar.CollidingGround, "avatar must be back on the ground");
            Assert.AreEqual(standingZ, avatar.Position.Z, 0.1f);

            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void SubscribedAvatarReportsGroundContactOnLanding()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor avatar = m_physics.AddAvatar("Lander", new Vector3(128f, 128f, 24f), Vector3.Zero, new Vector3(0.45f, 0.6f, 1.8f), false);

            int updates = 0;
            bool sawGround = false;
            bool sawEmptyAfterGround = false;
            avatar.OnCollisionUpdate += e =>
            {
                updates++;
                CollisionEventUpdate update = (CollisionEventUpdate)e;
                if (update.m_objCollisionList.ContainsKey(0))
                    sawGround = true;
                else if (sawGround && update.Count == 0)
                    sawEmptyAfterGround = true;
            };
            avatar.SubscribeEvents(100);
            Assert.IsTrue(avatar.SubscribedEvents());

            RunFor(2000);
            Assert.IsTrue(avatar.CollidingGround);
            Assert.IsTrue(sawGround, "landing must report a collision with localID 0 (ground)");
            Assert.Greater(updates, 2, "updates should keep coming while standing");

            // Lift the avatar off the ground: the next report after the last contact must be empty, then stop.
            avatar.Flying = true;
            avatar.Position = new Vector3(128f, 128f, 40f);
            int updatesBefore = updates;
            RunFor(600);
            Assert.IsTrue(sawEmptyAfterGround, "one empty update must follow the end of contact");
            Assert.LessOrEqual(updates - updatesBefore, 2, "no further updates while nothing is touched");

            avatar.UnSubscribeEvents();
            Assert.IsFalse(avatar.SubscribedEvents());
            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void AvatarStandsOnStaticBoxAndMeshedPrimsBuild()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // A 4x4x2 box resting on the ground: top face at 23 m.
            PrimitiveBaseShape boxShape = PrimitiveBaseShape.CreateBox();
            PhysicsActor box = m_physics.AddPrimShape("box/1", boxShape, new Vector3(128f, 128f, 22f),
                new Vector3(4f, 4f, 2f), Quaternion.Identity, false, false, 0, 1000);
            Assert.IsInstanceOf<PhysXPrim>(box, "a plain box must get a real actor");

            // A hollow cylinder cannot be a native shape: it goes through the mesher.
            PrimitiveBaseShape tube = PrimitiveBaseShape.CreateCylinder();
            tube.ProfileHollow = 20000;
            PhysicsActor meshed = m_physics.AddPrimShape("tube/2", tube, new Vector3(140f, 128f, 22f),
                new Vector3(2f, 2f, 2f), Quaternion.Identity, false, false, 0, 1001);
            Assert.IsInstanceOf<PhysXPrim>(meshed, "a hollow prim must mesh and still get an actor");

            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Stander", new Vector3(128f, 128f, 26f), Vector3.Zero, size, false);
            RunFor(2500);

            Assert.IsTrue(avatar.CollidingGround);
            Assert.AreEqual(23f + size.Z / 2f, avatar.Position.Z, 0.12f, "avatar must stand on top of the box, not the terrain");

            // Move the box away: the avatar should drop to the terrain.
            box.Position = new Vector3(100f, 100f, 22f);
            RunFor(2500);
            Assert.AreEqual(21f + size.Z / 2f, avatar.Position.Z, 0.12f, "after the box moves the avatar lands on terrain");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(box);
            m_physics.RemovePrim(meshed);
        }

        [Test]
        public void PhysicalBoxFallsRestsAndFreezesWhenSelected()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor box = m_physics.AddPrimShape("drop/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 30f),
                new Vector3(1f, 1f, 1f), Quaternion.Identity, true, false, 0, 2000);
            Assert.IsInstanceOf<PhysXPrim>(box);

            int updates = 0;
            float lowestVelocity = 0f;
            box.OnRequestTerseUpdate += () => { updates++; lowestVelocity = Math.Min(lowestVelocity, box.Velocity.Z); };

            RunFor(600);
            Assert.Greater(updates, 3, "a falling body must report movement");
            Assert.Less(lowestVelocity, -2f, "velocity must be reported while falling");
            Assert.Less(box.Position.Z, 30f);

            RunFor(3000);
            Assert.AreEqual(21.5f, box.Position.Z, 0.08f, "a 1 m physical box must rest on the terrain");
            Assert.IsTrue(box.Stopped, "a resting body is Stopped");
            Assert.AreEqual(Vector3.Zero, box.Velocity);

            // Select it (the viewer's edit): it becomes static and can be placed in the air without falling.
            box.Selected = true;
            box.Position = new Vector3(128f, 128f, 40f);
            RunFor(600);
            Assert.AreEqual(40f, box.Position.Z, 0.01f, "a selected physical prim does not fall");

            // Deselect: it falls again.
            box.Selected = false;
            RunFor(3000);
            Assert.AreEqual(21.5f, box.Position.Z, 0.08f, "after deselect the prim falls back to the ground");

            m_physics.RemovePrim(box);
        }

        [Test]
        public void AvatarPassesThroughPhantomAndVolumeDetectButNotSolid()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            Vector3 boxSize = new Vector3(4f, 4f, 2f);

            // Phantom box (isPhantom at creation): the avatar falls through to the terrain.
            PhysicsActor phantom = m_physics.AddPrimShape("phantom/1", PrimitiveBaseShape.CreateBox(), new Vector3(100f, 128f, 22f),
                boxSize, Quaternion.Identity, false, true, 0, 3000);
            PhysicsActor a1 = m_physics.AddAvatar("A1", new Vector3(100f, 128f, 26f), Vector3.Zero, size, false);

            // Volume-detect box (set after creation, as the scene does).
            PhysicsActor vd = m_physics.AddPrimShape("vd/2", PrimitiveBaseShape.CreateBox(), new Vector3(150f, 128f, 22f),
                boxSize, Quaternion.Identity, false, false, 0, 3001);
            vd.SetVolumeDetect(1);
            PhysicsActor a2 = m_physics.AddAvatar("A2", new Vector3(150f, 128f, 26f), Vector3.Zero, size, false);

            // Solid control.
            PhysicsActor solid = m_physics.AddPrimShape("solid/3", PrimitiveBaseShape.CreateBox(), new Vector3(200f, 128f, 22f),
                boxSize, Quaternion.Identity, false, false, 0, 3002);
            PhysicsActor a3 = m_physics.AddAvatar("A3", new Vector3(200f, 128f, 26f), Vector3.Zero, size, false);

            RunFor(2500);
            Assert.AreEqual(21f + size.Z / 2f, a1.Position.Z, 0.12f, "phantom must not hold an avatar up");
            Assert.AreEqual(21f + size.Z / 2f, a2.Position.Z, 0.12f, "volume detect must not hold an avatar up");
            Assert.AreEqual(23f + size.Z / 2f, a3.Position.Z, 0.12f, "solid box must hold the avatar up");

            // Turning phantom off makes it solid again (the avatar is now inside it; just check no crash and it rebuilds).
            phantom.Phantom = false;
            RunFor(200);

            foreach (PhysicsActor a in new[] { a1, a2, a3 })
                m_physics.RemoveAvatar(a);
            foreach (PhysicsActor p in new[] { phantom, vd, solid })
                m_physics.RemovePrim(p);
        }

        [Test]
        public void AvatarAndPrimReportContactsBothWays()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);

            // Avatar 77 stands on box 4000.
            PhysicsActor box = m_physics.AddPrimShape("floor/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 22f),
                new Vector3(4f, 4f, 2f), Quaternion.Identity, false, false, 0, 4000);
            PhysicsActor avatar = m_physics.AddAvatar(77, "Toucher", new Vector3(128f, 128f, 25f), size, false);

            // Volume detect 4001 the avatar will stand inside, elsewhere.
            PhysicsActor vd = m_physics.AddPrimShape("vd/2", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 60f, 22f),
                new Vector3(4f, 4f, 4f), Quaternion.Identity, false, false, 0, 4001);
            vd.SetVolumeDetect(1);

            bool avatarSawBox = false, avatarSawGround = false, avatarSawVd = false, boxSawAvatar = false, vdSawAvatar = false;
            avatar.OnCollisionUpdate += e =>
            {
                CollisionEventUpdate u = (CollisionEventUpdate)e;
                avatarSawBox |= u.m_objCollisionList.ContainsKey(4000);
                avatarSawGround |= u.m_objCollisionList.ContainsKey(0);
                avatarSawVd |= u.m_objCollisionList.ContainsKey(4001);
            };
            box.OnCollisionUpdate += e => boxSawAvatar |= ((CollisionEventUpdate)e).m_objCollisionList.ContainsKey(77);
            vd.OnCollisionUpdate += e => vdSawAvatar |= ((CollisionEventUpdate)e).m_objCollisionList.ContainsKey(77);
            avatar.SubscribeEvents(50);
            box.SubscribeEvents(50);
            vd.SubscribeEvents(50);

            RunFor(2500);
            Assert.AreEqual(23f + size.Z / 2f, avatar.Position.Z, 0.12f);
            Assert.IsTrue(avatar.CollidingObj, "standing on a prim sets CollidingObj");
            Assert.IsTrue(avatarSawBox, "avatar must report the box it stands on");
            Assert.IsFalse(avatarSawGround, "standing on a prim is not a ground contact");
            Assert.IsTrue(boxSawAvatar, "box must report the avatar standing on it");

            // Move into the volume detect.
            avatar.Position = new Vector3(60f, 60f, 22f);
            RunFor(1500);
            Assert.IsTrue(vdSawAvatar, "volume detect must report an avatar inside it");
            Assert.IsFalse(avatarSawVd, "an avatar is never told about a volume detect");
            Assert.IsFalse(avatar.CollidingObj, "a volume detect is not an object contact");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(box);
            m_physics.RemovePrim(vd);
        }

        [Test]
        public void FallingPrimsReportGroundEachOtherAndVolumeDetect()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // Box 5000 falls onto the terrain; box 5001 falls onto box 5000.
            PhysicsActor lower = m_physics.AddPrimShape("lower/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 24f),
                new Vector3(1f, 1f, 1f), Quaternion.Identity, true, false, 0, 5000);
            PhysicsActor upper = m_physics.AddPrimShape("upper/2", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 27f),
                new Vector3(1f, 1f, 1f), Quaternion.Identity, true, false, 0, 5001);
            // Box 5002 falls through volume detect 5003.
            PhysicsActor vd = m_physics.AddPrimShape("vd/3", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 60f, 22f),
                new Vector3(3f, 3f, 2f), Quaternion.Identity, false, false, 0, 5003);
            vd.SetVolumeDetect(1);
            PhysicsActor faller = m_physics.AddPrimShape("faller/4", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 60f, 30f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, 5002);

            bool lowerSawGround = false, lowerSawUpper = false, upperSawLower = false, vdSawFaller = false;
            lower.OnCollisionUpdate += e =>
            {
                var l = ((CollisionEventUpdate)e).m_objCollisionList;
                lowerSawGround |= l.ContainsKey(0);
                lowerSawUpper |= l.ContainsKey(5001);
            };
            upper.OnCollisionUpdate += e => upperSawLower |= ((CollisionEventUpdate)e).m_objCollisionList.ContainsKey(5000);
            vd.OnCollisionUpdate += e => vdSawFaller |= ((CollisionEventUpdate)e).m_objCollisionList.ContainsKey(5002);
            lower.SubscribeEvents(50);
            upper.SubscribeEvents(50);
            vd.SubscribeEvents(50);

            RunFor(4000);
            Assert.IsTrue(lowerSawGround, "a prim landing on terrain reports localID 0");
            Assert.IsTrue(lowerSawUpper, "the lower box reports the box that landed on it");
            Assert.IsTrue(upperSawLower, "the upper box reports the box it landed on");
            Assert.IsTrue(vdSawFaller, "a volume detect reports a physical prim passing through");
            Assert.Less(faller.Position.Z, 21.5f, "the faller passes through the volume detect to the ground");

            Dictionary<uint, float> top = m_physics.GetTopColliders();
            Assert.IsTrue(top.ContainsKey(5000) && top[5000] > 0f, "the lower box, touching ground and box, is a top collider");
            Assert.IsTrue(top.ContainsKey(5001), "the upper box is a top collider");
            Assert.AreEqual(0, m_physics.GetTopColliders().Count, "scores restart after each report (no steps ran since)");

            foreach (PhysicsActor p in new[] { lower, upper, vd, faller })
                m_physics.RemovePrim(p);
        }

        [Test]
        public void PhysicalLinksetFallsAsOneBodyAndDelinkSplitsIt()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // A dumbbell: root and child 1 m cubes 3 m apart, linked by a long thin bar, all physical.
            PhysicsActor root = m_physics.AddPrimShape("root/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 30f),
                new Vector3(0.4f, 0.4f, 0.4f), Quaternion.Identity, true, false, 0, 6000);
            PhysicsActor bar = m_physics.AddPrimShape("bar/2", PrimitiveBaseShape.CreateBox(), new Vector3(129.5f, 128f, 30f),
                new Vector3(2f, 0.2f, 0.2f), Quaternion.Identity, true, false, 0, 6001);
            PhysicsActor end = m_physics.AddPrimShape("end/3", PrimitiveBaseShape.CreateBox(), new Vector3(131f, 128f, 30f),
                new Vector3(1f, 1f, 1f), Quaternion.Identity, true, false, 0, 6002);
            bar.link(root);
            end.link(root);
            Assert.AreSame(root, bar.ParentActor);
            Assert.AreSame(root, end.ParentActor);

            int rootUpdates = 0, childUpdates = 0;
            root.OnRequestTerseUpdate += () => rootUpdates++;
            end.OnRequestTerseUpdate += () => childUpdates++;

            RunFor(4000);
            Assert.Greater(rootUpdates, 3, "the root reports the linkset's motion");
            Assert.AreEqual(0, childUpdates, "children never report on their own");
            Assert.AreEqual(21.5f, root.Position.Z, 0.1f, "the root cube rests on the ground");
            Assert.AreEqual(21.5f, end.Position.Z, 0.1f, "the far cube rests on the ground too: the bar cannot sag");
            Assert.AreEqual(3f, Vector3.Distance(root.Position, end.Position), 0.05f, "the linkset keeps its shape");

            // Unlink the far cube and drop it clear: it falls alone, and the rest,
            // no longer held up at the far end, tips onto the ground as one body.
            // (Dropping it back in place made the result depend on timing.)
            end.delink();
            Assert.AreSame(end, end.ParentActor);
            end.Position = new Vector3(131f, 135f, 26f);
            RunFor(3000);
            Assert.AreEqual(21.5f, end.Position.Z, 0.1f, "the delinked cube falls on its own");
            Assert.AreEqual(135f, end.Position.Y, 0.1f, "and lands where it was dropped");
            Assert.Less(root.Position.Z, 21.5f, "the remaining linkset tips onto the ground");
            Assert.Greater(root.Position.Z, 21.1f, "without sinking into it");
            Assert.AreEqual(1.5f, Vector3.Distance(root.Position, bar.Position), 0.05f, "the bar stays attached to the root");

            foreach (PhysicsActor p in new[] { bar, end, root })
                m_physics.RemovePrim(p);
        }

        [Test]
        public void BuoyancyGravityModifierForceAndAxisLocks()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 one = new Vector3(1f, 1f, 1f);

            PhysicsActor floater = m_physics.AddPrimShape("floater/1", PrimitiveBaseShape.CreateBox(), new Vector3(100f, 128f, 40f),
                one, Quaternion.Identity, true, false, 0, 7000);
            floater.Buoyancy = 1f;
            PhysicsActor weightless = m_physics.AddPrimShape("weightless/2", PrimitiveBaseShape.CreateBox(), new Vector3(110f, 128f, 40f),
                one, Quaternion.Identity, true, false, 0, 7001);
            weightless.GravModifier = 0f;
            PhysicsActor pushed = m_physics.AddPrimShape("pushed/3", PrimitiveBaseShape.CreateBox(), new Vector3(120f, 128f, 40f),
                one, Quaternion.Identity, true, false, 0, 7002);
            pushed.Buoyancy = 1f;
            pushed.Force = new Vector3(0f, 0f, pushed.Mass * 2f);      // 2 m/s^2 upward
            PhysicsActor locked = m_physics.AddPrimShape("locked/4", PrimitiveBaseShape.CreateBox(), new Vector3(130f, 128f, 40f),
                one, Quaternion.Identity, true, false, 0, 7003);
            locked.Buoyancy = 1f;
            locked.LockAngularMotion(0x02 | 0x04);                    // X and Y locked, Z free
            locked.RotationalVelocity = new Vector3(4f, 4f, 2f);

            RunFor(1500);
            Assert.AreEqual(40f, floater.Position.Z, 0.05f, "buoyancy 1 floats");
            Assert.AreEqual(40f, weightless.Position.Z, 0.05f, "gravity modifier 0 floats");
            Assert.Greater(pushed.Position.Z, 41f, "a constant upward force lifts a weightless body");
            Quaternion q = locked.Orientation;
            Assert.Less(Math.Abs(q.X) + Math.Abs(q.Y), 0.02f, "rotation about locked X and Y stays at zero");
            Assert.Greater(Math.Abs(q.Z), 0.1f, "rotation about free Z happens");

            foreach (PhysicsActor p in new[] { floater, weightless, pushed, locked })
                m_physics.RemovePrim(p);
        }

        [Test]
        public void RubberBouncesHigherThanStone()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor rubber = m_physics.AddPrimShape("rubber/1", PrimitiveBaseShape.CreateSphere(), new Vector3(100f, 100f, 26f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, 7100);
            rubber.SetMaterial(6);      // Rubber
            PhysicsActor stone = m_physics.AddPrimShape("stone/2", PrimitiveBaseShape.CreateSphere(), new Vector3(110f, 100f, 26f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, 7101);
            stone.SetMaterial(0);       // Stone

            float rubberPeak = 0f, stonePeak = 0f;
            bool rubberHit = false, stoneHit = false;
            for (int i = 0; i < 150; i++)
            {
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
                if (rubber.Position.Z < 21.4f) rubberHit = true;
                else if (rubberHit) rubberPeak = Math.Max(rubberPeak, rubber.Position.Z);
                if (stone.Position.Z < 21.4f) stoneHit = true;
                else if (stoneHit) stonePeak = Math.Max(stonePeak, stone.Position.Z);
            }
            Assert.IsTrue(rubberHit && stoneHit, "both spheres reach the ground");
            Assert.Greater(rubberPeak, stonePeak + 0.2f, "rubber bounces clearly higher than stone");

            m_physics.RemovePrim(rubber);
            m_physics.RemovePrim(stone);
        }

        [Test]
        public void MoveToTargetAndHoverHoldTheirTargets()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 one = new Vector3(1f, 1f, 1f);

            PhysicsActor mover = m_physics.AddPrimShape("mover/1", PrimitiveBaseShape.CreateBox(), new Vector3(100f, 100f, 30f),
                one, Quaternion.Identity, true, false, 0, 8000);
            Vector3 target = new Vector3(104f, 102f, 34f);
            mover.PIDTarget = target;
            mover.PIDTau = 0.4f;
            mover.PIDActive = true;

            PhysicsActor hover = m_physics.AddPrimShape("hover/2", PrimitiveBaseShape.CreateBox(), new Vector3(140f, 100f, 30f),
                one, Quaternion.Identity, true, false, 0, 8001);
            hover.PIDHoverHeight = 3f;
            hover.PIDHoverType = PIDHoverType.Ground;
            hover.PIDHoverTau = 0.4f;
            hover.PIDHoverActive = true;

            RunFor(4000);
            Assert.Less(Vector3.Distance(mover.Position, target), 0.05f, "llMoveToTarget reaches and holds the target against gravity");
            Assert.AreEqual(24f, hover.Position.Z, 0.05f, "llSetHoverHeight holds 3 m above the 21 m ground");
            Assert.AreEqual(140f, hover.Position.X, 0.05f, "hover does not drift sideways");

            // Release the controller: the body falls.
            mover.PIDActive = false;
            RunFor(3000);
            Assert.AreEqual(21.5f, mover.Position.Z, 0.1f, "once released the body falls to the ground");

            m_physics.RemovePrim(mover);
            m_physics.RemovePrim(hover);
        }

        [Test]
        public void CarVehicleDrivesForwardAndStaysUpright()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor car = m_physics.AddPrimShape("car/1", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 128f, 21.6f),
                new Vector3(3f, 1.5f, 1f), Quaternion.Identity, true, false, 0, 9000);
            RunFor(1000);                               // settle on the ground
            Vector3 start = car.Position;

            car.VehicleType = (int)Vehicle.TYPE_CAR;
            Assert.AreEqual((int)Vehicle.TYPE_CAR, car.VehicleType);

            // A script drives by refreshing the motor; do it every half second as a car script would.
            float maxTilt = 0f;
            for (int i = 0; i < 8; i++)
            {
                car.VehicleVectorParam((int)Vehicle.LINEAR_MOTOR_DIRECTION, new Vector3(10f, 0f, 0f));
                for (int j = 0; j < 25; j++)
                {
                    Thread.Sleep(20);
                    m_physics.Simulate(0.02f);
                    Quaternion q = car.Orientation;
                    maxTilt = Math.Max(maxTilt, Math.Abs(q.X) + Math.Abs(q.Y));
                }
            }

            Vector3 end = car.Position;
            Assert.Greater(end.X - start.X, 8f, "the linear motor drives the car forward along its own X axis");
            Assert.Less(Math.Abs(end.Y - start.Y), 1.5f, "the car does not slide sideways");
            Assert.AreEqual(start.Z, end.Z, 0.3f, "the car stays on the ground");
            Assert.Less(maxTilt, 0.15f, "vertical attraction keeps the car upright");

            // Back to an ordinary physical prim: the motor stops, the body coasts to rest.
            car.VehicleType = (int)Vehicle.TYPE_NONE;
            Assert.AreEqual(0, car.VehicleType);
            m_physics.RemovePrim(car);
        }

        [Test]
        public void CarVehicleTurnsWithItsAngularMotor()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor car = m_physics.AddPrimShape("car/2", PrimitiveBaseShape.CreateBox(), new Vector3(100f, 100f, 21.6f),
                new Vector3(3f, 1.5f, 1f), Quaternion.Identity, true, false, 0, 9100);
            RunFor(1000);
            car.VehicleType = (int)Vehicle.TYPE_CAR;

            // Drive and steer left, refreshing both motors as a car script does.
            for (int i = 0; i < 2; i++)
            {
                car.VehicleVectorParam((int)Vehicle.LINEAR_MOTOR_DIRECTION, new Vector3(8f, 0f, 0f));
                car.VehicleVectorParam((int)Vehicle.ANGULAR_MOTOR_DIRECTION, new Vector3(0f, 0f, 1.5f));
                RunFor(500);
            }

            Vector3 forward = Vector3.UnitX * car.Orientation;
            float yaw = (float)Math.Atan2(forward.Y, forward.X);
            Assert.Greater(yaw, 0.3f, "the angular motor turns the car left while it drives");
            Assert.Less(yaw, 3f, "a second of steering is well under half a turn");

            car.VehicleType = (int)Vehicle.TYPE_NONE;
            m_physics.RemovePrim(car);
        }

        [Test]
        public void CarVehicleBacksUp()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor car = m_physics.AddPrimShape("car/3", PrimitiveBaseShape.CreateBox(), new Vector3(150f, 60f, 21.6f),
                new Vector3(3f, 1.5f, 1f), Quaternion.Identity, true, false, 0, 9200);
            RunFor(1000);
            Vector3 start = car.Position;
            car.VehicleType = (int)Vehicle.TYPE_CAR;

            for (int i = 0; i < 4; i++)
            {
                car.VehicleVectorParam((int)Vehicle.LINEAR_MOTOR_DIRECTION, new Vector3(-5f, 0f, 0f));
                RunFor(500);
            }

            Assert.Less(car.Position.X - start.X, -3f, "a negative linear motor drives the car backwards");

            car.VehicleType = (int)Vehicle.TYPE_NONE;
            m_physics.RemovePrim(car);
        }

        [Test]
        public void SmallBirdFollowsMoveToTarget()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // A bird script: a tiny root prim made physical, then llMoveToTarget
            // to a new point every three seconds with tau = distance / speed.
            PhysicsActor bird = m_physics.AddPrimShape("bird/1", PrimitiveBaseShape.CreateBox(), new Vector3(80f, 80f, 23f),
                new Vector3(0.0636f, 0.2078f, 0.2078f), Quaternion.Identity, false, false, 0, 9300);
            bird.IsPhysical = true;
            int updates = 0;
            bird.OnRequestTerseUpdate += () => updates++;

            Vector3 target = new Vector3(84f, 82f, 24f);
            bird.PIDTarget = target;
            bird.PIDTau = 2f;
            bird.PIDActive = true;
            RunFor(3000);

            Assert.Less(Vector3.Distance(bird.Position, target), 1f, "the bird reaches its target");
            Assert.Greater(updates, 3, "and the viewer is told it moved");

            m_physics.RemovePrim(bird);
        }

        [Test]
        public void PhysicalPhantomMovesAndTouchesOnlyTheLand()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // A solid slab in the air: a physical phantom falls through it and lands on the terrain.
            PhysicsActor slab = m_physics.AddPrimShape("slab/1", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 60f, 24f),
                new Vector3(4f, 4f, 0.5f), Quaternion.Identity, false, false, 0, 9400);
            PhysicsActor ghost = m_physics.AddPrimShape("ghost/2", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 60f, 28f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, true, 0, 9401);
            RunFor(2500);
            Assert.AreEqual(21.25f, ghost.Position.Z, 0.1f, "a physical phantom passes through prims but rests on the land");

            // The bird case: a physical phantom follows llMoveToTarget.
            Vector3 target = new Vector3(63f, 62f, 25f);
            ghost.PIDTarget = target;
            ghost.PIDTau = 1f;
            ghost.PIDActive = true;
            RunFor(3000);
            Assert.Less(Vector3.Distance(ghost.Position, target), 0.5f, "a physical phantom moves to its target");

            m_physics.RemovePrim(ghost);
            m_physics.RemovePrim(slab);
        }

        [Test]
        public void BulletMeshmerizerMeshesAHollowTube()
        {
            // Rebuild the scene on the Meshmerizer (the mesher Bullet uses).
            m_physics.Dispose();
            IConfigSource config = new IniConfigSource();
            IConfig startup = config.AddConfig("Startup");
            startup.Set("physics", "PhysX");
            startup.Set("meshing", "Meshmerizer");
            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXMeshmerizerRegion";
            info.RegionSizeX = info.RegionSizeY = RegionSize;
            info.RegionSizeZ = Constants.RegionHeight;
            Scene scene = new Scene(info);
            INonSharedRegionModule mesher = new BulletMeshmerizer();
            mesher.Initialise(config);
            mesher.AddRegion(scene);
            mesher.RegionLoaded(scene);
            PhysXTestGpu.Apply(config);
            m_physics = new PhysXScene(scene, config, "PhysX", "test");
            m_physics.RegionLoaded();

            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            // A wide, 90% hollow tube: an avatar dropped into the middle falls
            // through the hole to the ground, so the hole is really there.
            // (PrimitiveBaseShape.CreateCylinder is a square swept round a circle,
            // so build the viewer's upright cylinder by hand.)
            PrimitiveBaseShape tube = PrimitiveBaseShape.CreateBox();
            tube.ProfileShape = ProfileShape.Circle;
            tube.ProfileHollow = 45000;
            IMesh probe = ((IMesher)mesher).CreateMesh("probe", tube, new Vector3(6f, 6f, 2f), (float)LevelOfDetail.High, true, false, true);
            Assert.IsNotNull(probe, "the Meshmerizer meshes a hollow tube");
            probe.getIndexListAsPtrToIntArray(out IntPtr _, out int _, out int probeIndices);
            Assert.Greater(probeIndices, 36, "with more than a box's triangles");

            PhysicsActor ring = m_physics.AddPrimShape("tube/1", tube, new Vector3(128f, 128f, 22f),
                new Vector3(6f, 6f, 2f), Quaternion.Identity, false, false, 0, 9500);
            Assert.IsInstanceOf<PhysXPrim>(ring);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Diver", new Vector3(128f, 128f, 26f), Vector3.Zero, size, false);

            // A hollow physical prim gets a convex hull and comes to rest.
            PhysicsActor drum = m_physics.AddPrimShape("drum/2", tube, new Vector3(140f, 128f, 26f),
                new Vector3(1f, 1f, 1f), Quaternion.Identity, true, false, 0, 9501);
            RunFor(2500);

            Assert.AreEqual(21f + size.Z / 2f, avatar.Position.Z, 0.12f, "the avatar falls through the tube's hole to the ground");
            Assert.AreEqual(21.5f, drum.Position.Z, 0.15f, "a hollow physical prim rests on the ground");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(ring);
            m_physics.RemovePrim(drum);
        }

        [Test]
        public void RayCastsHonourFiltersAndReportLocalIDs()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 two = new Vector3(2f, 2f, 2f);

            m_physics.AddPrimShape("solid/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 22f),
                two, Quaternion.Identity, false, false, 0, 9100);                          // top at 23
            PhysicsActor phantom = m_physics.AddPrimShape("phantom/2", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 26f),
                two, Quaternion.Identity, false, true, 0, 9101);                          // top at 27
            PhysicsActor avatar = m_physics.AddAvatar(9102, "Target", new Vector3(128f, 140f, 23f), new Vector3(0.45f, 0.6f, 1.8f), false);
            RunFor(1000);

            Assert.IsTrue(m_physics.SupportsRaycastWorldFiltered());
            Vector3 down = new Vector3(0f, 0f, -1f);
            Vector3 above = new Vector3(128f, 128f, 40f);

            var all = (List<ContactResult>)m_physics.RaycastWorld(above, down, 30f, 5, RayFilterFlags.AllPrims | RayFilterFlags.land);
            Assert.AreEqual(3, all.Count, "phantom, solid box, then terrain");
            Assert.AreEqual(9101u, all[0].ConsumerID);
            Assert.AreEqual(27f, all[0].Pos.Z, 0.02f);
            Assert.AreEqual(9100u, all[1].ConsumerID);
            Assert.AreEqual(23f, all[1].Pos.Z, 0.02f);
            Assert.AreEqual(0u, all[2].ConsumerID, "terrain is localID 0");
            Assert.AreEqual(21f, all[2].Pos.Z, 0.02f);
            Assert.AreEqual(13f, all[0].Depth, 0.02f, "Depth is the distance along the ray");

            var solidOnly = (List<ContactResult>)m_physics.RaycastWorld(above, down, 30f, 5, RayFilterFlags.PrimsNonPhantom);
            Assert.AreEqual(1, solidOnly.Count);
            Assert.AreEqual(9100u, solidOnly[0].ConsumerID, "phantoms and land filtered out");

            var closest = (List<ContactResult>)m_physics.RaycastWorld(above, down, 30f, 5, RayFilterFlags.All | RayFilterFlags.ClosestHit);
            Assert.AreEqual(1, closest.Count);
            Assert.AreEqual(9101u, closest[0].ConsumerID);

            var agents = (List<ContactResult>)m_physics.RaycastWorld(new Vector3(128f, 150f, avatar.Position.Z), new Vector3(0f, -1f, 0f), 20f, 5, RayFilterFlags.agent);
            Assert.AreEqual(1, agents.Count, "avatars can be hit when asked for");
            Assert.AreEqual(9102u, agents[0].ConsumerID);
            Assert.AreEqual(140.25f, agents[0].Pos.Y, 0.1f);

            bool called = false;
            m_physics.RaycastWorld(above, down, 30f, (hit, point, id, dist, normal) =>
            {
                called = true;
                Assert.IsTrue(hit);
                Assert.AreEqual(9101u, id, "the single-hit form uses AllPrims and returns the nearest");
            });
            Assert.IsTrue(called);

            var onActor = m_physics.RaycastActor(phantom, above, down, 30f, 5, RayFilterFlags.All);
            Assert.AreEqual(1, onActor.Count);
            Assert.AreEqual(9101u, onActor[0].ConsumerID);

            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void AvatarRidesAScriptMovedPlatform()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);

            // A non-physical lift: 4x4x0.5, top at 22.25.
            PhysicsActor lift = m_physics.AddPrimShape("lift/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 22f),
                new Vector3(4f, 4f, 0.5f), Quaternion.Identity, false, false, 0, 9200);
            PhysicsActor avatar = m_physics.AddAvatar("Rider", new Vector3(128f, 128f, 24f), Vector3.Zero, size, false);
            RunFor(1500);
            Assert.AreEqual(22.25f + size.Z / 2f, avatar.Position.Z, 0.12f, "standing on the lift");

            // A script raises it 4 m over 2 s, a step per frame, then sideways 3 m.
            Vector3 p = lift.Position;
            for (int i = 0; i < 100; i++)
            {
                p.Z += 0.04f;
                lift.Position = p;
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
            }
            for (int i = 0; i < 100; i++)
            {
                p.X += 0.03f;
                lift.Position = p;
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
            }
            RunFor(500);

            Assert.AreEqual(26.25f + size.Z / 2f, avatar.Position.Z, 0.15f, "the avatar rose with the lift instead of falling through it");
            Assert.AreEqual(131f, avatar.Position.X, 0.3f, "the avatar was carried sideways with the lift");
            Assert.IsTrue(avatar.CollidingGround);

            // Idle for over a second: the lift turns static again and still holds the avatar.
            RunFor(1500);
            Assert.AreEqual(26.25f + size.Z / 2f, avatar.Position.Z, 0.15f, "still standing once the lift is static again");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(lift);
        }

        [Test]
        public void AvatarTurnsWithATurningPlatform()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);

            // An 8x8 deck, top at 22.25, the avatar 3 m east of its centre.
            PhysicsActor deck = m_physics.AddPrimShape("deck/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, 22f),
                new Vector3(8f, 8f, 0.5f), Quaternion.Identity, false, false, 0, 9300);
            PhysicsActor avatar = m_physics.AddAvatar("Sailor", new Vector3(131f, 128f, 24f), Vector3.Zero, size, false);
            RunFor(1500);

            // A script turns it a quarter turn left over 2 s.
            for (int i = 1; i <= 100; i++)
            {
                deck.Orientation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, i * 0.01f * (float)Math.PI / 2f);
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
            }
            RunFor(500);

            Assert.AreEqual(128f, avatar.Position.X, 0.4f, "east of the centre swung round to north");
            Assert.AreEqual(131f, avatar.Position.Y, 0.4f);
            Assert.IsTrue(avatar.CollidingGround, "still standing on the deck");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(deck);
        }

        [Test]
        public void WalkingAvatarPushesARestingBall()
        {
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = 21f;
            m_physics.SetTerrain(heights);

            PhysicsActor ball = m_physics.AddPrimShape("ball/1", PrimitiveBaseShape.CreateSphere(), new Vector3(122f, 128f, 21.2f),
                new Vector3(0.4f, 0.4f, 0.4f), Quaternion.Identity, true, false, 0, 6000);
            Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
            PhysicsActor avatar = m_physics.AddAvatar("Pusher", new Vector3(120f, 128f, 22f), Vector3.Zero, size, false);
            RunFor(1000);
            Assert.AreEqual(122f, ball.Position.X, 0.05f, "the ball must rest before the push");

            avatar.TargetVelocity = new Vector3(3f, 0f, 0f);
            RunFor(2000);
            avatar.TargetVelocity = Vector3.Zero;

            Assert.Greater(ball.Position.X, 124f, "walking into a physical ball must roll it away");
            Assert.Greater(ball.Position.X, avatar.Position.X, "the ball stays ahead of the avatar");
            Assert.AreEqual(21f + size.Z / 2f, avatar.Position.Z, 0.15f, "the avatar must push the ball, not climb onto it");

            m_physics.RemoveAvatar(avatar);
            m_physics.RemovePrim(ball);
        }

        /// <summary>Simulate for about the given wall time; the scene's accumulator needs real time to pass.</summary>
        /// <summary>A PhysX scene with waves on (2 m, short chop), flat land at landZ and the water at 20 m</summary>
        private static PhysXScene WavesScene(float landZ)
        {
            IConfigSource config = new IniConfigSource();
            config.AddConfig("Startup").Set("meshing", "ubODEMeshmerizer");
            IConfig px = config.AddConfig("PhysX");
            px.Set("Waves", true);
            px.Set("WaveHeight", 2f);
            px.Set("WaveStyle", 0f);

            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXWavesRegion";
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
            physics.SetWaterLevel(20f);
            float[] heights = new float[RegionSize * RegionSize];
            for (int i = 0; i < heights.Length; i++)
                heights[i] = landZ;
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

        [Test]
        public void FlyingAvatarOverLandInWavesDoesNotClimb()
        {
            // Field report 2026-11-20: hovering in a house on a low island with waves on, the avatar slowly climbed.
            // It rode the waves from the step-to-step change of the water: a falling wave was stopped by the floor,
            // and the rise after it lifted the avatar the whole way again, so every wave left it higher.
            PhysXScene physics = WavesScene(20.5f);
            try
            {
                Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
                float startZ = 20.5f + size.Z / 2f + 0.05f;
                PhysicsActor avatar = physics.AddAvatar("Hoverer", new Vector3(128f, 128f, startZ), Vector3.Zero, size, true);

                RunFor(physics, 25000);
                Assert.AreEqual(startZ, avatar.Position.Z, 0.15f, "an avatar hovering over land must not climb on the waves");
                physics.RemoveAvatar(avatar);
            }
            finally
            {
                physics.Dispose();
            }
        }

        [Test]
        public void FlyingAvatarOverOpenWaterRidesTheWaves()
        {
            PhysXScene physics = WavesScene(0f);
            try
            {
                Vector3 size = new Vector3(0.45f, 0.6f, 1.8f);
                PhysicsActor avatar = physics.AddAvatar("Rider", new Vector3(128f, 128f, 20f), Vector3.Zero, size, true);
                RunFor(physics, 500);
                float offset = avatar.Position.Z - physics.WaterHeightAt(128f, 128f);

                float low = float.MaxValue, high = float.MinValue, worst = 0f;
                for (int i = 0; i < 40; i++)
                {
                    RunFor(physics, 500);
                    float z = avatar.Position.Z;
                    low = Math.Min(low, z);
                    high = Math.Max(high, z);
                    worst = Math.Max(worst, Math.Abs(z - physics.WaterHeightAt(128f, 128f) - offset));
                }
                Assert.Greater(high - low, 0.2f, "over open water a hovering avatar must go up and down with the waves");
                Assert.Less(worst, 0.15f, "it must keep its height above the water, not drift away from it");
                physics.RemoveAvatar(avatar);
            }
            finally
            {
                physics.Dispose();
            }
        }

        private void RunFor(int milliseconds)
        {
            for (int elapsed = 0; elapsed < milliseconds; elapsed += 20)
            {
                Thread.Sleep(20);
                m_physics.Simulate(0.02f);
            }
        }
    }
}
