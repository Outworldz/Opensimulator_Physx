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
using System.Collections;
using System.Threading;
using Nini.Config;
using NUnit.Framework;
using OpenMetaverse;
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;
using OpenSim.Region.PhysicsModule.ubODEMeshing;
using OpenSim.Region.PhysicsModules.SharedBase;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    /// <summary>Sea waves ([PhysX] Waves = true): hover-on-water prims and boats ride them.</summary>
    [TestFixture]
    public class PhysXWaterTests
    {
        private const int RegionSize = 256;
        private const float Water = 20f;

        private PhysXScene m_physics;

        private PhysXScene MakeScene(bool waves, float style = 0.2f, bool floatByDensity = false, bool scriptWaterWaves = false,
            string password = "secret", float wakeScale = 1f)
        {
            IConfigSource config = new IniConfigSource();
            config.AddConfig("RemoteAdmin").Set("access_password", password);
            IConfig startup = config.AddConfig("Startup");
            startup.Set("physics", "PhysX");
            startup.Set("meshing", "ubODEMeshmerizer");
            IConfig physx = config.AddConfig("PhysX");
            physx.Set("Waves", waves);
            physx.Set("WaveHeight", 2f);
            physx.Set("WaveStyle", style);
            physx.Set("FloatByDensity", floatByDensity);
            physx.Set("ScriptWaterWaves", scriptWaterWaves);
            physx.Set("WakeScale", wakeScale);

            RegionInfo info = new RegionInfo();
            info.RegionName = "PhysXWaterRegion";
            info.RegionSizeX = info.RegionSizeY = RegionSize;
            info.RegionSizeZ = Constants.RegionHeight;
            info.RegionLocX = 1000;
            info.RegionLocY = 1000;
            Scene scene = new Scene(info);

            INonSharedRegionModule mesher = new ubMeshmerizer();
            mesher.Initialise(config);
            mesher.AddRegion(scene);
            mesher.RegionLoaded(scene);

            PhysXTestGpu.Apply(config);
            PhysXScene physics = new PhysXScene(scene, config, "PhysX", "test");
            physics.RegionLoaded();
            physics.SetTerrain(new float[RegionSize * RegionSize]);   // sea floor at 0 m
            physics.SetWaterLevel(Water);
            return physics;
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
        public void WithoutWavesTheWaterIsFlat()
        {
            m_physics = MakeScene(false);
            Assert.AreEqual(Water, m_physics.WaterHeightAt(10f, 200f));
            Assert.AreEqual(Vector3.UnitZ, m_physics.WaterNormalAt(10f, 200f));
        }

        [Test]
        public void ScriptWaterIsFlatUnlessScriptWaterWavesIsOn()
        {
            m_physics = MakeScene(true);
            Assert.IsNaN(m_physics.ScriptWaterHeightAt(10f, 200f), "switch off: llWater keeps the region level");
            m_physics.Dispose();

            m_physics = MakeScene(false, scriptWaterWaves: true);
            Assert.IsNaN(m_physics.ScriptWaterHeightAt(10f, 200f), "no waves: llWater keeps the region level");
        }

        [Test]
        public void ScriptWaterWavesGivesTheHeightThePhysicsUses()
        {
            m_physics = MakeScene(true, scriptWaterWaves: true);
            for (float x = 0; x < RegionSize; x += 17f)
                Assert.AreEqual(m_physics.WaterHeightAt(x, 77f), m_physics.ScriptWaterHeightAt(x, 77f));
        }

        [Test]
        public void WithWavesTheWaterRisesAndFallsAroundItsLevel()
        {
            m_physics = MakeScene(true);
            float min = float.MaxValue, max = float.MinValue;
            for (float x = 0; x < RegionSize; x += 3f)
            {
                float h = m_physics.WaterHeightAt(x, 128f);
                min = Math.Min(min, h);
                max = Math.Max(max, h);
            }
            Assert.Greater(max - min, 0.5f, "a 2 m sea has crests and troughs along a region");
            Assert.LessOrEqual(max, Water + 1.0001f);
            Assert.GreaterOrEqual(min, Water - 1.0001f);
        }

        [Test]
        public void HoverOnWaterRidesTheWaves()
        {
            m_physics = MakeScene(true);
            PhysicsActor buoy = m_physics.AddPrimShape("buoy/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water),
                Vector3.One, Quaternion.Identity, true, false, 0, 7000);
            buoy.PIDHoverHeight = 0.5f;
            buoy.PIDHoverType = PIDHoverType.Water;
            buoy.PIDHoverTau = 0.2f;
            buoy.PIDHoverActive = true;
            RunFor(2000);

            float min = float.MaxValue, max = float.MinValue, worst = 0f;
            for (int i = 0; i < 300; i++)
            {
                Step();
                Vector3 p = buoy.Position;
                min = Math.Min(min, p.Z);
                max = Math.Max(max, p.Z);
                worst = Math.Max(worst, Math.Abs(p.Z - (m_physics.WaterHeightAt(p.X, p.Y) + 0.5f)));
            }
            Assert.Greater(max - min, 0.2f, "the buoy goes up and down with the sea");
            Assert.Less(worst, 0.25f, "and stays near 0.5 m above the moving surface");
            m_physics.RemovePrim(buoy);
        }

        [Test]
        public void BoatBobsOnTheWaves()
        {
            m_physics = MakeScene(true);
            PhysicsActor boat = m_physics.AddPrimShape("boat/1", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water),
                new Vector3(4f, 1.5f, 0.5f), Quaternion.Identity, true, false, 0, 7001);
            boat.VehicleType = (int)Vehicle.TYPE_BOAT;
            RunFor(3000);

            float min = float.MaxValue, max = float.MinValue, worst = 0f;
            for (int i = 0; i < 300; i++)
            {
                Step();
                Vector3 p = boat.Position;
                min = Math.Min(min, p.Z);
                max = Math.Max(max, p.Z);
                worst = Math.Max(worst, Math.Abs(p.Z - m_physics.WaterHeightAt(p.X, p.Y)));
            }
            TestContext.WriteLine("boat Z {0:F2}..{1:F2}, worst distance from the surface {2:F2} m", min, max, worst);
            Assert.Greater(max - min, 0.2f, "a stock boat goes up and down with the sea");
            Assert.Less(worst, 1.0f, "and stays with the surface");
            m_physics.RemovePrim(boat);
        }

        [Test]
        public void BoatPitchesAndRollsWithTheSlope()
        {
            // A choppy sea has slopes big enough to see; a calm swell is under 2 degrees.
            m_physics = MakeScene(true, 0.8f);
            PhysicsActor boat = m_physics.AddPrimShape("boat/2", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water),
                new Vector3(4f, 1.5f, 0.5f), Quaternion.Identity, true, false, 0, 7002);
            boat.VehicleType = (int)Vehicle.TYPE_BOAT;
            boat.VehicleFloatParam((int)Vehicle.VERTICAL_ATTRACTION_TIMESCALE, 0.5f);
            boat.VehicleFloatParam((int)Vehicle.VERTICAL_ATTRACTION_EFFICIENCY, 0.8f);
            RunFor(3000);

            double slope = 0, offWater = 0, offSlope = 0;
            for (int i = 0; i < 300; i++)
            {
                Step();
                Vector3 p = boat.Position;
                Vector3 up = Vector3.UnitZ * boat.Orientation;
                Vector3 n = m_physics.WaterNormalAt(p.X, p.Y);
                slope += Angle(Vector3.UnitZ, n);
                offWater += Angle(up, n);
                offSlope += Angle(up, Vector3.UnitZ);
            }
            slope /= 300; offWater /= 300; offSlope /= 300;
            TestContext.WriteLine("mean sea slope {0:F1} deg, boat tilt {1:F1} deg, boat off the slope {2:F1} deg",
                slope * 57.3, offSlope * 57.3, offWater * 57.3);
            Assert.Greater(offSlope, 0.3 * slope, "the boat tilts with the waves");
            Assert.Less(offWater, slope, "and lines up with the water better than staying level would");
            m_physics.RemovePrim(boat);
        }

        private PhysicsActor DropCube(string name, float density, uint localID)
        {
            PhysicsActor cube = m_physics.AddPrimShape(name, PrimitiveBaseShape.CreateBox(), new Vector3(100f + localID % 10 * 5f, 128f, Water + 2f),
                Vector3.One, Quaternion.Identity, true, false, 0, localID);
            cube.Density = density;
            return cube;
        }

        [Test]
        public void ByDensityWoodFloatsAndStoneSinks()
        {
            m_physics = MakeScene(false, floatByDensity: true);
            PhysicsActor wood = DropCube("wood/1", 500f, 7101);
            PhysicsActor stone = DropCube("stone/2", 2500f, 7102);
            // A default prim is only 2.5% lighter than sea water: dropped in, it plunges and takes
            // many seconds to come back up, so this one starts at the surface.
            PhysicsActor plain = m_physics.AddPrimShape("plain/3", PrimitiveBaseShape.CreateBox(), new Vector3(140f, 128f, Water),
                Vector3.One, Quaternion.Identity, true, false, 0, 7103);
            RunFor(8000);
            TestContext.WriteLine("wood {0:F2}, plain {1:F2}, stone {2:F2} (water {3})", wood.Position.Z, plain.Position.Z, stone.Position.Z, Water);
            // Wood 500 in water 1025 sits 0.49 m deep, so its centre is just above the surface.
            Assert.AreEqual(Water + 0.5f - 500f / 1025f, wood.Position.Z, 0.08f, "wood floats about half under");
            Assert.AreEqual(Water + 0.5f - 1000f / 1025f, plain.Position.Z, 0.08f, "a default prim floats low, nearly all under");
            Assert.AreEqual(0.5f, stone.Position.Z, 0.1f, "stone sinks to the sea floor");
        }

        [Test]
        public void WithoutFloatByDensityEverythingSinksAsBefore()
        {
            m_physics = MakeScene(false);
            PhysicsActor wood = DropCube("wood/4", 500f, 7104);
            RunFor(5000);
            Assert.AreEqual(0.5f, wood.Position.Z, 0.1f, "no water force unless FloatByDensity is on");
        }

        [Test]
        public void ByDensityWoodBobsAndTiltsOnWaves()
        {
            m_physics = MakeScene(true, 0.8f, floatByDensity: true);
            PhysicsActor raft = m_physics.AddPrimShape("raft/5", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water + 1f),
                new Vector3(3f, 3f, 0.3f), Quaternion.Identity, true, false, 0, 7105);
            raft.Density = 400f;
            RunFor(4000);
            float min = float.MaxValue, max = float.MinValue;
            double tilt = 0;
            for (int i = 0; i < 300; i++)
            {
                Step();
                Vector3 p = raft.Position;
                min = Math.Min(min, p.Z);
                max = Math.Max(max, p.Z);
                tilt = Math.Max(tilt, Angle(Vector3.UnitZ * raft.Orientation, Vector3.UnitZ));
            }
            TestContext.WriteLine("raft Z {0:F2}..{1:F2}, most tilt {2:F1} deg", min, max, tilt * 57.3);
            Assert.Greater(max - min, 0.2f, "a raft goes up and down with the waves");
            Assert.Greater(tilt, 0.03, "and tilts with them");
            Assert.Less(Math.Abs((min + max) / 2f - Water), 1.0f, "and stays at the surface");
        }

        private static double Angle(Vector3 a, Vector3 b)
        {
            return Math.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f));
        }

        [Test]
        public void FlyingAvatarAtTheSurfaceRidesTheWaves()
        {
            m_physics = MakeScene(true);
            PhysicsActor avatar = m_physics.AddAvatar("Swimmer", new Vector3(128f, 128f, Water), Vector3.Zero, new Vector3(0.45f, 0.6f, 1.8f), true);
            RunFor(500);

            Vector3 p = avatar.Position;
            float offset = p.Z - m_physics.WaterHeightAt(p.X, p.Y);
            float min = float.MaxValue, max = float.MinValue, worst = 0f;
            for (int i = 0; i < 300; i++)
            {
                Step();
                p = avatar.Position;
                min = Math.Min(min, p.Z);
                max = Math.Max(max, p.Z);
                worst = Math.Max(worst, Math.Abs(p.Z - m_physics.WaterHeightAt(p.X, p.Y) - offset));
            }
            Assert.Greater(max - min, 0.2f, "the avatar goes up and down with the sea");
            Assert.Less(worst, 0.1f, "and keeps its height above the moving surface");
            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void FlyingAvatarHighAboveTheSeaHoldsItsHeight()
        {
            m_physics = MakeScene(true);
            PhysicsActor avatar = m_physics.AddAvatar("Flyer", new Vector3(128f, 128f, Water + 20f), Vector3.Zero, new Vector3(0.45f, 0.6f, 1.8f), true);
            RunFor(2000);
            Assert.AreEqual(Water + 20f, avatar.Position.Z, 0.05f, "waves only move avatars at the surface");
            m_physics.RemoveAvatar(avatar);
        }

        [Test]
        public void ViewersAreToldTheWaves()
        {
            m_physics = MakeScene(true, 0.3f);
            var waves = m_physics.WaveFeatures();
            Assert.AreEqual(2.0, waves["Height"].AsReal(), 1e-6);
            Assert.AreEqual(0.3, waves["Style"].AsReal(), 1e-6);
            Assert.IsTrue(waves.ContainsKey("Direction"));
        }

        [Test]
        public void ViewersAreToldNothingWithoutWaves()
        {
            m_physics = MakeScene(false);
            Assert.IsNull(m_physics.WaveFeatures());
        }

        [Test]
        public void WaveViewersAreKnownByName()
        {
            string[] names = { "DreamStorm", "Water" };
            Assert.IsTrue(PhysXScene.ViewerDrawsWaves("Firestorm-DreamStorm 7.2.5.81390", names));
            Assert.IsTrue(PhysXScene.ViewerDrawsWaves("Firestorm-Water 7.2.5.81385", names));
            Assert.IsTrue(PhysXScene.ViewerDrawsWaves("firestorm-dreamstorm 7.2.5", names));
            Assert.IsFalse(PhysXScene.ViewerDrawsWaves("Firestorm-Releasex64 7.2.2.79439", names));
            Assert.IsFalse(PhysXScene.ViewerDrawsWaves("Singularity 1.8.9", names));
            Assert.IsFalse(PhysXScene.ViewerDrawsWaves("", names));
            Assert.IsFalse(PhysXScene.ViewerDrawsWaves(null, names));
        }

        [Test]
        public void SetWavesChangesTheSeaWithoutARestart()
        {
            m_physics = MakeScene(true);
            float before = MaxSwing();
            m_physics.SetWaves(6f, 0.9f);
            Assert.AreEqual(6f, m_physics.WaveHeight);
            Assert.AreEqual(0.9f, m_physics.WaveStyle, 1e-6f);
            Assert.Greater(MaxSwing(), before, "bigger waves swing the surface further");
            Assert.AreEqual(6.0, m_physics.WaveFeatures()["Height"].AsReal(), 1e-6, "arriving viewers get the new waves");
        }

        [Test]
        public void SetWavesZeroFlattensAndCanTurnWavesOn()
        {
            m_physics = MakeScene(true);
            m_physics.SetWaves(0f, 0.5f);
            Assert.AreEqual(Water, m_physics.WaterHeightAt(10f, 200f));
            Assert.IsNull(m_physics.WaveFeatures());
            m_physics.Dispose();

            m_physics = MakeScene(false);
            m_physics.SetWaves(2f, 0.2f);
            Assert.IsNotNull(m_physics.WaveFeatures(), "a flat region can get waves live");
            Assert.Greater(MaxSwing(), 0.1f);
        }

        [Test]
        public void SetWavesClampsItsInputs()
        {
            m_physics = MakeScene(true);
            m_physics.SetWaves(99f, 7f);
            Assert.AreEqual(10f, m_physics.WaveHeight);
            Assert.AreEqual(1f, m_physics.WaveStyle);
            m_physics.SetWaves(-3f, -1f);
            Assert.AreEqual(0f, m_physics.WaveHeight);
            Assert.AreEqual(0f, m_physics.WaveStyle);
        }

        [Test]
        public void RpcNeedsTheRemoteAdminPassword()
        {
            m_physics = MakeScene(true);
            PhysXScene[] scenes = { m_physics };
            Hashtable args = new Hashtable { { "password", "wrong" }, { "height", "5" }, { "style", "0.5" } };
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out string message));
            Assert.AreEqual("wrong password", message);
            Assert.AreEqual(2f, m_physics.WaveHeight);

            args["password"] = "secret";
            Assert.AreEqual(1, PhysXWavesRpc.Apply(args, scenes, out message), message);
            Assert.AreEqual(5f, m_physics.WaveHeight);
        }

        [Test]
        public void RpcRefusesAnEmptyPasswordAndBadNumbers()
        {
            m_physics = MakeScene(true, password: "");
            PhysXScene[] scenes = { m_physics };
            Hashtable args = new Hashtable { { "password", "" }, { "height", 5.0 }, { "style", 0.5 } };
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out _), "no RemoteAdmin password = nobody may change waves");

            args["height"] = "big";
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out string message));
            Assert.AreEqual("height and style must be numbers", message);
            Assert.AreEqual(0, PhysXWavesRpc.Apply(null, scenes, out _));
        }

        [Test]
        public void RpcSetsSteepnessAndCountAndKeepsThemWhenLeftOut()
        {
            m_physics = MakeScene(true);
            PhysXScene[] scenes = { m_physics };
            Assert.IsTrue(PhysXWaves.IsAuto(m_physics.WaveSteepness), "the original sea by default");
            Assert.AreEqual(PhysXWaves.DefaultCount, m_physics.WaveCount);
            Assert.IsFalse(m_physics.WaveFeatures().ContainsKey("Steepness"), "the original sea sends only height, style, direction");

            Hashtable args = new Hashtable { { "password", "secret" }, { "height", "3" }, { "style", "0.3" },
                { "steepness", "0.9" }, { "count", 5 } };
            Assert.AreEqual(1, PhysXWavesRpc.Apply(args, scenes, out string message), message);
            Assert.AreEqual(0.9f, m_physics.WaveSteepness, 1e-6f);
            Assert.AreEqual(5, m_physics.WaveCount);
            Assert.AreEqual(0.9, m_physics.WaveFeatures()["Steepness"].AsReal(), 1e-6, "arriving viewers get the steepness");
            Assert.AreEqual(5, m_physics.WaveFeatures()["Count"].AsInteger());

            // An older caller (DreamGrid before steepness) sends height and style only: the shape stays.
            Hashtable old = new Hashtable { { "password", "secret" }, { "height", "2" }, { "style", "0.5" } };
            Assert.AreEqual(1, PhysXWavesRpc.Apply(old, scenes, out message), message);
            Assert.AreEqual(2f, m_physics.WaveHeight);
            Assert.AreEqual(0.9f, m_physics.WaveSteepness, 1e-6f);
            Assert.AreEqual(5, m_physics.WaveCount);

            args["steepness"] = "auto";
            args["count"] = "4";
            Assert.AreEqual(1, PhysXWavesRpc.Apply(args, scenes, out message), message);
            Assert.IsTrue(PhysXWaves.IsAuto(m_physics.WaveSteepness));
            Assert.IsFalse(m_physics.WaveFeatures().ContainsKey("Steepness"));

            args["steepness"] = 3.0;
            Assert.AreEqual(1, PhysXWavesRpc.Apply(args, scenes, out message), message);
            Assert.AreEqual(PhysXWaves.MaxSteepness, m_physics.WaveSteepness, 1e-6f, "clamped short of looping crests");

            args["steepness"] = "sharp";
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out message));
            Assert.AreEqual("steepness must be a number 0..0.95, or auto", message);
            args["steepness"] = "0.5";
            args["count"] = "2.5";
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out message));
            Assert.AreEqual("count must be a whole number 1..5", message);
        }

        [Test]
        public void SteepWavesShapeTheSurfaceThingsFloatOn()
        {
            // Buoyancy, hover, boats and avatars all read WaterHeightAt / WaterNormalAt, so the peaked sea
            // must show there: one wave, sampled for 2.5 km, spends half its length above mean water as a
            // sine but only about a fifth as a steep Gerstner wave (narrow crests, wide troughs).
            m_physics = MakeScene(true);
            m_physics.SetWaves(2f, 0.2f, 0f, 1);
            float sine = ShareAboveMeanWater();
            m_physics.SetWaves(2f, 0.2f, 0.95f, 1);
            float peaked = ShareAboveMeanWater();
            Assert.AreEqual(0.5f, sine, 0.03f);
            Assert.AreEqual(0.2f, peaked, 0.05f);
            for (float x = 0; x < 256; x += 3.1f)
            {
                Vector3 n = m_physics.WaterNormalAt(x, 100f);
                Assert.IsTrue(n.Z > 0f && !float.IsNaN(n.X) && !float.IsNaN(n.Y), "normal is finite and up");
            }
        }

        private float ShareAboveMeanWater()
        {
            int above = 0, all = 0;
            for (float x = 0; x < 2560f; x += 0.25f, all++)
            {
                if (m_physics.WaterHeightAt(x, 100f) > Water)
                    above++;
            }
            return (float)above / all;
        }

        [Test]
        public void RpcRegionUuidPicksOneRegion()
        {
            m_physics = MakeScene(true);
            PhysXScene[] scenes = { m_physics };
            Hashtable args = new Hashtable { { "password", "secret" }, { "height", 3.0 }, { "style", 0.4 },
                { "region_uuid", UUID.Random().ToString() } };
            Assert.AreEqual(0, PhysXWavesRpc.Apply(args, scenes, out string message));
            Assert.AreEqual("no PhysX region found", message);

            args["region_uuid"] = m_physics.RegionID.ToString();
            Assert.AreEqual(1, PhysXWavesRpc.Apply(args, scenes, out _));
            Assert.AreEqual(3f, m_physics.WaveHeight);
        }

        [Test]
        public void RpcNumbersUseADotWhateverTheCulture()
        {
            Assert.IsTrue(PhysXWavesRpc.TryGetFloat("0.25", out float f));
            Assert.AreEqual(0.25f, f);
            Assert.IsTrue(PhysXWavesRpc.TryGetFloat(2, out f));
            Assert.AreEqual(2f, f);
            Assert.IsFalse(PhysXWavesRpc.TryGetFloat("NaN", out _));
            Assert.IsFalse(PhysXWavesRpc.TryGetFloat(null, out _));
        }

        // Highest minus lowest water along a line across the region, now.
        [Test]
        public void ABoatsWakeRocksAParkedRaft()
        {
            float calm = RaftSwingAsABoatPasses(0f);
            float wake = RaftSwingAsABoatPasses(1f);
            TestContext.WriteLine("raft rises and falls {0:F3} m with no wake, {1:F3} m in the wake", calm, wake);
            Assert.Greater(wake, 0.04f, "the wake reaches the raft and rocks it");
            Assert.Greater(wake, 4f * calm, "far more than without wakes");
        }

        [Test]
        public void TheSceneSendsItsWakePingsItself()
        {
            m_physics = MakeScene(false, floatByDensity: true);
            Assert.AreEqual(0, m_physics.TakeWakeMessages().Count, "no pings, no message");
            PhysicsActor cube = m_physics.AddPrimShape("cube/5", PrimitiveBaseShape.CreateBox(), new Vector3(131f, 128f, Water + 4f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, 7205);
            cube.Density = 500f;
            RunFor(2000);
            Assert.AreNotEqual(Water, m_physics.WaterHeightAt(129.5f, 128f), "the splash made ripples");
            Assert.AreEqual(0, m_physics.TakeWakeMessages().Count, "and Simulate already sent them to viewers");
        }

        [Test]
        public void AWakePingIsSentAsRegionMetresWithADot()
        {
            System.Globalization.CultureInfo before = System.Globalization.CultureInfo.CurrentCulture;
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("de-DE");
            try
            {
                PhysXWakeField.WakeRecord p = new PhysXWakeField.WakeRecord
                    { X = 256000 + 131.25, Y = 256000 + 7.5, Time = 1800000000.125, K = 2.0944, Speed = 1.08, Width = 1.05, Amp = 0.2 };
                string text = PhysXScene.FormatWakePing(p, 256000, 256000, 20f);
                Assert.AreEqual("131.25 7.50 1800000000.125 2.0944 1.08 1.05 0.2 20", text);
            }
            finally
            {
                System.Globalization.CultureInfo.CurrentCulture = before;
            }
        }

        [Test]
        public void APrimDroppedInRocksAFloatingRaft()
        {
            float calm = RaftSwingAfterADrop(0f);
            float splash = RaftSwingAfterADrop(1f);
            TestContext.WriteLine("raft rises and falls {0:F3} m with no wake, {1:F3} m after the splash", calm, splash);
            Assert.Greater(splash, 0.04f, "the ripples reach the raft and rock it");
            Assert.Greater(splash, 4f * calm, "far more than without wakes");
        }

        /// <summary>
        /// Flat sea, FloatByDensity: a 0.5 m wood cube (density 500) dropped from 4 m up lands
        /// 3 m from a floating raft. How far the raft goes up and down in the next 5 s.
        /// </summary>
        private float RaftSwingAfterADrop(float wakeScale)
        {
            m_physics = MakeScene(false, floatByDensity: true, wakeScale: wakeScale);
            PhysicsActor raft = m_physics.AddPrimShape("raft/3", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water),
                new Vector3(2f, 2f, 0.3f), Quaternion.Identity, true, false, 0, 7203);
            raft.Density = 400f;
            RunFor(3000);     // the raft settles
            PhysicsActor cube = m_physics.AddPrimShape("cube/4", PrimitiveBaseShape.CreateBox(), new Vector3(131f, 128f, Water + 4f),
                new Vector3(0.5f, 0.5f, 0.5f), Quaternion.Identity, true, false, 0, 7204);
            cube.Density = 500f;

            float low = float.MaxValue, high = float.MinValue;
            for (int elapsed = 0; elapsed < 6000; elapsed += 20)
            {
                Step();
                float z = raft.Position.Z;
                low = Math.Min(low, z);
                high = Math.Max(high, z);
            }
            TestContext.WriteLine("WakeScale {0}: raft Z {1:F3}..{2:F3}", wakeScale, low, high);
            m_physics.Dispose();
            m_physics = null;
            return high - low;
        }

        /// <summary>
        /// Flat sea, FloatByDensity: a 10 m boat runs east at 6 m/s along y = 118, past a raft parked
        /// 10 m to the side. How far the raft goes up and down while the boat's wake passes it.
        /// </summary>
        private float RaftSwingAsABoatPasses(float wakeScale)
        {
            m_physics = MakeScene(false, floatByDensity: true, wakeScale: wakeScale);
            PhysicsActor boat = m_physics.AddPrimShape("boat/1", PrimitiveBaseShape.CreateBox(), new Vector3(60f, 118f, Water),
                new Vector3(10f, 3f, 1f), Quaternion.Identity, true, false, 0, 7201);
            boat.Density = 400f;
            PhysicsActor raft = m_physics.AddPrimShape("raft/2", PrimitiveBaseShape.CreateBox(), new Vector3(128f, 128f, Water),
                new Vector3(3f, 3f, 0.3f), Quaternion.Identity, true, false, 0, 7202);
            raft.Density = 400f;
            RunFor(3000);     // both settle on the water

            float low = float.MaxValue, high = float.MinValue;
            for (int elapsed = 0; elapsed < 20000; elapsed += 20)
            {
                Vector3 v = boat.Velocity;
                boat.Velocity = new Vector3(6f, 0f, v.Z);
                Step();
                float z = raft.Position.Z;
                low = Math.Min(low, z);
                high = Math.Max(high, z);
            }
            TestContext.WriteLine("WakeScale {0}: boat at x {1:F0}, raft Z {2:F3}..{3:F3}", wakeScale, boat.Position.X, low, high);
            m_physics.Dispose();
            m_physics = null;
            return high - low;
        }

        private float MaxSwing()
        {
            float low = float.MaxValue, high = float.MinValue;
            for (float x = 0; x < RegionSize; x += 1f)
            {
                float h = m_physics.WaterHeightAt(x, 128f);
                low = Math.Min(low, h);
                high = Math.Max(high, h);
            }
            return high - low;
        }

        private void Step()
        {
            Thread.Sleep(20);
            m_physics.Simulate(0.02f);
        }

        private void RunFor(int milliseconds)
        {
            for (int elapsed = 0; elapsed < milliseconds; elapsed += 20)
                Step();
        }
    }
}
