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

        private PhysXScene MakeScene(bool waves)
        {
            IConfigSource config = new IniConfigSource();
            IConfig startup = config.AddConfig("Startup");
            startup.Set("physics", "PhysX");
            startup.Set("meshing", "ubODEMeshmerizer");
            IConfig physx = config.AddConfig("PhysX");
            physx.Set("Waves", waves);
            physx.Set("WaveHeight", 2f);
            physx.Set("WaveStyle", 0.2f);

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
