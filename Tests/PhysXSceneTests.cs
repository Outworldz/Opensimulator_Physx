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
    }
}
