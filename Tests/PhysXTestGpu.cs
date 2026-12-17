using System;
using Nini.Config;
using NUnit.Framework;
using OpenMetaverse;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    /// <summary>
    /// PHYSX_TEST_GPU=1 runs every test scene (and the bench) with [PhysX] UseGpu = true, so the same
    /// tests check the GPU build on an NVIDIA card. Unset, the tests run on the CPU as before.
    /// </summary>
    public static class PhysXTestGpu
    {
        public static bool On => Environment.GetEnvironmentVariable("PHYSX_TEST_GPU") == "1";

        public static void Apply(IConfigSource config)
        {
            if (!On)
                return;
            IConfig physx = config.Configs["PhysX"] ?? config.AddConfig("PhysX");
            physx.Set("UseGpu", true);
        }
    }

    /// <summary>With PHYSX_TEST_GPU=1, fail if a GPU scene quietly falls back to the CPU.</summary>
    [TestFixture]
    public class PhysXGpuSceneTests
    {
        [Test]
        public void GpuSceneRunsOnTheGpu()
        {
            if (!PhysXTestGpu.On)
                Assert.Ignore("PHYSX_TEST_GPU is not 1: CPU run");
            Type api = typeof(PhysXScene).Assembly.GetType("OpenSim.Region.PhysicsModule.PhysX.PhysXApi", true);
            Assert.That((bool)api.GetMethod("DllHasGpu").Invoke(null, null), Is.True, "DreamPhysX.dll was built without GPU support");
            using (IDisposable scene = (IDisposable)Activator.CreateInstance(api, new Vector3(0f, 0f, -9.8f), 0u, true))
            {
                Assert.That((bool)api.GetProperty("UsesGpu").GetValue(scene), Is.True, "the scene fell back to the CPU");
                TestContext.Progress.WriteLine("GPU: " + api.GetProperty("GpuName").GetValue(scene));
            }
        }
    }
}
