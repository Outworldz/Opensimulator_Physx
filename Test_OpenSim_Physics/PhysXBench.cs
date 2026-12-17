using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using Nini.Config;
using NUnit.Framework;
using OpenMetaverse;
using OpenSim.Framework;
using OpenSim.Region.Framework.Interfaces;
using OpenSim.Region.Framework.Scenes;
using OpenSim.Region.PhysicsModule.PhysX;
using OpenSim.Region.PhysicsModule.PhysX.Tests;
using OpenSim.Region.PhysicsModule.ubODEMeshing;
using OpenSim.Region.PhysicsModules.SharedBase;
using RegionInfo = OpenSim.Framework.RegionInfo;

/// <summary>
/// PhysX timing: BENCH_SCENES regions in this one process (one OpenSim instance), each on its own thread like a
/// region heartbeat, each dropping BENCH_BODIES balls and cubes into a bowl. Simulate is called every FrameTime
/// (0.0909 s, OpenSim's default) and the time spent inside it is measured.
/// Env: BENCH_SCENES (1), BENCH_THREADS (1 = PhysX WorkerThreads), BENCH_BODIES (1000), BENCH_SECONDS (15),
/// BENCH_TAG (label), BENCH_OUT (csv file to append to).
/// </summary>
[TestFixture]
public class PhysXBench
{
    private const int RegionSize = 256;
    private const float FrameTime = 0.0909f;
    private static float dropZ = 40f;

    private static int Env(string name, int fallback)
    {
        return int.TryParse(Environment.GetEnvironmentVariable(name), out int v) ? v : fallback;
    }

    [Test, Explicit("benchmark, run by bench.ps1")]
    public void DropIntoBowl()
    {
        int scenes = Env("BENCH_SCENES", 1);
        int threads = Env("BENCH_THREADS", 1);
        int bodies = Env("BENCH_BODIES", 1000);
        int seconds = Env("BENCH_SECONDS", 15);
        dropZ = Env("BENCH_DROPZ", 40);
        string tag = Engine + "-" + (Environment.GetEnvironmentVariable("BENCH_TAG") ?? "");
        string outFile = Environment.GetEnvironmentVariable("BENCH_OUT");
        Directory.SetCurrentDirectory(BinResolver.Bin);  // lib64\ natives

        var results = new Result[scenes];
        var ready = new Barrier(scenes);
        var workers = new Thread[scenes];
        for (int s = 0; s < scenes; s++)
        {
            int index = s;
            workers[s] = new Thread(() => results[index] = RunOne(index, threads, bodies, seconds, ready));
            workers[s].Start();
        }
        foreach (Thread t in workers)
            t.Join();

        foreach (Result r in results)
        {
            // cost = ms of physics work per simulated second; >1000 means the region cannot keep up
            double cost = r.WorkMs / Math.Max(r.SimSeconds, 0.001);
            string line = string.Format(CultureInfo.InvariantCulture,
                "{0},{1},{2},{3},{4},{5:F1},{6:F1},{7:F2},{8},{9:F2},{10},{11},{12}",
                tag, scenes, threads, bodies, r.Index, cost, r.MaxFrameMs, r.SimSeconds, r.SlowFrames, r.MeanZ,
                r.BallsThrough, r.CubesThrough, r.ThroughOnGridPoint);
            TestContext.Progress.WriteLine(line);
            // several bench processes append to the same file at once: retry while another holds it
            for (int attempt = 0; !string.IsNullOrEmpty(outFile) && attempt < 50; attempt++)
            {
                try { File.AppendAllText(outFile, line + Environment.NewLine); break; }
                catch (IOException) { Thread.Sleep(20); }
            }
        }

        foreach (Result r in results)
            Assert.Less(r.MeanZ, 40f, "the bodies must have fallen into the bowl (region " + r.Index + ")");
    }

    private sealed class Result
    {
        public int Index;
        public double WorkMs;
        public double MaxFrameMs;
        public double SimSeconds;
        public int SlowFrames;
        public float MeanZ;
        public int BallsThrough;
        public int CubesThrough;
        public int ThroughOnGridPoint;
    }

    // BENCH_ENGINE: PhysX (default), ubODE or BulletSim. Each is started through its own OpenSim module, the way a
    // region starts it. ubODE and Bullet load lib64\ubode.dll / lib64\BulletSim.dll relative to the current folder.
    private static readonly string Engine = Environment.GetEnvironmentVariable("BENCH_ENGINE") ?? "PhysX";
    private static readonly object CreateLock = new object();

    private static PhysicsScene CreateEngine(Scene scene, int threads)
    {
        IConfigSource config = new IniConfigSource();
        IConfig startup = config.AddConfig("Startup");
        startup.Set("physics", Engine);
        bool bullet = Engine == "BulletSim";
        startup.Set("meshing", bullet ? "Meshmerizer" : "ubODEMeshmerizer");
        config.AddConfig("PhysX").Set("WorkerThreads", threads);
        config.AddConfig("BulletSim").Set("UseSeparatePhysicsThread", "false");  // time the step inside Simulate
        config.AddConfig("Mesh").Set("MeshFileCache", "false");  // ubODEMeshmerizer only turns on when [Mesh] exists

        INonSharedRegionModule mesher = bullet
            ? new OpenSim.Region.PhysicsModule.Meshing.Meshmerizer()
            : new ubMeshmerizer();
        mesher.Initialise(config);
        mesher.AddRegion(scene);
        mesher.RegionLoaded(scene);

        if (Engine == "PhysX")
        {
            PhysXTestGpu.Apply(config);
            var physx = new PhysXScene(scene, config, "PhysX", "bench");
            physx.RegionLoaded();
            return physx;
        }

        // BENCH_UBODE_DLL: load ubOde from another build (e.g. one without the process-wide SimulationLock)
        string ubodeDll = Environment.GetEnvironmentVariable("BENCH_UBODE_DLL");
        Type ubodeType = string.IsNullOrEmpty(ubodeDll)
            ? Type.GetType("OpenSim.Region.PhysicsModule.ubOde.ubOdeModule, OpenSim.Region.PhysicsModule.ubOde", true)
            : System.Runtime.Loader.AssemblyLoadContext.Default.LoadFromAssemblyPath(ubodeDll)
                .GetType("OpenSim.Region.PhysicsModule.ubOde.ubOdeModule", true);
        INonSharedRegionModule module = bullet
            ? new OpenSim.Region.PhysicsModule.BulletS.BSScene()
            : (INonSharedRegionModule)Activator.CreateInstance(ubodeType, true);
        module.Initialise(config);
        module.AddRegion(scene);
        module.RegionLoaded(scene);
        Assert.IsNotNull(scene.PhysicsScene, Engine + " did not register a physics scene");
        return scene.PhysicsScene;
    }

    private static Result RunOne(int index, int threads, int bodies, int seconds, Barrier ready)
    {
        RegionInfo info = new RegionInfo();
        info.RegionName = "Bench" + index;
        info.RegionSizeX = info.RegionSizeY = RegionSize;
        info.RegionSizeZ = Constants.RegionHeight;
        Scene scene = new Scene(info);

        // OpenSim starts regions one after another; ubODE's native init does not survive being run in parallel
        PhysicsScene physics;
        lock (CreateLock)
            physics = CreateEngine(scene, threads);
        try
        {

            // a round bowl, 21 m at the centre, rising toward the edges
            float[] heights = new float[RegionSize * RegionSize];
            for (int y = 0; y < RegionSize; y++)
                for (int x = 0; x < RegionSize; x++)
                {
                    float dx = x - 128f, dy = y - 128f;
                    heights[y * RegionSize + x] = 21f + 0.002f * (dx * dx + dy * dy);
                }
            physics.SetTerrain(heights);

            // half balls, half cubes, 0.5 m, on a 1.5 m grid above the middle, in layers when there are many
            var actors = new List<PhysicsActor>(bodies);
            int side = 32;
            for (int i = 0; i < bodies; i++)
            {
                int layer = i / (side * side);
                int cell = i % (side * side);
                var pos = new Vector3(128f - 24f + 1.5f * (cell % side), 128f - 24f + 1.5f * (cell / side), dropZ + 2f * layer);
                PrimitiveBaseShape shape = (i % 2 == 0) ? PrimitiveBaseShape.CreateSphere() : PrimitiveBaseShape.CreateBox();
                // BENCH_MESH=1: every other cube is a hollow box or a cylinder, which ubODE collides as a trimesh
                if (Env("BENCH_MESH", 0) == 1 && i % 2 == 1)
                {
                    if (i % 4 == 1)
                        shape.ProfileHollow = 20000;
                    else
                        shape = PrimitiveBaseShape.CreateCylinder();
                }
                PhysicsActor actor = physics.AddPrimShape("b/" + i, shape, pos, new Vector3(0.5f, 0.5f, 0.5f),
                    Quaternion.Identity, true, false, 0, (uint)(1000 + i));
                actor.Building = false;  // as SceneObjectPart does once a part is set up; ubODE holds a prim still until then
                actors.Add(actor);
            }

            var r = new Result { Index = index };
            var frame = new Stopwatch();
            var wall = Stopwatch.StartNew();
            ready.SignalAndWait();
            wall.Restart();
            Thread.Sleep((int)(FrameTime * 1000));

            while (wall.Elapsed.TotalSeconds < seconds)
            {
                frame.Restart();
                // Simulate returns the fraction of the requested time it stepped, 1.0 when keeping up
                r.SimSeconds += physics.Simulate(FrameTime) * FrameTime;
                frame.Stop();

                double ms = frame.Elapsed.TotalMilliseconds;
                r.WorkMs += ms;
                if (ms > r.MaxFrameMs) r.MaxFrameMs = ms;
                if (ms > FrameTime * 1000) r.SlowFrames++;

                int rest = (int)(FrameTime * 1000 - ms);
                if (rest > 0) Thread.Sleep(rest);
            }

            r.MeanZ = actors.Average(a => a.Position.Z);
            for (int i = 0; i < actors.Count; i++)
            {
                Vector3 p = actors[i].Position;
                int hx = Math.Clamp((int)p.X, 0, RegionSize - 1), hy = Math.Clamp((int)p.Y, 0, RegionSize - 1);
                if (p.Z < heights[hy * RegionSize + hx] - 0.5f)
                {
                    if (i % 2 == 0) r.BallsThrough++; else r.CubesThrough++;
                    int cell = i % (side * side);
                    bool onGridPoint = (cell % side) % 2 == 0 && (cell / side) % 2 == 0;  // dropped at whole metres in X and Y
                    if (onGridPoint) r.ThroughOnGridPoint++;
                    string dump = Environment.GetEnvironmentVariable("BENCH_DUMP");
                    if (!string.IsNullOrEmpty(dump))
                        File.AppendAllText(dump, string.Format(CultureInfo.InvariantCulture, "{0},{1},{2},{3:F2},{4:F2},{5:F2}\n",
                            i, cell % side, cell / side, p.X, p.Y, p.Z));
                }
            }
            foreach (PhysicsActor a in actors)
                physics.RemovePrim(a);
            return r;
        }
        finally
        {
            physics.Dispose();
        }
    }
}
