using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.Loader;

/// <summary>
/// Resolves OpenSim's assemblies (and everything they pull in) from OpenSim's bin folder,
/// so the tests do not have to copy it. The folder comes from the OPENSIM_BIN environment
/// variable, else from the OpenSimBin build property (see the .csproj).
/// </summary>
internal static class BinResolver
{
    internal static readonly string Bin = FindBin();

    private static string FindBin()
    {
        string bin = Environment.GetEnvironmentVariable("OPENSIM_BIN");
        if (string.IsNullOrEmpty(bin))
            bin = typeof(BinResolver).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
                .FirstOrDefault(a => a.Key == "OpenSimBin")?.Value ?? string.Empty;
        return Path.GetFullPath(bin);
    }

    [ModuleInitializer]
    internal static void Init()
    {
        // PHYSX_DLL tests a PhysX module built somewhere else (obj\, say) while bin keeps the one in use.
        string physx = Environment.GetEnvironmentVariable("PHYSX_DLL");
        AssemblyLoadContext.Default.Resolving += (ctx, name) =>
        {
            if (name.Name == "OpenSim.Region.PhysicsModule.PhysX" && !string.IsNullOrEmpty(physx) && File.Exists(physx))
                return ctx.LoadFromAssemblyPath(Path.GetFullPath(physx));
            string path = Path.Combine(Bin, name.Name + ".dll");
            return File.Exists(path) ? ctx.LoadFromAssemblyPath(path) : null;
        };
    }
}
