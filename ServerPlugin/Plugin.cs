using VRage.Plugins;
// the assembly version when Magnetar compiles the plugin (it ignores the project file); keep it equal to Version.Build.props
#if !LOCAL_BUILD
using System.Reflection;

[assembly: AssemblyVersion("1.0.0.0")]
[assembly: AssemblyFileVersion("1.0.0.0")]
#endif

namespace RealWheelPhysics.Server
{
    // The dedicated server's plugin: the shared wheel physics. The server simulates every vehicle, so in multiplayer it
    // needs the plugin as much as the players do. Its settings are the file Storage/RealWheelPhysics.cfg in the
    // server's user data, written in the same format the client's settings window saves.
    // ReSharper disable once UnusedType.Global
    public sealed class Plugin : IPlugin
    {
        public void Init(object gameInstance) => Startup.Init(typeof(Plugin).Assembly);

        public void Update()
        {
            if (Sandbox.Game.World.MySession.Static != null)
                Startup.Update();
        }

        public void Dispose() => Startup.Dispose();
    }
}
