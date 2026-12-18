using HarmonyLib;
using VRage.Plugins;

namespace WheelFriction
{
    public sealed class Plugin : IPlugin
    {
        private const string HarmonyId = "WheelFriction";
        private Harmony harmony;

        public void Init(object gameInstance)
        {
            harmony = new Harmony(HarmonyId);
            harmony.PatchAll(typeof(Plugin).Assembly);
        }

        public void Update() { }

        public void Dispose()
        {
            harmony?.UnpatchAll(HarmonyId);
            harmony = null;
        }
    }
}
