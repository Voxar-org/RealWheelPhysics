using System;
using System.Reflection;
using System.Runtime.CompilerServices;
using HarmonyLib;
using VRage.Utils;

namespace RealWheelPhysics
{
    // What the client and the server plugin both do: load the settings, check what the patches look up in the game,
    // patch it, and bring wheels to the chosen mode each frame. A failure is logged and leaves the game unpatched.
    internal static class Startup
    {
        internal const string Name = "RealWheelPhysics";

        private static Harmony harmony;

        internal static bool Running => harmony != null;

        internal static void Init(Assembly plugin)
        {
            try
            {
                Settings.Load();
                WheelShape.VoxelMargin = Sandbox.Game.MyPerGameSettings.PhysicsConvexRadius;
                // looked up here rather than in a physics callback, where a missing game method would end the game
                RuntimeHelpers.RunClassConstructor(typeof(WheelMode).TypeHandle);
                RuntimeHelpers.RunClassConstructor(typeof(CharacterSupportPatch).TypeHandle);
                var patcher = new Harmony(Name);
                patcher.PatchAll(plugin);
                SteeringPatch.Apply(patcher);
                harmony = patcher;
                MyLog.Default.WriteLineAndConsole(Name + ": loaded");
            }
            catch (Exception ex)
            {
                MyLog.Default.WriteLineAndConsole(Name + ": not loaded, the game is left unchanged: " + ex);
                new Harmony(Name).UnpatchAll(Name);
            }
        }

        // each frame, on the game thread
        internal static void Update()
        {
            if (Running)
                WheelMode.Update();
        }

        // only this plugin's patches
        internal static void Dispose()
        {
            harmony?.UnpatchAll(Name);
            harmony = null;
        }
    }
}
