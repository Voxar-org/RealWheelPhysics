using System;
using System.Collections.Generic;
using System.Reflection.Emit;
using HarmonyLib;
using Sandbox.Game.Entities.Cube;

namespace RealWheelPhysics
{
    // The game narrows a wheel's steering with the vehicle's speed (MyMotorSuspension.Steer; maxSpeedRatio, s: speed
    // against the grid's top speed): its angle toward a tenth, and its rate to 0.2 + 0.8 x (1 - s)^3 of the full. With
    // Settings.FullSteering the angle narrows the game's way but only to half (AngleFloor) at top speed; the rate stays the
    // game's. Both come from one speed share in the game's code, (1 - s)^3: it is given as the angle's for the angle, and
    // the game's own again for the rate. Steering twice as fast at a standstill (the ratio's second read) stays.
    // Optional, so patched on its own (Startup): a game update that changes Steer turns off only this option.
    internal static class SteeringPatch
    {
        internal static void Apply(Harmony harmony)
        {
            try
            {
                harmony.Patch(AccessTools.Method(typeof(MyMotorSuspension), nameof(MyMotorSuspension.Steer)),
                    transpiler: new HarmonyMethod(typeof(SteeringPatch), nameof(Transpiler)));
            }
            catch (Exception ex)
            {
                VRage.Utils.MyLog.Default.WriteLineAndConsole(Startup.Name + ": full steering at speed not available: " + ex.Message);
            }
        }

        // the call's speed ratio, kept for the rate (Steer runs on the game thread)
        private static float speedRatio;

        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            var list = new List<CodeInstruction>(instructions);
            int ratio = list.FindIndex(i => i.opcode == OpCodes.Ldarg_2); // maxSpeedRatio, first read: 1 - maxSpeedRatio
            if (ratio < 0)
                throw new InvalidOperationException("MyMotorSuspension.Steer does not read its speed ratio");
            // the rate: 0.2f + 0.8f * num, num the speed share (1 - s)^3
            int rate = list.FindIndex(i => i.opcode == OpCodes.Ldc_R4 && i.operand is float f && f == 0.8f);
            if (rate < 0 || rate + 1 >= list.Count || !list[rate + 1].IsLdloc())
                throw new InvalidOperationException("MyMotorSuspension.Steer has no steering rate of 0.2 + 0.8 x its speed share");
            list.Insert(rate + 2, new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(SteeringPatch), nameof(RateShare))));
            list.Insert(ratio + 1, new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(SteeringPatch), nameof(AngleRatio))));
            return list;
        }

        private static bool On => Settings.Enabled && Settings.FullSteering;

        // the share of its max angle a wheel keeps at top speed with Settings.FullSteering; the game's: a tenth
        private const float AngleFloor = 0.5f, GameAngleFloor = 0.1f;

        // the speed ratio the game's angle is worked out from: one that gives Lerp(max, max / 10, 1 - share) the angle
        // Lerp(max, max x AngleFloor, 1 - (1 - s)^3)
        private static float AngleRatio(float maxSpeedRatio)
        {
            speedRatio = maxSpeedRatio;
            if (!On)
                return maxSpeedRatio;
            float still = 1f - Math.Max(0f, Math.Min(1f, maxSpeedRatio));
            float narrowing = (1f - still * still * still) * (1f - AngleFloor) / (1f - GameAngleFloor);
            return 1f - (float)Math.Pow(1f - narrowing, 1.0 / 3.0);
        }

        // the game's speed share for the rate: (1 - s)^3
        private static float RateShare(float share)
        {
            if (!On)
                return share;
            float still = 1f - speedRatio;
            return still * still * still;
        }
    }
}
