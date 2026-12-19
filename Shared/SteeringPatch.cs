using System;
using System.Collections.Generic;
using System.Reflection.Emit;
using HarmonyLib;
using Sandbox.Game.Entities.Cube;

namespace RealWheelPhysics
{
    // The game narrows a wheel's steering with the vehicle's speed (MyMotorSuspension.Steer; maxSpeedRatio, s: speed
    // against the grid's top speed): its angle toward a tenth, and its rate to 0.2 + 0.8 x (1 - s)^3 of the full. With
    // Settings.FullSteering the angle stays whole; the rate stays the game's. Both come from one speed share in the game's
    // code: it is given as a standing vehicle's for the angle, and the game's own again for the rate. Steering twice as fast at a standstill (the ratio's second read) stays.
    [HarmonyPatch(typeof(MyMotorSuspension), nameof(MyMotorSuspension.Steer))]
    internal static class SteeringPatch
    {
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

        private static float AngleRatio(float maxSpeedRatio)
        {
            speedRatio = maxSpeedRatio;
            return On ? 0f : maxSpeedRatio;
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
