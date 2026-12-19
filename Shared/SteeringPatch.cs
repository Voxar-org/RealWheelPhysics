using System;
using System.Collections.Generic;
using System.Reflection.Emit;
using HarmonyLib;
using Sandbox.Game.Entities.Cube;

namespace RealWheelPhysics
{
    // The game narrows a wheel's steering with the vehicle's speed (MyMotorSuspension.Steer, maxSpeedRatio: speed against
    // the grid's top speed): toward a tenth of its angle, and slower, near top speed. With Settings.FullSteering the angle
    // and the rate see a standing vehicle; steering twice as fast at a standstill (the ratio's second use) stays.
    [HarmonyPatch(typeof(MyMotorSuspension), nameof(MyMotorSuspension.Steer))]
    internal static class SteeringPatch
    {
        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            bool done = false;
            foreach (var instruction in instructions)
            {
                yield return instruction;
                if (!done && instruction.opcode == OpCodes.Ldarg_2) // maxSpeedRatio, first read: 1 - maxSpeedRatio
                {
                    done = true;
                    yield return new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(SteeringPatch), nameof(Ratio)));
                }
            }
            if (!done)
                throw new InvalidOperationException("MyMotorSuspension.Steer does not read its speed ratio");
        }

        private static float Ratio(float maxSpeedRatio) => Settings.Enabled && Settings.FullSteering ? 0f : maxSpeedRatio;
    }
}
