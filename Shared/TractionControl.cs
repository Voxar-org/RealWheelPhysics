using System.Collections.Generic;
using System.Reflection;
using System.Reflection.Emit;
using System.Runtime.CompilerServices;
using HarmonyLib;
using Havok;
using Sandbox;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using VRageMath;

namespace RealWheelPhysics
{
    // The game drives a wheel with an angular impulse every frame (MyMotorSuspension.Accelerate) and leaves the push on
    // the ground to Havok's tyre friction, which breaks on voxel ground. The drive goes through Traction.Drive instead.
    [HarmonyPatch(typeof(MyMotorSuspension), "Accelerate")]
    internal static class TractionControl
    {
        private static readonly MethodInfo ApplyAngularImpulse =
            AccessTools.Method(typeof(HkRigidBody), nameof(HkRigidBody.ApplyAngularImpulse), new[] { typeof(Vector3) });
        private static readonly MethodInfo ApplyDrive =
            AccessTools.Method(typeof(TractionControl), nameof(ApplyDriveImpulse));

        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            int replaced = 0;
            foreach (var code in instructions)
            {
                if (code.Calls(ApplyAngularImpulse))
                {
                    // stack: wheel body, impulse -> add the suspension and call ApplyDriveImpulse instead
                    yield return new CodeInstruction(OpCodes.Ldarg_0);
                    var call = new CodeInstruction(OpCodes.Call, ApplyDrive);
                    call.labels.AddRange(code.labels);
                    yield return call;
                    replaced++;
                    continue;
                }
                yield return code;
            }
            if (replaced != 2) // both drive directions in MyMotorSuspension.Accelerate
                throw new System.InvalidOperationException("Real Wheel Physics: Accelerate has " + replaced + " drive impulses, expected 2");
        }

        // cost measurement for tests, off by default (as WheelVoxelContactPatch.Measure): Stopwatch ticks of the drive
        internal static long DriveTicks, DriveCalls;

        internal static void ApplyDriveImpulse(HkRigidBody wheelBody, Vector3 impulse, MyMotorSuspension suspension)
        {
            if (!WheelVoxelContactPatch.Measure)
            {
                Drive(wheelBody, impulse, suspension);
                return;
            }
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            Drive(wheelBody, impulse, suspension);
            DriveTicks += System.Diagnostics.Stopwatch.GetTimestamp() - start;
            DriveCalls++;
        }

        private static void Drive(HkRigidBody wheelBody, Vector3 impulse, MyMotorSuspension suspension)
        {
            if (suspension.TopBlock is MyWheel wheel && WheelMode.WheelOf(wheel.CubeGrid) == wheel)
            {
                var state = WheelMode.StateOf(wheel);
                WheelMode.Seen(wheel, state);
                if (Settings.Enabled && AntiSpinSwitch.IsOn(suspension))
                {
                    Traction.Drive(state.Grip, MySandboxGame.Static.SimulationFrameCounter, wheelBody, impulse,
                        wheel.BlockDefinition.Size.X * wheel.CubeGrid.GridSizeHalf);
                    return;
                }
            }
            wheelBody.ApplyAngularImpulse(impulse);
        }
    }

    // The game's limit of 2 contact callbacks per point (1 in simplified simulation) is lifted as a suspension wheel
    // enters the world, before it touches anything (Traction.LiftCallbackLimit). The game's own handling still gets only
    // its own number of callbacks (WheelVoxelContactPatch). Wheels on rotors keep it: nothing reads their contacts.
    [HarmonyPatch(typeof(MyWheel), nameof(MyWheel.OnAddedToScene))]
    internal static class WheelCallbackPatch
    {
        private static void Postfix(MyWheel __instance)
        {
            WheelMode.Added(__instance);
            var body = __instance.CubeGrid.Physics?.RigidBody;
            if (body != null && Settings.Enabled && __instance.m_isSuspensionMounted)
                Traction.LiftCallbackLimit(body);
        }
    }

    [HarmonyPatch(typeof(MyWheel), nameof(MyWheel.OnRemovedFromScene))]
    internal static class WheelRemovedPatch
    {
        private static void Postfix(MyWheel __instance) => WheelMode.Removed(__instance);
    }

    // Most wheels are attached to their suspension after their grid's physics is built (pasting, loading), so their
    // shape is built as the game's; attaching or detaching brings shape and friction to the wheel's new place (WheelMode).
    [HarmonyPatch(typeof(MyWheel), nameof(MyWheel.Attach))]
    internal static class WheelAttachPatch
    {
        private static void Postfix(MyWheel __instance) => WheelMode.Changed(__instance);
    }

    [HarmonyPatch(typeof(MyWheel), nameof(MyWheel.Detach))]
    internal static class WheelDetachPatch
    {
        private static void Postfix(MyWheel __instance) => WheelMode.Changed(__instance);
    }
}
