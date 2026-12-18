using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Reflection;
using System.Reflection.Emit;
using HarmonyLib;
using Havok;
using Sandbox;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using VRageMath;

namespace WheelFriction
{
    // Anti-spin: the game drives a wheel with an angular impulse every frame (MyMotorSuspension.Accelerate) that is far
    // stronger than a rubber tyre can put on the ground, so the wheel spins. This limits each drive impulse to what the
    // ground took from the wheel in the frame before plus the allowed slip, and leaves smaller impulses alone.
    [HarmonyPatch(typeof(MyMotorSuspension), "Accelerate")]
    internal static class TractionControl
    {
        // slip the tyre may keep: a share of the ground speed (tyres grip best at 10-20 % slip), and a floor so a
        // standing rover can start rolling
        internal const float AllowedSlipRatio = 0.15f;
        internal const float MinimumAllowedSlip = 0.5f; // m/s at the contact point

        // switch for tests (A/B through reflection)
        internal static bool Enabled = true;

        // why the last calls did or did not cut the drive (read through reflection while testing)
        internal static long Calls, NoGround, NoNormal, SideWays, NoSlip, WithinSlip, Cut;
        internal static float LastSlip, LastAllowed, LastScale, LastHold;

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
                throw new System.InvalidOperationException("WheelFriction: Accelerate has " + replaced + " drive impulses, expected 2");
        }

        internal static void ApplyDriveImpulse(HkRigidBody wheelBody, Vector3 impulse, MyMotorSuspension suspension)
        {
            var state = States.GetValue(suspension, _ => new DriveState());
            Vector3 spin = wheelBody.AngularVelocity;
            if (Enabled)
            {
                Calls++;
                impulse *= LastScale = DriveScale(wheelBody, impulse, suspension, state, spin);
            }
            wheelBody.ApplyAngularImpulse(impulse);
            state.Frame = MySandboxGame.Static.SimulationFrameCounter;
            state.Spin = spin;
            state.Impulse = impulse;
        }

        // the wheel's spin and drive impulse at its last drive, to see what the ground took in the frame between
        private sealed class DriveState { public ulong Frame; public Vector3 Spin; public Vector3 Impulse; }
        private static readonly ConditionalWeakTable<MyMotorSuspension, DriveState> States = new ConditionalWeakTable<MyMotorSuspension, DriveState>();

        private static float DriveScale(HkRigidBody wheelBody, Vector3 impulse, MyMotorSuspension suspension, DriveState state, Vector3 spin)
        {
            var wheel = suspension.TopBlock as MyWheel;
            if (wheel == null || !wheel.IsConsideredInContactWithStaticSurface)
            {
                NoGround++;
                return 1f; // in the air or on a moving grid: nothing to measure slip against
            }
            float length = impulse.Length();
            Vector3 normal = wheel.LastUsedGroundNormal;
            var chassis = suspension.CubeGrid.Physics;
            var wheelPhysics = wheel.CubeGrid.Physics;
            if (length < 1e-6f || normal.LengthSquared() < 0.25f || chassis == null || wheelPhysics == null)
            {
                NoNormal++;
                return 1f;
            }
            normal.Normalize();
            // MyWheel collects the contact normals in either direction (checked in game: pointing into the ground);
            // the ground is on the far side of the wheel from the vehicle's centre of mass
            Vector3 towardVehicle = (Vector3)(chassis.CenterOfMassWorld - wheelPhysics.CenterOfMassWorld);
            if (Vector3.Dot(normal, towardVehicle) < 0f)
                normal = -normal;
            Vector3 axle = impulse / length;
            Vector3 rolling = Vector3.Cross(axle, normal);
            float rollingLength = rolling.Length();
            if (rollingLength < 0.1f)
            {
                SideWays++;
                return 1f; // axle almost along the ground normal: the wheel lies on its side
            }
            rolling /= rollingLength;

            // velocity of the tyre's contact point; the ground (voxels, static grids) does not move
            float radius = wheel.BlockDefinition.Size.X * wheel.CubeGrid.GridSizeHalf;
            Vector3 contactVelocity = wheelBody.LinearVelocity + Vector3.Cross(spin, -normal * radius);
            // an angular impulse along the axle moves the contact point along -(axle x normal) = -rolling
            float slip = -Vector3.Dot(contactVelocity, rolling);
            LastSlip = slip;
            float groundSpeed = System.Math.Abs(Vector3.Dot(wheelBody.LinearVelocity, rolling));
            float allowed = LastAllowed = System.Math.Max(MinimumAllowedSlip, AllowedSlipRatio * groundSpeed);

            // An impulse along the axle changes the spin by impulse x the inverse inertia about the axle (the drive turns
            // the wheel about the wheel body's own up axis, MyMotorSuspension.Accelerate, and the inertia tensor is in
            // the body's frame), and the contact slip by that x radius: for a Wallaroo wheel one frame of the game's drive
            // is about 6.7 m/s of slip.
            float inverseInertia = wheelBody.InverseInertiaTensor.M22;
            if (inverseInertia <= 0f)
            {
                NoSlip++;
                return 1f;
            }

            // While a wheel is driven only the drive and the ground turn it about its axle: the suspension frees the axle
            // and disables its axle friction while driving (MyMotorSuspension.UpdatePropulsion), gravity acts at the
            // wheel's centre and MyWheel's steering help pushes the vehicle. So what the ground took from the wheel in
            // the last frame is the drive given minus the spin it added. While the tyre slips that is all the ground
            // can hold; drive more and the wheel spins up.
            float groundImpulse = 0f;
            if (state.Frame + 1 == MySandboxGame.Static.SimulationFrameCounter)
                groundImpulse = System.Math.Max(0f, Vector3.Dot(state.Impulse, axle) - Vector3.Dot(spin - state.Spin, axle) / inverseInertia);
            LastHold = groundImpulse;

            // drive: what the ground takes, plus what brings the slip to the allowed slip (minus what it slips beyond it)
            float maxImpulse = groundImpulse + (allowed - slip) / (inverseInertia * radius);
            if (maxImpulse >= length)
            {
                WithinSlip++;
                return 1f;
            }
            Cut++;
            return maxImpulse <= 0f ? 0f : maxImpulse / length;
        }
    }
}
