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

namespace WheelFriction
{
    // Anti-spin: the game drives a wheel with an angular impulse every frame (MyMotorSuspension.Accelerate) far stronger
    // than a rubber tyre can put on the ground, so the wheel spins. Each drive is limited to what the tyre's ground
    // contacts held in the last solve (DriveLimiter).
    [HarmonyPatch(typeof(MyMotorSuspension), "Accelerate")]
    internal static class TractionControl
    {
        // switch for tests (A/B through reflection)
        internal static bool Enabled = true;

        // why the last calls did or did not cut the drive (read through reflection while testing)
        internal static long Calls, NoGrip, Cut;
        internal static float LastMaxDrive, LastScale, LastSlip;

        // the ground normal under the wheel, pointing toward its vehicle
        private static bool GroundNormal(MyWheel wheel, MyMotorSuspension suspension, out Vector3 normal)
        {
            normal = wheel.LastUsedGroundNormal;
            var chassis = suspension.CubeGrid.Physics;
            var wheelPhysics = wheel.CubeGrid.Physics;
            if (normal.LengthSquared() < 0.25f || chassis == null || wheelPhysics == null)
                return false;
            normal.Normalize();
            // MyWheel collects the contact normals in either direction (checked in game: pointing into the ground);
            // the ground is on the far side of the wheel from the vehicle's centre of mass
            Vector3 towardVehicle = (Vector3)(chassis.CenterOfMassWorld - wheelPhysics.CenterOfMassWorld);
            if (Vector3.Dot(normal, towardVehicle) < 0f)
                normal = -normal;
            return true;
        }

        private static readonly MethodInfo ApplyAngularImpulse =
            AccessTools.Method(typeof(HkRigidBody), nameof(HkRigidBody.ApplyAngularImpulse), new[] { typeof(Vector3) });
        private static readonly MethodInfo ApplyDrive =
            AccessTools.Method(typeof(TractionControl), nameof(ApplyDriveImpulse));

        // what each wheel's ground contacts held, filled by WheelVoxelContactPatch from the contact callbacks
        private static readonly ConditionalWeakTable<MyWheel, DriveLimiter.Grip> Grips = new ConditionalWeakTable<MyWheel, DriveLimiter.Grip>();

        internal static DriveLimiter.Grip GripOf(MyWheel wheel) => Grips.GetValue(wheel, _ => new DriveLimiter.Grip());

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
            if (Enabled && suspension.TopBlock is MyWheel wheel)
            {
                Calls++;
                // the readings need the contact callbacks of a lasting contact: MyWheel.OnAddedToScene limits them to 2
                // per contact (a resting or rolling tyre then goes silent, DriveLimiterTests); every CallbackDelay frames
                // instead keeps their cost down
                if (wheelBody.CallbackLimit != 0)
                {
                    wheelBody.CallbackLimit = 0;
                    wheelBody.ContactPointCallbackDelay = DriveLimiter.CallbackDelay;
                }
                // the drive turns the wheel about its axle; the tyre's lever is its radius
                float radius = wheel.BlockDefinition.Size.X * wheel.CubeGrid.GridSizeHalf;
                float maxDrive = LastMaxDrive = DriveLimiter.MaxDrive(GripOf(wheel), MySandboxGame.Static.SimulationFrameCounter, radius);
                if (float.IsNaN(maxDrive))
                    NoGrip++; // no recent ground contact: only the spin guard limits the drive
                float length = impulse.Length();
                float slip = 0f, groundSpeed = 0f;
                if (length > 0f && GroundNormal(wheel, suspension, out Vector3 normal))
                    slip = LastSlip = DriveLimiter.Slip(wheelBody, impulse / length, normal, radius, out groundSpeed);
                float scale = LastScale = DriveLimiter.Scale(length, maxDrive, slip, groundSpeed);
                if (scale < 1f)
                    Cut++;
                impulse *= scale;
            }
            wheelBody.ApplyAngularImpulse(impulse);
        }
    }
}
