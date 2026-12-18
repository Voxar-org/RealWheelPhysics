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
    // The game drives a wheel with an angular impulse every frame (MyMotorSuspension.Accelerate) and leaves the push on
    // the ground to Havok's tyre friction, which breaks on voxel ground. On the ground, the drive is turned into the
    // tyre's push here (Traction); in the air the game's drive stays.
    [HarmonyPatch(typeof(MyMotorSuspension), "Accelerate")]
    internal static class TractionControl
    {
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
        private static readonly ConditionalWeakTable<MyWheel, Traction.Grip> Grips = new ConditionalWeakTable<MyWheel, Traction.Grip>();

        // which way the drives went (read through reflection while testing)
        internal static long Pushed, NoHeld, NoRadius, NoNormal, NoInertia;
        internal static float LastHeld, LastRadius;

        internal static Traction.Grip GripOf(MyWheel wheel) => Grips.GetValue(wheel, _ => new Traction.Grip());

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
            if (suspension.TopBlock is MyWheel wheel)
            {
                // the readings need the contact callbacks of a lasting contact: MyWheel.OnAddedToScene limits them to 2
                // per contact (a resting or rolling tyre then goes silent, TractionTests); every CallbackDelay frames
                // instead keeps their cost down
                if (wheelBody.CallbackLimit != 0)
                {
                    wheelBody.CallbackLimit = 0;
                    wheelBody.ContactPointCallbackDelay = Traction.CallbackDelay;
                }
                var grip = GripOf(wheel);
                ulong frame = MySandboxGame.Static.SimulationFrameCounter;
                float held = Traction.Held(grip, frame);
                float radius = Traction.Radius(grip);
                float length = impulse.Length();
                LastHeld = held;
                LastRadius = radius;
                if (float.IsNaN(held)) NoHeld++;
                else if (float.IsNaN(radius)) NoRadius++;
                else if (!GroundNormal(wheel, suspension, out _)) NoNormal++;
                if (!float.IsNaN(held) && !float.IsNaN(radius) && length > 0f && GroundNormal(wheel, suspension, out Vector3 normal))
                {
                    float inertia = Traction.AxleInertia(wheelBody, impulse / length);
                    if (float.IsNaN(inertia)) NoInertia++;
                    if (!float.IsNaN(inertia))
                    {
                        Pushed++;
                        Traction.Push(grip, frame, impulse, normal, radius, held, inertia,
                            wheelBody.LinearVelocity, wheelBody.AngularVelocity, out Vector3 linear, out Vector3 angular);
                        wheelBody.ApplyLinearImpulse(linear);
                        wheelBody.ApplyAngularImpulse(angular);
                        return;
                    }
                }
            }
            wheelBody.ApplyAngularImpulse(impulse);
        }
    }
}
