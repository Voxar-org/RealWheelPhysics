using System;
using System.Diagnostics;
using System.Threading;
using HarmonyLib;
using Havok;
using Sandbox;
using Sandbox.Engine.Physics;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using VRage.Game.Entity;
using VRageMath;

namespace WheelFriction
{
    // A wheel is rubber: its friction against a surface is rubber x surface, and only the surface changes.
    // The game makes the wheel's own factor 0.087-35 (MyMotorSuspension.PropagateFriction), so a wheel at friction 0.8
    // grips ice (0.15) with about 5 and rock (1.0) with about 34; a sliding tyre then stops dead and trips the vehicle.
    // These patches keep the suspension's friction curve but scale it to 0-1, and give every wheel-voxel contact point
    // wheel x surface material, including the ones the game never handles and leaves at Havok's mix of the two bodies.

    [HarmonyPatch(typeof(MyMotorSuspension), "PropagateFriction")]
    internal static class PropagateFrictionPatch
    {
        // MyMotorSuspension.PropagateFriction: 35 * (tanh(6f - 3) / 2 + 0.5), doubled while braking
        internal const float GameWheelFrictionScale = 35f;

        private static void Postfix(MyMotorSuspension __instance)
        {
            if (!(__instance.TopBlock is MyWheel wheel))
                return; // the game retries later (m_updateFrictionNeeded), and this postfix runs again then
            wheel.Friction /= GameWheelFrictionScale;
            var body = wheel.CubeGrid.Physics?.RigidBody;
            if (body != null)
                body.Friction = wheel.Friction;
        }
    }

    [HarmonyPatch(typeof(MyGridPhysics), "RigidBody_ContactPointCallbackImpl")]
    internal static class WheelVoxelContactPatch
    {
        // free bit in the contact's UserData next to MyGridContactInfo.ContactFlags (0x1, 0x8-0x80): friction already set
        private const uint FrictionSetFlag = 0x100;

        private static readonly AccessTools.FieldRef<MyGridPhysics, MyCubeGrid> GridField =
            AccessTools.FieldRefAccess<MyGridPhysics, MyCubeGrid>("m_grid");

        // cost measurement for tests, off by default: set Measure through reflection, read the counters, Stopwatch ticks
        internal static bool Measure = false;
        internal static long Ticks;
        internal static long Calls;
        internal static long Applied;

        private static void Prefix(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            if (!Measure)
            {
                Apply(__instance, ref value);
                return;
            }
            long start = Stopwatch.GetTimestamp();
            bool applied = Apply(__instance, ref value);
            Interlocked.Add(ref Ticks, Stopwatch.GetTimestamp() - start);
            Interlocked.Increment(ref Calls);
            if (applied)
                Interlocked.Increment(ref Applied);
        }

        private static bool Apply(MyGridPhysics physics, ref HkContactPointEvent value)
        {
            var grid = GridField(physics);
            if (grid == null || grid.BlocksCount != 1)
                return false;
            MyWheel wheel = null;
            foreach (var block in grid.GetFatBlocks())
            {
                wheel = block as MyWheel;
                break;
            }
            if (wheel == null || !wheel.m_isSuspensionMounted)
                return false;
            var other = value.GetOtherEntity(grid) as MyEntity;
            bool voxel = other is MyVoxelBase;
            if (!voxel && !(other is MyCubeGrid otherGrid && otherGrid.IsStatic))
                return false;

            bool applied = false;
            var pair = value.Base;
            if (voxel)
            {
                // Rubber x ground on every point of the pair, from any of its callbacks: a pair can have more points
                // than the wheel gets callbacks (CallbackLimit 2, MyWheel.OnAddedToScene), and the game sets only the
                // callback's own point. MyGridPhysics.RigidBody_CollisionAddedCallbackClient walks the points the same
                // way. The ground material is read at this callback's point: the points lie in one tyre patch.
                int count = pair.NrContactPoints;
                float friction = float.NaN;
                for (int i = 0; i < count; i++)
                {
                    var point = pair.GetContactPointPropertiesAt(i);
                    uint flags = point.UserData.AsUint;
                    if ((flags & FrictionSetFlag) != 0)
                        continue;
                    if (float.IsNaN(friction))
                        friction = wheel.Friction * (new MyGridContactInfo(ref value, grid, other).VoxelSurfaceMaterial?.Friction ?? 1f);
                    point.Friction = friction;
                    point.UserData = HkContactUserData.UInt(flags | FrictionSetFlag);
                    applied = true;
                }
            }
            // what the tyre held against this ground in the last solve, and its rolling radius, for its push (Traction)
            var grip = TractionControl.GripOf(wheel);
            ulong frame = MySandboxGame.Static.SimulationFrameCounter;
            Traction.AddContacts(grip, frame, pair, other);
            var body = grid.Physics?.RigidBody;
            if (body != null)
            {
                var contact = value.ContactPoint;
                Traction.AddRadius(grip, frame, System.Math.Abs(Vector3.Dot(body.CenterOfMassWorld - contact.Position, contact.Normal)));
            }
            return applied;
        }
    }
}
