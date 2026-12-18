using System;
using System.Diagnostics;
using System.Threading;
using HarmonyLib;
using Havok;
using Sandbox.Engine.Physics;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using VRage.Game.Entity;

namespace WheelFriction
{
    // A wheel is rubber: its friction against a surface is rubber x surface, and only the surface changes.
    // The game makes the wheel's own factor 0.087-35 (MyMotorSuspension.PropagateFriction), so a wheel at friction 0.8
    // grips ice (0.15) with about 5 and rock (1.0) with about 34; a sliding tyre then stops dead and trips the vehicle.
    // These patches keep the suspension's friction curve but scale it to 0-1, and give every wheel-voxel contact
    // wheel x surface material, including the slow contacts the game leaves at Havok's mix of the two bodies.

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

        // the game handles contacts at or above this separating speed itself (MyGridPhysics.RigidBody_ContactPointCallbackImpl)
        private const float GameHandledSeparatingVelocity = 0.3f;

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
            if (Math.Abs(value.SeparatingVelocity) >= GameHandledSeparatingVelocity)
                return false;
            var props = value.ContactProperties;
            uint flags = props.UserData.AsUint;
            if ((flags & FrictionSetFlag) != 0)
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
            if (!(other is MyVoxelBase))
                return false;
            var info = new MyGridContactInfo(ref value, grid, other);
            var material = info.VoxelSurfaceMaterial;
            props.Friction = wheel.Friction * (material?.Friction ?? 1f);
            props.UserData = HkContactUserData.UInt(flags | FrictionSetFlag);
            return true;
        }
    }
}
