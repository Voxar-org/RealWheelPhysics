using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using System.Threading;
using System;
using HarmonyLib;
using Havok;
using Sandbox.Engine.Physics;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game;
using Sandbox.Game.Entities;
using Sandbox.Game.Utils;
using Sandbox.Game.World;
using Sandbox;
using VRage.Game.Entity;
using VRage.Game.Models;
using VRage.Utils;
using VRageMath;

namespace RealWheelPhysics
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
            if (!Settings.Enabled || !(__instance.TopBlock is MyWheel wheel))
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

        // cost measurement for tests, off by default: set Measure through reflection, read the counters, Stopwatch ticks
        internal static bool Measure = false;
        internal static long Ticks;
        internal static long Calls;

        // The game limits a wheel's contact callbacks to 2 per contact point, 1 in simplified simulation
        // (MyWheel.OnAddedToScene); the push (Traction) needs a lasting contact's readings, so WheelCallbackPatch lifts it.
        // The game's own handling (MyWheel.ContactPointCallback: smoke and dust particles, trails, their sync to clients;
        // MyGridPhysics: sounds, damage) still gets only the first 2 callbacks of each point: counted in these bits of
        // the point's UserData.
        private const uint GameCallbackShift = 9;
        private const uint GameCallbackMask = 0x3u << (int)GameCallbackShift; // 0x200, 0x400


        private static bool Prefix(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            if (!Measure)
                return Apply(__instance, ref value);
            long start = Stopwatch.GetTimestamp();
            bool runGame = Apply(__instance, ref value);
            Interlocked.Add(ref Ticks, Stopwatch.GetTimestamp() - start);
            Interlocked.Increment(ref Calls);
            return runGame;
        }

        // Rubber x surface on every point of a wheel's pair with voxels or blocks: the surface is the voxel material's
        // friction or a block's (Settings: the player's values, else the game's for voxels and 1 for blocks).
        // MyWheel.ContactPointCallback gives a wheel on an armor block its friction x 0.07: on the game's 0-35 scale up
        // to 2.45, on rubber's 0-1 here 0.07, like ice; this replaces it.
        private static void Postfix(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            if (!Settings.Enabled)
                return;
            var grid = WheelMode.GridOf(__instance);
            var wheel = WheelMode.WheelOf(grid);
            if (wheel == null)
                return;
            var other = value.GetOtherEntity(grid) as MyEntity;
            float friction;
            if (other is MyVoxelBase)
            {
                // rubber x ground; the ground material read at this callback's point: the points lie in one tyre patch
                var material = new MyGridContactInfo(ref value, grid, other).VoxelSurfaceMaterial;
                friction = wheel.Friction * (material == null ? 1f : Settings.MaterialFriction(material.Id.SubtypeName, material.Friction));
            }
            else if (other is MyCubeGrid)
                friction = wheel.Friction * Settings.BlockFriction;
            else
                return;
            // every point of the pair, after the game's own handling (it sets only this callback's point, the 0.07 on
            // armor among it), and at every callback, so a changed setting reaches lasting contacts too.
            // MyGridPhysics.RigidBody_CollisionAddedCallbackClient walks a pair's points the same way.
            var pair = value.Base;
            int count = pair.NrContactPoints;
            for (int i = 0; i < count; i++)
            {
                var point = pair.GetContactPointPropertiesAt(i);
                point.Friction = friction;
            }
        }

        // returns whether the game handles this callback too
        private static bool Apply(MyGridPhysics physics, ref HkContactPointEvent value)
        {
            var grid = WheelMode.GridOf(physics);
            var wheel = WheelMode.WheelOf(grid);
            if (wheel == null)
                return true;
            var state = WheelMode.StateOf(wheel);
            WheelMode.Seen(wheel, state);
            if (!Settings.Enabled)
                return true; // the game's own handling of every callback its limit lets through
            bool runGame = CountGameCallback(value.ContactProperties);
            var other = value.GetOtherEntity(grid) as MyEntity;
            bool voxel = other is MyVoxelBase;
            if (!voxel && !(other is MyCubeGrid otherGrid && otherGrid.IsStatic))
                return runGame;

            var pair = value.Base;
            // what the tyre held against this ground in the last solve, and its rolling radius, for its push (Traction)
            var grip = state.Grip;
            ulong frame = MySandboxGame.Static.SimulationFrameCounter;
            Traction.AddContacts(grip, frame, pair, other);
            var body = grid.Physics?.RigidBody;
            if (body != null)
            {
                var contact = value.ContactPoint;
                Traction.AddContactPoint(grip, frame, body.CenterOfMassWorld, contact.Position, contact.Normal, value.ContactProperties.ImpulseApplied);
            }
            return runGame;
        }

        // counts this callback of its contact point for the game; false past the game's own limit
        private static bool CountGameCallback(HkContactPointProperties point)
        {
            uint flags = point.UserData.AsUint;
            uint count = (flags & GameCallbackMask) >> (int)GameCallbackShift;
            if (count >= (MySession.Static.SimplifiedSimulation ? 1u : 2u)) // MyWheel.OnAddedToScene
                return false;
            point.UserData = HkContactUserData.UInt((flags & ~GameCallbackMask) | ((count + 1) << (int)GameCallbackShift));
            return true;
        }
    }

    // Wheels on ice raise no dust. The game gives the Wheel material WheelDust_Snow on Ice (MaterialProperties.sbc,
    // contact type Start), the snow dust; bare ice has nothing loose to throw up. MyWheel.ContactPointCallback asks
    // for that effect at each new contact, so a rover on ice smokes all the time.
    [HarmonyPatch(typeof(MyMaterialPropertiesHelper), nameof(MyMaterialPropertiesHelper.GetCollisionEffect))]
    internal static class IceDustPatch
    {
        private static readonly MyStringHash Wheel = MyStringHash.GetOrCompute("Wheel");
        private static readonly MyStringHash Ice = MyStringHash.GetOrCompute("Ice");

        private static void Postfix(MyStringId type, MyStringHash materialType1, MyStringHash materialType2, ref string __result)
        {
            if (Settings.Enabled && type == MyMaterialPropertiesHelper.CollisionType.Start && materialType1 == Wheel && materialType2 == Ice)
                __result = null;
        }
    }

    // A suspension wheel collides as its model's sphere (or a sphere moved along the axle), smaller than its tyre and
    // inboard of it (WheelShape). In the vehicle's physics shape it gets a sphere fitted to the tyre instead: the tyre
    // read from the model's vertices (the outermost ring about the axle, the model's Y). The model's own collision
    // stays, for what the game checks with it (MyMotorSuspension: whether a new wheel fits).
    [HarmonyPatch]
    internal static class TyreSpherePatch
    {
        // the tyre: vertices at least this share of the outermost radius
        private const float TyreShare = 0.9f;

        private static readonly Dictionary<string, HkShape[]> Tyres = new Dictionary<string, HkShape[]>();

        private static MethodBase TargetMethod() =>
            AccessTools.Method(AccessTools.TypeByName("Sandbox.Game.Entities.Cube.MyCubeBlockCollector"), "AddShapesCustom");

        private static void Prefix(MySlimBlock block, ref HkShape[] shapes)
        {
            if (!Settings.Enabled || !(block.FatBlock is MyWheel) || shapes == null || shapes.Length != 1 || !IsSphere(shapes[0]))
                return;
            string model = block.BlockDefinition.Model;
            HkShape[] tyre;
            lock (Tyres)
            {
                if (!Tyres.TryGetValue(model, out tyre))
                    Tyres[model] = tyre = Fit(model);
            }
            if (tyre != null)
                shapes = tyre;
        }

        private static bool IsSphere(HkShape shape)
        {
            if (shape.ShapeType == HkShapeType.Sphere)
                return true;
            return shape.ShapeType == HkShapeType.ConvexTranslate && ((HkShape)((HkConvexTranslateShape)shape).ChildShape).ShapeType == HkShapeType.Sphere;
        }

        private static HkShape[] Fit(string modelAsset)
        {
            var model = MyModels.GetModelOnlyData(modelAsset);
            int count = model?.GetVerticesCount() ?? 0;
            if (count == 0)
                return null; // the model's own collision stays
            float radius = 0f;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                radius = Math.Max(radius, (float)Math.Sqrt(v.X * v.X + v.Z * v.Z));
            }
            float min = float.MaxValue, max = float.MinValue;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                if ((float)Math.Sqrt(v.X * v.X + v.Z * v.Z) < TyreShare * radius)
                    continue;
                min = Math.Min(min, v.Y);
                max = Math.Max(max, v.Y);
            }
            // voxel ground collides PhysicsConvexRadius (5 cm) above the surface drawn (MyVoxelPhysicsBody builds it from the
            // rendered vertices with that convex radius): the tyre that small, it touches the ground it is drawn on
            float onVoxels = radius - MyPerGameSettings.PhysicsConvexRadius;
            return onVoxels > 0f && max > min ? new[] { WheelShape.TyreSphere(onVoxels, min, max) } : null;
        }
    }

    // The game sets a grid's contact callback limit again when its body is made, its shape rebuilt or it turns static or
    // dynamic (MyGridPhysics.UpdateContactCallbackLimit): 1 for a grid of up to 5 blocks, so for a wheel. WheelMode puts
    // a wheel's own limit back after it.
    [HarmonyPatch(typeof(MyGridPhysics), "UpdateContactCallbackLimit")]
    internal static class CallbackLimitPatch
    {
        private static void Postfix(MyGridPhysics __instance) => WheelMode.AfterGameCallbackLimit(__instance);
    }
}
