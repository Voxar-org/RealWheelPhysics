using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using HarmonyLib;
using Sandbox.Engine.Platform;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.World;
using Sandbox.ModAPI;

namespace RealWheelPhysics
{
    // The switch between the plugin's wheels and the game's own (Settings.Enabled). Every patch checks it, so new wheels
    // and new contacts follow it at once. What a wheel keeps from before is brought to the new mode here, a few wheels a
    // frame, the player's own vehicle first:
    // - its friction (MyMotorSuspension.PropagateFriction, run again: the game's 0-35 or the plugin's 0-1),
    // - its contact callback limit (the game's 2, 1 in simplified simulation, or lifted for the push),
    // - its collision shape (the game's sphere or the tyre sphere): the wheel's grid rebuilds its block shape
    //   (MyGridPhysics.AddDirtyBlock), which also replaces the contacts it has, and with them the friction the plugin set
    //   on them.
    internal static class WheelMode
    {
        // wheels brought to a new mode each frame: a shape rebuild each, cost unmeasured
        private const int PerFrame = 4;

        internal sealed class State
        {
            internal readonly Traction.Grip Grip = new Traction.Grip();
            internal volatile bool Listed;
            internal volatile bool OnIce; // its last ground was ice, for the size of its dust (DustPatch)
        }

        private static readonly ConditionalWeakTable<MyWheel, State> States = new ConditionalWeakTable<MyWheel, State>();

        private static readonly object Sync = new object();
        private static readonly RefreshList<MyWheel> Wheels = new RefreshList<MyWheel>();

        // wheel grids whose callback limit goes back to the game's once their rebuilt shape is in: the rebuild sets 1
        // for a grid of up to 5 blocks (MyGridPhysics.UpdateContactCallbackLimit), the wheel had 2 (MyWheel.OnAddedToScene)
        private static readonly HashSet<MyCubeGrid> RestoreLimit = new HashSet<MyCubeGrid>();

        private static readonly List<MyWheel> Batch = new List<MyWheel>();

        private static readonly AccessTools.FieldRef<MyGridPhysics, MyCubeGrid> GridField =
            AccessTools.FieldRefAccess<MyGridPhysics, MyCubeGrid>("m_grid");

        // a plain delegate: the game may have an older Harmony loaded than the one this is built against
        private static readonly Action<MyMotorSuspension> PropagateFriction = (Action<MyMotorSuspension>)Delegate.CreateDelegate(
            typeof(Action<MyMotorSuspension>), AccessTools.Method(typeof(MyMotorSuspension), "PropagateFriction"));

        internal static State StateOf(MyWheel wheel) => States.GetValue(wheel, _ => new State());

        internal static MyCubeGrid GridOf(MyGridPhysics physics) => GridField(physics);

        // the suspension-mounted wheel whose grid this is, or null
        internal static MyWheel WheelOf(MyCubeGrid grid)
        {
            if (grid == null || grid.BlocksCount != 1)
                return null;
            foreach (var block in grid.GetFatBlocks())
            {
                var wheel = block as MyWheel;
                return wheel != null && wheel.m_isSuspensionMounted ? wheel : null;
            }
            return null;
        }

        // a wheel entering the world: built in the current mode
        internal static void Added(MyWheel wheel)
        {
            var state = StateOf(wheel);
            lock (Sync)
            {
                state.Listed = true;
                Wheels.Add(wheel, isDone: true);
            }
        }

        internal static void Removed(MyWheel wheel)
        {
            var state = StateOf(wheel);
            lock (Sync)
            {
                state.Listed = false;
                Wheels.Remove(wheel);
                RestoreLimit.Remove(wheel.CubeGrid);
            }
        }

        // a wheel seen in a contact or a drive: one that entered the world before the plugin was loaded is brought to the
        // current mode too
        internal static void Seen(MyWheel wheel, State state)
        {
            if (state.Listed)
                return;
            lock (Sync)
            {
                if (state.Listed)
                    return;
                state.Listed = true;
                Wheels.Add(wheel, isDone: false);
            }
        }

        internal static void Set(bool enabled)
        {
            if (Settings.Enabled == enabled)
                return;
            Settings.Enabled = enabled;
            lock (Sync)
                Wheels.MarkAllWaiting();
            ApplyToControlledVehicle();
            string error = Settings.TrySave();
            if (Game.IsDedicated)
                return;
            MyAPIGateway.Utilities?.ShowNotification(enabled ? "Wheel physics: Real Wheel Physics" : "Wheel physics: game", 2000, "White");
            if (error != null)
                MyAPIGateway.Utilities?.ShowNotification("Wheel Friction settings not saved: " + error, 5000, "Red");
        }

        // the wheels of the vehicle the local player controls, in this frame
        private static void ApplyToControlledVehicle()
        {
            var grid = (MySession.Static?.ControlledEntity?.Entity as MyCubeBlock)?.CubeGrid;
            if (grid == null)
                return;
            foreach (var node in MyCubeGridGroups.Static.Mechanical.GetGroupNodes(grid))
            {
                var wheel = WheelOf(node);
                if (wheel == null)
                    continue;
                bool take;
                lock (Sync)
                    take = Wheels.MarkDone(wheel);
                if (take)
                    Apply(wheel);
            }
        }

        // each frame, on the game thread
        internal static void Update()
        {
            lock (Sync)
                Wheels.TakeWaiting(PerFrame, Batch);
            foreach (var wheel in Batch)
                Apply(wheel);
            Batch.Clear();
        }

        private static void Apply(MyWheel wheel)
        {
            if (wheel.Closed)
            {
                Removed(wheel);
                return;
            }
            var grid = wheel.CubeGrid;
            var physics = grid?.Physics;
            var body = physics?.RigidBody;
            if (body == null)
                return; // its shape, friction and limit are set when it gets physics
            if (wheel.Stator is MyMotorSuspension suspension && suspension.TopBlock == wheel)
                PropagateFriction(suspension); // the game's friction; PropagateFrictionPatch scales it in the plugin's mode
            SetCallbackLimit(wheel, physics, body);
            lock (Sync)
            {
                if (Settings.Enabled)
                    RestoreLimit.Remove(grid);
                else
                    RestoreLimit.Add(grid);
            }
            physics.AddDirtyBlock(wheel.SlimBlock);
        }

        private static void SetCallbackLimit(MyWheel wheel, MyGridPhysics physics, Havok.HkRigidBody body)
        {
            if (Settings.Enabled && wheel.m_isSuspensionMounted)
                Traction.LiftCallbackLimit(body);
            else
                SetGameCallbackLimit(physics, body);
        }

        // what MyWheel.OnAddedToScene gives every wheel, with its grid body's own callback delay
        private static void SetGameCallbackLimit(MyGridPhysics physics, Havok.HkRigidBody body)
        {
            body.CallbackLimit = MySession.Static.SimplifiedSimulation ? 1 : 2;
            body.ContactPointCallbackDelay = physics.ContactPointDelay;
        }

        // after the game sets a grid's callback limit (a new body, a shape rebuild, a change between static and dynamic)
        internal static void AfterGameCallbackLimit(MyGridPhysics physics)
        {
            var body = physics.RigidBody;
            var grid = GridOf(physics);
            if (body == null || grid == null)
                return;
            if (Settings.Enabled)
            {
                if (WheelOf(grid) != null)
                    Traction.LiftCallbackLimit(body);
                return;
            }
            bool restore;
            lock (Sync)
                restore = RestoreLimit.Remove(grid);
            if (restore)
                SetGameCallbackLimit(physics, body);
        }
    }
}
