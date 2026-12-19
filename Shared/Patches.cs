using System.Collections.Generic;
using System.Reflection;
using System.Threading;
using System;
using HarmonyLib;
using Havok;
using VRage.Game;
using Sandbox.Engine.Physics;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.Entities;
using Sandbox.Game.World;
using Sandbox;
using VRage.Game.Entity;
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

        // the game has just set the wheel's friction on its own 0-35 scale
        private static void Postfix(MyMotorSuspension __instance)
        {
            if (!(__instance.TopBlock is MyWheel wheel))
                return; // the game retries later (m_updateFrictionNeeded), and this postfix runs again then
            bool scale = Settings.Enabled && WheelMode.WheelOf(wheel.CubeGrid) == wheel;
            WheelMode.StateOf(wheel).FrictionScaled = scale ? 1 : 0;
            if (!scale)
                return;
            wheel.Friction /= GameWheelFrictionScale;
            var body = wheel.CubeGrid.Physics?.RigidBody;
            if (body != null)
                body.Friction = wheel.Friction;
        }
    }

    [HarmonyPatch(typeof(MyGridPhysics), "RigidBody_ContactPointCallbackImpl")]
    internal static class WheelVoxelContactPatch
    {

        // The game limits a wheel's contact callbacks to 2 per contact point, 1 in simplified simulation
        // (MyWheel.OnAddedToScene); the push (Traction) needs a lasting contact's readings, so WheelCallbackPatch lifts it.
        // The game's own handling (MyWheel.ContactPointCallback: smoke and dust particles, trails, their sync to clients;
        // MyGridPhysics: sounds, damage) still gets only the first 2 callbacks of each point: counted in these bits of
        // the point's UserData.
        private const uint GameCallbackShift = 9;
        private const uint GameCallbackMask = 0x3u << (int)GameCallbackShift; // 0x200, 0x400


        // An exception must not reach Havok's native callback: it is logged once and the game handles the contact.
        private static int failed;

        private static void Failed(Exception ex)
        {
            if (Interlocked.Exchange(ref failed, 1) == 0)
                VRage.Utils.MyLog.Default.WriteLineAndConsole(Startup.Name + ": contact handling failed: " + ex);
        }

        private static bool Prefix(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            try
            {
                return Apply(__instance, ref value);
            }
            catch (Exception ex)
            {
                Failed(ex);
                return true;
            }
        }

        // Rubber x surface on every point of a wheel's pair with voxels or blocks: the surface is the voxel material's
        // friction or a block's (Settings: the player's values, else the game's for voxels and 1 for blocks).
        // MyWheel.ContactPointCallback gives a wheel on an armor block its friction x 0.07: on the game's 0-35 scale up
        // to 2.45, on rubber's 0-1 here 0.07, like ice; this replaces it.
        private static void Postfix(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            try
            {
                SetFriction(__instance, ref value);
            }
            catch (Exception ex)
            {
                Failed(ex);
            }
        }

        private static void SetFriction(MyGridPhysics __instance, ref HkContactPointEvent value)
        {
            if (!Settings.Enabled)
                return;
            var grid = WheelMode.GridOf(__instance);
            var wheel = WheelMode.WheelOf(grid);
            if (wheel == null || grid.Physics == null || value.ContactProperties.IsDisabled)
                return;
            var other = value.GetOtherEntity(grid) as MyEntity;
            float rubber = WheelMode.Rubber(wheel);
            float friction;
            if (other is MyVoxelBase voxel)
            {
                // rubber x ground
                var material = GroundMaterial(wheel, grid, voxel, ref value);
                friction = rubber * (material == null ? 1f : Settings.MaterialFriction(material));
            }
            else if (other is MyCubeGrid)
                friction = rubber * Settings.BlockFriction;
            else
                return;
            // less while the tyre slides there (SlideFriction)
            var wheelBody = grid.Physics.RigidBody;
            var otherBody = value.Base.GetRigidBody(value.Base.GetRigidBody(0) == wheelBody ? 1 : 0);
            if (wheelBody != null)
            {
                var contact = value.ContactPoint;
                Vector3 at = contact.Position;
                float slide = SlideFriction.Slide(wheelBody.GetVelocityAtPoint(at), otherBody?.GetVelocityAtPoint(at) ?? Vector3.Zero,
                    wheelBody.LinearVelocity, contact.Normal);
                WheelMode.StateOf(wheel).Slide = slide;
                friction *= SlideFriction.ShareAt(slide);
            }
            // this callback's point, after the game's own handling (the 0.07 on armor among it). With the callback limit
            // lifted (WheelCallbackPatch) every point calls back, a new one at once and a lasting one every
            // Traction.CallbackDelay frames, so a changed setting and the slide reach lasting contacts within that.
            var point = value.ContactProperties;
            point.Friction = friction;
        }

        // The voxel material under the tyre. Read at one callback's point (the points lie in one tyre patch) and kept for
        // Traction.CallbackDelay frames: the lookup (MyGridContactInfo.VoxelSurfaceMaterial) took 12 us alone, and 200 us
        // each with 50 rovers at 30 m/s calling it at every callback from Havok's threads at once: 984 a step, 200 ms
        // summed over the threads, physics 51 ms a frame against 8.5 with the game's wheels. Kept
        // this long, a tyre takes a new material at most 4 frames late, 2 m at 30 m/s; voxel materials change over metres.
        private static MyVoxelMaterialDefinition GroundMaterial(MyWheel wheel, MyCubeGrid grid, MyVoxelBase voxel, ref HkContactPointEvent value)
        {
            var state = WheelMode.StateOf(wheel);
            ulong frame = MySandboxGame.Static.SimulationFrameCounter;
            var reading = state.Ground;
            if (reading != null && reading.Voxel == voxel && frame - reading.Frame < Traction.CallbackDelay)
                return reading.Material;
            var material = new MyGridContactInfo(ref value, grid, voxel).VoxelSurfaceMaterial;
            state.Ground = new WheelMode.GroundReading(voxel, material, frame);
            return material;
        }

        // returns whether the game handles this callback too
        private static bool Apply(MyGridPhysics physics, ref HkContactPointEvent value)
        {
            var grid = WheelMode.GridOf(physics);
            var wheel = WheelMode.WheelOf(grid);
            if (wheel == null || grid.Physics == null)
                return true;
            var state = WheelMode.StateOf(wheel);
            WheelMode.Seen(wheel, state);
            WheelMode.MatchFrictionScale(wheel, state); // before the game's handling reads it
            if (!Settings.Enabled)
                return true; // the game's own handling of every callback its limit lets through
            var other = value.Base.GetOtherEntity(grid, out bool wheelIsA) as MyEntity;
            // the sphere takes everything up to the cut past the tyre's faces, the body what meets its flat face (WheelShape)
            bool shaped = ShapeOf(wheel, state);
            bool onBody = shaped && state.HasBody
                && (value.GetShapeKey(wheelIsA ? 0 : 1) & WheelShape.ShapeKeyIndexMask) == WheelShape.BodyIndex;
            // decided again at every callback: a contact moves across the cut as the wheel turns (a rover righted from its
            // side brings ground back under its spheres)
            var properties = value.ContactProperties;
            properties.IsDisabled = shaped && SwitchedOff(wheel, state, grid, ref value, onBody); // as MyCharacter switches off a ladder's contacts
            if (properties.IsDisabled)
                return false;
            bool runGame = CountGameCallback(value.ContactProperties);
            if (onBody)
                return runGame; // the tyre's body against something beside or on it: no ground reading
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

        // whether this contact is not the shape's to take (WheelShape.SwitchedOff)
        // The wheel's model frame from its rigid body, in Havok's space as the contact is: the entity's world matrix is
        // synced only after the step, and lags it by a step's movement (0.17 m sideways in a 10 m/s drift, against a cut of
        // 0.07 past the Wallaroo's tyre).
        private static bool SwitchedOff(MyWheel wheel, WheelMode.State state, MyCubeGrid grid, ref HkContactPointEvent value, bool onBody)
        {
            var body = grid.Physics?.RigidBody;
            if (body == null)
                return false;
            Matrix model = wheel.PositionComp.LocalMatrixRef * body.GetRigidBodyMatrix();
            var contact = value.ContactPoint;
            return WheelShape.SwitchedOff(onBody, contact.Position - model.Translation, contact.Normal, model.Up,
                state.Tyre.AxleMin, state.Tyre.AxleMax, state.Sphere);
        }

        // the wheel's tyre, sphere and body (WheelMode.State), read once: false until its shapes are the plugin's
        private static bool ShapeOf(MyWheel wheel, WheelMode.State state)
        {
            if (state.ShapeKnown)
                return true;
            string modelAsset = wheel.BlockDefinition.Model;
            var tyre = TyreModel.Of(modelAsset);
            if (tyre == null || !TyreSpherePatch.SphereOf(modelAsset, out float sphere))
                return false;
            state.Tyre = tyre;
            state.Sphere = sphere;
            state.HasBody = TyreSpherePatch.HasBody(modelAsset);
            state.ShapeKnown = true;
            return true;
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

    // A suspension wheel collides as its model's sphere (or a sphere moved along the axle), inboard of its tyre
    // (WheelShape). In the vehicle's physics shape that sphere moves along the axle to where WheelShape puts it, by the
    // tyre read from the model's vertices (TyreModel). The model's own collision stays, for what the game checks with it
    // (MyMotorSuspension: whether a new wheel fits).
    [HarmonyPatch]
    internal static class TyreSpherePatch
    {
        private static readonly Dictionary<string, HkShape[]> Shapes = new Dictionary<string, HkShape[]>();
        private static readonly Dictionary<string, float> Radii = new Dictionary<string, float>();
        private static readonly Dictionary<string, HkShape[]> Loose = new Dictionary<string, HkShape[]>();

        // the radius of the sphere the model's wheels have from this plugin; false while none has been built
        internal static bool SphereOf(string model, out float radius)
        {
            lock (Shapes)
                return Radii.TryGetValue(model, out radius);
        }

        // whether the model's wheels have the plugin's shapes with the tyre's body (a modded wheel's own collision can
        // have several shapes, none of them that body)
        internal static bool HasBody(string model)
        {
            lock (Shapes)
                return Shapes.TryGetValue(model, out var shapes) && shapes != null && shapes.Length > WheelShape.BodyIndex;
        }

        private static MethodBase TargetMethod() =>
            AccessTools.Method(AccessTools.TypeByName("Sandbox.Game.Entities.Cube.MyCubeBlockCollector"), "AddShapesCustom");

        private static void Prefix(MySlimBlock block, ref HkShape[] shapes)
        {
            if (!Settings.Enabled || !(block.FatBlock is MyWheel wheel) || shapes == null || shapes.Length != 1)
                return;
            float radius = SphereRadius(shapes[0]);
            if (float.IsNaN(radius))
                return;
            string model = block.BlockDefinition.Model;
            HkShape[] tyre;
            if (wheel.Stator == null)
            {
                // off its suspension: the tyre as a cylinder, no contacts switched off (its grid is no wheel's, Apply)
                lock (Shapes)
                {
                    if (!Loose.TryGetValue(model, out tyre))
                    {
                        var tyreModel = TyreModel.Of(model);
                        Loose[model] = tyre = tyreModel == null ? null : WheelShape.LooseTyre(tyreModel.AxleMin, tyreModel.AxleMax, radius,
                            tyreModel.Low.End, tyreModel.Low.Radius, tyreModel.High.End, tyreModel.High.Radius);
                    }
                }
                if (tyre != null)
                    shapes = tyre;
                return;
            }
            if (WheelMode.WheelOf(block.CubeGrid) != wheel)
                return; // on a rotor, or on a suspension with more blocks on its grid: the game's collision
            lock (Shapes)
            {
                if (!Shapes.TryGetValue(model, out tyre))
                {
                    Shapes[model] = tyre = Fit(TyreModel.Of(model), radius);
                    if (tyre != null)
                        Radii[model] = radius;
                }
            }
            if (tyre != null)
                shapes = tyre;
        }

        // the radius of the model's sphere (alone or moved), NaN for any other shape
        private static float SphereRadius(HkShape shape)
        {
            if (shape.ShapeType == HkShapeType.ConvexTranslate)
                shape = ((HkConvexTranslateShape)shape).ChildShape;
            return shape.ShapeType == HkShapeType.Sphere ? ((HkSphereShape)shape).Radius : float.NaN;
        }

        // the game's sphere, moved along the axle, and the tyre's body (WheelShape, in its order); null
        // keeps the model's own collision
        private static HkShape[] Fit(TyreModel tyre, float radius)
        {
            if (tyre == null)
                return null;
            var sphere = WheelShape.TyreSphere(radius, WheelShape.SphereCentre(tyre.AxleMin, tyre.AxleMax));
            var body = WheelShape.TyreBody(radius, tyre.AxleMin, tyre.AxleMax);
            return body.HasValue ? new[] { sphere, body.Value } : new[] { sphere };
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
