using HarmonyLib;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.EntityComponents.Renders;
using Sandbox.Game.GameSystems;
using VRage.Game;
using VRageMath;

namespace RealWheelPhysics.Client
{
    // The dust a wheel throws up (MyRenderComponentWheel), at the tyre's contact patch and at the player's size.
    //
    // The game keeps the dust at a fixed offset from the wheel's origin, taken from a contact point Havok reported a
    // physics step before the offset is taken (MyWheel.ContactPointCallback hands it on through MySandboxGame.Invoke):
    // by then the wheel has moved on, so the dust trails behind it by the distance driven in between. Here it is moved
    // every frame to where the drawn tyre meets the ground: the tyre's centre (TyreModel, along the axle) less its drawn
    // radius along the ground's normal.
    //
    // Its size is the game's times Settings.Dust, and grows with the tyre: the game gives every wheel the same dust, a
    // large 5x5 wheel (tyre radius 6.42 m) the size of a small 3x3 one (0.758 m).
    [HarmonyPatch(typeof(MyRenderComponentWheel))]
    internal static class DustPatch
    {
        private static readonly AccessTools.FieldRef<MyRenderComponentWheel, MyParticleEffect> Effect =
            AccessTools.FieldRefAccess<MyRenderComponentWheel, MyParticleEffect>("m_dustParticleEffect");
        private static readonly AccessTools.FieldRef<MyRenderComponentWheel, MyWheel> Wheel =
            AccessTools.FieldRefAccess<MyRenderComponentWheel, MyWheel>("m_wheel");

        // the scale MyRenderComponentWheel gives every wheel's dust
        private const float GameScale = 2f;

        // the tyre whose dust keeps the size Settings.Dust gives: the small grid's 3x3 wheel (WheelSuspension3x3.mwm)
        private const float ReferenceTyreRadius = 0.758f;

        // a sliding or spinning tyre's dust (WheelMode.State.Slide, 1 at full slide): this much bigger, and this much more of
        // it (the game leaves its birth multiplier at 1)
        private const float SlideSize = 0.2f, SlideAmount = 0.4f;

        [HarmonyPostfix]
        [HarmonyPatch(nameof(MyRenderComponentWheel.TrySpawnParticle))]
        private static void Spawned(MyRenderComponentWheel __instance) => Place(__instance, true);

        [HarmonyPostfix]
        [HarmonyPatch(nameof(MyRenderComponentWheel.UpdateParticle))]
        private static void Updated(MyRenderComponentWheel __instance) => Place(__instance, true);

        [HarmonyPostfix]
        [HarmonyPatch(nameof(MyRenderComponentWheel.UpdatePosition))]
        private static void Moved(MyRenderComponentWheel __instance) => Place(__instance, false);

        private static void Place(MyRenderComponentWheel render, bool rescale)
        {
            if (!Settings.Enabled)
                return;
            var effect = Effect(render);
            var wheel = Wheel(render);
            if (effect == null || wheel == null)
                return;
            var tyre = TyreModel.Of(wheel.BlockDefinition.Model);
            if (rescale)
            {
                float slide = WheelMode.StateOf(wheel).Slide;
                effect.UserScale = GameScale * Settings.Dust * (tyre == null ? 1f : tyre.Radius / ReferenceTyreRadius) * (1f + SlideSize * slide);
                effect.UserBirthMultiplier = 1f + SlideAmount * slide;
            }
            if (tyre == null)
                return;
            MatrixD world = wheel.WorldMatrix;
            Vector3D centre = world.Translation + world.Up * tyre.AxleCentre;
            // the game's placement: a contact point, so below the centre, whichever way the normal's sign came
            Vector3 down = effect.WorldMatrix.Translation - centre;
            var normal = GroundNormal(wheel, centre, down);
            if (!normal.HasValue)
                return; // no ground seen and no gravity: where the game put it
            Vector3D patch = centre - (Vector3D)normal.Value * tyre.Radius;
            effect.SetTranslation(ref patch);
        }

        // away from the ground: the game's average of the wheel's last contact normals (Havok's sign depends on which
        // body it lists first, so turned away from the game's contact point), or up against gravity
        private static Vector3? GroundNormal(MyWheel wheel, Vector3D at, Vector3 down)
        {
            var normal = wheel.LastUsedGroundNormal;
            if (normal.LengthSquared() > 0.5f)
            {
                normal = Vector3.Normalize(normal);
                return Vector3.Dot(normal, down) > 0f ? -normal : normal;
            }
            var gravity = MyGravityProviderSystem.CalculateNaturalGravityInPoint(at);
            return gravity.LengthSquared() > 0f ? -Vector3.Normalize(gravity) : (Vector3?)null;
        }
    }
}
