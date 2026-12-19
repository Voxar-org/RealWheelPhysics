using System;
using System.Collections.Generic;
using System.Reflection;
using HarmonyLib;
using Havok;
using Sandbox.Game.Entities.Cube;
using VRageMath;

namespace RealWheelPhysics
{
    // A character on a wheel's sphere past the tyre's face has its contacts there switched off (Patches), and the native
    // contact-based support check skips switched-off points. But when that check finds no support and the character was
    // supported the step before, the native step (HkCharacterRigidBody_StepSimulation, _UpdateSupport) asks again with a
    // shape query, which sees the whole sphere: the character stayed up in the air. Before either runs, a character whose
    // last support was only plugin wheels touched past their tyres' faces is set as unsupported before, so no query runs
    // and it falls.
    [HarmonyPatch]
    internal static class CharacterSupportPatch
    {
        private static IEnumerable<MethodBase> TargetMethods()
        {
            yield return AccessTools.Method(typeof(HkCharacterRigidBody), nameof(HkCharacterRigidBody.StepSimulation));
            yield return AccessTools.Method(typeof(HkCharacterRigidBody), nameof(HkCharacterRigidBody.UpdateSupport));
        }

        private static void Prefix(HkCharacterRigidBody __instance)
        {
            try
            {
                if (__instance.Supported && Settings.Enabled && OnlyBesideTyres(__instance))
                    __instance.SetPreviousSupportedState(false);
            }
            catch (Exception)
            {
                // the game's support stands
            }
        }

        // the last step's support (HkCharacterRigidBody keeps it): every body is a plugin wheel, touched past its tyre's
        // faces. The support normal on a sphere points from its centre to where the character touches it.
        private static bool OnlyBesideTyres(HkCharacterRigidBody character)
        {
            var supports = character.GetSupportInfo();
            if (supports.Count == 0)
                return false;
            Vector3 normal = character.SupportNormal;
            foreach (var body in supports)
            {
                var wheel = body.UserObject is MyGridPhysics physics ? WheelMode.WheelOf(WheelMode.GridOf(physics)) : null;
                if (wheel == null)
                    return false; // something other than a wheel holds it
                string model = wheel.BlockDefinition.Model;
                var tyre = TyreModel.Of(model);
                if (tyre == null || !TyreSpherePatch.SphereOf(model, out float radius)
                    || !WheelShape.SupportBesideTyre(normal, (Vector3)wheel.WorldMatrix.Up, tyre.AxleMin, tyre.AxleMax, radius))
                    return false; // on the tyre, or on a wheel with the game's collision
            }
            return true;
        }
    }
}
