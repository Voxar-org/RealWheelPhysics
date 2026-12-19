using System;
using System.Collections.Generic;
using System.Reflection.Emit;
using HarmonyLib;
using Havok;
using Sandbox.Game.Entities.Cube;
using VRageMath;

namespace RealWheelPhysics
{
    // A character stands by its own support check, a shape query that sees the wheel's sphere whole: contacts switched off
    // past the tyre's faces (Patches) do not reach it, so a character walking off the tyre onto the sphere past its face
    // stood in the air. HkCharacterRigidBody.StepSimulation reads the native support and hands it back to the native
    // velocity update (HkCharacterRigidBody_UpdateVelocity); between the two, a character whose only support is plugin
    // wheels it touches past their tyres' faces is made unsupported, and falls.
    [HarmonyPatch(typeof(HkCharacterRigidBody), nameof(HkCharacterRigidBody.StepSimulation))]
    internal static class CharacterSupportPatch
    {
        // plain delegates: the game may have an older Harmony loaded than the one this is built against
        private static readonly Func<IntPtr, Vector3> SupportNormalOf = (Func<IntPtr, Vector3>)Delegate.CreateDelegate(
            typeof(Func<IntPtr, Vector3>), AccessTools.Method(typeof(HkCharacterRigidBody), "HkCharacterRigidBody_GetSupportNormal"));
        private static readonly Func<HkCharacterRigidBody, IntPtr> NativeOf = (Func<HkCharacterRigidBody, IntPtr>)Delegate.CreateDelegate(
            typeof(Func<HkCharacterRigidBody, IntPtr>), AccessTools.PropertyGetter(typeof(HkCharacterRigidBody), "NativeObject"));
        private static readonly Action<HkCharacterRigidBody> RefreshSupportBodies = (Action<HkCharacterRigidBody>)Delegate.CreateDelegate(
            typeof(Action<HkCharacterRigidBody>), AccessTools.Method(typeof(HkCharacterRigidBody), "UpdateSupportEntities"));

        private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            var supported = AccessTools.Field(typeof(HkCharacterRigidBody), nameof(HkCharacterRigidBody.Supported));
            bool done = false;
            foreach (var instruction in instructions)
            {
                yield return instruction;
                if (!done && instruction.opcode == OpCodes.Stfld && Equals(instruction.operand, supported))
                {
                    done = true;
                    yield return new CodeInstruction(OpCodes.Ldarg_0);
                    yield return new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(CharacterSupportPatch), nameof(Filter)));
                }
            }
            if (!done)
                throw new InvalidOperationException("HkCharacterRigidBody.StepSimulation does not set Supported");
        }

        private static void Filter(HkCharacterRigidBody character)
        {
            try
            {
                if (!character.Supported || !Settings.Enabled)
                    return;
                RefreshSupportBodies(character);
                var supports = character.GetSupportInfo();
                if (supports.Count == 0)
                    return;
                Vector3 normal = SupportNormalOf(NativeOf(character));
                foreach (var body in supports)
                {
                    var wheel = body.UserObject is MyGridPhysics physics ? WheelMode.WheelOf(WheelMode.GridOf(physics)) : null;
                    if (wheel == null)
                        return; // something other than a wheel holds it
                    string model = wheel.BlockDefinition.Model;
                    var tyre = TyreModel.Of(model);
                    if (tyre == null || !TyreSpherePatch.SphereOf(model, out float radius)
                        || !WheelShape.SupportBesideTyre(normal, (Vector3)wheel.WorldMatrix.Up, tyre.AxleMin, tyre.AxleMax, radius))
                        return; // on the tyre, or on a wheel with the game's collision
                }
                character.Supported = false;
            }
            catch (Exception)
            {
                // the game's support stands
            }
        }
    }
}
