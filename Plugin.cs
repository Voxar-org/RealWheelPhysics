using HarmonyLib;
using Sandbox.Game.Gui;
using Sandbox.Game.World;
using Sandbox.Graphics.GUI;
using Sandbox.ModAPI;
using VRage.Input;
using VRage.Plugins;

namespace WheelFriction
{
    public sealed class Plugin : IPlugin
    {
        private const string HarmonyId = "WheelFriction";
        private const string Command = "/wheelfriction";
        private Harmony harmony;
        private bool chatHooked;

        public void Init(object gameInstance)
        {
            Settings.Load();
            // what WheelMode looks up in the game, checked here rather than in a physics callback
            System.Runtime.CompilerServices.RuntimeHelpers.RunClassConstructor(typeof(WheelMode).TypeHandle);
            harmony = new Harmony(HarmonyId);
            harmony.PatchAll(typeof(Plugin).Assembly);
        }

        // Pulsar's settings button
        public void OpenConfigDialog() => MyGuiSandbox.AddScreen(new SettingsScreen());

        public void Update()
        {
            if (MySession.Static != null)
            {
                if (SwitchKeyPressed())
                    WheelMode.Set(!Settings.Enabled);
                WheelMode.Update();
            }

            // the chat command, under any plugin loader: hooked once a session's utilities exist
            var utilities = MyAPIGateway.Utilities;
            if (utilities == null)
            {
                chatHooked = false;
                return;
            }
            AntiSpinSwitch.AddControls();
            if (chatHooked)
                return;
            utilities.MessageEntered += OnMessage;
            chatHooked = true;
        }

        // the switch key alone (Settings.SwitchKey), in the game itself, not in a menu or the chat: the game uses
        // Shift, Ctrl and Alt with keys of its own
        private static bool SwitchKeyPressed()
        {
            var input = MyInput.Static;
            return input != null && Settings.SwitchKey != MyKeys.None && input.IsNewKeyPressed(Settings.SwitchKey)
                && !input.IsAnyShiftKeyPressed() && !input.IsAnyCtrlKeyPressed() && !input.IsAnyAltKeyPressed()
                && MyScreenManager.GetScreenWithFocus() is MyGuiScreenGamePlay;
        }

        private void OnMessage(string text, ref bool sendToOthers)
        {
            if (!text.Trim().Equals(Command, System.StringComparison.OrdinalIgnoreCase))
                return;
            sendToOthers = false;
            OpenConfigDialog();
        }

        public void Dispose()
        {
            if (MyAPIGateway.Utilities != null)
                MyAPIGateway.Utilities.MessageEntered -= OnMessage;
            harmony?.UnpatchAll(HarmonyId);
            harmony = null;
        }
    }
}
