using HarmonyLib;
using Sandbox.Graphics.GUI;
using Sandbox.ModAPI;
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
            harmony = new Harmony(HarmonyId);
            harmony.PatchAll(typeof(Plugin).Assembly);
        }

        // Pulsar's settings button
        public void OpenConfigDialog() => MyGuiSandbox.AddScreen(new SettingsScreen());

        public void Update()
        {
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
