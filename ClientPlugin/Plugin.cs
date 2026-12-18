using Sandbox.Game.Gui;
using Sandbox.Game.World;
using Sandbox.Graphics.GUI;
using Sandbox.ModAPI;
using VRage.Input;
using VRage.Plugins;
// the assembly version when Pulsar compiles the plugin (it ignores the project file); keep it equal to Version.Build.props
#if !LOCAL_BUILD
using System.Reflection;

[assembly: AssemblyVersion("1.0.0.0")]
[assembly: AssemblyFileVersion("1.0.0.0")]
#endif

namespace RealWheelPhysics.Client
{
    // The game client's plugin: the shared wheel physics, and the settings window (/realwheelphysics or Pulsar's
    // settings button), the switch key and each suspension's anti-spin switch.
    // ReSharper disable once UnusedType.Global
    public sealed class Plugin : IPlugin
    {
        private const string Command = "/realwheelphysics";
        private bool chatHooked;

        public void Init(object gameInstance) => Startup.Init(typeof(Plugin).Assembly);

        // Pulsar's settings button
        // ReSharper disable once UnusedMember.Global
        public void OpenConfigDialog() => MyGuiSandbox.AddScreen(new SettingsScreen());

        public void Update()
        {
            if (!Startup.Running)
                return;
            if (MySession.Static != null)
            {
                if (SwitchKeyPressed())
                    WheelMode.Set(!Settings.Enabled);
                Startup.Update();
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
            Startup.Dispose();
        }
    }
}
