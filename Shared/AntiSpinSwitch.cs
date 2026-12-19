using System.Runtime.CompilerServices;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Cube;
using Sandbox.ModAPI;
using Sandbox.ModAPI.Interfaces.Terminal;
using VRage.Game.ModAPI.Ingame.Utilities;
using VRage.Utils;

namespace RealWheelPhysics
{
    // Anti-spin per wheel: a switch in each suspension block's terminal. Its value lives in the block's Custom Data, in
    // an INI section ([RealWheelPhysics] AntiSpin=false; on when missing; Custom Data that was not INI stays after a "---"
    // line), because the game saves Custom Data with the world
    // and blueprints and syncs it in multiplayer; a plugin cannot store per-block values otherwise without a mod
    // (MyModStorageComponent saves only storage IDs a mod's definition registers, and does not sync).
    internal static class AntiSpinSwitch
    {
        private const string Section = "RealWheelPhysics", Key = "AntiSpin";

        // Custom Data parsed once per change: the drive asks every frame
        private sealed class Cached { public string Data; public bool On = true; }
        private static readonly ConditionalWeakTable<MyMotorSuspension, Cached> Cache = new ConditionalWeakTable<MyMotorSuspension, Cached>();

        private static bool controlsAdded;

        // the grid the player controls while holding Shift (Settings.ShiftTurnsAntiSpinOff), set each frame on the game
        // thread by the client; null otherwise, and always on a server
        internal static MyCubeGrid Held = null;

        // whether anti-spin is held off for this suspension: on the controlled grid, steering off, while Shift is held. A
        // cockpit drives only its own grid's wheels (MyShipController.GridWheels), not those of grids joined to it; the
        // steering wheels keep their grip to steer through the slide.
        internal static bool HeldOff(MyMotorSuspension suspension)
        {
            var held = Held;
            return held != null && suspension.CubeGrid == held && !suspension.Steering;
        }

        internal static bool IsOn(MyMotorSuspension suspension)
        {
            string data = suspension.CustomData;
            var cached = Cache.GetValue(suspension, _ => new Cached());
            if (!ReferenceEquals(data, cached.Data))
            {
                cached.Data = data;
                cached.On = Read(data);
            }
            return cached.On;
        }

        private static bool Read(string data)
        {
            if (string.IsNullOrEmpty(data) || !data.Contains("[" + Section + "]"))
                return true;
            var ini = new MyIni();
            return !ini.TryParse(data) || ini.Get(Section, Key).ToBoolean(true);
        }

        private static void Write(IMyTerminalBlock block, bool on)
        {
            var ini = new MyIni();
            string data = block.CustomData ?? "";
            if (!ini.TryParse(data))
            {
                if (on)
                    return; // nothing stored, so it is on
                ini = new MyIni { EndContent = data }; // the player's own text, kept after a "---" line (MyIni)
            }
            if (on)
                ini.Delete(Section, Key);
            else
                ini.Set(Section, Key, false);
            var keys = new System.Collections.Generic.List<MyIniKey>();
            ini.GetKeys(Section, keys);
            if (keys.Count == 0)
                ini.DeleteSection(Section);
            var sections = new System.Collections.Generic.List<string>();
            ini.GetSections(sections);
            block.CustomData = sections.Count == 0 && ini.EndContent.Length > 0 ? ini.EndContent : ini.ToString();
        }

        // the terminal switch, once per game run: the game keeps added controls across sessions
        internal static void AddControls()
        {
            if (controlsAdded || MyAPIGateway.TerminalControls == null)
                return;
            controlsAdded = true;
            var control = MyAPIGateway.TerminalControls.CreateControl<IMyTerminalControlOnOffSwitch, IMyMotorSuspension>("RealWheelPhysics_AntiSpin");
            control.Title = MyStringId.GetOrCompute("Anti-spin");
            control.Tooltip = MyStringId.GetOrCompute("Limits the drive to the grip the tyre has (Real Wheel Physics)");
            control.OnText = MyStringId.GetOrCompute("On");
            control.OffText = MyStringId.GetOrCompute("Off");
            control.Getter = block => block is MyMotorSuspension suspension && IsOn(suspension);
            control.Setter = (block, on) => Write(block, on);
            control.Enabled = _ => Settings.Enabled; // the game's own wheels have no anti-spin
            control.SupportsMultipleBlocks = true;
            MyAPIGateway.TerminalControls.AddControl<IMyMotorSuspension>(control);
        }
    }
}
