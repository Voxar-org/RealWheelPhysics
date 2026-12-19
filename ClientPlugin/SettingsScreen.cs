using System;
using System.IO;
using System.Linq;
using System.Security;
using System.Text;
using Sandbox.Definitions;
using Sandbox.Graphics.GUI;
using VRage.Game;
using VRage.Input;
using VRage.Utils;
using VRageMath;

namespace RealWheelPhysics.Client
{
    // The settings window: the game's own wheel physics instead of the plugin's and the key that switches it, the size
    // of the wheels' dust, friction on blocks and the friction of
    // every voxel material, each with the game's value beside it. Changes act at once; the window saves them when it
    // closes.
    internal sealed class SettingsScreen : MyGuiScreenBase
    {
        private const float Width = 0.62f, Height = 0.86f, RowHeight = 0.045f;

        internal SettingsScreen() : base(new Vector2(0.5f), MyGuiConstants.SCREEN_BACKGROUND_COLOR, new Vector2(Width, Height))
        {
            EnabledBackgroundFade = true;
            CloseButtonEnabled = true;
            AddCaption("Real Wheel Physics");

            float top = -Height / 2f + 0.06f;
            Controls.Add(CheckRow("Enable Real Wheel Physics", top + 0.04f + RowHeight / 2f, () => Settings.Enabled, on => WheelMode.Set(on)));
            Controls.Add(KeyRow("Switch key", top + 0.04f + RowHeight * 1.5f));
            Controls.Add(CheckRow("Shift: no anti-spin", top + 0.04f + RowHeight * 2.5f, () => Settings.ShiftTurnsAntiSpinOff, on => Settings.ShiftTurnsAntiSpinOff = on));
            Controls.Add(CheckRow("Full steering at speed", top + 0.04f + RowHeight * 3.5f, () => Settings.FullSteering, on => Settings.FullSteering = on));
            float listTop = top + 0.04f + 4f * RowHeight + 0.01f, listHeight = Height - 0.24f - 4f * RowHeight - 0.01f;
            var list = new MyGuiControlList(new Vector2(0f, listTop + listHeight / 2f), new Vector2(Width - 0.06f, listHeight));
            list.Controls.Add(Row("Dust size", 1f, 0f, 1f, () => Settings.Dust, v => Settings.Dust = v));
            list.Controls.Add(Row("Blocks", 1f, Settings.MinFriction, Settings.MaxFriction, () => Settings.BlockFriction, v => Settings.BlockFriction = v));
            var materials = MyDefinitionManager.Static.GetVoxelMaterialDefinitions()
                .OrderBy(m => m.MaterialTypeName ?? "").ThenBy(m => m.Id.SubtypeName);
            foreach (var material in materials)
            {
                var definition = material;
                string id = material.Id.SubtypeName;
                float byDefault = Settings.DefaultFriction(material);
                // the default is kept as no setting at all, so a later default reaches it
                list.Controls.Add(Row(id, material.Friction, Settings.MinFriction, Settings.MaxFriction,
                    () => Settings.MaterialFriction(definition), v => Settings.SetMaterial(id, Math.Abs(v - byDefault) < 0.005f ? (float?)null : v)));
            }
            Controls.Add(list);

            Controls.Add(new MyGuiControlButton(new Vector2(-0.12f, Height / 2f - 0.05f), text: new StringBuilder("Plugin defaults"),
                onButtonClick: _ => { Settings.ResetToPlugin(); Reopen(); }));
            Controls.Add(new MyGuiControlButton(new Vector2(0.12f, Height / 2f - 0.05f), text: new StringBuilder("Keen defaults"),
                onButtonClick: _ => { Settings.ResetToGame(MyDefinitionManager.Static.GetVoxelMaterialDefinitions()); Reopen(); }));
        }

        // shows the values just set
        private void Reopen()
        {
            CloseScreen();
            MyGuiSandbox.AddScreen(new SettingsScreen());
        }

        public override string GetFriendlyName() => "RealWheelPhysicsSettings";

        // columns from the row's left edge: name, slider, value
        private const float NameWidth = 0.25f, SliderWidth = 0.15f, Gap = 0.01f;

        private const float RowWidth = Width - 0.12f, RowLeft = -RowWidth / 2f;

        private static MyGuiControlLabel NameLabel(string name) =>
            new MyGuiControlLabel(new Vector2(RowLeft, 0f), text: name, textScale: 0.7f, isAutoEllipsisEnabled: true, maxWidth: NameWidth);

        // a name and a checkbox in the slider column
        private static MyGuiControlParent CheckRow(string name, float y, Func<bool> get, Action<bool> set)
        {
            var row = new MyGuiControlParent(new Vector2(0f, y), new Vector2(RowWidth, RowHeight));
            row.Controls.Add(NameLabel(name));
            var box = new MyGuiControlCheckbox(new Vector2(RowLeft + NameWidth + Gap, 0f), isChecked: get(),
                originAlign: MyGuiDrawAlignEnum.HORISONTAL_LEFT_AND_VERTICAL_CENTER);
            box.IsCheckedChanged = b => set(b.IsChecked);
            row.Controls.Add(box);
            return row;
        }

        // a name and a button that shows the switch key and takes the next key pressed (Escape: no change)
        private MyGuiControlParent KeyRow(string name, float y)
        {
            var row = new MyGuiControlParent(new Vector2(0f, y), new Vector2(RowWidth, RowHeight));
            row.Controls.Add(NameLabel(name));
            keyButton = new MyGuiControlButton(new Vector2(RowLeft + NameWidth + Gap, 0f), MyGuiControlButtonStyleEnum.Rectangular,
                new Vector2(SliderWidth, RowHeight * 0.8f), text: new StringBuilder(KeyName(Settings.SwitchKey)), textScale: 0.7f,
                originAlign: MyGuiDrawAlignEnum.HORISONTAL_LEFT_AND_VERTICAL_CENTER,
                onButtonClick: b => { waitingForKey = true; b.Text = "..."; });
            row.Controls.Add(keyButton);
            return row;
        }

        private MyGuiControlButton keyButton;
        private bool waitingForKey;
        private static readonly MyKeys[] Keys = (MyKeys[])Enum.GetValues(typeof(MyKeys));

        private static string KeyName(MyKeys key) => key == MyKeys.None ? "-" : MyInput.Static.GetKeyName(key);

        public override void HandleInput(bool receivedFocusInThisUpdate)
        {
            if (!waitingForKey)
            {
                base.HandleInput(receivedFocusInThisUpdate);
                return;
            }
            var input = MyInput.Static;
            foreach (var key in Keys)
            {
                if (key == MyKeys.None || IsMouseOrModifier(key) || !input.IsNewKeyPressed(key))
                    continue;
                if (key != MyKeys.Escape)
                    Settings.SwitchKey = key;
                waitingForKey = false;
                keyButton.Text = KeyName(Settings.SwitchKey);
                return;
            }
        }

        private static bool IsMouseOrModifier(MyKeys key)
        {
            switch (key)
            {
                case MyKeys.LeftButton: case MyKeys.RightButton: case MyKeys.MiddleButton: case MyKeys.ExtraButton1: case MyKeys.ExtraButton2:
                case MyKeys.Shift: case MyKeys.LeftShift: case MyKeys.RightShift:
                case MyKeys.Control: case MyKeys.LeftControl: case MyKeys.RightControl:
                case MyKeys.Alt: case MyKeys.LeftAlt: case MyKeys.RightAlt:
                case MyKeys.LeftWindows: case MyKeys.RightWindows:
                    return true;
                default:
                    return false;
            }
        }

        // a name, a slider from min to max and its value, with the game's value beside it
        private static MyGuiControlParent Row(string name, float gameValue, float min, float max, Func<float> get, Action<float> set)
        {
            float left = RowLeft;
            var row = new MyGuiControlParent(size: new Vector2(RowWidth, RowHeight));
            row.Controls.Add(NameLabel(name));
            var value = new MyGuiControlLabel(new Vector2(left + NameWidth + SliderWidth + 2f * Gap, 0f), text: Text(get(), gameValue), textScale: 0.7f);
            var slider = new MyGuiControlSlider(new Vector2(left + NameWidth + Gap + SliderWidth / 2f, 0f), min, max, SliderWidth, get());
            slider.ValueChanged += s =>
            {
                float v = (float)Math.Round(s.Value, 2);
                set(v);
                value.Text = Text(v, gameValue);
            };
            row.Controls.Add(slider);
            row.Controls.Add(value);
            return row;
        }

        // the value, and the game's value beside it
        private static string Text(float value, float gameValue) => value.ToString("0.00") + "  (" + gameValue.ToString("0.00") + ")";

        protected override void OnClosed()
        {
            base.OnClosed();
            string error = Settings.TrySave();
            if (error != null)
                MyGuiSandbox.AddScreen(MyGuiSandbox.CreateMessageBox(MyMessageBoxStyleEnum.Error, MyMessageBoxButtonsType.OK,
                    new StringBuilder(error), new StringBuilder("Could not save Real Wheel Physics settings")));
        }
    }
}
