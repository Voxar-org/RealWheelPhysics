using System;
using System.IO;
using System.Linq;
using System.Security;
using System.Text;
using Sandbox.Definitions;
using Sandbox.Graphics.GUI;
using VRageMath;

namespace WheelFriction
{
    // The settings window: anti-spin, friction on blocks, and the friction of every voxel material, each with the game's
    // value beside it. Changes act at once; the window saves them when it closes.
    internal sealed class SettingsScreen : MyGuiScreenBase
    {
        private const float Width = 0.62f, Height = 0.86f, RowHeight = 0.045f;

        internal SettingsScreen() : base(new Vector2(0.5f), MyGuiConstants.SCREEN_BACKGROUND_COLOR, new Vector2(Width, Height))
        {
            EnabledBackgroundFade = true;
            CloseButtonEnabled = true;
            AddCaption("Wheel Friction");

            float top = -Height / 2f + 0.1f;
            // the state set after the box is built, as the game's option screens do: the constructor stores it without
            // drawing it
            var antiSpin = new MyGuiControlCheckbox(new Vector2(-Width / 2f + 0.05f, top));
            antiSpin.IsChecked = Settings.AntiSpin;
            antiSpin.IsCheckedChanged += box => Settings.AntiSpin = box.IsChecked;
            Controls.Add(antiSpin);
            Controls.Add(new MyGuiControlLabel(new Vector2(-Width / 2f + 0.075f, top), text: "Anti-spin"));

            var list = new MyGuiControlList(new Vector2(0f, top + 0.04f + (Height - 0.24f) / 2f), new Vector2(Width - 0.06f, Height - 0.24f));
            list.Controls.Add(Row("Blocks", 1f, () => Settings.BlockFriction, v => Settings.BlockFriction = v));
            var materials = MyDefinitionManager.Static.GetVoxelMaterialDefinitions()
                .OrderBy(m => m.MaterialTypeName ?? "").ThenBy(m => m.Id.SubtypeName);
            foreach (var material in materials)
            {
                string id = material.Id.SubtypeName;
                float game = material.Friction;
                list.Controls.Add(Row(id, game,
                    () => Settings.MaterialFriction(id, game), v => Settings.SetMaterial(id, Math.Abs(v - game) < 0.005f ? (float?)null : v)));
            }
            Controls.Add(list);
            // the list, not the checkbox, starts with the focus: a focused checkbox is drawn the other way round
            FocusedControl = list;

            Controls.Add(new MyGuiControlButton(new Vector2(0f, Height / 2f - 0.05f), text: new StringBuilder("Game values"),
                onButtonClick: _ => { Settings.ResetAll(); CloseScreen(); MyGuiSandbox.AddScreen(new SettingsScreen()); }));
        }

        public override string GetFriendlyName() => "WheelFrictionSettings";

        // columns from the row's left edge: name, slider, value
        private const float NameWidth = 0.25f, SliderWidth = 0.15f, Gap = 0.01f;

        private static MyGuiControlParent Row(string name, float gameValue, Func<float> get, Action<float> set)
        {
            float rowWidth = Width - 0.12f, left = -rowWidth / 2f;
            var row = new MyGuiControlParent(size: new Vector2(rowWidth, RowHeight));
            row.Controls.Add(new MyGuiControlLabel(new Vector2(left, 0f), text: name, textScale: 0.7f,
                isAutoEllipsisEnabled: true, maxWidth: NameWidth));
            var value = new MyGuiControlLabel(new Vector2(left + NameWidth + SliderWidth + 2f * Gap, 0f), text: Text(get(), gameValue), textScale: 0.7f);
            var slider = new MyGuiControlSlider(new Vector2(left + NameWidth + Gap + SliderWidth / 2f, 0f), Settings.MinFriction, Settings.MaxFriction, SliderWidth, get());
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
            try
            {
                Settings.Save();
            }
            catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is SecurityException)
            {
                MyGuiSandbox.AddScreen(MyGuiSandbox.CreateMessageBox(MyMessageBoxStyleEnum.Error, MyMessageBoxButtonsType.OK,
                    new StringBuilder(ex.Message), new StringBuilder("Could not save Wheel Friction settings")));
            }
        }
    }
}
