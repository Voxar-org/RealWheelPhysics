using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security;
using VRage.FileSystem;
using VRage.Input;

namespace RealWheelPhysics
{
    // The tuning a player can change in the settings window, kept in Storage/RealWheelPhysics.cfg in the game's user data (the client's or the server's): whether
    // wheels are the plugin's or the game's own (Enabled, switched through WheelMode) and the key that switches it, and the friction of voxel
    // materials and blocks under a wheel. Contact callbacks read it from Havok's threads, so a change swaps the whole
    // table instead of writing into it.
    internal static class Settings
    {
        // friction coefficients, rubber on a surface: wet ice is about 0.05, grippy rock about 1.2; the game's materials
        // lie within 0.15-1.0
        internal const float MinFriction = 0f, MaxFriction = 1.5f;

        private const string BlocksKey = "#blocks", EnabledKey = "#enabled", SwitchKeyKey = "#switchkey", IceDustKey = "#icedust";

        // the size of the dust a wheel throws up on ice, times the game's (the snow dust: MaterialProperties.sbc, Wheel on
        // Ice); bare ice has nothing loose to throw up. A look, not physics: no game value to derive it from
        internal const float DefaultIceDust = 0.3f;
        internal static volatile float IceDust = DefaultIceDust;

        // the key that switches Enabled, pressed without Shift, Ctrl or Alt. The one right of L (' or Ä): no game control
        // and no Rich HUD bind has it (Rich HUD Master: F1, F2); every letter is a game control
        internal const MyKeys DefaultSwitchKey = MyKeys.OemQuotes;
        internal static MyKeys SwitchKey = DefaultSwitchKey;

        // false: every patch leaves wheels to the game
        internal static volatile bool Enabled = true;

        private static volatile Dictionary<string, float> materials = new Dictionary<string, float>();
        internal static volatile float BlockFriction = 1f;

        private static string Path => System.IO.Path.Combine(MyFileSystem.UserDataPath, "Storage", "RealWheelPhysics.cfg");

        // a voxel material's friction for wheels: the player's value, or the game's
        internal static float MaterialFriction(string subtypeId, float gameValue) =>
            subtypeId != null && materials.TryGetValue(subtypeId, out float value) ? value : gameValue;

        internal static bool HasMaterial(string subtypeId) => materials.ContainsKey(subtypeId);

        internal static void SetMaterial(string subtypeId, float? value)
        {
            var copy = new Dictionary<string, float>(materials);
            if (value.HasValue)
                copy[subtypeId] = Clamp(value.Value);
            else
                copy.Remove(subtypeId);
            materials = copy;
        }

        internal static void ResetAll()
        {
            materials = new Dictionary<string, float>();
            BlockFriction = 1f;
            IceDust = 1f;
        }

        private static float Clamp(float value) => Math.Max(MinFriction, Math.Min(MaxFriction, value));

        internal static void Load()
        {
            try
            {
                if (!File.Exists(Path))
                    return;
                var loaded = new Dictionary<string, float>();
                foreach (string line in File.ReadAllLines(Path))
                {
                    int eq = line.LastIndexOf('=');
                    if (eq <= 0)
                        continue;
                    string key = line.Substring(0, eq).Trim(), text = line.Substring(eq + 1).Trim();
                    if (key == EnabledKey)
                    {
                        Enabled = text != "0";
                        continue;
                    }
                    if (key == SwitchKeyKey)
                    {
                        if (Enum.TryParse(text, out MyKeys switchKey))
                            SwitchKey = switchKey;
                        continue;
                    }
                    if (key == IceDustKey)
                    {
                        if (float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float dust))
                            IceDust = Math.Max(0f, Math.Min(1f, dust));
                        continue;
                    }
                    if (key.StartsWith("#", StringComparison.Ordinal) && key != BlocksKey)
                        continue; // a setting this version does not have (#antispin moved to each wheel's terminal)
                    if (float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float value))
                    {
                        if (key == BlocksKey)
                            BlockFriction = Clamp(value);
                        else
                            loaded[key] = Clamp(value);
                    }
                }
                materials = loaded;
            }
            catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is SecurityException)
            {
                // unreadable: the game's values
            }
        }

        // null when saved, else why not
        internal static string TrySave()
        {
            try
            {
                Save();
                return null;
            }
            catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is SecurityException)
            {
                return ex.Message;
            }
        }

        private static void Save()
        {
            Directory.CreateDirectory(System.IO.Path.GetDirectoryName(Path));
            var lines = new List<string>
            {
                EnabledKey + "=" + (Enabled ? "1" : "0"),
                SwitchKeyKey + "=" + SwitchKey,
                IceDustKey + "=" + IceDust.ToString(CultureInfo.InvariantCulture),
                BlocksKey + "=" + BlockFriction.ToString(CultureInfo.InvariantCulture),
            };
            foreach (var pair in materials)
                lines.Add(pair.Key + "=" + pair.Value.ToString(CultureInfo.InvariantCulture));
            File.WriteAllLines(Path, lines);
        }
    }
}
