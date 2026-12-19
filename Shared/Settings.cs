using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security;
using VRage.Game;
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

        private const string BlocksKey = "#blocks", EnabledKey = "#enabled", SwitchKeyKey = "#switchkey", DustKey = "#dust",
            ShiftKey = "#shiftantispin", FullSteeringKey = "#fullsteering";

        // whether wheels steer their full angle at any speed (SteeringPatch); the game narrows it with speed
        internal static volatile bool FullSteering = false;

        // whether holding Shift turns anti-spin off on every wheel of the grid the player controls (AntiSpinSwitch.Held)
        internal static volatile bool ShiftTurnsAntiSpinOff = true;

        // the size of the dust wheels throw up, times the game's. A look, not physics: no game value to derive it from
        internal const float DefaultDust = 0.3f;
        internal static volatile float Dust = DefaultDust;

        // the key that switches Enabled, pressed without Shift, Ctrl or Alt. The one right of L (' or Ä): no game control
        // and no Rich HUD bind has it (Rich HUD Master: F1, F2); every letter is a game control
        internal const MyKeys DefaultSwitchKey = MyKeys.OemQuotes;
        internal static MyKeys SwitchKey = DefaultSwitchKey;

        // false: every patch leaves wheels to the game
        internal static volatile bool Enabled = true;

        private static volatile Dictionary<string, float> materials = new Dictionary<string, float>();
        internal static volatile float BlockFriction = 1f;

        // the settings file: the plugin's own in Pulsar's data folder when Pulsar loads it (UseFile), else in the game's
        // user data (a server, or a plugin loaded otherwise)
        private static string pulsarFile;
        private static string StorageFile => System.IO.Path.Combine(MyFileSystem.UserDataPath, "Storage", "RealWheelPhysics.cfg");
        private static string Path => pulsarFile ?? StorageFile;

        internal static void UseFile(string file) => pulsarFile = file;

        // ice grips at least this much unless the player sets otherwise: the game gives most of its ice 0.15, slippery
        // past what is fun to drive on (VoxelMaterials: Ice_01-03, AlienIce, AlienIce_03, IceEuropa2 0.15, TritonIce 0.35;
        // the planets' Ice 0.65 keeps its own)
        internal const float IceFriction = 0.5f;

        // a voxel material's friction for wheels when the player has not set it: the game's, ice at least IceFriction
        internal static float DefaultFriction(MyVoxelMaterialDefinition material) =>
            material.MaterialTypeName == "Ice" ? Math.Max(material.Friction, IceFriction) : material.Friction;

        // a voxel material's friction for wheels: the player's value, or the default
        internal static float MaterialFriction(MyVoxelMaterialDefinition material) =>
            materials.TryGetValue(material.Id.SubtypeName, out float value) ? value : DefaultFriction(material);

        internal static void SetMaterial(string subtypeId, float? value)
        {
            var copy = new Dictionary<string, float>(materials);
            if (value.HasValue)
                copy[subtypeId] = Clamp(value.Value);
            else
                copy.Remove(subtypeId);
            materials = copy;
        }

        // every voxel material back to the game's own friction (ice too, so it is set where the default differs), blocks
        // 1, the default dust
        internal static void ResetToGame(IEnumerable<MyVoxelMaterialDefinition> all)
        {
            var copy = new Dictionary<string, float>();
            foreach (var material in all)
                if (Math.Abs(DefaultFriction(material) - material.Friction) >= 0.005f)
                    copy[material.Id.SubtypeName] = Clamp(material.Friction);
            materials = copy;
            BlockFriction = 1f;
            Dust = DefaultDust;
        }

        // every voxel material back to the plugin's default friction (DefaultFriction: ice at least IceFriction), blocks 1,
        // the default dust
        internal static void ResetToPlugin()
        {
            materials = new Dictionary<string, float>();
            BlockFriction = 1f;
            Dust = DefaultDust;
        }

        private static float Clamp(float value) => Math.Max(MinFriction, Math.Min(MaxFriction, value));

        internal static void Load()
        {
            try
            {
                // a file from before Pulsar's folder was used is read once, then saved there
                string file = File.Exists(Path) ? Path : File.Exists(StorageFile) ? StorageFile : null;
                if (file == null)
                    return;
                var loaded = new Dictionary<string, float>();
                foreach (string line in File.ReadAllLines(file))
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
                    if (key == FullSteeringKey)
                    {
                        FullSteering = text != "0";
                        continue;
                    }
                    if (key == ShiftKey)
                    {
                        ShiftTurnsAntiSpinOff = text != "0";
                        continue;
                    }
                    if (key == DustKey)
                    {
                        if (float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float dust))
                            Dust = Math.Max(0f, Math.Min(1f, dust));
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
                ShiftKey + "=" + (ShiftTurnsAntiSpinOff ? "1" : "0"),
                FullSteeringKey + "=" + (FullSteering ? "1" : "0"),
                DustKey + "=" + Dust.ToString(CultureInfo.InvariantCulture),
                BlocksKey + "=" + BlockFriction.ToString(CultureInfo.InvariantCulture),
            };
            foreach (var pair in materials)
                lines.Add(pair.Key + "=" + pair.Value.ToString(CultureInfo.InvariantCulture));
            File.WriteAllLines(Path, lines);
        }
    }
}
