using System.Numerics;
using YMM4Physics2D.Core.World;
using YukkuriMovieMaker.Plugin;

namespace YMM4Physics2D.WorldSettings
{
    internal class WorldSettings : SettingsBase<WorldSettings>
    {
        public override SettingsCategory Category => SettingsCategory.None;
        public override string Name => Texts.WorldSettings;
        public override bool HasSettingView => false;
        public override object? SettingView => null;

        public List<LegacyWorldConfig> Configs { get; set; } = [];

        public WorldConfig? FindLegacy(string world)
        {
            int id = world.Length == 0 ? 0 : int.TryParse(world, out int parsed) ? parsed : -1;
            if (id < 0) return null;
            return Configs.FirstOrDefault(config => config.Id == id)?.ToConfig();
        }

        public override void Initialize()
        {
        }
    }

    internal class LegacyWorldConfig
    {
        public int Id { get; set; }
        public Vector2 Gravity { get; set; } = new Vector2(0f, 980.0f);
        public float GravityAngle { get; set; }
        public int Iterations { get; set; } = 4;
        public float MinVelocityForRestitution { get; set; } = 1.0f;
        public float PositionCorrectionPercent { get; set; } = 0.4f;
        public float PositionCorrectionSlop { get; set; } = 0.01f;
        public bool EnableWalls { get; set; }

        public WorldConfig ToConfig() => new()
        {
            Gravity = Gravity,
            GravityAngle = GravityAngle,
            Iterations = Iterations,
            MinVelocityForRestitution = MinVelocityForRestitution,
            PositionCorrectionPercent = PositionCorrectionPercent,
            PositionCorrectionSlop = PositionCorrectionSlop,
            WallTop = EnableWalls,
            WallBottom = EnableWalls,
            WallLeft = EnableWalls,
            WallRight = EnableWalls,
        };
    }
}
