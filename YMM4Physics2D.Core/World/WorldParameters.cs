using System.Drawing;
using System.Numerics;

namespace YMM4Physics2D.Core.World
{
    public readonly record struct WorldParameters(
        Vector2 Gravity,
        int Iterations,
        int SnapshotInterval,
        float MinVelocityForRestitution,
        float PositionCorrectionPercent,
        float PositionCorrectionSlop,
        WallSides Walls,
        Size ScreenSize,
        int Fps)
    {
        public static WorldParameters Create(WorldConfig? config, Size screenSize, int fps)
        {
            config ??= new WorldConfig();
            fps = Math.Max(1, fps);
            return new WorldParameters(
                config.Gravity,
                Math.Max(1, config.Iterations),
                Math.Max(1, fps / 2),
                config.MinVelocityForRestitution,
                config.PositionCorrectionPercent,
                config.PositionCorrectionSlop,
                config.Walls,
                screenSize,
                fps);
        }
    }
}
