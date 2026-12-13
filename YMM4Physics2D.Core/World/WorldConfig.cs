using System.Numerics;

namespace YMM4Physics2D.Core.World
{
    [Flags]
    public enum WallSides
    {
        None = 0,
        Top = 1,
        Bottom = 2,
        Left = 4,
        Right = 8,
    }

    public class WorldConfig
    {
        public Vector2 Gravity { get; set; } = new Vector2(0f, 980.0f);
        public float GravityAngle { get; set; }
        public int Iterations { get; set; } = 4;
        public float MinVelocityForRestitution { get; set; } = 1.0f;
        public float PositionCorrectionPercent { get; set; } = 0.4f;
        public float PositionCorrectionSlop { get; set; } = 0.01f;
        public bool WallTop { get; set; }
        public bool WallBottom { get; set; }
        public bool WallLeft { get; set; }
        public bool WallRight { get; set; }

        public WallSides Walls =>
            (WallTop ? WallSides.Top : WallSides.None)
            | (WallBottom ? WallSides.Bottom : WallSides.None)
            | (WallLeft ? WallSides.Left : WallSides.None)
            | (WallRight ? WallSides.Right : WallSides.None);

        public WorldConfig Clone() => (WorldConfig)MemberwiseClone();
    }
}
