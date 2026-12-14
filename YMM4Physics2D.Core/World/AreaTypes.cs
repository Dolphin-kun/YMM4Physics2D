using System.Numerics;

namespace YMM4Physics2D.Core.World
{
    public enum AreaKind
    {
        Wind = 1,
        Water = 2,
        Trigger = 4,
        World = 8,
        Impulse = 16,
        Vortex = 32,
        GravityZone = 64,
        Conveyor = 128,
        SurfaceZone = 256,
    }

    public enum ImpulseMode
    {
        Explode = 1,
        Implode = 2,
        Directional = 4,
    }

    public enum TriggerAction
    {
        Vanish = 1,
        Freeze = 2,
        Launch = 4,
        Warp = 8,
    }

    public readonly record struct AreaDefinition(AreaKind Kind, TriggerAction Action, string TargetName, bool KeepVelocity);

    public readonly record struct AreaParameters(
        float FlowAngle,
        float FlowSpeed,
        float Strength,
        float Turbulence,
        float Buoyancy,
        float Drag,
        float LaunchAngle,
        float LaunchSpeed,
        Vector2 WarpOffset,
        float FadeSeconds,
        Vector2 Gravity = default,
        WallSides Walls = WallSides.None,
        ImpulseMode ImpulseMode = ImpulseMode.Explode,
        float ImpulseRadius = 0f,
        float ImpulseFalloff = 1f,
        float ImpulseSpin = 0f,
        int ImpulseDelayFrames = 0,
        int ImpulseIntervalFrames = 0);

    public delegate AreaParameters AreaParameterProvider(int localFrame, int length, int fps);

    public readonly record struct AreaBounds(float Left, float Top, float Right, float Bottom)
    {
        public bool IsEmpty => Right <= Left || Bottom <= Top;
        public Vector2 Center => new((Left + Right) / 2f, (Top + Bottom) / 2f);
    }
}
