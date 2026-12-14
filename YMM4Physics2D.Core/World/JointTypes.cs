using System.Numerics;

namespace YMM4Physics2D.Core.World
{
    public enum JointType
    {
        Rope = 1,
        Distance = 2,
        Spring = 4,
        Hinge = 8,
        Weld = 16,
        Slider = 32,
    }

    public enum JointLineStyle
    {
        Solid = 0,
        Spring = 1,
        Chain = 2,
        Rope = 3,
    }

    public enum JointTargetMode
    {
        FixedPoint = 1,
        Layer = 2,
        Name = 4,
        Previous = 8,
    }

    public readonly record struct JointDefinition(
        JointType Type,
        JointTargetMode TargetMode,
        string TargetName,
        int TargetLayer,
        Vector2 AnchorA,
        Vector2 AnchorB,
        float Length,
        float Frequency,
        float DampingRatio,
        bool CollideConnected,
        float LineWidth,
        uint LineColor,
        JointLineStyle LineStyle = JointLineStyle.Solid,
        bool EnableMotor = false,
        float MotorSpeed = 0f,
        float MaxMotorForce = 0f,
        bool EnableLimit = false,
        float LowerLimit = -45f,
        float UpperLimit = 45f,
        float BreakForce = 0f,
        float SlideAngle = 0f);

    public readonly record struct JointLine(
        Vector2 Start,
        Vector2 End,
        float Width,
        uint Color,
        JointLineStyle Style = JointLineStyle.Solid,
        float RestLength = 0f);

    public readonly record struct JointFrame(
        object Key,
        Vector2 PointA,
        Vector2 PointB,
        bool IsConnected,
        Matrix3x2 ToAnchorA,
        Matrix3x2 ToAnchorB,
        float LineWidth,
        uint LineColor,
        JointLineStyle LineStyle = JointLineStyle.Solid,
        float RestLength = 0f);
}
