using System.ComponentModel.DataAnnotations;
using System.Numerics;
using System.Windows.Media;
using YMM4Physics2D.Core.World;
using YMM4Physics2D.Shared;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;
using YukkuriMovieMaker.Exo;
using YukkuriMovieMaker.ItemEditor.CustomVisibilityAttributes;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;

namespace YMM4Physics2D.Joints
{
    internal enum JointType
    {
        [Display(Name = nameof(Texts.Rope), Description = nameof(Texts.RopeDescription), ResourceType = typeof(Texts))]
        Rope = 1,

        [Display(Name = nameof(Texts.Rod), Description = nameof(Texts.RodDescription), ResourceType = typeof(Texts))]
        Distance = 2,

        [Display(Name = nameof(Texts.Spring), Description = nameof(Texts.SpringDescription), ResourceType = typeof(Texts))]
        Spring = 4,

        [Display(Name = nameof(Texts.Hinge), Description = nameof(Texts.HingeDescription), ResourceType = typeof(Texts))]
        Hinge = 8,

        [Display(Name = nameof(Texts.Weld), Description = nameof(Texts.WeldDescription), ResourceType = typeof(Texts))]
        Weld = 16,

        [Display(Name = nameof(Texts.Slider), Description = nameof(Texts.SliderDescription), ResourceType = typeof(Texts))]
        Slider = 32,
    }

    internal enum JointLineStyle
    {
        [Display(Name = nameof(Texts.LineStyleSolid), ResourceType = typeof(Texts))]
        Solid = 0,

        [Display(Name = nameof(Texts.LineStyleSpring), ResourceType = typeof(Texts))]
        Spring = 1,

        [Display(Name = nameof(Texts.LineStyleChain), ResourceType = typeof(Texts))]
        Chain = 2,

        [Display(Name = nameof(Texts.LineStyleRope), ResourceType = typeof(Texts))]
        Rope = 3,
    }

    internal enum JointTargetMode
    {
        [Display(Name = nameof(Texts.PointInAir), Description = nameof(Texts.PointInAirDescription), ResourceType = typeof(Texts))]
        FixedPoint = 1,

        [Display(Name = nameof(Texts.ByLayer), Description = nameof(Texts.ByLayerDescription), ResourceType = typeof(Texts))]
        Layer = 2,

        [Display(Name = nameof(Texts.ByObjectName), Description = nameof(Texts.ByObjectNameDescription), ResourceType = typeof(Texts))]
        Name = 4,

        [Display(Name = nameof(Texts.PreviousItem), Description = nameof(Texts.PreviousItemDescription), ResourceType = typeof(Texts))]
        Previous = 8,
    }

    [VideoEffect(nameof(Texts.PhysicsJoint), [nameof(Texts.PluginCategory)], ["物理", "ジョイント", "ひも", "棒", "ばね", "ヒンジ", "固定", "つなぐ", "連結", "Physics", "Joint", "Rope", "Spring", "Hinge"], ResourceType = typeof(Texts))]
    internal class JointEffect : VideoEffectBase, ISceneAware
    {
        public override string Label => string.Format(Texts.LabelFormat, Texts.PhysicsJoint, $"{GetDisplayName(JointType)} → {TargetDescription}");

        private string TargetDescription => TargetMode switch
        {
            JointTargetMode.Layer => string.Format(Texts.LayerNumber, (int)TargetLayer),
            JointTargetMode.Name => string.IsNullOrEmpty(TargetName) ? Texts.ObjectNameNotSet : TargetName,
            JointTargetMode.Previous => Texts.PreviousCharacter,
            _ => Texts.PointInAir,
        };

        [Display(GroupName = nameof(Texts.PhysicsJoint), Name = nameof(Texts.ConnectTo), Description = nameof(Texts.ConnectToDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public JointTargetMode TargetMode { get => targetMode; set => Set(ref targetMode, value, nameof(TargetMode), nameof(Label)); }
        JointTargetMode targetMode = JointTargetMode.FixedPoint;

        [ShowPropertyEditorWhen(nameof(TargetMode), JointTargetMode.Layer)]
        [Display(GroupName = nameof(Texts.PhysicsJoint), Name = nameof(Texts.Layer), Description = nameof(Texts.JointLayerDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 1, 20)]
        [Range(1, 1000)]
        public double TargetLayer { get => targetLayer; set => Set(ref targetLayer, value, nameof(TargetLayer), nameof(Label)); }
        double targetLayer = 1;

        [ShowPropertyEditorWhen(nameof(TargetMode), JointTargetMode.Name)]
        [Display(GroupName = nameof(Texts.PhysicsJoint), Name = nameof(Texts.ObjectName), Description = nameof(Texts.JointObjectNameDescription), ResourceType = typeof(Texts))]
        [NameEditor]
        public string TargetName { get => targetName; set => Set(ref targetName, value ?? string.Empty, nameof(TargetName), nameof(Label)); }
        string targetName = string.Empty;

        public bool ShowMotorOptions => JointType is JointType.Hinge or JointType.Slider && EnableMotor;
        public bool ShowLimitOptions => JointType is JointType.Hinge or JointType.Slider && EnableLimit;

        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.Kind), Description = nameof(Texts.Connection), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public JointType JointType { get => jointType; set => Set(ref jointType, value, nameof(JointType), nameof(Label), nameof(ShowMotorOptions), nameof(ShowLimitOptions)); }
        JointType jointType = JointType.Rope;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Rope | JointType.Distance | JointType.Spring)]
        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.Length), Description = nameof(Texts.LengthDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px", 0, 1000)]
        [Range(0, 100000)]
        public double Length { get => length; set => Set(ref length, value); }
        double length;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Spring)]
        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.SpringStiffness), Description = nameof(Texts.SpringStiffnessDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", nameof(Texts.TimesPerSecond), 0.1, 10, ResourceType = typeof(Texts))]
        [Range(0.01, 100)]
        public double Frequency { get => frequency; set => Set(ref frequency, value); }
        double frequency = 2.0;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Spring)]
        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.SpringDamping), Description = nameof(Texts.SpringDampingDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F2", "", 0, 2)]
        [Range(0, 100)]
        public double DampingRatio { get => dampingRatio; set => Set(ref dampingRatio, value); }
        double dampingRatio = 0.3;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Slider)]
        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.SlideAngle), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "°", -180, 180)]
        public double SlideAngle { get => slideAngle; set => Set(ref slideAngle, value); }
        double slideAngle;

        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.BreakForce), Description = nameof(Texts.BreakForceDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 0, 50000)]
        [Range(0, 10000000)]
        public double BreakForce { get => breakForce; set => Set(ref breakForce, value); }
        double breakForce;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Hinge | JointType.Slider)]
        [Display(GroupName = nameof(Texts.JointMotor), Name = nameof(Texts.EnableMotor), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool EnableMotor { get => enableMotor; set => Set(ref enableMotor, value, nameof(EnableMotor), nameof(ShowMotorOptions)); }
        bool enableMotor;

        [ShowPropertyEditorWhen(nameof(ShowMotorOptions), true)]
        [Display(GroupName = nameof(Texts.JointMotor), Name = nameof(Texts.MotorSpeed), Description = nameof(Texts.MotorSpeedDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", -720, 720)]
        public double MotorSpeed { get => motorSpeed; set => Set(ref motorSpeed, value); }
        double motorSpeed = 180;

        [ShowPropertyEditorWhen(nameof(ShowMotorOptions), true)]
        [Display(GroupName = nameof(Texts.JointMotor), Name = nameof(Texts.MaxMotorForce), Description = nameof(Texts.MaxMotorForceDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 0, 50000)]
        [Range(0, 10000000)]
        public double MaxMotorForce { get => maxMotorForce; set => Set(ref maxMotorForce, value); }
        double maxMotorForce;

        [ShowPropertyEditorWhen(nameof(JointType), JointType.Hinge | JointType.Slider)]
        [Display(GroupName = nameof(Texts.JointLimit), Name = nameof(Texts.EnableLimit), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool EnableLimit { get => enableLimit; set => Set(ref enableLimit, value, nameof(EnableLimit), nameof(ShowLimitOptions)); }
        bool enableLimit;

        [ShowPropertyEditorWhen(nameof(ShowLimitOptions), true)]
        [Display(GroupName = nameof(Texts.JointLimit), Name = nameof(Texts.LowerLimit), Description = nameof(Texts.LimitRangeDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", -360, 360)]
        public double LowerLimit { get => lowerLimit; set => Set(ref lowerLimit, value); }
        double lowerLimit = -45;

        [ShowPropertyEditorWhen(nameof(ShowLimitOptions), true)]
        [Display(GroupName = nameof(Texts.JointLimit), Name = nameof(Texts.UpperLimit), Description = nameof(Texts.LimitRangeDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", -360, 360)]
        public double UpperLimit { get => upperLimit; set => Set(ref upperLimit, value); }
        double upperLimit = 45;

        [ShowPropertyEditorWhen(nameof(TargetMode), JointTargetMode.Layer | JointTargetMode.Name | JointTargetMode.Previous)]
        [Display(GroupName = nameof(Texts.Connection), Name = nameof(Texts.CollideConnected), Description = nameof(Texts.CollideConnectedDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool CollideConnected { get => collideConnected; set => Set(ref collideConnected, value); }
        bool collideConnected = false;

        [Display(GroupName = nameof(Texts.AnchorPosition), Name = nameof(Texts.SelfAnchorX), Description = nameof(Texts.SelfAnchorDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px", -500, 500)]
        public double AnchorX { get => anchorX; set => Set(ref anchorX, value); }
        double anchorX;

        [Display(GroupName = nameof(Texts.AnchorPosition), Name = nameof(Texts.SelfAnchorY), Description = nameof(Texts.SelfAnchorDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px", -500, 500)]
        public double AnchorY { get => anchorY; set => Set(ref anchorY, value); }
        double anchorY;

        [Display(GroupName = nameof(Texts.AnchorPosition), Name = nameof(Texts.OtherAnchorX), Description = nameof(Texts.OtherAnchorDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px", -500, 500)]
        public double TargetAnchorX { get => targetAnchorX; set => Set(ref targetAnchorX, value); }
        double targetAnchorX;

        [Display(GroupName = nameof(Texts.AnchorPosition), Name = nameof(Texts.OtherAnchorY), Description = nameof(Texts.OtherAnchorDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px", -500, 500)]
        public double TargetAnchorY { get => targetAnchorY; set => Set(ref targetAnchorY, value); }
        double targetAnchorY = -200;

        [Display(GroupName = nameof(Texts.Display), Name = nameof(Texts.LineWidth), Description = nameof(Texts.LineWidthDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", "px", 0, 20)]
        [Range(0, 1000)]
        public double LineWidth { get => lineWidth; set => Set(ref lineWidth, value); }
        double lineWidth = 3;

        [Display(GroupName = nameof(Texts.Display), Name = nameof(Texts.LineColor), Description = nameof(Texts.LineColorDescription), ResourceType = typeof(Texts))]
        [ColorPicker]
        public Color LineColor { get => lineColor; set => Set(ref lineColor, value); }
        Color lineColor = Colors.White;

        [Display(GroupName = nameof(Texts.Display), Name = nameof(Texts.LineStyle), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public JointLineStyle LineStyle { get => lineStyle; set => Set(ref lineStyle, value); }
        JointLineStyle lineStyle = JointLineStyle.Solid;

        internal Guid? SceneId { get; set; }

        Guid? ISceneAware.SceneId => SceneId;

        internal JointDefinition CreateDefinition()
        {
            return new JointDefinition(
                (Core.World.JointType)JointType,
                (Core.World.JointTargetMode)TargetMode,
                TargetName,
                (int)TargetLayer,
                new Vector2((float)AnchorX, (float)AnchorY),
                new Vector2((float)TargetAnchorX, (float)TargetAnchorY),
                (float)Length,
                (float)Frequency,
                (float)DampingRatio,
                CollideConnected,
                (float)LineWidth,
                (uint)(LineColor.A << 24 | LineColor.R << 16 | LineColor.G << 8 | LineColor.B),
                (Core.World.JointLineStyle)LineStyle,
                EnableMotor,
                (float)MotorSpeed,
                (float)MaxMotorForce,
                EnableLimit,
                (float)LowerLimit,
                (float)UpperLimit,
                (float)BreakForce,
                (float)SlideAngle);
        }

        private static string GetDisplayName(JointType value) => value switch
        {
            JointType.Rope => Texts.Rope,
            JointType.Distance => Texts.Rod,
            JointType.Spring => Texts.Spring,
            JointType.Hinge => Texts.Hinge,
            JointType.Weld => Texts.Weld,
            JointType.Slider => Texts.Slider,
            _ => value.ToString(),
        };

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new JointEffectProcessor(this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [];
    }
}
