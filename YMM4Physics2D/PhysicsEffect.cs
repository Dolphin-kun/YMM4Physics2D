using System.Collections.Immutable;
using System.ComponentModel;
using System.ComponentModel.DataAnnotations;
using YMM4Physics2D.Core.World;
using YMM4Physics2D.Shared;
using YMM4Physics2D.WorldSettings;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;
using YukkuriMovieMaker.Exo;
using YukkuriMovieMaker.ItemEditor.CustomVisibilityAttributes;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;
using YukkuriMovieMaker.Project;

namespace YMM4Physics2D
{
    internal enum BodyType
    {
        [Display(Name = nameof(Texts.Dynamic), Description = nameof(Texts.DynamicDescription), ResourceType = typeof(Texts))]
        Dynamic = 1,

        [Display(Name = nameof(Texts.Static), Description = nameof(Texts.StaticDescription), ResourceType = typeof(Texts))]
        Static = 2,

        [Display(Name = nameof(Texts.Liquid), Description = nameof(Texts.LiquidDescription), ResourceType = typeof(Texts))]
        Fluid = 4,
    }

    internal enum ShapeUpdateMode
    {
        [Display(Name = nameof(Texts.Once), Description = nameof(Texts.OnceDescription), ResourceType = typeof(Texts))]
        Once,

        [Display(Name = nameof(Texts.EveryFrame), Description = nameof(Texts.EveryFrameDescription), ResourceType = typeof(Texts))]
        EveryFrame,
    }

    [VideoEffect(nameof(Texts.PluginName), [nameof(Texts.PluginCategory)], ["物理", "物理エンジン", "重力", "衝突", "落下", "剛体", "液体", "分解", "Physics", "Rigid Body", "Gravity", "Collision"], ResourceType = typeof(Texts))]
    internal class PhysicsEffect : VideoEffectBase, ISceneAware
    {
        public PhysicsEffect()
        {
            worldConfig = WorldRegistry.Find(world);
            WorldRegistry.Register(this);
        }

        public override string Label => Texts.PluginName;

        internal Guid? SceneId { get; set; }

        Guid? ISceneAware.SceneId => SceneId;

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.World), Description = nameof(Texts.PhysicsWorldDescription), ResourceType = typeof(Texts))]
        [WorldNameEditor]
        public string World
        {
            get => world;
            set
            {
                if (!Set(ref world, value ?? string.Empty)) return;
                worldId = 0;
                WorldConfig = WorldRegistry.Find(world, this) ?? WorldConfig;
                WorldRegistry.Changed();
            }
        }
        string world = string.Empty;

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.ObjectName), Description = nameof(Texts.PhysicsObjectNameDescription), ResourceType = typeof(Texts))]
        [TextEditor(AcceptsReturn = false)]
        public string BodyName { get => bodyName; set => Set(ref bodyName, value ?? string.Empty); }
        string bodyName = string.Empty;

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.Kind), Description = nameof(Texts.BodyKindDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public BodyType BodyType { get => bodyType; set => Set(ref bodyType, value); }
        BodyType bodyType = BodyType.Dynamic;

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.Mass), Description = nameof(Texts.MassDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0.1, 100.0)]
        public Animation Mass { get; } = new Animation(20.0, 0.1, 1000.0);

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.Restitution), Description = nameof(Texts.RestitutionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 1.0)]
        public Animation Restitution { get; } = new Animation(0.5, 0, 1.0);

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.Friction), Description = nameof(Texts.FrictionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 1.0)]
        public Animation Friction { get; } = new Animation(0.5, 0, 1.0);

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.LinearDamping), Description = nameof(Texts.LinearDampingDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 0.5)]
        public Animation LinearDamping { get; } = new Animation(0.05, 0, 0.5);

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.AngularDamping), Description = nameof(Texts.AngularDampingDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0, 5.0)]
        public Animation AngularDamping { get; } = new Animation(3.0, 0, 5.0);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Viscosity), Description = nameof(Texts.ViscosityDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        public Animation FluidViscosity { get; } = new Animation(30, 0, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Cohesion), Description = nameof(Texts.CohesionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        public Animation FluidCohesion { get; } = new Animation(50, 0, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Smoothness), Description = nameof(Texts.SmoothnessDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        public Animation FluidSmoothness { get; } = new Animation(60, 0, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Gloss), Description = nameof(Texts.GlossDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 200)]
        public Animation FluidGloss { get; } = new Animation(100, 0, 500);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Drying), Description = nameof(Texts.DryingDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        public Animation FluidDrying { get; } = new Animation(50, 0, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Fluid)]
        [Display(GroupName = nameof(Texts.Liquid), Name = nameof(Texts.Resolution), Description = nameof(Texts.ResolutionDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 30, 600)]
        [DefaultValue(120d)]
        [Range(10, 3000)]
        public double FluidResolution { get => fluidResolution; set => Set(ref fluidResolution, value); }
        double fluidResolution = 120;

        [Display(GroupName = nameof(Texts.Attraction), Name = nameof(Texts.Attraction), Description = nameof(Texts.AttractionDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsAttractionEnabled { get => isAttractionEnabled; set => Set(ref isAttractionEnabled, value); }
        bool isAttractionEnabled;

        [ShowPropertyEditorWhen(nameof(IsAttractionEnabled), true)]
        [Display(GroupName = nameof(Texts.Attraction), Name = nameof(Texts.AttractionStrength), Description = nameof(Texts.AttractionStrengthDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "m/s²", -50.0, 50.0)]
        public Animation Attraction { get; } = new Animation(10.0, -10000.0, 10000.0);

        [ShowPropertyEditorWhen(nameof(IsAttractionEnabled), true)]
        [Display(GroupName = nameof(Texts.Attraction), Name = nameof(Texts.AttractionRange), Description = nameof(Texts.AttractionRangeDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px", 0.0, 2000.0)]
        public Animation AttractionRange { get; } = new Animation(500.0, 0.0, 100000.0);

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.Simplify), Description = nameof(Texts.SimplifyDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "px", 0.1, 5.0)]
        public Animation SimplifyTolerance { get; } = new Animation(1.5, 0.1, 5.0);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Static)]
        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.Separate), Description = nameof(Texts.SeparateDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsSeparate { get => isSeparate; set => Set(ref isSeparate, value); }
        bool isSeparate = false;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Static)]
        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.Margin), Description = nameof(Texts.MarginDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", "px", -10, 10)]
        [DefaultValue(0d)]
        [Range(-100, 100)]
        public double CollisionMargin { get => collisionMargin; set => Set(ref collisionMargin, value); }
        double collisionMargin = 0;

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.ShapeUpdate), Description = nameof(Texts.ShapeUpdateDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public ShapeUpdateMode ShapeUpdateMode { get => shapeUpdateMode; set => Set(ref shapeUpdateMode, value); }
        ShapeUpdateMode shapeUpdateMode = ShapeUpdateMode.Once;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Static)]
        [Display(GroupName = nameof(Texts.MotionBlur), Name = nameof(Texts.MotionBlur), Description = nameof(Texts.MotionBlurDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsMotionBlurEnabled { get => isMotionBlurEnabled; set => Set(ref isMotionBlurEnabled, value); }
        bool isMotionBlurEnabled;

        [ShowPropertyEditorWhen(nameof(IsMotionBlurEnabled), true)]
        [Display(GroupName = nameof(Texts.MotionBlur), Name = nameof(Texts.ShutterAngle), Description = nameof(Texts.ShutterAngleDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", 0, 360)]
        public Animation ShutterAngle { get; } = new Animation(180, 0, 7200);

        [ShowPropertyEditorWhen(nameof(IsMotionBlurEnabled), true)]
        [Display(GroupName = nameof(Texts.MotionBlur), Name = nameof(Texts.Samples), Description = nameof(Texts.SamplesDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 2, 64)]
        [DefaultValue(8d)]
        [Range(2, 256)]
        public double MotionBlurSamples { get => motionBlurSamples; set => Set(ref motionBlurSamples, value); }
        double motionBlurSamples = 8;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Static)]
        [Display(GroupName = nameof(Texts.PartEffects), Name = nameof(Texts.Empty), Description = nameof(Texts.Empty), ResourceType = typeof(Texts))]
        [VideoEffectSelector(PropertyEditorSize = PropertyEditorSize.FullWidth)]
        public ImmutableList<IVideoEffect> PartEffects { get => partEffects; set => Set(ref partEffects, value); }
        ImmutableList<IVideoEffect> partEffects = [];

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new PhysicsEffectProcessor(devices, this);
        }

        public double WorldId
        {
            get => worldId;
            set
            {
                worldId = value;
                if (value != 0 && world.Length == 0) world = ((int)value).ToString();
                worldConfig ??= WorldSettings.WorldSettings.Default.FindLegacy(world);
            }
        }
        double worldId;

        public WorldConfig? WorldConfig { get => worldConfig; set => Set(ref worldConfig, value); }
        WorldConfig? worldConfig;

        protected override IEnumerable<IAnimatable> GetAnimatables()
 => [Mass, Restitution, Friction, LinearDamping, AngularDamping, SimplifyTolerance, Attraction, AttractionRange, FluidViscosity, FluidCohesion, FluidSmoothness, FluidGloss, FluidDrying, ShutterAngle, .. PartEffects];

        public override IEnumerable<TimelineResource> GetResources()
        {
            foreach (var resource in base.GetResources()) yield return resource;
            foreach (var effect in PartEffects)
            {
                foreach (var resource in effect.GetResources()) yield return resource;
            }
        }

        public override IEnumerable<string> GetFiles()
        {
            foreach (var file in base.GetFiles()) yield return file;
            foreach (var effect in PartEffects)
            {
                foreach (var file in effect.GetFiles()) yield return file;
            }
        }

        public override void ReplaceFile(string from, string to)
        {
            base.ReplaceFile(from, to);
            foreach (var effect in PartEffects) effect.ReplaceFile(from, to);
        }

    }
}
