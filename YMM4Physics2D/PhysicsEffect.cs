using System.Collections.Immutable;
using System.ComponentModel;
using System.ComponentModel.DataAnnotations;
using System.Windows.Media;
using YMM4Physics2D.Core.Shapes;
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

        [Display(Name = nameof(Texts.SoftBody), Description = nameof(Texts.SoftBodyDescription), ResourceType = typeof(Texts))]
        SoftBody = 8,
    }

    internal enum ShatterMode
    {
        [Display(Name = nameof(Texts.ShatterVoronoi), ResourceType = typeof(Texts))]
        Voronoi = 0,

        [Display(Name = nameof(Texts.ShatterGrid), ResourceType = typeof(Texts))]
        Grid = 1,
    }

    internal enum BakeMode
    {
        [Display(Name = nameof(Texts.BakeOff), ResourceType = typeof(Texts))]
        Off = 0,

        [Display(Name = nameof(Texts.BakeLockCache), ResourceType = typeof(Texts))]
        LockCache = 1,

        [Display(Name = nameof(Texts.BakeExportJson), ResourceType = typeof(Texts))]
        ExportJson = 2,

        [Display(Name = nameof(Texts.BakeImportJson), ResourceType = typeof(Texts))]
        ImportJson = 4,
    }

    internal enum MaterialPreset
    {
        [Display(Name = nameof(Texts.MaterialCustom), ResourceType = typeof(Texts))]
        Custom,

        [Display(Name = nameof(Texts.MaterialRubber), ResourceType = typeof(Texts))]
        Rubber,

        [Display(Name = nameof(Texts.MaterialIce), ResourceType = typeof(Texts))]
        Ice,

        [Display(Name = nameof(Texts.MaterialIron), ResourceType = typeof(Texts))]
        Iron,

        [Display(Name = nameof(Texts.MaterialWood), ResourceType = typeof(Texts))]
        Wood,

        [Display(Name = nameof(Texts.MaterialSuperBall), ResourceType = typeof(Texts))]
        SuperBall,

        [Display(Name = nameof(Texts.MaterialFeather), ResourceType = typeof(Texts))]
        Feather,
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

        private int activeProcessors;
        private bool hadProcessor;

        internal bool IsRetired => hadProcessor && Volatile.Read(ref activeProcessors) <= 0;

        internal void OnProcessorCreated()
        {
            hadProcessor = true;
            Interlocked.Increment(ref activeProcessors);
        }

        internal void OnProcessorDisposed()
        {
            Interlocked.Decrement(ref activeProcessors);
        }

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.World), Description = nameof(Texts.PhysicsWorldDescription), ResourceType = typeof(Texts))]
        [WorldNameEditor]
        public string World
        {
            get => world;
            set
            {
                if (!Set(ref world, value ?? string.Empty)) return;
                worldId = 0;
                Core.PhysicsManager.RegisterWorldName(world);
                if (bodyName.Length > 0 && IsDuplicateBodyName(bodyName))
                {
                    bodyName = string.Empty;
                    OnPropertyChanged(nameof(BodyName));
                }
                WorldConfig = WorldRegistry.Find(world, this) ?? WorldConfig;
                WorldRegistry.Changed();
            }
        }
        string world = string.Empty;

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.ObjectName), Description = nameof(Texts.PhysicsObjectNameDescription), ResourceType = typeof(Texts))]
        [TextEditor(AcceptsReturn = false)]
        public string BodyName
        {
            get => bodyName;
            set
            {
                string next = (value ?? string.Empty).Trim();
                if (next == bodyName) return;
                if (next.Length > 0 && IsDuplicateBodyName(next))
                {
                    OnPropertyChanged(nameof(BodyName));
                    return;
                }
                Set(ref bodyName, next);
            }
        }
        string bodyName = string.Empty;

        private bool IsDuplicateBodyName(string candidate)
        {
            return WorldRegistry.HasOtherBodyName(world, candidate, this)
                || Core.PhysicsManager.HasOtherBodyName(SceneId, world, candidate, this);
        }

        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.Kind), Description = nameof(Texts.BodyKindDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public BodyType BodyType
        {
            get => bodyType;
            set => Set(ref bodyType, value, nameof(BodyType), nameof(ShowShatterOptions), nameof(ShowEmitterOptions), nameof(ShowTrailOptions));
        }
        BodyType bodyType = BodyType.Dynamic;

        [Newtonsoft.Json.JsonIgnore]
        [Display(GroupName = nameof(Texts.PluginName), Name = nameof(Texts.MaterialPreset), Description = nameof(Texts.MaterialPresetDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public MaterialPreset MaterialPreset
        {
            get => materialPreset;
            set
            {
                if (!Set(ref materialPreset, value)) return;
                ApplyMaterialPreset(value);
            }
        }
        MaterialPreset materialPreset = MaterialPreset.Custom;

        private void ApplyMaterialPreset(MaterialPreset preset)
        {
            (double mass, double restitution, double friction, double linearDamping, double angularDamping)? values = preset switch
            {
                MaterialPreset.Rubber => (15.0, 0.85, 0.9, 0.04, 2.0),
                MaterialPreset.Ice => (20.0, 0.15, 0.02, 0.01, 0.5),
                MaterialPreset.Iron => (80.0, 0.2, 0.4, 0.02, 1.5),
                MaterialPreset.Wood => (25.0, 0.35, 0.6, 0.05, 2.5),
                MaterialPreset.SuperBall => (10.0, 0.98, 0.7, 0.01, 0.5),
                MaterialPreset.Feather => (1.0, 0.1, 0.3, 0.45, 4.5),
                _ => null,
            };
            if (values is not { } v) return;
            SetAnimationValue(Mass, v.mass);
            SetAnimationValue(Restitution, v.restitution);
            SetAnimationValue(Friction, v.friction);
            SetAnimationValue(LinearDamping, v.linearDamping);
            SetAnimationValue(AngularDamping, v.angularDamping);
        }

        private static void SetAnimationValue(Animation animation, double value)
        {
            if (animation.Values.Count > 0) animation.Values[0].Value = value;
        }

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

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Fluid | BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.InitialVelocity), Name = nameof(Texts.InitialSpeed), Description = nameof(Texts.InitialSpeedDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px/s", 0, 2000)]
        public Animation InitialSpeed { get; } = new Animation(0, -100000, 100000);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.Fluid | BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.InitialVelocity), Name = nameof(Texts.InitialAngle), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", -180, 180)]
        public Animation InitialAngle { get; } = new Animation(0, -100000, 100000);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic)]
        [Display(GroupName = nameof(Texts.InitialVelocity), Name = nameof(Texts.InitialAngularVelocity), Description = nameof(Texts.InitialAngularVelocityDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°/s", -720, 720)]
        public Animation InitialAngularVelocity { get; } = new Animation(0, -100000, 100000);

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

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.SoftBody), Name = nameof(Texts.SoftStiffness), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 5, 100)]
        public Animation SoftStiffness { get; } = new Animation(60, 5, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.SoftBody), Name = nameof(Texts.SoftDamping), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        public Animation SoftDamping { get; } = new Animation(30, 0, 100);

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.SoftBody), Name = nameof(Texts.SoftGridSize), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 2, 10)]
        [DefaultValue(4d)]
        [Range(2, 10)]
        public double SoftGridSize { get => softGridSize; set => Set(ref softGridSize, value); }
        double softGridSize = 4;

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

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.CollisionGroup), Description = nameof(Texts.CollisionGroupDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 0, 8)]
        [DefaultValue(0d)]
        [Range(0, 8)]
        public double CollisionGroup { get => collisionGroup; set => Set(ref collisionGroup, value); }
        double collisionGroup;

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.CollideSameGroup), Description = nameof(Texts.CollideSameGroupDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool CollideSameGroup { get => collideSameGroup; set => Set(ref collideSameGroup, value); }
        bool collideSameGroup = true;

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.CollideOtherGroups), Description = nameof(Texts.CollideOtherGroupsDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool CollideOtherGroups { get => collideOtherGroups; set => Set(ref collideOtherGroups, value); }
        bool collideOtherGroups = true;

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.CollisionTriggerName), Description = nameof(Texts.CollisionTriggerNameDescription), ResourceType = typeof(Texts))]
        [TextEditor(AcceptsReturn = false)]
        public string CollisionTriggerName { get => collisionTriggerName; set => Set(ref collisionTriggerName, value ?? string.Empty); }
        string collisionTriggerName = string.Empty;

        [Display(GroupName = nameof(Texts.Collision), Name = nameof(Texts.CollisionThreshold), Description = nameof(Texts.CollisionThresholdDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px/s", 0, 2000)]
        [DefaultValue(200d)]
        [Range(0, 100000)]
        public double CollisionThreshold { get => collisionThreshold; set => Set(ref collisionThreshold, value); }
        double collisionThreshold = 200;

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

        [Newtonsoft.Json.JsonIgnore]
        public bool ShowShatterOptions => BodyType == BodyType.Dynamic && IsShatterEnabled;

        [Newtonsoft.Json.JsonIgnore]
        public bool ShowEmitterOptions => BodyType == BodyType.Dynamic && IsEmitterEnabled;

        [Newtonsoft.Json.JsonIgnore]
        public bool ShowTrailOptions => BodyType is BodyType.Dynamic or BodyType.SoftBody && IsTrailEnabled;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.Shatter), Description = nameof(Texts.ShatterDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsShatterEnabled { get => isShatterEnabled; set => Set(ref isShatterEnabled, value, nameof(IsShatterEnabled), nameof(ShowShatterOptions)); }
        bool isShatterEnabled;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterMode), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public ShatterMode ShatterMode { get => shatterMode; set => Set(ref shatterMode, value); }
        ShatterMode shatterMode = ShatterMode.Voronoi;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterPieces), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 2, 48)]
        [DefaultValue(12d)]
        [Range(2, 64)]
        public double ShatterPieces { get => shatterPieces; set => Set(ref shatterPieces, value); }
        double shatterPieces = 12;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterSeed), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 1, 999)]
        [DefaultValue(1d)]
        [Range(0, 100000)]
        public double ShatterSeed { get => shatterSeed; set => Set(ref shatterSeed, value); }
        double shatterSeed = 1;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterThreshold), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px/s", 0, 2000)]
        [DefaultValue(400d)]
        [Range(0, 100000)]
        public double ShatterThreshold { get => shatterThreshold; set => Set(ref shatterThreshold, value); }
        double shatterThreshold = 400;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterForceFrame), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "f", 0, 300)]
        [DefaultValue(0d)]
        [Range(0, 100000)]
        public double ShatterForceFrame { get => shatterForceFrame; set => Set(ref shatterForceFrame, value); }
        double shatterForceFrame;

        [ShowPropertyEditorWhen(nameof(ShowShatterOptions), true)]
        [Display(GroupName = nameof(Texts.Shatter), Name = nameof(Texts.ShatterSpread), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "px/s", 0, 1500)]
        [DefaultValue(200d)]
        [Range(0, 100000)]
        public double ShatterSpread { get => shatterSpread; set => Set(ref shatterSpread, value); }
        double shatterSpread = 200;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.Emitter), Description = nameof(Texts.EmitterDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsEmitterEnabled { get => isEmitterEnabled; set => Set(ref isEmitterEnabled, value, nameof(IsEmitterEnabled), nameof(ShowEmitterOptions)); }
        bool isEmitterEnabled;

        [ShowPropertyEditorWhen(nameof(ShowEmitterOptions), true)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.EmitRate), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", nameof(Texts.TimesPerSecond), 0.5, 30, ResourceType = typeof(Texts))]
        [DefaultValue(5d)]
        [Range(0, 120)]
        public double EmitRate { get => emitRate; set => Set(ref emitRate, value); }
        double emitRate = 5;

        [ShowPropertyEditorWhen(nameof(ShowEmitterOptions), true)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.MaxEmitCount), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "", 1, 100)]
        [DefaultValue(30d)]
        [Range(1, 200)]
        public double MaxEmitCount { get => maxEmitCount; set => Set(ref maxEmitCount, value); }
        double maxEmitCount = 30;

        [ShowPropertyEditorWhen(nameof(ShowEmitterOptions), true)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.EmitSpreadAngle), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "°", 0, 360)]
        [DefaultValue(30d)]
        [Range(0, 360)]
        public double EmitSpreadAngle { get => emitSpreadAngle; set => Set(ref emitSpreadAngle, value); }
        double emitSpreadAngle = 30;

        [ShowPropertyEditorWhen(nameof(ShowEmitterOptions), true)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.EmitSpeedVariance), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "%", 0, 100)]
        [DefaultValue(20d)]
        [Range(0, 100)]
        public double EmitSpeedVariance { get => emitSpeedVariance; set => Set(ref emitSpeedVariance, value); }
        double emitSpeedVariance = 20;

        [ShowPropertyEditorWhen(nameof(ShowEmitterOptions), true)]
        [Display(GroupName = nameof(Texts.Emitter), Name = nameof(Texts.EmitLifetime), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", nameof(Texts.Seconds), 0, 10, ResourceType = typeof(Texts))]
        [DefaultValue(0d)]
        [Range(0, 1000)]
        public double EmitLifetime { get => emitLifetime; set => Set(ref emitLifetime, value); }
        double emitLifetime;

        [ShowPropertyEditorWhen(nameof(BodyType), BodyType.Dynamic | BodyType.SoftBody)]
        [Display(GroupName = nameof(Texts.Trail), Name = nameof(Texts.Trail), Description = nameof(Texts.TrailDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool IsTrailEnabled { get => isTrailEnabled; set => Set(ref isTrailEnabled, value, nameof(IsTrailEnabled), nameof(ShowTrailOptions)); }
        bool isTrailEnabled;

        [ShowPropertyEditorWhen(nameof(ShowTrailOptions), true)]
        [Display(GroupName = nameof(Texts.Trail), Name = nameof(Texts.TrailLength), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "f", 2, 60)]
        [DefaultValue(15d)]
        [Range(2, 120)]
        public double TrailLength { get => trailLength; set => Set(ref trailLength, value); }
        double trailLength = 15;

        [ShowPropertyEditorWhen(nameof(ShowTrailOptions), true)]
        [Display(GroupName = nameof(Texts.Trail), Name = nameof(Texts.TrailWidth), ResourceType = typeof(Texts))]
        [TextBoxSlider("F1", "px", 1, 30)]
        [DefaultValue(6d)]
        [Range(0.5, 200)]
        public double TrailWidth { get => trailWidth; set => Set(ref trailWidth, value); }
        double trailWidth = 6;

        [ShowPropertyEditorWhen(nameof(ShowTrailOptions), true)]
        [Display(GroupName = nameof(Texts.Trail), Name = nameof(Texts.TrailColor), ResourceType = typeof(Texts))]
        [ColorPicker]
        public Color TrailColor { get => trailColor; set => Set(ref trailColor, value); }
        Color trailColor = Colors.White;

        [ShowPropertyEditorWhen(nameof(ShowTrailOptions), true)]
        [Display(GroupName = nameof(Texts.Trail), Name = nameof(Texts.TrailFade), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool TrailFade { get => trailFade; set => Set(ref trailFade, value); }
        bool trailFade = true;

        [Display(GroupName = nameof(Texts.Support), Name = nameof(Texts.ShowDebugOverlay), Description = nameof(Texts.ShowDebugOverlayDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool ShowDebugOverlay { get => showDebugOverlay; set => Set(ref showDebugOverlay, value); }
        bool showDebugOverlay;

        [Display(GroupName = nameof(Texts.Support), Name = nameof(Texts.BakeMode), Description = nameof(Texts.BakeModeDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public BakeMode BakeMode { get => bakeMode; set => Set(ref bakeMode, value); }
        BakeMode bakeMode = BakeMode.Off;

        [ShowPropertyEditorWhen(nameof(BakeMode), BakeMode.ExportJson | BakeMode.ImportJson)]
        [Display(GroupName = nameof(Texts.Support), Name = nameof(Texts.BakeFilePath), ResourceType = typeof(Texts))]
        [TextEditor(AcceptsReturn = false)]
        public string BakeFilePath { get => bakeFilePath; set => Set(ref bakeFilePath, value ?? string.Empty); }
        string bakeFilePath = string.Empty;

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
 => [Mass, Restitution, Friction, LinearDamping, AngularDamping, InitialSpeed, InitialAngle, InitialAngularVelocity, SimplifyTolerance, Attraction, AttractionRange, FluidViscosity, FluidCohesion, FluidSmoothness, FluidGloss, FluidDrying, SoftStiffness, SoftDamping, ShutterAngle, .. PartEffects];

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
