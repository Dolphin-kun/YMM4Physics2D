using System.ComponentModel.DataAnnotations;
using System.Numerics;
using YMM4Physics2D.Core.World;
using YMM4Physics2D.Shared;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;
using YukkuriMovieMaker.Exo;
using YukkuriMovieMaker.ItemEditor.CustomVisibilityAttributes;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;

namespace YMM4Physics2D.Areas
{
    public enum FlowKind
    {
        [Display(Name = nameof(Texts.Wind), Description = nameof(Texts.WindDescription), ResourceType = typeof(Texts))]
        Wind,

        [Display(Name = nameof(Texts.Water), Description = nameof(Texts.WaterDescription), ResourceType = typeof(Texts))]
        Water,

        [Display(Name = nameof(Texts.Vortex), Description = nameof(Texts.VortexDescription), ResourceType = typeof(Texts))]
        Vortex,

        [Display(Name = nameof(Texts.GravityZone), Description = nameof(Texts.GravityZoneDescription), ResourceType = typeof(Texts))]
        GravityZone,

        [Display(Name = nameof(Texts.Conveyor), Description = nameof(Texts.ConveyorDescription), ResourceType = typeof(Texts))]
        Conveyor,

        [Display(Name = nameof(Texts.SurfaceZone), Description = nameof(Texts.SurfaceZoneDescription), ResourceType = typeof(Texts))]
        SurfaceZone,
    }

    [VideoEffect(nameof(Texts.PhysicsArea), [nameof(Texts.PluginCategory)], ["物理", "エリア", "風", "水", "流れ", "浮力", "Physics", "Area", "Wind", "Water", "Buoyancy"], ResourceType = typeof(Texts))]
    internal class PhysicsAreaEffect : VideoEffectBase, IAreaEffect, ISceneAware
    {
        private Guid? sceneId;

        Guid? IAreaEffect.SceneId { get => sceneId; set => sceneId = value; }

        Guid? ISceneAware.SceneId => sceneId;

        public override string Label => string.Format(Texts.LabelFormat, Texts.PhysicsArea, Kind switch
        {
            FlowKind.Water => Texts.Water,
            FlowKind.Vortex => Texts.Vortex,
            FlowKind.GravityZone => Texts.GravityZone,
            FlowKind.Conveyor => Texts.Conveyor,
            FlowKind.SurfaceZone => Texts.SurfaceZone,
            _ => Texts.Wind,
        });

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.World), Description = nameof(Texts.AreaWorldDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.World)]
        public string World
        {
            get => world;
            set
            {
                if (Set(ref world, value ?? string.Empty))
                {
                    worldId = 0;
                    Core.PhysicsManager.RegisterWorldName(world);
                }
            }
        }
        string world = string.Empty;

        public bool HasFlowControls => Kind is FlowKind.Wind or FlowKind.Water or FlowKind.Conveyor;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.Kind), Description = nameof(Texts.AreaKindDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public FlowKind Kind { get => kind; set => Set(ref kind, value, nameof(Kind), nameof(Label), nameof(HasFlowControls)); }
        FlowKind kind = FlowKind.Wind;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.Target), Description = nameof(Texts.AreaTargetDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.Body, true)]
        public string TargetName { get => targetName; set => Set(ref targetName, value ?? string.Empty); }
        string targetName = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.ShowRange), Description = nameof(Texts.ShowRangeDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool ShowArea { get => showArea; set => Set(ref showArea, value); }
        bool showArea = true;

        [ShowPropertyEditorWhen(nameof(HasFlowControls), true)]
        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Direction), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", 0, 360)]
        public Animation FlowAngle { get; } = new Animation(0, -100000, 100000);

        [ShowPropertyEditorWhen(nameof(HasFlowControls), true)]
        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Speed), Description = nameof(Texts.FlowSpeedDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px/s", 0, 2000)]
        public Animation FlowSpeed { get; } = new Animation(600, 0, 100000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.WindStrength), Description = nameof(Texts.WindStrengthDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0, 20)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Wind)]
        public Animation Strength { get; } = new Animation(3, 0, 1000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Turbulence), Description = nameof(Texts.TurbulenceDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 100)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Wind)]
        public Animation Turbulence { get; } = new Animation(30, 0, 100);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Buoyancy), Description = nameof(Texts.BuoyancyDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "%", 0, 300)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Water)]
        public Animation Buoyancy { get; } = new Animation(150, 0, 10000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.WaterResistance), Description = nameof(Texts.WaterResistanceDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0, 10)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Water)]
        public Animation Drag { get; } = new Animation(2, 0, 1000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.VortexPull), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "m/s²", -50, 50)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Vortex)]
        public Animation VortexPull { get; } = new Animation(15, -10000, 10000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.VortexSpin), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px/s", -2000, 2000)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Vortex)]
        public Animation VortexSpin { get; } = new Animation(600, -100000, 100000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Strength), Description = nameof(Texts.GravityStrengthDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "m/s²", 0, 30)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.GravityZone)]
        public Animation ZoneGravityStrength { get; } = new Animation(0, 0, 1000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Direction), Description = nameof(Texts.GravityDirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", -180, 180)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.GravityZone)]
        public Animation ZoneGravityAngle { get; } = new Animation(0, -100000, 100000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Strength), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0, 30)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.Conveyor)]
        public Animation ConveyorStrength { get; } = new Animation(10, 0, 1000);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.ZoneRestitution), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 2)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.SurfaceZone)]
        public Animation ZoneRestitution { get; } = new Animation(1.3, 0, 5);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.ZoneFriction), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 2)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.SurfaceZone)]
        public Animation ZoneFriction { get; } = new Animation(0.5, 0, 10);

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.StickyDamping), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "", 0, 20)]
        [ShowPropertyEditorWhen(nameof(Kind), FlowKind.SurfaceZone)]
        public Animation StickyDamping { get; } = new Animation(0, 0, 1000);

        public double WorldId
        {
            get => worldId;
            set
            {
                worldId = value;
                if (value != 0 && world.Length == 0) world = ((int)value).ToString();
            }
        }
        double worldId;

        public string AreaName => string.Empty;

        public AreaDefinition CreateDefinition()
        {
            var areaKind = Kind switch
            {
                FlowKind.Water => AreaKind.Water,
                FlowKind.Vortex => AreaKind.Vortex,
                FlowKind.GravityZone => AreaKind.GravityZone,
                FlowKind.Conveyor => AreaKind.Conveyor,
                FlowKind.SurfaceZone => AreaKind.SurfaceZone,
                _ => AreaKind.Wind,
            };
            return new AreaDefinition(areaKind, Core.World.TriggerAction.Vanish, TargetName, false);
        }

        public AreaParameters GetParameters(int frame, int length, int fps)
        {
            return Kind switch
            {
                FlowKind.Vortex => new AreaParameters(
                    0f,
                    (float)VortexSpin.GetValue(frame, length, fps),
                    (float)VortexPull.GetValue(frame, length, fps),
                    0f, 0f, 2f, 0f, 0f, Vector2.Zero, 0f),
                FlowKind.GravityZone => new AreaParameters(
                    (float)ZoneGravityAngle.GetValue(frame, length, fps),
                    0f,
                    (float)ZoneGravityStrength.GetValue(frame, length, fps),
                    0f, 0f, 0f, 0f, 0f, Vector2.Zero, 0f),
                FlowKind.Conveyor => new AreaParameters(
                    (float)FlowAngle.GetValue(frame, length, fps),
                    (float)FlowSpeed.GetValue(frame, length, fps),
                    (float)ConveyorStrength.GetValue(frame, length, fps),
                    0f, 0f, 0f, 0f, 0f, Vector2.Zero, 0f),
                FlowKind.SurfaceZone => new AreaParameters(
                    0f, 0f,
                    (float)StickyDamping.GetValue(frame, length, fps),
                    0f,
                    (float)ZoneRestitution.GetValue(frame, length, fps),
                    (float)ZoneFriction.GetValue(frame, length, fps),
                    0f, 0f, Vector2.Zero, 0f),
                _ => new AreaParameters(
                    (float)FlowAngle.GetValue(frame, length, fps),
                    (float)FlowSpeed.GetValue(frame, length, fps),
                    (float)Strength.GetValue(frame, length, fps),
                    (float)Turbulence.GetValue(frame, length, fps) / 100f,
                    (float)Buoyancy.GetValue(frame, length, fps) / 100f,
                    (float)Drag.GetValue(frame, length, fps),
                    0f, 0f, Vector2.Zero, 0f),
            };
        }

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new AreaEffectProcessor(devices, this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [FlowAngle, FlowSpeed, Strength, Turbulence, Buoyancy, Drag, VortexPull, VortexSpin, ZoneGravityStrength, ZoneGravityAngle, ConveyorStrength, ZoneRestitution, ZoneFriction, StickyDamping];
    }
}
