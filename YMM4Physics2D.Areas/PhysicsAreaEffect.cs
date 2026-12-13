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
    }

    [VideoEffect(nameof(Texts.PhysicsArea), [nameof(Texts.PluginCategory)], ["物理", "エリア", "風", "水", "流れ", "浮力", "Physics", "Area", "Wind", "Water", "Buoyancy"], ResourceType = typeof(Texts))]
    internal class PhysicsAreaEffect : VideoEffectBase, IAreaEffect, ISceneAware
    {
        private Guid? sceneId;

        Guid? IAreaEffect.SceneId { get => sceneId; set => sceneId = value; }

        Guid? ISceneAware.SceneId => sceneId;

        public override string Label => string.Format(Texts.LabelFormat, Texts.PhysicsArea, Kind == FlowKind.Water ? Texts.Water : Texts.Wind);

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.World), Description = nameof(Texts.AreaWorldDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.World)]
        public string World
        {
            get => world;
            set
            {
                if (Set(ref world, value ?? string.Empty)) worldId = 0;
            }
        }
        string world = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.Kind), Description = nameof(Texts.AreaKindDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public FlowKind Kind { get => kind; set => Set(ref kind, value, nameof(Kind), nameof(Label)); }
        FlowKind kind = FlowKind.Wind;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.Target), Description = nameof(Texts.AreaTargetDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.Body, true)]
        public string TargetName { get => targetName; set => Set(ref targetName, value ?? string.Empty); }
        string targetName = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsArea), Name = nameof(Texts.ShowRange), Description = nameof(Texts.ShowRangeDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool ShowArea { get => showArea; set => Set(ref showArea, value); }
        bool showArea = true;

        [Display(GroupName = nameof(Texts.Flow), Name = nameof(Texts.Direction), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", 0, 360)]
        public Animation FlowAngle { get; } = new Animation(0, -100000, 100000);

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
            return new AreaDefinition(Kind == FlowKind.Water ? AreaKind.Water : AreaKind.Wind, Core.World.TriggerAction.Vanish, TargetName, false);
        }

        public AreaParameters GetParameters(int frame, int length, int fps)
        {
            return new AreaParameters(
                (float)FlowAngle.GetValue(frame, length, fps),
                (float)FlowSpeed.GetValue(frame, length, fps),
                (float)Strength.GetValue(frame, length, fps),
                (float)Turbulence.GetValue(frame, length, fps) / 100f,
                (float)Buoyancy.GetValue(frame, length, fps) / 100f,
                (float)Drag.GetValue(frame, length, fps),
                0f,
                0f,
                Vector2.Zero,
                0f);
        }

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new AreaEffectProcessor(devices, this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [FlowAngle, FlowSpeed, Strength, Turbulence, Buoyancy, Drag];
    }
}
