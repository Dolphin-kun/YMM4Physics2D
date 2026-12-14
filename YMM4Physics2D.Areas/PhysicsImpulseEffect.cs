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
    public enum ImpulseKind
    {
        [Display(Name = nameof(Texts.ImpulseExplode), ResourceType = typeof(Texts))]
        Explode = 1,

        [Display(Name = nameof(Texts.ImpulseImplode), ResourceType = typeof(Texts))]
        Implode = 2,

        [Display(Name = nameof(Texts.ImpulseDirectional), ResourceType = typeof(Texts))]
        Directional = 4,
    }

    [VideoEffect(nameof(Texts.PhysicsImpulse), [nameof(Texts.PluginCategory)], ["物理", "衝撃波", "爆発", "インパルス", "吹っ飛ばす", "Physics", "Impulse", "Explosion"], ResourceType = typeof(Texts))]
    internal class PhysicsImpulseEffect : VideoEffectBase, IAreaEffect, ISceneAware
    {
        private Guid? sceneId;

        Guid? IAreaEffect.SceneId { get => sceneId; set => sceneId = value; }
        Guid? ISceneAware.SceneId => sceneId;

        public override string Label => string.Format(Texts.LabelFormat, Texts.PhysicsImpulse, Mode switch
        {
            ImpulseKind.Implode => Texts.ImpulseImplode,
            ImpulseKind.Directional => Texts.ImpulseDirectional,
            _ => Texts.ImpulseExplode,
        });

        [Display(GroupName = nameof(Texts.PhysicsImpulse), Name = nameof(Texts.World), Description = nameof(Texts.AreaWorldDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.World)]
        public string World
        {
            get => world;
            set
            {
                if (Set(ref world, value ?? string.Empty)) Core.PhysicsManager.RegisterWorldName(world);
            }
        }
        string world = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsImpulse), Name = nameof(Texts.ImpulseMode), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public ImpulseKind Mode { get => mode; set => Set(ref mode, value, nameof(Mode), nameof(Label)); }
        ImpulseKind mode = ImpulseKind.Explode;

        [Display(GroupName = nameof(Texts.PhysicsImpulse), Name = nameof(Texts.Target), Description = nameof(Texts.AreaTargetDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.Body, true)]
        public string TargetName { get => targetName; set => Set(ref targetName, value ?? string.Empty); }
        string targetName = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsImpulse), Name = nameof(Texts.ShowRange), Description = nameof(Texts.ShowRangeDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool ShowArea { get => showArea; set => Set(ref showArea, value); }
        bool showArea = false;

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.Strength), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px/s", 0, 3000)]
        public Animation Strength { get; } = new Animation(1200, 0, 100000);

        [ShowPropertyEditorWhen(nameof(Mode), ImpulseKind.Directional)]
        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.Direction), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", 0, 360)]
        public Animation Direction { get; } = new Animation(270, -100000, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.ImpulseRadius), Description = nameof(Texts.ImpulseRadiusDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px", 0, 2000)]
        public Animation Radius { get; } = new Animation(500, 0, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.ImpulseFalloff), Description = nameof(Texts.ImpulseFalloffDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", "", 0, 3)]
        public Animation Falloff { get; } = new Animation(1, 0, 10);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.ImpulseSpin), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°/s", -720, 720)]
        public Animation Spin { get; } = new Animation(0, -100000, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.ImpulseDelayFrames), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "f", 0, 120)]
        [Range(0, 100000)]
        public double DelayFrames { get => delayFrames; set => Set(ref delayFrames, value); }
        double delayFrames;

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.ImpulseIntervalFrames), Description = nameof(Texts.ImpulseIntervalDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F0", "f", 0, 120)]
        [Range(0, 100000)]
        public double IntervalFrames { get => intervalFrames; set => Set(ref intervalFrames, value); }
        double intervalFrames;

        public string AreaName => string.Empty;

        public AreaDefinition CreateDefinition() => new(AreaKind.Impulse, Core.World.TriggerAction.Vanish, TargetName, false);

        public AreaParameters GetParameters(int frame, int length, int fps)
        {
            return new AreaParameters(
                (float)Direction.GetValue(frame, length, fps),
                0f,
                (float)Strength.GetValue(frame, length, fps),
                0f,
                0f,
                0f,
                0f,
                0f,
                Vector2.Zero,
                0f,
                default,
                WallSides.None,
                (ImpulseMode)Mode,
                (float)Radius.GetValue(frame, length, fps),
                (float)Falloff.GetValue(frame, length, fps),
                (float)Spin.GetValue(frame, length, fps),
                (int)DelayFrames,
                (int)IntervalFrames);
        }

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription) => [];

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices) => new AreaEffectProcessor(devices, this);

        protected override IEnumerable<IAnimatable> GetAnimatables() => [Strength, Direction, Radius, Falloff, Spin];
    }
}
