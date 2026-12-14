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
    internal enum TriggerAction
    {
        [Display(Name = nameof(Texts.Vanish), Description = nameof(Texts.VanishDescription), ResourceType = typeof(Texts))]
        Vanish = 1,

        [Display(Name = nameof(Texts.Stop), Description = nameof(Texts.StopDescription), ResourceType = typeof(Texts))]
        Freeze = 2,

        [Display(Name = nameof(Texts.Launch), Description = nameof(Texts.LaunchDescription), ResourceType = typeof(Texts))]
        Launch = 4,

        [Display(Name = nameof(Texts.Warp), Description = nameof(Texts.WarpDescription), ResourceType = typeof(Texts))]
        Warp = 8,
    }

    [VideoEffect(nameof(Texts.PhysicsTrigger), [nameof(Texts.PluginCategory)], ["物理", "トリガー", "当たり判定", "接触", "ワープ", "弾く", "Physics", "Trigger", "Warp"], ResourceType = typeof(Texts))]
    internal class PhysicsTriggerEffect : VideoEffectBase, IAreaEffect, ISceneAware
    {
        private Guid? sceneId;

        Guid? IAreaEffect.SceneId { get => sceneId; set => sceneId = value; }

        Guid? ISceneAware.SceneId => sceneId;

        public override string Label => string.IsNullOrEmpty(TriggerName) ? Texts.PhysicsTrigger : string.Format(Texts.LabelFormat, Texts.PhysicsTrigger, TriggerName);

        [Display(GroupName = nameof(Texts.PhysicsTrigger), Name = nameof(Texts.World), Description = nameof(Texts.TriggerWorldDescription), ResourceType = typeof(Texts))]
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

        [Display(GroupName = nameof(Texts.PhysicsTrigger), Name = nameof(Texts.TriggerName), Description = nameof(Texts.TriggerNameDescription), ResourceType = typeof(Texts))]
        [TextEditor(AcceptsReturn = false)]
        public string TriggerName { get => triggerName; set => Set(ref triggerName, value ?? string.Empty, nameof(TriggerName), nameof(Label)); }
        string triggerName = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsTrigger), Name = nameof(Texts.Target), Description = nameof(Texts.TriggerTargetDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.Body, true)]
        public string TargetName { get => targetName; set => Set(ref targetName, value ?? string.Empty); }
        string targetName = string.Empty;

        [Display(GroupName = nameof(Texts.PhysicsTrigger), Name = nameof(Texts.ShowRange), Description = nameof(Texts.ShowRangeDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool ShowArea { get => showArea; set => Set(ref showArea, value); }
        bool showArea = true;

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.OnTouch), Description = nameof(Texts.OnTouchDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public TriggerAction Action { get => action; set => Set(ref action, value); }
        TriggerAction action = TriggerAction.Vanish;

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.FadeTime), Description = nameof(Texts.FadeTimeDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F2", nameof(Texts.Seconds), 0, 3, ResourceType = typeof(Texts))]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Vanish)]
        public Animation FadeSeconds { get; } = new Animation(0.3, 0, 100);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.LaunchDirection), Description = nameof(Texts.DirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", 0, 360)]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Launch)]
        public Animation LaunchAngle { get; } = new Animation(270, -100000, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.LaunchSpeed), Description = nameof(Texts.LaunchSpeedDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px/s", 0, 3000)]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Launch)]
        public Animation LaunchSpeed { get; } = new Animation(1200, 0, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.WarpX), Description = nameof(Texts.WarpPositionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px", -1000, 1000)]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Warp)]
        public Animation WarpX { get; } = new Animation(0, -100000, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.WarpY), Description = nameof(Texts.WarpPositionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "px", -1000, 1000)]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Warp)]
        public Animation WarpY { get; } = new Animation(-400, -100000, 100000);

        [Display(GroupName = nameof(Texts.Action), Name = nameof(Texts.KeepVelocity), Description = nameof(Texts.KeepVelocityDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        [ShowPropertyEditorWhen(nameof(Action), TriggerAction.Launch | TriggerAction.Warp)]
        public bool KeepVelocity { get => keepVelocity; set => Set(ref keepVelocity, value); }
        bool keepVelocity;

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

        public string AreaName => TriggerName;

        public AreaDefinition CreateDefinition()
        {
            return new AreaDefinition(AreaKind.Trigger, (Core.World.TriggerAction)Action, TargetName, KeepVelocity);
        }

        public AreaParameters GetParameters(int frame, int length, int fps)
        {
            return new AreaParameters(
                0f,
                0f,
                0f,
                0f,
                0f,
                0f,
                (float)LaunchAngle.GetValue(frame, length, fps),
                (float)LaunchSpeed.GetValue(frame, length, fps),
                new Vector2((float)WarpX.GetValue(frame, length, fps), (float)WarpY.GetValue(frame, length, fps)),
                (float)FadeSeconds.GetValue(frame, length, fps));
        }

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new AreaEffectProcessor(devices, this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [FadeSeconds, LaunchAngle, LaunchSpeed, WarpX, WarpY];
    }
}
