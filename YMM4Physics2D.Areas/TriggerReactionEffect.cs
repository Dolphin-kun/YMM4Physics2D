using System.ComponentModel.DataAnnotations;
using Vortice.Direct2D1;
using YMM4Physics2D.Core;
using YMM4Physics2D.Shared;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;
using YukkuriMovieMaker.Exo;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;

namespace YMM4Physics2D.Areas
{
    public enum TriggerReaction
    {
        [Display(Name = nameof(Texts.Appear), Description = nameof(Texts.AppearDescription), ResourceType = typeof(Texts))]
        Appear,

        [Display(Name = nameof(Texts.Disappear), Description = nameof(Texts.DisappearDescription), ResourceType = typeof(Texts))]
        Disappear,
    }

    [VideoEffect(nameof(Texts.TriggerReaction), [nameof(Texts.PluginCategory)], ["物理", "トリガー", "連動", "出現", "消える", "Physics", "Trigger"], ResourceType = typeof(Texts))]
    internal class TriggerReactionEffect : VideoEffectBase, ISceneAware
    {
        internal Guid? SceneId { get; set; }

        Guid? ISceneAware.SceneId => SceneId;

        public override string Label => string.IsNullOrEmpty(TriggerName) ? Texts.TriggerReaction : string.Format(Texts.LabelFormat, Texts.TriggerReaction, TriggerName);

        [Display(GroupName = nameof(Texts.TriggerReaction), Name = nameof(Texts.World), Description = nameof(Texts.ReactionWorldDescription), ResourceType = typeof(Texts))]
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

        [Display(GroupName = nameof(Texts.TriggerReaction), Name = nameof(Texts.TriggerName), Description = nameof(Texts.ReactionTriggerNameDescription), ResourceType = typeof(Texts))]
        [NameEditor(NameKind.Trigger)]
        public string TriggerName { get => triggerName; set => Set(ref triggerName, value ?? string.Empty, nameof(TriggerName), nameof(Label)); }
        string triggerName = string.Empty;

        [Display(GroupName = nameof(Texts.TriggerReaction), Name = nameof(Texts.Reaction), Description = nameof(Texts.ReactionDescription), ResourceType = typeof(Texts))]
        [EnumComboBox]
        public TriggerReaction Reaction { get => reaction; set => Set(ref reaction, value); }
        TriggerReaction reaction = TriggerReaction.Appear;

        [Display(GroupName = nameof(Texts.TriggerReaction), Name = nameof(Texts.Delay), Description = nameof(Texts.DelayDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F2", nameof(Texts.Seconds), 0, 3, ResourceType = typeof(Texts))]
        [Range(0, 1000)]
        public double Delay { get => delay; set => Set(ref delay, value); }
        double delay;

        [Display(GroupName = nameof(Texts.TriggerReaction), Name = nameof(Texts.Fade), Description = nameof(Texts.FadeDescription), ResourceType = typeof(Texts))]
        [TextBoxSlider("F2", nameof(Texts.Seconds), 0, 3, ResourceType = typeof(Texts))]
        [Range(0, 1000)]
        public double FadeSeconds { get => fadeSeconds; set => Set(ref fadeSeconds, value); }
        double fadeSeconds = 0.3;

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

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new TriggerReactionProcessor(this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [];
    }

    internal sealed class TriggerReactionProcessor(TriggerReactionEffect item) : IVideoEffectProcessor
    {
        private ID2D1Image? input;

        public ID2D1Image Output => input!;

        public DrawDescription Update(EffectDescription effectDescription)
        {
            var drawDescription = effectDescription.DrawDescription;
            double progress = 0;
            try
            {
                int frame = effectDescription.TimelinePosition.Frame;
                item.SceneId = effectDescription.SceneId;
                if (PhysicsManager.TryGetTriggerFrame(effectDescription.SceneId, item.World, item.TriggerName, frame, out int fireFrame))
                {
                    double elapsed = (double)(frame - fireFrame) / effectDescription.FPS - item.Delay;
                    progress = elapsed < 0 ? 0 : item.FadeSeconds <= 0 ? 1 : Math.Clamp(elapsed / item.FadeSeconds, 0, 1);
                }
            }
            catch (Exception exception) when (exception is not OutOfMemoryException)
            {
            }

            double visibility = item.Reaction == TriggerReaction.Appear ? progress : 1 - progress;
            return drawDescription with { Opacity = drawDescription.Opacity * visibility };
        }

        public void SetInput(ID2D1Image? input)
        {
            this.input = input;
        }

        public void ClearInput()
        {
            input = null;
        }

        public void Dispose()
        {
        }
    }
}
