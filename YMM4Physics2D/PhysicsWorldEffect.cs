using System.ComponentModel.DataAnnotations;
using System.Numerics;
using YMM4Physics2D.Core.World;
using YMM4Physics2D.Shared;
using YMM4Physics2D.WorldSettings;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;
using YukkuriMovieMaker.Exo;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;

namespace YMM4Physics2D
{
    [VideoEffect(nameof(Texts.WorldEffect), [nameof(Texts.PluginCategory)], ["物理", "ワールド", "重力", "向き", "壁", "床", "天井", "Physics", "World", "Gravity", "Wall"], ResourceType = typeof(Texts))]
    internal class PhysicsWorldEffect : VideoEffectBase, ISceneAware
    {
        public PhysicsWorldEffect()
        {
            var config = WorldRegistry.Resolve(world);
            wallBottom = config.WallBottom;
            wallTop = config.WallTop;
            wallLeft = config.WallLeft;
            wallRight = config.WallRight;
        }

        public override string Label => Texts.WorldEffect;

        internal Guid? SceneId { get; set; }

        Guid? ISceneAware.SceneId => SceneId;

        [Display(GroupName = nameof(Texts.WorldEffect), Name = nameof(Texts.World), Description = nameof(Texts.WorldEffectWorldDescription), ResourceType = typeof(Texts))]
        [WorldNameEditor]
        public string World
        {
            get => world;
            set
            {
                if (!Set(ref world, value ?? string.Empty)) return;
                Core.PhysicsManager.RegisterWorldName(world);
            }
        }
        string world = string.Empty;

        [Display(GroupName = nameof(Texts.Gravity), Name = nameof(Texts.Strength), Description = nameof(Texts.GravityStrengthDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F1", "m/s²", 0, 20)]
        public Animation GravityStrength { get; } = new Animation(Math.Round(WorldRegistry.Resolve(string.Empty).Gravity.Length() / 100f, 2), 0, 1000);

        [Display(GroupName = nameof(Texts.Gravity), Name = nameof(Texts.Direction), Description = nameof(Texts.GravityDirectionDescription), ResourceType = typeof(Texts))]
        [AnimationSlider("F0", "°", -180, 180)]
        public Animation GravityAngle { get; } = new Animation(WorldSettingsViewModel.GetAngle(WorldRegistry.Resolve(string.Empty)), -100000, 100000);

        [Display(GroupName = nameof(Texts.ScreenWalls), Name = nameof(Texts.Floor), Description = nameof(Texts.WallDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool WallBottom { get => wallBottom; set => Set(ref wallBottom, value); }
        bool wallBottom;

        [Display(GroupName = nameof(Texts.ScreenWalls), Name = nameof(Texts.Ceiling), Description = nameof(Texts.WallDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool WallTop { get => wallTop; set => Set(ref wallTop, value); }
        bool wallTop;

        [Display(GroupName = nameof(Texts.ScreenWalls), Name = nameof(Texts.LeftWall), Description = nameof(Texts.WallDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool WallLeft { get => wallLeft; set => Set(ref wallLeft, value); }
        bool wallLeft;

        [Display(GroupName = nameof(Texts.ScreenWalls), Name = nameof(Texts.RightWall), Description = nameof(Texts.WallDescription), ResourceType = typeof(Texts))]
        [ToggleSlider]
        public bool WallRight { get => wallRight; set => Set(ref wallRight, value); }
        bool wallRight;

        private WallSides Walls =>
            (WallTop ? WallSides.Top : WallSides.None)
            | (WallBottom ? WallSides.Bottom : WallSides.None)
            | (WallLeft ? WallSides.Left : WallSides.None)
            | (WallRight ? WallSides.Right : WallSides.None);

        internal static AreaDefinition Definition { get; } = new(AreaKind.World, TriggerAction.Vanish, string.Empty, false);

        internal AreaParameters GetParameters(int frame, int length, int fps)
        {
            float strength = MathF.Max(0f, (float)GravityStrength.GetValue(frame, length, fps));
            var gravity = WorldSettingsViewModel.CreateGravity((float)GravityAngle.GetValue(frame, length, fps), strength);
            return new AreaParameters(0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, Vector2.Zero, 0f, gravity, Walls);
        }

        public override IEnumerable<string> CreateExoVideoFilters(int keyFrameIndex, ExoOutputDescription exoOutputDescription)
        {
            return [];
        }

        public override IVideoEffectProcessor CreateVideoEffect(IGraphicsDevicesAndContext devices)
        {
            return new PhysicsWorldEffectProcessor(devices, this);
        }

        protected override IEnumerable<IAnimatable> GetAnimatables() => [GravityStrength, GravityAngle];
    }
}
