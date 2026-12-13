using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Numerics;
using YMM4Physics2D.Core;
using YMM4Physics2D.Core.World;

namespace YMM4Physics2D.WorldSettings
{
    internal sealed class WorldSettingsViewModel : INotifyPropertyChanged
    {
        private string world = string.Empty;

        public event PropertyChangedEventHandler? PropertyChanged;

        public string World
        {
            get => world;
            set
            {
                value ??= string.Empty;
                if (world == value) return;
                world = value;
                RefreshWorlds();
                Refresh();
            }
        }

        public ObservableCollection<string> Worlds { get; } = [];

        public void RefreshWorlds()
        {
            var names = new SortedSet<string>(StringComparer.CurrentCulture);
            names.UnionWith(PhysicsManager.GetWorldNames(null));
            names.UnionWith(WorldRegistry.GetAddedNames());
            if (world.Length > 0) names.Add(world);

            for (int i = Worlds.Count - 1; i >= 0; i--)
            {
                if (!names.Contains(Worlds[i])) Worlds.RemoveAt(i);
            }
            int index = 0;
            foreach (var name in names)
            {
                int existing = Worlds.IndexOf(name);
                if (existing < 0) Worlds.Insert(index, name);
                else if (existing != index) Worlds.Move(existing, index);
                index++;
            }
        }

        public void AddWorld(string name)
        {
            WorldRegistry.Add(name);
            World = name;
        }

        public float GravityStrength
        {
            get => Current.Gravity.Length() / 100f;
            set => Update(config =>
            {
                float angle = GetAngle(config);
                config.GravityAngle = angle;
                config.Gravity = CreateGravity(angle, MathF.Max(0f, value));
            });
        }

        public float GravityAngle
        {
            get => GetAngle(Current);
            set => Update(config =>
            {
                config.GravityAngle = value;
                config.Gravity = CreateGravity(value, config.Gravity.Length() / 100f);
            });
        }

        public bool WallTop { get => Current.WallTop; set => Update(config => config.WallTop = value); }
        public bool WallBottom { get => Current.WallBottom; set => Update(config => config.WallBottom = value); }
        public bool WallLeft { get => Current.WallLeft; set => Update(config => config.WallLeft = value); }
        public bool WallRight { get => Current.WallRight; set => Update(config => config.WallRight = value); }

        public int Iterations { get => Current.Iterations; set => Update(config => config.Iterations = Math.Max(1, value)); }

        public float MinVelocityForRestitution { get => Current.MinVelocityForRestitution; set => Update(config => config.MinVelocityForRestitution = MathF.Max(0f, value)); }

        public float PositionCorrectionPercent { get => Current.PositionCorrectionPercent * 100f; set => Update(config => config.PositionCorrectionPercent = Math.Clamp(value / 100f, 0f, 1f)); }

        public float PositionCorrectionSlop { get => Current.PositionCorrectionSlop; set => Update(config => config.PositionCorrectionSlop = MathF.Max(0f, value)); }

        private WorldConfig Current => WorldRegistry.Resolve(world);

        public void Reset()
        {
            WorldRegistry.Apply(world, new WorldConfig());
            Refresh();
        }

        public void Refresh()
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(string.Empty));
        }

        private void Update(Action<WorldConfig> change)
        {
            var config = Current.Clone();
            change(config);
            WorldRegistry.Apply(world, config);
            Refresh();
        }

        internal static float GetAngle(WorldConfig config)
        {
            var gravity = config.Gravity;
            if (gravity.LengthSquared() < 1e-6f) return config.GravityAngle;
            return MathF.Round(MathF.Atan2(-gravity.X, gravity.Y) * 180f / MathF.PI, 2);
        }

        internal static Vector2 CreateGravity(float angle, float strength)
        {
            float radians = angle * MathF.PI / 180f;
            var gravity = new Vector2(-MathF.Sin(radians), MathF.Cos(radians)) * strength * 100f;
            return new Vector2(MathF.Round(gravity.X, 3), MathF.Round(gravity.Y, 3));
        }
    }
}
