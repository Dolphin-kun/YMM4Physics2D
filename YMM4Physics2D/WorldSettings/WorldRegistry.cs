using YMM4Physics2D.Core;
using YMM4Physics2D.Core.World;

namespace YMM4Physics2D.WorldSettings
{
    internal static class WorldRegistry
    {
        private static readonly Lock gate = new();
        private static readonly List<WeakReference<PhysicsEffect>> effects = [];
        private static readonly Dictionary<string, WorldConfig> addedConfigs = [];
        private static int version;

        static WorldRegistry()
        {
            PhysicsManager.RegisterWorldNameProvider(GetAllWorldNames);
        }

        public static int Version => Volatile.Read(ref version);

        public static void Register(PhysicsEffect effect)
        {
            lock (gate)
            {
                effects.RemoveAll(reference => !reference.TryGetTarget(out _));
                effects.Add(new WeakReference<PhysicsEffect>(effect));
            }
            Changed();
        }

        public static void Changed()
        {
            Interlocked.Increment(ref version);
        }

        public static WorldConfig? Find(string world, PhysicsEffect? exclude = null)
        {
            lock (gate)
            {
                foreach (var reference in effects)
                {
                    if (!reference.TryGetTarget(out var effect) || ReferenceEquals(effect, exclude)) continue;
                    if (effect.World == world && effect.WorldConfig is { } config) return config;
                }
                return addedConfigs.GetValueOrDefault(world);
            }
        }

        public static WorldConfig Resolve(string world)
        {
            return Find(world) ?? WorldSettings.Default.FindLegacy(world) ?? new WorldConfig();
        }

        public static void Apply(string world, WorldConfig config)
        {
            List<PhysicsEffect> targets = [];
            lock (gate)
            {
                foreach (var reference in effects)
                {
                    if (reference.TryGetTarget(out var effect) && effect.World == world) targets.Add(effect);
                }
            }
            foreach (var effect in targets) effect.WorldConfig = config;
            lock (gate)
            {
                if (targets.Count == 0 || addedConfigs.ContainsKey(world)) addedConfigs[world] = config;
            }
            Changed();
        }

        public static void Add(string world)
        {
            lock (gate)
            {
                addedConfigs.TryAdd(world, new WorldConfig());
            }
            PhysicsManager.RegisterWorldName(world);
            Changed();
        }

        public static IReadOnlyList<string> GetAddedNames()
        {
            lock (gate)
            {
                return [.. addedConfigs.Keys];
            }
        }

        public static IReadOnlyList<string> GetAllWorldNames()
        {
            var names = new HashSet<string>(StringComparer.Ordinal);
            lock (gate)
            {
                foreach (var key in addedConfigs.Keys)
                {
                    if (!string.IsNullOrEmpty(key)) names.Add(key);
                }
                foreach (var reference in effects)
                {
                    if (reference.TryGetTarget(out var effect) && !effect.IsRetired && !string.IsNullOrEmpty(effect.World))
                    {
                        names.Add(effect.World);
                    }
                }
            }
            return [.. names];
        }

        public static bool HasOtherBodyName(string world, string bodyName, PhysicsEffect exclude)
        {
            if (string.IsNullOrEmpty(bodyName)) return false;
            lock (gate)
            {
                foreach (var reference in effects)
                {
                    if (!reference.TryGetTarget(out var effect) || ReferenceEquals(effect, exclude) || effect.IsRetired) continue;
                    if (effect.World != world) continue;
                    if (exclude.SceneId is Guid id && effect.SceneId is Guid otherId && id != otherId) continue;
                    if (effect.BodyName == bodyName) return true;
                }
            }
            return false;
        }
    }
}
