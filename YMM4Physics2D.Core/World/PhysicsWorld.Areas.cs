using System.Numerics;
using System.Runtime.CompilerServices;
using YMM4Physics2D.Core.Bodies;

namespace YMM4Physics2D.Core.World
{
    public sealed partial class PhysicsWorld
    {
        private static readonly char[] TargetSeparators = [',', '、', '\n', '\r'];

        private sealed class ActiveArea
        {
            public BodyTrack Track = null!;
            public AreaDefinition Definition;
            public AreaParameters Parameters;
            public string[]? TargetTokens;
            public Matrix3x2 ToLocal;
            public AreaBounds Bounds;
            public Vector2 Center;
            public Vector2 CornerMin;
            public Vector2 CornerMax;
            public Vector2 Axis0;
            public Vector2 Range0;
            public Vector2 Axis1;
            public Vector2 Range1;
            public Vector2 Down;
            public Vector2 Side;
            public Vector2 DownRange;
            public Vector2 SideRange;
            public int Fired;
        }

        private readonly List<ActiveArea> activeAreas = [];
        private readonly List<ActiveArea> activeAreaPool = [];
        private float simulationTime;

        private void ClearActiveAreas()
        {
            for (int i = 0; i < activeAreas.Count; i++)
            {
                var a = activeAreas[i];
                a.Track = null!;
                a.TargetTokens = null;
                activeAreaPool.Add(a);
            }
            activeAreas.Clear();
        }

        private void CollectArea(BodyTrack track, int local, in TrackObservation observation)
        {
            var bounds = track.AreaBounds;
            if (bounds.IsEmpty || track.Area is not { } definition) return;

            var toWorld = observation.ImageTransform * Matrix3x2.CreateRotation(observation.Rotation) * Matrix3x2.CreateTranslation(observation.Draw);
            if (!Matrix3x2.Invert(toWorld, out var toLocal)) return;

            ReadOnlySpan<Vector2> corners =
            [
                Vector2.Transform(new Vector2(bounds.Left, bounds.Top), toWorld),
                Vector2.Transform(new Vector2(bounds.Right, bounds.Top), toWorld),
                Vector2.Transform(new Vector2(bounds.Right, bounds.Bottom), toWorld),
                Vector2.Transform(new Vector2(bounds.Left, bounds.Bottom), toWorld),
            ];

            Vector2 down = gravity.LengthSquared() > 1e-6f ? Vector2.Normalize(gravity) : Vector2.UnitY;
            Vector2 side = new(-down.Y, down.X);
            Vector2 axis0 = EdgeAxis(corners[0], corners[1]);
            Vector2 axis1 = EdgeAxis(corners[1], corners[2]);

            Vector2 cornerMin = new(float.MaxValue), cornerMax = new(float.MinValue);
            foreach (var corner in corners)
            {
                cornerMin = Vector2.Min(cornerMin, corner);
                cornerMax = Vector2.Max(cornerMax, corner);
            }

            ActiveArea area;
            if (activeAreaPool.Count > 0)
            {
                int last = activeAreaPool.Count - 1;
                area = activeAreaPool[last];
                activeAreaPool.RemoveAt(last);
            }
            else
            {
                area = new ActiveArea();
            }

            area.Track = track;
            area.Definition = definition;
            area.Parameters = track.GetAreaParameters(local, parameters.Fps);
            area.TargetTokens = string.IsNullOrWhiteSpace(definition.TargetName)
                ? null
                : definition.TargetName.Split(TargetSeparators, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
            area.ToLocal = toLocal;
            area.Bounds = bounds;
            area.Center = Vector2.Transform(bounds.Center, toWorld);
            area.CornerMin = cornerMin;
            area.CornerMax = cornerMax;
            area.Axis0 = axis0;
            area.Range0 = Project(corners, axis0);
            area.Axis1 = axis1;
            area.Range1 = Project(corners, axis1);
            area.Down = down;
            area.Side = side;
            area.DownRange = Project(corners, down);
            area.SideRange = Project(corners, side);
            area.Fired = 0;

            activeAreas.Add(area);
        }

        private static Vector2 EdgeAxis(Vector2 from, Vector2 to)
        {
            Vector2 edge = to - from;
            Vector2 axis = new(-edge.Y, edge.X);
            return axis.LengthSquared() < 1e-8f ? Vector2.Zero : axis;
        }

        private static Vector2 Project(ReadOnlySpan<Vector2> points, Vector2 axis)
        {
            float min = float.MaxValue, max = float.MinValue;
            foreach (var point in points)
            {
                float d = Vector2.Dot(point, axis);
                min = MathF.Min(min, d);
                max = MathF.Max(max, d);
            }
            return new Vector2(min, max);
        }

        private static Vector2 Project(in Colliders.AABB box, Vector2 axis)
        {
            Vector2 center = (box.Min + box.Max) * 0.5f;
            Vector2 half = (box.Max - box.Min) * 0.5f;
            float c = Vector2.Dot(center, axis);
            float r = MathF.Abs(axis.X) * half.X + MathF.Abs(axis.Y) * half.Y;
            return new Vector2(c - r, c + r);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool IsTarget(ActiveArea area, BodyTrack owner)
        {
            var tokens = area.TargetTokens;
            if (tokens == null || tokens.Length == 0) return true;

            string name = owner.Name;
            if (string.IsNullOrEmpty(name)) return false;

            for (int i = 0; i < tokens.Length; i++)
            {
                string part = tokens[i];
                if (name == part) return true;
                if (part[^1] == '/')
                {
                    if (name.StartsWith(part, StringComparison.Ordinal)) return true;
                }
                else if (name.Length > part.Length && name[part.Length] == '/' && name.StartsWith(part, StringComparison.Ordinal))
                {
                    return true;
                }
            }
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Contains(ActiveArea area, Vector2 point)
        {
            var local = Vector2.Transform(point, area.ToLocal);
            return local.X >= area.Bounds.Left && local.X <= area.Bounds.Right &&
                   local.Y >= area.Bounds.Top && local.Y <= area.Bounds.Bottom;
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        private void ApplyAreaForces(BodyTrack owner, RigidBody body, float deltaTime)
        {
            bool aabbUpdated = false;
            for (int i = 0; i < activeAreas.Count; i++)
            {
                var area = activeAreas[i];
                var kind = area.Definition.Kind;
                if (kind is AreaKind.Trigger or AreaKind.Impulse || !IsTarget(area, owner)) continue;

                switch (kind)
                {
                    case AreaKind.Wind:
                        if (Contains(area, body.Position)) ApplyWind(area, body, deltaTime);
                        break;
                    case AreaKind.Water:
                        if (!aabbUpdated) { body.UpdateWorldAABB(); aabbUpdated = true; }
                        ApplyWater(area, body, deltaTime);
                        break;
                    case AreaKind.Vortex:
                        if (Contains(area, body.Position)) ApplyVortex(area, body, deltaTime);
                        break;
                    case AreaKind.GravityZone:
                        if (Contains(area, body.Position)) ApplyGravityZone(area, body, deltaTime);
                        break;
                    case AreaKind.Conveyor:
                        if (!aabbUpdated) { body.UpdateWorldAABB(); aabbUpdated = true; }
                        if (Overlaps(area, body.WorldAABB)) ApplyConveyor(area, body, deltaTime);
                        break;
                    case AreaKind.SurfaceZone:
                        if (!aabbUpdated) { body.UpdateWorldAABB(); aabbUpdated = true; }
                        if (Overlaps(area, body.WorldAABB)) ApplySurfaceZone(area, body, deltaTime);
                        break;
                }
            }
        }

        private static void ApplyVortex(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;
            Vector2 toCenter = area.Center - body.Position;
            float distSq = toCenter.LengthSquared();
            if (distSq < 1f) return;

            float invDist = 1f / MathF.Sqrt(distSq);
            Vector2 radial = toCenter * invDist;
            Vector2 tangent = new(-radial.Y, radial.X);

            if (p.Strength != 0f) body.LinearVelocity += radial * (p.Strength * 100f * deltaTime);

            if (p.FlowSpeed != 0f)
            {
                float alongTangent = Vector2.Dot(body.LinearVelocity, tangent);
                float blend = 1f - MathF.Exp(-MathF.Max(p.Drag, 0.5f) * deltaTime);
                body.LinearVelocity += tangent * ((p.FlowSpeed - alongTangent) * blend);
            }
        }

        private void ApplyGravityZone(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;
            float angleRad = p.FlowAngle * (MathF.PI / 180f);
            Vector2 zoneGravity = new Vector2(-MathF.Sin(angleRad), MathF.Cos(angleRad)) * (p.Strength * 100f);
            body.LinearVelocity += (zoneGravity - gravity) * deltaTime;
        }

        private static void ApplyConveyor(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;
            float angle = p.FlowAngle * MathF.PI / 180f;
            Vector2 direction = new(MathF.Cos(angle), MathF.Sin(angle));
            float along = Vector2.Dot(body.LinearVelocity, direction);
            float blend = 1f - MathF.Exp(-MathF.Max(p.Strength, 0f) * deltaTime);
            body.LinearVelocity += direction * ((p.FlowSpeed - along) * blend);
        }

        private static void ApplySurfaceZone(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;
            body.Restitution = MathF.Max(0f, p.Buoyancy);
            body.Friction = MathF.Max(0f, p.Drag);
            if (p.Strength > 0f)
            {
                float decay = MathF.Exp(-p.Strength * deltaTime);
                body.LinearVelocity *= decay;
                body.AngularVelocity *= decay;
            }
        }

        private void ProcessImpulses(int frame)
        {
            foreach (var area in activeAreas)
            {
                if (area.Definition.Kind != AreaKind.Impulse) continue;

                var p = area.Parameters;
                int local = frame - area.Track.StartFrame;
                int delay = Math.Max(0, p.ImpulseDelayFrames);
                if (local < delay) continue;

                int elapsed = local - delay;
                bool fire = p.ImpulseIntervalFrames > 0
                    ? elapsed % p.ImpulseIntervalFrames == 0
                    : elapsed == 0;
                if (!fire) continue;

                float radius = p.ImpulseRadius;
                float falloffExp = MathF.Max(0f, p.ImpulseFalloff);
                float dirRad = p.FlowAngle * MathF.PI / 180f;
                Vector2 dirUnit = new(MathF.Cos(dirRad), MathF.Sin(dirRad));
                float spinRad = p.ImpulseSpin * MathF.PI / 180f;

                foreach (var track in tracks)
                {
                    if (!track.IsSpawned || track.IsArea || track.BodyType == BodyType.Static || !IsTarget(area, track)) continue;

                    foreach (var body in track.Bodies)
                    {
                        if (!body.IsActive || body.InvMass == 0f) continue;

                        Vector2 offset = body.Position - area.Center;
                        float distance = offset.Length();

                        float factor;
                        if (radius > 0f)
                        {
                            if (distance > radius) continue;
                            float norm = 1f - distance / radius;
                            factor = falloffExp > 0f ? MathF.Pow(norm, falloffExp) : 1f;
                        }
                        else
                        {
                            if (!Contains(area, body.Position)) continue;
                            float maxHalf = MathF.Max(area.Bounds.Right - area.Bounds.Left, area.Bounds.Bottom - area.Bounds.Top) * 0.5f;
                            float norm = maxHalf > 1e-3f ? Math.Clamp(1f - distance / maxHalf, 0f, 1f) : 1f;
                            factor = falloffExp > 0f ? MathF.Pow(norm, falloffExp) : 1f;
                        }

                        Vector2 direction = p.ImpulseMode switch
                        {
                            ImpulseMode.Implode => distance > 1e-3f ? -offset / distance : Vector2.Zero,
                            ImpulseMode.Directional => dirUnit,
                            _ => distance > 1e-3f ? offset / distance : dirUnit,
                        };

                        body.Wake();
                        body.LinearVelocity += direction * (p.Strength * factor);
                        if (!body.IsParticle && spinRad != 0f)
                        {
                            body.AngularVelocity += spinRad * factor;
                        }
                    }
                }
            }
        }

        private void ApplyWind(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;
            float turbulence = Math.Clamp(p.Turbulence, 0f, 1f);
            float gust = Noise(simulationTime, body.Position, 0f);
            float swirl = Noise(simulationTime, body.Position, 7.3f);

            float angle = p.FlowAngle * MathF.PI / 180f + turbulence * swirl * 0.7f;
            float speed = p.FlowSpeed * (1f + turbulence * gust * 0.8f);
            var direction = new Vector2(MathF.Cos(angle), MathF.Sin(angle));

            float along = Vector2.Dot(body.LinearVelocity, direction);
            float blend = 1f - MathF.Exp(-MathF.Max(p.Strength, 0f) * deltaTime);
            body.LinearVelocity += direction * ((speed - along) * blend);
        }

        private void ApplyWater(ActiveArea area, RigidBody body, float deltaTime)
        {
            var p = area.Parameters;

            float center = Vector2.Dot(body.Position, area.Side);
            if (center < area.SideRange.X || center > area.SideRange.Y) return;

            Vector2 bodyRange = Project(body.WorldAABB, area.Down);
            float height = MathF.Max(bodyRange.Y - bodyRange.X, 1f);
            float submerged = Math.Clamp((MathF.Min(bodyRange.Y, area.DownRange.Y) - MathF.Max(bodyRange.X, area.DownRange.X)) / height, 0f, 1f);
            if (submerged <= 0f) return;

            body.LinearVelocity -= gravity * (MathF.Max(p.Buoyancy, 0f) * submerged * deltaTime);

            float angle = p.FlowAngle * MathF.PI / 180f;
            var flow = new Vector2(MathF.Cos(angle), MathF.Sin(angle)) * p.FlowSpeed;
            float decay = MathF.Exp(-MathF.Max(p.Drag, 0f) * submerged * deltaTime);
            body.LinearVelocity = flow + (body.LinearVelocity - flow) * decay;
            body.AngularVelocity *= MathF.Sqrt(decay);
        }

        private static float Noise(float time, Vector2 position, float seed)
        {
            return 0.6f * MathF.Sin(time * 2.3f + position.X * 0.011f + position.Y * 0.007f + seed)
                 + 0.4f * MathF.Sin(time * 5.1f - position.X * 0.023f + position.Y * 0.017f + 1.3f + seed * 1.7f);
        }

        private void ProcessTriggers()
        {
            foreach (var track in tracks)
            {
                if (!track.IsSpawned) continue;
                foreach (var body in track.Bodies)
                {
                    if (!body.IsGhost || body.Opacity <= 0f) continue;
                    body.Opacity = MathF.Max(0f, body.Opacity - body.FadeRate);
                }
            }

            foreach (var area in activeAreas)
            {
                if (area.Definition.Kind != AreaKind.Trigger) continue;

                long id = area.Track.Sequence;
                foreach (var track in tracks)
                {
                    if (!track.IsSpawned || track.IsArea || !IsTarget(area, track)) continue;

                    if (track.IsFluid && area.Definition.Action is TriggerAction.Vanish or TriggerAction.Warp)
                    {
                        if (track.Bodies.Count > 0 && FireFluidTrigger(area, track)) area.Fired++;
                        continue;
                    }

                    foreach (var body in track.Bodies)
                    {
                        if (body.IsSpawning) continue;

                        body.UpdateWorldAABB();
                        bool overlapping = !body.IsGhost && Overlaps(area, body.WorldAABB);
                        int index = body.InsideTriggers.IndexOf(id);

                        if (overlapping && index < 0)
                        {
                            body.InsideTriggers.Add(id);
                            Fire(area, body);
                            area.Fired++;
                        }
                        else if (!overlapping && index >= 0)
                        {
                            body.InsideTriggers.RemoveAt(index);
                        }
                    }
                }
            }
        }

        private void Fire(ActiveArea area, RigidBody body)
        {
            var p = area.Parameters;
            switch (area.Definition.Action)
            {
                case TriggerAction.Vanish:
                    body.IsGhost = true;
                    float frames = MathF.Max(p.FadeSeconds, 0f) * parameters.Fps;
                    body.FadeRate = frames >= 1f ? 1f / frames : 1f;
                    break;

                case TriggerAction.Freeze:
                    body.IsFrozen = true;
                    body.Type = BodyType.Static;
                    body.LinearVelocity = Vector2.Zero;
                    body.AngularVelocity = 0f;
                    break;

                case TriggerAction.Launch:
                    float angle = p.LaunchAngle * MathF.PI / 180f;
                    var velocity = new Vector2(MathF.Cos(angle), MathF.Sin(angle)) * p.LaunchSpeed;
                    body.LinearVelocity = area.Definition.KeepVelocity ? body.LinearVelocity + velocity : velocity;
                    break;

                case TriggerAction.Warp:
                    body.Position = area.Center + p.WarpOffset;
                    if (!area.Definition.KeepVelocity)
                    {
                        body.LinearVelocity = Vector2.Zero;
                        body.AngularVelocity = 0f;
                    }
                    body.UpdateWorldAABB();
                    break;
            }
        }

        private static bool Overlaps(ActiveArea area, in Colliders.AABB box)
        {
            if (area.CornerMax.X < box.Min.X || area.CornerMin.X > box.Max.X || area.CornerMax.Y < box.Min.Y || area.CornerMin.Y > box.Max.Y) return false;
            return OverlapsOnAxis(area.Axis0, area.Range0, box) && OverlapsOnAxis(area.Axis1, area.Range1, box);
        }

        private static bool OverlapsOnAxis(Vector2 axis, Vector2 range, in Colliders.AABB box)
        {
            if (axis == Vector2.Zero) return true;
            Vector2 boxRange = Project(box, axis);
            return range.Y >= boxRange.X && boxRange.Y >= range.X;
        }

        public bool TryGetTriggerFrame(string name, int frame, bool wait, out int fireFrame)
        {
            fireFrame = 0;
            if (string.IsNullOrEmpty(name)) return false;

            bool entered = false;
            if (wait) Monitor.Enter(syncRoot, ref entered);
            else entered = Monitor.TryEnter(syncRoot);
            if (!entered) return false;

            try
            {
                if (wait) PullSettings();
                if (wait && hasParameters && frame > validUntil) EnsureSimulated(frame, false);

                bool found = false;
                foreach (var track in tracks)
                {
                    if (!track.IsInitialized) continue;
                    bool matchesArea = track.Area is { Kind: AreaKind.Trigger } && track.Name == name;
                    bool matchesCollision = !track.IsArea && track.CollisionTriggerName == name;
                    if (!matchesArea && !matchesCollision) continue;

                    int first = track.FirstTriggerLocal;
                    if (first == int.MaxValue || first > frame - track.StartFrame) continue;

                    int absolute = track.StartFrame + first;
                    if (!found || absolute < fireFrame)
                    {
                        fireFrame = absolute;
                        found = true;
                    }
                }
                return found;
            }
            finally
            {
                Monitor.Exit(syncRoot);
            }
        }
    }
}
