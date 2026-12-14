using System.Numerics;
using System.Runtime.CompilerServices;
using YMM4Physics2D.Core.Bodies;
using YMM4Physics2D.Core.Geometry;
using YMM4Physics2D.Core.Shapes;

namespace YMM4Physics2D.Core.World
{
    public sealed partial class PhysicsWorld
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float NextRand(ref uint state)
        {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            return (state & 0x00FFFFFFu) * (1f / 16777216f);
        }

        private void ProcessShatters(int frame)
        {
            for (int t = 0; t < tracks.Count; t++)
            {
                var track = tracks[t];
                if (!track.IsSpawned || track.IsArea || track.IsFluid || track.IsSoftBody || track.IsShattered) continue;
                var cfg = track.Shatter;
                if (!cfg.Enabled || track.SpawnedShape is not { } baseShape || track.Bodies.Count == 0) continue;

                int local = frame - track.StartFrame;
                bool shouldShatter = (cfg.ForceFrame > 0 && local >= cfg.ForceFrame) || (cfg.Threshold <= 0f && cfg.ForceFrame <= 0);
                if (!shouldShatter && cfg.Threshold > 0f)
                {
                    for (int i = 0; i < track.Bodies.Count; i++)
                    {
                        if (track.Bodies[i].MaxImpactSpeed >= cfg.Threshold)
                        {
                            shouldShatter = true;
                            break;
                        }
                    }
                }
                if (!shouldShatter) continue;

                var fractured = ShapeFracturer.Fracture(baseShape, cfg.Mode, cfg.Pieces, cfg.Seed);
                if (fractured.IsEmpty || fractured.Components.Length <= 1) continue;

                var oldBodies = track.Bodies;
                var oldTransform = track.SpawnedTransform;
                var p = track.CurrentParameters;
                var newBodies = BodyFactory.CreateBodies(fractured, oldTransform, true, BodyType.Dynamic, p.Mass, track.CollisionMargin);

                Vector2 centerSum = Vector2.Zero;
                for (int i = 0; i < oldBodies.Count; i++) centerSum += oldBodies[i].Position;
                Vector2 shatterCenter = centerSum / oldBodies.Count;

                uint rngState = (uint)((cfg.Seed == 0 ? 1 : cfg.Seed) ^ (frame * 7919) ^ 0x9E3779B9);
                if (rngState == 0) rngState = 1u;

                for (int i = 0; i < newBodies.Count; i++)
                {
                    var piece = newBodies[i];
                    RigidBody source = oldBodies[0];
                    float bestDist = float.MaxValue;
                    for (int j = 0; j < oldBodies.Count; j++)
                    {
                        float d = Vector2.DistanceSquared(oldBodies[j].ImageCentroid, piece.ImageCentroid);
                        if (d < bestDist)
                        {
                            bestDist = d;
                            source = oldBodies[j];
                        }
                    }

                    Vector2 anchor = Vector2.Transform(piece.ImageCentroid, oldTransform) - source.LocalCentroid;
                    Vector2 worldPos = source.Position + anchor.Rotate(source.Rotation);

                    piece.Position = worldPos;
                    piece.Rotation = source.Rotation;

                    Vector2 outward = worldPos - shatterCenter;
                    float lenSq = outward.LengthSquared();
                    Vector2 dir;
                    if (lenSq > 1e-6f)
                    {
                        dir = outward / MathF.Sqrt(lenSq);
                    }
                    else
                    {
                        float a = NextRand(ref rngState) * MathF.Tau;
                        dir = new Vector2(MathF.Cos(a), MathF.Sin(a));
                    }

                    float spreadSpeed = cfg.Spread * (0.6f + NextRand(ref rngState) * 0.8f);
                    piece.LinearVelocity = source.LinearVelocity
                        + Vector2Extensions.Cross(source.AngularVelocity, worldPos - source.Position)
                        + dir * spreadSpeed;
                    piece.AngularVelocity = source.AngularVelocity + (NextRand(ref rngState) * 2f - 1f) * (cfg.Spread * 0.015f);
                    piece.CollisionGroup = track.CollisionGroup;
                    piece.CollideSameGroup = track.CollideSameGroup;
                    piece.CollideOtherGroups = track.CollideOtherGroups;
                    piece.UpdateWorldAABB();
                }

                track.Bodies = newBodies;
                track.IsShattered = true;
                track.ShatteredShape = fractured;
                track.SpawnedShape = fractured;
                ApplyParameters(track, p);
                bodiesDirty = true;
            }
        }

        private void ProcessEmitters(int frame, float deltaTime)
        {
            for (int t = 0; t < tracks.Count; t++)
            {
                var track = tracks[t];
                if (!track.IsSpawned || track.IsArea || track.IsFluid || track.IsSoftBody || track.BodyType == BodyType.Static) continue;
                var cfg = track.Emitter;
                if (!cfg.Enabled || track.SpawnedShape is not { } shape) continue;

                var observation = track.GetObservation(frame - track.StartFrame);
                if (observation == null) continue;

                if (cfg.Lifetime > 0f)
                {
                    for (int i = 0; i < track.Bodies.Count; i++)
                    {
                        var body = track.Bodies[i];
                        if (body.IsGhost && body.Opacity <= 0f) continue;
                        body.Age += deltaTime;
                        if (body.Age >= cfg.Lifetime)
                        {
                            body.IsGhost = true;
                            body.Opacity = 0f;
                            body.LinearVelocity = Vector2.Zero;
                            body.AngularVelocity = 0f;
                        }
                    }
                }

                if (cfg.Rate <= 0f) continue;

                int maxCount = Math.Clamp(cfg.MaxCount, 1, 200);
                track.EmitAccumulator += cfg.Rate * deltaTime;
                int toSpawn = (int)track.EmitAccumulator;
                if (toSpawn <= 0) continue;
                track.EmitAccumulator -= toSpawn;

                var p = track.CurrentParameters;
                float spreadRad = cfg.SpreadAngle * (MathF.PI / 180f);
                float variance = Math.Clamp(cfg.SpeedVariance, 0f, 1f);

                for (int n = 0; n < toSpawn; n++)
                {
                    int slotIndex = track.EmittedCount % maxCount;
                    uint rngState = unchecked((uint)(track.Sequence * 31337L) ^ (uint)(track.EmittedCount * 7919) ^ 0x517CC1B7u);
                    if (rngState == 0) rngState = 1u;
                    track.EmittedCount++;

                    RigidBody body;
                    if (track.Bodies.Count < maxCount)
                    {
                        var spawned = BodyFactory.CreateBodies(shape, track.SpawnedTransform, false, BodyType.Dynamic, p.Mass, track.CollisionMargin);
                        if (spawned.Count == 0) continue;
                        body = spawned[0];
                        track.Bodies.Add(body);
                    }
                    else
                    {
                        body = track.Bodies[slotIndex];
                        body.IsGhost = false;
                        body.IsFrozen = false;
                        body.Opacity = 1f;
                        body.FadeRate = 0f;
                        body.Age = 0f;
                        body.InsideTriggers.Clear();
                        body.Wake();
                    }

                    body.Position = observation.Value.Draw + body.LocalCentroid.Rotate(observation.Value.Rotation);
                    body.Rotation = observation.Value.Rotation;

                    Vector2 baseVel = p.InitialVelocity;
                    float jitterAngle = (NextRand(ref rngState) - 0.5f) * spreadRad;
                    float speedScale = 1f + (NextRand(ref rngState) * 2f - 1f) * variance;

                    if (baseVel.LengthSquared() < 1e-4f && spreadRad > 0f)
                    {
                        float angle = (NextRand(ref rngState) - 0.5f) * spreadRad;
                        body.LinearVelocity = new Vector2(MathF.Sin(angle), -MathF.Cos(angle)) * (150f * speedScale);
                    }
                    else
                    {
                        body.LinearVelocity = baseVel.Rotate(jitterAngle) * speedScale;
                    }

                    body.AngularVelocity = p.InitialAngularVelocity * speedScale;
                    body.Restitution = p.Restitution;
                    body.Friction = p.Friction;
                    body.LinearDamping = p.LinearDamping;
                    body.AngularDamping = p.AngularDamping;
                    body.CollisionGroup = track.CollisionGroup;
                    body.CollideSameGroup = track.CollideSameGroup;
                    body.CollideOtherGroups = track.CollideOtherGroups;
                    body.UpdateWorldAABB();

                    bodiesDirty = true;
                }
            }
        }
    }
}
