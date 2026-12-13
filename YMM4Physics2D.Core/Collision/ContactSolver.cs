using System.Numerics;
using System.Runtime.CompilerServices;
using YMM4Physics2D.Core.Bodies;
using YMM4Physics2D.Core.Geometry;

namespace YMM4Physics2D.Core.Collision
{
    internal readonly record struct ContactKey(long OwnerA, int BodyA, int ColliderA, long OwnerB, int BodyB, int ColliderB);

    internal struct CachedContact
    {
        public int Count;
        public Vector2 Local1;
        public Vector2 Local2;
        public float Normal1;
        public float Tangent1;
        public float Normal2;
        public float Tangent2;
    }

    internal struct ContactPoint
    {
        public Vector2 LocalA;
        public Vector2 RA;
        public Vector2 RB;
        public float NormalMass;
        public float TangentMass;
        public float Bias;
        public float ApproachVelocity;
        public float NormalImpulse;
        public float TangentImpulse;
        public float MaxNormalImpulse;
    }

    internal struct ContactConstraint
    {
        public ContactKey Key;
        public RigidBody BodyA;
        public RigidBody BodyB;
        public Vector2 Normal;
        public Vector2 Tangent;
        public float Depth;
        public Vector2 OriginA;
        public Vector2 OriginB;
        public float Friction;
        public float Restitution;
        public float InvMassA;
        public float InvMassB;
        public float InvInertiaA;
        public float InvInertiaB;
        public int Count;
        public ContactPoint Point1;
        public ContactPoint Point2;
        public bool UseBlock;
        public float K11;
        public float K12;
        public float K22;
        public float InvK11;
        public float InvK12;
        public float InvK22;
    }

    internal static class ContactSolver
    {
        private const float MaxConditionNumber = 1000f;
        private const float MatchDistanceSquared = 3f * 3f;

        public static bool Prepare(in Manifold m, float deltaTime, out ContactConstraint c)
        {
            RigidBody bodyA = m.BodyA;
            RigidBody bodyB = m.BodyB;

            c = new ContactConstraint
            {
                Key = new ContactKey(bodyA.OwnerId, bodyA.Index, m.ColliderA, bodyB.OwnerId, bodyB.Index, m.ColliderB),
                BodyA = bodyA,
                BodyB = bodyB,
                Normal = m.Normal,
                Tangent = new Vector2(-m.Normal.Y, m.Normal.X),
                Depth = m.Depth,
                OriginA = m.OriginA,
                OriginB = m.OriginB,
                Friction = MathF.Sqrt(bodyA.Friction * bodyB.Friction),
                Restitution = MathF.Min(bodyA.Restitution, bodyB.Restitution),
                InvMassA = bodyA.SolverInvMass,
                InvMassB = bodyB.SolverInvMass,
                InvInertiaA = bodyA.SolverInvInertia,
                InvInertiaB = bodyB.SolverInvInertia,
                Count = m.ContactCount,
            };

            if (c.InvMassA + c.InvMassB == 0f || c.Count == 0) return false;

            float inverseDelta = 1f / deltaTime;
            PreparePoint(ref c, ref c.Point1, m.Contact1, m.Separation1, inverseDelta);
            if (c.Count > 1)
            {
                PreparePoint(ref c, ref c.Point2, m.Contact2, m.Separation2, inverseDelta);
                PrepareBlock(ref c);
            }
            return true;
        }

        private static void PreparePoint(ref ContactConstraint c, ref ContactPoint point, Vector2 contact, float separation, float inverseDelta)
        {
            point.RA = contact - c.BodyA.Position;
            point.RB = contact - c.BodyB.Position;
            point.LocalA = point.RA.Rotate(-c.BodyA.Rotation);

            point.NormalMass = InverseOrZero(EffectiveInvMass(c, point.RA, point.RB, c.Normal));
            point.TangentMass = InverseOrZero(EffectiveInvMass(c, point.RA, point.RB, c.Tangent));

            point.ApproachVelocity = Vector2.Dot(StartRelativeVelocity(c, point.RA, point.RB), c.Normal);
            point.Bias = separation > 0f ? -separation * inverseDelta : 0f;
        }

        private static void PrepareBlock(ref ContactConstraint c)
        {
            float rn1A = c.Point1.RA.Cross(c.Normal);
            float rn1B = c.Point1.RB.Cross(c.Normal);
            float rn2A = c.Point2.RA.Cross(c.Normal);
            float rn2B = c.Point2.RB.Cross(c.Normal);
            float massSum = c.InvMassA + c.InvMassB;

            c.K11 = massSum + c.InvInertiaA * rn1A * rn1A + c.InvInertiaB * rn1B * rn1B;
            c.K22 = massSum + c.InvInertiaA * rn2A * rn2A + c.InvInertiaB * rn2B * rn2B;
            c.K12 = massSum + c.InvInertiaA * rn1A * rn2A + c.InvInertiaB * rn1B * rn2B;

            float determinant = c.K11 * c.K22 - c.K12 * c.K12;
            if (c.K11 * c.K11 < MaxConditionNumber * determinant)
            {
                float inverse = 1f / determinant;
                c.InvK11 = c.K22 * inverse;
                c.InvK12 = -c.K12 * inverse;
                c.InvK22 = c.K11 * inverse;
                c.UseBlock = true;
            }
        }

        public static void WarmStart(ref ContactConstraint c, in CachedContact cached, float deltaTime)
        {
            int first = MatchCached(c.Point1.LocalA, cached, -1);
            int second = c.Count > 1 ? MatchCached(c.Point2.LocalA, cached, first) : -1;
            if (first >= 0 && second < 0 && c.Count > 1 && Vector2.DistanceSquared(c.Point2.LocalA, CachedLocal(cached, first)) < Vector2.DistanceSquared(c.Point1.LocalA, CachedLocal(cached, first)))
            {
                second = first;
                first = MatchCached(c.Point1.LocalA, cached, second);
            }
            WarmStartPoint(ref c, ref c.Point1, cached, first, deltaTime);
            if (c.Count > 1) WarmStartPoint(ref c, ref c.Point2, cached, second, deltaTime);
        }

        private static Vector2 CachedLocal(in CachedContact cached, int index) => index == 0 ? cached.Local1 : cached.Local2;

        private static int MatchCached(Vector2 local, in CachedContact cached, int exclude)
        {
            int best = -1;
            float bestDistance = MatchDistanceSquared;
            for (int i = 0; i < cached.Count; i++)
            {
                if (i == exclude) continue;
                float distance = Vector2.DistanceSquared(local, CachedLocal(cached, i));
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    best = i;
                }
            }
            return best;
        }

        private static void WarmStartPoint(ref ContactConstraint c, ref ContactPoint point, in CachedContact cached, int index, float deltaTime)
        {
            if (index < 0) return;
            float normal = index == 0 ? cached.Normal1 : cached.Normal2;
            float tangent = index == 0 ? cached.Tangent1 : cached.Tangent2;

            point.NormalImpulse = normal * deltaTime;
            point.TangentImpulse = tangent * deltaTime;
            ApplyImpulse(c, point.RA, point.RB, c.Normal * point.NormalImpulse + c.Tangent * point.TangentImpulse);
        }

        public static CachedContact ToCache(in ContactConstraint c, float deltaTime)
        {
            float scale = 1f / deltaTime;
            return new CachedContact
            {
                Count = c.Count,
                Local1 = c.Point1.LocalA,
                Local2 = c.Point2.LocalA,
                Normal1 = c.Point1.NormalImpulse * scale,
                Tangent1 = c.Point1.TangentImpulse * scale,
                Normal2 = c.Point2.NormalImpulse * scale,
                Tangent2 = c.Point2.TangentImpulse * scale,
            };
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        public static void SolveVelocity(ref ContactConstraint c)
        {
            SolveFriction(ref c, ref c.Point1);
            if (c.Count > 1) SolveFriction(ref c, ref c.Point2);

            if (c.UseBlock)
            {
                SolveBlock(ref c);
            }
            else
            {
                SolveNormal(ref c, ref c.Point1);
                if (c.Count > 1) SolveNormal(ref c, ref c.Point2);
            }

            c.Point1.MaxNormalImpulse = MathF.Max(c.Point1.MaxNormalImpulse, c.Point1.NormalImpulse);
            c.Point2.MaxNormalImpulse = MathF.Max(c.Point2.MaxNormalImpulse, c.Point2.NormalImpulse);
        }

        private static void SolveNormal(ref ContactConstraint c, ref ContactPoint point)
        {
            float velocityAlongNormal = Vector2.Dot(RelativeVelocity(c, point.RA, point.RB), c.Normal);
            float lambda = -point.NormalMass * (velocityAlongNormal - point.Bias);
            float accumulated = MathF.Max(point.NormalImpulse + lambda, 0f);
            lambda = accumulated - point.NormalImpulse;
            point.NormalImpulse = accumulated;
            ApplyImpulse(c, point.RA, point.RB, c.Normal * lambda);
        }

        private static void SolveBlock(ref ContactConstraint c)
        {
            ref var p1 = ref c.Point1;
            ref var p2 = ref c.Point2;

            float a1 = p1.NormalImpulse;
            float a2 = p2.NormalImpulse;
            float vn1 = Vector2.Dot(RelativeVelocity(c, p1.RA, p1.RB), c.Normal);
            float vn2 = Vector2.Dot(RelativeVelocity(c, p2.RA, p2.RB), c.Normal);
            float b1 = vn1 - p1.Bias - (c.K11 * a1 + c.K12 * a2);
            float b2 = vn2 - p2.Bias - (c.K12 * a1 + c.K22 * a2);

            float x1 = -(c.InvK11 * b1 + c.InvK12 * b2);
            float x2 = -(c.InvK12 * b1 + c.InvK22 * b2);
            if (x1 >= 0f && x2 >= 0f)
            {
                ApplyBlock(ref c, x1, x2);
                return;
            }

            x1 = -p1.NormalMass * b1;
            if (x1 >= 0f && c.K12 * x1 + b2 >= 0f)
            {
                ApplyBlock(ref c, x1, 0f);
                return;
            }

            x2 = -p2.NormalMass * b2;
            if (x2 >= 0f && c.K12 * x2 + b1 >= 0f)
            {
                ApplyBlock(ref c, 0f, x2);
                return;
            }

            if (b1 >= 0f && b2 >= 0f)
            {
                ApplyBlock(ref c, 0f, 0f);
            }
        }

        private static void ApplyBlock(ref ContactConstraint c, float x1, float x2)
        {
            float d1 = x1 - c.Point1.NormalImpulse;
            float d2 = x2 - c.Point2.NormalImpulse;
            ApplyImpulse(c, c.Point1.RA, c.Point1.RB, c.Normal * d1);
            ApplyImpulse(c, c.Point2.RA, c.Point2.RB, c.Normal * d2);
            c.Point1.NormalImpulse = x1;
            c.Point2.NormalImpulse = x2;
        }

        private static void SolveFriction(ref ContactConstraint c, ref ContactPoint point)
        {
            float velocityAlongTangent = Vector2.Dot(RelativeVelocity(c, point.RA, point.RB), c.Tangent);
            float maxFriction = c.Friction * point.NormalImpulse;
            float lambda = -point.TangentMass * velocityAlongTangent;
            float accumulated = Math.Clamp(point.TangentImpulse + lambda, -maxFriction, maxFriction);
            lambda = accumulated - point.TangentImpulse;
            point.TangentImpulse = accumulated;
            ApplyImpulse(c, point.RA, point.RB, c.Tangent * lambda);
        }

        public static bool PrepareRestitution(ref ContactConstraint c, float threshold)
        {
            if (c.Restitution == 0f) return false;

            bool bounced = PrepareBounce(ref c, ref c.Point1, threshold);
            if (c.Count > 1) bounced |= PrepareBounce(ref c, ref c.Point2, threshold);
            return bounced;
        }

        private static bool PrepareBounce(ref ContactConstraint c, ref ContactPoint point, float threshold)
        {
            if (point.ApproachVelocity >= -threshold || point.MaxNormalImpulse <= 0f) return false;

            point.Bias = MathF.Max(point.Bias, -c.Restitution * point.ApproachVelocity);
            return true;
        }

        public static void SolvePosition(in ContactConstraint c, float percent, float slop)
        {
            if (c.Depth <= 0f) return;

            float invMassSum = c.InvMassA + c.InvMassB;
            if (invMassSum == 0f) return;

            RigidBody bodyA = c.BodyA;
            RigidBody bodyB = c.BodyB;
            float separated = Vector2.Dot((bodyB.Position - c.OriginB) - (bodyA.Position - c.OriginA), c.Normal);
            float depth = c.Depth - separated - slop;
            if (depth <= 0f) return;

            Vector2 correction = c.Normal * (depth / invMassSum * percent);
            if (c.InvMassA != 0f) bodyA.Position -= correction * c.InvMassA;
            if (c.InvMassB != 0f) bodyB.Position += correction * c.InvMassB;
        }

        private static Vector2 RelativeVelocity(in ContactConstraint c, Vector2 rA, Vector2 rB)
        {
            Vector2 velocityA = c.BodyA.LinearVelocity + Vector2Extensions.Cross(c.BodyA.AngularVelocity, rA);
            Vector2 velocityB = c.BodyB.LinearVelocity + Vector2Extensions.Cross(c.BodyB.AngularVelocity, rB);
            return velocityB - velocityA;
        }

        private static Vector2 StartRelativeVelocity(in ContactConstraint c, Vector2 rA, Vector2 rB)
        {
            Vector2 velocityA = c.BodyA.StartVelocity + Vector2Extensions.Cross(c.BodyA.StartAngularVelocity, rA);
            Vector2 velocityB = c.BodyB.StartVelocity + Vector2Extensions.Cross(c.BodyB.StartAngularVelocity, rB);
            return velocityB - velocityA;
        }

        private static void ApplyImpulse(
in ContactConstraint c, Vector2 rA, Vector2 rB, Vector2 impulse)
        {
            if (c.InvMassA != 0f)
            {
                c.BodyA.LinearVelocity -= impulse * c.InvMassA;
                c.BodyA.AngularVelocity -= rA.Cross(impulse) * c.InvInertiaA;
            }
            if (c.InvMassB != 0f)
            {
                c.BodyB.LinearVelocity += impulse * c.InvMassB;
                c.BodyB.AngularVelocity += rB.Cross(impulse) * c.InvInertiaB;
            }
        }

        private static float EffectiveInvMass(in ContactConstraint c, Vector2 rA, Vector2 rB, Vector2 direction)
        {
            float crossA = rA.Cross(direction);
            float crossB = rB.Cross(direction);
            return c.InvMassA + c.InvMassB + crossA * crossA * c.InvInertiaA + crossB * crossB * c.InvInertiaB;
        }

        private static float InverseOrZero(float value)
        {
            return value > 0f ? 1f / value : 0f;
        }
    }
}
