using System.Numerics;
using YMM4Physics2D.Core.Bodies;

namespace YMM4Physics2D.Core.Collision
{
    public struct Manifold(RigidBody a, RigidBody b)
    {
        public RigidBody BodyA = a;
        public RigidBody BodyB = b;
        public Vector2 OriginA = a.Position;
        public Vector2 OriginB = b.Position;
        public int ColliderA;
        public int ColliderB;

        public Vector2 Normal = Vector2.Zero;
        public float Depth = 0f;
        public Vector2 Contact1 = Vector2.Zero;
        public Vector2 Contact2 = Vector2.Zero;
        public float Separation1;
        public float Separation2;
        public int ContactCount = 0;

        public readonly float MinSeparation => ContactCount > 1 ? MathF.Min(Separation1, Separation2) : Separation1;

        public void AddContact(Vector2 point, float separation)
        {
            if (ContactCount == 0)
            {
                Contact1 = point;
                Separation1 = separation;
                ContactCount = 1;
            }
            else if (ContactCount == 1)
            {
                Contact2 = point;
                Separation2 = separation;
                ContactCount = 2;
            }
        }

    }
}
