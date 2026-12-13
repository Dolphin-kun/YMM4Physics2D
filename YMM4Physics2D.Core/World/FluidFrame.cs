using System.Numerics;
using YMM4Physics2D.Core.Bodies;

namespace YMM4Physics2D.Core.World
{
    internal sealed class FluidFrame
    {
        private const float PositionScale = 8f;

        private readonly short[] positions;
        private readonly Half[] velocities;
        private readonly byte[] presences;

        public int Count => presences.Length;

        public FluidFrame(IReadOnlyList<RigidBody> bodies)
        {
            int count = bodies.Count;
            positions = new short[count * 2];
            velocities = new Half[count * 2];
            presences = new byte[count];

            for (int i = 0; i < count; i++)
            {
                var body = bodies[i];
                positions[i * 2] = Quantize(body.Position.X);
                positions[i * 2 + 1] = Quantize(body.Position.Y);
                velocities[i * 2] = (Half)body.LinearVelocity.X;
                velocities[i * 2 + 1] = (Half)body.LinearVelocity.Y;
                presences[i] = (byte)MathF.Round(Math.Clamp(body.Presence, 0f, 1f) * 255f);
            }
        }

        public void CopyTo(List<Vector2> positionList, List<Vector2> velocityList, List<float> presenceList)
        {
            int count = Count;
            positionList.EnsureCapacity(count);
            velocityList.EnsureCapacity(count);
            presenceList.EnsureCapacity(count);

            for (int i = 0; i < count; i++)
            {
                positionList.Add(new Vector2(positions[i * 2], positions[i * 2 + 1]) / PositionScale);
                velocityList.Add(new Vector2((float)velocities[i * 2], (float)velocities[i * 2 + 1]));
                presenceList.Add(presences[i] / 255f);
            }
        }

        private static short Quantize(float value)
        {
            return (short)Math.Clamp(MathF.Round(value * PositionScale), short.MinValue, short.MaxValue);
        }
    }
}
