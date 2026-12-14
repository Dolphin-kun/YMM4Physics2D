using System.Numerics;
using System.Runtime.CompilerServices;
using YMM4Physics2D.Core.Bodies;
using YMM4Physics2D.Core.Colliders;
using YMM4Physics2D.Core.Geometry;
using YMM4Physics2D.Core.Shapes;

namespace YMM4Physics2D.Core.World
{
    public sealed partial class PhysicsWorld
    {
        private static List<RigidBody> CreateSoftBodyBodies(BodyTrack track, ShapeVersion shape, Matrix3x2 imageTransform, float mass)
        {
            var grid = BuildSoftBodyGrid(shape, imageTransform, track.SoftGridSize);
            track.SoftBodyGrid = grid;
            if (grid == null) return [];
            return CreateSoftBodyBodiesFromGrid(grid, mass);
        }

        private static List<RigidBody> CreateSoftBodyBodiesFromGrid(SoftBodyGrid grid, float mass)
        {
            int count = grid.RestLocalPoints.Length;
            float nodeMass = MathF.Max(0.05f, mass / count);
            var bodies = new List<RigidBody>(count);
            for (int i = 0; i < count; i++)
            {
                var body = new RigidBody(Vector2.Zero, nodeMass, BodyType.Dynamic)
                {
                    ImageCentroid = grid.RestImagePoints[i],
                    LocalCentroid = grid.RestLocalPoints[i],
                };
                body.AddColliders([new CircleCollider(grid.NodeRadius, Vector2.Zero)]);
                bodies.Add(body);
            }
            return bodies;
        }

        private static SoftBodyGrid? BuildSoftBodyGrid(ShapeVersion shape, Matrix3x2 imageTransform, int gridSize)
        {
            if (shape.IsEmpty) return null;

            Vector2 min = new(float.MaxValue);
            Vector2 max = new(float.MinValue);
            foreach (var comp in shape.Components)
            {
                foreach (var part in comp.ConvexParts)
                {
                    for (int i = 0; i < part.Length; i++)
                    {
                        min = Vector2.Min(min, part[i]);
                        max = Vector2.Max(max, part[i]);
                    }
                }
            }

            Vector2 size = max - min;
            if (size.X < 4f || size.Y < 4f) return null;

            int divisions = Math.Clamp(gridSize, 2, 10);
            float aspect = size.X / MathF.Max(size.Y, 1f);
            int cols = Math.Clamp(aspect >= 1f ? divisions : (int)MathF.Round(divisions * aspect), 2, 10);
            int rows = Math.Clamp(aspect >= 1f ? (int)MathF.Round(divisions / aspect) : divisions, 2, 10);

            int nodeCols = cols + 1;
            int nodeRows = rows + 1;
            int total = nodeCols * nodeRows;

            var restImage = new Vector2[total];
            var restLocal = new Vector2[total];
            Vector2 centroidSum = Vector2.Zero;
            float invCols = 1f / cols;
            float invRows = 1f / rows;

            for (int r = 0; r < nodeRows; r++)
            {
                float y = min.Y + r * invRows * size.Y;
                int rowBase = r * nodeCols;
                for (int c = 0; c < nodeCols; c++)
                {
                    int idx = rowBase + c;
                    Vector2 imgPt = new(min.X + c * invCols * size.X, y);
                    Vector2 locPt = Vector2.Transform(imgPt, imageTransform);
                    restImage[idx] = imgPt;
                    restLocal[idx] = locPt;
                    centroidSum += locPt;
                }
            }

            Vector2 restCentroid = centroidSum / total;
            var springs = new List<SoftBodySpring>(total * 4);
            var cells = new SoftBodyCell[cols * rows];
            int cellIdx = 0;

            void AddSpring(int a, int b, float scale)
            {
                float len = Vector2.Distance(restLocal[a], restLocal[b]);
                if (len > 1e-3f) springs.Add(new SoftBodySpring(a, b, len, scale));
            }

            for (int r = 0; r < nodeRows; r++)
            {
                int rowBase = r * nodeCols;
                for (int c = 0; c < nodeCols; c++)
                {
                    int idx = rowBase + c;
                    if (c + 1 < nodeCols) AddSpring(idx, idx + 1, 1f);
                    if (r + 1 < nodeRows) AddSpring(idx, idx + nodeCols, 1f);
                    if (c + 1 < nodeCols && r + 1 < nodeRows)
                    {
                        AddSpring(idx, idx + nodeCols + 1, 0.7f);
                        AddSpring(idx + 1, idx + nodeCols, 0.7f);
                        cells[cellIdx++] = new SoftBodyCell(idx, idx + 1, idx + nodeCols + 1, idx + nodeCols);
                    }
                    if (c + 2 < nodeCols) AddSpring(idx, idx + 2, 0.35f);
                    if (r + 2 < nodeRows) AddSpring(idx, idx + nodeCols * 2, 0.35f);
                }
            }

            float spacingX = Vector2.Distance(restLocal[0], restLocal[1]);
            float spacingY = Vector2.Distance(restLocal[0], restLocal[nodeCols]);
            float nodeRadius = Math.Clamp(MathF.Min(spacingX, spacingY) * 0.42f, 3f, 24f);

            return new SoftBodyGrid(cols, rows, restImage, restLocal, restCentroid, [.. springs], cells, nodeRadius);
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        private void SolveSoftBodies(float deltaTime)
        {
            if (deltaTime <= 0f) return;

            for (int t = 0; t < tracks.Count; t++)
            {
                var track = tracks[t];
                if (!track.IsSpawned || !track.IsSoftBody || track.SoftBodyGrid is not { } grid) continue;

                var bodies = track.Bodies;
                int count = bodies.Count;
                var restLocal = grid.RestLocalPoints;
                if (count != restLocal.Length || count == 0) continue;

                var p = track.CurrentParameters;
                float stiffness = Math.Clamp(p.SoftStiffness, 0.05f, 1f);
                float damping = Math.Clamp(p.SoftDamping, 0f, 1f);

                float omega = MathF.Min(4f + stiffness * 22f, 0.45f / deltaTime);
                float kBase = omega * omega * deltaTime;
                float cBase = 2f * (0.15f + damping * 0.85f) * omega * deltaTime;

                var springs = grid.Springs;
                for (int i = 0; i < springs.Length; i++)
                {
                    ref readonly var s = ref springs[i];
                    var a = bodies[s.IndexA];
                    var b = bodies[s.IndexB];
                    if (a.IsSpawning || b.IsSpawning) continue;

                    Vector2 delta = b.Position - a.Position;
                    float distSq = delta.LengthSquared();
                    if (distSq < 1e-8f) continue;

                    float dist = MathF.Sqrt(distSq);
                    float invDist = 1f / dist;
                    Vector2 dir = delta * invDist;
                    float effInvMass = a.InvMass + b.InvMass;
                    if (effInvMass <= 0f) continue;

                    float stretch = dist - s.RestLength;
                    float relVel = Vector2.Dot(b.LinearVelocity - a.LinearVelocity, dir);
                    float impulse = (kBase * stretch + cBase * relVel) * (s.StiffnessScale / effInvMass);
                    if (!float.IsFinite(impulse)) continue;
                    impulse = Math.Clamp(impulse, -5000f / effInvMass, 5000f / effInvMass);
                    Vector2 j = dir * impulse;
                    a.LinearVelocity += j * a.InvMass;
                    b.LinearVelocity -= j * b.InvMass;
                }

                Vector2 cm = Vector2.Zero;
                for (int i = 0; i < count; i++) cm += bodies[i].Position;
                cm /= count;

                Vector2 restCm = grid.RestCentroid;
                float sumDot = 0f;
                float sumCross = 0f;
                for (int i = 0; i < count; i++)
                {
                    Vector2 q = restLocal[i] - restCm;
                    Vector2 r = bodies[i].Position - cm;
                    sumDot += Vector2.Dot(q, r);
                    sumCross += q.Cross(r);
                }

                float angle = MathF.Atan2(sumCross, sumDot);
                float cos = MathF.Cos(angle);
                float sin = MathF.Sin(angle);
                float matchFactor = MathF.Min(stiffness * 0.45f, 18f * deltaTime);

                for (int i = 0; i < count; i++)
                {
                    var body = bodies[i];
                    if (body.IsSpawning || body.InvMass == 0f) continue;

                    Vector2 q = restLocal[i] - restCm;
                    Vector2 goal = new(cm.X + q.X * cos - q.Y * sin, cm.Y + q.X * sin + q.Y * cos);
                    body.LinearVelocity += (goal - body.Position) * matchFactor;
                }
            }
        }

        private static void RecordSoftBody(BodyTrack track, ref BodyTrack.FrameRecord record)
        {
            var bodies = track.Bodies;
            int count = bodies.Count;
            Vector2[] positions = record.SoftBody is { Positions.Length: int len } && len == count
                ? record.SoftBody.Positions
                : new Vector2[count];

            for (int i = 0; i < count; i++)
            {
                positions[i] = bodies[i].Position;
            }

            record.SoftBodyGrid = track.SoftBodyGrid;
            if (record.SoftBody == null || !ReferenceEquals(record.SoftBody.Positions, positions))
            {
                record.SoftBody = new SoftBodyFrame(positions);
            }
        }
    }
}
