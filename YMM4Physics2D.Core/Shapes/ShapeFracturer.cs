using System.Numerics;
using System.Runtime.CompilerServices;
using YMM4Physics2D.Core.Geometry;

namespace YMM4Physics2D.Core.Shapes
{
    public enum FractureMode
    {
        Voronoi = 0,
        Grid = 1,
    }

    public static class ShapeFracturer
    {
        private const float MinPieceArea = 16f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float NextRand(ref uint state)
        {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            return (state & 0x00FFFFFFu) * (1f / 16777216f);
        }

        public static ShapeVersion Fracture(ShapeVersion source, FractureMode mode, int pieceCount, int seed)
        {
            if (source.IsEmpty) return source;

            pieceCount = Math.Clamp(pieceCount, 2, 64);

            Vector2 min = new(float.MaxValue);
            Vector2 max = new(float.MinValue);
            foreach (var comp in source.Components)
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
            if (size.X < 2f || size.Y < 2f) return source;

            var bufA = new List<Vector2>(16);
            var bufB = new List<Vector2>(16);
            var components = mode == FractureMode.Grid
                ? FractureGrid(source, min, max, pieceCount, bufA, bufB)
                : FractureVoronoi(source, min, max, pieceCount, seed, bufA, bufB);

            if (components.Count == 0) return source;

            ulong hash = source.Hash ^ ((ulong)(uint)mode * 0x9E3779B97F4A7C15UL) ^ ((ulong)(uint)pieceCount * 0xBF58476D1CE4E5B9UL) ^ ((ulong)(uint)seed * 0x94D049BB133111EBUL);
            return new ShapeVersion(hash, [.. components]);
        }

        private static List<ShapeComponent> FractureGrid(ShapeVersion source, Vector2 min, Vector2 max, int pieceCount, List<Vector2> bufA, List<Vector2> bufB)
        {
            Vector2 size = max - min;
            float aspect = size.X / MathF.Max(size.Y, 1f);
            int cols = Math.Max(1, (int)MathF.Round(MathF.Sqrt(pieceCount * aspect)));
            int rows = Math.Max(1, (int)MathF.Ceiling((float)pieceCount / cols));
            float cellW = size.X / cols;
            float cellH = size.Y / rows;

            var result = new List<ShapeComponent>(cols * rows);
            var parts = new List<Vector2[]>();

            for (int r = 0; r < rows; r++)
            {
                float top = min.Y + r * cellH;
                float bottom = top + cellH;
                for (int c = 0; c < cols; c++)
                {
                    float left = min.X + c * cellW;
                    float right = left + cellW;
                    parts.Clear();

                    foreach (var comp in source.Components)
                    {
                        foreach (var convex in comp.ConvexParts)
                        {
                            bufA.Clear();
                            bufA.AddRange(convex);
                            if (!ClipHalfPlane(bufA, bufB, new Vector2(left, 0f), Vector2.UnitX)) continue;
                            if (!ClipHalfPlane(bufB, bufA, new Vector2(right, 0f), -Vector2.UnitX)) continue;
                            if (!ClipHalfPlane(bufA, bufB, new Vector2(0f, top), Vector2.UnitY)) continue;
                            if (!ClipHalfPlane(bufB, bufA, new Vector2(0f, bottom), -Vector2.UnitY)) continue;

                            var arr = bufA.ToArray();
                            if (GeometryUtils.CalculateArea(arr) >= MinPieceArea) parts.Add(arr);
                        }
                    }

                    if (parts.Count > 0) result.Add(BuildComponent(parts));
                }
            }
            return result;
        }

        private static List<ShapeComponent> FractureVoronoi(ShapeVersion source, Vector2 min, Vector2 max, int pieceCount, int seed, List<Vector2> bufA, List<Vector2> bufB)
        {
            Vector2 size = max - min;
            uint rng = (uint)(seed == 0 ? 12345 : seed);
            var sites = new Vector2[pieceCount];

            float aspect = size.X / MathF.Max(size.Y, 1f);
            int cols = Math.Max(1, (int)MathF.Round(MathF.Sqrt(pieceCount * aspect)));
            int rows = Math.Max(1, (int)MathF.Ceiling((float)pieceCount / cols));
            int idx = 0;
            for (int r = 0; r < rows && idx < pieceCount; r++)
            {
                for (int c = 0; c < cols && idx < pieceCount; c++)
                {
                    float x = min.X + ((c + 0.15f + NextRand(ref rng) * 0.7f) / cols) * size.X;
                    float y = min.Y + ((r + 0.15f + NextRand(ref rng) * 0.7f) / rows) * size.Y;
                    sites[idx++] = new Vector2(x, y);
                }
            }

            var result = new List<ShapeComponent>(pieceCount);
            var parts = new List<Vector2[]>();

            for (int i = 0; i < pieceCount; i++)
            {
                Vector2 site = sites[i];
                parts.Clear();

                foreach (var comp in source.Components)
                {
                    foreach (var convex in comp.ConvexParts)
                    {
                        var src = bufA;
                        var dst = bufB;
                        src.Clear();
                        src.AddRange(convex);

                        bool valid = true;
                        for (int j = 0; j < pieceCount; j++)
                        {
                            if (i == j) continue;
                            Vector2 mid = (site + sites[j]) * 0.5f;
                            Vector2 inward = site - sites[j];
                            if (!ClipHalfPlane(src, dst, mid, inward))
                            {
                                valid = false;
                                break;
                            }
                            (src, dst) = (dst, src);
                        }

                        if (valid && src.Count >= 3)
                        {
                            var arr = src.ToArray();
                            if (GeometryUtils.CalculateArea(arr) >= MinPieceArea) parts.Add(arr);
                        }
                    }
                }

                if (parts.Count > 0) result.Add(BuildComponent(parts));
            }
            return result;
        }

        private static ShapeComponent BuildComponent(List<Vector2[]> parts)
        {
            float totalArea = 0f;
            Vector2 weighted = Vector2.Zero;
            var array = parts.ToArray();
            for (int i = 0; i < array.Length; i++)
            {
                var p = array[i];
                float area = GeometryUtils.CalculateArea(p);
                Vector2 centroid = GeometryUtils.CalculateCentroid(p);
                totalArea += area;
                weighted += centroid * area;
            }
            Vector2 finalCentroid = totalArea > 0f ? weighted / totalArea : Vector2.Zero;
            return new ShapeComponent(array, array, totalArea, finalCentroid);
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        private static bool ClipHalfPlane(List<Vector2> input, List<Vector2> output, Vector2 planePoint, Vector2 inwardNormal)
        {
            output.Clear();
            int count = input.Count;
            if (count < 3) return false;

            Vector2 prev = input[count - 1];
            float prevDist = Vector2.Dot(prev - planePoint, inwardNormal);

            for (int i = 0; i < count; i++)
            {
                Vector2 curr = input[i];
                float currDist = Vector2.Dot(curr - planePoint, inwardNormal);

                if (currDist >= 0f)
                {
                    if (prevDist < 0f)
                    {
                        float t = prevDist / (prevDist - currDist);
                        output.Add(Vector2.Lerp(prev, curr, t));
                    }
                    output.Add(curr);
                }
                else if (prevDist >= 0f)
                {
                    float t = prevDist / (prevDist - currDist);
                    output.Add(Vector2.Lerp(prev, curr, t));
                }

                prev = curr;
                prevDist = currDist;
            }

            return output.Count >= 3;
        }
    }
}
