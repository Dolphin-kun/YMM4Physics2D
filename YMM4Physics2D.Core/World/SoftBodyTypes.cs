using System.Numerics;

namespace YMM4Physics2D.Core.World
{
    public readonly record struct SoftBodySpring(int IndexA, int IndexB, float RestLength, float StiffnessScale);

    public readonly record struct SoftBodyCell(int TopLeft, int TopRight, int BottomRight, int BottomLeft);

    public sealed class SoftBodyGrid(
        int cols,
        int rows,
        Vector2[] restImagePoints,
        Vector2[] restLocalPoints,
        Vector2 restCentroid,
        SoftBodySpring[] springs,
        SoftBodyCell[] cells,
        float nodeRadius)
    {
        public int Cols { get; } = cols;
        public int Rows { get; } = rows;
        public Vector2[] RestImagePoints { get; } = restImagePoints;
        public Vector2[] RestLocalPoints { get; } = restLocalPoints;
        public Vector2 RestCentroid { get; } = restCentroid;
        public SoftBodySpring[] Springs { get; } = springs;
        public SoftBodyCell[] Cells { get; } = cells;
        public float NodeRadius { get; } = nodeRadius;
    }

    public sealed class SoftBodyFrame(Vector2[] positions)
    {
        public Vector2[] Positions { get; } = positions;
    }
}
