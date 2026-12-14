using System.Numerics;
using System.Runtime.CompilerServices;
using Vortice.Direct2D1;

namespace YMM4Physics2D.Core.Controllers
{
    public sealed partial class RigidBodyController
    {
        private void DrawSoftBody(ID2D1DeviceContext context, ID2D1Image input, InterpolationMode interpolationMode)
        {
            commandList?.Dispose();
            commandList = context.CreateCommandList();

            var grid = result.SoftBodyGrid!;
            var positions = result.SoftBodyPositions;
            var restImg = grid.RestImagePoints;
            if (positions.Count != restImg.Length || grid.Cells.Length == 0)
            {
                commandList.Close();
                return;
            }

            EnsureBrush(context, input, interpolationMode);
            var imgBounds = context.GetImageLocalBounds(input);
            if (imgBounds.Left >= imgBounds.Right || imgBounds.Top >= imgBounds.Bottom || !float.IsFinite(imgBounds.Left))
            {
                commandList.Close();
                return;
            }
            brush!.SourceRectangle = imgBounds;
            var baseBrushTransform = Matrix3x2.CreateTranslation(imgBounds.Left, imgBounds.Top);

            using var factory = context.Factory;
            using (var oldTarget = context.Target)
            {
                var oldTransform = context.Transform;
                context.Target = commandList;
                try
                {
                    context.BeginDraw();
                    try
                    {
                        DrawTrails(context);
                        DrawJointLines(context);

                        context.Transform = Matrix3x2.Identity;
                        var cells = grid.Cells;
                        for (int i = 0; i < cells.Length; i++)
                        {
                            ref readonly var cell = ref cells[i];
                            DrawTexturedTriangle(context, factory, brush, baseBrushTransform,
                                restImg[cell.TopLeft], restImg[cell.TopRight], restImg[cell.BottomRight],
                                positions[cell.TopLeft], positions[cell.TopRight], positions[cell.BottomRight]);
                            DrawTexturedTriangle(context, factory, brush, baseBrushTransform,
                                restImg[cell.TopLeft], restImg[cell.BottomRight], restImg[cell.BottomLeft],
                                positions[cell.TopLeft], positions[cell.BottomRight], positions[cell.BottomLeft]);
                        }
                        brush.Transform = baseBrushTransform;
                        DrawDebugOverlay(context);
                    }
                    finally
                    {
                        context.EndDraw();
                    }
                }
                finally
                {
                    context.Target = oldTarget;
                    context.Transform = oldTransform;
                }
            }

            commandList.Close();
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        private static void DrawTexturedTriangle(
            ID2D1DeviceContext context,
            ID2D1Factory factory,
            ID2D1ImageBrush imageBrush,
            in Matrix3x2 baseBrushTransform,
            Vector2 src0, Vector2 src1, Vector2 src2,
            Vector2 dst0, Vector2 dst1, Vector2 dst2)
        {
            if (!TryComputeAffine(src0, src1, src2, dst0, dst1, dst2, out var matrix)) return;

            Vector2 center = (dst0 + dst1 + dst2) * (1f / 3f);

            using var tri = factory.CreatePathGeometry();
            using (var sink = tri.Open())
            {
                sink.BeginFigure(ExpandVertex(dst0, center), FigureBegin.Filled);
                sink.AddLine(ExpandVertex(dst1, center));
                sink.AddLine(ExpandVertex(dst2, center));
                sink.EndFigure(FigureEnd.Closed);
                sink.Close();
            }

            imageBrush.Transform = baseBrushTransform * matrix;
            context.FillGeometry(tri, imageBrush);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector2 ExpandVertex(Vector2 p, Vector2 c)
        {
            Vector2 d = p - c;
            float lenSq = d.LengthSquared();
            return lenSq > 1e-6f ? p + d * (0.6f / MathF.Sqrt(lenSq)) : p;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool TryComputeAffine(
            Vector2 s0, Vector2 s1, Vector2 s2,
            Vector2 d0, Vector2 d1, Vector2 d2,
            out Matrix3x2 result)
        {
            float dx1 = s1.X - s0.X;
            float dy1 = s1.Y - s0.Y;
            float dx2 = s2.X - s0.X;
            float dy2 = s2.Y - s0.Y;
            float det = dx1 * dy2 - dy1 * dx2;
            if (MathF.Abs(det) < 1e-4f)
            {
                result = Matrix3x2.Identity;
                return false;
            }

            float invDet = 1f / det;
            float ux1 = d1.X - d0.X;
            float uy1 = d1.Y - d0.Y;
            float ux2 = d2.X - d0.X;
            float uy2 = d2.Y - d0.Y;

            float m11 = (ux1 * dy2 - ux2 * dy1) * invDet;
            float m21 = (ux2 * dx1 - ux1 * dx2) * invDet;
            float m12 = (uy1 * dy2 - uy2 * dy1) * invDet;
            float m22 = (uy2 * dx1 - uy1 * dx2) * invDet;
            float m31 = d0.X - (m11 * s0.X + m21 * s0.Y);
            float m32 = d0.Y - (m12 * s0.X + m22 * s0.Y);

            result = new Matrix3x2(m11, m12, m21, m22, m31, m32);
            return true;
        }
    }
}
