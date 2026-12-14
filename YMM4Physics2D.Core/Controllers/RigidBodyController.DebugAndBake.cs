using System.IO;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Serialization;
using Vortice.Direct2D1;
using Vortice.Mathematics;
using YMM4Physics2D.Core.Shapes;
using YMM4Physics2D.Core.World;

namespace YMM4Physics2D.Core.Controllers
{
    public enum BakeMode
    {
        Off = 0,
        LockCache = 1,
        ExportJson = 2,
        ImportJson = 4,
    }

    public sealed partial class RigidBodyController
    {
        private static readonly JsonSerializerOptions BakeJsonOptions = new() { WriteIndented = false };

        private sealed class BakedPoseData
        {
            public float X { get; set; }
            public float Y { get; set; }
            public float Rotation { get; set; }
            public float Opacity { get; set; } = 1f;
            public float Vx { get; set; }
            public float Vy { get; set; }
            public float Av { get; set; }
            public float Cx { get; set; }
            public float Cy { get; set; }
        }

        private sealed class BakedFrameData
        {
            public float M11 { get; set; } = 1f;
            public float M12 { get; set; }
            public float M21 { get; set; }
            public float M22 { get; set; } = 1f;
            public float M31 { get; set; }
            public float M32 { get; set; }
            public bool IsSeparate { get; set; }
            public List<BakedPoseData> Poses { get; set; } = [];
            [JsonIgnore]
            public ShapeVersion? Shape { get; set; }
        }

        private bool showDebugOverlay;
        private BakeMode lastBakeMode;
        private string? loadedBakeFile;
        private readonly Dictionary<int, BakedFrameData> bakedFrames = [];
        private int bakedFrameCountAtLastSave;

        private ID2D1SolidColorBrush? debugColliderBrush;
        private ID2D1SolidColorBrush? debugCentroidBrush;
        private ID2D1SolidColorBrush? debugVelocityBrush;
        private ID2D1SolidColorBrush? debugAnchorBrush;

        private void DisposeDebugAndBake()
        {
            debugColliderBrush?.Dispose();
            debugColliderBrush = null;
            debugCentroidBrush?.Dispose();
            debugCentroidBrush = null;
            debugVelocityBrush?.Dispose();
            debugVelocityBrush = null;
            debugAnchorBrush?.Dispose();
            debugAnchorBrush = null;
            bakedFrames.Clear();
            loadedBakeFile = null;
            bakedFrameCountAtLastSave = 0;
        }

        private bool TryRenderFromBake(ID2D1DeviceContext context, ID2D1Image input, ControllerInput data)
        {
            if (data.BakeMode == BakeMode.Off)
            {
                if (lastBakeMode != BakeMode.Off)
                {
                    bakedFrames.Clear();
                    loadedBakeFile = null;
                    bakedFrameCountAtLastSave = 0;
                    lastBakeMode = BakeMode.Off;
                }
                return false;
            }

            if (data.BakeMode == BakeMode.ImportJson)
            {
                if (lastBakeMode != BakeMode.ImportJson || loadedBakeFile != data.BakeFilePath)
                {
                    bakedFrames.Clear();
                    loadedBakeFile = data.BakeFilePath;
                    LoadBakeJson(data.BakeFilePath);
                    lastBakeMode = BakeMode.ImportJson;
                }
                return TryApplyBakedFrame(context, input, data);
            }

            lastBakeMode = data.BakeMode;

            if (data.BakeMode == BakeMode.LockCache && bakedFrames.ContainsKey(data.LocalFrame))
            {
                return TryApplyBakedFrame(context, input, data);
            }

            return false;
        }

        private void RecordBakeIfNeeded(ControllerInput data)
        {
            if (data.BakeMode is not (BakeMode.LockCache or BakeMode.ExportJson)) return;
            if (result.Poses.Count == 0) return;

            if (!bakedFrames.ContainsKey(data.LocalFrame))
            {
                var frameData = new BakedFrameData
                {
                    M11 = result.ImageTransform.M11,
                    M12 = result.ImageTransform.M12,
                    M21 = result.ImageTransform.M21,
                    M22 = result.ImageTransform.M22,
                    M31 = result.ImageTransform.M31,
                    M32 = result.ImageTransform.M32,
                    IsSeparate = result.IsSeparate,
                    Shape = result.Shape,
                    Poses = new List<BakedPoseData>(result.Poses.Count),
                };
                for (int i = 0; i < result.Poses.Count; i++)
                {
                    var pose = result.Poses[i];
                    var c = i < result.LocalCentroids.Count ? result.LocalCentroids[i] : Vector2.Zero;
                    frameData.Poses.Add(new BakedPoseData
                    {
                        X = pose.Position.X,
                        Y = pose.Position.Y,
                        Rotation = pose.Rotation,
                        Opacity = pose.Opacity,
                        Vx = pose.Velocity.X,
                        Vy = pose.Velocity.Y,
                        Av = pose.AngularVelocity,
                        Cx = c.X,
                        Cy = c.Y,
                    });
                }
                bakedFrames[data.LocalFrame] = frameData;
            }

            if (data.BakeMode == BakeMode.ExportJson &&
                !string.IsNullOrWhiteSpace(data.BakeFilePath) &&
                bakedFrames.Count != bakedFrameCountAtLastSave)
            {
                SaveBakeJson(data.BakeFilePath);
                bakedFrameCountAtLastSave = bakedFrames.Count;
            }
        }

        private bool TryApplyBakedFrame(ID2D1DeviceContext context, ID2D1Image input, ControllerInput data)
        {
            if (!bakedFrames.TryGetValue(data.LocalFrame, out var frameData) || frameData.Poses.Count == 0)
            {
                return false;
            }

            result.Shape = frameData.Shape ?? ShapeVersion.Empty;
            result.ImageTransform = new Matrix3x2(frameData.M11, frameData.M12, frameData.M21, frameData.M22, frameData.M31, frameData.M32);
            result.IsSeparate = frameData.IsSeparate && frameData.Shape != null;
            result.FluidShape = null;
            result.SoftBodyGrid = null;
            result.JointLines.Clear();
            result.Poses.Clear();
            result.LocalCentroids.Clear();

            for (int i = 0; i < frameData.Poses.Count; i++)
            {
                var p = frameData.Poses[i];
                result.Poses.Add(new PartPose(new Vector2(p.X, p.Y), p.Rotation, p.Opacity, new Vector2(p.Vx, p.Vy), p.Av));
                result.LocalCentroids.Add(new Vector2(p.Cx, p.Cy));
            }

            resultFrame = data.TimelineFrame;
            SetOutput(context, Compose(context, input, data.InterpolationMode));
            hasOutput = true;
            return true;
        }

        private void SaveBakeJson(string path)
        {
            try
            {
                var dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir)) Directory.CreateDirectory(dir);
                File.WriteAllText(path, JsonSerializer.Serialize(bakedFrames, BakeJsonOptions));
            }
            catch
            {
            }
        }

        private void LoadBakeJson(string? path)
        {
            if (string.IsNullOrWhiteSpace(path) || !File.Exists(path)) return;
            try
            {
                var loaded = JsonSerializer.Deserialize<Dictionary<int, BakedFrameData>>(File.ReadAllText(path));
                if (loaded == null) return;
                foreach (var (k, v) in loaded) bakedFrames[k] = v;
            }
            catch
            {
            }
        }

        private void DrawDebugOverlay(ID2D1DeviceContext context)
        {
            if (!showDebugOverlay) return;

            context.Transform = Matrix3x2.Identity;

            debugColliderBrush ??= context.CreateSolidColorBrush(new Color4(0.1f, 0.95f, 0.35f, 0.85f));
            debugCentroidBrush ??= context.CreateSolidColorBrush(new Color4(1f, 0.9f, 0.1f, 0.95f));
            debugVelocityBrush ??= context.CreateSolidColorBrush(new Color4(1f, 0.25f, 0.15f, 0.9f));
            debugAnchorBrush ??= context.CreateSolidColorBrush(new Color4(0.95f, 0.2f, 0.95f, 0.95f));

            if (result.SoftBodyGrid is { } grid && result.SoftBodyPositions.Count == grid.RestLocalPoints.Length)
            {
                var springs = grid.Springs;
                for (int i = 0; i < springs.Length; i++)
                {
                    ref readonly var s = ref springs[i];
                    context.DrawLine(result.SoftBodyPositions[s.IndexA], result.SoftBodyPositions[s.IndexB], debugColliderBrush, 1.5f);
                }
                for (int i = 0; i < result.SoftBodyPositions.Count; i++)
                {
                    context.DrawEllipse(new Ellipse(result.SoftBodyPositions[i], 3f, 3f), debugCentroidBrush, 1.5f);
                }
            }
            else if (result.FluidShape != null)
            {
                float r = MathF.Max(2f, result.FluidShape.Radius * 0.5f);
                for (int i = 0; i < result.FluidPositions.Count; i++)
                {
                    context.DrawEllipse(new Ellipse(result.FluidPositions[i], r, r), debugColliderBrush, 1f);
                }
            }
            else if (!result.Shape.IsEmpty)
            {
                using var factory = context.Factory;
                for (int i = 0; i < result.Poses.Count; i++)
                {
                    var matrix = GetPoseTransform(i);
                    if (result.IsSeparate)
                    {
                        if (i >= result.Shape.Components.Length) break;
                        DrawComponentWireframe(context, factory, result.Shape.Components[i], matrix, debugColliderBrush);
                    }
                    else
                    {
                        var comps = result.Shape.Components;
                        for (int c = 0; c < comps.Length; c++)
                        {
                            DrawComponentWireframe(context, factory, comps[c], matrix, debugColliderBrush);
                        }
                    }
                }
            }

            for (int i = 0; i < result.Poses.Count; i++)
            {
                var pose = result.Poses[i];
                if (pose.Opacity <= 0f) continue;

                Vector2 c = pose.Position;
                context.DrawLine(c - new Vector2(6f, 0f), c + new Vector2(6f, 0f), debugCentroidBrush, 1.5f);
                context.DrawLine(c - new Vector2(0f, 6f), c + new Vector2(0f, 6f), debugCentroidBrush, 1.5f);

                Vector2 vel = pose.Velocity * 0.1f;
                if (vel.LengthSquared() > 4f)
                {
                    context.DrawLine(c, c + vel, debugVelocityBrush, 2f);
                }
            }

            for (int i = 0; i < result.JointLines.Count; i++)
            {
                var line = result.JointLines[i];
                context.DrawEllipse(new Ellipse(line.Start, 5f, 5f), debugAnchorBrush, 2f);
                context.DrawEllipse(new Ellipse(line.End, 5f, 5f), debugAnchorBrush, 2f);
            }
        }

        private static void DrawComponentWireframe(ID2D1DeviceContext context, ID2D1Factory factory, ShapeComponent comp, Matrix3x2 transform, ID2D1Brush brush)
        {
            var parts = comp.ConvexParts;
            for (int p = 0; p < parts.Length; p++)
            {
                var part = parts[p];
                if (part.Length < 3) continue;
                using var path = factory.CreatePathGeometry();
                using (var sink = path.Open())
                {
                    sink.BeginFigure(Vector2.Transform(part[0], transform), FigureBegin.Hollow);
                    for (int k = 1; k < part.Length; k++)
                    {
                        sink.AddLine(Vector2.Transform(part[k], transform));
                    }
                    sink.EndFigure(FigureEnd.Closed);
                    sink.Close();
                }
                context.DrawGeometry(path, brush, 1.5f);
            }
        }
    }
}
