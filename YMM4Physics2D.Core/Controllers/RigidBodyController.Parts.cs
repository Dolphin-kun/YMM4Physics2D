using System.Numerics;
using Vortice;
using Vortice.Direct2D1;
using Vortice.Direct2D1.Effects;
using YMM4Physics2D.Core.World;

namespace YMM4Physics2D.Core.Controllers
{
    public sealed partial class RigidBodyController
    {
        private const float BlurMinDisplacement = 0.5f;
        private const float BlurSampleSpacing = 1.5f;

        private sealed class PartSlot : IDisposable
        {
            public AffineTransform2D? Shift;
            public ID2D1Image? ShiftOutput;
            public Crop? Crop;
            public ID2D1Image? CropOutput;
            public ColorMatrix? Fade;
            public ID2D1Image? FadeOutput;
            public ID2D1CommandList? Source;
            public ID2D1CommandList? Blur;

            public ID2D1Image? Image;
            public Matrix3x2 Transform;
            public PartPlacement Placement;
            public PartPose Pose;
            public int Index;
            public int Samples;
            public bool UsesAtlasCell;
            public RawRectF AtlasCell;
            public Vector2 AtlasShift;
            public float SampleOpacity;

            public void ReleaseLists()
            {
                Source?.Dispose();
                Source = null;
                Blur?.Dispose();
                Blur = null;
                Image = null;
            }

            public void Dispose()
            {
                ReleaseLists();
                ShiftOutput?.Dispose();
                Shift?.Dispose();
                CropOutput?.Dispose();
                Crop?.Dispose();
                FadeOutput?.Dispose();
                Fade?.Dispose();
            }
        }

        private readonly List<PartSlot> partSlots = [];
        private IPartEffectChain? partEffects;
        private float blurDuration;
        private int blurSamples = 1;
        private int blurFps = 30;
        private int resultFrame;
        private PartPose[]?[] history = [];
        private int historyCount;
        private bool applyPartEffects;
        private RawRectF wholeBounds;

        private bool UsesPartRendering => partEffects?.HasEffects == true || (blurSamples > 1 && blurDuration > 0f);

        private void DrawParts(ID2D1DeviceContext context, ID2D1Image input, InterpolationMode interpolationMode)
        {
            commandList?.Dispose();
            commandList = context.CreateCommandList();
            foreach (var slot in partSlots) slot.ReleaseLists();

            bool separate = result.IsSeparate;
            bool useAtlas = false;
            if (separate)
            {
                EnsureMasks(context, result.Shape);
                useAtlas = IsInputCacheable(input) && EnsureAtlas(context, input, result.Shape);
                if (!useAtlas) EnsureBrush(context, input, interpolationMode);
            }

            int count = separate ? Math.Min(result.Poses.Count, masks.Length) : result.Poses.Count;
            while (partSlots.Count < count) partSlots.Add(new PartSlot());
            applyPartEffects = partEffects?.HasEffects == true;
            if (applyPartEffects) partEffects!.Trim(count);
            if (!separate && blurSamples > 1) wholeBounds = context.GetImageLocalBounds(input);
            LoadHistory();

            var toImage = Matrix3x2.Invert(result.ImageTransform, out var inverse) ? inverse : Matrix3x2.Identity;
            for (int i = 0; i < count; i++)
            {
                PreparePart(context, input, i, count, useAtlas, toImage, interpolationMode);
            }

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
                        for (int i = 0; i < count; i++)
                        {
                            var slot = partSlots[i];
                            if (slot.Blur != null)
                            {
                                context.Transform = Matrix3x2.Identity;
                                context.DrawImage(slot.Blur, interpolationMode, CompositeMode.SourceOver);
                            }
                            else if (slot.Image != null)
                            {
                                context.Transform = slot.Transform;
                                context.DrawImage(slot.Image, interpolationMode, CompositeMode.SourceOver);
                            }
                        }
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

        private void PreparePart(ID2D1DeviceContext context, ID2D1Image input, int index, int count, bool useAtlas, Matrix3x2 toImage, InterpolationMode interpolationMode)
        {
            var slot = partSlots[index];
            var pose = result.Poses[index];
            if (pose.Opacity <= 0f) return;

            var centroid = result.LocalCentroids[index];
            var imageCentroid = Vector2.Transform(centroid, toImage);
            var offset = new Vector2(MathF.Round(imageCentroid.X), MathF.Round(imageCentroid.Y));

            var source = CreatePartSource(context, input, slot, index, useAtlas, offset, interpolationMode);
            if (source == null) return;

            var placement = new PartPlacement
            {
                Position = pose.Position,
                Rotation = pose.Rotation,
                Zoom = Vector2.One,
                Opacity = pose.Opacity,
                Invert = false,
            };

            var image = applyPartEffects ? partEffects!.Apply(index, count, source, ref placement) : source;
            if (placement.Opacity <= 0f) return;

            var transform = Matrix3x2.CreateTranslation(offset)
                * result.ImageTransform
                * Matrix3x2.CreateTranslation(-centroid)
                * Matrix3x2.CreateScale(placement.Invert ? new Vector2(-placement.Zoom.X, placement.Zoom.Y) : placement.Zoom)
                * Matrix3x2.CreateRotation(placement.Rotation)
                * Matrix3x2.CreateTranslation(placement.Position);

            int samples = GetBlurSamples(index, imageCentroid, pose);
            float opacity = Math.Clamp(placement.Opacity, 0f, 1f) / samples;
            bool atlasBlur = samples > 1 && slot.UsesAtlasCell && !applyPartEffects;
            slot.SampleOpacity = opacity;
            if (opacity < 1f && !atlasBlur) image = Fade(context, slot, image, opacity, samples > 1);

            slot.Image = image;
            slot.Transform = transform;
            slot.Placement = placement;
            slot.Pose = pose;
            slot.Index = index;
            slot.Samples = samples;

            if (atlasBlur) RecordAtlasBlur(context, slot, interpolationMode);
            else if (samples > 1) RecordBlur(context, slot, interpolationMode);
        }

        private ID2D1Image? CreatePartSource(ID2D1DeviceContext context, ID2D1Image input, PartSlot slot, int index, bool useAtlas, Vector2 offset, InterpolationMode interpolationMode)
        {
            slot.UsesAtlasCell = false;
            if (!result.IsSeparate) return Shift(context, slot, input, Matrix3x2.CreateTranslation(-offset));

            if (masks[index] is not { } mask) return null;
            var bounds = partBounds[index];

            if (useAtlas)
            {
                var cell = atlasCells[index];
                if (slot.Crop == null)
                {
                    slot.Crop = new Crop(context);
                    slot.CropOutput = slot.Crop.Output;
                }
                slot.Crop.SetInput(0, atlas, true);
                slot.Crop.Rectangle = new Vector4(cell.Left, cell.Top, cell.Right, cell.Bottom);
                var shift = new Vector2(bounds.Left - cell.Left, bounds.Top - cell.Top) - offset;
                slot.UsesAtlasCell = true;
                slot.AtlasCell = new RawRectF(cell.Left, cell.Top, cell.Right, cell.Bottom);
                slot.AtlasShift = shift;
                return Shift(context, slot, slot.CropOutput!, Matrix3x2.CreateTranslation(shift));
            }

            slot.Source = context.CreateCommandList();
            using (var oldTarget = context.Target)
            {
                var oldTransform = context.Transform;
                context.Target = slot.Source;
                try
                {
                    context.BeginDraw();
                    try
                    {
                        context.Transform = Matrix3x2.CreateTranslation(-offset);
                        brush!.SourceRectangle = bounds;
                        brush.Transform = Matrix3x2.CreateTranslation(bounds.Left, bounds.Top);
                        context.FillGeometry(mask, brush);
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
            slot.Source.Close();
            return slot.Source;
        }

        private static ID2D1Image Shift(ID2D1DeviceContext context, PartSlot slot, ID2D1Image image, Matrix3x2 matrix)
        {
            if (slot.Shift == null)
            {
                slot.Shift = new AffineTransform2D(context) { InterPolationMode = AffineTransform2DInterpolationMode.NearestNeighbor };
                slot.ShiftOutput = slot.Shift.Output;
            }
            slot.Shift.SetInput(0, image, true);
            slot.Shift.TransformMatrix = matrix;
            return slot.ShiftOutput!;
        }

        private static ID2D1Image Fade(ID2D1DeviceContext context, PartSlot slot, ID2D1Image image, float opacity, bool cached)
        {
            if (slot.Fade == null)
            {
                slot.Fade = new ColorMatrix(context);
                slot.FadeOutput = slot.Fade.Output;
            }
            slot.Fade.SetInput(0, image, true);
            slot.Fade.Matrix = new Vortice.Mathematics.Matrix5x4
            {
                M11 = 1f,
                M22 = 1f,
                M33 = 1f,
                M44 = opacity,
            };
            slot.Fade.Cached = cached;
            return slot.FadeOutput!;
        }

        private void LoadHistory()
        {
            historyCount = 0;
            if (blurSamples <= 1 || blurDuration <= 0f || world is not { } currentWorld || track is not { } currentTrack) return;

            int frames = (int)MathF.Ceiling(blurDuration * blurFps) + 1;
            if (history.Length < frames) history = new PartPose[]?[frames];
            historyCount = currentWorld.GetPoseHistory(currentTrack, resultFrame, frames, history);
        }

        private PartPose GetHistoryPose(int index, int depth, in PartPose current)
        {
            return depth == 0 ? current : history[depth - 1]![index];
        }

        private int GetHistoryDepth(int index)
        {
            int depth = 0;
            while (depth < historyCount && history[depth] is { } poses && index < poses.Length) depth++;
            return depth;
        }

        private (Vector2 Position, float Rotation) SamplePose(int index, int available, in PartPose current, float time)
        {
            float depth = time * blurFps;
            int lower = (int)depth;
            if (lower < available)
            {
                var a = GetHistoryPose(index, lower, current);
                var b = GetHistoryPose(index, lower + 1, current);
                float t = depth - lower;
                return (Vector2.Lerp(a.Position, b.Position, t), a.Rotation + (b.Rotation - a.Rotation) * t);
            }

            var last = GetHistoryPose(index, available, current);
            float remain = time - (float)available / blurFps;
            return (last.Position - last.Velocity * remain, last.Rotation - last.AngularVelocity * remain);
        }

        private Matrix3x2 GetSampleTransform(PartSlot slot, int available, float time)
        {
            var (position, rotation) = SamplePose(slot.Index, available, slot.Pose, time);
            return slot.Transform
                * Matrix3x2.CreateRotation(rotation - slot.Pose.Rotation, slot.Placement.Position)
                * Matrix3x2.CreateTranslation(position - slot.Pose.Position);
        }

        private int GetBlurSamples(int index, Vector2 imageCentroid, in PartPose pose)
        {
            if (blurSamples <= 1 || blurDuration <= 0f) return 1;

            var bounds = result.IsSeparate ? partBounds[index] : wholeBounds;
            float radius = 0f;
            foreach (var corner in (ReadOnlySpan<Vector2>)[new(bounds.Left, bounds.Top), new(bounds.Right, bounds.Top), new(bounds.Left, bounds.Bottom), new(bounds.Right, bounds.Bottom)])
            {
                radius = MathF.Max(radius, Vector2.Distance(corner, imageCentroid));
            }
            radius *= MathF.Sqrt(MathF.Abs(result.ImageTransform.GetDeterminant()));

            int available = GetHistoryDepth(index);
            float displacement = 0f;
            for (int s = 1; s <= 4; s++)
            {
                var (position, rotation) = SamplePose(index, available, pose, blurDuration * s / 4f);
                displacement = MathF.Max(displacement, Vector2.Distance(position, pose.Position) + MathF.Abs(rotation - pose.Rotation) * radius);
            }
            if (!float.IsFinite(displacement) || displacement < BlurMinDisplacement) return 1;

            return Math.Clamp((int)MathF.Ceiling(displacement / BlurSampleSpacing) + 1, 2, blurSamples);
        }

        private void RecordBlur(ID2D1DeviceContext context, PartSlot slot, InterpolationMode interpolationMode)
        {
            slot.Blur = context.CreateCommandList();
            int available = GetHistoryDepth(slot.Index);
            using (var oldTarget = context.Target)
            {
                var oldTransform = context.Transform;
                context.Target = slot.Blur;
                try
                {
                    context.BeginDraw();
                    try
                    {
                        for (int s = 0; s < slot.Samples; s++)
                        {
                            float time = blurDuration * s / (slot.Samples - 1);
                            context.Transform = GetSampleTransform(slot, available, time);

                            context.DrawImage(slot.Image!, interpolationMode, CompositeMode.Plus);
                        }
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
            slot.Blur.Close();
        }

        private void RecordAtlasBlur(ID2D1DeviceContext context, PartSlot slot, InterpolationMode interpolationMode)
        {
            slot.Blur = context.CreateCommandList();
            int available = GetHistoryDepth(slot.Index);
            var shift = Matrix3x2.CreateTranslation(slot.AtlasShift);
            using (var oldTarget = context.Target)
            {
                var oldTransform = context.Transform;
                var oldBlend = context.PrimitiveBlend;
                context.Target = slot.Blur;
                try
                {
                    context.BeginDraw();
                    try
                    {
                        context.PrimitiveBlend = PrimitiveBlend.Add;
                        for (int s = 0; s < slot.Samples; s++)
                        {
                            float time = blurDuration * s / (slot.Samples - 1);
                            context.Transform = shift * GetSampleTransform(slot, available, time);
                            context.DrawBitmap(atlas!, slot.AtlasCell, slot.SampleOpacity, interpolationMode, slot.AtlasCell, null);
                        }
                    }
                    finally
                    {
                        context.PrimitiveBlend = oldBlend;
                        context.EndDraw();
                    }
                }
                finally
                {
                    context.Target = oldTarget;
                    context.Transform = oldTransform;
                }
            }
            slot.Blur.Close();
        }

        private void DisposeParts()
        {
            foreach (var slot in partSlots) slot.Dispose();
            partSlots.Clear();
        }
    }
}
