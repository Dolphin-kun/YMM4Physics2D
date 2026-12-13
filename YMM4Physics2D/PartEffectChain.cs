using System.Collections.Immutable;
using System.Numerics;
using Vortice.Direct2D1;
using YMM4Physics2D.Core.Controllers;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Player.Video;
using YukkuriMovieMaker.Plugin.Effects;

namespace YMM4Physics2D
{
    internal sealed class PartEffectChain(IGraphicsDevicesAndContext devices, PhysicsEffect item) : IPartEffectChain, IDisposable
    {
        private readonly List<List<(IVideoEffect Effect, IVideoEffectProcessor Processor)>> chains = [];
        private EffectDescription? description;

        public bool HasEffects => description != null && item.PartEffects.Any(effect => effect.IsEnabled);

        public void SetDescription(EffectDescription effectDescription)
        {
            description = effectDescription;
        }

        public ID2D1Image Apply(int index, int count, ID2D1Image image, ref PartPlacement placement)
        {
            if (description is not { } parent) return image;

            while (chains.Count <= index) chains.Add([]);
            var chain = chains[index];
            UpdateChain(chain, item.PartEffects);

            var source = new TimelineItemSourceDescription(parent, parent.ItemPosition.Frame, parent.ItemDuration.Frame, parent.Layer);
            var drawDesc = parent.DrawDescription with
            {
                Draw = new Vector3(placement.Position, parent.DrawDescription.Draw.Z),
                Rotation = new Vector3(0f, 0f, placement.Rotation * 180f / MathF.PI),
                Zoom = Vector2.One,
                Opacity = placement.Opacity,
                Invert = false,
            };

            var current = image;
            foreach (var (effect, processor) in chain)
            {
                if (!effect.IsEnabled) continue;

                processor.SetInput(current);
                drawDesc = processor.Update(new EffectDescription(source, drawDesc, index, count, parent.GroupIndex, parent.GroupCount));
                current = processor.Output;
            }

            placement.Position = new Vector2(drawDesc.Draw.X, drawDesc.Draw.Y);
            placement.Rotation = drawDesc.Rotation.Z * MathF.PI / 180f;
            placement.Zoom = drawDesc.Zoom;
            placement.Opacity = (float)drawDesc.Opacity;
            placement.Invert = drawDesc.Invert;
            return current;
        }

        public void Trim(int count)
        {
            for (int i = chains.Count - 1; i >= count; i--)
            {
                foreach (var (_, processor) in chains[i]) processor.Dispose();
                chains.RemoveAt(i);
            }
        }

        private void UpdateChain(List<(IVideoEffect Effect, IVideoEffectProcessor Processor)> chain, ImmutableList<IVideoEffect> effects)
        {
            if (chain.Count == effects.Count)
            {
                bool same = true;
                for (int i = 0; i < chain.Count; i++)
                {
                    if (!ReferenceEquals(chain[i].Effect, effects[i]))
                    {
                        same = false;
                        break;
                    }
                }
                if (same) return;
            }

            var updated = new List<(IVideoEffect, IVideoEffectProcessor)>(effects.Count);
            foreach (var effect in effects)
            {
                int found = chain.FindIndex(entry => ReferenceEquals(entry.Effect, effect));
                if (found >= 0)
                {
                    updated.Add(chain[found]);
                    chain.RemoveAt(found);
                }
                else
                {
                    updated.Add((effect, effect.CreateVideoEffect(devices)));
                }
            }

            foreach (var (_, processor) in chain) processor.Dispose();
            chain.Clear();
            chain.AddRange(updated);
        }

        public void Dispose()
        {
            Trim(0);
        }
    }
}
