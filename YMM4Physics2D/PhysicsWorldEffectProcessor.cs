using System.ComponentModel;
using System.Numerics;
using Vortice.Direct2D1;
using YMM4Physics2D.Core;
using YMM4Physics2D.Core.Controllers;
using YMM4Physics2D.Core.World;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Player.Video;

namespace YMM4Physics2D
{
    internal sealed class PhysicsWorldEffectProcessor : IVideoEffectProcessor
    {
        private readonly IGraphicsDevicesAndContext devices;
        private readonly PhysicsWorldEffect item;
        private readonly AreaController controller;
        private readonly AreaParameterProvider parameterProvider;
        private readonly Func<TrackSettings> settingsProvider;
        private ID2D1Image? input;

        public ID2D1Image Output => input!;

        public PhysicsWorldEffectProcessor(IGraphicsDevicesAndContext devices, PhysicsWorldEffect item)
        {
            this.devices = devices;
            this.item = item;
            controller = new AreaController(item);
            parameterProvider = item.GetParameters;
            settingsProvider = () => new TrackSettings(Core.Bodies.BodyType.Static, false, string.Empty, PhysicsWorldEffect.Definition);
            item.PropertyChanged += Item_PropertyChanged;
        }

        private void Item_PropertyChanged(object? sender, PropertyChangedEventArgs e)
        {
            PhysicsManager.NotifySettingsChanged();
        }

        public DrawDescription Update(EffectDescription effectDescription)
        {
            var drawDescription = effectDescription.DrawDescription;
            try
            {
                if (input != null) Register(effectDescription, drawDescription, input);
            }
            catch (Exception exception) when (exception is not OutOfMemoryException)
            {
            }

            return drawDescription;
        }

        private void Register(EffectDescription effectDescription, DrawDescription drawDescription, ID2D1Image image)
        {
            int itemFrame = effectDescription.ItemPosition.Frame;
            int length = effectDescription.ItemDuration.Frame;
            int fps = effectDescription.FPS;
            item.SceneId = effectDescription.SceneId;
            controller.Update(devices.DeviceContext, image, new AreaInput
            {
                SceneId = effectDescription.SceneId,
                World = item.World,
                TimelineFrame = effectDescription.TimelinePosition.Frame,
                LocalFrame = itemFrame,
                Length = length,
                Layer = effectDescription.Layer,
                GroupIndex = effectDescription.GroupIndex,
                InputIndex = effectDescription.InputIndex,
                Observation = new TrackObservation(
                    new Vector2(drawDescription.Draw.X, drawDescription.Draw.Y),
                    drawDescription.Rotation.Z * MathF.PI / 180f,
                    drawDescription.Zoom,
                    drawDescription.Invert,
                    drawDescription.CenterPoint),
                Definition = PhysicsWorldEffect.Definition,
                Parameters = item.GetParameters(itemFrame, length, fps),
                ParameterProvider = parameterProvider,
                SettingsProvider = settingsProvider,
            });
        }

        public void SetInput(ID2D1Image? input)
        {
            this.input = input;
        }

        public void ClearInput()
        {
            input = null;
        }

        public void Dispose()
        {
            item.PropertyChanged -= Item_PropertyChanged;
            controller.Dispose();
        }
    }
}
