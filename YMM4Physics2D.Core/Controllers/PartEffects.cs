using System.Numerics;
using Vortice.Direct2D1;

namespace YMM4Physics2D.Core.Controllers
{
    public struct PartPlacement
    {
        public Vector2 Position;
        public float Rotation;
        public Vector2 Zoom;
        public float Opacity;
        public bool Invert;
    }

    public interface IPartEffectChain
    {
        bool HasEffects { get; }
        ID2D1Image Apply(int index, int count, ID2D1Image image, ref PartPlacement placement);
        void Trim(int count);
    }
}
