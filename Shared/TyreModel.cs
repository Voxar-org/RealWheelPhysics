using System;
using System.Collections.Generic;
using VRage.Game.Models;

namespace RealWheelPhysics
{
    // A wheel model's tyre, read from its vertices: the outermost ring about the axle (the model's Y axis). Cached per
    // model; read on the game thread and Havok's.
    internal sealed class TyreModel
    {
        // the tyre: vertices at least this share of the outermost radius
        private const float TyreShare = 0.9f;

        // each end of the model along the axle: this share of its length, read for the axle stub
        private const float EndShare = 0.1f;

        // one end must be at most this share as wide as the other to be the axle stub
        private const float StubShare = 0.5f;

        private static readonly Dictionary<string, TyreModel> Models = new Dictionary<string, TyreModel>();

        internal readonly float Radius;            // drawn, about the axle
        internal readonly float AxleMin, AxleMax;  // the tread's extent along the axle, model Y
        // away from the vehicle along the model's Y: +1 or -1, the end without the axle stub (it joins the suspension);
        // 0 when neither end is clearly the stub. It names the tyre's outer face (BesideTyre).
        internal readonly int Outward;

        internal float AxleCentre => (AxleMin + AxleMax) / 2f;
        internal float Width => AxleMax - AxleMin;

        private TyreModel(float radius, float axleMin, float axleMax, int outward)
        {
            Radius = radius;
            AxleMin = axleMin;
            AxleMax = axleMax;
            Outward = outward;
        }

        // null when the model has no vertices to read
        internal static TyreModel Of(string modelAsset)
        {
            lock (Models)
            {
                if (!Models.TryGetValue(modelAsset, out var tyre))
                    Models[modelAsset] = tyre = Read(modelAsset);
                return tyre;
            }
        }

        private static TyreModel Read(string modelAsset)
        {
            var model = MyModels.GetModelOnlyData(modelAsset);
            int count = model?.GetVerticesCount() ?? 0;
            if (count == 0)
                return null;
            float radius = 0f, lowest = float.MaxValue, highest = float.MinValue;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                radius = Math.Max(radius, (float)Math.Sqrt(v.X * v.X + v.Z * v.Z));
                lowest = Math.Min(lowest, v.Y);
                highest = Math.Max(highest, v.Y);
            }
            // the widest point near each end along the axle: the axle stub's end is thin (every vanilla wheel's: -Y)
            float end = EndShare * (highest - lowest), lowEnd = 0f, highEnd = 0f;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                float radial = (float)Math.Sqrt(v.X * v.X + v.Z * v.Z);
                if (v.Y <= lowest + end)
                    lowEnd = Math.Max(lowEnd, radial);
                if (v.Y >= highest - end)
                    highEnd = Math.Max(highEnd, radial);
            }
            int outward = lowEnd <= StubShare * highEnd ? 1 : highEnd <= StubShare * lowEnd ? -1 : 0;
            float min = float.MaxValue, max = float.MinValue;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                if ((float)Math.Sqrt(v.X * v.X + v.Z * v.Z) < TyreShare * radius)
                    continue;
                min = Math.Min(min, v.Y);
                max = Math.Max(max, v.Y);
            }
            return radius > 0f && max > min ? new TyreModel(radius, min, max, outward) : null;
        }
    }
}
