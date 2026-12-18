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

        private static readonly Dictionary<string, TyreModel> Models = new Dictionary<string, TyreModel>();

        internal readonly float Radius;            // drawn, about the axle
        internal readonly float AxleMin, AxleMax;  // the tread's extent along the axle, model Y

        internal float AxleCentre => (AxleMin + AxleMax) / 2f;

        private TyreModel(float radius, float axleMin, float axleMax)
        {
            Radius = radius;
            AxleMin = axleMin;
            AxleMax = axleMax;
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
            float radius = 0f;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                radius = Math.Max(radius, (float)Math.Sqrt(v.X * v.X + v.Z * v.Z));
            }
            float min = float.MaxValue, max = float.MinValue;
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                if ((float)Math.Sqrt(v.X * v.X + v.Z * v.Z) < TyreShare * radius)
                    continue;
                min = Math.Min(min, v.Y);
                max = Math.Max(max, v.Y);
            }
            return radius > 0f && max > min ? new TyreModel(radius, min, max) : null;
        }
    }
}
