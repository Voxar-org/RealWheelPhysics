using System;
using System.Collections.Generic;
using VRage.Game.Models;

namespace RealWheelPhysics
{
    // A wheel model's tyre, read from its vertices: the outermost ring about the axle (the model's Y axis), and the axle
    // stub past either of its faces. Cached per model; read on the game thread and Havok's.
    internal sealed class TyreModel
    {
        // the tyre: vertices at least this share of the outermost radius
        private const float TyreShare = 0.9f;

        private static readonly Dictionary<string, TyreModel> Models = new Dictionary<string, TyreModel>();

        internal readonly float Radius;            // drawn, about the axle
        internal readonly float AxleMin, AxleMax;  // the tread's extent along the axle, model Y
        // the axle stub past each face: where the model ends that way, and its radius; 0 radius where there is none
        internal readonly Stub Low, High;

        // the stub's radius: the middle of its vertices' distances from the axle (its shaft; the largest are bolts and
        // ribs), of the model more than this far past the face, so a hub flange at the face does not count
        private const float StubFromFace = 0.05f;

        internal struct Stub
        {
            internal float End, Radius;
        }

        internal float AxleCentre => (AxleMin + AxleMax) / 2f;

        private TyreModel(float radius, float axleMin, float axleMax, Stub low, Stub high)
        {
            Radius = radius;
            AxleMin = axleMin;
            AxleMax = axleMax;
            Low = low;
            High = high;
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
            if (radius <= 0f || max <= min)
                return null;
            Stub low = new Stub { End = min }, high = new Stub { End = max };
            var lowRadii = new List<float>();
            var highRadii = new List<float>();
            for (int i = 0; i < count; i++)
            {
                var v = model.GetVertex(i);
                float radial = (float)Math.Sqrt(v.X * v.X + v.Z * v.Z);
                low.End = Math.Min(low.End, v.Y);
                high.End = Math.Max(high.End, v.Y);
                if (v.Y < min - StubFromFace)
                    lowRadii.Add(radial);
                if (v.Y > max + StubFromFace)
                    highRadii.Add(radial);
            }
            low.Radius = Median(lowRadii);
            high.Radius = Median(highRadii);
            return new TyreModel(radius, min, max, low, high);
        }

        private static float Median(List<float> values)
        {
            if (values.Count == 0)
                return 0f;
            values.Sort();
            return values[values.Count / 2];
        }
    }
}
