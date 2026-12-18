using HarmonyLib;
using Havok;
using VRageMath;
using VRageRender;

namespace WheelFriction
{
    // The game's physics debug draw (MyPhysicsDebugDraw.DrawCollisionShape) draws every shape behind the models
    // (depthRead: true) and a cylinder at its core radius only, without the convex radius around it: a doughnut tyre
    // shows as a small disc inside the tyre. Spheres and cylinders, the shapes wheels collide with, are drawn here on
    // top of everything and with the surface that collides: a cylinder's outer rim at core + convex radius, and its
    // rounded shoulders as rings. Other shapes stay as the game draws them.
    [HarmonyPatch]
    internal static class DebugDrawPatch
    {
        private static System.Reflection.MethodBase TargetMethod() =>
            AccessTools.Method(AccessTools.TypeByName("Sandbox.Engine.Physics.MyPhysicsDebugDraw"), "DrawCollisionShape");

        private const int Segments = 32;
        private const int ShoulderRings = 4;  // per side, between the rim and the end
        private const int Meridians = 8;

        private static bool Prefix(HkShape shape, MatrixD worldMatrix, bool persistent)
        {
            switch (shape.ShapeType)
            {
                case HkShapeType.Sphere:
                    MyRenderProxy.DebugDrawSphere(worldMatrix.Translation, ((HkSphereShape)shape).Radius, Color.Cyan, 1f, false, false, true, persistent);
                    return false;
                case HkShapeType.Cylinder:
                    DrawRoundedCylinder((HkCylinderShape)shape, shape.ConvexRadius, worldMatrix, persistent);
                    return false;
                default:
                    return true;
            }
        }

        private static void DrawRoundedCylinder(HkCylinderShape cylinder, float rounding, MatrixD world, bool persistent)
        {
            Vector3 a = cylinder.VertexA, b = cylinder.VertexB;
            Vector3 axis = b - a;
            float length = axis.Length();
            axis = length > 1e-6f ? axis / length : Vector3.Up;
            Vector3 u = Vector3.CalculatePerpendicularVector(axis), v = Vector3.Cross(axis, u);
            float core = cylinder.Radius;
            var color = Color.Orange;
            // the rim at each end of the core, then the shoulder rings out to the ends
            for (int end = 0; end < 2; end++)
            {
                Vector3 centre = end == 0 ? a : b;
                float outward = end == 0 ? -1f : 1f;
                for (int k = 0; k <= ShoulderRings; k++)
                {
                    double angle = MathHelper.PiOver2 * k / ShoulderRings;
                    float offset = outward * rounding * (float)System.Math.Sin(angle);
                    float radius = core + rounding * (float)System.Math.Cos(angle);
                    Ring(centre + axis * offset, u, v, radius, world, color, persistent);
                }
            }
            // the profile: meridians around the shape, from one end over the rim to the other
            for (int m = 0; m < Meridians; m++)
            {
                double phi = MathHelper.TwoPi * m / Meridians;
                Vector3 dir = u * (float)System.Math.Cos(phi) + v * (float)System.Math.Sin(phi);
                Vector3 previous = a + axis * -rounding + dir * core;
                for (int k = -ShoulderRings * 2; k <= ShoulderRings * 2; k++)
                {
                    double angle = MathHelper.PiOver2 * k / (ShoulderRings * 2);
                    Vector3 centre = k < 0 ? a : b;
                    Vector3 point = centre + axis * (rounding * (float)System.Math.Sin(angle)) + dir * (core + rounding * (float)System.Math.Cos(angle));
                    Line(previous, point, world, color, persistent);
                    previous = point;
                }
            }
        }

        private static void Ring(Vector3 centre, Vector3 u, Vector3 v, float radius, MatrixD world, Color color, bool persistent)
        {
            Vector3 previous = centre + u * radius;
            for (int i = 1; i <= Segments; i++)
            {
                double t = MathHelper.TwoPi * i / Segments;
                Vector3 point = centre + (u * (float)System.Math.Cos(t) + v * (float)System.Math.Sin(t)) * radius;
                Line(previous, point, world, color, persistent);
                previous = point;
            }
        }

        private static void Line(Vector3 from, Vector3 to, MatrixD world, Color color, bool persistent) =>
            MyRenderProxy.DebugDrawLine3D(Vector3D.Transform(from, world), Vector3D.Transform(to, world), color, color, false, persistent);
    }
}
