using Havok;
using VRageMath;

namespace WheelFriction
{
    // The game's wheels collide as a sphere (each wheel model's own collision: the Wallaroo's WheelSuspension3x3_Racing
    // has an HkSphere of radius 0.67 at its model origin). The tyre in the same model is 0.76 in radius and lies outboard
    // of that origin, from -0.16 to +0.50 along the axle (the model's Y), read from its vertices. So the sphere is 9 cm
    // smaller than the tyre and 0.17 m inboard of it, the vehicle's track is narrower than its tyres, and a sphere's
    // contact never moves out to the tread's edge when the vehicle leans.
    //
    // The tyre's collision here is a doughnut: a ring of tubes around the axle, the tube as wide as the tyre. Havok has
    // no torus; a cylinder of no length with a convex radius has exactly a doughnut's outer surface, and the ground only
    // ever touches the outside.
    internal static class WheelShape
    {
        // a cylinder needs two distinct end points: this much length, along the axle
        private const float Length = 0.002f;

        // the tyre's outer radius about the axle, and its extent along the axle (the model's Y), in model space
        internal static HkShape Doughnut(float radius, float axleMin, float axleMax)
        {
            float tube = (axleMax - axleMin) * 0.5f;
            if (tube > radius * 0.5f)
                tube = radius * 0.5f; // a tyre wider than it is tall keeps a ring inside
            float centre = (axleMin + axleMax) * 0.5f;
            return new HkCylinderShape(new Vector3(0f, centre - Length * 0.5f, 0f), new Vector3(0f, centre + Length * 0.5f, 0f),
                radius - tube, tube);
        }
    }
}
