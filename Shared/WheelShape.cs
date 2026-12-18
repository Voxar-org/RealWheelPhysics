using Havok;
using VRageMath;

namespace RealWheelPhysics
{
    // The game's suspension wheels collide as a sphere smaller than their tyre and inboard of it (the Wallaroo's
    // WheelSuspension3x3_Racing: radius 0.67 at the model origin; its tyre, read from its vertices, is 0.76 in radius
    // and lies from -0.16 to +0.50 along the axle, the model's Y). The vehicle sits 9 cm lower than its tyres show, its
    // wheels turn 13 % faster than the ground under them, and its track is 0.34 m narrower than its tyres.
    //
    // Here the sphere gets the tyre's radius (less the 5 cm voxel ground collides above the surface drawn, so the tyre
    // drawn touches the ground drawn; on block floors it then sits 5 cm in) and sits at the tyre's centre. A sphere because Havok rolls spheres
    // smoothly and every cylinder roughly: a doughnut (a cylinder of no length with a convex radius as wide as the
    // tyre) or a rounded cylinder bobs a rover on its suspension up to 0.09 m and drags it, on flat ground too, towed
    // without drive, at any number of the cylinder's virtual side segments (RoverTests).
    internal static class WheelShape
    {
        // the tyre's outer radius about the axle and its extent along the axle (the model's Y), in model space
        internal static HkShape TyreSphere(float radius, float axleMin, float axleMax) =>
            new HkConvexTranslateShape(new HkSphereShape(radius), new Vector3(0f, (axleMin + axleMax) * 0.5f, 0f), HkReferencePolicy.TakeOwnership);
    }
}
