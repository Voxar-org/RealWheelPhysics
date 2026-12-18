using Havok;
using VRageMath;

namespace RealWheelPhysics
{
    // The game's suspension wheels collide as a sphere smaller than their tyre and inboard of it (the Wallaroo's
    // WheelSuspension3x3_Racing: radius 0.67 at the model origin; its tyre, read from its vertices, is 0.76 in radius
    // and lies from -0.16 to +0.50 along the axle, the model's Y). The vehicle sits 9 cm lower than its tyres show, its
    // wheels turn 13 % faster than the ground under them, and its track is 0.34 m narrower than its tyres.
    //
    // Here the game's sphere keeps its radius and moves along the axle to a quarter of the tyre's width outside its
    // centre (Outside). A real tyre's tread is flat: as a vehicle leans toward the outside of a turn, its loaded tyres
    // bear on their outer edges, half the width out, and that is where it tips over; a sphere's contact stays under its
    // centre however the wheel leans. A quarter lies between driving straight (the centre) and tipping (the edge). A
    // sphere because Havok rolls spheres
    // smoothly and every cylinder roughly: a doughnut (a cylinder of no length with a convex radius as wide as the
    // tyre) or a rounded cylinder bobs a rover on its suspension up to 0.09 m and drags it, on flat ground too, towed
    // without drive, at any number of the cylinder's virtual side segments (RoverTests).
    internal static class WheelShape
    {
        // share of the tyre's width the sphere sits outside the tyre's centre
        internal const float Outside = 0.25f;

        // a sphere of the radius given, at centre along the axle (the model's Y), in model space
        internal static HkShape TyreSphere(float radius, float centre) =>
            new HkConvexTranslateShape(new HkSphereShape(radius), new Vector3(0f, centre, 0f), HkReferencePolicy.TakeOwnership);

        // a contact pushing more along the axle than across it (its normal within 45 degrees of the axle) pushes the
        // wheel sideways; one across it carries the wheel, as ground rising outward does under the tyre's outer edge
        private const float SidewaysShare = 0.7071068f;

        // whether a contact on the sphere is to be switched off: beyond the tyre's outer face, where the tyre is not, and
        // pushing the wheel sideways (a rock, a wall or a block beside it; never the ground carrying it).
        // along: the contact point along the axle from the model's origin, signed outward; outerFace: the tyre's outer face
        // the same way; axleShare: |the contact normal along the axle|
        internal static bool BesideTyre(float along, float outerFace, float axleShare) =>
            along > outerFace && axleShare > SidewaysShare;

        // where the sphere sits along the axle: Outside of the tyre's width from its centre, away from the vehicle
        // (outward: +1 or -1 along the model's Y; 0 leaves it at the centre)
        internal static float SphereCentre(float axleMin, float axleMax, int outward) =>
            (axleMin + axleMax) * 0.5f + outward * Outside * (axleMax - axleMin);
    }
}
