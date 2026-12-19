using Havok;
using VRageMath;

namespace RealWheelPhysics
{
    // The game's suspension wheels collide as a sphere smaller than their tyre and inboard of it (the Wallaroo's
    // WheelSuspension3x3_Racing: radius 0.67 at the model origin; its tyre, read from its vertices, is 0.76 in radius
    // and lies from -0.16 to +0.50 along the axle, the model's Y). The vehicle sits 9 cm lower than its tyres show, its
    // wheels turn 13 % faster than the ground under them, and its track is 0.34 m narrower than its tyres.
    //
    // Here the game's sphere keeps its radius and moves along the axle to the tyre's centre, so the vehicle's track is
    // its tyres'. The sphere reaches past the tyre's faces; contacts there that do not carry the wheel are switched off
    // (BesideTyre). A sphere because Havok rolls spheres smoothly and every cylinder roughly: a doughnut (a cylinder of no length with a convex radius as wide as the
    // tyre) or a rounded cylinder bobs a rover on its suspension up to 0.09 m and drags it, on flat ground too, towed
    // without drive, at any number of the cylinder's virtual side segments (RoverTests).
    //
    // A sphere cannot fill a tyre: near its faces the tyre's rim lies outside it, and past its faces the sphere sticks
    // out where the tyre is not. So a wheel gets a second shape, its body (TyreBody): a cylinder across the tyre's width,
    // smaller than the sphere so flat ground stays out of its reach. The two share the contacts (Patches): the sphere
    // takes everything under the tyre and, past its faces, what carries the wheel (a grid it rests on there); the body
    // takes everything else (grids, floating objects, characters beside or on the tyre). Terrain meets all of the sphere,
    // as the game's (switched off past the tyre's faces, it left a leaning wheel without ground: a rover sliding sideways
    // rolled its wheels onto their sides and caught), and the body only on the tyre's outer face (a bank beside it). A
    // flat side meets the sphere at its pole, past the tyre's face, so without
    // the body a grid pressed against the wheel's side would pass through.
    internal static class WheelShape
    {
        // the wheel's shapes in its grid shape, in this order: a contact's shape key names the shape in its low 4 bits
        // (HkGridShape: key >> 4 picks the block's group of shapes, Havok.dll FUN_1803efe80; the group is the block's
        // shapes in the order MyCubeBlockCollector.AddShapesCustom adds them)
        internal const int SphereIndex = 0, BodyIndex = 1;
        internal const uint ShapeKeyIndexMask = 0xF;

        // the body's radius below the sphere's: it stays out of reach of flat ground, where the sphere carries the wheel.
        // Havok makes contact points for shapes within its collision tolerance (MyPhysics: 0.1), and voxel ground collides
        // 0.05 above the surface drawn (MyPerGameSettings.PhysicsConvexRadius); within reach, the body's switched-off
        // points called back 600 times a frame on 20 rovers
        private const float BodyClearance = 0.1f + 0.05f + 0.02f;

        // the body's rounding (Havok's usual convex radius), at most a quarter of the tyre's width
        private const float BodyRounding = 0.05f;

        // the tyre's body: a cylinder from axleMin to axleMax along the axle (the model's Y), its radius
        // the sphere's less BodyClearance; null when the tyre is too small for one
        internal static HkShape? TyreBody(float sphereRadius, float axleMin, float axleMax)
        {
            float radius = sphereRadius - BodyClearance;
            float rounding = System.Math.Min(BodyRounding, (axleMax - axleMin) / 4f);
            if (radius <= rounding || rounding <= 0f)
                return null;
            return new HkCylinderShape(new Vector3(0f, axleMin + rounding, 0f), new Vector3(0f, axleMax - rounding, 0f), radius - rounding, rounding);
        }

        // a sphere of the radius given, at centre along the axle (the model's Y), in model space
        internal static HkShape TyreSphere(float radius, float centre) =>
            new HkConvexTranslateShape(new HkSphereShape(radius), new Vector3(0f, centre, 0f), HkReferencePolicy.TakeOwnership);

        // a contact carries the wheel when it pushes it the way its suspension gives (toward the vehicle): its normal
        // within 60 degrees of that way, as ground does under the tyre, also ground rising outward under its outer edge
        private const float CarryShare = 0.5f;

        // whether a contact on the sphere is to be switched off: past either of the tyre's faces, where the tyre is not,
        // and not carrying the wheel (a rock, a wall or a block beside it, a character standing on it).
        // along: the contact point along the axle (the model's Y); axleMin, axleMax: the tyre's faces the same way;
        // carry: the contact's push on the wheel (its normal toward the sphere's centre) along the way its suspension
        // gives, across the axle (Carry)
        internal static bool BesideTyre(float along, float axleMin, float axleMax, float carry) =>
            (along < axleMin || along > axleMax) && !Carries(carry);

        // whether a character standing on the sphere touches it past either of the tyre's faces: its support normal points
        // from the sphere's centre to where it touches (supportNormal and axle the same way round as the wheel's model Y)
        internal static bool SupportBesideTyre(Vector3 supportNormal, Vector3 axle, float axleMin, float axleMax, float radius)
        {
            float along = SphereCentre(axleMin, axleMax) + Vector3.Dot(supportNormal, axle) * radius;
            return along < axleMin || along > axleMax;
        }

        // whether a contact's push carries the wheel (Carry)
        internal static bool Carries(float carry) => carry >= CarryShare;

        // a contact pushing the wheel inward more along the axle than across it (its normal within 45 degrees of the axle)
        // comes from the tyre's outer side
        private const float SideShare = 0.7071068f;

        // whether a contact pushes the wheel in from its outer side: normal (either sign) turned toward the sphere's
        // centre, along -outward (outward: the axle's direction away from the vehicle)
        internal static bool FromOuterSide(Vector3 normal, Vector3 point, Vector3 sphereCentre, Vector3 outward)
        {
            if (Vector3.Dot(normal, sphereCentre - point) < 0f)
                normal = -normal;
            return Vector3.Dot(normal, -outward) > SideShare;
        }

        // the share of a contact's push that carries the wheel: normal (either sign, as Havok gives it) turned toward the
        // sphere's centre, along suspensionWay (the way the suspension gives) with the axle taken out
        internal static float Carry(Vector3 normal, Vector3 point, Vector3 sphereCentre, Vector3 suspensionWay, Vector3 axle)
        {
            if (Vector3.Dot(normal, sphereCentre - point) < 0f)
                normal = -normal;
            Vector3 up = suspensionWay - axle * Vector3.Dot(suspensionWay, axle);
            float length = up.Length();
            return length > 0f ? Vector3.Dot(normal, up / length) : 1f; // no direction: counts as carrying, kept
        }

        // where the sphere sits along the axle: the middle of the tyre
        internal static float SphereCentre(float axleMin, float axleMax) => (axleMin + axleMax) * 0.5f;
    }
}
