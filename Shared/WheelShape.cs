using System;
using System.Collections.Generic;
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
    // its tyres'. A sphere because Havok rolls spheres smoothly and every cylinder roughly: a doughnut (a cylinder of no
    // length with a convex radius as wide as the tyre) or a rounded cylinder bobs a rover on its suspension up to 0.09 m
    // and drags it, on flat ground too, towed without drive, at any number of the cylinder's virtual side segments
    // (RoverTests).
    //
    // A sphere cannot fill a tyre: near its faces the tyre's rim lies outside it, and past its faces the sphere sticks
    // out where the tyre is not. So a wheel gets a second shape, its body (TyreBody): a cylinder across the tyre's width,
    // smaller than the sphere so flat ground stays out of its reach. The two share the contacts (Patches), voxels as
    // grids, floating objects and characters (SwitchedOff): the sphere takes everything up to the cut past the tyre's
    // faces (a fifth of the way to its pole), the body everything it meets: what comes in from the side, and the ground
    // under a wheel tilted past the cut (on its rim) or lying on its side (on its face). Upright its tread stays out of
    // the ground's reach. A flat
    // side meets the sphere at its pole, past the tyre's face, so without the body a grid pressed against the wheel's
    // side would pass through.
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

        private static float Rounding(float axleMin, float axleMax) => Math.Min(BodyRounding, (axleMax - axleMin) / 4f);

        // voxels collide this far above their drawn surface (MyVoxelPhysicsBody: the mesh's convex radius), grid blocks at
        // theirs (MyCubeBlockCollector shrinks them by it). The wheel's cylinders lie this far inside the tyre they stand
        // for, so on voxels it rests on the drawn ground; against a grid they sit this far into it. The game's value,
        // MyPerGameSettings.PhysicsConvexRadius, set at start (Startup).
        internal static float VoxelMargin = 0.05f;

        // the body's radius: the sphere's less BodyClearance
        private static float BodyRadius(float sphereRadius) => sphereRadius - BodyClearance;

        // the tyre's body: a cylinder across the tyre (axleMin to axleMax along the axle, the model's Y), its faces
        // VoxelMargin inside the tyre's, radius BodyRadius; null when the tyre is too small for one
        internal static HkShape? TyreBody(float sphereRadius, float axleMin, float axleMax) =>
            Cylinder(axleMin + VoxelMargin, axleMax - VoxelMargin, BodyRadius(sphereRadius));

        // a wheel off its suspension: a cylinder across the tyre, its faces VoxelMargin inside the tyre's (the model's Y),
        // the radius of the sphere a mounted wheel of the model rolls on (sphereRadius, the game's), so loose and mounted
        // wheels stand as high; and a capsule for each axle stub past the faces, from the tyre's face to the model's end,
        // the stub's radius (too thin to lie VoxelMargin inside it). Null when the tyre is too small for one. Not driven,
        // it needs no smooth roll.
        // axleMin, axleMax: the tyre's faces; lowEnd, lowRadius and highEnd, highRadius: the model's end and the stub's
        // radius past each (TyreModel; radius 0 for no stub)
        internal static HkShape[] LooseTyre(float axleMin, float axleMax, float sphereRadius, float lowEnd, float lowRadius,
            float highEnd, float highRadius)
        {
            float m = VoxelMargin;
            var tyreShape = Cylinder(axleMin + m, axleMax - m, sphereRadius);
            if (!tyreShape.HasValue)
                return null;
            var shapes = new List<HkShape> { tyreShape.Value };
            if (lowRadius > 0f && axleMin - lowEnd > 2f * lowRadius)
                shapes.Add(new HkCapsuleShape(new Vector3(0f, axleMin, 0f), new Vector3(0f, lowEnd + lowRadius, 0f), lowRadius));
            if (highRadius > 0f && highEnd - axleMax > 2f * highRadius)
                shapes.Add(new HkCapsuleShape(new Vector3(0f, axleMax, 0f), new Vector3(0f, highEnd - highRadius, 0f), highRadius));
            return shapes.ToArray();
        }

        // a cylinder from low to high along the axle (the model's Y), its edges rounded by Havok's usual convex radius, at
        // most a quarter of its length and of its radius; null for none (no length or no radius)
        private static HkShape? Cylinder(float low, float high, float radius)
        {
            float rounding = Math.Min(Rounding(low, high), radius / 4f);
            if (rounding <= 0f)
                return null;
            return new HkCylinderShape(new Vector3(0f, low + rounding, 0f), new Vector3(0f, high - rounding, 0f), radius - rounding, rounding);
        }

        // a sphere of the radius given, at centre along the axle (the model's Y), in model space
        internal static HkShape TyreSphere(float radius, float centre) =>
            new HkConvexTranslateShape(new HkSphereShape(radius), new Vector3(0f, centre, 0f), HkReferencePolicy.TakeOwnership);

        // how far past the tyre's face the cut lies, as a share of how far the sphere reaches past it, so it scales with the
        // tyre: the Wallaroo's sphere reaches 0.34 past, the cut lies 0.068 past. A block's edge touching the sphere just
        // past 0.05 handed the wheel to the cylinder's rim in a turn, and it wobbled.
        private const float CutShare = 0.2f;

        // whether a contact lies past the cut beyond either of the tyre's faces, where the tyre is not. along: the contact
        // point along the axle (the model's Y); axleMin, axleMax: the tyre's faces the same way; sphereRadius: the sphere's,
        // centred between them
        internal static bool PastFaces(float along, float axleMin, float axleMax, float sphereRadius)
        {
            float margin = CutShare * Math.Max(0f, sphereRadius - (axleMax - axleMin) / 2f);
            return along < axleMin - margin || along > axleMax + margin;
        }

        // whether a contact is to be switched off: on the sphere past the cut, where the tyre is not; on the body where the
        // sphere would meet the same surface inside the cut, so the sphere takes it. The body catches what the sphere lets
        // go of (what comes in from the side, the ground under a wheel tilted past the cut) and leaves it the rest: with
        // both holding the ground, Havok gave a sphere contact switched back on no impulse, and a wheel righted from its
        // side stayed on its body (LyingWheelTests). offset: the contact point from the model's origin; normal: the
        // contact's (either sign); axle: the model's Y.
        internal static bool SwitchedOff(bool onBody, Vector3 offset, Vector3 normal, Vector3 axle, float axleMin, float axleMax,
            float sphereRadius)
        {
            if (!onBody)
                return PastFaces(Vector3.Dot(offset, axle), axleMin, axleMax, sphereRadius);
            float centre = SphereCentre(axleMin, axleMax);
            if (Vector3.Dot(normal, axle * centre - offset) < 0f)
                normal = -normal; // toward the wheel: the sphere meets the surface at its centre less its radius that way
            float length = normal.Length();
            if (length <= 0f)
                return false;
            return !PastFaces(centre - sphereRadius * Vector3.Dot(normal, axle) / length, axleMin, axleMax, sphereRadius);
        }

        // whether a character standing on the sphere touches it past either of the tyre's faces: its support normal points
        // from the sphere's centre to where it touches (supportNormal and axle the same way round as the wheel's model Y)
        internal static bool SupportBesideTyre(Vector3 supportNormal, Vector3 axle, float axleMin, float axleMax, float radius)
        {
            return PastFaces(SphereCentre(axleMin, axleMax) + Vector3.Dot(supportNormal, axle) * radius, axleMin, axleMax, radius);
        }

        // where the sphere sits along the axle: the middle of the tyre
        internal static float SphereCentre(float axleMin, float axleMax) => (axleMin + axleMax) * 0.5f;
    }
}
