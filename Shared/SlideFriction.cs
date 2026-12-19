using System;
using VRageMath;

namespace RealWheelPhysics
{
    // A tyre grips hardest at a small slip and slides with less (rubber on asphalt about 1.0 against 0.75, typical tyre
    // data, not measured for the game's tyres; here half, chosen in play for drifting). Havok has one friction for a contact, sliding or not (HkContactPointProperties.Friction):
    // a spinning or sideways sliding tyre held the ground as hard as a rolling one. Here a ground contact's friction drops
    // with the tyre's slip there: its surface's speed over the ground, as a share of the wheel's speed over it.
    internal static class SlideFriction
    {
        // the friction a sliding tyre keeps
        private const float SlideShare = 0.5f;

        // slip as a share of the wheel's speed over the ground: full grip up to GripSlip, sliding from SlideSlip, a blend
        // between
        private const float GripSlip = 0.1f, SlideSlip = 0.3f;

        // a wheel standing nearly still: its slip is measured against at least this speed (m/s), so a crawl or a start
        // does not count as sliding
        private const float MinSpeed = 2f;

        // how far a contact has gone from gripping (0) to sliding (1): slipSpeed, the tyre's surface over the ground there;
        // speed, the wheel's over the ground (both m/s)
        internal static float Slide(float slipSpeed, float speed) =>
            Math.Max(0f, Math.Min(1f, (slipSpeed / Math.Max(speed, MinSpeed) - GripSlip) / (SlideSlip - GripSlip)));

        // the share of its friction a contact keeps at that
        internal static float Share(float slipSpeed, float speed) => ShareAt(Slide(slipSpeed, speed));

        internal static float ShareAt(float slide) => 1f - slide * (1f - SlideShare);

        // the share at a contact (Slide)
        internal static float Share(Vector3 wheelAtPoint, Vector3 groundAtPoint, Vector3 wheelVelocity, Vector3 normal) =>
            ShareAt(Slide(wheelAtPoint, groundAtPoint, wheelVelocity, normal));

        // the slide at a contact: wheelAtPoint, the tyre's surface velocity there; groundAtPoint, the ground's; wheelVelocity,
        // the wheel's centre's; normal, the contact's. Along the ground only: the normal's part is no slip.
        internal static float Slide(Vector3 wheelAtPoint, Vector3 groundAtPoint, Vector3 wheelVelocity, Vector3 normal)
        {
            Vector3 slip = wheelAtPoint - groundAtPoint, travel = wheelVelocity - groundAtPoint;
            float length = normal.Length();
            if (length > 0f)
            {
                normal /= length;
                slip -= normal * Vector3.Dot(slip, normal);
                travel -= normal * Vector3.Dot(travel, normal);
            }
            return Slide(slip.Length(), travel.Length());
        }
    }
}
