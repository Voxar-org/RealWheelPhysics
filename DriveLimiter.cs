using System.Collections.Generic;
using Havok;
using VRageMath;

namespace WheelFriction
{
    // The anti-spin arithmetic, shared by the plugin and the Havok tests.
    //
    // A tyre can turn at most friction x load into push: as angular impulse in one frame, the sum over its ground
    // contact points of (friction x normal impulse) times its radius. Havok gives a wheel 93.3 % of the friction set on
    // its contact points (HavokFrictionTests), and each point carries the normal impulse of the last solve
    // (ImpulseApplied; summed over a wheel's points it is its load x frame time, DriveLimiterTests). A drive up to that
    // grips; more only spins the wheel (DriveLimiterTests). So the game's drive is limited to it; no slip is measured.
    //
    // The readings come from contact callbacks. A wheel gets them every CallbackDelay frames for a lasting contact
    // (TractionControl sets the delay and lifts the game's limit of 2 callbacks per contact), so each wheel-ground pair
    // keeps its last reading, and readings up to MaxAge frames old count.
    internal static class DriveLimiter
    {
        // a wheel's share of the friction set on its contact points (HavokFrictionTests)
        internal const float HavokWheelFriction = 0.933f;

        // frames between contact callbacks for a lasting wheel contact
        internal const ushort CallbackDelay = 4;

        // oldest reading that still counts: a wheel rolling on with the same contact points goes quiet for longer than
        // the callback delay (DriveLimiterTests: 7 frames); half a second, inside which the spin guard covers a load drop
        internal const ulong MaxAge = 30;

        internal sealed class Grip
        {
            internal sealed class Reading { public ulong Frame; public float Sum; }
            internal readonly Dictionary<object, Reading> Pairs = new Dictionary<object, Reading>();
            internal readonly List<object> Stale = new List<object>();
        }

        // From one contact callback between the wheel and `other` (ground): every point of that pair, friction x normal
        // impulse. A point Havok has just made carries no impulse yet, so a reading with one is incomplete (it read half
        // the load when one of a wheel's two points was new, DriveLimiterTests); the last complete reading stays then.
        internal static void AddContacts(Grip grip, ulong frame, HkCollisionEvent pair, object other)
        {
            float sum = 0f;
            int count = pair.NrContactPoints;
            for (int i = 0; i < count; i++)
            {
                var point = pair.GetContactPointPropertiesAt(i);
                float impulse = point.ImpulseApplied;
                if (point.IsNew || impulse <= 0f)
                    return;
                sum += point.Friction * impulse;
            }
            if (sum <= 0f)
                return;
            lock (grip)
            {
                if (!grip.Pairs.TryGetValue(other, out var reading))
                    grip.Pairs[other] = reading = new Grip.Reading();
                reading.Frame = frame;
                reading.Sum = sum;
            }
        }

        // The most drive the tyre can turn into push this frame (angular impulse), or NaN with no recent ground contact.
        internal static float MaxDrive(Grip grip, ulong frame, float radius)
        {
            float held = 0f;
            bool any = false;
            lock (grip)
            {
                foreach (var pair in grip.Pairs)
                {
                    if (pair.Value.Frame + MaxAge < frame)
                    {
                        grip.Stale.Add(pair.Key); // left that ground: drop it
                        continue;
                    }
                    held += pair.Value.Sum;
                    any = true;
                }
                foreach (var key in grip.Stale)
                    grip.Pairs.Remove(key);
                grip.Stale.Clear();
            }
            return any ? held * HavokWheelFriction * radius : float.NaN;
        }

        // A wheel spinning clearly faster than the ground gets no drive until the ground has pulled it back: a drive just
        // under its grip leaves only a sliver of friction to slow the spin (DriveLimiterTests: spun up at the start, it
        // stayed 7 m/s too fast). Clearly: more than the slip a cleanly rolling wheel jitters by (about 0.6 m/s at full
        // grip, DriveLimiterTests) and more than the error of measuring with the block radius instead of the rolling
        // radius (6 % of the speed for the Wallaroo wheel's 0.75 m against 0.80 m).
        internal const float SpinGuardSlip = 1f;      // m/s
        internal const float SpinGuardShare = 0.1f;   // of the ground speed

        // The tyre's slip in the drive's direction (its contact point's speed over the ground, positive: turning faster
        // than it rolls) and its ground speed. axle: the drive's direction; normal: the ground normal toward the wheel.
        internal static float Slip(HkRigidBody wheel, Vector3 axle, Vector3 normal, float radius, out float groundSpeed)
        {
            groundSpeed = 0f;
            Vector3 rolling = Vector3.Cross(axle, normal);
            float rollingLength = rolling.Length();
            if (rollingLength < 0.1f)
                return 0f; // axle almost along the ground normal: the wheel lies on its side
            rolling /= rollingLength;
            groundSpeed = System.Math.Abs(Vector3.Dot(wheel.LinearVelocity, rolling));
            // an angular impulse along the axle moves the contact point along -(axle x normal) = -rolling
            Vector3 contactVelocity = wheel.LinearVelocity + Vector3.Cross(wheel.AngularVelocity, -normal * radius);
            return -Vector3.Dot(contactVelocity, rolling);
        }

        // the share of the game's drive impulse to apply
        internal static float Scale(float gameDrive, float maxDrive, float slip, float groundSpeed)
        {
            if (slip > SpinGuardSlip + SpinGuardShare * groundSpeed)
                return 0f;
            if (float.IsNaN(maxDrive) || gameDrive <= maxDrive || gameDrive <= 0f)
                return 1f;
            return maxDrive <= 0f ? 0f : maxDrive / gameDrive;
        }
    }
}
