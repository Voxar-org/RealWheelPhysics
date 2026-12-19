using System.Collections.Generic;
using Havok;
using VRageMath;

namespace RealWheelPhysics
{
    // The tyre's push on the ground, shared by the plugin and the Havok tests.
    //
    // Havok's tyre friction breaks on voxel ground. The game builds voxel ground as triangle meshes without welding
    // (MyVoxelPhysicsBody.CreateShape: HkWeldingType.None), and a wheel held upright by its suspension spins on it at a
    // drive that flat ground carries whole, and moves nothing (TractionTests). So the push
    // is applied here instead: the drive turned into force at the tyre's radius, at most what the tyre's ground
    // contacts hold (friction x normal impulse of the last solve), as a linear impulse at the wheel's centre. A drive
    // torque D and the ground's answer D / r at the contact point add up to exactly that: a push of D / r and no turn.
    // The wheel is turned to roll with the ground (an angular impulse about its axle), so Havok's friction has next to
    // nothing left to do along the rolling direction; sideways stays with Havok and the game (MyWheel.SteeringLogic).
    //
    // The readings come from contact callbacks. A wheel gets them every CallbackDelay frames for a lasting contact
    // (TractionControl sets the delay and lifts the game's limit of 2 callbacks per contact), so each wheel-ground pair
    // keeps its last reading, and readings up to MaxAge frames old count.
    internal static class Traction
    {
        // frames between contact callbacks for a lasting wheel contact
        internal const ushort CallbackDelay = 4;

        // oldest reading that still counts for the ground's normal and the tyre's radius: half a second
        internal const ulong MaxAge = 30;

        // oldest reading that still counts as the tyre touching that ground, for what it holds (Held): two callback
        // intervals. A lasting contact calls back every CallbackDelay frames, a new one at once; a wheel without a fresh
        // reading gets the capped drive (Drive), which a wheel in the air, off a crest, must get instead of a push.
        internal const ulong TouchAge = 2 * CallbackDelay + 1;

        // the frames a smallest radius reading counts for
        internal const ulong RadiusAge = 30;

        // one physics step (MyEngineConstants.PHYSICS_STEP_SIZE_IN_SECONDS)
        internal const float StepSeconds = 1f / 60f;

        // share of a new frame's speed change in the expected change (see ExpectedChange)
        internal const float ChangeSmoothing = 0.2f;

        // how much of the ground normal's running sum a new contact replaces (see AddContactPoint)
        internal const float NormalSmoothing = 0.2f;

        internal sealed class Grip
        {
            internal sealed class Reading { public ulong Frame; public float Sum; }   // Frame: the pair's last callback
            internal readonly Dictionary<object, Reading> Pairs = new Dictionary<object, Reading>();
            internal readonly List<object> Stale = new List<object>();
            // the tyre's rolling radius: wheel centre to contact point along the contact normal. Contacts on a triangle
            // edge read more (their normal is tilted), so the smallest recent reading counts.
            internal float Radius = float.NaN;
            internal ulong RadiusFrame;
            // the ground normal at the tyre's last contact callback, pointing toward the wheel
            internal Vector3 Normal, NormalSum;
            internal ulong NormalFrame;
            // the last contact point from the wheel's centre of mass: along the axle it gives where the tyre's centre
            // lies (a tyre need not be centred on its body's centre of mass, TyreSpherePatch)
            internal Vector3 ContactOffset;
            // the wheel's speed along its rolling direction at its last push frame, and its average change a frame
            internal float RollingSpeed, RollingChange;
            internal ulong RollingFrame;
            // the wheel's spin about its axle right after the last push frame's angular impulse
            internal float SpinAfter;
            internal ulong SpinFrame;
            // the drive's direction at the last push frame: these readings are signed along it
            internal Vector3 Axle;
        }

        // From one contact callback between the wheel and `other` (ground): every point of that pair, friction x normal
        // impulse. A point Havok has just made carries no impulse yet, so a reading with one is incomplete (it read half
        // the load when one of a wheel's two points was new); the last complete reading stays then. An older point
        // without impulse carried nothing in the last solve: on triangle ground a wheel's pair holds many of them, and
        // when none carries anything the tyre holds nothing (a reading of 0).
        // The pair counts as touching from any callback, complete or not: a tyre crossing triangles makes new points
        // all the time, and without this its last complete reading would age out while it is on the ground, and the
        // game's full drive would spin it.
        internal static void AddContacts(Grip grip, ulong frame, HkCollisionEvent pair, object other)
        {
            float sum = 0f;
            bool complete = true;
            int count = pair.NrContactPoints;
            for (int i = 0; i < count; i++)
            {
                var point = pair.GetContactPointPropertiesAt(i);
                if (point.IsDisabled)
                    continue; // switched off (Patches): nothing beside the tyre or on its body carries the wheel
                if (point.IsNew)
                {
                    complete = false;
                    break;
                }
                float impulse = point.ImpulseApplied;
                if (impulse > 0f)
                    sum += point.Friction * impulse;
            }
            lock (grip)
            {
                DropStale(grip, frame); // also for a wheel never driven, which never asks Held
                bool known = grip.Pairs.TryGetValue(other, out var reading);
                if (!complete)
                {
                    if (known)
                        reading.Frame = frame; // still touching: the last complete reading stays
                    return;
                }
                if (!known)
                    grip.Pairs[other] = reading = new Grip.Reading();
                reading.Frame = frame;
                reading.Sum = sum;
            }
        }

        // From a contact callback: the contact point, its normal and the normal impulse it carried. The wheel centre's
        // distance to the point along the normal is the tyre's rolling radius. The ground normal is the average of the
        // normals weighted by what they carry: on triangle ground the points on edges have their normals tilted (an
        // unweighted average leaned 7 degrees forward, TractionTests), and they carry little.
        internal static void AddContactPoint(Grip grip, ulong frame, Vector3 wheelCentre, Vector3 position, Vector3 normal, float impulse)
        {
            float radius = Vector3.Dot(wheelCentre - position, normal);
            if (radius < 0f)
            {
                radius = -radius;
                normal = -normal;
            }
            if (!(radius > 0f) || !(normal.LengthSquared() > 0.25f))
                return;
            normal.Normalize();
            lock (grip)
            {
                grip.ContactOffset = position - wheelCentre;
                if (impulse > 0f)
                {
                    bool recent = grip.NormalFrame != 0 && grip.NormalFrame + MaxAge >= frame;
                    grip.NormalSum = (recent ? grip.NormalSum * (1f - NormalSmoothing) : Vector3.Zero) + normal * impulse;
                    if (grip.NormalSum.LengthSquared() > 0f)
                    {
                        grip.Normal = Vector3.Normalize(grip.NormalSum);
                        grip.NormalFrame = frame;
                    }
                }
                if (float.IsNaN(grip.Radius) || radius <= grip.Radius || grip.RadiusFrame + RadiusAge < frame)
                {
                    grip.Radius = radius;
                    grip.RadiusFrame = frame;
                }
            }
        }

        // drops the readings of ground the tyre left MaxAge frames ago: they hold the ground's entity (caller locks grip)
        private static void DropStale(Grip grip, ulong frame)
        {
            foreach (var pair in grip.Pairs)
                if (pair.Value.Frame + MaxAge < frame)
                    grip.Stale.Add(pair.Key);
            foreach (var key in grip.Stale)
                grip.Pairs.Remove(key);
            grip.Stale.Clear();
        }

        // the ground normal under the tyre, or null without a recent contact
        internal static Vector3? Normal(Grip grip, ulong frame)
        {
            lock (grip)
                return grip.NormalFrame != 0 && grip.NormalFrame + MaxAge >= frame ? grip.Normal : (Vector3?)null;
        }

        internal static float Radius(Grip grip)
        {
            lock (grip)
                return grip.Radius;
        }

        // What the tyre's ground contacts held in the last solve: sum of friction x normal impulse, NaN without contact.
        internal static float Held(Grip grip, ulong frame)
        {
            float held = 0f;
            bool any = false;
            lock (grip)
            {
                foreach (var pair in grip.Pairs)
                {
                    if (pair.Value.Frame + TouchAge < frame)
                        continue; // not touching that ground now
                    held += pair.Value.Sum;
                    any = true;
                }
                DropStale(grip, frame);
            }
            return any ? held : float.NaN;
        }

        // How much the wheel's rolling speed changes this frame, taken as the average change of the frames before. The
        // wheel is turned for the speed it will have after this frame's push: turned for the speed it has, it lags one
        // frame's gain behind, and Havok's friction pulls the push back by what spinning the wheel up takes (TractionTests:
        // 30 % with the sphere's inertia). Averaged: a wheel on triangle ground changes speed unevenly frame to frame.
        private static float ExpectedChange(Grip grip, ulong frame, float rollingSpeed)
        {
            if (grip.RollingFrame + 1 == frame)
                grip.RollingChange += ChangeSmoothing * (rollingSpeed - grip.RollingSpeed - grip.RollingChange);
            else
                grip.RollingChange = 0f;
            grip.RollingSpeed = rollingSpeed;
            grip.RollingFrame = frame;
            return grip.RollingChange;
        }

        // The body's moment of inertia about a world axis (its inverse inertia tensor is in its own frame, as
        // MyGridGyroSystem reads it).
        internal static float AxleInertia(HkRigidBody body, Vector3 axle)
        {
            Matrix orientation = body.GetRigidBodyMatrix().GetOrientation();
            Vector3 local = Vector3.TransformNormal(axle, Matrix.Transpose(orientation));
            float inverse = Vector3.Dot(Vector3.TransformNormal(local, body.InverseInertiaTensor), local);
            return inverse > 0f ? 1f / inverse : float.NaN;
        }

        // The readings need the contact callbacks of a lasting contact; the game limits a wheel's to 2 per contact point
        // (MyWheel.OnAddedToScene), after which a resting or rolling tyre goes silent (TractionTests). Lifted, with a
        // callback every CallbackDelay frames instead to keep their cost down.
        internal static void LiftCallbackLimit(HkRigidBody body)
        {
            if (body.CallbackLimit == 0)
                return;
            body.CallbackLimit = 0;
            body.ContactPointCallbackDelay = CallbackDelay;
        }

        // tyre speed over the ground a wheel without a ground reading may reach: Havok's sliding friction pushes with
        // it (on flat ground the full friction x load, TractionTests), and the wheel does not spin. A reading comes
        // within CallbackDelay frames of a touch, so this lasts only that long on the ground.
        internal const float SpinSlip = 0.5f; // m/s

        // which way the drives went (read through reflection while testing)
        internal static long Pushed, Capped;

        // The game's drive impulse for one wheel this frame, applied as the tyre can put it on the ground.
        //   With a ground reading: the tyre's push (Push).
        //   Without one (just touched down, or contacts the game silenced before the wheel's callback limit was lifted;
        //   in the air): the game's drive, but the wheel never turns faster than SpinSlip over its ground speed, and a
        //   wheel already turning faster is slowed by up to the drive.
        // fallbackRadius: the tyre's radius until a contact has measured it.
        internal static void Drive(Grip grip, ulong frame, HkRigidBody wheel, Vector3 impulse, float fallbackRadius)
        {
            LiftCallbackLimit(wheel); // also for a wheel that entered the world before the plugin was loaded
            float length = impulse.Length();
            if (length <= 0f)
                return;
            Vector3 axle = impulse / length;
            float inertia = AxleInertia(wheel, axle);
            if (float.IsNaN(inertia))
                return;
            float held = Held(grip, frame), radius = Radius(grip);
            Vector3? normal = Normal(grip, frame);
            if (!float.IsNaN(held) && !float.IsNaN(radius) && normal.HasValue)
            {
                Push(grip, frame, impulse, normal.Value, radius, held, inertia, wheel.AngularDamping, wheel.LinearVelocity, wheel.AngularVelocity,
                    out Vector3 linear, out Vector3 angular, out Vector3 pushAt);
                wheel.ApplyPointImpulse(linear, wheel.CenterOfMassWorld + pushAt);
                wheel.ApplyAngularImpulse(angular);
                Pushed++;
                return;
            }
            if (float.IsNaN(radius))
                radius = fallbackRadius;
            float groundSpeed;
            Vector3 rolling = normal.HasValue ? Vector3.Cross(axle, normal.Value) : Vector3.Zero;
            if (rolling.LengthSquared() > 0.01f)
                groundSpeed = Vector3.Dot(wheel.LinearVelocity, Vector3.Normalize(rolling)); // signed: along the drive
            else
                groundSpeed = wheel.LinearVelocity.Length(); // no ground: the wheel's own speed
            float spin = Vector3.Dot(wheel.AngularVelocity, axle);
            float cap = (groundSpeed + SpinSlip) / radius;
            float step = length / inertia; // what the drive can change the spin by
            float after = System.Math.Max(System.Math.Min(spin + step, cap), spin - step);
            wheel.ApplyAngularImpulse(axle * (inertia * (after - spin)));
            Capped++;
        }

        // The push for this frame.
        //   drive: the game's angular drive impulse (its direction the axle, signed); normal: the ground normal toward the
        //   wheel; radius: the tyre's rolling radius; held: what its ground contacts hold (Held); axleInertia: the wheel's
        //   moment of inertia about its axle; angularDamping, linearVelocity, angularVelocity: the wheel body's.
        //   linearImpulse goes on the tyre's centre (pushAt, from the wheel's centre of mass: the ground pushes there, beside
        //   the centre of mass when the tyre is), angularImpulse about the centre of mass.
        internal static void Push(Grip grip, ulong frame, Vector3 drive, Vector3 normal, float radius, float held, float axleInertia,
            float angularDamping, Vector3 linearVelocity, Vector3 angularVelocity, out Vector3 linearImpulse, out Vector3 angularImpulse, out Vector3 pushAt)
        {
            linearImpulse = angularImpulse = pushAt = Vector3.Zero;
            float driveLength = drive.Length();
            if (driveLength <= 0f || !(radius > 0f) || !(axleInertia > 0f))
                return;
            Vector3 axle = drive / driveLength;
            Vector3 rolling = Vector3.Cross(axle, normal);
            float rollingLength = rolling.Length();
            if (rollingLength < 0.1f)
                return; // axle almost along the ground normal: the wheel lies on its side
            rolling /= rollingLength; // a wheel turning about +axle rolls along +rolling (v = r * (w x n))
            float spin = Vector3.Dot(angularVelocity, axle);
            float available = System.Math.Max(held, 0f);
            float push, turn;
            lock (grip)
            {
                // the speed over the ground at the tyre's centre (over the contact), not at the body's centre of mass:
                // with the tyre beside it, a yawing vehicle moves the two at different speeds, opposite on its two
                // sides, and turning the wheels for the wrong one slips them into more yaw (RoverTests)
                Vector3 tyreCentre = axle * Vector3.Dot(grip.ContactOffset, axle);
                pushAt = tyreCentre;
                float rollingSpeed = Vector3.Dot(linearVelocity + Vector3.Cross(angularVelocity, tyreCentre), rolling);
                // the drive turned round (forward to reverse) or the wheel turned far: the last frame's spin and speed
                // were measured along another axis, so they do not count
                if (Vector3.Dot(axle, grip.Axle) < 0.9f)
                    grip.SpinFrame = grip.RollingFrame = 0;
                grip.Axle = axle;
                // Havok's own friction along rolling in the step since the last push: a force F at the contact point
                // turns the wheel by -F * r about its axle (the axle turns freely, and the game lifts the axle friction
                // while it drives), so F = -I * (spin change) / r. The ground gives the drive's push, at most friction x
                // load, in all; Havok's share comes off this push. The wheel's angular damping (the game gives every grid
                // body 0.1/s, MyPerGameSettings.DefaultAngularDamping) slows the spin too, and is not the ground: the spin
                // it leaves is what the change counts from.
                float undamped = grip.SpinAfter * (1f - angularDamping * StepSeconds);
                float havokFriction = grip.SpinFrame + 1 == frame ? -axleInertia * (spin - undamped) / radius : 0f;
                float ground = System.Math.Min(driveLength / radius, available);
                push = System.Math.Max(0f, System.Math.Min(ground - havokFriction, 2f * available));
                // turn the wheel to roll with its speed over the ground after this frame, instead of being spun
                float target = (rollingSpeed + ExpectedChange(grip, frame, rollingSpeed)) / radius;
                turn = axleInertia * (target - spin);
                grip.SpinAfter = target;
                grip.SpinFrame = frame;
            }
            linearImpulse = rolling * push;
            angularImpulse = axle * turn;
        }
    }
}
