using System.Collections.Generic;
using Havok;
using VRageMath;

namespace WheelFriction
{
    // The tyre's push on the ground, shared by the plugin and the Havok tests.
    //
    // Havok's tyre friction breaks on voxel ground. The game builds voxel ground as triangle meshes without welding
    // (MyVoxelPhysicsBody.CreateShape: HkWeldingType.None), and a wheel (the game's wheels collide as spheres) rolling
    // from triangle to triangle slips at about 70 % of the push it holds on flat ground (TractionTests). So the push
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

        // oldest reading that still counts: a wheel rolling on with the same contact points goes quiet for longer than
        // the callback delay; half a second
        internal const ulong MaxAge = 30;

        // the frames a smallest radius reading counts for
        internal const ulong RadiusAge = 30;

        // share of a new frame's speed change in the expected change (see ExpectedChange)
        internal const float ChangeSmoothing = 0.2f;

        internal sealed class Grip
        {
            internal sealed class Reading { public ulong Frame; public float Sum; }   // Frame: the pair's last callback
            internal readonly Dictionary<object, Reading> Pairs = new Dictionary<object, Reading>();
            internal readonly List<object> Stale = new List<object>();
            // the tyre's rolling radius: wheel centre to contact point along the contact normal. Contacts on a triangle
            // edge read more (their normal is tilted), so the smallest recent reading counts.
            internal float Radius = float.NaN;
            internal ulong RadiusFrame;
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

        // From a contact callback: the wheel centre's distance to the contact point along the contact normal.
        internal static void AddRadius(Grip grip, ulong frame, float radius)
        {
            if (!(radius > 0f))
                return;
            lock (grip)
            {
                if (float.IsNaN(grip.Radius) || radius <= grip.Radius || grip.RadiusFrame + RadiusAge < frame)
                {
                    grip.Radius = radius;
                    grip.RadiusFrame = frame;
                }
            }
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

        // The push for this frame.
        //   drive: the game's angular drive impulse (its direction the axle, signed); normal: the ground normal toward the
        //   wheel; radius: the tyre's rolling radius; held: what its ground contacts hold (Held); axleInertia: the wheel's
        //   moment of inertia about its axle; linearVelocity, angularVelocity: the wheel body's.
        //   linearImpulse goes on the wheel's centre of mass, angularImpulse about it.
        internal static void Push(Grip grip, ulong frame, Vector3 drive, Vector3 normal, float radius, float held, float axleInertia,
            Vector3 linearVelocity, Vector3 angularVelocity, out Vector3 linearImpulse, out Vector3 angularImpulse)
        {
            linearImpulse = angularImpulse = Vector3.Zero;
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
            float rollingSpeed = Vector3.Dot(linearVelocity, rolling);
            float available = System.Math.Max(held, 0f);
            float push, turn;
            lock (grip)
            {
                // the drive turned round (forward to reverse) or the wheel turned far: the last frame's spin and speed
                // were measured along another axis, so they do not count
                if (Vector3.Dot(axle, grip.Axle) < 0.9f)
                    grip.SpinFrame = grip.RollingFrame = 0;
                grip.Axle = axle;
                // Havok's own friction along rolling in the step since the last push: a force F at the contact point
                // turns the wheel by -F * r about its axle (the axle turns freely, and the game lifts the axle friction
                // while it drives), so F = -I * (spin change) / r. The ground gives the drive's push, at most friction x
                // load, in all; Havok's share comes off this push (on unwelded triangle ground it pushes on its own,
                // TractionTests).
                float havokFriction = grip.SpinFrame + 1 == frame ? -axleInertia * (spin - grip.SpinAfter) / radius : 0f;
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
