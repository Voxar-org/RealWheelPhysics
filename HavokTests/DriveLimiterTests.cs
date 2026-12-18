using System;
using Havok;
using VRageMath;
using WheelFriction;
using Xunit;
using Xunit.Abstractions;

namespace WheelFrictionTests
{
    // One Wallaroo wheel carrying its share of the rover, driven the way MyMotorSuspension.Accelerate drives it.
    public class DriveLimiterTests
    {
        private readonly ITestOutputHelper output;
        public DriveLimiterTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private const float Radius = 0.75f;             // OffroadSmallRealWheel: 3 blocks of 0.5 m, as the plugin takes it
        private const float ConvexRadius = 0.05f;
        // the radius Havok rolls this wheel on: ground speed / spin in a clean low-drive roll (RollingRadiusIsMeasured)
        private static float rollingRadius = float.NaN;
        private float RollingRadius
        {
            get
            {
                if (float.IsNaN(rollingRadius))
                {
                    rollingRadius = Radius + ConvexRadius; // only for that first, measuring run's own slip column
                    rollingRadius = Drive(Mode.Constant, 100f, callbackLimit: false).RollingRadius;
                    output.WriteLine($"rolling radius {rollingRadius:F4}");
                }
                return rollingRadius;
            }
        }
        private const float AxleInertia = 133f;          // read from the game: inverse inertia 0.00751 about the axle
        private const float Load = 3900f;                // a quarter of the 15.9 t Wallaroo
        private const float GameDrive = 1920f * 0.62f;   // PropulsionForce x the Power slider, a frame
        private static readonly Vector3 Axle = Vector3.UnitX;
        private static readonly Vector3 Up = Vector3.UnitY;
        private static readonly Vector3 Rolling = Vector3.Cross(Axle, Up); // where the drive moves the wheel

        private sealed class Run { public float Acceleration; public float MeanSlip; public float SlipAtOneSecond; public float LoadRatio; public int Callbacks; public float RollingRadius; }

        private enum Mode { GameDrive, Limited, Constant }

        private Run Drive(Mode mode, float constantDrive = 0f, bool callbackLimit = true, ushort callbackDelay = 0)
        {
            var world = Havok.CreateWorld();
            var ground = new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(500f, 0.5f, 500f)),
                MotionType = HkMotionType.Fixed,
                Position = new Vector3(0f, -0.5f, 0f),
                Friction = 1f,
            });
            world.AddRigidBody(ground);
            // the game's wheel turns about its body's own up axis; turned here so that axis lies along X
            var shape = new HkCylinderShape(new Vector3(0f, -0.25f, 0f), new Vector3(0f, 0.25f, 0f), Radius, ConvexRadius);
            var info = new HkRigidBodyCinfo
            {
                Shape = shape,
                MotionType = HkMotionType.Dynamic,
                QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0f, Radius + ConvexRadius + 0.05f, 0f),
                Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathHelper.PiOver2),
                Friction = 1f,
                Restitution = 0f,
                LinearDamping = 0f,
                AngularDamping = 0f,
                ContactPointCallbackDelay = callbackDelay, // the game: 0 (MyGridPhysics: ContactPointDelay)
            };
            info.ComputeShapeMass(shape, Load);
            var wheel = new HkRigidBody(info);
            world.AddRigidBody(wheel);
            var inverse = wheel.InverseInertiaTensor;
            inverse.M22 = 1f / AxleInertia;
            wheel.InverseInertiaTensor = inverse;
            output.WriteLine($"default callback limit {wheel.CallbackLimit}");
            if (callbackLimit)
                wheel.CallbackLimit = 2; // MyWheel.OnAddedToScene
            int callbacks = 0;

            // as the plugin: rubber x rock on every point, and the grip record for the anti-spin
            var grip = new DriveLimiter.Grip();
            ulong frame = 0;
            float loggedLoad = 0f; ulong loggedFrame = 0;
            wheel.ContactPointCallbackEnabled = true;
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                callbacks++;
                var pair = e.Base;
                for (int i = 0; i < pair.NrContactPoints; i++)
                {
                    var point = pair.GetContactPointPropertiesAt(i);
                    point.Friction = 1f;
                    if (loggedFrame != frame) loggedLoad = 0f;
                }
                if (loggedFrame != frame)
                {
                    loggedFrame = frame;
                    for (int i = 0; i < pair.NrContactPoints; i++)
                        loggedLoad += pair.GetContactPointPropertiesAt(i).ImpulseApplied;
                }
                DriveLimiter.AddContacts(grip, frame, pair, ground);
            };
            for (int i = 0; i < 60; i++)
            {
                frame++;
                world.StepSimulation(Havok.Step, false);
            }

            var run = new Run();
            const int frames = 120, start = 30;
            float speedAtStart = 0f, slipSum = 0f, loadSum = 0f;
            int loadCount = 0;
            for (int n = 1; n <= frames; n++)
            {
                frame++;
                float drive = mode == Mode.Constant ? constantDrive : GameDrive;
                float maxDrive = float.NaN;
                if (mode == Mode.Limited)
                {
                    float limiterSlip = DriveLimiter.Slip(wheel, Axle, Up, Radius, out float groundSpeed);
                    drive *= DriveLimiter.Scale(drive, maxDrive = DriveLimiter.MaxDrive(grip, frame, Radius), limiterSlip, groundSpeed);
                }
                if (mode == Mode.Limited && n <= 40) output.WriteLine($"  n {n} max drive {maxDrive:F0} drive {drive:F0}");
                wheel.ApplyAngularImpulse(Axle * drive);
                world.StepSimulation(Havok.Step, false);

                // slip measured by Havok itself: the speed of the tyre's lowest point over the ground
                Vector3 contact = wheel.CenterOfMassWorld - Up * RollingRadius;
                float slip = Vector3.Dot(wheel.GetVelocityAtPoint(contact), Rolling);
                float speed = Vector3.Dot(wheel.LinearVelocity, Rolling);
                if (n == start) speedAtStart = speed;
                if (n > start) slipSum += Math.Abs(slip);
                if (n == 60) run.SlipAtOneSecond = slip;
                if (loggedFrame == frame && loggedLoad > 0f) { loadSum += loggedLoad; loadCount++; }
                if (n % 15 == 0) output.WriteLine($"frame {n} speed {speed:F2} slip {slip:F2} drive {drive:F0}");
            }
            run.Acceleration = (Vector3.Dot(wheel.LinearVelocity, Rolling) - speedAtStart) / ((frames - start) * Havok.Step);
            run.RollingRadius = Vector3.Dot(wheel.LinearVelocity, Rolling) / Math.Abs(Vector3.Dot(wheel.AngularVelocity, Axle));
            run.MeanSlip = slipSum / (frames - start);
            run.LoadRatio = loadCount == 0 ? 0f : loadSum / loadCount / (Load * Havok.Gravity * Havok.Step);
            output.WriteLine($"callbacks {callbacks} in {frame} frames, callback limit {callbackLimit}, delay {callbackDelay}");
            run.Callbacks = callbacks;
            output.WriteLine($"{mode} {constantDrive}: acceleration {run.Acceleration:F2} m/s2, mean slip {run.MeanSlip:F3} m/s, normal impulse / (load x step) {run.LoadRatio:F3}");
            return run;
        }

        // what the friction allows: Havok's wheel share x friction 1 x g
        private static readonly float FrictionLimit = DriveLimiter.HavokWheelFriction * 1f * Havok.Gravity;

        // The normal impulse on the wheel's contact points (ImpulseApplied, summed a frame) is its load x frame time:
        // never more (the limiter would let the tyre spin), at most a little less (first run: 0.987).
        [Fact]
        public void ContactImpulseIsTheWheelsLoad() => Assert.InRange(Drive(Mode.Constant, 100f, callbackLimit: false).LoadRatio, 0.95f, 1.0f);

        // A drive below the grip rolls the wheel: it accelerates as the drive allows, within 10 %.
        [Theory]
        [InlineData(200f)]
        [InlineData(400f)]
        public void DriveBelowTheGripRolls(float drive)
        {
            float r = RollingRadius;
            float rolling = drive / Havok.Step / r / (Load + AxleInertia / (r * r));
            Assert.InRange(Drive(Mode.Constant, drive).Acceleration, rolling * 0.9f, rolling * 1.1f);
        }

        // MyWheel's limit of 2 callbacks per contact leaves a lasting contact silent; with no limit and a delay the
        // wheel reports about once per delay
        [Fact]
        public void CallbackLimitSilencesALastingContact() => Assert.True(Drive(Mode.Constant, 100f).Callbacks <= 2);

        // the delay cuts the callbacks at least threefold (first measured: 622 to 134 in 180 frames)
        [Fact]
        public void CallbackDelayCutsTheCallbacks()
        {
            int every = Drive(Mode.Constant, 100f, callbackLimit: false).Callbacks;
            int delayed = Drive(Mode.Constant, 100f, callbackLimit: false, callbackDelay: DriveLimiter.CallbackDelay).Callbacks;
            Assert.True(delayed * 3 <= every, $"{delayed} against {every}");
        }

        // The game's drive alone spins the tyre.
        [Fact]
        public void GameDriveSpinsTheWheel() => Assert.True(Math.Abs(Drive(Mode.GameDrive).SlipAtOneSecond) > 2f);

        // Limited to what the tyre holds, it accelerates at what its friction allows and slips no more than Havok lets
        // a tyre driven steadily at that level creep anyway (about 0.5 m/s near full grip: DriveBelowTheGripRolls runs;
        // a first bound of 0.2 m/s was set before that was measured).
        [Fact]
        public void LimitedDriveGripsAndAcceleratesAtTheFriction()
        {
            float r = RollingRadius;
            // as the plugin sets the wheel: no callback limit, callbacks every CallbackDelay frames
            var run = Drive(Mode.Limited, callbackLimit: false, callbackDelay: DriveLimiter.CallbackDelay);
            float steadyDrive = Load * Havok.Gravity * Havok.Step * DriveLimiter.HavokWheelFriction * Radius; // what the limiter allows
            var steady = Drive(Mode.Constant, steadyDrive, callbackLimit: false, callbackDelay: DriveLimiter.CallbackDelay);
            Assert.True(run.Acceleration >= 0.85f * FrictionLimit, $"acceleration {run.Acceleration}, friction allows {FrictionLimit}");
            Assert.True(run.MeanSlip <= 1.2f * steady.MeanSlip, $"mean slip {run.MeanSlip}, steady drive {steadyDrive:F0}: {steady.MeanSlip}");
        }
    }
}
