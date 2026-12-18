using System;
using Havok;
using VRageMath;
using WheelFriction;
using Xunit;
using Xunit.Abstractions;

namespace WheelFrictionTests
{
    // One Wallaroo wheel carrying its share of the rover. The game's wheels collide as spheres (the Wallaroo's
    // WheelSuspension3x3_Racing: HkSphere, radius 0.67, read in game).
    public class TractionTests
    {
        private readonly ITestOutputHelper output;
        public TractionTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private const float WheelRadius = 0.67f;
        private const float Load = 3900f;                // a quarter of the 15.9 t Wallaroo
        private const float GameDrive = 1920f * 0.62f;   // PropulsionForce x the Power slider, a frame
        private static readonly Vector3 Axle = Vector3.UnitX;
        private static readonly Vector3 Up = Vector3.UnitY;
        private static readonly Vector3 Rolling = Vector3.Cross(Axle, Up); // where the drive moves the wheel

        private sealed class Run { public float Acceleration, MeanSlip, LoadRatio; public int Callbacks; }

        private enum Mode { Drive, Push }

        // drive: the angular drive impulse a frame; Mode.Push turns it into the tyre's push (Traction)
        private Run Roll(Mode mode, float drive, bool mesh = false, float slopeDeg = 0f, bool braked = false,
            bool callbackLimit = false, ushort callbackDelay = Traction.CallbackDelay, bool multithreaded = false)
        {
            var world = Havok.CreateWorld(multithreaded: multithreaded);
            float slope = MathHelper.ToRadians(slopeDeg); // gravity tilted back against the drive
            world.Gravity = -Havok.Gravity * ((float)Math.Cos(slope) * Up + (float)Math.Sin(slope) * Rolling);
            var ground = new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = mesh ? GroundMesh() : new HkBoxShape(new Vector3(500f, 0.5f, 500f)),
                MotionType = HkMotionType.Fixed,
                Position = mesh ? Vector3.Zero : new Vector3(0f, -0.5f, 0f),
                Friction = 1f,
            });
            world.AddRigidBody(ground);
            var shape = new HkSphereShape(WheelRadius);
            var info = new HkRigidBodyCinfo
            {
                Shape = shape,
                MotionType = HkMotionType.Dynamic,
                QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0f, WheelRadius + 0.05f, 0f),
                Friction = 1f,
                Restitution = 0f,
                LinearDamping = 0f,
                AngularDamping = 0f,
                ContactPointCallbackDelay = callbackDelay,
            };
            info.ComputeShapeMass(shape, Load);
            var wheel = new HkRigidBody(info);
            world.AddRigidBody(wheel);
            if (callbackLimit)
                wheel.CallbackLimit = 2; // MyWheel.OnAddedToScene
            if (braked)
                wheel.AngularDamping = 1920f; // MyMotorSuspension.UpdateBrake: the wheel's PropulsionForce
            float inertia = Traction.AxleInertia(wheel, Axle);

            // as the plugin: rubber x rock on every point (doubled while braking, MyMotorSuspension.PropagateFriction),
            // and the readings for the push
            var grip = new Traction.Grip();
            ulong frame = 0, loadFrame = 0;
            float frameLoad = 0f;
            int callbacks = 0;
            wheel.ContactPointCallbackEnabled = true;
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                callbacks++;
                var pair = e.Base;
                // the pair's points carry the load; a frame can bring several callbacks of the same pair (triangle
                // ground), so the frame's reading is one callback's sum, as Traction.AddContacts keeps it
                float pairLoad = 0f;
                for (int i = 0; i < pair.NrContactPoints; i++)
                {
                    var point = pair.GetContactPointPropertiesAt(i);
                    point.Friction = braked ? 2f : 1f;
                    pairLoad += point.ImpulseApplied;
                }
                loadFrame = frame;
                frameLoad = pairLoad;
                Traction.AddContacts(grip, frame, pair, ground);
                var contact = e.ContactPoint;
                Traction.AddRadius(grip, frame, Math.Abs(Vector3.Dot(wheel.CenterOfMassWorld - contact.Position, contact.Normal)));
            };
            for (int i = 0; i < 60; i++) // settle
            {
                frame++;
                Havok.StepWorld(world, multithreaded);
            }

            var run = new Run();
            const int frames = 120, start = 30;
            float speedAtStart = 0f, slipSum = 0f, loadSum = 0f;
            int loadCount = 0;
            for (int n = 1; n <= frames; n++)
            {
                frame++;
                float held = Traction.Held(grip, frame), radius = Traction.Radius(grip);
                if (mode == Mode.Push && !float.IsNaN(held) && !float.IsNaN(radius))
                {
                    Traction.Push(grip, frame, Axle * drive, Up, radius, held, inertia,
                        wheel.LinearVelocity, wheel.AngularVelocity, out Vector3 linear, out Vector3 angular);
                    wheel.ApplyLinearImpulse(linear);
                    wheel.ApplyAngularImpulse(angular);
                }
                else if (drive != 0f)
                    wheel.ApplyAngularImpulse(Axle * drive);
                Havok.StepWorld(world, multithreaded);

                // slip: the speed of the tyre's lowest point over the ground, along the rolling direction
                float slip = Vector3.Dot(wheel.GetVelocityAtPoint(wheel.CenterOfMassWorld - Up * WheelRadius), Rolling);
                float speed = Vector3.Dot(wheel.LinearVelocity, Rolling);
                if (n == start) speedAtStart = speed;
                if (n > start) slipSum += Math.Abs(slip);
                if (loadFrame == frame && frameLoad > 0f) { loadSum += frameLoad; loadCount++; }
            }
            run.Acceleration = (Vector3.Dot(wheel.LinearVelocity, Rolling) - speedAtStart) / ((frames - start) * Havok.Step);
            run.MeanSlip = slipSum / (frames - start);
            run.LoadRatio = loadCount == 0 ? 0f : loadSum / loadCount / (Load * Havok.Gravity * (float)Math.Cos(slope) * Havok.Step);
            run.Callbacks = callbacks;
            output.WriteLine($"{mode} {drive} {(mesh ? "mesh" : "box")} slope {slopeDeg}{(braked ? " braked" : "")}: acceleration {run.Acceleration:F2} m/s2, mean slip {run.MeanSlip:F3} m/s, contact impulse / (load x step) {run.LoadRatio:F3}, callbacks {callbacks}");
            return run;
        }

        // flat ground built like voxel ground (MyVoxelPhysicsBody.CreateShape): triangles of 1 m, no welding, the
        // game's physics convex radius (MyPerGameSettings.PhysicsConvexRadius); its top at 0 like the box's
        private static unsafe HkShape GroundMesh()
        {
            const int cells = 200;
            var vertices = new Vector3[(cells + 1) * (cells + 1)];
            for (int z = 0; z <= cells; z++)
                for (int x = 0; x <= cells; x++)
                    vertices[z * (cells + 1) + x] = new Vector3(x - cells / 2, 0f, z - 20);
            var indices = new int[cells * cells * 6];
            int k = 0;
            for (int z = 0; z < cells; z++)
                for (int x = 0; x < cells; x++)
                {
                    int a = z * (cells + 1) + x, b = a + 1, c = a + cells + 1, d = c + 1;
                    indices[k++] = a; indices[k++] = c; indices[k++] = b;
                    indices[k++] = b; indices[k++] = c; indices[k++] = d;
                }
            var materials = new byte[cells * cells * 2];
            fixed (Vector3* v = vertices)
            fixed (int* i = indices)
            fixed (byte* m = materials)
                return new HkBvCompressedMeshShape(v, vertices.Length, i, indices.Length, m, materials.Length, HkWeldingType.None, 0.05f);
        }

        // what friction 1 allows on flat ground
        private const float FrictionLimit = 1f * Havok.Gravity;

        // The contact points' normal impulse is the wheel's load: what Traction.Held rests on
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ContactImpulseIsTheWheelsLoad(bool mesh) =>
            Assert.InRange(Roll(Mode.Drive, 100f, mesh).LoadRatio, 0.95f, 1.05f);

        // The game's limit of 2 callbacks per contact leaves a rolling wheel silent; the plugin lifts it
        [Fact]
        public void CallbackLimitSilencesALastingContact() =>
            Assert.True(Roll(Mode.Drive, 100f, callbackLimit: true, callbackDelay: 0).Callbacks <= 2);

        // The delay the plugin sets keeps the callbacks to a fraction
        [Fact]
        public void CallbackDelayCutsTheCallbacks()
        {
            int every = Roll(Mode.Drive, 100f, callbackDelay: 0).Callbacks;
            int delayed = Roll(Mode.Drive, 100f).Callbacks;
            Assert.True(delayed * 3 <= every, $"{delayed} with the delay, {every} without");
        }

        // The cause: on flat ground Havok's tyre holds a drive that on unwelded triangle ground spins it
        [Fact]
        public void UnweldedTriangleGroundLosesHavoksGrip()
        {
            Assert.True(Roll(Mode.Drive, 400f).MeanSlip < 0.3f);
            Assert.True(Roll(Mode.Drive, 400f, mesh: true).MeanSlip > 2f);
        }

        // The game's drive spins a Wallaroo wheel left to Havok
        [Fact]
        public void GameDriveSpinsTheWheel() => Assert.True(Roll(Mode.Drive, GameDrive).MeanSlip > 2f);

        // Turned into the tyre's push, the game's drive accelerates at what friction allows and rolls without slipping,
        // on flat and on triangle ground
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PushAcceleratesAtTheFriction(bool mesh)
        {
            var run = Roll(Mode.Push, GameDrive, mesh);
            Assert.InRange(run.Acceleration, 0.97f * FrictionLimit, 1.03f * FrictionLimit);
            Assert.True(run.MeanSlip < 0.15f, $"mean slip {run.MeanSlip}");
        }

        // The same in Havok stepped as the game steps it, on worker threads (contact callbacks come from them)
        [Fact]
        public void PushAcceleratesAtTheFrictionMultithreaded()
        {
            var run = Roll(Mode.Push, GameDrive, mesh: true, multithreaded: true);
            Assert.InRange(run.Acceleration, 0.97f * FrictionLimit, 1.03f * FrictionLimit);
            Assert.True(run.MeanSlip < 0.15f, $"mean slip {run.MeanSlip}");
        }

        // A drive below the grip is passed on whole: push D / r
        [Fact]
        public void PushPassesASmallDriveOn()
        {
            const float drive = 200f;
            float expected = drive / WheelRadius / Havok.Step / Load;
            Assert.InRange(Roll(Mode.Push, drive).Acceleration, 0.98f * expected, 1.02f * expected);
        }

        // Unwelded triangle edges push a rolling wheel on their own, plugin or not: the same drive accelerates it more
        // than on flat ground (welded, the mesh gives the flat ground's figure: checked while writing this)
        [Fact]
        public void UnweldedTriangleEdgesPushOnTheirOwn() =>
            Assert.True(Roll(Mode.Drive, 100f, mesh: true).Acceleration > 1.05f * Roll(Mode.Drive, 100f).Acceleration);

        // And climbs 20 degrees at g (friction x cos 20 - sin 20)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PushClimbsTwentyDegrees(bool mesh)
        {
            float slope = MathHelper.ToRadians(20f);
            float expected = Havok.Gravity * ((float)Math.Cos(slope) - (float)Math.Sin(slope));
            Assert.InRange(Roll(Mode.Push, GameDrive, mesh, slopeDeg: 20f).Acceleration, 0.97f * expected, 1.03f * expected);
        }

        // A braked tyre (the game's brake: the wheel's angular damping, double friction) keeps its grip on 20 degrees
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void BrakedTyreGripsOnTwentyDegrees(bool mesh) =>
            Assert.True(Roll(Mode.Drive, 0f, mesh, slopeDeg: 20f, braked: true).MeanSlip < 0.05f);
    }
}
