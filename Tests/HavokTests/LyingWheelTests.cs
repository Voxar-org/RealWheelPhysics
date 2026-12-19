using System;
using Havok;
using RealWheelPhysics;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // Voxels meet the wheel as grids and characters do (WheelShape.SwitchedOff): the sphere lets go of everything past the
    // cut beyond the tyre's faces, the tyre's body keeps all it meets. A wheel tilted far over against the ground (a rover on
    // its side) had its sphere reach past the tyre's face, lower than the tyre: on the sphere alone the tyre hovered (the
    // Wallaroo at 69 degrees on the ice in game: its tyre's centre 0.72 above the ground, its rim 0.09 short of it). Tilted
    // past the cut (its contact past a fifth of the sphere's reach beyond the face: 36 degrees for the Wallaroo) the body's
    // rim and face take it.
    public class LyingWheelTests
    {
        private readonly ITestOutputHelper output;
        public LyingWheelTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        // the Wallaroo's tyre (BesideTyreTests)
        private const float Radius = 0.67f, AxleMin = -0.159f, AxleMax = 0.497f, BoxRounding = 0.05f;

        // as Patches.SwitchedOff, decided again at every callback. modelOrigin: the wheel's model origin in its rigid body
        internal static void Switch(HkRigidBody wheel, ref HkContactPointEvent e, Vector3 modelOrigin, float axleMin, float axleMax, float sphereRadius)
        {
            bool onBody = (e.GetShapeKey(e.Base.GetRigidBody(0) == wheel ? 0 : 1) & WheelShape.ShapeKeyIndexMask) == WheelShape.BodyIndex;
            var m = wheel.GetRigidBodyMatrix();
            var properties = e.ContactProperties;
            properties.IsDisabled = WheelShape.SwitchedOff(onBody, e.ContactPoint.Position - Vector3.Transform(modelOrigin, m),
                e.ContactPoint.Normal, Vector3.TransformNormal(Vector3.UnitY, m), axleMin, axleMax, sphereRadius);
        }

        // the model's Y (the axle) turned lean degrees out of level; its -X the way the suspension gives (up when level)
        private static Quaternion Tilted(float lean) => Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathHelper.PiOver2 - MathHelper.ToRadians(lean));

        private static HkRigidBody AddWheel(HkWorld world, float lean)
        {
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            // the wheel's shapes in a grid shape, in the plugin's order (WheelShape.SphereIndex, BodyIndex)
            var grid = new HkGridShape(2.5f, HkReferencePolicy.None);
            grid.AddShapes(new[] { WheelShape.TyreSphere(Radius, WheelShape.SphereCentre(AxleMin, AxleMax)),
                WheelShape.TyreBody(Radius, AxleMin, AxleMax).Value }, new Vector3S(0, 0, 0), new Vector3S(0, 0, 0));
            var info = new HkRigidBodyCinfo
            {
                Shape = grid, MotionType = HkMotionType.Box_Inertia, QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0f, 1.5f, 0f), Restitution = 0f, ContactPointCallbackDelay = 4, Rotation = Tilted(lean),
            };
            info.ComputeShapeMass(new HkSphereShape(Radius), 100f);
            var wheel = new HkRigidBody(info);
            world.AddRigidBody(wheel);
            var locked = Matrix.Identity * 1e-9f;
            locked.M44 = 1f;
            wheel.InverseInertiaTensor = locked; // held at its tilt, as a rover on its side holds it
            wheel.ContactPointCallbackEnabled = true;
            wheel.CallbackLimit = 0;
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
                Switch(wheel, ref e, Vector3.Zero, AxleMin, AxleMax, Radius);
            return wheel;
        }

        // the tyre's centre (the sphere's) above the ground
        private static float Centre(HkRigidBody wheel)
        {
            var m = wheel.GetRigidBodyMatrix();
            return (m.Translation + m.Up * WheelShape.SphereCentre(AxleMin, AxleMax)).Y;
        }

        // where the tyre's centre rests: on the body's rim and face once the sphere's contact lies past the cut, else on the
        // sphere. The rim's furthest
        // point that way, worked out on its own: the body 0.17 smaller than the sphere (WheelShape.BodyClearance), its
        // faces 0.05 inside the tyre's (WheelShape.VoxelMargin), radius and half width less the 5 cm rounding, plus the
        // rounding.
        private static float Expected(float lean)
        {
            float a = MathHelper.ToRadians(lean), rounding = 0.05f, half = (AxleMax - AxleMin) / 2f - 0.05f, body = Radius - 0.17f;
            float rim = (body - rounding) * (float)Math.Cos(a) + (half - rounding) * (float)Math.Sin(a) + rounding;
            float sphereContact = (AxleMin + AxleMax) / 2f + Radius * (float)Math.Sin(a); // along the axle
            return (sphereContact > AxleMax + 0.2f * (Radius - (AxleMax - AxleMin) / 2f) ? rim : Radius) + BoxRounding;
        }

        [Theory]
        [InlineData(0f)]
        [InlineData(30f)]
        [InlineData(33f)]
        [InlineData(40f)]
        [InlineData(55f)]
        [InlineData(65f)]
        [InlineData(75f)]
        [InlineData(90f)]
        public void RestsWhereTheTyreTouches(float lean)
        {
            var world = Havok.CreateWorld();
            var wheel = AddWheel(world, lean);
            for (int i = 0; i < 240; i++)
                Havok.StepWorld(world, false);
            output.WriteLine($"lean {lean}: centre {Centre(wheel):F3}, expected {Expected(lean):F3}");
            Assert.InRange(Centre(wheel), Expected(lean) - 0.01f, Expected(lean) + 0.01f);
        }

        // Upright on the ground with a wall against its sphere's side (a rock beside it): the wall touches the sphere at its
        // pole, past the tyre's face, and does not carry the wheel; the body's face takes it. The ground under the tread
        // stays the sphere's: the wheel keeps its height.
        [Fact]
        public void BesideAWallItStaysOnItsSphere()
        {
            var world = Havok.CreateWorld();
            var wheel = AddWheel(world, 0f);
            // the axle along world X; a wall 0.1 inside the sphere's pole on the outer side, outside the tyre's face
            float pole = WheelShape.SphereCentre(AxleMin, AxleMax) + Radius;
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(0.5f, 2f, 2f)), MotionType = HkMotionType.Fixed, Position = new Vector3(pole - 0.1f + 0.5f, 1f, 0f),
            }));
            float low = float.MaxValue;
            for (int i = 0; i < 240; i++)
            {
                Havok.StepWorld(world, false);
                if (i > 60)
                    low = Math.Min(low, Centre(wheel));
            }
            var m = wheel.GetRigidBodyMatrix();
            output.WriteLine($"beside a wall: centre lowest {low:F3}, on its sphere {Radius + BoxRounding:F3}, face at x {(m.Translation + m.Up * AxleMax).X:F3}");
            Assert.InRange(low, Radius + BoxRounding - 0.01f, Radius + BoxRounding + 0.01f);
        }

        // Righted from its side, the wheel goes back onto its sphere at 60 degrees: the sphere then lies 0.15 m in the
        // ground, and Havok lifts it out. It must rise, not be thrown.
        [Fact]
        public void RightedItRisesOntoItsSphere()
        {
            var world = Havok.CreateWorld();
            var wheel = AddWheel(world, 75f);
            for (int i = 0; i < 240; i++)
                Havok.StepWorld(world, false);
            float peak = Centre(wheel);
            for (int i = 0; i < 180; i++)
            {
                float lean = Math.Max(30f, 75f - i * 0.5f); // 30 degrees a second
                var m = Matrix.CreateFromQuaternion(Tilted(lean));
                m.Translation = wheel.GetRigidBodyMatrix().Translation;
                wheel.SetWorldMatrix(m);
                Havok.StepWorld(world, false);
                peak = Math.Max(peak, Centre(wheel));
            }
            for (int i = 0; i < 240; i++) // held at 30 degrees, settling
            {
                Havok.StepWorld(world, false);
                peak = Math.Max(peak, Centre(wheel));
            }
            output.WriteLine($"righted: centre peaks {peak:F3}, ends {Centre(wheel):F3}");
            Assert.InRange(Centre(wheel), Radius + BoxRounding - 0.01f, Radius + BoxRounding + 0.01f);
            Assert.True(peak < Radius + BoxRounding + 0.02f, $"thrown up to {peak}");
        }
    }
}
