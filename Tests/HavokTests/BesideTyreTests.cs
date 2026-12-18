using Havok;
using RealWheelPhysics;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // The plugin's sphere (WheelShape) reaches past the tyre's outer face. Something beside the wheel there, where the tyre
    // is not, must not touch it, while the ground under it still carries it (WheelShape.BesideTyre, switched off in the
    // contact callback as the plugin does).
    public class BesideTyreTests
    {
        private readonly ITestOutputHelper output;
        public BesideTyreTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private const float Radius = 0.67f, AxleMin = -0.159f, AxleMax = 0.497f, Load = 3900f, BoxRounding = 0.05f;
        // the wheel's model Y (its axle, outward) lies along world X, as in TractionTests

        private static HkRigidBody AddWheel(HkWorld world, Vector3 position)
        {
            var shape = WheelShape.TyreSphere(Radius, WheelShape.SphereCentre(AxleMin, AxleMax, 1));
            var info = new HkRigidBodyCinfo
            {
                Shape = shape,
                MotionType = HkMotionType.Box_Inertia,
                QualityType = HkCollidableQualityType.Moving,
                Position = position,
                Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathHelper.PiOver2),
                Restitution = 0f,
            };
            info.ComputeShapeMass(shape, Load);
            var wheel = new HkRigidBody(info);
            world.AddRigidBody(wheel);
            wheel.ContactPointCallbackEnabled = true;
            wheel.CallbackLimit = 0;
            return wheel;
        }

        // as the plugin: the contact point along the wheel's axle (its own Y), signed outward, against the tyre's face
        private static void SwitchOffBesideTyre(HkRigidBody wheel, ref HkContactPointEvent e, ref int switchedOff)
        {
            Matrix m = wheel.GetRigidBodyMatrix();
            Vector3 axle = m.Up;
            float along = Vector3.Dot(e.ContactPoint.Position - m.Translation, axle);
            float axleShare = System.Math.Abs(Vector3.Dot(e.ContactPoint.Normal, axle));
            if (WheelShape.BesideTyre(along, AxleMax, axleShare))
            {
                var properties = e.ContactProperties;
                properties.IsDisabled = true;
                switchedOff++;
            }
        }

        // Ground rising outward at 30 degrees touches the sphere beyond the tyre's face (its centre 0.333 out, the contact
        // another 0.67 x sin 30 = 0.335): that contact carries the wheel and stays.
        [Fact]
        public void GroundRisingOutwardStillCarriesTheWheel()
        {
            var world = Havok.CreateWorld();
            float slope = MathHelper.ToRadians(30f);
            var rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, slope); // its top rises toward +X
            Vector3 normal = Vector3.Transform(Vector3.UnitY, rotation);
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Rotation = rotation,
                Position = -normal * 0.5f, Friction = 1f,
            }));
            int switchedOff = 0;
            // the sphere's centre (0.333 out along the axle, world +X) placed on the slope
            Vector3 centreOffset = Vector3.UnitX * WheelShape.SphereCentre(AxleMin, AxleMax, 1);
            var wheel = AddWheel(world, normal * (Radius + BoxRounding + 0.02f) - centreOffset);
            wheel.ContactPointCallback += (ref HkContactPointEvent e) => SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            float lowest = float.MaxValue;
            for (int i = 0; i < 60; i++)
            {
                Havok.StepWorld(world, false);
                Matrix m = wheel.GetRigidBodyMatrix();
                Vector3 centre = m.Translation + m.Up * WheelShape.SphereCentre(AxleMin, AxleMax, 1);
                lowest = System.Math.Min(lowest, Vector3.Dot(centre, normal));
            }
            output.WriteLine($"lowest centre over the slope {lowest} switched off {switchedOff}");
            Assert.True(lowest > Radius + BoxRounding - 0.02f, $"sank to {lowest}");
        }

        [Fact]
        public void WallBesideTheTyreDoesNotTouchIt()
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            // a wall 0.2 m beyond the tyre's outer face, inside the sphere's reach (its centre at 0.333, radius 0.67)
            const float wallFace = AxleMax + 0.2f;
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(0.5f, 2f, 5f)), MotionType = HkMotionType.Fixed, Position = new Vector3(wallFace + 0.5f, 2f, 0f),
            }));
            int switchedOff = 0;
            var wheel = AddWheel(world, new Vector3(0f, Radius + 0.02f, 0f));
            wheel.ContactPointCallback += (ref HkContactPointEvent e) => SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            for (int i = 0; i < 120; i++)
                Havok.StepWorld(world, false);
            output.WriteLine($"position {wheel.Position} switched off {switchedOff}");
            Assert.InRange(wheel.Position.X, -0.01f, 0.01f);           // not pushed away by the wall
            // still carried by the ground: the box's rounding (Havok's default convex radius, 0.05) under the sphere
            Assert.InRange(wheel.Position.Y, Radius + BoxRounding - 0.01f, Radius + BoxRounding + 0.01f);
        }
    }
}
