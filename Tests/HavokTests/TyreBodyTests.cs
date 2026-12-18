using Havok;
using RealWheelPhysics;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // The wheel as the game builds it with the plugin: one block's group in a grid shape, the sphere and the tyre's body
    // (WheelShape), each contact switched off as Patches.SwitchedOff does.
    public class TyreBodyTests
    {
        private readonly ITestOutputHelper output;
        public TyreBodyTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private const float Radius = 0.67f, AxleMin = -0.159f, AxleMax = 0.497f;
        // the model's Y (the axle) along world X; the suspension gives along world Y
        private static readonly Quaternion ModelToWorld = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathHelper.PiOver2);
        private static readonly Vector3 Axle = Vector3.UnitX, SuspensionWay = Vector3.UnitY;

        // A box sliding into the wheel's side along the axle meets the sphere at its pole, past the tyre's face: that
        // contact is switched off, and the tyre's body stops the box at the tyre's face.
        [Fact]
        public void SideHitStopsAtTheTyresFace()
        {
            var world = Havok.CreateWorld();
            world.Gravity = Vector3.Zero;
            var grid = new HkGridShape(2.5f, HkReferencePolicy.None);
            Vector3 origin = Vector3.Zero, scale = Vector3.One;
            Quaternion turn = ModelToWorld;
            var sphere = new HkConvexTransformShape((HkConvexShape)WheelShape.TyreSphere(Radius, WheelShape.SphereCentre(AxleMin, AxleMax)), ref origin, ref turn, ref scale, HkReferencePolicy.None);
            var body = new HkConvexTransformShape((HkConvexShape)WheelShape.TyreBody(Radius, AxleMin, AxleMax).Value, ref origin, ref turn, ref scale, HkReferencePolicy.None);
            grid.AddShapes(new HkShape[] { sphere, body }, new Vector3S(0, 0, 0), new Vector3S(0, 0, 0));
            var wheel = new HkRigidBody(new HkRigidBodyCinfo { Shape = grid, MotionType = HkMotionType.Fixed });
            world.AddRigidBody(wheel);
            wheel.ContactPointCallbackEnabled = true;
            wheel.CallbackLimit = 0;
            Vector3 centre = Axle * WheelShape.SphereCentre(AxleMin, AxleMax);
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                bool onBody = (e.GetShapeKey(e.Base.BodyA == wheel ? 0 : 1) & WheelShape.ShapeKeyIndexMask) == WheelShape.BodyIndex;
                Vector3 point = e.ContactPoint.Position;
                float along = Vector3.Dot(point, Axle);
                float carry = WheelShape.Carry(e.ContactPoint.Normal, point, centre, SuspensionWay, Axle);
                bool off = onBody ? WheelShape.Carries(carry) : WheelShape.BesideTyre(along, AxleMin, AxleMax, carry);
                if (off)
                {
                    var properties = e.ContactProperties;
                    properties.IsDisabled = true;
                }
            };
            // a 40 cm box coming along the axle from outside at 3 m/s
            var boxShape = new HkBoxShape(new Vector3(0.2f, 0.2f, 0.2f));
            var info = new HkRigidBodyCinfo
            {
                Shape = boxShape, MotionType = HkMotionType.Box_Inertia, QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(2f, 0f, 0f), LinearVelocity = new Vector3(-3f, 0f, 0f), Restitution = 0f,
            };
            info.ComputeShapeMass(boxShape, 100f);
            var box = new HkRigidBody(info);
            world.AddRigidBody(box);
            for (int i = 0; i < 120; i++)
                Havok.StepWorld(world, false);
            float nearSide = box.Position.X - 0.2f;
            output.WriteLine($"box near side at {nearSide}, tyre face at {AxleMax}");
            Assert.InRange(nearSide, AxleMax - 0.06f, AxleMax + 0.1f);
        }
    }
}
