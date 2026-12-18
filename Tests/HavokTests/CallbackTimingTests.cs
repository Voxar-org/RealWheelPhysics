using Havok;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // When a new contact point first calls back, for a body with a callback delay: a point switched off in its callback
    // pushes until then.
    public class CallbackTimingTests
    {
        private readonly ITestOutputHelper output;
        public CallbackTimingTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        [Theory]
        [InlineData((ushort)0)]
        [InlineData((ushort)4)]
        public void NewPointsFirstCallback(ushort delay)
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo { Shape = new HkBoxShape(new Vector3(5f, 0.5f, 5f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f) }));
            var shape = new HkSphereShape(0.5f);
            var info = new HkRigidBodyCinfo { Shape = shape, MotionType = HkMotionType.Dynamic, Position = new Vector3(0f, 1f, 0f), ContactPointCallbackDelay = delay };
            info.ComputeShapeMass(shape, 10f);
            var ball = new HkRigidBody(info);
            world.AddRigidBody(ball);
            ball.ContactPointCallbackEnabled = true;
            ball.CallbackLimit = 0;
            int frame = 0, firstCallback = -1, firstTouch = -1;
            ball.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                if (firstCallback < 0)
                    firstCallback = frame;
            };
            ball.ContactSoundCallbackEnabled = true;
            for (frame = 0; frame < 120 && firstCallback < 0; frame++)
            {
                Havok.StepWorld(world, false);
                if (firstTouch < 0 && ball.Position.Y < 0.5f + 0.06f)
                    firstTouch = frame;
            }
            output.WriteLine($"delay {delay}: touch about frame {firstTouch}, first callback frame {firstCallback}");
            Assert.True(firstCallback >= 0);
        }
    }
}
