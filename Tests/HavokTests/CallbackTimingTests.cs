using Havok;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // A new contact point calls back on its first frame whatever the body's callback delay (the plugin gives wheels 4,
    // Traction.CallbackDelay): a point switched off in its callback (Patches) never pushes.
    public class CallbackTimingTests
    {
        private readonly ITestOutputHelper output;
        public CallbackTimingTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        // the frame of a falling ball's first contact callback
        private static int FirstCallback(ushort delay)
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
            int frame = 0, first = -1;
            ball.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                if (first < 0)
                    first = frame;
            };
            for (frame = 0; frame < 120 && first < 0; frame++)
                Havok.StepWorld(world, false);
            return first;
        }

        [Fact]
        public void NewPointCallsBackAtOnce()
        {
            int immediate = FirstCallback(0), delayed = FirstCallback(4);
            output.WriteLine($"first callback: delay 0 frame {immediate}, delay 4 frame {delayed}");
            Assert.True(immediate >= 0);
            Assert.Equal(immediate, delayed);
        }
    }
}
