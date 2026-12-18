using RealWheelPhysics;
using VRageMath;
using Xunit;

namespace RealWheelPhysicsTests
{
    // Traction.Push on its own, without Havok.
    public class PushTests
    {
        private const float Radius = 0.71f, Inertia = 133f, Held = 630f, Drive = 1920f, Damping = 0.1f, Step = 1f / 60f;

        // The wheel's own angular damping slows its spin between frames; that is not the ground pushing, so the next
        // push is still the whole grip (the drive here is more than the tyre holds).
        [Fact]
        public void SpinLostToDampingIsNotTakenForHavoksPush()
        {
            var grip = new Traction.Grip();
            Vector3 axle = Vector3.Right, normal = Vector3.Up, velocity = new Vector3(0f, 0f, 30f); // spin about +X rolls along +Z (Traction.Push)
            Vector3 spin = axle * (30f / Radius);
            Traction.Push(grip, 1, axle * Drive, normal, Radius, Held, Inertia, Damping, velocity, spin, out _, out _, out _);
            float after = grip.SpinAfter * (1f - Damping * Step); // only the damping acted in the step
            Traction.Push(grip, 2, axle * Drive, normal, Radius, Held, Inertia, Damping, velocity, axle * after,
                out Vector3 linear, out _, out _);
            Assert.Equal(Held, linear.Length(), 2);
        }
    }
}
