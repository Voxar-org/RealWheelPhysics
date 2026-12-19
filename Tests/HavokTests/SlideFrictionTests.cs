using RealWheelPhysics;
using VRageMath;
using Xunit;

namespace RealWheelPhysicsTests
{
    // SlideFriction: full grip up to 10 % slip, three quarters from 30 %, measured along the ground against at least 2 m/s
    public class SlideFrictionTests
    {
        [Theory]
        [InlineData(0f, 10f, 1f)]       // rolling
        [InlineData(1f, 10f, 1f)]       // 10 % slip: still full grip
        [InlineData(2f, 10f, 0.875f)]   // 20 %: half way
        [InlineData(3f, 10f, 0.75f)]    // 30 %: sliding
        [InlineData(20f, 10f, 0.75f)]   // spinning hard
        [InlineData(0.2f, 0f, 1f)]      // starting off: 0.2 m/s against 2
        [InlineData(0.4f, 0.5f, 0.875f)] // nearly still, spinning: 20 % of the 2 m/s floor
        public void Share(float slip, float speed, float share) => Assert.Equal(share, SlideFriction.Share(slip, speed), 3);

        // a wheel rolling at 10 m/s, its surface still at the ground: no slip
        [Fact]
        public void RollingKeepsItsGrip() =>
            Assert.Equal(1f, SlideFriction.Share(Vector3.Zero, Vector3.Zero, new Vector3(0f, 0f, 10f), Vector3.UnitY), 3);

        // the same wheel sliding sideways at 5 m/s (a drift): sliding
        [Fact]
        public void SlidingSidewaysSlides() =>
            Assert.Equal(0.75f, SlideFriction.Share(new Vector3(5f, 0f, 0f), Vector3.Zero, new Vector3(5f, 0f, 10f), Vector3.UnitY), 3);

        // the surface pressing into the ground (along its normal) is no slip
        [Fact]
        public void PressingIsNoSlip() =>
            Assert.Equal(1f, SlideFriction.Share(new Vector3(0f, -3f, 0f), Vector3.Zero, new Vector3(0f, 0f, 10f), Vector3.UnitY), 3);
    }
}
