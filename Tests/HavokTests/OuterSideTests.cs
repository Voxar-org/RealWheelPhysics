using RealWheelPhysics;
using VRageMath;
using Xunit;

namespace RealWheelPhysicsTests
{
    // WheelShape.FromOuterSide: terrain meets the tyre's body only when it pushes the wheel in from its outer side.
    public class OuterSideTests
    {
        private static readonly Vector3 Centre = Vector3.Zero, Outward = Vector3.UnitX;

        [Theory]
        // a bank beside the outer face: the point out along the axle, either normal sign
        [InlineData(0.5f, 0f, 1f, 0f, true)]
        [InlineData(0.5f, 0f, -1f, 0f, true)]
        // on the inner face
        [InlineData(-0.5f, 0f, 1f, 0f, false)]
        // under the tyre
        [InlineData(0f, -0.6f, 0f, 1f, false)]
        // the outer rim, pushed from below and the side at 60 degrees from the axle
        [InlineData(0.4f, -0.4f, 0.5f, -0.866f, false)]
        public void OnlyFromTheOuterSide(float px, float py, float nx, float ny, bool outer) =>
            Assert.Equal(outer, WheelShape.FromOuterSide(new Vector3(nx, ny, 0f), new Vector3(px, py, 0f), Centre, Outward));
    }
}
