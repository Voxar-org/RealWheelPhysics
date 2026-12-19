using RealWheelPhysics;
using VRageMath;
using Xunit;

namespace RealWheelPhysicsTests
{
    // A character stands on a wheel by its own support check (a shape query, not contacts), so switching contacts off
    // cannot drop it from the sphere past the tyre's faces. Its support normal on a sphere points from the sphere's centre
    // to where it touches: that point, along the axle, says whether it stands on the tyre or beside it.
    public class CharacterSupportTests
    {
        // the Wallaroo's tyre (BesideTyreTests): faces along the axle, the sphere's radius
        private const float AxleMin = -0.159f, AxleMax = 0.497f, Radius = 0.67f;

        private static bool Beside(Vector3 normal) => WheelShape.SupportBesideTyre(normal, Vector3.UnitX, AxleMin, AxleMax, Radius);

        [Fact]
        public void OnTopOfTheTyreStands() => Assert.False(Beside(Vector3.UnitY));

        [Fact]
        public void NearTheTyresEdgeStands() =>
            // 0.169 + 0.67 x sin 25 = 0.45, inside the face at 0.497
            Assert.False(Beside(Vector3.Normalize(new Vector3((float)System.Math.Sin(MathHelper.ToRadians(25f)), (float)System.Math.Cos(MathHelper.ToRadians(25f)), 0f))));

        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void OnTheSpherePastAFaceFalls(int side) =>
            // 0.169 +- 0.67 x sin 50 = 0.68 or -0.34, past either face
            Assert.True(Beside(Vector3.Normalize(new Vector3(side * (float)System.Math.Sin(MathHelper.ToRadians(50f)), (float)System.Math.Cos(MathHelper.ToRadians(50f)), 0f))));
    }
}
