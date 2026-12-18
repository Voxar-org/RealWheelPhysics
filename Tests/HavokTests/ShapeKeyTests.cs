using System.Collections.Generic;
using Havok;
using RealWheelPhysics;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
{
    // A wheel's two shapes go into its grid shape as one block's group (MyGridShape.AddShapesFromCollector). A contact's
    // shape key names which one it touched in its low bits (WheelShape.ShapeKeyIndexMask).
    public class ShapeKeyTests
    {
        private readonly ITestOutputHelper output;
        public ShapeKeyTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        [Fact]
        public void ShapeKeyNamesTheBlocksShape()
        {
            var world = Havok.CreateWorld();
            var grid = new HkGridShape(2.5f, HkReferencePolicy.None);
            // the block's group, as MyCubeBlockCollector.AddShapesCustom makes it: each shape placed in the block
            HkConvexTransformShape Placed(float x)
            {
                Vector3 at = new Vector3(x, 0f, 0f), scale = Vector3.One;
                Quaternion turn = Quaternion.Identity;
                return new HkConvexTransformShape(new HkBoxShape(new Vector3(0.4f, 0.4f, 0.4f)), ref at, ref turn, ref scale, HkReferencePolicy.None);
            }
            var first = Placed(-0.6f);
            var second = Placed(0.6f);
            grid.AddShapes(new HkShape[] { first, second }, new Vector3S(0, 0, 0), new Vector3S(0, 0, 0));
            var body = new HkRigidBody(new HkRigidBodyCinfo { Shape = grid, MotionType = HkMotionType.Fixed });
            world.AddRigidBody(body);
            body.ContactPointCallbackEnabled = true;
            body.CallbackLimit = 0;
            var seen = new List<(float x, uint index)>();
            body.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                int index = e.Base.BodyA == body ? 0 : 1;
                seen.Add((e.ContactPoint.Position.X, e.GetShapeKey(index) & WheelShape.ShapeKeyIndexMask));
            };
            foreach (float x in new[] { -0.6f, 0.6f })
            {
                var boxShape = new HkBoxShape(new Vector3(0.1f, 0.1f, 0.1f));
                var info = new HkRigidBodyCinfo { Shape = boxShape, MotionType = HkMotionType.Dynamic, Position = new Vector3(x, 0.8f, 0f) };
                info.ComputeShapeMass(boxShape, 10f);
                world.AddRigidBody(new HkRigidBody(info));
            }
            for (int i = 0; i < 60; i++)
                Havok.StepWorld(world, false);
            foreach (var s in seen)
                output.WriteLine($"x {s.x:F2} index {s.index}");
            Assert.Contains(seen, s => s.x < 0f);
            Assert.Contains(seen, s => s.x > 0f);
            Assert.All(seen, s => Assert.Equal(s.x < 0f ? (uint)WheelShape.SphereIndex : (uint)WheelShape.BodyIndex, s.index));
        }
    }
}
