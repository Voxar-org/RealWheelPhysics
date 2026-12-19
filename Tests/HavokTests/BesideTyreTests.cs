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
            var shape = WheelShape.TyreSphere(Radius, WheelShape.SphereCentre(AxleMin, AxleMax));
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

        // as the plugin: the contact point along the wheel's axle (its own Y), signed outward, against the tyre's face, and
        // its push on the wheel toward the suspension (straight up here: the wheel hangs under it)
        private static void SwitchOffBesideTyre(HkRigidBody wheel, ref HkContactPointEvent e, ref int switchedOff)
        {
            Matrix m = wheel.GetRigidBodyMatrix();
            Vector3 axle = m.Up;
            Vector3 point = e.ContactPoint.Position;
            float along = Vector3.Dot(point - m.Translation, axle);
            Vector3 centre = m.Translation + axle * WheelShape.SphereCentre(AxleMin, AxleMax);
            float carry = WheelShape.Carry(e.ContactPoint.Normal, point, centre, Vector3.UnitY, axle);
            if (WheelShape.BesideTyre(along, AxleMin, AxleMax, carry))
            {
                var properties = e.ContactProperties;
                properties.IsDisabled = true;
                switchedOff++;
            }
        }

        // Something on top of the sphere past the tyre's face (a character standing there) pushes the wheel down: switched
        // off, it falls through.
        [Fact]
        public void BoxOnTheOverhangFallsThrough()
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            int switchedOff = 0;
            var wheel = AddWheel(world, new Vector3(0f, Radius + BoxRounding, 0f));
            wheel.ContactPointCallback += (ref HkContactPointEvent e) => SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            // a 20 cm box standing like a character (it cannot tip, and grips). Its flat bottom meets the sphere at its inner
            // edge, 0.13 inside its centre (half its width and its rounding): at 0.57, past the tyre's face (0.497), where
            // the sphere leans 37 degrees (0.40 from its centre at 0.169). That contact pushes the wheel down, and less along
            // the axle than across it.
            var boxShape = new HkBoxShape(new Vector3(0.1f, 0.1f, 0.1f));
            var boxInfo = new HkRigidBodyCinfo
            {
                Shape = boxShape, MotionType = HkMotionType.Box_Inertia, QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0.70f, 1.6f, 0f), Friction = 2f,
            };
            boxInfo.ComputeShapeMass(boxShape, 80f);
            var box = new HkRigidBody(boxInfo);
            world.AddRigidBody(box);
            var upright = Matrix.Identity * 1e-9f;
            upright.M44 = 1f;
            box.InverseInertiaTensor = upright;
            for (int i = 0; i < 120; i++)
                Havok.StepWorld(world, false);
            output.WriteLine($"box {box.Position} wheel {wheel.Position} switched off {switchedOff}");
            Assert.True(box.Position.Y < 0.5f, $"the box rests at {box.Position.Y}");
            Assert.InRange(wheel.Position.Y, Radius + BoxRounding - 0.01f, Radius + BoxRounding + 0.01f);
        }

        // A character (callback delay 0, as MyCharacterProxy sets) stands on the tyre, where its contact stays, then walks
        // outward past the tyre's face: its lasting contact must be switched off there too, and it falls through.
        [Fact]
        public void BoxWalkingOffTheTyreFallsThrough()
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            int switchedOff = 0, lasting = 0;
            var wheel = AddWheel(world, new Vector3(0f, Radius + BoxRounding, 0f));
            HkRigidBody box = null;
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                if (box != null && (e.Base.GetRigidBody(0) == box || e.Base.GetRigidBody(1) == box) && !e.ContactProperties.IsNew)
                    lasting++;
                SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            };
            var boxShape = new HkBoxShape(new Vector3(0.1f, 0.1f, 0.1f));
            var boxInfo = new HkRigidBodyCinfo
            {
                Shape = boxShape, MotionType = HkMotionType.Box_Inertia, QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0.169f, 1.6f, 0f), Friction = 2f, ContactPointCallbackDelay = 0,
            };
            boxInfo.ComputeShapeMass(boxShape, 80f);
            box = new HkRigidBody(boxInfo);
            world.AddRigidBody(box);
            var upright = Matrix.Identity * 1e-9f;
            upright.M44 = 1f;
            box.InverseInertiaTensor = upright;
            for (int i = 0; i < 60; i++)
                Havok.StepWorld(world, false);
            int lastingBeforeRest = lasting;
            for (int i = 0; i < 60; i++)
                Havok.StepWorld(world, false);
            output.WriteLine($"resting: {lasting - lastingBeforeRest} lasting callbacks in 60 frames, box speed {box.LinearVelocity.Length()}");
            float standing = box.Position.Y;
            Assert.True(standing > 1.4f, $"the box should stand on the tyre, at {standing}");
            // walk outward at 1.5 m/s until its centre is 0.9 out, well past the face at 0.497
            for (int i = 0; i < 240 && box.Position.X < 0.9f; i++)
            {
                var v = box.LinearVelocity;
                box.LinearVelocity = new Vector3(1.5f, v.Y, 0f);
                Havok.StepWorld(world, false);
            }
            box.LinearVelocity = new Vector3(0f, box.LinearVelocity.Y, 0f);
            for (int i = 0; i < 60; i++)
                Havok.StepWorld(world, false);
            output.WriteLine($"box {box.Position} wheel {wheel.Position} switched off {switchedOff} lasting callbacks {lasting}");
            Assert.True(box.Position.Y < 0.5f, $"the box rests at {box.Position.Y}");
        }

        // The game's character controller (HkCharacterRigidBody, built as MyCharacterProxy builds the astronaut: capsule 1 m
        // wide, MyCharacter's sizes from MyObjectBuilder_CharacterDefinition's defaults, head 0.4, slope 70) stands on the
        // tyre, then walks outward past the tyre's face. Its contacts there are switched off, but the native step queries
        // its support again when it was supported the step before, and that query sees the whole sphere: it stays up.
        // CharacterSupportPatch sets it as unsupported before when its last support was beside the tyre: it falls.
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CharacterWalkingOffTheTyreFallsThrough(bool patched)
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            int switchedOff = 0, characterCalls = 0;
            var wheel = AddWheel(world, new Vector3(0f, Radius + BoxRounding, 0f));
            HkRigidBody characterBody = null;
            wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                if (characterBody != null && (e.Base.GetRigidBody(0) == characterBody || e.Base.GetRigidBody(1) == characterBody))
                    characterCalls++;
                SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            };
            // MyCharacter.InitCharacterPhysics: width 1, height 1.8 - 1 - (2 x 0.05 + 0.03), head 0.4 at height + 0.25
            const float width = 1f, height = 0.67f, convex = 0.05f;
            // MyCharacterProxy.CreateCharacterShape(height, width, height + 0.25, 0.4, 0, 0, -1.5 x convex)
            var shape = (HkShape)new HkListShape(new HkShape[]
            {
                new HkCapsuleShape(Vector3.Up * height / 2f, Vector3.Down * (height + 1.5f * convex) / 2f, width / 2f),
                new HkConvexTranslateShape(new HkSphereShape(0.4f), Vector3.Up * (height + 0.25f) / 2f, HkReferencePolicy.TakeOwnership),
            }, 2, HkReferencePolicy.TakeOwnership);
            var info = new HkCharacterRigidBodyCinfo
            {
                Shape = shape, CrouchShape = shape, Friction = 0f, MaxSlope = MathHelper.ToRadians(70f), Up = Vector3.UnitY, Mass = 100f,
                MaxLinearVelocity = 1000000f, MaxForce = 100000f, AllowedPenetrationDepth = 0.1f, JumpHeight = 0.8f,
                // the capsule's centre 0.9 above the feet; standing on the tyre's top at 1.39
                Position = new Vector3(0.169f, 2.5f, 0f),
            };
            var character = new HkCharacterRigidBody(info, 110f, null);
            characterBody = character.GetHitRigidBody();
            characterBody.ContactPointCallbackEnabled = true;
            characterBody.ContactPointCallbackDelay = 0;
            world.AddCharacterRigidBody(character);
            const float dt = 1f / 60f;
            void Step(float posY)
            {
                // as CharacterSupportPatch, before the step: the last support, on the wheel past its tyre's face
                if (patched && character.Supported && WheelShape.SupportBesideTyre(character.SupportNormal,
                        wheel.GetRigidBodyMatrix().Up, AxleMin, AxleMax, Radius))
                    character.SetPreviousSupportedState(false);
                character.Up = Vector3.UnitY;
                character.Forward = Vector3.UnitX;
                character.Gravity = new Vector3(0f, -9.81f, 0f);
                character.PosY = posY;
                character.Speed = 3f;
                character.StepSimulation(dt);
                Havok.StepWorld(world, false);
            }
            for (int i = 0; i < 120; i++)
                Step(0f);
            float standing = characterBody.Position.Y;
            output.WriteLine($"standing at {characterBody.Position} supported {character.Supported}");
            Assert.True(standing > 1.9f && character.Supported, $"the character should stand on the tyre, at {standing}");
            // walk outward (MyCharacter: PosY = the move indicator's Z, forward is -Z) until the capsule's centre is 0.9 out
            for (int i = 0; i < 240 && characterBody.Position.X < 0.9f; i++)
                Step(-1f);
            float walkedTo = characterBody.Position.X;
            for (int i = 0; i < 60; i++)
                Step(0f);
            output.WriteLine($"walked to {walkedTo}, now {characterBody.Position} supported {character.Supported} normal {character.SupportNormal} switched off {switchedOff} character callbacks {characterCalls}");
            Assert.True(walkedTo >= 0.9f, $"the character walked only to {walkedTo}");
            if (patched)
                Assert.True(characterBody.Position.Y < 1.3f, $"the character stays up at {characterBody.Position.Y}");
            else
                Assert.True(characterBody.Position.Y > 1.9f, $"without the patch the character should stay up, at {characterBody.Position.Y}");
        }

        // Ground rising outward at 40 degrees touches the sphere beyond the tyre's face at 0.497 (its centre 0.169 out, the
        // contact another 0.67 x sin 40 = 0.43): that contact carries the wheel and stays.
        [Fact]
        public void GroundRisingOutwardStillCarriesTheWheel()
        {
            var world = Havok.CreateWorld();
            float slope = MathHelper.ToRadians(40f);
            var rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, slope); // its top rises toward +X
            Vector3 normal = Vector3.Transform(Vector3.UnitY, rotation);
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Rotation = rotation,
                Position = -normal * 0.5f, Friction = 1f,
            }));
            int switchedOff = 0;
            // the sphere's centre (0.169 out along the axle, world +X) placed on the slope
            Vector3 centreOffset = Vector3.UnitX * WheelShape.SphereCentre(AxleMin, AxleMax);
            var wheel = AddWheel(world, normal * (Radius + BoxRounding + 0.02f) - centreOffset);
            wheel.ContactPointCallback += (ref HkContactPointEvent e) => SwitchOffBesideTyre(wheel, ref e, ref switchedOff);
            float lowest = float.MaxValue;
            for (int i = 0; i < 60; i++)
            {
                Havok.StepWorld(world, false);
                Matrix m = wheel.GetRigidBodyMatrix();
                Vector3 centre = m.Translation + m.Up * WheelShape.SphereCentre(AxleMin, AxleMax);
                lowest = System.Math.Min(lowest, Vector3.Dot(centre, normal));
            }
            output.WriteLine($"lowest centre over the slope {lowest} switched off {switchedOff}");
            Assert.True(lowest > Radius + BoxRounding - 0.02f, $"sank to {lowest}");
        }

        // on either side: past the outer face (+1) or the inner one (-1)
        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void WallBesideTheTyreDoesNotTouchIt(int side)
        {
            var world = Havok.CreateWorld();
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(50f, 0.5f, 50f)), MotionType = HkMotionType.Fixed, Position = new Vector3(0f, -0.5f, 0f),
            }));
            // a wall 0.2 m past the tyre's face, inside the sphere's reach (its centre at 0.169, radius 0.67: 0.839 out,
            // -0.501 in)
            float wallFace = side > 0 ? AxleMax + 0.2f : AxleMin - 0.2f;
            world.AddRigidBody(new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(0.5f, 2f, 5f)), MotionType = HkMotionType.Fixed, Position = new Vector3(wallFace + side * 0.5f, 2f, 0f),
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
