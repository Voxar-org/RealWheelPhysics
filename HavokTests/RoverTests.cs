using System;
using System.Collections.Generic;
using Havok;
using VRageMath;
using WheelFriction;
using Xunit;
using Xunit.Abstractions;

namespace WheelFrictionTests
{
    // A whole Wallaroo as the game builds it, with the values read from one in game: the chassis body, four 355 kg wheel
    // bodies on the game's wheel constraint (MyMotorSuspension.CreateConstraint / FillConstraintData), the wheel response
    // modifier, restitution 0.5, and the plugin's friction and drive. Grid local axes: X across (wheels' axles point
    // out), Y up (the suspension axis), Z along.
    public class RoverTests
    {
        private readonly ITestOutputHelper output;
        public RoverTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private const float ChassisMass = 14495.6f;
        private static readonly Vector3 ChassisInverseInertia = new Vector3(2.0010692e-05f, 1.9841822e-05f, 6.0172810e-05f);
        private static readonly Vector3 ChassisCom = new Vector3(0.0119f, 2.1409f, 1.4297f);
        private const float WheelMass = 355f;
        private static readonly Vector3 WheelInverseInertia = new Vector3(0.013521126f, 0.007511737f, 0.013521126f);
        private static readonly Vector3 WheelCom = new Vector3(0.5f, 0f, 0.5f);            // the wheel block's centre, its model origin
        private static readonly Vector3 WheelPivot = new Vector3(0.5f, -0.34791243f, 0.5f); // MyMotorRotor.WheelDummy
        private const float PivotX = 0.8170465f, PivotY = 1.51f - 0.32f;                    // DummyPosition + Forward x Height
        private static readonly float[] PivotZ = { 3.5f, -0.5f };
        private const float Strength = 0.0049f, Damping = 0.7f, MaxTravel = 0.58f, AxleFriction = 2000f;
        private const float SphereRadius = 0.67f;
        private const float TyreRadius = 0.7602f, TyreAxleMin = -0.159f, TyreAxleMax = 0.497f;
        private const float Drive = 1920f * 0.3f;                                           // PropulsionForce x this rover's Power

        private sealed class Result { public float MaxChassisUp, MaxChassisRise, MaxWheelRise, Speed; }

        private Result Run(bool doughnut, float friction, float speed, bool drive, int seconds = 4)
        {
            var world = Havok.CreateWorld();
            var ground = new HkRigidBody(new HkRigidBodyCinfo
            {
                Shape = GroundMesh(60, 700),
                MotionType = HkMotionType.Fixed,
                Position = Vector3.Zero,
                Friction = friction,
            });
            world.AddRigidBody(ground);

            // the chassis: a box well above the wheels for a shape, the measured mass, inertia and centre of mass
            var chassisShape = new HkConvexTranslateShape(new HkBoxShape(new Vector3(1.2f, 0.4f, 3f)), new Vector3(0f, 2.8f, 1.5f), HkReferencePolicy.TakeOwnership);
            float rideHeight = (doughnut ? TyreRadius : SphereRadius) + 0.4f;                // wheel centre over the ground, settled below
            Vector3 origin = new Vector3(0f, rideHeight - PivotY + 0.3f, 0f);                // grid origin: pivots 0.3 above the wheel centres
            var chassisInfo = new HkRigidBodyCinfo
            {
                Shape = chassisShape,
                MotionType = HkMotionType.Box_Inertia,
                QualityType = HkCollidableQualityType.Moving,
                Position = origin,
                Mass = ChassisMass,
                CenterOfMass = ChassisCom,
                Friction = friction,
                LinearDamping = 0f,
                AngularDamping = 0.1f,
            };
            var chassis = new HkRigidBody(chassisInfo);
            world.AddRigidBody(chassis);
            chassis.InverseInertiaTensor = Diagonal(ChassisInverseInertia);

            var wheels = new List<HkRigidBody>();
            var grips = new List<Traction.Grip>();
            var signs = new List<float>();
            var modifiers = new List<object>();
            foreach (float side in new[] { -1f, 1f })
                foreach (float z in PivotZ)
                {
                    // the wheel grid: its Y (the axle) points out of the vehicle
                    Vector3 axle = new Vector3(side, 0f, 0f);
                    Quaternion rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, side < 0 ? MathHelper.PiOver2 : -MathHelper.PiOver2);
                    Vector3 pivotB = new Vector3(side * PivotX, PivotY, z);
                    Vector3 wheelOrigin = origin + pivotB - Vector3.Transform(WheelPivot, rotation) - new Vector3(0f, 0.3f, 0f);
                    HkConvexShape tyre = doughnut ? (HkConvexShape)WheelShape.Doughnut(TyreRadius, TyreAxleMin, TyreAxleMax) : new HkSphereShape(SphereRadius);
                    var placed = new HkConvexTranslateShape(tyre, WheelCom, HkReferencePolicy.TakeOwnership);
                    var info = new HkRigidBodyCinfo
                    {
                        Shape = placed,
                        MotionType = HkMotionType.Box_Inertia,
                        QualityType = HkCollidableQualityType.Moving,
                        Position = wheelOrigin,
                        Rotation = rotation,
                        Mass = WheelMass,
                        CenterOfMass = WheelCom,
                        Friction = friction,
                        Restitution = 0.5f,          // MyMotorSuspension.CreateConstraint
                        LinearDamping = 0f,
                        AngularDamping = 0f,
                        ContactPointCallbackDelay = Traction.CallbackDelay,
                    };
                    var wheel = new HkRigidBody(info);
                    world.AddRigidBody(wheel);
                    wheel.InverseInertiaTensor = Diagonal(WheelInverseInertia);
                    wheel.MaxAngularVelocity = float.MaxValue;
                    wheel.CallbackLimit = 0;
                    modifiers.Add(HkWheelResponseModifierUtil.Create(wheel, () => 1f, () => 1f / 60f));

                    var data = new HkCustomWheelConstraintData();
                    Vector3 pivotA = WheelPivot, axleA = Vector3.UnitY, axleB = axle, suspension = Vector3.UnitY, steering = Vector3.UnitY;
                    data.SetInBodySpaceInternal(ref pivotA, ref pivotB, ref axleA, ref axleB, ref suspension, ref steering);
                    data.SetSteeringAngle(0f);
                    data.SetSuspensionDamping(Damping);
                    data.SetSuspensionStrength(Strength);
                    data.SuspensionMinLimit = 0f;
                    data.SuspensionMaxLimit = MaxTravel;
                    data.FrictionEnabled = !drive;   // MyMotorSuspension.UpdatePropulsion: off while driving
                    data.MaxFrictionTorque = AxleFriction;
                    world.AddConstraint(new HkConstraint(wheel, chassis, data));

                    var grip = new Traction.Grip();
                    ulong frameRef = 0;
                    wheel.ContactPointCallbackEnabled = true;
                    wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
                    {
                        var pair = e.Base;
                        for (int i = 0; i < pair.NrContactPoints; i++)
                        {
                            var point = pair.GetContactPointPropertiesAt(i);
                            point.Friction = friction;
                            if (point.IsNew) point.Restitution = 0.5f; // MyWheel.ContactPointCallback
                        }
                        Traction.AddContacts(grip, Frame, pair, ground);
                        var contact = e.ContactPoint;
                        Traction.AddContactPoint(grip, Frame, wheel.CenterOfMassWorld, contact.Position, contact.Normal, e.ContactProperties.ImpulseApplied);
                        frameRef++;
                    };
                    // drive forward (+Z): the sign that makes axle x up point along +Z
                    float sign = Vector3.Dot(Vector3.Cross(axle, Vector3.UnitY), Vector3.UnitZ) > 0f ? 1f : -1f;
                    wheels.Add(wheel); grips.Add(grip); signs.Add(sign);
                }

            Frame = 0;
            for (int i = 0; i < 120; i++)
            {
                Frame++; world.StepSimulation(Havok.Step, false); // settle
                if (i % 20 == 0) output.WriteLine($"  settle {i}: chassis y {chassis.CenterOfMassWorld.Y:F3} vy {chassis.LinearVelocity.Y:F2} wheel0 y {wheels[0].CenterOfMassWorld.Y:F3} wheel0 axle {Vector3.TransformNormal(Vector3.UnitY, wheels[0].GetRigidBodyMatrix())}");
            }
            if (speed > 0f)
            {
                chassis.LinearVelocity = Vector3.UnitZ * speed;
                foreach (var w in wheels)
                {
                    w.LinearVelocity = Vector3.UnitZ * speed;
                    var axleWorld = Vector3.TransformNormal(Vector3.UnitY, w.GetRigidBodyMatrix());
                    float s = Vector3.Dot(Vector3.Cross(axleWorld, Vector3.UnitY), Vector3.UnitZ) > 0f ? 1f : -1f;
                    w.AngularVelocity = axleWorld * (s * speed / (doughnut ? TyreRadius : SphereRadius));
                }
            }
            float baseChassis = Vector3.Dot(chassis.CenterOfMassWorld, Vector3.UnitY);
            var baseWheel = new float[wheels.Count];
            for (int k = 0; k < wheels.Count; k++) baseWheel[k] = wheels[k].CenterOfMassWorld.Y;
            var r = new Result();
            for (int n = 0; n < seconds * 60; n++)
            {
                Frame++;
                if (drive)
                    for (int k = 0; k < wheels.Count; k++)
                    {
                        var axleWorld = Vector3.TransformNormal(Vector3.UnitY, wheels[k].GetRigidBodyMatrix());
                        float s = Vector3.Dot(Vector3.Cross(axleWorld, Vector3.UnitY), Vector3.UnitZ) > 0f ? 1f : -1f;
                        Traction.Drive(grips[k], Frame, wheels[k], axleWorld * (s * Drive), 0.75f);
                    }
                world.StepSimulation(Havok.Step, false);
                r.MaxChassisUp = Math.Max(r.MaxChassisUp, chassis.LinearVelocity.Y);
                r.MaxChassisRise = Math.Max(r.MaxChassisRise, chassis.CenterOfMassWorld.Y - baseChassis);
                for (int k = 0; k < wheels.Count; k++) r.MaxWheelRise = Math.Max(r.MaxWheelRise, wheels[k].CenterOfMassWorld.Y - baseWheel[k]);
            }
            r.Speed = chassis.LinearVelocity.Z;
            GC.KeepAlive(modifiers);
            output.WriteLine($"{(doughnut ? "doughnut" : "sphere")} friction {friction} start {speed} drive {drive}: chassis up speed max {r.MaxChassisUp:F2} m/s, chassis rise max {r.MaxChassisRise:F3} m, wheel rise max {r.MaxWheelRise:F3} m, end speed {r.Speed:F1} m/s, settled chassis height {baseChassis:F3}");
            return r;
        }

        private static ulong Frame;

        private static Matrix Diagonal(Vector3 d)
        {
            var m = Matrix.Identity;
            m.M11 = d.X; m.M22 = d.Y; m.M33 = d.Z; m.M44 = 1f;
            return m;
        }

        // flat ground built like voxel ground: 1 m triangles, no welding, the game's convex radius; along +Z from -20
        private static unsafe HkShape GroundMesh(int width, int length)
        {
            var vertices = new Vector3[(width + 1) * (length + 1)];
            for (int z = 0; z <= length; z++)
                for (int x = 0; x <= width; x++)
                    vertices[z * (width + 1) + x] = new Vector3(x - width / 2, 0f, z - 20);
            var indices = new int[width * length * 6];
            int k = 0;
            for (int z = 0; z < length; z++)
                for (int x = 0; x < width; x++)
                {
                    int a = z * (width + 1) + x, b = a + 1, c = a + width + 1, d = c + 1;
                    indices[k++] = a; indices[k++] = c; indices[k++] = b;
                    indices[k++] = b; indices[k++] = c; indices[k++] = d;
                }
            var materials = new byte[width * length * 2];
            fixed (Vector3* v = vertices)
            fixed (int* i = indices)
            fixed (byte* m = materials)
                return new HkBvCompressedMeshShape(v, vertices.Length, i, indices.Length, m, materials.Length, HkWeldingType.None, 0.05f);
        }

        [Theory]
        [InlineData(false, 0.146f, 20f)]
        [InlineData(true, 0.146f, 20f)]
        [InlineData(false, 0.97f, 20f)]
        [InlineData(true, 0.97f, 20f)]
        public void Measure(bool doughnut, float friction, float speed) => Run(doughnut, friction, speed, drive: true);

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Standing(bool doughnut) => Run(doughnut, 0.97f, 0f, drive: false);
    }
}
