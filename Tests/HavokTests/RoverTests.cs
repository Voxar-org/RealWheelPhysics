using System;
using System.Collections.Generic;
using Havok;
using VRageMath;
using RealWheelPhysics;
using Xunit;
using Xunit.Abstractions;

namespace RealWheelPhysicsTests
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

        // the game's sphere; the plugin's: the game's moved to the tyre's centre (WheelShape); the plugin's sphere with the
        // tyre's body, contacts shared between them as the plugin does (Patches.SwitchedOff); a doughnut fitted to the tyre
        public enum Tyre { GameSphere, PluginSphere, PluginTyre, Doughnut }

        private Result Run(Tyre shape, float friction, bool drive, int seconds, int groundKind, float tow = 0f, int segments = 32, float restitution = 0.5f, bool towSideways = false)
        {
            HkCylinderShape.SetNumberOfVirtualSideSegments(segments);
            var world = Havok.CreateWorld();
            var ground = new HkRigidBody(new HkRigidBodyCinfo
            {
                // 0: unwelded triangles as voxels; 1: the same welded; 2: flat box
                Shape = groundKind == 2 ? (HkShape)new HkBoxShape(new Vector3(100f, 0.5f, 400f)) : Havok.GroundMesh(40, 520, groundKind == 1 ? HkWeldingType.Clockwise : HkWeldingType.None),
                MotionType = HkMotionType.Fixed,
                Position = groundKind == 2 ? new Vector3(0f, -0.5f, 300f) : Vector3.Zero,
                Friction = friction,
            });
            world.AddRigidBody(ground);

            // the chassis: a box well above the wheels for a shape, the measured mass, inertia and centre of mass
            var chassisShape = new HkConvexTranslateShape(new HkBoxShape(new Vector3(1.2f, 0.4f, 3f)), new Vector3(0f, 2.8f, 1.5f), HkReferencePolicy.TakeOwnership);
            float rideHeight = (shape == Tyre.Doughnut ? TyreRadius : SphereRadius) + 0.4f;                // wheel centre over the ground, settled below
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
                    float tyreCentre = (TyreAxleMin + TyreAxleMax) * 0.5f, halfWidth = (TyreAxleMax - TyreAxleMin) * 0.5f;
                    HkShape tyre = shape == Tyre.PluginSphere || shape == Tyre.PluginTyre ? WheelShape.TyreSphere(SphereRadius, WheelShape.SphereCentre(TyreAxleMin, TyreAxleMax))
                        : shape == Tyre.Doughnut ? (HkShape)new HkCylinderShape(new Vector3(0f, tyreCentre - 0.001f, 0f), new Vector3(0f, tyreCentre + 0.001f, 0f), TyreRadius - halfWidth, halfWidth)
                        : new HkSphereShape(SphereRadius);
                    HkShape placed = new HkConvexTranslateShape((HkConvexShape)tyre, WheelCom, HkReferencePolicy.TakeOwnership);
                    if (shape == Tyre.PluginTyre) // the sphere and the body in the plugin's order: a contact's shape key names it
                        placed = new HkListShape(new HkShape[] { placed,
                            new HkConvexTranslateShape((HkConvexShape)WheelShape.TyreBody(SphereRadius, TyreAxleMin, TyreAxleMax).Value, WheelCom, HkReferencePolicy.TakeOwnership) },
                            2, HkReferencePolicy.TakeOwnership);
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
                        Restitution = restitution,   // MyMotorSuspension.CreateConstraint: 0.5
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
                    data.DisableLimits(); // MyMotorSuspension.BreakingConstraintChanged, as the constraint is made
                    world.AddConstraint(new HkConstraint(wheel, chassis, data));

                    var grip = new Traction.Grip();
                    ulong frameRef = 0;
                    wheel.ContactPointCallbackEnabled = true;
                    wheel.ContactPointCallback += (ref HkContactPointEvent e) =>
                    {
                        if (shape == Tyre.PluginTyre)
                        {
                            LyingWheelTests.Switch(wheel, ref e, WheelCom, Vector3.TransformNormal(Vector3.UnitY, chassis.GetRigidBodyMatrix()), TyreAxleMin, TyreAxleMax);
                            bool onBody = (e.GetShapeKey(e.Base.GetRigidBody(0) == wheel ? 0 : 1) & WheelShape.ShapeKeyIndexMask) == WheelShape.BodyIndex;
                            if (e.ContactProperties.IsDisabled || onBody)
                                return; // no ground reading from the body (Patches)
                        }
                        else if (e.ContactProperties.IsDisabled)
                            return;
                        var pair = e.Base;
                        for (int i = 0; i < pair.NrContactPoints; i++)
                        {
                            var point = pair.GetContactPointPropertiesAt(i);
                            point.Friction = friction;
                            if (point.IsNew) point.Restitution = restitution; // MyWheel.ContactPointCallback: 0.5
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
            float baseChassis = Vector3.Dot(chassis.CenterOfMassWorld, Vector3.UnitY);
            var baseWheel = new float[wheels.Count];
            for (int k = 0; k < wheels.Count; k++) baseWheel[k] = wheels[k].CenterOfMassWorld.Y;
            var r = new Result();
            int logged = 0, noHeld = 0, noRadius = 0, noNormal = 0;
            for (int n = 0; n < seconds * 60; n++)
            {
                if (n % 60 == 0)
                {
                    output.WriteLine($"  t {n / 60}s speed {chassis.LinearVelocity.Z:F1} yaw {chassis.AngularVelocity.Y:F2} chassis y {chassis.CenterOfMassWorld.Y - baseChassis:F3} vy {chassis.LinearVelocity.Y:F2} pushed {Traction.Pushed} capped {Traction.Capped}");
                    for (int k = 0; k < (Verbose ? wheels.Count : 0); k++)
                    {
                        var ax = Vector3.TransformNormal(Vector3.UnitY, wheels[k].GetRigidBodyMatrix());
                        output.WriteLine($"    wheel {k} axle {ax.X:F2},{ax.Y:F2},{ax.Z:F2} v {wheels[k].LinearVelocity.Z:F2} spin {Vector3.Dot(wheels[k].AngularVelocity, ax):F2} held {Traction.Held(grips[k], Frame):F0} radius {Traction.Radius(grips[k]):F3} normal {Traction.Normal(grips[k], Frame)}");
                    }
                }
                Frame++;
                if (drive)
                    for (int k = 0; k < wheels.Count; k++)
                    {
                        var axleWorld = Vector3.TransformNormal(Vector3.UnitY, wheels[k].GetRigidBodyMatrix());
                        float s = Vector3.Dot(Vector3.Cross(axleWorld, Vector3.UnitY), Vector3.UnitZ) > 0f ? 1f : -1f;
                        if (float.IsNaN(Traction.Held(grips[k], Frame))) noHeld++;
                        else if (float.IsNaN(Traction.Radius(grips[k]))) noRadius++;
                        else if (!Traction.Normal(grips[k], Frame).HasValue) noNormal++;
                        Traction.Drive(grips[k], Frame, wheels[k], axleWorld * (s * Drive), 0.75f);
                    }
                if (tow > 0f)
                    chassis.ApplyLinearImpulse((towSideways ? Vector3.UnitX : Vector3.UnitZ) * ((ChassisMass + 4 * WheelMass) * tow * Havok.Step)); // pulled at tow m/s2
                world.StepSimulation(Havok.Step, false);
                r.MaxChassisUp = Math.Max(r.MaxChassisUp, chassis.LinearVelocity.Y);
                r.MaxChassisRise = Math.Max(r.MaxChassisRise, chassis.CenterOfMassWorld.Y - baseChassis);
                for (int k = 0; k < wheels.Count; k++)
                {
                    float rise = wheels[k].CenterOfMassWorld.Y - baseWheel[k];
                    if (rise > 0.03f && rise > r.MaxWheelRise + 0.01f && logged < 12)
                    {
                        logged++;
                        var ax = Vector3.TransformNormal(Vector3.UnitY, wheels[k].GetRigidBodyMatrix());
                        output.WriteLine($"  lift frame {n} wheel {k} rise {rise:F3} vy {wheels[k].LinearVelocity.Y:F2} speed {wheels[k].LinearVelocity.Z:F1} spin*r {Math.Abs(Vector3.Dot(wheels[k].AngularVelocity, ax)) * Traction.Radius(grips[k]):F1} held {Traction.Held(grips[k], Frame):F0} radius {Traction.Radius(grips[k]):F3} normal {Traction.Normal(grips[k], Frame)} axle {ax.X:F2},{ax.Y:F2},{ax.Z:F2}");
                    }
                    r.MaxWheelRise = Math.Max(r.MaxWheelRise, rise);
                }
            }
            r.Speed = chassis.LinearVelocity.Z;
            output.WriteLine($"no reading: held {noHeld} radius {noRadius} normal {noNormal}");
            GC.KeepAlive(modifiers);
            HkCylinderShape.SetNumberOfVirtualSideSegments(32); // the game's (MyPhysics)
            output.WriteLine($"{shape} restitution {restitution} tow {tow} ground {groundKind} segments {segments} friction {friction} drive {drive}: chassis up speed max {r.MaxChassisUp:F2} m/s, chassis rise max {r.MaxChassisRise:F3} m, wheel rise max {r.MaxWheelRise:F3} m, end speed {r.Speed:F1} m/s, settled chassis height {baseChassis:F3}");
            return r;
        }

        private static ulong Frame;
        private const bool Verbose = false;

        private static Matrix Diagonal(Vector3 d)
        {
            var m = Matrix.Identity;
            m.M11 = d.X; m.M22 = d.Y; m.M33 = d.Z; m.M44 = 1f;
            return m;
        }

        // Why not a doughnut: Havok rolls cylinders roughly. Towed over flat ground without drive, a rover on doughnut tyres
        // bobs its wheels on their suspension, at the game's 32 virtual side segments and at 4096
        [Theory]
        [InlineData(32)]
        [InlineData(4096)]
        public void DoughnutTyresBob(int segments) =>
            Assert.True(Run(Tyre.Doughnut, 0.97f, drive: false, seconds: 8, groundKind: 2, tow: 4f, segments: segments).MaxWheelRise > 0.05f);

        // The cause, from Havok.dll (FUN_18050c580, the cylinder's support function): a cylinder's rim is a ring of virtual
        // corners, and the point it touches the ground with carries the corner's number as its feature. Rolling, it
        // keeps touching new corners, so Havok keeps making new contact points, and the game's restitution of 0.5 bounces
        // the wheel on each new point. Without restitution the doughnut bobs far less (not none: the points stay new).
        [Fact]
        public void DoughnutBobsOnItsNewContactPoints()
        {
            float bouncy = Run(Tyre.Doughnut, 0.97f, drive: false, seconds: 8, groundKind: 2, tow: 4f, restitution: 0.5f).MaxWheelRise;
            float dead = Run(Tyre.Doughnut, 0.97f, drive: false, seconds: 8, groundKind: 2, tow: 4f, restitution: 0f).MaxWheelRise;
            Assert.True(dead < 0.5f * bouncy, $"restitution 0: {dead}, 0.5: {bouncy}");
        }

        // Spheres roll flat, the game's and the plugin's, on flat ground and on unwelded triangles
        [Theory]
        [InlineData(Tyre.GameSphere, 2)]
        [InlineData(Tyre.PluginSphere, 2)]
        [InlineData(Tyre.PluginTyre, 2)]
        [InlineData(Tyre.GameSphere, 0)]
        [InlineData(Tyre.PluginSphere, 0)]
        [InlineData(Tyre.PluginTyre, 0)]
        public void SpheresRollFlat(Tyre shape, int ground)
        {
            var r = Run(shape, 0.97f, drive: false, seconds: 8, groundKind: ground, tow: 4f);
            Assert.True(r.MaxChassisRise < 0.01f && r.MaxWheelRise < 0.02f, $"chassis {r.MaxChassisRise}, wheel {r.MaxWheelRise}");
        }

        // Driven by the plugin on the plugin's spheres over unwelded triangles it stays down, on rock and on ice, and gains
        // speed at what the ice allows
        [Theory]
        [InlineData(0.97f)]
        [InlineData(0.146f)]
        public void PluginSphereRoverDrivesFlat(float friction)
        {
            var r = Run(Tyre.PluginSphere, friction, drive: true, seconds: 5, groundKind: 0);
            Assert.True(r.MaxChassisRise < 0.02f && r.MaxWheelRise < 0.03f, $"chassis {r.MaxChassisRise}, wheel {r.MaxWheelRise}");
            if (friction < 0.5f)
                Assert.InRange(r.Speed, 0.8f * friction * Havok.Gravity * 5f, 1.1f * friction * Havok.Gravity * 5f);
        }
    
        // Slid sideways over unwelded triangles on ice, the rover rolls onto its wheels' sides: with the tyre's body the
        // ground moves from sphere to rim where both reach equally far, so it rides no higher than on the sphere alone
        [Theory]
        [InlineData(Tyre.PluginSphere)]
        [InlineData(Tyre.PluginTyre)]
        public void SlidSidewaysOnIce(Tyre shape)
        {
            var r = Run(shape, 0.146f, drive: false, seconds: 8, groundKind: 0, tow: 4f, towSideways: true);
            output.WriteLine($"{shape}: chassis rise {r.MaxChassisRise:F3} up {r.MaxChassisUp:F2} wheel rise {r.MaxWheelRise:F3}");
            Assert.True(r.MaxChassisUp < 0.5f, $"chassis up {r.MaxChassisUp}");
        }
    }
}
