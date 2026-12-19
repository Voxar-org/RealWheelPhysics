using System;
using System.Reflection;
using System.Runtime.InteropServices;
using Havok;
using VRage.Library.Threading;
using VRageMath;
using Xunit;
using Xunit.Abstractions;

// One Havok, started once, used from one thread at a time
[assembly: Xunit.CollectionBehavior(DisableTestParallelization = true)]

namespace RealWheelPhysicsTests
{
    [AttributeUsage(AttributeTargets.Assembly)]
    public sealed class GameBin64Attribute : Attribute
    {
        public string Path { get; }
        public GameBin64Attribute(string path) { Path = path; }
    }

    // Havok runs single threaded in these tests, so the shape lock passes straight through.
    internal sealed class PassThroughLock : ISharedCriticalSection
    {
        public SharedCriticalSection_UniqueLock EnterUnique() => new SharedCriticalSection_UniqueLock(this);
        public SharedCriticalSection_SharedLock EnterShared() => new SharedCriticalSection_SharedLock(this);
        public void LeaveUnique_Internal() { }
        public void LeaveShared_Internal() { }
        public void Dispose() { }
    }

    internal static class Havok
    {
        private static bool started;
        private static readonly object StartLock = new object();

        [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool SetDllDirectory(string path);

        // as MySandboxGame starts it: HkBaseSystem.Init(16 MB solver memory, log, no deep profiling, shape lock)
        public static void Start()
        {
            lock (StartLock)
                StartOnce();
        }

        private static void StartOnce()
        {
            if (started)
                return;
            string bin64 = typeof(Havok).Assembly.GetCustomAttribute<GameBin64Attribute>().Path;
            SetDllDirectory(bin64);
            // HavokWrapper's own dependencies (System.Memory ...) come from the game, as when the game runs
            AppDomain.CurrentDomain.AssemblyResolve += (sender, args) =>
            {
                string file = System.IO.Path.Combine(bin64, new AssemblyName(args.Name).Name + ".dll");
                return System.IO.File.Exists(file) ? Assembly.LoadFrom(file) : null;
            };
            HkBaseSystem.Init(16777216, null, false, new PassThroughLock());
            HkCylinderShape.SetNumberOfVirtualSideSegments(32); // MyPhysics, at the game's physics start
            started = true;
        }

        // the game's world settings (MyPhysics.CreateWorldCInfo), single threaded
        // the game's multithreaded Havok (MyPhysics: ENABLE_HAVOK_MULTITHREADING and ENABLE_HAVOK_PARALLEL_SCHEDULING)
        private static HkJobThreadPool threadPool;
        private static HkJobQueue jobQueue;

        // flat ground built like voxel ground (MyVoxelPhysicsBody.CreateShape): triangles of 1 m, no welding unless asked,
        // the game's physics convex radius (MyPerGameSettings.PhysicsConvexRadius); its top at 0, x centred, along +Z from -20
        public static unsafe HkShape GroundMesh(int width, int length, HkWeldingType welding = HkWeldingType.None)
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
                return new HkBvCompressedMeshShape(v, vertices.Length, i, indices.Length, m, materials.Length, welding, 0.05f);
        }

        public static HkWorld CreateWorld(int microsteps = 2, bool multithreaded = false)
        {
            var info = HkWorld.CInfo.Create();
            info.Gravity = new Vector3(0f, -Gravity, 0f);
            info.BroadPhaseWorldAabb = new BoundingBox(new Vector3(-500f), new Vector3(500f));
            info.ContactPointGeneration = HkWorld.ContactPointGeneration.CONTACT_POINT_REJECT_DUBIOUS;
            info.SolverTau = 0.6f;
            info.SolverDamp = 1f;
            info.SolverIterations = 8;
            info.SimulationType = multithreaded ? HkWorld.SimulationType.SIMULATION_TYPE_MULTITHREADED : HkWorld.SimulationType.SIMULATION_TYPE_CONTINUOUS;
            info.BroadPhaseNumMarkers = 0;
            info.BroadPhaseBorderBehaviour = HkWorld.BroadPhaseBorderBehaviour.BROADPHASE_BORDER_REMOVE_ENTITY;
            info.CollisionTolerance = 0.1f;
            info.FireCollisionCallbacks = true;
            info.ContactRestingVelocity = 3.40282E+38f; // MyPhysics.RestingVelocity: float.MaxValue, BallFriendlyPhysics is false
            info.ExpectedMinPsiDeltaTime = Step;
            info.SolverMicrosteps = microsteps;
            info.MinDesiredIslandSize = 2u;
            var world = new HkWorld(ref info);
            world.MarkForWrite();
            if (multithreaded)
            {
                if (threadPool == null)
                {
                    threadPool = new HkJobThreadPool();
                    jobQueue = new HkJobQueue(threadPool.ThreadCount + 1);
                }
                world.InitMultithreading(threadPool, jobQueue);
            }
            return world;
        }

        // one step as the game takes it (MyPhysics.StepWorldsParallel for a multithreaded world)
        public static void StepWorld(HkWorld world, bool multithreaded)
        {
            if (!multithreaded)
            {
                world.StepSimulation(Step, false);
                return;
            }
            using (HkAccessControl.PushState(HkAccessControl.AccessState.SharedRead))
            {
                jobQueue.WaitPolicy = HkJobQueue.WaitPolicyT.WAIT_INDEFINITELY;
                threadPool.ExecuteJobQueue(jobQueue);
                world.ExecutePendingCriticalOperations();
                world.UnmarkForWrite();
                world.InitMtStep(jobQueue, Step);
                jobQueue.WaitPolicy = HkJobQueue.WaitPolicyT.WAIT_UNTIL_ALL_WORK_COMPLETE;
                jobQueue.ProcessAllJobs();
                threadPool.WaitForCompletion();
                world.FinishMtStep(jobQueue, threadPool);
                world.MarkForWrite();
            }
        }

        public const float Gravity = 9.8f;
        public const float Step = 1f / 60f;
    }

    public class HavokFrictionTests
    {
        private readonly ITestOutputHelper output;
        public HavokFrictionTests(ITestOutputHelper output) { this.output = output; Havok.Start(); }

        private static HkRigidBody AddGround(HkWorld world)
        {
            var info = new HkRigidBodyCinfo
            {
                Shape = new HkBoxShape(new Vector3(200f, 0.5f, 200f)),
                MotionType = HkMotionType.Fixed,
                Position = new Vector3(0f, -0.5f, 0f),
                Friction = 1f,
            };
            var ground = new HkRigidBody(info);
            world.AddRigidBody(ground);
            return ground;
        }

        private static HkRigidBody AddBody(HkWorld world, HkShape shape, float height, float mass)
        {
            var info = new HkRigidBodyCinfo
            {
                Shape = shape,
                MotionType = HkMotionType.Dynamic,
                QualityType = HkCollidableQualityType.Moving,
                Position = new Vector3(0f, height, 0f),
                Friction = 1f,
                Restitution = 0f,
                LinearDamping = 0f,
                AngularDamping = 0f,
            };
            info.ComputeShapeMass(shape, mass);
            var body = new HkRigidBody(info);
            world.AddRigidBody(body);
            return body;
        }

        // as the plugin does: from every contact callback, set the friction of every point of the pair
        private static void SetEveryPoint(HkRigidBody body, float friction)
        {
            body.ContactPointCallbackEnabled = true;
            body.ContactPointCallback += (ref HkContactPointEvent e) =>
            {
                var pair = e.Base;
                for (int i = 0; i < pair.NrContactPoints; i++)
                {
                    var point = pair.GetContactPointPropertiesAt(i); // a handle to the native point
                    point.Friction = friction;
                }
            };
        }

        // Settle the body on the ground, give it a sliding speed along `direction`, and measure its deceleration
        // over a quarter second: Coulomb friction decelerates a sliding body at mu x g, at mu = 1 by 2.45 m/s of the 5.
        private float SlidingFriction(HkWorld world, HkRigidBody body, Vector3 direction)
        {
            for (int i = 0; i < 60; i++)
                world.StepSimulation(Havok.Step, false);
            body.LinearVelocity = direction * 5f;
            body.AngularVelocity = Vector3.Zero;
            world.StepSimulation(Havok.Step, false);
            float v0 = Vector3.Dot(body.LinearVelocity, direction);
            const int steps = 15;
            for (int i = 0; i < steps; i++)
                world.StepSimulation(Havok.Step, false);
            float v1 = Vector3.Dot(body.LinearVelocity, direction);
            float mu = (v0 - v1) / (steps * Havok.Step) / Havok.Gravity;
            output.WriteLine($"v0 {v0:F3} v1 {v1:F3} mu {mu:F3} spin {body.AngularVelocity}");
            return mu;
        }

        // a 0.75 m wheel, 0.5 m wide, standing with its axle along X like a rover's wheel, convex radius as SE cylinders
        private static HkShape Wheel() =>
            new HkCylinderShape(new Vector3(-0.25f, 0f, 0f), new Vector3(0.25f, 0f, 0f), 0.75f, 0.05f);

        // On a rover the suspension holds the wheel upright; a free wheel sliding along its axle tips over once the
        // friction passes half its width over its height (0.33). With (almost) no inverse inertia the solver itself
        // knows it cannot turn, so all of the friction impulse goes into the slide that is measured. (Clamping its
        // angular velocity instead throws away the turning share of the impulse after the solve and under-reads mu.)
        private static HkRigidBody AddUprightWheel(HkWorld world, bool gameCallbackLimit = true)
        {
            var wheel = AddBody(world, Wheel(), 0.76f, 355f);
            var noTurning = Matrix.Identity * 1e-9f;
            noTurning.M44 = 1f;
            wheel.InverseInertiaTensor = noTurning;
            if (gameCallbackLimit)
                wheel.CallbackLimit = 2; // MyWheel.OnAddedToScene
            return wheel;
        }

        // Havok slides a body with the friction set on its contact points (Coulomb: deceleration mu x g)
        [Theory]
        [InlineData(1f)]
        [InlineData(0.15f)]
        public void BoxSlidesWithTheFrictionSetOnItsContactPoints(float friction)
        {
            var world = Havok.CreateWorld();
            AddGround(world);
            // a flat slab: a cube sliding at friction 1 is at its tipping limit and rocks
            var box = AddBody(world, new HkBoxShape(new Vector3(1f, 0.1f, 1f)), 0.11f, 1000f);
            SetEveryPoint(box, friction);
            Assert.InRange(SlidingFriction(world, box, Vector3.UnitZ), friction * 0.95f, friction * 1.05f);
        }

        private float SlideUprightWheel(bool gameCallbackLimit, bool withModifier)
        {
            var world = Havok.CreateWorld();
            AddGround(world);
            var wheel = AddUprightWheel(world, gameCallbackLimit);
            // MyMotorSuspension.CreateConstraint: MyPhysicsConfig.WheelSoftnessRatio and WheelSoftnessVelocity
            var modifier = withModifier ? HkWheelResponseModifierUtil.Create(wheel, () => 1f, () => 1f / 60f) : null;
            SetEveryPoint(wheel, 1f);
            float mu = SlidingFriction(world, wheel, Vector3.UnitX);
            GC.KeepAlive(modifier);
            return mu;
        }

        // Measured 2026-12-18 (game build 01_211_019): a wheel sliding along its axle on flat ground gets 0.933 of the
        // friction set on its contact point, against 1.013 for a flat slab.
        [Fact]
        public void WheelSlidesWith93PercentOfTheFrictionSetOnItsContactPoint() =>
            Assert.InRange(SlideUprightWheel(gameCallbackLimit: true, withModifier: false), 0.92f, 0.945f);

        // MyWheel's callback limit of 2 changes nothing on flat ground: the wheel touches it with one point.
        [Fact]
        public void CallbackLimitDoesNotChangeTheWheelsFriction() =>
            Assert.Equal(SlideUprightWheel(gameCallbackLimit: false, withModifier: false), SlideUprightWheel(gameCallbackLimit: true, withModifier: false), 3);

        // The wheel response modifier every suspension puts on its wheel does not change the wheel's friction.
        [Fact]
        public void WheelResponseModifierDoesNotChangeTheWheelsFriction() =>
            Assert.Equal(SlideUprightWheel(gameCallbackLimit: true, withModifier: false), SlideUprightWheel(gameCallbackLimit: true, withModifier: true), 2);
    }
}
