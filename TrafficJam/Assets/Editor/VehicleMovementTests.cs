#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class VehicleMovementTests
{
    BlobAssetReference<RoadGraph> graph;
    NativeArray<RouteLane> route;
    VehicleState vehicle;
    VehicleTrip trip;
    LocalTransform pose;

    [SetUp]
    public void BuildThreeLanes()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var root = ref builder.ConstructRoot<RoadGraph>();
        var roads = builder.Allocate(ref root.Roads, 3);
        var lanes = builder.Allocate(ref root.Lanes, 3);
        var samples = builder.Allocate(ref root.Samples, 9);
        builder.Construct(ref root.Successors, 1, 2);
        route = new NativeArray<RouteLane>(3, Allocator.Persistent);
        for (int i = 0; i < 3; ++i)
        {
            // The middle tile drops from 10 m/s to 5 m/s.
            roads[i] = new RoadTile { SpeedLimitKph = (ushort)(i == 1 ? 18 : 36) };
            lanes[i] = new RoadLane
            {
                RoadIndex = i, Length = 10f, FirstSample = i * 3, SampleCount = 3,
                FirstSuccessor = i, SuccessorCount = (ushort)(i == 2 ? 0 : 1)
            };
            for (int j = 0; j < 3; ++j)
            {
                float d = j == 1 ? 3f : j * 5f;
                samples[i * 3 + j] = new RoadSample { Position = new float3(0, 0, i * 10 + d), Distance = d };
            }
            route[i] = new RouteLane { LaneId = i };
        }
        graph = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        trip = new VehicleTrip { Status = TripStatus.Driving, DestinationLane = 2 };
        vehicle = default;
        pose = LocalTransform.FromScale(1.5f);
    }

    [TearDown]
    public void Dispose()
    {
        graph.Dispose();
        route.Dispose();
    }

    void Step(float advance, float dt, float cap = float.PositiveInfinity)
    {
        // Deliberately bypass the kinematic provider to exercise the independent commit.
        var proposal = new VehicleMotion { Advance = advance, Speed = 10f };
        VehicleProgressSystem.Commit(ref graph.Value, route, ref vehicle, ref trip, ref pose, proposal, cap, dt);
    }

    [Test]
    public void LongStepCarriesDistanceAcrossLanesAndStopsAtFinalSample()
    {
        Step(24, 4);
        Assert.AreEqual(2, vehicle.RouteIndex);
        Assert.AreEqual(2, vehicle.LaneId);
        Assert.AreEqual(4f, vehicle.Distance);
        Assert.AreEqual(24f, pose.Position.z, 0.0001f);
        Assert.AreEqual(1.5f, pose.Scale);
        Step(100, 10);
        Assert.AreEqual(TripStatus.Arrived, trip.Status);
        Assert.AreEqual(0f, vehicle.Speed);
        Assert.AreEqual(30f, pose.Position.z);
        Assert.AreEqual(1f, math.forward(pose.Rotation).z, 0.0001f);
    }

    [Test]
    public void StopAtSeamWaitsForPermissionThenResumes()
    {
        Step(20, 2, 10);
        Assert.AreEqual(0, vehicle.LaneId);
        Assert.AreEqual(0f, vehicle.Speed);
        Step(10, 1, 0);
        Assert.AreEqual(10f, pose.Position.z);
        Step(2, 1);
        Assert.AreEqual(1, vehicle.LaneId);
        Assert.AreEqual(12f, pose.Position.z, 0.0001f);
    }

    [Test]
    public void EnteringSlowerLaneLimitsBothDistanceAndSpeed()
    {
        Step(200, 2, 50);
        Assert.AreEqual(1, vehicle.LaneId);
        Assert.AreEqual(5f, vehicle.Speed, 0.0001f);
        Assert.AreEqual(15f, pose.Position.z, 0.0001f);
    }

    [Test]
    public void DisconnectedRouteCannotTeleport()
    {
        route[1] = new RouteLane { LaneId = 2 };
        Step(20, 2);
        Assert.AreEqual(TripStatus.Unreachable, trip.Status);
        Assert.AreEqual(10f, pose.Position.z);
        Assert.AreEqual(0f, vehicle.Speed);
    }

    [Test]
    public void NonFiniteOrZeroTimeCannotAdvanceAcrossALaneSeam()
    {
        Step(8, float.NaN);
        Step(15, 0f);
        Assert.AreEqual(0f, vehicle.Distance);
        Assert.AreEqual(0f, vehicle.Speed);
        Assert.AreEqual(0, vehicle.RouteIndex);
    }

    [TestCase(0, 0, 1)]
    [TestCase(1, 0, 0)]
    [TestCase(-1, 0, 0)]
    [TestCase(0, 0, -1)]
    [TestCase(1, 1, 2)]
    public void TwoSampleHeadingsPreserveForwardAndDistance(int x, int y, int z)
    {
        Assert.AreEqual(24, Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<RoadLane>());
        var direction = math.normalize(new float3(x, y, z));
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var root = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref root.Lanes, new RoadLane { SampleCount = 2, Length = 10 });
        builder.Construct(ref root.Samples, new RoadSample(),
            new RoadSample { Position = direction * 10, Distance = 10 });
        using var road = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Temp);
        VehiclePose.Sample(ref road.Value, 0, 3, out var position, out var rotation);
        Assert.Less(math.distance(direction * 3, position), 1e-5f);
        Assert.Less(math.distance(direction, math.forward(rotation)), 1e-5f);
    }

    [Test]
    public void ProviderIntegratesAccelerationCruiseAndBraking()
    {
        var move = KinematicMovementSystem.Propose(0, 4, 2, 4, 3);
        Assert.AreEqual(4f, move.Speed);
        Assert.AreEqual(8f, move.Advance);
        var brake = KinematicMovementSystem.Propose(move.Speed, 0, 2, 4, 3);
        Assert.AreEqual(0f, brake.Speed);
        Assert.AreEqual(2f, brake.Advance);
    }
}
#endif
