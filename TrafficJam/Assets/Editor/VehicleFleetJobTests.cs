#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class VehicleFleetJobTests
{
    [Test]
    public void ShortRoutesAndSharedWalksStayWithinChunkBudgets()
    {
        var route = TypeManager.GetTypeInfo(TypeManager.GetTypeIndex<RouteLane>());
        int laneChange = TypeManager.GetTypeInfo(TypeManager.GetTypeIndex<VehicleLaneChange>()).SizeInChunk;
        int steps = TypeManager.GetTypeInfo(TypeManager.GetTypeIndex<WalkStep>()).SizeInChunk;
        int passenger = TypeManager.GetTypeInfo(TypeManager.GetTypeIndex<WalkPassenger>()).SizeInChunk;
        int owner = Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<Entity>();
        Assert.AreEqual(4, route.BufferCapacity);
        Assert.AreEqual(sizeof(int), route.ElementSize);
        // Previously every vehicle reserved six slots plus a lane change, and
        // every booked pedestrian held an owner and a private step buffer.
        int previousRoute = route.SizeInChunk + (6 - route.BufferCapacity) * route.ElementSize + laneChange;
        Assert.GreaterOrEqual(previousRoute - route.SizeInChunk, 16);
        Assert.GreaterOrEqual(owner + steps - passenger, 48);
        UnityEngine.Debug.Log($"TRAFFIC LAYOUT in-chunk bytes per single-lane car for route and lane change " +
            $"{previousRoute} -> {route.SizeInChunk}, per cached walker for booking and path " +
            $"{owner + steps} -> {passenger}. Excludes external buffers and chunk alignment.");
    }

    [Test]
    public void ParallelFleetHonorsGapsAndConsumesMotionOnce()
    {
        const int laneCount = 128, perLane = 32;
        const float dt = 0.1f;
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Roads, new RoadTile { SpeedLimitKph = 36 });
        var lanes = builder.Allocate(ref graph.Lanes, laneCount);
        var samples = builder.Allocate(ref graph.Samples, laneCount * 2);
        for (int i = 0; i < laneCount; i++)
        {
            lanes[i] = new RoadLane { FirstSample = i * 2, SampleCount = 2, Length = 500 };
            samples[i * 2] = new RoadSample { Position = new float3(8 * i, 0, 0) };
            samples[i * 2 + 1] = new RoadSample { Position = new float3(8 * i, 0, 500), Distance = 500 };
        }
        using var blob = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        using var world = new World("Fleet jobs");
        world.SetTime(new TimeData(dt, dt));
        var em = world.EntityManager;
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings), typeof(JunctionSignal));
        em.SetComponentData(network, new RoadNetwork { Graph = blob });
        em.SetComponentData(network, new TrafficSettings
        {
            CruiseSpeed = 10, Braking = 6, Acceleration = 4, MinGap = 2.5f, VehicleLength = 5,
            GreenSeconds = 7, YellowSeconds = 2, ClearanceSeconds = 1
        });
        var archetype = em.CreateArchetype(typeof(Car), typeof(VehicleSize), typeof(VehicleState),
            typeof(VehicleTrip), typeof(RouteLane), typeof(NeedsVehicleRoute), typeof(VehicleMotionLimit),
            typeof(VehicleMotion), typeof(LocalTransform));
        using var cars = em.CreateEntity(archetype, laneCount * perLane, Allocator.Temp);
        for (int i = 0; i < cars.Length; ++i)
        {
            int lane = i / perLane;
            // Exactly one follower per lane has no room to advance at the snapshot.
            float distance = i % perLane == 1 ? 7.5f : i % perLane * 15;
            em.SetComponentData(cars[i], new VehicleState { LaneId = lane, Distance = distance });
            em.SetComponentData(cars[i], new VehicleSize { Length = 5 });
            em.SetComponentData(cars[i], new VehicleTrip { Id = (uint)i + 1, StartLane = lane, DestinationLane = lane });
            em.SetComponentData(cars[i], LocalTransform.FromPosition(8 * lane, 0, distance));
        }

        var routing = world.CreateSystem<VehicleRoutingSystem>();
        var traffic = world.CreateSystem<VehicleTrafficSystem>();
        var movement = world.CreateSystem<KinematicMovementSystem>();
        var progress = world.CreateSystem<VehicleProgressSystem>();
        routing.Update(world.Unmanaged);
        traffic.Update(world.Unmanaged);
        movement.Update(world.Unmanaged);
        progress.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        for (int i = 0; i < cars.Length; ++i)
        {
            var car = cars[i];
            Assert.AreEqual(TripStatus.Driving, em.GetComponentData<VehicleTrip>(car).Status);
            float speed = em.GetComponentData<VehicleState>(car).Speed;
            Assert.AreEqual(i % perLane == 0 ? 0f : 0.4f, speed, 0.0001f);
            Assert.AreEqual(0, em.GetComponentData<VehicleMotion>(car).Advance);
            Assert.AreEqual(8 * (i / perLane), em.GetComponentData<LocalTransform>(car).Position.x);
        }

        // With no provider on the next tick, progress must not reuse an old proposal.
        progress.Update(world.Unmanaged);
        Assert.AreEqual(7.52f, em.GetComponentData<LocalTransform>(cars[1]).Position.z, 0.0001f);
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(cars[1]).Speed);
    }
}
#endif
