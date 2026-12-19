#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;

public class TrafficOccupancyTests
{
    [Test]
    public void LongLaneKeepsExactBumperLimitsAcrossBinsAndLaneSeamsWithoutSignals()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Roads, new RoadTile { SpeedLimitKph = 36 });
        // A lane ID above 16 bits must not alias lane zero, even in the same distance bin.
        const int distantLane = 65536;
        var lanes = builder.Allocate(ref graph.Lanes, distantLane + 1);
        lanes[0] = new RoadLane { Length = 320, SuccessorCount = 1 };
        lanes[1] = new RoadLane { Length = 20, SpeedLimitKph = 18 };
        lanes[distantLane] = new RoadLane { Length = 320 };
        builder.Construct(ref graph.Successors, 1);
        using var blob = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        using var world = new World("Lane occupancy");
        var em = world.EntityManager;
        var traffic = world.CreateSystem<VehicleTrafficSystem>();
        var config = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings));
        em.SetComponentData(config, new RoadNetwork { Graph = blob });
        em.SetComponentData(config, new TrafficSettings
        {
            CruiseSpeed = 10f, Braking = 6f, MinGap = 2.5f, VehicleLength = 12f
        });

        Entity Car(uint id, float length, float distance, params int[] path)
        {
            var entity = em.CreateEntity(typeof(VehicleState), typeof(VehicleTrip), typeof(VehicleSize),
                typeof(RouteLane), typeof(VehicleMotionLimit));
            em.SetComponentData(entity, new VehicleTrip { Id = id, Status = TripStatus.Driving });
            em.SetComponentData(entity, new VehicleSize { Length = length });
            em.SetComponentData(entity, new VehicleState { LaneId = path[0], Distance = distance });
            var route = em.GetBuffer<RouteLane>(entity);
            foreach (int i in path) route.Add(new RouteLane { LaneId = i });
            return entity;
        }

        // Both followers have 14 m between centres. One crosses a spatial bin
        // and the other sees the rear of a truck on the next lane.
        var near = Car(1, 4, 30, 0, 1);
        var truck = Car(2, 12, 44, 0, 1);
        var seam = Car(3, 4, 314, 0, 1);
        var last = Car(4, 12, 8, 1);
        Car(5, 4, 32, distantLane); // An unrelated lane cannot constrain either follower.
        traffic.Update(world.Unmanaged);
        var nearLimit = em.GetComponentData<VehicleMotionLimit>(near);
        Assert.AreEqual(3.5f, nearLimit.MaxAdvance);
        Assert.AreEqual(VehicleRestriction.Leader, nearLimit.Decision.Restriction);
        Assert.AreEqual(truck.Index, nearLimit.Decision.BlockerEntityIndex);
        var seamLimit = em.GetComponentData<VehicleMotionLimit>(seam);
        Assert.AreEqual(3.5f, seamLimit.MaxAdvance);
        Assert.AreEqual(VehicleRestriction.Leader, seamLimit.Decision.Restriction);
        Assert.AreEqual(last.Index, seamLimit.Decision.BlockerEntityIndex);
        Assert.AreEqual(1, seamLimit.Decision.RestrictionLane);
        Assert.AreEqual(259.5f, em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance);
        Assert.AreEqual(10f, em.GetComponentData<VehicleMotionLimit>(truck).TargetSpeed, 0.001f);
        Assert.IsTrue(float.IsPositiveInfinity(em.GetComponentData<VehicleMotionLimit>(last).MaxAdvance));
        Assert.AreEqual(5f, em.GetComponentData<VehicleMotionLimit>(last).TargetSpeed, 0.001f);
    }
}
#endif
