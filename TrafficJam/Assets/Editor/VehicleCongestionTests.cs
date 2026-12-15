#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;

public class VehicleCongestionTests
{
    // Two legal movements from the same approach. The route via 2,4 saves one
    // second in free flow. Both movements have the same destination lane.
    static BlobAssetReference<RoadGraph> Fork(bool branch = true)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Roads,
            new RoadTile { SpeedLimitKph = 36, Type = RoadAuthoring.RoadType.Straight },
            new RoadTile { SpeedLimitKph = 36, Type = RoadAuthoring.RoadType.Intersection });
        builder.Construct(ref graph.Lanes,
            new RoadLane { Length = 20, FirstSuccessor = 0, SuccessorCount = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 1, SuccessorCount = (ushort)(branch ? 2 : 1) },
            new RoadLane { Length = 10, FirstSuccessor = 3, SuccessorCount = 1, RoadIndex = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 4, SuccessorCount = 1, RoadIndex = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 5, SuccessorCount = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 6, SuccessorCount = 1 },
            new RoadLane { Length = 20 });
        builder.Construct(ref graph.Successors, 1, 2, 3, 4, 5, 6, 6);
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
    }

    static void Check(DynamicBuffer<RouteLane> route, bool detour)
    {
        Assert.AreEqual(5, route.Length);
        Assert.AreEqual(0, route[0].LaneId);
        Assert.AreEqual(1, route[1].LaneId);
        Assert.AreEqual(detour ? 3 : 2, route[2].LaneId);
        Assert.AreEqual(detour ? 5 : 4, route[3].LaneId);
        Assert.AreEqual(6, route[4].LaneId);
    }

    [Test]
    public void ReplacingAnEqualSizeGraphEnablesAndResetsTheForecastImmediately()
    {
        using var single = Fork(false);
        using var fork = Fork();
        using var world = new World("Forecast snapshots");
        world.SetTime(new TimeData(0.01, 0.01f));
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleRoutingSystem>();
        var network = em.CreateEntity(typeof(RoadNetwork));
        var car = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState),
            typeof(NeedsVehicleRoute), typeof(RouteLane));
        var archetype = em.CreateArchetype(typeof(VehicleTrip), typeof(VehicleState));
        using var queue = em.CreateEntity(archetype, 384, Allocator.Temp);
        for (int i = 0; i < queue.Length; ++i)
        {
            em.SetComponentData(queue[i], new VehicleTrip { Status = TripStatus.Driving });
            em.SetComponentData(queue[i], new VehicleState
            {
                LaneId = i == 0 ? -1 : i == 1 ? 99 : 4, Speed = 3.5f
            });
        }
        void Request(BlobAssetReference<RoadGraph> roads, bool detour)
        {
            em.SetComponentData(network, new RoadNetwork { Graph = roads });
            em.SetComponentData(car, new VehicleTrip { DestinationLane = 6 });
            em.SetComponentEnabled<NeedsVehicleRoute>(car, true);
            system.Update(world.Unmanaged);
            em.CompleteAllTrackedJobs();
            Check(em.GetBuffer<RouteLane>(car), detour);
        }
        Request(single, false);
        Request(fork, true);
        Request(single, false);
        em.DestroyEntity(queue);
        Request(fork, false);
    }

    [Test]
    public void SwitchingRequiresBothAnAbsoluteAndRelativeTimeSaving()
    {
        using var graph = Fork();
        using var world = new World("Forecast margin");
        using var delay = new NativeArray<float>(7, Allocator.Temp);
        var em = world.EntityManager;
        var route = em.AddBuffer<RouteLane>(em.CreateEntity());
        var search = new VehicleRouteSearch(graph, delay);
        try
        {
            Assert.IsTrue(search.TryFind(0, 6, route));
            Check(route, false);
            var forecast = delay;
            forecast[4] = 3; // Two seconds saved falls on the no-switch boundary.
            Assert.IsFalse(search.TryImprove(1, 6, route));
            forecast[4] = 4;
            forecast[6] = 30; // A large shared delay makes the saving marginal.
            Assert.IsFalse(search.TryImprove(1, 6, route));
            Check(route, false);
            forecast[6] = 0;
            Assert.IsTrue(search.TryImprove(1, 6, route));
            Check(route, true);
            forecast[4] = 0;
            Assert.IsFalse(search.TryImprove(1, 6, route));
            Check(route, true);
        }
        finally { search.Dispose(); }
    }

    [Test]
    public void SlowQueueDivertsNewAndUncommittedTripsButPreservesProtectedMovements()
    {
        using var graph = Fork();
        using var world = new World("Congestion routing");
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleRoutingSystem>();
        world.SetTime(new TimeData(0.25, 0.25f));
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings), typeof(JunctionSignal));
        em.SetComponentData(network, new RoadNetwork { Graph = graph });
        em.SetComponentData(network, new TrafficSettings { Braking = 6f, MinGap = 2.5f });
        em.SetComponentData(network, new JunctionSignal
        {
            RoadIndex = 1, OccupantTripId = 5, SecondTripId = 9, RightOnRedTripId = 13
        });
        var archetype = em.CreateArchetype(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize),
            typeof(RouteLane), typeof(NeedsVehicleRoute));
        Entity Car(uint id, bool pending = false, float distance = 5f, float speed = 5f, byte loop = 0, float red = 0)
        {
            var entity = em.CreateEntity(archetype);
            em.SetComponentData(entity, new VehicleTrip
            {
                Id = id, StartLane = 0, DestinationLane = 6, ViaLoop = loop,
                Status = pending ? TripStatus.Pending : TripStatus.Driving
            });
            em.SetComponentData(entity, new VehicleSize { Length = 4f });
            if (pending) return entity;
            em.SetComponentData(entity, new VehicleState
            {
                LaneId = 1, RouteIndex = 1, Distance = distance, Speed = speed, RedStopTime = red
            });
            var route = em.GetBuffer<RouteLane>(entity);
            foreach (int lane in new[] { 0, 1, 2, 4, 6 }) route.Add(new RouteLane { LaneId = lane });
            em.SetComponentEnabled<NeedsVehicleRoute>(entity, false);
            return entity;
        }

        var first = Car(1);
        var second = Car(2);
        var pending = Car(3, pending: true);
        var changing = Car(41);
        em.AddComponentData(changing, new VehicleLaneChange { Remaining = 0.75f });
        var protectedCars = new[]
        {
            Car(5), Car(9), Car(13), Car(17, loop: 1), Car(21, speed: 0), Car(25, red: 0.5f),
            Car(29, distance: 19), Car(33, distance: 1), Car(37, distance: 16), changing
        };
        var queue = new Entity[2];
        for (int i = 0; i < queue.Length; ++i)
        {
            queue[i] = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState));
            em.SetComponentData(queue[i], new VehicleTrip { Id = (uint)(50 + i), Status = TripStatus.Driving });
            em.SetComponentData(queue[i], new VehicleState { LaneId = 4, Distance = 12 - i * 7 });
        }
        system.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        Check(em.GetBuffer<RouteLane>(pending), true);
        Check(em.GetBuffer<RouteLane>(first), true);
        Check(em.GetBuffer<RouteLane>(second), false); // Each sample takes one cohort.
        foreach (var car in protectedCars) Check(em.GetBuffer<RouteLane>(car), false);
        var state = em.GetComponentData<VehicleState>(first);
        Assert.AreEqual(1, state.LaneId);
        Assert.AreEqual(1, state.RouteIndex);
        Assert.AreEqual(5f, state.Distance);
        Assert.AreEqual(5f, state.Speed);

        system.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        Check(em.GetBuffer<RouteLane>(second), true);
        foreach (var car in queue) em.DestroyEntity(car);
        for (int i = 0; i < 4; ++i) system.Update(world.Unmanaged);
        var late = Car(40, pending: true);
        system.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        Check(em.GetBuffer<RouteLane>(late), false);
        Check(em.GetBuffer<RouteLane>(first), true); // Avoid switching back for one second.
    }
}
#endif
