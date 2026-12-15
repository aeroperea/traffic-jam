#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;

public class VehicleRoutingTests
{
    // From 0, lane 3 reaches 5 in fewer hops and metres, but takes longer.
    // Lanes 2 and 1 tie even though 2 appears first. Lane 4 cycles back to 0.
    static BlobAssetReference<RoadGraph> CreateGraph()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Roads,
            new RoadTile { SpeedLimitKph = 72 }, new RoadTile { SpeedLimitKph = 9 });
        builder.Construct(ref graph.Lanes,
            new RoadLane { Length = 20, FirstSuccessor = 0, SuccessorCount = 3 },
            new RoadLane { Length = 20, FirstSuccessor = 3, SuccessorCount = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 4, SuccessorCount = 1 },
            new RoadLane { Length = 10, FirstSuccessor = 5, SuccessorCount = 1, RoadIndex = 1 },
            new RoadLane { Length = 20, FirstSuccessor = 6, SuccessorCount = 2 },
            new RoadLane { Length = 20 });
        builder.Construct(ref graph.Successors, 2, 1, 3, 4, 4, 5, 0, 5);
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
    }

    // The through route is 0..7. The turn at 4 follows 8..17 back onto 3.
    static BlobAssetReference<RoadGraph> CreateLoopGraph(int brokenLane = -1)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        var lanes = new RoadLane[18];
        var successors = new List<int>();
        for (int id = 0; id < lanes.Length; ++id)
        {
            int first = successors.Count;
            if (id != 7 && id != brokenLane) successors.Add(id == 17 ? 3 : id + 1);
            if (id == 4) successors.Add(8);
            lanes[id] = new RoadLane
            {
                Length = 20, FirstSuccessor = first, SuccessorCount = (ushort)(successors.Count - first)
            };
        }
        builder.Construct(ref graph.Roads, new RoadTile { SpeedLimitKph = 50 });
        builder.Construct(ref graph.Lanes, lanes);
        builder.Construct(ref graph.Successors, successors.ToArray());
        graph.LoopEntrance = 0;
        graph.LoopExit = 7;
        builder.Construct(ref graph.ClockwiseLoop, 4, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 3);
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
    }

    [Test]
    public void LoopTripIncludesOneFullLapThenReturnsToTheThroughRoute()
    {
        using var graph = CreateLoopGraph();
        using var world = new World("Loop route");
        var em = world.EntityManager;
        var route = em.AddBuffer<RouteLane>(em.CreateEntity());
        var search = new VehicleRouteSearch(graph);
        try
        {
            Assert.IsTrue(search.TryFind(0, 7, route, viaLoop: true));
            var expected = new[] { 0, 1, 2, 3, 4, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 3, 4, 5, 6, 7 };
            Assert.AreEqual(expected.Length, route.Length);
            for (int i = 0; i < expected.Length; ++i) Assert.AreEqual(expected[i], route[i].LaneId);

            Assert.IsTrue(search.TryFind(0, 7, route));
            Assert.AreEqual(8, route.Length);
            for (int i = 0; i < route.Length; ++i) Assert.AreEqual(i, route[i].LaneId);
            Assert.IsFalse(search.TryFind(1, 7, route, viaLoop: true));
            Assert.AreEqual(0, route.Length);
        }
        finally
        {
            search.Dispose();
        }
    }

    [TestCase(1)]  // No approach.
    [TestCase(17)] // Broken turn.
    [TestCase(3)]  // Missing closing edge.
    [TestCase(6)]  // Unreachable exit.
    public void DisconnectedLoopTripNeverLeavesAPartialRoute(int brokenLane)
    {
        using var graph = CreateLoopGraph(brokenLane);
        using var world = new World("Disconnected loop");
        var em = world.EntityManager;
        var route = em.AddBuffer<RouteLane>(em.CreateEntity());
        route.Add(new RouteLane { LaneId = 7 });
        var search = new VehicleRouteSearch(graph);
        try
        {
            Assert.IsFalse(search.TryFind(0, 7, route, viaLoop: true));
            Assert.AreEqual(0, route.Length);
        }
        finally
        {
            search.Dispose();
        }
    }

    [Test]
    public void SearchPrefersTravelTimeBreaksTiesAndClearsStaleRoutes()
    {
        using var graph = CreateGraph();
        using var world = new World("Vehicle route search");
        var em = world.EntityManager;
        var route = em.AddBuffer<RouteLane>(em.CreateEntity());
        var search = new VehicleRouteSearch(graph);
        try
        {
            Assert.IsTrue(search.TryFind(0, 5, route));
            Assert.AreEqual(4, route.Length);
            Assert.AreEqual(0, route[0].LaneId);
            Assert.AreEqual(1, route[1].LaneId);
            Assert.AreEqual(4, route[2].LaneId);
            Assert.AreEqual(5, route[3].LaneId);

            Assert.IsFalse(search.TryFind(5, 0, route));
            Assert.AreEqual(0, route.Length);
            Assert.IsTrue(search.TryFind(3, 3, route));
            Assert.AreEqual(1, route.Length);
            Assert.AreEqual(3, route[0].LaneId);
            Assert.IsFalse(search.TryFind(-1, 5, route));
            Assert.IsFalse(search.TryFind(0, 6, route));
            Assert.AreEqual(0, route.Length);
        }
        finally
        {
            search.Dispose();
        }
    }

    [Test]
    public void ParallelRoutingConsumesOnlyEnabledRequestsAcrossChunks()
    {
        using var graph = CreateGraph();
        using var world = new World("Vehicle routing job");
        var em = world.EntityManager;
        var system = world.GetOrCreateSystem<VehicleRoutingSystem>();
        em.SetComponentData(em.CreateEntity(typeof(RoadNetwork)), new RoadNetwork { Graph = graph });
        var archetype = em.CreateArchetype(typeof(VehicleTrip), typeof(VehicleState),
            typeof(NeedsVehicleRoute), typeof(RouteLane));
        using var cars = em.CreateEntity(archetype, 384, Allocator.Temp);
        for (int i = 0; i < cars.Length; ++i)
        {
            em.SetComponentData(cars[i], new VehicleTrip
            {
                StartLane = 0, DestinationLane = i % 3 == 1 ? 99 : 5, Status = TripStatus.Pending
            });
            if (i % 3 == 2) em.SetComponentEnabled<NeedsVehicleRoute>(cars[i], false);
        }

        system.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        for (int i = 0; i < cars.Length; ++i)
        {
            var expected = i % 3 == 0 ? TripStatus.Driving : i % 3 == 1 ? TripStatus.Unreachable : TripStatus.Pending;
            Assert.AreEqual(expected, em.GetComponentData<VehicleTrip>(cars[i]).Status);
            Assert.AreEqual(i % 3 == 0 ? 4 : 0, em.GetBuffer<RouteLane>(cars[i], true).Length);
            Assert.IsFalse(em.IsComponentEnabled<NeedsVehicleRoute>(cars[i]));
        }
    }
}
#endif
