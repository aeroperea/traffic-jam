#if UNITY_INCLUDE_TESTS
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class WalkingTripTests
{
    [Test]
    public void CachedDoorServesOlderRequestBeforeNewerOneAndRejectsMissingRoute()
    {
        Assert.AreEqual(8, Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<WalkRequest>());
        using var paths = Bake();
        var start = new float3(-8.4f, 0, 13);
        var end = new float3(8.4f, 0, 13);
        var places = new List<PlaceAccess>
        {
            new PlaceAccess { Door = start, Curb = start, Curbside = true, WalkMask = 2 },
            new PlaceAccess { Door = end, Curb = end, Curbside = true }
        };
        using var routes = ResidentGraphBuilder.BakeWalks(paths, places, Allocator.Persistent);
        using var world = new World("Door queues");
        var em = world.EntityManager;
        var playback = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var service = world.CreateSystem<WalkServiceSystem>();
        var model = em.CreateEntity(typeof(Prefab), typeof(LocalTransform));
        var network = em.CreateEntity(typeof(PedestrianNetwork), typeof(WalkRouteCache));
        em.SetComponentData(network, new PedestrianNetwork { Graph = paths, Prefab = model, Speed = 2f });
        em.SetComponentData(network, new WalkRouteCache { Routes = routes });
        var first = em.CreateEntity(typeof(WalkRequest));
        var second = em.CreateEntity(typeof(WalkRequest));
        var old = first.Index < second.Index ? second : first;
        var recent = old == first ? second : first;
        var invalid = em.CreateEntity(typeof(WalkRequest));
        var request = new WalkRequest { RouteKey = PlaceAccess.WalkKey(0, 1), Status = WalkStatus.Pending };
        em.SetComponentData(old, request);
        em.SetComponentData(invalid, new WalkRequest { Status = WalkStatus.Pending, RouteKey = ushort.MaxValue });
        var blocker = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        var point = routes.Value.Origins[0];
        em.SetComponentData(blocker, LocalTransform.FromPosition(new float3(point.x, 1, point.y)));
        void Tick(double t)
        {
            world.SetTime(new TimeData(t, 0.2f));
            service.Update(world.Unmanaged);
            playback.Update();
        }
        Tick(0.2);
        Assert.AreEqual(WalkStatus.Queued, em.GetComponentData<WalkRequest>(old).Status);
        Assert.AreEqual(WalkStatus.Failed, em.GetComponentData<WalkRequest>(invalid).Status);
        em.DestroyEntity(blocker);
        em.SetComponentData(recent, request);
        Tick(0.4);
        Assert.AreEqual(WalkStatus.Walking, em.GetComponentData<WalkRequest>(old).Status);
        Assert.AreEqual(WalkStatus.Queued, em.GetComponentData<WalkRequest>(recent).Status);
    }

    // One T junction with three straight arms and no street to the south.
    static BlobAssetReference<PedestrianGraph> Bake()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var roads = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref roads.Roads,
            new RoadTile { Type = RoadAuthoring.RoadType.Intersection, LaneCount = 3 },
            new RoadTile { Type = RoadAuthoring.RoadType.Straight });
        var lanes = builder.Allocate(ref roads.Lanes, 6);
        var sides = new[] { RoadDirection.North, RoadDirection.East, RoadDirection.West };
        for (int i = 0; i < sides.Length; ++i)
        {
            lanes[i] = new RoadLane
            {
                DirectionKey = DirectionByteCodec.Pack(sides[i], sides[(i + 1) % sides.Length]),
                FirstSuccessor = i, SuccessorCount = 1
            };
            lanes[i + 3] = new RoadLane { RoadIndex = 1, Length = 20 };
        }
        builder.Construct(ref roads.Successors, 3, 4, 5);
        using var network = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Temp);
        return PedestrianGraphBuilder.Build(ref network.Value, 1f, 2, new List<int>(), Allocator.Persistent);
    }

    [Test]
    public void AdjacentSidewalksConnectAndTheMissingArmNeedsNoSignal()
    {
        using var paths = Bake();
        using var route = new NativeList<WalkStep>(Allocator.Temp);
        var east = new float3(17, 0, -8.4f);
        var west = new float3(-17, 0, -8.4f);
        Assert.IsTrue(WalkRouting.TryPlan(ref paths.Value, east, west, route, out _, out var meters));
        Assert.AreEqual(34f, meters, 0.001f);
        Assert.IsTrue(WalkRouting.TryDistance(ref paths.Value, west, east, out var reverse));
        Assert.AreEqual(meters, reverse, 0.001f);
        Assert.AreEqual(3, route.Length);
        foreach (var step in route) Assert.AreEqual(-1, paths.Value.Segments[step.Segment].RoadIndex);

        Assert.IsTrue(WalkRouting.TryPlan(ref paths.Value, new float3(8.4f, 0, 17), new float3(17, 0, 8.4f),
            route, out _, out meters));
        Assert.Less(meters, 18f);
        Assert.AreEqual(3, route.Length);
        var approach = paths.Value.Segments[route[0].Segment];
        Assert.AreEqual(approach.Alternate, route[1].Segment);
    }

    [Test]
    public void StraightThroughTripsUseTheLocalCrosswalkInEitherDirection()
    {
        using var paths = Bake();
        using var route = new NativeList<WalkStep>(Allocator.Temp);
        for (int side = -1; side <= 1; side += 2)
        {
            var start = new float3(17 * side, 0, 8.4f);
            var end = new float3(-17 * side, 0, 8.4f);
            Assert.IsTrue(WalkRouting.TryPlan(ref paths.Value, start, end, route, out _, out var meters));
            Assert.That(meters, Is.InRange(34f, 39f));
            int crossings = 0;
            for (int i = 0; i < route.Length; ++i)
            {
                var edge = paths.Value.Segments[route[i].Segment];
                if (edge.RoadIndex >= 0)
                {
                    ++crossings;
                    Assert.Greater(edge.Start.z, 8f, "Expected the marked north arm.");
                }
                if (i > 0)
                    Assert.AreEqual(paths.Value.Segments[route[i - 1].Segment].End, edge.Start);
            }
            Assert.AreEqual(1, crossings);
            Assert.AreEqual(paths.Value.Segments[route[0].Segment].Straight, route[1].Segment);
        }
    }

    [Test]
    public void OppositeTripsUseDifferentTracksOnTheSameSidewalk()
    {
        using var paths = Bake();
        using var route = new NativeList<WalkStep>(Allocator.Temp);
        var near = new float3(8.4f, 0, 13);
        var far = new float3(8.4f, 0, 24);
        Assert.IsTrue(WalkRouting.TryPlan(ref paths.Value, near, far, route, out _, out var length));
        Assert.AreEqual(11f, length, 0.001f);
        Assert.AreEqual(1, route.Length);
        var a = paths.Value.Segments[route[0].Segment];
        Assert.IsTrue(WalkRouting.TryPlan(ref paths.Value, far, near, route, out _, out length));
        Assert.AreEqual(11f, length, 0.001f);
        Assert.AreEqual(1, route.Length);
        var b = paths.Value.Segments[route[0].Segment];
        Assert.Greater(math.abs(a.Start.x - b.Start.x), 0.7f);
        Assert.Less(math.dot(a.End - a.Start, b.End - b.Start), 0f);
    }

    [Test]
    public void SharedDoorQueuesAtSpawnAndCurbThenReportsBothArrivals()
    {
        using var paths = Bake();
        using var world = new World("Walking service");
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var requests = world.CreateSystem<PedestrianRequestSystem>();
        var movement = world.CreateSystem<PedestrianMovementSystem>();
        var dispatch = world.CreateSystem<WalkServiceSystem>();
        var model = em.CreateEntity(typeof(Prefab), typeof(LocalTransform));
        var network = em.CreateEntity(typeof(PedestrianNetwork));
        em.SetComponentData(network, new PedestrianNetwork { Graph = paths, Prefab = model, Speed = 2f });
        var signal = em.CreateEntity(typeof(JunctionSignal));
        var a = em.CreateEntity(typeof(WalkRequest), typeof(WalkEndpoints));
        var b = em.CreateEntity(typeof(WalkRequest), typeof(WalkEndpoints));
        var endpoints = new WalkEndpoints
        {
            Start = new float3(-8.4f, 0, 13), End = new float3(8.4f, 0, 13)
        };
        em.SetComponentData(a, endpoints);
        em.SetComponentData(b, endpoints);
        var trip = new WalkRequest { Status = WalkStatus.Pending };
        em.SetComponentData(a, trip);
        em.SetComponentData(b, trip);
        using var active = em.CreateEntityQuery(ComponentType.ReadOnly<WalkPassenger>());

        void Tick()
        {
            world.SetTime(new TimeData(world.Time.ElapsedTime + 0.1, 0.1f));
            requests.Update(world.Unmanaged);
            movement.Update(world.Unmanaged);
            dispatch.Update(world.Unmanaged);
            end.Update();
            using var walkers = active.ToEntityArray(Allocator.Temp);
            if (walkers.Length == 2)
            {
                var first = em.GetComponentData<LocalTransform>(walkers[0]);
                var second = em.GetComponentData<LocalTransform>(walkers[1]);
                Assert.GreaterOrEqual(math.distance(first.Position, second.Position), 0.7f);
            }
        }

        Tick();
        Assert.AreEqual(1, active.CalculateEntityCount());
        CollectionAssert.AreEquivalent(new[] { WalkStatus.Walking, WalkStatus.Queued },
            new[] { em.GetComponentData<WalkRequest>(a).Status, em.GetComponentData<WalkRequest>(b).Status });
        for (int i = 0; i < 50; ++i) Tick();
        Assert.AreEqual(2, active.CalculateEntityCount());
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(signal).WalkRequested);
        Assert.IsFalse(em.GetComponentData<JunctionSignal>(signal).WalkOccupied);
        using (var queue = active.ToEntityArray(Allocator.Temp))
        {
            var first = em.GetComponentData<LocalTransform>(queue[0]);
            var second = em.GetComponentData<LocalTransform>(queue[1]);
            Assert.Greater(math.distance(first.Position, second.Position), 4f,
                "The follower must wait behind the perpendicular track.");
        }

        em.SetComponentData(signal, new JunctionSignal { Phase = SignalPhase.Walk, Remaining = 3f });
        for (int i = 0; i < 30; ++i) Tick();
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(signal).WalkOccupied);
        em.SetComponentData(signal, new JunctionSignal { Phase = SignalPhase.Walk, Remaining = 0f });
        for (int i = 0; i < 125; ++i) Tick();
        Assert.AreEqual(WalkStatus.Arrived, em.GetComponentData<WalkRequest>(a).Status);
        Assert.AreEqual(WalkStatus.Arrived, em.GetComponentData<WalkRequest>(b).Status);
        Assert.IsFalse(em.GetComponentData<JunctionSignal>(signal).WalkOccupied);
        Assert.IsTrue(active.IsEmptyIgnoreFilter);
    }
}
#endif
