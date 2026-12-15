#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;

public class FiveLaneTrafficTests
{
    World world;
    EntityManager em;
    Entity light;
    SystemHandle system;
    BlobAssetReference<RoadGraph> graph;

    // Local ordinals 0 and 2 are the curb and inner lanes. The split adds
    // pocket 4, or the inner lane itself becomes the turn lane at a T.
    void Build(bool terminal = false, bool parallel = false)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var root = ref builder.ConstructRoot<RoadGraph>();
        root.FiveLane = true;
        builder.Construct(ref root.Roads,
            new RoadTile { Type = RoadAuthoring.RoadType.Straight, FirstLane = 0, LaneCount = 5 },
            new RoadTile { Type = RoadAuthoring.RoadType.Intersection, FirstLane = 5, LaneCount = 4 },
            new RoadTile { Type = RoadAuthoring.RoadType.Straight, FirstLane = 9, LaneCount = 6 },
            new RoadTile { Type = RoadAuthoring.RoadType.Straight, FirstLane = 15, LaneCount = 5 },
            new RoadTile { Type = RoadAuthoring.RoadType.Straight, FirstLane = 20, LaneCount = 2 });
        var lanes = new RoadLane[22];
        for (int i = 0; i < lanes.Length; ++i)
            lanes[i] = new RoadLane
            {
                RoadIndex = i < 5 ? 0 : i < 9 ? 1 : i < 15 ? 2 : i < 20 ? 3 : 4,
                Length = 30, SpeedLimitKph = 36
            };
        lanes[5].DirectionKey = lanes[6].DirectionKey = DirectionByteCodec.Pack(RoadDirection.South, RoadDirection.North);
        lanes[7].DirectionKey = DirectionByteCodec.Pack(RoadDirection.West, RoadDirection.North);
        lanes[8].DirectionKey = DirectionByteCodec.Pack(RoadDirection.East, RoadDirection.North);
        lanes[9].SuccessorCount = lanes[14].SuccessorCount = 1;
        lanes[11].FirstSuccessor = lanes[13].FirstSuccessor = 1;
        lanes[11].SuccessorCount = lanes[13].SuccessorCount = 2;
        builder.Construct(ref root.Lanes, lanes);
        builder.Construct(ref root.Successors, 15, 17, 19);
        var branches = new int[lanes.Length];
        branches[2] = terminal ? int.MinValue : 5;
        branches[4] = terminal ? 0 : -3;
        branches[17] = 20;
        branches[19] = -18;
        builder.Construct(ref root.TurnBranches, branches);
        var starts = new byte[lanes.Length];
        starts[13] = 1; // 9 to 11
        starts[14] = 3; // 11 to 9
        builder.Construct(ref root.CrossoverStarts, starts);
        graph = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);

        world = new World("Five-lane grants");
        em = world.EntityManager;
        system = world.CreateSystem<VehicleTrafficSystem>();
        var owner = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings));
        em.SetComponentData(owner, new RoadNetwork { Graph = graph });
        em.SetComponentData(owner, new TrafficSettings
        {
            GreenSeconds = 19, YellowSeconds = 2, ClearanceSeconds = 1,
            CruiseSpeed = 10, Braking = 6, MinGap = 1.8f, VehicleLength = 6.6f
        });
        light = em.CreateEntity(typeof(JunctionSignal));
        em.SetComponentData(light, new JunctionSignal { RoadIndex = 1 });
        // Include the separate, parallel queue-head filtering path.
        if (parallel)
            for (int i = 0; i < 65; ++i)
                em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize), typeof(RouteLane));
    }

    [TearDown]
    public void TearDown()
    {
        world?.Dispose();
        if (graph.IsCreated) graph.Dispose();
    }

    Entity Add(uint id, float distance, params int[] path)
    {
        var vehicle = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize),
            typeof(RouteLane), typeof(VehicleMotionLimit));
        em.SetComponentData(vehicle, new VehicleTrip { Id = id, Status = TripStatus.Driving });
        em.SetComponentData(vehicle, new VehicleSize { Length = 4, Width = 2 });
        em.SetComponentData(vehicle, new VehicleState { LaneId = path[0], Distance = distance });
        var route = em.GetBuffer<RouteLane>(vehicle);
        foreach (int lane in path) route.Add(new RouteLane { LaneId = lane });
        return vehicle;
    }

    JunctionSignal Step()
    {
        system.Update(world.Unmanaged);
        return em.GetComponentData<JunctionSignal>(light);
    }

    [TestCase(0, 5, 9, 2, 6, 11, false)]  // Through and through
    [TestCase(0, 7, 20, 2, 6, 11, false)] // Curb right and through
    [TestCase(4, 8, 21, 0, 7, 20, false)] // Centre left and curb right
    [TestCase(4, 8, 21, 2, 6, 11, false)] // Centre left and inner through
    [TestCase(2, 8, 21, 0, 7, 20, true)]  // Terminal T
    public void IndependentLanesShareTheGreen(int a, int turnA, int exitA, int b, int turnB, int exitB, bool terminal)
    {
        Build(terminal);
        Add(1, 28, a, turnA, exitA);
        Add(2, 28, b, turnB, exitB);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
    }

    [TestCase(13, 11)]
    [TestCase(9, 14)]
    [TestCase(13, 14)]
    public void AShiftCannotShareItsExitEvenWithAnotherThroughCar(int curbExit, int innerExit)
    {
        Build();
        var first = Add(1, 28, 0, 5, curbExit);
        var second = Add(2, 28, 2, 6, innerExit);
        Assert.AreEqual(1, Step().OccupantTripId);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(second).MaxAdvance);
        em.SetComponentData(first, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 20 });
        Assert.IsFalse(Step().HasGrant(2));
    }

    [TestCase(9, 25f)]
    [TestCase(11, 25f)]
    [TestCase(15, 1.9f)]
    [TestCase(17, 1.9f)]
    [TestCase(19, 1.9f)]
    public void BothLanesMustBeEmptyIncludingTrailingBumpers(int lane, float distance)
    {
        Build();
        var waiting = Add(1, 28, 0, 5, 13, 17);
        var blocker = Add(2, distance, lane);
        Assert.IsFalse(Step().HasGrant(1));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(waiting).MaxAdvance);
        em.DestroyEntity(blocker);
        Assert.IsTrue(Step().HasGrant(1));
    }

    [TestCase(false)]
    [TestCase(true)]
    public void CrossoverReservesBothLanesUntilTheRearClears(bool parallel)
    {
        Build(parallel: parallel);
        Add(1, 28, 0, 5, 9, 15);
        Add(2, 28, 2, 6, 11, 17);
        var shifting = Add(3, 0, 0, 5, 13, 17);
        em.SetComponentData(shifting, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 27 });
        Assert.AreEqual(0, Step().OccupantTripId);
        em.SetComponentData(shifting, new VehicleState { LaneId = 17, RouteIndex = 3, Distance = 1.9f });
        Assert.AreEqual(0, Step().OccupantTripId);
        em.SetComponentData(shifting, new VehicleState { LaneId = 17, RouteIndex = 3, Distance = 2.1f });
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
    }

    [TestCase(false)]
    [TestCase(true)]
    public void ShortTaperStaysOneQueueUntilTheRearIsOnTheParallelSection(bool parallel)
    {
        Build(parallel: parallel);
        var leader = Add(1, 25, 2, 6, 11);
        var follower = Add(2, 18, 4, 8, 21);
        Assert.IsFalse(Step().HasGrant(2));
        Assert.AreEqual(1.2f, em.GetComponentData<VehicleMotionLimit>(follower).MaxAdvance, 0.001f);
        em.SetComponentData(leader, new VehicleState { LaneId = 2, Distance = 26.1f });
        Assert.IsTrue(Step().HasGrant(2));
    }
}
#endif
