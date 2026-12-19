#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;

public class TrafficRuleTests
{
    static TrafficSettings Settings => new TrafficSettings
    {
        GreenSeconds = 1, YellowSeconds = 1, ClearanceSeconds = 1,
        CruiseSpeed = 10, Braking = 6, MinGap = 2.5f, VehicleLength = 15
    };

    [Test]
    public void SignalHoldsEntryThenTimesYellowAndAllRedEvenWhenTheExitIsSlow()
    {
        var signal = new JunctionSignal();
        signal.Advance(1, Settings, entering: true, occupied: true);
        Assert.IsTrue(signal.Allows(RoadDirection.North));
        Assert.IsFalse(signal.Allows(RoadDirection.East));
        signal.Advance(1, Settings, false, true);
        Assert.AreEqual(SignalPhase.NorthSouthYellow, signal.Phase);
        Assert.IsFalse(signal.Allows(RoadDirection.South));
        signal.Advance(1, Settings, false, true);
        Assert.AreEqual(SignalPhase.AllRedToEastWest, signal.Phase);
        signal.Advance(1, Settings, false, true);
        Assert.IsTrue(signal.Allows(RoadDirection.West));
        Assert.IsFalse(signal.Allows(RoadDirection.South));
    }

    [Test]
    public void AllRedLastsSixtyFixedStepsEvenWithASlowWalker()
    {
        var signal = new JunctionSignal { WalkOccupied = true };
        signal.Advance(1, Settings, false, false);
        signal.Advance(1, Settings, false, false);
        for (int step = 0; step < 60; ++step)
        {
            Assert.AreEqual(SignalPhase.AllRedToEastWest, signal.Phase);
            signal.Advance(1f / 60f, Settings, false, false);
        }
        Assert.AreEqual(SignalPhase.EastWestGreen, signal.Phase);
        Assert.IsTrue(signal.WalkOccupied);
    }

    [TestCase(true, false)]
    [TestCase(false, true)]
    [TestCase(true, true)]
    public void NewGreenWaitsForConflictingTruckRearOrOccupiedCrosswalk(bool truck, bool walker)
    {
        using var blob = BuildGraph();
        using var world = new World("Timed clearance");
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var junction = AddNetwork(em, blob);
        var signal = em.GetComponentData<JunctionSignal>(junction);
        if (walker) signal.OccupiedArms = 1 << (int)RoadDirection.East;
        em.SetComponentData(junction, signal);
        Entity clearing = Entity.Null;
        if (truck)
        {
            clearing = AddVehicle(em, 1, 15, 0, 0, 1, 2);
            em.SetComponentData(clearing, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 7.4f });
        }
        var waiting = AddVehicle(em, 2, 4, 18, 4, 5, 6);
        foreach (var phase in new[] { SignalPhase.NorthSouthYellow, SignalPhase.AllRedToEastWest, SignalPhase.EastWestGreen })
        {
            world.SetTime(new Unity.Core.TimeData(world.Time.ElapsedTime + 1, 1));
            system.Update(world.Unmanaged);
            signal = em.GetComponentData<JunctionSignal>(junction);
            Assert.AreEqual(phase, signal.Phase);
            Assert.AreEqual(truck, signal.HasGrant(1));
            Assert.IsFalse(signal.HasGrant(2));
            var limit = em.GetComponentData<VehicleMotionLimit>(waiting);
            Assert.AreEqual(0, limit.MaxAdvance);
            Assert.AreEqual(VehicleRestriction.JunctionEntry, limit.Decision.Restriction);
            Assert.AreEqual(4, limit.Decision.ApproachLane);
            Assert.AreEqual(5, limit.Decision.RestrictionLane);
        }
        if (truck)
            em.SetComponentData(clearing, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 7.6f });
        world.SetTime(new Unity.Core.TimeData(3.125, 0.125f));
        system.Update(world.Unmanaged);
        signal = em.GetComponentData<JunctionSignal>(junction);
        Assert.IsFalse(signal.HasGrant(1));
        Assert.AreEqual(!walker, signal.HasGrant(2));
        signal.OccupiedArms = 0;
        em.SetComponentData(junction, signal);
        world.SetTime(new Unity.Core.TimeData(3.25, 0.125f));
        system.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(junction).HasGrant(2));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(waiting).MaxAdvance, 0f);
    }

    [Test]
    public void StartOffsetShortensOnlyTheFirstGreen()
    {
        var signal = new JunctionSignal { StartOffsetSeconds = 0.75f };
        signal.Advance(0.25f, Settings, false, false);
        Assert.AreEqual(SignalPhase.NorthSouthYellow, signal.Phase);
        signal.Advance(1, Settings, false, false);
        signal.Advance(1, Settings, false, false);
        signal.Advance(0.25f, Settings, false, false);
        Assert.AreEqual(SignalPhase.EastWestGreen, signal.Phase);
        Assert.AreEqual(0.75f, signal.Remaining);
        Assert.IsFalse(signal.HasGrant(0));
    }

    static BlobAssetReference<RoadGraph> BuildGraph(float approachLength = 20f, bool parallelLanes = false)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        var junction = new RoadTile { SpeedLimitKph = 36, Type = RoadAuthoring.RoadType.Intersection };
        builder.Construct(ref graph.Roads, new RoadTile { SpeedLimitKph = 36 }, junction, junction);
        var lanes = builder.Allocate(ref graph.Lanes, 19);
        for (int i = 0; i < lanes.Length; i++)
            lanes[i] = new RoadLane { Length = 20 };
        lanes[0] = new RoadLane { Length = approachLength };
        lanes[1] = Connector(1, RoadDirection.North, RoadDirection.South);
        lanes[5] = Connector(1, RoadDirection.East, RoadDirection.West);
        lanes[7] = Connector(1, RoadDirection.North, RoadDirection.West);
        lanes[9] = Connector(1, RoadDirection.South, RoadDirection.North);
        lanes[11] = Connector(1, RoadDirection.South, RoadDirection.East);
        lanes[13] = Connector(1, RoadDirection.South, RoadDirection.West);
        lanes[14] = Connector(1, RoadDirection.North, RoadDirection.East);
        lanes[16] = Connector(2, RoadDirection.North, RoadDirection.South);
        lanes[18] = Connector(2, RoadDirection.North, RoadDirection.West);
        if (parallelLanes)
            builder.Construct(ref graph.LaneChanges, new LaneChangeLink { From = 0, To = 3, Spacing = 4 });
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
    }

    static RoadLane Connector(int road, RoadDirection from, RoadDirection to) => new RoadLane
    {
        Length = 20, RoadIndex = road, DirectionKey = DirectionByteCodec.Pack(to, from)
    };

    static Entity AddNetwork(EntityManager em, BlobAssetReference<RoadGraph> blob)
    {
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings));
        em.SetComponentData(network, new RoadNetwork { Graph = blob });
        em.SetComponentData(network, Settings);
        return AddSignal(em, 1);
    }

    static Entity AddSignal(EntityManager em, int road)
    {
        var entity = em.CreateEntity(typeof(JunctionSignal));
        em.SetComponentData(entity, new JunctionSignal { RoadIndex = road });
        return entity;
    }

    [TestCase(63)]   // Single pass with and without the terminal vehicle.
    [TestCase(64)]   // Switch from a parallel snapshot to a single pass.
    [TestCase(256)]  // Span multiple entity chunks.
    public void LongQueueOnlyOffersItsHeadEvenWhenTheLeaderHasNoCrossing(int count)
    {
        using var blob = BuildGraph(3200);
        using var world = new World("Long approach");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var controller = AddNetwork(em, blob);
        // Span several entity chunks and spatial bins. Older trip IDs trail the leader.
        var tail = AddVehicle(em, 1, 4, 5, 0, 1, 2);
        Entity front = default;
        for (int id = 2; id <= count; ++id)
            front = AddVehicle(em, (uint)id, 4, 5 + 12 * (id - 1), 0, 1, 2);
        var terminal = AddVehicle(em, 257, 4, 5 + 12 * (count - 1) + 35, 0);
        system.Update(world.Unmanaged);
        Assert.AreEqual(0, em.GetComponentData<JunctionSignal>(controller).OccupantTripId);
        Assert.AreEqual(5.5f, em.GetComponentData<VehicleMotionLimit>(tail).MaxAdvance);
        Assert.AreEqual(28.5f, em.GetComponentData<VehicleMotionLimit>(front).MaxAdvance);

        em.DestroyEntity(terminal);
        system.Update(world.Unmanaged);
        Assert.AreEqual(count, em.GetComponentData<JunctionSignal>(controller).OccupantTripId);
        Assert.IsTrue(float.IsPositiveInfinity(em.GetComponentData<VehicleMotionLimit>(front).MaxAdvance));
    }

    [Test]
    public void EmptyFleetAdvancesSignalsAndReleasesOldGrants()
    {
        using var blob = BuildGraph();
        using var world = new World("Empty road");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var controller = AddNetwork(em, blob);
        em.SetComponentData(controller, new JunctionSignal
        {
            RoadIndex = 1, StartOffsetSeconds = 1, OccupantTripId = 1, RightOnRedTripId = 1
        });
        system.Update(world.Unmanaged);
        var signal = em.GetComponentData<JunctionSignal>(controller);
        Assert.AreEqual(SignalPhase.NorthSouthYellow, signal.Phase);
        Assert.AreEqual(0, signal.OccupantTripId);
        Assert.AreEqual(0, signal.SecondTripId);
        Assert.AreEqual(0, signal.RightOnRedTripId);
    }

    [Test]
    public void MissingGraphClearsOldLimitsAndGrantsBeforeRebake()
    {
        using var blob = BuildGraph();
        using var world = new World("Graph unload");
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var controller = AddNetwork(em, blob);
        var car = AddVehicle(em, 7, 4, 18, 0, 1, 2);
        system.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(controller).HasGrant(7));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance, 0f);

        using var network = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        em.SetComponentData(network.GetSingletonEntity(), default(RoadNetwork));
        em.SetComponentData(car, new VehicleState { LaneId = 0, Distance = 18, RedStopTime = 0.75f });
        system.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<JunctionSignal>(controller).HasGrant(7));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(car).RedStopTime);
    }

    [Test]
    public void AReusedTripIdDoesNotBypassAnotherVehiclesGrantOrBumper()
    {
        using var blob = BuildGraph();
        using var world = new World("Trip ID reuse");
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleTrafficSystem>();
        AddNetwork(em, blob);
        var north = AddVehicle(em, 1, 4, 18, 0, 1, 2);
        var east = AddVehicle(em, 1, 4, 18, 4, 5, 6);
        var follower = AddVehicle(em, 1, 4, 8, 0, 1, 2);
        system.Update(world.Unmanaged);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(north).MaxAdvance, 0f);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(east).MaxAdvance);
        Assert.AreEqual(3.5f, em.GetComponentData<VehicleMotionLimit>(follower).MaxAdvance);
    }

    [Test]
    public void AStaleLaneChangeCannotHideACommittedVehicleFromAConflictingGreen()
    {
        using var blob = BuildGraph(parallelLanes: true);
        using var world = new World("Stale lane change");
        var em = world.EntityManager;
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var controller = AddNetwork(em, blob);
        var inside = AddVehicle(em, 1, 4, 18, 0, 1, 2);
        em.SetComponentData(inside, new VehicleState { LaneId = 1, RouteIndex = 1, Distance = 2 });
        em.AddComponentData(inside, new VehicleLaneChange { TargetLane = 3, Remaining = 0.1f });
        var east = AddVehicle(em, 2, 4, 18, 4, 5, 6);
        em.SetComponentData(controller, new JunctionSignal { RoadIndex = 1, Phase = SignalPhase.EastWestGreen });
        system.Update(world.Unmanaged);
        var signal = em.GetComponentData<JunctionSignal>(controller);
        Assert.IsTrue(signal.HasGrant(1));
        Assert.IsFalse(signal.HasGrant(2));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(east).MaxAdvance);
    }

    [TestCase(1, 2, 9, 10, true)]   // Both straight
    [TestCase(1, 2, 11, 12, true)]  // Straight and right
    [TestCase(7, 6, 9, 10, true)]   // Right and straight
    [TestCase(7, 6, 11, 12, true)]  // Both right
    [TestCase(1, 2, 13, 6, false)]  // Opposing left turn
    [TestCase(14, 12, 9, 10, false)]
    [TestCase(1, 2, 9, 2, false)]   // Shared outbound lane
    public void OpposingGrantsAreLocalAndRequireCompatibleMovements(
        int northTurn, int northExit, int southTurn, int southExit, bool compatible)
    {
        using var blob = BuildGraph();
        using var world = new World("Concurrent junctions");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var first = AddNetwork(em, blob);
        var second = AddSignal(em, 2);
        var north = AddVehicle(em, 1, 4, 18, 0, northTurn, northExit);
        var south = AddVehicle(em, 2, 4, 18, 8, southTurn, southExit);
        var remote = AddVehicle(em, 3, 4, 18, 15, 16, 17);
        system.Update(world.Unmanaged);
        var signal = em.GetComponentData<JunctionSignal>(first);
        Assert.IsTrue(signal.HasGrant(1));
        Assert.AreEqual(compatible, signal.HasGrant(2));
        Assert.IsFalse(signal.HasGrant(3));
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(second).HasGrant(3));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(north).MaxAdvance, 0);
        Assert.AreEqual(compatible, em.GetComponentData<VehicleMotionLimit>(south).MaxAdvance > 0);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(remote).MaxAdvance, 0);
    }

    [Test]
    public void ConcurrentTrucksRetainSeparateGapsAndHoldOnlyTheirOwnSignal()
    {
        using var blob = BuildGraph();
        using var world = new World("Concurrent trucks");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var first = AddNetwork(em, blob);
        var second = AddSignal(em, 2);
        em.SetComponentData(first, new JunctionSignal { RoadIndex = 1, StartOffsetSeconds = 1 });
        em.SetComponentData(second, new JunctionSignal { RoadIndex = 2, StartOffsetSeconds = 1 });
        var north = AddVehicle(em, 1, 15, 13, 0, 1, 2);
        var south = AddVehicle(em, 2, 15, 0, 8, 9, 10);
        em.SetComponentData(south, new VehicleState { LaneId = 9, RouteIndex = 1, Distance = 1 });
        var northFollower = AddVehicle(em, 3, 4, 0, 0, 7, 6);
        var southFollower = AddVehicle(em, 4, 4, 5, 8, 11, 12);
        system.Update(world.Unmanaged);
        var signal = em.GetComponentData<JunctionSignal>(first);
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
        Assert.AreEqual(SignalPhase.NorthSouthGreen, signal.Phase);
        Assert.AreEqual(SignalPhase.NorthSouthYellow, em.GetComponentData<JunctionSignal>(second).Phase);
        Assert.AreEqual(1, em.GetComponentData<VehicleMotionLimit>(northFollower).MaxAdvance);
        Assert.AreEqual(4, em.GetComponentData<VehicleMotionLimit>(southFollower).MaxAdvance);

        em.SetComponentData(north, new VehicleState { LaneId = 1, RouteIndex = 1, Distance = 2 });
        system.Update(world.Unmanaged);
        Assert.AreEqual(SignalPhase.NorthSouthYellow, em.GetComponentData<JunctionSignal>(first).Phase);
        Assert.AreEqual(10, em.GetComponentData<VehicleMotionLimit>(northFollower).MaxAdvance);
        Assert.AreEqual(4, em.GetComponentData<VehicleMotionLimit>(southFollower).MaxAdvance);
    }

    [Test]
    public void GrantAppliesOnlyToTheCurrentVisitOnARepeatedRoute()
    {
        using var blob = BuildGraph();
        using var world = new World("Repeated junction");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var junction = AddNetwork(em, blob);
        var car = AddVehicle(em, 1, 4, 18, 0, 1, 2, 0, 1, 2, 3);
        // Place the second visit inside the braking lookahead.
        em.SetComponentData(car, new VehicleState { LaneId = 0, Distance = 18, Speed = 30 });
        system.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(junction).HasGrant(1));
        Assert.AreEqual(60, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
    }

    [Test]
    public void ATruckTurningAtTheNextJunctionCanBlockAnOtherwiseFreeExit()
    {
        using var blob = BuildGraph();
        using var world = new World("Downstream clearance");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var upstream = AddNetwork(em, blob);
        var downstream = AddSignal(em, 2);
        var truck = AddVehicle(em, 1, 15, 12.5f, 0, 1, 2, 16, 17);
        var leader = AddVehicle(em, 2, 15, 0, 2, 18, 15);
        em.SetComponentData(leader, new VehicleState { LaneId = 18, RouteIndex = 1, Distance = 1 });
        system.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<JunctionSignal>(upstream).HasGrant(1));
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(downstream).HasGrant(2));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance);
        em.SetComponentData(leader, new VehicleState { LaneId = 18, RouteIndex = 1, Distance = 10 });
        system.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(upstream).HasGrant(1));
    }

    [Test]
    public void TruckNeedsRoomBeyondJunctionAndBlocksConflictingEntryUntilClear()
    {
        using var blob = BuildGraph();
        using var world = new World("Junction test");
        var system = world.CreateSystem<VehicleTrafficSystem>();
        var em = world.EntityManager;
        var junction = AddNetwork(em, blob);

        var truck = AddVehicle(em, 1, 15, 12.5f, 0, 1, 2, 3);
        var car = AddVehicle(em, 2, 4, 10, 4, 5, 6);
        // The leader's centre has reached the second exit tile, but its rear still blocks the first.
        var leader = AddVehicle(em, 3, 15, 1, 3);
        system.Update(world.Unmanaged);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance);
        Assert.AreEqual(8, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        Assert.AreEqual(0, em.GetComponentData<JunctionSignal>(junction).OccupantTripId);

        em.SetComponentData(leader, new VehicleState { LaneId = 3, Distance = 15 });
        system.Update(world.Unmanaged);
        Assert.AreEqual(1, em.GetComponentData<JunctionSignal>(junction).OccupantTripId);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance, 0);

        // The follower intends to turn, but the departing truck still straddles their shared approach.
        var follower = AddVehicle(em, 4, 4, 5, 0, 7, 6);
        em.SetComponentData(truck, new VehicleState { LaneId = 1, RouteIndex = 1, Distance = 1 });
        system.Update(world.Unmanaged);
        Assert.AreEqual(4, em.GetComponentData<VehicleMotionLimit>(follower).MaxAdvance);

        em.SetComponentData(junction, new JunctionSignal { RoadIndex = 1, Phase = SignalPhase.EastWestGreen });
        em.SetComponentData(truck, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 7.4f });
        system.Update(world.Unmanaged);
        Assert.AreEqual(1, em.GetComponentData<JunctionSignal>(junction).OccupantTripId);
        Assert.AreEqual(8, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);

        em.SetComponentData(truck, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 17 });
        system.Update(world.Unmanaged);
        Assert.AreEqual(2, em.GetComponentData<JunctionSignal>(junction).OccupantTripId);
        // 18 metres centre-to-centre across the seam minus two half-lengths and a 2.5 metre gap.
        var limit = em.GetComponentData<VehicleMotionLimit>(truck);
        Assert.AreEqual(0.5f, limit.MaxAdvance);
        Assert.AreEqual(2.44949f, limit.TargetSpeed, 0.00001f);
    }

    static Entity AddVehicle(EntityManager em, uint id, float length, float distance, params int[] lanes)
    {
        var car = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize),
            typeof(RouteLane), typeof(VehicleMotionLimit));
        em.SetComponentData(car, new VehicleTrip { Id = id, Status = TripStatus.Driving });
        em.SetComponentData(car, new VehicleSize { Length = length });
        em.SetComponentData(car, new VehicleState { LaneId = lanes[0], Distance = distance });
        var route = em.GetBuffer<RouteLane>(car);
        foreach (int lane in lanes) route.Add(new RouteLane { LaneId = lane });
        return car;
    }
}
#endif
