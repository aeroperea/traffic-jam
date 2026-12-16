#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class FiveLaneTrafficTests
{
    World world;
    EntityManager em;
    Entity light;
    SystemHandle system;
    BlobAssetReference<RoadGraph> graph;

    // Local ordinals 0 and 2 are the curb and inner lanes. The split adds
    // pocket 4, or the inner lane itself becomes the turn lane at a T.
    void Build(bool terminal = false, bool parallel = false, bool opposing = false, bool northbound = false,
        bool eastRight = false)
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
        if (opposing || northbound) lanes[6].DirectionKey = DirectionByteCodec.Pack(RoadDirection.North, RoadDirection.South);
        lanes[7].DirectionKey = DirectionByteCodec.Pack(RoadDirection.West, RoadDirection.North);
        if (opposing) lanes[7].DirectionKey = DirectionByteCodec.Pack(RoadDirection.East, RoadDirection.South);
        if (eastRight) lanes[7].DirectionKey = DirectionByteCodec.Pack(RoadDirection.North, RoadDirection.East);
        lanes[7].Length = 13.35f;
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
            CruiseSpeed = 10, Acceleration = 4.8f, Braking = 6, MinGap = 1.8f, VehicleLength = 6.6f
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

    void SetPhase(SignalPhase phase, float seconds)
    {
        var signal = Step();
        signal.Phase = phase;
        signal.Remaining = seconds;
        em.SetComponentData(light, signal);
    }

    [Test]
    public void TwoMovingStreamsDoNotForceAClearGreenToStopAtSeven()
    {
        Build(parallel: true);
        for (int i = 0; i < 8; i++)
        {
            int rank = i % 2;
            var vehicle = Add((uint)i + 1, 28, 2 * rank, 5 + rank, 9 + 2 * rank, 15 + 2 * rank);
            em.SetComponentData(vehicle, new VehicleState
            {
                LaneId = 5 + rank, RouteIndex = 1, Distance = 5 + 7 * (i / 2), Speed = 8
            });
        }
        var next = Add(9, 28, 0, 5, 9, 15);
        var signal = Step();
        Assert.AreEqual(9, signal.GrantCount);
        Assert.IsTrue(signal.HasGrant(9));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(next).MaxAdvance, 0);
    }

    [TestCase(true, false, true)]
    [TestCase(true, false, false)]
    [TestCase(false, false, false)]
    [TestCase(true, true, true)]
    public void AdvanceRequiresReadyLeftAndKeepsOppositionAndWalkClosed(bool left, bool blocked, bool queue)
    {
        Build(northbound: true, parallel: true);
        SetPhase(SignalPhase.AllRedToNorthSouth, 0f);
        if (left) Add(1, 28, 4, 8, 21);
        if (queue)
        {
            Add(4, 21, 4, 8, 21);
            Add(5, 14, 4, 8, 21);
        }
        if (blocked) Add(3, 3, 21);
        Add(2, 28, 3, 6, 10);
        var signal = Step();
        bool called = left && queue && !blocked;
        Assert.AreEqual(called, signal.ProtectedLeft(RoadDirection.North));
        Assert.AreEqual(left && !blocked, signal.HasGrant(1));
        Assert.AreEqual(left && !blocked && !called, signal.IsWaitingTurn(1));
        Assert.AreEqual(!called, signal.HasGrant(2));
        Assert.AreEqual(!called, signal.WalkOpen);
        if (!called) return;
        Assert.AreEqual(LightState.Red, signal.NorthSouth);
        signal.LeftRemaining = 0f;
        em.SetComponentData(light, signal);
        signal = Step();
        Assert.AreEqual(0, signal.LeftArms);
        Assert.IsTrue(signal.WalkOpen && signal.HasGrant(2));
    }

    void BeginYellow(float seconds)
    {
        using var query = em.CreateEntityQuery(typeof(TrafficSettings));
        var settings = query.GetSingleton<TrafficSettings>();
        settings.YellowSeconds = seconds;
        em.SetComponentData(query.GetSingletonEntity(), settings);
        SetPhase(SignalPhase.NorthSouthGreen, 0f);
    }

    [Test]
    public void CommittedBumperDoesNotCreateAClosedGreenOnTheParallelLane()
    {
        Build();
        BeginYellow(2f);
        Add(1, 29, 0, 5, 9, 15);
        var rolling = Add(2, 23, 2, 6, 11, 17);
        em.SetComponentData(rolling, new VehicleState { LaneId = 2, Distance = 23, Speed = 8 });
        var signal = Step();
        Assert.AreEqual(SignalPhase.NorthSouthYellow, signal.Phase);
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
    }

    [Test]
    public void TransientGreenBlockEasesOffEarlyAndClearsWithoutAStop()
    {
        Build();
        var rolling = Add(1, 20, 0, 5, 9, 15);
        em.SetComponentData(rolling, new VehicleState { LaneId = 0, Distance = 20, Speed = 9 });
        var leader = Add(2, 5, 9, 15);
        Assert.IsFalse(Step().HasGrant(1));
        var limit = em.GetComponentData<VehicleMotionLimit>(rolling);
        Assert.AreEqual(8f, limit.MaxAdvance);
        Assert.AreEqual(math.sqrt(2f * 3.5f * 8f), limit.TargetSpeed, 0.001f);
        em.SetComponentData(leader, new VehicleState { LaneId = 9, Distance = 11, Speed = 6 });
        Assert.IsTrue(Step().HasGrant(1));
        Assert.AreEqual(10f, em.GetComponentData<VehicleMotionLimit>(rolling).TargetSpeed);
    }

    [TestCase(28f, 0f, 1.7f, false)] // Still behind the line. Do not launch on amber.
    [TestCase(28f, 2f, 1.7f, true)]
    [TestCase(21f, 6f, 1.7f, true)]
    [TestCase(21f, 6f, 0.4f, false)]
    [TestCase(10f, 6f, 1.7f, false)]
    public void YellowOnlyAdmitsLeftTurnsThatCanReachTheLine(float distance, float speed, float seconds, bool expected)
    {
        Build(parallel: true);
        BeginYellow(seconds);
        var left = Add(1, distance, 4, 8, 21);
        em.SetComponentData(left, new VehicleState { LaneId = 4, Distance = distance, Speed = speed });
        Assert.AreEqual(expected, Step().HasGrant(1));
        Assert.AreEqual(expected ? 6f : 0f, em.GetComponentData<VehicleMotionLimit>(left).AccelerationOverride);
        SetPhase(SignalPhase.EastWestGreen, 12f);
        Assert.IsFalse(Step().HasGrant(1), "An uncommitted permission must expire on red.");
    }

    [TestCase(0, 5, 9, 18f, 8f, true)] // Rolling, no pre-existing grant.
    [TestCase(0, 5, 9, 10f, 8f, false)] // Can stop comfortably.
    [TestCase(0, 7, 20, 23f, 5f, true)]
    [TestCase(0, 7, 20, 28f, 0f, false)]
    public void AmberDecisionIsMadeOnceOnTheApproach(int lane, int connector, int exit,
        float distance, float speed, bool go)
    {
        Build();
        BeginYellow(2f);
        var vehicle = Add(1, distance, lane, connector, exit);
        em.SetComponentData(vehicle, new VehicleState { LaneId = lane, Distance = distance, Speed = speed });
        Assert.AreEqual(go, Step().HasGrant(1));
        em.SetComponentData(vehicle, new VehicleState { LaneId = lane, Distance = 27, Speed = 3 });
        Assert.AreEqual(go, Step().HasGrant(1), "Do not relaunch halfway through yellow.");
    }

    [TestCase(0f, false)]
    [TestCase(3f, false)]
    [TestCase(9f, true)]
    public void GreenThroughReadsADischargingExitButNeverBorrowsStationarySpace(float speed, bool expected)
    {
        Build();
        var car = Add(1, 28, 0, 5, 9, 15);
        var other = Add(2, 5, 9, 15);
        em.SetComponentData(other, new VehicleState { LaneId = 9, Distance = 5, Speed = speed });
        Assert.AreEqual(expected, Step().HasGrant(1));
        Assert.AreEqual(expected, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance > 0f);
        em.SetComponentData(other, new VehicleState { LaneId = 9, Distance = 5 });
        Assert.IsFalse(Step().HasGrant(1));
    }

    [Test]
    public void SlowDistantApproachDoesNotReserveAnEntireCityBlock()
    {
        Build(opposing: true);
        using var query = em.CreateEntityQuery(typeof(TrafficSettings));
        var settings = query.GetSingleton<TrafficSettings>();
        settings.CruiseSpeed = 16;
        em.SetComponentData(query.GetSingletonEntity(), settings);
        var left = Add(1, 28, 4, 8, 21);
        var through = Add(2, 28, 1, 6, 11);
        Step();
        em.SetComponentData(left, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 6.7f });
        em.SetComponentData(through, new VehicleState { LaneId = 1, Distance = 4, Speed = 13 });
        Assert.IsTrue(Step().IsWaitingTurn(1));
        em.SetComponentData(through, new VehicleState { LaneId = 1, Distance = 4, Speed = 2 });
        var green = Step();
        Assert.IsTrue(green.HasGrant(1) && !green.IsWaitingTurn(1) && !green.HasGrant(2));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(through).TargetSpeed, 0f);
    }

    [Test]
    public void LateGreenLeftTakesTheGapBeforeADistantOpponentButWaitsForANearOne()
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, 21);
        var through = Add(2, 28, 1, 6, 11);
        SetPhase(SignalPhase.NorthSouthGreen, 1f);
        em.SetComponentData(left, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 6.7f });
        Assert.IsTrue(Step().IsWaitingTurn(1));
        em.SetComponentData(through, new VehicleState { LaneId = 1, Distance = 2, Speed = 6 });
        var green = Step();
        Assert.IsFalse(green.IsWaitingTurn(1));
        Assert.IsTrue(green.HasGrant(1) && !green.HasGrant(2));
    }

    [Test]
    public void YellowStillProtectsEntryAndExitAndRejectsTheOtherDirection()
    {
        Build(eastRight: true);
        BeginYellow(1.8f);
        var left = Add(1, 28, 4, 8, 21);
        em.SetComponentData(left, new VehicleState { LaneId = 4, Distance = 28, Speed = 3 });
        Add(2, 28, 0, 7, 20);
        var signal = em.GetComponentData<JunctionSignal>(light);
        signal.OccupiedArms = 1 << (int)RoadDirection.North;
        em.SetComponentData(light, signal);
        Assert.AreEqual(0, Step().GrantCount);
        signal.Phase = SignalPhase.NorthSouthGreen;
        signal.Remaining = 0f;
        signal.OccupiedArms = 1 << (int)RoadDirection.East;
        em.SetComponentData(light, signal);
        signal = Step();
        Assert.IsTrue(signal.IsWaitingTurn(1) && !signal.HasGrant(2));
        Assert.AreEqual(0f, em.GetComponentData<VehicleMotionLimit>(left).AccelerationOverride);
        Assert.AreEqual(8.7f, em.GetComponentData<VehicleMotionLimit>(left).MaxAdvance, 0.001f);
        signal.OccupiedArms = 0;
        em.SetComponentData(light, signal);
        Add(3, 3, 21);
        Assert.AreEqual(0, Step().GrantCount, "Do not box in a turn behind a stopped car.");
    }

    [TestCase(true)]
    [TestCase(false)]
    public void ThroughQueueEntersWithItsLeaderStillInsideIfTheWholeGroupFits(bool parallel)
    {
        Build(parallel: parallel);
        var leader = Add(1, 28, 0, 5, 9, 15);
        em.SetComponentData(leader, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 12, Speed = 8 });
        var following = Add(2, 28, 0, 5, 9, 15);
        Add(3, 28, 2, 6, 11);
        var downstream = Add(4, 12, 9, 15);
        Assert.IsFalse(Step().HasGrant(2), "Ten metres of storage cannot take two cars and their gaps.");
        Assert.AreEqual(0f, em.GetComponentData<VehicleMotionLimit>(following).MaxAdvance);
        em.SetComponentData(downstream, new VehicleState { LaneId = 9, Distance = 17 });
        var grants = Step();
        Assert.AreEqual(3, grants.GrantCount);
        Assert.IsTrue(grants.HasGrant(1) && grants.HasGrant(2) && grants.HasGrant(3));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(following).TargetSpeed, 0f);
        Assert.AreEqual(8.2f, em.GetComponentData<VehicleMotionLimit>(following).MaxAdvance, 0.001f);
    }

    [TestCase(0, 7, 20)]
    [TestCase(4, 8, 21)]
    public void TurnQueueFollowsAReleasedLeaderPastTheYieldPoint(int approach, int connector, int exit)
    {
        Build();
        var lead = Add(1, 28, approach, connector, exit);
        var next = Add(2, 28, approach, connector, exit);
        em.SetComponentData(lead, new VehicleState { LaneId = connector, Distance = 5, RouteIndex = 1 });
        Assert.IsFalse(Step().HasGrant(2));
        em.SetComponentData(lead, new VehicleState { LaneId = connector, Distance = 8, Speed = 5, RouteIndex = 1 });
        Assert.IsTrue(Step().HasGrant(2));
        Assert.AreEqual(4.2f, em.GetComponentData<VehicleMotionLimit>(next).MaxAdvance, 0.001f);
    }

    [TestCase(0, 7, 20, RoadDirection.West, 6.675f)]
    [TestCase(4, 8, 21, RoadDirection.East, 6.7f)]
    public void GreenTurnPullsUpAndWaitsForExitWalkerThenClearsOnYellow(
        int approach, int connector, int exit, RoadDirection crossing, float stop)
    {
        Build();
        var car = Add(1, 28, approach, connector, exit);
        byte arm = (byte)(1 << (int)crossing);
        var signal = em.GetComponentData<JunctionSignal>(light);
        signal.OccupiedArms = (byte)(arm | 1);
        em.SetComponentData(light, signal);
        Assert.AreEqual(0, Step().GrantCount, "Waiting must happen behind an occupied entry.");
        signal.OccupiedArms = arm;
        em.SetComponentData(light, signal);
        signal = Step();
        Assert.IsTrue(signal.IsWaitingTurn(1));
        Assert.AreEqual(1, signal.VehicleArms);
        Assert.AreEqual(stop + 2f, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        em.SetComponentData(car, new VehicleState { LaneId = connector, RouteIndex = 1, Distance = stop });
        signal.Phase = SignalPhase.NorthSouthYellow;
        em.SetComponentData(light, signal);
        var waiting = Step();
        Assert.IsTrue(waiting.IsWaitingTurn(1));
        Assert.IsTrue(waiting.EntryCleared(1));
        Assert.AreEqual(0, waiting.VehicleArms);
        Assert.AreEqual(0f, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        signal.OccupiedArms = 0;
        em.SetComponentData(light, signal);
        signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && !signal.IsWaitingTurn(1));
        Assert.AreEqual(arm, signal.VehicleArms);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(car).TargetSpeed, 0f);
    }

    [Test]
    public void LargeRightTurnPullsForwardButKeepsItsEntryClosedUntilTheRearClears()
    {
        Build();
        var truck = Add(1, 26.7f, 0, 7, 20);
        em.SetComponentData(truck, new VehicleSize { Length = 6.6f, Width = 2.45f });
        var signal = em.GetComponentData<JunctionSignal>(light);
        signal.RequestedArms = 1 << (int)RoadDirection.West;
        signal.OccupiedArms = 1 << (int)RoadDirection.North;
        em.SetComponentData(light, signal);
        Assert.AreEqual(0, Step().GrantCount);
        Assert.Less(em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance, 0.001f);
        signal.OccupiedArms = 0;
        em.SetComponentData(light, signal);
        Assert.IsTrue(Step().IsWaitingTurn(1));
        float stop = em.GetComponentData<VehicleMotionLimit>(truck).MaxAdvance - 3.3f;
        Assert.That(stop, Is.InRange(5f, 6f));
        em.SetComponentData(truck, new VehicleState { LaneId = 7, RouteIndex = 1, Distance = stop });
        signal = Step();
        Assert.IsTrue(signal.IsWaitingTurn(1));
        Assert.IsFalse(signal.EntryCleared(1));
        Assert.AreEqual(1, signal.VehicleArms);
        signal.RequestedArms = 0;
        em.SetComponentData(light, signal);
        Assert.IsTrue(Step().HasGrant(1));
    }

    [TestCase(true, 11, 9)]
    [TestCase(false, 11, 9)]
    [TestCase(true, 19, 15)]
    [TestCase(false, 19, 15)]
    public void OpposingTurnsUseIndependentLanesEvenIfTheOtherCarAlreadyEntered(bool leftFirst, int inner, int curb)
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, inner);
        var right = Add(2, 28, 1, 7, curb);
        em.SetComponentData(leftFirst ? left : right, new VehicleState
            { LaneId = leftFirst ? 8 : 7, RouteIndex = 1, Distance = 8, Speed = 5 });
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
        Assert.IsFalse(signal.IsWaitingTurn(1));
    }

    [TestCase(7, 7f, false, true)]   // In the curb lane.
    [TestCase(7, 3f, false, false)]  // Already walking away from the curb lane.
    [TestCase(7, 2f, true, true)]    // About to reach the curb lane.
    [TestCase(7, -9f, true, false)]  // Several lanes away, enough time to finish.
    [TestCase(8, 3f, true, true)]    // In the inner lane.
    [TestCase(8, 8f, true, false)]   // Beyond the inner lane.
    public void TurnChecksTheWalkersDirectionAndDistance(int connector, float across, bool outbound, bool wait)
    {
        Build();
        bool right = connector == 7;
        var car = Add(1, 28, right ? 0 : 4, connector, right ? 20 : 21);
        em.SetComponentData(light, new JunctionSignal { RoadIndex = 1, OccupiedArms = (byte)(right ? 8 : 2) });
        var staged = Step();
        Assert.IsTrue(staged.IsWaitingTurn(1));
        em.SetComponentData(car, new VehicleState { LaneId = connector, RouteIndex = 1, Distance = 6.65f });
        int sign = right ? 1 : -1; // West arm's outgoing curb is north.
        float start = outbound ? -11.63f : 11.63f;
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var paths = ref builder.ConstructRoot<PedestrianGraph>();
        builder.Construct(ref paths.Segments, new WalkSegment
        {
            RoadIndex = 1, CrosswalkMask = (byte)(right ? 8 : 2),
            Start = new float3(-12.25f * sign, 0, sign * start),
            End = new float3(-12.25f * sign, 0, -sign * start), Length = 23.26f
        });
        using var walks = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);
        em.SetComponentData(em.CreateEntity(typeof(PedestrianNetwork)), new PedestrianNetwork { Graph = walks });
        var walker = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(walker, new PedestrianState
            { Crossing = true, Speed = 2.4f, Distance = math.abs(across - start) });
        var observe = world.CreateSystem<PedestrianRequestSystem>();
        observe.Update(world.Unmanaged);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1));
        Assert.AreEqual(wait, signal.IsWaitingTurn(1));
        Assert.AreEqual(right ? 8 : 2, signal.OccupiedArms);
        Assert.AreEqual(wait, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance < 0.1f);
        em.SetComponentData(walker, new PedestrianState { Crossing = true, Speed = 2.4f,
            Distance = math.abs((right ? 6f : 3f) - start) });
        em.SetComponentData(light, staged);
        observe.Update(world.Unmanaged);
        Assert.IsTrue(Step().IsWaitingTurn(1), "A fresh near-lane conflict must replace the last snapshot.");
        if (right && across == -9f)
        {
            em.SetComponentData(car, new VehicleState { LaneId = connector, RouteIndex = 1, Distance = 0.2f });
            foreach (float x in new[] { -6f, -9f })
            {
                em.SetComponentData(light, staged);
                em.SetComponentData(walker, new PedestrianState { Crossing = true, Speed = 2.4f,
                    Distance = math.abs(x - start) });
                observe.Update(world.Unmanaged);
                Assert.AreEqual(x == -6f, Step().IsWaitingTurn(1), "A longer gap is needed at the start of the bend.");
            }
        }
    }

    [TestCase(0, 7, 20)]
    [TestCase(4, 8, 21)]
    public void TurnWaitsForTheLastWalkerInTheRoadButNotForTheFarSidewalk(int entry, int turn, int exit)
    {
        Build();
        Add(1, 28, entry, turn, exit);
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var paths = ref builder.ConstructRoot<PedestrianGraph>();
        builder.Construct(ref paths.Segments, new WalkSegment
        {
            RoadIndex = 1, CrosswalkMask = 1, SharedCorner = true,
            Start = new float3(-11.51f, 0, 12.25f), End = new float3(11.51f, 0, 12.25f), Length = 23.02f
        });
        using var walks = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);
        em.SetComponentData(em.CreateEntity(typeof(PedestrianNetwork)), new PedestrianNetwork { Graph = walks });
        var observe = world.CreateSystem<PedestrianRequestSystem>();
        var first = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(first, new PedestrianState { Crossing = true, Distance = 22.91f });
        observe.Update(world.Unmanaged);
        var signal = Step();
        Assert.AreEqual(1, signal.OccupiedArms);
        Assert.IsTrue(signal.HasGrant(1));
        var second = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(second, new PedestrianState { Crossing = true, Distance = 6f });
        observe.Update(world.Unmanaged);
        Assert.IsFalse(Step().HasGrant(1));
    }

    [TestCase(1, -7f, true,  false, false)]
    [TestCase(1, -7f, false, false, true)]
    [TestCase(1, -3f, true,  true,  false)]
    [TestCase(1,  1f, true,  true,  true)]
    [TestCase(4,  8f, true,  false, true)]
    [TestCase(4,  2f, false, true,  false)]
    public void LateWalkerClearsOnlyTheThroughLanesAlreadyPassed(int arm, float across, bool outward,
        bool curb, bool inner)
    {
        Build();
        Add(1, 28, 0, 5, 9, 15);
        Add(2, 28, 2, 6, 11, 17);
        float start = outward ? -11.63f : 11.63f;
        int sign = arm == 1 ? 1 : -1;
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var paths = ref builder.ConstructRoot<PedestrianGraph>();
        builder.Construct(ref paths.Segments, new WalkSegment
        {
            RoadIndex = 1, CrosswalkMask = (byte)arm,
            Start = new float3(sign * start, 0, sign * 12.25f),
            End = new float3(-sign * start, 0, sign * 12.25f), Length = 23.26f
        });
        using var walks = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);
        em.SetComponentData(em.CreateEntity(typeof(PedestrianNetwork)), new PedestrianNetwork { Graph = walks });
        var walker = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(walker, new PedestrianState { Crossing = true, Distance = math.abs(across - start) });
        var observe = world.CreateSystem<PedestrianRequestSystem>();
        observe.Update(world.Unmanaged);
        var signal = Step();
        Assert.AreEqual(arm, signal.OccupiedArms);
        Assert.AreEqual(curb, signal.HasGrant(1));
        Assert.AreEqual(inner, signal.HasGrant(2));
        Assert.IsFalse(signal.IsWaitingTurn(1) || signal.IsWaitingTurn(2));
        // A second walker just starting the same path blocks both lanes.
        var next = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(next, new PedestrianState { Crossing = true, Distance = 0.5f });
        observe.Update(world.Unmanaged);
        Assert.Zero(Step().GrantCount);
    }

    [TestCase(9)]
    [TestCase(11)]
    public void RollingMergeFollowsEitherLeaderIfItBrakesAfterAdmission(int lane)
    {
        Build();
        var car = Add(1, 28, 0, 5, 13, 17);
        var ahead = Add(2, 17, lane, lane == 9 ? 15 : 17);
        em.SetComponentData(ahead, new VehicleState { LaneId = lane, Distance = 17f, Speed = 7f });
        Assert.IsTrue(Step().HasGrant(1));
        em.SetComponentData(car, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 6f });
        em.SetComponentData(ahead, new VehicleState { LaneId = lane, Distance = 17f });
        Step();
        Assert.AreEqual(4.2f, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance, 0.001f);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(ahead).MaxAdvance, 0f);
    }

    [Test]
    public void LeftStagesBesideOpposingRightAndRechecksTheSharedExitBeforeMerging()
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, 14, 15);
        var right = Add(2, 28, 1, 7, 9, 15);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(2) && signal.IsWaitingTurn(1));
        em.SetComponentData(left, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 6.7f });
        em.SetComponentData(right, new VehicleState { LaneId = 9, RouteIndex = 2, Distance = 5, Speed = 5 });
        Assert.IsTrue(Step().IsWaitingTurn(1));
        Assert.AreEqual(0f, em.GetComponentData<VehicleMotionLimit>(left).MaxAdvance);
        em.SetComponentData(right, new VehicleState { LaneId = 9, RouteIndex = 2, Distance = 14, Speed = 5 });
        Assert.IsFalse(Step().IsWaitingTurn(1));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(left).TargetSpeed, 0f);
    }

    [Test]
    public void StraightFollowerUsesLeaderSpeedWithoutBorrowingBumperSpace()
    {
        Build();
        var follower = Add(1, 10, 0, 5, 9);
        var lead = Add(2, 20, 0, 5, 9);
        Step();
        var stopped = em.GetComponentData<VehicleMotionLimit>(follower);
        em.SetComponentData(lead, new VehicleState { LaneId = 0, Distance = 20, Speed = 8 });
        Step();
        var rolling = em.GetComponentData<VehicleMotionLimit>(follower);
        Assert.AreEqual(4.2f, stopped.MaxAdvance, 0.001f);
        Assert.AreEqual(stopped.MaxAdvance, rolling.MaxAdvance);
        Assert.Greater(rolling.TargetSpeed, stopped.TargetSpeed);
    }

    [Test]
    public void LeftStillOnStraightLeadInRechecksNewlyReadyOncomingQueue()
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, 21);
        Assert.False(Step().IsWaitingTurn(1));
        em.SetComponentData(left, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 2, Speed = 4 });
        Add(2, 28, 1, 6, 11);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(2) && signal.IsWaitingTurn(1));
        Assert.AreEqual(4.7f, em.GetComponentData<VehicleMotionLimit>(left).MaxAdvance, 0.001f);
    }

    [Test]
    public void OlderLeftTurnWaitsInsideUntilOpposingThroughTrafficClears()
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, 21);
        var through = Add(2, 28, 1, 6, 11);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(2) && signal.IsWaitingTurn(1));
        em.SetComponentData(left, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 6.7f });
        em.SetComponentData(through, new VehicleState { LaneId = 6, RouteIndex = 1, Distance = 24 });
        Assert.IsTrue(Step().IsWaitingTurn(1));
        Assert.AreEqual(0f, em.GetComponentData<VehicleMotionLimit>(left).MaxAdvance);
        em.SetComponentData(through, new VehicleState { LaneId = 6, RouteIndex = 1, Distance = 29.5f });
        Assert.IsFalse(Step().IsWaitingTurn(1), "The rear is beyond the entire swept arc.");
        em.SetComponentData(through, new VehicleState { LaneId = 11, RouteIndex = 2, Distance = 3 });
        Assert.IsFalse(Step().IsWaitingTurn(1));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(left).TargetSpeed, 0f);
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

    [TestCase(false)]
    [TestCase(true)]
    public void NorthboundGreenClearsBesideAWestCrosswalkAndWaitingRightTurn(bool parallel)
    {
        Build(parallel: parallel, northbound: true);
        var truck = Add(1, 26.7f, 0, 7, 20);
        em.SetComponentData(truck, new VehicleSize { Length = 6.6f, Width = 2.45f });
        var car = Add(2, 28, 3, 6, 12);
        var signal = em.GetComponentData<JunctionSignal>(light);
        signal.OccupiedArms = (byte)(1 << (int)RoadDirection.West);
        em.SetComponentData(light, signal);
        Assert.IsTrue(Step().IsWaitingTurn(1));
        em.SetComponentData(truck, new VehicleState { LaneId = 7, RouteIndex = 1, Distance = 5.9f });
        signal = Step();
        Assert.IsTrue(signal.IsWaitingTurn(1) && signal.HasGrant(2));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(car).TargetSpeed, 0);
        signal.OccupiedArms |= (byte)(1 << (int)RoadDirection.North);
        em.SetComponentData(light, signal);
        signal = Step();
        Assert.IsFalse(signal.HasGrant(2));
        Assert.AreEqual(ThroughHold.Crossing, signal.HoldFor(RoadDirection.South, true));
        Assert.Zero(em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
    }

    [Test]
    public void ThroughCarFollowsARightTurnAsSoonAsItsRearClearsTheLane()
    {
        Build();
        var turn = Add(1, 28, 0, 7, 20);
        var follower = Add(2, 28, 0, 5, 9, 15);
        em.SetComponentData(turn, new VehicleState { LaneId = 7, Distance = 6.7f, RouteIndex = 1 });
        Assert.IsFalse(Step().HasGrant(2));
        em.SetComponentData(turn, new VehicleState { LaneId = 7, Distance = 10, RouteIndex = 1 });
        Assert.IsTrue(Step().HasGrant(2));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(follower).TargetSpeed, 0);
    }

    [TestCase(10, false)]
    [TestCase(12, true)]
    public void ACommittedRightOnRedKeepsItsIdentityBesideAnIndependentGreen(int exitLane, bool independent)
    {
        Build(northbound: true, eastRight: true);
        var right = Add(3, 28, 1, 7, 10);
        em.SetComponentData(right, new VehicleState { LaneId = 7, Distance = 7, RouteIndex = 1 });
        var lightState = new JunctionSignal { RoadIndex = 1, OccupantTripId = 3, RightOnRedTripId = 3 };
        em.SetComponentData(light, lightState);
        Add(1, 28, 0, 5, 9);
        Add(2, 28, 3, 6, exitLane);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(3));
        Assert.AreEqual(independent, signal.HasGrant(2));
        Assert.AreEqual(3, signal.RightOnRedTripId);
        var next = Step();
        Assert.IsTrue(next.HasGrant(1) && next.HasGrant(3));
        Assert.AreEqual(3, next.RightOnRedTripId);
    }

    [Test]
    public void CommittedCrossStreetRightDoesNotHoldTheMedianLeft()
    {
        Build(eastRight: true);
        var right = Add(3, 28, 1, 7, 10);
        em.SetComponentData(right, new VehicleState { LaneId = 7, Distance = 7, RouteIndex = 1 });
        em.SetComponentData(light, new JunctionSignal { RoadIndex = 1, OccupantTripId = 3, RightOnRedTripId = 3 });
        var left = Add(1, 28, 4, 8, 11);
        var signal = Step();
        Assert.AreEqual(3, signal.RightOnRedTripId);
        Assert.IsTrue(signal.HasGrant(3) && signal.HasGrant(1) && !signal.IsWaitingTurn(1));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(left).TargetSpeed, 0f);
    }

    [Test]
    public void LeftQueueFollowsAcrossTheSameArcBeforeALaterLaneChange()
    {
        Build();
        var first = Add(1, 28, 4, 8, 14, 15);
        em.SetComponentData(first, new VehicleState { LaneId = 8, RouteIndex = 1, Distance = 11 });
        Add(2, 28, 4, 8, 11, 17);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
        Add(3, 5, 9, 15);
        Assert.IsFalse(Step().HasGrant(2));
    }

    [Test]
    public void LeftStagesWhenOpposingRightNeedsTheInnerLane()
    {
        Build(opposing: true);
        var left = Add(1, 28, 4, 8, 11, 17);
        Add(2, 28, 1, 7, 13, 17);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(2) && signal.IsWaitingTurn(1));
        Assert.AreEqual(8.7f, em.GetComponentData<VehicleMotionLimit>(left).MaxAdvance, 0.001f);
    }

    [Test]
    public void GreenRightUsesTheCornerAsSoonAsTheThroughLeaderClearsIt()
    {
        Build();
        var leader = Add(1, 28, 0, 5, 9);
        var right = Add(2, 28, 0, 7, 20);
        em.SetComponentData(leader, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 12 });
        Assert.IsFalse(Step().HasGrant(2));
        em.SetComponentData(leader, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 15 });
        Assert.IsTrue(Step().HasGrant(2));
        Assert.GreaterOrEqual(em.GetComponentData<VehicleMotionLimit>(right).TargetSpeed, 5.5f);
    }

    [TestCase(0f)]
    [TestCase(5.5f)]
    public void UnobstructedGreenRightHasNoDwellAtTheLine(float speed)
    {
        Build();
        var right = Add(1, 28, 0, 7, 20);
        em.SetComponentData(right, new VehicleState { LaneId = 0, Distance = 28, Speed = speed });
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1));
        Assert.IsFalse(signal.IsWaitingTurn(1));
        Assert.Zero(signal.RightOnRedTripId);
        var limit = em.GetComponentData<VehicleMotionLimit>(right);
        Assert.GreaterOrEqual(limit.TargetSpeed, 5.5f);
        Assert.Greater(limit.MaxAdvance, 2f);
        Assert.Greater(KinematicMovementSystem.Propose(speed, limit.TargetSpeed, 4.8f, 6f, 0.05f).Advance, 0f);
    }

    [TestCase(13, 9)]
    [TestCase(9, 13)]
    public void GreenRightCanFollowAnotherRightBeforeAPlannedShift(int first, int second)
    {
        Build();
        var leader = Add(1, 28, 0, 7, first);
        var right = Add(2, 28, 0, 7, second);
        em.SetComponentData(leader, new VehicleState { LaneId = 7, RouteIndex = 1, Distance = 8 });
        var block = Add(3, 10, 11);
        Assert.IsFalse(Step().HasGrant(2));
        em.DestroyEntity(block);
        Assert.IsTrue(Step().HasGrant(2));
        Assert.AreEqual(4.2f, em.GetComponentData<VehicleMotionLimit>(right).MaxAdvance, 0.001f);
    }

    [Test]
    public void FarApproachCannotHoldAMergeAgainstALeaderAlreadyAtTheLine()
    {
        Build();
        Add(1, 4, 0, 5, 13, 17);
        Assert.IsTrue(Step().HasGrant(1));
        Add(2, 28, 2, 6, 11, 17);
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(2));
        Assert.IsFalse(signal.HasGrant(1));
    }

    [TestCase(false, 9, 13)]
    [TestCase(true, 13, 9)]
    [TestCase(true, 13, 13)]
    public void SameThroughLaneCanFollowBeforeAPlannedMerge(bool parallel, int firstExit, int secondExit)
    {
        Build(parallel: parallel);
        var lead = Add(1, 28, 0, 5, firstExit, firstExit == 9 ? 15 : 17);
        em.SetComponentData(lead, new VehicleState { LaneId = 5, Distance = 12, RouteIndex = 1 });
        var following = Add(2, 28, 0, 5, secondExit, secondExit == 9 ? 15 : 17);
        var blockage = Add(3, 12, 9, 15);
        Assert.IsFalse(Step().HasGrant(2));
        em.DestroyEntity(blockage);
        Assert.IsTrue(Step().HasGrant(2));
        Assert.AreEqual(8.2f, em.GetComponentData<VehicleMotionLimit>(following).MaxAdvance, 0.001f);
    }

    [TestCase(13, 11)]
    [TestCase(9, 14)]
    [TestCase(13, 14)]
    public void AdjacentMergeRequiresAStaggerAndTracksTheLeaderIfItStops(int curbExit, int innerExit)
    {
        Build();
        var first = Add(1, 28, 0, 5, curbExit);
        var second = Add(2, 28, 2, 6, innerExit);
        Assert.AreEqual(1, Step().OccupantTripId);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(second).MaxAdvance);
        em.SetComponentData(first, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 4 });
        Assert.IsTrue(Step().HasGrant(2));
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(second).TargetSpeed, 0f);
        em.SetComponentData(first, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 22 });
        em.SetComponentData(second, new VehicleState { LaneId = 6, RouteIndex = 1, Distance = 18 });
        Assert.IsTrue(Step().HasGrant(2));
        Assert.Zero(em.GetComponentData<VehicleMotionLimit>(second).MaxAdvance);
        em.SetComponentData(first, new VehicleState { LaneId = 5, RouteIndex = 1, Distance = 26 });
        Step();
        Assert.AreEqual(1.2f, em.GetComponentData<VehicleMotionLimit>(second).MaxAdvance, 0.001f);
        em.SetComponentData(first, new VehicleState { LaneId = curbExit, RouteIndex = 2, Distance = 4 });
        em.SetComponentData(second, new VehicleState { LaneId = 6, RouteIndex = 1, Distance = 26 });
        Step();
        Assert.LessOrEqual(em.GetComponentData<VehicleMotionLimit>(second).MaxAdvance, 1.201f);
    }

    [TestCase(9, 11)]
    [TestCase(11, 9)]
    public void FollowingStraightReservesOnlyItsOwnRankBehindAWeave(int exit, int opposite)
    {
        Build();
        var leader = Add(1, 28, 0, 5, 13, 17);
        em.SetComponentData(leader, new VehicleState { LaneId = 5, Distance = 14, RouteIndex = 1 });
        if (exit == 9) Add(2, 28, 0, 5, 9, 15);
        else Add(2, 28, 2, 6, 11, 17);
        // Room for only the weaving leader in the other lane.
        var obstacle = Add(3, 12, opposite);
        Assert.IsTrue(Step().HasGrant(2));
        em.SetComponentData(obstacle, new VehicleState { LaneId = opposite, Distance = 8 });
        Assert.IsFalse(Step().HasGrant(2), "Never sacrifice the leader's sweep space.");
        var route = em.GetBuffer<RouteLane>(obstacle);
        route[0] = new RouteLane { LaneId = exit };
        em.SetComponentData(obstacle, new VehicleState { LaneId = exit, Distance = 12 });
        Assert.IsFalse(Step().HasGrant(2), "Both cars need room in the follower's lane.");
    }

    [TestCase(9, 25f)]
    [TestCase(11, 25f)]
    [TestCase(15, 1.9f)]
    [TestCase(17, 1.9f)]
    [TestCase(19, 1.9f)]
    public void AStoppedLeaderOnlyBlocksAMergeWhenItConsumesTheAvailableStorage(int lane, float distance)
    {
        Build();
        var waiting = Add(1, 28, 0, 5, 13, 17);
        var blocker = Add(2, distance, lane);
        Assert.IsTrue(Step().HasGrant(1));
        em.SetComponentData(blocker, new VehicleState { LaneId = lane == 15 || lane == 9 ? 9 : 11, Distance = 8 });
        var route = em.GetBuffer<RouteLane>(blocker);
        route[0] = new RouteLane { LaneId = em.GetComponentData<VehicleState>(blocker).LaneId };
        Assert.IsFalse(Step().HasGrant(1));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(waiting).MaxAdvance);
        em.DestroyEntity(blocker);
        Assert.IsTrue(Step().HasGrant(1));
    }

    [TestCase(false)]
    [TestCase(true)]
    public void MovingCrossoverLetsFollowingTrafficUseTheGapOnGreen(bool parallel)
    {
        Build(parallel: parallel);
        var a = Add(1, 28, 0, 5, 9, 15);
        var b = Add(2, 28, 2, 6, 11, 17);
        var shift = Add(3, 0, 0, 5, 13, 17);
        em.SetComponentData(shift, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 7, Speed = 6 });
        Assert.Zero(Step().GrantCount);
        em.SetComponentData(shift, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 16, Speed = 6 });
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1) && signal.HasGrant(2));
        em.SetComponentData(shift, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 16 });
        em.SetComponentData(a, new VehicleState { LaneId = 9, RouteIndex = 2, Distance = 4 });
        em.SetComponentData(b, new VehicleState { LaneId = 11, RouteIndex = 2, Distance = 4 });
        Step();
        Assert.AreEqual(5.2f, em.GetComponentData<VehicleMotionLimit>(a).MaxAdvance, 0.001f);
        Assert.AreEqual(5.2f, em.GetComponentData<VehicleMotionLimit>(b).MaxAdvance, 0.001f);
    }

    [TestCase(false)]
    [TestCase(true)]
    public void StoppedCrossoverReservesBothLanesOnlyAsFarBackAsItsBumper(bool parallel)
    {
        Build(parallel: parallel);
        Add(1, 28, 0, 5, 9, 15);
        Add(2, 28, 2, 6, 11, 17);
        var shifting = Add(3, 0, 0, 5, 13, 17);
        em.SetComponentData(shifting, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 8 });
        Assert.AreEqual(0, Step().OccupantTripId);
        em.SetComponentData(shifting, new VehicleState { LaneId = 13, RouteIndex = 2, Distance = 27 });
        Assert.AreEqual(2, Step().GrantCount);
        em.SetComponentData(shifting, new VehicleState { LaneId = 17, RouteIndex = 3, Distance = 1.9f });
        Assert.AreEqual(2, Step().GrantCount);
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
