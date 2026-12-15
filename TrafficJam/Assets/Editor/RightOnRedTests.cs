#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;

public class RightOnRedTests
{
    BlobAssetReference<RoadGraph> graph;
    World world;
    EntityManager em;
    Entity junction;
    SystemHandle traffic;

    [SetUp]
    public void CreateJunction()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var root = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref root.Roads, new RoadTile { SpeedLimitKph = 36 },
            new RoadTile { Type = RoadAuthoring.RoadType.Intersection, SpeedLimitKph = 36 });
        var lanes = builder.Allocate(ref root.Lanes, 10);
        for (int i = 0; i < lanes.Length; i++) lanes[i] = new RoadLane { Length = 20 };
        lanes[1] = Connector(RoadDirection.East, RoadDirection.North);
        lanes[4] = Connector(RoadDirection.North, RoadDirection.South);
        lanes[6] = Connector(RoadDirection.East, RoadDirection.West);
        lanes[7] = Connector(RoadDirection.East, RoadDirection.South);
        lanes[9] = Connector(RoadDirection.West, RoadDirection.South);
        graph = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        world = new World("Right on red");
        world.SetTime(new TimeData(0.25, 0.25f));
        traffic = world.CreateSystem<VehicleTrafficSystem>();
        em = world.EntityManager;
        junction = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings), typeof(JunctionSignal));
        em.SetComponentData(junction, new RoadNetwork { Graph = graph });
        em.SetComponentData(junction, new JunctionSignal { RoadIndex = 1 });
        em.SetComponentData(junction, new TrafficSettings
        {
            GreenSeconds = 20, YellowSeconds = 2, ClearanceSeconds = 1, WalkSeconds = 5,
            CruiseSpeed = 10, Braking = 6, MinGap = 2.5f, VehicleLength = 4, AllowRightOnRed = true
        });
    }

    [TearDown]
    public void Dispose()
    {
        world.Dispose();
        graph.Dispose();
    }

    static RoadLane Connector(RoadDirection from, RoadDirection to) => new RoadLane
    {
        RoadIndex = 1, Length = 20, DirectionKey = DirectionByteCodec.Pack(to, from)
    };

    Entity AddCar(uint id, float dwell, params int[] lanes)
    {
        var car = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize),
            typeof(RouteLane), typeof(VehicleMotionLimit));
        em.SetComponentData(car, new VehicleTrip { Id = id, Status = TripStatus.Driving });
        em.SetComponentData(car, new VehicleSize { Length = 4 });
        em.SetComponentData(car, new VehicleState { LaneId = lanes[0], Distance = 18, RedStopTime = dwell });
        var route = em.GetBuffer<RouteLane>(car);
        foreach (int lane in lanes) route.Add(new RouteLane { LaneId = lane });
        return car;
    }

    JunctionSignal Step()
    {
        traffic.Update(world.Unmanaged);
        return em.GetComponentData<JunctionSignal>(junction);
    }

    [TestCase(1)] // East to north, right turn on green
    [TestCase(7)] // East to south, left turn on green
    public void GreenTurnYieldsToItsExitEvenBeforeTheWalkerStepsOffTheCurb(int connector)
    {
        var turn = AddCar(1, 0, 0, connector, 2);
        var exit = connector == 1 ? RoadDirection.North : RoadDirection.South;
        byte bit = (byte)(1 << (int)exit);
        em.SetComponentData(junction, new JunctionSignal
        {
            RoadIndex = 1, Phase = SignalPhase.EastWestGreen, RequestedArms = bit
        });
        var signal = Step();
        Assert.IsFalse(signal.HasGrant(1));
        Assert.AreNotEqual(0, signal.OpenArms & bit);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(turn).MaxAdvance);
        signal.RequestedArms = 0;
        signal.OccupiedArms = bit;
        em.SetComponentData(junction, signal);
        Assert.IsFalse(Step().HasGrant(1));
        signal.OccupiedArms = (byte)(JunctionSignal.NorthSouthArms ^ bit);
        em.SetComponentData(junction, signal);
        signal = Step();
        Assert.IsTrue(signal.HasGrant(1), "The opposite crosswalk does not conflict.");
        Assert.AreEqual(0, signal.OpenArms & bit);
        Assert.AreNotEqual(0, signal.OpenArms & signal.OccupiedArms);
    }

    [Test]
    public void RightOnRedYieldsToCurbRequestWhileParallelThroughTrafficContinues()
    {
        var car = AddCar(1, 0.75f, 0, 1, 2);
        Assert.AreEqual(1, Step().RightOnRedTripId);
        var signal = em.GetComponentData<JunctionSignal>(junction);
        signal.RequestedArms = 1 << (int)RoadDirection.East;
        em.SetComponentData(junction, signal);
        Assert.AreEqual(0, Step().RightOnRedTripId);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        AddCar(2, 0, 3, 4, 5);
        signal = Step();
        Assert.IsTrue(signal.HasGrant(2));
        Assert.AreNotEqual(0, signal.OpenArms & signal.RequestedArms);
    }

    [Test]
    public void CommittedTurnClearsBeforeReleasingOnlyItsConflictingArm()
    {
        var car = AddCar(1, 0.75f, 0, 1, 2);
        var signal = Step();
        signal.RequestedArms = JunctionSignal.EastWestArms;
        em.SetComponentData(junction, signal);
        em.SetComponentData(car, new VehicleState { Distance = 18.5f, Speed = 1 });
        signal = Step();
        Assert.IsTrue(signal.HasGrant(1));
        Assert.AreEqual(1 << (int)RoadDirection.West, signal.OpenArms);
        em.SetComponentData(car, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 2.1f });
        Assert.AreEqual(JunctionSignal.EastWestArms, Step().OpenArms);
    }

    [Test]
    public void GrantRequiresAContinuousThreeQuarterSecondStopAndIsExclusive()
    {
        var car = AddCar(1, 0, 0, 1, 2);
        var opposite = AddCar(2, 0, 8, 9, 5);
        for (int i = 1; i <= 3; i++)
        {
            Assert.AreEqual(0, Step().RightOnRedTripId);
            Assert.AreEqual(i * 0.25f, em.GetComponentData<VehicleState>(car).RedStopTime);
            Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        }
        var signal = Step();
        Assert.AreEqual(1, signal.RightOnRedTripId);
        Assert.AreEqual(1, signal.OccupantTripId);
        Assert.AreEqual(0, signal.SecondTripId);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance, 0);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(opposite).MaxAdvance);
    }

    [TestCase(1, 18f, 0.01f)] // Rolling
    [TestCase(1, 17f, 0f)]    // Too far from the line
    [TestCase(6, 18f, 0f)]    // Straight
    [TestCase(7, 18f, 0f)]    // Left
    public void MovementOrInvalidPositionOrTurnCancelsTheStop(int connector, float distance, float speed)
    {
        var car = AddCar(1, 0, 0, connector, 2);
        em.SetComponentData(car, new VehicleState { Distance = distance, Speed = speed, RedStopTime = 0.75f });
        Assert.IsFalse(Step().HasGrant(1));
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(car).RedStopTime);
    }

    [TestCase(SignalPhase.NorthSouthYellow, false, true)]
    [TestCase(SignalPhase.AllRedToEastWest, false, true)]
    [TestCase(SignalPhase.Walk, false, true)]
    [TestCase(SignalPhase.NorthSouthGreen, true, true)]
    [TestCase(SignalPhase.NorthSouthGreen, false, false)]
    public void ClosedPhasesAndDisabledTurnsPreventEntry(SignalPhase phase, bool occupied, bool enabled)
    {
        var car = AddCar(1, 0.75f, 0, 1, 2);
        var settings = em.GetComponentData<TrafficSettings>(junction);
        settings.AllowRightOnRed = enabled;
        em.SetComponentData(junction, settings);
        em.SetComponentData(junction, new JunctionSignal { RoadIndex = 1, Phase = phase, WalkOccupied = occupied });
        Assert.IsFalse(Step().HasGrant(1));
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(car).RedStopTime);
    }

    [Test]
    public void GreenClearsDwellAndDoesNotRequireARedTurnGrant()
    {
        var car = AddCar(1, 0.5f, 0, 1, 2);
        em.SetComponentData(junction, new JunctionSignal { RoadIndex = 1, Phase = SignalPhase.EastWestGreen });
        var signal = Step();
        Assert.IsTrue(signal.HasGrant(1));
        Assert.AreEqual(0, signal.RightOnRedTripId);
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(car).RedStopTime);
    }

    [Test]
    public void GreenPriorityAndBlockedExitsAreRecheckedBeforeEntry()
    {
        AddCar(1, 0.75f, 0, 1, 2);
        Assert.AreEqual(1, Step().RightOnRedTripId);
        var priority = AddCar(2, 0, 3, 4, 5);
        var signal = Step();
        Assert.AreEqual(2, signal.OccupantTripId);
        Assert.AreEqual(0, signal.RightOnRedTripId);
        em.DestroyEntity(priority);
        var queue = AddCar(3, 0, 2);
        em.SetComponentData(queue, new VehicleState { LaneId = 2, Distance = 7 });
        Assert.IsFalse(Step().HasGrant(1));
        em.SetComponentData(queue, new VehicleState { LaneId = 2, Distance = 10 });
        Assert.AreEqual(1, Step().RightOnRedTripId);
    }

    [Test]
    public void ExpiredGreenAllowsOnlyTheCommittedTurnToClear()
    {
        var car = AddCar(1, 0.75f, 0, 1, 2);
        AddCar(2, 0.75f, 8, 9, 5);
        var signal = Step();
        signal.Remaining = 0.1f;
        em.SetComponentData(junction, signal);
        em.SetComponentData(car, new VehicleState { Distance = 18.2f, Speed = 1 });
        signal = Step();
        Assert.AreEqual(SignalPhase.NorthSouthGreen, signal.Phase);
        Assert.AreEqual(0f, signal.Remaining);
        Assert.AreEqual(1, signal.RightOnRedTripId);
        Assert.IsFalse(signal.HasGrant(2));
        em.SetComponentData(car, new VehicleState { LaneId = 1, RouteIndex = 1, Distance = 1 });
        signal = Step();
        Assert.AreEqual(SignalPhase.NorthSouthYellow, signal.Phase);
        Assert.AreEqual(1, signal.RightOnRedTripId);
        Assert.IsFalse(signal.HasGrant(2));
    }

    [Test]
    public void CommittedRightKeepsPriorityUntilItsRearClears()
    {
        var car = AddCar(1, 0.75f, 0, 1, 2);
        Assert.AreEqual(1, Step().RightOnRedTripId);
        var priority = AddCar(2, 0, 3, 4, 5);
        em.SetComponentData(car, new VehicleState { Distance = 18.2f, Speed = 1 });
        var signal = Step();
        Assert.AreEqual(1, signal.RightOnRedTripId);
        Assert.AreEqual(0, signal.SecondTripId);
        Assert.AreEqual(0, em.GetComponentData<VehicleMotionLimit>(priority).MaxAdvance);
        em.SetComponentData(car, new VehicleState { LaneId = 1, RouteIndex = 1, Distance = 5 });
        Assert.AreEqual(1, Step().RightOnRedTripId);
        em.SetComponentData(car, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 1.9f });
        Assert.AreEqual(1, Step().RightOnRedTripId);
        em.SetComponentData(car, new VehicleState { LaneId = 2, RouteIndex = 2, Distance = 2.1f });
        signal = Step();
        Assert.AreEqual(0, signal.RightOnRedTripId);
        Assert.AreEqual(2, signal.OccupantTripId);
    }
}
#endif
