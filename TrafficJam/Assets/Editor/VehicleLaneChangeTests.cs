#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class VehicleLaneChangeTests
{
    World world;
    EntityManager em;
    SystemHandle plan, traffic, progress, finish;
    BlobAssetReference<RoadGraph> graph;
    Entity signal;

    // Two parallel straights lead into separate connectors for the same exit.
    // The two physical paths are 0-2-4-6 and 1-3-5-6.
    void CreateRoad(bool oncoming = false, bool brokenExit = false)
    {
        var tiles = new RoadTile[4];
        var lanes = new RoadLane[7];
        var samples = new RoadSample[14];
        int[] next = { 2, 3, 4, 5, 6, 6 };
        for (int i = 0; i < tiles.Length; ++i)
            tiles[i] = new RoadTile
            {
                FirstLane = i * 2, LaneCount = (ushort)(i == 3 ? 1 : 2), SpeedLimitKph = 36,
                Type = i == 2 ? RoadAuthoring.RoadType.Intersection : RoadAuthoring.RoadType.Straight
            };
        for (int i = 0; i < lanes.Length; ++i)
        {
            int road = i / 2;
            float3 start = new float3(4 * (i % 2), 0, road == 0 ? 0 : 60 + road * 20);
            float3 end = start + new float3(0, 0, road == 0 ? 80 : 20);
            if (road == 2) end.x = 0;
            bool reverse = oncoming && i == 1;
            if (reverse) (start, end) = (end, start);
            float length = math.distance(start, end);
            lanes[i] = new RoadLane
            {
                RoadIndex = road, FirstSample = 2 * i, SampleCount = 2, Length = length, FirstSuccessor = i,
                SuccessorCount = (ushort)(i == 6 || (brokenExit && i == 5) ? 0 : 1),
                DirectionKey = reverse ? DirectionByteCodec.Pack(RoadDirection.South, RoadDirection.North) :
                    DirectionByteCodec.Pack(RoadDirection.North, RoadDirection.South)
            };
            samples[2 * i] = new RoadSample { Position = start };
            samples[2 * i + 1] = new RoadSample { Position = end, Distance = length };
        }
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var root = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref root.Roads, tiles);
        builder.Construct(ref root.Lanes, lanes);
        builder.Construct(ref root.Samples, samples);
        builder.Construct(ref root.Successors, next);
        builder.Construct(ref root.LaneChanges, LaneChangeBaker.FindLinks(tiles, lanes, samples));
        graph = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        world = new World("Lateral reservations");
        world.SetTime(new TimeData(0.75, 0.75f));
        em = world.EntityManager;
        var config = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings));
        em.SetComponentData(config, new RoadNetwork { Graph = graph });
        em.SetComponentData(config, new TrafficSettings
        {
            CruiseSpeed = 10, VehicleLength = 4, MinGap = 2.5f, Braking = 6,
            GreenSeconds = 10, YellowSeconds = 2, ClearanceSeconds = 1
        });
        signal = em.CreateEntity(typeof(JunctionSignal));
        em.SetComponentData(signal, new JunctionSignal { RoadIndex = 2 });
        plan = world.CreateSystem<VehicleLaneChangeSystem>();
        traffic = world.CreateSystem<VehicleTrafficSystem>();
        progress = world.CreateSystem<VehicleProgressSystem>();
        finish = world.CreateSystem<VehicleLaneChangePoseSystem>();
    }

    [TearDown]
    public void Dispose()
    {
        world?.Dispose();
        if (graph.IsCreated) graph.Dispose();
    }

    Entity Add(uint id, int lane, float distance, float speed)
    {
        var car = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleSize), typeof(VehicleState), typeof(RouteLane),
            typeof(VehicleLaneChange), typeof(VehicleMotionLimit), typeof(VehicleMotion), typeof(LocalTransform));
        em.SetComponentData(car, new VehicleTrip { Id = id, StartLane = lane, DestinationLane = 6, Status = TripStatus.Driving });
        em.SetComponentData(car, new VehicleSize { Length = 4f, Width = 2f });
        em.SetComponentData(car, new VehicleState { LaneId = lane, Distance = distance, Speed = speed });
        em.SetComponentData(car, LocalTransform.FromPosition(4f * (lane % 2), 0, distance));
        var route = em.GetBuffer<RouteLane>(car);
        for (int i = lane; i < 6; i += 2) route.Add(new RouteLane { LaneId = i });
        route.Add(new RouteLane { LaneId = 6 });
        return car;
    }

    [Test]
    public void ReservesBothLanesDuringSweepAndRejoinsThePlannedExit()
    {
        CreateRoad();
        Assert.AreEqual(4, graph.Value.LaneChanges.Length);
        var car = Add(1, 0, 20, 6);
        Add(2, 0, 34, 2);
        var follower = Add(3, 1, 10, 4);
        plan.Update(world.Unmanaged);
        traffic.Update(world.Unmanaged);
        Assert.AreEqual(3.5f, em.GetComponentData<VehicleMotionLimit>(follower).MaxAdvance);
        Assert.AreEqual(7.5f, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        em.SetComponentData(car, new VehicleMotion { Advance = 2, Speed = 6 });
        progress.Update(world.Unmanaged);
        finish.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(car).Active);
        Assert.Less(math.distance(new float3(2, 0, 22), em.GetComponentData<LocalTransform>(car).Position), 0.0001f);
        Assert.AreEqual(0, em.GetComponentData<VehicleState>(car).LaneId);

        // Even a replacement provider cannot push through a closer target-lane leader.
        Add(4, 1, 30, 0);
        plan.Update(world.Unmanaged);
        traffic.Update(world.Unmanaged);
        Assert.AreEqual(1.5f, em.GetComponentData<VehicleMotionLimit>(car).MaxAdvance);
        em.SetComponentData(car, new VehicleMotion { Advance = 50, Speed = 10 });
        progress.Update(world.Unmanaged);
        finish.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
        Assert.Less(math.distance(new float3(4, 0, 23.5f), em.GetComponentData<LocalTransform>(car).Position), 0.0001f);
        Assert.AreEqual(1, em.GetComponentData<VehicleState>(car).RouteIndex);
        Assert.AreEqual(1, em.GetComponentData<VehicleState>(car).LaneId);
        var route = em.GetBuffer<RouteLane>(car);
        int[] expected = { 0, 1, 3, 5, 6 };
        Assert.AreEqual(expected.Length, route.Length);
        for (int i = 0; i < expected.Length; i++) Assert.AreEqual(expected[i], route[i].LaneId);
    }

    [TestCase(true, false)]
    [TestCase(false, true)]
    public void RejectsOncomingOrDisconnectedAlternatives(bool oncoming, bool brokenExit)
    {
        CreateRoad(oncoming, brokenExit);
        if (oncoming) Assert.AreEqual(2, graph.Value.LaneChanges.Length);
        var car = Add(1, 0, 20, 6);
        Add(2, 0, 34, 2);
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
    }

    [TestCase(12, 10)] // A faster follower is closing.
    [TestCase(27, 2)]  // The target leader is too close.
    public void RequiresForwardAndRearClearance(float distance, float speed)
    {
        CreateRoad();
        var car = Add(1, 0, 20, 6);
        Add(2, 0, 34, 2);
        Add(3, 1, distance, speed);
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
    }

    [Test]
    public void HonorsExistingGrantsAndNeverChangesOnTheImmediateApproach()
    {
        CreateRoad();
        var granted = Add(1, 0, 20, 6);
        Add(2, 0, 34, 2);
        var approach = Add(3, 2, 7, 2);
        Add(4, 2, 16, 0);
        em.SetComponentData(signal, new JunctionSignal { RoadIndex = 2, OccupantTripId = 1 });
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(granted).Active);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(approach).Active);
        Assert.IsTrue(em.GetComponentData<JunctionSignal>(signal).HasGrant(1));
    }

    [Test]
    public void DeferredCurbPickupKeepsItsLaneClear()
    {
        CreateRoad();
        var demand = em.CreateEntity(typeof(TrafficDemand));
        em.AddBuffer<DepartureGate>(demand).Add(new DepartureGate { Lane = 1 });
        var car = Add(1, 0, 20, 6);
        Add(2, 0, 34, 2);
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
    }

    [Test]
    public void CompetingChangesOnOneTileGoToTheOldestTrip()
    {
        CreateRoad();
        var younger = Add(5, 0, 20, 6);
        Add(6, 0, 34, 2);
        var older = Add(2, 0, 45, 6);
        Add(3, 0, 59, 2);
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(younger).Active);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(older).Active);
    }
}
#endif
