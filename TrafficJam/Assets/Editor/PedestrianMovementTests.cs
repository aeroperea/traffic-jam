#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class PedestrianMovementTests
{
    World world;
    EntityManager em;
    SystemHandle requests, movement;
    BlobAssetReference<PedestrianGraph> graph;

    [Test]
    public void WalkRunsWithParallelGreenAndKeepsItsProtectionDuringTheNextGreen()
    {
        var settings = new TrafficSettings { GreenSeconds = 2, YellowSeconds = 1, ClearanceSeconds = 1, WalkSeconds = 1 };
        var signal = new JunctionSignal { WalkRequested = true };
        signal.Advance(1f, settings, false, false);
        Assert.AreEqual(LightState.Green, signal.NorthSouth);
        Assert.AreEqual(JunctionSignal.EastWestArms, signal.OpenArms);
        signal.OccupiedArms = 1 << (int)RoadDirection.East;
        signal.Advance(1f, settings, false, false);
        Assert.AreEqual(LightState.Yellow, signal.NorthSouth);
        Assert.IsFalse(signal.WalkOpen);
        Assert.IsTrue(signal.PedestriansActive);
        signal.Advance(1f, settings, false, false);
        Assert.AreEqual(SignalPhase.AllRedToEastWest, signal.Phase);
        signal.Advance(0.75f, settings, false, false);
        Assert.AreEqual(SignalPhase.AllRedToEastWest, signal.Phase);
        signal.Advance(0.25f, settings, false, false);
        Assert.AreEqual(LightState.Green, signal.EastWest);
        Assert.AreEqual(JunctionSignal.NorthSouthArms, signal.OpenArms);
        Assert.AreNotEqual(0, signal.ProtectedArms & (1 << (int)RoadDirection.East));
        signal.WalkOccupied = false;
        Assert.AreEqual(0, signal.ProtectedArms & (1 << (int)RoadDirection.East));
    }

    [Test]
    public void LongCrossingDefersLateEntryButSlowWalkersCanStartOnFreshGreen()
    {
        var settings = new TrafficSettings { GreenSeconds = 10, YellowSeconds = 1, ClearanceSeconds = 1, WalkSeconds = 8 };
        em.SetComponentData(em.CreateEntity(typeof(TrafficSettings)), settings);
        var walker = Walker(1);
        em.SetComponentData(walker, new PedestrianState { Node = 1, Speed = 1 });
        var light = Signal(23, 1);
        var signal = new JunctionSignal { RoadIndex = 23, Phase = SignalPhase.EastWestGreen };
        signal.Advance(6.5f, settings, false, false);
        Assert.IsTrue(signal.WalkOpen, "The signal is still open for a faster walker.");
        em.SetComponentData(light, signal);
        Move(0.25f);
        AssertWalker(walker, 1, 0, false);

        // Twenty seconds at this pace. The walker should still get a turn.
        em.SetComponentData(walker, new PedestrianState { Node = 1, Speed = 0.3f });
        signal = new JunctionSignal { RoadIndex = 23, Phase = SignalPhase.EastWestGreen };
        signal.Advance(0.25f, settings, false, false);
        em.SetComponentData(light, signal);
        Move(0.25f);
        AssertWalker(walker, 1, 0.075f, true);
    }

    [Test]
    public void BlockedExitKeepsCrossingOccupiedUntilTheWalkerCanLeave()
    {
        var light = Signal(23, 0);
        var crossing = Walker(1, 5.2f, true);
        var blocker = Walker(2, 0.15f);
        em.SetComponentData(blocker, new PedestrianState { Node = 2, Distance = 0.15f });
        Move(0.125f);
        AssertWalker(crossing, 1, 5.2f, true);
        requests.Update(world.Unmanaged);
        AssertSnapshot(light, false, true);
        em.DestroyEntity(blocker);
        Move(0.5f);
        AssertWalker(crossing, 2, 0.2f, false);
        requests.Update(world.Unmanaged);
        AssertSnapshot(light, false, false);
    }

    [Test]
    public void WalkAdmissionClosesWhileExistingWalkersRemainProtectedOnGreen()
    {
        var settings = new TrafficSettings { GreenSeconds = 20, WalkSeconds = 6 };
        var light = new JunctionSignal { RequestedArms = JunctionSignal.EastWestArms };
        light.Advance(5f, settings, false, false);
        Assert.AreEqual(JunctionSignal.EastWestArms, light.OpenArms);
        light.OccupiedArms = 1 << (int)RoadDirection.West;
        light.Advance(2f, settings, false, false);
        Assert.IsTrue(light.WalkClearing);
        Assert.IsFalse(light.WalkOpen);
        Assert.AreEqual(light.OccupiedArms, light.ProtectedArms);
        Assert.AreEqual(LightState.Green, light.NorthSouth);
        light.OccupiedArms = 0;
        Assert.AreEqual(0, light.ProtectedArms);
    }

    [Test]
    public void EastboundWalkerWaitsForEastWestGreenAndFinishesOnYellow()
    {
        var walker = Walker(1);
        var light = Signal(23, 1);
        void Phase(SignalPhase phase)
        {
            em.SetComponentData(light, new JunctionSignal { RoadIndex = 23, Phase = phase, Remaining = 1 });
            Move(0.5f);
        }
        Phase(SignalPhase.NorthSouthGreen);
        AssertWalker(walker, 1, 0f, false);
        Phase(SignalPhase.EastWestGreen);
        AssertWalker(walker, 1, 1f, true);
        Phase(SignalPhase.EastWestYellow);
        AssertWalker(walker, 1, 2f, true);
    }

    [Test]
    public void NoWalkDemandSkipsThePedestrianPhase()
    {
        var settings = new TrafficSettings { GreenSeconds = 1, YellowSeconds = 1, ClearanceSeconds = 1, WalkSeconds = 2 };
        var signal = new JunctionSignal();
        for (int i = 0; i < 6; ++i) signal.Advance(1f, settings, false, false);
        Assert.AreEqual(SignalPhase.NorthSouthGreen, signal.Phase);
        Assert.IsFalse(signal.PedestriansActive);
    }

    [SetUp]
    public void SetUp()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var loop = ref builder.ConstructRoot<PedestrianGraph>();
        // A 20 m circuit with two independently signalled crossings.
        builder.Construct(ref loop.Segments,
            Segment(0, 0, 0, 4, 1, -1), Segment(0, 4, 6, 4, 2, 23),
            Segment(6, 4, 6, 0, 3, -1), Segment(6, 0, 0, 0, 0, 57));
        graph = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);

        world = new World("Pedestrian jobs");
        em = world.EntityManager;
        var network = em.CreateEntity(typeof(PedestrianNetwork));
        em.SetComponentData(network, new PedestrianNetwork { Graph = graph });
        requests = world.CreateSystem<PedestrianRequestSystem>();
        movement = world.CreateSystem<PedestrianMovementSystem>();
    }

    [TearDown]
    public void TearDown()
    {
        world.Dispose();
        graph.Dispose();
    }

    static WalkSegment Segment(float x, float z, float endX, float endZ, int next, int road)
    {
        var start = new float3(x, 1, z);
        var end = new float3(endX, 1, endZ);
        return new WalkSegment
        {
            Start = start, End = end, Length = math.distance(start, end), Next = next, RoadIndex = road
        };
    }

    Entity Walker(int node, float distance = 0f, bool crossing = false)
    {
        var entity = em.CreateEntity(typeof(PedestrianState), typeof(LocalTransform));
        em.SetComponentData(entity, LocalTransform.FromScale(0.75f));
        em.SetComponentData(entity, new PedestrianState
        {
            Node = node, Distance = distance, Speed = 2f, Crossing = crossing
        });
        return entity;
    }

    Entity Signal(int road, float remaining)
    {
        var entity = em.CreateEntity(typeof(JunctionSignal));
        em.SetComponentData(entity, new JunctionSignal
        {
            RoadIndex = road, Phase = SignalPhase.Walk, Remaining = remaining
        });
        return entity;
    }

    void Move(float seconds)
    {
        world.SetTime(new TimeData(world.Time.ElapsedTime + seconds, seconds));
        movement.Update(world.Unmanaged);
    }

    void AssertWalker(Entity entity, int node, float distance, bool crossing)
    {
        var state = em.GetComponentData<PedestrianState>(entity);
        Assert.AreEqual(node, state.Node);
        Assert.AreEqual(distance, state.Distance, 0.0001f);
        Assert.AreEqual(crossing, state.Crossing);
    }

    [Test]
    public void CrowdFormsTwoFilesAndCrossesTogetherOnWalk()
    {
        Assert.AreEqual(20, Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<PedestrianState>());
        Assert.AreEqual(48, Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<WalkSegment>());
        var entry = Segment(-35, 0, 0, 0, 1, -1);
        var cross = Segment(0, 0, 24, 0, 2, 23);
        var exit = Segment(24, 0, 60, 0, 2, -1);
        entry.SideIn = entry.SideOut = cross.SideIn = cross.SideOut = exit.SideIn = exit.SideOut = 2;
        cross.CrosswalkMask = 1;
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var loop = ref builder.ConstructRoot<PedestrianGraph>();
        builder.Construct(ref loop.Segments, entry, cross, exit);
        using var wide = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);
        using var networks = em.CreateEntityQuery(typeof(PedestrianNetwork));
        em.SetComponentData(networks.GetSingletonEntity(), new PedestrianNetwork { Graph = wide });
        var crowd = new Entity[16];
        for (int i = 0; i < crowd.Length; ++i) crowd[i] = Walker(0, 23f - i * 1.05f);
        int peak = 0, front = 0;
        var positions = new float2[crowd.Length];
        for (int tick = 0; tick < 360; ++tick)
        {
            if (tick == 300) Signal(23, 6f);
            Move(0.05f);
            int crossing = 0;
            for (int i = 0; i < crowd.Length; ++i)
            {
                var state = em.GetComponentData<PedestrianState>(crowd[i]);
                var pos = em.GetComponentData<LocalTransform>(crowd[i]).Position.xz;
                if (tick == 299 && state.Node == 1) ++front;
                if (state.Crossing) ++crossing;
                for (int j = 0; j < i; ++j)
                    if (math.distancesq(positions[j], pos) < 0.7f * 0.7f) Assert.Fail($"Overlap on tick {tick}");
                positions[i] = pos;
            }
            if (tick < 300) Assert.Zero(crossing);
            peak = math.max(peak, crossing);
        }
        UnityEngine.Debug.Log($"CROWD FIXTURE {front} at the curb, {peak} entered in three seconds.");
        Assert.AreEqual(2, front);
        Assert.GreaterOrEqual(peak, 6);
    }

    [Test]
    public void StaggeredPairLeavesTheCrossingWithoutPinchingAtTheExit()
    {
        var cross = Segment(0, 0, 24, 0, 1, 23);
        var exit = Segment(24, 0, 60, 0, 1, -1);
        cross.SideIn = cross.SideOut = exit.SideIn = exit.SideOut = 2;
        cross.SharedCorner = true;
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var loop = ref builder.ConstructRoot<PedestrianGraph>();
        builder.Construct(ref loop.Segments, cross, exit);
        using var wide = builder.CreateBlobAssetReference<PedestrianGraph>(Allocator.Persistent);
        using var networks = em.CreateEntityQuery(typeof(PedestrianNetwork));
        em.SetComponentData(networks.GetSingletonEntity(), new PedestrianNetwork { Graph = wide });

        var inside = Walker(0, 18.95f, true);
        var outside = Walker(0, 19.20f, true);
        var outer = em.GetComponentData<PedestrianState>(outside);
        outer.SpreadCm = WalkSegment.WidthCm;
        em.SetComponentData(outside, outer);
        for (int tick = 0; tick < 80; ++tick)
        {
            Move(0.05f);
            float3 a = em.GetComponentData<LocalTransform>(inside).Position;
            float3 b = em.GetComponentData<LocalTransform>(outside).Position;
            Assert.GreaterOrEqual(math.distance(a, b), 0.7f);
        }
        Assert.AreEqual(1, em.GetComponentData<PedestrianState>(inside).Node);
        Assert.AreEqual(1, em.GetComponentData<PedestrianState>(outside).Node);
    }

    [Test]
    public void StopsAtCurbUntilItsOwnSignalOpens()
    {
        var walker = Walker(0, 3f);
        Move(1f); // No signal exists.
        AssertWalker(walker, 1, 0f, false);
        Assert.AreEqual(new float3(0, 1, 4), em.GetComponentData<LocalTransform>(walker).Position);
        Signal(57, 2f);
        Move(1f);
        AssertWalker(walker, 1, 0f, false);

        Signal(23, 2f);
        Move(0.5f);
        AssertWalker(walker, 1, 1f, true);
        var pose = em.GetComponentData<LocalTransform>(walker);
        Assert.AreEqual(new float3(1, 1, 4), pose.Position);
        Assert.AreEqual(0.75f, pose.Scale);
        Assert.AreEqual(1f, math.forward(pose.Rotation).x, 0.0001f);
    }

    [Test]
    public void ClearanceAllowsCompletionButNoLateEntry()
    {
        var light = Signal(23, 1f);
        var committed = Walker(0, 3f);
        var late = Walker(0, 2f);
        Move(1f);
        AssertWalker(committed, 1, 1f, true);
        AssertWalker(late, 1, 0f, false);

        var signal = em.GetComponentData<JunctionSignal>(light);
        signal.Remaining = 0f;
        em.SetComponentData(light, signal);
        Move(1f);
        AssertWalker(committed, 1, 3f, true);
        AssertWalker(late, 1, 0f, false);
        Move(1.5f);
        AssertWalker(committed, 2, 0f, false);
        AssertWalker(late, 1, 0f, false);
    }

    [Test]
    public void CarriesExcessOverSeamsButChecksEveryCrossing()
    {
        Signal(23, 1f);
        var walker = Walker(0, 3f);
        Move(8f);
        AssertWalker(walker, 3, 0f, false);
        Signal(57, 1f);
        Move(33.5f); // Three full circuits plus seven metres.
        AssertWalker(walker, 0, 1f, false);
        Assert.AreEqual(new float3(0, 1, 1), em.GetComponentData<LocalTransform>(walker).Position);
    }

    [Test]
    public void EachSnapshotCombinesRequestsAndOccupancyThenClearsEmptyJunctions()
    {
        var first = Signal(23, 0f);
        var second = Signal(57, 0f);
        var waiting = Walker(1);
        var crossing = Walker(1, 2f, true);
        var other = Walker(3);
        requests.Update(world.Unmanaged);
        AssertSnapshot(first, true, true);
        AssertSnapshot(second, true, false);

        em.DestroyEntity(waiting);
        em.DestroyEntity(other);
        requests.Update(world.Unmanaged);
        AssertSnapshot(first, false, true);
        AssertSnapshot(second, false, false);

        em.DestroyEntity(crossing);
        requests.Update(world.Unmanaged);
        AssertSnapshot(first, false, false);
    }

    [TestCase(256)]
    [TestCase(768)]
    public void DenseProposalsKeepDistinctCursorsAcrossChunksAndArchetypes(int padding)
    {
        Assert.AreEqual(20, Unity.Collections.LowLevel.Unsafe.UnsafeUtility.SizeOf<PedestrianState>());
        var first = Walker(0);
        for (int i = 0; i < padding; ++i) Walker(-1);
        var last = Walker(2);
        var routed = Walker(3, 2f, true);
        em.AddBuffer<WalkStep>(routed).Add(new WalkStep { Segment = 3, EndDistance = 6f });
        Move(0.25f);
        AssertWalker(first, 0, 0.5f, false);
        AssertWalker(last, 2, 0.5f, false);
        AssertWalker(routed, 3, 2.5f, true);
        Assert.AreEqual(-1f, math.forward(em.GetComponentData<LocalTransform>(last).Rotation).z, 0.0001f);
    }

    [TestCase(float.NaN)]
    [TestCase(8f)]
    [TestCase(0.5f)]
    public void InvalidRouteEndCannotTeleportOrReportArrival(float end)
    {
        var walker = Walker(0, 1f);
        em.AddBuffer<WalkStep>(walker).Add(new WalkStep { Segment = 0, EndDistance = end });
        Move(0.25f);
        var state = em.GetComponentData<PedestrianState>(walker);
        Assert.AreEqual(-1, state.Node);
        Assert.IsFalse(state.Arrived);
        Assert.IsFalse(state.Crossing);
        Assert.IsTrue(math.all(math.isfinite(em.GetComponentData<LocalTransform>(walker).Position)));
    }

    [Test]
    public void InvalidNodesAndMissingTransformsCannotHoldASignal()
    {
        var signal = Signal(23, 1f);
        var invalid = Walker(-1, 0f, true);
        var hidden = Walker(1, 1f, true);
        em.RemoveComponent<LocalTransform>(hidden);
        requests.Update(world.Unmanaged);
        Move(1f);
        AssertSnapshot(signal, false, false);
        AssertWalker(invalid, -1, 0f, false);
    }

    void AssertSnapshot(Entity entity, bool requested, bool occupied)
    {
        var signal = em.GetComponentData<JunctionSignal>(entity);
        Assert.AreEqual(requested, signal.WalkRequested);
        Assert.AreEqual(occupied, signal.WalkOccupied);
    }
}
#endif
