#if UNITY_INCLUDE_TESTS
using System.Linq;
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEditor.SceneManagement;

public class AdaptiveLaneChangeTests
{
    BlobAssetReference<RoadGraph> graph;
    World world;
    EntityManager em;
    SystemHandle plan, traffic, progress, pose;
    Entity car, leader, signal;
    int curb, inner, pocket, through, exit, destination;

    [OneTimeSetUp]
    public void BakeCity()
    {
        var scene = EditorSceneManager.OpenPreviewScene("Assets/Scenes/Traffic Roads.unity");
        try
        {
            var root = scene.GetRootGameObjects().Single(go => go.GetComponent<RoadNetworkAuthoring>());
            var network = root.GetComponent<RoadNetworkAuthoring>();
            var roads = root.GetComponentsInChildren<RoadAuthoring>().Where(road => road.isActiveAndEnabled);
            graph = RoadGraphBuilder.Build(roads, network.connectionTolerance, Allocator.Persistent, network);
        }
        finally { EditorSceneManager.ClosePreviewScene(scene); }

        // Eastbound toward the central junction. The through trip wants the
        // curb on the second tile past the signal, so a return path is needed.
        curb = graph.Value.ClockwiseLoop[0];
        inner = graph.Value.OtherLane(curb);
        pocket = graph.Value.Sibling(inner);
        through = Next(curb, id => graph.Value.Lanes[id].DirectionKey == graph.Value.Lanes[curb].DirectionKey);
        exit = Next(through, id => graph.Value.Crossover(id).x < 0);
        destination = Next(exit, id => !graph.Value.IsPocket(id));
        Assert.IsTrue(graph.Value.FiveLane && graph.Value.IsPocket(pocket));
    }

    [OneTimeTearDown]
    public void ReleaseCity()
    {
        if (graph.IsCreated) graph.Dispose();
    }

    int Next(int lane, System.Predicate<int> match)
    {
        var path = graph.Value.Lanes[lane];
        for (int i = 0; i < path.SuccessorCount; ++i)
        {
            int next = graph.Value.Successors[path.FirstSuccessor + i];
            if (match(next)) return next;
        }
        throw new AssertionException($"Missing required successor of city lane {lane}");
    }

    [SetUp]
    public void Queue()
    {
        world = new World("Adaptive city passes");
        world.SetTime(new TimeData(1, 0.5f));
        em = world.EntityManager;
        plan = world.CreateSystem<VehicleLaneChangeSystem>();
        traffic = world.CreateSystem<VehicleTrafficSystem>();
        progress = world.CreateSystem<VehicleProgressSystem>();
        pose = world.CreateSystem<VehicleLaneChangePoseSystem>();
        var owner = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficSettings));
        em.SetComponentData(owner, new RoadNetwork { Graph = graph });
        em.SetComponentData(owner, new TrafficSettings
        {
            VehicleLength = 6, MinGap = 1.8f, CruiseSpeed = 16, Acceleration = 4.8f, Braking = 7.5f,
            GreenSeconds = 19, YellowSeconds = 2, ClearanceSeconds = 1
        });
        signal = em.CreateEntity(typeof(JunctionSignal));
        em.SetComponentData(signal, new JunctionSignal { RoadIndex = graph.Value.Lanes[through].RoadIndex });
        car = Add(1, 8, 8, curb, through, exit, destination);
        leader = Add(2, 28, 0, curb, graph.Value.ClockwiseLoop[1], graph.Value.ClockwiseLoop[2]);
    }

    [TearDown]
    public void Dispose() => world.Dispose();

    Entity Add(uint id, float distance, float speed, params int[] lanes)
    {
        var vehicle = em.CreateEntity(typeof(VehicleTrip), typeof(VehicleState), typeof(VehicleSize),
            typeof(VehicleLaneChange), typeof(RouteLane), typeof(VehicleMotionLimit), typeof(VehicleMotion),
            typeof(LocalTransform));
        em.SetComponentData(vehicle, new VehicleSize { Length = 4, Width = 2 });
        em.SetComponentData(vehicle, new VehicleState { LaneId = lanes[0], Distance = distance, Speed = speed });
        em.SetComponentData(vehicle, new VehicleTrip
        {
            Id = id, StartLane = lanes[0], DestinationLane = lanes[lanes.Length - 1], Status = TripStatus.Driving
        });
        VehiclePose.Sample(ref graph.Value, lanes[0], distance, out var point, out var rotation);
        em.SetComponentData(vehicle, LocalTransform.FromPositionRotationScale(point, rotation, 1f));
        var route = em.GetBuffer<RouteLane>(vehicle);
        foreach (int lane in lanes) route.Add(new RouteLane { LaneId = lane });
        return vehicle;
    }

    LocalTransform Move(float distance)
    {
        traffic.Update(world.Unmanaged);
        em.SetComponentData(car, new VehicleMotion { Advance = distance, Speed = distance * 2 });
        progress.Update(world.Unmanaged);
        pose.Update(world.Unmanaged);
        return em.GetComponentData<LocalTransform>(car);
    }

    [TestCase(false)]
    [TestCase(true)]
    public void SteersOnlyWhileMovingAndKeepsTheOriginalDestination(bool plannedCrossover)
    {
        if (plannedCrossover)
        {
            em.DestroyEntity(car);
            int shift = Next(through, id => graph.Value.Crossover(id).x == exit);
            car = Add(1, 8, 8, curb, through, shift, graph.Value.OtherLane(destination));
        }
        var follower = Add(3, 1, 2, pocket);
        plan.Update(world.Unmanaged);
        var change = em.GetComponentData<VehicleLaneChange>(car);
        Assert.IsTrue(change.Active);
        Assert.AreEqual(inner, change.TargetLane);

        var halfway = Move(3.5f);
        Assert.AreEqual(1.2f, em.GetComponentData<VehicleMotionLimit>(follower).MaxAdvance, 0.001f);
        VehiclePose.Sample(ref graph.Value, curb, 11.5f, out var start, out var rotation);
        VehiclePose.Sample(ref graph.Value, inner, 11.5f, out var end, out _);
        Assert.Less(math.distance(halfway.Position, (start + end) * 0.5f), 0.001f);
        Assert.Less(math.dot(math.forward(rotation), math.forward(halfway.Rotation)), 0.99f);
        Assert.AreEqual(halfway.Position, Move(0).Position);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(car).Active);

        Move(3.5f);
        var state = em.GetComponentData<VehicleState>(car);
        Assert.AreEqual(inner, state.LaneId);
        Assert.AreEqual(1, state.RouteIndex);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
        Assert.IsFalse(em.GetComponentData<JunctionSignal>(signal).HasGrant(1));
        var route = em.GetBuffer<RouteLane>(car);
        Assert.AreEqual(5, route.Length);
        Assert.AreEqual(curb, route[0].LaneId);
        Assert.AreEqual(inner, route[1].LaneId);
        Assert.AreEqual(plannedCrossover ? -1 : exit, graph.Value.Crossover(route[3].LaneId).y);
        Assert.AreEqual(em.GetComponentData<VehicleTrip>(car).DestinationLane, route[4].LaneId);
        for (int i = 1; i < route.Length - 1; ++i)
        {
            int expected = route[i + 1].LaneId;
            Assert.AreEqual(expected, Next(route[i].LaneId, id => id == expected));
        }
    }

    [Test]
    public void StoppedDriverCanSkipABlockedWeaveWithoutChangingMovementOrGoal()
    {
        em.DestroyEntity(leader);
        int shift = Next(through, id => graph.Value.Crossover(id).x == exit);
        int blocked = graph.Value.OtherLane(exit);
        var search = new VehicleRouteSearch(graph);
        int goal = -1;
        var path = em.GetBuffer<RouteLane>(car);
        try
        {
            // Find a real off-map destination reachable from either rank.
            for (int i = 0; i < graph.Value.Exits.Length; ++i)
            {
                int end = graph.Value.Exits[i];
                if (!search.TryFind(exit, end, path) || !search.TryFind(shift, end, path)) continue;
                goal = end;
                break;
            }
            Assert.GreaterOrEqual(goal, 0);
            path.Insert(0, new RouteLane { LaneId = through });
            path.Insert(0, new RouteLane { LaneId = curb });
        }
        finally { search.Dispose(); }
        var trip = em.GetComponentData<VehicleTrip>(car);
        trip.DestinationLane = goal;
        em.SetComponentData(car, trip);
        em.SetComponentData(car, new VehicleState { LaneId = curb, Distance = 28f });
        for (uint id = 2; id < 6; ++id) Add(id, (id - 2) * 7f + 3f, 0, blocked);
        var routing = world.CreateSystem<VehicleRoutingSystem>();
        routing.Update(world.Unmanaged);
        em.CompleteAllTrackedJobs();
        path = em.GetBuffer<RouteLane>(car);
        Assert.AreEqual(curb, path[0].LaneId);
        Assert.AreEqual(through, path[1].LaneId);
        Assert.AreEqual(exit, path[2].LaneId);
        Assert.AreEqual(goal, path[path.Length - 1].LaneId);
    }

    [Test]
    public void StoppedMergeFreesCurbTrafficButStillHoldsTheInnerQueue()
    {
        // Reproduce the queue west of the T junction in capture 205225.
        int shift = Next(through, id => graph.Value.Crossover(id).x == exit);
        int target = graph.Value.OtherLane(exit);
        var merging = Add(3, 18.829f, 0, shift);
        em.SetComponentData(merging, new VehicleSize { Length = 5.54824f, Width = 2.45f });
        var outer = Add(4, 11.31729f, 0, exit, destination);
        em.SetComponentData(outer, new VehicleSize { Length = 3.87518f, Width = 2.15f });
        var innerFollower = Add(5, 10.14f, 0, target);
        em.SetComponentData(innerFollower, new VehicleSize { Length = 6.23076f, Width = 2.45f });
        var queue = Add(6, 26.611f, 0, target);
        em.SetComponentData(queue, new VehicleSize { Length = 4.41590f, Width = 2.45f });
        traffic.Update(world.Unmanaged);
        var limit = em.GetComponentData<VehicleMotionLimit>(outer);
        Assert.Greater(limit.MaxAdvance, 15f, "The curb lane is clear alongside the stopped queue.");
        Assert.Greater(limit.TargetSpeed, 0f);
        Assert.AreEqual(merging.Index, em.GetComponentData<VehicleMotionLimit>(innerFollower).Decision.BlockerEntityIndex);
        Assert.AreEqual(queue.Index, em.GetComponentData<VehicleMotionLimit>(merging).Decision.BlockerEntityIndex);

        // A passing car in the former lane must not pin the merged car there.
        em.SetComponentData(outer, new VehicleState { LaneId = exit, Distance = 21f });
        em.DestroyEntity(queue);
        traffic.Update(world.Unmanaged);
        Assert.Greater(em.GetComponentData<VehicleMotionLimit>(merging).TargetSpeed, 0f);
    }

    int PlannedMerge(bool inward)
    {
        if (inward) return Next(through, id => graph.Value.Crossover(id).x == exit);
        int innerThrough = Next(inner, id => graph.Value.Lanes[id].DirectionKey == graph.Value.Lanes[through].DirectionKey);
        return Next(innerThrough, id => graph.Value.Crossover(id).y == exit);
    }

    // Green car behind an outward merge (200055) and police car behind
    // the inner queue (200710). Hold the blocker still for the entire pass.
    [TestCase(true, 13.49624f, 3.87518f, 21.05730f, 4.86886f)]
    [TestCase(false, 16.67317f, 5.54824f, 25.01999f, 5.54541f)]
    public void CrossoverPassesStoppedCarBeyondTheSharedPavement(bool inward, float mark,
        float length, float blockedAt, float blockerLength)
    {
        int shift = PlannedMerge(inward);
        var pair = graph.Value.Crossover(shift);
        int obstacleLane = inward ? PlannedMerge(false) : pair.x;
        var blocker = Add(3, blockedAt, 0, obstacleLane);
        var passing = Add(4, mark, 0, shift);
        float width = inward ? 2.15f : 2.45f;
        var obstacleSize = new VehicleSize { Length = blockerLength, Width = width };
        var size = new VehicleSize { Length = length, Width = width };
        em.SetComponentData(blocker, obstacleSize);
        em.SetComponentData(passing, size);
        var obstacle = new TrafficClearanceCheck.Footprint(em.GetComponentData<LocalTransform>(blocker), obstacleSize);
        world.SetTime(new TimeData(1, 1f / 60f));
        var movement = world.CreateSystem<KinematicMovementSystem>();
        for (int tick = 0; tick < 180; ++tick)
        {
            traffic.Update(world.Unmanaged);
            movement.Update(world.Unmanaged);
            em.SetComponentData(blocker, default(VehicleMotion));
            progress.Update(world.Unmanaged);
            var state = em.GetComponentData<VehicleState>(passing);
            Assert.Greater(state.Speed, 0f, $"Held by the old lane at {state.Distance} m");
            var body = new TrafficClearanceCheck.Footprint(em.GetComponentData<LocalTransform>(passing), size);
            Assert.Zero(body.Penetration(obstacle));
            if (state.Distance > blockedAt + 1f) return;
        }
        Assert.Fail("The car never passed the stopped queue.");
    }

    [TestCase(true)]
    [TestCase(false)]
    public void MaximumSizeVehiclesClearTheSourceQueueAtThePassBoundary(bool inward)
    {
        int shift = PlannedMerge(inward);
        int source = graph.Value.Crossover(shift).x;
        float rear = graph.Value.CrossoverFinish(shift) - RoadGraph.CrossoverClearTail;
        var size = new VehicleSize { Length = RoadGraph.CityMaxLength, Width = 2.45f };
        VehiclePose.Sample(ref graph.Value, source, rear + size.Length * 0.5f, out var position, out var rotation);
        // Inflate the stopped truck by 20 cm on each side to test clearance
        // through the whole bend, including the swinging rear corner.
        var padded = new VehicleSize { Length = size.Length + 0.4f, Width = size.Width + 0.4f };
        var stopped = new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotation(position, rotation), padded);
        for (float distance = 0; distance <= graph.Value.Lanes[shift].Length; distance += 0.025f)
        {
            VehiclePose.Sample(ref graph.Value, shift, distance, out position, out rotation);
            var passing = new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotation(position, rotation), size);
            Assert.Zero(passing.Penetration(stopped), $"Insufficient clearance at {distance} m");
        }
    }

    [TestCase(true)]
    [TestCase(false)]
    public void CrossoverStillStopsForAnEarlyBlockerOrOccupiedDestination(bool inward)
    {
        int shift = PlannedMerge(inward);
        var pair = graph.Value.Crossover(shift);
        var merging = Add(3, 4, 0, shift);
        var early = Add(4, 10, 0, pair.x);
        var target = Add(5, 20, 0, pair.y);
        traffic.Update(world.Unmanaged);
        var limit = em.GetComponentData<VehicleMotionLimit>(merging);
        Assert.Zero(limit.MaxAdvance);
        Assert.AreEqual(early.Index, limit.Decision.BlockerEntityIndex);
        em.SetComponentData(early, new VehicleState { LaneId = pair.x, Distance = 19 });
        traffic.Update(world.Unmanaged);
        limit = em.GetComponentData<VehicleMotionLimit>(merging);
        Assert.AreEqual(target.Index, limit.Decision.BlockerEntityIndex);
        Assert.AreEqual(9.2f, limit.MaxAdvance, 0.001f);
    }

    [TestCase(true, 17.4653f, 4.86638f, 9.79892f, 4.86638f)]
    [TestCase(false, 19.77692f, 5.54541f, 11.99626f, 4.41590f)]
    public void ClearLaneRestartsBesideQueuedMerge(bool inward, float mark, float length, float behind, float followerLength)
    {
        int shift = PlannedMerge(inward);
        var pair = graph.Value.Crossover(shift);
        var merging = Add(3, mark, 0, shift);
        em.SetComponentData(merging, new VehicleSize { Length = length, Width = 2.45f });
        var follower = Add(4, behind, 0, pair.x);
        em.SetComponentData(follower, new VehicleSize { Length = followerLength, Width = 2.45f });
        traffic.Update(world.Unmanaged);
        world.CreateSystem<KinematicMovementSystem>().Update(world.Unmanaged);
        progress.Update(world.Unmanaged);
        Assert.Greater(em.GetComponentData<VehicleState>(follower).Distance, behind);
    }

    [TestCase(true)]
    [TestCase(false)]
    public void MergeClearsParkedCarsAndReleasesOnlyAfterSeparation(bool inward)
    {
        int lane = PlannedMerge(inward);
        int source = graph.Value.Crossover(lane).x;
        VehiclePose.Sample(ref graph.Value, exit, 15f, out var bay, out var heading);
        bay += math.mul(heading, new float3(CurbParking.PocketRoadOffset, 0, 0));
        var parked = new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotation(bay, heading),
            new VehicleSize { Length = 5f, Width = 2.15f });
        var size = new VehicleSize { Length = RoadGraph.CityMaxLength, Width = 2.45f };
        for (float distance = 0; distance < graph.Value.Lanes[lane].Length; distance += 0.05f)
        {
            VehiclePose.Sample(ref graph.Value, lane, distance, out var point, out var rotation);
            var body = new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotation(point, rotation), size);
            Assert.LessOrEqual(body.Penetration(parked), TrafficClearanceCheck.Tolerance, $"Parking at {distance}");
            if (!graph.Value.CrossoverAligned(lane, distance)) continue;
            VehiclePose.Sample(ref graph.Value, source, distance, out var beside, out var straight);
            var passing = new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotation(beside, straight), size);
            Assert.LessOrEqual(body.Penetration(passing), TrafficClearanceCheck.Tolerance, $"Passing at {distance}");
        }
    }

    [Test]
    public void LongVehicleAtTheLineFreesTheOtherQueueOnlyAfterPhysicalSeparation()
    {
        ref var roads = ref graph.Value;
        int checkedLanes = 0;
        for (int lane = 0; lane < roads.Lanes.Length; ++lane)
        {
            int sibling = roads.Sibling(lane);
            if (sibling < 0) continue;
            ++checkedLanes;
            float length = roads.Lanes[lane].Length;
            Assert.IsTrue(roads.SharesEntry(lane, sibling, length - 12f));
            Assert.IsFalse(roads.SharesEntry(lane, sibling, length - RoadGraph.CityMaxLength));
            float rear = length - 12f;
            while (roads.SharesEntry(lane, sibling, rear)) rear += 0.01f;
            // At first release, sweep the full-sized follower along the
            // adjacent path in either direction of the queue interaction.
            var leader = At(lane, rear + 3.3f);
            for (float distance = rear - 4f; distance < roads.Lanes[sibling].Length; distance += 0.05f)
                if (leader.Penetration(At(sibling, distance)) > TrafficClearanceCheck.Tolerance)
                    Assert.Fail($"Shared pavement released too early at lane {lane}, rear {rear}, follower {distance}.");
        }
        Assert.Greater(checkedLanes, 0);

        TrafficClearanceCheck.Footprint At(int id, float distance)
        {
            VehiclePose.Sample(ref graph.Value, id, distance, out var point, out var rotation);
            return new TrafficClearanceCheck.Footprint(LocalTransform.FromPositionRotationScale(point, rotation, 1f),
                new VehicleSize { Length = RoadGraph.CityMaxLength, Width = 2.45f });
        }
    }

    [Test]
    public void BoundaryChoicesMatchTheRouterAroundConstruction()
    {
        ref var roads = ref graph.Value;
        var route = em.GetBuffer<RouteLane>(car);
        var search = new VehicleRouteSearch(graph);
        int blocked = 0;
        try
        {
            for (int i = 0; i < roads.Entrances.Length; ++i)
            for (int j = 0; j < roads.Exits.Length; ++j)
            {
                bool found = search.TryFind(roads.Entrances[i], roads.Exits[j], route);
                Assert.AreEqual(!roads.BlockedTrip(i, j), found, $"Gate pair {i}, {j}");
                if (!found) ++blocked;
                foreach (var step in route)
                {
                    var lane = roads.Lanes[step.LaneId];
                    Assert.IsFalse(roads.Roads[lane.RoadIndex].Closed(lane));
                }
            }
            UnityEngine.Debug.Log($"CONSTRUCTION {blocked} blocked boundary pairs.");
        }
        finally { search.Dispose(); }
    }

    [Test]
    public void InnerDriverAvoidsASlowQueueByTakingTheClearCurbLane()
    {
        em.DestroyEntity(leader);
        em.DestroyEntity(car);
        int innerThrough = Next(inner, id => graph.Value.Lanes[id].DirectionKey == graph.Value.Lanes[through].DirectionKey);
        int shift = Next(innerThrough, id => graph.Value.Crossover(id).y == exit);
        car = Add(1, 8, 8, inner, innerThrough, shift, destination);
        Add(2, 28, 1, inner, innerThrough, graph.Value.OtherLane(exit));
        plan.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(car).Active);
        Move(7);
        Assert.AreEqual(curb, em.GetComponentData<VehicleState>(car).LaneId);
        var route = em.GetBuffer<RouteLane>(car);
        Assert.AreEqual(through, route[2].LaneId);
        Assert.AreEqual(exit, route[3].LaneId);
        Assert.AreEqual(destination, route[4].LaneId);
    }

    [Test]
    public void PassBeginsOneTileBeforeQueueAndKeepsLegalThroughRoute()
    {
        em.DestroyEntity(car);
        int prior = graph.Value.ClockwiseLoop[11];
        int target = graph.Value.OtherLane(prior);
        car = Add(1, 9, 8, prior, curb, through, exit, destination);
        plan.Update(world.Unmanaged);
        Assert.AreEqual(target, em.GetComponentData<VehicleLaneChange>(car).TargetLane);
        Move(7);
        var path = em.GetBuffer<RouteLane>(car);
        Assert.AreEqual(target, path[1].LaneId);
        Assert.AreEqual(inner, path[2].LaneId);
        Assert.AreEqual(destination, path[path.Length - 1].LaneId);
        for (int i = 1; i < path.Length - 1; ++i)
        {
            int next = path[i + 1].LaneId;
            Assert.AreEqual(next, Next(path[i].LaneId, id => id == next));
        }
    }

    [Test]
    public void DetectsARightTurnAlreadyWaitingBeyondTheStopLine()
    {
        em.SetComponentData(leader, new VehicleState
        {
            LaneId = graph.Value.ClockwiseLoop[1], RouteIndex = 1, Distance = 6.65f
        });
        plan.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(car).Active);
    }

    [TestCase(0f, true)]
    [TestCase(5f, true)]
    [TestCase(0f, false)]
    public void CompactCarCanUseAShortClearGapEvenFromRest(float speed, bool turn)
    {
        if (!turn)
        {
            em.DestroyEntity(leader);
            Add(2, 28, 0, curb, through, exit);
        }
        em.SetComponentData(car, new VehicleState { LaneId = curb, Distance = 14, Speed = speed });
        plan.Update(world.Unmanaged);
        Assert.IsTrue(em.GetComponentData<VehicleLaneChange>(car).Active);
        Move(7);
        Assert.AreEqual(inner, em.GetComponentData<VehicleState>(car).LaneId);
    }

    [TestCase("closing behind")]
    [TestCase("closing ahead")]
    [TestCase("shared pocket")]
    [TestCase("prior crossover")]
    [TestCase("inbound follower")]
    [TestCase("grant")]
    [TestCase("too late")]
    [TestCase("stopped with fast rear traffic")]
    [TestCase("not a turn")]
    [TestCase("destination before rejoin")]
    [TestCase("pickup")]
    [TestCase("already passed")]
    public void HoldsLaneWhenPassIsUnsafeOrUnnecessary(string reason)
    {
        int prior = graph.Value.ClockwiseLoop[11];
        switch (reason)
        {
            case "closing behind": Add(3, 1, 13, inner); break;
            case "closing ahead": Add(3, 25, 0, inner); break;
            case "shared pocket": Add(3, 11, 8, pocket); break;
            case "prior crossover":
                int connector = graph.Value.ClockwiseLoop[10];
                int shift = Next(connector, id => graph.Value.Crossover(id).x == prior);
                Add(3, 28, 8, shift, inner);
                break;
            case "inbound follower": Add(3, 29, 15, graph.Value.OtherLane(prior), inner); break;
            case "grant":
                em.SetComponentData(signal, new JunctionSignal { OccupantTripId = 3, SecondTripId = 1 });
                break;
            case "too late":
                em.SetComponentData(car, new VehicleState { LaneId = curb, Distance = 16, Speed = 8 });
                break;
            case "stopped with fast rear traffic":
                Add(3, 1, 8, inner);
                em.SetComponentData(car, new VehicleState { LaneId = curb, Distance = 8 });
                break;
            case "not a turn":
                em.DestroyEntity(leader);
                Add(2, 28, 8, curb, through, exit);
                break;
            case "destination before rejoin":
                em.DestroyEntity(car);
                car = Add(1, 8, 8, curb, through, exit);
                break;
            case "pickup":
                var demand = em.CreateEntity(typeof(TrafficDemand));
                var gates = em.AddBuffer<DepartureGate>(demand);
                gates.ResizeUninitialized(graph.Value.Entrances.Length);
                gates.Add(new DepartureGate { Lane = inner });
                break;
            case "already passed":
                em.SetComponentData(car, new VehicleLaneChange { TargetLane = -1 });
                break;
        }
        plan.Update(world.Unmanaged);
        Assert.IsFalse(em.GetComponentData<VehicleLaneChange>(car).Active);
        Assert.AreEqual(curb, em.GetComponentData<VehicleState>(car).LaneId);
        Assert.AreEqual(through, em.GetBuffer<RouteLane>(car)[1].LaneId);
    }
}
#endif
