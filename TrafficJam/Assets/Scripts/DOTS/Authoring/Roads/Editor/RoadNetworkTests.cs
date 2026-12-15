#if UNITY_INCLUDE_TESTS
using System;
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;
using UnityEditor;
using UnityEditor.SceneManagement;
using Object = UnityEngine.Object;

public class RoadNetworkTests
{
    const string City = "Assets/Scenes/SimplePoly City - Low Poly Assets_Demo Scene.unity";

    static RoadAuthoring Straight(float z)
    {
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Traffic/Two Way Straight.prefab");
        var instance = Object.Instantiate(prefab);
        instance.transform.position = new Vector3(0, 0, z);
        return instance.GetComponent<RoadAuthoring>();
    }

    [Test]
    public void ReorderingAndMovingTilesRebuildsBothDirections()
    {
        var a = Straight(-10.01f);
        var b = Straight(10.01f);
        try
        {
            // Endpoints fall on opposite sides of the spatial hash's zero boundary.
            using var first = RoadGraphBuilder.Build(new[] { b, a }, 0.05f, Allocator.Temp);
            using var second = RoadGraphBuilder.Build(new[] { a, b }, 0.05f, Allocator.Temp);
            Assert.AreEqual(2, first.Value.Successors.Length);
            CollectionAssert.AreEqual(first.Value.Roads.ToArray(), second.Value.Roads.ToArray());
            CollectionAssert.AreEqual(first.Value.Lanes.ToArray(), second.Value.Lanes.ToArray());
            CollectionAssert.AreEqual(first.Value.Samples.ToArray(), second.Value.Samples.ToArray());
            CollectionAssert.AreEqual(first.Value.Successors.ToArray(), second.Value.Successors.ToArray());
            b.transform.position += Vector3.up;
            using var bridge = RoadGraphBuilder.Build(new[] { a, b }, 0.05f, Allocator.Temp);
            Assert.AreEqual(0, bridge.Value.Successors.Length);
            b.transform.position = new Vector3(0, 0, 10.01f);
            b.Paths[0].moveNodeTransforms[2].position += Vector3.right * 0.1f;
            using var gap = RoadGraphBuilder.Build(new[] { a, b }, 0.05f, Allocator.Temp);
            Assert.AreEqual(1, gap.Value.Successors.Length);
        }
        finally
        {
            Object.DestroyImmediate(a.gameObject);
            Object.DestroyImmediate(b.gameObject);
        }
    }

    [Test]
    public void InvalidPathsAndAmbiguousExitsAreRejected()
    {
        var a = Straight(-10);
        var b = Straight(10);
        var c = Straight(10.01f);
        try
        {
            Assert.Throws<InvalidOperationException>(() => RoadGraphBuilder.Build(new[] { a, b, c }, 0.05f, Allocator.Temp));
            var nodes = a.Paths[0].moveNodeTransforms;
            Array.Reverse(nodes);
            Assert.Throws<InvalidOperationException>(() => RoadGraphBuilder.Build(new[] { a }, 0.05f, Allocator.Temp));
            Array.Reverse(nodes);
            nodes[1].position = nodes[0].position;
            Assert.Throws<InvalidOperationException>(() => RoadGraphBuilder.Build(new[] { a }, 0.05f, Allocator.Temp));
            nodes[1] = null;
            Assert.Throws<InvalidOperationException>(() => RoadGraphBuilder.Build(new[] { a }, 0.05f, Allocator.Temp));
        }
        finally
        {
            Object.DestroyImmediate(a.gameObject);
            Object.DestroyImmediate(b.gameObject);
            Object.DestroyImmediate(c.gameObject);
        }
    }

    [Test]
    public void OptionalCircuitRequiresAClosedRoute()
    {
        var root = new GameObject("Test network");
        var network = root.AddComponent<RoadNetworkAuthoring>();
        var start = Straight(-10);
        var end = Straight(10);
        try
        {
            var tiles = new[] { start, end };
            network.loopStart = start;
            network.loopDirection = RoadDirection.North;
            Assert.Throws<InvalidOperationException>(() =>
                RoadGraphBuilder.Build(tiles, 0.05f, Allocator.Temp, network));
            network.loopStart = null;
            using var graph = RoadGraphBuilder.Build(tiles, 0.05f, Allocator.Temp, network);
            Assert.AreEqual(0, graph.Value.ClockwiseLoop.Length);
            Assert.AreEqual(2, graph.Value.Entrances.Length);
            Assert.AreEqual(2, graph.Value.Exits.Length);
        }
        finally
        {
            Object.DestroyImmediate(start.gameObject);
            Object.DestroyImmediate(end.gameObject);
            Object.DestroyImmediate(root);
        }
    }

    [UnityTest]
    public IEnumerator CityRunsClockwiseBlockAndThroughTraffic()
    {
        yield return new EnterPlayMode();
        yield return EditorSceneManager.LoadSceneAsyncInPlayMode(City, new LoadSceneParameters(LoadSceneMode.Single));
        var em = World.DefaultGameObjectInjectionWorld.EntityManager;
        using (var networks = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>()))
        {
            double timeout = EditorApplication.timeSinceStartup + 90;
            while (networks.IsEmptyIgnoreFilter && EditorApplication.timeSinceStartup < timeout)
                yield return null;

            Assert.AreEqual(1, networks.CalculateEntityCount(), "Expected a single streamed road network.");
            CheckJunction(networks.GetSingleton<RoadNetwork>().Graph);
            var monitor = ScriptableObject.CreateInstance<ResidentTripsWindow>();
            try
            {
                Assert.AreEqual(48, monitor.Read(em));
            }
            finally { Object.DestroyImmediate(monitor); }
            using var legacy = em.CreateEntityQuery(ComponentType.ReadOnly<MoveNode>());
            Assert.AreEqual(0, legacy.CalculateEntityCount(), "Network roads should not duplicate the node buffers.");
            yield return CheckFleet(em, networks.GetSingletonEntity());
            yield return CityRushCheck.Run(em, networks.GetSingletonEntity());
        }
    }

    static IEnumerator CheckFleet(EntityManager em, Entity network)
    {
        foreach (var root in SceneManager.GetActiveScene().GetRootGameObjects())
            Assert.IsNull(root.GetComponent<CarAuthoring>(), "Found a decorative vehicle in the city.");

        var settings = em.GetComponentData<TrafficSettings>(network);
        var graph = em.GetComponentData<RoadNetwork>(network).Graph;
        var prefabs = em.GetBuffer<TrafficPrefab>(network, true);
        Assert.AreEqual(21, prefabs.Length);
        var models = new HashSet<Entity>();
        foreach (var prefab in prefabs)
        {
            Assert.IsTrue(models.Add(prefab.Value));
            Assert.IsTrue(em.HasComponent<Prefab>(prefab.Value));
            Assert.IsTrue(em.HasComponent<Unity.Rendering.MaterialMeshInfo>(prefab.Value));
            Assert.Greater(em.GetComponentData<VehicleSize>(prefab.Value).Length, 0);
        }

        using var cars = em.CreateEntityQuery(ComponentType.ReadOnly<Car>(), ComponentType.ReadOnly<VehicleTrip>());
        using var pedestrians = new CrosswalkCheck(em);
        using var residents = new ResidentTripCheck(em, network);
        using var signals = em.CreateEntityQuery(ComponentType.ReadOnly<JunctionSignal>());
        using var controllers = signals.ToEntityArray(Allocator.Persistent);
        Assert.AreEqual(16, controllers.Length);
        var byRoad = new Dictionary<int, JunctionSignal>();
        var active = new HashSet<int>();
        var visited = new HashSet<int>();
        var starts = new HashSet<int>();
        var exits = new HashSet<Entity>();
        var loopExits = new HashSet<Entity>();
        var queue = new List<(int lane, float distance, float length)>();
        bool stopped = false, paired = false, independent = false;
        int peak = 0, maxJunctions = 0, previousExits = 0;
        var originalStep = Time.captureDeltaTime;
        try
        {
            Time.captureDeltaTime = 0.125f;
            for (int frame = 0; frame < 2400; ++frame)
            {
                yield return null;
                byRoad.Clear();
                active.Clear();
                queue.Clear();
                var firstPhase = em.GetComponentData<JunctionSignal>(controllers[0]).Phase;
                foreach (var controller in controllers)
                {
                    var signal = em.GetComponentData<JunctionSignal>(controller);
                    byRoad.Add(signal.RoadIndex, signal);
                    if (frame > 1) CheckColors(em, controller, signal, graph);
                    independent |= signal.Phase != firstPhase;
                }
                using var vehicles = cars.ToEntityArray(Allocator.Temp);
                peak = math.max(peak, vehicles.Length);
                Assert.LessOrEqual(vehicles.Length, settings.MaxVehicles);
                TrafficClearanceCheck.AssertSeparated(em, vehicles);
                pedestrians.Sample(vehicles, byRoad);
                residents.Sample(vehicles);
                foreach (var entity in vehicles)
                {
                    var trip = em.GetComponentData<VehicleTrip>(entity);
                    if (trip.Status == TripStatus.Pending) continue;
                    Assert.AreEqual(TripStatus.Driving, trip.Status);
                    var state = em.GetComponentData<VehicleState>(entity);
                    var pose = em.GetComponentData<Unity.Transforms.LocalTransform>(entity);
                    var route = em.GetBuffer<RouteLane>(entity, true);
                    Assert.AreEqual(trip.StartLane, route[0].LaneId);
                    Assert.AreEqual(trip.DestinationLane, route[route.Length - 1].LaneId);
                    Assert.AreEqual(state.LaneId, route[state.RouteIndex].LaneId);
                    starts.Add(trip.StartLane);

                    var lane = graph.Value.Lanes[state.LaneId];
                    var road = graph.Value.Roads[lane.RoadIndex];
                    if (road.Type == RoadAuthoring.RoadType.Intersection)
                    {
                        Assert.IsTrue(byRoad[lane.RoadIndex].HasGrant(trip.Id));
                        Assert.LessOrEqual(math.cmax(math.abs(pose.Position.xz - road.Center.xz)), 10.01f);
                        if (!active.Add(lane.RoadIndex)) paired = true;
                        visited.Add(lane.RoadIndex);
                    }
                    else
                    {
                        float length = em.GetComponentData<VehicleSize>(entity).Length;
                        foreach (var other in queue)
                        {
                            if (other.lane != state.LaneId) continue;
                            float gap = math.abs(state.Distance - other.distance) - 0.5f * (length + other.length);
                            Assert.GreaterOrEqual(gap, settings.MinGap - 0.001f, "Insufficient bumper gap.");
                        }
                        queue.Add((state.LaneId, state.Distance, length));
                        if (state.RouteIndex > 0 && state.Speed == 0f) stopped = true;
                        if (state.Distance + 0.5f * length > lane.Length + 0.001f && state.RouteIndex + 1 < route.Length)
                        {
                            var next = graph.Value.Lanes[route[state.RouteIndex + 1].LaneId];
                            if (byRoad.TryGetValue(next.RoadIndex, out var signal))
                            {
                                Assert.IsTrue(DirectionByteCodec.TryUnpack(next.DirectionKey, out _, out var from));
                                Assert.IsTrue(signal.Allows(from) || signal.RightOnRedTripId == trip.Id,
                                    "A front bumper passed a closed signal without permission.");
                                Assert.IsTrue(signal.HasGrant(trip.Id));
                            }
                        }
                    }
                    if (trip.ViaLoop != 0)
                    {
                        int index = 0;
                        while (index < route.Length && route[index].LaneId != graph.Value.ClockwiseLoop[0]) index++;
                        Assert.Less(index + 12, route.Length);
                        for (int k = 0; k <= 12; k++)
                            Assert.AreEqual(graph.Value.ClockwiseLoop[k % 12], route[index + k].LaneId);
                    }
                    if (state.LaneId == trip.DestinationLane && state.Distance > lane.Length - 5f)
                    {
                        exits.Add(entity);
                        if (trip.ViaLoop != 0) loopExits.Add(entity);
                    }
                }
                maxJunctions = math.max(maxJunctions, active.Count);
                if ((frame + 1) % 480 == 0)
                {
                    Assert.Greater(exits.Count, previousExits, "No traffic reached the exits for a full minute.");
                    previousExits = exits.Count;
                }
            }
        }
        finally { Time.captureDeltaTime = originalStep; }

        int finished = 0, laps = 0;
        foreach (var car in exits) if (!em.Exists(car)) ++finished;
        foreach (var car in loopExits) if (!em.Exists(car)) ++laps;
        uint spawned = em.GetComponentData<TrafficDemand>(network).LastId;
        Debug.Log($"BLOCK spawned {spawned}, peak {peak}, completed {finished}, laps {laps}, concurrent junctions {maxJunctions}, paired {paired}.");
        pedestrians.AssertCoverage();
        residents.AssertCoverage();
        Assert.GreaterOrEqual(starts.Count, 10);
        Assert.AreEqual(16, visited.Count);
        Assert.IsTrue(stopped && independent, "Expected queuing and independent signal timing.");
        Assert.IsTrue(paired, "Expected simultaneous compatible movements at a junction.");
        Assert.GreaterOrEqual(maxJunctions, 2);
        Assert.GreaterOrEqual(laps, 2);
        Assert.Greater(finished, laps);
        Assert.GreaterOrEqual(spawned, models.Count);
        Assert.Greater(spawned, settings.MaxVehicles, "Expected replacements after trips completed.");
    }

    static void CheckColors(EntityManager em, Entity controller, JunctionSignal signal, BlobAssetReference<RoadGraph> graph)
    {
        var lines = em.GetBuffer<SignalStopLine>(controller, true);
        Assert.AreEqual(graph.Value.Roads[signal.RoadIndex].LaneCount == 12 ? 4 : 3, lines.Length);
        foreach (var line in lines)
        {
            var color = em.GetComponentData<Unity.Rendering.URPMaterialPropertyBaseColor>(line.Renderer).Value;
            var aspect = line.NorthSouth ? signal.NorthSouth : signal.EastWest;
            if (aspect == LightState.Red) Assert.Less(color.y, 0.1f);
            else if (aspect == LightState.Green) Assert.Greater(color.y, 0.9f);
            else Assert.That(color.y, Is.InRange(0.4f, 0.8f));
        }
    }

    [UnityTearDown]
    public IEnumerator ExitAfterCityTest()
    {
        if (Application.isPlaying)
            yield return new ExitPlayMode();
    }

    static void CheckJunction(BlobAssetReference<RoadGraph> blob)
    {
        Assert.IsTrue(blob.IsCreated);
        ref var graph = ref blob.Value;
        Assert.AreEqual(84, graph.Roads.Length);
        Assert.AreEqual(262, graph.Lanes.Length);
        Assert.AreEqual(1146, graph.Samples.Length);
        Assert.AreEqual(332, graph.Successors.Length);
        Assert.AreEqual(3, graph.Entrances.Length);
        Assert.AreEqual(3, graph.Exits.Length);
        Assert.AreEqual(12, graph.ClockwiseLoop.Length);
        var block = new[] { (100,60), (120,60), (120,40), (120,20), (120,0), (100,0),
            (80,0), (60,0), (60,20), (60,40), (60,60), (80,60) };
        for (int i = 0; i < block.Length; ++i)
        {
            int id = graph.ClockwiseLoop[i];
            var lane = graph.Lanes[id];
            Assert.AreEqual(new float3(block[i].Item1, 0, block[i].Item2), graph.Roads[lane.RoadIndex].Center);
            bool connected = false;
            for (int j = 0; j < lane.SuccessorCount; ++j)
                connected |= graph.Successors[lane.FirstSuccessor + j] == graph.ClockwiseLoop[(i + 1) % block.Length];
            Assert.IsTrue(connected, $"Break at loop lane {id}");
        }
        var incoming = new int[graph.Lanes.Length];
        int junctionPaths = 0;
        int approaches = 0;
        int openEnds = 0;
        for (int i = 0; i < graph.Lanes.Length; ++i)
        {
            var lane = graph.Lanes[i];
            var road = graph.Roads[lane.RoadIndex];
            Assert.That(i, Is.InRange(road.FirstLane, road.FirstLane + road.LaneCount - 1));
            Assert.IsTrue(DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from));
            Assert.AreNotEqual(to, from);
            if (road.Type == RoadAuthoring.RoadType.Intersection)
            {
                if (road.Center.z == 0)
                {
                    Assert.AreEqual(6, road.LaneCount);
                    Assert.AreNotEqual(RoadDirection.South, from);
                    Assert.AreNotEqual(RoadDirection.South, to);
                }
                else Assert.IsTrue(road.LaneCount == 6 || road.LaneCount == 12);
                Assert.AreEqual(1, lane.SuccessorCount);
                junctionPaths++;
            }
            if (lane.SuccessorCount == 0) openEnds++;
            if (lane.SuccessorCount > 1) approaches++;
            Assert.AreEqual(0, graph.Samples[lane.FirstSample].Distance);
            int last = lane.FirstSample + lane.SampleCount - 1;
            for (int n = lane.FirstSample + 1; n <= last; ++n)
                Assert.Greater(graph.Samples[n].Distance, graph.Samples[n - 1].Distance);
            Assert.AreEqual(lane.Length, graph.Samples[last].Distance);
            int exitMask = 0;
            for (int j = 0; j < lane.SuccessorCount; ++j)
            {
                int nextIndex = graph.Successors[lane.FirstSuccessor + j];
                incoming[nextIndex]++;
                var next = graph.Lanes[nextIndex];
                Assert.AreNotEqual(lane.RoadIndex, next.RoadIndex);
                Assert.Less(math.distance(graph.Samples[last].Position, graph.Samples[next.FirstSample].Position), 0.001f);
                Assert.IsTrue(DirectionByteCodec.TryUnpack(next.DirectionKey, out var nextTo, out var nextFrom));
                Assert.AreEqual(((int)to + 2) % 4, (int)nextFrom);
                Assert.AreEqual(0, exitMask & (1 << (int)nextTo), "Duplicate turn");
                exitMask |= 1 << (int)nextTo;
            }
        }
        Assert.AreEqual(126, junctionPaths);
        Assert.AreEqual(53, approaches);
        Assert.AreEqual(3, openEnds);
        Assert.AreEqual(3, Array.FindAll(incoming, count => count == 0).Length);
    }
}
#endif
