#if UNITY_INCLUDE_TESTS
using System;
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.EventSystems;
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
            yield return CheckView();
            yield return CityRushCheck.Run(em, networks.GetSingletonEntity());
        }
    }

    [UnityTest]
    public IEnumerator CityVehiclePressure()
    {
        yield return new EnterPlayMode();
        var world = World.DefaultGameObjectInjectionWorld;
        var fixedGroup = world.GetExistingSystemManaged<FixedStepSimulationSystemGroup>();
        var em = world.EntityManager;
        var old = Time.captureDeltaTime;
        fixedGroup.Enabled = false;
        try
        {
            yield return EditorSceneManager.LoadSceneAsyncInPlayMode(City, new LoadSceneParameters(LoadSceneMode.Single));
            using var city = em.CreateEntityQuery(typeof(CityPopulation));
            double limit = EditorApplication.timeSinceStartup + 90;
            while (city.IsEmptyIgnoreFilter && EditorApplication.timeSinceStartup < limit) yield return null;
            var owner = city.GetSingletonEntity();
            var graph = em.GetComponentData<RoadNetwork>(owner).Graph;
            var row = GameObject.Find("TrafficHUD").transform.Find("SafeArea/Toolbar/Population");
            var traffic = row.Find("TrafficSlider").GetComponent<UnityEngine.UI.Slider>();
            var walk = row.Find("PedestrianSlider").GetComponent<UnityEngine.UI.Slider>();
            while (!row.gameObject.activeInHierarchy && EditorApplication.timeSinceStartup < limit) yield return null;
            Assert.IsTrue(row.gameObject.activeInHierarchy);
            Assert.AreEqual(160, traffic.value);
            Assert.AreEqual(384, traffic.maxValue);
            Assert.AreEqual(CityPopulation.DefaultWalkIns, walk.value);

            using var cars = em.CreateEntityQuery(typeof(Car), typeof(VehicleState), typeof(VehicleTrip));
            using var walkers = em.CreateEntityQuery(typeof(PedestrianState));
            using var arrivals = em.CreateEntityQuery(typeof(WalkInVisitor));
            using var signals = em.CreateEntityQuery(typeof(JunctionSignal));
            var byRoad = new Dictionary<int, JunctionSignal>();
            var audit = world.GetOrCreateSystemManaged<CrossingEntryAudit>();
            audit.Roads = graph;
            audit.Paths = em.GetComponentData<PedestrianNetwork>(owner).Graph;
            world.GetExistingSystemManaged<TrafficSimulationGroup>().AddSystemToUpdateList(audit);
            using var checks = new CrosswalkCheck(em, audit);
            Time.captureDeltaTime = 0.125f;
            var camera = Camera.main;
            camera.enabled = false;
            fixedGroup.Enabled = true;

            // Count a departure only after the trip leaves the driving set at its
            // destination. Failed routes and deleted queues must never inflate flow.
            var previous = new Dictionary<uint, (bool AtGoal, bool Parking, bool Loop)>();
            var current = new Dictionary<uint, (bool AtGoal, bool Parking, bool Loop)>();
            var stopped = new Dictionary<uint, int>();
            int exits = 0, parking = 0, laps = 0, resumed = 0;
            var constructionTraffic = new HashSet<uint>();
            bool captureWorks = Array.IndexOf(Environment.GetCommandLineArgs(), "-trafficCaptureViews") >= 0;
            const int minute = 60 * 8;
            bool cold = Array.IndexOf(Environment.GetCommandLineArgs(), "-trafficHeavyStart") >= 0;
            bool overload = Array.IndexOf(Environment.GetCommandLineArgs(), "-trafficOverload") >= 0;
            int maximum = (int)traffic.maxValue;
            int[] requests = overload ? new[] { maximum, 0 } :
                cold ? new[] { 192, 24, 0 } : new[] { 160, 192, 0 };
            foreach (int target in requests)
            {
                if (target != 160) Drag(traffic, target / traffic.maxValue);
                Assert.AreEqual(target, em.GetComponentData<TrafficVolume>(owner).Requested);
                Assert.AreEqual(CityPopulation.DefaultWalkIns, city.GetSingleton<CityPopulation>().WalkTarget);
                int peak = 0, total = 0, foot = 0, peakWaiting = 0, waiting = 0, longest = 0;
                bool reducing = previous.Count > target;
                int firstExit = exits, firstPark = parking, firstResume = resumed;
                int lastFlow = exits + parking, frames = 0;
                uint before = em.GetComponentData<TrafficDemand>(owner).LastId;
                int duration = (target == 0 ? (overload ? 20 : 10) : target == 160 ? 5 : 6) * minute;
                while (frames < duration)
                {
                    yield return null;
                    ++frames;
                    using var list = cars.ToEntityArray(Allocator.Temp);
                    using var lights = signals.ToComponentDataArray<JunctionSignal>(Allocator.Temp);
                    byRoad.Clear();
                    foreach (var signal in lights) byRoad.Add(signal.RoadIndex, signal);
                    TrafficClearanceCheck.AssertSeparated(em, list);
                    checks.Sample(list, byRoad);
                    if (audit.Failure != null) Assert.Fail(audit.Failure);
                    int moving = 0;
                    current.Clear();
                    foreach (var id in list)
                    {
                        var trip = em.GetComponentData<VehicleTrip>(id);
                        var state = em.GetComponentData<VehicleState>(id);
                        if (trip.Status == TripStatus.Unreachable) Assert.Fail($"Unreachable trip {trip.Id}");
                        if (!previous.ContainsKey(trip.Id))
                        {
                            foreach (var step in em.GetBuffer<RouteLane>(id))
                            {
                                var path = graph.Value.Lanes[step.LaneId];
                                if (graph.Value.Roads[path.RoadIndex].Closed(path))
                                    Assert.Fail($"Trip {trip.Id} routed through construction.");
                            }
                        }
                        var lane = graph.Value.Lanes[state.LaneId];
                        var road = graph.Value.Roads[lane.RoadIndex];
                        if (road.ClosedExitMask != 0)
                        {
                            if (road.Closed(lane)) Assert.Fail($"Trip {trip.Id} entered the closed lanes.");
                            if (captureWorks && frames > 80 && state.Distance > 10f && state.Distance < 20f)
                            {
                                CaptureConstruction(camera, road.Center);
                                captureWorks = false;
                            }
                            constructionTraffic.Add(trip.Id);
                        }
                        bool bay = trip.StopAtCurb != 0;
                        float end = graph.Value.Lanes[trip.DestinationLane].Length * (bay ? 0.5f : 1f);
                        current.Add(trip.Id, (state.LaneId == trip.DestinationLane && state.Distance >= end - 5f,
                            bay, trip.ViaLoop != 0));
                        stopped.TryGetValue(trip.Id, out int hold);
                        if (state.Speed > 0.25f)
                        {
                            ++moving;
                            if (hold >= 16) ++resumed;
                            hold = 0;
                        }
                        else longest = math.max(longest, ++hold);
                        // Sample a full signal cycle for outliers. Fleet flow
                        // alone can hide a starved approach at one junction.
                        if (hold >= 80 * 8 && hold % (10 * 8) == 0)
                        {
                            var path = em.GetBuffer<RouteLane>(id);
                            if (state.RouteIndex + 2 < path.Length)
                            {
                                int connector = path[state.RouteIndex + 1].LaneId;
                                var next = graph.Value.Lanes[connector];
                                int exit = path[state.RouteIndex + 2].LaneId;
                                string reason = "queue";
                                if (byRoad.TryGetValue(next.RoadIndex, out var light) &&
                                    DirectionByteCodec.TryUnpack(next.DirectionKey, out var to, out var from))
                                {
                                    int turn = ((int)to - (int)from + 4) % 4;
                                    var block = turn == 1 ? light.LeftHoldFor(from) :
                                        light.HoldFor(from, state.LaneId > graph.Value.OtherLane(state.LaneId));
                                    reason = $"{from} to {to} {light.Aspect(from)} {block} granted {light.HasGrant(trip.Id)}";
                                    if (block == ThroughHold.Crossing && hold == 160 * 8)
                                    {
                                        using var people = walkers.ToComponentDataArray<PedestrianState>(Allocator.Temp);
                                        foreach (var walker in people)
                                        {
                                            if (!walker.Crossing) continue;
                                            var edge = audit.Paths.Value.Segments[walker.Node];
                                            if (edge.RoadIndex == next.RoadIndex)
                                                Debug.Log($"WALK HOLD road {edge.RoadIndex} arm {edge.Arms} node {walker.Node} " +
                                                    $"at {walker.Distance:F2}/{edge.Length:F2} spread {walker.SpreadCm}");
                                        }
                                    }
                                }
                                Debug.Log($"CAR WAIT {trip.Id} {hold / 8}s, lane {state.LaneId} at {state.Distance:F1}, " +
                                    $"next {connector}, exit {exit}, sweep {graph.Value.Crossover(exit)}, {reason}");
                            }
                        }
                        stopped[trip.Id] = hold;
                    }
                    foreach (var pair in previous)
                        if (!current.ContainsKey(pair.Key))
                        {
                            if (!pair.Value.AtGoal) Assert.Fail($"Trip {pair.Key} vanished before its destination.");
                            if (pair.Value.Parking) ++parking;
                            else ++exits;
                            if (pair.Value.Loop) ++laps;
                            stopped.Remove(pair.Key);
                        }
                    (previous, current) = (current, previous);

                    var demand = em.GetComponentData<TrafficDemand>(owner);
                    if (demand.LastId != list.Length + parking + exits) Assert.Fail("Unaccounted vehicle retirement.");
                    if (target == 0 && demand.LastId != before) Assert.Fail("New car admitted during drain.");
                    if (list.Length > math.max(target, current.Count)) Assert.Fail("Exceeded traffic request.");
                    if (arrivals.CalculateEntityCount() > CityPopulation.DefaultWalkIns) Assert.Fail("Extra walk-in.");
                    waiting = TrafficViewControls.WaitingToEnter(em, owner, target, list.Length);
                    peakWaiting = math.max(peakWaiting, waiting);
                    total += list.Length;
                    foot += walkers.CalculateEntityCount();
                    peak = math.max(peak, list.Length);
                    // The cold overload starts before the first departure
                    // check. Read the live HUD after the city has filled.
                    if (!cold && (target == 192 && frames == 16 || target == maximum && frames == minute))
                    {
                        Assert.AreEqual(target.ToString(), row.Find("Requested").GetComponent<UnityEngine.UI.Text>().text);
                        int displayedWaiting = int.Parse(row.Find("Waiting").GetComponent<UnityEngine.UI.Text>().text);
                        if (overload)
                        {
                            int displayedActive = int.Parse(row.Find("Active").GetComponent<UnityEngine.UI.Text>().text);
                            Assert.Greater(displayedActive, 192);
                            Assert.LessOrEqual(displayedActive, target);
                            if (displayedActive < target) Assert.Greater(displayedWaiting, 0);
                        }
                        else Assert.Greater(displayedWaiting, 0);
                        CaptureView(camera, "TrafficPopulation");
                    }
                    if (frames % minute == 0)
                    {
                        int flow = exits + parking;
                        Debug.Log($"CAR t={frames / 8} request={target} active={list.Length} moving={moving} " +
                            $"waiting={waiting} exits={exits} parking={parking} laps={laps} completed/min={flow - lastFlow}");
                        if (target > 0) Assert.Greater(flow, lastFlow, "A whole minute without a completed trip.");
                        lastFlow = flow;
                    }
                    if (target == 0 && list.Length == 0) break;
                }
                Debug.Log($"CAR RESULT request={target} seconds={frames / 8f:F1} mean={total / (float)frames:F1} " +
                    $"peak={peak} waitingPeak={peakWaiting} waitingEnd={waiting} walkersMean={foot / (float)frames:F1} end={previous.Count} " +
                    $"exits={exits - firstExit} parking={parking - firstPark} restarts={resumed - firstResume} longestStop={longest / 8f:F1}");
                if (reducing)
                {
                    Assert.LessOrEqual(previous.Count, target, "A stopped queue never drained.");
                    if (target > 0) Assert.Greater(em.GetComponentData<TrafficDemand>(owner).LastId, before,
                        "Lower demand must still refill the streets after the queue clears.");
                }
                else
                {
                    if (overload)
                    {
                        // This deliberately requests more cars than may have
                        // room to enter. Require real sustained extra traffic.
                        Assert.Greater(peak, 192);
                        Assert.Greater(total / (float)frames, 192);
                    }
                    else
                    {
                        Assert.AreEqual(target, peak);
                        Assert.Greater(total / (float)frames, target - 20);
                    }
                    Assert.Greater(resumed, firstResume);
                    Assert.Greater(exits, firstExit);
                    Assert.Greater(parking, firstPark);
                }
            }
            Assert.Greater(audit.Starts, 0);
            Assert.Greater(audit.RedTurns, 0);
            Debug.Log($"PROTECTED LEFT {audit.ProtectedLefts} entries with the arrow.");
            Assert.Greater(audit.ProtectedLefts, 0);
            Debug.Log($"CONSTRUCTION {constructionTraffic.Count} trips used the open side, no closed-lane entries.");
            Assert.IsNotEmpty(constructionTraffic);
            Debug.Log($"CAR SAFETY {audit.Entries} vehicle entries including {audit.RedTurns} legal red turns, " +
                $"{audit.Starts} WALK admissions verified at the fixed step, {checks.Completed} crossings observed.");
            Drag(walk, 1f);
            Assert.AreEqual(CityPopulation.MaxWalkIns, city.GetSingleton<CityPopulation>().WalkTarget);
            Assert.Zero(em.GetComponentData<TrafficVolume>(owner).Requested);
            for (int i = 0; i < 80 && arrivals.CalculateEntityCount() < CityPopulation.MaxWalkIns; ++i)
                yield return null;
            Assert.AreEqual(CityPopulation.MaxWalkIns, arrivals.CalculateEntityCount());
            Assert.Zero(cars.CalculateEntityCount());
            Drag(walk, 0f);
            for (int i = 0; i < 160; ++i) yield return null;
            Assert.Less(arrivals.CalculateEntityCount(), CityPopulation.MaxWalkIns);
            Press(row.Find("ResetPopulation").GetComponent<UnityEngine.UI.Button>());
            Assert.AreEqual(160, em.GetComponentData<TrafficVolume>(owner).Requested);
            Assert.AreEqual(CityPopulation.DefaultWalkIns, city.GetSingleton<CityPopulation>().WalkTarget);
        }
        finally { fixedGroup.Enabled = true; Time.captureDeltaTime = old; }

        static void Drag(UnityEngine.UI.Slider slider, float fraction)
        {
            Canvas.ForceUpdateCanvases();
            var rail = (RectTransform)slider.handleRect.parent;
            var p = new Vector3(Mathf.Lerp(rail.rect.xMin, rail.rect.xMax, fraction), rail.rect.center.y);
            var pointer = PointAt(slider.gameObject, rail.TransformPoint(rail.rect.center));
            Assert.IsTrue(ExecuteEvents.Execute(slider.gameObject, pointer, ExecuteEvents.pointerDownHandler));
            pointer.position = rail.TransformPoint(p);
            Assert.IsTrue(ExecuteEvents.Execute(slider.gameObject, pointer, ExecuteEvents.dragHandler));
            ExecuteEvents.Execute(slider.gameObject, pointer, ExecuteEvents.pointerUpHandler);
        }
    }

    static IEnumerator CheckView()
    {
        var camera = Camera.main;
        var controls = camera.GetComponent<TrafficViewControls>();
        Assert.IsTrue(controls && controls.isActiveAndEnabled && camera.orthographic);
        var original = camera.transform.position;
        var bar = GameObject.Find("TrafficHUD/SafeArea/Toolbar").transform;
        var slider = bar.Find("SpeedSlider").GetComponent<UnityEngine.UI.Slider>();
        var button = bar.Find("CameraButton").GetComponent<UnityEngine.UI.Button>();
        var pause = bar.Find("PauseButton").GetComponent<UnityEngine.UI.Button>();
        Assert.IsTrue(EventSystem.current);
        var rail = slider.handleRect.parent as RectTransform;
        var point = rail.TransformPoint(new Vector3(rail.rect.xMin + rail.rect.width * 0.6f, rail.rect.center.y));
        var pointer = PointAt(slider.gameObject, point);
        Assert.IsTrue(ExecuteEvents.Execute(slider.gameObject, pointer, ExecuteEvents.pointerDownHandler));
        ExecuteEvents.Execute(slider.gameObject, pointer, ExecuteEvents.pointerUpHandler);
        yield return null;
        Assert.AreEqual(3f, Time.timeScale);
        Press(pause);
        yield return null;
        Assert.AreEqual(0f, Time.timeScale);
        var world = World.DefaultGameObjectInjectionWorld;
        double paused = world.Time.ElapsedTime;
        yield return InspectTraveller(camera, controls, world.EntityManager, false);
        Press(button);
        yield return null;
        Assert.IsTrue(controls.IsFlying && !camera.orthographic);
        var centre = camera.ViewportPointToRay(new Vector3(0.5f, 0.5f));
        Assert.IsTrue(new Plane(Vector3.up, Vector3.zero).Raycast(centre, out float hit));
        Assert.Less(Vector3.Distance(centre.GetPoint(hit), new Vector3(120, 0, 60)), 0.5f);
        var before = camera.transform.position;
        controls.FlightStep(Vector3.forward, Vector2.zero, false, 0.1f);
        Assert.Greater(Vector3.Distance(before, camera.transform.position), 0);
        CaptureView(camera, "TrafficFlight");
        yield return InspectTraveller(camera, controls, world.EntityManager, true);
        yield return null;
        Assert.AreEqual(paused, world.Time.ElapsedTime, "The simulation advanced during paused flight.");
        Press(button);
        Assert.IsTrue(camera.orthographic && !controls.IsFlying);
        Assert.AreEqual(original, camera.transform.position);
        Press(pause);
        Assert.AreEqual(3f, Time.timeScale);
        Press(bar.Find("NormalButton").GetComponent<UnityEngine.UI.Button>());
        Assert.AreEqual(1f, Time.timeScale);
        Debug.Log("CITY HUD slider 3x, pause, fly, map, resume and 1x passed.");
    }

    static IEnumerator InspectTraveller(Camera camera, TrafficViewControls controls, EntityManager em, bool pedestrian)
    {
        using var query = em.CreateEntityQuery(ComponentType.ReadOnly<Unity.Transforms.LocalTransform>(),
            pedestrian ? ComponentType.ReadOnly<WalkPassenger>() : ComponentType.ReadOnly<VehicleTrip>());
        using var agents = query.ToEntityArray(Allocator.TempJob);
        var original = camera.transform.position;
        var rotation = camera.transform.rotation;
        try
        {
            foreach (var agent in agents)
            {
                if (!pedestrian && em.HasComponent<VehicleRequester>(agent) &&
                    em.GetComponentData<VehicleRequester>(agent).Value != Entity.Null) continue;
                Vector3 position = em.GetComponentData<Unity.Transforms.LocalTransform>(agent).Position;
                if (pedestrian)
                {
                    var id = em.GetComponentData<WalkPassenger>(agent).Resident;
                    if (!em.HasComponent<CityVisitor>(id)) continue;
                    // Look down onto the sidewalk from above instead of
                    // moving a shallow fly camera through nearby buildings.
                    camera.transform.rotation = Quaternion.Euler(67f, 0f, 0f);
                    camera.transform.position = position - camera.transform.forward * 12f;
                }
                else position.y += 0.8f;
                var point = camera.WorldToViewportPoint(position);
                if (point.z <= 0 || point.x < 0.2f || point.x > 0.8f || point.y < 0.2f || point.y > 0.7f) continue;
                if (!controls.InspectAt(camera.WorldToScreenPoint(position))) continue;
                var popup = GameObject.Find("TrafficHUD/SafeArea/Inspector").transform;
                string Text(string name) => popup.Find(name).GetComponent<UnityEngine.UI.Text>().text;
                if (Text("Subject") != (pedestrian ? "Pedestrian" : "Car") + $"  #{agent.Index}")
                {
                    controls.CloseInspector();
                    continue;
                }
                Assert.IsTrue(popup.Find("Needs").gameObject.activeSelf);
                Assert.IsNotEmpty(Text("Activity"));
                StringAssert.StartsWith("1    ", Text("Steps"));
                Assert.IsFalse(controls.InspectAt(popup.TransformPoint(((RectTransform)popup).rect.center)));
                // Let uGUI register the newly enabled popup for raycasts,
                // even when the optional camera render below is disabled.
                yield return null;
                CaptureView(camera, pedestrian ? "TrafficInspector" : "TrafficCar");
                Press(popup.Find("Close").GetComponent<UnityEngine.UI.Button>());
                Assert.IsFalse(popup.gameObject.activeSelf);
                yield break;
            }
            Assert.Fail(pedestrian ? "Could not inspect a walking visitor." : "Could not inspect a car.");
        }
        finally
        {
            controls.CloseInspector();
            camera.transform.SetPositionAndRotation(original, rotation);
        }
    }

    static void InspectDriver(Camera camera, EntityManager em, Entity driver, Entity resident,
        string expectedWait = null)
    {
        var controls = camera.GetComponent<TrafficViewControls>();
        var original = camera.transform.position;
        float size = camera.orthographicSize;
        try
        {
            Vector3 p = em.GetComponentData<Unity.Transforms.LocalTransform>(driver).Position;
            p.y += 0.8f;
            camera.orthographicSize = 22f;
            camera.transform.position = p - camera.transform.forward * 65f;
            Assert.IsTrue(controls.InspectAt(camera.WorldToScreenPoint(p)));
            var popup = GameObject.Find("TrafficHUD/SafeArea/Inspector").transform;
            Assert.AreEqual($"Car  #{driver.Index}", popup.Find("Subject").GetComponent<UnityEngine.UI.Text>().text);
            Assert.IsTrue(popup.Find("Needs").gameObject.activeSelf);
            if (expectedWait != null)
            {
                Assert.AreEqual(expectedWait, popup.Find("Activity").GetComponent<UnityEngine.UI.Text>().text);
                CaptureView(camera, "TrafficLeftQueue");
                return;
            }
            var person = em.GetComponentData<ResidentState>(resident);
            string plan = popup.Find("Steps").GetComponent<UnityEngine.UI.Text>().text;
            StringAssert.StartsWith("1    ", plan);
            if (person.Goal == PersonFact.Fed && (person.Facts & PersonFact.Paid) == 0)
            {
                StringAssert.Contains("Work at Factory", plan);
                StringAssert.Contains("2    Eat at", plan);
            }
            CaptureView(camera, "TrafficDriver");
        }
        finally
        {
            controls.CloseInspector();
            camera.orthographicSize = size;
            camera.transform.position = original;
        }
    }

    static void CaptureConstruction(Camera camera, float3 center)
    {
        var position = camera.transform.position;
        var rotation = camera.transform.rotation;
        float size = camera.orthographicSize;
        try
        {
            camera.transform.SetPositionAndRotation(new Vector3(center.x, position.y, center.z + 8f),
                Quaternion.Euler(90f, 0f, 0f));
            camera.orthographicSize = 31;
            CaptureView(camera, "TrafficConstruction");
        }
        finally
        {
            camera.transform.SetPositionAndRotation(position, rotation);
            camera.orthographicSize = size;
        }
    }

    static PointerEventData PointAt(GameObject control, Vector3 point)
    {
        Canvas.ForceUpdateCanvases();
        var pointer = new PointerEventData(EventSystem.current) { position = point };
        var hits = new List<RaycastResult>();
        EventSystem.current.RaycastAll(pointer, hits);
        Assert.IsNotEmpty(hits, control.name);
        Assert.AreEqual(control, hits[0].gameObject, control.name);
        pointer.pointerPressRaycast = hits[0];
        return pointer;
    }

    static void Press(UnityEngine.UI.Button button)
    {
        Canvas.ForceUpdateCanvases();
        var rect = button.GetComponent<RectTransform>();
        var pointer = PointAt(button.gameObject, rect.TransformPoint(rect.rect.center));
        Assert.IsTrue(ExecuteEvents.Execute(button.gameObject, pointer, ExecuteEvents.pointerClickHandler));
    }

    // Batch mode has no Game view backbuffer. Include the overlay in a camera render
    // for optional evidence, then restore normal uGUI presentation before the next tick.
    public static void CaptureView(Camera camera, string name)
    {
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "-trafficCaptureViews") < 0) return;
        var canvas = GameObject.Find("TrafficHUD").GetComponent<Canvas>();
        var previous = RenderTexture.active;
        var target = camera.targetTexture;
        var mode = canvas.renderMode;
        var worldCamera = canvas.worldCamera;
        var plane = canvas.planeDistance;
        var rt = RenderTexture.GetTemporary(1280, 720, 24, RenderTextureFormat.ARGB32);
        var pixels = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
        try
        {
            camera.targetTexture = rt;
            canvas.renderMode = RenderMode.ScreenSpaceCamera;
            canvas.worldCamera = camera;
            canvas.planeDistance = 1f;
            camera.GetComponent<TrafficViewControls>().RefreshSelection();
            Canvas.ForceUpdateCanvases();
            camera.Render();
            RenderTexture.active = rt;
            pixels.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
            System.IO.File.WriteAllBytes($"Logs/{name}.png", pixels.EncodeToPNG());
        }
        finally
        {
            camera.targetTexture = target;
            canvas.worldCamera = worldCamera;
            canvas.planeDistance = plane;
            canvas.renderMode = mode;
            Canvas.ForceUpdateCanvases();
            RenderTexture.active = previous;
            RenderTexture.ReleaseTemporary(rt);
            Object.Destroy(pixels);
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
        using var walkers = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianState>());
        var audit = em.World.GetOrCreateSystemManaged<CrossingEntryAudit>();
        audit.Roads = graph;
        audit.Paths = em.GetComponentData<PedestrianNetwork>(network).Graph;
        em.World.GetExistingSystemManaged<TrafficSimulationGroup>().AddSystemToUpdateList(audit);
        using var pedestrians = new CrosswalkCheck(em, audit);
        using var residents = new ResidentTripCheck(em, network);
        using var guests = em.CreateEntityQuery(typeof(CityVisitor));
        var walked = new HashSet<Entity>();
        var parkedWalks = new HashSet<Entity>();
        var visits = new Dictionary<Entity, PersonFact>();
        var finishedWalks = new HashSet<Entity>();
        var finishedDrives = new HashSet<Entity>();
        var incoming = new HashSet<Entity>();
        var throughTrips = new HashSet<Entity>();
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
        var pocketTrips = new HashSet<uint>();
        var changedLanes = new HashSet<uint>();
        var passing = new Dictionary<uint, (int Index, int Source, int Target)>();
        int passes = 0, greenThrough = 0, stoppedOnGreen = 0;
        int toCurb = 0;
        var holds = new int[16];
        var atLine = new int[16];
        var rightHolds = new int[16];
        var leftHolds = new int[16];
        int greenRights = 0, stoppedRights = 0, queuedRights = 0, startingRights = 0;
        int greenLefts = 0, stoppedLefts = 0, queuedLefts = 0, startingLefts = 0;
        int unexplainedTurns = 0;
        int insideRights = 0, stoppedInside = 0, waitingForWalk = 0;
        bool checkedDriver = false, checkedWage = false, checkedLeft = false;
        var heads = new Dictionary<int, float>();
        var leaders = new Entity[graph.Value.Lanes.Length];
        var yieldingRights = new HashSet<int>();
        var queueCauses = new int[16];
        int walkHeads = 0, walkFollowers = 0, rollingAhead = 0, behindTurn = 0;
        // One approach per trip and connector occurrence. A queue carried
        // over from red is different from braking to a stop during green.
        var rolling = new HashSet<(uint, int)>();
        var newStops = new HashSet<(uint, int)>();
        var yellowEntries = new HashSet<(uint, int)>();
        var stopCauses = new int[16];
        int openBeside = 0, delayedMerge = 0;
        var stalledLaps = new List<string>();
        int queued = 0, admitted = 0, sweepBusy = 0, sweepEmpty = 0, exitBusy = 0, junctionBusy = 0, empty = 0;
        var innerThrough = new HashSet<uint>();
        var outerThrough = new HashSet<uint>();
        var parallelTrips = new HashSet<uint>();
        var approachesInside = new HashSet<int>();
        int beside = 0;
        bool stopped = false, paired = false, independent = false;
        int peak = 0, maxJunctions = 0, previousExits = 0;
        int minFleet = int.MaxValue, movingSamples = 0, movingPeak = 0;
        int inView = 0, movingInView = 0, samples = 0;
        const int warmupFrames = 480, mixFrames = 2400, fleetFrames = mixFrames + 480;
        int carSamples = 0, walkerSamples = 0, mixSamples = 0, laps = 0;
        var camera = Camera.main;
        Assert.IsTrue(camera && camera.orthographic && camera.GetComponent<TrafficViewControls>());
        Assert.AreEqual(70.5f, camera.orthographicSize, 0.01f);
        var originalStep = Time.captureDeltaTime;
        try
        {
            Time.captureDeltaTime = 0.125f;
            for (int frame = 0; frame < fleetFrames; ++frame)
            {
                yield return null;
                // Always sample six minutes. Ending at lap two makes the
                // denominator depend on the very traffic we are measuring.
                byRoad.Clear();
                active.Clear();
                queue.Clear();
                approachesInside.Clear();
                var firstPhase = em.GetComponentData<JunctionSignal>(controllers[0]).Phase;
                foreach (var controller in controllers)
                {
                    var signal = em.GetComponentData<JunctionSignal>(controller);
                    byRoad.Add(signal.RoadIndex, signal);
                    if (frame > 1) CheckColors(em, controller, signal, graph);
                    independent |= signal.Phase != firstPhase;
                }
                using var vehicles = cars.ToEntityArray(Allocator.Temp);
                if (frame >= warmupFrames && frame < mixFrames)
                {
                    carSamples += vehicles.Length;
                    walkerSamples += walkers.CalculateEntityCount();
                    ++mixSamples;
                }
                peak = math.max(peak, vehicles.Length);
                if (frame >= 16) minFleet = math.min(minFleet, vehicles.Length);
                int moving = 0, visible = 0;
                Assert.LessOrEqual(vehicles.Length, settings.MaxVehicles);
                TrafficClearanceCheck.AssertSeparated(em, vehicles);
                if (audit.Failure != null) Assert.Fail(audit.Failure);
                pedestrians.Sample(vehicles, byRoad);
                residents.Sample(vehicles);
                if (frame % 2 == 0)
                {
                    using var ids = guests.ToEntityArray(Allocator.Temp);
                    using var people = guests.ToComponentDataArray<CityVisitor>(Allocator.Temp);
                    int drivingNow = 0, walkingNow = 0;
                    for (int k = 0; k < ids.Length; ++k)
                    {
                        var guest = people[k];
                        var id = ids[k];
                        if (guest.OutsideExit >= 0) throughTrips.Add(id);
                        if (guest.Journey.Status == JourneyStatus.InTransit)
                        {
                            ++drivingNow;
                            if (em.HasComponent<WalkRequest>(id)) Assert.Fail("A motorist reserved walking data.");
                            if (guest.OutsideExit < 0 && em.HasComponent<VehicleTrip>(guest.Car))
                            {
                                int lane = em.GetComponentData<VehicleTrip>(guest.Car).StartLane;
                                for (int n = 0; n < graph.Value.Entrances.Length; ++n)
                                    if (lane == graph.Value.Entrances[n]) incoming.Add(id);
                            }
                            continue;
                        }
                        var request = em.GetComponentData<WalkRequest>(id);
                        if (request.Status == WalkStatus.Failed) Assert.Fail($"No walk for visitor {id}");
                        if (request.Status == WalkStatus.Walking)
                        {
                            ++walkingNow;
                            walked.Add(id);
                            if (guest.Journey.Status == JourneyStatus.FromCar) parkedWalks.Add(id);
                        }
                        if (guest.Person.ActivityLeft > 0f && walked.Contains(id)) visits[id] = guest.Person.Goal;
                        if (guest.Person.Goal == PersonFact.None && visits.TryGetValue(id, out var need))
                        {
                            Assert.AreEqual(JourneyStatus.Idle, guest.Journey.Status);
                            Assert.Zero(guest.Person.ActivityLeft);
                            Assert.Zero(need == PersonFact.Fed ? guest.Person.Hunger :
                                need == PersonFact.Rested ? guest.Person.Fatigue : guest.Person.Boredom);
                            if (parkedWalks.Contains(id)) finishedDrives.Add(id);
                            else if (guest.Car == Entity.Null) finishedWalks.Add(id);
                        }
                    }
                    if (frame % 480 == 0)
                        Debug.Log($"VISITORS {frame / 8}s, population {ids.Length + 48}, driving {drivingNow}, walking {walkingNow}, " +
                            $"visits {visits.Count}, walks from parking {parkedWalks.Count}, outbound {throughTrips.Count}");
                }
                heads.Clear();
                yieldingRights.Clear();
                foreach (var entity in vehicles)
                {
                    var car = em.GetComponentData<VehicleState>(entity);
                    // A right turn in the bend still owns the curb approach. A
                    // waiting right yields only for WALK, unlike a staged left.
                    var segment = graph.Value.Lanes[car.LaneId];
                    if (car.Speed <= 0.25f && car.RouteIndex > 0 && byRoad.TryGetValue(segment.RoadIndex, out var light) &&
                        light.IsWaitingTurn(em.GetComponentData<VehicleTrip>(entity).Id) &&
                        DirectionByteCodec.TryUnpack(segment.DirectionKey, out var dest, out var origin) &&
                        ((int)dest - (int)origin + 4) % 4 == 3)
                        yieldingRights.Add(em.GetBuffer<RouteLane>(entity, true)[car.RouteIndex - 1].LaneId);
                    if (!heads.TryGetValue(car.LaneId, out float end) || car.Distance > end)
                    {
                        heads[car.LaneId] = car.Distance;
                        leaders[car.LaneId] = entity;
                    }
                    // The inner lane and turn pocket have distinct IDs even
                    // on the shared approach. Count the physical queue head.
                    int sibling = graph.Value.Sibling(car.LaneId);
                    if (sibling >= 0 && graph.Value.SharesEntry(car.LaneId, sibling,
                            car.Distance - em.GetComponentData<VehicleSize>(entity).Length * 0.5f) &&
                        (!heads.TryGetValue(sibling, out float shared) || car.Distance > shared))
                    {
                        heads[sibling] = car.Distance;
                        leaders[sibling] = entity;
                    }
                }
                foreach (var entity in vehicles)
                {
                    var trip = em.GetComponentData<VehicleTrip>(entity);
                    if (trip.Status == TripStatus.Pending) continue;
                    Assert.AreEqual(TripStatus.Driving, trip.Status);
                    if (!checkedWage && em.HasComponent<VehicleRequester>(entity))
                    {
                        var rider = em.GetComponentData<VehicleRequester>(entity).Value;
                        if (em.HasComponent<ResidentState>(rider))
                        {
                            var person = em.GetComponentData<ResidentState>(rider);
                            bool wage = person.Goal == PersonFact.Fed && (person.Facts & PersonFact.Paid) == 0;
                            if (!checkedDriver || wage)
                            {
                                InspectDriver(camera, em, entity, rider);
                                checkedDriver = true;
                                checkedWage = wage;
                            }
                        }
                    }
                    var state = em.GetComponentData<VehicleState>(entity);
                    var pose = em.GetComponentData<Unity.Transforms.LocalTransform>(entity);
                    if (state.Speed > 0.25f) ++moving;
                    if (frame % 8 == 0)
                    {
                        Vector3 point = camera.WorldToViewportPoint(pose.Position);
                        if (point.z > 0 && point.x > 0 && point.x < 1 && point.y > 0 && point.y < 1)
                        {
                            ++visible;
                            if (frame >= 480 && state.Speed > 0.25f) ++movingInView;
                        }
                    }
                    var route = em.GetBuffer<RouteLane>(entity, true);
                    Assert.AreEqual(trip.StartLane, route[0].LaneId);
                    Assert.AreEqual(trip.DestinationLane, route[route.Length - 1].LaneId);
                    Assert.AreEqual(state.LaneId, route[state.RouteIndex].LaneId);
                    starts.Add(trip.StartLane);

                    var lane = graph.Value.Lanes[state.LaneId];
                    if (graph.Value.Roads[lane.RoadIndex].Closed(lane)) Assert.Fail("Vehicle entered construction.");
                    Assert.IsFalse(graph.Value.IsPocket(trip.StartLane), "Mid-fork departure");
                    Assert.AreEqual(-1, graph.Value.Crossover(trip.StartLane).x, "Mid-change departure");
                    if (graph.Value.Crossover(state.LaneId).x >= 0) changedLanes.Add(trip.Id);
                    var change = em.GetComponentData<VehicleLaneChange>(entity);
                    if (change.Active)
                    {
                        Assert.Zero(trip.ViaLoop, "The dedicated lap must stay on its planned lanes.");
                        Assert.AreEqual(graph.Value.OtherLane(state.LaneId), change.TargetLane);
                        Assert.IsFalse(graph.Value.IsPocket(change.TargetLane), "Cannot pass via the left pocket.");
                        Assert.AreEqual(lane.DirectionKey, graph.Value.Lanes[change.TargetLane].DirectionKey);
                        passing[trip.Id] = (state.RouteIndex, state.LaneId, change.TargetLane);
                    }
                    else if (passing.Remove(trip.Id, out var pass) && state.RouteIndex > pass.Index)
                    {
                        // An adaptive pass leaves a lateral edge in route history.
                        // A planned crossover, proposal or cancelled sweep does not count.
                        Assert.AreEqual(pass.Source, route[pass.Index].LaneId);
                        Assert.AreEqual(pass.Target, route[pass.Index + 1].LaneId);
                        ++passes;
                        if (pass.Target < pass.Source) ++toCurb;
                    }
                    if (graph.Value.IsPocket(state.LaneId)) pocketTrips.Add(trip.Id);
                    var road = graph.Value.Roads[lane.RoadIndex];
                    if (road.Type == RoadAuthoring.RoadType.Intersection)
                    {
                        Assert.IsTrue(byRoad[lane.RoadIndex].HasGrant(trip.Id));
                        Assert.LessOrEqual(math.cmax(math.abs(pose.Position.xz - road.Center.xz)), 15.01f);
                        if (!active.Add(lane.RoadIndex)) paired = true;
                        if (state.RouteIndex > 0)
                        {
                            int approach = route[state.RouteIndex - 1].LaneId;
                            Assert.IsTrue(DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from));
                            if (byRoad[lane.RoadIndex].Allows(from) && ((int)to - (int)from + 4) % 4 == 3)
                            {
                                ++insideRights;
                                if (state.Speed <= 0.25f)
                                {
                                    ++stoppedInside;
                                    if (byRoad[lane.RoadIndex].IsWaitingTurn(trip.Id)) ++waitingForWalk;
                                }
                            }
                            if (((int)to - (int)from + 4) % 4 == 2)
                            {
                                var street = graph.Value.Roads[graph.Value.Lanes[approach].RoadIndex];
                                if (approach < street.FirstLane + 2) outerThrough.Add(trip.Id);
                                else innerThrough.Add(trip.Id);
                            }
                            if (approachesInside.Contains(graph.Value.Sibling(approach))) ++beside;
                            approachesInside.Add(approach);
                        }
                        visited.Add(lane.RoadIndex);
                    }
                    else
                    {
                        float length = em.GetComponentData<VehicleSize>(entity).Length;
                        foreach (var other in queue)
                        {
                            if (graph.Value.Sibling(state.LaneId) == other.lane &&
                                math.abs(other.distance - state.Distance) < 2f)
                                parallelTrips.Add(trip.Id);
                            if (other.lane != state.LaneId) continue;
                            float gap = math.abs(state.Distance - other.distance) - 0.5f * (length + other.length);
                            Assert.GreaterOrEqual(gap, settings.MinGap - 0.001f, "Insufficient bumper gap.");
                        }
                        queue.Add((state.LaneId, state.Distance, length));
                        if (state.RouteIndex > 0 && state.Speed == 0f) stopped = true;
                        if (state.RouteIndex + 1 < route.Length && lane.Length - state.Distance < 15f)
                        {
                            var next = graph.Value.Lanes[route[state.RouteIndex + 1].LaneId];
                            if (byRoad.TryGetValue(next.RoadIndex, out var signal))
                            {
                                Assert.IsTrue(DirectionByteCodec.TryUnpack(next.DirectionKey, out var to, out var from));
                                if ((signal.Allows(from) || signal.ProtectedLeft(from)) && ((int)to - (int)from + 4) % 4 == 1)
                                {
                                    ++greenLefts;
                                    if (state.Speed <= 0.25f)
                                    {
                                        ++stoppedLefts;
                                        if (heads[state.LaneId] > state.Distance) ++queuedLefts;
                                        else if (signal.HasGrant(trip.Id)) ++startingLefts;
                                        else
                                        {
                                            var hold = signal.LeftHoldFor(from);
                                            if (signal.Remaining <= 0) hold = ThroughHold.Clearance;
                                            else if (signal.GrantCount == JunctionSignal.MaxGrants) hold = ThroughHold.Capacity;
                                            if (hold == ThroughHold.None && lane.Length - state.Distance - length * 0.5f <= 0.05f)
                                                ++unexplainedTurns;
                                            ++leftHolds[(int)hold];
                                            if (!checkedLeft && hold == ThroughHold.PreviousTurn && state.Speed == 0f &&
                                                lane.Length - state.Distance < 4f)
                                            {
                                                InspectDriver(camera, em, entity, Entity.Null, "Waiting for the turn ahead");
                                                checkedLeft = true;
                                            }
                                        }
                                    }
                                }
                                if (signal.Allows(from) && ((int)to - (int)from + 4) % 4 == 3)
                                {
                                    ++greenRights;
                                    if (state.Speed <= 0.25f)
                                    {
                                        ++stoppedRights;
                                        if (heads[state.LaneId] > state.Distance) ++queuedRights;
                                        else if (signal.HasGrant(trip.Id)) ++startingRights;
                                        else
                                        {
                                            var hold = signal.HoldFor(from, false);
                                            if (signal.Remaining <= 0) hold = ThroughHold.Clearance;
                                            else if (signal.GrantCount == JunctionSignal.MaxGrants) hold = ThroughHold.Capacity;
                                            if (hold == ThroughHold.None && lane.Length - state.Distance - length * 0.5f <= 0.05f)
                                                ++unexplainedTurns;
                                            ++rightHolds[(int)hold];
                                        }
                                    }
                                }
                                var approachKey = (trip.Id, state.RouteIndex);
                                if (signal.Aspect(from) == LightState.Yellow &&
                                    state.Distance + 0.5f * length > lane.Length + 0.001f)
                                    yellowEntries.Add(approachKey);
                                if (signal.Allows(from) && ((int)from + 2) % 4 == (int)to)
                                {
                                    ++greenThrough;
                                    if (state.Speed > 0.25f && lane.Length - state.Distance > length * 0.5f)
                                        rolling.Add(approachKey);
                                    if (state.Speed <= 0.25f)
                                    {
                                        ++stoppedOnGreen;
                                        // Trace a stopped follower to its physical lane head. Do
                                        // not discount unrelated walkers or a moving queue head.
                                        var lead = leaders[state.LaneId];
                                        var front = em.GetComponentData<VehicleState>(lead);
                                        bool follower = lead != entity;
                                        int adjacent = graph.Value.OtherLane(state.LaneId);
                                        if (follower && adjacent >= 0 && !heads.ContainsKey(adjacent)) ++openBeside;
                                        var plan = em.GetBuffer<RouteLane>(lead, true);
                                        if (front.Speed > 0.25f || front.RouteIndex + 1 >= plan.Length) ++rollingAhead;
                                        else
                                        {
                                            var link = graph.Value.Lanes[plan[front.RouteIndex + 1].LaneId];
                                            if (link.RoadIndex == next.RoadIndex &&
                                                DirectionByteCodec.TryUnpack(link.DirectionKey, out var heading, out var side))
                                            {
                                                int turn = ((int)heading - (int)side + 4) % 4;
                                                if (turn != 2) ++behindTurn;
                                                var cause = signal.HasGrant(em.GetComponentData<VehicleTrip>(lead).Id)
                                                    ? ThroughHold.None : turn == 1 ? signal.LeftHoldFor(side) :
                                                    signal.HoldFor(side, front.LaneId > graph.Value.OtherLane(front.LaneId));
                                                ++queueCauses[(int)cause];
                                                if (cause == ThroughHold.Crossing ||
                                                    cause == ThroughHold.PreviousTurn && yieldingRights.Contains(front.LaneId))
                                                {
                                                    if (follower) ++walkFollowers;
                                                    else ++walkHeads;
                                                }
                                                if (cause == ThroughHold.MergeGap && front.RouteIndex + 2 < plan.Length &&
                                                    graph.Value.Crossover(plan[front.RouteIndex + 2].LaneId).x < 0)
                                                    ++delayedMerge;
                                            }
                                        }
                                        int exit = route[state.RouteIndex + 2].LaneId;
                                        int2 sweep = graph.Value.Crossover(exit);
                                        if (heads[state.LaneId] <= state.Distance && !signal.HasGrant(trip.Id))
                                        {
                                            var reason = signal.HoldFor(from, state.LaneId > graph.Value.OtherLane(state.LaneId));
                                            if (reason == ThroughHold.None)
                                            {
                                                if (signal.Remaining <= 0) reason = ThroughHold.Clearance;
                                                else if (signal.GrantCount == JunctionSignal.MaxGrants) reason = ThroughHold.Capacity;
                                            }
                                            ++holds[(int)reason];
                                            if (lane.Length - state.Distance - length * 0.5f <= 0.05f)
                                            {
                                                if (reason == ThroughHold.None && atLine[0] == 0)
                                                {
                                                    heads.TryGetValue(graph.Value.Sibling(state.LaneId), out float otherHead);
                                                    Debug.Log($"UNEXPLAINED frame {frame}, trip {trip.Id}, lane {state.LaneId} " +
                                                        $"at {state.Distance}/{lane.Length}, sibling head {otherHead}, " +
                                                        $"change {change.Active}, phase {signal.Phase}, connector {route[state.RouteIndex + 1].LaneId}");
                                                }
                                                ++atLine[(int)reason];
                                                if (rolling.Contains(approachKey) && reason != ThroughHold.Crossing &&
                                                    !(reason == ThroughHold.PreviousTurn && yieldingRights.Contains(state.LaneId)) &&
                                                    newStops.Add(approachKey)) ++stopCauses[(int)reason];
                                            }
                                        }
                                        if (heads[state.LaneId] > state.Distance) ++queued;
                                        else if (signal.HasGrant(trip.Id)) ++admitted;
                                        else if (sweep.x >= 0)
                                        {
                                            if (heads.ContainsKey(exit) || heads.ContainsKey(sweep.x) || heads.ContainsKey(sweep.y))
                                                ++sweepBusy;
                                            else ++sweepEmpty;
                                        }
                                        else if (heads.ContainsKey(exit)) ++exitBusy;
                                        else if (signal.GrantCount != 0) ++junctionBusy;
                                        else ++empty;
                                    }
                                }
                                else rolling.Remove(approachKey);
                                if (state.Distance + 0.5f * length > lane.Length + 0.001f)
                                {
                                    Assert.IsTrue(signal.Allows(from) || signal.RightOnRedTripId == trip.Id ||
                                        signal.ProtectedLeft(from) && ((int)to - (int)from + 4) % 4 == 1 ||
                                        pedestrians.EnteredOnYellow(trip.Id, state.RouteIndex + 1),
                                        "A front bumper passed a closed signal without permission.");
                                    Assert.IsTrue(signal.HasGrant(trip.Id));
                                }
                            }
                        }
                    }
                    if (trip.ViaLoop != 0)
                    {
                        if (frame == fleetFrames - 1 && state.Speed <= 0.25f && stalledLaps.Count < 4 && state.RouteIndex + 2 < route.Length)
                        {
                            int exit = route[state.RouteIndex + 2].LaneId;
                            stalledLaps.Add($"trip {trip.Id} lane {state.LaneId} at {state.Distance:F1} m, " +
                                $"next {route[state.RouteIndex + 1].LaneId}/{exit}, crossover {graph.Value.Crossover(exit).x >= 0}");
                        }
                        int index = 0;
                        while (index < route.Length && route[index].LaneId != graph.Value.ClockwiseLoop[0]) index++;
                        Assert.Less(index + 12, route.Length);
                        for (int k = 0; k < 11; k++)
                            Assert.AreEqual(graph.Value.ClockwiseLoop[k], route[index + k].LaneId);
                        // After four right turns, change lanes before entering
                        // the pocket on the return to the starting approach.
                        int sweep = route[index + 11].LaneId;
                        Assert.AreEqual(graph.Value.ClockwiseLoop[11], graph.Value.Crossover(sweep).x);
                        int returning = route[index + 12].LaneId;
                        Assert.IsTrue(graph.Value.IsPocket(returning));
                        Assert.AreEqual(graph.Value.OtherLane(graph.Value.ClockwiseLoop[0]), graph.Value.Sibling(returning));
                    }
                    if (state.LaneId == trip.DestinationLane && state.Distance > lane.Length - 5f)
                    {
                        exits.Add(entity);
                        if (trip.ViaLoop != 0) loopExits.Add(entity);
                    }
                }
                movingSamples += moving;
                if (frame >= 480 && frame % 8 == 0)
                {
                    inView += visible;
                    ++samples;
                }
                if (frame == 1440) CaptureView(camera, "TrafficAtThreeMinutes");
                movingPeak = math.max(movingPeak, moving);
                if (frame == 16)
                {
                    Debug.Log($"CITY START {vehicles.Length} cars, {visible} in view, {moving} moving.");
                    Assert.GreaterOrEqual(visible, 10);
                    CaptureView(camera, "TrafficMap");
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
        Assert.IsTrue(checkedDriver, "No resident driver could be inspected.");
        incoming.IntersectWith(finishedDrives);
        Debug.Log($"VISITORS {walked.Count} walked, {parkedWalks.Count} walked from parking, " +
            $"{visits.Count} reached activities, observed need resets for {finishedWalks.Count} walkers and " +
            $"{finishedDrives.Count} drivers including {incoming.Count} arrivals from outside town, {throughTrips.Count} outbound.");
        Assert.Greater(incoming.Count, 0, "No arriving driver parked, walked to the door and fulfilled a need.");
        Assert.Greater(parkedWalks.Count, 0);
        Assert.Greater(finishedWalks.Count, 0);
        Assert.Greater(finishedDrives.Count, 0);
        Assert.Greater(throughTrips.Count, 0);

        int finished = 0;
        laps = 0;
        foreach (var car in exits) if (!em.Exists(car)) ++finished;
        foreach (var car in loopExits) if (!em.Exists(car)) ++laps;
        uint spawned = em.GetComponentData<TrafficDemand>(network).LastId;
        Debug.Log($"BLOCK spawned {spawned}, peak {peak}, completed {finished}, laps {laps}, concurrent junctions {maxJunctions}, paired {paired}.");
        Debug.Log($"CITY DENSITY minimum {minFleet}, moving mean {movingSamples / 2400f:F1}, moving peak {movingPeak}.");
        Debug.Log($"CITY LANES {pocketTrips.Count} trips used a left pocket, {parallelTrips.Count} trips sampled side by side, {beside} samples with adjacent lanes both crossing.");
        Assert.Greater(pocketTrips.Count, 0);
        Debug.Log($"CITY THROUGH {outerThrough.Count} trips on outer throughs, {innerThrough.Count} on inner throughs, {changedLanes.Count} changed lanes between junctions.");
        Debug.Log($"CITY FLOW {passes} completed adaptive passes, {stoppedOnGreen}/{greenThrough} straight approach samples stopped on green within 15 m of the line.");
        Debug.Log($"CITY CHANGES {toCurb} to curb, {passes - toCurb} to inner.");
        Debug.Log($"CITY LEFTS {stoppedLefts}/{greenLefts} stopped on green within 15 m, " +
            $"{queuedLefts} behind a leader, {startingLefts} granted.");
        var leftCauses = new List<string>();
        for (int i = 0; i < leftHolds.Length; ++i)
            if (leftHolds[i] > 0) leftCauses.Add($"{(ThroughHold)i} {leftHolds[i]}");
        Debug.Log($"CITY LEFT HOLDS {string.Join(", ", leftCauses)}");
        var causes = new List<string>();
        for (int i = 0; i < holds.Length; ++i)
            if (holds[i] > 0) causes.Add($"{(ThroughHold)i} {holds[i]}/{atLine[i]}");
        Debug.Log("CITY HOLDS (head / at line) " + string.Join(", ", causes));
        causes.Clear();
        for (int i = 0; i < stopCauses.Length; ++i)
            if (stopCauses[i] > 0) causes.Add($"{(ThroughHold)i} {stopCauses[i]}");
        Debug.Log($"CITY BRAKING {newStops.Count} moving straight approaches stopped at the line during green, " +
            $"{yellowEntries.Count} yellow entries sampled. {string.Join(", ", causes)}");
        causes.Clear();
        for (int i = 0; i < queueCauses.Length; ++i)
            if (queueCauses[i] > 0) causes.Add($"{(ThroughHold)i} {queueCauses[i]}");
        int pedestrianDelays = walkHeads + walkFollowers;
        Debug.Log($"CITY THROUGH excluding pedestrian holds {stoppedOnGreen - pedestrianDelays}/{greenThrough - pedestrianDelays}, " +
            $"walk heads {walkHeads}, walk followers {walkFollowers}, discharging {rollingAhead}, behind turns {behindTurn}, " +
            $"empty beside follower {openBeside}, behind another merge {delayedMerge}. Causes including followers {string.Join(", ", causes)}.");
        causes.Clear();
        for (int i = 0; i < rightHolds.Length; ++i)
            if (rightHolds[i] > 0) causes.Add($"{(ThroughHold)i} {rightHolds[i]}");
        Debug.Log($"CITY RIGHTS {stoppedRights}/{greenRights} stopped on green within 15 m, " +
            $"{queuedRights} behind a leader, {startingRights} granted. Denials {string.Join(", ", causes)}. " +
            $"Inside {stoppedInside}/{insideRights} stopped, {waitingForWalk} yielding to walkers.");
        Assert.Zero(atLine[(int)ThroughHold.None], "A stopped lead through car was denied green without a reason.");
        Assert.Zero(unexplainedTurns, "A stopped lead turn was denied green at the line without a reason.");
        Assert.IsTrue(checkedLeft, "Did not inspect a stopped left turn on green.");
        Debug.Log($"CITY WAITS {queued} behind a leader, {admitted} already granted. " +
            $"Queue heads awaiting a crossover with occupied/empty lanes {sweepBusy}/{sweepEmpty}, " +
            $"occupied straight exit {exitBusy}, empty straight exit with/without other grants {junctionBusy}/{empty}.");
        if (stalledLaps.Count != 0) Debug.Log($"CITY LAPS stopped at last sample. {string.Join(" | ", stalledLaps)}");
        Assert.Greater(innerThrough.Count, 0);
        Assert.Greater(outerThrough.Count, 0);
        Assert.Greater(changedLanes.Count, 0);
        Assert.Greater(beside, 0, "Expected a through or right turn alongside a left from the same approach.");
        Assert.Greater(parallelTrips.Count, 0, "Expected side-by-side cars on the widened approaches.");
        var surface = GameObject.Find("Traffic Street Surface");
        Assert.IsNotNull(surface);
        var mesh = surface.GetComponent<MeshFilter>().sharedMesh;
        Assert.AreEqual(4, mesh.subMeshCount);
        Assert.Greater(mesh.GetIndexCount(3), 0u, "The new curbs should replace the raised straight tiles.");
        Assert.GreaterOrEqual(minFleet, 75, "The city should stay populated after the opening wave.");
        Debug.Log($"CITY MIX {carSamples / (float)mixSamples:F1} active cars and {walkerSamples / (float)mixSamples:F1} walkers on average from minute one to five.");
        Assert.Greater(carSamples, walkerSamples, "The default population should put more cars than pedestrians in motion.");
        Assert.Greater(movingSamples, 2400 * 10, "The streets must keep moving.");
        Debug.Log($"CITY MAP after minute one, {inView / (float)samples:F1} in view and {movingInView / (float)samples:F1} moving on average.");
        Assert.Greater(inView, samples * 8);
        Assert.Greater(movingInView, samples * 2);
        Debug.Log($"CITY CROWD peak {pedestrians.PeakGroup} on one directed crossing, {pedestrians.SideBySide} paired observations.");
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
        Assert.AreEqual(graph.Value.Roads[signal.RoadIndex].LaneCount == 16 ? 4 : 3, lines.Length);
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
        int closed = 0;
        for (int i = 0; i < graph.Lanes.Length; ++i)
        {
            var path = graph.Lanes[i];
            var tile = graph.Roads[path.RoadIndex];
            bool south = tile.Center.Equals(new float3(300, 0, 180)) &&
                path.DirectionKey == DirectionByteCodec.Pack(RoadDirection.South, RoadDirection.North);
            Assert.AreEqual(south, tile.Closed(path));
            if (south) ++closed;
        }
        Assert.GreaterOrEqual(closed, 2);
        Assert.IsTrue(graph.FiveLane);
        Assert.AreEqual(graph.Lanes.Length, graph.TurnBranches.Length);
        Assert.AreEqual(6, graph.Entrances.Length);
        Assert.AreEqual(6, graph.Exits.Length);
        Assert.AreEqual(12, graph.ClockwiseLoop.Length);
        var block = new[] { (100,60), (120,60), (120,40), (120,20), (120,0), (100,0),
            (80,0), (60,0), (60,20), (60,40), (60,60), (80,60) };
        for (int i = 0; i < block.Length; ++i)
        {
            int id = graph.ClockwiseLoop[i];
            var lane = graph.Lanes[id];
            Assert.AreEqual(new float3(block[i].Item1 * 1.5f - 60, 0, block[i].Item2 * 1.5f - 30),
                graph.Roads[lane.RoadIndex].Center);
            bool connected = false;
            for (int j = 0; j < lane.SuccessorCount; ++j)
                connected |= graph.Successors[lane.FirstSuccessor + j] == graph.ClockwiseLoop[(i + 1) % block.Length];
            Assert.IsTrue(connected, $"Break at loop lane {id}");
        }
        var incoming = new int[graph.Lanes.Length];
        int junctionPaths = 0;
        int approaches = 0;
        int splits = 0, pockets = 0, crossovers = 0, straights = 0;
        int samples = 0, links = 0;
        int openEnds = 0;
        for (int i = 0; i < graph.Lanes.Length; ++i)
        {
            var lane = graph.Lanes[i];
            var road = graph.Roads[lane.RoadIndex];
            Assert.That(i, Is.InRange(road.FirstLane, road.FirstLane + road.LaneCount - 1));
            Assert.IsTrue(DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from));
            Assert.AreNotEqual(to, from);
            Assert.AreEqual(samples, lane.FirstSample);
            Assert.AreEqual(links, lane.FirstSuccessor);
            samples += lane.SampleCount;
            links += lane.SuccessorCount;
            int slot = i - road.FirstLane;
            var sweep = graph.Crossover(i);
            if (road.Type == RoadAuthoring.RoadType.Straight)
            {
                if (slot == 0) ++straights;
                Assert.GreaterOrEqual((int)road.LaneCount, 4);
                if (slot < 4)
                {
                    int other = graph.OtherLane(i);
                    Assert.AreEqual(i + (slot < 2 ? 2 : -2), other);
                    Assert.AreEqual(lane.DirectionKey, graph.Lanes[other].DirectionKey);
                    var d = math.abs(graph.Samples[lane.FirstSample].Position.xz - road.Center.xz);
                    Assert.AreEqual(15f, math.cmax(d), 0.001f);
                    Assert.AreEqual(slot < 2 ? 6.5f : 3.25f, math.cmin(d), 0.001f);
                }
                if (sweep.x >= 0)
                {
                    ++crossovers;
                    Assert.AreEqual(graph.OtherLane(sweep.x), sweep.y);
                    Assert.AreEqual(road.FirstLane, graph.Roads[graph.Lanes[sweep.x].RoadIndex].FirstLane);
                    Assert.IsFalse(graph.IsPocket(i));
                }
            }
            if (road.Type == RoadAuthoring.RoadType.Intersection)
            {
                if (road.Center.z == -30)
                {
                    Assert.AreEqual(8, road.LaneCount);
                    Assert.AreNotEqual(RoadDirection.South, from);
                    Assert.AreNotEqual(RoadDirection.South, to);
                }
                else Assert.IsTrue(road.LaneCount == 8 || road.LaneCount == 16);
                Assert.That((int)lane.SuccessorCount, Is.InRange(1, 3));
                junctionPaths++;
            }
            if (lane.SuccessorCount == 0) openEnds++;
            int sibling = graph.Sibling(i);
            if (sibling >= 0)
            {
                Assert.AreEqual(i, graph.Sibling(sibling));
                Assert.AreEqual(lane.RoadIndex, graph.Lanes[sibling].RoadIndex);
                Assert.AreNotEqual(graph.IsPocket(i), graph.IsPocket(sibling));
                Assert.AreEqual(graph.Samples[lane.FirstSample].Position, graph.Samples[graph.Lanes[sibling].FirstSample].Position);
                if (graph.IsPocket(i)) ++splits;
            }
            if (graph.IsPocket(i))
            {
                ++pockets;
                Assert.AreEqual(1, lane.SuccessorCount);
                var stop = graph.Samples[lane.FirstSample + lane.SampleCount - 1].Position;
                Assert.AreEqual(15f, math.distance(stop, road.Center), 0.001f);
                var entry = graph.Samples[lane.FirstSample];
                var taper = graph.Samples[lane.FirstSample + 1];
                Assert.GreaterOrEqual(taper.Distance, 6f, "The middle of a block must stay clear of turning traffic.");
                Assert.Less(math.distance(taper.Position, entry.Position +
                    taper.Distance * math.normalize(stop - road.Center)), 0.001f);
            }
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
                if (graph.Roads[next.RoadIndex].Type == RoadAuthoring.RoadType.Intersection)
                {
                    if (j == 0 && slot < 2) ++approaches;
                    int turn = ((int)nextTo - (int)nextFrom + 4) % 4;
                    Assert.AreEqual(graph.IsPocket(i), turn == 1);
                    if (turn == 3) Assert.Less(slot, 2, "Right turns belong to the curb lane");
                    if (turn == 2)
                    {
                        var start = graph.Samples[next.FirstSample].Position - graph.Roads[next.RoadIndex].Center;
                        var end = graph.Samples[next.FirstSample + next.SampleCount - 1].Position - graph.Roads[next.RoadIndex].Center;
                        Assert.AreEqual(slot < 2 ? 6.5f : 3.25f, math.cmin(math.abs(start.xz)), 0.001f);
                        Assert.AreEqual(30f, math.distance(start, end), 0.001f);
                    }
                }
                if ((exitMask & (1 << (int)nextTo)) != 0)
                {
                    int first = graph.Successors[lane.FirstSuccessor];
                    Assert.IsTrue(graph.Sibling(first) == nextIndex || graph.Crossover(nextIndex).x == first,
                        $"Unexpected duplicate movement from {i} to {nextIndex}");
                }
                exitMask |= 1 << (int)nextTo;
            }
        }
        Assert.AreEqual(66, straights);
        Assert.AreEqual(168, junctionPaths);
        Assert.AreEqual(53, approaches);
        Assert.AreEqual(42, pockets);
        Assert.AreEqual(31, splits);
        Assert.Greater(crossovers, 0);
        Assert.AreEqual(samples, graph.Samples.Length);
        Assert.AreEqual(links, graph.Successors.Length);
        Assert.AreEqual(6, openEnds);
        Assert.AreEqual(6, Array.FindAll(incoming, count => count == 0).Length);
        Debug.Log($"CITY GRAPH {graph.Lanes.Length} paths, {links} links, {samples} samples, {pockets} pockets, {crossovers} lane changes.");
    }
}
#endif
