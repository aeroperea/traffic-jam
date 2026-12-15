using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using Unity.Burst;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEditor.SceneManagement;
using UnityEngine;
using Stopwatch = System.Diagnostics.Stopwatch;

/// <summary>Simulation-only timing on the authored city, including pedestrians, trips and structural playback.</summary>
public static class TrafficCityBenchmark
{
    const int Runs = 7, WarmTicks = 300, Ticks = 1800, Population = 2048;
    const float Step = 0.05f;

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Use an isolated batch Editor.");
        TrafficScaleBenchmark.Run();
        bool previous = BurstCompiler.Options.EnableBurstCompileSynchronously;
        try
        {
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
            var scene = EditorSceneManager.OpenScene("Assets/Scenes/Traffic Roads.unity");
            var root = scene.GetRootGameObjects().Single(g => g.GetComponent<RoadNetworkAuthoring>());
            var network = root.GetComponent<RoadNetworkAuthoring>();
            var residents = root.GetComponent<ResidentAuthoring>();
            var walking = root.GetComponent<PedestrianAuthoring>();
            var spawner = root.GetComponent<TrafficSpawnerAuthoring>();
            var tiles = root.GetComponentsInChildren<RoadAuthoring>().Where(r => r.isActiveAndEnabled).ToArray();
            var starts = new List<int>();
            var places = new List<PlaceAccess>();
            using var graph = RoadGraphBuilder.Build(tiles, network.connectionTolerance, Allocator.Persistent, network);
            using var paths = PedestrianGraphBuilder.Build(ref graph.Value, walking.pivotHeight, walking.walkersPerPath,
                starts, Allocator.Persistent);
            using var domain = ResidentGraphBuilder.Build(ref graph.Value, residents, places, Allocator.Persistent, paths, walking.speed);
            using var routes = ResidentGraphBuilder.BakeWalks(paths, places, Allocator.Persistent);
            Debug.Log($"CITYBENCH residents={Population} roads={tiles.Length} walkers={starts.Count} " +
                $"fleet={spawner.carPrefabs.Length} speed={walking.speed} dt={Step} warmup={WarmTicks} samples={Ticks} runs={Runs}");
            var medians = new double[Runs];
            var pooled = new double[Runs * Ticks];
            var load = default(TrafficBenchmarkLoad);
            for (int run = 0; run <= Runs; ++run)
            {
                if (run == 1) load = TrafficBenchmarkLoad.Start();
                using var world = new World("City benchmark");
                var em = world.EntityManager;
                var owner = em.CreateEntity(typeof(RoadNetwork), typeof(ResidentNetwork), typeof(PedestrianNetwork),
                    typeof(PedestrianPopulation), typeof(WalkRouteCache), typeof(TrafficSettings), typeof(TrafficDemand));
                em.SetComponentData(owner, new RoadNetwork { Graph = graph });
                em.SetComponentData(owner, new ResidentNetwork { Domain = domain, NeedInterval = residents.needInterval });
                em.SetComponentData(owner, new WalkRouteCache { Routes = routes });
                var model = em.CreateEntity(typeof(Prefab), typeof(LocalTransform));
                em.SetComponentData(owner, new PedestrianNetwork { Prefab = model, Graph = paths, Speed = walking.speed });
                em.SetComponentData(owner, new PedestrianPopulation { Prefab = model, Speed = walking.speed });
                var seeds = em.AddBuffer<PedestrianStart>(owner);
                foreach (int start in starts) seeds.Add(new PedestrianStart { Segment = start });
                AddFleet(em, owner, spawner);
                AddPlaces(em, owner, places, graph.Value.Entrances.Length);
                if (spawner.localParking)
                {
                    var bays = RoadNetworkAuthoring.BuildAmbientBays(ref graph.Value, places,
                        () => em.CreateEntity(typeof(ParkingBay)));
                    em.AddBuffer<AmbientBay>(owner).CopyFrom(bays);
                }
                for (int i = 0; i < graph.Value.Roads.Length; ++i)
                {
                    var tile = graph.Value.Roads[i];
                    if (tile.Type != RoadAuthoring.RoadType.Intersection) continue;
                    var signal = tiles.Single(t => ((float3)t.transform.position).Equals(tile.Center)).GetComponent<IntersectionAuthoring>();
                    em.SetComponentData(em.CreateEntity(typeof(JunctionSignal)), new JunctionSignal
                    {
                        RoadIndex = i, StartOffsetSeconds = signal ? signal.startOffsetSeconds : 0
                    });
                }
                var times = new double[Ticks];
                Measure(world, owner, times, run);
                if (run == Runs) load.Report("city");
                if (run == 0) continue;
                Array.Copy(times, 0, pooled, (run - 1) * Ticks, Ticks);
                var raw = new StringBuilder($"CITYBENCH run={run} tick_us");
                foreach (double ms in times) raw.Append(',').Append((ms * 1000).ToString("F1", CultureInfo.InvariantCulture));
                Debug.Log(raw.ToString());
                Array.Sort(times);
                medians[run - 1] = Median(times);
                Debug.Log($"CITYBENCH run={run} ms/tick median={Median(times):F4} p95={times[Ticks * 95 / 100 - 1]:F4} mean={times.Average():F4}");
            }
            Array.Sort(medians);
            Array.Sort(pooled);
            Debug.Log($"CITYBENCH summary median_of_medians={Median(medians):F4} " +
                $"range=[{medians[0]:F4},{medians[Runs - 1]:F4}] pooled_p95={pooled[pooled.Length * 95 / 100 - 1]:F4}");
        }
        finally { BurstCompiler.Options.EnableBurstCompileSynchronously = previous; }
    }

    static double Median(double[] s) => (s[(s.Length - 1) / 2] + s[s.Length / 2]) * 0.5;

    static void AddFleet(EntityManager em, Entity owner, TrafficSpawnerAuthoring config)
    {
        var template = em.CreateArchetype(typeof(Prefab), typeof(Car), typeof(LocalTransform), typeof(VehicleSize),
            typeof(VehicleState), typeof(VehicleTrip), typeof(VehicleLaneChange), typeof(VehicleMotionLimit),
            typeof(VehicleMotion), typeof(NeedsVehicleRoute), typeof(RouteLane));
        var fleet = new List<TrafficPrefab>();
        float maxLength = config.vehicleLength;
        foreach (var car in config.carPrefabs)
        {
            var mesh = car.GetComponent<MeshFilter>().sharedMesh;
            var size = new VehicleSize { Length = CarAuthoring.LengthOf(mesh), Width = CarAuthoring.WidthOf(mesh) };
            maxLength = math.max(maxLength, size.Length);
            var prefab = em.CreateEntity(template);
            em.SetComponentData(prefab, size);
            fleet.Add(new TrafficPrefab { Value = prefab, Length = size.Length, Width = size.Width });
        }
        var buffer = em.AddBuffer<TrafficPrefab>(owner);
        foreach (var item in fleet) buffer.Add(item);
        em.SetComponentData(owner, new TrafficSettings
        {
            MaxVehicles = config.maxVehicles, DistributedTarget = config.distributedTarget,
            LoopEvery = config.loopEvery, SpawnInterval = config.spawnInterval,
            CruiseSpeed = config.cruiseSpeed, Acceleration = config.acceleration, Braking = config.braking,
            VehicleLength = maxLength, MinGap = config.minGap, GreenSeconds = config.greenSeconds,
            YellowSeconds = config.yellowSeconds, ClearanceSeconds = config.clearanceSeconds,
            WalkSeconds = config.walkSeconds, AllowRightOnRed = config.allowRightOnRed
        });
    }

    static void AddPlaces(EntityManager em, Entity owner, List<PlaceAccess> places, int boundaries)
    {
        em.AddBuffer<PlaceAccess>(owner);
        em.AddBuffer<DepartureGate>(owner).Resize(boundaries, NativeArrayOptions.ClearMemory);
        foreach (var original in places)
        {
            if (!original.Curbside) throw new InvalidOperationException("Expected city building pickups.");
            var place = original;
            place.Queue = em.CreateEntity(typeof(ParkingBay), typeof(VehicleOrder));
            em.GetBuffer<PlaceAccess>(owner).Add(place);
            em.GetBuffer<DepartureGate>(owner).Add(new DepartureGate { Queue = place.Queue, Lane = place.Entrance });
        }
        var type = em.CreateArchetype(typeof(ResidentState), typeof(ResidentJourney), typeof(WalkRequest));
        using var people = em.CreateEntity(type, Population, Allocator.Temp);
        for (int i = 0; i < people.Length; ++i) em.SetComponentData(people[i], ResidentState.Create(i, places.Count));
    }

    static void Measure(World world, Entity owner, double[] times, int run)
    {
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var systems = new[]
        {
            world.CreateSystem<ResidentSystem>(), world.CreateSystem<PedestrianPopulationSystem>(),
            world.CreateSystem<VehicleSpawnSystem>(), world.CreateSystem<VehicleRoutingSystem>(),
            world.CreateSystem<VehicleLaneChangeSystem>(), world.CreateSystem<PedestrianRequestSystem>(),
            world.CreateSystem<VehicleTrafficSystem>(), world.CreateSystem<PedestrianMovementSystem>(),
            world.CreateSystem<KinematicMovementSystem>(), world.CreateSystem<VehicleProgressSystem>(),
            world.CreateSystem<VehicleLaneChangePoseSystem>(), world.CreateSystem<WalkServiceSystem>(),
            world.CreateSystem<RoadJourneySystem>(), world.CreateSystem<VehicleRetirementSystem>()
        };
        for (int i = 0; i < WarmTicks + Ticks; ++i)
        {
            long start = Stopwatch.GetTimestamp();
            world.SetTime(new TimeData((i + 1) * (double)Step, Step));
            foreach (var system in systems) system.Update(world.Unmanaged);
            end.Update();
            em.CompleteAllTrackedJobs();
            world.Unmanaged.ResetUpdateAllocator();
            if (i >= WarmTicks) times[i - WarmTicks] = (Stopwatch.GetTimestamp() - start) * 1000.0 / Stopwatch.Frequency;
        }
        using var cars = em.CreateEntityQuery(typeof(Car));
        using var walkers = em.CreateEntityQuery(typeof(PedestrianState));
        using var people = em.CreateEntityQuery(typeof(ResidentJourney), typeof(ResidentState));
        using var trips = people.ToComponentDataArray<ResidentJourney>(Allocator.Temp);
        int walking = 0, boarding = 0;
        foreach (var trip in trips)
        {
            if (trip.Status == JourneyStatus.Failed) throw new InvalidOperationException("City trip failed.");
            if (trip.Status == JourneyStatus.Walking || trip.Status == JourneyStatus.ToCar || trip.Status == JourneyStatus.FromCar)
                ++walking;
            if (trip.Status == JourneyStatus.InTransit) ++boarding;
        }
        uint departures = em.GetComponentData<TrafficDemand>(owner).LastId;
        int active = cars.CalculateEntityCount(), pedestrians = walkers.CalculateEntityCount();
        Debug.Log($"CITYBENCH check run={run} departed={departures} active={active} walkers={pedestrians} " +
            $"walking_requests={walking} riding_or_waiting={boarding}");
        if (trips.Length != Population || departures < 10 || active < 5 || pedestrians < 110 || walking == 0 || boarding == 0)
            throw new InvalidOperationException("City simulation workload missing.");
    }
}

// Read OS counters outside the timed ticks only. Count activity from the rest of
// the machine, including processes that start and finish during the sample window.
internal struct TrafficBenchmarkLoad
{
#if UNITY_EDITOR_WIN
    [System.Runtime.InteropServices.DllImport("kernel32.dll")]
    static extern bool GetSystemTimes(out long idle, out long kernel, out long user);

    long total, busy, own;
    bool valid;

    public static TrafficBenchmarkLoad Start()
    {
        using var process = System.Diagnostics.Process.GetCurrentProcess();
        long used = process.TotalProcessorTime.Ticks;
        bool ok = GetSystemTimes(out long idle, out long kernel, out long user);
        return new TrafficBenchmarkLoad {
            total = kernel + user, busy = kernel + user - idle, own = used, valid = ok
        };
    }

    public void Report(string workload)
    {
        var end = Start();
        long elapsed = end.total - total;
        double other = 100.0 * Math.Max(0L, end.busy - busy - (end.own - own)) / elapsed;
        bool quiet = valid && end.valid && elapsed > 0 && other <= 10;
        Debug.Log($"BENCHLOAD {workload} external_cpu_percent={other:F2} quiet={quiet}");
    }
#else
    public static TrafficBenchmarkLoad Start() => default;
    public void Report(string workload) => Debug.Log($"BENCHLOAD {workload} external_cpu_percent=unknown quiet=False");
#endif
}
