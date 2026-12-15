using System;
using System.Globalization;
using System.Text;
using Unity.Burst;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;
using Stopwatch = System.Diagnostics.Stopwatch;

/// <summary>Run from the project root with unity run . -- -nographics -executeMethod TrafficScaleBenchmark.Run</summary>
public static class TrafficScaleBenchmark
{
    const int Junctions = 128, PerApproach = 16, Count = Junctions * 2 * PerApproach;
    const int Ticks = 180, Runs = 7;
    const float Step = 0.05f, ApproachLength = 220f;

    public static void Run()
    {
        bool synchronous = BurstCompiler.Options.EnableBurstCompileSynchronously;
        try
        {
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
            using var roads = BuildRoads();
            using var domain = BuildDomain();
            Debug.Log($"BENCH synthetic Editor world, Unity {Application.unityVersion}, CPU {SystemInfo.processorType}, " +
                $"workers={JobsUtility.JobWorkerCount}, Burst={BurstCompiler.IsEnabled}, " +
                $"safety={BurstCompiler.Options.EnableBurstSafetyChecks}, cars={Count}, residents={Count}, " +
                $"signals={Junctions}, lanes={roads.Value.Lanes.Length}, dt={Step}s, ticks={Ticks}, warmup=1, runs={Runs}. " +
                "Includes routing, signals, following, movement, compiled GOAP, synthetic resident transfers, " +
                "job completion and allocator reset. Excludes rendering, spawning, setup and validation.");
            if (!BurstCompiler.IsEnabled) Debug.LogWarning("BENCH Burst is disabled. Results measure managed jobs.");
            var medians = new double[Runs];
            var means = new double[Runs];
            var samples = new double[Runs * Ticks];
            var load = default(TrafficBenchmarkLoad);
            for (int run = 0; run <= Runs; ++run)
            {
                if (run == 1) load = TrafficBenchmarkLoad.Start();
                var times = new double[Ticks];
                Measure(roads, domain, times, run);
                if (run == Runs) load.Report("scale");
                if (run == 0) continue;
                Array.Copy(times, 0, samples, (run - 1) * Ticks, Ticks);
                var raw = new StringBuilder($"BENCH run={run} tick_us");
                double total = 0;
                foreach (double ms in times)
                {
                    total += ms;
                    raw.Append(',').Append((ms * 1000).ToString("F1", CultureInfo.InvariantCulture));
                }
                Debug.Log(raw.ToString());
                double initial = times[0];
                Array.Sort(times);
                means[run - 1] = total / Ticks;
                medians[run - 1] = Median(times);
                Debug.Log($"BENCH run={run} ms/tick median={Median(times):F4} p95={P95(times):F4} " +
                    $"mean={total / Ticks:F4} first_with_{Count}_routes={initial:F4}");
            }
            Array.Sort(samples);
            Array.Sort(medians);
            Array.Sort(means);
            Debug.Log($"BENCH summary synthetic Editor ms/tick median_of_medians={Median(medians):F4} " +
                $"run_median_range=[{medians[0]:F4},{medians[Runs - 1]:F4}] " +
                $"median_of_means={Median(means):F4} pooled_p95={P95(samples):F4} samples={samples.Length}");
        }
        finally { BurstCompiler.Options.EnableBurstCompileSynchronously = synchronous; }
    }

    static double Median(double[] sorted) => (sorted[(sorted.Length - 1) / 2] + sorted[sorted.Length / 2]) * 0.5;
    static double P95(double[] sorted) => sorted[(int)Math.Ceiling(sorted.Length * 0.95) - 1];

    static void Measure(BlobAssetReference<RoadGraph> roads, BlobAssetReference<PersonDomain> domain,
        double[] times, int run)
    {
        using var world = new World("Traffic scale benchmark");
        var em = world.EntityManager;
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(ResidentNetwork), typeof(TrafficSettings));
        em.SetComponentData(network, new RoadNetwork { Graph = roads });
        em.SetComponentData(network, new ResidentNetwork { Domain = domain, NeedInterval = 0.5f });
        em.SetComponentData(network, new TrafficSettings
        {
            CruiseSpeed = 10f, Braking = 6f, Acceleration = 4f, VehicleLength = 5f, MinGap = 2.5f,
            GreenSeconds = 4f, YellowSeconds = 1f, ClearanceSeconds = 0.5f
        });
        for (int j = 0; j < Junctions; ++j)
            em.SetComponentData(em.CreateEntity(typeof(JunctionSignal)), new JunctionSignal
            {
                RoadIndex = j * 5 + 2, StartOffsetSeconds = (j % 3) * 0.5f
            });

        var fleet = em.CreateArchetype(typeof(Car), typeof(VehicleState), typeof(VehicleTrip), typeof(VehicleSize),
            typeof(NeedsVehicleRoute), typeof(RouteLane), typeof(VehicleMotion), typeof(VehicleMotionLimit),
            typeof(LocalTransform));
        var population = em.CreateArchetype(typeof(ResidentState), typeof(ResidentJourney));
        using var cars = em.CreateEntity(fleet, Count, Allocator.Persistent);
        using var people = em.CreateEntity(population, Count, Allocator.Persistent);
        for (int i = 0; i < Count; ++i)
        {
            int approach = i / PerApproach;
            int start = approach / 2 * 6 + approach % 2;
            float distance = InitialDistance(i);
            em.SetComponentData(cars[i], new VehicleState { LaneId = start, Distance = distance, Speed = 8f });
            em.SetComponentData(cars[i], new VehicleTrip { Id = (uint)i + 1, StartLane = start, DestinationLane = start + 4 });
            em.SetComponentData(cars[i], new VehicleSize { Length = 5f, Width = 2f });
            VehiclePose.Sample(ref roads.Value, start, distance, out var position, out var rotation);
            em.SetComponentData(cars[i], LocalTransform.FromPositionRotation(position, rotation));
            em.SetComponentData(people[i], ResidentState.Create(i, domain.Value.Places.Length));
        }

        var residents = world.CreateSystem<ResidentSystem>();
        var transfers = world.CreateSystem<BenchmarkTransfers>();
        var routing = world.CreateSystem<VehicleRoutingSystem>();
        var traffic = world.CreateSystem<VehicleTrafficSystem>();
        var motion = world.CreateSystem<KinematicMovementSystem>();
        var progress = world.CreateSystem<VehicleProgressSystem>();
        for (int tick = 0; tick < Ticks; ++tick)
        {
            long start = Stopwatch.GetTimestamp();
            world.SetTime(new TimeData((tick + 1) * (double)Step, Step));
            residents.Update(world.Unmanaged);
            if ((tick + 1) % 10 == 0) transfers.Update(world.Unmanaged);
            routing.Update(world.Unmanaged);
            traffic.Update(world.Unmanaged);
            motion.Update(world.Unmanaged);
            progress.Update(world.Unmanaged);
            em.CompleteAllTrackedJobs();
            world.Unmanaged.ResetUpdateAllocator();
            times[tick] = (Stopwatch.GetTimestamp() - start) * 1000.0 / Stopwatch.Frequency;
        }
        Verify(em, cars, people, run);
    }

    static float InitialDistance(int i) => 5f + 13f * (i % PerApproach);

    static void Verify(EntityManager em, NativeArray<Entity> cars, NativeArray<Entity> people, int run)
    {
        int passed = 0, stopped = 0, relocated = 0, satisfied = 0;
        for (int i = 0; i < Count; ++i)
        {
            var car = em.GetComponentData<VehicleState>(cars[i]);
            var trip = em.GetComponentData<VehicleTrip>(cars[i]);
            var route = em.GetBuffer<RouteLane>(cars[i], true);
            if (trip.Status != TripStatus.Driving || em.IsComponentEnabled<NeedsVehicleRoute>(cars[i]) ||
                route.Length != 3 || route[0].LaneId != trip.StartLane || route[2].LaneId != trip.DestinationLane ||
                car.LaneId != route[car.RouteIndex].LaneId || !math.isfinite(car.Distance) ||
                (car.RouteIndex == 0 && car.Distance <= InitialDistance(i)))
                throw new InvalidOperationException($"BENCH trip {trip.Id} failed to route or advance.");
            if (car.RouteIndex == 2) ++passed;
            if (car.Speed == 0f) ++stopped;
            var person = em.GetComponentData<ResidentState>(people[i]);
            var initial = ResidentState.Create(i, 4);
            if (person.Place != initial.Place) ++relocated;
            if (person.Hunger < initial.Hunger || person.Fatigue < initial.Fatigue || person.Boredom < initial.Boredom)
                ++satisfied;
        }
        Debug.Log($"BENCH run={run} routed_and_moved={Count} crossed={passed} stopped={stopped} " +
            $"residents_relocated={relocated} residents_satisfied_need={satisfied}");
        if (passed < Junctions || stopped == 0 || relocated < Count / 2 || satisfied < Count / 2)
            throw new InvalidOperationException("BENCH workload did not exercise crossings, queues and resident actions.");
    }

    static BlobAssetReference<RoadGraph> BuildRoads()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        var tiles = builder.Allocate(ref graph.Roads, Junctions * 5);
        var lanes = builder.Allocate(ref graph.Lanes, Junctions * 6);
        var links = builder.Allocate(ref graph.Successors, Junctions * 4);
        var samples = builder.Allocate(ref graph.Samples, Junctions * 12);
        for (int j = 0; j < Junctions; ++j)
        {
            float3 center = new float3(j % 16 * 512, 0, j / 16 * 512);
            for (int axis = 0; axis < 2; ++axis)
            for (int leg = 0; leg < 3; ++leg)
            {
                int id = j * 6 + 2 * leg + axis;
                int tile = j * 5 + (leg == 0 ? axis : leg == 1 ? 2 : axis + 3);
                float3 direction = axis == 0 ? new float3(0, 0, 1) : new float3(1, 0, 0);
                float length = leg == 1 ? 20f : ApproachLength;
                float3 start = center + direction * (leg == 0 ? -10f - ApproachLength : leg == 1 ? -10f : 10f);
                int link = j * 4 + leg * 2 + axis;
                if (leg < 2) links[link] = id + 2;
                tiles[tile] = new RoadTile
                {
                    Type = leg == 1 ? RoadAuthoring.RoadType.Intersection : RoadAuthoring.RoadType.Straight,
                    Center = start + direction * (length * 0.5f), SpeedLimitKph = 36,
                    FirstLane = leg == 1 ? id - axis : id, LaneCount = (ushort)(leg == 1 ? 2 : 1)
                };
                lanes[id] = new RoadLane
                {
                    Length = length, RoadIndex = tile, FirstSample = 2 * id, SampleCount = 2,
                    FirstSuccessor = leg < 2 ? link : 0, SuccessorCount = (ushort)(leg < 2 ? 1 : 0),
                    DirectionKey = axis == 0 ? DirectionByteCodec.Pack(RoadDirection.North, RoadDirection.South)
                        : DirectionByteCodec.Pack(RoadDirection.East, RoadDirection.West)
                };
                samples[2 * id] = new RoadSample { Position = start };
                samples[2 * id + 1] = new RoadSample { Position = start + direction * length, Distance = length };
            }
        }
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
    }

    static BlobAssetReference<PersonDomain> BuildDomain()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var domain = ref builder.ConstructRoot<PersonDomain>();
        builder.Construct(ref domain.Places,
            new PlaceAction { Adds = PersonFact.Rested, Seconds = 0.5f },
            new PlaceAction { Adds = PersonFact.Paid, Seconds = 0.5f },
            new PlaceAction
            {
                Requires = PersonFact.Paid, Removes = PersonFact.Paid, Adds = PersonFact.Fed, Seconds = 0.5f
            },
            new PlaceAction { Adds = PersonFact.Entertained, Seconds = 0.5f });
        var times = builder.Allocate(ref domain.TravelSeconds, 16);
        for (int i = 0; i < 16; ++i) times[i] = i / 4 == i % 4 ? 0f : 1f;
        using var source = builder.CreateBlobAssetReference<PersonDomain>(Allocator.Temp);
        builder.Construct(ref domain.NextActivity, GoapPlanner.Compile(ref source.Value));
        return builder.CreateBlobAssetReference<PersonDomain>(Allocator.Persistent);
    }
}

// The resident workload runs independently of the traffic corridors. This
// benchmark-only provider returns journeys so residents can keep planning.
[DisableAutoCreation, BurstCompile]
public partial struct BenchmarkTransfers : ISystem
{
    [BurstCompile]
    public void OnUpdate(ref SystemState state) =>
        state.Dependency = new Transfer().ScheduleParallel(state.Dependency);

    [BurstCompile]
    partial struct Transfer : IJobEntity
    {
        void Execute(ref ResidentJourney journey)
        {
            if (journey.Status == JourneyStatus.InTransit) journey.Status = JourneyStatus.Arrived;
            else if (journey.Status == JourneyStatus.Requested) journey.Status = JourneyStatus.InTransit;
        }
    }
}
