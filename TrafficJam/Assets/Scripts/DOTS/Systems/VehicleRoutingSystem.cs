using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleSpawnSystem))]
public partial struct VehicleRoutingSystem : ISystem
{
    EntityQuery requests, vehicles, reconsider, signals;
    BlobAssetReference<RoadGraph> observedGraph;
    NativeArray<float> delaySeconds;
    float sampleCountdown;
    uint cohort;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<RoadNetwork>();
        requests = SystemAPI.QueryBuilder()
            .WithAll<VehicleState>()
            .WithAllRW<VehicleTrip, NeedsVehicleRoute>()
            .WithAllRW<RouteLane>()
            .Build();
        vehicles = SystemAPI.QueryBuilder().WithAll<VehicleState, VehicleTrip>().Build();
        reconsider = SystemAPI.QueryBuilder().WithAll<VehicleState, VehicleTrip, VehicleSize>()
            .WithAllRW<RouteLane>().Build();
        signals = SystemAPI.QueryBuilder().WithAll<JunctionSignal>().Build();
        state.RequireForUpdate(vehicles);
    }

    [BurstCompile]
    public void OnDestroy(ref SystemState state)
    {
        if (delaySeconds.IsCreated) delaySeconds.Dispose(state.Dependency);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        bool reset = !delaySeconds.IsCreated || graph != observedGraph;
        if (reset)
        {
            if (delaySeconds.IsCreated) state.Dependency = delaySeconds.Dispose(state.Dependency);
            observedGraph = graph;
            delaySeconds = new NativeArray<float>(graph.IsCreated ? graph.Value.Lanes.Length : 0, Allocator.Persistent);
            sampleCountdown = 0f;
        }
        sampleCountdown -= SystemAPI.Time.DeltaTime;
        if (sampleCountdown <= 0f && delaySeconds.Length != 0)
        {
            sampleCountdown = 0.25f;
            var allocator = state.WorldUpdateAllocator;
            var queues = new NativeParallelMultiHashMap<int, byte>(
                math.max(1, vehicles.CalculateEntityCountWithoutFiltering()), allocator);
            var grants = new NativeParallelHashSet<uint>(
                math.max(1, signals.CalculateEntityCountWithoutFiltering() * 3), allocator);
            var protectedTrips = new CaptureGrants { Granted = grants.AsParallelWriter() }
                .ScheduleParallel(signals, state.Dependency);
            var observations = new SampleQueues { Queues = queues.AsParallelWriter() }
                .ScheduleParallel(vehicles, state.Dependency);
            var forecast = new UpdateDelays { Queues = queues, Delays = delaySeconds, Reset = reset }
                .Schedule(delaySeconds.Length, 64, observations);

            SystemAPI.TryGetSingleton<TrafficSettings>(out var settings);
            state.Dependency = new ReconsiderRoutes
            {
                Graph = graph, Delays = delaySeconds, Granted = grants,
                Cohort = ++cohort & 3u, Braking = settings.Braking, MinGap = settings.MinGap,
                Changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true),
                Entities = SystemAPI.GetEntityTypeHandle(),
                Trips = SystemAPI.GetComponentTypeHandle<VehicleTrip>(true),
                States = SystemAPI.GetComponentTypeHandle<VehicleState>(true),
                Sizes = SystemAPI.GetComponentTypeHandle<VehicleSize>(true),
                Routes = SystemAPI.GetBufferTypeHandle<RouteLane>()
            }.ScheduleParallel(reconsider, JobHandle.CombineDependencies(forecast, protectedTrips));
        }
        state.Dependency = new PlanRoutes
        {
            Graph = graph, Delays = delaySeconds,
            Trips = SystemAPI.GetComponentTypeHandle<VehicleTrip>(),
            Pending = SystemAPI.GetComponentTypeHandle<NeedsVehicleRoute>(),
            Routes = SystemAPI.GetBufferTypeHandle<RouteLane>()
        }.ScheduleParallel(requests, state.Dependency);
    }

    [BurstCompile]
    struct PlanRoutes : IJobChunk
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeArray<float> Delays;
        public ComponentTypeHandle<VehicleTrip> Trips;
        public ComponentTypeHandle<NeedsVehicleRoute> Pending;
        public BufferTypeHandle<RouteLane> Routes;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex,
            bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var trips = chunk.GetNativeArray(ref Trips);
            var routes = chunk.GetBufferAccessorRW(ref Routes);
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            // Scratch is allocated only for an actual search and reused for this chunk.
            var search = new VehicleRouteSearch(Graph, Delays);
            while (indices.NextEntityIndex(out int i))
            {
                var trip = trips[i];
                if (trip.Status == TripStatus.Pending)
                {
                    trip.Status = search.TryFind(trip.StartLane, trip.DestinationLane, routes[i], trip.ViaLoop != 0)
                        ? TripStatus.Driving : TripStatus.Unreachable;
                    trips[i] = trip;
                }
                chunk.SetComponentEnabled(ref Pending, i, false);
            }
            search.Dispose();
        }
    }
}

/// <summary>Travel-time Dijkstra over directed lanes. Use within one job or frame.</summary>
public struct VehicleRouteSearch : System.IDisposable
{
    struct Visit
    {
        public int Search;
        public int Parent;
    }

    struct Candidate
    {
        public int Lane;
        public float Seconds;

        public bool Before(Candidate other) =>
            Seconds < other.Seconds || (Seconds == other.Seconds && Lane < other.Lane);
    }

    BlobAssetReference<RoadGraph> graph;
    NativeArray<float> delays;
    NativeArray<Visit> visits;
    NativeArray<Candidate> heap;
    int searchId;
    int count;

    public VehicleRouteSearch(BlobAssetReference<RoadGraph> graph) : this(graph, default) { }

    public VehicleRouteSearch(BlobAssetReference<RoadGraph> graph, NativeArray<float> delaySeconds)
    {
        this.graph = graph;
        delays = delaySeconds;
        visits = default;
        heap = default;
        searchId = count = 0;
    }

    public void Dispose()
    {
        if (!visits.IsCreated) return;
        visits.Dispose();
        heap.Dispose();
    }

    // The caller supplies its own route buffer. On failure it is always empty.
    public bool TryFind(int start, int destination, DynamicBuffer<RouteLane> route, bool viaLoop = false)
    {
        route.Clear();
        int size = graph.IsCreated ? graph.Value.Lanes.Length : 0;
        if ((uint)start >= (uint)size || (uint)destination >= (uint)size)
            return false;
        if (!viaLoop && start == destination)
        {
            route.Add(new RouteLane { LaneId = start });
            return true;
        }
        EnsureScratch(size);
        if (!viaLoop) return AppendShortest(start, destination, route);

        ref var network = ref graph.Value;
        ref var loop = ref network.ClockwiseLoop;
        if (start != network.LoopEntrance || destination != network.LoopExit || start == destination ||
            !ValidLoop(ref network) || !AppendShortest(start, loop[0], route, useTraffic: false)) return false;

        // Both shortest legs include the anchor. Keep its second visit in the
        // buffer so motion and junction lookahead see the entire return straight.
        if (AppendShortest(loop[0], destination, route, insertLoop: true, useTraffic: false)) return true;
        route.Clear();
        return false;
    }

    void EnsureScratch(int size)
    {
        if (visits.IsCreated) return;
        visits = new NativeArray<Visit>(size, Allocator.Temp);
        heap = new NativeArray<Candidate>(size, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
    }

    // Replace the suffix only if the forecast beats the old route by both
    // two seconds and 15%. A failed or marginal search leaves it untouched.
    public bool TryImprove(int index, int destination, DynamicBuffer<RouteLane> route)
    {
        if (!graph.IsCreated || !delays.IsCreated || (uint)index >= (uint)route.Length ||
            route[route.Length - 1].LaneId != destination) return false;
        ref var network = ref graph.Value;
        int size = network.Lanes.Length;
        int start = route[index].LaneId;
        if (delays.Length != size || (uint)start >= (uint)size || start == destination) return false;
        float current = 0f, waiting = 0f;
        for (int i = index + 1; i < route.Length; ++i)
        {
            int id = route[i].LaneId;
            if ((uint)id >= (uint)size || !TryTravelTime(ref network, network.Lanes[id], out float time))
                return false;
            current += time + delays[id];
            if (id != destination) waiting += delays[id];
        }
        float margin = math.max(2f, 0.15f * current);
        if (waiting <= margin || !math.isfinite(current)) return false;
        EnsureScratch(size);
        return AppendShortest(start, destination, route, prefix: index, budget: current - margin);
    }

    bool ValidLoop(ref RoadGraph network)
    {
        ref var loop = ref network.ClockwiseLoop;
        if (loop.Length < 2 || loop.Length > visits.Length) return false;
        ++searchId;
        for (int i = 0; i < loop.Length; ++i)
        {
            int id = loop[i];
            if ((uint)id >= (uint)visits.Length || visits[id].Search == searchId ||
                id == network.LoopEntrance || id == network.LoopExit) return false;
            visits[id] = new Visit { Search = searchId };
            var lane = network.Lanes[id];
            if (!TryTravelTime(ref network, lane, out _) ||
                lane.FirstSuccessor < 0 || lane.FirstSuccessor > network.Successors.Length - lane.SuccessorCount)
                return false;
            int next = loop[i + 1 == loop.Length ? 0 : i + 1];
            bool connected = false;
            for (int j = 0; j < lane.SuccessorCount; ++j)
                if (network.Successors[lane.FirstSuccessor + j] == next)
                {
                    connected = true;
                    break;
                }
            if (!connected) return false;
        }
        return true;
    }

    static bool TryTravelTime(ref RoadGraph network, RoadLane lane, out float seconds)
    {
        seconds = 0;
        if ((uint)lane.RoadIndex >= (uint)network.Roads.Length) return false;
        int speed = network.Roads[lane.RoadIndex].SpeedLimitKph;
        if (speed == 0 || !math.isfinite(lane.Length) || lane.Length <= 0f) return false;
        seconds = lane.Length * 3.6f / speed;
        return math.isfinite(seconds);
    }

    bool AppendShortest(int start, int destination, DynamicBuffer<RouteLane> route,
        bool insertLoop = false, bool useTraffic = true, int prefix = -1, float budget = float.PositiveInfinity)
    {
        ref var network = ref graph.Value;
        ++searchId; // Avoid clearing the entire table between requests.
        // An amended trip may never route back through lanes already driven.
        for (int i = 0; i < prefix; ++i)
        {
            int id = route[i].LaneId;
            if ((uint)id >= (uint)visits.Length || id == start || id == destination) return false;
            visits[id] = new Visit { Search = searchId };
        }
        bool weighted = useTraffic && delays.IsCreated && delays.Length == visits.Length;
        count = 0;
        visits[start] = new Visit { Search = searchId, Parent = -1 };
        Push(new Candidate { Lane = start, Seconds = 0 });
        while (visits[destination].Search != searchId)
        {
            if (count == 0) return false;
            var current = Pop();
            var lane = network.Lanes[current.Lane];
            if (lane.FirstSuccessor < 0 || lane.FirstSuccessor > network.Successors.Length - lane.SuccessorCount)
                return false;
            for (int i = 0; i < lane.SuccessorCount; ++i)
            {
                int next = network.Successors[lane.FirstSuccessor + i];
                if ((uint)next >= (uint)visits.Length || visits[next].Search == searchId) continue;
                if (!TryTravelTime(ref network, network.Lanes[next], out float seconds)) continue;
                if (weighted) seconds += delays[next];
                float elapsed = current.Seconds + seconds;
                if (elapsed >= budget) continue;

                // Every edge into a lane has the same cost (that lane's travel time).
                // Its first popped predecessor is therefore optimal. This bounds the
                // heap to one entry per lane. Edge-specific penalties would need relaxation.
                visits[next] = new Visit { Search = searchId, Parent = current.Lane };
                if (next == destination) break;
                Push(new Candidate { Lane = next, Seconds = elapsed });
            }
        }

        // Reserve once for the whole leg, including the optional lap, rather
        // than growing the dynamic buffer repeatedly as each lane is appended.
        int write = prefix >= 0 ? prefix : route.Length;
        if (insertLoop) write += network.ClockwiseLoop.Length - 1;
        for (int i = destination; i != -1; i = visits[i].Parent) ++write;
        route.ResizeUninitialized(write);
        for (int i = destination; i != -1; i = visits[i].Parent)
            route[--write] = new RouteLane { LaneId = i };
        if (insertLoop)
            for (int i = network.ClockwiseLoop.Length - 1; i > 0; --i)
                route[--write] = new RouteLane { LaneId = network.ClockwiseLoop[i] };
        return true;
    }

    void Push(Candidate candidate)
    {
        int i = count++;
        while (i > 0)
        {
            int parent = (i - 1) / 2;
            if (!candidate.Before(heap[parent])) break;
            heap[i] = heap[parent];
            i = parent;
        }
        heap[i] = candidate;
    }

    Candidate Pop()
    {
        var first = heap[0];
        var last = heap[--count];
        int i = 0;
        while (2 * i + 1 < count)
        {
            int child = 2 * i + 1;
            if (child + 1 < count && heap[child + 1].Before(heap[child])) ++child;
            if (!heap[child].Before(last)) break;
            heap[i] = heap[child];
            i = child;
        }
        heap[i] = last;
        return first;
    }
}
