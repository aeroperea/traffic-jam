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
    EntityQuery requests, pendingTags, vehicles, reconsider, signals;
    BlobAssetReference<RoadGraph> observedGraph;
    NativeArray<uint> laneKeys;
    NativeArray<float> delaySeconds;
    float sampleCountdown;
    uint cohort;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<RoadNetwork>();
        pendingTags = SystemAPI.QueryBuilder().WithAll<NeedsVehicleRoute>().Build();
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
        if (laneKeys.IsCreated) laneKeys.Dispose(state.Dependency);
        if (delaySeconds.IsCreated) delaySeconds.Dispose(state.Dependency);
    }

    // Old blobs may have already been released when the replacement arrives.
    // Retain only a geometry signature to detect lane IDs reassigned elsewhere.
    void SetGraph(ref SystemState state, BlobAssetReference<RoadGraph> graph)
    {
        ref var network = ref graph.Value;
        int count = network.Lanes.Length;
        var previous = laneKeys;
        laneKeys = new NativeArray<uint>(count, Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
        bool hasChoices = false;
        for (int i = 0; i < count; ++i)
        {
            var lane = network.Lanes[i];
            hasChoices |= lane.SuccessorCount > 1;
            uint key = math.asuint(lane.Length) ^ lane.DirectionKey;
            if ((uint)lane.RoadIndex < (uint)network.Roads.Length)
                key = math.hash(new uint4(math.asuint(network.Roads[lane.RoadIndex].Center), key));
            if (lane.SampleCount > 0 && (uint)lane.FirstSample < (uint)network.Samples.Length)
                key = math.hash(new uint4(math.asuint(network.Samples[lane.FirstSample].Position), key));
            laneKeys[i] = key;
        }
        if (previous.IsCreated)
        {
            var checkedRoutes = new ValidateRoutes
            {
                Graph = graph, Previous = previous, Current = laneKeys
            }.ScheduleParallel(state.Dependency);
            state.Dependency = previous.Dispose(checkedRoutes);
        }
        if (delaySeconds.IsCreated) state.Dependency = delaySeconds.Dispose(state.Dependency);
        // With no forks there is no alternative path, regardless of congestion.
        delaySeconds = new NativeArray<float>(hasChoices ? count : 0, Allocator.Persistent);
        observedGraph = graph;
        sampleCountdown = 0f;
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        if (!graph.IsCreated)
        {
            observedGraph = default;
            return;
        }
        bool reset = graph != observedGraph;
        if (reset) SetGraph(ref state, graph);
        sampleCountdown -= SystemAPI.Time.DeltaTime;
        if (sampleCountdown <= 0f && delaySeconds.Length != 0)
        {
            sampleCountdown = 0.25f;
            var allocator = state.WorldUpdateAllocator;
            var queues = new NativeList<int>(delaySeconds.Length, allocator);
            queues.Resize(delaySeconds.Length, NativeArrayOptions.ClearMemory);
            var grants = new NativeParallelHashSet<uint>(
                math.max(1, signals.CalculateEntityCountWithoutFiltering() * JunctionSignal.MaxGrants), allocator);
            var protectedTrips = new CaptureGrants { Granted = grants.AsParallelWriter() }
                .ScheduleParallel(signals, state.Dependency);
            var observations = new SampleQueues
                { Queues = queues, Graph = graph, Routes = SystemAPI.GetBufferLookup<RouteLane>(true) }
                .ScheduleParallel(vehicles, state.Dependency);
            var forecast = new UpdateDelays { Queues = queues, Graph = graph, Delays = delaySeconds, Reset = reset }
                .Schedule(delaySeconds.Length, 64, observations);

            SystemAPI.TryGetSingleton<TrafficSettings>(out var settings);
            state.Dependency = new ReconsiderRoutes
            {
                Graph = graph, Delays = delaySeconds, Granted = grants,
                Cohort = ++cohort, Braking = settings.Braking, MinGap = settings.MinGap,
                Changes = SystemAPI.GetComponentTypeHandle<VehicleLaneChange>(true),
                Trips = SystemAPI.GetComponentTypeHandle<VehicleTrip>(true),
                States = SystemAPI.GetComponentTypeHandle<VehicleState>(true),
                Sizes = SystemAPI.GetComponentTypeHandle<VehicleSize>(true),
                Routes = SystemAPI.GetBufferTypeHandle<RouteLane>()
            }.ScheduleParallel(reconsider, JobHandle.CombineDependencies(forecast, protectedTrips));
        }
        // IsEmpty reads enabled bits. If a writer is still running, let the job
        // filter the chunks asynchronously instead of waiting on the main thread.
        if (pendingTags.GetDependency().IsCompleted && pendingTags.IsEmpty) return;
        state.Dependency = new PlanRoutes
        {
            Graph = graph, Delays = delaySeconds,
            Trips = SystemAPI.GetComponentTypeHandle<VehicleTrip>(),
            Pending = SystemAPI.GetComponentTypeHandle<NeedsVehicleRoute>(),
            Routes = SystemAPI.GetBufferTypeHandle<RouteLane>()
        }.ScheduleParallel(requests, state.Dependency);
    }

    [BurstCompile]
    partial struct ValidateRoutes : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeArray<uint> Previous, Current;

        void Execute(ref VehicleTrip trip, ref VehicleState car, in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving || Compatible(car, trip.DestinationLane, route)) return;
            trip.Status = TripStatus.Unreachable;
            car.Speed = 0f;
        }

        bool Compatible(in VehicleState car, int destination, in DynamicBuffer<RouteLane> route)
        {
            if ((uint)car.RouteIndex >= (uint)route.Length || route[car.RouteIndex].LaneId != car.LaneId ||
                route[route.Length - 1].LaneId != destination) return false;
            ref var network = ref Graph.Value;
            // Completed lane changes can leave lateral steps in the historical prefix.
            for (int i = car.RouteIndex; i < route.Length; ++i)
            {
                int id = route[i].LaneId;
                if ((uint)id >= (uint)Previous.Length || (uint)id >= (uint)Current.Length ||
                    Previous[id] != Current[id]) return false;
                var lane = network.Lanes[id];
                if (!VehicleRouteSearch.TryTravelTime(ref network, lane, out _)) return false;
                if (i + 1 == route.Length) break;
                if (lane.FirstSuccessor < 0 || lane.FirstSuccessor > network.Successors.Length - lane.SuccessorCount)
                    return false;
                int next = route[i + 1].LaneId;
                int j = 0;
                while (j < lane.SuccessorCount && network.Successors[lane.FirstSuccessor + j] != next) ++j;
                if (j == lane.SuccessorCount) return false;
            }
            return true;
        }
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
            int previous = -1;
            VehicleTrip last = default;
            while (indices.NextEntityIndex(out int i))
            {
                var trip = trips[i];
                if (trip.Status == TripStatus.Pending)
                {
                    // Identical requests in a departure batch see the same forecast.
                    // Copy the result into a private buffer so later rerouting is independent.
                    if (previous >= 0 && trip.StartLane == last.StartLane &&
                        trip.DestinationLane == last.DestinationLane && trip.ViaLoop == last.ViaLoop)
                    {
                        routes[i].CopyFrom(routes[previous]);
                        trip.Status = last.Status;
                    }
                    else
                    {
                        bool found = Delays.Length == 0 && trip.ViaLoop == 0
                            ? search.FollowSinglePath(trip.StartLane, trip.DestinationLane, routes[i])
                            : search.TryFind(trip.StartLane, trip.DestinationLane, routes[i], trip.ViaLoop != 0);
                        trip.Status = found ? TripStatus.Driving : TripStatus.Unreachable;
                        previous = i;
                        last = trip;
                    }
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

    // On networks without a fork, validate and count the only possible path
    // before allocating its output. The lane bound terminates unreachable cycles.
    internal bool FollowSinglePath(int start, int destination, DynamicBuffer<RouteLane> route)
    {
        route.Clear();
        if (!graph.IsCreated) return false;
        ref var network = ref graph.Value;
        int size = network.Lanes.Length;
        if ((uint)start >= (uint)size || (uint)destination >= (uint)size ||
            !TryTravelTime(ref network, network.Lanes[start], out _)) return false;
        int length = 1;
        float elapsed = 0f;
        for (int id = start; id != destination; ++length)
        {
            var lane = network.Lanes[id];
            if (length >= size || lane.SuccessorCount != 1 ||
                (uint)lane.FirstSuccessor >= (uint)network.Successors.Length) return false;
            id = network.Successors[lane.FirstSuccessor];
            if ((uint)id >= (uint)size || !TryRouteCost(ref network, id, out float time))
                return false;
            elapsed += time;
        }
        if (!math.isfinite(elapsed)) return false;
        route.ResizeUninitialized(length);
        route[0] = new RouteLane { LaneId = start };
        for (int i = 1; i < length; ++i)
        {
            start = network.Successors[network.Lanes[start].FirstSuccessor];
            route[i] = new RouteLane { LaneId = start };
        }
        return true;
    }

    // The caller supplies its own route buffer. On failure it is always empty.
    public bool TryFind(int start, int destination, DynamicBuffer<RouteLane> route, bool viaLoop = false)
    {
        route.Clear();
        if (!graph.IsCreated) return false;
        ref var network = ref graph.Value;
        int size = network.Lanes.Length;
        if ((uint)start >= (uint)size || (uint)destination >= (uint)size ||
            !TryTravelTime(ref network, network.Lanes[start], out _))
            return false;
        if (!viaLoop && start == destination)
        {
            route.Add(new RouteLane { LaneId = start });
            return true;
        }
        EnsureScratch(size);
        if (!viaLoop) return AppendShortest(start, destination, route);

        ref var loop = ref network.ClockwiseLoop;
        if (start != network.LoopEntrance || destination != network.LoopExit || start == destination ||
            !ValidLoop(ref network) || !AppendShortest(start, loop[0], route, useTraffic: false)) return false;

        // The return to an approach can require a different lane from the
        // first visit. Start the exit search on its feeder so it can take
        // the left pocket instead of driving another block to turn around.
        int exitStart = loop[0], insertUntil = loop.Length;
        int last = loop[loop.Length - 1];
        var feeder = network.Lanes[last];
        int pocket = network.Sibling(exitStart);
        if (network.FiveLane && loop.Length > 2)
        {
            // Search from the final right turn. The return straight may
            // require a lane change to reach the centre pocket.
            exitStart = loop[loop.Length - 2];
            insertUntil -= 2;
        }
        else if (pocket >= 0 && feeder.SuccessorCount == 2 &&
            (network.Successors[feeder.FirstSuccessor] == pocket ||
             network.Successors[feeder.FirstSuccessor + 1] == pocket))
        {
            exitStart = last;
            --insertUntil;
        }
        if (AppendShortest(exitStart, destination, route, insertUntil: insertUntil, useTraffic: false)) return true;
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
            if ((uint)id >= (uint)size || !TryRouteCost(ref network, id, out float time))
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

    internal static bool TryTravelTime(ref RoadGraph network, RoadLane lane, out float seconds)
    {
        seconds = 0;
        if ((uint)lane.RoadIndex >= (uint)network.Roads.Length) return false;
        ref var road = ref network.Roads[lane.RoadIndex];
        if (road.Closed(lane)) return false;
        int speed = lane.SpeedLimitKph != 0 ? lane.SpeedLimitKph : road.SpeedLimitKph;
        if (speed == 0 || !math.isfinite(lane.Length) || lane.Length <= 0f) return false;
        seconds = lane.Length * 3.6f / speed;
        return math.isfinite(seconds);
    }

    // Keep the cost lane-local. A lane change needs a gap in two queues,
    // and a tight turn cannot be traversed at the through road's speed.
    static bool TryRouteCost(ref RoadGraph network, int id, out float seconds)
    {
        ref var lane = ref network.Lanes[id];
        if (!TryTravelTime(ref network, lane, out seconds)) return false;
        if (!network.FiveLane) return true;
        if ((uint)id < (uint)network.CrossoverStarts.Length && network.CrossoverStarts[id] != 0)
            seconds += VehicleLaneChange.Duration;
        else if (network.Roads[lane.RoadIndex].Type == RoadAuthoring.RoadType.Intersection &&
            DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
        {
            int turn = ((int)to - (int)from + 4) % 4;
            if (turn != 2) seconds = math.max(seconds, lane.Length / RoadGraph.TurnSpeed(turn));
        }
        return true;
    }

    bool AppendShortest(int start, int destination, DynamicBuffer<RouteLane> route,
        int insertUntil = 0, bool useTraffic = true, int prefix = -1, float budget = float.PositiveInfinity)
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
                if (!TryRouteCost(ref network, next, out float seconds)) continue;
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
        if (insertUntil > 0) write += insertUntil - 1;
        for (int i = destination; i != -1; i = visits[i].Parent) ++write;
        route.ResizeUninitialized(write);
        for (int i = destination; i != -1; i = visits[i].Parent)
            route[--write] = new RouteLane { LaneId = i };
        for (int i = insertUntil - 1; i > 0; --i)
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
