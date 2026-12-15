using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;

/// <summary>Optional point-to-point trips. The movement and signal jobs also serve the ambient population.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(PedestrianMovementSystem))]
public partial struct WalkServiceSystem : ISystem
{
    EntityQuery booked, custom, walkers, passengers;
    float countdown;
    uint tick, lastDispatch;
    // Unchanged chunks can sleep until a request is written, unless they
    // still have a queue. A new/reordered chunk must always be checked.
    NativeArray<ulong> idleChunks;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        booked = SystemAPI.QueryBuilder().WithAllRW<WalkRequest>().WithNone<WalkEndpoints>().Build();
        custom = SystemAPI.QueryBuilder().WithAllRW<WalkRequest, WalkEndpoints>().Build();
        walkers = SystemAPI.QueryBuilder().WithAll<PedestrianState, LocalTransform>().Build();
        passengers = SystemAPI.QueryBuilder().WithAll<WalkPassenger>().Build();
    }

    [BurstCompile]
    public void OnDestroy(ref SystemState state)
    {
        if (idleChunks.IsCreated) idleChunks.Dispose(state.Dependency);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        bool requests = !booked.IsEmptyIgnoreFilter || !custom.IsEmptyIgnoreFilter;
        if (!requests && passengers.IsEmptyIgnoreFilter) return;
        var end = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>();
        bool loaded = SystemAPI.TryGetSingleton<PedestrianNetwork>(out var network) && network.Graph.IsCreated;
        SystemAPI.TryGetSingletonEntity<WalkRouteCache>(out var owner);
        var cache = WalkRouteCache.Read(owner, SystemAPI.GetEntityStorageInfoLookup(),
            SystemAPI.GetComponentTypeHandle<WalkRouteCache>(true), out uint version);
        countdown -= SystemAPI.Time.DeltaTime;
        // Let the initial population appear before reserving positions on its sidewalks.
        if (countdown <= 0 && requests && (!loaded || !SystemAPI.HasSingleton<PedestrianPopulation>()))
        {
            countdown = 0.1f;
            int chunks = booked.CalculateChunkCountWithoutFiltering();
            int points = custom.CalculateEntityCountWithoutFiltering();
            int doors = cache.Routes.IsCreated ? cache.Routes.Value.Origins.Length : 0;
            int walkerCount = walkers.CalculateEntityCountWithoutFiltering();
            int capacity = walkerCount + doors + points;
            var occupied = new NativeParallelMultiHashMap<int2, float2>(math.max(1, capacity), state.WorldUpdateAllocator);
            if (!idleChunks.IsCreated || idleChunks.Length < chunks)
            {
                if (idleChunks.IsCreated) state.Dependency = idleChunks.Dispose(state.Dependency);
                idleChunks = new NativeArray<ulong>(math.ceilpow2(math.max(1, chunks)), Allocator.Persistent);
            }
            var winners = CollectionHelper.CreateNativeArray<Candidate>(chunks * doors, state.WorldUpdateAllocator);
            var collect = state.Dependency;
            if (chunks > 0)
            {
                var queue = new QueueJob
                {
                    Ready = loaded && network.Prefab != Entity.Null && network.Speed > 0 && math.isfinite(network.Speed),
                    Tick = ++tick, Routes = cache.Routes, Winners = winners, Doors = doors,
                    Previous = lastDispatch, IdleChunks = idleChunks, People = SystemAPI.GetEntityTypeHandle(),
                    Requests = SystemAPI.GetComponentTypeHandle<WalkRequest>(false)
                };
                collect = chunks <= 1 ? queue.Schedule(booked, collect) : queue.ScheduleParallel(booked, collect);
                // A change filter on the system's last update would miss
                // requests arriving on the fixed ticks between dispatches.
                lastDispatch = state.GlobalSystemVersion;
            }
            var observe = new ObserveJob
            {
                Occupied = occupied.AsParallelWriter(), Poses = SystemAPI.GetComponentTypeHandle<LocalTransform>(true),
                IdleChunks = idleChunks, Chunks = chunks, HasCustom = points != 0
            };
            var reservations = walkerCount < PedestrianMovementSystem.ParallelThreshold
                ? observe.Schedule(walkers, collect) : observe.ScheduleParallel(walkers, collect);
            if (chunks > 0 && doors > 0)
            {
                reservations = new ReserveJob
                {
                    Network = network, Routes = cache.Routes, CacheVersion = version, Winners = winners, Occupied = occupied,
                    Commands = end.CreateCommandBuffer(state.WorldUnmanaged)
                }.Schedule(reservations);
            }
            if (points > 0)
            {
                var plans = new NativeStream(points, state.WorldUpdateAllocator);
                var planned = new PlanJob
                {
                    Network = network, Occupied = occupied, Plans = plans.AsWriter()
                }.ScheduleParallel(custom, reservations);
                reservations = new DispatchJob
                {
                    Network = network, Plans = plans.AsReader(), Occupied = occupied,
                    Commands = end.CreateCommandBuffer(state.WorldUnmanaged)
                }.Schedule(custom, planned);
            }
            state.Dependency = reservations;
        }
        if (passengers.IsEmptyIgnoreFilter) return;
        var finish = new FinishJob
        {
            Loaded = loaded, Requests = SystemAPI.GetComponentLookup<WalkRequest>(true),
            CacheReady = cache.Routes.IsCreated, CacheVersion = version,
            States = SystemAPI.GetComponentTypeHandle<PedestrianState>(true),
            Passengers = SystemAPI.GetComponentTypeHandle<WalkPassenger>(true),
            Entities = SystemAPI.GetEntityTypeHandle(),
            Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
        };
        state.Dependency = passengers.CalculateEntityCountWithoutFiltering() < PedestrianMovementSystem.ParallelThreshold
            ? finish.Schedule(passengers, state.Dependency) : finish.ScheduleParallel(passengers, state.Dependency);
    }

    static int2 Cell(float2 point) => (int2)math.floor(point);

    static bool Free(in NativeParallelMultiHashMap<int2, float2> occupied, float2 point)
    {
        int2 cell = Cell(point);
        for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
        foreach (var other in occupied.GetValuesForKey(cell + new int2(x, y)))
            if (math.distancesq(point, other) < 1f) return false;
        return true;
    }

    [BurstCompile]
    struct ObserveJob : IJobChunk
    {
        public NativeParallelMultiHashMap<int2, float2>.ParallelWriter Occupied;
        [ReadOnly] public ComponentTypeHandle<LocalTransform> Poses;
        [ReadOnly] public NativeArray<ulong> IdleChunks;
        public int Chunks;
        public bool HasCustom;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            if (!HasCustom)
            {
                int c = 0;
                while (c < Chunks && IdleChunks[c] != 0) ++c;
                if (c == Chunks) return;
            }
            var poses = chunk.GetNativeArray(ref Poses);
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (indices.NextEntityIndex(out int i))
            {
                var point = poses[i].Position.xz;
                Occupied.Add(Cell(point), point);
            }
        }
    }

    struct Candidate
    {
        public Entity Person;
        public uint Wait;
        public ushort Key;

        public bool Beats(in Candidate other) => Key != 0 && (other.Key == 0 || Wait > other.Wait ||
            (Wait == other.Wait && Person.Index < other.Person.Index));
    }

    [BurstCompile]
    struct QueueJob : IJobChunk
    {
        public bool Ready;
        public uint Tick, Previous;
        public int Doors;
        [ReadOnly] public BlobAssetReference<WalkRoutes> Routes;
        [ReadOnly] public EntityTypeHandle People;
        public ComponentTypeHandle<WalkRequest> Requests;
        public NativeArray<ulong> IdleChunks;
        // Each chunk reduces into its own row of doors. Queue size no longer
        // affects storage, hash contention, or the final serial reservation.
        [NativeDisableParallelForRestriction] public NativeArray<Candidate> Winners;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            if (IdleChunks[unfilteredChunkIndex] == chunk.SequenceNumber &&
                !chunk.DidChange(ref Requests, Previous) && !chunk.DidOrderChange(Previous)) return;
            var requests = chunk.GetNativeArray(ref Requests);
            var people = chunk.GetNativeArray(People);
            bool active = false;
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (indices.NextEntityIndex(out int i))
            {
                var request = requests[i];
                if (request.Status != WalkStatus.Pending && request.Status != WalkStatus.Queued) continue;
                int slot = request.RouteKey - 1;
                if (!Ready || !Routes.IsCreated || (uint)slot >= Routes.Value.Paths.Length ||
                    Routes.Value.Paths[slot].Count <= 0 || (uint)Routes.Value.Paths[slot].Origin >= (uint)Doors)
                {
                    request.Status = WalkStatus.Failed;
                    requests[i] = request;
                    continue;
                }
                if (request.Status == WalkStatus.Pending)
                {
                    request.QueuedAt = Tick;
                    request.Status = WalkStatus.Queued;
                    requests[i] = request;
                }
                active = true;
                int index = unfilteredChunkIndex * Doors + Routes.Value.Paths[slot].Origin;
                var candidate = new Candidate { Person = people[i], Wait = Tick - request.QueuedAt, Key = request.RouteKey };
                if (candidate.Beats(Winners[index])) Winners[index] = candidate;
            }
            IdleChunks[unfilteredChunkIndex] = active ? 0 : chunk.SequenceNumber;
        }
    }

    // Check space once per physical origin. The winner references the baked path by key.
    // Reservations are serial because two different doors can share a sidewalk.
    [BurstCompile]
    struct ReserveJob : IJob
    {
        public PedestrianNetwork Network;
        public uint CacheVersion;
        [ReadOnly] public BlobAssetReference<WalkRoutes> Routes;
        [ReadOnly] public NativeArray<Candidate> Winners;
        public NativeParallelMultiHashMap<int2, float2> Occupied;
        public EntityCommandBuffer Commands;

        public void Execute()
        {
            if (!Routes.IsCreated) return;
            ref var table = ref Routes.Value;
            for (int i = 0; i < table.Origins.Length; ++i)
            {
                Candidate winner = default;
                for (int j = i; j < Winners.Length; j += table.Origins.Length)
                    if (Winners[j].Beats(winner)) winner = Winners[j];
                if (winner.Key == 0) continue;
                var point = table.Origins[i];
                var path = table.Paths[winner.Key - 1];
                if (path.First < 0 || path.First > table.Steps.Length - path.Count || !math.all(math.isfinite(point)) ||
                    !ValidStart(table.Steps[path.First], path.Distance, point))
                {
                    Commands.SetComponent(winner.Person, new WalkRequest { Status = WalkStatus.Failed, RouteKey = winner.Key });
                    continue;
                }
                if (!Free(Occupied, point)) continue;
                Occupied.Add(Cell(point), point);
                Spawn(Commands, Network, new WalkPassenger
                {
                    Resident = winner.Person, RouteKey = winner.Key, CacheVersion = CacheVersion
                }, path.Distance, table.Steps[path.First]);
                Commands.SetComponent(winner.Person, new WalkRequest { Status = WalkStatus.Walking, RouteKey = winner.Key });
            }
        }

        bool ValidStart(WalkStep step, float distance, float2 point)
        {
            ref var segments = ref Network.Graph.Value.Segments;
            if ((uint)step.Segment >= (uint)segments.Length) return false;
            ref var edge = ref segments[step.Segment];
            return WalkRouting.Valid(edge) && distance >= 0f && distance <= step.EndDistance &&
                WalkRouting.ValidEnd(edge, step.EndDistance) &&
                math.distancesq(point, math.lerp(edge.Start.xz, edge.End.xz, distance / edge.Length)) <= 0.01f * 0.01f;
        }
    }

    static Entity Spawn(EntityCommandBuffer commands, PedestrianNetwork network,
        WalkPassenger passenger, float distance, WalkStep step)
    {
        var walker = commands.Instantiate(network.Prefab);
        var first = network.Graph.Value.Segments[step.Segment];
        var position = math.lerp(first.Start, first.End, distance / first.Length);
        commands.AddComponent(walker, passenger);
        commands.AddComponent(walker, new PedestrianState
        {
            Node = step.Segment, Distance = distance, Speed = network.Speed, Oriented = true
        });
        commands.SetComponent(walker, LocalTransform.FromPositionRotation(position,
            quaternion.LookRotationSafe(first.End - first.Start, math.up())));
        return walker;
    }

    [BurstCompile]
    partial struct PlanJob : IJobEntity
    {
        public PedestrianNetwork Network;
        [ReadOnly] public NativeParallelMultiHashMap<int2, float2> Occupied;
        public NativeStream.Writer Plans;

        void Execute([EntityIndexInQuery] int index, ref WalkRequest request, ref WalkEndpoints points)
        {
            if (request.Status != WalkStatus.Pending && request.Status != WalkStatus.Queued) return;
            if (!Network.Graph.IsCreated || Network.Prefab == Entity.Null || !(Network.Speed > 0f) || !math.isfinite(Network.Speed))
            {
                request.Status = WalkStatus.Failed;
                return;
            }
            if (request.Status == WalkStatus.Queued && !Free(Occupied, points.Spawn)) return;

            ref var graph = ref Network.Graph.Value;
            using var route = new NativeList<WalkStep>(Allocator.Temp);
            if (!WalkRouting.TryPlan(ref graph, points.Start, points.End, route, out var distance, out var meters))
            {
                request.Status = WalkStatus.Failed;
                return;
            }
            if (meters <= 0.001f)
            {
                request.Status = WalkStatus.Arrived;
                return;
            }
            int node = route[0].Segment;
            var first = graph.Segments[node];
            points.Spawn = math.lerp(first.Start, first.End, distance / first.Length).xz;
            request.Status = WalkStatus.Queued;
            if (!Free(Occupied, points.Spawn)) return;
            // Only today's spawn candidates need route storage. Both jobs use the
            // same query and playback is deferred until after the reservations.
            Plans.BeginForEachIndex(index);
            Plans.Write(distance);
            for (int i = 0; i < route.Length; ++i) Plans.Write(route[i]);
            Plans.EndForEachIndex();
        }
    }

    [BurstCompile]
    partial struct DispatchJob : IJobEntity
    {
        public PedestrianNetwork Network;
        [ReadOnly] public NativeStream.Reader Plans;
        public NativeParallelMultiHashMap<int2, float2> Occupied;
        public EntityCommandBuffer Commands;

        void Execute(Entity resident, [EntityIndexInQuery] int index, ref WalkRequest request, in WalkEndpoints points)
        {
            if (request.Status != WalkStatus.Queued) return;
            if (!Free(Occupied, points.Spawn)) return;
            int count = Plans.BeginForEachIndex(index) - 1;
            if (count <= 0) return;
            float distance = Plans.Read<float>();
            var first = Plans.Read<WalkStep>();
            var walker = Spawn(Commands, Network, new WalkPassenger { Resident = resident }, distance, first);
            var route = Commands.AddBuffer<WalkStep>(walker);
            route.ResizeUninitialized(count);
            route[0] = first;
            Occupied.Add(Cell(points.Spawn), points.Spawn);
            for (int i = 1; i < count; ++i) route[i] = Plans.Read<WalkStep>();
            Plans.EndForEachIndex();
            request.Status = WalkStatus.Walking;
        }
    }

    [BurstCompile]
    struct FinishJob : IJobChunk
    {
        [ReadOnly] public ComponentLookup<WalkRequest> Requests;
        [ReadOnly] public ComponentTypeHandle<PedestrianState> States;
        [ReadOnly] public ComponentTypeHandle<WalkPassenger> Passengers;
        [ReadOnly] public EntityTypeHandle Entities;
        public EntityCommandBuffer.ParallelWriter Commands;
        public bool Loaded, CacheReady;
        public uint CacheVersion;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var walkers = chunk.GetNativeArray(Entities);
            var passengers = chunk.GetNativeArray(ref Passengers);
            var states = chunk.GetNativeArray(ref States);
            // A destroyed avatar retains only the cleanup component. Process
            // these chunks here so there is no separate sweep for cancellations.
            bool alive = states.Length > 0;
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (indices.NextEntityIndex(out int i))
            {
                var passenger = passengers[i];
                var resident = passenger.Resident;
                if (Requests.TryGetComponent(resident, out var request) && request.Status == WalkStatus.Walking)
                {
                    bool valid = alive && Loaded && states[i].Node >= 0 &&
                        (passenger.RouteKey == 0 || (CacheReady && passenger.CacheVersion == CacheVersion));
                    if (valid && !states[i].Arrived) continue;
                    request.Status = valid ? WalkStatus.Arrived : WalkStatus.Failed;
                    Commands.SetComponent(unfilteredChunkIndex, resident, request);
                }
                Commands.RemoveComponent<WalkPassenger>(unfilteredChunkIndex, walkers[i]);
                if (alive) Commands.DestroyEntity(unfilteredChunkIndex, walkers[i]);
            }
        }
    }
}
