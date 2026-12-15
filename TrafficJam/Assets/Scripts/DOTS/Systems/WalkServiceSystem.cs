using Unity.Burst;
using Unity.Collections;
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
    uint tick;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        booked = SystemAPI.QueryBuilder().WithAllRW<WalkRequest>().WithNone<WalkEndpoints>().Build();
        custom = SystemAPI.QueryBuilder().WithAllRW<WalkRequest, WalkEndpoints>().Build();
        walkers = SystemAPI.QueryBuilder().WithAll<PedestrianState, LocalTransform>().Build();
        passengers = SystemAPI.QueryBuilder().WithAll<WalkPassenger>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        bool requests = !booked.IsEmptyIgnoreFilter || !custom.IsEmptyIgnoreFilter;
        if (!requests && passengers.IsEmptyIgnoreFilter) return;
        var end = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>();
        bool loaded = SystemAPI.TryGetSingleton<PedestrianNetwork>(out var network) && network.Graph.IsCreated;
        countdown -= SystemAPI.Time.DeltaTime;
        // Let the initial population appear before reserving positions on its sidewalks.
        if (countdown <= 0 && requests && !SystemAPI.HasSingleton<PedestrianPopulation>())
        {
            countdown = 0.1f;
            int count = booked.CalculateEntityCountWithoutFiltering();
            int points = custom.CalculateEntityCountWithoutFiltering();
            SystemAPI.TryGetSingleton<WalkRouteCache>(out var cache);
            int doors = cache.Routes.IsCreated ? cache.Routes.Value.Origins.Length : 0;
            int capacity = walkers.CalculateEntityCountWithoutFiltering() + doors + points;
            var occupied = new NativeParallelMultiHashMap<int2, float2>(math.max(1, capacity), state.WorldUpdateAllocator);
            var reservations = new ObserveJob { Occupied = occupied.AsParallelWriter() }.ScheduleParallel(state.Dependency);
            if (count > 0)
            {
                var queues = new NativeParallelMultiHashMap<int, Candidate>(count, state.WorldUpdateAllocator);
                var collect = new QueueJob
                {
                    Ready = loaded && network.Prefab != Entity.Null && network.Speed > 0,
                    Tick = ++tick, Routes = cache.Routes, Queues = queues.AsParallelWriter()
                }.ScheduleParallel(booked, state.Dependency);
                reservations = new ReserveJob
                {
                    Network = network, Routes = cache.Routes, Queues = queues, Occupied = occupied,
                    Commands = end.CreateCommandBuffer(state.WorldUnmanaged)
                }.Schedule(JobHandle.CombineDependencies(collect, reservations));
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
        state.Dependency = new FinishJob
        {
            Loaded = loaded, Requests = SystemAPI.GetComponentLookup<WalkRequest>(true),
            Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
        }.ScheduleParallel(state.Dependency);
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

    [BurstCompile, WithAll(typeof(PedestrianState))]
    partial struct ObserveJob : IJobEntity
    {
        public NativeParallelMultiHashMap<int2, float2>.ParallelWriter Occupied;

        void Execute(in LocalTransform pose) => Occupied.Add(Cell(pose.Position.xz), pose.Position.xz);
    }

    struct Candidate
    {
        public Entity Person;
        public uint Wait;
        public ushort Key;
    }

    [BurstCompile]
    partial struct QueueJob : IJobEntity
    {
        public bool Ready;
        public uint Tick;
        [ReadOnly] public BlobAssetReference<WalkRoutes> Routes;
        public NativeParallelMultiHashMap<int, Candidate>.ParallelWriter Queues;

        void Execute(Entity person, ref WalkRequest request)
        {
            if (request.Status != WalkStatus.Pending && request.Status != WalkStatus.Queued) return;
            int slot = request.RouteKey - 1;
            if (!Ready || !Routes.IsCreated || (uint)slot >= Routes.Value.Paths.Length ||
                Routes.Value.Paths[slot].Count == 0)
            {
                request.Status = WalkStatus.Failed;
                return;
            }
            if (request.Status == WalkStatus.Pending) request.QueuedAt = Tick;
            request.Status = WalkStatus.Queued;
            Queues.Add(Routes.Value.Paths[slot].Origin, new Candidate
            {
                Person = person, Wait = Tick - request.QueuedAt, Key = request.RouteKey
            });
        }
    }

    // Check space once per physical origin. Only the longest-waiting traveller copies steps.
    // Reservations are serial because two different doors can share a sidewalk.
    [BurstCompile]
    struct ReserveJob : IJob
    {
        public PedestrianNetwork Network;
        [ReadOnly] public BlobAssetReference<WalkRoutes> Routes;
        [ReadOnly] public NativeParallelMultiHashMap<int, Candidate> Queues;
        public NativeParallelMultiHashMap<int2, float2> Occupied;
        public EntityCommandBuffer Commands;

        public void Execute()
        {
            if (!Routes.IsCreated) return;
            ref var table = ref Routes.Value;
            for (int i = 0; i < table.Origins.Length; ++i)
            {
                var point = table.Origins[i];
                if (!Queues.ContainsKey(i) || !Free(Occupied, point)) continue;
                Candidate winner = default;
                foreach (var candidate in Queues.GetValuesForKey(i))
                    if (winner.Key == 0 || candidate.Wait > winner.Wait ||
                        (candidate.Wait == winner.Wait && candidate.Person.Index < winner.Person.Index))
                        winner = candidate;
                var path = table.Paths[winner.Key - 1];
                Occupied.Add(Cell(point), point);
                var route = Spawn(Commands, Network, winner.Person, path.Distance, table.Steps[path.First], path.Count);
                for (int k = 1; k < path.Count; ++k) route[k] = table.Steps[path.First + k];
                Commands.SetComponent(winner.Person, new WalkRequest { Status = WalkStatus.Walking, RouteKey = winner.Key });
            }
        }
    }

    static DynamicBuffer<WalkStep> Spawn(EntityCommandBuffer commands, PedestrianNetwork network,
        Entity resident, float distance, WalkStep step, int count)
    {
        var walker = commands.Instantiate(network.Prefab);
        var first = network.Graph.Value.Segments[step.Segment];
        var position = math.lerp(first.Start, first.End, distance / first.Length);
        commands.AddComponent(walker, new WalkPassenger { Resident = resident });
        commands.AddComponent(walker, new PedestrianState
        {
            Node = step.Segment, Distance = distance, Speed = network.Speed
        });
        commands.SetComponent(walker, LocalTransform.FromPositionRotation(position,
            quaternion.LookRotationSafe(first.End - first.Start, math.up())));
        var route = commands.AddBuffer<WalkStep>(walker);
        route.ResizeUninitialized(count);
        route[0] = step;
        return route;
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
            if (!Network.Graph.IsCreated || Network.Prefab == Entity.Null || !(Network.Speed > 0f))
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
            var route = Spawn(Commands, Network, resident, distance, Plans.Read<WalkStep>(), count);
            Occupied.Add(Cell(points.Spawn), points.Spawn);
            for (int i = 1; i < count; ++i) route[i] = Plans.Read<WalkStep>();
            Plans.EndForEachIndex();
            request.Status = WalkStatus.Walking;
        }
    }

    [BurstCompile]
    partial struct FinishJob : IJobEntity
    {
        [ReadOnly] public ComponentLookup<WalkRequest> Requests;
        public EntityCommandBuffer.ParallelWriter Commands;
        public bool Loaded;

        void Execute(Entity walker, [ChunkIndexInQuery] int key, in PedestrianState state, in WalkPassenger passenger)
        {
            if (Requests.TryGetComponent(passenger.Resident, out var request) && request.Status == WalkStatus.Walking)
            {
                if (Loaded && state.Node >= 0 && !state.Arrived) return;
                request.Status = Loaded && state.Arrived ? WalkStatus.Arrived : WalkStatus.Failed;
                Commands.SetComponent(key, passenger.Resident, request);
            }
            Commands.DestroyEntity(key, walker);
        }
    }
}
