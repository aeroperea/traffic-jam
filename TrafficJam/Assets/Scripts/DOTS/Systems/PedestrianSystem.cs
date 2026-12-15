using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

/// <summary>Publish one snapshot of curb requests and active crossings before the lights change.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateBefore(typeof(VehicleTrafficSystem))]
public partial struct PedestrianRequestSystem : ISystem
{
    EntityQuery walkers;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<JunctionSignal>();
        walkers = SystemAPI.QueryBuilder().WithAll<PedestrianState, LocalTransform>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        int count = walkers.CalculateEntityCountWithoutFiltering();
        // Each walker can publish at most one event. Keep only distinct events
        // so a long queue at one curb still costs two lookups at its signal.
        var snapshot = new NativeParallelHashSet<int>(math.max(1, count), state.WorldUpdateAllocator);
        var observed = state.Dependency;
        if (count > 0 && SystemAPI.TryGetSingleton<PedestrianNetwork>(out var network) && network.Graph.IsCreated)
        {
            observed = new ObserveJob
            {
                Graph = network.Graph, Snapshot = snapshot.AsParallelWriter()
            }.ScheduleParallel(observed);
        }

        // Publish even when the last walker has despawned or the graph is unloaded.
        state.Dependency = new PublishJob { Snapshot = snapshot }.ScheduleParallel(observed);
    }

    [BurstCompile, WithAll(typeof(LocalTransform))]
    partial struct ObserveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        public NativeParallelHashSet<int>.ParallelWriter Snapshot;

        void Execute(in PedestrianState walker)
        {
            if (!walker.Crossing && walker.Distance != 0f) return;
            if ((uint)walker.Node >= (uint)Graph.Value.Segments.Length) return;
            ref var segment = ref Graph.Value.Segments[walker.Node];
            if (segment.RoadIndex < 0 || !(segment.Length > 0f)) return;
            // Nonnegative indices identify requests. Their complements identify occupancy.
            Snapshot.Add(walker.Crossing ? ~segment.RoadIndex : segment.RoadIndex);
        }
    }

    [BurstCompile]
    partial struct PublishJob : IJobEntity
    {
        [ReadOnly] public NativeParallelHashSet<int> Snapshot;

        void Execute(ref JunctionSignal signal)
        {
            signal.WalkRequested = signal.RoadIndex >= 0 && Snapshot.Contains(signal.RoadIndex);
            signal.WalkOccupied = signal.RoadIndex >= 0 && Snapshot.Contains(~signal.RoadIndex);
        }
    }
}

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleTrafficSystem))]
public partial struct PedestrianMovementSystem : ISystem
{
    EntityQuery signals, walkers;
    const float Spacing = 0.72f; // Two 35 cm capsules with a small separation.
    // Keep a queue off the perpendicular walking track. The furthest bevel
    // and track intersection are within 3.5 m of the curb, plus 1.2 m lookahead.
    const float QueueLine = 4.8f;

    struct Proposal
    {
        public Entity Owner;
        public PedestrianState Next;
        public float2 Start, End, Ahead;
        public int Curb;
        public float ToCurb;
    }

    static int2 Cell(float2 position) => (int2)math.floor(position / 5f);

    static float3 Position(in WalkSegment segment, float distance) =>
        math.lerp(segment.Start, segment.End, math.saturate(distance / segment.Length));

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<PedestrianNetwork>();
        state.RequireForUpdate<PedestrianState>();
        signals = SystemAPI.QueryBuilder().WithAll<JunctionSignal>().Build();
        walkers = SystemAPI.QueryBuilder().WithAll<PedestrianState, LocalTransform>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<PedestrianNetwork>().Graph;
        if (!graph.IsCreated) return;
        int count = signals.CalculateEntityCountWithoutFiltering();
        var open = new NativeParallelHashSet<int>(math.max(1, count), state.WorldUpdateAllocator);
        var lights = new ReadSignalsJob { Open = open.AsParallelWriter() }.ScheduleParallel(state.Dependency);
        int capacity = math.max(1, walkers.CalculateEntityCountWithoutFiltering());
        var grid = new NativeParallelMultiHashMap<int2, Proposal>(capacity, state.WorldUpdateAllocator);
        var measured = new PreviewJob
        {
            Graph = graph, Open = open, Delta = SystemAPI.Time.DeltaTime, Grid = grid.AsParallelWriter(),
            Routes = SystemAPI.GetBufferLookup<WalkStep>(true)
        }.ScheduleParallel(lights);
        state.Dependency = new MoveJob { Graph = graph, Grid = grid }.ScheduleParallel(measured);
    }

    [BurstCompile]
    partial struct ReadSignalsJob : IJobEntity
    {
        public NativeParallelHashSet<int>.ParallelWriter Open;

        void Execute(in JunctionSignal signal)
        {
            if (signal.WalkOpen) Open.Add(signal.RoadIndex);
        }
    }

    [BurstCompile, WithAll(typeof(LocalTransform))]
    partial struct PreviewJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        [ReadOnly] public NativeParallelHashSet<int> Open;
        [ReadOnly] public BufferLookup<WalkStep> Routes;
        public NativeParallelMultiHashMap<int2, Proposal>.ParallelWriter Grid;
        public float Delta;

        void Execute(Entity entity, in PedestrianState current)
        {
            ref var segments = ref Graph.Value.Segments;
            if ((uint)current.Node >= (uint)segments.Length || !(segments[current.Node].Length > 0f)) return;
            float remaining = current.Speed * Delta;
            if (!math.isfinite(remaining) || remaining < 0f) remaining = 0f;
            bool routed = Routes.TryGetBuffer(entity, out var path);
            var step = new Proposal { Owner = entity, Next = current };
            step.Start = Position(segments[current.Node], current.Distance).xz;
            if (!current.Crossing) FindCurb(ref step, routed, path);
            step.End = Advance(ref step.Next, remaining, routed, path);
            step.Ahead = step.End;
            // Anticipate intersecting turns before both walkers reach the same corner.
            if (remaining < 1.2f && !step.Next.Arrived && !step.Start.Equals(step.End))
            {
                var preview = current;
                step.Ahead = Advance(ref preview, 1.2f, routed, path);
            }
            Grid.Add(Cell(step.Start), step);
        }

        // An approach can end in one or two short links before the stop.
        void FindCurb(ref Proposal step, bool routed, in DynamicBuffer<WalkStep> path)
        {
            ref var segments = ref Graph.Value.Segments;
            int node = step.Next.Node;
            float distance = -step.Next.Distance;
            for (int i = 0; i <= 3 && (uint)node < (uint)segments.Length; ++i)
            {
                ref var edge = ref segments[node];
                if (edge.RoadIndex >= 0)
                {
                    step.Curb = node + 1;
                    step.ToCurb = distance;
                    return;
                }
                distance += edge.Length;
                if (distance > QueueLine) return;
                int next = step.Next.RouteIndex + i + 1;
                if (routed && (uint)next >= (uint)path.Length) return;
                node = routed ? path[next].Segment : edge.Next;
            }
        }

        float2 Advance(ref PedestrianState walker, float remaining, bool routed, in DynamicBuffer<WalkStep> path)
        {
            ref var segments = ref Graph.Value.Segments;
            if (!math.isfinite(walker.Distance)) walker.Distance = 0f;

            int lapStart = -1;
            float lapLength = 0f;
            WalkSegment segment;
            while (true)
            {
                segment = segments[walker.Node];
                if (!(segment.Length > 0f) || !math.isfinite(segment.Length) ||
                    (routed && ((uint)walker.RouteIndex >= (uint)path.Length ||
                        path[walker.RouteIndex].Segment != walker.Node)))
                {
                    walker.Node = -1;
                    walker.Crossing = false;
                    return segment.Start.xz;
                }

                if (segment.RoadIndex < 0) walker.Crossing = false;
                else if (!walker.Crossing)
                {
                    // An exact arrival at the curb waits for a positive step on WALK.
                    walker.Distance = 0f;
                    if (remaining == 0f || !Open.Contains(segment.RoadIndex)) break;
                    walker.Crossing = true;
                }

                // A live rebake may shorten the segment under a walker.
                walker.Distance = math.clamp(walker.Distance, 0f, segment.Length);
                float end = routed ? path[walker.RouteIndex].EndDistance : segment.Length;
                float toEnd = end - walker.Distance;
                if (remaining < toEnd)
                {
                    walker.Distance += remaining;
                    break;
                }

                remaining -= toEnd;
                walker.Crossing = false;
                if (routed && walker.RouteIndex + 1 == path.Length)
                {
                    walker.Distance = end;
                    walker.Arrived = true;
                    break;
                }
                walker.Distance = 0f;
                walker.Node = routed ? path[++walker.RouteIndex].Segment : segment.Next;
                if ((uint)walker.Node >= (uint)segments.Length)
                    return segment.End.xz;
                if (routed) continue;

                // Only skip complete laps after traversing all their gates on this signal snapshot.
                if (lapStart < 0) lapStart = walker.Node;
                else
                {
                    lapLength += segment.Length;
                    if (walker.Node == lapStart && remaining >= lapLength) remaining %= lapLength;
                }
            }

            return Position(segment, walker.Distance).xz;
        }
    }

    [BurstCompile]
    partial struct MoveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int2, Proposal> Grid;

        void Execute(Entity entity, ref PedestrianState walker, ref LocalTransform pose)
        {
            ref var segments = ref Graph.Value.Segments;
            if ((uint)walker.Node >= (uint)segments.Length || !(segments[walker.Node].Length > 0f))
            {
                walker.Crossing = false;
                walker.Node = -1;
                return;
            }
            int2 cell = Cell(Position(segments[walker.Node], walker.Distance).xz);
            foreach (var step in Grid.GetValuesForKey(cell))
            {
                if (step.Owner != entity) continue;
                if (step.Start.Equals(step.End) || Clear(step)) walker = step.Next;
                if ((uint)walker.Node >= (uint)segments.Length) return;
                ref var edge = ref segments[walker.Node];
                pose.Position = Position(edge, walker.Distance);
                pose.Rotation = quaternion.LookRotationSafe(edge.End - edge.Start, math.up());
                return;
            }
        }

        bool Clear(in Proposal step)
        {
            int2 cell = Cell(step.End);
            for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
            foreach (var other in Grid.GetValuesForKey(cell + new int2(x, y)))
            {
                if (step.Owner == other.Owner) continue;
                // Reserve one waiting position per crossing direction. Release it
                // as soon as its occupant commits, independently of the WALK timer.
                if (step.Curb != 0 && step.Curb == other.Curb && step.ToCurb >= QueueLine - 0.4f &&
                    (step.ToCurb > other.ToCurb || (step.ToCurb == other.ToCurb &&
                        step.Owner.Index > other.Owner.Index))) return false;
                // The neighbour may yield to a third walker. Never rely on it moving.
                if (math.distancesq(step.End, other.Start) < Spacing * Spacing) return false;
                float2 delta = other.Start - step.Start;
                float2 a = step.Ahead - step.Start, b = other.Ahead - other.Start;
                // A following walker yields to the one ahead. Break simultaneous
                // arrivals deterministically, independent of parallel insertion order.
                float priority = math.dot(delta, a + b);
                if (priority < 0f || (priority == 0f && step.Owner.Index < other.Owner.Index)) continue;
                if (math.distancesq(step.End, other.End) < Spacing * Spacing) return false;
                if (step.Ahead.Equals(step.End) || math.dot(delta, a) <= 0f || math.lengthsq(b) == 0f) continue;
                float2 relative = a - b;
                float t = math.saturate(math.dot(delta, relative) / math.max(1e-6f, math.lengthsq(relative)));
                if (math.lengthsq(delta - t * relative) < Spacing * Spacing) return false;
            }
            return true;
        }
    }
}
