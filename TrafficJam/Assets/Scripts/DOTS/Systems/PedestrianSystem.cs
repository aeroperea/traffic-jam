using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

/// <summary>Publish one snapshot of curb requests and active crossings before the lights change.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateBefore(typeof(VehicleTrafficSystem))]
public partial struct PedestrianRequestSystem : ISystem
{
    EntityQuery walkers, signals;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        signals = SystemAPI.QueryBuilder().WithAllRW<JunctionSignal>().Build();
        state.RequireForUpdate(signals);
        walkers = SystemAPI.QueryBuilder().WithAll<PedestrianState, LocalTransform>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        int count = walkers.CalculateEntityCountWithoutFiltering();
        // One word per crossing walker, reduced by junction. Each nibble
        // represents the same four arms, so any conflicting walker wins.
        var snapshot = new NativeParallelMultiHashMap<int, int>(math.max(1, count), state.WorldUpdateAllocator);
        var observed = state.Dependency;
        if (count > 0 && SystemAPI.TryGetSingleton<PedestrianNetwork>(out var network) && network.Graph.IsCreated)
        {
            var observe = new ObserveJob
            {
                Graph = network.Graph, Snapshot = snapshot.AsParallelWriter()
            };
            observed = count < PedestrianMovementSystem.ParallelThreshold
                ? observe.Schedule(observed) : observe.ScheduleParallel(observed);
        }

        // Publish even when the last walker has despawned or the graph is unloaded.
        var publish = new PublishJob { Snapshot = snapshot };
        state.Dependency = signals.CalculateChunkCountWithoutFiltering() <= 1
            ? publish.Schedule(observed) : publish.ScheduleParallel(observed);
    }

    [BurstCompile, WithAll(typeof(LocalTransform))]
    partial struct ObserveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        public NativeParallelMultiHashMap<int, int>.ParallelWriter Snapshot;

        void Execute(in PedestrianState walker)
        {
            if (!walker.Crossing && walker.Distance != 0f) return;
            if ((uint)walker.Node >= (uint)Graph.Value.Segments.Length) return;
            ref var segment = ref Graph.Value.Segments[walker.Node];
            if (segment.RoadIndex < 0 || !(segment.Length > 0f)) return;
            int arm = segment.Arms;
            if (!walker.Crossing)
            {
                Snapshot.Add(segment.RoadIndex, arm);
                return;
            }
            int flags = arm << 4;
            // Signed distance from the centreline toward the outgoing curb.
            // Both tracks on a city arm are symmetric about the road centre.
            // Other layouts and unknown sides retain full-arm protection.
            if (arm == 0 || arm > 8 || (arm & (arm - 1)) != 0 || segment.Length < 23f || segment.Length > 26.5f ||
                !(walker.Distance >= 0f && walker.Distance <= segment.Length))
            {
                Snapshot.Add(segment.RoadIndex, flags | unchecked(arm * 0x11111100));
                return;
            }
            float2 delta = segment.End.xz - segment.Start.xz;
            float direction = arm == 1 ? delta.x : arm == 2 ? -delta.y : arm == 4 ? -delta.x : delta.y;
            if (!(math.abs(math.abs(direction) - segment.Length) < 0.1f))
            {
                Snapshot.Add(segment.RoadIndex, flags | unchecked(arm * 0x11111100));
                return;
            }
            bool outward = direction > 0f;
            float across = walker.Distance - segment.Length * 0.5f;
            if (!outward) across = -across;

            // Include the turning body's corner swing, capsule and buffer.
            // Someone stopped in the swept path remains a conflict.
            if (outward ? across < 5.5f : across > -1f) flags |= arm << 8;
            if (outward ? across < 11f : across > 4f)
            {
                flags |= arm << 12;
                if (!outward || !(walker.Speed > 0f) || across + walker.Speed * 3.5f >= 4f)
                    flags |= arm << 16;
                if (!outward || !(walker.Speed > 0f) || across + walker.Speed * 4.5f >= 4f)
                    flags |= arm << 28;
            }
            // The incoming lanes are at -3.25 and -6.5 m. Clear a lane
            // only AFTER the last walker has passed its centre by 2 m
            // (1.225 m half width, 0.35 m capsule, 0.425 m margin).
            if (outward ? across < -1.25f : across > -5.25f) flags |= arm << 20;
            if (outward ? across < -4.5f : across > -8.5f) flags |= arm << 24;
            Snapshot.Add(segment.RoadIndex, flags);
        }
    }

    [BurstCompile]
    partial struct PublishJob : IJobEntity
    {
        [ReadOnly] public NativeParallelMultiHashMap<int, int> Snapshot;

        void Execute(ref JunctionSignal signal)
        {
            int masks = 0;
            foreach (var arms in Snapshot.GetValuesForKey(signal.RoadIndex)) masks |= arms;
            signal.RequestedArms = (byte)(masks & 15);
            signal.OccupiedArms = (byte)((masks >> 4) & 15);
            signal.InnerClear = (byte)(signal.OccupiedArms & ~(masks >> 8));
            signal.CurbClear = (byte)(signal.OccupiedArms & ~(masks >> 12));
            signal.CurbGap = (byte)(signal.OccupiedArms & ~(masks >> 16));
            signal.InnerEntryClear = (byte)(signal.OccupiedArms & ~(masks >> 20));
            signal.CurbEntryClear = (byte)(signal.OccupiedArms & ~(masks >> 24));
            signal.CurbLongGap = (byte)(signal.OccupiedArms & ~(masks >> 28));
        }
    }
}

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleTrafficSystem))]
public partial struct PedestrianMovementSystem : ISystem
{
    EntityQuery signals, walkers;
    // A few chunks of walkers fit in one Burst job. Avoid splitting those
    // across worker threads at every fixed step.
    internal const int ParallelThreshold = 512;
    const float Spacing = 0.72f; // Two 35 cm capsules with a small separation.
    // Keep a queue off the perpendicular walking track. The furthest bevel
    // and track intersection are within 3.5 m of the curb, plus 1.2 m lookahead.
    const float QueueLine = 4.8f;

    struct WalkWindow
    {
        public byte Arms;
        public float GreenLeft;
    }

    struct Proposal
    {
        public int Owner;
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
        signals = SystemAPI.QueryBuilder().WithAll<JunctionSignal>().Build();
        walkers = SystemAPI.QueryBuilder().WithAllRW<PedestrianState, LocalTransform>().Build();
        state.RequireForUpdate(walkers);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<PedestrianNetwork>().Graph;
        if (!graph.IsCreated) return;
        SystemAPI.TryGetSingletonEntity<WalkRouteCache>(out var owner);
        var cache = WalkRouteCache.Read(owner, SystemAPI.GetEntityStorageInfoLookup(),
            SystemAPI.GetComponentTypeHandle<WalkRouteCache>(true), out uint version);
        int count = signals.CalculateEntityCountWithoutFiltering();
        var allocator = state.WorldUpdateAllocator;
        SystemAPI.TryGetSingleton<TrafficSettings>(out var settings);
        var open = new NativeParallelHashMap<int, WalkWindow>(math.max(1, count), allocator);
        var read = new ReadSignalsJob { Open = open.AsParallelWriter() };
        var lights = count < ParallelThreshold ? read.Schedule(state.Dependency) : read.ScheduleParallel(state.Dependency);
        // This query has no filters or enableable components. Offsets depend
        // only on chunk sizes, so reading them needs no wait for component data.
        var offsets = walkers.CalculateBaseEntityIndexArray(allocator);
        int capacity = walkers.CalculateEntityCountWithoutFiltering();
        var steps = CollectionHelper.CreateNativeArray<Proposal>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
        var grid = new NativeParallelMultiHashMap<int2, int>(capacity, allocator);
        var preview = new PreviewJob
        {
            Graph = graph, Open = open, Delta = SystemAPI.Time.DeltaTime, Grid = grid.AsParallelWriter(),
            GreenSeconds = settings.GreenSeconds, YellowSeconds = settings.YellowSeconds,
            Cache = cache.Routes, CacheVersion = version, Passengers = SystemAPI.GetComponentTypeHandle<WalkPassenger>(true),
            Routes = SystemAPI.GetBufferTypeHandle<WalkStep>(true), Offsets = offsets, Steps = steps,
            Entities = SystemAPI.GetEntityTypeHandle(), States = SystemAPI.GetComponentTypeHandle<PedestrianState>(true)
        };
        bool small = capacity < ParallelThreshold;
        var measured = small ? preview.Schedule(walkers, lights) : preview.ScheduleParallel(walkers, lights);
        var move = new MoveJob
        {
            Graph = graph, Grid = grid, Offsets = offsets, Steps = steps
        };
        state.Dependency = small ? move.Schedule(walkers, measured) : move.ScheduleParallel(walkers, measured);
    }

    [BurstCompile]
    partial struct ReadSignalsJob : IJobEntity
    {
        public NativeParallelHashMap<int, WalkWindow>.ParallelWriter Open;

        void Execute(in JunctionSignal signal)
        {
            if (signal.WalkOpen) Open.TryAdd(signal.RoadIndex, new WalkWindow
            {
                Arms = signal.OpenArms,
                GreenLeft = signal.Phase == SignalPhase.Walk ? float.PositiveInfinity : signal.Remaining
            });
        }
    }

    // Exists only within one preview. Both formats share the same validation,
    // crossing and avoidance logic without copying any of their steps.
    struct PathView
    {
        public DynamicBuffer<WalkStep> Custom;
        public BlobAssetReference<WalkRoutes> Shared;
        public int First, Length;

        public WalkStep this[int index] => Shared.IsCreated ? Shared.Value.Steps[First + index] : Custom[index];
    }

    [BurstCompile]
    struct PreviewJob : IJobChunk
    {
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        [ReadOnly] public NativeParallelHashMap<int, WalkWindow> Open;
        [ReadOnly] public BufferTypeHandle<WalkStep> Routes;
        [ReadOnly] public ComponentTypeHandle<WalkPassenger> Passengers;
        [ReadOnly] public BlobAssetReference<WalkRoutes> Cache;
        public uint CacheVersion;
        [ReadOnly] public ComponentTypeHandle<PedestrianState> States;
        [ReadOnly] public EntityTypeHandle Entities;
        public NativeParallelMultiHashMap<int2, int>.ParallelWriter Grid;
        [ReadOnly] public NativeArray<int> Offsets;
        // Each worker writes only its own chunk's disjoint [offset, offset + count) range.
        [NativeDisableParallelForRestriction] public NativeArray<Proposal> Steps;
        public float Delta, GreenSeconds, YellowSeconds;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            int offset = Offsets[unfilteredChunkIndex];
            var people = chunk.GetNativeArray(Entities);
            var states = chunk.GetNativeArray(ref States);
            var paths = chunk.GetBufferAccessorRO(ref Routes);
            var passengers = chunk.GetNativeArray(ref Passengers);
            bool routed = paths.Length > 0 || passengers.Length > 0;
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (indices.NextEntityIndex(out int i))
            {
                PathView path = default;
                if (passengers.Length > 0 && passengers[i].RouteKey != 0)
                    path = SharedPath(passengers[i]);
                else if (paths.Length > 0)
                {
                    var steps = paths[i];
                    path = new PathView { Custom = steps, Length = steps.Length };
                }
                Preview(people[i], offset + i, states[i], routed, path);
            }
        }

        PathView SharedPath(in WalkPassenger passenger)
        {
            int slot = passenger.RouteKey - 1;
            if (CacheVersion != passenger.CacheVersion || !Cache.IsCreated ||
                (uint)slot >= (uint)Cache.Value.Paths.Length) return default;
            ref var path = ref Cache.Value.Paths[slot];
            if (path.First < 0 || path.Count <= 0 || path.First > Cache.Value.Steps.Length - path.Count)
                return default;
            return new PathView { Shared = Cache, First = path.First, Length = path.Count };
        }

        void Preview(Entity entity, int index, in PedestrianState current, bool routed, in PathView path)
        {
            ref var segments = ref Graph.Value.Segments;
            if ((routed && path.Length == 0) ||
                (uint)current.Node >= (uint)segments.Length || !WalkRouting.Valid(segments[current.Node]))
            {
                var invalid = current;
                invalid.Node = -1;
                invalid.Crossing = false;
                invalid.Arrived = false;
                Steps[index] = new Proposal { Next = invalid };
                return;
            }
            float remaining = current.Speed * Delta;
            if (!math.isfinite(remaining) || remaining < 0f) remaining = 0f;
            ref var edge = ref segments[current.Node];
            var step = new Proposal { Owner = entity.Index, Next = current };
            step.Start = Position(edge, current.Distance).xz;
            if (!current.Crossing && (edge.RoadIndex >= 0 || edge.Length - current.Distance <= QueueLine))
                FindCurb(ref step, routed, path);
            // Most ambient walkers remain on one straight segment for both
            // the fixed step and the avoidance horizon. No seam traversal needed.
            if (!routed && current.Crossing == (edge.RoadIndex >= 0) && current.Distance >= 0f &&
                edge.Length - current.Distance > math.max(remaining, 1.2f))
            {
                step.Next.Distance += remaining;
                step.End = Position(edge, step.Next.Distance).xz;
                step.Ahead = remaining < 1.2f && !step.Start.Equals(step.End)
                    ? Position(edge, current.Distance + 1.2f).xz : step.End;
            }
            else
            {
                step.End = Advance(ref step.Next, remaining, routed, path);
                if (step.Next.Node < 0) step.End = step.Start;
                step.Ahead = step.End;
                if (remaining < 1.2f && !step.Next.Arrived && !step.Start.Equals(step.End))
                {
                    var preview = current;
                    step.Ahead = Advance(ref preview, 1.2f, routed, path);
                }
            }
            Steps[index] = step;
            Grid.Add(Cell(step.Start), index);
        }

        // An approach can end in one or two short links before the stop.
        void FindCurb(ref Proposal step, bool routed, in PathView path)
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

        float2 Advance(ref PedestrianState walker, float remaining, bool routed, in PathView path)
        {
            ref var segments = ref Graph.Value.Segments;
            if (!math.isfinite(walker.Distance)) walker.Distance = 0f;

            int lapStart = -1;
            float lapLength = 0f;
            WalkSegment segment;
            while (true)
            {
                segment = segments[walker.Node];
                var action = routed && (uint)walker.RouteIndex < (uint)path.Length ? path[walker.RouteIndex] : default;
                if (!WalkRouting.Valid(segment) ||
                    (routed && ((uint)walker.RouteIndex >= (uint)path.Length ||
                        action.Segment != walker.Node || !WalkRouting.ValidEnd(segment, action.EndDistance))))
                {
                    walker.Node = -1;
                    walker.Crossing = false;
                    walker.Arrived = false;
                    return segment.Start.xz;
                }

                if (segment.RoadIndex < 0) walker.Crossing = false;
                else if (!walker.Crossing)
                {
                    // An exact arrival at the curb waits for a positive step on WALK.
                    walker.Distance = 0f;
                    if (remaining == 0f || !Open.TryGetValue(segment.RoadIndex, out var window) ||
                        (window.Arms & segment.Arms) != segment.Arms) break;
                    // Aim to reach the far curb before all-red. For a walker who
                    // needs longer than a full green, allow an early start and
                    // keep the arm protected until they actually leave the street.
                    float required = math.min(segment.Length, GreenSeconds * walker.Speed);
                    if ((window.GreenLeft + YellowSeconds + Delta) * walker.Speed < required) break;
                    walker.Crossing = true;
                }

                // A live rebake may shorten the segment under a walker.
                walker.Distance = math.clamp(walker.Distance, 0f, segment.Length);
                float end = routed ? action.EndDistance : segment.Length;
                float toEnd = end - walker.Distance;
                if (routed && (toEnd < 0 || (end < segment.Length && walker.RouteIndex + 1 < path.Length)))
                {
                    walker.Node = -1;
                    walker.Crossing = false;
                    walker.Arrived = false;
                    return segment.Start.xz;
                }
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
                if ((uint)walker.Node >= (uint)segments.Length ||
                    (walker.Node != segment.Next && (walker.Node == 0 ||
                        (walker.Node != segment.Alternate && walker.Node != segment.Straight))) ||
                    math.distancesq(segment.End, segments[walker.Node].Start) > 0.001f * 0.001f)
                {
                    walker.Node = -1;
                    walker.Arrived = false;
                    return segment.End.xz;
                }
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
        [ReadOnly] public NativeParallelMultiHashMap<int2, int> Grid;
        [ReadOnly] public NativeArray<int> Offsets;
        [ReadOnly] public NativeArray<Proposal> Steps;

        void Execute([ChunkIndexInQuery] int chunk, [EntityIndexInChunk] int row,
            ref PedestrianState walker, ref LocalTransform pose)
        {
            int index = Offsets[chunk] + row;
            var step = Steps[index];
            int previous = walker.Node;
            if (step.Start.Equals(step.End) || Clear(index, step))
            {
                walker = step.Next;
                if ((uint)walker.Node >= (uint)Graph.Value.Segments.Length) return;
            }
            ref var edge = ref Graph.Value.Segments[walker.Node];
            pose.Position = Position(edge, walker.Distance);
            if (!walker.Oriented || previous != walker.Node)
            {
                pose.Rotation = quaternion.LookRotationSafe(edge.End - edge.Start, math.up());
                walker.Oriented = true;
            }
        }

        bool Clear(int index, in Proposal step)
        {
            int2 cell = Cell(step.End);
            bool queuing = step.Curb != 0 && step.ToCurb >= QueueLine - 0.4f;
            float2 a = step.Ahead - step.Start;
            bool predict = !step.Ahead.Equals(step.End);
            for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
            foreach (int neighbor in Grid.GetValuesForKey(cell + new int2(x, y)))
            {
                if (index == neighbor) continue;
                var other = Steps[neighbor];
                // Reserve one waiting position per crossing direction. Release it
                // as soon as its occupant commits, independently of the WALK timer.
                if (queuing && step.Curb == other.Curb &&
                    (step.ToCurb > other.ToCurb || (step.ToCurb == other.ToCurb &&
                        step.Owner > other.Owner))) return false;
                // The neighbour may yield to a third walker. Never rely on it moving.
                if (math.distancesq(step.End, other.Start) < Spacing * Spacing) return false;
                float2 delta = other.Start - step.Start;
                float2 b = other.Ahead - other.Start;
                // The two lookahead vectors normally span at most 1.2 m each.
                // A large externally supplied step still gets the full test.
                if (math.lengthsq(delta) > 3.2f * 3.2f &&
                    math.max(math.lengthsq(a), math.lengthsq(b)) < 1.23f * 1.23f) continue;
                // A following walker yields to the one ahead. Break simultaneous
                // arrivals deterministically, independent of parallel insertion order.
                float priority = math.dot(delta, a + b);
                if (priority < 0f || (priority == 0f && step.Owner < other.Owner)) continue;
                if (math.distancesq(step.End, other.End) < Spacing * Spacing) return false;
                if (!predict || math.dot(delta, a) <= 0f || math.lengthsq(b) == 0f) continue;
                float2 relative = a - b;
                float t = math.saturate(math.dot(delta, relative) / math.max(1e-6f, math.lengthsq(relative)));
                if (math.lengthsq(delta - t * relative) < Spacing * Spacing) return false;
            }
            return true;
        }
    }
}
