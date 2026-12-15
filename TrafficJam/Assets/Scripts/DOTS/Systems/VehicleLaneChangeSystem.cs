using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public struct VehicleLaneChange : IComponentData
{
    public int TargetLane;
    public float Remaining;
    public bool Active => Remaining > 0f;
    public const float Duration = 1.5f;
}

static class LaneChangePath
{
    // The baker emits adjacent pairs in ascending source-lane order.
    public static int First(ref RoadGraph graph, int source)
    {
        int lo = 0, hi = graph.LaneChanges.Length;
        while (lo < hi)
        {
            int mid = (lo + hi) >> 1;
            if (graph.LaneChanges[mid].From < source) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    static bool Linked(ref RoadGraph graph, int from, int to)
    {
        if ((uint)from >= (uint)graph.Lanes.Length || (uint)to >= (uint)graph.Lanes.Length || from == to)
            return false;
        var source = graph.Lanes[from];
        var target = graph.Lanes[to];
        if (source.RoadIndex != target.RoadIndex || source.DirectionKey != target.DirectionKey ||
            graph.Roads[source.RoadIndex].Type != RoadAuthoring.RoadType.Straight) return false;
        for (int i = First(ref graph, from); i < graph.LaneChanges.Length; i++)
        {
            var link = graph.LaneChanges[i];
            if (link.From != from) break;
            if (link.To == to) return true;
        }
        return false;
    }

    // Follow the adjacent straight until its own legal connector rejoins the
    // exact planned exit. Uncontrolled merges and terminal lanes are excluded.
    public static bool Match(ref RoadGraph graph, DynamicBuffer<RouteLane> route, int index, int target,
        bool write = false)
    {
        if ((uint)index >= (uint)route.Length || index + 3 >= route.Length ||
            !Linked(ref graph, route[index].LaneId, target)) return false;
        for (int i = index + 1; i < route.Length - 1; ++i)
        {
            int planned = route[i].LaneId;
            if ((uint)planned >= (uint)graph.Lanes.Length || (uint)target >= (uint)graph.Lanes.Length)
                return false;
            var original = graph.Lanes[planned];
            var kind = graph.Roads[original.RoadIndex].Type;
            bool junction = kind == RoadAuthoring.RoadType.Intersection;
            if (junction ? i == index + 1 : kind != RoadAuthoring.RoadType.Straight) return false;

            var current = graph.Lanes[target];
            int next = -1;
            for (int j = 0; j < current.SuccessorCount; ++j)
            {
                int candidate = graph.Successors[current.FirstSuccessor + j];
                var lane = graph.Lanes[candidate];
                if (lane.RoadIndex != original.RoadIndex || lane.DirectionKey != original.DirectionKey) continue;
                if (junction)
                {
                    if (lane.SuccessorCount != 1 || graph.Successors[lane.FirstSuccessor] != route[i + 1].LaneId)
                        continue;
                }
                else if (!Linked(ref graph, planned, candidate)) continue;
                if (next >= 0) return false;
                next = candidate;
            }
            if (next < 0) return false;
            if (write) route[i] = new RouteLane { LaneId = next };
            if (junction) return true;
            target = next;
        }
        return false;
    }
}

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleRoutingSystem))]
[UpdateBefore(typeof(VehicleTrafficSystem))]
public partial struct VehicleLaneChangeSystem : ISystem
{
    struct Position
    {
        public int Lane;
        public float Distance, Speed, HalfLength;
        public bool Changing;
    }

    struct Proposal
    {
        public uint Trip;
        public int Target;
    }

    EntityQuery vehicles, signals;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<RoadNetwork>();
        state.RequireForUpdate<TrafficSettings>();
        state.RequireForUpdate<VehicleLaneChange>();
        vehicles = SystemAPI.QueryBuilder().WithAll<VehicleState, VehicleTrip, VehicleSize>().Build();
        signals = SystemAPI.QueryBuilder().WithAll<JunctionSignal>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        if (!graph.IsCreated || graph.Value.LaneChanges.Length == 0) return;
        var settings = SystemAPI.GetSingleton<TrafficSettings>();
        var alloc = state.WorldUpdateAllocator;
        int capacity = math.max(1, vehicles.CalculateEntityCountWithoutFiltering());
        var positions = new NativeParallelMultiHashMap<int, Position>(capacity, alloc);
        var proposals = new NativeParallelMultiHashMap<int, Proposal>(capacity, alloc);
        var grants = new NativeParallelHashSet<uint>(math.max(1, 3 * signals.CalculateEntityCountWithoutFiltering()), alloc);
        var snapshot = new Observe
        {
            Graph = graph, Fallback = settings.VehicleLength, Positions = positions.AsParallelWriter(),
            Changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true)
        }.ScheduleParallel(state.Dependency);
        var protectedTrips = new ReadGrants { Grants = grants.AsParallelWriter() }.ScheduleParallel(state.Dependency);
        SystemAPI.TryGetSingletonEntity<TrafficDemand>(out var demand);
        var plan = new Propose
        {
            Graph = graph, Settings = settings, Positions = positions, Grants = grants,
            Demand = demand, Gates = SystemAPI.GetBufferLookup<DepartureGate>(true),
            Proposals = proposals.AsParallelWriter()
        }.ScheduleParallel(Unity.Jobs.JobHandle.CombineDependencies(snapshot, protectedTrips));
        state.Dependency = new Decide { Graph = graph, Proposals = proposals }.ScheduleParallel(plan);
    }

    [BurstCompile]
    partial struct ReadGrants : IJobEntity
    {
        public NativeParallelHashSet<uint>.ParallelWriter Grants;
        void Execute(in JunctionSignal signal)
        {
            if (signal.OccupantTripId != 0) Grants.Add(signal.OccupantTripId);
            if (signal.SecondTripId != 0) Grants.Add(signal.SecondTripId);
            if (signal.RightOnRedTripId != 0) Grants.Add(signal.RightOnRedTripId);
        }
    }

    [BurstCompile]
    partial struct Observe : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public NativeParallelMultiHashMap<int, Position>.ParallelWriter Positions;
        public float Fallback;

        void Execute(Entity entity, in VehicleTrip trip, in VehicleState car, in VehicleSize size)
        {
            if (trip.Status != TripStatus.Driving || (uint)car.LaneId >= (uint)Graph.Value.Lanes.Length) return;
            Positions.Add(Graph.Value.Lanes[car.LaneId].RoadIndex, new Position
            {
                Lane = car.LaneId, Distance = car.Distance, Speed = car.Speed,
                HalfLength = (size.Length > 0 ? size.Length : Fallback) * 0.5f,
                Changing = Changes.TryGetComponent(entity, out var change) && change.Active
            });
        }
    }

    [BurstCompile, WithAll(typeof(LocalTransform))]
    partial struct Propose : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Position> Positions;
        [ReadOnly] public NativeParallelHashSet<uint> Grants;
        [ReadOnly] public BufferLookup<DepartureGate> Gates;
        public Entity Demand;
        public NativeParallelMultiHashMap<int, Proposal>.ParallelWriter Proposals;
        public TrafficSettings Settings;

        void Execute(in VehicleTrip trip, in VehicleState car, in VehicleSize size,
            in VehicleLaneChange change, in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving || trip.ViaLoop != 0 || change.Active || !(size.Width > 0f) ||
                car.RedStopTime > 0f || car.Speed < 1f || Grants.Contains(trip.Id)) return;
            ref var graph = ref Graph.Value;
            if ((uint)car.LaneId >= (uint)graph.Lanes.Length || (uint)car.RouteIndex >= (uint)route.Length ||
                route[car.RouteIndex].LaneId != car.LaneId) return;
            var lane = graph.Lanes[car.LaneId];
            float margin = (size.Length > 0 ? size.Length : Settings.VehicleLength) * 0.5f + Settings.MinGap;
            // The nearest car across either seam can project half its body into
            // this tile, including an entrance spawn deferred to the end of the tick.
            float reach = Settings.VehicleLength * 0.5f;
            if (car.Distance < margin + reach ||
                lane.Length - car.Distance < margin + math.max(reach, car.Speed * VehicleLaneChange.Duration))
                return;

            for (int i = LaneChangePath.First(ref graph, car.LaneId); i < graph.LaneChanges.Length; i++)
            {
                var link = graph.LaneChanges[i];
                if (link.From != car.LaneId) break;
                if (link.Spacing <= size.Width || HasPickup(link.To)) continue;
                bool impeded = false, clear = true;
                foreach (var other in Positions.GetValuesForKey(lane.RoadIndex))
                {
                    if (other.Changing) return;
                    float lead = other.Distance - car.Distance;
                    float gap = math.abs(lead) - margin - other.HalfLength;
                    if (other.Lane == car.LaneId && lead > 0 && gap <= 2f * car.Speed && other.Speed + 0.5f < car.Speed)
                        impeded = true;
                    if (other.Lane != link.To) continue;
                    float closing = lead >= 0 ? car.Speed - other.Speed : other.Speed - car.Speed;
                    if (gap < math.max(0f, closing) * VehicleLaneChange.Duration) { clear = false; break; }
                }
                if (!impeded || !clear || !LaneChangePath.Match(ref graph, route, car.RouteIndex, link.To)) continue;
                Proposals.Add(lane.RoadIndex, new Proposal { Trip = trip.Id, Target = link.To });
                break;
            }
        }

        bool HasPickup(int lane)
        {
            // A queued pickup can materialize mid-lane after the occupancy snapshot.
            if (Demand == Entity.Null || !Gates.TryGetBuffer(Demand, out var gates)) return false;
            for (int i = Graph.Value.Entrances.Length; i < gates.Length; ++i)
                if (gates[i].Lane == lane) return true;
            return false;
        }
    }

    [BurstCompile]
    partial struct Decide : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Proposal> Proposals;

        void Execute(in VehicleTrip trip, in VehicleState car, ref VehicleLaneChange change)
        {
            if (change.Active || (uint)car.LaneId >= (uint)Graph.Value.Lanes.Length) return;
            // At most one sweep per tile, deterministic even for competing merges.
            int road = Graph.Value.Lanes[car.LaneId].RoadIndex;
            int target = -1;
            foreach (var other in Proposals.GetValuesForKey(road))
            {
                if (other.Trip < trip.Id) return;
                if (other.Trip == trip.Id) target = other.Target;
            }
            if (target >= 0) change = new VehicleLaneChange { TargetLane = target, Remaining = VehicleLaneChange.Duration };
        }
    }
}

/// <summary>Finish the visual sweep after longitudinal progress. Both lanes remain reserved until then.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleProgressSystem))]
[UpdateBefore(typeof(VehicleRetirementSystem))]
public partial struct VehicleLaneChangePoseSystem : ISystem
{
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<RoadNetwork>();
        state.RequireForUpdate<VehicleLaneChange>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        if (!graph.IsCreated || graph.Value.LaneChanges.Length == 0) return;
        state.Dependency = new Sweep { Graph = graph, Delta = SystemAPI.Time.DeltaTime }.ScheduleParallel(state.Dependency);
    }

    [BurstCompile]
    partial struct Sweep : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public float Delta;

        void Execute(ref VehicleLaneChange change, ref VehicleState car, ref DynamicBuffer<RouteLane> route,
            ref LocalTransform pose, in VehicleTrip trip)
        {
            if (!change.Active) return;
            ref var graph = ref Graph.Value;
            if (trip.Status != TripStatus.Driving || (uint)car.RouteIndex >= (uint)route.Length ||
                route[car.RouteIndex].LaneId != car.LaneId ||
                !LaneChangePath.Match(ref graph, route, car.RouteIndex, change.TargetLane))
            {
                change = default;
                return;
            }
            change.Remaining = math.max(0, change.Remaining - Delta);
            VehiclePose.Sample(ref graph, car.LaneId, car.Distance, out var start, out pose.Rotation);
            VehiclePose.Sample(ref graph, change.TargetLane, car.Distance, out var end, out _);
            float t = 1f - change.Remaining / VehicleLaneChange.Duration;
            pose.Position = math.lerp(start, end, math.smoothstep(0, 1, t));
            if (change.Active) return;
            LaneChangePath.Match(ref graph, route, car.RouteIndex, change.TargetLane, write: true);
            // Record the lateral edge in history without changing the original start.
            car.LaneId = change.TargetLane;
            route.Insert(++car.RouteIndex, new RouteLane { LaneId = car.LaneId });
            change = default;
        }
    }
}
