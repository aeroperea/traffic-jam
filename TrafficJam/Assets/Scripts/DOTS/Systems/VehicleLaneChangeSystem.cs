using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public struct VehicleLaneChange : IComponentData
{
    // A negative target records a completed adaptive pass for this trip.
    public int TargetLane;
    // Generic sweeps count down seconds. City passes instead store the
    // longitudinal finish mark, so a stopped vehicle never slides sideways.
    public float Remaining;
    public bool Active => Remaining > 0f;
    public const float Duration = 1.5f;
    // No extra per-car state. The same fixed vehicle dimensions are
    // available when reserving the gap and when sampling the steering arc.
    public const float PassDistance = 10f;
    public static float SweepDistance(float length) => length <= 5.2f ? 7f : PassDistance;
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

    public static int Turn(ref RoadGraph graph, int lane)
    {
        if ((uint)lane >= (uint)graph.Lanes.Length) return 0;
        ref var segment = ref graph.Lanes[lane];
        if (graph.Roads[segment.RoadIndex].Type != RoadAuthoring.RoadType.Intersection ||
            !DirectionByteCodec.TryUnpack(segment.DirectionKey, out var to, out var from)) return 0;
        return ((int)to - (int)from + 4) % 4;
    }

    static bool Connects(ref RoadGraph graph, int from, int to)
    {
        if ((uint)from >= (uint)graph.Lanes.Length || (uint)to >= (uint)graph.Lanes.Length) return false;
        ref var lane = ref graph.Lanes[from];
        for (int i = 0; i < lane.SuccessorCount; ++i)
            if (graph.Successors[lane.FirstSuccessor + i] == to) return true;
        return false;
    }

    // Swap the through connector and, at most, one exit path. A booked
    // curb destination must stay reachable via the original route suffix.
    static bool MatchPass(ref RoadGraph graph, DynamicBuffer<RouteLane> route, int index, int target, bool write)
    {
        if ((uint)index >= (uint)route.Length || index + 2 >= route.Length) return false;
        int source = route[index].LaneId, original = route[index + 1].LaneId;
        // On a multi-tile block use the parallel lane one tile earlier.
        // Accept only an aligned run with a verified return to the same suffix.
        if ((uint)original < (uint)graph.Lanes.Length && graph.OtherLane(original) >= 0 &&
            !graph.IsPocket(original) && !graph.IsPocket(source) && !graph.IsPocket(target) &&
            graph.OtherLane(source) == target)
        {
            int parallel = graph.OtherLane(original);
            if (graph.IsPocket(parallel) || !Connects(ref graph, target, parallel) ||
                graph.Roads[graph.Lanes[target].RoadIndex].Closed(graph.Lanes[target]) ||
                graph.Roads[graph.Lanes[parallel].RoadIndex].Closed(graph.Lanes[parallel])) return false;
            if (!MatchThrough(ref graph, route, index + 1, parallel, write)) return false;
            if (write) route[index + 1] = new RouteLane { LaneId = parallel };
            return true;
        }
        return MatchThrough(ref graph, route, index, target, write);
    }

    static bool MatchThrough(ref RoadGraph graph, DynamicBuffer<RouteLane> route, int index, int target, bool write)
    {
        if (index + 2 >= route.Length) return false;
        int source = route[index].LaneId, original = route[index + 1].LaneId, exit = route[index + 2].LaneId;
        if ((uint)target >= (uint)graph.Lanes.Length || graph.OtherLane(source) != target ||
            graph.IsPocket(source) || graph.Roads[graph.Lanes[target].RoadIndex].Closed(graph.Lanes[target]) ||
            graph.IsPocket(target) || Turn(ref graph, original) != 2 || !Connects(ref graph, source, original) ||
            !Connects(ref graph, original, exit)) return false;

        var adjacent = graph.Lanes[target];
        var planned = graph.Lanes[original];
        for (int i = 0; i < adjacent.SuccessorCount; ++i)
        {
            int connector = graph.Successors[adjacent.FirstSuccessor + i];
            if ((uint)connector >= (uint)graph.Lanes.Length) continue;
            var through = graph.Lanes[connector];
            if (through.RoadIndex != planned.RoadIndex || through.DirectionKey != planned.DirectionKey) continue;
            for (int j = 0; j < through.SuccessorCount; ++j)
            {
                int candidate = graph.Successors[through.FirstSuccessor + j];
                if ((uint)candidate >= (uint)graph.Lanes.Length ||
                    graph.Lanes[candidate].RoadIndex != graph.Lanes[exit].RoadIndex) continue;
                // Moving earlier can replace the post-junction crossover.
                // Otherwise require a legal return to the original route.
                if (candidate != exit && (index + 3 >= route.Length ||
                    !Connects(ref graph, candidate, route[index + 3].LaneId))) continue;
                if (write)
                {
                    route[index + 1] = new RouteLane { LaneId = connector };
                    route[index + 2] = new RouteLane { LaneId = candidate };
                }
                return true;
            }
        }
        return false;
    }

    // Follow the adjacent straight until its own legal connector rejoins the
    // exact planned exit. Uncontrolled merges and terminal lanes are excluded.
    public static bool Match(ref RoadGraph graph, DynamicBuffer<RouteLane> route, int index, int target,
        bool write = false)
    {
        if (graph.FiveLane) return MatchPass(ref graph, route, index, target, write);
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
        public bool Changing, TurningRight;
    }

    struct Proposal
    {
        public uint Trip;
        public int Target;
    }

    EntityQuery vehicles, signals;
    double nextAssessment;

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
        if (!graph.IsCreated) return;
        bool city = graph.Value.FiveLane;
        if (!city && graph.Value.LaneChanges.Length == 0) return;
        if (city)
        {
            // Reconsider only a few times per second. Active sweeps still
            // reserve both lanes and advance on every movement step.
            double now = SystemAPI.Time.ElapsedTime;
            if (now < nextAssessment) return;
            nextAssessment = now + 0.125;
        }
        var settings = SystemAPI.GetSingleton<TrafficSettings>();
        var alloc = state.WorldUpdateAllocator;
        int capacity = math.max(1, vehicles.CalculateEntityCountWithoutFiltering());
        var positions = new NativeParallelMultiHashMap<int, Position>(city ? 2 * capacity : capacity, alloc);
        var proposals = new NativeParallelMultiHashMap<int, Proposal>(capacity, alloc);
        var grants = new NativeParallelHashSet<uint>(
            math.max(1, JunctionSignal.MaxGrants * signals.CalculateEntityCountWithoutFiltering()), alloc);
        var snapshot = new Observe
        {
            Graph = graph, Fallback = settings.VehicleLength, Positions = positions.AsParallelWriter(),
            Changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true)
        }.ScheduleParallel(state.Dependency);
        var protectedTrips = new ReadGrants { Grants = grants.AsParallelWriter() }.Schedule(state.Dependency);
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
        void Execute(in JunctionSignal signal) => signal.AddGrants(Grants);
    }

    [BurstCompile]
    partial struct Observe : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public NativeParallelMultiHashMap<int, Position>.ParallelWriter Positions;
        public float Fallback;

        void Execute(Entity entity, in VehicleTrip trip, in VehicleState car, in VehicleSize size,
            in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving || (uint)car.LaneId >= (uint)Graph.Value.Lanes.Length) return;
            ref var graph = ref Graph.Value;
            var lane = graph.Lanes[car.LaneId];
            var position = new Position
            {
                Lane = car.LaneId, Distance = car.Distance, Speed = car.Speed,
                HalfLength = (size.Length > 0 ? size.Length : Fallback) * 0.5f,
                Changing = Changes.TryGetComponent(entity, out var change) && change.Active
            };
            if (!graph.FiveLane)
            {
                Positions.Add(lane.RoadIndex, position);
                return;
            }
            bool valid = (uint)car.RouteIndex < (uint)route.Length && route[car.RouteIndex].LaneId == car.LaneId;
            int next = valid && car.RouteIndex + 1 < route.Length ? route[car.RouteIndex + 1].LaneId : -1;
            if (graph.Roads[lane.RoadIndex].Type == RoadAuthoring.RoadType.Straight)
            {
                position.TurningRight = LaneChangePath.Turn(ref graph, next) == 3;
                position.Changing |= graph.Crossover(car.LaneId).x >= 0;
                Positions.Add(lane.RoadIndex, position);
            }
            else if (valid && car.RouteIndex > 0 && car.Speed < 3f &&
                LaneChangePath.Turn(ref graph, car.LaneId) == 3 && car.Distance <= lane.Length * 0.5f + 0.1f)
            {
                // A yielding right turn has left the curb lane in the graph,
                // but still holds its following traffic at the stop line.
                int approach = route[car.RouteIndex - 1].LaneId;
                if ((uint)approach < (uint)graph.Lanes.Length)
                {
                    var queued = position;
                    queued.Lane = approach;
                    queued.Distance = graph.Lanes[approach].Length;
                    queued.TurningRight = true;
                    Positions.Add(graph.Lanes[approach].RoadIndex, queued);
                }
            }

            // Respect both lanes until the last bumper has left a baked sweep.
            if (valid && car.RouteIndex > 0 && car.Distance < position.HalfLength)
            {
                int previous = route[car.RouteIndex - 1].LaneId;
                if (graph.Crossover(previous).x >= 0)
                {
                    position.Changing = true;
                    Positions.Add(graph.Lanes[previous].RoadIndex, position);
                    return;
                }
            }
            // Project an imminent follower across the rear seam, including
            // a car already committed to this exit on a junction connector.
            if ((uint)next >= (uint)graph.Lanes.Length) return;
            int road = graph.Lanes[next].RoadIndex;
            if (graph.Roads[road].Type != RoadAuthoring.RoadType.Straight) return;
            position.Lane = next;
            position.Distance -= lane.Length;
            position.Changing |= graph.Crossover(next).x >= 0;
            Positions.Add(road, position);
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
                car.RedStopTime > 0f || Grants.Contains(trip.Id)) return;
            ref var graph = ref Graph.Value;
            if ((uint)car.LaneId >= (uint)graph.Lanes.Length || (uint)car.RouteIndex >= (uint)route.Length ||
                route[car.RouteIndex].LaneId != car.LaneId) return;
            var lane = graph.Lanes[car.LaneId];
            float margin = (size.Length > 0 ? size.Length : Settings.VehicleLength) * 0.5f + Settings.MinGap;
            // The nearest car across either seam can project half its body into
            // this tile, including an entrance spawn deferred to the end of the tick.
            float reach = (graph.FiveLane ? math.min(Settings.VehicleLength, RoadGraph.CityMaxLength) :
                Settings.VehicleLength) * 0.5f;
            if (car.Distance < margin + reach) return;
            if (graph.FiveLane)
            {
                if (change.TargetLane >= 0) TryPass(ref graph, trip.Id, car, size, route, margin, reach);
                return;
            }
            if (car.Speed < 1f || lane.Length - car.Distance < margin + math.max(reach, car.Speed * VehicleLaneChange.Duration)) return;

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

        void TryPass(ref RoadGraph graph, uint trip, in VehicleState car, in VehicleSize size,
            in DynamicBuffer<RouteLane> route, float margin, float reach)
        {
            int source = car.LaneId, target = graph.OtherLane(source);
            if (target < 0 || graph.IsPocket(source) || graph.IsPocket(target) || car.RouteIndex + 2 >= route.Length ||
                !(size.Length > 0f) || size.Width > 2.9f ||
                (car.RouteIndex > 0 && graph.Crossover(route[car.RouteIndex - 1].LaneId).x >= 0)) return;
            var lane = graph.Lanes[source];
            // Fit the entire sweep even if every leader brakes this tick.
            // The end mark must be reachable before the traffic seam cap.
            float required = VehicleLaneChange.SweepDistance(size.Length) + 0.25f;
            if (lane.Length - car.Distance < margin + reach + required) return;

            int next = route[car.RouteIndex + 1].LaneId;
            int junction = car.RouteIndex + (graph.OtherLane(next) >= 0 ? 2 : 1);
            if (junction + 1 >= route.Length || LaneChangePath.Turn(ref graph, route[junction].LaneId) != 2) return;

            int pocket = graph.Sibling(target);
            int fork = graph.Sibling(source);
            int exit = route[junction + 1].LaneId;
            bool avoidMerge = graph.Crossover(exit).x >= 0;
            float nearest = float.PositiveInfinity;
            float targetLead = float.PositiveInfinity;
            float horizon = 0f;
            bool blocked = false;
            foreach (var other in Positions.GetValuesForKey(lane.RoadIndex))
            {
                if (other.Changing && graph.Lanes[other.Lane].DirectionKey == lane.DirectionKey) return;
                float lead = other.Distance - car.Distance;
                float gap = math.abs(lead) - margin - other.HalfLength;
                if ((other.Lane == source || other.Lane == fork && graph.SharesEntry(fork, source, other.Distance - other.HalfLength))
                    && lead > 0f && lead < nearest)
                {
                    if (gap < required) return;
                    nearest = lead;
                    float closing = car.Speed - other.Speed;
                    blocked = other.Speed < 3f || other.TurningRight && closing > 0.5f && gap <= 3f * closing;
                }
                if (other.Lane != target && (other.Lane != pocket ||
                    !graph.SharesEntry(pocket, target, other.Distance - other.HalfLength))) continue;
                if (lead >= 0f && other.Speed < 3f) targetLead = math.min(targetLead, lead);
                float approach = lead >= 0f ? car.Speed - other.Speed : other.Speed - car.Speed;
                float clearance = lead >= 0f ? required : 0f;
                if (gap < clearance) return;
                if (approach <= 0f) continue;
                // Only a closing gap needs the time to pull out from rest.
                if (horizon == 0f)
                    horizon = math.max(VehicleLaneChange.Duration, 2f * required /
                        (car.Speed + math.sqrt(car.Speed * car.Speed + 2f * math.max(0.1f, Settings.Acceleration) * required)));
                if (gap < approach * horizon) return;
            }
            // Look across the next tile boundary before the queue leaves too
            // little run-up to steer. Do not choose a longer queue instead.
            if (junction == car.RouteIndex + 2)
            {
                int adjacent = graph.OtherLane(next);
                foreach (var other in Positions.GetValuesForKey(graph.Lanes[next].RoadIndex))
                {
                    if (other.Distance < 0f || other.Speed >= 3f) continue;
                    float lead = lane.Length - car.Distance + other.Distance;
                    if (other.Lane == adjacent) targetLead = math.min(targetLead, lead);
                    if (other.Lane == next && lead < nearest)
                    {
                        nearest = lead;
                        blocked = true;
                    }
                }
            }
            if ((!blocked && !avoidMerge) || targetLead < nearest + Settings.MinGap ||
                HasPickup(target) || (pocket >= 0 && HasPickup(pocket)) ||
                !LaneChangePath.Match(ref graph, route, car.RouteIndex, target)) return;
            // A pass that would immediately weave back into a stopped queue
            // holds both exit lanes. Stay put until there is room to return.
            if (!avoidMerge)
            {
                int beside = graph.OtherLane(exit);
                foreach (var other in Positions.GetValuesForKey(graph.Lanes[exit].RoadIndex))
                    if ((other.Lane == exit || other.Lane == beside) && other.Speed < 3f &&
                        other.Distance >= 0f && other.Distance - other.HalfLength < size.Length + Settings.MinGap + 1f)
                        return;
            }
            Proposals.Add(lane.RoadIndex, new Proposal { Trip = trip, Target = target });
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

        void Execute(in VehicleTrip trip, in VehicleState car, in VehicleSize size, ref VehicleLaneChange change)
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
            if (target >= 0) change = new VehicleLaneChange
            {
                TargetLane = target,
                Remaining = Graph.Value.FiveLane ? car.Distance + VehicleLaneChange.SweepDistance(size.Length) : VehicleLaneChange.Duration
            };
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
        if (!graph.IsCreated || (!graph.Value.FiveLane && graph.Value.LaneChanges.Length == 0)) return;
        state.Dependency = new Sweep { Graph = graph, Delta = SystemAPI.Time.DeltaTime }.ScheduleParallel(state.Dependency);
    }

    [BurstCompile]
    partial struct Sweep : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public float Delta;

        void Execute(ref VehicleLaneChange change, ref VehicleState car, ref DynamicBuffer<RouteLane> route,
            ref LocalTransform pose, in VehicleTrip trip, in VehicleSize size)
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
            VehiclePose.Sample(ref graph, car.LaneId, car.Distance, out var start, out pose.Rotation);
            VehiclePose.Sample(ref graph, change.TargetLane, car.Distance, out var end, out _);
            float t;
            if (graph.FiveLane)
            {
                float remaining = change.Remaining - car.Distance;
                t = math.saturate(1f - remaining / VehicleLaneChange.SweepDistance(size.Length));
                if (remaining <= 0f) change.Remaining = 0f;
            }
            else
            {
                change.Remaining = math.max(0, change.Remaining - Delta);
                t = 1f - change.Remaining / VehicleLaneChange.Duration;
            }
            float blend = math.smoothstep(0, 1, t);
            pose.Position = math.lerp(start, end, blend);
            if (graph.FiveLane && change.Active)
            {
                // Follow the sweep tangent, limiting corner swing near the
                // parked cars and the neighbouring left-turn queue.
                float3 lateral = end - start;
                float width = math.length(lateral);
                float room = 1.45f - 0.5f * size.Width + math.min(blend, 1f - blend) * width;
                float slope = math.min(6f * t * (1f - t) / VehicleLaneChange.SweepDistance(size.Length),
                    math.max(0f, 2f * room) / math.max(0.01f, size.Length * width));
                pose.Rotation = quaternion.LookRotationSafe(math.forward(pose.Rotation) + lateral * slope, math.up());
            }
            if (change.Active) return;
            LaneChangePath.Match(ref graph, route, car.RouteIndex, change.TargetLane, write: true);
            // Record the lateral edge in history without changing the original start.
            car.LaneId = change.TargetLane;
            route.Insert(++car.RouteIndex, new RouteLane { LaneId = car.LaneId });
            change = new VehicleLaneChange { TargetLane = graph.FiveLane ? -1 : 0 };
        }
    }
}
