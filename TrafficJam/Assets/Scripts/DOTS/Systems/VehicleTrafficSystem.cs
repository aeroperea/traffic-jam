using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleRoutingSystem))]
public partial struct VehicleTrafficSystem : ISystem
{
    const float RequiredRedStop = 0.75f;
    const float StopLineTolerance = 0.05f;
    const float LineEpsilon = 0.0001f;

    // A normal 20 m tile needs one lookup. Split long lanes to avoid each
    // follower scanning its entire queue. Bound empty probes on sparse roads.
    const float BinLength = 32f;
    const int MaxBin = 127;

    // Adjacent lanes have consecutive keys. An odd stride keeps successive bins
    // distinct in power-of-two hash tables even when the lane count is a power of two.
    readonly struct LaneBins
    {
        readonly int stride, last;

        public LaneBins(int lanes)
        {
            stride = lanes | 1;
            // On exceptionally large graphs, merge the tail bins instead of
            // truncating lane IDs or letting lane + bin * stride overflow.
            last = math.min(MaxBin, int.MaxValue / stride - 1);
        }

        public int Cell(float distance) => (int)math.clamp(distance / BinLength, 0f, last);
        public int Key(int lane, int cell) => lane + cell * stride;
    }

    struct Occupant
    {
        public uint TripId;
        public float Distance, HalfLength;
    }

    enum ApproachPhase : byte { Approaching, AtLine, StoppedOnRed, Entering, Inside }

    struct Crossing
    {
        public uint TripId;
        public int VehicleIndex, ConnectorIndex, Approach, Exit, BeyondExit;
        // Applicants need their full body length on the far side. Committed cars
        // report only the remaining rear obstruction on their original approach.
        public float Clearance, Distance;
        public ApproachPhase Phase;
        public byte EntrySide, ExitSide;
        public RoadDirection From => (RoadDirection)EntrySide;
        public RoadDirection To => (RoadDirection)ExitSide;
        public byte Arms => TripId == 0 ? (byte)0 : (byte)((1 << EntrySide) | (1 << ExitSide));
        public bool Committed => Phase == ApproachPhase.Entering || Phase == ApproachPhase.Inside;
        public float Overhang => Committed ? Clearance : 0f;
    }

    struct CrossingGrant
    {
        public int VehicleIndex, ConnectorIndex, Approach;
        public float Overhang;

        public CrossingGrant(in Crossing car)
        {
            VehicleIndex = car.VehicleIndex;
            ConnectorIndex = car.ConnectorIndex;
            Approach = car.Approach;
            Overhang = car.Overhang;
        }
    }

    // One immutable decision per road. A vehicle can wait on red even when
    // neither grant is free, without scanning all signals or writing shared state.
    struct JunctionDecision
    {
        public CrossingGrant First, Second;
        public bool AllowRedStop, NorthSouthGreen;
        public byte OccupiedArms;

        // Entity indices are unique within this snapshot even if a trip ID wraps.
        public bool Granted(int vehicle, int connector) =>
            (First.VehicleIndex == vehicle && First.ConnectorIndex == connector) ||
            (Second.VehicleIndex == vehicle && Second.ConnectorIndex == connector);

        public float Overhang(int approach) => math.max(
            First.Approach == approach ? First.Overhang : 0f,
            Second.Approach == approach ? Second.Overhang : 0f);
    }

    EntityQuery vehicles, junctions;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<TrafficSettings>();
        state.RequireForUpdate<RoadNetwork>();
        vehicles = SystemAPI.QueryBuilder().WithAll<VehicleTrip, VehicleState, VehicleSize, RouteLane>().Build();
        junctions = SystemAPI.QueryBuilder().WithAll<JunctionSignal>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        var settings = SystemAPI.GetSingleton<TrafficSettings>();
        int capacity = vehicles.CalculateEntityCountWithoutFiltering();
        var allocator = state.WorldUpdateAllocator;
        int signalCount = junctions.CalculateEntityCountWithoutFiltering();
        float dt = SystemAPI.Time.DeltaTime;
        if (capacity == 0 || !graph.IsCreated)
        {
            // A network component can survive its blob during a live rebake.
            if (capacity != 0)
                state.Dependency = new ClearLimitsJob().ScheduleParallel(state.Dependency);
            if (signalCount > 0)
                state.Dependency = new EmptySignalsJob { Settings = settings, DeltaTime = dt }
                    .ScheduleParallel(state.Dependency);
            return;
        }
        bool parallelLanes = graph.Value.LaneChanges.Length > 0;
        var changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true);
        var bins = new LaneBins(graph.Value.Lanes.Length);
        // A crossover's trailing end may still occupy two lanes when the front
        // has reached a fork and is already visible to both approach queues.
        int copies = 1 + (parallelLanes ? 1 : 0) + (graph.Value.TurnBranches.Length != 0 ? 1 : 0)
            + (graph.Value.FiveLane ? 2 : 0);
        var lanes = new NativeParallelMultiHashMap<int, Occupant>(copies * capacity, allocator);
        var decisions = new NativeParallelHashMap<int, JunctionDecision>(math.max(1, signalCount), allocator);
        var crossings = new NativeParallelMultiHashMap<int, Crossing>(signalCount > 0 ? capacity : 1, allocator);

        // A small fleet can span several nearly empty archetypes. Publish its
        // crossings with the occupancy snapshot and check the few applicants later.
        bool small = capacity <= 64;
        var occupancy = new OccupancyJob
        {
            Graph = graph, FallbackLength = settings.VehicleLength, Changes = changes,
            ParallelLanes = parallelLanes, Lanes = lanes.AsParallelWriter(), Bins = bins,
            Gather = small && signalCount > 0, MinGap = settings.MinGap, Crossings = crossings.AsParallelWriter()
        };
        var snapshot = small ? occupancy.Schedule(state.Dependency) : occupancy.ScheduleParallel(state.Dependency);

        if (signalCount > 0)
        {
            // Filter queues across vehicle chunks. The controllers for an entire city
            // can share one chunk, so doing this inside Resolve serializes long queues.
            if (!small)
            {
                snapshot = new ObserveJob
                {
                    Graph = graph, FallbackLength = settings.VehicleLength, MinGap = settings.MinGap,
                    Changes = changes, ParallelLanes = parallelLanes,
                    Lanes = lanes, Bins = bins, Crossings = crossings.AsParallelWriter()
                }.ScheduleParallel(snapshot);
            }

            var signals = new ResolveJob
            {
                Graph = graph, Settings = settings, DeltaTime = dt, Lanes = lanes, Bins = bins, CheckHeads = small,
                Crossings = crossings, Decisions = decisions.AsParallelWriter()
            };
            snapshot = junctions.CalculateChunkCountWithoutFiltering() == 1
                ? signals.Schedule(snapshot) : signals.ScheduleParallel(snapshot);
        }

        var limits = new LimitJob
        {
            Graph = graph, Settings = settings, DeltaTime = dt, Lanes = lanes, Bins = bins, Decisions = decisions,
            Changes = changes, ParallelLanes = parallelLanes
        };
        state.Dependency = small ? limits.Schedule(snapshot) : limits.ScheduleParallel(snapshot);
    }

    [BurstCompile, WithAll(typeof(VehicleTrip), typeof(VehicleSize), typeof(RouteLane))]
    partial struct ClearLimitsJob : IJobEntity
    {
        void Execute(ref VehicleState car, ref VehicleMotionLimit limit)
        {
            car.RedStopTime = 0f;
            limit = default;
        }
    }

    [BurstCompile]
    partial struct EmptySignalsJob : IJobEntity
    {
        public TrafficSettings Settings;
        public float DeltaTime;

        void Execute(ref JunctionSignal signal)
        {
            signal.Advance(DeltaTime, Settings, false, false);
            signal.OccupantTripId = signal.SecondTripId = signal.RightOnRedTripId = 0;
        }
    }

    // A live rebake can invalidate an in-flight route before progress retires it.
    static bool CurrentLaneValid(ref RoadGraph graph, in VehicleState car, in DynamicBuffer<RouteLane> route)
        => (uint)car.LaneId < (uint)graph.Lanes.Length && (uint)car.RouteIndex < (uint)route.Length
            && route[car.RouteIndex].LaneId == car.LaneId;

    static bool Junction(ref RoadGraph graph, int lane)
        => (uint)lane < (uint)graph.Lanes.Length &&
            graph.Roads[graph.Lanes[lane].RoadIndex].Type == RoadAuthoring.RoadType.Intersection;

    static float HalfLength(VehicleSize size, float fallback)
        => 0.5f * (size.Length > 0 ? size.Length : fallback);

    static bool NearStopLine(float toLine) => toLine >= -LineEpsilon && toLine <= StopLineTolerance;

    // Directions are boundary sides in clockwise order. North to West is a right turn.
    static int Turn(RoadDirection from, RoadDirection to) => ((int)to - (int)from + 4) % 4;

    [BurstCompile]
    partial struct OccupancyJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public float FallbackLength, MinGap;
        public bool ParallelLanes, Gather;
        public LaneBins Bins;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public NativeParallelMultiHashMap<int, Occupant>.ParallelWriter Lanes;
        public NativeParallelMultiHashMap<int, Crossing>.ParallelWriter Crossings;

        void Execute(Entity entity, in VehicleTrip trip, in VehicleState car, in VehicleSize size, in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving) return;
            ref var graph = ref Graph.Value;
            if (!CurrentLaneValid(ref graph, car, route)) return;
            float half = HalfLength(size, FallbackLength);
            // A live rebake can shorten a lane before progress consumes the seam.
            float length = graph.Lanes[car.LaneId].Length;
            int cell = Bins.Cell(math.min(car.Distance, length));
            var occupant = new Occupant { TripId = trip.Id, Distance = car.Distance, HalfLength = half };
            Lanes.Add(Bins.Key(car.LaneId, cell), occupant);
            // Keep both queues occupied until the rear clears the taper. On a
            // short block with two opposing pockets only the final 6 m split.
            int sibling = graph.Sibling(car.LaneId);
            if (sibling >= 0 && car.Distance - half < length - (graph.FiveLane ? 6f : 10f))
                Lanes.Add(Bins.Key(sibling, cell), occupant);
            if (graph.FiveLane)
            {
                int2 crossing = graph.Crossover(car.LaneId);
                if (crossing.x < 0 && car.RouteIndex > 0 && car.Distance < half)
                    crossing = graph.Crossover(route[car.RouteIndex - 1].LaneId);
                if (crossing.x >= 0 && crossing.y >= 0)
                {
                    Reserve(crossing.x, trip.Id);
                    Reserve(crossing.y, trip.Id);
                }
            }
            bool changing = false;
            if (ParallelLanes && Changes.TryGetComponent(entity, out var change) && change.Active)
            {
                changing = true;
                if ((uint)change.TargetLane < (uint)graph.Lanes.Length && change.TargetLane != car.LaneId)
                    Lanes.Add(Bins.Key(change.TargetLane, cell), occupant);
            }
            if (Gather)
                Publish(ref graph, entity.Index, trip.Id, car, route, half, MinGap, changing, Crossings, Bins, default);
        }

        void Reserve(int lane, uint trip)
        {
            // Present an obstacle at the start of each swept lane even when
            // there would appear to be room behind the shifting vehicle.
            float end = Graph.Value.Lanes[lane].Length;
            Lanes.Add(Bins.Key(lane, Bins.Cell(end)), new Occupant
            {
                TripId = trip, Distance = end, HalfLength = end
            });
        }
    }

    [BurstCompile]
    partial struct ObserveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Occupant> Lanes;
        public LaneBins Bins;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public NativeParallelMultiHashMap<int, Crossing>.ParallelWriter Crossings;
        public float FallbackLength, MinGap;
        public bool ParallelLanes;

        void Execute(Entity entity, in VehicleTrip trip, in VehicleState car, in VehicleSize size, in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving) return;
            ref var graph = ref Graph.Value;
            if (!CurrentLaneValid(ref graph, car, route)) return;
            float half = HalfLength(size, FallbackLength);
            bool changing = ParallelLanes && Changes.TryGetComponent(entity, out var change) && change.Active;
            Publish(ref graph, entity.Index, trip.Id, car, route, half, MinGap, changing, Crossings, Bins, Lanes);
        }
    }

    static void Publish(ref RoadGraph graph, int vehicle, uint trip, in VehicleState car, in DynamicBuffer<RouteLane> route,
        float half, float minGap, bool changing, NativeParallelMultiHashMap<int, Crossing>.ParallelWriter crossings,
        LaneBins bins, in NativeParallelMultiHashMap<int, Occupant> snapshot)
    {
        // Identify the same movement while approaching, on the connector and
        // while the rear still projects into it. Keep its direction after turning.
        int index = car.RouteIndex;
        int connector;
        if (Junction(ref graph, car.LaneId)) connector = index;
        else if (index > 0 && car.Distance < half && Junction(ref graph, route[index - 1].LaneId))
            connector = index - 1;
        else if (index + 2 < route.Length && Junction(ref graph, route[index + 1].LaneId))
            connector = index + 1;
        else return;

        var phase = ApproachPhase.Inside;
        if (connector > index)
        {
            float length = graph.Lanes[car.LaneId].Length;
            float toLine = length - car.Distance - half;
            if (toLine < -LineEpsilon) phase = ApproachPhase.Entering;
            else
            {
                // Only the head of a queue can apply. Committed cars bypass this test.
                if (changing) return;
                if (snapshot.IsCreated && !IsFirst(snapshot, bins, car.LaneId, length, car.Distance, trip)) return;
                phase = !NearStopLine(toLine) ? ApproachPhase.Approaching :
                    car.Speed == 0f && car.RedStopTime >= RequiredRedStop
                        ? ApproachPhase.StoppedOnRed : ApproachPhase.AtLine;
            }
        }
        ref var lane = ref graph.Lanes[route[connector].LaneId];
        if (!DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from)) return;
        float fromLine = connector < index ? lane.Length + car.Distance : car.Distance;
        crossings.Add(lane.RoadIndex, new Crossing
        {
            TripId = trip, VehicleIndex = vehicle, ConnectorIndex = connector, Distance = car.Distance,
            Approach = connector > 0 ? route[connector - 1].LaneId : -1,
            Exit = connector + 1 < route.Length ? route[connector + 1].LaneId : -1,
            BeyondExit = connector + 2 < route.Length ? route[connector + 2].LaneId : -1,
            EntrySide = (byte)from, ExitSide = (byte)to,
            Clearance = phase == ApproachPhase.Inside ? math.max(0f, half + minGap - fromLine) :
                phase == ApproachPhase.Entering ? 0f : 2f * half,
            Phase = phase
        });
    }

    static bool IsFirst(in NativeParallelMultiHashMap<int, Occupant> lanes, LaneBins bins,
        int lane, float length, float distance, uint trip)
    {
        int end = bins.Cell(length);
        for (int cell = math.min(end, bins.Cell(distance)); cell <= end; ++cell)
            foreach (var other in lanes.GetValuesForKey(bins.Key(lane, cell)))
                if (other.Distance > distance || (other.Distance == distance && other.TripId < trip))
                    return false;
        return true;
    }

    [BurstCompile]
    partial struct ResolveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Occupant> Lanes;
        public LaneBins Bins;
        public bool CheckHeads;
        [ReadOnly] public NativeParallelMultiHashMap<int, Crossing> Crossings;
        public NativeParallelHashMap<int, JunctionDecision>.ParallelWriter Decisions;
        public TrafficSettings Settings;
        public float DeltaTime;

        void Execute(ref JunctionSignal signal)
        {
            Crossing first = default, second = default;
            bool entering = false;
            foreach (var car in Crossings.GetValuesForKey(signal.RoadIndex))
            {
                if (!car.Committed) continue;
                entering |= car.Phase == ApproachPhase.Entering;
                if (first.TripId == 0 || car.TripId < first.TripId)
                {
                    second = first;
                    first = car;
                }
                else second = car;
            }

            signal.Advance(DeltaTime, Settings, entering, first.TripId != 0);
            // A green extended for a bumper already over the line is for clearance only.
            bool open = signal.Remaining > 0f &&
                (signal.NorthSouth == LightState.Green || signal.EastWest == LightState.Green);
            bool allowRed = open && Settings.AllowRightOnRed;
            // A committed turn keeps its exclusive grant even if the signal
            // changes or right-on-red is disabled before its rear clears.
            bool redTurn = first.TripId != 0 && first.TripId == signal.RightOnRedTripId;
            if (open && !redTurn)
            {
                if (first.TripId == 0) first = Pick(signal, default);
                if (first.TripId != 0 && second.TripId == 0 &&
                    (Graph.Value.FiveLane || StraightOrRight(first) || Graph.Value.Sibling(first.Approach) >= 0))
                    second = Pick(signal, first);
                if (first.TripId == 0 && allowRed)
                {
                    first = Pick(signal, default, onRed: true);
                    redTurn = first.TripId != 0;
                }
            }
            signal.OccupantTripId = first.TripId;
            signal.SecondTripId = second.TripId;
            signal.RightOnRedTripId = redTurn ? first.TripId : 0;
            // A newly arrived walker can request priority next tick. Once a bumper
            // is past the line, keep that particular crosswalk closed until clear.
            signal.VehicleArms = (byte)(first.Arms | second.Arms);
            Decisions.TryAdd(signal.RoadIndex, new JunctionDecision
            {
                First = new CrossingGrant(first), Second = new CrossingGrant(second),
                OccupiedArms = signal.OccupiedArms,
                AllowRedStop = allowRed, NorthSouthGreen = signal.NorthSouth == LightState.Green
            });
        }

        Crossing Pick(in JunctionSignal signal, in Crossing first, bool onRed = false)
        {
            // Hash traversal order depends on worker scheduling. Retain safe grants,
            // then resolve ties by trip ID so the oldest waiting trip wins.
            Crossing best = default;
            foreach (var car in Crossings.GetValuesForKey(signal.RoadIndex))
            {
                if (car.Committed || signal.Allows(car.From) == onRed ||
                    (signal.ProtectedArms & car.Arms) != 0) continue;
                // A grant may need several ticks to cover the last centimetres
                // from rest. Recheck priority and the exit until the bumper enters.
                if (onRed && (car.Phase == ApproachPhase.Approaching || Turn(car.From, car.To) != 3 ||
                    (car.Phase != ApproachPhase.StoppedOnRed && car.TripId != signal.RightOnRedTripId))) continue;
                if (first.TripId != 0 && !Compatible(first, car)) continue;
                bool retained = signal.HasGrant(car.TripId);
                bool keepBest = signal.HasGrant(best.TripId);
                if ((best.TripId == 0 || (retained != keepBest ? retained : car.TripId < best.TripId)) &&
                    (!CheckHeads || IsFirst(Lanes, Bins, car.Approach, Graph.Value.Lanes[car.Approach].Length,
                        car.Distance, car.TripId)) && ExitFree(car))
                    best = car;
            }
            return best;
        }

        // A pocket shares its inner lane's entry. At a T the inner lane can
        // itself be turn-only, with no sibling and no shared entry.
        static int BaseLane(ref RoadGraph graph, int lane)
        {
            int sibling = graph.Sibling(lane);
            return sibling >= 0 && graph.IsPocket(lane) ? sibling : lane;
        }

        bool Compatible(in Crossing first, in Crossing car)
        {
            if (first.TripId == car.TripId || first.Approach == car.Approach || first.Exit == car.Exit) return false;
            ref var graph = ref Graph.Value;
            if (first.From != car.From)
                return first.To != car.To && ((int)first.From + 2) % 4 == (int)car.From &&
                    StraightOrRight(first) && StraightOrRight(car);

            if (first.Approach < 0 || car.Approach < 0) return false;
            bool split = graph.Sibling(first.Approach) == car.Approach;
            if (!graph.FiveLane) return split && first.To != car.To;
            bool parallel = graph.OtherLane(BaseLane(ref graph, first.Approach)) == BaseLane(ref graph, car.Approach);
            if (first.To != car.To) return split || parallel;

            // Two straight movements may share a heading but need independent
            // pavement on BOTH sides. A crossover has no independent neighbour.
            return parallel && Turn(first.From, first.To) == 2 && first.Exit >= 0 && car.Exit >= 0 &&
                graph.OtherLane(BaseLane(ref graph, first.Exit)) == BaseLane(ref graph, car.Exit);
        }

        static bool StraightOrRight(in Crossing car)
        {
            int turn = Turn(car.From, car.To);
            return turn == 2 || turn == 3;
        }

        bool RearBlocks(int lane, float offset, float required)
        {
            int end = Bins.Cell(Graph.Value.Lanes[lane].Length);
            for (int cell = 0; cell <= end; ++cell)
                foreach (var other in Lanes.GetValuesForKey(Bins.Key(lane, cell)))
                    if (offset + other.Distance - other.HalfLength <= required) return true;
            return false;
        }

        bool SweptLaneEmpty(int lane)
        {
            ref var graph = ref Graph.Value;
            if ((uint)lane >= (uint)graph.Lanes.Length || RearBlocks(lane, 0f, float.PositiveInfinity)) return false;
            // A leader may already be on a downstream straight or either arm
            // of its fork, but still project its rear into the swept lane.
            ref var segment = ref graph.Lanes[lane];
            for (int i = 0; i < segment.SuccessorCount; ++i)
            {
                int next = graph.Successors[segment.FirstSuccessor + i];
                if ((uint)next >= (uint)graph.Lanes.Length || RearBlocks(next, 0f, 0f)) return false;
            }
            return true;
        }

        bool ExitFree(in Crossing car)
        {
            ref var graph = ref Graph.Value;
            if ((uint)car.Exit >= (uint)graph.Lanes.Length || Junction(ref graph, car.Exit) ||
                car.BeyondExit < -1 || car.BeyondExit >= graph.Lanes.Length) return false;
            if (graph.FiveLane)
            {
                int2 crossing = graph.Crossover(car.Exit);
                if (crossing.x >= 0 && (!SweptLaneEmpty(crossing.x) || !SweptLaneEmpty(crossing.y))) return false;
            }
            // The entire car must fit beyond the connector while leaving a safe gap.
            // A long truck's rear can still occupy the first outbound tile from the second.
            float required = car.Clearance + Settings.MinGap;
            if (RearBlocks(car.Exit, 0f, required)) return false;

            float length = graph.Lanes[car.Exit].Length;
            if (car.BeyondExit < 0) return length >= required;
            if (Junction(ref graph, car.BeyondExit))
            {
                // Treat the next stop line as closed. Its leader may be taking a
                // different turn and still have a trailer on our outbound lane.
                if (length < required) return false;
                int nextRoad = graph.Lanes[car.BeyondExit].RoadIndex;
                foreach (var other in Crossings.GetValuesForKey(nextRoad))
                    if (other.Approach == car.Exit && length - other.Overhang <= car.Clearance)
                        return false;
                return true;
            }
            return length + graph.Lanes[car.BeyondExit].Length >= required &&
                !RearBlocks(car.BeyondExit, length, required);
        }
    }

    [BurstCompile]
    partial struct LimitJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Occupant> Lanes;
        public LaneBins Bins;
        [ReadOnly] public NativeParallelHashMap<int, JunctionDecision> Decisions;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public bool ParallelLanes;
        public TrafficSettings Settings;
        public float DeltaTime;

        void Execute(Entity entity, in VehicleTrip trip, ref VehicleState car, in VehicleSize size, in DynamicBuffer<RouteLane> route,
            ref VehicleMotionLimit limit)
        {
            limit = default;
            float stopped = car.RedStopTime;
            car.RedStopTime = 0f;
            if (trip.Status != TripStatus.Driving) return;
            ref var graph = ref Graph.Value;
            if (!CurrentLaneValid(ref graph, car, route)) return;
            ref var current = ref graph.Lanes[car.LaneId];
            ushort speedLimit = current.SpeedLimitKph != 0 ? current.SpeedLimitKph :
                graph.Roads[current.RoadIndex].SpeedLimitKph;
            float target = math.min(Settings.CruiseSpeed, speedLimit / 3.6f);
            float half = HalfLength(size, Settings.VehicleLength);
            float gap = half + Settings.MinGap;
            float brake = math.max(0.01f, Settings.Braking);
            float speed = math.max(car.Speed, Settings.CruiseSpeed);
            float horizon = speed * DeltaTime + speed * speed / (2f * brake) + gap + Settings.VehicleLength * 0.5f;
            float maxAdvance = float.PositiveInfinity;

            // Measure every obstacle from our centre, even across a lane boundary.
            float offset = -car.Distance;
            if (ParallelLanes && Changes.TryGetComponent(entity, out var change) && change.Active)
            {
                // No longitudinal seam until the lateral sweep is complete.
                maxAdvance = current.Length - car.Distance - gap - Settings.VehicleLength * 0.5f;
                if ((uint)change.TargetLane >= (uint)graph.Lanes.Length) return;
                maxAdvance = LeaderLimit(change.TargetLane, graph.Lanes[change.TargetLane].Length,
                    offset, gap, trip.Id, car.Distance, maxAdvance);
            }
            for (int i = car.RouteIndex; i < route.Length && offset <= horizon; ++i)
            {
                int lane = route[i].LaneId;
                if ((uint)lane >= (uint)graph.Lanes.Length) break;
                ref var segment = ref graph.Lanes[lane];
                if (i > car.RouteIndex && graph.Roads[segment.RoadIndex].Type == RoadAuthoring.RoadType.Intersection)
                {
                    Decisions.TryGetValue(segment.RoadIndex, out var decision);
                    if (decision.AllowRedStop && i == car.RouteIndex + 1 && car.Speed == 0f &&
                        NearStopLine(offset - half) &&
                        DirectionByteCodec.TryUnpack(segment.DirectionKey, out var to, out var from) &&
                        Turn(from, to) == 3)
                    {
                        bool ns = from == RoadDirection.North || from == RoadDirection.South;
                        if (ns != decision.NorthSouthGreen &&
                            (decision.OccupiedArms & ((1 << (int)from) | (1 << (int)to))) == 0)
                            car.RedStopTime = math.min(RequiredRedStop, stopped + DeltaTime);
                    }
                    // A loop can revisit the same junction. Grant only this occurrence.
                    if (trip.Id == 0 || !decision.Granted(entity.Index, i))
                    {
                        maxAdvance = offset - half - decision.Overhang(route[i - 1].LaneId);
                        break;
                    }
                }
                maxAdvance = LeaderLimit(lane, segment.Length, offset, gap, trip.Id, car.Distance, maxAdvance);
                if (maxAdvance < float.PositiveInfinity) break;
                offset += segment.Length;
            }
            limit.MaxAdvance = math.max(0, maxAdvance);
            float safeSpeedSquared = 2f * brake * limit.MaxAdvance;
            limit.TargetSpeed = safeSpeedSquared < target * target ? math.sqrt(safeSpeedSquared) : target;
        }

        float LeaderLimit(int lane, float length, float offset, float gap, uint trip, float distance, float maxAdvance)
        {
            int lastBin = Bins.Cell(length);
            for (int cell = math.min(lastBin, Bins.Cell(-offset)); cell <= lastBin; ++cell)
            {
                foreach (var other in Lanes.GetValuesForKey(Bins.Key(lane, cell)))
                {
                    float ahead = offset + other.Distance;
                    // Skip our own snapshot on repeated lanes. A recycled ID alone
                    // should not make a distinct leader disappear from the queue.
                    if (ahead >= 0 && (other.TripId != trip || other.Distance != distance))
                        maxAdvance = math.min(maxAdvance, ahead - gap - other.HalfLength);
                }
                // The baker records the longest vehicle in the fleet. A truck
                // in the next bin can still project its rear into this bin.
                float nextRear = offset + (cell + 1) * BinLength - Settings.VehicleLength * 0.5f;
                if (nextRear - gap >= maxAdvance) break;
            }
            return maxAdvance;
        }
    }
}
