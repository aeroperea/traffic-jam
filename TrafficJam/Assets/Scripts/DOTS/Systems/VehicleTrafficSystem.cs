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
    public const float LineEpsilon = 0.0001f;
    const float YellowAcceleration = 1.25f;
    const float ServiceBraking = 3.5f;

    // On 30 m junctions, this is where the rear clears the near walk
    // while the nose still leaves the far walk and opposing lanes free.
    const float LeftHold = 6.7f, CompactLength = 5.2f;
    static float HoldDistance(int turn, float length, float body) =>
        turn != 3 ? LeftHold : body > CompactLength ? 5.9f : 0.5f * length;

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
        public int EntityIndex;
        public float Distance, HalfLength, Speed;
    }

    enum ApproachPhase : byte { Approaching, AtLine, StoppedOnRed, Entering, Inside }

    struct Crossing
    {
        public uint TripId;
        public int VehicleIndex, ConnectorIndex, ConnectorLane, Approach, Exit, BeyondExit;
        // Speed is needed only before commitment. Reuse the same snapshot
        // slot for the residual obstruction behind a committed car.
        public float SpeedOrRear, Distance, Body, ToLine;
        public ApproachPhase Phase;
        public byte EntrySide, ExitSide;
        public RoadDirection From => (RoadDirection)EntrySide;
        public RoadDirection To => (RoadDirection)ExitSide;
        public byte Arms => TripId == 0 ? (byte)0 : (byte)((1 << EntrySide) | (1 << ExitSide));
        public bool Committed => Phase == ApproachPhase.Entering || Phase == ApproachPhase.Inside;
        public int Movement => Turn(From, To);
        public byte EntryArm => (byte)(1 << EntrySide);
        public bool Waiting;
        public float Overhang => Committed ? SpeedOrRear : 0f;
    }

    struct CrossingGrant
    {
        public int VehicleIndex, ConnectorIndex, Approach;
        public float Overhang;

        public CrossingGrant(in Crossing car)
        {
            VehicleIndex = car.VehicleIndex;
            ConnectorIndex = car.Waiting ? ~car.ConnectorIndex : car.ConnectorIndex;
            Approach = car.Approach;
            Overhang = car.Overhang;
        }
    }

    // Match JunctionSignal's two primary slots and seven inline extras.
    // A complemented connector means the
    // bumper may enter but the turn must stop short of the conflict point.
    struct JunctionDecision
    {
        CrossingGrant first, second;
        FixedList128Bytes<CrossingGrant> additional;
        byte count;

        public void Add(in Crossing car)
        {
            var grant = new CrossingGrant(car);
            if (count == 0) first = grant;
            else if (count == 1) second = grant;
            else additional.Add(grant);
            ++count;
        }

        CrossingGrant At(int i) => i == 0 ? first : i == 1 ? second : additional[i - 2];
        public bool AllowRedStop, NorthSouthGreen;
        public byte OccupiedArms, MergingArms, YellowArms, GreenArms;

        // Entity indices are unique within this snapshot even if a trip ID wraps.
        public bool Granted(int vehicle, int connector, out bool waiting)
        {
            for (int i = 0; i < count; ++i)
            {
                var grant = At(i);
                if (grant.VehicleIndex != vehicle) continue;
                waiting = grant.ConnectorIndex < 0;
                return (waiting ? ~grant.ConnectorIndex : grant.ConnectorIndex) == connector;
            }
            waiting = false;
            return false;
        }

        public float Overhang(int approach)
        {
            float rear = 0f;
            for (int i = 0; i < count; ++i)
            {
                var grant = At(i);
                if (grant.Approach == approach) rear = math.max(rear, grant.Overhang);
            }
            return rear;
        }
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
                state.Dependency = new ClearLimitsJob { SimulationTime = SystemAPI.Time.ElapsedTime }
                    .ScheduleParallel(state.Dependency);
            if (signalCount > 0)
                state.Dependency = new EmptySignalsJob { Settings = settings, DeltaTime = dt }
                    .ScheduleParallel(state.Dependency);
            return;
        }
        bool parallelLanes = graph.Value.FiveLane || graph.Value.LaneChanges.Length > 0;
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
            Crossings = crossings,
            Changes = changes, ParallelLanes = parallelLanes, SimulationTime = SystemAPI.Time.ElapsedTime
        };
        state.Dependency = small ? limits.Schedule(snapshot) : limits.ScheduleParallel(snapshot);
    }

    [BurstCompile, WithAll(typeof(VehicleTrip), typeof(VehicleSize), typeof(RouteLane))]
    partial struct ClearLimitsJob : IJobEntity
    {
        public double SimulationTime;

        void Execute(ref VehicleState car, ref VehicleMotionLimit limit)
        {
            limit = default;
            limit.Decision.Evaluated = true;
            limit.Decision.SimulationTime = SimulationTime;
            limit.Decision.Input = car;
            limit.Decision.Restrict(VehicleRestriction.NoRoadGraph, car.LaneId, 0f);
            car.RedStopTime = 0f;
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
            signal.ClearGrants();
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
            VehicleLaneChange change = default;
            bool changing = ParallelLanes && Changes.TryGetComponent(entity, out change) && change.Active;
            var occupant = new Occupant
            {
                TripId = trip.Id, EntityIndex = entity.Index, Distance = car.Distance, HalfLength = half,
                // A negative speed marks a reservation that cannot promise
                // discharge. Following still uses its actual speed magnitude.
                Speed = changing || car.RouteIndex + 1 >= route.Length ? -car.Speed : car.Speed
            };
            Lanes.Add(Bins.Key(car.LaneId, cell), occupant);
            occupant.Speed = -car.Speed;
            // Project onto the other rank only in the shared part of a fork.
            int sibling = graph.Sibling(car.LaneId);
            if (graph.SharesEntry(car.LaneId, sibling, car.Distance - half))
                Lanes.Add(Bins.Key(sibling, cell), occupant);
            if (graph.FiveLane)
            {
                int crossingLane = car.LaneId;
                int2 crossing = graph.Crossover(crossingLane);
                float progress = car.Distance;
                if (crossing.x < 0 && car.RouteIndex > 0 && car.Distance < half)
                {
                    crossingLane = route[car.RouteIndex - 1].LaneId;
                    crossing = graph.Crossover(crossingLane);
                    if (crossing.x >= 0) progress += graph.Lanes[crossingLane].Length;
                }
                if (crossing.x >= 0 && crossing.y >= 0)
                {
                    // During the sweep allow for corner swing and arc length.
                    // Once straight, measure the bumper back from the common exit.
                    bool aligned = graph.CrossoverAligned(crossingLane, progress);
                    float allowance = aligned ? graph.Lanes[crossingLane].Length - graph.Lanes[crossing.y].Length : 1f;
                    var rear = new Occupant
                    {
                        TripId = trip.Id,
                        EntityIndex = entity.Index,
                        Distance = math.max(0f, progress - half - allowance)
                    };
                    if (!aligned) Lanes.Add(Bins.Key(crossing.x, 0), rear);
                    Lanes.Add(Bins.Key(crossing.y, 0), rear);
                }
            }
            if (changing)
            {
                if ((uint)change.TargetLane < (uint)graph.Lanes.Length && change.TargetLane != car.LaneId)
                {
                    Lanes.Add(Bins.Key(change.TargetLane, cell), occupant);
                    int fork = graph.Sibling(change.TargetLane);
                    if (graph.FiveLane && fork >= 0) Lanes.Add(Bins.Key(fork, cell), occupant);
                }
            }
            if (Gather)
                Publish(ref graph, entity.Index, trip.Id, car, route, half, MinGap, changing, Crossings, Bins, default);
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
            TripId = trip, VehicleIndex = vehicle, ConnectorIndex = connector,
            Distance = phase == ApproachPhase.Inside ? fromLine : car.Distance,
            ConnectorLane = route[connector].LaneId,
            Body = 2f * half, ToLine = connector > index ? graph.Lanes[car.LaneId].Length - car.Distance - half : 0f,
            Approach = connector > 0 ? route[connector - 1].LaneId : -1,
            Exit = connector + 1 < route.Length ? route[connector + 1].LaneId : -1,
            BeyondExit = connector + 2 < route.Length ? route[connector + 2].LaneId : -1,
            EntrySide = (byte)from, ExitSide = (byte)to,
            SpeedOrRear = phase == ApproachPhase.Inside ? math.max(0f, half + minGap - fromLine) :
                phase == ApproachPhase.Entering ? 0f : car.Speed,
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
            if (Graph.Value.FiveLane)
            {
                ResolveCity(ref signal);
                return;
            }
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
            signal.ClearGrants();
            if (first.TripId != 0) signal.Grant(first.TripId, first.Arms, false);
            if (second.TripId != 0) signal.Grant(second.TripId, second.Arms, false);
            signal.RightOnRedTripId = redTurn ? first.TripId : 0;
            // A newly arrived walker can request priority next tick. Once a bumper
            // is past the line, keep that particular crosswalk closed until clear.
            var decision = new JunctionDecision
            {
                OccupiedArms = signal.OccupiedArms,
                AllowRedStop = allowRed, NorthSouthGreen = signal.NorthSouth == LightState.Green
            };
            if (first.TripId != 0) decision.Add(first);
            if (second.TripId != 0) decision.Add(second);
            Decisions.TryAdd(signal.RoadIndex, decision);
        }

        // At most three queue heads per side. Work only on this signal's
        // snapshot, never on the complete fleet. Committed cars always stay.
        void ResolveCity(ref JunctionSignal signal)
        {
            FixedList512Bytes<Crossing> active = default, candidates = default;
            uint redTurn = 0;
            RoadDirection redFrom = default;
            foreach (var observed in Crossings.GetValuesForKey(signal.RoadIndex))
            {
                if (!observed.Committed) continue;
                var car = observed;
                if (car.TripId == signal.RightOnRedTripId)
                {
                    redTurn = car.TripId;
                    redFrom = car.From;
                }
                car.Waiting = signal.IsWaitingTurn(car.TripId);
                // The first 6.75 m of the left path are straight. A temporary
                // gap when the opposing exit was full must not confer priority
                // until this car actually starts its turn. Recheck before
                // bending, leaving a tick of clearance at the yield point.
                if (car.Movement == 1 && (car.Phase == ApproachPhase.Entering ||
                    car.Distance < LeftHold - 0.1f)) car.Waiting = true;
                Insert(ref active, car);
            }
            var previousPhase = signal.Phase;
            // Committed bumpers already travel with the active set across
            // phases. Extending green at zero remaining time would display
            // green but refuse every new approach, even on parallel lanes.
            signal.Advance(DeltaTime, Settings, false, active.Length != 0);
            // A cross-street right still clearing from the previous cycle
            // precludes protection. Use normal permissive priority instead.
            if (redTurn == 0 && previousPhase != signal.Phase && (previousPhase == SignalPhase.AllRedToNorthSouth ||
                previousPhase == SignalPhase.AllRedToEastWest))
            {
                // Only a real queue head with receiving space can call an
                // advance. Use the existing per-junction snapshot once per phase.
                byte calls = 0;
                bool queued = false;
                foreach (var head in Crossings.GetValuesForKey(signal.RoadIndex))
                {
                    if (head.Committed || head.Movement != 1 || head.ToLine > 6f ||
                        !signal.Allows(head.From) || (signal.OccupiedArms & head.Arms) != 0) continue;
                    if (CheckHeads && !IsFirst(Lanes, Bins, head.Approach,
                        Graph.Value.Lanes[head.Approach].Length, head.Distance, head.TripId)) continue;
                    if (ExitBlock(head) != ThroughHold.None) continue;
                    calls |= head.EntryArm;
                    queued |= HasLeftQueue(head);
                }
                if (!queued) calls = 0;
                signal.LeftArms = calls;
                if (calls != 0) signal.LeftRemaining = JunctionSignal.ProtectedLeftSeconds;
            }
            // On its own green the same committed turn now has ordinary
            // priority. Keep its path in active, including all merge checks.
            if (redTurn != 0 && signal.Allows(redFrom)) redTurn = 0;
            bool open = signal.Remaining > 0f &&
                (signal.NorthSouth == LightState.Green || signal.EastWest == LightState.Green);
            // Do not initiate a stopped right on the last tick of the
            // cross street's green. Leave time for the bumper to enter.
            bool allowRed = open && Settings.AllowRightOnRed && signal.Remaining > 0.25f;
            byte yellow = signal.NorthSouth == LightState.Yellow ? JunctionSignal.NorthSouthArms :
                signal.EastWest == LightState.Yellow ? JunctionSignal.EastWestArms : (byte)0;
            byte protectedArms = signal.ProtectedArms;
            int turnEntryBlocks = (signal.OccupiedArms & ~signal.TurnEntryClear) |
                (signal.RequestedArms & signal.OpenArms);
            if ((open || yellow != 0 || signal.LeftArms != 0) && active.Length < JunctionSignal.MaxGrants)
            {
                foreach (var observed in Crossings.GetValuesForKey(signal.RoadIndex))
                {
                    if (observed.Committed || (signal.LeftArms != 0 ?
                        observed.Movement != 1 || !signal.ProtectedLeft(observed.From) :
                        open ? !signal.Allows(observed.From) :
                        (yellow & observed.EntryArm) == 0 ||
                        !CanReachYellow(observed, signal, signal.Phase != previousPhase))) continue;
                    if (CheckHeads && !IsFirst(Lanes, Bins, observed.Approach,
                        Graph.Value.Lanes[observed.Approach].Length, observed.Distance, observed.TripId)) continue;
                    var car = observed;
                    // Keep a safe permission until the bumper moves over the
                    // line. A distant arrival should never take a ready gap.
                    if (car.Phase != ApproachPhase.Approaching && signal.HasGrant(car.TripId)) car.ToLine = -1f;
                    Insert(ref candidates, car);
                }
                for (int i = 0; i < candidates.Length; ++i)
                {
                    var car = candidates[i];
                    // Consider every left a yield first. Decide whether to
                    // finish it only after admitting the opposing through cars.
                    car.Waiting = car.Movement == 1 || (car.Movement == 3 && (protectedArms & car.Arms) != 0);
                    ThroughHold hold;
                    if (active.Length >= JunctionSignal.MaxGrants) hold = ThroughHold.Capacity;
                    else if (car.Movement == 2 ? ThroughWalkBlocked(car, signal, protectedArms) :
                        (turnEntryBlocks & car.EntryArm) != 0)
                        hold = ThroughHold.Crossing;
                    else
                    {
                        hold = JoinBlock(car, signal, ref active, out float reserved, out int shared);
                        if (redTurn != 0 && hold == ThroughHold.CrossTraffic) hold = ThroughHold.RedTurn;
                        if (hold == ThroughHold.None) hold = ExitBlock(car, reserved, shared);
                    }
                    if (hold == ThroughHold.None) active.Add(car);
                    else if (car.Movement == 1) signal.RecordLeftHold(car.From, hold);
                    else if (car.Movement == 2 || car.Movement == 3)
                        signal.RecordHold(car.From, IsInner(car.Approach), hold);
                }
                if (active.Length == 0 && allowRed)
                {
                    var right = Pick(signal, default, onRed: true);
                    if (right.TripId != 0)
                    {
                        active.Add(right);
                        redTurn = right.TripId;
                    }
                }
            }

            // Gap out once the lead has had time to stage and there is
            // nobody else in the pocket. The next tick opens regular green.
            if (signal.LeftArms != 0 && signal.LeftRemaining <= 2f && candidates.Length == 0)
                signal.LeftRemaining = 0f;
            var decision = new JunctionDecision
            {
                OccupiedArms = signal.OccupiedArms, AllowRedStop = allowRed, YellowArms = yellow,
                GreenArms = !open ? (byte)0 : signal.NorthSouth == LightState.Green ?
                    JunctionSignal.NorthSouthArms : JunctionSignal.EastWestArms,
                NorthSouthGreen = signal.NorthSouth == LightState.Green
            };
            byte through = 0, paired = 0;
            signal.ClearGrants();
            for (int i = 0; i < active.Length; ++i)
            {
                var car = active[i];
                // An admitted turn owns its entry and has space downstream.
                // It may finish on a later phase once its actual conflict clears.
                if (car.Waiting && ExitWalkClear(car, signal, protectedArms, ref active) &&
                    (car.Movement != 1 || CanFinishLeft(car, ref active)))
                    car.Waiting = false;
                // Holding a crossing behind a car can strand a walker on
                // the very arm that vehicle is waiting to turn across.
                float clearAfter = car.Movement == 3 && car.Body > CompactLength ? 9f :
                    HoldDistance(car.Movement, Graph.Value.Lanes[car.ConnectorLane].Length, car.Body);
                bool cleared = car.Phase == ApproachPhase.Inside && car.Distance >= clearAfter - 0.01f;
                byte arms = car.Waiting ? car.EntryArm : car.Arms;
                if (cleared) arms &= (byte)~car.EntryArm;
                signal.Grant(car.TripId, arms, car.Waiting, cleared);
                if (car.Movement == 2)
                {
                    paired |= (byte)(through & car.EntryArm);
                    through |= car.EntryArm;
                    if (Graph.Value.Crossover(car.Exit).x >= 0) decision.MergingArms |= car.EntryArm;
                }
                decision.Add(car);
            }
            // A lone through grant cannot weave with another through car.
            decision.MergingArms &= paired;
            signal.RightOnRedTripId = redTurn;
            Decisions.TryAdd(signal.RoadIndex, decision);
        }

        bool HasLeftQueue(in Crossing head)
        {
            // Read only the nearby bins in this pocket. The sign bit
            // marks lateral projections even when the vehicle is stopped.
            int followers = 0;
            float back = math.max(0f, head.Distance - 18f);
            int end = Bins.Cell(head.Distance);
            for (int cell = Bins.Cell(back); cell <= end; ++cell)
                foreach (var other in Lanes.GetValuesForKey(Bins.Key(head.Approach, cell)))
                    if (other.TripId != head.TripId && other.Distance >= back && other.Distance < head.Distance &&
                        other.HalfLength > 0f && math.asint(other.Speed) >= 0 && other.Speed < 2f &&
                        ++followers == 2) return true;
            return false;
        }

        bool CanReachYellow(in Crossing car, in JunctionSignal signal, bool onset)
        {
            // Decide once at the green-to-amber transition, including a
            // rolling queue head whose conflict has just cleared. A driver
            // who chose to brake must not change their mind later in amber.
            float speed = car.SpeedOrRear;
            float seconds = signal.Remaining;
            if (speed <= 0.25f || !onset && !signal.HasGrant(car.TripId)) return false;
            // Service braking, not the emergency clamp, determines whether
            // a rolling driver can reasonably stop at this distance.
            float service = math.clamp(Settings.Braking, 0.01f, ServiceBraking);
            if (onset && car.ToLine > speed * (0.65f + 0.5f * speed / service)) return false;
            float t = seconds - DeltaTime;
            if (t <= 0f) return false;
            float cap = car.Movement == 2 ? Settings.CruiseSpeed :
                math.min(Settings.CruiseSpeed, RoadGraph.TurnSpeed(car.Movement));
            float acceleration = Settings.Acceleration * YellowAcceleration;
            float ramp = math.clamp((cap - speed) / math.max(acceleration, 0.01f), 0f, t);
            float reach = math.min(speed, cap) * t + acceleration * ramp * (t - 0.5f * ramp);
            return car.ToLine <= reach;
        }

        static void Insert(ref FixedList512Bytes<Crossing> cars, in Crossing car)
        {
            int i = cars.Length;
            cars.Add(car);
            while (i > 0)
            {
                var other = cars[i - 1];
                bool left = car.Movement == 1, otherLeft = other.Movement == 1;
                if (left != otherLeft ? left : car.ToLine != other.ToLine ?
                    car.ToLine > other.ToLine : car.TripId >= other.TripId) break;
                cars[i] = other;
                --i;
            }
            cars[i] = car;
        }

        bool ThroughWalkBlocked(in Crossing car, in JunctionSignal signal, byte protectedArms)
        {
            int conflict = protectedArms & car.Arms;
            if (conflict == 0) return false;
            // Only clear a trailing pedestrian. Never race someone toward
            // the lane, override a new WALK request or infer missing geometry.
            int adjacent = Graph.Value.OtherLane(car.Approach);
            if (adjacent < 0 || (signal.RequestedArms & signal.OpenArms & conflict) != 0) return true;
            bool inner = car.Approach > adjacent;
            int entry = inner ? signal.InnerEntryClear : signal.CurbEntryClear;
            int exit = inner ? signal.InnerClear : signal.CurbClear;
            int clear = (entry & car.EntryArm) | (exit & (1 << car.ExitSide));
            return (conflict & ~clear) != 0;
        }

        bool ExitWalkClear(in Crossing car, in JunctionSignal signal, byte protectedArms,
            ref FixedList512Bytes<Crossing> active)
        {
            int exit = 1 << car.ExitSide;
            if ((protectedArms & exit) == 0) return true;
            // New WALK requests take priority even if the first pedestrian
            // has already passed this lane.
            if ((signal.RequestedArms & signal.OpenArms & exit) != 0) return false;
            if (car.Movement == 1) return (signal.InnerClear & exit) != 0;
            if ((signal.CurbClear & exit) != 0) return true;

            // From rest, 13.5 m of bend plus 3.3 m of rear overhang takes
            // at most 3.85 s at 3.5 m/s² up to 5.5 m/s. Releasing at the
            // start of the bend needs 4.5 s, near the yield point 3.5 s.
            int gap = car.Distance < 5.8f ? signal.CurbLongGap : signal.CurbGap;
            if ((gap & exit) == 0 || car.Phase != ApproachPhase.Inside ||
                Settings.Acceleration < 3.5f || Settings.CruiseSpeed < 5.5f || Settings.Braking < 5f ||
                car.Body > RoadGraph.CityMaxLength || DeltaTime > 0.125f) return false;
            ref var graph = ref Graph.Value;
            ref var bend = ref graph.Lanes[car.ConnectorLane];
            if (bend.SpeedLimitKph < 20 || bend.Length > 13.5f || (uint)car.Exit >= graph.Lanes.Length ||
                graph.Lanes[car.Exit].SpeedLimitKph < 20 || graph.Lanes[car.Exit].Length < 20f) return false;
            // Leave enough runout to maintain turn speed until the rear is clear.
            float room = car.Body + Settings.MinGap + 3.1f;
            int2 sweep = graph.Crossover(car.Exit);
            if (RearBlocks(car.Exit, 0f, room) || (sweep.x >= 0 &&
                (RearBlocks(sweep.x, 0f, room + 1f) || RearBlocks(sweep.y, 0f, room + 1f)))) return false;
            for (int i = 0; i < active.Length; ++i)
                if (active[i].TripId != car.TripId && (active[i].ConnectorLane == car.ConnectorLane ||
                    (sweep.x >= 0 && active[i].To == car.To && !active[i].Waiting))) return false;
            return true;
        }

        bool SeparateTurns(in Crossing left, in Crossing right)
        {
            ref var graph = ref Graph.Value;
            if (right.Movement != 3 || right.To != left.To) return false;
            // On a short block the next left pocket starts on the inner
            // lane and diverges toward the median, away from the right.
            int inner = BaseLane(ref graph, left.Exit);
            return graph.OtherLane(right.Exit) == inner && right.Exit < inner;
        }

        bool CanFinishLeft(in Crossing left, ref FixedList512Bytes<Crossing> active)
        {
            for (int i = 0; i < active.Length; ++i)
            {
                var car = active[i];
                if (car.EntrySide != (left.EntrySide ^ 2) || car.Movement == 1 || SeparateTurns(left, car)) continue;
                // The 30 m city's left arc starts 8.25 m before centre
                // and only advances from there. Once the through rear is
                // 4 m beyond that point even the longest car's half diagonal
                // (3.53 m) cannot reach it, including a stopped opponent.
                if (car.Movement == 2 && car.Phase == ApproachPhase.Inside &&
                    left.Body <= RoadGraph.CityMaxLength && car.Distance - 0.5f * car.Body >= 27.25f &&
                    math.abs(Graph.Value.Lanes[car.ConnectorLane].Length - 30f) < 0.01f) continue;
                return false;
            }
            // An opposing right may have cleared the box but still occupy
            // the curb lane of our planned crossover. Recheck its rear.
            int2 pair = Graph.Value.Crossover(left.Exit);
            float room = left.Body + Settings.MinGap + 1f;
            return pair.x < 0 || (!RearBlocks(pair.x, 0f, room) && !RearBlocks(pair.y, 0f, room));
        }

        bool IsInner(int id) => id > Graph.Value.OtherLane(id);

        bool DistantApproach(in Crossing car)
        {
            // Bound how far the oncoming nose can travel even at full
            // acceleration. Using cruise speed from rest makes this gap
            // impossible on a 30 m tile. Entry is still interlocked until
            // the left actually clears, including if the driver slows.
            const float gap = 2.4f;
            float speed = math.max(0f, car.SpeedOrRear);
            float cap = math.max(speed, Settings.CruiseSpeed);
            float acceleration = math.max(0.01f, Settings.Acceleration);
            float ramp = math.min(gap, (cap - speed) / acceleration);
            float reach = speed * gap + acceleration * ramp * (gap - 0.5f * ramp);
            return car.ToLine > reach + speed * DeltaTime;
        }

        bool ClearOfThrough(in Crossing other, in Crossing through)
        {
            if (other.To == through.To || !other.Committed) return false;
            // A curb right stays in its own corner. This includes a right
            // already committed on red. Admission on red still requires a stop
            // and an empty set of grants.
            if (other.Movement == 3 && other.From != through.From) return true;
            if (other.Phase != ApproachPhase.Inside || other.Waiting || other.To == through.From ||
                other.Body > RoadGraph.CityMaxLength) return false;
            // In the 30 m city, a perpendicular exit ends at least 8.5 m
            // from the outer through centreline (11.75 m for the inner).
            // Remaining arc bounds lateral displacement. Keep 5 m for the
            // longest car's half diagonal (3.53), through half width (1.225)
            // and a margin even if the exiting car were to stop immediately.
            ref var lane = ref Graph.Value.Lanes[other.ConnectorLane];
            return lane.Length - other.Distance <= (IsInner(through.Approach) ? 6.75f : 3.5f);
        }

        ThroughHold JoinBlock(in Crossing car, in JunctionSignal signal,
            ref FixedList512Bytes<Crossing> active, out float reserved, out int shared)
        {
            ref var graph = ref Graph.Value;
            reserved = 0f;
            shared = -1;
            for (int i = 0; i < active.Length; ++i)
            {
                var other = active[i];
                if (other.TripId == car.TripId) return ThroughHold.SharedQueue;
                // A committed curb turn on the cross street stays in its
                // own corner, outside the median-to-inner left arc. This
                // does not admit a new red turn or waive a shared exit.
                if ((car.Movement == 1 && other.Movement == 3 ||
                     car.Movement == 3 && other.Movement == 1) &&
                    ((car.EntrySide ^ other.EntrySide) & 1) != 0 &&
                    car.To != other.To && car.Exit != other.Exit && car.Approach != other.Approach)
                    continue;
                // On the city grid, right turns at different corners are
                // disjoint. A through leader leaving the same curb lane
                // only needs to clear the corner (8.5 m radius plus the
                // turning vehicle's half diagonal and a safety allowance).
                if (car.Movement == 3)
                {
                    if (other.Movement == 3 && other.From != car.From) continue;
                    if (other.Movement == 2 && other.From != car.From && other.To != car.To) continue;
                    if (other.Movement == 2 && other.Approach == car.Approach &&
                        other.Phase == ApproachPhase.Inside && other.Distance - other.Body * 0.5f >= 12.5f) continue;
                }
                if (car.Movement == 2 && other.Movement == 3 && SeparateTurns(car, other)) continue;
                if (car.Movement == 3 && other.Movement == 2 && SeparateTurns(other, car)) continue;
                if (car.Movement == 2 && ClearOfThrough(other, car)) continue;
                if (car.EntrySide == other.EntrySide && car.Movement == 2 && other.Movement == 2)
                {
                    // Both paths are straight until the exit. Once the leader
                    // enters, let the parallel car start. LimitJob builds the
                    // stagger before either car reaches the weave.
                    int2 current = graph.Crossover(car.Exit), previous = graph.Crossover(other.Exit);
                    int start = current.x >= 0 ? current.x : BaseLane(ref graph, car.Exit);
                    int ahead = previous.x >= 0 ? previous.x : BaseLane(ref graph, other.Exit);
                    if (car.Approach == other.Approach)
                    {
                        if (car.ConnectorLane != other.ConnectorLane || start != ahead)
                            return ThroughHold.FollowingMerge;
                    }
                    else
                    {
                        if (start < 0 || graph.OtherLane(start) != ahead ||
                            graph.OtherLane(car.Approach) != other.Approach)
                            return ThroughHold.AdjacentMerge;
                        if (current.x < 0 && previous.x < 0) continue;
                        if (!other.Committed) return ThroughHold.AdjacentMerge;
                    }
                    if (previous.x >= 0) shared = other.Exit;
                    reserved += other.Body + Settings.MinGap;
                    continue;
                }
                if (other.Approach == car.Approach)
                {
                    if (other.ConnectorLane != car.ConnectorLane) return ThroughHold.PreviousTurn;
                    if (car.Movement == 3 || car.Movement == 1)
                    {
                        int2 lead = graph.Crossover(other.Exit), follow = graph.Crossover(car.Exit);
                        if ((lead.x >= 0 ? lead.x : BaseLane(ref graph, other.Exit)) !=
                            (follow.x >= 0 ? follow.x : BaseLane(ref graph, car.Exit)))
                            return ThroughHold.FollowingMerge;
                        if (lead.x >= 0) shared = other.Exit;
                    }
                    else if (other.Exit != car.Exit || graph.Crossover(car.Exit).x >= 0) return ThroughHold.FollowingMerge;
                    // Keep one waiting space and let a second driver follow
                    // when the first has passed the yield point.
                    if (other.Waiting || other.Phase != ApproachPhase.Inside ||
                        other.Distance < HoldDistance(car.Movement, graph.Lanes[car.ConnectorLane].Length, other.Body))
                        return ThroughHold.PreviousTurn;
                    reserved += other.Body + Settings.MinGap;
                    continue;
                }
                if (other.EntrySide == car.EntrySide)
                {
                    if (!Compatible(other, car)) return ThroughHold.AdjacentMerge;
                    continue;
                }
                if ((other.EntrySide ^ 2) != car.EntrySide || other.Exit == car.Exit) return ThroughHold.CrossTraffic;
                if (other.To == car.To)
                {
                    int2 merge = graph.Crossover(car.Exit), previous = graph.Crossover(other.Exit);
                    if (merge.x >= 0 || previous.x >= 0)
                    {
                        // The inner left can stage alongside the priority
                        // curb right, but may not start its sweep yet. Keep
                        // space for both vehicles on the outbound road.
                        // A right may also be the one merging into the inner
                        // lane. Stage the left until the right's rear clears.
                        if (!(car.Movement == 1 && car.Waiting && other.Movement == 3 ||
                              other.Movement == 1 && other.Waiting && car.Movement == 3))
                            return ThroughHold.AdjacentMerge;
                        reserved += other.Body + Settings.MinGap + 1f;
                        if (previous.x >= 0) shared = other.Exit;
                    }
                }
                // An opposing right may use the curb lane while a left is
                // completing into the inner lane. Neither may weave on exit.
                // A driver already at the yield point can use a real gap.
                if (car.Movement == 2 && other.Movement == 1 && other.Waiting &&
                    other.Phase == ApproachPhase.Inside && other.Distance >= LeftHold - 0.1f &&
                    DistantApproach(car) &&
                    ExitWalkClear(other, signal, signal.ProtectedArms, ref active) && CanFinishLeft(other, ref active))
                    return ThroughHold.OpposingLeft;
                if (other.Movement == 1 && !other.Waiting && car.Movement != 1 && !SeparateTurns(other, car))
                    return ThroughHold.OpposingLeft;
            }
            return ThroughHold.None;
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
                        car.Distance, car.TripId)) && ExitBlock(car) == ThroughHold.None)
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

        bool RearBlocks(int lane, float offset, float required, bool flowing = false)
        {
            // The baker records the longest vehicle, so even a truck in
            // a later bin cannot project its rear into the reserved space.
            float reach = required + 0.5f * Settings.VehicleLength - offset;
            if (reach < 0f) return false;
            int end = Bins.Cell(math.min(reach, Graph.Value.Lanes[lane].Length));
            for (int cell = 0; cell <= end; ++cell)
                foreach (var other in Lanes.GetValuesForKey(Bins.Key(lane, cell)))
                {
                    float rear = offset + other.Distance - other.HalfLength;
                    if (rear > required) continue;
                    // A leader rolling away from the far side isn't a parked
                    // obstruction. Count only the first second under immediate
                    // hard braking, never a free-speed projection. Do not borrow
                    // space from a queue, an overhang or a lateral reservation.
                    if (!flowing || rear <= 0f || other.Speed < 2f || other.HalfLength <= 0f) return true;
                    float brake = math.max(0.01f, Settings.Braking);
                    float t = math.min(1f, other.Speed / brake);
                    if (rear + t * (other.Speed - 0.5f * brake * t) <= required) return true;
                }
            return false;
        }

        ThroughHold MergeBlock(int lane, float required, bool flowing)
        {
            ref var graph = ref Graph.Value;
            if ((uint)lane >= (uint)graph.Lanes.Length) return ThroughHold.ExitSpace;
            // Reserve the group and its sweep even if every leader stops.
            // Bumpers on the next tile are measured from this exit's start.
            ref var segment = ref graph.Lanes[lane];
            required += 1f;
            if (segment.Length < required || RearBlocks(lane, 0f, required, flowing)) return ThroughHold.MergeGap;
            if (segment.Length - Settings.VehicleLength * 0.5f > required) return ThroughHold.None;
            for (int i = 0; i < segment.SuccessorCount; ++i)
            {
                int next = graph.Successors[segment.FirstSuccessor + i];
                if ((uint)next >= (uint)graph.Lanes.Length || RearBlocks(next, segment.Length, required))
                    return ThroughHold.FarBumper;
            }
            return ThroughHold.None;
        }

        ThroughHold ExitBlock(in Crossing car, float reserved = 0f, int shared = -1)
        {
            ref var graph = ref Graph.Value;
            if ((uint)car.Exit >= (uint)graph.Lanes.Length || Junction(ref graph, car.Exit) ||
                car.BeyondExit < -1 || car.BeyondExit >= graph.Lanes.Length) return ThroughHold.ExitSpace;
            if (graph.FiveLane)
            {
                int2 crossing = graph.Crossover(shared >= 0 ? shared : car.Exit);
                float room = car.Body + Settings.MinGap + reserved;
                if (crossing.x >= 0)
                {
                    // A weaving leader still needs BOTH lanes. A straight
                    // follower adds its body and gap only to its own lane.
                    // Keep all prior reservations, including the sweep margin.
                    bool follows = shared >= 0 && car.Movement == 2;
                    bool discharging = car.Movement == 2 && graph.Lanes[car.ConnectorLane].Length >= 29.9f;
                    var block = MergeBlock(crossing.x, follows && car.Exit == crossing.y ? reserved : room, discharging);
                    if (block == ThroughHold.None)
                        block = MergeBlock(crossing.y, follows && car.Exit == crossing.x ? reserved : room, discharging);
                    if (block != ThroughHold.None) return block;
                }
            }
            // The entire car must fit beyond the connector while leaving a safe gap.
            // A long truck's rear can still occupy the first outbound tile from the second.
            float required = car.Body + Settings.MinGap + reserved;
            bool flowing = graph.FiveLane && car.Movement == 2 && shared < 0 &&
                graph.Crossover(car.Exit).x < 0 && !graph.IsPocket(car.Exit) &&
                graph.Lanes[car.ConnectorLane].Length >= 29.9f;
            if (RearBlocks(car.Exit, 0f, required, flowing)) return ThroughHold.ExitSpace;

            float length = graph.Lanes[car.Exit].Length;
            if (car.BeyondExit < 0) return length >= required ? ThroughHold.None : ThroughHold.ExitSpace;
            if (Junction(ref graph, car.BeyondExit))
            {
                // Treat the next stop line as closed. Its leader may be taking a
                // different turn and still have a trailer on our outbound lane.
                if (length < required) return ThroughHold.ExitSpace;
                int nextRoad = graph.Lanes[car.BeyondExit].RoadIndex;
                foreach (var other in Crossings.GetValuesForKey(nextRoad))
                    if (other.Approach == car.Exit && length - other.Overhang <= car.Body + reserved)
                        return ThroughHold.BeyondExit;
                return ThroughHold.None;
            }
            return length + graph.Lanes[car.BeyondExit].Length >= required &&
                !RearBlocks(car.BeyondExit, length, required) ? ThroughHold.None : ThroughHold.BeyondExit;
        }
    }

    [BurstCompile]
    partial struct LimitJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, Occupant> Lanes;
        public LaneBins Bins;
        [ReadOnly] public NativeParallelHashMap<int, JunctionDecision> Decisions;
        [ReadOnly] public NativeParallelMultiHashMap<int, Crossing> Crossings;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public bool ParallelLanes;
        public TrafficSettings Settings;
        public float DeltaTime;
        public double SimulationTime;

        void Execute(Entity entity, in VehicleTrip trip, ref VehicleState car, in VehicleSize size, in DynamicBuffer<RouteLane> route,
            ref VehicleMotionLimit limit)
        {
            limit = default;
            ref var trace = ref limit.Decision;
            trace.Evaluated = true;
            trace.SimulationTime = SimulationTime;
            trace.Input = car;
            float stopped = car.RedStopTime;
            car.RedStopTime = 0f;
            if (trip.Status != TripStatus.Driving) return;
            ref var graph = ref Graph.Value;
            if (!CurrentLaneValid(ref graph, car, route))
            {
                trace.Restrict(VehicleRestriction.InvalidRoute, car.LaneId, 0f);
                return;
            }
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
            float leaderSpeed = 0f;

            // Measure every obstacle from our centre, even across a lane boundary.
            float offset = -car.Distance;
            if (ParallelLanes && Changes.TryGetComponent(entity, out var change) && change.Active)
            {
                // No longitudinal seam until the lateral sweep is complete.
                float reach = graph.FiveLane ? math.min(Settings.VehicleLength, RoadGraph.CityMaxLength) : Settings.VehicleLength;
                maxAdvance = current.Length - car.Distance - gap - reach * 0.5f;
                if ((uint)change.TargetLane >= (uint)graph.Lanes.Length)
                {
                    trace.Restrict(VehicleRestriction.InvalidLaneChangeTarget, change.TargetLane, 0f);
                    return;
                }
                trace.Restrict(VehicleRestriction.LaneChangeSeam, car.LaneId, maxAdvance);
                maxAdvance = LeaderLimit(change.TargetLane, graph.Lanes[change.TargetLane].Length,
                    offset, gap, trip.Id, car.Distance, maxAdvance, ref leaderSpeed, ref trace);
            }
            for (int i = car.RouteIndex; i < route.Length && offset <= horizon; ++i)
            {
                int lane = route[i].LaneId;
                if ((uint)lane >= (uint)graph.Lanes.Length) break;
                ref var segment = ref graph.Lanes[lane];
                if (graph.Roads[segment.RoadIndex].Type == RoadAuthoring.RoadType.Intersection &&
                    (i > car.RouteIndex || graph.FiveLane))
                {
                    Decisions.TryGetValue(segment.RoadIndex, out var decision);
                    bool granted = decision.Granted(entity.Index, i, out bool waiting);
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
                    if (i > car.RouteIndex && (trip.Id == 0 || !granted))
                    {
                        maxAdvance = offset - half - decision.Overhang(route[i - 1].LaneId);
                        trace.Restrict(VehicleRestriction.JunctionEntry, lane, maxAdvance, approach: route[i - 1].LaneId);
                        // Let a short-lived conflict clear while rolling up
                        // to a green. Keep the stop line as the hard limit.
                        if (decision.GreenArms != 0 &&
                            DirectionByteCodec.TryUnpack(segment.DirectionKey, out _, out var approach) &&
                            (decision.GreenArms & (1 << (int)approach)) != 0)
                            brake = math.min(brake, ServiceBraking);
                        break;
                    }
                    if (graph.FiveLane && DirectionByteCodec.TryUnpack(segment.DirectionKey, out var exit, out var entry))
                    {
                        int turn = Turn(entry, exit);
                        if (granted && !waiting && (decision.YellowArms & (1 << (int)entry)) != 0)
                            limit.AccelerationOverride = Settings.Acceleration * YellowAcceleration;
                        if (turn == 2 && (decision.MergingArms & (1 << (int)entry)) != 0 && i + 1 < route.Length)
                        {
                            bool merging = graph.Crossover(route[i + 1].LaneId).x >= 0;
                            foreach (var other in Crossings.GetValuesForKey(segment.RoadIndex))
                            {
                                if (!other.Committed || other.From != entry || other.To != exit ||
                                    other.ConnectorLane == lane) continue;
                                float lead = other.Phase == ApproachPhase.Inside ? other.Distance :
                                    -other.ToLine - 0.5f * other.Body;
                                float ahead = offset + lead;
                                if (ahead < 0f || ahead == 0f && other.TripId > trip.Id) continue;
                                if (merging || graph.Crossover(other.Exit).x >= 0)
                                {
                                    // Keep the last 12 m for establishing the
                                    // full bumper gap before the exit seam.
                                    float follow = lead - other.Body * 0.5f - gap - 1f;
                                    float room = offset + math.max(segment.Length - 12f, follow);
                                    if (room < maxAdvance)
                                        trace.Restrict(VehicleRestriction.JunctionMerge, lane, room, other.VehicleIndex, other.TripId);
                                    maxAdvance = math.min(maxAdvance, room);
                                }
                            }
                        }
                        else if (turn != 2)
                        {
                            // Slow into the bend, not to a stop at the line. For a
                            // yielding turn limit the centre along the baked arc.
                            float cornerSpeed = RoadGraph.TurnSpeed(turn);
                            float allowed = cornerSpeed * cornerSpeed + 2f * brake * math.max(0f, offset);
                            if (allowed < target * target) target = math.sqrt(allowed);
                            if (granted && waiting)
                            {
                                maxAdvance = offset + HoldDistance(turn, segment.Length, 2f * half);
                                trace.Restrict(VehicleRestriction.TurningYield, lane, maxAdvance);
                                // Approach an occupied crosswalk under gentle
                                // braking, retaining the same hard yield point.
                                if (turn == 3 && maxAdvance < 10f)
                                    target = math.min(target, math.sqrt(3f * math.max(0f, maxAdvance)));
                            }
                        }
                    }
                }
                // Follow both swept lanes before reaching the seam too. A
                // leader may brake just as it leaves the straight connector.
                int2 swept = graph.Crossover(lane);
                if (swept.x >= 0)
                {
                    float finish = graph.CrossoverFinish(lane);
                    bool aligned = i == car.RouteIndex && car.Distance >= finish;
                    if (!aligned)
                    {
                        // Bound only the source-lane search. A bumper beyond the
                        // shared pavement cannot constrain the diverging path.
                        float sharedEnd = finish - RoadGraph.CrossoverClearTail;
                        float search = math.min(maxAdvance, offset + sharedEnd - (gap + 1f));
                        float sourceLimit = LeaderLimit(swept.x, segment.Length, offset, gap + 1f,
                            trip.Id, car.Distance, search, ref leaderSpeed, ref trace);
                        if (sourceLimit < search) maxAdvance = sourceLimit;
                    }
                    float extra = aligned ? segment.Length - graph.Lanes[swept.y].Length : 0f;
                    maxAdvance = LeaderLimit(swept.y, segment.Length, offset + extra, aligned ? gap : gap + 1f,
                        trip.Id, car.Distance, maxAdvance, ref leaderSpeed, ref trace);
                }
                maxAdvance = LeaderLimit(lane, segment.Length, offset, gap, trip.Id, car.Distance, maxAdvance, ref leaderSpeed, ref trace);
                if (maxAdvance < float.PositiveInfinity) break;
                offset += segment.Length;
            }
            limit.MaxAdvance = math.max(0, maxAdvance);
            float safeSpeedSquared = 2f * brake * limit.MaxAdvance;
            // A moving leader is not a wall. Use half its stopping distance
            // for the cruise target only. Keep the present bumper gap as a
            // hard limit even if the leader stops instantly. Do not borrow
            // space from a junction, sweep or mandatory stop.
            if (graph.FiveLane && leaderSpeed > 0f && limit.MaxAdvance > 0f &&
                !Junction(ref graph, car.LaneId) &&
                graph.Crossover(car.LaneId).x < 0)
            {
                float toLine = math.max(0f, current.Length - car.Distance - half);
                safeSpeedSquared += math.min(0.5f * leaderSpeed * leaderSpeed,
                    2f * brake * math.max(0f, toLine - limit.MaxAdvance));
            }
            limit.TargetSpeed = safeSpeedSquared < target * target ? math.sqrt(safeSpeedSquared) : target;
            trace.LeaderSpeed = leaderSpeed;
            trace.Braking = brake;
            trace.UnconstrainedTargetSpeed = target;
        }

        float LeaderLimit(int lane, float length, float offset, float gap, uint trip, float distance, float maxAdvance,
            ref float leaderSpeed, ref VehicleDecision trace)
        {
            int lastBin = Bins.Cell(length);
            for (int cell = math.min(lastBin, Bins.Cell(-offset)); cell <= lastBin; ++cell)
            {
                foreach (var other in Lanes.GetValuesForKey(Bins.Key(lane, cell)))
                {
                    float ahead = offset + other.Distance;
                    // Skip our own snapshot on repeated lanes. A recycled ID alone
                    // should not make a distinct leader disappear from the queue.
                    if (ahead < 0 || other.TripId == trip && other.Distance == distance) continue;
                    float room = ahead - gap - other.HalfLength;
                    if (room < maxAdvance)
                    {
                        maxAdvance = room;
                        leaderSpeed = math.abs(other.Speed);
                        trace.Restrict(VehicleRestriction.Leader, lane, room, other.EntityIndex, other.TripId);
                    }
                    else if (room == maxAdvance) leaderSpeed = math.min(leaderSpeed, math.abs(other.Speed));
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
