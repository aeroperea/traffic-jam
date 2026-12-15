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

    static int Bin(float distance) => (int)math.clamp(distance / BinLength, 0f, MaxBin);

    struct Occupant
    {
        public uint TripId;
        public float Distance, HalfLength;
    }

    enum ApproachPhase : byte { Approaching, AtLine, StoppedOnRed, Entering, Inside }

    struct Crossing
    {
        public uint TripId;
        public int ConnectorIndex, Approach, Exit, BeyondExit;
        public float Distance, HalfLength, Overhang;
        public ApproachPhase Phase;
        public byte EntrySide, ExitSide;
        public RoadDirection From => (RoadDirection)EntrySide;
        public RoadDirection To => (RoadDirection)ExitSide;
        public bool Committed => Phase == ApproachPhase.Entering || Phase == ApproachPhase.Inside;
    }

    struct CrossingGrant
    {
        public uint TripId;
        public int ConnectorIndex, Approach;
        public float Overhang;

        public CrossingGrant(in Crossing car)
        {
            TripId = car.TripId;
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

        public bool Granted(uint trip, int connector) =>
            trip != 0 && ((First.TripId == trip && First.ConnectorIndex == connector) ||
                          (Second.TripId == trip && Second.ConnectorIndex == connector));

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
        int capacity = math.max(1, vehicles.CalculateEntityCountWithoutFiltering());
        var allocator = state.WorldUpdateAllocator;
        int signalCount = junctions.CalculateEntityCountWithoutFiltering();
        bool parallelLanes = graph.IsCreated && graph.Value.LaneChanges.Length > 0;
        var changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true);
        var lanes = new NativeParallelMultiHashMap<int2, Occupant>(parallelLanes ? 2 * capacity : capacity, allocator);
        var crossings = new NativeParallelMultiHashMap<int, Crossing>(signalCount > 0 ? capacity : 1, allocator);
        var decisions = new NativeParallelHashMap<int, JunctionDecision>(math.max(1, signalCount), allocator);
        float dt = SystemAPI.Time.DeltaTime;

        var snapshot = new ObserveJob
        {
            Graph = graph, FallbackLength = settings.VehicleLength, MinGap = settings.MinGap,
            HasSignals = signalCount > 0, Changes = changes, ParallelLanes = parallelLanes,
            Lanes = lanes.AsParallelWriter(), Crossings = crossings.AsParallelWriter()
        }.ScheduleParallel(state.Dependency);

        // Each signal owns its road index. No junction waits on another junction's decisions.
        var signals = new ResolveJob
        {
            Graph = graph, Settings = settings, DeltaTime = dt, Lanes = lanes,
            Crossings = crossings, Decisions = decisions.AsParallelWriter()
        }.ScheduleParallel(snapshot);

        state.Dependency = new LimitJob
        {
            Graph = graph, Settings = settings, DeltaTime = dt, Lanes = lanes, Decisions = decisions,
            Changes = changes, ParallelLanes = parallelLanes
        }.ScheduleParallel(signals);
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
    partial struct ObserveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public float FallbackLength, MinGap;
        public bool HasSignals, ParallelLanes;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        public NativeParallelMultiHashMap<int2, Occupant>.ParallelWriter Lanes;
        public NativeParallelMultiHashMap<int, Crossing>.ParallelWriter Crossings;

        void Execute(Entity entity, in VehicleTrip trip, in VehicleState car, in VehicleSize size, in DynamicBuffer<RouteLane> route)
        {
            if (trip.Status != TripStatus.Driving) return;
            ref var graph = ref Graph.Value;
            if (!CurrentLaneValid(ref graph, car, route)) return;
            float half = HalfLength(size, FallbackLength);
            // A live rebake can shorten a lane before progress consumes the seam.
            float length = graph.Lanes[car.LaneId].Length;
            int cell = Bin(math.min(car.Distance, length));
            var occupant = new Occupant { TripId = trip.Id, Distance = car.Distance, HalfLength = half };
            Lanes.Add(new int2(car.LaneId, cell), occupant);
            if (ParallelLanes && Changes.TryGetComponent(entity, out var change) && change.Active)
            {
                Lanes.Add(new int2(change.TargetLane, cell), occupant);
                return;
            }
            if (!HasSignals) return;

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

            var lane = graph.Lanes[route[connector].LaneId];
            if (!DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from)) return;
            // Tolerate roundoff at an exact stop.
            float toLine = length - car.Distance - half;
            var phase = ApproachPhase.Approaching;
            if (connector <= index) phase = ApproachPhase.Inside;
            else if (toLine < -LineEpsilon) phase = ApproachPhase.Entering;
            else if (NearStopLine(toLine))
                phase = car.Speed == 0f && car.RedStopTime >= RequiredRedStop
                    ? ApproachPhase.StoppedOnRed : ApproachPhase.AtLine;
            float fromLine = connector < index ? lane.Length + car.Distance : car.Distance;
            Crossings.Add(lane.RoadIndex, new Crossing
            {
                TripId = trip.Id, ConnectorIndex = connector,
                Approach = connector > 0 ? route[connector - 1].LaneId : -1,
                Exit = connector + 1 < route.Length ? route[connector + 1].LaneId : -1,
                BeyondExit = connector + 2 < route.Length ? route[connector + 2].LaneId : -1,
                Distance = car.Distance, HalfLength = half, EntrySide = (byte)from, ExitSide = (byte)to,
                Overhang = connector <= index ? math.max(0f, half + MinGap - fromLine) : 0f,
                Phase = phase
            });
        }
    }

    [BurstCompile]
    partial struct ResolveJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int2, Occupant> Lanes;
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
            bool open = !signal.PedestriansActive && signal.Remaining > 0f &&
                (signal.NorthSouth == LightState.Green || signal.EastWest == LightState.Green);
            bool allowRed = open && Settings.AllowRightOnRed;
            // A committed turn keeps its exclusive grant even if the signal
            // changes or right-on-red is disabled before its rear clears.
            bool redTurn = first.TripId != 0 && first.TripId == signal.RightOnRedTripId;
            if (open && !redTurn)
            {
                if (first.TripId == 0) first = Pick(signal, default);
                if (first.TripId != 0 && second.TripId == 0 && StraightOrRight(first))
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
            Decisions.TryAdd(signal.RoadIndex, new JunctionDecision
            {
                First = new CrossingGrant(first), Second = new CrossingGrant(second),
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
                if (car.Committed || signal.Allows(car.From) == onRed) continue;
                // A grant may need several ticks to cover the last centimetres
                // from rest. Recheck priority and the exit until the bumper enters.
                if (onRed && (car.Phase == ApproachPhase.Approaching || Turn(car.From, car.To) != 3 ||
                    (car.Phase != ApproachPhase.StoppedOnRed && car.TripId != signal.RightOnRedTripId))) continue;
                if (first.TripId != 0 && (first.Approach == car.Approach || first.Exit == car.Exit ||
                    first.To == car.To || ((int)first.From + 2) % 4 != (int)car.From || !StraightOrRight(car)))
                    continue;
                if (!IsFirst(car) || !ExitFree(car)) continue;
                bool retained = signal.HasGrant(car.TripId);
                bool keepBest = signal.HasGrant(best.TripId);
                if (best.TripId == 0 || (retained != keepBest ? retained : car.TripId < best.TripId))
                    best = car;
            }
            return best;
        }

        static bool StraightOrRight(in Crossing car)
        {
            int turn = Turn(car.From, car.To);
            return turn == 2 || turn == 3;
        }

        bool IsFirst(in Crossing car)
        {
            int end = Bin(Graph.Value.Lanes[car.Approach].Length);
            for (int cell = math.min(end, Bin(car.Distance)); cell <= end; ++cell)
                foreach (var other in Lanes.GetValuesForKey(new int2(car.Approach, cell)))
                    if (other.Distance > car.Distance || (other.Distance == car.Distance && other.TripId < car.TripId))
                        return false;
            return true;
        }

        bool RearBlocks(int lane, float offset, float required)
        {
            int end = Bin(Graph.Value.Lanes[lane].Length);
            for (int cell = 0; cell <= end; ++cell)
                foreach (var other in Lanes.GetValuesForKey(new int2(lane, cell)))
                    if (offset + other.Distance - other.HalfLength <= required) return true;
            return false;
        }

        bool ExitFree(in Crossing car)
        {
            ref var graph = ref Graph.Value;
            if ((uint)car.Exit >= (uint)graph.Lanes.Length || Junction(ref graph, car.Exit) ||
                car.BeyondExit < -1 || car.BeyondExit >= graph.Lanes.Length) return false;
            // The entire car must fit beyond the connector while leaving a safe gap.
            // A long truck's rear can still occupy the first outbound tile from the second.
            float required = 2f * car.HalfLength + Settings.MinGap;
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
                    if (other.Approach == car.Exit && length - other.Overhang <= 2f * car.HalfLength)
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
        [ReadOnly] public NativeParallelMultiHashMap<int2, Occupant> Lanes;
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
            var road = graph.Roads[graph.Lanes[car.LaneId].RoadIndex];
            float target = math.min(Settings.CruiseSpeed, road.SpeedLimitKph / 3.6f);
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
                maxAdvance = graph.Lanes[car.LaneId].Length - car.Distance - gap - Settings.VehicleLength * 0.5f;
                if ((uint)change.TargetLane >= (uint)graph.Lanes.Length) return;
                maxAdvance = LeaderLimit(change.TargetLane, offset, gap, trip.Id, maxAdvance);
            }
            for (int i = car.RouteIndex; i < route.Length && offset <= horizon; ++i)
            {
                int lane = route[i].LaneId;
                if ((uint)lane >= (uint)graph.Lanes.Length) break;
                if (i > car.RouteIndex && Junction(ref graph, lane))
                {
                    var connector = graph.Lanes[lane];
                    Decisions.TryGetValue(connector.RoadIndex, out var decision);
                    if (decision.AllowRedStop && i == car.RouteIndex + 1 && car.Speed == 0f &&
                        NearStopLine(offset - half) &&
                        DirectionByteCodec.TryUnpack(connector.DirectionKey, out var to, out var from) &&
                        Turn(from, to) == 3)
                    {
                        bool ns = from == RoadDirection.North || from == RoadDirection.South;
                        if (ns != decision.NorthSouthGreen)
                            car.RedStopTime = math.min(RequiredRedStop, stopped + DeltaTime);
                    }
                    // A loop can revisit the same junction. Grant only this occurrence.
                    if (!decision.Granted(trip.Id, i))
                    {
                        maxAdvance = offset - half - decision.Overhang(route[i - 1].LaneId);
                        break;
                    }
                }
                maxAdvance = LeaderLimit(lane, offset, gap, trip.Id, maxAdvance);
                if (maxAdvance < float.PositiveInfinity) break;
                offset += graph.Lanes[lane].Length;
            }
            limit.MaxAdvance = math.max(0, maxAdvance);
            float safeSpeedSquared = 2f * brake * limit.MaxAdvance;
            limit.TargetSpeed = safeSpeedSquared < target * target ? math.sqrt(safeSpeedSquared) : target;
        }

        float LeaderLimit(int lane, float offset, float gap, uint trip, float maxAdvance)
        {
            int lastBin = Bin(Graph.Value.Lanes[lane].Length);
            for (int cell = math.min(lastBin, Bin(-offset)); cell <= lastBin; ++cell)
            {
                foreach (var other in Lanes.GetValuesForKey(new int2(lane, cell)))
                {
                    float ahead = offset + other.Distance;
                    if (other.TripId != trip && ahead >= 0)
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
