#if UNITY_INCLUDE_TESTS
using System;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using Footprint = TrafficClearanceCheck.Footprint;

// Frame samples can miss a brief WALK or a bumper entering just before red.
// Record actual entries after both movement systems on every fixed tick.
[DisableAutoCreation]
[UpdateInGroup(typeof(TrafficSimulationGroup), OrderLast = true)]
[UpdateAfter(typeof(PedestrianMovementSystem))]
[UpdateAfter(typeof(VehicleMovementGroup))]
public partial class CrossingEntryAudit : SystemBase
{
    EntityQuery signals, walkers, vehicles;
    readonly Dictionary<int, JunctionSignal> junctions = new();
    readonly Dictionary<Entity, int> crossing = new();
    readonly HashSet<(uint Trip, int RouteIndex)> entries = new();
    public BlobAssetReference<PedestrianGraph> Paths;
    public BlobAssetReference<RoadGraph> Roads;
    public int Entries => entries.Count;
    public int ProtectedLefts { get; private set; }
    readonly HashSet<(uint Trip, int RouteIndex)> legalRedEntries = new();
    public int RedTurns => legalRedEntries.Count;
    public bool EnteredOnRed(uint trip, int index) => legalRedEntries.Contains((trip, index));
    public string Failure { get; private set; }
    public bool Entered(Entity person, int node) => crossing.TryGetValue(person, out int actual) && actual == node;
    public int Starts { get; private set; }

    protected override void OnCreate()
    {
        signals = GetEntityQuery(ComponentType.ReadOnly<JunctionSignal>());
        walkers = GetEntityQuery(ComponentType.ReadOnly<PedestrianState>());
        vehicles = GetEntityQuery(ComponentType.ReadOnly<Car>(), ComponentType.ReadOnly<VehicleState>(),
            ComponentType.ReadOnly<VehicleSize>(), ComponentType.ReadOnly<VehicleTrip>());
    }

    protected override void OnUpdate()
    {
        if (Failure != null || !Paths.IsCreated) return;
        using var lights = signals.ToComponentDataArray<JunctionSignal>(Allocator.Temp);
        using var people = walkers.ToEntityArray(Allocator.Temp);
        using var states = walkers.ToComponentDataArray<PedestrianState>(Allocator.Temp);
        junctions.Clear();
        foreach (var signal in lights) junctions.Add(signal.RoadIndex, signal);
        for (int i = 0; i < states.Length; ++i)
        {
            var walker = states[i];
            var person = people[i];
            if (!walker.Crossing)
            {
                crossing.Remove(person);
                continue;
            }
            if (crossing.TryGetValue(person, out int previous) && previous == walker.Node) continue;
            var edge = Paths.Value.Segments[walker.Node];
            if (!junctions.TryGetValue(edge.RoadIndex, out var signal) || (signal.OpenArms & edge.Arms) != edge.Arms)
            {
                Failure = $"Walker {person} started against WALK at road {edge.RoadIndex}, arm {edge.Arms}, open {signal.OpenArms}.";
                return;
            }
            crossing[person] = walker.Node;
            ++Starts;
        }

        using var cars = vehicles.ToEntityArray(Allocator.Temp);
        using var trips = vehicles.ToComponentDataArray<VehicleTrip>(Allocator.Temp);
        using var poses = vehicles.ToComponentDataArray<VehicleState>(Allocator.Temp);
        using var sizes = vehicles.ToComponentDataArray<VehicleSize>(Allocator.Temp);
        var routes = GetBufferLookup<RouteLane>(true);
        ref var lanes = ref Roads.Value.Lanes;
        for (int i = 0; i < cars.Length; ++i)
        {
            var car = poses[i];
            var trip = trips[i];
            if (trip.Status == TripStatus.Unreachable ||
                Roads.Value.Roads[lanes[car.LaneId].RoadIndex].Closed(lanes[car.LaneId]))
            {
                Failure = $"Trip {trip.Id}, {trip.StartLane} to {trip.DestinationLane}, {trip.Status} on lane {car.LaneId}.";
                return;
            }
            // Observe the first tick beyond the line. A millimetre of
            // footprint tolerance can miss the first step from rest.
            if (trip.Status != TripStatus.Driving ||
                lanes[car.LaneId].Length - car.Distance - 0.5f * sizes[i].Length >= -VehicleTrafficSystem.LineEpsilon)
                continue;
            var route = routes[cars[i]];
            int next = car.RouteIndex + 1;
            if (next >= route.Length) continue;
            var lane = lanes[route[next].LaneId];
            if (!junctions.TryGetValue(lane.RoadIndex, out var light) || !entries.Add((trip.Id, next))) continue;
            if (!light.HasGrant(trip.Id) || !DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
            {
                Failure = $"Trip {trip.Id} entered road {lane.RoadIndex} without a valid movement grant.";
                return;
            }
            if (light.LeftArms != 0)
            {
                if (!light.ProtectedLeft(from) || ((int)to - (int)from + 4) % 4 != 1 || light.WalkOpen)
                    Failure = $"Trip {trip.Id} entered against a protected left at {lane.RoadIndex}.";
                else ++ProtectedLefts;
                continue;
            }
            if (light.Aspect(from) != LightState.Red) continue;
            if (light.RightOnRedTripId != trip.Id || ((int)to - (int)from + 4) % 4 != 3 ||
                (light.NorthSouth != LightState.Green && light.EastWest != LightState.Green))
            {
                Failure = $"Trip {trip.Id} entered road {lane.RoadIndex} illegally on red ({from} to {to}), " +
                    $"phase {light.Phase} remaining {light.Remaining:F3}, red grant {light.RightOnRedTripId}.";
                return;
            }
            legalRedEntries.Add((trip.Id, next));
        }
    }
}

/// <summary>Observes the city play test at 125 ms intervals without changing simulation state.</summary>
public sealed class CrosswalkCheck : IDisposable
{
    const float Radius = 0.35f;
    const float Tolerance = TrafficClearanceCheck.Tolerance;
    const byte NorthSouth = (1 << (int)RoadDirection.North) | (1 << (int)RoadDirection.South);
    const byte EastWest = (1 << (int)RoadDirection.East) | (1 << (int)RoadDirection.West);
    // A transition may fall between two 125 ms samples and round up by one fixed step.
    const double TimingTolerance = 0.16;
    struct SignalHistory
    {
        public SignalPhase Phase;
        public int Seen, Transitions;
        public double Since;
    }
    struct Movement
    {
        public int Road, Approach, Connector, Exit;
        public float Progress, HalfLength;
        public RoadDirection From, To;
        public bool Staged, Inside;
        public int Turn => ((int)To - (int)From + 4) % 4;
    }
    readonly TrafficSettings settings;
    readonly SignalHistory[] history;
    double maxAllRed;
    int clearances;
    readonly EntityManager em;
    EntityQuery walkers, parked;
    BlobAssetReference<RoadGraph> roads;
    BlobAssetReference<PedestrianGraph> paths;
    readonly Dictionary<Entity, (PedestrianState State, float3 Position)> previous = new();
    readonly HashSet<Entity> moved = new();
    readonly HashSet<Entity> guests = new();
    readonly HashSet<int> waitedAt = new(), finishedAt = new(), sharedAt = new();
    readonly byte[] previouslyOpen, previouslyBlocked, vehicleArms, parallelWalks;
    readonly byte[] leftExits, rightExits, turnEntries;
    readonly ushort[] throughLanes;
    int sharedWalkSamples, independentTurns, staggered, trailingWalks;
    readonly float2[,] crosswalkOffsets;
    readonly Dictionary<uint, Movement> grants = new();
    readonly HashSet<(uint Trip, int RouteIndex)> redTurns = new();
    readonly HashSet<(uint Trip, int RouteIndex)> greenEntries = new(), yellowEntries = new(), yellowLefts = new();
    public bool EnteredOnYellow(uint trip, int index) => yellowEntries.Contains((trip, index));
    readonly HashSet<(uint Trip, int RouteIndex)> stagedLeft = new(), stagedRight = new(), released = new();
    int maxGrants, maxInside, platoonSamples, concurrentTurns, clearedEntries, walkingBehind;
    int samples, waitingSamples, crossings, movingTogether;
    readonly int[] crossingCounts;
    readonly float[] lastAcross;
    public int PeakGroup { get; private set; }
    public int SideBySide { get; private set; }
    public int Completed => crossings;
    public int GroupNode { get; private set; }
    long clearanceChecks, parkedCarChecks, parkedWalkerChecks;

    readonly CrossingEntryAudit audit;

    public CrosswalkCheck(EntityManager em, CrossingEntryAudit audit = null)
    {
        this.audit = audit;
        this.em = em;
        using var network = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        using var pedestrianNetwork = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianNetwork>());
        roads = network.GetSingleton<RoadNetwork>().Graph;
        settings = em.GetComponentData<TrafficSettings>(network.GetSingletonEntity());
        Assert.That(settings.ClearanceSeconds, Is.InRange(0.9f, 1.1f), "Expected about one second of all-red.");
        paths = pedestrianNetwork.GetSingleton<PedestrianNetwork>().Graph;
        Assert.IsTrue(roads.IsCreated && paths.IsCreated, "The city needs both road and pedestrian graphs.");
        crossingCounts = new int[paths.Value.Segments.Length];
        lastAcross = new float[crossingCounts.Length * 2];
        int count = roads.Value.Roads.Length;
        history = new SignalHistory[count];
        previouslyOpen = new byte[count];
        previouslyBlocked = new byte[count];
        vehicleArms = new byte[count];
        parallelWalks = new byte[count];
        leftExits = new byte[count];
        rightExits = new byte[count];
        turnEntries = new byte[count];
        throughLanes = new ushort[count];
        crosswalkOffsets = new float2[count, 4];
        CheckPaths();
        walkers = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianState>());
        parked = em.CreateEntityQuery(ComponentType.ReadOnly<ParkedVehicle>());
    }

    public void Dispose() { walkers.Dispose(); parked.Dispose(); }

    Footprint CheckFootprint(Entity entity)
    {
        var transform = em.GetComponentData<LocalTransform>(entity);
        var size = em.GetComponentData<VehicleSize>(entity);
        var pose = new Footprint(transform, size);
        var bounds = em.GetComponentData<Unity.Rendering.RenderBounds>(entity).Value;
        float2 rendered = (math.abs(bounds.Center.xz) + bounds.Extents.xz) * (2f * transform.Scale);
        if (!pose.Valid || !math.all(math.abs(rendered - new float2(size.Width, size.Length)) <= Tolerance))
            Assert.Fail($"Footprint mismatch on {entity} at {pose.Center}. Rendered {rendered}, " +
                $"simulation {size.Width} x {size.Length}, scale {transform.Scale}.");
        return pose;
    }

    void CheckPaths()
    {
        ref var graph = ref roads.Value;
        ref var segments = ref paths.Value.Segments;
        var arms = new HashSet<(int, RoadDirection)>();
        for (int i = 0; i < segments.Length; ++i)
        {
            var segment = segments[i];
            Assert.Greater(segment.Length, 0f);
            Assert.AreEqual(segment.End, segments[segment.Next].Start);
            if (segment.RoadIndex < 0)
            {
                Assert.AreEqual(0, segment.CrosswalkMask, $"Sidewalk {i} claims a crossing.");
                continue;
            }
            var junction = graph.Roads[segment.RoadIndex];
            Assert.AreEqual(RoadAuthoring.RoadType.Intersection, junction.Type);
            float2 delta = (segment.Start.xz + segment.End.xz) * 0.5f - junction.Center.xz;
            RoadDirection side = math.abs(delta.x) > math.abs(delta.y)
                ? (delta.x > 0 ? RoadDirection.East : RoadDirection.West)
                : (delta.y > 0 ? RoadDirection.North : RoadDirection.South);
            Assert.AreEqual(1 << (int)side, segment.CrosswalkMask,
                $"Crosswalk {i} on road {segment.RoadIndex} is on the {side} arm.");
            bool supported = false;
            for (int n = 0; n < junction.LaneCount; ++n)
                if (DirectionByteCodec.TryUnpack(graph.Lanes[junction.FirstLane + n].DirectionKey,
                    out var to, out _) && to == side) supported = true;
            Assert.IsTrue(supported);
            Assert.That(math.length(delta), graph.FiveLane ? Is.InRange(12f, 14f) : Is.InRange(8f, 9.5f));
            // Test against the nearer of the two opposing walking tracks.
            ref var offset = ref crosswalkOffsets[segment.RoadIndex, (int)side];
            if (math.lengthsq(offset) == 0f || math.lengthsq(delta) < math.lengthsq(offset)) offset = delta;
            arms.Add((segment.RoadIndex, side));
        }
        Assert.AreEqual(53, arms.Count, "Expected a crosswalk across every street arm.");
    }

    // A crosswalk across the east or west arm runs north-south.
    static int ParallelArms(in JunctionSignal signal) => signal.Remaining <= 0f || signal.WalkClearing ? 0 :
        signal.NorthSouth == LightState.Green ? EastWest : signal.EastWest == LightState.Green ? NorthSouth : 0;

    void CheckTiming(in JunctionSignal signal, double now)
    {
        int road = signal.RoadIndex;
        ref var previous = ref history[road];
        if (signal.WalkOpen && settings.WalkSeconds > 0f &&
            signal.Remaining + Tolerance < settings.GreenSeconds - settings.WalkSeconds)
            Assert.Fail($"Road {road} still admits walkers with {signal.Remaining:F3} s left on green.");
        if (previous.Seen == 0) previous.Since = now;
        else
        {
            double seconds = now - previous.Since;
            bool allRed = previous.Phase == SignalPhase.AllRedToEastWest || previous.Phase == SignalPhase.AllRedToNorthSouth;
            if (allRed && seconds > settings.ClearanceSeconds + TimingTolerance)
                Assert.Fail($"Road {road} held {previous.Phase} for {seconds:F3} s with occupied arms " +
                    $"{signal.OccupiedArms} and {signal.GrantCount} vehicle grants.");
            if (previous.Phase == signal.Phase) return;
            var next = previous.Phase == SignalPhase.AllRedToNorthSouth ? SignalPhase.NorthSouthGreen : previous.Phase + 1;
            if (signal.Phase != next)
                Assert.Fail($"Road {road} skipped {next} after {previous.Phase}.");
            // Loading can begin partway through a phase. Only time complete intervals.
            if (previous.Transitions > 0)
            {
                bool yellow = previous.Phase == SignalPhase.NorthSouthYellow || previous.Phase == SignalPhase.EastWestYellow;
                float expected = allRed ? settings.ClearanceSeconds : yellow ? settings.YellowSeconds : settings.GreenSeconds;
                // A bumper crossing the line can briefly extend green.
                if (seconds < expected - TimingTolerance || (yellow && seconds > expected + TimingTolerance))
                    Assert.Fail($"Road {road} held {previous.Phase} for {seconds:F3} s, expected {expected:F3} s.");
                if (allRed)
                {
                    ++clearances;
                    maxAllRed = Math.Max(maxAllRed, seconds);
                }
            }
            ++previous.Transitions;
            previous.Since = now;
        }
        previous.Phase = signal.Phase;
        previous.Seen |= 1 << (int)signal.Phase;
    }

    public void Sample(NativeArray<Entity> cars, Dictionary<int, JunctionSignal> byRoad)
    {
        ++samples;
        Array.Clear(crossingCounts, 0, crossingCounts.Length);
        Array.Clear(lastAcross, 0, lastAcross.Length);
        double now = em.World.Time.ElapsedTime;
        grants.Clear();
        foreach (var signal in byRoad.Values)
        {
            int road = signal.RoadIndex;
            vehicleArms[road] = parallelWalks[road] = leftExits[road] = rightExits[road] = 0;
            throughLanes[road] = 0;
            turnEntries[road] = 0;
            if (signal.Phase == SignalPhase.Walk)
                Assert.Fail($"Road {road} entered a separate pedestrian phase.");
            CheckTiming(signal, now);
            if (signal.OpenArms != (ParallelArms(signal) & ~signal.VehicleArms))
                Assert.Fail($"Walk mask {signal.OpenArms} conflicts with {signal.Phase} on road {road}.");
            if ((signal.VehicleArms & signal.OpenArms) != 0)
                Assert.Fail($"A vehicle grant conflicts with a protected crossing on road {road}.");
            if (signal.WalkOpen != (signal.OpenArms != 0) || signal.WalkOccupied != (signal.OccupiedArms != 0) ||
                signal.WalkRequested != (signal.RequestedArms != 0) ||
                signal.PedestriansActive != ((signal.OccupiedArms | (signal.OpenArms & signal.RequestedArms)) != 0))
                Assert.Fail($"Pedestrian flags disagree with crossing masks on road {road}.");
            if (signal.RightOnRedTripId != 0 && (!signal.HasGrant(signal.RightOnRedTripId) ||
                signal.IsWaitingTurn(signal.RightOnRedTripId)))
                Assert.Fail($"Conflicting right-on-red grant on road {signal.RoadIndex}.");
            for (int i = 0; i < signal.GrantCount; ++i)
            {
                uint id = signal.GrantAt(i);
                if (id == 0 || !signal.HasGrant(id) || !grants.TryAdd(id, new Movement { Road = road, Connector = -1 }))
                    Assert.Fail($"Invalid or duplicate grant for trip {id} on road {road}.");
            }
        }

        using var parkedCars = parked.ToEntityArray(Allocator.Temp);
        int count = cars.Length + parkedCars.Length;
        Span<Footprint> poses = count <= 128 ? stackalloc Footprint[count] : new Footprint[count];
        for (int i = 0; i < cars.Length; ++i)
        {
            var car = cars[i];
            var pose = CheckFootprint(car);
            poses[i] = pose;
            CheckVehicle(car, pose, byRoad);
        }
        foreach (var signal in byRoad.Values) CheckGrants(signal);
        for (int i = 0; i < parkedCars.Length; ++i)
        {
            var pose = CheckFootprint(parkedCars[i]);
            for (int j = 0; j < cars.Length + i; ++j)
            {
                float depth = pose.Penetration(poses[j]);
                if (depth > Tolerance)
                    Assert.Fail($"Parked car {parkedCars[i]} at {pose.Center} overlaps a vehicle at " +
                        $"{poses[j].Center} by {depth:F4} m on sample {samples}.");
            }
            poses[cars.Length + i] = pose;
        }

        using var pedestrians = walkers.ToEntityArray(Allocator.Temp);
        var positions = new NativeArray<float3>(pedestrians.Length, Allocator.Temp);
        int seen = 0;
        foreach (var walker in pedestrians)
        {
            var position = em.GetComponentData<LocalTransform>(walker).Position;
            if (!em.HasComponent<WalkPassenger>(walker)) Assert.Fail($"Unplanned walker {walker}");
            var person = em.GetComponentData<WalkPassenger>(walker).Resident;
            if (em.HasComponent<CityVisitor>(person))
            {
                guests.Add(walker);
                var guest = em.GetComponentData<CityVisitor>(person);
                if (guest.Person.Goal == PersonFact.None || guest.OutsideExit >= 0 ||
                    (guest.Journey.Status != JourneyStatus.Walking && guest.Journey.Status != JourneyStatus.FromCar))
                    Assert.Fail($"Walker {walker} has no active local goal.");
            }
            else if (!em.HasComponent<ResidentState>(person) || em.GetComponentData<ResidentState>(person).Goal == PersonFact.None)
                Assert.Fail($"No resident plan for walker {walker}");
            for (int n = 0; n < seen; n++)
                if (math.distancesq(position, positions[n]) < 0.699f * 0.699f)
                    Assert.Fail($"Walker overlap on sample {samples} at {position} and {positions[n]}, nodes " +
                        $"{em.GetComponentData<PedestrianState>(walker).Node} and {em.GetComponentData<PedestrianState>(pedestrians[n]).Node}");
            positions[seen++] = position;
            CheckWalker(walker, position, byRoad);
            for (int i = 0; i < poses.Length; ++i)
            {
                if (Overlaps(position.xz, poses[i]))
                {
                    string vehicle = i < cars.Length ? $"trip {em.GetComponentData<VehicleTrip>(cars[i]).Id}" :
                        $"parked car {parkedCars[i - cars.Length]}";
                    Assert.Fail($"Pedestrian {walker} at {position.xz} overlaps {vehicle} at {poses[i].Center} on sample {samples}.");
                }
            }
        }
        positions.Dispose();
        clearanceChecks += (long)pedestrians.Length * cars.Length;
        parkedCarChecks += (long)parkedCars.Length * cars.Length;
        parkedWalkerChecks += (long)parkedCars.Length * pedestrians.Length;
        foreach (var signal in byRoad.Values)
        {
            previouslyOpen[signal.RoadIndex] = signal.OpenArms;
            previouslyBlocked[signal.RoadIndex] = (byte)(ParallelArms(signal) & signal.VehicleArms);
        }
    }

    static bool Overlaps(float2 point, in Footprint car)
    {
        float2 delta = point - car.Center;
        float reach = car.HalfLength + car.HalfWidth + Radius;
        if (math.lengthsq(delta) > reach * reach) return false;
        // Distance to the closest point of the oriented rectangle in the car's local frame.
        float2 local = new float2(math.dot(delta, car.Forward), math.dot(delta, new float2(car.Forward.y, -car.Forward.x)));
        float2 gap = math.max(0f, math.abs(local) - new float2(car.HalfLength, car.HalfWidth));
        return math.lengthsq(gap) < (Radius - Tolerance) * (Radius - Tolerance);
    }

    void CheckWalker(Entity walker, float3 position, Dictionary<int, JunctionSignal> byRoad)
    {
        var state = em.GetComponentData<PedestrianState>(walker);
        ref var segments = ref paths.Value.Segments;
        if ((uint)state.Node >= (uint)segments.Length)
            Assert.Fail($"Pedestrian {walker} references missing segment {state.Node}.");
        var segment = segments[state.Node];
        if (!(segment.Length > 0f && state.Distance >= 0f && state.Distance <= segment.Length + Tolerance) ||
            !math.all(math.isfinite(position)) ||
            state.SpreadCm > WalkSegment.WidthCm ||
            math.distance(position, segment.Point(state.Distance, state.SpreadCm)) > Tolerance ||
            math.distance(position, math.lerp(segment.Start, segment.End, state.Distance / segment.Length)) >
                WalkSegment.WidthCm * 0.01f + Tolerance)
            Assert.Fail($"Pedestrian {walker} is off segment {state.Node} at {position}.");

        bool seen = previous.TryGetValue(walker, out var last);
        bool changed = seen && last.State.Node != state.Node;
        if (seen && math.distancesq(position, last.Position) > Tolerance * Tolerance) moved.Add(walker);
        if (changed)
        {
            var before = segments[last.State.Node];
            if (before.Next != state.Node && (before.Alternate == 0 || before.Alternate != state.Node) &&
                (before.Straight == 0 || before.Straight != state.Node))
                Assert.Fail($"Pedestrian {walker} skipped segment {before.Next} for {state.Node}.");
            if (last.State.Crossing)
            {
                ++crossings;
                finishedAt.Add(before.RoadIndex);
            }
        }

        int road = segment.RoadIndex;
        byte arm = segment.CrosswalkMask;
        if (state.Crossing)
        {
            if (!seen || changed || state.Distance > last.State.Distance)
            {
                int count = ++crossingCounts[state.Node];
                if (count > PeakGroup)
                {
                    PeakGroup = count;
                    GroupNode = state.Node;
                }
                int sideIndex = state.Node * 2 + (state.SpreadCm == 0 ? 0 : 1);
                float nearby = lastAcross[sideIndex ^ 1];
                if (nearby > 0 && math.abs(nearby - state.Distance) < 0.7f) ++SideBySide;
                lastAcross[sideIndex] = state.Distance;
            }
            // Occupancy is sampled before walking. A walker entering on this tick
            // is protected by the open arm until the next occupancy snapshot.
            if (!byRoad.TryGetValue(road, out var signal) || ((signal.OpenArms | signal.OccupiedArms) & arm) == 0)
                Assert.Fail($"Pedestrian {walker} crossed arm {arm} of road {road} without protection.");
            if ((vehicleArms[road] & arm) != 0)
            {
                // Check the live capsule in road coordinates independently
                // of the request system's pre-movement distance snapshot.
                int side = math.tzcnt((uint)arm);
                float2 outward = math.normalize(crosswalkOffsets[road, side]);
                float2 delta = position.xz - roads.Value.Roads[road].Center.xz;
                float across = math.dot(delta, new float2(outward.y, -outward.x));
                bool left = (leftExits[road] & arm) != 0, right = (rightExits[road] & arm) != 0;
                int lanes = throughLanes[road] >> (4 * side) & 15;
                if (lanes != 0)
                {
                    // Compare the actual capsule and its direction with each
                    // reserved through lane, independently of the signal masks.
                    float direction = math.sign(math.dot(segment.End.xz - segment.Start.xz,
                        new float2(outward.y, -outward.x)));
                    for (int lane = 0; lane < 4; ++lane)
                    {
                        float center = lane < 2 ? -6.5f + lane * 3.25f : (lane - 1) * 3.25f;
                        if ((lanes & (1 << lane)) != 0 && (across - center) * direction < 1.8f)
                            Assert.Fail($"Pedestrian {walker} has not cleared lane {lane} on arm {arm} of road {road}.");
                    }
                    ++trailingWalks;
                }
                bool turnEntry = (turnEntries[road] & arm) != 0;
                if (turnEntry && (!segment.SharedCorner || math.abs(across) < 11f - Tolerance ||
                    state.Distance < segment.Length * 0.5f))
                    Assert.Fail($"Walker {walker} still in a turning entry on road {road} at {across:F2}.");
                if ((!left && !right && lanes == 0 && !turnEntry) || (left && across > -1f && across < 5.5f) ||
                    (right && across > 4f && across < 11f))
                    Assert.Fail($"Pedestrian {walker} in a reserved turn at {across:F2} m on arm {arm} of road {road}.");
                if (left || right) ++sharedWalkSamples;
            }
            bool advancing = seen && !changed && last.State.Crossing && state.Distance > last.State.Distance + Tolerance;
            if (advancing && (signal.OccupiedArms & arm) == 0)
                Assert.Fail($"Missing occupancy for pedestrian {walker} on arm {arm} of road {road}.");
            // A turn can clear and briefly open an arm before admission closes
            // between samples. The light may hold green for vehicle clearance.
            var aspect = (arm & EastWest) != 0 ? signal.NorthSouth : signal.EastWest;
            bool brieflyOpen = (previouslyBlocked[road] & signal.OccupiedArms & arm) != 0 &&
                (aspect == LightState.Yellow || (aspect == LightState.Green && (signal.Remaining <= 0 || signal.WalkClearing)));
            if (audit != null && !audit.Entered(walker, state.Node))
                Assert.Fail(audit.Failure ?? $"No fixed-step admission for {walker} at node {state.Node}.");
            if (audit == null && seen && (changed || !last.State.Crossing) && !brieflyOpen &&
                ((signal.OpenArms | previouslyOpen[road]) & arm) == 0)
                Assert.Fail($"Pedestrian {walker} started under a closed walk signal on arm {arm} of road {road}. " +
                    $"Phase {signal.Phase}, remaining {signal.Remaining}, occupied {signal.OccupiedArms}, open {signal.OpenArms}, " +
                    $"previous open {previouslyOpen[road]}, blocked {previouslyBlocked[road]}, distance {state.Distance}");
            if ((parallelWalks[road] & arm) != 0 && advancing && state.Distance > Radius &&
                state.Distance < segment.Length - Radius)
            {
                ++movingTogether;
                sharedAt.Add(road);
            }
        }
        else if (road >= 0)
        {
            if (!byRoad.TryGetValue(road, out var signal) || state.Distance > Tolerance)
                Assert.Fail($"Pedestrian {walker} advanced into crosswalk {road} without entering it.");
            if (seen && !changed && !last.State.Crossing && ((signal.OpenArms | previouslyOpen[road]) & arm) == 0)
            {
                ++waitingSamples;
                waitedAt.Add(road);
            }
        }
        previous[walker] = (state, position);
    }

    // Project the rotated body onto the arm. Its outermost corner must clear
    // a walker on the nearer of the two tracks by at least one capsule radius.
    void CheckArmClear(uint trip, int road, RoadDirection side, in Footprint pose)
    {
        float2 offset = crosswalkOffsets[road, (int)side];
        float2 outward = math.normalize(offset);
        float2 centre = roads.Value.Roads[road].Center.xz;
        float extent = pose.HalfLength * math.abs(math.dot(pose.Forward, outward)) +
            pose.HalfWidth * math.abs(math.dot(new float2(pose.Forward.y, -pose.Forward.x), outward));
        float clearance = math.dot(centre + offset - pose.Center, outward) - extent;
        if (!(clearance >= Radius - Tolerance))
            Assert.Fail($"Trip {trip} leaves only {clearance:F4} m at the unreserved {side} crossing on road {road}.");
    }

    void CheckVehicle(Entity entity, in Footprint pose, Dictionary<int, JunctionSignal> byRoad)
    {
        var trip = em.GetComponentData<VehicleTrip>(entity);
        if (!em.HasComponent<CityDriver>(entity)) Assert.Fail($"No driver for trip {trip.Id}.");
        var driver = em.GetComponentData<CityDriver>(entity).Person;
        if (em.HasComponent<CityVisitor>(driver))
        {
            var visitor = em.GetComponentData<CityVisitor>(driver);
            if (visitor.Person.Goal == PersonFact.None || visitor.Car != entity ||
                visitor.Journey.Status != JourneyStatus.InTransit ||
                (trip.StopAtCurb == 0 ? visitor.OutsideExit != trip.DestinationLane : visitor.OutsideExit >= 0))
                Assert.Fail($"Visitor plan mismatch on trip {trip.Id}");
        }
        else if (!em.HasComponent<ResidentState>(driver) || em.GetComponentData<ResidentState>(driver).Goal == PersonFact.None)
            Assert.Fail($"No resident goal on trip {trip.Id}.");
        if (trip.Status != TripStatus.Driving) return;
        var car = em.GetComponentData<VehicleState>(entity);
        var route = em.GetBuffer<RouteLane>(entity, true);
        ref var lanes = ref roads.Value.Lanes;
        var lane = lanes[car.LaneId];
        int index = car.RouteIndex;
        bool granted = grants.TryGetValue(trip.Id, out var movement);
        // Check front and rear overhang as well as vehicles centred in the junction.
        if (!byRoad.ContainsKey(lane.RoadIndex))
        {
            bool front = car.Distance + pose.HalfLength > lane.Length + Tolerance;
            bool rear = car.Distance < pose.HalfLength - Tolerance;
            // The grant is published before movement. It can precede a front
            // bumper entry or survive one tick after the rear cleared the line.
            int next = index + 1 < route.Length ? lanes[route[index + 1].LaneId].RoadIndex : -1;
            int previous = index > 0 ? lanes[route[index - 1].LaneId].RoadIndex : -1;
            if (front && byRoad.ContainsKey(next)) ++index;
            else if (rear && byRoad.ContainsKey(previous)) --index;
            else if (granted && next == movement.Road) ++index;
            else if (granted && previous == movement.Road) --index;
            else return;
            lane = lanes[route[index].LaneId];
        }
        if (!byRoad.TryGetValue(lane.RoadIndex, out var signal)) return;
        if (!granted || movement.Road != lane.RoadIndex || !signal.HasGrant(trip.Id))
            Assert.Fail($"Trip {trip.Id} occupies road {lane.RoadIndex} without a safe grant.");
        if (!DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
            Assert.Fail($"Invalid junction movement for trip {trip.Id}.");
        movement.Approach = route[index - 1].LaneId;
        movement.Connector = route[index].LaneId;
        movement.Exit = route[index + 1].LaneId;
        movement.From = from;
        movement.To = to;
        movement.Staged = signal.IsWaitingTurn(trip.Id);
        movement.Inside = index == car.RouteIndex;
        movement.Progress = car.Distance + (index > car.RouteIndex ? -lanes[car.LaneId].Length :
            index < car.RouteIndex ? lane.Length : 0f);
        movement.HalfLength = pose.HalfLength;
        grants[trip.Id] = movement;
        bool entryCleared = signal.EntryCleared(trip.Id);
        if (entryCleared)
        {
            CheckArmClear(trip.Id, lane.RoadIndex, from, pose);
            ++clearedEntries;
            if ((signal.OccupiedArms & (1 << (int)from)) != 0) ++walkingBehind;
        }
        float limit = movement.Turn == 1 ? 6.7f : pose.HalfLength > 2.6f ? 5.9f : 0.5f * lane.Length;
        if (movement.Staged)
        {
            if (movement.Turn != 1 && movement.Turn != 3 || index < car.RouteIndex)
                Assert.Fail($"Trip {trip.Id} has an invalid staging grant on road {lane.RoadIndex}.");
            if (movement.Inside)
            {
                if (car.Distance > limit + Tolerance)
                    Assert.Fail($"Trip {trip.Id} advanced {car.Distance:F3} m past a {limit} m staging limit on road {lane.RoadIndex}.");
                CheckArmClear(trip.Id, lane.RoadIndex, to, pose);
                if (car.Distance > Tolerance)
                    (movement.Turn == 1 ? stagedLeft : stagedRight).Add((trip.Id, index));
            }
        }
        else if (movement.Inside && (stagedLeft.Contains((trip.Id, index)) || stagedRight.Contains((trip.Id, index))) &&
            car.Distance > limit + Tolerance)
            released.Add((trip.Id, index));

        byte arms = (byte)((entryCleared ? 0 : 1 << (int)from) | (movement.Staged ? 0 : 1 << (int)to));
        vehicleArms[lane.RoadIndex] |= arms;
        byte turnExit = (byte)(movement.Staged || movement.Turn == 2 ? 0 : 1 << (int)to);
        if (movement.Turn == 1) leftExits[lane.RoadIndex] |= turnExit;
        if (movement.Turn == 3) rightExits[lane.RoadIndex] |= turnExit;
        if (movement.Turn != 2 && !entryCleared) turnEntries[lane.RoadIndex] |= (byte)(1 << (int)from);
        if (movement.Turn == 2)
        {
            int rank = movement.Approach - roads.Value.Roads[lanes[movement.Approach].RoadIndex].FirstLane < 2 ? 0 : 1;
            if (!entryCleared) throughLanes[lane.RoadIndex] |= (ushort)(1 << (4 * (int)from + rank));
            throughLanes[lane.RoadIndex] |= (ushort)(1 << (4 * (int)to + 3 - rank));
        }
        if ((signal.VehicleArms & arms) != arms || (signal.OpenArms & arms) != 0 ||
            (movement.Turn != 2 && (signal.OccupiedArms & arms & ~turnExit & ~signal.TurnEntryClear) != 0))
            Assert.Fail($"Trip {trip.Id} conflicts with a protected crossing on road {lane.RoadIndex} " +
                $"({from} to {to}, open {signal.OpenArms}, occupied {signal.OccupiedArms}).");
        // Count real simultaneous movement, excluding reservations, stops, turns and overhangs.
        if (movement.Inside && movement.Turn == 2 && car.Speed > 0f && signal.Allows(from))
        {
            parallelWalks[lane.RoadIndex] |= ((1 << (int)from) & NorthSouth) != 0 ? EastWest : NorthSouth;
        }
        if (index <= car.RouteIndex || car.Distance + pose.HalfLength <= lanes[car.LaneId].Length + Tolerance)
            return; // Only a front bumper past the stop line establishes a new entry.
        if (signal.RightOnRedTripId != trip.Id)
        {
            if (signal.Allows(from) || movement.Turn == 1 && signal.ProtectedLeft(from))
            {
                greenEntries.Add((trip.Id, index));
                return;
            }
            if (signal.Aspect(from) == LightState.Yellow)
            {
                yellowEntries.Add((trip.Id, index));
                if (movement.Turn == 1 && !greenEntries.Contains((trip.Id, index))) yellowLefts.Add((trip.Id, index));
                return;
            }
            // A bumper seen over this line on yellow can still straddle it on red.
            if (EnteredOnYellow(trip.Id, index)) return;
        }

        // The cross street may have switched to amber since a legal right
        // started. Only the fixed-step record of this exact entry can prove it.
        if (signal.RightOnRedTripId == trip.Id && movement.Turn == 3 &&
            audit != null && audit.EnteredOnRed(trip.Id, index))
        {
            redTurns.Add((trip.Id, index));
            return;
        }
        bool ns = from == RoadDirection.North || from == RoadDirection.South;
        if (signal.RightOnRedTripId != trip.Id || ((int)to - (int)from + 4) % 4 != 3 ||
            (ns ? signal.NorthSouth : signal.EastWest) != LightState.Red ||
            (ns ? signal.EastWest : signal.NorthSouth) != LightState.Green)
            Assert.Fail($"Trip {trip.Id} crossed an invalid stop signal on road {lane.RoadIndex} ({from} to {to}).");
        redTurns.Add((trip.Id, index));
    }

    void CheckGrants(in JunctionSignal signal)
    {
        int inside = 0;
        bool platoon = false, turning = false;
        for (int i = 0; i < signal.GrantCount; ++i)
        {
            uint id = signal.GrantAt(i);
            var car = grants[id];
            if (signal.RightOnRedTripId == id)
            {
                Assert.AreEqual(3, car.Turn);
                if (signal.GrantCount > 1) Assert.Greater(car.Progress + car.HalfLength, 0f);
            }
            else if (signal.RightOnRedTripId != 0 && car.Turn == 1)
            {
                var right = grants[signal.RightOnRedTripId];
                Assert.AreNotEqual(right.To, car.To);
                Assert.AreEqual(1, ((int)right.From ^ (int)car.From) & 1);
            }
            if (car.Connector < 0)
                Assert.Fail($"Road {signal.RoadIndex} granted trip {id} without a matching vehicle movement.");
            if (car.Inside)
            {
                ++inside;
                turning |= car.Turn != 2;
            }
            for (int j = 0; j < i; ++j)
            {
                uint otherId = signal.GrantAt(j);
                var other = grants[otherId];
                if (!Compatible(car, other))
                    Assert.Fail($"Conflicting grants on road {signal.RoadIndex} to trips {id} and {otherId}, " +
                        $"connectors {car.Connector}/{other.Connector}, staged {car.Staged}/{other.Staged}, " +
                        $"entry {car.Approach}/{other.Approach}, turns {car.Turn}/{other.Turn}, exits {car.Exit}/{other.Exit}.");
                platoon |= car.Turn == 2 && car.Inside && other.Inside && car.Connector == other.Connector;
            }
        }
        if (vehicleArms[signal.RoadIndex] != signal.VehicleArms)
            Assert.Fail($"Road {signal.RoadIndex} reserved arms {signal.VehicleArms} for movements using {vehicleArms[signal.RoadIndex]}.");
        maxGrants = math.max(maxGrants, signal.GrantCount);
        maxInside = math.max(maxInside, inside);
        if (platoon) ++platoonSamples;
        if (platoon && turning) ++concurrentTurns;
    }

    bool PastConflict(in Movement other, in Movement through)
    {
        if (other.Turn == 1 && through.Turn == 2 && ((int)other.From ^ 2) == (int)through.From)
        {
            float diagonal = math.length(new float2(other.HalfLength, 1.225f));
            if (through.Progress - through.HalfLength > 15f + 8.25f + diagonal) return true;
        }
        if (through.Turn != 2 || other.To == through.To || other.Progress + other.HalfLength <= 0) return false;
        if (other.Turn == 3 && other.From != through.From) return true;
        if (other.To == through.From || other.Staged || other.Progress < 0) return false;
        ref var graph = ref roads.Value;
        var tile = graph.Roads[graph.Lanes[through.Approach].RoadIndex];
        float offset = through.Approach - tile.FirstLane < 2 ? 6.5f : 3.25f;
        float extent = math.length(new float2(other.HalfLength, 1.225f)) + 1.225f;
        return graph.Lanes[other.Connector].Length - other.Progress + extent < 15f - offset;
    }

    bool Compatible(in Movement a, in Movement b)
    {
        ref var graph = ref roads.Value;
        if (PastConflict(a, b) || PastConflict(b, a)) return true;
        if (a.Turn == 3 && b.Turn == 3)
        {
            if (a.From != b.From) return a.To != b.To && a.Exit != b.Exit;
            return a.Connector == b.Connector && !(a.Staged && b.Staged) &&
                math.abs(a.Progress - b.Progress) + Tolerance >= a.HalfLength + b.HalfLength + settings.MinGap;
        }
        if (a.Turn == 3 && b.Turn == 2 || b.Turn == 3 && a.Turn == 2)
        {
            var right = a.Turn == 3 ? a : b;
            var straight = a.Turn == 2 ? a : b;
            if (right.Approach == straight.Approach)
                return straight.Progress - straight.HalfLength >= 12.5f - Tolerance;
            if (right.To != straight.To) return true;
            int inner = straight.Exit;
            if (graph.IsPocket(inner) && graph.Sibling(inner) >= 0) inner = graph.Sibling(inner);
            return graph.OtherLane(right.Exit) == inner && inner == right.Exit + 2;
        }
        if (a.Turn == 2 && b.Turn == 2 && a.From == b.From)
        {
            // Independently check the bumper separation on every shared
            // straight path, including staggered approaches to a common merge.
            int x = graph.Crossover(a.Exit).x, y = graph.Crossover(b.Exit).x;
            bool together = a.Connector == b.Connector;
            if (together != (a.Approach == b.Approach)) return false;
            if (!together && x < 0 && y < 0) return a.Exit != b.Exit && graph.Sibling(a.Exit) != b.Exit;
            if (x >= 0 || y >= 0)
            {
                int first = x >= 0 ? x : a.Exit, second = y >= 0 ? y : b.Exit;
                if ((together ? first : graph.OtherLane(first)) != second) return false;
                if (!together)
                {
                    // The through lanes run parallel for 30 m. Require
                    // full longitudinal separation in the last 12 m.
                    if (math.min(a.Progress, b.Progress) <= 18f + Tolerance) return true;
                    if (a.Inside && b.Inside) ++staggered;
                }
            }
            return math.abs(a.Progress - b.Progress) + Tolerance >= a.HalfLength + b.HalfLength + settings.MinGap;
        }
        if (a.Turn == 1 && b.Turn == 1 && a.Approach == b.Approach)
        {
            int x = graph.Crossover(a.Exit).x, y = graph.Crossover(b.Exit).x;
            int startA = x >= 0 ? x : graph.IsPocket(a.Exit) && graph.Sibling(a.Exit) >= 0 ? graph.Sibling(a.Exit) : a.Exit;
            int startB = y >= 0 ? y : graph.IsPocket(b.Exit) && graph.Sibling(b.Exit) >= 0 ? graph.Sibling(b.Exit) : b.Exit;
            return startA == startB && a.Connector == b.Connector && !(a.Staged && b.Staged) &&
                math.abs(a.Progress - b.Progress) + Tolerance >= a.HalfLength + b.HalfLength + settings.MinGap;
        }
        if (a.Approach == b.Approach || a.Exit == b.Exit)
            return !(a.Staged && b.Staged) && a.Connector == b.Connector && a.Approach == b.Approach &&
                a.Exit == b.Exit && graph.Crossover(a.Exit).x < 0;
        if (a.Turn == 1 && b.Turn == 3 || b.Turn == 1 && a.Turn == 3)
        {
            if (((int)a.From & 1) != ((int)b.From & 1)) return a.To != b.To;
            var left = a.Turn == 1 ? a : b;
            var right = a.Turn == 3 ? a : b;
            if (a.To == b.To && left.Staged)
            {
                var l = graph.Crossover(left.Exit);
                var r = graph.Crossover(right.Exit);
                int innerLane = l.x < 0 ? left.Exit : l.x;
                int curbLane = r.x < 0 ? right.Exit : r.x;
                if (innerLane == curbLane + 2 && graph.OtherLane(curbLane) == innerLane) return true;
            }
        }
        if (a.To == b.To && (graph.Crossover(a.Exit).x >= 0 || graph.Crossover(b.Exit).x >= 0 ||
            graph.Sibling(a.Exit) == b.Exit)) return false;
        if (a.From == b.From) return true; // Distinct approach lanes and independent exits.
        if (((int)a.From + 2) % 4 != (int)b.From) return false;
        if (a.To == b.To && (a.Turn == 1 && b.Turn == 3 || a.Turn == 3 && b.Turn == 1))
        {
            int curb = a.Turn == 3 ? a.Exit : b.Exit, inner = a.Turn == 1 ? a.Exit : b.Exit;
            if (graph.IsPocket(inner) && graph.Sibling(inner) >= 0) inner = graph.Sibling(inner);
            if (inner != curb + 2 || graph.OtherLane(curb) != inner) return false;
            if (a.Inside && b.Inside && !a.Staged && !b.Staged) ++independentTurns;
            return true;
        }
        // A released left must still yield to opposing through traffic.
        return a.Staged || b.Staged || (a.Turn == 1) == (b.Turn == 1);
    }

    public void AssertCoverage()
    {
        int cycled = 0;
        for (int road = 0; road < history.Length; ++road)
        {
            if (history[road].Seen == 0) continue;
            Assert.AreEqual(0x3f, history[road].Seen, $"Road {road} did not complete both signal directions.");
            ++cycled;
        }
        UnityEngine.Debug.Log($"SIGNAL TIMING {cycled} junctions cycled, {clearances} complete all-red intervals, " +
            $"longest sampled all-red {maxAllRed:F3} s at 125 ms sample spacing.");
        Assert.AreEqual(16, cycled);
        Assert.GreaterOrEqual(clearances, cycled * 2);
        UnityEngine.Debug.Log($"CITY YELLOW {yellowEntries.Count} bumpers observed across the line including " +
            $"{yellowLefts.Count} left turns first seen entering on yellow.");
        Assert.Greater(yellowLefts.Count, 0, "No left turns took a gap on yellow.");
        UnityEngine.Debug.Log($"CITY GRANTS peak {maxGrants} grants, {maxInside} cars inside one junction, " +
            $"{platoonSamples} through platoon samples, {concurrentTurns} alongside turns. " +
            $"Staged {stagedLeft.Count} left and {stagedRight.Count} right turns, {released.Count} observed proceeding. " +
            $"{clearedEntries} entry clearance checks, {walkingBehind} with pedestrians on the cleared arm.");
        Assert.Greater(clearedEntries, 0);
        UnityEngine.Debug.Log($"CITY PATHS {staggered} staggered through pairs approaching a merge, " +
            $"{trailingWalks} observations of a walker past a reserved through lane.");
        Assert.Greater(staggered, 0, "Expected staggered through movements before a merge.");
        Assert.Greater(concurrentTurns, 0, "Expected a straight platoon alongside a turn inside the same junction.");
        Assert.Greater(stagedLeft.Count, 0);
        Assert.Greater(stagedRight.Count, 0);
        Assert.Greater(released.Count, 0);
        UnityEngine.Debug.Log($"CITY YIELDS {independentTurns} samples with opposing turns using separate lanes, " +
            $"{sharedWalkSamples} with a turn and a walker clear of its lane on the same arm.");
        Assert.Greater(independentTurns, 0);
        Assert.Greater(sharedWalkSamples, 0);
        UnityEngine.Debug.Log($"CROSSWALKS {samples} samples, {moved.Count}/{previous.Count} walkers moved, " +
            $"{waitingSamples} waiting observations at {waitedAt.Count} signals, {crossings} crossings at " +
            $"{finishedAt.Count} signals, {redTurns.Count} right turns on red, {clearanceChecks} clearance checks. " +
            $"{movingTogether} moving pedestrian observations alongside parallel cars at {sharedAt.Count} junctions. " +
            $"Parked cars checked against {parkedCarChecks} vehicles and {parkedWalkerChecks} pedestrians.");
        Assert.GreaterOrEqual(guests.Count, 106, "Expected visitor trips from across the city.");
        Assert.GreaterOrEqual(guests.Count - CountStationaryGuests(), 106, "Too few planned walkers moved.");
        Assert.AreEqual(16, waitedAt.Count, "Expected pedestrians waiting at each closed crossing.");
        Assert.AreEqual(16, finishedAt.Count, "Expected completed crossings at every signal.");
        Assert.Greater(movingTogether, 0, "No pedestrian moved across a junction alongside a moving straight car.");
        Assert.Greater(redTurns.Count, 0, "No vehicle crossed a red stop line with a right-turn grant.");
        Assert.Greater(clearanceChecks, 0L);
        Assert.Greater(parkedCarChecks, 0L);
        Assert.Greater(parkedWalkerChecks, 0L);
    }

    int CountStationaryGuests()
    {
        int count = 0;
        foreach (var guest in guests) if (!moved.Contains(guest)) ++count;
        return count;
    }
}
#endif
