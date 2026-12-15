#if UNITY_INCLUDE_TESTS
using System;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using Footprint = TrafficClearanceCheck.Footprint;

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
    readonly HashSet<Entity> ambient = new();
    readonly HashSet<int> waitedAt = new(), finishedAt = new(), sharedAt = new();
    readonly byte[] previouslyOpen, previouslyBlocked, vehicleArms, parallelWalks;
    readonly HashSet<(uint Trip, int RouteIndex)> redTurns = new();
    int samples, waitingSamples, crossings, movingTogether;
    long clearanceChecks, parkedCarChecks, parkedWalkerChecks;

    public CrosswalkCheck(EntityManager em)
    {
        this.em = em;
        using var network = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        using var pedestrianNetwork = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianNetwork>());
        roads = network.GetSingleton<RoadNetwork>().Graph;
        settings = em.GetComponentData<TrafficSettings>(network.GetSingletonEntity());
        Assert.That(settings.ClearanceSeconds, Is.InRange(0.9f, 1.1f), "Expected about one second of all-red.");
        paths = pedestrianNetwork.GetSingleton<PedestrianNetwork>().Graph;
        Assert.IsTrue(roads.IsCreated && paths.IsCreated, "The city needs both road and pedestrian graphs.");
        int count = roads.Value.Roads.Length;
        history = new SignalHistory[count];
        previouslyOpen = new byte[count];
        previouslyBlocked = new byte[count];
        vehicleArms = new byte[count];
        parallelWalks = new byte[count];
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
                    $"{signal.OccupiedArms} and vehicle grants {signal.OccupantTripId}/{signal.SecondTripId}.");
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
        double now = em.World.Time.ElapsedTime;
        foreach (var signal in byRoad.Values)
        {
            int road = signal.RoadIndex;
            vehicleArms[road] = parallelWalks[road] = 0;
            if (signal.Phase == SignalPhase.Walk)
                Assert.Fail($"Road {road} entered a separate pedestrian phase.");
            CheckTiming(signal, now);
            if (signal.OpenArms != (ParallelArms(signal) & ~signal.VehicleArms))
                Assert.Fail($"Walk mask {signal.OpenArms} conflicts with {signal.Phase} on road {road}.");
            if ((signal.VehicleArms & (signal.OpenArms | signal.OccupiedArms)) != 0)
                Assert.Fail($"A vehicle grant conflicts with a protected crossing on road {road}.");
            if (signal.WalkOpen != (signal.OpenArms != 0) || signal.WalkOccupied != (signal.OccupiedArms != 0) ||
                signal.WalkRequested != (signal.RequestedArms != 0) ||
                signal.PedestriansActive != ((signal.OccupiedArms | (signal.OpenArms & signal.RequestedArms)) != 0))
                Assert.Fail($"Pedestrian flags disagree with crossing masks on road {road}.");
            if (signal.RightOnRedTripId != 0 && (signal.RightOnRedTripId != signal.OccupantTripId ||
                signal.SecondTripId != 0))
                Assert.Fail($"Conflicting right-on-red grant on road {signal.RoadIndex}.");
        }

        using var parkedCars = parked.ToEntityArray(Allocator.Temp);
        int count = cars.Length + parkedCars.Length;
        Span<Footprint> poses = count <= 128 ? stackalloc Footprint[count] : new Footprint[count];
        for (int i = 0; i < cars.Length; ++i)
        {
            var car = cars[i];
            var pose = CheckFootprint(car);
            poses[i] = pose;
            CheckVehicle(car, pose.HalfLength, byRoad);
        }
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
            if (em.HasComponent<PedestrianPopulationSystem.DemoWalker>(walker)) ambient.Add(walker);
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
            math.distance(position, math.lerp(segment.Start, segment.End, state.Distance / segment.Length)) > Tolerance)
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
            // Occupancy is sampled before walking. A walker entering on this tick
            // is protected by the open arm until the next occupancy snapshot.
            if (!byRoad.TryGetValue(road, out var signal) || ((signal.OpenArms | signal.OccupiedArms) & arm) == 0)
                Assert.Fail($"Pedestrian {walker} crossed arm {arm} of road {road} without protection.");
            if ((vehicleArms[road] & arm) != 0)
                Assert.Fail($"Pedestrian {walker} crossed a vehicle path on arm {arm} of road {road}.");
            bool advancing = seen && !changed && last.State.Crossing && state.Distance > last.State.Distance + Tolerance;
            if (advancing && (signal.OccupiedArms & arm) == 0)
                Assert.Fail($"Missing occupancy for pedestrian {walker} on arm {arm} of road {road}.");
            // A turn can clear and briefly open an arm before admission closes
            // between samples. The light may hold green for vehicle clearance.
            var aspect = (arm & EastWest) != 0 ? signal.NorthSouth : signal.EastWest;
            bool brieflyOpen = (previouslyBlocked[road] & signal.OccupiedArms & arm) != 0 &&
                (aspect == LightState.Yellow || (aspect == LightState.Green && (signal.Remaining <= 0 || signal.WalkClearing)));
            if (seen && (changed || !last.State.Crossing) && !brieflyOpen &&
                ((signal.OpenArms | previouslyOpen[road]) & arm) == 0)
                Assert.Fail($"Pedestrian {walker} started under a closed walk signal on arm {arm} of road {road}.");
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

    void CheckVehicle(Entity entity, float halfLength, Dictionary<int, JunctionSignal> byRoad)
    {
        var trip = em.GetComponentData<VehicleTrip>(entity);
        if (trip.Status != TripStatus.Driving) return;
        var car = em.GetComponentData<VehicleState>(entity);
        var route = em.GetBuffer<RouteLane>(entity, true);
        ref var lanes = ref roads.Value.Lanes;
        var lane = lanes[car.LaneId];
        int index = car.RouteIndex;
        // Check front and rear overhang as well as vehicles centred in the junction.
        if (!byRoad.ContainsKey(lane.RoadIndex))
        {
            if (car.Distance + halfLength > lane.Length + Tolerance && index + 1 < route.Length) ++index;
            else if (car.Distance < halfLength - Tolerance && index > 0) --index;
            else return;
            lane = lanes[route[index].LaneId];
        }
        if (!byRoad.TryGetValue(lane.RoadIndex, out var signal)) return;
        if (!signal.HasGrant(trip.Id))
            Assert.Fail($"Trip {trip.Id} occupies road {lane.RoadIndex} without a safe grant.");
        if (!DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
            Assert.Fail($"Invalid junction movement for trip {trip.Id}.");
        byte arms = (byte)((1 << (int)from) | (1 << (int)to));
        vehicleArms[lane.RoadIndex] |= arms;
        if ((signal.VehicleArms & arms) != arms || ((signal.OpenArms | signal.OccupiedArms) & arms) != 0)
            Assert.Fail($"Trip {trip.Id} conflicts with a protected crossing on road {lane.RoadIndex} " +
                $"({from} to {to}, open {signal.OpenArms}, occupied {signal.OccupiedArms}).");
        // Count real simultaneous movement, excluding reservations, stops, turns and overhangs.
        if (index == car.RouteIndex && car.Speed > 0f && signal.Allows(from))
        {
            if (arms == NorthSouth) parallelWalks[lane.RoadIndex] |= EastWest;
            if (arms == EastWest) parallelWalks[lane.RoadIndex] |= NorthSouth;
        }
        if (index <= car.RouteIndex) return; // Only the front bumper establishes a new entry.
        if (signal.Allows(from) && signal.RightOnRedTripId != trip.Id) return;

        bool ns = from == RoadDirection.North || from == RoadDirection.South;
        if (signal.RightOnRedTripId != trip.Id || ((int)to - (int)from + 4) % 4 != 3 ||
            (ns ? signal.NorthSouth : signal.EastWest) != LightState.Red ||
            (ns ? signal.EastWest : signal.NorthSouth) != LightState.Green)
            Assert.Fail($"Trip {trip.Id} crossed an invalid stop signal on road {lane.RoadIndex} ({from} to {to}).");
        redTurns.Add((trip.Id, index));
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
        UnityEngine.Debug.Log($"CROSSWALKS {samples} samples, {moved.Count}/{previous.Count} walkers moved, " +
            $"{waitingSamples} waiting observations at {waitedAt.Count} signals, {crossings} crossings at " +
            $"{finishedAt.Count} signals, {redTurns.Count} right turns on red, {clearanceChecks} clearance checks. " +
            $"{movingTogether} moving pedestrian observations alongside parallel cars at {sharedAt.Count} junctions. " +
            $"Parked cars checked against {parkedCarChecks} vehicles and {parkedWalkerChecks} pedestrians.");
        Assert.AreEqual(106, ambient.Count, "Expected two capsules per walking circuit.");
        Assert.IsTrue(ambient.IsSubsetOf(moved), "Some background pedestrians never moved.");
        Assert.AreEqual(16, waitedAt.Count, "Expected pedestrians waiting at each closed crossing.");
        Assert.AreEqual(16, finishedAt.Count, "Expected completed crossings at every signal.");
        Assert.Greater(movingTogether, 0, "No pedestrian moved across a junction alongside a moving straight car.");
        Assert.Greater(redTurns.Count, 0, "No vehicle crossed a red stop line with a right-turn grant.");
        Assert.Greater(clearanceChecks, 0L);
        Assert.Greater(parkedCarChecks, 0L);
        Assert.Greater(parkedWalkerChecks, 0L);
    }
}
#endif
