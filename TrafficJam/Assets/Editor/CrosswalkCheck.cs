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
    readonly EntityManager em;
    EntityQuery walkers, parked;
    BlobAssetReference<RoadGraph> roads;
    BlobAssetReference<PedestrianGraph> paths;
    readonly Dictionary<Entity, (PedestrianState State, float3 Position)> previous = new();
    readonly HashSet<Entity> moved = new();
    readonly HashSet<Entity> ambient = new();
    readonly HashSet<int> waitedAt = new(), finishedAt = new(), previouslyOpen = new();
    readonly HashSet<(uint Trip, int RouteIndex)> redTurns = new();
    int samples, waitingSamples, crossings;
    long clearanceChecks, parkedCarChecks, parkedWalkerChecks;

    public CrosswalkCheck(EntityManager em)
    {
        this.em = em;
        using var network = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        using var pedestrianNetwork = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianNetwork>());
        roads = network.GetSingleton<RoadNetwork>().Graph;
        paths = pedestrianNetwork.GetSingleton<PedestrianNetwork>().Graph;
        Assert.IsTrue(roads.IsCreated && paths.IsCreated, "The city needs both road and pedestrian graphs.");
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
            if (segment.RoadIndex < 0) continue;
            var junction = graph.Roads[segment.RoadIndex];
            Assert.AreEqual(RoadAuthoring.RoadType.Intersection, junction.Type);
            float2 delta = (segment.Start.xz + segment.End.xz) * 0.5f - junction.Center.xz;
            RoadDirection side = math.abs(delta.x) > math.abs(delta.y)
                ? (delta.x > 0 ? RoadDirection.East : RoadDirection.West)
                : (delta.y > 0 ? RoadDirection.North : RoadDirection.South);
            bool supported = false;
            for (int n = 0; n < junction.LaneCount; ++n)
                if (DirectionByteCodec.TryUnpack(graph.Lanes[junction.FirstLane + n].DirectionKey,
                    out var to, out _) && to == side) supported = true;
            Assert.IsTrue(supported);
            Assert.That(math.length(delta), Is.InRange(8f, 9.5f));
            arms.Add((segment.RoadIndex, side));
        }
        Assert.AreEqual(53, arms.Count, "Expected a crosswalk across every street arm.");
    }

    public void Sample(NativeArray<Entity> cars, Dictionary<int, JunctionSignal> byRoad)
    {
        ++samples;
        foreach (var signal in byRoad.Values)
        {
            if (signal.WalkOpen && !signal.PedestriansActive)
                Assert.Fail($"Walk opened without pedestrian protection on road {signal.RoadIndex}.");
            if (signal.PedestriansActive && (signal.NorthSouth != LightState.Red ||
                signal.EastWest != LightState.Red || signal.OccupantTripId != 0 ||
                signal.SecondTripId != 0 || signal.RightOnRedTripId != 0))
                Assert.Fail($"Traffic and pedestrians released together on road {signal.RoadIndex}.");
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
        previouslyOpen.Clear();
        foreach (var signal in byRoad.Values)
            if (signal.WalkOpen) previouslyOpen.Add(signal.RoadIndex);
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
        if (state.Crossing)
        {
            if (!byRoad.TryGetValue(road, out var signal) || !signal.PedestriansActive)
                Assert.Fail($"Pedestrian {walker} crossed road {road} without protection.");
            // The walk window can close between samples. Those already inside may finish.
            if (seen && (changed || !last.State.Crossing) && !signal.WalkOpen && !previouslyOpen.Contains(road))
                Assert.Fail($"Pedestrian {walker} started under a closed walk signal on road {road}.");
        }
        else if (road >= 0)
        {
            if (!byRoad.TryGetValue(road, out var signal) || state.Distance > Tolerance)
                Assert.Fail($"Pedestrian {walker} advanced into crosswalk {road} without entering it.");
            if (seen && !changed && !last.State.Crossing && !signal.WalkOpen && !previouslyOpen.Contains(road))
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
        if (!signal.HasGrant(trip.Id) || signal.PedestriansActive)
            Assert.Fail($"Trip {trip.Id} occupies road {lane.RoadIndex} without a safe grant.");
        if (index <= car.RouteIndex) return; // Only the front bumper establishes a new entry.
        if (!DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
            Assert.Fail($"Invalid junction movement for trip {trip.Id}.");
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
        UnityEngine.Debug.Log($"CROSSWALKS {samples} samples, {moved.Count}/{previous.Count} walkers moved, " +
            $"{waitingSamples} waiting observations at {waitedAt.Count} signals, {crossings} crossings at " +
            $"{finishedAt.Count} signals, {redTurns.Count} right turns on red, {clearanceChecks} clearance checks. " +
            $"Parked cars checked against {parkedCarChecks} vehicles and {parkedWalkerChecks} pedestrians.");
        Assert.AreEqual(106, ambient.Count, "Expected two capsules per walking circuit.");
        Assert.IsTrue(ambient.IsSubsetOf(moved), "Some background pedestrians never moved.");
        Assert.AreEqual(16, waitedAt.Count, "Expected pedestrians waiting at each closed crossing.");
        Assert.AreEqual(16, finishedAt.Count, "Expected completed crossings at every signal.");
        Assert.Greater(redTurns.Count, 0, "No vehicle crossed a red stop line with a right-turn grant.");
        Assert.Greater(clearanceChecks, 0L);
        Assert.Greater(parkedCarChecks, 0L);
        Assert.Greater(parkedWalkerChecks, 0L);
    }
}
#endif
