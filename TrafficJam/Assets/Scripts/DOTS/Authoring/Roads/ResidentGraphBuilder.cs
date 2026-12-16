using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

/// <summary>Bakes destination actions and directed travel times in the same order as the access buffer.</summary>
public static class ResidentGraphBuilder
{
    public static BlobAssetReference<PersonDomain> Build(ref RoadGraph roads, ResidentAuthoring settings,
        List<PlaceAccess> access, Allocator allocator, BlobAssetReference<PedestrianGraph> paths = default,
        float speed = 1.6f)
    {
        access.Clear();
        if (!settings || settings.population < 1 || !math.isfinite(settings.needInterval) || settings.needInterval <= 0f ||
            !math.isfinite(settings.activitySeconds) || settings.activitySeconds <= 0f)
            throw new InvalidOperationException("Resident population, need interval and activity duration must be positive.");
        int count = settings.places?.Length ?? 0;
        if (count < 4 || count > GoapPlanner.MaxPlaces)
            throw new InvalidOperationException($"Assign between 4 and {GoapPlanner.MaxPlaces} resident destinations.");

        var network = settings.GetComponent<RoadNetworkAuthoring>();
        var used = new HashSet<RoadAuthoring>();
        var gates = new PlaceAccess[count];
        var actions = new PlaceAction[count];
        PersonFact available = PersonFact.None;
        for (int i = 0; i < count; ++i)
        {
            var place = settings.places[i];
            var road = place.road;
            if (!road || !road.isActiveAndEnabled || road.GetComponentInParent<RoadNetworkAuthoring>() != network)
                throw new InvalidOperationException($"Destination {i} needs an active road in this network.");
            var curbRoad = place.curbRoad ? place.curbRoad : road;
            if (!used.Add(curbRoad))
                throw new InvalidOperationException($"Road '{curbRoad.name}' has more than one destination.");
            gates[i] = !string.IsNullOrEmpty(place.buildingId) ? Curb(ref roads, place, paths.IsCreated) : new PlaceAccess
            {
                Kind = place.type,
                Entrance = BoundaryLane(ref roads, ref roads.Entrances, road, "entrance"),
                Exit = BoundaryLane(ref roads, ref roads.Exits, road, "exit")
            };
            if (curbRoad != road)
            {
                if (!paths.IsCreated || !gates[i].Curbside || !curbRoad.isActiveAndEnabled ||
                    curbRoad.GetComponentInParent<RoadNetworkAuthoring>() != network)
                    throw new InvalidOperationException($"Destination {i} needs a connected sidewalk to its alternate curb.");
                var door = gates[i].Door;
                place.road = curbRoad;
                gates[i] = Curb(ref roads, place, true);
                gates[i].Door = door;
            }
            actions[i] = ActionFor(place.type, settings.activitySeconds);
            available |= actions[i].Adds;
        }
        if (available != (PersonFact.Rested | PersonFact.Paid | PersonFact.Fed | PersonFact.Entertained))
            throw new InvalidOperationException("Include a House, Factory, Stadium and either a Restaurant or GroceryStore.");

        var travel = new float[count * count];
        var seconds = new float[roads.Lanes.Length];
        for (int from = 0; from < count; ++from)
        {
            MeasureTrips(ref roads, gates[from].Entrance, seconds);
            for (int to = 0; to < count; ++to)
            {
                if (from == to) continue; // Staying at a place requires no road trip.
                float cost = seconds[gates[to].Exit];
                if (!math.isfinite(cost))
                    throw new InvalidOperationException($"No legal route from '{settings.places[from].road.name}' " +
                        $"to '{settings.places[to].road.name}'. Check the directed road connections.");
                if (gates[from].Curbside) cost -= LaneSeconds(ref roads, gates[from].Entrance) * 0.5f;
                if (gates[to].Curbside) cost -= LaneSeconds(ref roads, gates[to].Exit) * 0.5f;
                if (paths.IsCreated && gates[from].Curbside && gates[to].Curbside)
                {
                    float pace = math.max(0.5f, speed);
                    if (WalkRouting.TryDistance(ref paths.Value, gates[from].Door, gates[to].Door, out float metres)
                        && metres <= settings.maxWalkDistance && metres > 0)
                    {
                        gates[from].WalkMask |= (ushort)(1 << to);
                        cost = metres / pace;
                    }
                    else cost += settings.pickupSeconds + (math.distance(gates[from].Door, gates[from].Curb) +
                                  math.distance(gates[to].Curb, gates[to].Door)) / pace;
                }
                travel[from * count + to] = cost;
            }
        }

        using var builder = new BlobBuilder(Allocator.Temp);
        ref var domain = ref builder.ConstructRoot<PersonDomain>();
        builder.Construct(ref domain.Places, actions);
        builder.Construct(ref domain.TravelSeconds, travel);
        // Resolve blob offsets before asking the same planner used by standalone simulations.
        using var source = builder.CreateBlobAssetReference<PersonDomain>(Allocator.Temp);
        var retries = new byte[actions.Length * 6];
        builder.Construct(ref domain.NextActivity, GoapPlanner.Compile(ref source.Value, retries));
        builder.Construct(ref domain.RetryActivity, retries);
        access.AddRange(gates);
        return builder.CreateBlobAssetReference<PersonDomain>(allocator);
    }

    public static BlobAssetReference<WalkRoutes> BakeWalks(BlobAssetReference<PedestrianGraph> graph,
        List<PlaceAccess> places, Allocator allocator)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var table = ref builder.ConstructRoot<WalkRoutes>();
        var paths = new WalkPath[places.Count * PlaceAccess.Slots];
        var steps = new List<WalkStep>();
        var origins = new List<float2>();
        using var route = new NativeList<WalkStep>(Allocator.Temp);
        for (int i = 0; i < places.Count; ++i)
        {
            var from = places[i];
            if (!from.Curbside) continue;
            for (int j = 0; j < places.Count; ++j)
                if ((from.WalkMask & (1 << j)) != 0)
                    Add(i, j, from.Door, places[j].Door);
            if (math.distancesq(from.Door, from.Curb) <= 1) continue;
            Add(i, PlaceAccess.ToCurb, from.Door, from.Curb);
            Add(i, PlaceAccess.FromCurb, from.Curb, from.Door);
        }
        builder.Construct(ref table.Paths, paths);
        if (steps.Count != 0) builder.Construct(ref table.Steps, steps.ToArray());
        if (origins.Count != 0) builder.Construct(ref table.Origins, origins.ToArray());
        return builder.CreateBlobAssetReference<WalkRoutes>(allocator);

        void Add(int origin, int target, float3 start, float3 end)
        {
            if (!WalkRouting.TryPlan(ref graph.Value, start, end, route, out float distance, out float metres)
                || metres <= 0.001f)
                throw new InvalidOperationException($"Missing sidewalk access at building {origin + 1}.");
            var first = graph.Value.Segments[route[0].Segment];
            var point = math.lerp(first.Start, first.End, distance / first.Length).xz;
            int index = origins.FindIndex(p => math.distancesq(p, point) < 0.0001f);
            if (index < 0)
            {
                index = origins.Count;
                origins.Add(point);
            }
            paths[PlaceAccess.WalkKey(origin, target) - 1] = new WalkPath
            {
                First = steps.Count, Count = route.Length, Distance = distance, Origin = index
            };
            for (int k = 0; k < route.Length; ++k) steps.Add(route[k]);
        }
    }

    static PlaceAccess Curb(ref RoadGraph roads, ResidentAuthoring.Place place, bool walking)
    {
        float3 center = place.road.transform.position;
        float3 building = place.buildingPosition;
        for (int i = 0; i < roads.Roads.Length; ++i)
        {
            var tile = roads.Roads[i];
            if (!tile.Center.Equals(center) || tile.Type != RoadAuthoring.RoadType.Straight ||
                !RoadNetworkAuthoring.HasTwoCurbLanes(ref roads, tile)) continue;
            for (int id = tile.FirstLane; id < tile.FirstLane + 2; ++id)
            {
                var lane = roads.Lanes[id];
                if (tile.Closed(lane)) continue;
                VehiclePose.Sample(ref roads, id, lane.Length * 0.5f, out var midpoint, out var rotation);
                float3 right = math.mul(rotation, new float3(1, 0, 0));
                if (math.dot(building - center, right) <= 0 || lane.Length < 19.9f) continue;
                float scale = roads.FiveLane ? 1.5f : 1f;
                float3 curb = center + right * (8.4f * scale);
                float3 forward = math.forward(rotation);
                float offset = math.clamp(math.dot(building - center, forward), -9f * scale, 9f * scale);
                return new PlaceAccess
                {
                    Entrance = id, Exit = id, Kind = place.type, Curbside = true, Curb = curb,
                    Door = walking ? curb + forward * offset : curb
                };
            }
        }
        throw new InvalidOperationException($"Choose a two-way straight beside the {place.type}.");
    }

    static PlaceAction ActionFor(Destination.Type type, float seconds)
    {
        var action = new PlaceAction { Seconds = seconds };
        switch (type)
        {
            case Destination.Type.House: action.Adds = PersonFact.Rested; break;
            case Destination.Type.Factory: action.Adds = PersonFact.Paid; break;
            case Destination.Type.Stadium: action.Adds = PersonFact.Entertained; break;
            case Destination.Type.Restaurant:
            case Destination.Type.GroceryStore:
                action.Requires = action.Removes = PersonFact.Paid;
                action.Adds = PersonFact.Fed;
                break;
            default: throw new InvalidOperationException($"No resident activity is defined for {type}.");
        }
        return action;
    }

    static int BoundaryLane(ref RoadGraph roads, ref BlobArray<int> boundary, RoadAuthoring road, string role)
    {
        // RoadGraphBuilder rejects duplicate centres and sorts tiles independently of hierarchy order.
        float3 center = road.transform.position;
        int result = -1;
        for (int i = 0; i < boundary.Length; ++i)
        {
            int lane = boundary[i];
            if (!roads.Roads[roads.Lanes[lane].RoadIndex].Center.Equals(center)) continue;
            if (result >= 0)
                throw new InvalidOperationException($"Road '{road.name}' has multiple {role} lanes.");
            result = lane;
        }
        if (result < 0) throw new InvalidOperationException($"Road '{road.name}' has no boundary {role} lane.");
        return result;
    }

    // One Dijkstra pass per entrance, including both boundary lanes in the driven distance.
    static void MeasureTrips(ref RoadGraph roads, int start, float[] seconds)
    {
        Array.Fill(seconds, float.PositiveInfinity);
        var queue = new SortedSet<(float Time, int Lane)>();
        seconds[start] = LaneSeconds(ref roads, start);
        queue.Add((seconds[start], start));
        while (queue.Count != 0)
        {
            var current = queue.Min;
            queue.Remove(current);
            if (current.Time > seconds[current.Lane]) continue;
            var lane = roads.Lanes[current.Lane];
            for (int i = 0; i < lane.SuccessorCount; ++i)
            {
                int next = roads.Successors[lane.FirstSuccessor + i];
                if (roads.Roads[roads.Lanes[next].RoadIndex].Closed(roads.Lanes[next])) continue;
                float time = current.Time + LaneSeconds(ref roads, next);
                if (time >= seconds[next]) continue;
                seconds[next] = time;
                queue.Add((time, next));
            }
        }
    }

    static float LaneSeconds(ref RoadGraph roads, int id)
    {
        var lane = roads.Lanes[id];
        return lane.Length * 3.6f / roads.Roads[lane.RoadIndex].SpeedLimitKph;
    }
}
