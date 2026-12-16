using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;

/// <summary>Managed authoring pass. Only the packed arrays survive in the player.</summary>
public static class RoadGraphBuilder
{
    // Both the editor preview and the baker use the same validation and matching.
    // The caller owns the result until it is registered with a baker.
    public static BlobAssetReference<RoadGraph> Build(IEnumerable<RoadAuthoring> source,
        float tolerance, Allocator allocator, RoadNetworkAuthoring network = null)
    {
        if (!math.isfinite(tolerance) || tolerance < 0.001f)
            throw new InvalidOperationException("Connection tolerance must be at least 0.001 m.");

        var roads = new List<RoadAuthoring>(source);
        if (roads.Count == 0)
            throw new InvalidOperationException("Add at least one active road under the network.");

        // Entity creation order and sibling order can both change on an incremental bake.
        roads.Sort((a, b) => Compare(a.transform.position, b.transform.position));
        var tiles = new RoadTile[roads.Count];
        var lanes = new List<RoadLane>();
        var samples = new List<RoadSample>();
        var ports = new List<Ports>();
        var entrances = new Dictionary<int3, List<int>>();

        for (int i = 0; i < roads.Count; ++i)
        {
            var road = roads[i];
            float3 center = road.transform.position;
            if (!math.all(math.isfinite(center)) || (i > 0 && center.Equals(tiles[i - 1].Center)))
                throw new InvalidOperationException($"Road '{road.name}' has an invalid or duplicate center at {center}.");
            if (road.speedLimit <= 0 || road.speedLimit > ushort.MaxValue)
                throw new InvalidOperationException($"Road '{road.name}' needs a positive speed limit up to {ushort.MaxValue} km/h.");
            if (road.Paths == null || road.Paths.Length == 0 || road.Paths.Length > ushort.MaxValue)
                throw new InvalidOperationException($"Road '{road.name}' needs 1 to {ushort.MaxValue} paths.");

            tiles[i] = new RoadTile
            {
                Center = center,
                Type = road.roadType,
                ClosedExitMask = road.closedDirection == RoadAxis.None ? (byte)0 :
                    DirectionByteCodec.ToMask((RoadDirection)((int)road.closedDirection - 1)),
                SpeedLimitKph = (ushort)road.speedLimit,
                FirstLane = lanes.Count,
                LaneCount = (ushort)road.Paths.Length
            };

            bool matchedClosure = false;
            foreach (var path in road.Paths)
            {
                var lane = ReadLane(road, i, path, samples, out var ends);
                matchedClosure |= tiles[i].Closed(lane);
                var cell = Cell(ends.Start, tolerance);
                if (!entrances.TryGetValue(cell, out var bucket))
                    entrances.Add(cell, bucket = new List<int>());

                foreach (int other in bucket)
                    if (lanes[other].RoadIndex == i && ports[other].Start.Equals(ends.Start)
                        && ports[other].End.Equals(ends.End))
                        throw new InvalidOperationException($"Duplicate movement on '{road.name}', path '{path.pathName}'.");

                bucket.Add(lanes.Count);
                ports.Add(ends);
                lanes.Add(lane);
            }
            if (road.closedDirection != RoadAxis.None && (!matchedClosure ||
                road.closedDirection > RoadAxis.West || road.roadType != RoadAuthoring.RoadType.Straight))
                throw new InvalidOperationException($"Choose a travel direction on a straight road for the closure on '{road.name}'.");
        }

        var successors = new List<int>();
        for (int i = 0; i < lanes.Count; ++i)
        {
            var lane = lanes[i];
            lane.FirstSuccessor = successors.Count;
            var exit = ports[i];
            var cell = Cell(exit.End, tolerance);
            int nextRoad = -1;
            // Search neighbouring cells too. An endpoint just across a bin boundary
            // can be closer than one in the same cell, including at negative coordinates.
            for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
            for (int z = -1; z <= 1; ++z)
            {
                if (!entrances.TryGetValue(cell + new int3(x, y, z), out var bucket)) continue;
                foreach (int j in bucket)
                {
                    int candidate = lanes[j].RoadIndex;
                    if (candidate == lane.RoadIndex || !exit.ConnectsTo(ports[j], tolerance)) continue;
                    if (nextRoad != -1 && nextRoad != candidate)
                        throw new InvalidOperationException($"Ambiguous exit from '{roads[lane.RoadIndex].name}' at {exit.End}. " +
                            $"Both '{roads[nextRoad].name}' and '{roads[candidate].name}' match.");
                    nextRoad = candidate;
                    successors.Add(j);
                }
            }

            // A through lane may lead to multiple authored turns on the same junction.
            lane.SuccessorCount = checked((ushort)(successors.Count - lane.FirstSuccessor));
            successors.Sort(lane.FirstSuccessor, lane.SuccessorCount, null);
            lanes[i] = lane;
        }

        bool fiveLane = network && network.fiveLane;
        int[] branches = null;
        byte[] crossovers = null;
        if (fiveLane)
            branches = FiveLaneBaker.Expand(tiles, ref lanes, ref samples, ref successors, out crossovers);
        else if (network && network.turnPockets)
            branches = TurnPocketBaker.Expand(tiles, ref lanes, ref samples, ref successors);

        // Boundary lanes are static. Discover them once instead of scanning the
        // entire graph for each new trip.
        var incoming = new bool[lanes.Count];
        foreach (int next in successors) incoming[next] = true;
        var starts = new List<int>();
        var exits = new List<int>();
        for (int i = 0; i < lanes.Count; ++i)
        {
            if (tiles[lanes[i].RoadIndex].Closed(lanes[i])) continue;
            if (!incoming[i] && lanes[i].SuccessorCount > 0) starts.Add(i);
            if (incoming[i] && lanes[i].SuccessorCount == 0) exits.Add(i);
        }

        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Roads, tiles);
        builder.Construct(ref graph.Lanes, lanes.ToArray());
        builder.Construct(ref graph.Samples, samples.ToArray());
        builder.Construct(ref graph.Successors, successors.ToArray());
        builder.Construct(ref graph.Entrances, starts.ToArray());
        builder.Construct(ref graph.Exits, exits.ToArray());
        if (Array.Exists(tiles, tile => tile.ClosedExitMask != 0))
        {
            // A boundary that used to serve every exit may now be cut off.
            // Traverse once per entrance at bake time, never per departure.
            var reached = new int[lanes.Count];
            var queue = new Queue<int>();
            byte[] blocked = null;
            for (int i = 0; i < starts.Count; ++i)
            {
                queue.Enqueue(starts[i]);
                reached[starts[i]] = i + 1;
                while (queue.Count > 0)
                {
                    var lane = lanes[queue.Dequeue()];
                    for (int j = 0; j < lane.SuccessorCount; ++j)
                    {
                        int id = successors[lane.FirstSuccessor + j];
                        if (reached[id] == i + 1 || tiles[lanes[id].RoadIndex].Closed(lanes[id])) continue;
                        reached[id] = i + 1;
                        queue.Enqueue(id);
                    }
                }
                for (int j = 0; j < exits.Count; ++j)
                {
                    if (reached[exits[j]] == i + 1) continue;
                    blocked ??= new byte[checked(starts.Count * exits.Count + 7) / 8];
                    int bit = i * exits.Count + j;
                    blocked[bit >> 3] |= (byte)(1 << (bit & 7));
                }
            }
            if (blocked != null) builder.Construct(ref graph.BlockedTrips, blocked);
        }
        graph.FiveLane = fiveLane;
        if (branches != null) builder.Construct(ref graph.TurnBranches, branches);
        if (fiveLane) builder.Construct(ref graph.CrossoverStarts, crossovers);
        else
        {
            var changes = LaneChangeBaker.FindLinks(tiles, lanes, samples);
            if (changes.Length > 0) builder.Construct(ref graph.LaneChanges, changes);
        }
        graph.LoopEntrance = graph.LoopExit = -1;
        if (network && network.loopStart)
        {
            int tile = roads.IndexOf(network.loopStart);
            if (tile < 0 || tiles[tile].Type != RoadAuthoring.RoadType.Straight)
                throw new InvalidOperationException("Choose an active straight in this network as the loop start.");
            int[] loop = TraceBlock(tile, network.loopDirection, tiles, lanes, successors, starts, branches, crossovers,
                out graph.LoopEntrance, out graph.LoopExit);
            foreach (int id in loop)
                if (tiles[lanes[id].RoadIndex].Closed(lanes[id]))
                    throw new InvalidOperationException("The selected circuit crosses a vehicle closure.");
            builder.Construct(ref graph.ClockwiseLoop, loop);
        }
        return builder.CreateBlobAssetReference<RoadGraph>(allocator);
    }

    // Trace from the authored lane by topology. Nothing in the runtime relies on
    // road names, grid spacing, scene coordinates or the order of prefab children.
    static int[] TraceBlock(int tile, RoadDirection heading, RoadTile[] tiles, List<RoadLane> lanes,
        List<int> links, List<int> entrances, int[] branches, byte[] crossovers, out int feeder, out int exit)
    {
        int start = lanes.FindIndex(lane => lane.RoadIndex == tile &&
            DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out _) && to == heading);
        if (start < 0) throw new InvalidOperationException("No lane travels in the selected loop direction.");

        int Next(int id, bool turnRight)
        {
            var lane = lanes[id];
            int next = -1;
            for (int i = 0; i < lane.SuccessorCount; ++i)
            {
                int candidate = links[lane.FirstSuccessor + i];
                // A left pocket shares its sibling's street heading but cannot
                // continue straight or take the circuit's right turn.
                if ((branches != null && branches[candidate] < 0) ||
                    (crossovers != null && crossovers[candidate] != 0)) continue;
                var movement = lanes[candidate];
                DirectionByteCodec.TryUnpack(movement.DirectionKey, out var to, out var from);
                bool turn = turnRight && tiles[movement.RoadIndex].Type == RoadAuthoring.RoadType.Intersection;
                if (((int)to - (int)from + 4) % 4 != (turn ? 3 : 2)) continue;
                if (next >= 0) throw new InvalidOperationException("The loop has ambiguous outgoing lanes.");
                next = candidate;
            }
            return next;
        }

        var path = new List<int>();
        var visited = new HashSet<int>();
        int turns = 0, current = start;
        while (current >= 0 && visited.Add(current))
        {
            path.Add(current);
            if (tiles[lanes[current].RoadIndex].Type == RoadAuthoring.RoadType.Intersection) ++turns;
            current = Next(current, true);
        }
        if (current != start || turns != 4)
            throw new InvalidOperationException("The clockwise route must return to its start after four right turns.");

        feeder = -1;
        foreach (int entry in entrances)
        {
            current = entry;
            for (int i = 0; i < lanes.Count && current >= 0 && current != start; ++i)
                current = Next(current, false);
            if (current != start) continue;
            feeder = entry;
            break;
        }
        exit = start;
        for (int i = 0; i < lanes.Count && exit >= 0 && lanes[exit].SuccessorCount > 0; ++i)
            exit = Next(exit, false);
        // On return the last right turn can feed a crossover instead of the
        // outer lane. Pick the terminal reachable from its left pocket.
        int returnLane = start;
        if (crossovers != null && branches[start + 2] > 0)
        {
            int pocket = branches[start + 2] - 1;
            var lastTurn = lanes[path[path.Count - 2]];
            for (int i = 0; i < lastTurn.SuccessorCount; ++i)
            {
                int next = links[lastTurn.FirstSuccessor + i];
                if (crossovers[next] == 0) continue;
                var crossing = lanes[next];
                if (links.IndexOf(pocket, crossing.FirstSuccessor, crossing.SuccessorCount) >= 0)
                    returnLane = pocket;
            }
        }
        // On an interior block the nearest city boundaries may require turns.
        if (returnLane != start || feeder < 0 || exit < 0 || lanes[exit].SuccessorCount > 0)
        {
            // The first and last tiles in sort order can be on the far side of
            // the city. Measure both feeder legs once, including one-way streets.
            var incoming = new List<int>[lanes.Count];
            for (int i = 0; i < lanes.Count; ++i)
            {
                var lane = lanes[i];
                for (int j = 0; j < lane.SuccessorCount; ++j)
                    (incoming[links[lane.FirstSuccessor + j]] ??= new List<int>()).Add(i);
            }
            int[] Distances(int origin, bool reverse)
            {
                var distance = new int[lanes.Count];
                Array.Fill(distance, -1);
                var queue = new Queue<int>();
                distance[origin] = 0;
                queue.Enqueue(origin);
                while (queue.Count > 0)
                {
                    int id = queue.Dequeue();
                    var lane = lanes[id];
                    int count = reverse ? incoming[id]?.Count ?? 0 : lane.SuccessorCount;
                    for (int j = 0; j < count; ++j)
                    {
                        int next = reverse ? incoming[id][j] : links[lane.FirstSuccessor + j];
                        if (distance[next] >= 0) continue;
                        distance[next] = distance[id] + 1;
                        queue.Enqueue(next);
                    }
                }
                return distance;
            }
            var inbound = Distances(start, true);
            var outbound = Distances(returnLane, false);
            int best = int.MaxValue;
            feeder = exit = -1;
            foreach (int entry in entrances)
            {
                if (inbound[entry] < 0 || inbound[entry] >= best) continue;
                for (int i = 0; i < lanes.Count; ++i)
                {
                    if (lanes[i].SuccessorCount != 0 || lanes[i].RoadIndex == lanes[entry].RoadIndex ||
                        outbound[i] < 0 || inbound[entry] + outbound[i] >= best) continue;
                    best = inbound[entry] + outbound[i];
                    feeder = entry;
                    exit = i;
                }
            }
            if (exit < 0) throw new InvalidOperationException("No through route connects the circuit to the boundary.");
        }
        return path.ToArray();
    }

    struct Ports
    {
        public float3 Start, End;
        public float3 FirstTangent, LastTangent;
        public float3 EntrySide, ExitSide;

        public bool ConnectsTo(Ports next, float tolerance)
        {
            return math.distancesq(End, next.Start) <= tolerance * tolerance
                && math.dot(ExitSide, next.EntrySide) < -0.99f
                && math.dot(LastTangent, next.FirstTangent) > 0.9f;
        }
    }

    static RoadLane ReadLane(RoadAuthoring road, int index, RoadAuthoring.MovePathAuthoring path,
        List<RoadSample> samples, out Ports ports)
    {
        var nodes = path.moveNodeTransforms;
        string label = $"Road '{road.name}', path '{path.pathName}'";
        if (nodes == null || nodes.Length < 2 || nodes.Length > ushort.MaxValue)
            throw new InvalidOperationException($"{label} needs 2 to {ushort.MaxValue} nodes.");

        int first = samples.Count;
        float length = 0;
        for (int n = 0; n < nodes.Length; ++n)
        {
            if (!nodes[n]) throw new InvalidOperationException($"{label} is missing node {n}.");
            float3 position = nodes[n].position;
            if (!math.all(math.isfinite(position)))
                throw new InvalidOperationException($"{label} has a non-finite position at node {n}.");
            if (n > 0)
            {
                float distance = math.distance(position, samples[first + n - 1].Position);
                if (distance < 0.001f || !math.isfinite(distance))
                    throw new InvalidOperationException($"{label} has a degenerate segment at node {n}.");
                length += distance;
            }
            samples.Add(new RoadSample { Position = position, Distance = length });
        }

        int last = samples.Count - 1;
        var axis = VehiclePose.AxisOf(samples[first + 1].Position - samples[first].Position);
        for (int n = first + 2; n <= last && axis != RoadAxis.None; ++n)
            if (VehiclePose.AxisOf(samples[n].Position - samples[n - 1].Position) != axis)
                axis = RoadAxis.None;
        ports = new Ports
        {
            Start = samples[first].Position,
            End = samples[last].Position,
            FirstTangent = math.normalize(samples[first + 1].Position - samples[first].Position),
            LastTangent = math.normalize(samples[last].Position - samples[last - 1].Position),
            EntrySide = Side(road.transform, path.directionFrom),
            ExitSide = Side(road.transform, path.directionTo)
        };

        if (math.dot(ports.FirstTangent, -ports.EntrySide) < 0.9f ||
            math.dot(ports.LastTangent, ports.ExitSide) < 0.9f)
            throw new InvalidOperationException($"{label} does not follow its local entry and exit sides. Check node order and directions.");

        return new RoadLane
        {
            RoadIndex = index,
            FirstSample = first,
            SampleCount = (ushort)nodes.Length,
            Length = length,
            Axis = axis,
            SpeedLimitKph = (ushort)road.speedLimit,
            DirectionKey = DirectionByteCodec.Pack(Cardinal(ports.ExitSide), Cardinal(ports.EntrySide))
        };
    }

    static float3 Side(Transform tile, RoadDirection direction)
    {
        Vector3 side = direction switch
        {
            RoadDirection.North => Vector3.forward,
            RoadDirection.East => Vector3.right,
            RoadDirection.South => Vector3.back,
            RoadDirection.West => Vector3.left,
            _ => throw new InvalidOperationException($"Unknown road direction on '{tile.name}'.")
        };
        return tile.TransformDirection(side);
    }

    static RoadDirection Cardinal(float3 side)
    {
        if (math.abs(side.z) >= math.abs(side.x))
            return side.z >= 0 ? RoadDirection.North : RoadDirection.South;
        return side.x >= 0 ? RoadDirection.East : RoadDirection.West;
    }

    static int Compare(Vector3 a, Vector3 b)
    {
        int order = a.x.CompareTo(b.x);
        if (order == 0) order = a.z.CompareTo(b.z);
        return order != 0 ? order : a.y.CompareTo(b.y);
    }

    static int3 Cell(float3 position, float size) => (int3)math.floor(position / size);
}
