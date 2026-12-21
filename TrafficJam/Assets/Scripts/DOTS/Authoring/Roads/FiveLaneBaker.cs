using System;
using System.Collections.Generic;
using Unity.Mathematics;

/// <summary>Expand the authored city movements into rank-aligned paths on 30 metre tiles.</summary>
internal static class FiveLaneBaker
{
    const float HalfTile = 15f;
    public const float Spacing = 3.25f;

    // Use the same distances for route sampling and paint. A single tile
    // between two junctions must leave half its length for the opposite turn.
    public static int PocketLength(bool shortBlock) => shortBlock ? 15 : 24;
    public static int TaperLength(bool shortBlock) => shortBlock ? 9 : 15;
    enum Rank : byte { Center, Inner, Outer }

    readonly struct Path
    {
        public readonly int Source;
        public readonly Rank Entry, Exit;

        public Path(int source, Rank entry, Rank exit)
        {
            Source = source;
            Entry = entry;
            Exit = exit;
        }
    }

    public static int[] Expand(RoadTile[] tiles, ref List<RoadLane> lanes, ref List<RoadSample> samples,
        ref List<int> successors, out byte[] crossovers)
    {
        // The original graph already knows which arms of each junction exist.
        // Carry those exact movements across the expansion, including T junctions.
        int count = lanes.Count;
        var afterJunction = new bool[count];
        var beforeStraight = new bool[count];
        var canTurnLeft = new bool[count];
        var canGoStraight = new bool[count];
        for (int id = 0; id < count; ++id)
        {
            var lane = lanes[id];
            for (int j = 0; j < lane.SuccessorCount; ++j)
            {
                int next = successors[lane.FirstSuccessor + j];
                var type = tiles[lanes[next].RoadIndex].Type;
                afterJunction[next] |= tiles[lane.RoadIndex].Type == RoadAuthoring.RoadType.Intersection;
                beforeStraight[id] |= type == RoadAuthoring.RoadType.Straight;
                if (type != RoadAuthoring.RoadType.Intersection) continue;
                int turn = Turn(lanes[next]);
                canTurnLeft[id] |= turn == 1;
                canGoStraight[id] |= turn == 2;
            }
        }

        var paths = new List<Path>(count * 2);
        var variants = new List<int>[count];
        void Add(int source, Rank entry, Rank exit)
        {
            (variants[source] ??= new List<int>(3)).Add(paths.Count);
            paths.Add(new Path(source, entry, exit));
        }

        for (int r = 0; r < tiles.Length; ++r)
        {
            ref var tile = ref tiles[r];
            int first = tile.FirstLane, end = first + tile.LaneCount;
            tile.FirstLane = paths.Count;
            if (tile.Type == RoadAuthoring.RoadType.Intersection)
            {
                for (int i = first; i < end; ++i)
                {
                    int turn = Turn(lanes[i]);
                    if (turn == 1) Add(i, Rank.Center, Rank.Inner);
                    else if (turn == 3) Add(i, Rank.Outer, Rank.Outer);
                    else if (turn == 2)
                    {
                        Add(i, Rank.Outer, Rank.Outer);
                        Add(i, Rank.Inner, Rank.Inner);
                    }
                    else throw new InvalidOperationException("Five-lane junctions do not support U-turns.");
                }
            }
            else
            {
                bool straight = tile.Type == RoadAuthoring.RoadType.Straight;
                if (tile.LaneCount != 2 || (straight &&
                    (math.abs(lanes[first].Length - 30f) > 0.1f || math.abs(lanes[first + 1].Length - 30f) > 0.1f)))
                    throw new InvalidOperationException($"Five-lane roads need two-way 30 metre tiles at {tile.Center}.");
                // Curbside consumers rely on both original paths staying first.
                for (int i = first; i < end; ++i) Add(i, Rank.Outer, Rank.Outer);
                for (int i = first; i < end; ++i)
                {
                    bool leftOnly = straight && canTurnLeft[i] && !canGoStraight[i];
                    Add(i, Rank.Inner, leftOnly ? Rank.Center : Rank.Inner);
                }
                if (straight)
                {
                    for (int i = first; i < end; ++i)
                    {
                        if (canTurnLeft[i] && canGoStraight[i]) Add(i, Rank.Inner, Rank.Center);
                        if (!afterJunction[i] || !beforeStraight[i]) continue;
                        Add(i, Rank.Outer, Rank.Inner);
                        Add(i, Rank.Inner, Rank.Outer);
                    }
                }
            }
            tile.LaneCount = checked((ushort)(paths.Count - tile.FirstLane));
        }

        var branches = new int[paths.Count];
        crossovers = new byte[paths.Count];
        var expanded = new List<RoadLane>(paths.Count);
        var points = new List<RoadSample>(paths.Count * 16);
        var links = new List<int>(successors.Count * 3);
        for (int id = 0; id < paths.Count; ++id)
        {
            var path = paths[id];
            var lane = lanes[path.Source];
            var tile = tiles[lane.RoadIndex];
            if (tile.Type == RoadAuthoring.RoadType.Straight)
            {
                int source = variants[path.Source][path.Entry == Rank.Outer ? 0 : 1];
                if (path.Exit == Rank.Center)
                {
                    if (id == source) branches[id] = int.MinValue;
                    else
                    {
                        branches[id] = -(source + 1);
                        branches[source] = id + 1;
                    }
                }
                else if (path.Entry != path.Exit) crossovers[id] = (byte)(source - tile.FirstLane + 1);
            }

            // Matching both the authored edge and the rank prevents a jump
            // between parallel paths or a turn from the wrong lane.
            int first = links.Count;
            for (int j = 0; j < lane.SuccessorCount; ++j)
            {
                int next = successors[lane.FirstSuccessor + j];
                foreach (int candidate in variants[next])
                    if (paths[candidate].Entry == path.Exit) links.Add(candidate);
            }
            if (lane.SuccessorCount != 0 && links.Count == first)
                throw new InvalidOperationException($"No aligned exit for five-lane movement at {tile.Center}.");
            lane.FirstSuccessor = first;
            lane.SuccessorCount = checked((ushort)(links.Count - first));
            Sample(ref lane, tile, path, afterJunction[path.Source], points);
            expanded.Add(lane);
        }
        lanes = expanded;
        samples = points;
        successors = links;
        return branches;
    }

    static int Turn(RoadLane lane)
    {
        DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from);
        return ((int)to - (int)from + 4) % 4;
    }

    static float3 Side(RoadDirection side) => side switch
    {
        RoadDirection.North => new float3(0, 0, 1),
        RoadDirection.East => new float3(1, 0, 0),
        RoadDirection.South => new float3(0, 0, -1),
        _ => new float3(-1, 0, 0)
    };

    static void Sample(ref RoadLane lane, RoadTile tile, Path path, bool afterJunction, List<RoadSample> points)
    {
        DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from);
        float3 heading = -Side(from), outgoing = Side(to);
        float3 start = tile.Center - HalfTile * heading + ((int)path.Entry * Spacing) * math.cross(math.up(), heading);
        float3 end = tile.Center + HalfTile * outgoing + ((int)path.Exit * Spacing) * math.cross(math.up(), outgoing);
        int first = points.Count;
        lane.Axis = RoadAxis.None;
        Append(points, first, start);
        if (Turn(lane) != 2)
        {
            // Delay left rotation until the rear clears the neighbouring queue.
            // Rank-preserving corners use concentric quarter-circle cubics.
            float3 a = start;
            if (path.Entry == Rank.Center)
            {
                // Fit a waiting car fully beyond the entry crosswalk while
                // keeping the front wheels straight beside oncoming traffic.
                a += 6.75f * heading;
                Append(points, first, a);
            }
            const float quarter = 0.55228475f;
            float3 b = a + heading * (quarter * math.dot(end - a, heading));
            float3 c = end - outgoing * (quarter * math.dot(end - a, outgoing));
            int steps = (int)math.ceil(3f * math.max(math.distance(a, b),
                math.max(math.distance(b, c), math.distance(c, end))));
            for (int i = 1; i < steps; ++i)
            {
                float t = i / (float)steps, u = 1f - t;
                Append(points, first, u * u * u * a + 3f * u * t * (u * b + t * c) + t * t * t * end);
            }
        }
        else if (path.Entry != path.Exit)
        {
            // Finish the merge before the common second queue position.
            // The outward sweep needs a gentler approach past the parking bay.
            bool pocket = path.Exit == Rank.Center;
            int begin = pocket ? 30 - PocketLength(afterJunction) : 3;
            int finish = pocket ? begin + TaperLength(afterJunction) : path.Exit == Rank.Outer ? 19 : 17;
            float3 shift = end - start - 30f * heading;
            if (begin > 0) Append(points, first, start + begin * heading);
            for (int i = 1; i <= (finish - begin) * 2; ++i)
            {
                float along = begin + 0.5f * i;
                Append(points, first, start + along * heading + math.smoothstep(begin, finish, along) * shift);
            }
        }
        else lane.Axis = VehiclePose.AxisOf(heading);
        Append(points, first, end);
        lane.FirstSample = first;
        lane.SampleCount = checked((ushort)(points.Count - first));
        lane.Length = points[points.Count - 1].Distance;
    }

    static void Append(List<RoadSample> points, int first, float3 position)
    {
        float distance = 0f;
        if (points.Count > first)
        {
            var previous = points[points.Count - 1];
            distance = previous.Distance + math.distance(previous.Position, position);
        }
        points.Add(new RoadSample { Position = position, Distance = distance });
    }
}
