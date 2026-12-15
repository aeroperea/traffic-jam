using System;
using System.Collections.Generic;
using Unity.Mathematics;

/// <summary>Split eligible approaches after matching authored ports, before assigning boundaries.</summary>
internal static class TurnPocketBaker
{
    struct Branch
    {
        public int Connector;
        public float3 Forward, Stop, Shift;
    }

    public static int[] Expand(RoadTile[] tiles, ref List<RoadLane> lanes, ref List<RoadSample> samples,
        ref List<int> successors)
    {
        // A split needs one unambiguous feeder. Never move a connector's
        // entry point if another authored approach also uses that connector.
        var parent = new int[lanes.Count];
        Array.Fill(parent, -1);
        for (int i = 0; i < lanes.Count; ++i)
        {
            var lane = lanes[i];
            for (int j = 0; j < lane.SuccessorCount; ++j)
            {
                int next = successors[lane.FirstSuccessor + j];
                parent[next] = parent[next] == -1 ? i : -2;
            }
        }
        var approaches = new Dictionary<int, Branch>();
        var turns = new Dictionary<int, Branch>();
        for (int id = 0; id < lanes.Count; ++id)
        {
            if (parent[id] < 0 || tiles[lanes[parent[id]].RoadIndex].Type != RoadAuthoring.RoadType.Straight ||
                !TryBranch(tiles, lanes, samples, successors, id, out var branch) ||
                parent[branch.Connector] != id) continue;
            approaches.Add(id, branch);
            turns.Add(branch.Connector, branch);
        }
        if (approaches.Count == 0) return null;

        // Preserve authored order within each tile. Allocate every new ID before
        // translating edges, including back edges and cycles.
        int count = lanes.Count + approaches.Count;
        var source = new int[count];
        var remap = new int[lanes.Count];
        var branches = new int[count];
        int cursor = 0;
        for (int r = 0; r < tiles.Length; ++r)
        {
            ref var tile = ref tiles[r];
            int first = tile.FirstLane, end = first + tile.LaneCount;
            tile.FirstLane = cursor;
            for (int i = first; i < end; ++i)
            {
                remap[i] = cursor;
                source[cursor++] = i;
            }
            for (int i = first; i < end; ++i)
            {
                if (!approaches.ContainsKey(i)) continue;
                branches[remap[i]] = cursor + 1;
                branches[cursor] = -(remap[i] + 1);
                source[cursor++] = i;
            }
            tile.LaneCount = checked((ushort)(cursor - tile.FirstLane));
        }

        var expanded = new List<RoadLane>(count);
        var points = new List<RoadSample>(samples.Count + 48 * approaches.Count);
        var links = new List<int>(successors.Count + approaches.Count);
        for (int id = 0; id < count; ++id)
        {
            int original = source[id];
            var lane = lanes[original];
            int first = points.Count, edge = links.Count;
            if (branches[id] < 0)
            {
                var branch = approaches[original];
                Taper(points, samples[lane.FirstSample].Position, branch);
                lane.Axis = RoadAxis.None;
                links.Add(remap[branch.Connector]);
            }
            else
            {
                if (turns.TryGetValue(original, out var turn))
                {
                    LeftTurn(points, samples[lane.FirstSample + lane.SampleCount - 1].Position, turn);
                    lane.Axis = RoadAxis.None;
                }
                else
                    for (int n = 0; n < lane.SampleCount; ++n) points.Add(samples[lane.FirstSample + n]);

                int left = approaches.TryGetValue(original, out var split) ? split.Connector : -1;
                for (int j = 0; j < lane.SuccessorCount; ++j)
                {
                    int next = successors[lane.FirstSuccessor + j];
                    if (next == left) continue;
                    int target = remap[next];
                    links.Add(target);
                    if (branches[target] > 0) links.Add(branches[target] - 1);
                }
            }
            lane.FirstSample = first;
            lane.SampleCount = checked((ushort)(points.Count - first));
            lane.Length = points[points.Count - 1].Distance;
            lane.FirstSuccessor = edge;
            lane.SuccessorCount = checked((ushort)(links.Count - edge));
            expanded.Add(lane);
        }
        lanes = expanded;
        samples = points;
        successors = links;
        return branches;
    }

    static bool TryBranch(RoadTile[] tiles, List<RoadLane> lanes, List<RoadSample> points,
        List<int> links, int id, out Branch branch)
    {
        branch = default;
        var lane = lanes[id];
        var road = tiles[lane.RoadIndex];
        if (road.Type != RoadAuthoring.RoadType.Straight || road.LaneCount != 2 ||
            lane.SuccessorCount < 2 || math.abs(lane.Length - 20f) > 0.1f) return false;
        int left = -1;
        bool other = false;
        for (int j = 0; j < lane.SuccessorCount; ++j)
        {
            int next = links[lane.FirstSuccessor + j];
            var movement = lanes[next];
            if (tiles[movement.RoadIndex].Type != RoadAuthoring.RoadType.Intersection ||
                !DirectionByteCodec.TryUnpack(movement.DirectionKey, out var to, out var from)) return false;
            int turn = ((int)to - (int)from + 4) % 4;
            if (turn == 1)
            {
                if (left >= 0) return false;
                left = next;
            }
            else if (turn == 2 || turn == 3) other = true;
        }
        if (left < 0 || !other) return false;
        float3 start = points[lane.FirstSample].Position;
        float3 end = points[lane.FirstSample + lane.SampleCount - 1].Position;
        float3 forward = math.normalizesafe(end - start);
        float3 right = math.cross(math.up(), forward);
        float offset = math.dot(end - road.Center, right);
        // Only the standard two-way cross section has clearance for a centre lane.
        if (math.abs(forward.y) > 0.001f || math.abs(offset - 3.387f) > 0.05f ||
            math.abs(math.distance(start, end) - lane.Length) > 0.001f) return false;
        branch = new Branch { Connector = left, Forward = forward, Stop = end - right * offset, Shift = -right * offset };
        return true;
    }

    static void Taper(List<RoadSample> points, float3 start, Branch branch)
    {
        int first = points.Count;
        for (int i = 0; i <= 16; ++i)
        {
            float t = i / 16f;
            Append(points, first, start + branch.Forward * (10f * t) + branch.Shift * math.smoothstep(0f, 1f, t));
        }
        float3 parallel = points[points.Count - 1].Position;
        int steps = (int)math.ceil(math.distance(parallel, branch.Stop));
        for (int i = 1; i <= steps; ++i)
            Append(points, first, i == steps ? branch.Stop : math.lerp(parallel, branch.Stop, i / (float)steps));
    }

    static void LeftTurn(List<RoadSample> points, float3 exit, Branch branch)
    {
        // Keep the rear clear of the adjacent queue before rotating. A cubic
        // quarter ellipse then meets the original exit with a parallel tangent.
        int first = points.Count;
        for (int i = 0; i <= 5; ++i) Append(points, first, branch.Stop + branch.Forward * i);
        float3 a = points[points.Count - 1].Position;
        float3 left = math.cross(branch.Forward, math.up());
        const float quarter = 0.55228475f;
        float3 b = a + branch.Forward * (quarter * math.dot(exit - a, branch.Forward));
        float3 c = exit - left * (quarter * math.dot(exit - a, left));
        for (int i = 1; i <= 20; ++i)
        {
            float t = i / 20f, u = 1f - t;
            Append(points, first, u * u * u * a + 3f * u * t * (u * b + t * c) + t * t * t * exit);
        }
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
