using Unity.Collections;
using Unity.Mathematics;

/// <summary>Shortest directed walk between sidewalk projections. The same search serves the baker and runtime.</summary>
public static class WalkRouting
{
    struct Visit
    {
        public float Cost, Start, End;
        public int Parent;
        public bool Open;
    }

    public static bool TryDistance(ref PedestrianGraph graph, float3 start, float3 end, out float meters) =>
        TryPlan(ref graph, start, end, default, out _, out meters);

    // Label each segment's exit. Test the goal before relaxing an exit so the
    // last step can finish partway down a sidewalk, even after a round trip.
    public static bool TryPlan(ref PedestrianGraph graph, float3 start, float3 end,
        NativeList<WalkStep> route, out float initialDistance, out float meters)
    {
        initialDistance = 0f;
        meters = float.PositiveInfinity;
        if (route.IsCreated) route.Clear();
        if (!math.all(math.isfinite(start.xz)) || !math.all(math.isfinite(end.xz))) return false;

        int count = graph.Segments.Length;
        var visits = new NativeArray<Visit>(count, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
        float2 origin = default, target = default;
        float bestStart = float.PositiveInfinity, bestEnd = float.PositiveInfinity;
        // Save both projections in the search labels. Avoid two extra scans of
        // the graph and projecting each point onto every sidewalk twice.
        for (int i = 0; i < count; ++i)
        {
            ref var edge = ref graph.Segments[i];
            var label = new Visit { Cost = float.PositiveInfinity, Parent = -1, Start = -1f, End = -1f };
            if (IsSidewalk(edge))
            {
                label.Start = Project(edge, start.xz, ref bestStart, ref origin);
                label.End = Project(edge, end.xz, ref bestEnd, ref target);
            }
            visits[i] = label;
        }
        if (!math.isfinite(bestStart) || !math.isfinite(bestEnd))
        {
            visits.Dispose();
            return false;
        }

        int last = -1, parent = -1;
        using var open = new NativeList<int>(Allocator.Temp);
        for (int i = 0; i < count; ++i)
        {
            var label = visits[i];
            if (label.Start < 0f) continue;
            ref var edge = ref graph.Segments[i];
            // Allow either direction on this sidewalk, never the other side of the street.
            float2 direction = (edge.End.xz - edge.Start.xz) / edge.Length;
            if (math.distancesq(edge.Start.xz + label.End * direction, target) >= 1.6f * 1.6f)
                label.End = -1f;
            if (math.distancesq(edge.Start.xz + label.Start * direction, origin) < 1.6f * 1.6f)
            {
                label.Cost = edge.Length - label.Start;
                label.Open = true;
                open.Add(i);
                if (label.End >= label.Start && label.End - label.Start < meters)
                {
                    last = i;
                    meters = label.End - label.Start;
                }
            }
            visits[i] = label;
        }

        while (open.Length > 0)
        {
            int best = 0;
            for (int i = 1; i < open.Length; ++i)
                if (visits[open[i]].Cost < visits[open[best]].Cost) best = i;
            int current = open[best];
            open.RemoveAtSwapBack(best);
            var source = visits[current];
            if (source.Cost >= meters) break;
            var edge = graph.Segments[current];
            for (int branch = 0; branch < 3; ++branch)
            {
                int next = branch == 0 ? edge.Next : branch == 1 ? edge.Alternate : edge.Straight;
                if ((branch != 0 && next == 0) || (uint)next >= (uint)count) continue;
                ref var successor = ref graph.Segments[next];
                if (!Valid(successor) || math.distancesq(edge.End, successor.Start) > 0.001f * 0.001f) continue;
                var label = visits[next];
                if (label.End >= 0f && source.Cost + label.End < meters)
                {
                    last = next;
                    parent = current;
                    meters = source.Cost + label.End;
                }
                float cost = source.Cost + successor.Length;
                if (cost >= label.Cost || cost >= meters) continue;
                if (!label.Open) open.Add(next);
                label.Open = true;
                label.Parent = current;
                label.Cost = cost;
                visits[next] = label;
            }
        }

        if (last >= 0 && route.IsCreated)
        {
            route.Add(new WalkStep { Segment = last, EndDistance = visits[last].End });
            for (int id = parent; id >= 0; id = visits[id].Parent)
                route.Add(new WalkStep { Segment = id, EndDistance = graph.Segments[id].Length });
            for (int i = 0, j = route.Length - 1; i < j; ++i, --j)
            {
                var swap = route[i];
                route[i] = route[j];
                route[j] = swap;
            }
            initialDistance = visits[route[0].Segment].Start;
        }
        visits.Dispose();
        return last >= 0;
    }

    // Short curb bevels and U-turns are never pick-up or drop-off points.
    static bool IsSidewalk(in WalkSegment edge) => edge.RoadIndex < 0 && edge.Length >= 2f && Valid(edge);

    internal static bool Valid(in WalkSegment edge) =>
        edge.Length > 0f && math.isfinite(edge.Length) && math.all(math.isfinite(edge.Start)) &&
        math.all(math.isfinite(edge.End)) && math.distancesq(edge.Start.xz, edge.End.xz) > 0f;

    internal static bool ValidEnd(in WalkSegment edge, float distance) => distance >= 0f && distance <= edge.Length;

    static float Project(in WalkSegment edge, float2 point, ref float best, ref float2 nearest)
    {
        float2 direction = edge.End.xz - edge.Start.xz;
        float t = math.saturate(math.dot(point - edge.Start.xz, direction) / math.lengthsq(direction));
        float2 projected = edge.Start.xz + direction * t;
        float distance = math.distancesq(projected, point);
        if (distance < best)
        {
            best = distance;
            nearest = projected;
        }
        return t * edge.Length;
    }
}
