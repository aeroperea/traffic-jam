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
        if (!Nearest(ref graph, start.xz, out var origin) || !Nearest(ref graph, end.xz, out var target))
            return false;

        int count = graph.Segments.Length;
        var visits = new NativeArray<Visit>(count, Allocator.Temp);
        var open = new NativeList<int>(Allocator.Temp);
        int last = -1, parent = -1;
        for (int i = 0; i < count; ++i)
        {
            ref var edge = ref graph.Segments[i];
            var label = new Visit { Cost = float.PositiveInfinity, Parent = -1, End = -1f };
            if (IsSidewalk(edge))
            {
                // Allow either direction on this sidewalk, never the other side of the street.
                if (math.distancesq(Project(edge, end.xz, out var to), target) < 1.6f * 1.6f)
                    label.End = to;
                if (math.distancesq(Project(edge, start.xz, out var from), origin) < 1.6f * 1.6f)
                {
                    label.Start = from;
                    label.Cost = edge.Length - from;
                    label.Open = true;
                    open.Add(i);
                    if (label.End >= from && label.End - from < meters)
                    {
                        last = i;
                        meters = label.End - from;
                    }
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
                var label = visits[next];
                if (label.End >= 0f && source.Cost + label.End < meters)
                {
                    last = next;
                    parent = current;
                    meters = source.Cost + label.End;
                }
                float cost = source.Cost + graph.Segments[next].Length;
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
        open.Dispose();
        return last >= 0;
    }

    // Short curb bevels and U-turns are never pick-up or drop-off points.
    static bool IsSidewalk(in WalkSegment edge) => edge.RoadIndex < 0 && edge.Length >= 2f;

    static bool Nearest(ref PedestrianGraph graph, float2 point, out float2 nearest)
    {
        nearest = default;
        float best = float.PositiveInfinity;
        for (int i = 0; i < graph.Segments.Length; ++i)
        {
            ref var edge = ref graph.Segments[i];
            if (!IsSidewalk(edge)) continue;
            float2 projected = Project(edge, point, out _);
            float distance = math.distancesq(projected, point);
            if (distance >= best) continue;
            best = distance;
            nearest = projected;
        }
        return math.isfinite(best);
    }

    static float2 Project(in WalkSegment edge, float2 point, out float distance)
    {
        float2 direction = edge.End.xz - edge.Start.xz;
        float t = math.saturate(math.dot(point - edge.Start.xz, direction) / math.lengthsq(direction));
        distance = t * edge.Length;
        return edge.Start.xz + direction * t;
    }
}
