using System.Collections.Generic;
using Unity.Mathematics;

/// <summary>Optional lateral links are distinct from longitudinal routing edges.</summary>
public struct LaneChangeLink
{
    public int From, To;
    public float Spacing;
}

public static class LaneChangeBaker
{
    // Match by geometry, not child order. The nearest path on a side can
    // disqualify that side, so a manoeuvre never skips over an opposing lane.
    public static LaneChangeLink[] FindLinks(IReadOnlyList<RoadTile> roads,
        IReadOnlyList<RoadLane> lanes, IReadOnlyList<RoadSample> samples)
    {
        var result = new List<LaneChangeLink>();
        for (int id = 0; id < lanes.Count; ++id)
        {
            var lane = lanes[id];
            var tile = roads[lane.RoadIndex];
            if (tile.Type != RoadAuthoring.RoadType.Straight || tile.LaneCount < 2 ||
                !DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from) ||
                ((int)from + 2) % 4 != (int)to || !Straight(lane, samples, out var start, out var forward))
                continue;

            var side = math.normalizesafe(math.cross(math.up(), forward));
            int left = -1, right = -1;
            float leftGap = float.MaxValue, rightGap = float.MaxValue;
            for (int j = tile.FirstLane; j < tile.FirstLane + tile.LaneCount; ++j)
            {
                if (j == id) continue;
                float offset = math.dot(samples[lanes[j].FirstSample].Position - start, side);
                if (offset < 0 && -offset < leftGap) { left = j; leftGap = -offset; }
                if (offset > 0 && offset < rightGap) { right = j; rightGap = offset; }
            }

            void Add(int target, float gap)
            {
                // Reject dividers, overlapping paths and staggered or sloping offsets.
                if (target < 0 || gap < 2.5f || gap > 5f) return;
                var other = lanes[target];
                if (other.DirectionKey != lane.DirectionKey || math.abs(other.Length - lane.Length) > 0.01f ||
                    !Straight(other, samples, out var point, out var heading)) return;
                float3 offset = point - start;
                if (math.abs(offset.y) > 0.01f || math.abs(math.dot(offset, forward)) > 0.01f ||
                    math.lengthsq((heading - forward) * lane.Length) > 0.0001f) return;
                result.Add(new LaneChangeLink { From = id, To = target, Spacing = gap });
            }
            Add(left, leftGap);
            Add(right, rightGap);
        }
        return result.ToArray();
    }

    static bool Straight(RoadLane lane, IReadOnlyList<RoadSample> samples, out float3 start, out float3 forward)
    {
        start = samples[lane.FirstSample].Position;
        forward = math.normalizesafe(samples[lane.FirstSample + lane.SampleCount - 1].Position - start);
        for (int i = 1; i < lane.SampleCount; ++i)
        {
            var sample = samples[lane.FirstSample + i];
            if (math.distancesq(sample.Position, start + forward * sample.Distance) > 0.0001f) return false;
        }
        return true;
    }
}
