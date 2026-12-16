using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

/// <summary>
/// Build walking circuits on the sidewalks flanking each stretch of straight road.
/// A crossing spans a single marked arm of a junction. No path crosses mid-block.
/// </summary>
public static class PedestrianGraphBuilder
{
    public static BlobAssetReference<PedestrianGraph> Build(ref RoadGraph roads, float height, int walkersPerPath,
        List<int> starts, Allocator allocator)
    {
        var paths = new List<WalkSegment>();
        float halfTile = roads.FiveLane ? 15f : 10f;
        // Keep corner links within the avoidance horizon. Move the pair of
        // tracks outward with the curb without widening the gap between them.
        float inner = roads.FiveLane ? 12.25f : 8.02f;
        float outer = roads.FiveLane ? 13.71f : 9.48f;
        bool wide = roads.FiveLane;
        for (int i = 0; i < roads.Roads.Length; ++i)
        {
            var tile = roads.Roads[i];
            if (tile.Type != RoadAuthoring.RoadType.Intersection) continue;
            int covered = 0;
            for (int j = 0; j < tile.LaneCount; ++j)
            {
                var lane = roads.Lanes[tile.FirstLane + j];
                if (lane.SuccessorCount == 0 ||
                    !DirectionByteCodec.TryUnpack(lane.DirectionKey, out var side, out _)) continue;
                int id = roads.Successors[lane.FirstSuccessor];
                if (roads.FiveLane)
                {
                    // Trace just one curb per arm. A turn can also lead to an
                    // inner lane or a lane-change path of a different length.
                    var exitTile = roads.Roads[roads.Lanes[id].RoadIndex];
                    if (id >= exitTile.FirstLane + 2) continue;
                }
                else if (lane.SuccessorCount != 1) continue;
                int bit = 1 << (int)side;
                if ((covered & bit) != 0) continue;
                covered |= bit;

                // All turns onto this arm share the same outbound sidewalk pair.
                int farRoad = -1;
                float span = halfTile;
                for (int n = 0; n < roads.Lanes.Length; ++n)
                {
                    var next = roads.Lanes[id];
                    if (roads.Roads[next.RoadIndex].Type != RoadAuthoring.RoadType.Straight) break;
                    span += next.Length;
                    if (next.SuccessorCount == 0) break;
                    id = roads.Successors[next.FirstSuccessor];
                    int adjacent = roads.Lanes[id].RoadIndex;
                    if (roads.Roads[adjacent].Type == RoadAuthoring.RoadType.Intersection)
                    {
                        farRoad = adjacent;
                        span += halfTile;
                        break;
                    }
                    // A fork into the left-turn pocket is still one sidewalk.
                    // Always measure along the original straight curb lane.
                    if (next.SuccessorCount == 1) continue;
                    if (next.SuccessorCount != 2 || roads.Sibling(id) != roads.Successors[next.FirstSuccessor + 1]) break;
                    if (roads.IsPocket(id)) id = roads.Sibling(id);
                }
                if (span < 2 * halfTile || (farRoad >= 0 && farRoad < i)) continue;

                float3 center = tile.Center + new float3(0, height, 0);
                float3 forward = side switch
                {
                    RoadDirection.North => new float3(0, 0, 1),
                    RoadDirection.East => new float3(1, 0, 0),
                    RoadDirection.South => new float3(0, 0, -1),
                    _ => new float3(-1, 0, 0)
                };
                float3 right = math.cross(math.up(), forward);
                float3 Point(float across, float along) => center + across * right + along * forward;
                sbyte Side(float3 normal) => !wide ? (sbyte)0 : (sbyte)(normal.x + normal.z * 2);

                void Circuit(int other, params float3[] corners)
                {
                    int first = paths.Count;
                    int half = corners.Length / 2;
                    for (int k = 0; k < corners.Length; ++k)
                    {
                        int next = (k + 1) % corners.Length;
                        // Expand away from the road. The inner file stays on
                        // the original path, including its vehicle clearances.
                        sbyte lateral = k == 0 ? Side(forward) :
                            k == half ? Side(other == i ? forward : -forward) :
                            k % 2 == 0 ? (sbyte)0 :
                            Side(math.dot(corners[k] - center, right) > 0f ? right : -right);
                        paths.Add(new WalkSegment
                        {
                            SideIn = lateral, SideOut = lateral,
                            SharedCorner = wide && (k == 0 || k == half),
                            Start = corners[k], End = corners[next], Length = math.distance(corners[k], corners[next]),
                            Next = first + next, RoadIndex = k == 0 ? i : k == half ? other : -1,
                            CrosswalkMask = (byte)(k == 0 ? bit : k != half ? 0 :
                                other == i ? bit : 1 << (((int)side + 2) & 3))
                        });
                    }
                    starts.Add(first + 1);
                    if (walkersPerPath > 1) starts.Add(first + half + 1);
                }

                // Two-way paths use separate tracks on the striped area and sidewalk.
                if (farRoad >= 0)
                {
                    Circuit(farRoad, Point(-inner, inner), Point(inner, inner),
                        Point(inner, span - inner), Point(-inner, span - inner));
                    Circuit(farRoad, Point(outer, outer), Point(-outer, outer),
                        Point(-outer, span - outer), Point(outer, span - outer));
                }
                else
                {
                    // At a boundary, turn around on the sidewalk and return to the same light.
                    float end = span - 2;
                    Circuit(i, Point(-inner, inner), Point(inner, inner), Point(inner, end), Point(outer, end),
                        Point(outer, outer), Point(-outer, outer), Point(-outer, end), Point(-inner, end));
                }
            }
        }
        ConnectSidewalks(paths, inner);
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<PedestrianGraph>();
        if (paths.Count > 0) builder.Construct(ref graph.Segments, paths.ToArray());
        return builder.CreateBlobAssetReference<PedestrianGraph>(allocator);
    }

    // Bevel the turns so a pedestrian at the curb cannot block someone leaving
    // the perpendicular crossing head-on. The two tracks stay 1.46 metres apart.
    static void ConnectSidewalks(List<WalkSegment> paths, float inner)
    {
        const float bevel = 0.62f;
        var original = paths.ToArray();
        var corners = new Dictionary<int3, int>();
        var junctions = new Dictionary<int, List<int>>();
        for (int i = 0; i < original.Length; ++i)
        {
            var edge = original[i];
            var next = original[edge.Next];
            if (edge.RoadIndex < 0 && next.RoadIndex < 0) continue;
            int junction = math.max(edge.RoadIndex, next.RoadIndex);
            if (!junctions.TryGetValue(junction, out var ends))
                junctions.Add(junction, ends = new List<int>());
            ends.Add(i);

            var incoming = paths[i];
            var outgoing = paths[edge.Next];
            // End both directions at the same curb. An outer track that
            // ends farther back puts its waiting pedestrian directly on
            // the diagonal link used to leave the perpendicular crossing.
            // Leave a capsule's width between a waiting walker and
            // the centreline of the sidewalk behind them.
            float Trim(WalkSegment path) => path.SharedCorner ? 0.74f + path.Length * 0.5f - inner : bevel;
            incoming.End -= Trim(edge) * math.normalize(edge.End - edge.Start);
            outgoing.Start += Trim(next) * math.normalize(next.End - next.Start);
            incoming.Length = math.distance(incoming.Start, incoming.End);
            outgoing.Length = math.distance(outgoing.Start, outgoing.End);
            paths[i] = incoming;
            paths[edge.Next] = outgoing;
            // Opposite arms share an exact tile corner modulo accumulated lane roundoff.
            int3 key = (int3)math.round(edge.End * 100f);
            if (corners.TryGetValue(key, out int other))
            {
                // Turn from one sidewalk onto the other. Never queue directly
                // off the end of a crossing for another crossing.
                if (edge.RoadIndex < 0) Connect(i, original[other].Next, true);
                if (original[other].RoadIndex < 0) Connect(other, edge.Next, true);
                corners.Remove(key);
            }
            else corners.Add(key, i);
            Connect(i, edge.Next, false);
        }

        // At a T junction the unmarked side is a continuous sidewalk, not a crosswalk.
        foreach (int i in corners.Values)
        {
            var from = original[i];
            if (from.RoadIndex >= 0) continue;
            foreach (int j in corners.Values)
            {
                var to = original[j];
                if (to.RoadIndex != original[from.Next].RoadIndex) continue;
                var delta = paths[to.Next].Start - paths[i].End;
                if (math.dot(math.normalize(delta), math.normalize(from.End - from.Start)) < 0.9999f) continue;
                Connect(i, to.Next, true);
                break;
            }
        }

        // The same-heading crosswalk runs on the opposite track offset.
        // Join it locally instead of detouring to the next junction and back.
        foreach (var ends in junctions.Values)
        foreach (int i in ends)
        {
            var from = original[i];
            var direction = math.normalize(from.End - from.Start);
            foreach (int j in ends)
            {
                if (math.distancesq(from.End, original[j].End) > 2.2f * 2.2f) continue;
                int to = original[j].Next;
                var exit = paths[to];
                if (math.dot(direction, math.normalize(exit.End - exit.Start)) < 0.9999f) continue;
                var incoming = paths[i];
                incoming.Straight = paths.Count;
                paths[i] = incoming;
                var a = incoming.End;
                var b = exit.Start;
                if (math.distancesq(a, b) > 4f)
                {
                    // Steer the long diagonal around the perpendicular waiting position.
                    var along = math.dot(b - a, direction) * direction;
                    var bend = a + 0.5f * along + (from.RoadIndex >= 0 ? 0.2f : 0.8f) * (b - a - along);
                    AddLink(a, bend, paths.Count + 1, incoming.SideOut, incoming.SideOut);
                    a = bend;
                }
                AddLink(a, b, to, incoming.SideOut, exit.SideIn);
                break;
            }
        }

        void Connect(int from, int to, bool alternate)
        {
            var incoming = paths[from];
            if (alternate) incoming.Alternate = paths.Count;
            else incoming.Next = paths.Count;
            paths[from] = incoming;
            AddLink(incoming.End, paths[to].Start, to, incoming.SideOut, paths[to].SideIn);
        }

        void AddLink(float3 start, float3 end, int next, sbyte sideIn, sbyte sideOut)
        {
            paths.Add(new WalkSegment
            {
                Start = start, End = end, Length = math.distance(start, end),
                RoadIndex = -1, Next = next, SideIn = sideIn, SideOut = sideOut
            });
        }
    }
}
