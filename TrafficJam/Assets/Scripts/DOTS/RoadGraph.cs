using Unity.Entities;
using Unity.Mathematics;

/// <summary>One owner per network. The entity scene owns the blob's lifetime.</summary>
public struct RoadNetwork : IComponentData
{
    public BlobAssetReference<RoadGraph> Graph;
}

/// <summary>All indices are local to this bake. Read the graph by ref.</summary>
public struct RoadGraph
{
    public BlobArray<RoadTile> Roads;
    public BlobArray<RoadLane> Lanes;
    public BlobArray<RoadSample> Samples;
    public BlobArray<int> Successors;
    public BlobArray<int> Entrances;
    public BlobArray<int> Exits;
    // Optional bit matrix for boundary pairs cut off by a road closure.
    public BlobArray<byte> BlockedTrips;

    public bool BlockedTrip(int entrance, int exit)
    {
        int bit = entrance * Exits.Length + exit;
        return BlockedTrips.Length > 0 && (BlockedTrips[bit >> 3] & (1 << (bit & 7))) != 0;
    }
    public BlobArray<LaneChangeLink> LaneChanges;
    public bool FiveLane;
    // A crossover records its source's local ordinal plus one. The opposite
    // rank is implicit in the ordering of the four standard straight lanes.
    public BlobArray<byte> CrossoverStarts;
    // Positive entries identify the pocket beside a through lane. Negative
    // entries point back from the pocket. A turn-only inner lane at a T
    // has no through sibling, so it uses int.MinValue.
    public BlobArray<int> TurnBranches;
    // Optional authored circuit. Its last lane connects back to its first.
    public BlobArray<int> ClockwiseLoop;
    public int LoopEntrance, LoopExit;
    public const float CityMaxLength = 6.6f;

    // Speeds in m/s for the two bend radii on the 30 m city tiles.
    public static float TurnSpeed(int movement) => movement == 3 ? 5.5f : 7.5f;

    public bool IsPocket(int lane) =>
        (uint)lane < (uint)TurnBranches.Length && TurnBranches[lane] < 0;

    public int Sibling(int lane)
    {
        if ((uint)lane >= (uint)TurnBranches.Length) return -1;
        int branch = TurnBranches[lane];
        return branch == int.MinValue ? -1 : math.abs(branch) - 1;
    }

    // Only project a left queue onto its through neighbour while the
    // two bodies can still share pavement. The final straight is 6 m on
    // a short block and 9 m on a long one. In the final metre of the
    // taper the centre lines are already over 3.1 m apart. This lets a
    // stopped 6.6 m truck clear the adjacent lane on either layout.
    public bool SharesEntry(int lane, int sibling, float rear)
    {
        if (sibling < 0) return false;
        float length = Lanes[lane].Length;
        if (!FiveLane) return rear < length - 10f;
        ref var pocket = ref Lanes[IsPocket(lane) ? lane : sibling];
        if (pocket.SampleCount < 3) return rear < length - 6f;
        float split = pocket.Length - Samples[pocket.FirstSample + pocket.SampleCount - 2].Distance;
        return rear < length - split - 1f;
    }

    public int OtherLane(int lane)
    {
        if (!FiveLane || (uint)lane >= (uint)Lanes.Length) return -1;
        var tile = Roads[Lanes[lane].RoadIndex];
        int index = lane - tile.FirstLane;
        return tile.Type == RoadAuthoring.RoadType.Straight && tile.LaneCount >= 4 && (uint)index < 4
            ? tile.FirstLane + (index ^ 2) : -1;
    }

    // Call only on a crossover. The baker ends the lateral sweep at the
    // penultimate sample. Unsampled providers retain both reservations.
    public float CrossoverFinish(int lane)
    {
        ref var path = ref Lanes[lane];
        return path.SampleCount >= 3 ? Samples[path.FirstSample + path.SampleCount - 2].Distance : float.PositiveInfinity;
    }

    public bool CrossoverAligned(int lane, float distance) => distance >= CrossoverFinish(lane);

    // On both city tapers even the widest truck's nose clears the old
    // lane before the last 3 m of the curve. The tail still needs its
    // reservation until alignment. Use arc distance as a conservative
    // upper bound on how far along the straight the nose can conflict.
    public const float CrossoverClearTail = 3f;

    public int2 Crossover(int lane)
    {
        if (!FiveLane || (uint)lane >= (uint)CrossoverStarts.Length || CrossoverStarts[lane] == 0)
            return new int2(-1);
        int from = Roads[Lanes[lane].RoadIndex].FirstLane + CrossoverStarts[lane] - 1;
        return new int2(from, OtherLane(from));
    }
}

public struct RoadTile
{
    public float3 Center;
    public int FirstLane;
    public ushort LaneCount;
    public ushort SpeedLimitKph;
    public RoadAuthoring.RoadType Type;
    // DirectionKey's low nibble identifies the outbound side for every
    // variant, including a pocket or crossover whose Axis isn't cardinal.
    public byte ClosedExitMask;
    public bool Closed(in RoadLane lane) => (lane.DirectionKey & ClosedExitMask) != 0;
}

public enum RoadAxis : byte { None, North, East, South, West }

/// <summary>A directed lane or one legal movement across a junction.</summary>
public struct RoadLane
{
    public int RoadIndex;
    public int FirstSample;
    public int FirstSuccessor;
    public float Length;
    public ushort SampleCount;
    public ushort SuccessorCount;
    // World entry/exit sides, encoded with DirectionByteCodec. Multiple lanes can share a key.
    public byte DirectionKey;
    // Use the three padding bytes to avoid a tile lookup and curve sampling on straights.
    public RoadAxis Axis;
    public ushort SpeedLimitKph;
}

public struct RoadSample
{
    public float3 Position;
    public float Distance; // Cumulative metres from the start of this lane.
}
