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

    public int OtherLane(int lane)
    {
        if (!FiveLane || (uint)lane >= (uint)Lanes.Length) return -1;
        var tile = Roads[Lanes[lane].RoadIndex];
        int index = lane - tile.FirstLane;
        return tile.Type == RoadAuthoring.RoadType.Straight && tile.LaneCount >= 4 && (uint)index < 4
            ? tile.FirstLane + (index ^ 2) : -1;
    }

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
