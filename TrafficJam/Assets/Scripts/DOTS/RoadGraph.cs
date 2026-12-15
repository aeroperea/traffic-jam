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
    // Positive entries identify the pocket beside a through lane. Negative
    // entries point back from the pocket. Store IDs plus one to reserve zero.
    public BlobArray<int> TurnBranches;
    // Optional authored circuit. Its last lane connects back to its first.
    public BlobArray<int> ClockwiseLoop;
    public int LoopEntrance, LoopExit;

    public bool IsPocket(int lane) =>
        (uint)lane < (uint)TurnBranches.Length && TurnBranches[lane] < 0;

    public int Sibling(int lane) =>
        (uint)lane < (uint)TurnBranches.Length ? math.abs(TurnBranches[lane]) - 1 : -1;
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
