using Unity.Entities;
using Unity.Mathematics;

// One scene-owned blob. Only the cursor and current motion live on each capsule.
public struct PedestrianNetwork : IComponentData
{
    public BlobAssetReference<PedestrianGraph> Graph;
    public Entity Prefab;
    public float Speed;
}

public struct PedestrianGraph
{
    public BlobArray<WalkSegment> Segments;
}

public struct WalkSegment
{
    public float3 Start, End;
    public float Length;
    public int Next, RoadIndex; // A road index identifies the controlling junction, -1 is sidewalk.
    public int Alternate; // Optional turn onto an adjoining sidewalk. Zero means stay on the circuit.
    public int Straight; // Optional same-heading link across the local arm.
    // Bit N marks a crossing across the north arm (pedestrians walk east-west).
    public byte CrosswalkMask;
    // Unit outward normals at the two ends, stored in existing padding.
    // Zero keeps narrow and hand-built paths on their original centreline.
    public sbyte SideIn, SideOut;
    public bool SharedCorner;
    public const byte WidthCm = 73;

    static float2 Normal(sbyte side) => math.abs((int)side) == 1
        ? new float2(side, 0f) : new float2(0f, side * 0.5f);

    public float3 Point(float distance, byte spread)
    {
        float t = math.saturate(distance / Length);
        var point = math.lerp(Start, End, t);
        if (spread != 0)
        {
            float2 normal = Normal(SideIn);
            if (SideOut != SideIn) normal = math.lerp(normal, Normal(SideOut), t);
            point.xz += normal * (spread * 0.01f);
        }
        return point;
    }
    // For hand-built segments with no side metadata, protect both parallel tracks.
    public byte Arms => CrosswalkMask != 0 ? CrosswalkMask :
        math.abs(End.x - Start.x) > math.abs(End.z - Start.z) ? JunctionSignal.NorthSouthArms : JunctionSignal.EastWestArms;
}

public struct PedestrianState : IComponentData
{
    public int Node;
    public float Distance, Speed;
    public bool Crossing;
    public bool Arrived;
    internal bool Oriented; // Heading is constant within a straight segment.
    public byte SpreadCm;
    public int RouteIndex;
}

public enum WalkStatus : byte { Idle, Pending, Queued, Walking, Arrived, Failed }

// Write Pending on the traveller. The walking service owns the visible capsule and route.
public struct WalkRequest : IComponentData
{
    internal uint QueuedAt;
    // One-based route in the shared table. Attach WalkEndpoints instead for arbitrary trips.
    public ushort RouteKey;
    public WalkStatus Status;
}

public struct WalkEndpoints : IComponentData
{
    public float3 Start, End;
    internal float2 Spawn;
}

public struct WalkRouteCache : IComponentData
{
    public BlobAssetReference<WalkRoutes> Routes;

    // Access the singleton and its change version together. Walkers never
    // retain a blob reference across ticks or reuse a key from another bake.
    internal static WalkRouteCache Read(Entity owner, in EntityStorageInfoLookup storage,
        ComponentTypeHandle<WalkRouteCache> type, out uint version)
    {
        version = 0;
        if (owner == Entity.Null) return default;
        var info = storage[owner];
        version = info.Chunk.GetChangeVersion(ref type);
        return info.Chunk.GetNativeArray(ref type)[info.IndexInChunk];
    }
}

public struct WalkRoutes
{
    public BlobArray<WalkPath> Paths;
    public BlobArray<WalkStep> Steps;
    public BlobArray<float2> Origins;
}

public struct WalkPath
{
    public int First, Count, Origin;
    public float Distance;
}

// Survives external destruction until the walking service can close the booking.
public struct WalkPassenger : ICleanupComponentData
{
    public Entity Resident;
    internal uint CacheVersion;
    public ushort RouteKey;
}

[InternalBufferCapacity(6)]
public struct WalkStep : IBufferElementData
{
    public int Segment;
    public float EndDistance;
}
