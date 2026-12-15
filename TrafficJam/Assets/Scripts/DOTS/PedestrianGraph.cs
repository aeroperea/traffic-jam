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
}

public struct PedestrianState : IComponentData
{
    public int Node;
    public float Distance, Speed;
    public bool Crossing;
    public bool Arrived;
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

public struct WalkPassenger : IComponentData
{
    public Entity Resident;
}

[InternalBufferCapacity(6)]
public struct WalkStep : IBufferElementData
{
    public int Segment;
    public float EndDistance;
}
