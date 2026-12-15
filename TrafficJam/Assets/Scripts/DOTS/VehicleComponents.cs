using Unity.Entities;

// One simulation clock. Replacement movement providers run inside VehicleMovementGroup.
[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
public partial class TrafficSimulationGroup : ComponentSystemGroup { }

[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleTrafficSystem))]
public partial class VehicleMovementGroup : ComponentSystemGroup { }

public struct Car : IComponentData { }

public struct VehicleSize : IComponentData
{
    // World-space footprint in metres, including the scale selected at spawn.
    public float Length, Width;
}

public struct VehicleState : IComponentData
{
    public int LaneId, RouteIndex;
    public float Distance, Speed; // Centre of vehicle along lane (m), speed (m/s).
    public float RedStopTime; // Stationary time at the current red stop line.
}

public enum TripStatus : byte { Pending, Driving, Arrived, Unreachable }

public struct VehicleTrip : IComponentData
{
    public int StartLane, DestinationLane;
    public uint Id;
    public TripStatus Status;
    public byte ViaLoop;
    public byte StopAtCurb;
}

public struct NeedsVehicleRoute : IComponentData, IEnableableComponent { }

// Short trips stay inline. Longer trips spill once when the solver knows their length.
// Keep full-width lane IDs for large road networks.
[InternalBufferCapacity(4)]
public struct RouteLane : IBufferElementData
{
    public int LaneId;
}

public struct VehicleMotionLimit : IComponentData
{
    public float TargetSpeed, MaxAdvance;
}

// One proposal per fixed tick. The progress system owns route state and the transform.
public struct VehicleMotion : IComponentData
{
    public float Advance, Speed;
}

public struct TrafficSettings : IComponentData
{
    public int MaxVehicles;
    public int LoopEvery;
    public float SpawnInterval;
    public float CruiseSpeed, Acceleration, Braking;
    public float VehicleLength, MinGap;
    public float GreenSeconds, YellowSeconds, ClearanceSeconds;
    public float WalkSeconds;
    public bool AllowRightOnRed;
}

public struct TrafficPrefab : IBufferElementData
{
    public Entity Value;
    public float Length, Width;
}

public struct TrafficDemand : IComponentData
{
    public uint LastId;
    public uint LoopApproachCount;
    public int NextEntrance;
}

// Optional FIFO per entrance. The spawner doesn't need to know who requested a trip or why.
public struct DepartureGate : IBufferElementData
{
    public Entity Queue;
    public int Head, Lane;
}

[InternalBufferCapacity(4)]
public struct VehicleOrder : IBufferElementData
{
    public Entity Requester;
    public Entity Bay;
    public int DestinationLane;
}

// The reservation must survive an external despawn until the adapter reports
// failure and the retirement system releases its bay at the fixed-step boundary.
public struct VehicleRequester : ICleanupComponentData
{
    public Entity Value, Bay;
}

public struct ParkingBay : IComponentData { public bool Reserved; }
public struct ParkedVehicle : ICleanupComponentData
{
    public Entity Bay;
    public float Remaining;
}
