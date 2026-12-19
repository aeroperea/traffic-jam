using Unity.Entities;

// One simulation clock. Replacement movement providers run inside VehicleMovementGroup.
[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
public partial class TrafficSimulationGroup : ComponentSystemGroup { }

[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleTrafficSystem))]
public partial class VehicleMovementGroup : ComponentSystemGroup { }

public struct Car : IComponentData { }

// Fixed itineraries cannot divert around a congested merge.
public struct ClockwiseTrip : IComponentData { }

// Optional live demand. Standalone spawners retain their authored arrival policy.
public struct TrafficVolume : IComponentData
{
    public int Requested;
}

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
    // Zero uses the provider's normal acceleration. Speed and clearance caps still apply.
    public float AccelerationOverride;
    public VehicleDecision Decision;
}

public enum VehicleRestriction : byte
{
    None, NoRoadGraph, InvalidRoute, LaneChangeSeam, InvalidLaneChangeTarget,
    Leader, JunctionEntry, TurningYield, JunctionMerge
}

// Recorded by the same fixed-step jobs that choose and apply the movement limit.
public struct VehicleDecision
{
    public double SimulationTime;
    public VehicleState Input;
    public VehicleMotion Proposal;
    public bool Evaluated, HasProposal;
    public VehicleRestriction Restriction;
    public int RestrictionLane, ApproachLane, BlockerEntityIndex;
    public uint BlockerTripId;
    public float RawClearance, LeaderSpeed, Braking, UnconstrainedTargetSpeed;

    public void Restrict(VehicleRestriction reason, int lane, float clearance, int blocker = -1, uint trip = 0,
        int approach = -1)
    {
        Restriction = reason;
        RestrictionLane = lane;
        ApproachLane = approach;
        RawClearance = clearance;
        BlockerEntityIndex = blocker;
        BlockerTripId = trip;
    }
}

// One proposal per fixed tick. The progress system owns route state and the transform.
public struct VehicleMotion : IComponentData
{
    public float Advance, Speed;
}

[System.Serializable]
public struct TrafficSettings : IComponentData
{
    public int MaxVehicles;
    public int DistributedTarget;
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
    // Unfilled slots from the last admission pass. Unassigned slots need no entity or route.
    public int Waiting;

    // An existing booking gets first claim on an unfilled request. A slider
    // reduction cancels surplus slots immediately, never passenger bookings.
    public int WaitingToEnter(int target, int active, int booked) =>
        Unity.Mathematics.math.max(booked, Unity.Mathematics.math.min(Waiting, target - active));
    public uint LastId;
    public uint LoopApproachCount;
    public int NextEntrance, NextInterior, InteriorDepartures;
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
// Optional lane-indexed bays for trips within the city. Null means no public parking.
public struct AmbientBay : IBufferElementData { public Entity Value; }
public struct ParkedVehicle : ICleanupComponentData
{
    public Entity Bay;
    public float Remaining;
}
