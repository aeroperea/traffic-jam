using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

public enum LightState : byte { Green, Yellow, Red }

// One nibble per through or shared curb lane. Report the decision made by the controller
// this tick, including reservations that aren't visible in the exit lane.
public enum ThroughHold : byte
{
    None, Crossing, RedTurn, Capacity, PreviousTurn, FollowingMerge, AdjacentMerge,
    CrossTraffic, OpposingLeft, MergeGap, FarBumper, ExitSpace, BeyondExit, Clearance, SharedQueue
}

public enum SignalPhase : byte
{
    NorthSouthGreen, NorthSouthYellow, AllRedToEastWest,
    EastWestGreen, EastWestYellow, AllRedToNorthSouth, Walk
}

/// <summary>Signal timing and the current permissions for one road tile.</summary>
public struct JunctionSignal : IComponentData
{
    public int RoadIndex;
    public uint OccupantTripId, SecondTripId;
    public uint RightOnRedTripId;
    // Two common slots stay directly addressable. The city can admit a
    // short queue on either through lane without allocating buffers per car.
    public const int MaxGrants = 9; // Two primary grants plus seven inline IDs.
    FixedList32Bytes<uint> additional;
    public float StartOffsetSeconds, Remaining;
    public const float ProtectedLeftSeconds = 4.5f;
    public float LeftRemaining;
    public byte LeftArms;
    public bool ProtectedLeft(RoadDirection from) => (LeftArms & (1 << (int)from)) != 0;
    ushort yielding, cleared;
    public SignalPhase Phase;
    public const byte NorthSouthArms = (1 << (int)RoadDirection.North) | (1 << (int)RoadDirection.South);
    public const byte EastWestArms = (1 << (int)RoadDirection.East) | (1 << (int)RoadDirection.West);
    const byte AllArms = NorthSouthArms | EastWestArms;
    public byte RequestedArms, OccupiedArms, VehicleArms;
    // Subsets of OccupiedArms. Only the pedestrian snapshot can clear a
    // particular lane. Missing data protects the entire crossing.
    public byte InnerClear, CurbClear, CurbGap, InnerEntryClear, CurbEntryClear, CurbLongGap, TurnEntryClear;
    uint throughHolds;
    ushort leftHolds;

    public ThroughHold LeftHoldFor(RoadDirection from) =>
        (ThroughHold)((leftHolds >> (4 * (int)from)) & 15);

    internal void RecordLeftHold(RoadDirection from, ThroughHold cause) =>
        leftHolds |= (ushort)((int)cause << (4 * (int)from));

    public ThroughHold HoldFor(RoadDirection from, bool inner) =>
        (ThroughHold)((throughHolds >> (8 * (int)from + (inner ? 4 : 0))) & 15);

    internal void RecordHold(RoadDirection from, bool inner, ThroughHold cause) =>
        throughHolds |= (uint)cause << (8 * (int)from + (inner ? 4 : 0));

    public bool WalkRequested
    {
        get => RequestedArms != 0;
        set => RequestedArms = value ? AllArms : (byte)0;
    }
    public bool WalkOccupied
    {
        get => OccupiedArms != 0;
        set => OccupiedArms = value ? AllArms : (byte)0;
    }

    // A north-south green allows walking across the east and west arms.
    // The explicit Walk phase remains available for manually controlled signals.
    byte ParallelArms => Phase == SignalPhase.NorthSouthGreen ? EastWestArms :
        Phase == SignalPhase.EastWestGreen ? NorthSouthArms :
        Phase == SignalPhase.Walk ? AllArms : (byte)0;
    public bool WalkClearing { get; private set; }
    public byte OpenArms => LeftArms == 0 && Remaining > 0 && !WalkClearing ? (byte)(ParallelArms & ~VehicleArms) : (byte)0;
    public byte ProtectedArms => (byte)(OccupiedArms | (RequestedArms & OpenArms));
    public bool WalkOpen => OpenArms != 0;
    public bool PedestriansActive => Phase == SignalPhase.Walk || ProtectedArms != 0;
    byte started;

    public int GrantCount => OccupantTripId == 0 ? 0 : SecondTripId == 0 ? 1 : 2 + additional.Length;
    public uint GrantAt(int index) => index == 0 ? OccupantTripId : index == 1 ? SecondTripId : additional[index - 2];

    public bool HasGrant(uint id)
    {
        if (id == 0) return false;
        if (id == OccupantTripId || id == SecondTripId) return true;
        for (int i = 0; i < additional.Length; ++i) if (additional[i] == id) return true;
        return false;
    }

    public bool IsWaitingTurn(uint id) => Matches(id, yielding);
    public bool EntryCleared(uint id) => Matches(id, cleared);

    bool Matches(uint id, ushort mask)
    {
        if (mask == 0 || id == 0) return false;
        for (int i = 0; i < GrantCount; ++i)
            if ((mask & (1 << i)) != 0 && GrantAt(i) == id) return true;
        return false;
    }

    public void AddGrants(NativeParallelHashSet<uint>.ParallelWriter set)
    {
        if (OccupantTripId != 0) set.Add(OccupantTripId);
        if (SecondTripId != 0) set.Add(SecondTripId);
        if (RightOnRedTripId != 0 && RightOnRedTripId != OccupantTripId) set.Add(RightOnRedTripId);
        for (int i = 0; i < additional.Length; ++i) set.Add(additional[i]);
    }

    internal void ClearGrants()
    {
        OccupantTripId = SecondTripId = RightOnRedTripId = 0;
        additional.Clear();
        cleared = yielding = VehicleArms = 0;
    }

    internal void Grant(uint trip, byte arms, bool waiting, bool pastEntry = false)
    {
        if (waiting) yielding |= (ushort)(1 << GrantCount);
        if (pastEntry) cleared |= (ushort)(1 << GrantCount);
        if (OccupantTripId == 0) OccupantTripId = trip;
        else if (SecondTripId == 0) SecondTripId = trip;
        else additional.Add(trip);
        VehicleArms |= arms;
    }

    public LightState NorthSouth => LeftArms != 0 ? LightState.Red : Phase == SignalPhase.NorthSouthGreen ? LightState.Green :
        Phase == SignalPhase.NorthSouthYellow ? LightState.Yellow : LightState.Red;

    public LightState EastWest => LeftArms != 0 ? LightState.Red : Phase == SignalPhase.EastWestGreen ? LightState.Green :
        Phase == SignalPhase.EastWestYellow ? LightState.Yellow : LightState.Red;

    public LightState Aspect(RoadDirection entrySide)
    {
        bool ns = entrySide == RoadDirection.North || entrySide == RoadDirection.South;
        return ns ? NorthSouth : EastWest;
    }

    public bool Allows(RoadDirection entrySide) => Aspect(entrySide) == LightState.Green;

    public void Advance(float dt, in TrafficSettings settings, bool entering, bool occupied)
    {
        throughHolds = 0;
        leftHolds = 0;
        VehicleArms = 0;
        // The arrow leads the normal phase. Leave its entire green and
        // parallel WALK window available after the protected movement.
        if (LeftArms != 0)
        {
            LeftRemaining = math.max(0f, LeftRemaining - dt);
            if (LeftRemaining <= 0.00001f)
            {
                LeftArms = 0;
                LeftRemaining = 0;
            }
            return;
        }
        if (started == 0)
        {
            started = 1;
            Remaining = settings.GreenSeconds - math.max(0f, StartOffsetSeconds);
        }

        Remaining = math.max(0, Remaining - dt);
        // Repeated subtraction at 60 Hz leaves a fraction of a microsecond
        // after one second. Don't give that residue an entire extra tick.
        if (Remaining < 0.00001f) Remaining = 0f;
        // Start WALK with the parallel green, then leave a clearance interval
        // for people already in the street. Turns still wait on occupied arms.
        bool green = Phase == SignalPhase.NorthSouthGreen || Phase == SignalPhase.EastWestGreen;
        WalkClearing = green && settings.WalkSeconds > 0f &&
            Remaining < settings.GreenSeconds - settings.WalkSeconds;
        if (Remaining > 0) return;

        // Hold only a bumper already entering on green. All-red has a fixed
        // duration. Committed vehicles keep their grants and OccupiedArms still
        // blocks conflicting traffic after the next green starts.
        if (green && entering && occupied) return;
        Phase = Phase == SignalPhase.Walk || Phase == SignalPhase.AllRedToNorthSouth
            ? SignalPhase.NorthSouthGreen : Phase + 1;
        WalkClearing = false;
        if (NorthSouth == LightState.Green || EastWest == LightState.Green)
            Remaining = settings.GreenSeconds;
        else if (NorthSouth == LightState.Yellow || EastWest == LightState.Yellow)
            Remaining = settings.YellowSeconds;
        else
            Remaining = settings.ClearanceSeconds;
    }
}
