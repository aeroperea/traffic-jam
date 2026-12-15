using Unity.Entities;
using Unity.Mathematics;

public enum LightState : byte { Green, Yellow, Red }

public enum SignalPhase : byte
{
    NorthSouthGreen, NorthSouthYellow, AllRedToEastWest,
    EastWestGreen, EastWestYellow, AllRedToNorthSouth, Walk
}

/// <summary>A signal controller for one road tile, with room for two compatible movements.</summary>
public struct JunctionSignal : IComponentData
{
    public int RoadIndex;
    public uint OccupantTripId, SecondTripId;
    public uint RightOnRedTripId;
    public float StartOffsetSeconds, Remaining;
    public SignalPhase Phase;
    public const byte NorthSouthArms = (1 << (int)RoadDirection.North) | (1 << (int)RoadDirection.South);
    public const byte EastWestArms = (1 << (int)RoadDirection.East) | (1 << (int)RoadDirection.West);
    const byte AllArms = NorthSouthArms | EastWestArms;
    public byte RequestedArms, OccupiedArms, VehicleArms;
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
    public byte OpenArms => Remaining > 0 && !WalkClearing ? (byte)(ParallelArms & ~VehicleArms) : (byte)0;
    public byte ProtectedArms => (byte)(OccupiedArms | (RequestedArms & OpenArms));
    public bool WalkOpen => OpenArms != 0;
    public bool PedestriansActive => Phase == SignalPhase.Walk || ProtectedArms != 0;
    byte started;

    public bool HasGrant(uint id) => id != 0 && (id == OccupantTripId || id == SecondTripId);

    public LightState NorthSouth => Phase == SignalPhase.NorthSouthGreen ? LightState.Green :
        Phase == SignalPhase.NorthSouthYellow ? LightState.Yellow : LightState.Red;

    public LightState EastWest => Phase == SignalPhase.EastWestGreen ? LightState.Green :
        Phase == SignalPhase.EastWestYellow ? LightState.Yellow : LightState.Red;

    public bool Allows(RoadDirection entrySide)
    {
        bool ns = entrySide == RoadDirection.North || entrySide == RoadDirection.South;
        return (ns ? NorthSouth : EastWest) == LightState.Green;
    }

    public void Advance(float dt, in TrafficSettings settings, bool entering, bool occupied)
    {
        VehicleArms = 0;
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
