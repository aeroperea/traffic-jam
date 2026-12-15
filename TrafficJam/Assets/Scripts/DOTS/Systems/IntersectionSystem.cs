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
    public bool WalkRequested, WalkOccupied;
    public bool WalkOpen => Phase == SignalPhase.Walk && Remaining > 0;
    public bool PedestriansActive => Phase == SignalPhase.Walk || WalkOccupied;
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
        if (started == 0)
        {
            started = 1;
            Remaining = settings.GreenSeconds - math.max(0f, StartOffsetSeconds);
        }

        Remaining = math.max(0, Remaining - dt);
        if (Remaining > 0) return;

        // Finish any committed entry before yellow. Keep all-red until the rear clears.
        if (entering || (occupied && NorthSouth == LightState.Red && EastWest == LightState.Red))
            return;

        // Admit pedestrians only after both vehicle phases and a clear junction.
        // The timer closes admission. The last pedestrian controls clearance.
        if (Phase == SignalPhase.AllRedToNorthSouth && WalkRequested && settings.WalkSeconds > 0f)
        {
            Phase = SignalPhase.Walk;
            Remaining = settings.WalkSeconds;
            return;
        }
        if (WalkOccupied) return;
        Phase = Phase == SignalPhase.Walk || Phase == SignalPhase.AllRedToNorthSouth
            ? SignalPhase.NorthSouthGreen : Phase + 1;
        if (NorthSouth == LightState.Green || EastWest == LightState.Green)
            Remaining = settings.GreenSeconds;
        else if (NorthSouth == LightState.Yellow || EastWest == LightState.Yellow)
            Remaining = settings.YellowSeconds;
        else
            Remaining = settings.ClearanceSeconds;
    }
}
