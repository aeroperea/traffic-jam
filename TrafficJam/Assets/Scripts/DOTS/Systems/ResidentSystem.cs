using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

public struct ResidentNetwork : IComponentData
{
    public BlobAssetReference<PersonDomain> Domain;
    public float NeedInterval;
}

// No lane IDs, car references or route buffers. Any transport provider can fulfil this journey.
public enum JourneyStatus : byte { Idle, Requested, InTransit, Arrived, Failed, Walking, ToCar, FromCar }

public struct ResidentJourney : IComponentData
{
    public byte From, To;
    public JourneyStatus Status;
}

public struct ResidentState : IComponentData
{
    public float ActivityLeft;
    public byte Hunger, Fatigue, Boredom, Place;
    public PersonFact Goal, Facts;
    // Use a spare byte to break ties fairly when long queues saturate several needs.
    public byte FirstNeed;
    // Zero means no failed leg. Keep destination zero representable in the last padding byte.
    byte failedPlacePlusOne;

    public static ResidentState Create(int index, int placeCount)
    {
        var random = Random.CreateFromIndex((uint)index);
        var person = new ResidentState
        {
            Place = (byte)(index % placeCount),
            Hunger = (byte)random.NextInt(10, 90),
            Fatigue = (byte)random.NextInt(10, 90),
            Boredom = (byte)random.NextInt(10, 90),
            Facts = random.NextBool() ? PersonFact.Paid : PersonFact.None
        };
        // A mix of initial goals at every origin, including residents who must first work.
        switch ((index + index / placeCount) % 3)
        {
            case 0: person.Hunger = 100; break;
            case 1: person.Fatigue = 100; break;
            case 2: person.Boredom = 100; break;
        }
        return person;
    }

    public void Step(ref PersonDomain domain, ref ResidentJourney trip, float dt, int needTicks)
    {
        if (needTicks > 0)
        {
            Hunger = (byte)math.min(255, Hunger + 5 * needTicks);
            Fatigue = (byte)math.min(255, Fatigue + 4 * needTicks);
            Boredom = (byte)math.min(255, Boredom + 3 * needTicks);
        }

        if (trip.Status != JourneyStatus.Idle)
        {
            if (trip.Status != JourneyStatus.Arrived && trip.Status != JourneyStatus.Failed) return;
            failedPlacePlusOne = 0;
            if (trip.From == Place && trip.To < domain.Places.Length)
            {
                if (trip.Status == JourneyStatus.Arrived)
                {
                    Place = trip.To;
                    ActivityLeft = domain.Places[Place].Seconds;
                }
                else if (Goal != PersonFact.None)
                    failedPlacePlusOne = (byte)(trip.To + 1);
            }
            // Failed travel leaves the location, funds and goal intact. Retry next need tick.
            trip = default;
            return;
        }

        if (ActivityLeft > 0f)
        {
            ActivityLeft = math.max(0f, ActivityLeft - dt);
            if (ActivityLeft > 0f) return;
            var action = domain.Places[Place];
            if ((Facts & action.Requires) != action.Requires) return;
            Facts = ((Facts & ~action.Removes) | action.Adds) & PersonFact.Paid;
            if ((action.Adds & PersonFact.Fed) != 0) Hunger = 0;
            if ((action.Adds & PersonFact.Rested) != 0) Fatigue = 0;
            if ((action.Adds & PersonFact.Entertained) != 0) Boredom = 0;
            if ((action.Adds & Goal) != 0)
            {
                FirstNeed = (byte)(Goal == PersonFact.Fed ? 1 : Goal == PersonFact.Rested ? 2 : 0);
                Goal = PersonFact.None;
                return;
            }
            // A prerequisite (e.g. earning a wage) finished. Continue toward the same goal.
        }
        else if (needTicks == 0) return;

        if (Goal == PersonFact.None)
        {
            int highest = math.max((int)Hunger, math.max((int)Fatigue, Boredom));
            if (highest < 100) return;
            for (int offset = 0; offset < 3; ++offset)
            {
                int need = (FirstNeed + offset) % 3;
                int value = need == 0 ? Hunger : need == 1 ? Fatigue : Boredom;
                if (value != highest) continue;
                Goal = (PersonFact)((int)PersonFact.Fed << need);
                break;
            }
        }

        int failedFirst = failedPlacePlusOne - 1;
        failedPlacePlusOne = 0;
        if (!GoapPlanner.Choose(ref domain, Place, Facts, Goal, out byte next, failedFirst)) return;
        if (next == Place)
            ActivityLeft = domain.Places[Place].Seconds;
        else
            trip = new ResidentJourney { From = Place, To = next, Status = JourneyStatus.Requested };
    }
}

[BurstCompile]
[UpdateInGroup(typeof(FixedStepSimulationSystemGroup), OrderFirst = true)]
public partial struct ResidentSystem : ISystem
{
    float elapsed, needTime;

    [BurstCompile]
    public void OnCreate(ref SystemState state) => state.RequireForUpdate<ResidentNetwork>();

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        elapsed += SystemAPI.Time.DeltaTime;
        if (elapsed < 0.25f) return;
        var network = SystemAPI.GetSingleton<ResidentNetwork>();
        if (!network.Domain.IsCreated) return;
        needTime += elapsed;
        float interval = math.max(0.1f, network.NeedInterval);
        int ticks = (int)math.floor(needTime / interval);
        needTime -= ticks * interval;
        state.Dependency = new Think
        {
            Domain = network.Domain, Delta = elapsed, NeedTicks = ticks
        }.ScheduleParallel(state.Dependency);
        elapsed = 0f;
    }

    [BurstCompile]
    partial struct Think : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<PersonDomain> Domain;
        public float Delta;
        public int NeedTicks;

        void Execute(ref ResidentState person, ref ResidentJourney journey)
        {
            if (NeedTicks == 0 && journey.Status != JourneyStatus.Arrived && journey.Status != JourneyStatus.Failed &&
                (journey.Status != JourneyStatus.Idle || person.ActivityLeft <= 0f)) return;
            person.Step(ref Domain.Value, ref journey, Delta, NeedTicks);
        }
    }
}
