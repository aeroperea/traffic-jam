using System;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

[Flags]
public enum PersonFact : byte
{
    None = 0, Paid = 1, Fed = 2, Rested = 4, Entertained = 8
}

public struct PlaceAction
{
    public PersonFact Requires, Adds, Removes;
    public float Seconds;
}

public struct PersonDomain
{
    public BlobArray<PlaceAction> Places;
    // Directed, row-major seconds from source to destination. Infinity means no leg.
    public BlobArray<float> TravelSeconds;
    // Optional compiled policy for this immutable domain. One byte per (place, wage, need).
    public BlobArray<byte> NextActivity;
    // Optional parallel table for a failed first leg. A missing alternative
    // retries the primary plan on the next need tick, as in the live search.
    public BlobArray<byte> RetryActivity;
}

public static class GoapPlanner
{
    public const int MaxPlaces = 16;
    const PersonFact Known = PersonFact.Paid | PersonFact.Fed | PersonFact.Rested | PersonFact.Entertained;

    struct Visit
    {
        public float Seconds;
        public byte First;
        public bool Settled;
    }

    public static bool Choose(ref PersonDomain domain, byte origin, PersonFact facts, PersonFact goal,
        out byte destination, int failedFirst = -1)
    {
        // Standalone domains can use the Burst search directly. For a static city, every
        // resident with the same goal, funds and location shares the same optimal suffix.
        if (domain.NextActivity.Length == 0)
        {
            if ((uint)failedFirst < (uint)domain.Places.Length &&
                Search(ref domain, origin, facts, goal, failedFirst, out destination, out _)) return true;
            return TryNext(ref domain, origin, facts, goal, out destination, out _);
        }
        destination = byte.MaxValue;
        int need = goal == PersonFact.Fed ? 0 : goal == PersonFact.Rested ? 1 :
            goal == PersonFact.Entertained ? 2 : -1;
        if (need < 0 || origin >= domain.Places.Length || (facts & ~PersonFact.Paid) != 0) return false;
        int index = (2 * origin + (int)facts) * 3 + need;
        if (index >= domain.NextActivity.Length) return false;
        destination = domain.NextActivity[index];
        if ((uint)failedFirst < (uint)domain.Places.Length)
        {
            if (failedFirst == destination && index < domain.RetryActivity.Length)
                destination = domain.RetryActivity[index];
            else if (Search(ref domain, origin, facts, goal, failedFirst, out var retry, out _))
                destination = retry;
        }
        return destination < domain.Places.Length;
    }

    // Build once during authoring. Keep the search and lookup order together.
    public static byte[] Compile(ref PersonDomain domain)
        => Compile(ref domain, null);

    public static byte[] Compile(ref PersonDomain domain, byte[] retries)
    {
        if (domain.Places.Length > MaxPlaces) throw new ArgumentOutOfRangeException(nameof(domain));
        var next = new byte[domain.Places.Length * 6];
        if (retries != null && retries.Length != next.Length) throw new ArgumentException(nameof(retries));
        int index = 0;
        for (byte place = 0; place < domain.Places.Length; ++place)
            for (int paid = 0; paid <= 1; ++paid)
                for (int need = 0; need < 3; ++need)
                {
                    var goal = (PersonFact)((int)PersonFact.Fed << need);
                    bool found = TryNext(ref domain, place, (PersonFact)paid, goal, out next[index], out _);
                    if (retries != null)
                        retries[index] = found && Search(ref domain, place, (PersonFact)paid, goal, next[index],
                            out byte retry, out _) ? retry : next[index];
                    ++index;
                }
        return next;
    }

    /// <summary>Return the first activity and total time of a cheapest plan for one unmet goal.</summary>
    public static bool TryNext(ref PersonDomain domain, byte origin, PersonFact facts, PersonFact goal,
        out byte destination, out float cost) =>
        Search(ref domain, origin, facts, goal, -1, out destination, out cost);

    static bool Search(ref PersonDomain domain, byte origin, PersonFact facts, PersonFact goal,
        int failedFirst, out byte destination, out float cost)
    {
        destination = byte.MaxValue;
        cost = float.PositiveInfinity;
        int count = domain.Places.Length;
        if (origin >= count || count > MaxPlaces || domain.TravelSeconds.Length != count * count ||
            ((facts | goal) & ~Known) != 0 || (facts & goal) != 0 ||
            goal == PersonFact.None || ((int)goal & ((int)goal - 1)) != 0)
            return false;

        // An alternative should satisfy the goal or supply a missing prerequisite.
        // Without this, a paid resident could detour to work just to retry the same meal.
        var useful = goal;
        if (failedFirst >= 0)
            for (int i = 0; i < count; ++i)
                if ((domain.Places[i].Adds & goal) != 0)
                    useful |= domain.Places[i].Requires & ~facts;

        // Only Paid can be a prerequisite. Each place has two possible nonterminal states.
        // At most 32 labels fit inline, so a linear minimum scan needs no heap or allocator.
        FixedList512Bytes<Visit> visits = default;
        int start = 2 * origin + (int)(facts & PersonFact.Paid);
        for (int i = 0; i < 2 * count; ++i)
            visits.Add(new Visit { Seconds = i == start ? 0f : float.PositiveInfinity });

        while (true)
        {
            int current = -1;
            float best = cost;
            for (int i = 0; i < visits.Length; ++i)
            {
                var candidate = visits[i];
                if (candidate.Settled || candidate.Seconds >= best) continue;
                best = candidate.Seconds;
                current = i;
            }
            // No remaining prefix can improve the cheapest completed plan.
            if (current < 0) return destination != byte.MaxValue;
            var visit = visits[current];
            visit.Settled = true;
            visits[current] = visit;

            var before = (PersonFact)(current & 1);
            int row = (current / 2) * count;
            for (byte place = 0; place < count; ++place)
            {
                var action = domain.Places[place];
                if (failedFirst >= 0 && current == start &&
                    (place == failedFirst || (action.Adds & useful) == 0)) continue;
                if ((before & action.Requires) != action.Requires ||
                    ((action.Adds | action.Removes) & ~Known) != 0 || (action.Adds & action.Removes) != 0 ||
                    action.Seconds < 0f || !math.isfinite(action.Seconds)) continue;

                float travel = domain.TravelSeconds[row + place];
                if (travel < 0f || !math.isfinite(travel)) continue;
                float seconds = best + travel + action.Seconds;
                if (seconds >= cost) continue;

                byte first = current == start ? place : visit.First;
                var after = (before & ~action.Removes) | action.Adds;
                if ((after & goal) != 0)
                {
                    destination = first;
                    cost = seconds;
                    continue;
                }

                int next = 2 * place + (int)(after & PersonFact.Paid);
                if (seconds < visits[next].Seconds)
                    visits[next] = new Visit { Seconds = seconds, First = first };
            }
        }
    }
}
