#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;

public class GoapPlannerTests
{
    const float Blocked = float.PositiveInfinity;
    static PlaceAction Home => new PlaceAction { Adds = PersonFact.Rested, Seconds = 1 };
    static PlaceAction Work => new PlaceAction { Adds = PersonFact.Paid, Seconds = 3 };
    static PlaceAction Meal => new PlaceAction
    {
        Requires = PersonFact.Paid, Removes = PersonFact.Paid, Adds = PersonFact.Fed, Seconds = 2
    };

    static BlobAssetReference<PersonDomain> Build(PlaceAction[] places, params float[] travel)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var domain = ref builder.ConstructRoot<PersonDomain>();
        builder.Construct(ref domain.Places, places);
        builder.Construct(ref domain.TravelSeconds, travel);
        return builder.CreateBlobAssetReference<PersonDomain>(Allocator.Persistent);
    }

    static void NoPlan(ref PersonDomain domain, byte origin, PersonFact facts, PersonFact goal)
    {
        Assert.IsFalse(GoapPlanner.TryNext(ref domain, origin, facts, goal, out var destination, out var cost));
        Assert.AreEqual(byte.MaxValue, destination);
        Assert.AreEqual(float.PositiveInfinity, cost);
    }

    [Test]
    public void PaidResidentCanEatInPlaceButStillNeedsServiceTime()
    {
        using var blob = Build(new[] { Meal }, 0);
        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 0, PersonFact.Paid, PersonFact.Fed,
            out var first, out var cost));
        Assert.AreEqual(0, first);
        Assert.AreEqual(2, cost);
        NoPlan(ref blob.Value, 0, PersonFact.None, PersonFact.Fed);
    }

    [Test]
    public void EarningAllowsReturningToTheOriginalPlaceForAMeal()
    {
        using var blob = Build(new[] { Meal, Work }, 0, 2, 5, 0);
        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 0, PersonFact.None, PersonFact.Fed,
            out var first, out var cost));
        Assert.AreEqual(1, first);
        Assert.AreEqual(12, cost); // Travel 2, earn 3, travel 5, eat 2.

        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 1, PersonFact.Paid, PersonFact.Fed,
            out first, out cost));
        Assert.AreEqual(0, first);
        Assert.AreEqual(7, cost);
    }

    [TestCase(20f, 2, 11f)]
    [TestCase(5f, 4, 6f)]
    public void ChoosesByWholePlanCostIncludingTravelAndService(float freeMealSeconds, int expected, float total)
    {
        var freeMeal = new PlaceAction { Adds = PersonFact.Fed, Seconds = freeMealSeconds };
        // The closest workplace has a much longer onward journey than the second one.
        using var blob = Build(new[] { Home, Work, Work, Meal, freeMeal },
            0,       1,       4,       1,  1,
            Blocked, 0,       Blocked, 15, Blocked,
            Blocked, Blocked, 0,       2,  Blocked,
            Blocked, Blocked, Blocked, 0,  Blocked,
            Blocked, Blocked, Blocked, Blocked, 0);
        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 0, PersonFact.Rested, PersonFact.Fed,
            out var first, out var cost));
        Assert.AreEqual(expected, first);
        Assert.AreEqual(total, cost);
    }

    [Test]
    public void SpendingMoneyOnAnIntermediateActivityRequiresEarningAgain()
    {
        var show = new PlaceAction
        {
            Requires = PersonFact.Paid, Removes = PersonFact.Paid, Adds = PersonFact.Entertained, Seconds = 1
        };
        using var blob = Build(new[] { Home, show, Work, Meal },
            0,       1,       Blocked, Blocked,
            Blocked, 0,       1,       1,
            Blocked, Blocked, 0,       1,
            Blocked, Blocked, Blocked, 0);
        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 0, PersonFact.Paid, PersonFact.Fed,
            out var first, out var cost));
        Assert.AreEqual(1, first);
        Assert.AreEqual(9, cost);
    }

    [Test]
    public void UnreachableMealDoesNotSendResidentToWorkForAPartialPlan()
    {
        using var blob = Build(new[] { Home, Work, Meal },
            0,       1,       1,
            Blocked, 0,       Blocked,
            Blocked, Blocked, 0);
        NoPlan(ref blob.Value, 0, PersonFact.None, PersonFact.Fed);
        Assert.IsTrue(GoapPlanner.TryNext(ref blob.Value, 0, PersonFact.None, PersonFact.Paid,
            out var first, out var cost));
        Assert.AreEqual(1, first);
        Assert.AreEqual(4, cost);
    }

    [Test]
    public void InvalidOrSatisfiedGoalsAndUnsupportedPreconditionsDoNotPlan()
    {
        var unsupported = new PlaceAction { Requires = PersonFact.Rested, Adds = PersonFact.Fed };
        using var blob = Build(new[] { Home, unsupported }, 0, 1, 1, 0);
        NoPlan(ref blob.Value, 0, PersonFact.Rested, PersonFact.Rested);
        NoPlan(ref blob.Value, 0, PersonFact.Rested, PersonFact.Fed);
        NoPlan(ref blob.Value, 0, PersonFact.None, PersonFact.None);
        NoPlan(ref blob.Value, 0, PersonFact.None, PersonFact.Fed | PersonFact.Rested);
        NoPlan(ref blob.Value, 0, PersonFact.None, (PersonFact)16);
        NoPlan(ref blob.Value, 2, PersonFact.None, PersonFact.Rested);
    }

    [Test]
    public void HandlesAllThirtyTwoStatesAndRejectsMalformedDimensions()
    {
        var places = new PlaceAction[16];
        places[15] = Meal;
        using var full = Build(places, new float[16 * 16]);
        Assert.IsTrue(GoapPlanner.TryNext(ref full.Value, 15, PersonFact.Paid, PersonFact.Fed,
            out var first, out var cost));
        Assert.AreEqual(15, first);
        Assert.AreEqual(2, cost);

        using var tooMany = Build(new PlaceAction[17], new float[17 * 17]);
        NoPlan(ref tooMany.Value, 0, PersonFact.None, PersonFact.Paid);
        using var truncated = Build(new[] { Work, Home }, 0, 1, 1);
        NoPlan(ref truncated.Value, 0, PersonFact.None, PersonFact.Paid);
    }
}
#endif
