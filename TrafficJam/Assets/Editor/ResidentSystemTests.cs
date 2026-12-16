#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Core;
using Unity.Entities;

public class ResidentSystemTests
{
    static BlobAssetReference<PersonDomain> Domain()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var domain = ref builder.ConstructRoot<PersonDomain>();
        builder.Construct(ref domain.Places,
            new PlaceAction { Adds = PersonFact.Rested, Seconds = 1 },
            new PlaceAction { Adds = PersonFact.Paid, Seconds = 1 },
            new PlaceAction { Adds = PersonFact.Fed, Requires = PersonFact.Paid, Removes = PersonFact.Paid, Seconds = 1 },
            new PlaceAction { Adds = PersonFact.Entertained, Seconds = 1 });
        builder.Construct(ref domain.TravelSeconds,
            0f, 4f, 2f, 4f, 4f, 0f, 2f, 3f, 2f, 2f, 0f, 2f, 4f, 3f, 2f, 0f);
        return builder.CreateBlobAssetReference<PersonDomain>(Allocator.Persistent);
    }

    static BlobAssetReference<PersonDomain> Alternatives(bool compiled)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var domain = ref builder.ConstructRoot<PersonDomain>();
        var meal = new PlaceAction
        {
            Requires = PersonFact.Paid, Removes = PersonFact.Paid, Adds = PersonFact.Fed, Seconds = 1
        };
        var job = new PlaceAction { Adds = PersonFact.Paid, Seconds = 1 };
        builder.Construct(ref domain.Places, meal, job, meal, job, job,
            new PlaceAction { Adds = PersonFact.Rested, Seconds = 1 });
        var travel = builder.Allocate(ref domain.TravelSeconds, 36);
        for (int i = 0; i < 36; ++i) travel[i] = i % 6 == i / 6 ? 0f : float.PositiveInfinity;
        // Home 5 has two restaurants and three jobs. Job 3 is closer than
        // job 4 but costs much more to reach the restaurant afterwards.
        travel[5 * 6] = 1;
        travel[5 * 6 + 1] = 1;
        travel[5 * 6 + 2] = 11;
        travel[5 * 6 + 3] = 2;
        travel[5 * 6 + 4] = 4;
        travel[1 * 6] = 1;
        travel[3 * 6] = 20;
        travel[4 * 6] = 2;
        if (compiled)
        {
            using var source = builder.CreateBlobAssetReference<PersonDomain>(Allocator.Temp);
            var retries = new byte[source.Value.Places.Length * 6];
            builder.Construct(ref domain.NextActivity, GoapPlanner.Compile(ref source.Value, retries));
            builder.Construct(ref domain.RetryActivity, retries);
        }
        return builder.CreateBlobAssetReference<PersonDomain>(Allocator.Persistent);
    }

    [TestCase(true)]
    [TestCase(false)]
    public void FailedMealAtPlaceZeroSelectsAnotherRestaurantForOnlyThisResident(bool compiled)
    {
        using var domain = Alternatives(compiled);
        var person = new ResidentState { Place = 5, Hunger = 100, Facts = PersonFact.Paid };
        var trip = new ResidentJourney();
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(0, trip.To);
        trip.Status = JourneyStatus.Failed;
        person.Step(ref domain.Value, ref trip, 1, 0);
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(JourneyStatus.Idle, trip.Status);
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(JourneyStatus.Requested, trip.Status);
        Assert.AreEqual(2, trip.To);
        Assert.AreEqual(5, person.Place);
        Assert.AreEqual(PersonFact.Paid, person.Facts);
        Assert.AreEqual(PersonFact.Fed, person.Goal);
        Assert.AreEqual(110, person.Hunger);
        Assert.IsTrue(GoapPlanner.Choose(ref domain.Value, 5, PersonFact.Paid, PersonFact.Fed, out byte normal));
        Assert.AreEqual(0, normal);
        trip.Status = JourneyStatus.Arrived;
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(2, person.Place);
        Assert.AreEqual(110, person.Hunger);
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(0, person.Hunger);
        Assert.AreEqual(PersonFact.None, person.Facts);
    }

    [Test]
    public void BakedRetriesAgreeWithSearchForEveryOriginNeedAndFailure()
    {
        using var raw = Alternatives(false);
        using var baked = Alternatives(true);
        Assert.AreEqual(baked.Value.NextActivity.Length, baked.Value.RetryActivity.Length);
        for (byte origin = 0; origin < raw.Value.Places.Length; ++origin)
        for (int paid = 0; paid < 2; ++paid)
        for (int need = 0; need < 3; ++need)
        for (int failed = -1; failed < raw.Value.Places.Length; ++failed)
        {
            var goal = (PersonFact)((int)PersonFact.Fed << need);
            bool expected = GoapPlanner.Choose(ref raw.Value, origin, (PersonFact)paid, goal, out var a, failed);
            bool actual = GoapPlanner.Choose(ref baked.Value, origin, (PersonFact)paid, goal, out var b, failed);
            Assert.AreEqual(expected, actual);
            Assert.AreEqual(a, b);
        }
    }

    [Test]
    public void FailedWorkTripReplansUsingTheWholeRemainingMealCost()
    {
        using var domain = Alternatives(true);
        var person = new ResidentState { Place = 5, Hunger = 100 };
        var trip = new ResidentJourney();
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(1, trip.To);
        trip.Status = JourneyStatus.Failed;
        person.Step(ref domain.Value, ref trip, 1, 0);
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(4, trip.To);
        Assert.AreEqual(PersonFact.None, person.Facts);
        Assert.AreEqual(PersonFact.Fed, person.Goal);
        trip.Status = JourneyStatus.Arrived;
        person.Step(ref domain.Value, ref trip, 1, 0);
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(PersonFact.Paid, person.Facts);
        Assert.AreEqual(JourneyStatus.Requested, trip.Status);
        Assert.AreEqual(4, trip.From);
        Assert.AreEqual(0, trip.To);
    }

    [Test]
    public void ParallelResidentsPlanWithoutRoadsOrCars()
    {
        using var domain = Domain();
        using var world = new World("Independent residents");
        var em = world.EntityManager;
        var network = em.CreateEntity(typeof(ResidentNetwork));
        em.SetComponentData(network, new ResidentNetwork { Domain = domain, NeedInterval = 1 });
        var archetype = em.CreateArchetype(typeof(ResidentState), typeof(ResidentJourney));
        using var people = em.CreateEntity(archetype, 4096, Allocator.Temp);
        for (int i = 0; i < people.Length; ++i)
            em.SetComponentData(people[i], new ResidentState
            {
                Hunger = 95, Facts = (i & 1) == 0 ? PersonFact.None : PersonFact.Paid
            });

        var brain = world.CreateSystem<ResidentSystem>();
        for (int step = 1; step <= 4; ++step)
        {
            world.SetTime(new TimeData(step * 0.25, 0.25f));
            brain.Update(world.Unmanaged);
        }
        em.CompleteAllTrackedJobs();
        for (int i = 0; i < people.Length; ++i)
        {
            var request = em.GetComponentData<ResidentJourney>(people[i]);
            var person = em.GetComponentData<ResidentState>(people[i]);
            if (request.Status != JourneyStatus.Requested || request.From != 0 ||
                request.To != ((i & 1) == 0 ? 1 : 2) || person.Goal != PersonFact.Fed ||
                person.Place != 0 || person.Hunger != 100)
                Assert.Fail($"Wrong plan or premature activity at resident {i}.");
        }
        Assert.AreEqual(12, UnsafeUtility.SizeOf<ResidentState>());
        Assert.AreEqual(3, UnsafeUtility.SizeOf<ResidentJourney>());
    }

    [Test]
    public void FailedTripRetainsWageAndGoalUntilMealIsActuallyFinished()
    {
        using var domain = Domain();
        var person = new ResidentState { Hunger = 120, Facts = PersonFact.Paid };
        var trip = new ResidentJourney();
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(2, trip.To);
        trip.Status = JourneyStatus.Failed;
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(0, person.Place);
        Assert.AreEqual(JourneyStatus.Idle, trip.Status);
        Assert.AreEqual(PersonFact.Fed, person.Goal);
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(JourneyStatus.Requested, trip.Status);
        Assert.AreEqual(2, trip.To);
        trip.Status = JourneyStatus.Arrived;
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(2, person.Place);
        Assert.AreEqual(135, person.Hunger);
        Assert.AreEqual(PersonFact.Paid, person.Facts);
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(0, person.Hunger);
        Assert.AreEqual(PersonFact.None, person.Facts);
        Assert.AreEqual(PersonFact.None, person.Goal);
    }

    [Test]
    public void LongQueuesDoNotStarveTiedNeeds()
    {
        using var domain = Domain();
        var person = new ResidentState();
        var trip = new ResidentJourney();
        foreach (var next in new[] { PersonFact.Fed, PersonFact.Rested, PersonFact.Entertained })
        {
            person.Hunger = person.Fatigue = person.Boredom = 255;
            person.Place = (byte)(next == PersonFact.Fed ? 2 : next == PersonFact.Rested ? 0 : 3);
            person.Facts = PersonFact.Paid;
            person.Step(ref domain.Value, ref trip, 1, 1);
            Assert.AreEqual(next, person.Goal);
            person.Step(ref domain.Value, ref trip, 1, 0);
            Assert.AreEqual(PersonFact.None, person.Goal);
        }
    }

    [Test]
    public void HighestNeedCanBeMetLocallyWithoutBooking()
    {
        using var domain = Domain();
        var person = new ResidentState { Hunger = 120, Fatigue = 150 };
        var trip = new ResidentJourney();
        person.Step(ref domain.Value, ref trip, 1, 1);
        Assert.AreEqual(PersonFact.Rested, person.Goal);
        Assert.AreEqual(JourneyStatus.Idle, trip.Status);
        Assert.AreEqual(154, person.Fatigue);
        person.Step(ref domain.Value, ref trip, 1, 0);
        Assert.AreEqual(0, person.Fatigue);
        Assert.AreEqual(125, person.Hunger);
    }
}
#endif
