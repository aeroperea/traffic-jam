#if UNITY_INCLUDE_TESTS
using System;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;

/// <summary>Trace the city's real bookings from the road entrance through activity completion.</summary>
public sealed class ResidentTripCheck : IDisposable
{
    sealed class History
    {
        public ResidentState Previous;
        public Entity Car;
        public byte Destination;
        public bool SawExit, Visiting, Earned, OnFoot, LastMile;
    }

    const PersonFact Needs = PersonFact.Fed | PersonFact.Rested | PersonFact.Entertained;
    readonly EntityManager em;
    readonly Entity network;
    readonly PlaceAccess[] access;
    readonly Dictionary<Entity, History> people = new();
    readonly HashSet<Entity> booked = new();
    BlobAssetReference<PersonDomain> domain;
    EntityQuery residents;
    PersonFact satisfied;
    int trips, arrivals, earnedMeals;
    int directWalks, transfers;
    readonly HashSet<Entity> parked = new();
    readonly HashSet<Entity> localBays = new(), localArrivals = new();
    EntityQuery bays;

    public ResidentTripCheck(EntityManager em, Entity network)
    {
        this.em = em;
        this.network = network;
        bays = em.CreateEntityQuery(ComponentType.ReadOnly<ParkedVehicle>());
        domain = em.GetComponentData<ResidentNetwork>(network).Domain;
        access = em.GetBuffer<PlaceAccess>(network, true).AsNativeArray().ToArray();
        var publicSpaces = em.GetBuffer<AmbientBay>(network, true);
        foreach (var place in access)
            Assert.AreEqual(Entity.Null, publicSpaces[place.Entrance].Value, "Do not park at a pickup.");
        foreach (var space in publicSpaces)
            if (space.Value != Entity.Null)
                Assert.IsTrue(em.HasComponent<ParkingBay>(space.Value) && localBays.Add(space.Value));
        Assert.Greater(localBays.Count, 0);
        Assert.IsTrue(domain.IsCreated);
        Assert.AreEqual(domain.Value.Places.Length, access.Length);
        CheckWalkCache();
        residents = em.CreateEntityQuery(ComponentType.ReadOnly<ResidentState>(),
            ComponentType.ReadOnly<ResidentJourney>());
    }

    public void Dispose() { residents.Dispose(); bays.Dispose(); }

    void CheckWalkCache()
    {
        var routes = em.GetComponentData<WalkRouteCache>(network).Routes;
        var graph = em.GetComponentData<PedestrianNetwork>(network).Graph;
        int count = 0;
        Assert.AreEqual(10, access.Length);
        for (int i = 0; i < access.Length; ++i)
        {
            var from = access[i];
            Assert.IsTrue(from.Curbside);
            Assert.IsTrue(em.HasComponent<ParkingBay>(from.Queue));
            for (int j = 0; j < access.Length; ++j)
            {
                if (j == i) continue;
                Assert.IsTrue(WalkRouting.TryDistance(ref graph.Value, from.Door, access[j].Door, out var metres),
                    $"No walking connection from building {i} to {j}.");
                if ((from.WalkMask & (1 << j)) == 0) continue;
                var path = routes.Value.Paths[PlaceAccess.WalkKey(i, j) - 1];
                Assert.Greater(path.Count, 0);
                Assert.LessOrEqual(metres, em.GetComponentData<RoadNetwork>(network).Graph.Value.FiveLane ? 187.5f : 125f);
                ++count;
            }
            if (Unity.Mathematics.math.distancesq(from.Door, from.Curb) <= 1) continue;
            Assert.Greater(routes.Value.Paths[PlaceAccess.WalkKey(i, PlaceAccess.ToCurb) - 1].Count, 0);
            Assert.Greater(routes.Value.Paths[PlaceAccess.WalkKey(i, PlaceAccess.FromCurb) - 1].Count, 0);
        }
        UnityEngine.Debug.Log($"WALK ROUTES {count} direct walks, 90 connected pairs, {routes.Value.Steps.Length} shared steps.");
        Assert.Greater(count, 0);
    }

    History Track(Entity person, ResidentState state)
    {
        if (!people.TryGetValue(person, out var history))
            people.Add(person, history = new History { Previous = state });
        return history;
    }

    public void Sample(NativeArray<Entity> cars)
    {
        booked.Clear();
        using var parkedCars = bays.ToEntityArray(Allocator.Temp);
        var spaces = new HashSet<Entity>();
        foreach (var car in parkedCars)
        {
            var bay = em.GetComponentData<ParkedVehicle>(car).Bay;
            if (!spaces.Add(bay) || !em.GetComponentData<ParkingBay>(bay).Reserved || em.HasComponent<Car>(car))
                Assert.Fail($"Illegal parking by {car} at {bay}");
            if (localBays.Contains(bay)) localArrivals.Add(car);
            else parked.Add(car);
        }
        foreach (var gate in em.GetBuffer<DepartureGate>(network, true))
        {
            if (gate.Queue == Entity.Null) continue;
            var orders = em.GetBuffer<VehicleOrder>(gate.Queue, true);
            // Pickups before Head can still be present until the next FIFO compaction.
            for (int i = gate.Head; i < orders.Length; ++i)
            {
                var order = orders[i];
                var request = em.GetComponentData<ResidentJourney>(order.Requester);
                if (!booked.Add(order.Requester) || request.From >= access.Length || request.To >= access.Length ||
                    access[request.From].Queue != gate.Queue || access[request.To].Exit != order.DestinationLane)
                    Assert.Fail($"Duplicate or misrouted queued booking for {order.Requester} on {gate.Queue}.");
            }
        }
        foreach (var car in cars)
        {
            if (!em.HasComponent<VehicleRequester>(car)) continue;
            var booking = em.GetComponentData<VehicleRequester>(car);
            var person = booking.Value;
            var trip = em.GetComponentData<VehicleTrip>(car);
            if (!spaces.Add(booking.Bay) || !em.GetComponentData<ParkingBay>(booking.Bay).Reserved)
                Assert.Fail($"Duplicate or unreserved bay on trip {trip.Id}");
            if (person == Entity.Null)
            {
                if (trip.StopAtCurb == 0 || em.GetBuffer<AmbientBay>(network, true)[trip.DestinationLane].Value != booking.Bay)
                    Assert.Fail($"Local trip {trip.Id} has no matching destination.");
                continue;
            }
            var journey = em.GetComponentData<ResidentJourney>(person);
            var state = em.GetComponentData<ResidentState>(person);
            if (journey.Status != JourneyStatus.InTransit || journey.From != state.Place ||
                journey.From == journey.To || journey.From >= access.Length || journey.To >= access.Length ||
                access[journey.From].Entrance != trip.StartLane || access[journey.To].Exit != trip.DestinationLane ||
                state.Goal == PersonFact.None || state.ActivityLeft > 0f)
                Assert.Fail($"Trip {trip.Id} ({trip.StartLane} to {trip.DestinationLane}) mismatches " +
                    $"{person}'s {journey.Status} request from {journey.From} to {journey.To} for {state.Goal}.");

            var h = Track(person, state);
            if (!booked.Add(person) || (h.Car != Entity.Null && h.Car != car))
                Assert.Fail($"Duplicate booking for {person} while riding in {car}.");
            if (h.Car == Entity.Null)
            {
                if (!GoapPlanner.TryNext(ref domain.Value, state.Place, state.Facts, state.Goal, out var next, out _) ||
                    next != journey.To)
                    Assert.Fail($"Trip {trip.Id} to {journey.To} is outside {person}'s plan for {state.Goal}.");
                ++trips;
                h.Car = car;
                h.Destination = journey.To;
            }
            if (trip.Status == TripStatus.Driving && em.GetComponentData<VehicleState>(car).LaneId == trip.DestinationLane)
                h.SawExit = true;
        }

        using var population = residents.ToEntityArray(Allocator.Temp);
        foreach (var person in population)
        {
            var state = em.GetComponentData<ResidentState>(person);
            var journey = em.GetComponentData<ResidentJourney>(person);
            var h = Track(person, state);
            if (journey.Status == JourneyStatus.Failed || state.Place >= access.Length ||
                (journey.Status == JourneyStatus.InTransit) != booked.Contains(person))
                Assert.Fail($"Invalid journey for {person} at place {state.Place} ({journey.Status}).");
            if (journey.Status == JourneyStatus.Walking || journey.Status == JourneyStatus.FromCar)
            {
                var walking = em.GetComponentData<WalkRequest>(person);
                if (walking.Status == WalkStatus.Walking)
                {
                    Assert.AreNotEqual(0, walking.RouteKey, "City walk did not use a shared path.");
                    if (journey.Status == JourneyStatus.Walking)
                    {
                        if ((access[journey.From].WalkMask & (1 << journey.To)) == 0 || h.Car != Entity.Null)
                            Assert.Fail($"Unplanned walk for {person}");
                        h.OnFoot = true;
                        h.Destination = journey.To;
                    }
                    else h.LastMile = true;
                }
            }
            if (h.Previous.Place != state.Place)
            {
                if ((!h.SawExit && !h.OnFoot) || state.Place != h.Destination || booked.Contains(person) || state.ActivityLeft <= 0f)
                    Assert.Fail($"{person} began a visit to {state.Place} without completing the matching trip.");
                if (h.OnFoot) ++directWalks;
                if (h.LastMile && h.SawExit) ++transfers;
                h.OnFoot = h.LastMile = false;
                ++arrivals;
                h.Car = Entity.Null;
                h.SawExit = false;
                h.Visiting = true;
            }
            CheckEffects(person, h, state);
            h.Previous = state;
        }
    }

    void CheckEffects(Entity person, History h, ResidentState state)
    {
        var before = h.Previous;
        PersonFact eased = PersonFact.None;
        if (state.Hunger < before.Hunger) eased |= PersonFact.Fed;
        if (state.Fatigue < before.Fatigue) eased |= PersonFact.Rested;
        if (state.Boredom < before.Boredom) eased |= PersonFact.Entertained;
        if (before.ActivityLeft <= 0f || state.ActivityLeft > 0f || before.Place != state.Place)
        {
            if (eased != PersonFact.None || state.Facts != before.Facts)
                Assert.Fail($"{person} changed needs ({eased}) or payment without completing an activity.");
            return;
        }

        var action = domain.Value.Places[state.Place];
        var expectedFacts = ((before.Facts & ~action.Removes) | action.Adds) & PersonFact.Paid;
        if ((before.Facts & action.Requires) != action.Requires || state.Facts != expectedFacts ||
            (eased & ~action.Adds) != 0 || ((action.Adds & before.Goal) != 0 && state.Goal != PersonFact.None) ||
            ((action.Adds & PersonFact.Fed) != 0 && state.Hunger != 0) ||
            ((action.Adds & PersonFact.Rested) != 0 && state.Fatigue != 0) ||
            ((action.Adds & PersonFact.Entertained) != 0 && state.Boredom != 0))
            Assert.Fail($"Wrong effects for {person} at {state.Place}. Expected {action.Adds}, " +
                $"observed need changes {eased} and payment {before.Facts} to {state.Facts}.");

        // A local activity is valid, but only completed journeys count toward coverage.
        if (h.Visiting && before.Goal == eased && state.Goal == PersonFact.None)
        {
            satisfied |= eased;
            if (eased == PersonFact.Fed && h.Earned) ++earnedMeals;
        }
        if (state.Facts == PersonFact.None) h.Earned = false;
        else if (before.Facts == PersonFact.None)
            h.Earned = h.Visiting && before.Goal == PersonFact.Fed && state.Goal == PersonFact.Fed;
        h.Visiting = false;
    }

    public void AssertCoverage()
    {
        UnityEngine.Debug.Log($"RESIDENTS {people.Count} people, {trips} bookings, {arrivals} arrivals, " +
            $"satisfied {satisfied}, {earnedMeals} completed work-to-meal plans.");
        UnityEngine.Debug.Log($"TRANSFERS {directWalks} walks, {transfers} park and walk, {parked.Count} parked cars.");
        Assert.Greater(directWalks, 0);
        Assert.Greater(transfers, 0);
        Assert.Greater(parked.Count, 0);
        UnityEngine.Debug.Log($"LOCAL PARKING {localArrivals.Count} trips to {localBays.Count} public spaces.");
        Assert.Greater(localArrivals.Count, 0);
        Assert.AreEqual(48, people.Count, "Expected the city resident population.");
        Assert.AreEqual(Needs, satisfied, "Each need must be satisfied by a completed visit after travelling.");
        Assert.Greater(earnedMeals, 0, "No resident travelled to work, earned payment, then travelled to buy a meal.");
    }
}
#endif
