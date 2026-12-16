#if UNITY_INCLUDE_TESTS
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;

/// <summary>Stress the streamed city in Play Mode. Nothing is saved to the scene.</summary>
public static class CityRushCheck
{
    public static IEnumerator Run(EntityManager em, Entity owner)
    {
        const int population = 2048, frames = 720;
        using var residents = em.CreateEntityQuery(typeof(ResidentJourney), typeof(ResidentState), typeof(WalkRequest));
        using var active = em.CreateEntityQuery(typeof(VehicleTrip), typeof(Car));
        using var walkers = em.CreateEntityQuery(typeof(PedestrianState));
        using var riders = em.CreateEntityQuery(typeof(VehicleRequester), typeof(Car));
        using var signals = em.CreateEntityQuery(typeof(JunctionSignal));
        var access = em.GetBuffer<PlaceAccess>(owner, true).Length;
        int extra = population - residents.CalculateEntityCount();
        var archetype = em.CreateArchetype(typeof(ResidentJourney), typeof(ResidentState), typeof(WalkRequest));
        using var added = em.CreateEntity(archetype, extra, Allocator.Persistent);
        for (int i = 0; i < added.Length; ++i)
            em.SetComponentData(added[i], ResidentState.Create(i, access));
        Assert.AreEqual(population, residents.CalculateEntityCount());
        var settings = em.GetComponentData<TrafficSettings>(owner);
        var previous = Time.captureDeltaTime;
        int peakCars = 0, peakWalkers = 0, peakWaiting = 0, activityCount = 0, trips = 0;
        var started = new HashSet<Entity>();
        var visiting = new HashSet<Entity>();
        var completed = new HashSet<Entity>();
        var byRoad = new Dictionary<int, JunctionSignal>();
        var audit = em.World.GetExistingSystemManaged<CrossingEntryAudit>();
        Assert.IsNotNull(audit);
        using var clearance = new CrosswalkCheck(em, audit);
        var paths = em.GetComponentData<PedestrianNetwork>(owner).Graph;
        int photographed = System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "-trafficCaptureViews") >= 0
            ? 4 : int.MaxValue;
        uint before = em.GetComponentData<TrafficDemand>(owner).LastId;
        try
        {
            Time.captureDeltaTime = 0.125f;
            for (int frame = 0; frame < frames; ++frame)
            {
                yield return null;
                using var cars = active.ToEntityArray(Allocator.Temp);
                peakCars = math.max(peakCars, cars.Length);
                peakWalkers = math.max(peakWalkers, walkers.CalculateEntityCount());
                Assert.LessOrEqual(cars.Length, settings.MaxVehicles);
                TrafficClearanceCheck.AssertSeparated(em, cars);
                using var lights = signals.ToComponentDataArray<JunctionSignal>(Allocator.Temp);
                byRoad.Clear();
                foreach (var light in lights) byRoad.Add(light.RoadIndex, light);
                if (audit.Failure != null) Assert.Fail(audit.Failure);
                clearance.Sample(cars, byRoad);
                if (clearance.PeakGroup > photographed)
                {
                    photographed = clearance.PeakGroup;
                    var segment = paths.Value.Segments[clearance.GroupNode];
                    var camera = Camera.main;
                    var saved = camera.transform.position;
                    float scale = camera.orthographicSize;
                    try
                    {
                        camera.orthographicSize = 21f;
                        camera.transform.position = (Vector3)math.lerp(segment.Start, segment.End, 0.5f)
                            - camera.transform.forward * 65f;
                        RoadNetworkTests.CaptureView(camera, "TrafficCrowd");
                    }
                    finally
                    {
                        camera.orthographicSize = scale;
                        camera.transform.position = saved;
                    }
                }
                if ((frame & 7) != 0) continue;
                using var bookings = riders.ToComponentDataArray<VehicleRequester>(Allocator.Temp);
                int passengers = 0;
                foreach (var booking in bookings) if (booking.Value != Entity.Null) ++passengers;
                trips = math.max(trips, passengers);
                int waiting = 0;
                using var people = residents.ToEntityArray(Allocator.Temp);
                using var legs = residents.ToComponentDataArray<ResidentJourney>(Allocator.Temp);
                using var requests = residents.ToComponentDataArray<WalkRequest>(Allocator.Temp);
                for (int i = 0; i < people.Length; ++i)
                {
                    var leg = legs[i];
                    if (leg.Status == JourneyStatus.Failed || requests[i].Status == WalkStatus.Failed)
                        Assert.Fail($"Broken journey under demand at frame {frame} for {people[i]}.");
                    if (requests[i].Status == WalkStatus.Queued) ++waiting;
                    if (leg.Status == JourneyStatus.Walking || leg.Status == JourneyStatus.ToCar ||
                        leg.Status == JourneyStatus.InTransit) started.Add(people[i]);
                }
                peakWaiting = math.max(peakWaiting, waiting);
                // Count only new residents reaching a different building and completing the visit there.
                for (int i = 0; i < added.Length; ++i)
                {
                    var resident = added[i];
                    var state = em.GetComponentData<ResidentState>(resident);
                    if (state.Place == i % access) continue;
                    if (state.ActivityLeft > 0) visiting.Add(resident);
                    else if (visiting.Contains(resident) && completed.Add(resident)) ++activityCount;
                }
            }
        }
        finally { Time.captureDeltaTime = previous; }
        Debug.Log($"RUSH CROWD {clearance.Completed} completed crossings, peak {clearance.PeakGroup} in one direction, " +
            $"{clearance.SideBySide} paired observations.");
        Assert.GreaterOrEqual(clearance.PeakGroup, 6);
        Assert.Greater(clearance.SideBySide, 0);
        uint departures = em.GetComponentData<TrafficDemand>(owner).LastId - before;
        Debug.Log($"RUSH 90s, {population} residents, {started.Count} requesting travel, " +
            $"{activityCount} newcomers completed visits away from their origin, {departures} vehicle departures, " +
            $"peaks of {peakCars} cars, {trips} with riders, {peakWalkers} walkers, {peakWaiting} waiting for sidewalk space.");
        Assert.Greater(started.Count, population / 2);
        Assert.Greater(peakWaiting, 0);
        Assert.Greater(peakWalkers, 106);
        Assert.Greater(activityCount, 0);
        Assert.Greater(departures, 0u);
        Assert.Greater(trips, 0);
    }
}
#endif
