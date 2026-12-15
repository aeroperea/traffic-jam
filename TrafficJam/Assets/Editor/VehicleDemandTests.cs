#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public class VehicleDemandTests
{
    [TestCase(0)]
    [TestCase(1)]
    [TestCase(2)]
    public void ClosedNetworkWaitsForTheBayThenServesOrRejectsTheBooking(int fleetSize)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Lanes,
            new RoadLane { Length = 20, SampleCount = 2 },
            new RoadLane { RoadIndex = 1, Length = 20, FirstSample = 2, SampleCount = 2 });
        builder.Construct(ref graph.Samples, new RoadSample(),
            new RoadSample { Position = new float3(0, 0, 20), Distance = 20 },
            new RoadSample { Position = new float3(0, 0, 20) },
            new RoadSample { Position = new float3(0, 0, 40), Distance = 20 });
        using var blob = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        using var world = new World("Closed curb network");
        world.SetTime(new TimeData(1, 1));
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var spawn = world.CreateSystem<VehicleSpawnSystem>();
        var journey = world.CreateSystem<RoadJourneySystem>();
        var retire = world.CreateSystem<VehicleRetirementSystem>();
        var model = em.CreateEntity(typeof(Prefab), typeof(Car), typeof(VehicleTrip),
            typeof(VehicleSize), typeof(VehicleState), typeof(LocalTransform), typeof(RouteLane),
            typeof(NeedsVehicleRoute), typeof(VehicleMotion), typeof(VehicleMotionLimit));
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficDemand), typeof(TrafficPrefab),
            typeof(TrafficSettings), typeof(PlaceAccess), typeof(DepartureGate));
        em.SetComponentData(network, new RoadNetwork { Graph = blob });
        em.SetComponentData(network, new TrafficSettings { MaxVehicles = 2, MinGap = 2, VehicleLength = 10 });
        var queue = em.CreateEntity(typeof(VehicleOrder));
        var bay = em.CreateEntity(typeof(ParkingBay));
        em.SetComponentData(bay, new ParkingBay { Reserved = true });
        var customer = em.CreateEntity(typeof(ResidentJourney));
        em.SetComponentData(customer, new ResidentJourney { To = 1, Status = JourneyStatus.InTransit });
        em.GetBuffer<PlaceAccess>(network).Add(new PlaceAccess { Queue = queue, Curbside = true });
        em.GetBuffer<PlaceAccess>(network).Add(new PlaceAccess { Queue = bay, Curbside = true, Exit = 1 });
        em.GetBuffer<DepartureGate>(network).Add(new DepartureGate { Queue = queue });
        em.GetBuffer<VehicleOrder>(queue).Add(new VehicleOrder { Requester = customer, Bay = bay, DestinationLane = 1 });
        var fleet = em.GetBuffer<TrafficPrefab>(network);
        if (fleetSize >= 1) fleet.Add(new TrafficPrefab { Value = model, Length = 9.4f, Width = 3.7f });
        if (fleetSize == 2) fleet.Add(new TrafficPrefab { Value = model, Length = 6f, Width = 3f });
        var places = new[] { new ResidentAuthoring.Place { buildingId = "House" } };
        if (fleetSize == 2) Assert.IsNull(TrafficSpawnerAuthoring.FleetError(fleet, places));
        else StringAssert.Contains("compact car", TrafficSpawnerAuthoring.FleetError(fleet, places));
        if (fleetSize == 1) Assert.IsNull(TrafficSpawnerAuthoring.FleetError(fleet, null));

        using var trips = em.CreateEntityQuery(ComponentType.ReadOnly<VehicleTrip>());
        spawn.Update(world.Unmanaged);
        end.Update();
        Assert.AreEqual(0, trips.CalculateEntityCount());
        Assert.AreEqual(1, em.GetBuffer<VehicleOrder>(queue).Length);
        Assert.IsTrue(em.GetComponentData<ParkingBay>(bay).Reserved);

        em.SetComponentData(bay, default(ParkingBay));
        spawn.Update(world.Unmanaged);
        end.Update();
        Assert.AreEqual(0, em.GetBuffer<VehicleOrder>(queue).Length);
        var item = trips.GetSingletonEntity();
        var trip = em.GetComponentData<VehicleTrip>(item);
        if (fleetSize == 2)
        {
            Assert.AreEqual(TripStatus.Pending, trip.Status);
            Assert.IsTrue(em.GetComponentData<ParkingBay>(bay).Reserved);
            Assert.AreEqual(10f, em.GetComponentData<VehicleState>(item).Distance);
            Assert.AreEqual(2.15f, em.GetComponentData<VehicleSize>(item).Width, 0.001f);
            trip.Status = TripStatus.Arrived;
            em.SetComponentData(item, trip);
        }
        else
        {
            Assert.AreEqual(TripStatus.Unreachable, trip.Status);
            Assert.IsFalse(em.HasComponent<Car>(item));
            Assert.IsFalse(em.GetComponentData<ParkingBay>(bay).Reserved);
            // A different customer can now claim this bay.
            em.SetComponentData(bay, new ParkingBay { Reserved = true });
        }
        journey.Update(world.Unmanaged);
        retire.Update(world.Unmanaged);
        end.Update();
        Assert.IsTrue(em.GetComponentData<ParkingBay>(bay).Reserved);
        Assert.AreEqual(0, trips.CalculateEntityCount());
        Assert.AreEqual(fleetSize == 2 ? JourneyStatus.Arrived : JourneyStatus.Failed,
            em.GetComponentData<ResidentJourney>(customer).Status);
        Assert.AreEqual(fleetSize == 2, em.Exists(item));
        if (fleetSize == 2)
        {
            Assert.IsTrue(em.HasComponent<ParkedVehicle>(item));
            Assert.IsFalse(em.HasComponent<VehicleMotion>(item));
            Assert.IsFalse(em.HasComponent<VehicleMotionLimit>(item));
            Assert.IsFalse(em.HasComponent<NeedsVehicleRoute>(item));
            Assert.IsFalse(em.HasBuffer<RouteLane>(item));
            var pose = em.GetComponentData<LocalTransform>(item);
            Assert.AreEqual(2.15f / 3f, pose.Scale, 0.001f);
            Assert.AreEqual(CurbParking.Offset, pose.Position.x, 0.001f);
            em.DestroyEntity(item);
            retire.Update(world.Unmanaged);
            end.Update();
            Assert.IsFalse(em.Exists(item));
            Assert.IsFalse(em.GetComponentData<ParkingBay>(bay).Reserved);
        }
    }

    [TestCase(false)]
    [TestCase(true)]
    public void CancelledAndInvalidOrdersDoNotHoldTheNextPickupOrClaimItsBay(bool destroyRide)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Lanes, new RoadLane { Length = 20, SampleCount = 2 },
            new RoadLane { RoadIndex = 1, Length = 20 });
        builder.Construct(ref graph.Samples, new RoadSample(),
            new RoadSample { Position = new float3(0, 0, 20), Distance = 20 });
        using var blob = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        using var world = new World("Cancelled curb pickups");
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var spawn = world.CreateSystem<VehicleSpawnSystem>();
        var journey = world.CreateSystem<RoadJourneySystem>();
        var retire = world.CreateSystem<VehicleRetirementSystem>();
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficDemand), typeof(TrafficPrefab),
            typeof(TrafficSettings), typeof(PlaceAccess), typeof(DepartureGate));
        em.SetComponentData(network, new RoadNetwork { Graph = blob });
        em.SetComponentData(network, new TrafficSettings { MaxVehicles = 2, MinGap = 2, VehicleLength = 5 });
        var queue = em.CreateEntity(typeof(VehicleOrder));
        var bay = em.CreateEntity(typeof(ParkingBay));
        var prefab = em.CreateEntity(typeof(Prefab), typeof(Car), typeof(VehicleTrip),
            typeof(VehicleSize), typeof(VehicleState), typeof(LocalTransform));
        em.GetBuffer<TrafficPrefab>(network).Add(new TrafficPrefab { Value = prefab, Length = 4, Width = 2 });
        em.GetBuffer<DepartureGate>(network).Add(new DepartureGate { Queue = queue });
        em.GetBuffer<PlaceAccess>(network).Add(new PlaceAccess { Queue = queue, Curbside = true });
        em.GetBuffer<PlaceAccess>(network).Add(new PlaceAccess { Queue = bay, Curbside = true, Exit = 1 });
        var cancelled = em.CreateEntity();
        var invalid = em.CreateEntity(typeof(ResidentJourney));
        var next = em.CreateEntity(typeof(ResidentJourney));
        var trip = new ResidentJourney { To = 1, Status = JourneyStatus.InTransit };
        em.SetComponentData(invalid, trip);
        em.SetComponentData(next, trip);
        var orders = em.GetBuffer<VehicleOrder>(queue);
        orders.Add(default);
        orders.Add(new VehicleOrder { Requester = cancelled, DestinationLane = 1, Bay = bay });
        orders.Add(new VehicleOrder { Requester = invalid, DestinationLane = -1, Bay = bay });
        orders.Add(new VehicleOrder { Requester = next, DestinationLane = 1, Bay = bay });
        em.DestroyEntity(cancelled);
        using var cars = em.CreateEntityQuery(typeof(Car));
        void Tick(int t)
        {
            world.SetTime(new TimeData(t, 1));
            spawn.Update(world.Unmanaged);
            journey.Update(world.Unmanaged);
            retire.Update(world.Unmanaged);
            end.Update();
        }
        Tick(1);
        Assert.IsTrue(cars.IsEmptyIgnoreFilter);
        Assert.IsFalse(em.GetComponentData<ParkingBay>(bay).Reserved);
        Tick(2);
        Assert.AreEqual(JourneyStatus.Failed, em.GetComponentData<ResidentJourney>(invalid).Status);
        var hired = cars.GetSingletonEntity();
        Assert.AreEqual(next, em.GetComponentData<VehicleRequester>(hired).Value);
        Assert.IsFalse(em.HasComponent<VehicleLaneChange>(hired));
        Assert.IsTrue(em.GetComponentData<ParkingBay>(bay).Reserved);
        if (destroyRide) em.DestroyEntity(hired);
        else em.SetComponentData(network, default(RoadNetwork));
        Tick(3);
        Assert.IsFalse(em.Exists(hired));
        Assert.IsFalse(em.GetComponentData<ParkingBay>(bay).Reserved);
        Assert.AreEqual(JourneyStatus.Failed, em.GetComponentData<ResidentJourney>(next).Status);
    }

    [Test]
    public void MissingRoadsCancelQueuedAndNewRidesWithoutCancellingDirectWalks()
    {
        using var world = new World("Unloaded network");
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var journey = world.CreateSystem<RoadJourneySystem>();
        var network = em.CreateEntity(typeof(TrafficDemand), typeof(PlaceAccess), typeof(DepartureGate));
        var queue = em.CreateEntity(typeof(VehicleOrder));
        var queued = em.CreateEntity(typeof(ResidentJourney), typeof(WalkRequest));
        var fresh = em.CreateEntity(typeof(ResidentJourney), typeof(WalkRequest));
        var walking = em.CreateEntity(typeof(ResidentJourney), typeof(WalkRequest));
        var places = em.GetBuffer<PlaceAccess>(network);
        places.Add(new PlaceAccess { Queue = queue, WalkMask = 1 << 2 });
        places.Add(new PlaceAccess { Exit = 1 });
        places.Add(new PlaceAccess { Exit = 2 });
        em.GetBuffer<DepartureGate>(network).Add(new DepartureGate { Queue = queue, Head = 1 });
        em.GetBuffer<VehicleOrder>(queue).Add(default);
        em.GetBuffer<VehicleOrder>(queue).Add(new VehicleOrder { Requester = queued, DestinationLane = 1 });
        em.SetComponentData(queued, new ResidentJourney { To = 1, Status = JourneyStatus.InTransit });
        em.SetComponentData(fresh, new ResidentJourney { To = 1, Status = JourneyStatus.Requested });
        em.SetComponentData(walking, new ResidentJourney { To = 2, Status = JourneyStatus.Requested });
        journey.Update(world.Unmanaged);
        end.Update();
        Assert.AreEqual(0, em.GetBuffer<DepartureGate>(network)[0].Head);
        Assert.AreEqual(0, em.GetBuffer<VehicleOrder>(queue).Length);
        Assert.AreEqual(JourneyStatus.Failed, em.GetComponentData<ResidentJourney>(queued).Status);
        Assert.AreEqual(JourneyStatus.Failed, em.GetComponentData<ResidentJourney>(fresh).Status);
        Assert.AreEqual(JourneyStatus.Walking, em.GetComponentData<ResidentJourney>(walking).Status);
        Assert.AreEqual(WalkStatus.Pending, em.GetComponentData<WalkRequest>(walking).Status);
    }

    [Test]
    public void AmbientTrafficWithoutResidentsAndBlockedOrderUseSameSafeSpawnPath()
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        builder.Construct(ref graph.Entrances, 0);
        builder.Construct(ref graph.Exits, 1);
        builder.Construct(ref graph.Lanes,
            new RoadLane { Length = 20, SampleCount = 2 }, new RoadLane { RoadIndex = 1 });
        builder.Construct(ref graph.Samples, new RoadSample(),
            new RoadSample { Position = new float3(0, 0, 20), Distance = 20 });
        using var blob = builder.CreateBlobAssetReference<RoadGraph>(Allocator.Persistent);
        using var world = new World("Vehicle demand");
        world.SetTime(new TimeData(1, 1));
        var em = world.EntityManager;
        var end = world.GetOrCreateSystemManaged<EndFixedStepSimulationEntityCommandBufferSystem>();
        var spawn = world.CreateSystem<VehicleSpawnSystem>();
        var model = em.CreateEntity(typeof(Prefab), typeof(Car), typeof(VehicleTrip),
            typeof(VehicleSize), typeof(VehicleState), typeof(LocalTransform));
        em.SetComponentData(model, new VehicleSize { Length = 5 });
        var network = em.CreateEntity(typeof(RoadNetwork), typeof(TrafficDemand), typeof(TrafficPrefab), typeof(TrafficSettings));
        em.SetComponentData(network, new RoadNetwork { Graph = blob });
        em.SetComponentData(network, new TrafficSettings { MaxVehicles = 2, MinGap = 2, VehicleLength = 5 });
        em.GetBuffer<TrafficPrefab>(network).Add(new TrafficPrefab { Value = model, Length = 5 });

        using var cars = em.CreateEntityQuery(ComponentType.ReadOnly<Car>());
        void Tick()
        {
            spawn.Update(world.Unmanaged);
            end.Update();
        }
        Tick();
        var first = cars.GetSingletonEntity();
        Assert.AreEqual(1, em.GetComponentData<VehicleTrip>(first).DestinationLane);
        Assert.IsFalse(em.HasComponent<VehicleRequester>(first));

        var customer = em.CreateEntity();
        var queue = em.CreateEntity(typeof(VehicleOrder));
        em.AddBuffer<DepartureGate>(network).Add(new DepartureGate { Queue = queue });
        em.GetBuffer<VehicleOrder>(queue).Add(new VehicleOrder { Requester = customer, DestinationLane = 1 });
        Tick();
        Assert.AreEqual(1, cars.CalculateEntityCount());
        Assert.AreEqual(1, em.GetBuffer<VehicleOrder>(queue).Length);

        em.DestroyEntity(first);
        Tick();
        Assert.AreEqual(customer, em.GetComponentData<VehicleRequester>(cars.GetSingletonEntity()).Value);
        Assert.AreEqual(0, em.GetBuffer<VehicleOrder>(queue).Length);
    }
}
#endif
