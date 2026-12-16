using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;

// Permanent households plus a revolving population of visitors. A driver
// who has parked and is walking still occupies exactly one visitor slot.
public struct CityPopulation : IComponentData
{
    public int Residents, Target, WalkStarts, DriveStarts, Current;
    public float MaxWalkDistance;
    // Share the remaining visitor slots between arrivals on foot and people
    // who have parked. The opening mix reserves three quarters for drivers.
    int DefaultOnFoot => DriveStarts > 0 ? DriveStarts / 3 : WalkStarts;
    public int Default => Residents + DriveStarts + DefaultOnFoot;
    public int Maximum => math.max(2048, Default);
    public int Visitors => math.clamp(Target, Residents, Maximum) - Residents;
    public int Drivers => math.min(DriveStarts, (Visitors * DriveStarts + (Default - Residents) / 2) /
        math.max(1, Default - Residents));
}

// Kept on a parked vehicle after its trip and reservation data are retired.
// The same person can then be selected from their last-mile capsule.
public struct CityDriver : IComponentData { public Entity Person; }

public struct CityVisitor : IComponentData
{
    public Entity Network, Car;
    public ResidentState Person;
    public ResidentJourney Journey;
    public int OutsideExit; // -1 for a destination inside the city

    // Use the closest authored place as the district for the cost table.
    // A visitor still needs to reach the door even for an activity in that district.
    public static CityVisitor Plan(Entity network, uint seed, float3 origin,
        ref PersonDomain domain, in DynamicBuffer<PlaceAccess> places)
    {
        byte home = 0;
        float closest = float.PositiveInfinity;
        for (byte i = 0; i < places.Length; ++i)
        {
            float distance = math.distancesq(places[i].Door.xz, origin.xz);
            if (distance < closest) { closest = distance; home = i; }
        }
        var person = ResidentState.Create((int)(seed & 0x7fffffff), places.Length);
        person.Place = home;
        ResidentJourney leg = default;
        person.Step(ref domain, ref leg, 0f, 1);
        if (person.ActivityLeft > 0)
        {
            person.ActivityLeft = 0;
            leg = new ResidentJourney { From = home, To = home, Status = JourneyStatus.Requested };
        }
        return new CityVisitor { Person = person, Journey = leg, Network = network, OutsideExit = -1 };
    }
}

// The car and capsule providers only carry a link. Visitors reuse the resident
// policy and activity effects, but can start anywhere rather than at a building.
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(WalkServiceSystem))]
public partial struct CityVisitorSystem : ISystem
{
    EntityQuery residents, visitors, driving;
    float elapsed, needs;
    uint sequence;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        residents = SystemAPI.QueryBuilder().WithAll<ResidentState, ResidentJourney>().Build();
        visitors = SystemAPI.QueryBuilder().WithAll<CityVisitor>().Build();
        driving = SystemAPI.QueryBuilder().WithAll<Car, VehicleState>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        if (!SystemAPI.TryGetSingleton<CityPopulation>(out var population) ||
            !SystemAPI.TryGetSingleton<ResidentNetwork>(out var city) || !city.Domain.IsCreated ||
            !SystemAPI.TryGetSingleton<PedestrianNetwork>(out var paths) || !paths.Graph.IsCreated)
        {
            if (!visitors.IsEmptyIgnoreFilter) state.EntityManager.DestroyEntity(visitors);
            return;
        }
        elapsed += SystemAPI.Time.DeltaTime;
        if (elapsed < 0.25f && sequence != 0) return;
        needs += elapsed;
        float interval = math.max(0.1f, city.NeedInterval);
        int ticks = (int)math.floor(needs / interval);
        needs -= ticks * interval;
        Entity owner = SystemAPI.GetSingletonEntity<CityPopulation>();
        int count = visitors.CalculateEntityCountWithoutFiltering();
        SystemAPI.GetSingletonRW<CityPopulation>().ValueRW.Current =
            residents.CalculateEntityCountWithoutFiltering() + count;
        var access = SystemAPI.GetSingletonBuffer<PlaceAccess>(true);
        var end = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>();
        var handle = state.Dependency;
        if (!visitors.IsEmptyIgnoreFilter)
            handle = new Think
            {
                Network = owner, Domain = city.Domain, Places = access.AsNativeArray(), Delta = elapsed,
                NeedTicks = ticks, Trips = SystemAPI.GetComponentLookup<VehicleTrip>(true),
                Requests = SystemAPI.GetComponentLookup<WalkRequest>(true),
                Parked = SystemAPI.GetComponentLookup<ParkedVehicle>(true),
                Transforms = SystemAPI.GetComponentLookup<LocalTransform>(true),
                Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
            }.ScheduleParallel(handle);
        // A parked driver's walk takes a pedestrian slot. Reserve only the
        // missing driving slots, including cars already booked by residents
        // when deciding how much space remains on the streets.
        int active = driving.CalculateEntityCountWithoutFiltering();
        int missing = population.Visitors - count - math.max(0, population.Drivers - active);
        if (missing > 0 && population.WalkStarts > 0)
        {
            int add = math.min(missing, sequence == 0 ? population.WalkStarts : 16);
            var spawn = new WalkIn
            {
                Network = owner, Domain = city.Domain, Graph = paths.Graph, First = sequence,
                Starts = SystemAPI.GetSingletonBuffer<PedestrianStart>(true).AsNativeArray(),
                Access = SystemAPI.GetBufferLookup<PlaceAccess>(true),
                Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
            }.Schedule(add, 16, state.Dependency);
            handle = JobHandle.CombineDependencies(handle, spawn);
            sequence += (uint)add;
        }
        state.Dependency = handle;
        elapsed = 0;
    }

    [BurstCompile]
    struct WalkIn : IJobParallelFor
    {
        public Entity Network;
        public uint First;
        [ReadOnly] public BlobAssetReference<PersonDomain> Domain;
        [ReadOnly] public BlobAssetReference<PedestrianGraph> Graph;
        [ReadOnly] public NativeArray<PedestrianStart> Starts;
        [ReadOnly] public BufferLookup<PlaceAccess> Access;
        public EntityCommandBuffer.ParallelWriter Commands;

        public void Execute(int index)
        {
            uint id = First + (uint)index;
            var edge = Graph.Value.Segments[Starts[(int)(id % Starts.Length)].Segment];
            var random = Random.CreateFromIndex(id + 1701);
            var origin = math.lerp(edge.Start, edge.End, random.NextFloat(0.08f, 0.96f));
            var places = Access[Network];
            var visitor = CityVisitor.Plan(Network, id, origin, ref Domain.Value, places);
            if (visitor.Journey.Status != JourneyStatus.Requested) return;
            visitor.Journey.Status = JourneyStatus.Walking;
            Entity person = Commands.CreateEntity(index);
            Commands.AddComponent(index, person, visitor);
            Commands.AddComponent(index, person, new WalkEndpoints { Start = origin, End = places[visitor.Journey.To].Door });
            Commands.AddComponent(index, person, new WalkRequest { Status = WalkStatus.Pending });
        }
    }

    [BurstCompile]
    partial struct Think : IJobEntity
    {
        public Entity Network;
        [ReadOnly] public BlobAssetReference<PersonDomain> Domain;
        [ReadOnly] public NativeArray<PlaceAccess> Places;
        [ReadOnly] public ComponentLookup<VehicleTrip> Trips;
        [ReadOnly] public ComponentLookup<WalkRequest> Requests;
        [ReadOnly] public ComponentLookup<ParkedVehicle> Parked;
        [ReadOnly] public ComponentLookup<LocalTransform> Transforms;
        public float Delta;
        public int NeedTicks;
        public EntityCommandBuffer.ParallelWriter Commands;

        void Execute(Entity entity, [ChunkIndexInQuery] int key, ref CityVisitor visitor)
        {
            ref var leg = ref visitor.Journey;
            ref var person = ref visitor.Person;
            if (visitor.Network != Network || person.Place >= Places.Length || leg.To >= Places.Length)
            {
                Commands.DestroyEntity(key, entity);
                return;
            }
            if (person.Goal == PersonFact.None)
            {
                // Keep the completed state visible through the next update and
                // until the parked car is retired. Do not start another visit.
                if (!Parked.HasComponent(visitor.Car)) Commands.DestroyEntity(key, entity);
                return;
            }
            if (leg.Status == JourneyStatus.InTransit && !Trips.HasComponent(visitor.Car))
            {
                // An outbound traveller leaves the simulation at the exit.
                // A missing/cancelled ride never grants an activity effect.
                if (visitor.OutsideExit >= 0 || !Parked.HasComponent(visitor.Car) ||
                    !Transforms.TryGetComponent(visitor.Car, out var pose))
                {
                    Commands.DestroyEntity(key, entity);
                    return;
                }
                // Only allocate walking data once the provider actually needs it.
                // Through drivers never enter its route and reservation queries.
                Commands.AddComponent(key, entity, new WalkEndpoints { Start = pose.Position, End = Places[leg.To].Door });
                Commands.AddComponent(key, entity, new WalkRequest { Status = WalkStatus.Pending });
                leg.Status = JourneyStatus.FromCar;
            }
            else if (leg.Status == JourneyStatus.Walking || leg.Status == JourneyStatus.FromCar)
            {
                if (!Requests.TryGetComponent(entity, out var walk) || walk.Status == WalkStatus.Failed)
                {
                    Commands.DestroyEntity(key, entity);
                    return;
                }
                if (walk.Status == WalkStatus.Arrived)
                {
                    Commands.SetComponent(key, entity, default(WalkRequest));
                    leg.Status = JourneyStatus.Arrived;
                }
                else if (NeedTicks == 0) return;
            }
            person.Step(ref Domain.Value, ref leg, Delta, NeedTicks);
            if (leg.Status == JourneyStatus.Requested)
            {
                // After a prerequisite activity the origin is a known door.
                // Reuse the same baked walk and reservation as a resident.
                var request = new WalkRequest { Status = WalkStatus.Pending };
                if ((Places[leg.From].WalkMask & (1 << leg.To)) != 0)
                {
                    request.RouteKey = PlaceAccess.WalkKey(leg.From, leg.To);
                    Commands.RemoveComponent<WalkEndpoints>(key, entity);
                }
                else
                    Commands.AddComponent(key, entity, new WalkEndpoints { Start = Places[leg.From].Door, End = Places[leg.To].Door });
                Commands.SetComponent(key, entity, request);
                leg.Status = JourneyStatus.Walking;
            }
        }
    }
}
