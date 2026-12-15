using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

// The transport adapter alone translates place IDs into vehicle orders and reports outcomes.
public struct PlaceAccess : IBufferElementData
{
    public Entity Queue;
    public int Entrance, Exit;
    public Destination.Type Kind;
    public float3 Door, Curb;
    public ushort WalkMask;
    public bool Curbside;

    // Each origin has one slot per destination, plus an outbound and inbound curb leg.
    public const int ToCurb = GoapPlanner.MaxPlaces, FromCurb = ToCurb + 1, Slots = FromCurb + 1;
    public static ushort WalkKey(int origin, int target) => (ushort)(1 + origin * Slots + target);
}

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleProgressSystem))]
[UpdateBefore(typeof(VehicleRetirementSystem))]
public partial struct RoadJourneySystem : ISystem
{
    EntityQuery riders;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<PlaceAccess>();
        state.RequireForUpdate<TrafficDemand>();
        riders = SystemAPI.QueryBuilder().WithAll<VehicleRequester>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var places = SystemAPI.GetSingletonBuffer<PlaceAccess>(true).AsNativeArray();
        var end = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>();
        bool loaded = SystemAPI.TryGetSingleton<RoadNetwork>(out var roads) && roads.Graph.IsCreated;
        if (!loaded)
        {
            // A booking may still be waiting at a gate, with no car to retire.
            // Drop those orders before dispatch resumes so retries cannot duplicate them.
            var drain = new DrainQueues { Orders = SystemAPI.GetBufferLookup<VehicleOrder>() }
                .Schedule(state.Dependency);
            var cancel = new CancelRides().ScheduleParallel(state.Dependency);
            state.Dependency = Unity.Jobs.JobHandle.CombineDependencies(drain, cancel);
        }
        var requests = new RequestJob
        {
            Places = places, RoadsLoaded = loaded,
            Orders = SystemAPI.GetBufferLookup<VehicleOrder>(true),
            Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
        }.ScheduleParallel(state.Dependency);
        if (!loaded || riders.IsEmptyIgnoreFilter)
        {
            state.Dependency = requests;
            return;
        }
        var arrival = new ArrivalJob
        {
            Places = places,
            Trips = SystemAPI.GetComponentLookup<VehicleTrip>(true),
            Journeys = SystemAPI.GetComponentLookup<ResidentJourney>(true),
            Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
        };
        var arrivals = riders.CalculateChunkCountWithoutFiltering() <= 2
            ? arrival.Schedule(riders, state.Dependency) : arrival.ScheduleParallel(riders, state.Dependency);
        state.Dependency = Unity.Jobs.JobHandle.CombineDependencies(requests, arrivals);
    }

    [BurstCompile, WithAll(typeof(TrafficDemand))]
    partial struct DrainQueues : IJobEntity
    {
        public BufferLookup<VehicleOrder> Orders;

        void Execute(ref DynamicBuffer<DepartureGate> gates)
        {
            for (int i = 0; i < gates.Length; ++i)
            {
                ref var gate = ref gates.ElementAt(i);
                if (Orders.TryGetBuffer(gate.Queue, out var queue)) queue.Clear();
                gate.Head = 0;
            }
        }
    }

    [BurstCompile]
    partial struct CancelRides : IJobEntity
    {
        void Execute(ref ResidentJourney journey)
        {
            if (journey.Status == JourneyStatus.InTransit) journey.Status = JourneyStatus.Failed;
        }
    }

    // A request is visible exactly once. Both the enqueue and the acknowledgement play back
    // at the same fixed-step boundary, before the spawner can see the new order.
    [BurstCompile, WithChangeFilter(typeof(ResidentJourney), typeof(WalkRequest))]
    partial struct RequestJob : IJobEntity
    {
        public bool RoadsLoaded;
        [ReadOnly] public BufferLookup<VehicleOrder> Orders;
        [ReadOnly] public NativeArray<PlaceAccess> Places;
        public EntityCommandBuffer.ParallelWriter Commands;

        void Execute(Entity entity, [ChunkIndexInQuery] int key, in ResidentJourney journey, in WalkRequest walk)
        {
            if (journey.Status == JourneyStatus.Idle || journey.Status == JourneyStatus.InTransit ||
                journey.Status == JourneyStatus.Arrived || journey.Status == JourneyStatus.Failed) return;
            if (journey.Status != JourneyStatus.Requested &&
                walk.Status != WalkStatus.Arrived && walk.Status != WalkStatus.Failed) return;
            var result = journey;
            result.Status = JourneyStatus.Failed;
            if (journey.From < Places.Length && journey.To < Places.Length && journey.From != journey.To)
            {
                var from = Places[journey.From];
                var to = Places[journey.To];
                bool direct = (from.WalkMask & (1 << journey.To)) != 0;
                if (journey.Status == JourneyStatus.Requested &&
                    (direct || (RoadsLoaded && math.distancesq(from.Door, from.Curb) > 1)))
                {
                    result.Status = direct ? JourneyStatus.Walking : JourneyStatus.ToCar;
                    Commands.SetComponent(key, entity, new WalkRequest
                    {
                        Status = WalkStatus.Pending,
                        RouteKey = PlaceAccess.WalkKey(journey.From, direct ? journey.To : PlaceAccess.ToCurb)
                    });
                }
                else if (journey.Status == JourneyStatus.Requested ||
                    (journey.Status == JourneyStatus.ToCar && walk.Status == WalkStatus.Arrived))
                {
                    if (RoadsLoaded && Orders.HasBuffer(from.Queue))
                    {
                        Commands.AppendToBuffer(key, from.Queue, new VehicleOrder
                        {
                            Requester = entity, DestinationLane = to.Exit, Bay = to.Curbside ? to.Queue : Entity.Null
                        });
                        result.Status = JourneyStatus.InTransit;
                    }
                    Commands.SetComponent(key, entity, default(WalkRequest));
                }
                else
                {
                    if (walk.Status == WalkStatus.Arrived) result.Status = JourneyStatus.Arrived;
                    Commands.SetComponent(key, entity, default(WalkRequest));
                }
            }
            Commands.SetComponent(key, entity, result);
        }
    }

    [BurstCompile]
    partial struct ArrivalJob : IJobEntity
    {
        [ReadOnly] public NativeArray<PlaceAccess> Places;
        [ReadOnly] public ComponentLookup<VehicleTrip> Trips;
        [ReadOnly] public ComponentLookup<ResidentJourney> Journeys;
        public EntityCommandBuffer.ParallelWriter Commands;

        void Execute(Entity vehicle, [ChunkIndexInQuery] int key, in VehicleRequester owner)
        {
            bool alive = Trips.TryGetComponent(vehicle, out var trip);
            if (alive && trip.Status != TripStatus.Arrived && trip.Status != TripStatus.Unreachable) return;
            if (!Journeys.TryGetComponent(owner.Value, out var journey) || journey.Status != JourneyStatus.InTransit)
                return;
            journey.Status = alive && trip.Status == TripStatus.Arrived &&
                journey.From < Places.Length && journey.To < Places.Length &&
                Places[journey.From].Entrance == trip.StartLane && Places[journey.To].Exit == trip.DestinationLane
                ? JourneyStatus.Arrived : JourneyStatus.Failed;
            if (journey.Status == JourneyStatus.Arrived)
            {
                var place = Places[journey.To];
                if (math.distancesq(place.Door, place.Curb) > 1)
                {
                    journey.Status = JourneyStatus.FromCar;
                    Commands.SetComponent(key, owner.Value, new WalkRequest
                    {
                        Status = WalkStatus.Pending,
                        RouteKey = PlaceAccess.WalkKey(journey.To, PlaceAccess.FromCurb)
                    });
                }
            }
            Commands.SetComponent(key, owner.Value, journey);
        }
    }
}
