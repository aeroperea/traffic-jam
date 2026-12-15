using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

// Straight city tile: passing buses reach 1.85 m from lane centre, and the inner
// sidewalk clear zone starts at 8.02 - 0.35 - 3.387 = 4.283 m. Centre cars in that strip.
public static class CurbParking
{
    public const float Offset = 3.07f;

    public static float ScaleFor(in TrafficPrefab model)
    {
        if (!(model.Width > 0f && model.Length > 0f)) return 0f;
        float scale = math.min(1f, 2.15f / model.Width);
        // Only compact variants fit the bay. Do not shrink buses or trucks to passenger size.
        return scale >= 0.65f && model.Length * scale <= 5f ? scale : 0f;
    }
}

/// <summary>Serve optional trip orders and fill unused departures with demo traffic.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup), OrderFirst = true)]
public partial struct VehicleSpawnSystem : ISystem
{
    EntityQuery vehicles, gates;
    float countdown;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<TrafficDemand>();
        state.RequireForUpdate<RoadNetwork>();
        vehicles = SystemAPI.QueryBuilder().WithAll<Car, VehicleState>().Build();
        gates = SystemAPI.QueryBuilder().WithAll<DepartureGate>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        countdown -= SystemAPI.Time.DeltaTime;
        if (countdown > 0f) return;
        var config = SystemAPI.GetSingleton<TrafficSettings>();
        countdown = math.max(0.05f, config.SpawnInterval);

        int active = vehicles.CalculateEntityCountWithoutFiltering();
        int available = config.MaxVehicles - active;
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        if (available <= 0 || !graph.IsCreated) return;

        // Only sample nearby rear bumpers on ticks when a new trip is due.
        bool lateral = graph.Value.LaneChanges.Length != 0;
        bool pickups = !gates.IsEmptyIgnoreFilter;
        int entries = 1 + (lateral ? 1 : 0) + (pickups ? 1 : 0);
        var bumpers = new NativeParallelMultiHashMap<int, float>(math.max(1, entries * active), state.WorldUpdateAllocator);
        var snapshot = new CheckStarts
        {
            Bumpers = bumpers.AsParallelWriter(), Lateral = lateral, Pickups = pickups,
            Changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true),
            Routes = SystemAPI.GetBufferLookup<RouteLane>(true), MaxLength = config.VehicleLength
        }.ScheduleParallel(state.Dependency);

        state.Dependency = new SpawnTrips
        {
            Graph = graph, Bumpers = bumpers, MinGap = config.MinGap, Available = available,
            LoopEvery = config.LoopEvery,
            Gates = SystemAPI.GetBufferLookup<DepartureGate>(),
            Orders = SystemAPI.GetBufferLookup<VehicleOrder>(),
            Entities = SystemAPI.GetEntityStorageInfoLookup(),
            Bays = SystemAPI.GetComponentLookup<ParkingBay>(),
            Commands = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>()
                .CreateCommandBuffer(state.WorldUnmanaged)
        }.Schedule(snapshot);
    }

    [BurstCompile, WithAll(typeof(Car))]
    partial struct CheckStarts : IJobEntity
    {
        public NativeParallelMultiHashMap<int, float>.ParallelWriter Bumpers;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        [ReadOnly] public BufferLookup<RouteLane> Routes;
        public float MaxLength;
        public bool Lateral, Pickups;

        void Execute(Entity entity, in VehicleState vehicle, in VehicleSize size)
        {
            float rear = vehicle.Distance - 0.5f * (size.Length > 0 ? size.Length : MaxLength);
            Bumpers.Add(vehicle.LaneId, rear);
            // A pickup must not materialize ahead of a committed vehicle leaving a junction.
            if (Pickups && Routes.TryGetBuffer(entity, out var route) && (uint)(vehicle.RouteIndex + 1) < route.Length)
                Bumpers.Add(~route[vehicle.RouteIndex + 1].LaneId, 0);
            if (Lateral && Changes.TryGetComponent(entity, out var change) && change.Active)
                Bumpers.Add(change.TargetLane, rear);
        }
    }

    [BurstCompile]
    partial struct SpawnTrips : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeParallelMultiHashMap<int, float> Bumpers;
        public float MinGap;
        public int Available, LoopEvery;
        public EntityCommandBuffer Commands;
        public BufferLookup<DepartureGate> Gates;
        public BufferLookup<VehicleOrder> Orders;
        [ReadOnly] public EntityStorageInfoLookup Entities;
        public ComponentLookup<ParkingBay> Bays;

        void Execute(Entity owner, ref TrafficDemand demand, in DynamicBuffer<TrafficPrefab> prefabs)
        {
            ref var graph = ref Graph.Value;
            int boundaries = graph.Entrances.Length;
            bool bookings = Gates.TryGetBuffer(owner, out var gates) && gates.Length >= boundaries;
            int count = bookings ? gates.Length : boundaries;
            bool hasLoop = LoopEvery > 0 && graph.ClockwiseLoop.Length > 1 &&
                (uint)graph.LoopExit < (uint)graph.Lanes.Length && graph.LoopEntrance != graph.LoopExit;
            // Open with one car per approach, then stagger arrivals.
            int budget = demand.LastId == 0 && boundaries > 0 ? math.min(boundaries, Available) : 1;
            if (demand.LastId == 0 && hasLoop)
            {
                // Keep the first lap visible even with a one-car budget.
                for (int i = 0; i < boundaries; ++i)
                    if (graph.Entrances[i] == graph.LoopEntrance)
                    {
                        demand.NextEntrance = i;
                        break;
                    }
            }
            for (int i = 0; i < count && budget > 0; ++i)
            {
                int entrance = demand.NextEntrance % count;
                bool curb = entrance >= boundaries;
                int start = curb ? gates[entrance].Lane : graph.Entrances[entrance];
                demand.NextEntrance = (demand.NextEntrance + 1) % count;
                bool validStart = (uint)start < (uint)graph.Lanes.Length;
                uint id = demand.LastId == uint.MaxValue ? 1 : demand.LastId + 1;
                if (curb && validStart && (Bumpers.ContainsKey(start) || Bumpers.ContainsKey(~start))) continue;
                // Count successful departures on this approach only, independent of other queues.
                bool onApproach = !curb && hasLoop && start == graph.LoopEntrance;
                bool viaLoop = onApproach && demand.LoopApproachCount % (uint)LoopEvery == 0;
                // Never dequeue a passenger until the car has a safe slot. Preserve scheduled
                // laps, but even a loop-every-car demo must give the queue a turn.
                VehicleOrder order = default;
                if (bookings && (!viaLoop || (LoopEvery == 1 && (demand.LoopApproachCount & 1) != 0)))
                    order = PeekOrder(ref gates.ElementAt(entrance), validStart);
                bool booked = order.Requester != Entity.Null;
                if (!booked && curb) continue;
                if (!validStart || (booked && (uint)order.DestinationLane >= (uint)graph.Lanes.Length) ||
                    !TryModel(prefabs, id, order.Bay, out var prefab, out float scale))
                {
                    if (booked)
                    {
                        // A runtime fleet change can invalidate an already queued request.
                        // Report failure through the same trip adapter without creating a car.
                        TakeOrder(ref gates.ElementAt(entrance), Entity.Null);
                        var failed = Commands.CreateEntity();
                        Commands.AddComponent(failed, new VehicleRequester { Value = order.Requester });
                        Commands.AddComponent(failed, new VehicleTrip
                        {
                            StartLane = start, DestinationLane = order.DestinationLane, Status = TripStatus.Unreachable
                        });
                    }
                    continue;
                }
                if (!curb && !HasRoom(start, prefab.Length * scale * 0.5f + MinGap)) continue;
                if (booked) viaLoop = false;
                int destination = booked ? order.DestinationLane :
                    viaLoop ? graph.LoopExit : SelectExit(ref graph, start, id);
                if (destination < 0) continue;
                if (booked) TakeOrder(ref gates.ElementAt(entrance), order.Bay);
                if (onApproach) ++demand.LoopApproachCount;
                var entity = Commands.Instantiate(prefab.Value);
                if (graph.LaneChanges.Length != 0) Commands.AddComponent<VehicleLaneChange>(entity);
                if (booked) Commands.AddComponent(entity, new VehicleRequester { Value = order.Requester, Bay = order.Bay });
                float distance = curb ? graph.Lanes[start].Length * 0.5f : 0;
                VehiclePose.Sample(ref graph, start, distance, out var position, out var rotation);
                Commands.SetComponent(entity, LocalTransform.FromPositionRotationScale(position, rotation, scale));
                if (scale != 1f)
                    Commands.SetComponent(entity, new VehicleSize
                    {
                        Length = prefab.Length * scale, Width = prefab.Width * scale
                    });
                Commands.SetComponent(entity, new VehicleState { LaneId = start, Distance = distance });
                Commands.SetComponent(entity, new VehicleTrip
                {
                    StartLane = start, DestinationLane = destination, Id = id, Status = TripStatus.Pending,
                    ViaLoop = (byte)(viaLoop ? 1 : 0), StopAtCurb = (byte)(order.Bay == Entity.Null ? 0 : 1)
                });
                demand.LastId = id;
                --budget;
            }
        }

        bool TryModel(in DynamicBuffer<TrafficPrefab> prefabs, uint id, Entity bay,
            out TrafficPrefab prefab, out float scale)
        {
            prefab = default;
            scale = 1f;
            if (prefabs.Length == 0 || (bay != Entity.Null && !Bays.HasComponent(bay))) return false;
            int first = (int)((id - 1) % (uint)prefabs.Length);
            for (int n = 0; n < prefabs.Length; ++n)
            {
                prefab = prefabs[(first + n) % prefabs.Length];
                if (bay != Entity.Null) scale = CurbParking.ScaleFor(prefab);
                if (scale > 0f && prefab.Value != Entity.Null && Entities.Exists(prefab.Value)) return true;
            }
            return false;
        }

        VehicleOrder PeekOrder(ref DepartureGate gate, bool validStart)
        {
            if (gate.Queue == Entity.Null || !Orders.TryGetBuffer(gate.Queue, out var orders)) return default;
            if ((uint)gate.Head >= orders.Length) gate.Head = 0;
            // A cancelled passenger must neither block the FIFO nor reserve a bay.
            while (orders.Length > 0)
            {
                var order = orders[gate.Head];
                if (order.Requester != Entity.Null && Entities.Exists(order.Requester))
                {
                    if (validStart && (uint)order.DestinationLane < (uint)Graph.Value.Lanes.Length &&
                        order.Bay != Entity.Null && Bays.TryGetComponent(order.Bay, out var bay) && bay.Reserved)
                        return default;
                    return order;
                }
                TakeOrder(ref gate, Entity.Null);
            }
            return default;
        }

        void TakeOrder(ref DepartureGate gate, Entity bay)
        {
            if (bay != Entity.Null) Bays[bay] = new ParkingBay { Reserved = true };
            var orders = Orders[gate.Queue];
            gate.Head++;
            // Amortized constant time without shifting the whole queue on every pickup.
            if (gate.Head * 2 >= orders.Length)
            {
                orders.RemoveRange(0, gate.Head);
                gate.Head = 0;
            }
        }

        bool HasRoom(int start, float required)
        {
            foreach (var rear in Bumpers.GetValuesForKey(start))
                if (rear < required) return false;
            return true;
        }
    }

    // Deterministic demand across all exits except the reverse lane on the entry tile.
    static int SelectExit(ref RoadGraph graph, int start, uint tripId)
    {
        var random = Random.CreateFromIndex(tripId - 1);
        int chosen = -1, choices = 0;
        for (int i = 0; i < graph.Exits.Length; ++i)
        {
            int end = graph.Exits[i];
            if ((uint)end >= (uint)graph.Lanes.Length || graph.Lanes[end].RoadIndex == graph.Lanes[start].RoadIndex) continue;
            if (random.NextInt(++choices) == 0) chosen = end;
        }
        return chosen;
    }
}

[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup), OrderLast = true)]
[UpdateAfter(typeof(VehicleProgressSystem))]
public partial struct VehicleRetirementSystem : ISystem
{
    EntityQuery parked, trips, cancelled;
    ComponentTypeSet driving;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        parked = SystemAPI.QueryBuilder().WithAllRW<ParkedVehicle>().Build();
        cancelled = SystemAPI.QueryBuilder().WithAll<VehicleRequester>().WithNone<VehicleTrip>().Build();
        trips = SystemAPI.QueryBuilder().WithAll<VehicleTrip>().WithAny<Car, VehicleRequester>().Build();
        var components = new FixedList128Bytes<ComponentType>
        {
            ComponentType.ReadWrite<Car>(), ComponentType.ReadWrite<VehicleTrip>(),
            ComponentType.ReadWrite<VehicleState>(), ComponentType.ReadWrite<VehicleRequester>(),
            ComponentType.ReadWrite<RouteLane>(), ComponentType.ReadWrite<NeedsVehicleRoute>(),
            ComponentType.ReadWrite<VehicleLaneChange>(), ComponentType.ReadWrite<VehicleMotion>(),
            ComponentType.ReadWrite<VehicleMotionLimit>()
        };
        driving = new ComponentTypeSet(components);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var end = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>();
        var dependency = state.Dependency;
        var departures = dependency;
        if (!cancelled.IsEmptyIgnoreFilter)
            departures = new Cancel
            {
                Bays = SystemAPI.GetComponentLookup<ParkingBay>(true),
                Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
            }.ScheduleParallel(cancelled, dependency);
        if (!parked.IsEmptyIgnoreFilter)
        {
            var depart = new Depart
            {
                Bays = SystemAPI.GetComponentLookup<ParkingBay>(true), Delta = SystemAPI.Time.DeltaTime,
                Poses = SystemAPI.GetComponentLookup<LocalTransform>(true),
                Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
            };
            var handle = parked.CalculateChunkCountWithoutFiltering() == 1
                ? depart.Schedule(parked, dependency) : depart.ScheduleParallel(parked, dependency);
            departures = Unity.Jobs.JobHandle.CombineDependencies(departures, handle);
        }
        if (trips.IsEmptyIgnoreFilter)
        {
            state.Dependency = departures;
            return;
        }
        var retire = new Retire
        {
            Driving = driving,
            Graph = SystemAPI.TryGetSingleton<RoadNetwork>(out var roads) ? roads.Graph : default,
            Riders = SystemAPI.GetComponentLookup<VehicleRequester>(true),
            Transforms = SystemAPI.GetComponentLookup<LocalTransform>(true),
            Bays = SystemAPI.GetComponentLookup<ParkingBay>(true),
            Commands = end.CreateCommandBuffer(state.WorldUnmanaged).AsParallelWriter()
        };
        var retirements = trips.CalculateChunkCountWithoutFiltering() <= 2
            ? retire.Schedule(trips, dependency) : retire.ScheduleParallel(trips, dependency);
        state.Dependency = Unity.Jobs.JobHandle.CombineDependencies(departures, retirements);
    }

    [BurstCompile, WithAny(typeof(Car), typeof(VehicleRequester))]
    partial struct Retire : IJobEntity
    {
        public ComponentTypeSet Driving;
        public EntityCommandBuffer.ParallelWriter Commands;
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public ComponentLookup<VehicleRequester> Riders;
        [ReadOnly] public ComponentLookup<LocalTransform> Transforms;
        [ReadOnly] public ComponentLookup<ParkingBay> Bays;

        void Execute(Entity entity, [ChunkIndexInQuery] int key, in VehicleTrip trip)
        {
            if (Graph.IsCreated && trip.Status != TripStatus.Arrived && trip.Status != TripStatus.Unreachable) return;
            if (trip.StopAtCurb != 0 && Riders.TryGetComponent(entity, out var rider) && Bays.HasComponent(rider.Bay))
            {
                if (trip.Status == TripStatus.Arrived && Graph.IsCreated &&
                    (uint)trip.DestinationLane < Graph.Value.Lanes.Length &&
                    Transforms.TryGetComponent(entity, out var transform))
                {
                    var lane = Graph.Value.Lanes[trip.DestinationLane];
                    VehiclePose.Sample(ref Graph.Value, trip.DestinationLane, lane.Length * 0.5f, out var pos, out var rot);
                    pos += math.mul(rot, new float3(CurbParking.Offset, 0, 0));
                    Commands.SetComponent(key, entity, LocalTransform.FromPositionRotationScale(pos, rot, transform.Scale));
                    // One archetype transition removes all driving data, including the route allocation.
                    Commands.RemoveComponent(key, entity, Driving);
                    Commands.AddComponent(key, entity, new ParkedVehicle { Bay = rider.Bay, Remaining = 8 });
                    return;
                }
                Commands.SetComponent(key, rider.Bay, default(ParkingBay));
            }
            if (Riders.HasComponent(entity)) Commands.RemoveComponent<VehicleRequester>(key, entity);
            Commands.DestroyEntity(key, entity);
        }
    }

    [BurstCompile, WithNone(typeof(VehicleTrip))]
    partial struct Cancel : IJobEntity
    {
        [ReadOnly] public ComponentLookup<ParkingBay> Bays;
        public EntityCommandBuffer.ParallelWriter Commands;

        void Execute(Entity entity, [ChunkIndexInQuery] int key, in VehicleRequester rider)
        {
            if (Bays.HasComponent(rider.Bay)) Commands.SetComponent(key, rider.Bay, default(ParkingBay));
            Commands.RemoveComponent<VehicleRequester>(key, entity);
        }
    }

    [BurstCompile]
    partial struct Depart : IJobEntity
    {
        [ReadOnly] public ComponentLookup<ParkingBay> Bays;
        [ReadOnly] public ComponentLookup<LocalTransform> Poses;
        public EntityCommandBuffer.ParallelWriter Commands;
        public float Delta;

        void Execute(Entity entity, [ChunkIndexInQuery] int key, ref ParkedVehicle parked)
        {
            bool present = Poses.HasComponent(entity);
            if (Bays.HasComponent(parked.Bay))
            {
                parked.Remaining -= Delta;
                if (present && parked.Remaining > 0f) return;
                Commands.SetComponent(key, parked.Bay, default(ParkingBay));
            }
            Commands.RemoveComponent<ParkedVehicle>(key, entity);
            if (present) Commands.DestroyEntity(key, entity);
        }
    }
}
