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
    // The widened layout caps moving traffic at 2.45 m. A 2.15 m
    // parked car fits between that envelope and the 7.1 m curb.
    public const float PocketRoadOffset = 2.56f;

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
    struct InteriorStart
    {
        public int Lane, Exit;
    }

    EntityQuery vehicles, gates, clockwise;
    BlobAssetReference<RoadGraph> cachedGraph;
    NativeList<InteriorStart> starts;
    float countdown;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<TrafficDemand>();
        state.RequireForUpdate<RoadNetwork>();
        vehicles = SystemAPI.QueryBuilder().WithAll<Car, VehicleState>().Build();
        gates = SystemAPI.QueryBuilder().WithAll<DepartureGate>().Build();
        clockwise = SystemAPI.QueryBuilder().WithAll<Car, ClockwiseTrip>().Build();
        starts = new NativeList<InteriorStart>(0, Allocator.Persistent);
    }

    [BurstCompile]
    public void OnDestroy(ref SystemState state)
    {
        if (starts.IsCreated) starts.Dispose(state.Dependency).Complete();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        countdown -= SystemAPI.Time.DeltaTime;
        if (countdown > 0f) return;
        var config = SystemAPI.GetSingleton<TrafficSettings>();
        countdown = math.max(0.05f, config.SpawnInterval);

        int active = vehicles.CalculateEntityCountWithoutFiltering();
        bool controlled = SystemAPI.TryGetSingleton<TrafficVolume>(out var volume);
        int target = controlled ? math.clamp(volume.Requested, 0, config.MaxVehicles) : config.MaxVehicles;
        int available = target - active;
        var graph = SystemAPI.GetSingleton<RoadNetwork>().Graph;
        if (!graph.IsCreated || config.DistributedTarget <= 0) cachedGraph = default;
        if (available <= 0 || !graph.IsCreated) return;

        // Only sample nearby rear bumpers on ticks when a new trip is due.
        bool lateral = graph.Value.FiveLane || graph.Value.LaneChanges.Length != 0;
        int missing = controlled && config.DistributedTarget > 0 ? available :
            math.min(config.MaxVehicles, config.DistributedTarget) - active;
        bool planned = SystemAPI.TryGetSingleton<CityPopulation>(out var population);
        SystemAPI.TryGetSingleton<ResidentNetwork>(out var city);
        if (planned && !city.Domain.IsCreated) return;
        bool distribute = missing > 0;
        bool pickups = distribute || !gates.IsEmptyIgnoreFilter;
        int entries = 1 + (lateral ? 1 : 0) + (pickups ? 2 : 0);
        // A crossover uses both ordinary lanes. No departure ever targets
        // the diagonal itself, so two reservations per sample suffice.
        if (graph.Value.FiveLane) entries *= 2;
        if (controlled) ++entries;
        var bumpers = new NativeParallelMultiHashMap<int, float>(math.max(1, entries * active), state.WorldUpdateAllocator);
        var snapshot = new CheckStarts
        {
            Graph = graph, Bumpers = bumpers.AsParallelWriter(), Lateral = lateral, Pickups = pickups,
            CountQueues = controlled, Trips = SystemAPI.GetComponentLookup<VehicleTrip>(true),
            Changes = SystemAPI.GetComponentLookup<VehicleLaneChange>(true),
            Routes = SystemAPI.GetBufferLookup<RouteLane>(true), MaxLength = config.VehicleLength
        }.ScheduleParallel(state.Dependency);

        state.Dependency = new SpawnTrips
        {
            Graph = graph, Bumpers = bumpers, MinGap = config.MinGap, Available = available,
            Starts = starts, Missing = missing, Distributed = config.DistributedTarget > 0,
            Rebuild = distribute && graph != cachedGraph,
            // One fixed trip per two loop segments. Overflow uses ordinary routable destinations.
            LoopEvery = controlled && clockwise.CalculateEntityCountWithoutFiltering() >=
                math.max(1, graph.Value.ClockwiseLoop.Length / 2) ? 0 : config.LoopEvery,
            Planned = planned, Controlled = controlled, Domain = city.Domain,
            // Allow roughly half an equal share of the fleet to queue per exit.
            ExitQueueLimit = math.max(4, target / math.max(1, 2 * graph.Value.Exits.Length)),
            MaxWalkSq = population.MaxWalkDistance * population.MaxWalkDistance,
            Places = SystemAPI.GetBufferLookup<PlaceAccess>(true),
            Gates = SystemAPI.GetBufferLookup<DepartureGate>(),
            Parking = SystemAPI.GetBufferLookup<AmbientBay>(true),
            Orders = SystemAPI.GetBufferLookup<VehicleOrder>(),
            Entities = SystemAPI.GetEntityStorageInfoLookup(),
            Bays = SystemAPI.GetComponentLookup<ParkingBay>(),
            Commands = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>()
                .CreateCommandBuffer(state.WorldUnmanaged)
        }.Schedule(snapshot);
        if (distribute) cachedGraph = graph;
    }

    [BurstCompile, WithAll(typeof(Car))]
    partial struct CheckStarts : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public NativeParallelMultiHashMap<int, float>.ParallelWriter Bumpers;
        [ReadOnly] public ComponentLookup<VehicleTrip> Trips;
        public bool CountQueues;
        [ReadOnly] public ComponentLookup<VehicleLaneChange> Changes;
        [ReadOnly] public BufferLookup<RouteLane> Routes;
        public float MaxLength;
        public bool Lateral, Pickups;

        void Reserve(int id, float rear, bool pending)
        {
            var pair = Graph.Value.Crossover(id);
            if (pair.x < 0)
            {
                Bumpers.Add(pending ? ~id : id, rear);
                return;
            }
            Bumpers.Add(pending ? ~pair.x : pair.x, rear);
            Bumpers.Add(pending ? ~pair.y : pair.y, rear);
        }

        void Execute(Entity entity, in VehicleState vehicle, in VehicleSize size)
        {
            float rear = vehicle.Distance - 0.5f * (size.Length > 0 ? size.Length : MaxLength);
            Reserve(vehicle.LaneId, rear, false);
            // [0, laneCount) is occupied pavement, negative keys are upcoming
            // reservations. Use the remaining range to count slow trips per exit.
            if (CountQueues && vehicle.Speed < 2f && Trips.TryGetComponent(entity, out var trip) &&
                trip.StopAtCurb == 0 && (uint)trip.DestinationLane < Graph.Value.Lanes.Length)
                Bumpers.Add(Graph.Value.Lanes.Length + trip.DestinationLane, 0);
            // A pickup must not materialize ahead of a committed vehicle leaving a junction.
            if (Pickups && Routes.TryGetBuffer(entity, out var route) && (uint)(vehicle.RouteIndex + 1) < route.Length)
            {
                Reserve(route[vehicle.RouteIndex + 1].LaneId, 0, true);
                // A grant can be issued after this snapshot. Reserve the lane
                // beyond the connector as well as the next lane itself.
                if (vehicle.RouteIndex + 2 < route.Length)
                    Reserve(route[vehicle.RouteIndex + 2].LaneId, 0, true);
            }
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
        public NativeList<InteriorStart> Starts;
        public int Missing, ExitQueueLimit;
        public bool Rebuild, Distributed;
        public bool Planned, Controlled;
        public float MaxWalkSq;
        [ReadOnly] public BlobAssetReference<PersonDomain> Domain;
        [ReadOnly] public BufferLookup<PlaceAccess> Places;
        public EntityCommandBuffer Commands;
        public BufferLookup<DepartureGate> Gates;
        [ReadOnly] public BufferLookup<AmbientBay> Parking;
        public BufferLookup<VehicleOrder> Orders;
        [ReadOnly] public EntityStorageInfoLookup Entities;
        public ComponentLookup<ParkingBay> Bays;

        void Execute(Entity owner, ref TrafficDemand demand, in DynamicBuffer<TrafficPrefab> prefabs)
        {
            // Reconcile tickets with completions and slider changes before serving
            // bookings. Only a safe, successful departure consumes a ticket.
            if (Controlled) demand.Waiting = Available;
            ref var graph = ref Graph.Value;
            int boundaries = graph.Entrances.Length;
            DynamicBuffer<PlaceAccess> access = default;
            if (Planned && !Places.TryGetBuffer(owner, out access)) return;
            bool bookings = Gates.TryGetBuffer(owner, out var gates) && gates.Length >= boundaries;
            int count = bookings ? gates.Length : boundaries;
            bool local = Parking.TryGetBuffer(owner, out var parking) && parking.Length == graph.Lanes.Length;
            int interiorQuota = local ? (Planned ? 4 : 8) : 2;
            bool opening = demand.LastId == 0;
            int added = 0;
            bool hasLoop = LoopEvery > 0 && graph.ClockwiseLoop.Length > 1 &&
                (uint)graph.LoopExit < (uint)graph.Lanes.Length && graph.LoopEntrance != graph.LoopExit;
            // Open with one car per approach, then stagger arrivals.
            int budget = opening && boundaries > 0 ? math.min(boundaries, Available) : 1;
            if (opening && hasLoop)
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
                // Standalone lane-only networks have no tile metadata.
                if (validStart && graph.Roads.Length > 0)
                {
                    var lane = graph.Lanes[start];
                    validStart = (uint)lane.RoadIndex < (uint)graph.Roads.Length &&
                        !graph.Roads[lane.RoadIndex].Closed(lane);
                }
                uint id = demand.LastId == uint.MaxValue ? 1 : demand.LastId + 1;
                if (curb && validStart && Reserved(ref graph, start)) continue;
                // Count successful departures on this approach only, independent of other queues.
                bool onApproach = !curb && hasLoop && start == graph.LoopEntrance;
                bool viaLoop = onApproach &&
                    demand.LoopApproachCount % (uint)LoopEvery == 0;
                // Never dequeue a passenger until the car has a safe slot. Preserve scheduled
                // laps, but even a loop-every-car demo must give the queue a turn.
                VehicleOrder order = default;
                if (bookings && (!viaLoop || (LoopEvery == 1 && (demand.LoopApproachCount & 1) != 0)))
                    order = PeekOrder(ref gates.ElementAt(entrance), validStart);
                bool booked = order.Requester != Entity.Null;
                if (!booked && curb) continue;
                // Keep space for bookings. Otherwise the boundary queue alone
                // refills the cap, draining the rest of the grid after startup.
                if (!booked && !opening && Distributed && Starts.Length > 0 &&
                    (Missing <= 0 || demand.InteriorDepartures < interiorQuota)) continue;
                if (!validStart || (booked && (uint)order.DestinationLane >= (uint)graph.Lanes.Length) ||
                    !TryModel(prefabs, id, order.Bay, out var prefab, out float scale,
                        compact: Distributed && viaLoop && !booked))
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
                CityVisitor visitor = default;
                if (Planned && !booked)
                {
                    visitor = CityVisitor.Plan(owner, id, graph.Roads[graph.Lanes[start].RoadIndex].Center,
                        ref Domain.Value, access);
                    if (visitor.Journey.Status != JourneyStatus.Requested) continue;
                }
                int destination = booked ? order.DestinationLane :
                    viaLoop ? graph.LoopExit : SelectExit(ref graph, entrance, start, id + visitor.Journey.To);
                // Incoming visitors can stop in the city too. A bus or truck
                // that cannot fit a bay keeps its through route at full size.
                if (Planned && local && !booked && !viaLoop && id % 3 == 0)
                {
                    float parkedScale = CurbParking.ScaleFor(prefab);
                    if (parkedScale > 0f)
                    {
                        order.Bay = ReserveNearby(ref graph, parking, start, id, access[visitor.Journey.To].Door, ref destination);
                        if (order.Bay != Entity.Null) scale = math.min(scale, parkedScale);
                    }
                }
                if (destination < 0) continue;
                if (!booked && !viaLoop && order.Bay == Entity.Null && Saturated(destination)) continue;
                if (booked) TakeOrder(ref gates.ElementAt(entrance), order.Bay);
                if (onApproach) ++demand.LoopApproachCount;
                float distance = curb ? graph.Lanes[start].Length * 0.5f : 0;
                Spawn(ref graph, prefab, scale, distance, new VehicleTrip
                {
                    StartLane = start, DestinationLane = destination, Id = id, Status = TripStatus.Pending,
                    ViaLoop = (byte)(viaLoop ? 1 : 0), StopAtCurb = (byte)(order.Bay == Entity.Null ? 0 : 1)
                }, order, visitor);
                demand.LastId = id;
                if (Controlled) --demand.Waiting;
                if (!booked) demand.InteriorDepartures = 0;
                ++added;
                --budget;
            }
            if (Rebuild) BuildStarts(ref graph);
            if (Missing <= added || Starts.Length == 0) return;
            // Always serve the normal departure queue first. After the initial
            // fill admit at most one extra car per interval into a clear tile.
            int fill = opening ? Missing - added : 1;
            int attempts = opening ? Starts.Length : math.min(32, Starts.Length);
            for (int i = 0; i < attempts && fill > 0; ++i)
            {
                if ((uint)demand.NextInterior >= (uint)Starts.Length) demand.NextInterior = 0;
                var slot = Starts[demand.NextInterior++];
                if (Reserved(ref graph, slot.Lane) ||
                    (bookings && HasPickup(gates, boundaries, slot.Lane))) continue;
                uint id = demand.LastId == uint.MaxValue ? 1 : demand.LastId + 1;
                if (!TryModel(prefabs, id, Entity.Null, out var prefab, out float scale, compact: true)) break;
                var lane = graph.Lanes[slot.Lane];
                float half = 0.5f * prefab.Length * scale;
                float middle = 0.5f * lane.Length;
                if (!(half > 0 && half + MinGap < middle)) continue;
                // Vary the position without ever projecting a bumper across a seam.
                float offset = math.min(2f, middle - half - MinGap);
                float distance = middle + offset * Random.CreateFromIndex(id - 1).NextFloat();
                if (!RoomAhead(ref graph, lane, distance + half + MinGap)) continue;
                int destination = slot.Exit;
                // Most city traffic continues by car. Only local visits need
                // a bay and a last-mile walk. Screen through trips before GOAP.
                bool localTrip = local && (!Planned || id % 5 == 0);
                if (!localTrip && Saturated(destination)) continue;
                CityVisitor visitor = default;
                float3 door = default;
                if (Planned)
                {
                    visitor = CityVisitor.Plan(owner, id, graph.Roads[lane.RoadIndex].Center, ref Domain.Value, access);
                    if (visitor.Journey.Status != JourneyStatus.Requested) continue;
                    door = access[visitor.Journey.To].Door;
                }
                Entity bay = Entity.Null;
                if (localTrip && CurbParking.ScaleFor(prefab) > 0f)
                    bay = ReserveNearby(ref graph, parking, slot.Lane, id, door, ref destination);
                if (localTrip && bay == Entity.Null && Saturated(destination)) continue;
                Spawn(ref graph, prefab, scale, distance, new VehicleTrip
                {
                    StartLane = slot.Lane, DestinationLane = destination, Id = id, Status = TripStatus.Pending,
                    StopAtCurb = (byte)(bay == Entity.Null ? 0 : 1)
                }, new VehicleOrder { Bay = bay }, visitor);
                demand.LastId = id;
                if (Controlled) --demand.Waiting;
                demand.InteriorDepartures = math.min(interiorQuota, demand.InteriorDepartures + 1);
                --fill;
            }
            if (fill > 0) demand.InteriorDepartures = interiorQuota;
        }

        // Do not keep feeding a backed-up exit from every empty upstream tile.
        // Try the next reachable origin, leaving existing trips and bookings intact.
        bool Saturated(int destination)
        {
            if (!Controlled) return false;
            int remaining = ExitQueueLimit;
            foreach (var unused in Bumpers.GetValuesForKey(Graph.Value.Lanes.Length + destination))
                if (--remaining == 0) return true;
            return false;
        }

        // Choose a nearby destination by following actual outbound links. Bound
        // the search and leave the known reachable exit as a fallback. The normal
        // routing job will choose the path, accounting for live congestion.
        Entity ReserveNearby(ref RoadGraph graph, DynamicBuffer<AmbientBay> parking,
            int start, uint id, float3 door, ref int destination)
        {
            var random = Random.CreateFromIndex(id - 1);
            // Screen candidate blocks with the city's walking radius. The
            // sidewalk provider resolves the actual path only after parking.
            float best = Planned ? MaxWalkSq : float.PositiveInfinity;
            Entity chosen = Entity.Null;
            for (int attempt = 0; attempt < 4; ++attempt)
            {
                int next = start;
                int minimum = random.NextInt(2, 6);
                for (int hop = 1; hop <= 10; ++hop)
                {
                    var lane = graph.Lanes[next];
                    if (lane.SuccessorCount == 0 || lane.FirstSuccessor < 0 ||
                        lane.FirstSuccessor > graph.Successors.Length - lane.SuccessorCount) break;
                    next = graph.Successors[lane.FirstSuccessor + random.NextInt(lane.SuccessorCount)];
                    if ((uint)next >= (uint)parking.Length || next == start ||
                        !VehicleRouteSearch.TryTravelTime(ref graph, graph.Lanes[next], out _)) break;
                    if (hop < minimum) continue;
                    var bay = parking[next].Value;
                    if (bay == Entity.Null || !Bays.TryGetComponent(bay, out var space) || space.Reserved) continue;
                    float score = Planned ? math.distancesq(graph.Roads[graph.Lanes[next].RoadIndex].Center.xz, door.xz) : 0f;
                    if (score < best)
                    {
                        best = score;
                        chosen = bay;
                        destination = next;
                    }
                    // Take the first convenient bay instead of funnelling
                    // every motorist into the block closest to the door.
                    if (chosen != Entity.Null && best <= 100f * 100f) break;
                }
                if (chosen != Entity.Null && best <= 100f * 100f) break;
            }
            if (chosen != Entity.Null) Bays[chosen] = new ParkingBay { Reserved = true };
            return chosen;
        }

        void Spawn(ref RoadGraph graph, in TrafficPrefab prefab, float scale, float distance,
            in VehicleTrip trip, in VehicleOrder order, CityVisitor visitor)
        {
            var entity = Commands.Instantiate(prefab.Value);
            if (trip.ViaLoop != 0) Commands.AddComponent<ClockwiseTrip>(entity);
            Entity person = order.Requester;
            if (visitor.Network != Entity.Null)
            {
                visitor.Car = entity;
                visitor.Journey.Status = JourneyStatus.InTransit;
                if (order.Bay == Entity.Null) visitor.OutsideExit = trip.DestinationLane;
                person = Commands.CreateEntity();
                Commands.AddComponent(person, visitor);
            }
            if (Planned && person != Entity.Null) Commands.AddComponent(entity, new CityDriver { Person = person });
            if (graph.FiveLane || graph.LaneChanges.Length != 0) Commands.AddComponent<VehicleLaneChange>(entity);
            if (order.Requester != Entity.Null || order.Bay != Entity.Null)
                Commands.AddComponent(entity, new VehicleRequester { Value = order.Requester, Bay = order.Bay });
            VehiclePose.Sample(ref graph, trip.StartLane, distance, out var position, out var rotation);
            Commands.SetComponent(entity, LocalTransform.FromPositionRotationScale(position, rotation, scale));
            if (scale != 1f)
                Commands.SetComponent(entity, new VehicleSize
                {
                    Length = prefab.Length * scale, Width = prefab.Width * scale
                });
            Commands.SetComponent(entity, new VehicleState { LaneId = trip.StartLane, Distance = distance });
            Commands.SetComponent(entity, trip);
        }

        static bool HasPickup(in DynamicBuffer<DepartureGate> gates, int boundaries, int lane)
        {
            for (int i = boundaries; i < gates.Length; ++i)
                if (gates[i].Lane == lane) return true;
            return false;
        }

        bool RoomAhead(ref RoadGraph graph, RoadLane lane, float required)
        {
            for (int i = 0; i < lane.SuccessorCount; ++i)
                if (!HasRoom(graph.Successors[lane.FirstSuccessor + i], required - lane.Length)) return false;
            return true;
        }

        // Both arms of a fork share the upstream pavement. Include traffic
        // already committed to the other arm when reserving curb departures.
        bool Reserved(ref RoadGraph graph, int lane)
        {
            if (Bumpers.ContainsKey(lane) || Bumpers.ContainsKey(~lane)) return true;
            // A driver on either side may request a pass after this snapshot.
            // Only the section with room for a sweep can affect a new start.
            int adjacent = graph.OtherLane(lane);
            if (adjacent >= 0 && !graph.IsPocket(adjacent))
            {
                foreach (float rear in Bumpers.GetValuesForKey(adjacent))
                    if (rear < graph.Lanes[adjacent].Length - VehicleLaneChange.SweepDistance(0f) - MinGap)
                        return true;
            }
            int sibling = graph.Sibling(lane);
            return sibling >= 0 && (Bumpers.ContainsKey(sibling) || Bumpers.ContainsKey(~sibling));
        }

        // One reverse breadth-first search per graph, seeded with all valid
        // exits. The router still chooses the actual trip using live costs.
        void BuildStarts(ref RoadGraph graph)
        {
            Starts.Clear();
            int count = graph.Lanes.Length;
            if (count == 0 || graph.Exits.Length == 0) return;
            using var incoming = new NativeParallelMultiHashMap<int, int>(graph.Successors.Length, Allocator.Temp);
            using var queue = new NativeList<int>(count, Allocator.Temp);
            var exits = new NativeArray<int>(count, Allocator.Temp); // exit + 1, zero for unreachable
            var costs = new NativeArray<int2>(count, Allocator.Temp); // hops, crossovers
            var reserved = new NativeArray<byte>(count, Allocator.Temp);
            for (int id = 0; id < count; ++id)
            {
                var lane = graph.Lanes[id];
                if (lane.FirstSuccessor < 0 || lane.FirstSuccessor > graph.Successors.Length - lane.SuccessorCount ||
                    !VehicleRouteSearch.TryTravelTime(ref graph, lane, out _)) continue;
                for (int j = 0; j < lane.SuccessorCount; ++j)
                {
                    int next = graph.Successors[lane.FirstSuccessor + j];
                    if ((uint)next < (uint)count) incoming.Add(next, id);
                }
            }
            for (int i = 0; i < graph.Exits.Length; ++i)
            {
                int end = graph.Exits[i];
                if ((uint)end >= (uint)count || exits[end] != 0 ||
                    !VehicleRouteSearch.TryTravelTime(ref graph, graph.Lanes[end], out _)) continue;
                exits[end] = end + 1;
                queue.Add(end);
            }
            for (int head = 0; head < queue.Length; ++head)
            {
                int current = queue[head];
                int2 cost = costs[current] + new int2(1, graph.Crossover(current).x >= 0 ? 1 : 0);
                foreach (int previous in incoming.GetValuesForKey(current))
                {
                    // All equal-depth choices arrive before this predecessor is popped.
                    // Keep its chosen street, but avoid forcing a merge just because
                    // the other lane of that exit was baked first.
                    if (exits[previous] == 0) queue.Add(previous);
                    else
                    {
                        int2 old = costs[previous];
                        if (old.x != cost.x || old.y <= cost.y) continue;
                        if (exits[current] != exits[previous] &&
                            graph.OtherLane(exits[current] - 1) != exits[previous] - 1) continue;
                    }
                    costs[previous] = cost;
                    exits[previous] = exits[current];
                }
            }
            for (int i = 0; i < graph.Entrances.Length; ++i)
            {
                int lane = graph.Entrances[i];
                if ((uint)lane < (uint)count) reserved[lane] = 1;
            }
            // A lateral move can begin later in this tick. Neither side of
            // that move is eligible for a deferred mid-lane spawn.
            for (int i = 0; i < graph.LaneChanges.Length; ++i)
            {
                var link = graph.LaneChanges[i];
                if ((uint)link.From < (uint)count) reserved[link.From] = 1;
                if ((uint)link.To < (uint)count) reserved[link.To] = 1;
            }
            for (int id = 0; id < count; ++id)
            {
                int end = exits[id] - 1;
                if (end < 0 || end == id || reserved[id] != 0 || graph.IsPocket(id) || graph.Crossover(id).x >= 0) continue;
                var lane = graph.Lanes[id];
                if (graph.Roads[lane.RoadIndex].Type != RoadAuthoring.RoadType.Straight ||
                    lane.SampleCount < 2 || lane.FirstSample < 0 ||
                    lane.FirstSample > graph.Samples.Length - lane.SampleCount) continue;
                Starts.Add(new InteriorStart { Lane = id, Exit = end });
            }
            // A partial opening wave must cover the city even when the baker
            // stores adjacent tiles consecutively. Keep the order reproducible.
            var random = Random.CreateFromIndex((uint)count);
            for (int i = Starts.Length - 1; i > 0; --i)
            {
                int j = random.NextInt(i + 1);
                var slot = Starts[i];
                Starts[i] = Starts[j];
                Starts[j] = slot;
            }
            exits.Dispose();
            reserved.Dispose();
        }

        bool TryModel(in DynamicBuffer<TrafficPrefab> prefabs, uint id, Entity bay,
            out TrafficPrefab prefab, out float scale, bool compact = false)
        {
            prefab = default;
            scale = 1f;
            if (prefabs.Length == 0 || (bay != Entity.Null && !Bays.HasComponent(bay))) return false;
            int first = (int)((id - 1) % (uint)prefabs.Length);
            for (int n = 0; n < (compact ? 2 : 1) * prefabs.Length; ++n)
            {
                prefab = prefabs[(first + n) % prefabs.Length];
                scale = bay != Entity.Null || (compact && n < prefabs.Length) ? CurbParking.ScaleFor(prefab) : 1f;
                // Keep the rendered vehicle and its footprint inside the city
                // approach, including the sweep through the 10 m taper.
                if (Graph.Value.TurnBranches.Length != 0)
                {
                    scale = math.min(scale, math.min(2.45f / prefab.Width, RoadGraph.CityMaxLength / prefab.Length));
                    if (scale < 0.65f) continue;
                }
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
    static int SelectExit(ref RoadGraph graph, int entrance, int start, uint tripId)
    {
        var random = Random.CreateFromIndex(tripId - 1);
        int chosen = -1, choices = 0;
        for (int i = 0; i < graph.Exits.Length; ++i)
        {
            int end = graph.Exits[i];
            if (graph.BlockedTrip(entrance, i)) continue;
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
                    float offset = Graph.Value.TurnBranches.Length == 0 ? CurbParking.Offset : CurbParking.PocketRoadOffset;
                    pos += math.mul(rot, new float3(offset, 0, 0));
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
