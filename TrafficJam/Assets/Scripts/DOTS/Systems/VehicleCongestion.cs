using System.Threading;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;

public partial struct VehicleRoutingSystem
{
    [BurstCompile]
    partial struct SampleQueues : IJobEntity
    {
        // Fixed length for this sample. The only writes are atomic integer sums.
        [NativeDisableParallelForRestriction] public NativeList<int> Queues;
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;

        void Execute(in VehicleTrip trip, in VehicleState car)
        {
            if (trip.Status != TripStatus.Driving || car.Speed >= 4f ||
                (uint)car.LaneId >= (uint)Queues.Length) return;
            // Estimate a two-second discharge headway at rest, tapering to zero at 4 m/s.
            // Quarter-second units keep sums independent of worker ordering.
            int quarters = (int)math.round(8f * math.saturate(1f - car.Speed * 0.25f));
            if (quarters <= 0) return;
            int id = car.LaneId;
            Interlocked.Add(ref Queues.ElementAt(id), quarters);
            ref var graph = ref Graph.Value;
            if (!graph.FiveLane) return;
            // Charge both ranks while the car straddles them. A left
            // queue only slows through traffic behind the shared taper.
            int2 pair = graph.Crossover(id);
            if (pair.x >= 0 && pair.y >= 0)
            {
                Interlocked.Add(ref Queues.ElementAt(pair.x), quarters);
                Interlocked.Add(ref Queues.ElementAt(pair.y), quarters);
            }
            int sibling = graph.Sibling(id);
            if (graph.SharesEntry(id, sibling, car.Distance - 0.5f * RoadGraph.CityMaxLength))
                Interlocked.Add(ref Queues.ElementAt(sibling), quarters);
        }
    }

    [BurstCompile]
    struct UpdateDelays : IJobParallelFor
    {
        [ReadOnly] public NativeList<int> Queues;
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public NativeArray<float> Delays;
        public bool Reset;

        public void Execute(int lane)
        {
            float observed = Queues[lane] * 0.25f;
            // A planned crossover needs space on both sides. Price the
            // slower queue once, including vehicles already in the sweep.
            int2 pair = Graph.Value.Crossover(lane);
            if (pair.x >= 0 && pair.y >= 0)
                observed = math.max(Queues[pair.x], Queues[pair.y]) * 0.25f;
            // Near the back of a 30 m block (three or more stopped cars)
            // another arrival risks missing the next green. Discount that
            // risk continuously as the queue moves, without a hard reroute.
            if (Graph.Value.FiveLane && observed > 4f)
                observed += math.min(12f, 2f * (observed - 4f));
            float estimate = Reset ? observed : math.lerp(Delays[lane], observed, 0.5f);
            Delays[lane] = estimate < 0.05f ? 0f : estimate;
        }
    }

    [BurstCompile]
    partial struct CaptureGrants : IJobEntity
    {
        public NativeParallelHashSet<uint>.ParallelWriter Granted;

        void Execute(in JunctionSignal signal)
        {
            signal.AddGrants(Granted);
        }
    }

    [BurstCompile]
    struct ReconsiderRoutes : IJobChunk
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        [ReadOnly] public NativeArray<float> Delays;
        [ReadOnly] public NativeParallelHashSet<uint> Granted;
        [ReadOnly] public ComponentTypeHandle<VehicleLaneChange> Changes;
        [ReadOnly] public ComponentTypeHandle<VehicleTrip> Trips;
        [ReadOnly] public ComponentTypeHandle<VehicleState> States;
        [ReadOnly] public ComponentTypeHandle<VehicleSize> Sizes;
        public BufferTypeHandle<RouteLane> Routes;
        public uint Cohort;
        public float Braking, MinGap;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex,
            bool useEnabledMask, in v128 chunkEnabledMask)
        {
            ref var graph = ref Graph.Value;
            var trips = chunk.GetNativeArray(ref Trips);
            var states = chunk.GetNativeArray(ref States);
            var sizes = chunk.GetNativeArray(ref Sizes);
            var changes = chunk.GetNativeArray(ref Changes);
            var routes = chunk.GetBufferAccessorRW(ref Routes);
            var indices = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            var search = new VehicleRouteSearch(Graph, Delays);
            while (indices.NextEntityIndex(out int i))
            {
                var trip = trips[i];
                if (((trip.Id ^ Cohort) & 3u) != 0 || trip.Status != TripStatus.Driving || trip.Id == 0 ||
                    trip.ViaLoop != 0 || (changes.Length != 0 && changes[i].Active)) continue;
                var car = states[i];
                var route = routes[i];
                int anchor = car.RouteIndex;
                if (car.Speed == 0f && graph.FiveLane)
                {
                    // At the line, keep the exact movement. Reconsider only
                    // the route after it if a backed-up lane blocks a planned
                    // weave. One sixteenth per sample, no per-car timers.
                    if (((trip.Id ^ Cohort) & 15u) != 0 || car.RedStopTime != 0f ||
                        (uint)anchor >= (uint)route.Length || anchor + 3 >= route.Length ||
                        (uint)car.LaneId >= (uint)graph.Lanes.Length || route[anchor].LaneId != car.LaneId)
                        continue;
                    float line = graph.Lanes[car.LaneId].Length - car.Distance - sizes[i].Length * 0.5f;
                    int connector = route[anchor + 1].LaneId, exit = route[anchor + 2].LaneId;
                    if (line < 0f || line > 0.25f || (uint)exit >= (uint)Delays.Length || Delays[exit] < 4f ||
                        graph.Crossover(exit).x < 0 || (uint)connector >= (uint)graph.Lanes.Length ||
                        graph.Roads[graph.Lanes[connector].RoadIndex].Type != RoadAuthoring.RoadType.Intersection)
                        continue;
                    ++anchor;
                }
                else if (!CanChange(ref graph, car, sizes[i], route)) continue;
                if (!Granted.Contains(trip.Id)) search.TryImprove(anchor, trip.DestinationLane, route);
            }
            search.Dispose();
        }

        bool CanChange(ref RoadGraph graph, in VehicleState car, in VehicleSize size,
            in DynamicBuffer<RouteLane> route)
        {
            if ((uint)car.RouteIndex >= (uint)route.Length || car.RouteIndex + 2 >= route.Length ||
                (uint)car.LaneId >= (uint)graph.Lanes.Length || route[car.RouteIndex].LaneId != car.LaneId ||
                !(car.Speed > 0f && size.Length > 0f && Braking > 0f) || car.RedStopTime != 0f) return false;
            var lane = graph.Lanes[car.LaneId];
            if (lane.SuccessorCount < 2 || (uint)lane.RoadIndex >= (uint)graph.Roads.Length ||
                graph.Roads[lane.RoadIndex].Type != RoadAuthoring.RoadType.Straight) return false;
            int next = route[car.RouteIndex + 1].LaneId;
            if ((uint)next >= (uint)graph.Lanes.Length) return false;
            int junction = graph.Lanes[next].RoadIndex;
            // A centre turn lane commits a driver one tile earlier. Give the
            // router a chance to avoid a queue before reaching that fork.
            if ((uint)junction >= (uint)graph.Roads.Length ||
                (graph.Roads[junction].Type != RoadAuthoring.RoadType.Intersection &&
                    graph.Sibling(next) < 0)) return false;

            // Keep both bumpers on the approach and enough distance to stop for
            // a different movement before the next signal decision.
            float half = size.Length * 0.5f;
            float stopping = car.Speed * car.Speed / (2f * Braking);
            return car.Distance > half && lane.Length - car.Distance - half > stopping + math.max(0.1f, MinGap);
        }
    }
}
