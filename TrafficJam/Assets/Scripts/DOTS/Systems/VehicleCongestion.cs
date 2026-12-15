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

        void Execute(in VehicleTrip trip, in VehicleState car)
        {
            if (trip.Status != TripStatus.Driving || car.Speed >= 4f ||
                (uint)car.LaneId >= (uint)Queues.Length) return;
            // Estimate a two-second discharge headway at rest, tapering to zero at 4 m/s.
            // Quarter-second units keep sums independent of worker ordering.
            int quarters = (int)math.round(8f * math.saturate(1f - car.Speed * 0.25f));
            if (quarters > 0) Interlocked.Add(ref Queues.ElementAt(car.LaneId), quarters);
        }
    }

    [BurstCompile]
    struct UpdateDelays : IJobParallelFor
    {
        [ReadOnly] public NativeList<int> Queues;
        public NativeArray<float> Delays;
        public bool Reset;

        public void Execute(int lane)
        {
            float observed = Queues[lane] * 0.25f;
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
            if (signal.OccupantTripId != 0) Granted.Add(signal.OccupantTripId);
            if (signal.SecondTripId != 0) Granted.Add(signal.SecondTripId);
            if (signal.RightOnRedTripId != 0) Granted.Add(signal.RightOnRedTripId);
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
                if ((trip.Id & 3u) != Cohort || trip.Status != TripStatus.Driving || trip.Id == 0 ||
                    trip.ViaLoop != 0 || (changes.Length != 0 && changes[i].Active)) continue;
                var car = states[i];
                var route = routes[i];
                if (!CanChange(ref graph, car, sizes[i], route) || Granted.Contains(trip.Id)) continue;
                search.TryImprove(car.RouteIndex, trip.DestinationLane, route);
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
