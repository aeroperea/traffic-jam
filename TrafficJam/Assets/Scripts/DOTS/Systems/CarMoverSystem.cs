using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

/// <summary>Default motion provider. A replacement only needs to write a new proposal per tick.</summary>
[BurstCompile]
[UpdateInGroup(typeof(VehicleMovementGroup))]
public partial struct KinematicMovementSystem : ISystem
{
    EntityQuery cars;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<TrafficSettings>();
        cars = SystemAPI.QueryBuilder().WithAll<VehicleState, VehicleMotionLimit>().WithAllRW<VehicleMotion>().Build();
        state.RequireForUpdate(cars);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var settings = SystemAPI.GetSingleton<TrafficSettings>();
        var propose = new ProposeJob
        {
            Delta = SystemAPI.Time.DeltaTime,
            Acceleration = settings.Acceleration,
            Braking = settings.Braking
        };
        state.Dependency = cars.CalculateChunkCountWithoutFiltering() <= 2
            ? propose.Schedule(cars, state.Dependency) : propose.ScheduleParallel(cars, state.Dependency);
    }

    [BurstCompile]
    partial struct ProposeJob : IJobEntity
    {
        public float Delta, Acceleration, Braking;

        void Execute(in VehicleState vehicle, in VehicleMotionLimit limit, ref VehicleMotion motion)
        {
            float acceleration = limit.AccelerationOverride > 0 ? limit.AccelerationOverride : Acceleration;
            motion = Propose(vehicle.Speed, limit.TargetSpeed, acceleration, Braking, Delta);
        }
    }

    public static VehicleMotion Propose(float speed, float target, float acceleration, float braking, float dt)
    {
        target = math.max(0f, target);
        // Stopped queues and steady cruising need no ramp integration.
        if (speed == target)
            return new VehicleMotion { Advance = speed * dt, Speed = speed };
        float rate = target >= speed ? acceleration : -braking;
        // Integrate the ramp and any time spent cruising after reaching the target.
        float ramp = rate == 0f ? 0f : math.clamp((target - speed) / rate, 0f, dt);
        float endSpeed = math.max(0f, speed + rate * ramp);
        return new VehicleMotion
        {
            Advance = (speed + endSpeed) * 0.5f * ramp + endSpeed * (dt - ramp),
            Speed = endSpeed
        };
    }
}

/// <summary>Owns route progress and the world pose regardless of the motion provider.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup))]
[UpdateAfter(typeof(VehicleMovementGroup))]
public partial struct VehicleProgressSystem : ISystem
{
    EntityQuery cars;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.RequireForUpdate<RoadNetwork>();
        cars = SystemAPI.QueryBuilder().WithAll<RouteLane>()
            .WithAllRW<VehicleState, VehicleTrip>().WithAllRW<LocalTransform, VehicleMotion>()
            .WithAllRW<VehicleMotionLimit>().Build();
        state.RequireForUpdate(cars);
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        var progress = new ProgressJob
        {
            Graph = SystemAPI.GetSingleton<RoadNetwork>().Graph,
            Delta = SystemAPI.Time.DeltaTime
        };
        state.Dependency = cars.CalculateChunkCountWithoutFiltering() <= 2
            ? progress.Schedule(cars, state.Dependency) : progress.ScheduleParallel(cars, state.Dependency);
    }

    [BurstCompile]
    partial struct ProgressJob : IJobEntity
    {
        [ReadOnly] public BlobAssetReference<RoadGraph> Graph;
        public float Delta;

        void Execute(ref VehicleState vehicle, ref VehicleTrip trip, ref LocalTransform transform,
            in DynamicBuffer<RouteLane> route, ref VehicleMotionLimit limit, ref VehicleMotion motion)
        {
            var proposal = motion;
            motion = default; // Never replay stale motion if the provider is disabled.
            if (trip.Status != TripStatus.Driving) return;
            limit.Decision.Proposal = proposal;
            limit.Decision.HasProposal = true;
            if (!Graph.IsCreated)
            {
                trip.Status = TripStatus.Unreachable;
                vehicle.Speed = 0f;
                return;
            }
            // A stopped queue needs no native buffer view or pose sampling. Still
            // validate its cursor so invalid trips can never hold a lane forever.
            if (!(proposal.Advance > 0f) || !(limit.MaxAdvance > 0f))
            {
                if ((uint)vehicle.RouteIndex >= (uint)route.Length ||
                    (uint)vehicle.LaneId >= (uint)Graph.Value.Lanes.Length ||
                    route[vehicle.RouteIndex].LaneId != vehicle.LaneId)
                    trip.Status = TripStatus.Unreachable;
                vehicle.Speed = 0f;
                return;
            }
            Commit(ref Graph.Value, route.AsNativeArray(), ref vehicle, ref trip, ref transform,
                proposal, limit.MaxAdvance, Delta);
        }
    }

    public static void Commit(ref RoadGraph graph, NativeArray<RouteLane> route,
        ref VehicleState vehicle, ref VehicleTrip trip, ref LocalTransform transform,
        VehicleMotion proposal, float maxAdvance, float dt)
    {
        if ((uint)vehicle.RouteIndex >= (uint)route.Length ||
            (uint)vehicle.LaneId >= (uint)graph.Lanes.Length ||
            route[vehicle.RouteIndex].LaneId != vehicle.LaneId)
        {
            trip.Status = TripStatus.Unreachable;
            vehicle.Speed = 0f;
            return;
        }

        if (!(dt > 0f) || !math.isfinite(dt) || !(maxAdvance > 0f) || !(proposal.Advance > 0f) ||
            !math.isfinite(proposal.Advance) || !math.isfinite(proposal.Speed))
        {
            vehicle.Speed = 0f;
            return;
        }

        bool reachesStop = proposal.Advance >= maxAdvance;
        float remaining = math.min(proposal.Advance, maxAdvance);
        vehicle.Speed = math.max(0f, proposal.Speed);
        while (true)
        {
            var lane = graph.Lanes[vehicle.LaneId];
            float speedLimit = lane.SpeedLimitKph != 0
                ? lane.SpeedLimitKph / 3.6f : graph.Roads[lane.RoadIndex].SpeedLimitKph / 3.6f;
            vehicle.Speed = math.min(vehicle.Speed, speedLimit);
            // Account for a lower speed limit partway through a long step.
            if (remaining > speedLimit * dt)
            {
                remaining = speedLimit * dt;
                reachesStop = false;
            }
            float end = trip.StopAtCurb != 0 && vehicle.RouteIndex == route.Length - 1
                ? lane.Length * 0.5f : lane.Length;
            float toEnd = end - vehicle.Distance;
            if (remaining < toEnd)
            {
                vehicle.Distance += remaining;
                break;
            }

            vehicle.Distance = end;
            if (vehicle.RouteIndex + 1 == route.Length)
            {
                trip.Status = vehicle.LaneId == trip.DestinationLane ? TripStatus.Arrived : TripStatus.Unreachable;
                vehicle.Speed = 0f;
                break;
            }

            // A stop exactly at the seam must not enter the next lane.
            if (remaining == toEnd && reachesStop) break;
            int next = route[vehicle.RouteIndex + 1].LaneId;
            if (!IsSuccessor(ref graph, lane, next))
            {
                trip.Status = TripStatus.Unreachable;
                vehicle.Speed = 0f;
                break;
            }

            remaining -= toEnd;
            dt = math.max(0f, dt - toEnd / speedLimit);
            vehicle.LaneId = next;
            vehicle.RouteIndex++;
            vehicle.Distance = 0f;
        }

        if (reachesStop) vehicle.Speed = 0f;
        VehiclePose.Sample(ref graph, vehicle.LaneId, vehicle.Distance,
            out transform.Position, out transform.Rotation);
    }

    static bool IsSuccessor(ref RoadGraph graph, RoadLane lane, int next)
    {
        if ((uint)next >= (uint)graph.Lanes.Length || lane.FirstSuccessor < 0 ||
            lane.FirstSuccessor > graph.Successors.Length - lane.SuccessorCount) return false;
        for (int i = 0; i < lane.SuccessorCount; ++i)
            if (graph.Successors[lane.FirstSuccessor + i] == next)
                return true;
        return false;
    }
}

public static class VehiclePose
{
    public static void Sample(ref RoadGraph graph, int laneId, float distance,
        out float3 position, out quaternion rotation)
    {
        var lane = graph.Lanes[laneId];
        int first = lane.FirstSample;
        int last = first + lane.SampleCount - 1;
        if (lane.Axis != RoadAxis.None || lane.SampleCount == 2)
        {
            var start = graph.Samples[first].Position;
            var end = graph.Samples[last].Position;
            float offset = graph.Samples[first].Distance;
            float length = graph.Samples[last].Distance - offset;
            position = math.lerp(start, end, length > 0f ? math.saturate((distance - offset) / length) : 0f);
            // Non-baked providers can supply arbitrary two-point lanes. Classify them
            // here and keep the full 3D orientation for slopes and diagonal roads.
            var axis = lane.Axis != RoadAxis.None ? lane.Axis : AxisOf(end - start);
            const float halfRoot = 0.7071067811865475f;
            rotation = axis switch
            {
                RoadAxis.North => quaternion.identity,
                RoadAxis.South => new quaternion(0f, 1f, 0f, 0f),
                RoadAxis.East => new quaternion(0f, halfRoot, 0f, halfRoot),
                RoadAxis.West => new quaternion(0f, -halfRoot, 0f, halfRoot),
                _ => quaternion.LookRotationSafe(end - start, math.up())
            };
            return;
        }
        int lo = first, hi = last;
        while (hi - lo > 1)
        {
            int mid = lo + (hi - lo) / 2;
            if (graph.Samples[mid].Distance <= distance) lo = mid;
            else hi = mid;
        }

        var a = graph.Samples[lo];
        var b = graph.Samples[hi];
        float span = b.Distance - a.Distance;
        float t = math.saturate((distance - a.Distance) / span);
        position = math.lerp(a.Position, b.Position, t);

        // Follow the polyline exactly but interpolate the headings at its nodes.
        // Extrapolate end tangents so sampled arcs meet straight approaches smoothly.
        float3 chord = (b.Position - a.Position) / span;
        float3 before = lo > first ? math.normalizesafe(a.Position - graph.Samples[lo - 1].Position, chord) : chord;
        float3 after = hi < last ? math.normalizesafe(graph.Samples[hi + 1].Position - b.Position, chord) : chord;
        if (lo == first) before = 2f * chord - after;
        if (hi == last) after = 2f * chord - before;
        rotation = quaternion.LookRotationSafe(chord + math.lerp(before, after, t), math.up());
    }

    public static RoadAxis AxisOf(float3 direction)
    {
        if (direction.y != 0f) return RoadAxis.None;
        if (direction.x == 0f && direction.z != 0f) return direction.z > 0f ? RoadAxis.North : RoadAxis.South;
        if (direction.z == 0f && direction.x != 0f) return direction.x > 0f ? RoadAxis.East : RoadAxis.West;
        return RoadAxis.None;
    }
}
