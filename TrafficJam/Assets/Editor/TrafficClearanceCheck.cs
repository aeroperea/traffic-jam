#if UNITY_INCLUDE_TESTS
using System;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

public static class TrafficClearanceCheck
{
    // Allow contact and millimetre-scale rounding of world positions.
    internal const float Tolerance = 0.001f;

    public static void AssertSeparated(EntityManager em, NativeArray<Entity> vehicles)
    {
        Span<Footprint> poses = vehicles.Length <= 128
            ? stackalloc Footprint[vehicles.Length] : new Footprint[vehicles.Length];
        for (int i = 0; i < vehicles.Length; ++i)
        {
            var entity = vehicles[i];
            var pose = new Footprint(em.GetComponentData<LocalTransform>(entity),
                em.GetComponentData<VehicleSize>(entity));
            if (!pose.Valid)
                Assert.Fail($"Invalid vehicle pose or dimensions for {Describe(em, entity, pose)}");

            for (int j = 0; j < i; ++j)
            {
                float depth = pose.Penetration(poses[j]);
                if (depth > Tolerance)
                    Assert.Fail($"Vehicle overlap of {depth:F4} m on frame {UnityEngine.Time.frameCount}. " +
                        $"{Describe(em, vehicles[j], poses[j])} and {Describe(em, entity, pose)}");
            }
            poses[i] = pose;
        }
    }

    static string Describe(EntityManager em, Entity entity, in Footprint pose)
    {
        var trip = em.GetComponentData<VehicleTrip>(entity);
        var state = em.GetComponentData<VehicleState>(entity);
        return $"trip {trip.Id} ({trip.Status}, {trip.StartLane} to {trip.DestinationLane}), " +
            $"lane {state.LaneId} at {state.Distance:F3} m, route index {state.RouteIndex}, " +
            $"speed {state.Speed:F2} m/s, XZ {pose.Center}, forward {pose.Forward}, " +
            $"width {pose.HalfWidth * 2f:F3} m, length {pose.HalfLength * 2f:F3} m";
    }

    internal readonly struct Footprint
    {
        public readonly float2 Center, Forward;
        public readonly float HalfWidth, HalfLength;
        readonly float2 right;
        readonly float radius;

        public Footprint(LocalTransform transform, VehicleSize size)
        {
            Center = transform.Position.xz;
            Forward = math.normalize(math.forward(transform.Rotation).xz);
            right = new float2(Forward.y, -Forward.x);
            // VehicleSize is already in metres, including compact passenger scale.
            HalfWidth = 0.5f * size.Width;
            HalfLength = 0.5f * size.Length;
            radius = math.sqrt(HalfWidth * HalfWidth + HalfLength * HalfLength);
        }

        public bool Valid => HalfWidth > 0f && HalfLength > 0f && math.isfinite(radius) &&
            math.all(math.isfinite(Center)) && math.all(math.isfinite(Forward));

        public float Penetration(in Footprint other)
        {
            float2 delta = other.Center - Center;
            float reach = radius + other.radius;
            if (math.lengthsq(delta) >= reach * reach) return 0f;

            // Rectangles are disjoint if a separating axis exists in either local frame.
            float depth = math.min(DepthOnOwnAxes(delta, other), other.DepthOnOwnAxes(delta, this));
            return math.max(0f, depth);
        }

        float DepthOnOwnAxes(float2 delta, in Footprint other)
        {
            float across = HalfWidth + other.ProjectedRadius(right) - math.abs(math.dot(delta, right));
            float along = HalfLength + other.ProjectedRadius(Forward) - math.abs(math.dot(delta, Forward));
            return math.min(across, along);
        }

        float ProjectedRadius(float2 axis) =>
            HalfWidth * math.abs(math.dot(axis, right)) + HalfLength * math.abs(math.dot(axis, Forward));
    }
}

public class TrafficClearanceTests
{
    [TestCase(2.96f, 6.71f, true)]
    [TestCase(3.28f, 5.92f, true)]
    [TestCase(3.70f, 9.40f, false)]
    [TestCase(2.94f, 6.92f, false)]
    [TestCase(0f, 4f, false)]
    public void CompactCarsClearBothTheWidestBusAndTheNearestWalkway(float width, float length, bool fits)
    {
        float scale = CurbParking.ScaleFor(new TrafficPrefab { Width = width, Length = length });
        Assert.AreEqual(fits, scale > 0f);
        if (!fits) return;
        float half = width * scale * 0.5f;
        Assert.Greater(CurbParking.Offset - half, 1.85f + 0.1f);
        Assert.Less(3.387f + CurbParking.Offset + half, 8.02f - 0.35f - 0.1f);
        Assert.Greater(CurbParking.PocketRoadOffset - half, 2.45f * 0.5f + 0.1f);
        Assert.Less(3.387f + CurbParking.PocketRoadOffset + half, 7.1f);
    }

    static TrafficClearanceCheck.Footprint CarAt(float x, float z, float yaw)
    {
        var transform = LocalTransform.FromPositionRotation(new float3(x, 0, z),
            quaternion.RotateY(math.radians(yaw)));
        return new TrafficClearanceCheck.Footprint(transform, new VehicleSize { Width = 2f, Length = 4f });
    }

    [TestCase(2f, 0f, 0f, false)]          // Side by side, touching.
    [TestCase(1.9995f, 0f, 0f, false)]     // Less than one millimetre.
    [TestCase(1.99f, 0f, 0f, true)]
    [TestCase(0f, 4f, 0f, false)]          // Bumper to bumper.
    [TestCase(0f, 3.9f, 0f, true)]
    [TestCase(3f, 0f, 90f, false)]         // Perpendicular approach.
    [TestCase(2.9f, 0f, 90f, true)]
    [TestCase(2.5f, -2.5f, 45f, false)]    // Only a rotated axis separates the pair.
    [TestCase(2.1f, -2.1f, 45f, true)]
    public void DetectsOverlapInEitherOrder(float x, float z, float yaw, bool overlaps)
    {
        var a = CarAt(0f, 0f, 0f);
        var b = CarAt(x, z, yaw);
        Assert.AreEqual(overlaps, a.Penetration(b) > TrafficClearanceCheck.Tolerance);
        Assert.AreEqual(overlaps, b.Penetration(a) > TrafficClearanceCheck.Tolerance);
    }
}
#endif
