using System;
using System.Collections;
using System.Globalization;
using System.IO;
using Unity.Collections;
using Unity.Entities;
using Unity.Transforms;
using UnityEngine;
using UnityEngine.SceneManagement;

public sealed partial class TrafficViewControls
{
    Coroutine decisionCapture;

    /// <summary>Save the next rendered Game view together with an all-car ECS snapshot.</summary>
    public void CaptureTrafficDecisions()
    {
        if (Application.isPlaying && isActiveAndEnabled && decisionCapture == null)
            decisionCapture = StartCoroutine(SaveDecisionCapture());
    }

    void CancelDecisionCapture()
    {
        if (decisionCapture == null) return;
        StopCoroutine(decisionCapture);
        decisionCapture = null;
    }

    IEnumerator SaveDecisionCapture()
    {
        yield return new WaitForEndOfFrame();
        Texture2D screenshot = null;
        try
        {
            var world = World.DefaultGameObjectInjectionWorld;
            if (world == null || !world.IsCreated)
                throw new InvalidOperationException("The traffic simulation is unavailable.");

            screenshot = ScreenCapture.CaptureScreenshotAsTexture();
            if (!screenshot) throw new InvalidOperationException("The Game view could not be captured.");
            var now = DateTime.UtcNow;
            string id = now.ToString("yyyyMMdd-HHmmss-fff", CultureInfo.InvariantCulture)
                + "-f" + Time.frameCount + "-" + Guid.NewGuid().ToString("N").Substring(0, 8);
            var capture = ReadDecisionCapture(world.EntityManager, id, now, screenshot.width, screenshot.height);
            var png = screenshot.EncodeToPNG();
            if (png == null || png.Length == 0) throw new InvalidOperationException("PNG encoding failed.");
            string json = JsonUtility.ToJson(capture, true);

            string root = Path.Combine(Application.persistentDataPath, "TrafficCaptures");
            string directory = Path.Combine(root, id);
            string staging = directory + ".partial";
            Directory.CreateDirectory(staging);
            File.WriteAllBytes(Path.Combine(staging, capture.screenshot), png);
            File.WriteAllText(Path.Combine(staging, "decisions.json"), json);
            Directory.Move(staging, directory);
            Debug.Log($"Captured {capture.cars.Length} cars in {directory}", this);
        }
        catch (Exception error)
        {
            Debug.LogError($"Traffic capture failed. {error.Message}", this);
        }
        finally
        {
            if (screenshot) Destroy(screenshot);
            decisionCapture = null;
        }
    }

    DecisionCapture ReadDecisionCapture(EntityManager em, string id, DateTime now, int width, int height)
    {
        using var carQuery = em.CreateEntityQuery(new EntityQueryDesc
        {
            Any = new[] { ComponentType.ReadOnly<Car>(), ComponentType.ReadOnly<VehicleTrip>() }
        });
        using var entities = carQuery.ToEntityArray(Allocator.Temp);
        using var networkQuery = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        using var settingsQuery = em.CreateEntityQuery(ComponentType.ReadOnly<TrafficSettings>());
        using var signalQuery = em.CreateEntityQuery(ComponentType.ReadOnly<JunctionSignal>());
        using var signals = signalQuery.ToComponentDataArray<JunctionSignal>(Allocator.Temp);
        var capture = new DecisionCapture
        {
            captureId = id, capturedUtc = now.ToString("O", CultureInfo.InvariantCulture),
            scene = SceneManager.GetActiveScene().name, frame = Time.frameCount,
            gameTime = Time.timeAsDouble, timeScale = Time.timeScale, fixedDeltaTime = Time.fixedDeltaTime,
            width = width, height = height, cameraPosition = view.transform.position,
            cameraRotation = view.transform.rotation, orthographic = view.orthographic,
            selectedEntityIndex = selected == Entity.Null ? -1 : selected.Index,
            selectedEntityVersion = selected.Version,
            hasTrafficSettings = settingsQuery.TryGetSingleton<TrafficSettings>(out var settings),
            trafficSettings = settings,
            cars = new CarCapture[entities.Length], junctions = new JunctionCapture[signals.Length]
        };

        if (networkQuery.TryGetSingleton<RoadNetwork>(out var roadNetwork) && roadNetwork.Graph.IsCreated)
        {
            ref var graph = ref roadNetwork.Graph.Value;
            capture.lanes = new LaneCapture[graph.Lanes.Length];
            for (int i = 0; i < capture.lanes.Length; ++i)
            {
                var lane = graph.Lanes[i];
                var road = graph.Roads[lane.RoadIndex];
                bool directed = DirectionByteCodec.TryUnpack(lane.DirectionKey, out var exit, out var entry);
                capture.lanes[i] = new LaneCapture
                {
                    laneId = i, roadIndex = lane.RoadIndex, roadType = road.Type.ToString(), roadCenter = road.Center,
                    length = lane.Length, directionKey = lane.DirectionKey,
                    entrySide = directed ? entry.ToString() : "", exitSide = directed ? exit.ToString() : "",
                    speedLimitKph = lane.SpeedLimitKph == 0 ? road.SpeedLimitKph : lane.SpeedLimitKph
                };
            }
        }
        for (int i = 0; i < signals.Length; ++i)
            capture.junctions[i] = ReadJunction(signals[i]);
        for (int i = 0; i < entities.Length; ++i)
            capture.cars[i] = ReadCar(em, entities[i], width, height);
        Array.Sort(capture.cars, (a, b) => a.entityIndex.CompareTo(b.entityIndex));
        Array.Sort(capture.junctions, (a, b) => a.roadIndex.CompareTo(b.roadIndex));
        return capture;
    }

    CarCapture ReadCar(EntityManager em, Entity entity, int width, int height)
    {
        var result = new CarCapture { entityIndex = entity.Index, entityVersion = entity.Version };
        if (em.HasComponent<VehicleTrip>(entity))
        {
            var trip = em.GetComponentData<VehicleTrip>(entity);
            result.tripId = trip.Id;
            result.tripStatus = trip.Status.ToString();
            result.startLane = trip.StartLane;
            result.destinationLane = trip.DestinationLane;
            result.viaLoop = trip.ViaLoop != 0;
            result.stopAtCurb = trip.StopAtCurb != 0;
        }
        result.parked = em.HasComponent<ParkedVehicle>(entity);
        if (result.parked) result.parkingSeconds = em.GetComponentData<ParkedVehicle>(entity).Remaining;
        if (em.HasComponent<VehicleState>(entity))
        {
            var state = em.GetComponentData<VehicleState>(entity);
            result.laneId = state.LaneId;
            result.routeIndex = state.RouteIndex;
            result.distance = state.Distance;
            result.speed = state.Speed;
            result.redStopTime = state.RedStopTime;
            result.stationary = state.Speed <= 0f;
        }
        if (em.HasComponent<VehicleSize>(entity))
        {
            var size = em.GetComponentData<VehicleSize>(entity);
            result.length = size.Length;
            result.width = size.Width;
        }
        if (em.HasComponent<VehicleLaneChange>(entity))
        {
            var change = em.GetComponentData<VehicleLaneChange>(entity);
            result.laneChangeActive = change.Active;
            result.laneChangeTarget = change.TargetLane;
            result.laneChangeRemaining = change.Remaining;
        }
        if (em.HasBuffer<RouteLane>(entity))
        {
            var route = em.GetBuffer<RouteLane>(entity, true);
            result.route = new int[route.Length];
            for (int i = 0; i < route.Length; ++i) result.route[i] = route[i].LaneId;
        }
        if (em.HasComponent<LocalToWorld>(entity))
        {
            var pose = em.GetComponentData<LocalToWorld>(entity);
            SetProjection(pose.Position, pose.Forward);
        }
        else if (em.HasComponent<LocalTransform>(entity))
        {
            var pose = em.GetComponentData<LocalTransform>(entity);
            SetProjection(pose.Position, pose.Forward());
        }

        if (em.HasComponent<VehicleMotionLimit>(entity))
        {
            var limit = em.GetComponentData<VehicleMotionLimit>(entity);
            var trace = limit.Decision;
            result.hasDecision = trace.Evaluated;
            result.decisionTime = trace.SimulationTime;
            result.inputLane = trace.Evaluated ? trace.Input.LaneId : -1;
            result.inputRouteIndex = trace.Evaluated ? trace.Input.RouteIndex : -1;
            result.inputDistance = trace.Input.Distance;
            result.inputSpeed = trace.Input.Speed;
            result.inputRedStopTime = trace.Input.RedStopTime;
            result.targetSpeed = limit.TargetSpeed;
            result.advanceUnbounded = float.IsPositiveInfinity(limit.MaxAdvance);
            result.maxAdvance = result.advanceUnbounded ? 0f : limit.MaxAdvance;
            result.accelerationOverride = limit.AccelerationOverride;
            result.restriction = trace.Restriction.ToString();
            if (trace.Restriction != VehicleRestriction.None)
            {
                result.restrictionLane = trace.RestrictionLane;
                result.approachLane = trace.ApproachLane;
                result.blockerEntityIndex = trace.BlockerEntityIndex;
                result.blockerTripId = trace.BlockerTripId;
                result.rawClearance = trace.RawClearance;
            }
            result.leaderSpeed = trace.LeaderSpeed;
            result.effectiveBraking = trace.Braking;
            result.unconstrainedTargetSpeed = trace.UnconstrainedTargetSpeed;
            result.hasProposal = trace.HasProposal;
            result.proposedAdvance = trace.Proposal.Advance;
            result.proposedSpeed = trace.Proposal.Speed;
            result.advanceCapReached = trace.HasProposal && !result.advanceUnbounded &&
                (limit.MaxAdvance <= 0f || trace.Proposal.Advance >= limit.MaxAdvance);
        }
        if (result.parked) result.stopReason = "Parked";
        else if (result.stationary)
        {
            result.stopReason = result.tripStatus switch
            {
                nameof(TripStatus.Driving) when result.hasDecision && result.restriction != nameof(VehicleRestriction.None) &&
                    (result.advanceCapReached || result.targetSpeed <= 0f)
                    => result.restriction,
                nameof(TripStatus.Driving) when result.hasProposal => "MovementProposal",
                nameof(TripStatus.Driving) => "Unavailable",
                _ => result.tripStatus
            };
        }
        return result;

        void SetProjection(Vector3 position, Vector3 forward)
        {
            result.hasPose = true;
            result.position = position;
            result.forward = forward;
            // Camera coordinates are bottom-up. The PNG coordinates are top-down.
            Vector3 pixel = view.WorldToScreenPoint(position + 0.8f * Vector3.up);
            result.imageX = pixel.x * width / Screen.width;
            result.imageY = height - 1 - pixel.y * height / Screen.height;
            result.cameraDepth = pixel.z;
            result.inCameraFrame = pixel.z >= view.nearClipPlane && pixel.z <= view.farClipPlane &&
                view.pixelRect.Contains(new Vector2(pixel.x, pixel.y));
        }
    }

    static JunctionCapture ReadJunction(JunctionSignal signal)
    {
        var result = new JunctionCapture
        {
            roadIndex = signal.RoadIndex, phase = signal.Phase.ToString(), remaining = signal.Remaining,
            leftRemaining = signal.LeftRemaining, leftArms = signal.LeftArms, occupiedArms = signal.OccupiedArms,
            requestedArms = signal.RequestedArms, openArms = signal.OpenArms, protectedArms = signal.ProtectedArms,
            vehicleArms = signal.VehicleArms, rightOnRedTripId = signal.RightOnRedTripId, walkClearing = signal.WalkClearing,
            innerClear = signal.InnerClear, curbClear = signal.CurbClear, curbGap = signal.CurbGap,
            innerEntryClear = signal.InnerEntryClear, curbEntryClear = signal.CurbEntryClear,
            curbLongGap = signal.CurbLongGap, turnEntryClear = signal.TurnEntryClear,
            approaches = new ApproachCapture[4], grants = new GrantCapture[signal.GrantCount]
        };
        for (int i = 0; i < result.approaches.Length; ++i)
        {
            var side = (RoadDirection)i;
            result.approaches[i] = new ApproachCapture
            {
                side = side.ToString(), aspect = signal.Aspect(side).ToString(), protectedLeft = signal.ProtectedLeft(side),
                leftHold = signal.LeftHoldFor(side).ToString(),
                curbHold = signal.HoldFor(side, false).ToString(),
                innerHold = signal.HoldFor(side, true).ToString()
            };
        }
        for (int i = 0; i < result.grants.Length; ++i)
        {
            uint tripId = signal.GrantAt(i);
            result.grants[i] = new GrantCapture
            {
                tripId = tripId, waitingTurn = signal.IsWaitingTurn(tripId), entryCleared = signal.EntryCleared(tripId)
            };
        }
        return result;
    }

    [Serializable]
    sealed class DecisionCapture
    {
        public int schemaVersion = 1;
        public string captureId, capturedUtc, scene, screenshot = "screenshot.png";
        public int frame, width, height, selectedEntityIndex, selectedEntityVersion;
        public double gameTime;
        public float timeScale, fixedDeltaTime;
        public Vector3 cameraPosition;
        public Quaternion cameraRotation;
        public bool orthographic, hasTrafficSettings;
        public TrafficSettings trafficSettings;
        public CarCapture[] cars;
        public LaneCapture[] lanes = Array.Empty<LaneCapture>();
        public JunctionCapture[] junctions;
    }

    [Serializable]
    sealed class CarCapture
    {
        public int entityIndex, entityVersion;
        public uint tripId, blockerTripId;
        public string tripStatus = "Unavailable", restriction = "Unavailable", stopReason = "";
        public int startLane = -1, destinationLane = -1, laneId = -1, routeIndex = -1, laneChangeTarget = -1;
        public int inputLane = -1, inputRouteIndex = -1, restrictionLane = -1, approachLane = -1, blockerEntityIndex = -1;
        public bool viaLoop, stopAtCurb, parked, stationary, laneChangeActive, hasPose, inCameraFrame;
        public bool hasDecision, hasProposal, advanceUnbounded, advanceCapReached;
        public float parkingSeconds, distance, speed, redStopTime, length, width, laneChangeRemaining;
        public float imageX, imageY, cameraDepth;
        public double decisionTime;
        public float inputDistance, inputSpeed, inputRedStopTime, targetSpeed, maxAdvance, accelerationOverride;
        public float rawClearance, leaderSpeed, effectiveBraking, unconstrainedTargetSpeed, proposedAdvance, proposedSpeed;
        public Vector3 position, forward;
        public int[] route = Array.Empty<int>();
    }

    [Serializable]
    struct LaneCapture
    {
        public int laneId, roadIndex, speedLimitKph, directionKey;
        public string roadType, entrySide, exitSide;
        public Vector3 roadCenter;
        public float length;
    }

    [Serializable]
    struct JunctionCapture
    {
        public int roadIndex, leftArms, occupiedArms, requestedArms, openArms, protectedArms, vehicleArms;
        public int innerClear, curbClear, curbGap, innerEntryClear, curbEntryClear, curbLongGap, turnEntryClear;
        public uint rightOnRedTripId;
        public string phase;
        public bool walkClearing;
        public float remaining, leftRemaining;
        public ApproachCapture[] approaches;
        public GrantCapture[] grants;
    }

    [Serializable]
    struct ApproachCapture
    {
        public string side, aspect, leftHold, curbHold, innerHold;
        public bool protectedLeft;
    }

    [Serializable]
    struct GrantCapture
    {
        public uint tripId;
        public bool waitingTurn, entryCleared;
    }
}
