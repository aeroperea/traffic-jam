using Unity.Collections;
using Unity.Entities;
using Unity.Transforms;
using UnityEngine;
using UI = UnityEngine.UI;

// Screen-space presentation only. Picking runs on a click, without physics
// bodies, per-agent GameObjects, or a query in the simulation's fixed step.
public sealed partial class TrafficViewControls
{
    World selectedWorld;
    Entity selected, resident, network, walkNetwork, signalEntity;
    int signalRoad = -1;
    bool isCar;
    float refreshAt;
    RectTransform inspector, marker, needs;
    UI.Text subject, activity, detail, goal, steps;
    readonly RectTransform[] needBars = new RectTransform[3];
    readonly UI.Text[] needValues = new UI.Text[3];

    bool OverHud(Vector2 point) =>
        RectTransformUtility.RectangleContainsScreenPoint(toolbar, point) ||
        (IsFlying && RectTransformUtility.RectangleContainsScreenPoint(hint, point)) ||
        (inspector && inspector.gameObject.activeSelf && RectTransformUtility.RectangleContainsScreenPoint(inspector, point));

    public void CloseInspector()
    {
        selectedWorld = null;
        signalRoad = -1;
        signalEntity = Entity.Null;
        selected = resident = network = walkNetwork = Entity.Null;
        if (inspector) inspector.gameObject.SetActive(false);
        if (marker) marker.gameObject.SetActive(false);
    }

    public bool InspectAt(Vector2 point)
    {
        if (!view || !hud || !isActiveAndEnabled || OverHud(point) || !view.pixelRect.Contains(point)) return false;
        CloseInspector();
        var world = World.DefaultGameObjectInjectionWorld;
        if (world == null || !world.IsCreated) return false;
        var em = world.EntityManager;
        var ray = view.ScreenPointToRay(point);
        // Respect solid scenery where the scene supplies a physics surface.
        float wall = IsFlying && Physics.Raycast(ray, out var hit, view.farClipPlane,
            Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore) ? hit.distance : view.farClipPlane;
        float depth = wall;
        float miss = float.PositiveInfinity;
        using (var cars = em.CreateEntityQuery(ComponentType.ReadOnly<VehicleSize>(), ComponentType.ReadOnly<LocalTransform>()))
        {
            using var entities = cars.ToEntityArray(Allocator.Temp);
            using var poses = cars.ToComponentDataArray<LocalTransform>(Allocator.Temp);
            using var sizes = cars.ToComponentDataArray<VehicleSize>(Allocator.Temp);
            for (int i = 0; i < entities.Length; ++i)
            {
                var size = sizes[i];
                if (size.Length <= 0 || size.Width <= 0) continue;
                Consider(entities[i], poses[i], new Vector3(size.Width, 1.65f, size.Length), true);
            }
        }
        using (var walkers = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianState>(), ComponentType.ReadOnly<LocalTransform>()))
        {
            using var entities = walkers.ToEntityArray(Allocator.Temp);
            using var poses = walkers.ToComponentDataArray<LocalTransform>(Allocator.Temp);
            for (int i = 0; i < entities.Length; ++i)
                Consider(entities[i], poses[i], new Vector3(0.72f, 1.9f, 0.72f), false);
        }
        if (selected == Entity.Null) return false;
        selectedWorld = world;
        if (isCar && em.HasComponent<CityDriver>(selected))
            resident = em.GetComponentData<CityDriver>(selected).Person;
        else if (isCar && em.HasComponent<VehicleRequester>(selected))
            resident = em.GetComponentData<VehicleRequester>(selected).Value;
        else if (!isCar && em.HasComponent<WalkPassenger>(selected))
            resident = em.GetComponentData<WalkPassenger>(selected).Resident;
        using var city = em.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
        if (city.CalculateEntityCount() == 1) network = city.GetSingletonEntity();
        using var walks = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianNetwork>());
        if (walks.CalculateEntityCount() == 1) walkNetwork = walks.GetSingletonEntity();
        if (!inspector) BuildInspector();
        bool right = point.x < Screen.width * 0.5f;
        inspector.anchorMin = inspector.anchorMax = inspector.pivot = new Vector2(right ? 1 : 0, 1);
        inspector.anchoredPosition = new Vector2(right ? -20 : 20, hint.anchoredPosition.y - hint.rect.height - 14);
        inspector.gameObject.SetActive(true);
        refreshAt = 0;
        RefreshSelection();
        return true;

        void Consider(Entity id, LocalTransform pose, Vector3 size, bool vehicle)
        {
            Vector3 centre = pose.Position;
            if (vehicle) centre.y += size.y * 0.5f;
            var inverse = Quaternion.Inverse(pose.Rotation);
            var local = new Ray(inverse * (ray.origin - centre), inverse * ray.direction);
            if (new Bounds(Vector3.zero, size).IntersectRay(local, out float distance))
            {
                if (distance < 0 || distance >= depth) return;
                depth = distance;
            }
            else
            {
                // Prefer an exact silhouette hit. On a zoomed-out map a
                // walker can be only a pixel wide, so also accept nearby taps.
                if (depth < wall || Vector3.Dot(centre - ray.origin, ray.direction) >= wall) return;
                Vector3 pixel = view.WorldToScreenPoint(centre);
                if (pixel.z < view.nearClipPlane || pixel.z > view.farClipPlane) return;
                float error = ((Vector2)pixel - point).sqrMagnitude;
                if (error > 36 || error >= miss) return;
                miss = error;
            }
            isCar = vehicle;
            selected = id;
        }
    }

    void LateUpdate() => RefreshSelection();

    public void RefreshSelection()
    {
        if (selectedWorld == null) return;
        if (!selectedWorld.IsCreated || selectedWorld != World.DefaultGameObjectInjectionWorld)
        {
            CloseInspector();
            return;
        }
        var em = selectedWorld.EntityManager;
        bool visible = em.Exists(selected) && em.HasComponent<LocalTransform>(selected);
        bool visitor = em.Exists(resident) && em.HasComponent<CityVisitor>(resident);
        bool linked = visitor || (em.Exists(resident) && em.HasComponent<ResidentState>(resident) &&
            em.HasComponent<ResidentJourney>(resident));
        if (!visible && !linked)
        {
            CloseInspector();
            return;
        }
        bool show = false;
        if (visible)
        {
            Vector3 p = em.GetComponentData<LocalTransform>(selected).Position;
            var point = view.WorldToViewportPoint(p + Vector3.up * (isCar ? 1.8f : 1.1f));
            show = point.z > 0 && point.x >= 0 && point.x <= 1 && point.y >= 0 && point.y <= 1;
            if (show) marker.anchorMin = marker.anchorMax = (Vector2)point;
        }
        if (marker.gameObject.activeSelf != show) marker.gameObject.SetActive(show);
        if (Time.unscaledTime < refreshAt) return;
        refreshAt = Time.unscaledTime + 0.25f;
        bool parked = visible && em.HasComponent<ParkedVehicle>(selected);
        string kind = parked ? "Parked car" : isCar ? "Car" : "Pedestrian";
        subject.text = visible ? $"{kind}  #{selected.Index}" : $"{(visitor ? "Visitor" : "Resident")}  #{resident.Index}";
        if (parked)
        {
            activity.text = "Parked at the curb";
            detail.text = "Trip complete";
        }
        else if (visible && isCar && em.HasComponent<VehicleTrip>(selected) &&
            em.HasComponent<VehicleState>(selected) && em.HasBuffer<RouteLane>(selected))
            ShowCar(em);
        else if (visible && !isCar && em.HasComponent<PedestrianState>(selected))
            ShowWalker(em);
        else
        {
            activity.text = "Trip complete";
            detail.text = "";
        }

        bool plan = linked && em.Exists(network) && em.HasComponent<ResidentNetwork>(network) &&
            em.HasBuffer<PlaceAccess>(network) && em.GetComponentData<ResidentNetwork>(network).Domain.IsCreated;
        needs.gameObject.SetActive(plan);
        inspector.SetSizeWithCurrentAnchors(RectTransform.Axis.Vertical, plan ? 354 : 224);
        if (plan) ShowPlan(em, visible && !parked, visitor);
        else
        {
            goal.text = "GOAP PLAN";
            steps.text = parked ? "No driver in this vehicle." : linked ? "Resident data unavailable." :
                "Ambient traffic. No resident plan.";
        }
    }

    void ShowCar(EntityManager em)
    {
        var trip = em.GetComponentData<VehicleTrip>(selected);
        var state = em.GetComponentData<VehicleState>(selected);
        string signalInfo = "";
        string action = trip.Status switch
        {
            TripStatus.Pending => "Finding a route",
            TripStatus.Unreachable => "Route unavailable",
            TripStatus.Arrived => "Arriving",
            _ => state.Speed < 0.1f ? "Waiting in traffic" : "Driving"
        };
        if (state.RedStopTime > 0) action = "Waiting to turn right on red";
        else if (em.HasComponent<VehicleLaneChange>(selected) && em.GetComponentData<VehicleLaneChange>(selected).Active)
            action = "Changing lanes";
        else if (trip.Status == TripStatus.Driving && em.Exists(network) && em.HasComponent<RoadNetwork>(network))
        {
            var blob = em.GetComponentData<RoadNetwork>(network).Graph;
            var route = em.GetBuffer<RouteLane>(selected, true);
            if (blob.IsCreated && (uint)state.LaneId < blob.Value.Lanes.Length)
            {
                ref var graph = ref blob.Value;
                var lane = graph.Lanes[state.LaneId];
                bool inside = graph.Roads[lane.RoadIndex].Type == RoadAuthoring.RoadType.Intersection;
                if (!inside && (uint)(state.RouteIndex + 1) < route.Length && lane.Length - state.Distance < 12f &&
                    (uint)route[state.RouteIndex + 1].LaneId < graph.Lanes.Length)
                    lane = graph.Lanes[route[state.RouteIndex + 1].LaneId];
                if (graph.Roads[lane.RoadIndex].Type == RoadAuthoring.RoadType.Intersection &&
                    DirectionByteCodec.TryUnpack(lane.DirectionKey, out var to, out var from))
                {
                    int turn = ((int)to - (int)from + 4) % 4;
                    string movement = turn == 1 ? "left turn" : turn == 3 ? "right turn" : "straight";
                    action = state.Speed < 0.1f ? (inside ? "Yielding" : "Waiting") + "  /  " + movement :
                        inside ? (turn == 1 ? "Turning left" : turn == 3 ? "Turning right" : "Crossing intersection") :
                        "Approaching  /  " + movement;
                    if (TrySignal(em, lane.RoadIndex, out var signal))
                    {
                        var aspect = signal.Aspect(from);
                        signalInfo = turn == 1 && signal.ProtectedLeft(from) ?
                            "    /    Protected left" : $"    /    {aspect}";
                        if (signal.IsWaitingTurn(trip.Id))
                            action = (signal.ProtectedArms & (1 << (int)to)) != 0 ?
                                "Yielding at the crosswalk" : "Waiting for a turning gap";
                        else if (!inside && !signal.HasGrant(trip.Id) && state.Speed < 0.1f)
                        {
                            if (aspect == LightState.Red) action = "Stopped at red";
                            else if (aspect == LightState.Green &&
                                graph.Lanes[state.LaneId].Length - state.Distance < 4f)
                            {
                                var reason = turn == 1 ? signal.LeftHoldFor(from) :
                                    signal.HoldFor(from, state.LaneId > graph.OtherLane(state.LaneId));
                                if (reason == ThroughHold.None && signal.GrantCount == JunctionSignal.MaxGrants)
                                    reason = ThroughHold.Capacity;
                                action = reason switch
                                {
                                    ThroughHold.Crossing => "Yielding at the crosswalk",
                                    ThroughHold.RedTurn => "Letting a right turn clear",
                                    ThroughHold.PreviousTurn => "Waiting for the turn ahead",
                                    ThroughHold.Capacity => "Intersection at capacity",
                                    ThroughHold.SharedQueue => "Waiting in the shared lane",
                                    ThroughHold.OpposingLeft => "Letting a left turn clear",
                                    ThroughHold.CrossTraffic => "Waiting for cross traffic",
                                    ThroughHold.MergeGap or ThroughHold.AdjacentMerge or
                                        ThroughHold.FollowingMerge => "Waiting for a merge gap",
                                    ThroughHold.ExitSpace or ThroughHold.BeyondExit or
                                        ThroughHold.FarBumper => "Waiting for exit space",
                                    _ => action
                                };
                            }
                        }
                    }
                }
            }
        }
        activity.text = action;
        detail.text = $"{state.Speed * 3.6f:0} km/h{signalInfo}    /    Lane {state.LaneId} to {trip.DestinationLane}";
    }

    bool TrySignal(EntityManager em, int road, out JunctionSignal signal)
    {
        // Resolve only when the selected vehicle reaches a new junction.
        if (road != signalRoad)
        {
            signalRoad = road;
            signalEntity = Entity.Null;
            using var query = em.CreateEntityQuery(ComponentType.ReadOnly<JunctionSignal>());
            using var lights = query.ToEntityArray(Allocator.Temp);
            foreach (var light in lights)
                if (em.GetComponentData<JunctionSignal>(light).RoadIndex == road)
                {
                    signalEntity = light;
                    break;
                }
        }
        signal = default;
        if (!em.Exists(signalEntity) || !em.HasComponent<JunctionSignal>(signalEntity)) return false;
        signal = em.GetComponentData<JunctionSignal>(signalEntity);
        return signal.RoadIndex == road;
    }

    void ShowWalker(EntityManager em)
    {
        var walker = em.GetComponentData<PedestrianState>(selected);
        bool atCurb = false;
        if (!walker.Crossing && em.Exists(walkNetwork) && em.HasComponent<PedestrianNetwork>(walkNetwork))
        {
            var paths = em.GetComponentData<PedestrianNetwork>(walkNetwork).Graph;
            atCurb = paths.IsCreated && (uint)walker.Node < paths.Value.Segments.Length &&
                paths.Value.Segments[walker.Node].RoadIndex >= 0;
        }
        activity.text = walker.Arrived ? "Arriving" : walker.Crossing ? "Crossing the street" :
            atCurb ? "Waiting for WALK" : "Walking";
        detail.text = $"Footpath {walker.Node}";
    }

    void ShowPlan(EntityManager em, bool onLeg, bool visitor)
    {
        var visit = visitor ? em.GetComponentData<CityVisitor>(resident) : default;
        var person = visitor ? visit.Person : em.GetComponentData<ResidentState>(resident);
        var leg = visitor ? visit.Journey : em.GetComponentData<ResidentJourney>(resident);
        var policy = em.GetComponentData<ResidentNetwork>(network).Domain;
        ref var domain = ref policy.Value;
        var places = em.GetBuffer<PlaceAccess>(network, true);
        string Place(byte id)
        {
            if (id >= places.Length) return "Unknown";
            string name = places[id].Kind switch
            {
                Destination.Type.GroceryStore => "Grocery",
                Destination.Type.Auto_Service => "Auto service",
                Destination.Type.GasStation => "Gas station",
                var kind => kind.ToString()
            };
            return $"{name} {id + 1}";
        }

        if (!onLeg)
        {
            activity.text = leg.Status switch
            {
                JourneyStatus.ToCar => "Walking to the car",
                JourneyStatus.Walking => "Walking to destination",
                JourneyStatus.FromCar => "Walking from parking",
                JourneyStatus.InTransit => "Travelling by car",
                JourneyStatus.Requested => "Preparing to leave",
                JourneyStatus.Arrived => "Arriving",
                JourneyStatus.Failed => "Waiting to replan",
                _ => person.ActivityLeft > 0f && person.Place < domain.Places.Length ?
                    $"{ActionName(domain.Places[person.Place].Adds)}  /  {person.ActivityLeft:0.0}s left" : "Between activities"
            };
            detail.text = leg.Status == JourneyStatus.Idle ? Place(person.Place) :
                visitor ? $"Heading to {Place(leg.To)}" : $"{Place(leg.From)} to {Place(leg.To)}";
        }
        else if (!isCar && leg.Status == JourneyStatus.ToCar) detail.text = "Heading to the car";
        else if (!isCar && leg.Status == JourneyStatus.FromCar) detail.text = "Last walk from parking";
        string aim = person.Goal switch
        {
            PersonFact.Fed => "Eat", PersonFact.Rested => "Rest",
            PersonFact.Entertained => "Have fun", _ => "No urgent need"
        };
        goal.text = $"GOAP PLAN    /    {aim}";
        SetNeed(0, person.Hunger);
        SetNeed(1, person.Fatigue);
        SetNeed(2, person.Boredom);

        // The journey is authoritative, including a replanned first stop.
        // Only preview the suffix using the same policy as ResidentState.
        byte next = leg.Status == JourneyStatus.Idle ? person.Place : leg.To;
        if (person.Goal == PersonFact.None || next >= domain.Places.Length ||
            leg.Status == JourneyStatus.Failed || (leg.Status == JourneyStatus.Idle && person.ActivityLeft <= 0f))
        {
            steps.text = person.Goal == PersonFact.None ? $"Finished at {Place(person.Place)}" : "Waiting to replan";
            return;
        }
        var action = domain.Places[next];
        if (visitor && visit.OutsideExit >= 0)
        {
            string purpose = action.Adds switch
            {
                PersonFact.Fed => "Eat outside town", PersonFact.Paid => "Work, then buy a meal",
                PersonFact.Rested => "Rest at home", _ => "Visit a stadium out of town"
            };
            steps.text = $"1    Leave via exit {visit.OutsideExit}\n2    {purpose}";
            return;
        }
        string plan = $"1    {ActionName(action.Adds)} at {Place(next)}";
        var facts = ((person.Facts & ~action.Removes) | action.Adds) & PersonFact.Paid;
        if ((action.Adds & person.Goal) == 0 &&
            GoapPlanner.Choose(ref domain, next, facts, person.Goal, out byte after))
            plan += $"\n2    {ActionName(domain.Places[after].Adds)} at {Place(after)}";
        steps.text = plan;
    }

    static string ActionName(PersonFact fact) => fact switch
    {
        PersonFact.Paid => "Work", PersonFact.Fed => "Eat", PersonFact.Rested => "Rest",
        PersonFact.Entertained => "Have fun", _ => "Visit"
    };

    void SetNeed(int index, byte value)
    {
        needValues[index].text = value.ToString();
        needBars[index].sizeDelta = new Vector2(185f * value / byte.MaxValue, 8);
        needBars[index].GetComponent<UI.Image>().color = value >= 100 ? Amber : Mint;
    }

    void BuildInspector()
    {
        marker = Rect(hud.transform, "Selected", 0, 0, 18, 18);
        marker.pivot = new Vector2(0.5f, -0.5f);
        marker.gameObject.AddComponent<Canvas>();
        Image(marker, Slate, false, 9);
        Image(Rect(marker, "Dot", 3, 3, 12, 12), Mint, false, 6);
        Image(Rect(marker, "Pointer", 6, 13, 6, 6), Mint, false).rectTransform.localRotation =
            Quaternion.Euler(0f, 0f, 45f);
        inspector = Panel((RectTransform)toolbar.parent, "Inspector", 152, 354);
        inspector.sizeDelta = new Vector2(368, 354);
        var box = Rect(inspector, "Close", 302, 14, 50, 38);
        var close = box.gameObject.AddComponent<UI.Button>();
        Style(close, Image(box, Surface, true, 9));
        close.onClick.AddListener(CloseInspector);
        Label(box, "Label", "X", 0, 0, 50, 38, 17, White);
        subject = Row("Subject", 14, 34, 23, White, 270);
        activity = Row("Activity", 56, 29, 20, Mint);
        detail = Row("Detail", 86, 24, 16, Muted);
        Image(Rect(inspector, "Divider", 20, 124, 328, 2), Surface, false);
        goal = Row("Goal", 137, 25, 16, Amber);
        steps = Row("Steps", 168, 52, 18, White);
        steps.alignment = TextAnchor.UpperLeft;
        needs = Rect(inspector, "Needs", 0, 227, 368, 122);
        Image(Rect(needs, "Divider", 20, 0, 328, 2), Surface, false);
        string[] names = { "Hunger", "Fatigue", "Boredom" };
        for (int i = 0; i < names.Length; ++i)
        {
            int top = 12 + i * 33;
            Label(needs, names[i], names[i], 20, top, 90, 28, 16, Muted).alignment = TextAnchor.MiddleLeft;
            Image(Rect(needs, "Track", 116, top + 10, 185, 8), Surface, false, 4);
            var fill = Rect(needs, "Fill", 116, top + 10, 0, 8);
            Image(fill, Mint, false, 4);
            // Needs accumulate to 255. The tick marks the planning threshold (100).
            Image(Rect(needs, "Threshold", 189, top + 7, 2, 14), White, false);
            needBars[i] = fill;
            needValues[i] = Label(needs, "Value", "", 304, top, 44, 28, 16, White);
            needValues[i].alignment = TextAnchor.MiddleRight;
        }

        UI.Text Row(string title, int top, int height, int size, Color color, int width = 328)
        {
            var row = Label(inspector, title, "", 20, top, width, height, size, color);
            row.alignment = TextAnchor.MiddleLeft;
            return row;
        }
    }
}
