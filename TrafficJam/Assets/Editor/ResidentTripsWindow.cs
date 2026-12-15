using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using UnityEditor;
using UnityEngine;

/// <summary>Play Mode inspector. Samples residents only while the window is open.</summary>
public sealed class ResidentTripsWindow : EditorWindow
{
    int selected = 1, count;
    int walking, driving, waiting;
    readonly Dictionary<Entity, uint> drivers = new();
    GUIStyle numberStyle;
    double nextRead;
    ResidentState person;
    string location, goal, activity;

    [MenuItem("Window/Traffic/Resident Trips")]
    public static void Open()
    {
        GetWindow<ResidentTripsWindow>("Resident Trips").minSize = new Vector2(340, 306);
    }

    void OnInspectorUpdate()
    {
        if (EditorApplication.timeSinceStartup < nextRead) return;
        nextRead = EditorApplication.timeSinceStartup + 0.25;
        var world = World.DefaultGameObjectInjectionWorld;
        count = Application.isPlaying && world != null && world.IsCreated ? Read(world.EntityManager) : 0;
        Repaint();
    }

    internal int Read(EntityManager em)
    {
        count = walking = driving = waiting = 0;
        drivers.Clear();
        using var networks = em.CreateEntityQuery(ComponentType.ReadOnly<PlaceAccess>());
        if (networks.CalculateEntityCount() != 1) return 0;
        using var residents = em.CreateEntityQuery(ComponentType.ReadOnly<ResidentState>(),
            ComponentType.ReadOnly<ResidentJourney>());
        using var people = residents.ToEntityArray(Allocator.Temp);
        if (people.Length == 0) return 0;
        selected = Mathf.Clamp(selected, 1, people.Length);
        Entity resident = people[selected - 1];
        using var trips = em.CreateEntityQuery(ComponentType.ReadOnly<VehicleRequester>(), ComponentType.ReadOnly<VehicleTrip>());
        using var cars = trips.ToEntityArray(Allocator.Temp);
        foreach (var car in cars)
        {
            var trip = em.GetComponentData<VehicleTrip>(car);
            if (trip.Status == TripStatus.Driving)
                drivers[em.GetComponentData<VehicleRequester>(car).Value] = trip.Id;
        }

        using var journeys = residents.ToComponentDataArray<ResidentJourney>(Allocator.Temp);
        for (int i = 0; i < people.Length; ++i)
        {
            var status = journeys[i].Status;
            if (status == JourneyStatus.Idle || status == JourneyStatus.Arrived) continue;
            if (status == JourneyStatus.InTransit && drivers.ContainsKey(people[i])) ++driving;
            else if (OnFoot(status))
            {
                var walk = WalkState(em, people[i]);
                if (walk == WalkStatus.Walking) ++walking;
                else if (walk != WalkStatus.Arrived || status == JourneyStatus.ToCar) ++waiting;
            }
            else ++waiting;
        }

        var access = em.GetBuffer<PlaceAccess>(networks.GetSingletonEntity(), true);
        string Name(byte id) => id < access.Length ? $"{ObjectNames.NicifyVariableName(access[id].Kind.ToString())} {id + 1}" : "Unknown";
        person = em.GetComponentData<ResidentState>(resident);
        var journey = journeys[selected - 1];
        goal = person.Goal switch
        {
            PersonFact.Fed => "Eat", PersonFact.Rested => "Rest",
            PersonFact.Entertained => "Have fun", _ => "No urgent need"
        };
        location = Name(person.Place);
        if (journey.Status != JourneyStatus.Idle)
            location += "   →   " + Name(journey.To);
        activity = journey.Status switch
        {
            JourneyStatus.Requested => "Preparing to leave",
            JourneyStatus.InTransit => drivers.TryGetValue(resident, out uint id) ? $"Driving   ·   trip {id}" : "Waiting for a car",
            JourneyStatus.Arrived => "Arrived",
            JourneyStatus.Failed => "Trip failed   ·   waiting to retry",
            JourneyStatus.Idle => person.ActivityLeft > 0 ? $"Visiting   ·   {person.ActivityLeft:0.0} s left" : "At destination",
            _ => WalkActivity(journey.Status, WalkState(em, resident))
        };
        count = people.Length;
        return count;
    }

    static bool OnFoot(JourneyStatus status) =>
        status == JourneyStatus.ToCar || status == JourneyStatus.FromCar || status == JourneyStatus.Walking;

    static WalkStatus WalkState(EntityManager em, Entity person) => em.HasComponent<WalkRequest>(person)
        ? em.GetComponentData<WalkRequest>(person).Status : WalkStatus.Idle;

    static string WalkActivity(JourneyStatus journey, WalkStatus walk) => walk switch
    {
        WalkStatus.Walking when journey == JourneyStatus.ToCar => "Walking to the car",
        WalkStatus.Walking when journey == JourneyStatus.FromCar => "Walking from the car",
        WalkStatus.Walking => "Walking to the destination",
        WalkStatus.Queued => "Waiting for space on the sidewalk",
        WalkStatus.Arrived => journey == JourneyStatus.ToCar ? "Waiting at the curb" : "Arrived on foot",
        WalkStatus.Failed => "Walk failed   ·   waiting to retry",
        _ => "Planning a walk"
    };

    void OnGUI()
    {
        using var padding = new EditorGUILayout.VerticalScope(EditorStyles.inspectorDefaultMargins);
        EditorGUILayout.Space(8);
        if (count == 0)
        {
            EditorGUILayout.HelpBox("Enter Play Mode in the city scene with Resident Authoring enabled.", MessageType.Info);
            return;
        }

        numberStyle ??= new GUIStyle(EditorStyles.boldLabel) { alignment = TextAnchor.MiddleCenter, fontSize = 15 };
        var row = EditorGUILayout.GetControlRect(false, 36);
        row.width *= 0.25f;
        Metric(row, "At place", count - walking - driving - waiting);
        row.x += row.width;
        Metric(row, "Waiting", waiting);
        row.x += row.width;
        Metric(row, "Walking", walking);
        row.x += row.width;
        Metric(row, "Driving", driving);
        EditorGUILayout.Space(8);
        int index = EditorGUILayout.IntSlider($"Resident (1–{count})", selected, 1, count);
        if (index != selected)
        {
            selected = index;
            nextRead = 0;
        }
        EditorGUILayout.Space(8);
        EditorGUILayout.LabelField(location, EditorStyles.boldLabel);
        EditorGUILayout.LabelField(activity);
        EditorGUILayout.Space(6);
        EditorGUILayout.LabelField("Goal", goal);
        EditorGUILayout.LabelField("Meal funds", (person.Facts & PersonFact.Paid) != 0 ? "Available" : "None");
        EditorGUILayout.Space(8);
        Need("Hunger", person.Hunger);
        Need("Fatigue", person.Fatigue);
        Need("Boredom", person.Boredom);
        EditorGUILayout.LabelField("A need becomes urgent at 100.", EditorStyles.miniLabel);
    }

    void Metric(Rect rect, string name, int value)
    {
        rect.height = 20;
        GUI.Label(rect, value.ToString(), numberStyle);
        rect.y += rect.height;
        rect.height = 16;
        GUI.Label(rect, name, EditorStyles.centeredGreyMiniLabel);
    }

    static void Need(string name, byte value) =>
        EditorGUI.ProgressBar(EditorGUILayout.GetControlRect(false, 20), value / 255f, $"{name}   {value}");
}
