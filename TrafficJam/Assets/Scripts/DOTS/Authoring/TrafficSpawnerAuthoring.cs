using Unity.Entities;
using UnityEngine;

[DisallowMultipleComponent, RequireComponent(typeof(RoadNetworkAuthoring))]
public sealed class TrafficSpawnerAuthoring : MonoBehaviour
{
    public CarAuthoring[] carPrefabs;
    [Min(1)] public int maxVehicles = 14;
    [Tooltip("Start with traffic across empty straight lanes and refill toward this many active vehicles. Leave room below Max Vehicles for pickups and entrances. Zero disables interior departures.")]
    [Min(0)] public int distributedTarget;
    [Tooltip("Allow ambient trips to park along two-way 20 metre streets. Building bays and network boundaries stay reserved.")]
    public bool localParking;
    [Min(0.05f)] public float spawnInterval = 1.25f;
    [Tooltip("Send the first and every Nth vehicle on the loop approach around the block. Zero disables loop trips.")]
    [Min(0)] public int loopEvery;

    [Header("Vehicle dynamics (metres and seconds)")]
    [Min(0.1f)] public float cruiseSpeed = 10f;
    [Min(0.1f)] public float acceleration = 3.5f;
    [Min(0.1f)] public float braking = 6f;
    [Min(0.1f)] public float vehicleLength = 5.5f;
    [Min(0.1f)] public float minGap = 2.5f;

    [Header("Signal timing (seconds)")]
    [Min(1f)] public float greenSeconds = 7f;
    [Min(0.1f)] public float yellowSeconds = 2f;
    [Min(0.1f)] public float clearanceSeconds = 1f;
    [Tooltip("WALK starts with the parallel green. After this many seconds only people already crossing can finish. Set to the green duration for full-green admission.")]
    [Min(0.1f)] public float walkSeconds = 2f;
    public bool allowRightOnRed = true;

    public static string FleetError(in DynamicBuffer<TrafficPrefab> fleet, ResidentAuthoring.Place[] places)
    {
        if (places != null)
            foreach (var place in places)
            {
                if (string.IsNullOrEmpty(place.buildingId)) continue;
                foreach (var model in fleet)
                    if (CurbParking.ScaleFor(model) > 0f) return null;
                return "Curbside trips require a compact car. Add a passenger prefab with a MeshFilter " +
                       "that fits a 2.15 m wide, 5 m long bay at 65% scale or larger to Car Prefabs.";
            }
        return fleet.Length == 0 ? "Traffic spawning requires at least one car prefab." : null;
    }

    sealed class SpawnerBaker : Baker<TrafficSpawnerAuthoring>
    {
        public override void Bake(TrafficSpawnerAuthoring authoring)
        {
            if (!IsActiveAndEnabled()) return;
            var owner = GetEntity(TransformUsageFlags.None);
            var prefabs = AddBuffer<TrafficPrefab>(owner);
            float maxLength = authoring.vehicleLength;
            if (authoring.carPrefabs != null)
                foreach (var car in authoring.carPrefabs)
                {
                    if (DependsOn(car) == null) continue;
                    var filter = GetComponent<MeshFilter>(car);
                    var mesh = filter ? DependsOn(filter.sharedMesh) : null;
                    float length = CarAuthoring.LengthOf(mesh);
                    if (length <= 0f) length = authoring.vehicleLength;
                    maxLength = Mathf.Max(maxLength, length);
                    prefabs.Add(new TrafficPrefab
                    {
                        Value = GetEntity(car, TransformUsageFlags.Dynamic),
                        Length = length,
                        Width = CarAuthoring.WidthOf(mesh)
                    });
                }

            var residents = GetComponent<ResidentAuthoring>();
            var error = FleetError(prefabs, residents && IsActiveAndEnabled(residents) ? residents.places : null);
            if (error != null)
            {
                Debug.LogError(error, authoring);
                return;
            }

            AddComponent(owner, new TrafficDemand());
            AddComponent(owner, new TrafficSettings
            {
                MaxVehicles = authoring.maxVehicles,
                DistributedTarget = Mathf.Clamp(authoring.distributedTarget, 0, authoring.maxVehicles),
                LoopEvery = authoring.loopEvery,
                SpawnInterval = authoring.spawnInterval,
                CruiseSpeed = authoring.cruiseSpeed,
                Acceleration = authoring.acceleration,
                Braking = authoring.braking,
                VehicleLength = maxLength,
                MinGap = authoring.minGap,
                GreenSeconds = authoring.greenSeconds,
                YellowSeconds = authoring.yellowSeconds,
                ClearanceSeconds = authoring.clearanceSeconds,
                WalkSeconds = authoring.walkSeconds,
                AllowRightOnRed = authoring.allowRightOnRed
            });
        }
    }
}
