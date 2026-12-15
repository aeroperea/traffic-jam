using UnityEngine;

/// <summary>Optional travel demand for curbside buildings or boundary destinations.</summary>
[DisallowMultipleComponent, RequireComponent(typeof(RoadNetworkAuthoring))]
public sealed class ResidentAuthoring : MonoBehaviour
{
    [System.Serializable]
    public struct Place
    {
        [Tooltip("Choose a boundary tile, or an interior straight for a building pickup.")]
        public RoadAuthoring road;
        [Tooltip("Optional pickup and parking street when the building's own curb has restricted access. The door stays on the original sidewalk.")]
        public RoadAuthoring curbRoad;
        [Tooltip("Stable reference to the imported city building. Refresh through the Traffic menu after moving it.")]
        public string buildingId;
        public Vector3 buildingPosition;
        [Tooltip("Use House, Factory, Restaurant, GroceryStore or Stadium.")]
        public Destination.Type type;
    }

    [Min(1)] public int population = 24;
    [Min(0.1f)] public float needInterval = 3f;
    [Tooltip("Seconds spent completing each activity after arrival.")]
    [Min(0.1f)] public float activitySeconds = 1f;
    [Tooltip("Maximum direct walk in metres. Longer trips use a car between curbside bays.")]
    [Min(0)] public float maxWalkDistance = 90f;
    [Tooltip("Estimated wait in seconds for a car and a free parking space when planning a curbside trip.")]
    [Min(0)] public float pickupSeconds = 20f;
    [Tooltip("Include a home, workplace, food source and stadium. Each place needs its own road tile.")]
    public Place[] places = System.Array.Empty<Place>();
}
