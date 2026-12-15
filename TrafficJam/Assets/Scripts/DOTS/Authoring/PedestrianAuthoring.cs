using Unity.Entities;
using UnityEngine;

/// <summary>Optional pedestrian population for standard 20 m road tiles.</summary>
[DisallowMultipleComponent, RequireComponent(typeof(RoadNetworkAuthoring))]
public sealed class PedestrianAuthoring : MonoBehaviour
{
    [Tooltip("Upright capsule with its pivot at the centre. Foot height is relative to road level.")]
    public GameObject capsulePrefab;
    [Min(0.1f)] public float pivotHeight = 1.05f;
    [Min(0.5f)] public float speed = 1.6f;
    [Range(1, 2)] public int walkersPerPath = 2;
}

public struct PedestrianPopulation : IComponentData
{
    public Entity Prefab;
    public float Speed;
}

public struct PedestrianStart : IBufferElementData
{
    public int Segment;
}
