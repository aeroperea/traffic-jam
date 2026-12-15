using Unity.Entities;
using UnityEngine;

/// <summary>Per-junction authoring read by the network baker in sorted road order.</summary>
[DisallowMultipleComponent, RequireComponent(typeof(RoadAuthoring))]
public sealed class IntersectionAuthoring : MonoBehaviour
{
    [Tooltip("Seconds into the first north-south green when this junction starts.")]
    [Min(0)] public float startOffsetSeconds;
    [Tooltip("Stop lines with a URP Base Color override. Local forward points along the incoming lane.")]
    public GameObject[] stopLines;
}

[InternalBufferCapacity(4)]
public struct SignalStopLine : IBufferElementData
{
    public Entity Renderer;
    public bool NorthSouth;
}
