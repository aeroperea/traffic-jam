// RoadAuthoring.cs
using System;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;

public enum RoadDirection { North, East, South, West }

public class RoadAuthoring : MonoBehaviour
{
    public enum RoadType : byte { Straight, Corner, Intersection }

    [Serializable]
    public struct MovePathAuthoring
    {
        public string pathName;

        public Transform[] moveNodeTransforms;
        // Local boundary sides. Travelling along local +Z means South -> North.
        public RoadDirection directionTo;
        public RoadDirection directionFrom;

        public bool useCustomColor;
        public Color gizmoColor;
    }

    public RoadType roadType = RoadType.Straight;
    public int speedLimit = 60;
    [Tooltip("Close all vehicle lanes heading in this world direction on a straight tile. Sidewalks stay open.")]
    public RoadAxis closedDirection;

    [SerializeField] private MovePathAuthoring[] movePaths;
    public MovePathAuthoring[] Paths => movePaths;

    [SerializeField] public float appendSpacing = 5f;

    [SerializeField] private bool drawGizmos = true;
    [SerializeField] private bool drawGizmosOnlyWhenSelected = true;
    [SerializeField] private float gizmoNodeSphereRadius = 0.25f;
    [SerializeField] private float gizmoForwardTickLength = 0.75f;
    [SerializeField] private float gizmoAlpha = 0.6f;
    [SerializeField] private Mesh gizmoArrowMesh;
    [SerializeField] private float gizmoArrowMeshScale = 0.35f;

    private void OnDrawGizmos()
    {
        if (!drawGizmosOnlyWhenSelected)
            DrawPathGizmos();
    }

    private void OnDrawGizmosSelected()
    {
        if (drawGizmosOnlyWhenSelected)
            DrawPathGizmos();
    }

    private void DrawPathGizmos()
    {
        if (!drawGizmos || movePaths == null)
            return;

        for (int p = 0; p < movePaths.Length; p++)
        {
            MovePathAuthoring path = movePaths[p];
            Transform[] arr = path.moveNodeTransforms;

            if (arr == null || arr.Length == 0)
                continue;

            Color c = path.useCustomColor ? path.gizmoColor : ColorFromIndex(p);
            c.a = gizmoAlpha;

            Transform prev = null;
            for (int i = 0; i < arr.Length; i++)
            {
                Transform t = arr[i];
                if (t == null)
                    continue;

                Gizmos.color = c;
                Gizmos.DrawSphere(t.position, gizmoNodeSphereRadius);

                Vector3 fwdEnd = t.position + t.forward * gizmoForwardTickLength;
                Gizmos.DrawLine(t.position, fwdEnd);

                if (gizmoArrowMesh != null)
                {
                    Gizmos.DrawMesh(
                        gizmoArrowMesh,
                        t.position,
                        t.rotation,
                        Vector3.one * gizmoArrowMeshScale
                    );
                }

                if (prev != null)
                    Gizmos.DrawLine(prev.position, t.position);

                prev = t;
            }
        }
    }

    public static Color ColorFromIndex(int index)
    {
        float h = Mathf.Repeat(index * 0.61803398875f, 1f);
        return Color.HSVToRGB(h, 0.8f, 0.95f);
    }

    private static half3 ToHalf3(Vector3 v)
    {
        return new half3((half)v.x, (half)v.y, (half)v.z);
    }

    public class Baker : Baker<RoadAuthoring>
    {
        public override void Bake(RoadAuthoring authoring)
        {
            // The network baker owns all of its children's geometry. Keep the
            // original per-road buffers available for standalone authoring.
            if (GetComponentInParent<RoadNetworkAuthoring>() != null)
                return;

            Entity entity = GetEntity(TransformUsageFlags.Dynamic);

            AddComponent(entity, new RoadMovementMeta
            {
                speedLimit = authoring.speedLimit,
                roadType = authoring.roadType
            });

            DynamicBuffer<MoveNode> nodes = AddBuffer<MoveNode>(entity);
            DynamicBuffer<MovePath> paths = AddBuffer<MovePath>(entity);

            if (authoring.movePaths == null)
                return;

            for (int p = 0; p < authoring.movePaths.Length; p++)
            {
                MovePathAuthoring path = authoring.movePaths[p];
                Transform[] arr = path.moveNodeTransforms;

                if (arr == null || arr.Length == 0)
                    continue;

                int validCount = 0;
                for (int i = 0; i < arr.Length; i++)
                    if (arr[i] != null) validCount++;

                if (validCount == 0)
                    continue;

                if (nodes.Length > (ushort.MaxValue - validCount))
                {
                    Debug.LogError($"road '{authoring.name}' has too many move nodes for ushort indices.", authoring);
                    return;
                }

                ushort startIndex = (ushort)nodes.Length;
                ushort localIndex = 0;

                bool hasPrev = false;
                ushort prevGlobal = 0;

                for (int i = 0; i < arr.Length; i++)
                {
                    Transform t = arr[i];
                    if (t == null)
                        continue;

                    GetComponent<Transform>(t);
                    ushort globalIndex = (ushort)(startIndex + localIndex);

                    nodes.Add(new MoveNode
                    {
                        position = ToHalf3(t.position),
                        orientation = ToHalf3(t.rotation.eulerAngles),
                        nextIndex = ushort.MaxValue
                    });

                    if (hasPrev)
                    {
                        MoveNode prevNode = nodes[prevGlobal];
                        prevNode.nextIndex = globalIndex;
                        nodes[prevGlobal] = prevNode;
                    }

                    hasPrev = true;
                    prevGlobal = globalIndex;
                    localIndex++;
                }

                byte key = DirectionByteCodec.Pack(path.directionTo, path.directionFrom);

                paths.Add(new MovePath
                {
                    key = key,
                    startIndex = startIndex,
                    length = localIndex
                });
            }
        }
    }
}

public struct RoadMovementMeta : IComponentData
{
    public int speedLimit;
    public RoadAuthoring.RoadType roadType;
}

public struct MovePath : IBufferElementData
{
    public byte key;
    public ushort startIndex;
    public ushort length;
}

public struct MoveNode : IBufferElementData
{
    public half3 position;
    public half3 orientation;
    public ushort nextIndex;
}

public static class DirectionByteCodec
{
    public static byte ToMask(RoadDirection d)
    {
        return (byte)(1 << (3 - (int)d));
    }

    public static byte Pack(RoadDirection directionTo, RoadDirection directionFrom)
    {
        byte toMask = ToMask(directionTo);
        byte fromMask = ToMask(directionFrom);
        return (byte)(toMask | (fromMask << 4));
    }

    public static bool TryUnpack(byte packed, out RoadDirection directionTo, out RoadDirection directionFrom)
    {
        directionTo = default;
        directionFrom = default;

        byte toMask = (byte)(packed & 0x0F);
        byte fromMask = (byte)((packed >> 4) & 0x0F);

        if (!TryMaskToDirection(toMask, out directionTo))
            return false;

        if (!TryMaskToDirection(fromMask, out directionFrom))
            return false;

        return true;
    }

    private static bool TryMaskToDirection(byte mask, out RoadDirection d)
    {
        d = default;

        if (mask == 0 || (mask & (mask - 1)) != 0 || (mask & 0x0F) != mask)
            return false;

        switch (mask)
        {
            case 0x8: d = RoadDirection.North; return true;
            case 0x4: d = RoadDirection.East; return true;
            case 0x2: d = RoadDirection.South; return true;
            case 0x1: d = RoadDirection.West; return true;
            default: return false;
        }
    }
}
