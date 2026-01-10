using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.VisualScripting;
using UnityEditor.Experimental.GraphView;
using UnityEngine;

public enum RoadDirection {North, East, South, West}

class RoadAuthoring : MonoBehaviour
{
    // road types are not stored within the struct only on the baker to be used for the movepoint generation process
    public enum RoadType { Straight, Corner, Intersection}
    public RoadType roadType;

    public int speedLimit = 60;

    [SerializeField] MovePathAuthoring[] movePaths;

    public struct MovePathAuthoring
    {
        public Transform[] moveNodeTransforms;
        public RoadDirection directionTo;
        public RoadDirection directionFrom;
    } 

    // masking for NESW NESW to from byte encoding on baker

    class Baker : Baker<RoadAuthoring>
    {
        public override void Bake(RoadAuthoring authoring)
        {
            Entity entity = GetEntity(TransformUsageFlags.Dynamic);
            AddComponent(entity, new RoadMovementMeta
            {
               speedLimit = authoring.speedLimit,
            });

            foreach(MovePathAuthoring movePathAuth in authoring.movePaths)
            {
                NativeList<MoveNode> pathToAdd = new NativeList<MoveNode>();

                Transform[] moveNodeTransforms = movePathAuth.moveNodeTransforms;

                for(byte i = 0; i < moveNodeTransforms.Length; i++)
                {
                    Transform moveNodeT = moveNodeTransforms[i];

                    MoveNode mn = new MoveNode
                    {
                        position = new half3(moveNodeT.position),
                        orientation = new half3(moveNodeT.rotation.eulerAngles),
                        nextIndex = byte.MaxValue, //sentinel value says noting after it
                    };

                    pathToAdd.Add(mn);

                    if(i != 0)
                    {
                        MoveNode previousNode = pathToAdd[i - 1];
                        previousNode.nextIndex = i;
                        pathToAdd[i - 1] = previousNode;
                    }
                }
                
            }
        }
    }
}

public struct RoadPathNode : IComponentData
{
    public NativeHashMap<byte, MovePath> pathDictionary;
    public NativeArray<byte> roadConnections;
    // 0 = north 
    // 1 = east 
    // 2 = south 
    // 3 = west 
}

//each road contains several movepaths which are made up of nodes
// a move path describes a possible sequence of MoveNodes that a car must travel through when using the road
// a car picks a move path based on their entry point from the previous node and the destination
// it can also help to bake the sequences of move nodes that a car will travel through
public struct MovePath : IBufferElementData
{
    public NativeList<MoveNode> value;
}

//a point which the car moves towards
public struct MoveNode
{
    public half3 position;
    public half3 orientation;
    public byte nextIndex;
}

public struct RoadMovementMeta : IComponentData
{
    public int speedLimit;
}

public static class DirectionByteCodec
{
    public static byte ToMask(Direction d)
    {
        // n = 0 -> 1<<(3-0) = 8 (1000 north), E=1, S=2, W=3
        return (byte)(1 << (3 - (int)d));
    }

    public static byte Pack(Direction directionTo, Direction directionFrom)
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
        byte fromMask = (byte)((packed << 4) & 0x0F);

        
        if(!TryMaskToDirection(toMask, out directionTo))
        {
            return false;
        }
        else if(!TryMaskToDirection(fromMask, out directionFrom))
        {
            return false;
        }
        else
        {
            return true;
        }
        
    }

    private static bool TryMaskToDirection(byte mask, out RoadDirection d)
    {
        d = default;

        // must be exactly one bit set, and only within 0001..1000
        if (mask == 0 || (mask & (mask - 1)) != 0 || (mask & 0x0F) != mask)
            return false;

        switch (mask)
        {
            case 0x8: d = RoadDirection.North; return true;
            case 0x4: d = RoadDirection.East;  return true;
            case 0x2: d = RoadDirection.South; return true;
            case 0x1: d = RoadDirection.West;  return true;
            default: return false;
        }
    }
}