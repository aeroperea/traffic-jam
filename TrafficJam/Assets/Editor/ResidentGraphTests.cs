#if UNITY_INCLUDE_TESTS
using System;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;
using Object = UnityEngine.Object;

public class ResidentGraphTests
{
    ResidentAuthoring settings;
    readonly List<PlaceAccess> access = new();

    [SetUp]
    public void SetUp()
    {
        settings = new GameObject("Resident test network").AddComponent<ResidentAuthoring>();
        ResidentAuthoring.Place Place(int tile, Destination.Type type)
        {
            var road = new GameObject(type.ToString()).AddComponent<RoadAuthoring>();
            road.transform.SetParent(settings.transform);
            road.transform.position = Vector3.right * tile;
            return new ResidentAuthoring.Place { road = road, type = type };
        }
        settings.places = new[]
        {
            Place(1, Destination.Type.Factory), Place(0, Destination.Type.House),
            Place(3, Destination.Type.Stadium), Place(2, Destination.Type.Restaurant)
        };
    }

    [TearDown]
    public void TearDown() => Object.DestroyImmediate(settings.gameObject);

    static BlobAssetReference<RoadGraph> Roads(bool disconnected = false)
    {
        using var builder = new BlobBuilder(Allocator.Temp);
        ref var graph = ref builder.ConstructRoot<RoadGraph>();
        var tiles = new RoadTile[6];
        for (int i = 0; i < tiles.Length; ++i)
            tiles[i] = new RoadTile { Center = new float3(i, 0, 0), SpeedLimitKph = (ushort)(i == 4 ? 6 : 36) };
        var edges = new List<int>();
        RoadLane Lane(int tile, params int[] next)
        {
            int first = edges.Count;
            edges.AddRange(next);
            return new RoadLane
            {
                RoadIndex = tile, Length = 10, FirstSuccessor = first, SuccessorCount = (ushort)next.Length
            };
        }
        builder.Construct(ref graph.Roads, tiles);
        builder.Construct(ref graph.Lanes,
            disconnected ? Lane(0, 8, 9, 7) : Lane(0, 8, 9, 5, 7), Lane(0),
            Lane(1, 1, 5, 7), Lane(1), Lane(2, 1, 3, 7), Lane(2), Lane(3, 1, 3, 5), Lane(3),
            Lane(4, 3), Lane(5, 10), Lane(5, 3));
        builder.Construct(ref graph.Successors, edges.ToArray());
        builder.Construct(ref graph.Entrances, 0, 2, 4, 6);
        builder.Construct(ref graph.Exits, 1, 3, 5, 7);
        return builder.CreateBlobAssetReference<RoadGraph>(Allocator.Temp);
    }

    [TestCase(Destination.Type.Restaurant)]
    [TestCase(Destination.Type.GroceryStore)]
    public void PreservesPlaceOrderAndChargesFastestDirectedTrip(Destination.Type food)
    {
        settings.places[3].type = food;
        using var roads = Roads();
        using var domain = ResidentGraphBuilder.Build(ref roads.Value, settings, access, Allocator.Temp);
        ref var actions = ref domain.Value.Places;
        ref var travel = ref domain.Value.TravelSeconds;
        Assert.AreEqual(4, access.Count);
        Assert.AreEqual(24, domain.Value.NextActivity.Length);
        for (byte place = 0; place < access.Count; ++place)
        foreach (var funds in new[] { PersonFact.None, PersonFact.Paid })
        foreach (var need in new[] { PersonFact.Fed, PersonFact.Rested, PersonFact.Entertained })
        {
            Assert.IsTrue(GoapPlanner.TryNext(ref domain.Value, place, funds, need, out byte expected, out _));
            Assert.IsTrue(GoapPlanner.Choose(ref domain.Value, place, funds, need, out byte compiled));
            Assert.AreEqual(expected, compiled);
        }
        Assert.AreEqual(2, access[0].Entrance);
        Assert.AreEqual(3, access[0].Exit);
        Assert.AreEqual(PersonFact.Paid, actions[0].Adds);
        Assert.AreEqual(PersonFact.Rested, actions[1].Adds);
        Assert.AreEqual(PersonFact.Entertained, actions[2].Adds);
        Assert.AreEqual(PersonFact.Fed, actions[3].Adds);
        Assert.AreEqual(PersonFact.Paid, actions[3].Requires);
        Assert.AreEqual(PersonFact.Paid, actions[3].Removes);
        Assert.AreEqual(settings.activitySeconds, actions[3].Seconds);
        for (int i = 0; i < 4; ++i) Assert.AreEqual(0f, travel[i * 4 + i]);
        Assert.AreEqual(2f, travel[1]); // Factory to house travels lanes 2,1.
        Assert.AreEqual(4f, travel[4]); // House to factory uses 0,9,10,3 over the slower 0,8,3.
    }

    [Test]
    public void RejectsMissingDirectRoutesAndReusedBoundaryTiles()
    {
        using var roads = Roads(disconnected: true);
        var error = Assert.Throws<InvalidOperationException>(() =>
            ResidentGraphBuilder.Build(ref roads.Value, settings, access, Allocator.Temp));
        StringAssert.Contains("No legal route", error.Message);
        settings.places[1].road = settings.places[0].road;
        error = Assert.Throws<InvalidOperationException>(() =>
            ResidentGraphBuilder.Build(ref roads.Value, settings, access, Allocator.Temp));
        StringAssert.Contains("more than one destination", error.Message);
        Assert.IsEmpty(access);
    }
}
#endif
