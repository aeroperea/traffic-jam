using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Entities;
using UnityEngine;

[DisallowMultipleComponent]
public sealed class RoadNetworkAuthoring : MonoBehaviour
{
    [Tooltip("Maximum 3D separation in metres between an exit and a compatible entrance.")]
    [Min(0.001f)] public float connectionTolerance = 0.05f;

    [Tooltip("Fan out into a dedicated centre left-turn pocket on eligible two-way city approaches.")]
    public bool turnPockets;

    [Tooltip("Use the 30 m city layout with two continuous lanes each way and a shared centre strip for left turns. Includes turn pockets.")]
    public bool fiveLane;

    [Header("Optional clockwise demo circuit")]
    [Tooltip("A straight immediately before the first right turn. The baker traces the block and finds its feeder roads.")]
    public RoadAuthoring loopStart;
    public RoadDirection loopDirection = RoadDirection.East;

    // Keep the scene and benchmark on the same lane-to-bay mapping. Unavailable
    // lanes retain Entity.Null, so a trip can look up its destination directly.
    public static AmbientBay[] BuildAmbientBays(ref RoadGraph roads, List<PlaceAccess> places, Func<Entity> createBay)
    {
        var reserved = new HashSet<int>();
        for (int i = 0; i < roads.Entrances.Length; ++i) reserved.Add(roads.Entrances[i]);
        for (int i = 0; i < roads.Exits.Length; ++i) reserved.Add(roads.Exits[i]);
        foreach (var place in places)
        {
            reserved.Add(place.Entrance);
            reserved.Add(place.Exit);
        }
        var bays = new AmbientBay[roads.Lanes.Length];
        for (int i = 0; i < roads.Roads.Length; ++i)
        {
            var tile = roads.Roads[i];
            if (tile.Type != RoadAuthoring.RoadType.Straight || !HasTwoCurbLanes(ref roads, tile)) continue;
            var a = roads.Lanes[tile.FirstLane];
            var b = roads.Lanes[tile.FirstLane + 1];
            float length = roads.FiveLane ? 30f : 20f;
            if (Mathf.Abs(a.Length - length) > 0.1f || Mathf.Abs(b.Length - length) > 0.1f ||
                !DirectionByteCodec.TryUnpack(a.DirectionKey, out var to, out var from) ||
                !DirectionByteCodec.TryUnpack(b.DirectionKey, out var back, out var opposite) ||
                to != opposite || from != back || ((int)to + 2) % 4 != (int)from) continue;
            for (int id = tile.FirstLane; id < tile.FirstLane + 2; ++id)
                if (!tile.Closed(roads.Lanes[id]) && !reserved.Contains(id))
                    bays[id] = new AmbientBay { Value = createBay() };
        }
        return bays;
    }

    // The two original curb lanes stay first. Turn-only branches never get
    // their own doors, parking bays or pickups.
    public static bool HasTwoCurbLanes(ref RoadGraph graph, RoadTile tile)
    {
        if (graph.FiveLane) return tile.LaneCount >= 4;
        if (tile.LaneCount < 2) return false;
        for (int i = 2; i < tile.LaneCount; ++i)
            if (!graph.IsPocket(tile.FirstLane + i)) return false;
        return true;
    }

    sealed class NetworkBaker : Baker<RoadNetworkAuthoring>
    {
        public override void Bake(RoadNetworkAuthoring network)
        {
            if (!IsActiveAndEnabled()) return;

            var roads = new List<RoadAuthoring>();
            var junctions = new Dictionary<Vector3, RoadAuthoring>();
            foreach (var road in GetComponentsInChildren<RoadAuthoring>())
            {
                if (GetComponentInParent<RoadNetworkAuthoring>(road) != network || !IsActiveAndEnabled(road))
                    continue;

                // Baker transform access tracks the entire parent hierarchy, including
                // intermediate containers and node references outside the road.
                var pose = GetComponent<Transform>(road);
                if (road.roadType == RoadAuthoring.RoadType.Intersection)
                    junctions[pose.position] = road;
                if (road.Paths != null)
                    foreach (var path in road.Paths)
                        if (path.moveNodeTransforms != null)
                            foreach (var node in path.moveNodeTransforms)
                                DependsOn(node);
                roads.Add(road);
            }

            BlobAssetReference<RoadGraph> graph;
            try
            {
                graph = RoadGraphBuilder.Build(roads, network.connectionTolerance, Allocator.Persistent, network);
            }
            catch (InvalidOperationException error)
            {
                Debug.LogError($"Road network '{network.name}' could not bake. {error.Message}", network);
                return;
            }

            AddBlobAsset(ref graph, out _);
            AddComponent(GetEntity(TransformUsageFlags.None), new RoadNetwork { Graph = graph });
            var pedestrians = GetComponent<PedestrianAuthoring>();
            BlobAssetReference<PedestrianGraph> paths = default;
            int walkStarts = 0;
            if (pedestrians && IsActiveAndEnabled(pedestrians))
                paths = BakePedestrians(pedestrians, ref graph.Value, out walkStarts);
            var residents = GetComponent<ResidentAuthoring>();
            var places = new List<PlaceAccess>();
            bool planned = residents && IsActiveAndEnabled(residents) &&
                BakeResidents(residents, ref graph.Value, paths, pedestrians ? pedestrians.speed : 1.6f, places);
            var spawner = GetComponent<TrafficSpawnerAuthoring>();
            if (planned && spawner && IsActiveAndEnabled(spawner) && paths.IsCreated && walkStarts > 0)
            {
                // A zero distributed target selects entrance-only traffic.
                int drives = spawner.distributedTarget > 0 ?
                    Mathf.Min(spawner.distributedTarget, spawner.maxVehicles) : spawner.maxVehicles;
                var owner = GetEntity(TransformUsageFlags.None);
                AddComponent(owner, new TrafficVolume { Requested = drives });
                AddComponent(owner, new CityPopulation
                {
                    WalkStarts = walkStarts, WalkTarget = CityPopulation.DefaultWalkIns,
                    MaxWalkDistance = residents.maxWalkDistance
                });
            }
            if (spawner && IsActiveAndEnabled(spawner) && spawner.localParking)
            {
                var bays = BuildAmbientBays(ref graph.Value, places, () =>
                {
                    var bay = CreateAdditionalEntity(TransformUsageFlags.None);
                    AddComponent(bay, new ParkingBay());
                    return bay;
                });
                AddBuffer<AmbientBay>(GetEntity(TransformUsageFlags.None)).CopyFrom(bays);
            }
            var signalRenderers = new HashSet<Entity>();
            for (int i = 0; i < graph.Value.Roads.Length; ++i)
            {
                var tile = graph.Value.Roads[i];
                if (tile.Type != RoadAuthoring.RoadType.Intersection) continue;
                BakeSignal(i, junctions[(Vector3)tile.Center], signalRenderers);
            }
        }

        bool BakeResidents(ResidentAuthoring options, ref RoadGraph roads, BlobAssetReference<PedestrianGraph> paths,
            float speed, List<PlaceAccess> places)
        {
            if (options.places != null)
                foreach (var place in options.places)
                {
                    if (DependsOn(place.road)) GetComponent<Transform>(place.road);
                    if (DependsOn(place.curbRoad)) GetComponent<Transform>(place.curbRoad);
                }

            BlobAssetReference<PersonDomain> domain;
            try
            {
                domain = ResidentGraphBuilder.Build(ref roads, options, places, Allocator.Persistent, paths, speed);
            }
            catch (InvalidOperationException error)
            {
                Debug.LogError($"Resident destinations on '{options.name}' could not bake. {error.Message}", options);
                return false;
            }

            var network = GetEntity(TransformUsageFlags.None);
            AddBlobAsset(ref domain, out _);
            if (paths.IsCreated)
            {
                BlobAssetReference<WalkRoutes> routes;
                try { routes = ResidentGraphBuilder.BakeWalks(paths, places, Allocator.Persistent); }
                catch (InvalidOperationException error)
                {
                    Debug.LogError($"Resident sidewalk access on '{options.name}' could not bake. {error.Message}", options);
                    return false;
                }
                AddBlobAsset(ref routes, out _);
                AddComponent(network, new WalkRouteCache { Routes = routes });
            }
            AddComponent(network, new ResidentNetwork { Domain = domain, NeedInterval = options.needInterval });
            var access = AddBuffer<PlaceAccess>(network);
            var gates = AddBuffer<DepartureGate>(network);
            for (int i = 0; i < roads.Entrances.Length; ++i) gates.Add(default);
            for (int p = 0; p < places.Count; ++p)
            {
                var place = places[p];
                Entity queue = CreateAdditionalEntity(TransformUsageFlags.None,
                    entityName: $"{options.places[p].type} {p + 1}");
                AddBuffer<VehicleOrder>(queue);
                place.Queue = queue;
                access.Add(place);
                if (place.Curbside)
                {
                    AddComponent(queue, new ParkingBay());
                    gates.Add(new DepartureGate { Queue = queue, Lane = place.Entrance });
                    continue;
                }
                for (int i = 0; i < roads.Entrances.Length; ++i)
                    if (roads.Entrances[i] == place.Entrance)
                        gates[i] = new DepartureGate { Queue = queue };
            }

            // Scene-owned entities stream in and out together with their domain and queues.
            using var people = new NativeArray<Entity>(options.population, Allocator.Temp);
            CreateAdditionalEntities(people, TransformUsageFlags.None);
            for (int i = 0; i < people.Length; ++i)
            {
                AddComponent(people[i], ResidentState.Create(i, places.Count));
                AddComponent(people[i], new ResidentJourney());
                AddComponent(people[i], new WalkRequest());
            }
            return true;
        }

        BlobAssetReference<PedestrianGraph> BakePedestrians(PedestrianAuthoring options, ref RoadGraph roads, out int count)
        {
            count = 0;
            if (!DependsOn(options.capsulePrefab))
            {
                Debug.LogError("Assign a pedestrian capsule prefab to the road network.", options);
                return default;
            }
            var starts = new List<int>();
            var paths = PedestrianGraphBuilder.Build(ref roads, options.pivotHeight, options.walkersPerPath,
                starts, Allocator.Persistent);
            AddBlobAsset(ref paths, out _);
            var owner = GetEntity(TransformUsageFlags.None);
            var population = new PedestrianPopulation
            {
                Prefab = GetEntity(options.capsulePrefab, TransformUsageFlags.Dynamic),
                Speed = Mathf.Max(0.5f, options.speed)
            };
            AddComponent(owner, new PedestrianNetwork { Graph = paths, Prefab = population.Prefab, Speed = population.Speed });
            AddComponent(owner, population);
            var seeds = AddBuffer<PedestrianStart>(owner);
            count = starts.Count;
            foreach (int index in starts) seeds.Add(new PedestrianStart { Segment = index });
            return paths;
        }

        void BakeSignal(int roadIndex, RoadAuthoring road, HashSet<Entity> signalRenderers)
        {
            // A signal still controls the junction when its visual markers are absent.
            var view = GetComponent<IntersectionAuthoring>(road);
            var entity = CreateAdditionalEntity(TransformUsageFlags.None);
            AddComponent(entity, new JunctionSignal
            {
                RoadIndex = roadIndex,
                StartOffsetSeconds = view ? view.startOffsetSeconds : 0
            });
            if (!view || !IsActiveAndEnabled(view) || view.stopLines == null) return;
            var lines = AddBuffer<SignalStopLine>(entity);
            foreach (var line in view.stopLines)
            {
                if (!line) continue;
                var renderer = GetEntity(line, TransformUsageFlags.Renderable);
                if (!signalRenderers.Add(renderer))
                {
                    Debug.LogError($"Stop line '{line.name}' must belong to exactly one signal.", view);
                    continue;
                }
                var forward = GetComponent<Transform>(line).forward;
                lines.Add(new SignalStopLine
                {
                    Renderer = renderer,
                    NorthSouth = Mathf.Abs(forward.z) > Mathf.Abs(forward.x)
                });
            }
        }
    }
}
