using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

/// <summary>Populate once when the SubScene loads. No GameObjects are instantiated at runtime.</summary>
[BurstCompile]
[UpdateInGroup(typeof(TrafficSimulationGroup), OrderFirst = true)]
public partial struct PedestrianPopulationSystem : ISystem
{
    // Leave independent pedestrians alone when a demo population reloads.
    public struct DemoWalker : IComponentData { }
    EntityQuery walkers;

    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        walkers = SystemAPI.QueryBuilder().WithAll<DemoWalker>().Build();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        bool loaded = SystemAPI.HasSingleton<PedestrianNetwork>();
        if (loaded && !SystemAPI.HasSingleton<PedestrianPopulation>()) return;
        if (!walkers.IsEmptyIgnoreFilter) state.EntityManager.DestroyEntity(walkers);
        if (!loaded) return;
        // A city with a GOAP domain uses these seeds as trip origins. Keep
        // the circuit-only provider available for standalone road scenes.
        if (SystemAPI.HasSingleton<CityPopulation>())
        {
            SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>()
                .CreateCommandBuffer(state.WorldUnmanaged)
                .RemoveComponent<PedestrianPopulation>(SystemAPI.GetSingletonEntity<PedestrianPopulation>());
            return;
        }
        state.Dependency = new Populate
        {
            Commands = SystemAPI.GetSingleton<EndFixedStepSimulationEntityCommandBufferSystem.Singleton>()
                .CreateCommandBuffer(state.WorldUnmanaged)
        }.Schedule(state.Dependency);
    }

    [BurstCompile]
    partial struct Populate : IJobEntity
    {
        public EntityCommandBuffer Commands;

        void Execute(Entity owner, in PedestrianNetwork network, in PedestrianPopulation population,
            in DynamicBuffer<PedestrianStart> starts)
        {
            var random = Random.CreateFromIndex(1701);
            for (int i = 0; i < starts.Length; ++i)
            {
                int node = starts[i].Segment;
                var segment = network.Graph.Value.Segments[node];
                float t = random.NextFloat(0.08f, 0.96f);
                Entity walker = Commands.Instantiate(population.Prefab);
                Commands.AddComponent<DemoWalker>(walker);
                Commands.AddComponent(walker, new PedestrianState
                {
                    Node = node,
                    Speed = population.Speed * random.NextFloat(0.94f, 1.08f),
                    Distance = t * segment.Length
                });
                Commands.SetComponent(walker, LocalTransform.FromPositionRotation(
                    math.lerp(segment.Start, segment.End, t),
                    quaternion.LookRotationSafe(segment.End - segment.Start, math.up())));
            }
            Commands.RemoveComponent<PedestrianStart>(owner);
            Commands.RemoveComponent<PedestrianPopulation>(owner);
        }
    }
}
