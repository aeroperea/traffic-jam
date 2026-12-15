using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Rendering;

/// <summary>Each signal owns only the stop lines on its own tile.</summary>
[BurstCompile]
[UpdateInGroup(typeof(SimulationSystemGroup))]
[UpdateAfter(typeof(FixedStepSimulationSystemGroup))]
public partial struct TrafficLightUpdaterSystem : ISystem
{
    [BurstCompile]
    public void OnCreate(ref SystemState state) => state.RequireForUpdate<SignalStopLine>();

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        state.Dependency = new PaintLines
        {
            Colors = SystemAPI.GetComponentLookup<URPMaterialPropertyBaseColor>()
        }.ScheduleParallel(state.Dependency);
    }

    [BurstCompile]
    partial struct PaintLines : IJobEntity
    {
        // BakeSignal enforces one writer per renderer, including duplicate authoring references.
        [NativeDisableParallelForRestriction] public ComponentLookup<URPMaterialPropertyBaseColor> Colors;

        void Execute(in JunctionSignal signal, in DynamicBuffer<SignalStopLine> lines)
        {
            foreach (var line in lines)
            {
                var aspect = line.NorthSouth ? signal.NorthSouth : signal.EastWest;
                float4 color = ColorFor(aspect);
                if (Colors.TryGetComponent(line.Renderer, out var current) && math.any(current.Value != color))
                    Colors[line.Renderer] = new URPMaterialPropertyBaseColor { Value = color };
            }
        }
    }

    static float4 ColorFor(LightState light) => light == LightState.Green ? new float4(0.01f, 1f, 0.28f, 1f)
        : light == LightState.Yellow ? new float4(1f, 0.6f, 0.01f, 1f) : new float4(1f, 0.025f, 0.035f, 1f);
}
