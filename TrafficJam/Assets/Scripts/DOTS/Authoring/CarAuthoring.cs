using Unity.Entities;
using UnityEngine;

// The spawner reads the referenced prefab's mesh before its own baker runs.
[assembly: RegisterUnityEngineComponentType(typeof(MeshFilter))]

public sealed class CarAuthoring : MonoBehaviour
{
    // The pivot can be offset from the mesh centre. Enclose both bumpers.
    public static float LengthOf(Mesh mesh)
    {
        if (!mesh) return 0;
        var bounds = mesh.bounds;
        return 2f * (Mathf.Abs(bounds.center.z) + bounds.extents.z);
    }

    public static float WidthOf(Mesh mesh)
    {
        if (!mesh) return 0;
        var bounds = mesh.bounds;
        return 2f * (Mathf.Abs(bounds.center.x) + bounds.extents.x);
    }

    sealed class CarBaker : Baker<CarAuthoring>
    {
        public override void Bake(CarAuthoring authoring)
        {
            var entity = GetEntity(TransformUsageFlags.Dynamic);
            var filter = GetComponent<MeshFilter>();
            var mesh = filter ? DependsOn(filter.sharedMesh) : null;
            AddComponent<Car>(entity);
            AddComponent(entity, new VehicleSize
            {
                Length = LengthOf(mesh),
                Width = WidthOf(mesh)
            });
            AddComponent<VehicleState>(entity);
            // The spawner adds lane-change state only on networks with lateral links.
            AddComponent<VehicleTrip>(entity);
            AddComponent<VehicleMotionLimit>(entity);
            AddComponent<VehicleMotion>(entity);
            AddComponent<NeedsVehicleRoute>(entity);
            AddBuffer<RouteLane>(entity);
        }
    }
}
