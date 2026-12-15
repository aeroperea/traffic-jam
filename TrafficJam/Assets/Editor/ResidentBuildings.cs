using UnityEditor;
using UnityEngine;

/// <summary>Keep cross-scene identifiers in authoring data only. Baking uses the position snapshot.</summary>
[CustomPropertyDrawer(typeof(ResidentAuthoring.Place))]
public sealed class ResidentBuildings : PropertyDrawer
{
    const string RefreshMenu = "Tools/Traffic/Refresh Building Connections";
    static float Line => EditorGUIUtility.singleLineHeight + EditorGUIUtility.standardVerticalSpacing;

    public override float GetPropertyHeight(SerializedProperty property, GUIContent label) => 4 * Line;

    public override void OnGUI(Rect rect, SerializedProperty property, GUIContent label)
    {
        using var group = new EditorGUI.PropertyScope(rect, label, property);
        rect.height = EditorGUIUtility.singleLineHeight;
        EditorGUI.PropertyField(rect, property.FindPropertyRelative("type"), label);
        rect.y += Line;
        EditorGUI.PropertyField(rect, property.FindPropertyRelative("road"));
        rect.y += Line;
        EditorGUI.PropertyField(rect, property.FindPropertyRelative("curbRoad"));
        rect.y += Line;
        var id = property.FindPropertyRelative("buildingId");
        var current = Find(id.stringValue);
        bool missing = !current && !string.IsNullOrEmpty(id.stringValue);
        if (missing) rect.width -= 52;
        EditorGUI.BeginChangeCheck();
        var building = (GameObject)EditorGUI.ObjectField(rect, missing ? "Building (unloaded)" : "Building",
            current, typeof(GameObject), true);
        bool changed = EditorGUI.EndChangeCheck();
        if (missing && GUI.Button(new Rect(rect.xMax + 2, rect.y, 50, rect.height), "Clear"))
            changed = true;
        if (!changed) return;
        if (building && (!building.scene.IsValid() || string.IsNullOrEmpty(building.scene.path)))
        {
            Debug.LogWarning("Choose a building in a saved scene.", building);
            return;
        }
        id.stringValue = building ? GlobalObjectId.GetGlobalObjectIdSlow(building).ToString() : "";
        property.FindPropertyRelative("buildingPosition").vector3Value = building ? building.transform.position : default;
    }

    internal static GameObject Find(string id) =>
        !string.IsNullOrEmpty(id) && GlobalObjectId.TryParse(id, out var key)
            ? GlobalObjectId.GlobalObjectIdentifierToObjectSlow(key) as GameObject : null;

    [MenuItem(RefreshMenu, true)]
    static bool CanRefresh() => !EditorApplication.isPlayingOrWillChangePlaymode;

    [MenuItem(RefreshMenu)]
    static void Refresh()
    {
        int resolved = 0, changed = 0, missing = 0;
        foreach (var network in Object.FindObjectsByType<ResidentAuthoring>())
        {
            bool dirty = false;
            for (int i = 0; i < network.places.Length; ++i)
            {
                ref var place = ref network.places[i];
                if (string.IsNullOrEmpty(place.buildingId)) continue;
                var building = Find(place.buildingId);
                if (!building)
                {
                    ++missing;
                    Debug.LogWarning($"Open the building scene or relink {place.type} {i + 1}. Kept the last position.", network);
                    continue;
                }
                ++resolved;
                if (place.buildingPosition == building.transform.position) continue;
                if (!dirty) Undo.RecordObject(network, "Refresh building positions");
                place.buildingPosition = building.transform.position;
                dirty = true;
                ++changed;
            }
            if (dirty && PrefabUtility.IsPartOfPrefabInstance(network))
                PrefabUtility.RecordPrefabInstancePropertyModifications(network);
        }
        Debug.Log(resolved + missing == 0
            ? "Open Traffic Roads for editing and select a building for each curbside destination."
            : $"Resolved {resolved} buildings, updated {changed} positions, {missing} unresolved.");
    }
}
