// RoadAuthoringEditor.cs (put this in an Editor/ folder)
#if UNITY_EDITOR
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEditorInternal;
using UnityEngine;

[CustomEditor(typeof(RoadAuthoring))]
public class RoadAuthoringEditor : Editor
{
    private enum MirrorAxis { X, Y, Z }

    // anchor: serialized-props
    private SerializedProperty roadTypeProp;
    private SerializedProperty speedLimitProp;
    private SerializedProperty appendSpacingProp;
    private SerializedProperty movePathsProp;

    private SerializedProperty drawGizmosProp;
    private SerializedProperty drawGizmosOnlyWhenSelectedProp;
    private SerializedProperty gizmoNodeSphereRadiusProp;
    private SerializedProperty gizmoForwardTickLengthProp;
    private SerializedProperty gizmoAlphaProp;
    private SerializedProperty gizmoArrowMeshProp;
    private SerializedProperty gizmoArrowMeshScaleProp;

    private ReorderableList pathsList;
    private ReorderableList nodesList;

    private int activePathIndex = 0;

    private readonly List<int> selectedNode = new List<int>();
    private readonly List<int> moveTargetChoice = new List<int>();

    // anchor: ui-state
    private string pathSearch = "";
    private bool showAdvanced = false;
    private bool showVisual = true;
    private bool showSceneTools = true;
    private int appendCount = 1;

    // anchor: scene-tools-state
    private bool sceneToolsEnabled = true;
    private bool sceneDrawAllPaths = false;
    private bool sceneClickableNodes = true;
    private bool sceneLabels = true;

    private const string PrefKeySceneEnabled = "RoadAuthoringEditor.SceneEnabled";
    private const string PrefKeySceneAll = "RoadAuthoringEditor.SceneAllPaths";
    private const string PrefKeySceneClick = "RoadAuthoringEditor.SceneClickableNodes";
    private const string PrefKeySceneLabels = "RoadAuthoringEditor.SceneLabels";

    private GUIStyle headerStyle;
    private GUIStyle smallMutedStyle;
    private GUIStyle bigButtonStyle;
    private GUIStyle miniButtonStyle;

    private void OnEnable()
    {
        roadTypeProp = serializedObject.FindProperty("roadType");
        speedLimitProp = serializedObject.FindProperty("speedLimit");
        appendSpacingProp = serializedObject.FindProperty("appendSpacing");
        movePathsProp = serializedObject.FindProperty("movePaths");

        drawGizmosProp = serializedObject.FindProperty("drawGizmos");
        drawGizmosOnlyWhenSelectedProp = serializedObject.FindProperty("drawGizmosOnlyWhenSelected");
        gizmoNodeSphereRadiusProp = serializedObject.FindProperty("gizmoNodeSphereRadius");
        gizmoForwardTickLengthProp = serializedObject.FindProperty("gizmoForwardTickLength");
        gizmoAlphaProp = serializedObject.FindProperty("gizmoAlpha");
        gizmoArrowMeshProp = serializedObject.FindProperty("gizmoArrowMesh");
        gizmoArrowMeshScaleProp = serializedObject.FindProperty("gizmoArrowMeshScale");

        int pathCount = (movePathsProp != null) ? movePathsProp.arraySize : 0;
        EnsureStateSize(pathCount);

        activePathIndex = Mathf.Clamp(activePathIndex, 0, Mathf.Max(0, pathCount - 1));

        sceneToolsEnabled = EditorPrefs.GetBool(PrefKeySceneEnabled, true);
        sceneDrawAllPaths = EditorPrefs.GetBool(PrefKeySceneAll, false);
        sceneClickableNodes = EditorPrefs.GetBool(PrefKeySceneClick, true);
        sceneLabels = EditorPrefs.GetBool(PrefKeySceneLabels, true);

        BuildPathsList();

        if (pathsList != null)
            pathsList.index = activePathIndex;

        RebuildNodesList();
    }

    private void OnDisable()
    {
        EditorPrefs.SetBool(PrefKeySceneEnabled, sceneToolsEnabled);
        EditorPrefs.SetBool(PrefKeySceneAll, sceneDrawAllPaths);
        EditorPrefs.SetBool(PrefKeySceneClick, sceneClickableNodes);
        EditorPrefs.SetBool(PrefKeySceneLabels, sceneLabels);
    }

    public override void OnInspectorGUI()
    {
        EnsureStyles();

        RoadAuthoring road = (RoadAuthoring)target;

        serializedObject.Update();
        EnsureStateSize(movePathsProp.arraySize);

        DrawTopSection();

        EditorGUILayout.Space(10);
        EditorGUILayout.BeginHorizontal();

        DrawLeftPathPane(road);

        EditorGUILayout.Space(10);

        DrawRightSelectedPane(road);

        EditorGUILayout.EndHorizontal();

        serializedObject.ApplyModifiedProperties();
    }

    // anchor: top-section
    private void DrawTopSection()
    {
        EditorGUILayout.LabelField("road", EditorStyles.boldLabel);
        EditorGUILayout.PropertyField(roadTypeProp, new GUIContent("road type"));
        EditorGUILayout.PropertyField(speedLimitProp, new GUIContent("speed limit"));
        EditorGUILayout.PropertyField(appendSpacingProp, new GUIContent("append spacing"));
    }

    // anchor: left-pane
    private void DrawLeftPathPane(RoadAuthoring road)
    {
        EditorGUILayout.BeginVertical(GUILayout.MinWidth(290), GUILayout.MaxWidth(380));

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.LabelField("paths", headerStyle);
        GUILayout.FlexibleSpace();

        if (GUILayout.Button("add", miniButtonStyle, GUILayout.Width(54), GUILayout.Height(20)))
        {
            AddNewPath(road);
            activePathIndex = Mathf.Clamp(movePathsProp.arraySize - 1, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            if (pathsList != null) pathsList.index = activePathIndex;
            RebuildNodesList();
        }

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(2);

        EditorGUILayout.BeginHorizontal();
        pathSearch = EditorGUILayout.TextField(pathSearch);
        if (GUILayout.Button("x", GUILayout.Width(22)))
            pathSearch = "";
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.LabelField("tip: search dims non-matches (reorder stays stable).", smallMutedStyle);

        EditorGUILayout.Space(4);

        if (pathsList != null)
            pathsList.DoLayoutList();

        EditorGUILayout.EndVertical();
    }

    // anchor: right-pane
    private void DrawRightSelectedPane(RoadAuthoring road)
    {
        EditorGUILayout.BeginVertical(GUILayout.MinWidth(460));

        if (movePathsProp.arraySize == 0)
        {
            EditorGUILayout.HelpBox("no paths yet. click 'add'.", MessageType.Info);
            EditorGUILayout.EndVertical();
            return;
        }

        activePathIndex = Mathf.Clamp(activePathIndex, 0, movePathsProp.arraySize - 1);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(activePathIndex);

        SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
        SerializedProperty fromProp = pathProp.FindPropertyRelative("directionFrom");
        SerializedProperty toProp = pathProp.FindPropertyRelative("directionTo");
        SerializedProperty useColorProp = pathProp.FindPropertyRelative("useCustomColor");
        SerializedProperty colorProp = pathProp.FindPropertyRelative("gizmoColor");
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

        Color previewColor = useColorProp.boolValue ? colorProp.colorValue : RoadAuthoring.ColorFromIndex(activePathIndex);

        DrawSelectedHeader(road, nameProp, fromProp, toProp, previewColor);
        EditorGUILayout.Space(6);

        DrawSelectedPathSettings(nameProp, fromProp, toProp, useColorProp, colorProp, previewColor);

        EditorGUILayout.Space(8);

        DrawNodeActions(road, nodesProp, nameProp.stringValue);

        EditorGUILayout.Space(6);

        DrawNodesList(nodesProp);

        EditorGUILayout.Space(10);

        DrawAdvancedSection(road, nodesProp);

        EditorGUILayout.EndVertical();
    }

    private void DrawSelectedHeader(RoadAuthoring road, SerializedProperty nameProp, SerializedProperty fromProp, SerializedProperty toProp, Color previewColor)
    {
        Rect r = EditorGUILayout.GetControlRect(false, 28);

        EditorGUI.DrawRect(new Rect(r.x, r.y, 6, r.height), previewColor);

        string title = string.IsNullOrEmpty(nameProp.stringValue) ? $"path {activePathIndex}" : nameProp.stringValue;
        string dir = $"{(RoadDirection)fromProp.enumValueIndex} -> {(RoadDirection)toProp.enumValueIndex}";

        Rect left = new Rect(r.x + 10, r.y, r.width * 0.62f, r.height);
        EditorGUI.LabelField(left, title, headerStyle);

        Rect right = new Rect(r.x + r.width * 0.64f, r.y + 2, r.width * 0.36f, r.height);
        EditorGUI.LabelField(right, dir, smallMutedStyle);

        EditorGUILayout.BeginHorizontal();
        GUILayout.FlexibleSpace();

        if (GUILayout.Button("focus path", miniButtonStyle, GUILayout.Width(92), GUILayout.Height(20)))
        {
            SerializedProperty p = movePathsProp.GetArrayElementAtIndex(activePathIndex);
            FocusPathNodes(p.FindPropertyRelative("moveNodeTransforms"));
        }

        if (DangerButton("delete path", miniButtonStyle, GUILayout.Width(92), GUILayout.Height(20)))
        {
            if (EditorUtility.DisplayDialog(
                "delete path?",
                "this removes the path entry (it will not delete node gameobjects).",
                "delete",
                "cancel"))
            {
                DeletePath(road, activePathIndex);
                activePathIndex = Mathf.Clamp(activePathIndex, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
                if (pathsList != null) pathsList.index = activePathIndex;
                RebuildNodesList();
            }
        }

        EditorGUILayout.EndHorizontal();
    }

    private void DrawSelectedPathSettings(
        SerializedProperty nameProp,
        SerializedProperty fromProp,
        SerializedProperty toProp,
        SerializedProperty useColorProp,
        SerializedProperty colorProp,
        Color previewColor)
    {
        EditorGUILayout.BeginVertical("box");

        EditorGUILayout.LabelField("path settings", EditorStyles.boldLabel);

        EditorGUILayout.PropertyField(nameProp, new GUIContent("name"));

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.PropertyField(fromProp, new GUIContent("from"));
        EditorGUILayout.PropertyField(toProp, new GUIContent("to"));
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.PropertyField(useColorProp, new GUIContent("custom color"));
        if (useColorProp.boolValue)
            EditorGUILayout.PropertyField(colorProp, GUIContent.none);
        else
            EditorGUILayout.LabelField("(auto)", smallMutedStyle, GUILayout.Width(48));
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(4);

        Rect bar = EditorGUILayout.GetControlRect(false, 6);
        EditorGUI.DrawRect(bar, previewColor);

        EditorGUILayout.EndVertical();
    }

    // anchor: node-actions
    private void DrawNodeActions(RoadAuthoring road, SerializedProperty nodesProp, string pathName)
    {
        int sel = GetSelectedNodeIndex(activePathIndex, nodesProp.arraySize);
        Transform selT = GetNodeAt(nodesProp, sel);

        EditorGUILayout.BeginVertical("box");
        EditorGUILayout.LabelField("node actions", EditorStyles.boldLabel);

        EditorGUILayout.BeginHorizontal();
        appendCount = Mathf.Clamp(EditorGUILayout.IntField(appendCount, GUILayout.Width(48)), 1, 64);
        EditorGUILayout.LabelField("append count", GUILayout.Width(90));

        GUILayout.FlexibleSpace();

        if (GUILayout.Button("append", bigButtonStyle, GUILayout.Height(24), GUILayout.Width(90)))
        {
            for (int i = 0; i < appendCount; i++)
                AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, -1);

            RebuildNodesList();
        }

        EditorGUI.BeginDisabledGroup(selT == null);
        if (GUILayout.Button("insert after", bigButtonStyle, GUILayout.Height(24), GUILayout.Width(110)))
        {
            AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, sel);
            RebuildNodesList();
        }
        EditorGUI.EndDisabledGroup();

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(4);

        EditorGUILayout.BeginHorizontal();

        if (GUILayout.Button("auto orient", miniButtonStyle, GUILayout.Height(22)))
        {
            AutoOrientNodesAlongPath(road, nodesProp);
            SceneView.RepaintAll();
        }

        if (GUILayout.Button("rename nodes", miniButtonStyle, GUILayout.Height(22)))
        {
            RenameNodes(road, activePathIndex, nodesProp);
        }

        if (GUILayout.Button("clear nulls", miniButtonStyle, GUILayout.Height(22)))
        {
            ClearNulls(road, nodesProp);
            RebuildNodesList();
        }

        if (GUILayout.Button("reverse", miniButtonStyle, GUILayout.Height(22)))
        {
            ReverseNodes(road, nodesProp);
            RebuildNodesList();
        }

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(6);

        EditorGUILayout.BeginHorizontal();

        EditorGUI.BeginDisabledGroup(selT == null);

        if (GUILayout.Button("focus selected", GUILayout.Height(22)))
            FocusTransform(selT);

        if (DangerButton("del ref", GUILayout.Height(22)))
        {
            Undo.RecordObject(road, "delete move node ref");
            RemoveArrayElementAt(nodesProp, sel);
            selectedNode[activePathIndex] = -1;
            MarkDirty(road);
            RebuildNodesList();
        }

        if (DangerButton("del go", GUILayout.Height(22)))
        {
            TryDeleteSelectedNodeGameObject(road, nodesProp, sel);
            RebuildNodesList();
        }

        EditorGUI.EndDisabledGroup();

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.EndVertical();
    }

    // anchor: nodes-list
    private void DrawNodesList(SerializedProperty nodesProp)
    {
        EditorGUILayout.BeginVertical("box");

        int nonNull = CountNonNull(nodesProp);
        int total = nodesProp.arraySize;

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.LabelField($"nodes ({nonNull}/{total})", EditorStyles.boldLabel);
        GUILayout.FlexibleSpace();
        EditorGUILayout.EndHorizontal();

        if (nodesList != null)
            nodesList.DoLayoutList();

        EditorGUILayout.EndVertical();
    }

    // anchor: advanced-section
    private void DrawAdvancedSection(RoadAuthoring road, SerializedProperty nodesProp)
    {
        showAdvanced = EditorGUILayout.Foldout(showAdvanced, "advanced", true);
        if (!showAdvanced)
            return;

        DrawSceneToolsSection();

        EditorGUILayout.Space(6);

        DrawVisualSection();

        EditorGUILayout.Space(6);

        EditorGUILayout.BeginVertical("box");
        EditorGUILayout.LabelField("transform tools", EditorStyles.boldLabel);

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("mirror x", miniButtonStyle, GUILayout.Height(22)))
            MirrorPath(road, activePathIndex, MirrorAxis.X);
        if (GUILayout.Button("mirror y", miniButtonStyle, GUILayout.Height(22)))
            MirrorPath(road, activePathIndex, MirrorAxis.Y);
        if (GUILayout.Button("mirror z", miniButtonStyle, GUILayout.Height(22)))
            MirrorPath(road, activePathIndex, MirrorAxis.Z);
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(8);

        EditorGUILayout.LabelField("move/copy selected node", EditorStyles.boldLabel);

        int sel = GetSelectedNodeIndex(activePathIndex, nodesProp.arraySize);
        Transform selT = GetNodeAt(nodesProp, sel);

        EditorGUI.BeginDisabledGroup(selT == null || movePathsProp.arraySize < 2);

        int[] otherPaths = GetOtherPathIndices(activePathIndex);
        string[] otherLabels = GetOtherPathLabels(activePathIndex);

        int choice = Mathf.Clamp(moveTargetChoice[activePathIndex], 0, Mathf.Max(0, otherPaths.Length - 1));
        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.LabelField("target path", GUILayout.Width(80));
        choice = EditorGUILayout.Popup(choice, otherLabels);
        moveTargetChoice[activePathIndex] = choice;

        int toPathIndex = otherPaths.Length > 0 ? otherPaths[choice] : -1;

        if (GUILayout.Button("move", miniButtonStyle, GUILayout.Width(64), GUILayout.Height(20)))
            MoveSelectedNodeToPath(road, activePathIndex, toPathIndex);

        if (GUILayout.Button("copy", miniButtonStyle, GUILayout.Width(64), GUILayout.Height(20)))
            CopySelectedNodeToPath(road, activePathIndex, toPathIndex);

        EditorGUILayout.EndHorizontal();

        EditorGUI.EndDisabledGroup();

        EditorGUILayout.EndVertical();
    }

    // anchor: scene-tools-section
    private void DrawSceneToolsSection()
    {
        showSceneTools = EditorGUILayout.Foldout(showSceneTools, "scene tools", true);
        if (!showSceneTools)
            return;

        EditorGUILayout.BeginVertical("box");

        EditorGUILayout.BeginHorizontal();
        sceneToolsEnabled = EditorGUILayout.ToggleLeft("enabled", sceneToolsEnabled, GUILayout.Width(90));
        sceneDrawAllPaths = EditorGUILayout.ToggleLeft("draw all paths", sceneDrawAllPaths, GUILayout.Width(120));
        sceneClickableNodes = EditorGUILayout.ToggleLeft("clickable nodes", sceneClickableNodes, GUILayout.Width(130));
        sceneLabels = EditorGUILayout.ToggleLeft("labels", sceneLabels, GUILayout.Width(70));
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.LabelField("tip: click nodes in scene to select. selected node highlights.", smallMutedStyle);

        EditorGUILayout.EndVertical();
    }

    // anchor: visual-section
    private void DrawVisualSection()
    {
        showVisual = EditorGUILayout.Foldout(showVisual, "visual", true);
        if (!showVisual)
            return;

        EditorGUILayout.BeginVertical("box");
        EditorGUILayout.LabelField("gizmo settings", EditorStyles.boldLabel);

        if (drawGizmosProp == null)
        {
            EditorGUILayout.HelpBox("gizmo fields were not found on RoadAuthoring. check field names.", MessageType.Warning);
            EditorGUILayout.EndVertical();
            return;
        }

        EditorGUILayout.PropertyField(drawGizmosProp, new GUIContent("draw gizmos"));

        EditorGUI.BeginDisabledGroup(!drawGizmosProp.boolValue);

        if (drawGizmosOnlyWhenSelectedProp != null)
            EditorGUILayout.PropertyField(drawGizmosOnlyWhenSelectedProp, new GUIContent("only when selected"));

        if (gizmoAlphaProp != null)
            EditorGUILayout.PropertyField(gizmoAlphaProp, new GUIContent("alpha"));

        if (gizmoNodeSphereRadiusProp != null)
            EditorGUILayout.PropertyField(gizmoNodeSphereRadiusProp, new GUIContent("node radius"));

        if (gizmoForwardTickLengthProp != null)
            EditorGUILayout.PropertyField(gizmoForwardTickLengthProp, new GUIContent("forward tick"));

        if (gizmoArrowMeshProp != null)
        {
            EditorGUILayout.PropertyField(gizmoArrowMeshProp, new GUIContent("arrow mesh"));
            if (gizmoArrowMeshProp.objectReferenceValue != null && gizmoArrowMeshScaleProp != null)
                EditorGUILayout.PropertyField(gizmoArrowMeshScaleProp, new GUIContent("arrow scale"));
        }

        EditorGUI.EndDisabledGroup();

        EditorGUILayout.EndVertical();
    }

    // anchor: paths-list
    private void BuildPathsList()
    {
        pathsList = new ReorderableList(serializedObject, movePathsProp, true, true, false, false);

        pathsList.drawHeaderCallback = rect =>
        {
            EditorGUI.LabelField(rect, "path list (drag to reorder)");
        };

        pathsList.onSelectCallback = list =>
        {
            activePathIndex = Mathf.Clamp(list.index, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            RebuildNodesList();
            Repaint();
        };

        pathsList.onReorderCallbackWithDetails = (list, oldIndex, newIndex) =>
        {
            MoveListElement(selectedNode, oldIndex, newIndex);
            MoveListElement(moveTargetChoice, oldIndex, newIndex);

            MarkDirty((RoadAuthoring)target);

            activePathIndex = Mathf.Clamp(newIndex, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            RebuildNodesList();
            Repaint();
        };

        pathsList.drawElementCallback = (rect, index, isActive, isFocused) =>
        {
            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(index);

            SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
            SerializedProperty fromProp = pathProp.FindPropertyRelative("directionFrom");
            SerializedProperty toProp = pathProp.FindPropertyRelative("directionTo");
            SerializedProperty useColorProp = pathProp.FindPropertyRelative("useCustomColor");
            SerializedProperty colorProp = pathProp.FindPropertyRelative("gizmoColor");
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

            string title = string.IsNullOrEmpty(nameProp.stringValue) ? $"path {index}" : nameProp.stringValue;
            string dirs = $"{(RoadDirection)fromProp.enumValueIndex}->{(RoadDirection)toProp.enumValueIndex}";

            bool match = MatchesSearch(title, dirs);

            Color c = useColorProp.boolValue ? colorProp.colorValue : RoadAuthoring.ColorFromIndex(index);

            int nulls = CountNulls(nodesProp);
            int total = nodesProp.arraySize;
            int nonNull = total - nulls;

            Color oldGui = GUI.color;
            if (!match)
                GUI.color = new Color(oldGui.r, oldGui.g, oldGui.b, 0.35f);

            Rect bar = new Rect(rect.x, rect.y + 2, 6, rect.height - 4);
            EditorGUI.DrawRect(bar, c);

            Rect content = new Rect(rect.x + 10, rect.y + 1, rect.width - 10, rect.height - 2);

            float btnW = 36;
            float btnGap = 4;

            Rect delR = new Rect(content.xMax - btnW, content.y, btnW, content.height);
            Rect dupR = new Rect(delR.x - btnGap - btnW, content.y, btnW, content.height);

            Rect labelR = new Rect(content.x, content.y, content.width - (btnW * 2 + btnGap * 2), content.height);

            string warn = nulls > 0 ? "  (!)" : "";
            EditorGUI.LabelField(labelR, $"{title}  [{dirs}]  ({nonNull}/{total}){warn}");

            GUI.color = oldGui;

            if (GUI.Button(dupR, "dup"))
            {
                DuplicatePath((RoadAuthoring)target, index);
                activePathIndex = Mathf.Clamp(movePathsProp.arraySize - 1, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
                if (pathsList != null) pathsList.index = activePathIndex;
                RebuildNodesList();
                Repaint();
            }

            if (DangerButton("del", GUI.skin.button, delR))
            {
                if (EditorUtility.DisplayDialog(
                    "delete path?",
                    "this removes the path entry (it will not delete node gameobjects).",
                    "delete",
                    "cancel"))
                {
                    DeletePath((RoadAuthoring)target, index);
                    activePathIndex = Mathf.Clamp(activePathIndex, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
                    if (pathsList != null) pathsList.index = activePathIndex;
                    RebuildNodesList();
                    Repaint();
                }
            }
        };

        if (pathsList.index < 0 && movePathsProp.arraySize > 0)
            pathsList.index = 0;
    }

    private bool MatchesSearch(string title, string dirs)
    {
        if (string.IsNullOrEmpty(pathSearch))
            return true;

        string s = pathSearch.Trim();
        if (string.IsNullOrEmpty(s))
            return true;

        s = s.ToLowerInvariant();
        return (title != null && title.ToLowerInvariant().Contains(s)) ||
               (dirs != null && dirs.ToLowerInvariant().Contains(s));
    }

    // anchor: nodes-list-build
    private void RebuildNodesList()
    {
        if (movePathsProp == null || movePathsProp.arraySize == 0)
        {
            nodesList = null;
            return;
        }

        activePathIndex = Mathf.Clamp(activePathIndex, 0, movePathsProp.arraySize - 1);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(activePathIndex);
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

        nodesList = new ReorderableList(serializedObject, nodesProp, true, true, false, false);

        nodesList.drawHeaderCallback = rect =>
        {
            EditorGUI.LabelField(rect, "node refs (drag to reorder)");
        };

        nodesList.onSelectCallback = list =>
        {
            selectedNode[activePathIndex] = Mathf.Clamp(list.index, 0, Mathf.Max(0, nodesProp.arraySize - 1));
            Repaint();
            SceneView.RepaintAll();
        };

        nodesList.onReorderCallbackWithDetails = (list, oldIndex, newIndex) =>
        {
            int sel = selectedNode[activePathIndex];
            if (sel == oldIndex) sel = newIndex;
            else if (sel > oldIndex && sel <= newIndex) sel--;
            else if (sel < oldIndex && sel >= newIndex) sel++;
            selectedNode[activePathIndex] = sel;

            MarkDirty((RoadAuthoring)target);

            Repaint();
            SceneView.RepaintAll();
        };

        nodesList.drawElementCallback = (rect, index, isActive, isFocused) =>
        {
            SerializedProperty elem = nodesProp.GetArrayElementAtIndex(index);
            Transform t = elem.objectReferenceValue as Transform;

            Rect r = new Rect(rect.x, rect.y + 1, rect.width, rect.height - 2);

            float btnW = 34;
            float pingW = 44;
            float delW = 44;

            Rect delR = new Rect(r.xMax - delW, r.y, delW, r.height);
            Rect pingR = new Rect(delR.x - 4 - pingW, r.y, pingW, r.height);
            Rect plusR = new Rect(pingR.x - 4 - btnW, r.y, btnW, r.height);
            Rect objR = new Rect(r.x, r.y, plusR.x - r.x - 4, r.height);

            int refCount = (t != null) ? CountTransformRefs(t) : 0;
            string label = (refCount > 1) ? $"[{index}]  (refs:{refCount})" : $"[{index}]";

            EditorGUI.PropertyField(objR, elem, new GUIContent(label));

            EditorGUI.BeginDisabledGroup(t == null);

            if (GUI.Button(plusR, "+"))
            {
                SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
                AppendNewNodeAt((RoadAuthoring)target, activePathIndex, nameProp.stringValue, nodesProp, index);
                RebuildNodesList();
            }

            if (GUI.Button(pingR, "ping"))
                FocusTransform(t);

            EditorGUI.EndDisabledGroup();

            if (DangerButton("del", GUI.skin.button, delR))
            {
                Undo.RecordObject((RoadAuthoring)target, "delete move node ref");
                RemoveArrayElementAt(nodesProp, index);

                int curSel = selectedNode[activePathIndex];
                if (curSel == index) selectedNode[activePathIndex] = -1;
                else if (curSel > index) selectedNode[activePathIndex] = curSel - 1;

                MarkDirty((RoadAuthoring)target);
                RebuildNodesList();
            }
        };

        if (nodesList.index < 0 && nodesProp.arraySize > 0)
            nodesList.index = 0;
    }

    // anchor: scene-gui
    private void OnSceneGUI()
    {
        if (!sceneToolsEnabled)
            return;

        if (movePathsProp == null || movePathsProp.arraySize == 0)
            return;

        serializedObject.UpdateIfRequiredOrScript();

        RoadAuthoring road = (RoadAuthoring)target;
        if (road == null)
            return;

        Handles.zTest = UnityEngine.Rendering.CompareFunction.LessEqual;

        if (sceneDrawAllPaths)
        {
            for (int p = 0; p < movePathsProp.arraySize; p++)
                DrawPathInScene(p, p == activePathIndex);
        }
        else
        {
            DrawPathInScene(activePathIndex, true);
        }
    }

    private void DrawPathInScene(int pathIndex, bool isActive)
    {
        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(pathIndex);

        SerializedProperty useColorProp = pathProp.FindPropertyRelative("useCustomColor");
        SerializedProperty colorProp = pathProp.FindPropertyRelative("gizmoColor");
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

        Color c = useColorProp.boolValue ? colorProp.colorValue : RoadAuthoring.ColorFromIndex(pathIndex);
        c.a = 1f;

        List<Vector3> pts = CollectNonNullPositions(nodesProp);
        if (pts.Count == 0)
            return;

        float width = isActive ? 4.0f : 2.0f;

        Handles.color = new Color(c.r, c.g, c.b, isActive ? 0.95f : 0.4f);

        if (pts.Count >= 2)
            Handles.DrawAAPolyLine(width, pts.ToArray());

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            bool isSel = (isActive && GetSelectedNodeIndex(activePathIndex, nodesProp.arraySize) == i);

            float size = HandleUtility.GetHandleSize(t.position) * (isSel ? 0.10f : 0.075f);

            Color dot = isSel ? Color.white : c;
            dot.a = isActive ? 1f : 0.55f;

            Handles.color = dot;

            if (sceneClickableNodes)
            {
                if (Handles.Button(t.position, Quaternion.identity, size, size, Handles.SphereHandleCap))
                {
                    activePathIndex = pathIndex;
                    if (pathsList != null) pathsList.index = activePathIndex;

                    selectedNode[activePathIndex] = i;
                    Selection.activeObject = t.gameObject;

                    RebuildNodesList();
                    Repaint();
                }
            }
            else
            {
                Handles.SphereHandleCap(0, t.position, Quaternion.identity, size, EventType.Repaint);
            }

            if (sceneLabels && isActive)
            {
                Handles.color = Color.white;
                Handles.Label(t.position + Vector3.up * (size * 2.2f), $"[{i}]");
            }
        }
    }

    private static List<Vector3> CollectNonNullPositions(SerializedProperty nodesProp)
    {
        List<Vector3> pts = new List<Vector3>(nodesProp.arraySize);
        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t != null)
                pts.Add(t.position);
        }
        return pts;
    }

    // anchor: node-tools
    private static void AutoOrientNodesAlongPath(RoadAuthoring road, SerializedProperty nodesProp)
    {
        List<Transform> list = new List<Transform>(nodesProp.arraySize);
        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t != null) list.Add(t);
        }

        if (list.Count < 2)
            return;

        Undo.RecordObjects(list.ToArray(), "auto orient move nodes");

        for (int i = 0; i < list.Count - 1; i++)
        {
            Transform a = list[i];
            Transform b = list[i + 1];

            Vector3 d = b.position - a.position;
            if (d.sqrMagnitude < 1e-8f)
                continue;

            Vector3 up = a.up.sqrMagnitude > 1e-8f ? a.up : Vector3.up;
            a.rotation = Quaternion.LookRotation(d.normalized, up);
        }

        MarkDirty(road);
    }

    private static void RenameNodes(RoadAuthoring road, int pathIndex, SerializedProperty nodesProp)
    {
        List<Object> dirty = new List<Object>();

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            dirty.Add(t.gameObject);
        }

        if (dirty.Count == 0)
            return;

        Undo.RecordObjects(dirty.ToArray(), "rename move nodes");

        int n = 0;
        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            t.gameObject.name = $"MoveNode_{pathIndex}_{n}";
            n++;
        }

        MarkDirty(road);
    }

    private void TryDeleteSelectedNodeGameObject(RoadAuthoring road, SerializedProperty nodesProp, int index)
    {
        Transform t = GetNodeAt(nodesProp, index);
        if (t == null)
            return;

        int refs = CountTransformRefs(t);

        string msg = (refs > 1)
            ? $"this node is referenced by {refs} paths/nodes. deleting the gameobject will break other references. delete anyway?"
            : "delete the node gameobject? this cannot be undone (besides undo).";

        if (!EditorUtility.DisplayDialog("delete node gameobject?", msg, "delete", "cancel"))
            return;

        Undo.RecordObject(road, "delete move node go");

        RemoveArrayElementAt(nodesProp, index);

        Undo.DestroyObjectImmediate(t.gameObject);

        int curSel = selectedNode[activePathIndex];
        if (curSel == index) selectedNode[activePathIndex] = -1;
        else if (curSel > index) selectedNode[activePathIndex] = curSel - 1;

        MarkDirty(road);
    }

    // anchor: path-ops
    private void AddNewPath(RoadAuthoring road)
    {
        Undo.RecordObject(road, "add move path");
        movePathsProp.arraySize += 1;

        int idx = movePathsProp.arraySize - 1;
        EnsureStateSize(movePathsProp.arraySize);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(idx);

        pathProp.FindPropertyRelative("pathName").stringValue = $"path {idx}";
        pathProp.FindPropertyRelative("directionFrom").enumValueIndex = 0;
        pathProp.FindPropertyRelative("directionTo").enumValueIndex = 0;

        pathProp.FindPropertyRelative("useCustomColor").boolValue = false;
        pathProp.FindPropertyRelative("gizmoColor").colorValue = RoadAuthoring.ColorFromIndex(idx);

        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");
        nodesProp.arraySize = 0;

        selectedNode[idx] = -1;
        moveTargetChoice[idx] = 0;

        MarkDirty(road);
    }

    private void DuplicatePath(RoadAuthoring road, int index)
    {
        Undo.RecordObject(road, "duplicate move path");

        int newIndex = movePathsProp.arraySize;
        movePathsProp.arraySize += 1;
        EnsureStateSize(movePathsProp.arraySize);

        SerializedProperty src = movePathsProp.GetArrayElementAtIndex(index);
        SerializedProperty dst = movePathsProp.GetArrayElementAtIndex(newIndex);

        dst.FindPropertyRelative("pathName").stringValue = (src.FindPropertyRelative("pathName").stringValue + " copy");
        dst.FindPropertyRelative("directionFrom").enumValueIndex = src.FindPropertyRelative("directionFrom").enumValueIndex;
        dst.FindPropertyRelative("directionTo").enumValueIndex = src.FindPropertyRelative("directionTo").enumValueIndex;
        dst.FindPropertyRelative("useCustomColor").boolValue = src.FindPropertyRelative("useCustomColor").boolValue;
        dst.FindPropertyRelative("gizmoColor").colorValue = src.FindPropertyRelative("gizmoColor").colorValue;

        SerializedProperty srcNodes = src.FindPropertyRelative("moveNodeTransforms");
        SerializedProperty dstNodes = dst.FindPropertyRelative("moveNodeTransforms");
        dstNodes.arraySize = srcNodes.arraySize;
        for (int i = 0; i < srcNodes.arraySize; i++)
            dstNodes.GetArrayElementAtIndex(i).objectReferenceValue = srcNodes.GetArrayElementAtIndex(i).objectReferenceValue;

        selectedNode[newIndex] = -1;
        moveTargetChoice[newIndex] = 0;

        MarkDirty(road);
    }

    private void DeletePath(RoadAuthoring road, int index)
    {
        Undo.RecordObject(road, "delete move path");
        movePathsProp.DeleteArrayElementAtIndex(index);

        if (index >= 0 && index < selectedNode.Count) selectedNode.RemoveAt(index);
        if (index >= 0 && index < moveTargetChoice.Count) moveTargetChoice.RemoveAt(index);

        MarkDirty(road);
    }

    private void AppendNewNodeAt(RoadAuthoring road, int pathIndex, string pathName, SerializedProperty nodesProp, int afterIndex)
    {
        Undo.RecordObject(road, "append move node");

        Transform container = EnsurePathContainer(road, pathIndex, pathName, nodesProp);

        Transform baseT = null;
        int insertIndex = nodesProp.arraySize;

        if (afterIndex >= 0 && afterIndex < nodesProp.arraySize)
        {
            baseT = nodesProp.GetArrayElementAtIndex(afterIndex).objectReferenceValue as Transform;
            insertIndex = afterIndex + 1;
        }
        else
        {
            baseT = GetLastNonNull(nodesProp);
            insertIndex = nodesProp.arraySize;
        }

        GameObject nodeGo = new GameObject($"MoveNode_{pathIndex}_{nodesProp.arraySize}");
        Undo.RegisterCreatedObjectUndo(nodeGo, "create move node");
        nodeGo.transform.SetParent(container);

        if (baseT != null)
        {
            nodeGo.transform.position = baseT.position + baseT.forward * road.appendSpacing;
            nodeGo.transform.rotation = baseT.rotation;
        }
        else
        {
            nodeGo.transform.position = road.transform.position;
            nodeGo.transform.rotation = road.transform.rotation;
        }

        InsertObjectRef(nodesProp, insertIndex, nodeGo.transform);
        selectedNode[pathIndex] = insertIndex;

        MarkDirty(road);

        Selection.activeGameObject = nodeGo;
        SceneView.lastActiveSceneView?.FrameSelected();
    }

    private void MoveSelectedNodeToPath(RoadAuthoring road, int fromPathIndex, int toPathIndex)
    {
        if (toPathIndex < 0 || toPathIndex >= movePathsProp.arraySize)
            return;

        SerializedProperty fromPathProp = movePathsProp.GetArrayElementAtIndex(fromPathIndex);
        SerializedProperty fromNodes = fromPathProp.FindPropertyRelative("moveNodeTransforms");

        int sel = GetSelectedNodeIndex(fromPathIndex, fromNodes.arraySize);
        Transform t = GetNodeAt(fromNodes, sel);
        if (t == null)
            return;

        SerializedProperty toPathProp = movePathsProp.GetArrayElementAtIndex(toPathIndex);
        SerializedProperty toNameProp = toPathProp.FindPropertyRelative("pathName");
        SerializedProperty toNodes = toPathProp.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(road, "move move node to path");

        Transform toContainer = EnsurePathContainer(road, toPathIndex, toNameProp.stringValue, toNodes);
        t.SetParent(toContainer, true);

        RemoveArrayElementAt(fromNodes, sel);
        InsertObjectRef(toNodes, toNodes.arraySize, t);

        selectedNode[fromPathIndex] = -1;
        selectedNode[toPathIndex] = toNodes.arraySize - 1;

        MarkDirty(road);
        RebuildNodesList();
    }

    private void CopySelectedNodeToPath(RoadAuthoring road, int fromPathIndex, int toPathIndex)
    {
        if (toPathIndex < 0 || toPathIndex >= movePathsProp.arraySize)
            return;

        SerializedProperty fromPathProp = movePathsProp.GetArrayElementAtIndex(fromPathIndex);
        SerializedProperty fromNodes = fromPathProp.FindPropertyRelative("moveNodeTransforms");

        int sel = GetSelectedNodeIndex(fromPathIndex, fromNodes.arraySize);
        Transform src = GetNodeAt(fromNodes, sel);
        if (src == null)
            return;

        SerializedProperty toPathProp = movePathsProp.GetArrayElementAtIndex(toPathIndex);
        SerializedProperty toNameProp = toPathProp.FindPropertyRelative("pathName");
        SerializedProperty toNodes = toPathProp.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(road, "copy move node to path");

        Transform toContainer = EnsurePathContainer(road, toPathIndex, toNameProp.stringValue, toNodes);

        GameObject nodeGo = new GameObject($"MoveNode_{toPathIndex}_{toNodes.arraySize}");
        Undo.RegisterCreatedObjectUndo(nodeGo, "create move node copy");
        nodeGo.transform.SetParent(toContainer);

        nodeGo.transform.position = src.position;
        nodeGo.transform.rotation = src.rotation;

        InsertObjectRef(toNodes, toNodes.arraySize, nodeGo.transform);

        selectedNode[toPathIndex] = toNodes.arraySize - 1;

        MarkDirty(road);
        Selection.activeGameObject = nodeGo;
    }

    private void MirrorPath(RoadAuthoring road, int sourcePathIndex, MirrorAxis axis)
    {
        SerializedProperty srcPathProp = movePathsProp.GetArrayElementAtIndex(sourcePathIndex);
        SerializedProperty srcNameProp = srcPathProp.FindPropertyRelative("pathName");
        SerializedProperty srcFromProp = srcPathProp.FindPropertyRelative("directionFrom");
        SerializedProperty srcToProp = srcPathProp.FindPropertyRelative("directionTo");
        SerializedProperty srcUseColorProp = srcPathProp.FindPropertyRelative("useCustomColor");
        SerializedProperty srcColorProp = srcPathProp.FindPropertyRelative("gizmoColor");
        SerializedProperty srcNodesProp = srcPathProp.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(road, "mirror move path");

        int newPathIndex = movePathsProp.arraySize;
        movePathsProp.arraySize += 1;
        EnsureStateSize(movePathsProp.arraySize);

        SerializedProperty dstPathProp = movePathsProp.GetArrayElementAtIndex(newPathIndex);
        SerializedProperty dstNameProp = dstPathProp.FindPropertyRelative("pathName");
        SerializedProperty dstFromProp = dstPathProp.FindPropertyRelative("directionFrom");
        SerializedProperty dstToProp = dstPathProp.FindPropertyRelative("directionTo");
        SerializedProperty dstUseColorProp = dstPathProp.FindPropertyRelative("useCustomColor");
        SerializedProperty dstColorProp = dstPathProp.FindPropertyRelative("gizmoColor");
        SerializedProperty dstNodesProp = dstPathProp.FindPropertyRelative("moveNodeTransforms");

        string baseName = string.IsNullOrEmpty(srcNameProp.stringValue) ? $"path {sourcePathIndex}" : srcNameProp.stringValue;
        dstNameProp.stringValue = $"{baseName} mirror {axis.ToString().ToLower()}";

        dstFromProp.enumValueIndex = srcFromProp.enumValueIndex;
        dstToProp.enumValueIndex = srcToProp.enumValueIndex;

        dstUseColorProp.boolValue = srcUseColorProp.boolValue;
        dstColorProp.colorValue = srcColorProp.colorValue;

        dstNodesProp.arraySize = 0;

        Transform dstContainer = EnsurePathContainer(road, newPathIndex, dstNameProp.stringValue, dstNodesProp);

        Transform roadT = road.transform;
        Vector3 origin = roadT.position;
        Quaternion invRoadRot = Quaternion.Inverse(roadT.rotation);

        int created = 0;

        for (int i = 0; i < srcNodesProp.arraySize; i++)
        {
            Transform srcT = srcNodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (srcT == null)
                continue;

            Vector3 srcPos = srcT.position;
            Quaternion srcRot = srcT.rotation;

            Vector3 localPos = invRoadRot * (srcPos - origin);
            Vector3 localF = invRoadRot * (srcRot * Vector3.forward);
            Vector3 localU = invRoadRot * (srcRot * Vector3.up);

            ReflectAxis(ref localPos, axis);
            ReflectAxis(ref localF, axis);
            ReflectAxis(ref localU, axis);

            Vector3 worldPos = origin + (roadT.rotation * localPos);
            Vector3 worldF = roadT.rotation * localF;
            Vector3 worldU = roadT.rotation * localU;

            Quaternion worldRot = SafeLookRotation(worldF, worldU, srcRot);

            GameObject nodeGo = new GameObject($"MoveNode_{newPathIndex}_{created}");
            Undo.RegisterCreatedObjectUndo(nodeGo, "create mirrored move node");
            nodeGo.transform.SetParent(dstContainer);
            nodeGo.transform.position = worldPos;
            nodeGo.transform.rotation = worldRot;

            InsertObjectRef(dstNodesProp, dstNodesProp.arraySize, nodeGo.transform);
            created++;
        }

        selectedNode[newPathIndex] = (created > 0) ? 0 : -1;
        moveTargetChoice[newPathIndex] = 0;

        MarkDirty(road);

        activePathIndex = newPathIndex;
        if (pathsList != null)
            pathsList.index = newPathIndex;

        RebuildNodesList();
        SceneView.RepaintAll();
    }

    private static void ReflectAxis(ref Vector3 v, MirrorAxis axis)
    {
        switch (axis)
        {
            case MirrorAxis.X: v.x = -v.x; break;
            case MirrorAxis.Y: v.y = -v.y; break;
            case MirrorAxis.Z: v.z = -v.z; break;
        }
    }

    private static Quaternion SafeLookRotation(Vector3 forward, Vector3 up, Quaternion fallback)
    {
        if (forward.sqrMagnitude < 1e-8f)
            return fallback;

        if (up.sqrMagnitude < 1e-8f)
            up = Vector3.up;

        Vector3 c = Vector3.Cross(forward, up);
        if (c.sqrMagnitude < 1e-8f)
            up = Vector3.up;

        return Quaternion.LookRotation(forward, up);
    }

    // anchor: utilities
    private static bool DangerButton(string label, GUIStyle style, Rect rect)
    {
        Color old = GUI.backgroundColor;
        GUI.backgroundColor = new Color(1f, 0.45f, 0.45f, 1f);
        bool pressed = GUI.Button(rect, label, style);
        GUI.backgroundColor = old;
        return pressed;
    }

    private static bool DangerButton(string label, params GUILayoutOption[] options)
    {
        Color old = GUI.backgroundColor;
        GUI.backgroundColor = new Color(1f, 0.45f, 0.45f, 1f);
        bool pressed = GUILayout.Button(label, options);
        GUI.backgroundColor = old;
        return pressed;
    }

    private static bool DangerButton(string label, GUIStyle style, params GUILayoutOption[] options)
    {
        Color old = GUI.backgroundColor;
        GUI.backgroundColor = new Color(1f, 0.45f, 0.45f, 1f);
        bool pressed = GUILayout.Button(label, style, options);
        GUI.backgroundColor = old;
        return pressed;
    }

    private static void InsertObjectRef(SerializedProperty arrayProp, int index, Object obj)
    {
        arrayProp.InsertArrayElementAtIndex(index);
        arrayProp.GetArrayElementAtIndex(index).objectReferenceValue = obj;
    }

    private static Transform GetNodeAt(SerializedProperty nodesProp, int index)
    {
        if (index < 0 || index >= nodesProp.arraySize)
            return null;

        return nodesProp.GetArrayElementAtIndex(index).objectReferenceValue as Transform;
    }

    private int GetSelectedNodeIndex(int pathIndex, int nodeCount)
    {
        int v = selectedNode[pathIndex];
        if (nodeCount <= 0)
            return -1;
        if (v < 0 || v >= nodeCount)
            return -1;
        return v;
    }

    private int[] GetOtherPathIndices(int current)
    {
        int n = movePathsProp.arraySize;
        List<int> list = new List<int>(n);

        for (int i = 0; i < n; i++)
            if (i != current) list.Add(i);

        return list.ToArray();
    }

    private string[] GetOtherPathLabels(int current)
    {
        int n = movePathsProp.arraySize;
        List<string> list = new List<string>(n);

        for (int i = 0; i < n; i++)
        {
            if (i == current) continue;
            list.Add(GetPathLabel(i));
        }

        return list.ToArray();
    }

    private string GetPathLabel(int i)
    {
        SerializedProperty p = movePathsProp.GetArrayElementAtIndex(i);
        SerializedProperty nameProp = p.FindPropertyRelative("pathName");
        string name = nameProp != null ? nameProp.stringValue : "";
        if (string.IsNullOrEmpty(name))
            name = $"path {i}";
        return $"{i}: {name}";
    }

    private static Transform EnsureMoveNodesRoot(RoadAuthoring road)
    {
        Transform root = road.transform.Find("MoveNodes");
        if (root != null)
            return root;

        GameObject rootGo = new GameObject("MoveNodes");
        Undo.RegisterCreatedObjectUndo(rootGo, "create move nodes root");
        rootGo.transform.SetParent(road.transform);
        rootGo.transform.localPosition = Vector3.zero;
        rootGo.transform.localRotation = Quaternion.identity;
        return rootGo.transform;
    }

    private static Transform TryGetExistingContainerFromNodes(Transform root, SerializedProperty nodesProp)
    {
        if (root == null || nodesProp == null || !nodesProp.isArray)
            return null;

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            Transform cur = t.parent;
            while (cur != null && cur != root)
            {
                if (cur.parent == root)
                    return cur;

                cur = cur.parent;
            }
        }

        return null;
    }

    private static Transform EnsurePathContainer(RoadAuthoring road, int pathIndex, string pathName, SerializedProperty nodesProp)
    {
        Transform root = EnsureMoveNodesRoot(road);

        Transform existing = TryGetExistingContainerFromNodes(root, nodesProp);
        if (existing != null)
            return existing;

        string safeName = string.IsNullOrEmpty(pathName) ? $"path_{pathIndex}" : pathName;
        safeName = safeName.Replace("/", "_").Replace("\\", "_").Replace(":", "_");
        string childName = $"Path_{pathIndex}_{safeName}";

        Transform child = root.Find(childName);
        if (child != null)
            return child;

        GameObject childGo = new GameObject(childName);
        Undo.RegisterCreatedObjectUndo(childGo, "create path container");
        childGo.transform.SetParent(root);
        childGo.transform.localPosition = Vector3.zero;
        childGo.transform.localRotation = Quaternion.identity;
        return childGo.transform;
    }

    private static void RemoveArrayElementAt(SerializedProperty arrayProp, int index)
    {
        if (arrayProp == null || !arrayProp.isArray)
            return;

        SerializedProperty elem = arrayProp.GetArrayElementAtIndex(index);
        bool wasNonNullObjRef =
            elem.propertyType == SerializedPropertyType.ObjectReference &&
            elem.objectReferenceValue != null;

        arrayProp.DeleteArrayElementAtIndex(index);

        if (wasNonNullObjRef && index < arrayProp.arraySize)
            arrayProp.DeleteArrayElementAtIndex(index);
    }

    private static Transform GetLastNonNull(SerializedProperty nodesProp)
    {
        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t != null) return t;
        }
        return null;
    }

    private static int CountNonNull(SerializedProperty nodesProp)
    {
        int c = 0;
        for (int i = 0; i < nodesProp.arraySize; i++)
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue != null) c++;
        return c;
    }

    private static int CountNulls(SerializedProperty nodesProp)
    {
        int c = 0;
        for (int i = 0; i < nodesProp.arraySize; i++)
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue == null) c++;
        return c;
    }

    private int CountTransformRefs(Transform t)
    {
        if (t == null)
            return 0;

        int c = 0;
        for (int p = 0; p < movePathsProp.arraySize; p++)
        {
            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(p);
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

            for (int i = 0; i < nodesProp.arraySize; i++)
            {
                Transform cur = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
                if (cur == t) c++;
            }
        }

        return c;
    }

    private static void ClearNulls(RoadAuthoring road, SerializedProperty nodesProp)
    {
        Undo.RecordObject(road, "clear null move nodes");

        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue == null)
                RemoveArrayElementAt(nodesProp, i);
        }

        MarkDirty(road);
    }

    private static void ReverseNodes(RoadAuthoring road, SerializedProperty nodesProp)
    {
        Undo.RecordObject(road, "reverse move nodes");

        int n = nodesProp.arraySize;
        for (int i = 0; i < n / 2; i++)
        {
            int j = n - 1 - i;
            Object a = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue;
            Object b = nodesProp.GetArrayElementAtIndex(j).objectReferenceValue;
            nodesProp.GetArrayElementAtIndex(i).objectReferenceValue = b;
            nodesProp.GetArrayElementAtIndex(j).objectReferenceValue = a;
        }

        MarkDirty(road);
    }

    private static void FocusTransform(Transform t)
    {
        if (t == null) return;
        Selection.activeObject = t.gameObject;
        EditorGUIUtility.PingObject(t.gameObject);
        SceneView.lastActiveSceneView?.FrameSelected();
    }

    private static void FocusPathNodes(SerializedProperty nodesProp)
    {
        Transform t = GetLastNonNull(nodesProp);
        if (t != null)
            FocusTransform(t);
    }

    private void EnsureStateSize(int pathCount)
    {
        while (selectedNode.Count < pathCount) selectedNode.Add(-1);
        while (moveTargetChoice.Count < pathCount) moveTargetChoice.Add(0);

        while (selectedNode.Count > pathCount) selectedNode.RemoveAt(selectedNode.Count - 1);
        while (moveTargetChoice.Count > pathCount) moveTargetChoice.RemoveAt(moveTargetChoice.Count - 1);
    }

    private static void MoveListElement<T>(List<T> list, int from, int to)
    {
        if (from == to) return;
        if (from < 0 || from >= list.Count) return;
        if (to < 0 || to >= list.Count) return;

        T v = list[from];
        list.RemoveAt(from);
        list.Insert(to, v);
    }

    private void EnsureStyles()
    {
        if (headerStyle == null)
        {
            headerStyle = new GUIStyle(EditorStyles.boldLabel);
            headerStyle.fontSize = 12;
        }

        if (smallMutedStyle == null)
        {
            smallMutedStyle = new GUIStyle(EditorStyles.label);
            smallMutedStyle.normal.textColor = EditorStyles.centeredGreyMiniLabel.normal.textColor;
        }

        if (bigButtonStyle == null)
        {
            bigButtonStyle = new GUIStyle(GUI.skin.button);
            bigButtonStyle.fontSize = 11;
            bigButtonStyle.fontStyle = FontStyle.Bold;
        }

        if (miniButtonStyle == null)
        {
            miniButtonStyle = new GUIStyle(GUI.skin.button);
            miniButtonStyle.fontSize = 10;
        }
    }

    private static void MarkDirty(RoadAuthoring road)
    {
        PrefabUtility.RecordPrefabInstancePropertyModifications(road);
        EditorUtility.SetDirty(road);
        EditorSceneManager.MarkSceneDirty(road.gameObject.scene);
    }
}
#endif
