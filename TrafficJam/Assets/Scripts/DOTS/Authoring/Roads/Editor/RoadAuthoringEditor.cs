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

    // anchor: lists
    private ReorderableList pathsList;
    private ReorderableList nodesList;

    // anchor: selection
    private int activePathIndex = 0;
    private readonly List<int> selectedNode = new List<int>();
    private readonly List<int> moveTargetChoice = new List<int>();

    // anchor: ui-state
    private Vector2 inspectorScroll;
    private bool forceStackedLayout = false;
    private const float AutoStackThreshold = 900f;

    private string pathSearch = "";
    private bool showAdvanced = false;
    private bool showSceneTools = true;
    private bool showVisual = true;
    private bool showTransformTools = true;
    private bool showMoveCopy = true;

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

    // anchor: styles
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

        sceneToolsEnabled = EditorPrefs.GetBool(PrefKeySceneEnabled, true);
        sceneDrawAllPaths = EditorPrefs.GetBool(PrefKeySceneAll, false);
        sceneClickableNodes = EditorPrefs.GetBool(PrefKeySceneClick, true);
        sceneLabels = EditorPrefs.GetBool(PrefKeySceneLabels, true);

        int pathCount = (movePathsProp != null) ? movePathsProp.arraySize : 0;
        EnsureStateSize(pathCount);
        activePathIndex = Mathf.Clamp(activePathIndex, 0, Mathf.Max(0, pathCount - 1));

        BuildPathsList();
        if (pathsList != null) pathsList.index = activePathIndex;

        RebuildNodesList();

        SceneView.duringSceneGui -= DuringSceneGUI;
        SceneView.duringSceneGui += DuringSceneGUI;
    }

    private void OnDisable()
    {
        EditorPrefs.SetBool(PrefKeySceneEnabled, sceneToolsEnabled);
        EditorPrefs.SetBool(PrefKeySceneAll, sceneDrawAllPaths);
        EditorPrefs.SetBool(PrefKeySceneClick, sceneClickableNodes);
        EditorPrefs.SetBool(PrefKeySceneLabels, sceneLabels);

        SceneView.duringSceneGui -= DuringSceneGUI;
    }

    public override void OnInspectorGUI()
    {
        EnsureStyles();

        RoadAuthoring road = (RoadAuthoring)target;

        serializedObject.Update();
        EnsureStateSize((movePathsProp != null) ? movePathsProp.arraySize : 0);

        inspectorScroll = EditorGUILayout.BeginScrollView(inspectorScroll);

        DrawTopSection();
        EditorGUILayout.Space(8);
        DrawLayoutRow();
        EditorGUILayout.Space(10);

        float viewW = EditorGUIUtility.currentViewWidth;
        bool stacked = forceStackedLayout || viewW < AutoStackThreshold;

        if (stacked)
        {
            DrawLeftPathPane(road, true);
            EditorGUILayout.Space(10);
            DrawRightSelectedPane(road);
        }
        else
        {
            float leftW = Mathf.Clamp(viewW * 0.42f, 260f, 380f);

            EditorGUILayout.BeginHorizontal();
            DrawLeftPathPane(road, false, leftW);
            EditorGUILayout.Space(10);
            DrawRightSelectedPane(road);
            EditorGUILayout.EndHorizontal();
        }

        EditorGUILayout.EndScrollView();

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

    // anchor: layout-row
    private void DrawLayoutRow()
    {
        EditorGUILayout.BeginVertical("box");

        EditorGUILayout.BeginHorizontal();
        forceStackedLayout = EditorGUILayout.ToggleLeft("force stacked layout", forceStackedLayout, GUILayout.Width(170));
        GUILayout.FlexibleSpace();
        EditorGUILayout.LabelField($"auto stacks < {AutoStackThreshold:0}px", smallMutedStyle);
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.LabelField("tip: stacked layout keeps everything reachable on smaller inspector widths.", smallMutedStyle);

        EditorGUILayout.EndVertical();
    }

    // anchor: left-pane
    private void DrawLeftPathPane(RoadAuthoring road, bool stacked, float fixedWidth = 0f)
    {
        if (!stacked) EditorGUILayout.BeginVertical(GUILayout.Width(fixedWidth));
        else EditorGUILayout.BeginVertical();

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.LabelField("paths", headerStyle);
        GUILayout.FlexibleSpace();

        if (GUILayout.Button("add", miniButtonStyle, GUILayout.Width(54), GUILayout.Height(20)))
        {
            AddNewPath(road);
            ApplyAndExitGUI();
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
        else
            EditorGUILayout.HelpBox("movePaths list not found. check field name: movePaths.", MessageType.Warning);

        EditorGUILayout.EndVertical();
    }

    // anchor: right-pane
    private void DrawRightSelectedPane(RoadAuthoring road)
    {
        EditorGUILayout.BeginVertical();

        int pathCount = (movePathsProp != null) ? movePathsProp.arraySize : 0;
        if (pathCount == 0)
        {
            EditorGUILayout.HelpBox("no paths yet. click 'add'.", MessageType.Info);
            EditorGUILayout.EndVertical();
            return;
        }

        activePathIndex = Mathf.Clamp(activePathIndex, 0, pathCount - 1);
        if (pathsList != null) pathsList.index = activePathIndex;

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

    // anchor: selected-header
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

        float viewW = EditorGUIUtility.currentViewWidth;
        bool narrow = viewW < 560f;

        if (narrow)
        {
            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("focus path", miniButtonStyle, GUILayout.Height(20)))
                FocusPathNodes(movePathsProp.GetArrayElementAtIndex(activePathIndex).FindPropertyRelative("moveNodeTransforms"));
            EditorGUILayout.EndHorizontal();

            EditorGUILayout.BeginHorizontal();
            if (DangerButton("delete path", miniButtonStyle, GUILayout.Height(20)))
            {
                if (EditorUtility.DisplayDialog(
                    "delete path?",
                    "this removes the path entry (it will not delete node gameobjects).",
                    "delete",
                    "cancel"))
                {
                    DeletePath(road, activePathIndex);
                    ApplyAndExitGUI();
                }
            }
            EditorGUILayout.EndHorizontal();
        }
        else
        {
            EditorGUILayout.BeginHorizontal();
            GUILayout.FlexibleSpace();

            if (GUILayout.Button("focus path", miniButtonStyle, GUILayout.Width(92), GUILayout.Height(20)))
                FocusPathNodes(movePathsProp.GetArrayElementAtIndex(activePathIndex).FindPropertyRelative("moveNodeTransforms"));

            if (DangerButton("delete path", miniButtonStyle, GUILayout.Width(92), GUILayout.Height(20)))
            {
                if (EditorUtility.DisplayDialog(
                    "delete path?",
                    "this removes the path entry (it will not delete node gameobjects).",
                    "delete",
                    "cancel"))
                {
                    DeletePath(road, activePathIndex);
                    ApplyAndExitGUI();
                }
            }

            EditorGUILayout.EndHorizontal();
        }
    }

    // anchor: selected-settings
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

        float viewW = EditorGUIUtility.currentViewWidth;
        bool narrow = viewW < 520f;

        if (narrow)
        {
            EditorGUILayout.PropertyField(fromProp, new GUIContent("from"));
            EditorGUILayout.PropertyField(toProp, new GUIContent("to"));
        }
        else
        {
            EditorGUILayout.BeginHorizontal();
            EditorGUILayout.PropertyField(fromProp, new GUIContent("from"));
            EditorGUILayout.PropertyField(toProp, new GUIContent("to"));
            EditorGUILayout.EndHorizontal();
        }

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

        float viewW = EditorGUIUtility.currentViewWidth;
        bool narrow = viewW < 600f;
        bool veryNarrow = viewW < 480f;

        EditorGUILayout.BeginVertical("box");
        EditorGUILayout.LabelField("node actions", EditorStyles.boldLabel);

        if (narrow)
        {
            EditorGUILayout.BeginHorizontal();
            appendCount = Mathf.Clamp(EditorGUILayout.IntField(appendCount, GUILayout.Width(48)), 1, 64);
            EditorGUILayout.LabelField("append count", GUILayout.Width(90));
            GUILayout.FlexibleSpace();
            EditorGUILayout.EndHorizontal();

            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("append", bigButtonStyle, GUILayout.Height(24)))
            {
                for (int i = 0; i < appendCount; i++)
                    AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, -1);

                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            EditorGUI.BeginDisabledGroup(selT == null);
            if (GUILayout.Button("insert after", bigButtonStyle, GUILayout.Height(24)))
            {
                AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, sel);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
            EditorGUI.EndDisabledGroup();
            EditorGUILayout.EndHorizontal();
        }
        else
        {
            EditorGUILayout.BeginHorizontal();
            appendCount = Mathf.Clamp(EditorGUILayout.IntField(appendCount, GUILayout.Width(48)), 1, 64);
            EditorGUILayout.LabelField("append count", GUILayout.Width(90));
            GUILayout.FlexibleSpace();

            if (GUILayout.Button("append", bigButtonStyle, GUILayout.Height(24), GUILayout.Width(90)))
            {
                for (int i = 0; i < appendCount; i++)
                    AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, -1);

                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            EditorGUI.BeginDisabledGroup(selT == null);
            if (GUILayout.Button("insert after", bigButtonStyle, GUILayout.Height(24), GUILayout.Width(110)))
            {
                AppendNewNodeAt(road, activePathIndex, pathName, nodesProp, sel);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
            EditorGUI.EndDisabledGroup();

            EditorGUILayout.EndHorizontal();
        }

        EditorGUILayout.Space(4);

        if (veryNarrow)
        {
            if (GUILayout.Button("auto orient", miniButtonStyle, GUILayout.Height(22)))
            {
                AutoOrientNodesAlongPath(road, nodesProp);
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("rename nodes", miniButtonStyle, GUILayout.Height(22)))
            {
                RenameNodes(road, activePathIndex, nodesProp);
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("clear nulls", miniButtonStyle, GUILayout.Height(22)))
            {
                ClearNulls(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (GUILayout.Button("reverse", miniButtonStyle, GUILayout.Height(22)))
            {
                ReverseNodes(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("remove last", miniButtonStyle, GUILayout.Height(22)))
            {
                RemoveLastNode(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
        }
        else if (narrow)
        {
            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("auto orient", miniButtonStyle, GUILayout.Height(22)))
            {
                AutoOrientNodesAlongPath(road, nodesProp);
                SceneView.RepaintAll();
            }
            if (GUILayout.Button("rename nodes", miniButtonStyle, GUILayout.Height(22)))
            {
                RenameNodes(road, activePathIndex, nodesProp);
                SceneView.RepaintAll();
            }
            EditorGUILayout.EndHorizontal();

            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("clear nulls", miniButtonStyle, GUILayout.Height(22)))
            {
                ClearNulls(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
            if (GUILayout.Button("reverse", miniButtonStyle, GUILayout.Height(22)))
            {
                ReverseNodes(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
            }
            if (GUILayout.Button("remove last", miniButtonStyle, GUILayout.Height(22)))
            {
                RemoveLastNode(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
            EditorGUILayout.EndHorizontal();
        }
        else
        {
            EditorGUILayout.BeginHorizontal();

            if (GUILayout.Button("auto orient", miniButtonStyle, GUILayout.Height(22)))
            {
                AutoOrientNodesAlongPath(road, nodesProp);
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("rename nodes", miniButtonStyle, GUILayout.Height(22)))
            {
                RenameNodes(road, activePathIndex, nodesProp);
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("clear nulls", miniButtonStyle, GUILayout.Height(22)))
            {
                ClearNulls(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (GUILayout.Button("reverse", miniButtonStyle, GUILayout.Height(22)))
            {
                ReverseNodes(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
            }

            if (GUILayout.Button("remove last", miniButtonStyle, GUILayout.Height(22)))
            {
                RemoveLastNode(road, nodesProp);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            EditorGUILayout.EndHorizontal();
        }

        EditorGUILayout.Space(6);

        EditorGUI.BeginDisabledGroup(selT == null);

        if (veryNarrow)
        {
            if (GUILayout.Button("focus selected", GUILayout.Height(22)))
                FocusTransform(selT);

            if (DangerButton("del ref", GUILayout.Height(22)))
            {
                Undo.RecordObject(road, "delete move node ref");
                RemoveArrayElementAt(nodesProp, sel);
                selectedNode[activePathIndex] = -1;
                MarkDirty(road);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (DangerButton("del go", GUILayout.Height(22)))
            {
                TryDeleteSelectedNodeGameObject(road, nodesProp, sel);
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
        }
        else if (narrow)
        {
            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("focus selected", GUILayout.Height(22)))
                FocusTransform(selT);
            EditorGUILayout.EndHorizontal();

            EditorGUILayout.BeginHorizontal();
            if (DangerButton("del ref", GUILayout.Height(22)))
            {
                Undo.RecordObject(road, "delete move node ref");
                RemoveArrayElementAt(nodesProp, sel);
                selectedNode[activePathIndex] = -1;
                MarkDirty(road);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (DangerButton("del go", GUILayout.Height(22)))
            {
                TryDeleteSelectedNodeGameObject(road, nodesProp, sel);
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
            EditorGUILayout.EndHorizontal();
        }
        else
        {
            EditorGUILayout.BeginHorizontal();

            if (GUILayout.Button("focus selected", GUILayout.Height(22)))
                FocusTransform(selT);

            if (DangerButton("del ref", GUILayout.Height(22)))
            {
                Undo.RecordObject(road, "delete move node ref");
                RemoveArrayElementAt(nodesProp, sel);
                selectedNode[activePathIndex] = -1;
                MarkDirty(road);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (DangerButton("del go", GUILayout.Height(22)))
            {
                TryDeleteSelectedNodeGameObject(road, nodesProp, sel);
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            EditorGUILayout.EndHorizontal();
        }

        EditorGUI.EndDisabledGroup();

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

    // anchor: advanced
    private void DrawAdvancedSection(RoadAuthoring road, SerializedProperty nodesProp)
    {
        showAdvanced = EditorGUILayout.Foldout(showAdvanced, "advanced", true);
        if (!showAdvanced)
            return;

        DrawSceneToolsSection();
        EditorGUILayout.Space(6);
        DrawVisualSection();
        EditorGUILayout.Space(6);
        DrawTransformToolsSection(road);
        EditorGUILayout.Space(6);
        DrawMoveCopySection(road, nodesProp);
    }

    private void DrawSceneToolsSection()
    {
        showSceneTools = EditorGUILayout.Foldout(showSceneTools, "scene tools", true);
        if (!showSceneTools)
            return;

        EditorGUILayout.BeginVertical("box");

        float viewW = EditorGUIUtility.currentViewWidth;
        bool narrow = viewW < 640f;

        if (narrow)
        {
            sceneToolsEnabled = EditorGUILayout.ToggleLeft("enabled", sceneToolsEnabled);
            sceneDrawAllPaths = EditorGUILayout.ToggleLeft("draw all paths", sceneDrawAllPaths);
            sceneClickableNodes = EditorGUILayout.ToggleLeft("clickable nodes", sceneClickableNodes);
            sceneLabels = EditorGUILayout.ToggleLeft("labels", sceneLabels);
        }
        else
        {
            EditorGUILayout.BeginHorizontal();
            sceneToolsEnabled = EditorGUILayout.ToggleLeft("enabled", sceneToolsEnabled, GUILayout.Width(90));
            sceneDrawAllPaths = EditorGUILayout.ToggleLeft("draw all paths", sceneDrawAllPaths, GUILayout.Width(120));
            sceneClickableNodes = EditorGUILayout.ToggleLeft("clickable nodes", sceneClickableNodes, GUILayout.Width(130));
            sceneLabels = EditorGUILayout.ToggleLeft("labels", sceneLabels, GUILayout.Width(70));
            EditorGUILayout.EndHorizontal();
        }

        EditorGUILayout.LabelField("tip: click nodes in scene to select. selected node highlights.", smallMutedStyle);

        EditorGUILayout.EndVertical();
    }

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

    private void DrawTransformToolsSection(RoadAuthoring road)
    {
        showTransformTools = EditorGUILayout.Foldout(showTransformTools, "transform tools", true);
        if (!showTransformTools)
            return;

        EditorGUILayout.BeginVertical("box");
        EditorGUILayout.LabelField("mirror active path (creates a new path)", smallMutedStyle);

        float viewW = EditorGUIUtility.currentViewWidth;
        bool narrow = viewW < 520f;

        if (narrow)
        {
            if (GUILayout.Button("mirror x", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.X);
                ApplyAndExitGUI();
            }
            if (GUILayout.Button("mirror y", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.Y);
                ApplyAndExitGUI();
            }
            if (GUILayout.Button("mirror z", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.Z);
                ApplyAndExitGUI();
            }
        }
        else
        {
            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("mirror x", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.X);
                ApplyAndExitGUI();
            }
            if (GUILayout.Button("mirror y", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.Y);
                ApplyAndExitGUI();
            }
            if (GUILayout.Button("mirror z", miniButtonStyle, GUILayout.Height(22)))
            {
                MirrorPath(road, activePathIndex, MirrorAxis.Z);
                ApplyAndExitGUI();
            }
            EditorGUILayout.EndHorizontal();
        }

        EditorGUILayout.EndVertical();
    }

    private void DrawMoveCopySection(RoadAuthoring road, SerializedProperty fromNodes)
    {
        showMoveCopy = EditorGUILayout.Foldout(showMoveCopy, "move/copy selected node", true);
        if (!showMoveCopy)
            return;

        EditorGUILayout.BeginVertical("box");

        int sel = GetSelectedNodeIndex(activePathIndex, fromNodes.arraySize);
        Transform selT = GetNodeAt(fromNodes, sel);

        if (movePathsProp.arraySize < 2)
        {
            EditorGUILayout.LabelField("need at least 2 paths.", smallMutedStyle);
            EditorGUILayout.EndVertical();
            return;
        }

        EditorGUI.BeginDisabledGroup(selT == null);

        int[] otherPaths = GetOtherPathIndices(activePathIndex);
        string[] otherLabels = GetOtherPathLabels(activePathIndex);

        int choice = Mathf.Clamp(moveTargetChoice[activePathIndex], 0, Mathf.Max(0, otherPaths.Length - 1));
        EditorGUILayout.LabelField("target path", EditorStyles.boldLabel);
        choice = EditorGUILayout.Popup(choice, otherLabels);
        moveTargetChoice[activePathIndex] = choice;

        int toPathIndex = otherPaths.Length > 0 ? otherPaths[choice] : -1;

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("move", miniButtonStyle, GUILayout.Height(20)))
        {
            MoveSelectedNodeToPath(road, activePathIndex, toPathIndex);
            ApplyAndExitGUI();
        }

        if (GUILayout.Button("copy", miniButtonStyle, GUILayout.Height(20)))
        {
            CopySelectedNodeToPath(road, activePathIndex, toPathIndex);
            ApplyAndExitGUI();
        }
        EditorGUILayout.EndHorizontal();

        EditorGUI.EndDisabledGroup();

        EditorGUILayout.EndVertical();
    }

    // anchor: paths-list
    private void BuildPathsList()
    {
        if (movePathsProp == null)
        {
            pathsList = null;
            return;
        }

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
            SceneView.RepaintAll();
        };

        pathsList.onReorderCallback = list =>
        {
            for (int i = 0; i < selectedNode.Count; i++) selectedNode[i] = -1;
            for (int i = 0; i < moveTargetChoice.Count; i++) moveTargetChoice[i] = 0;

            MarkDirty((RoadAuthoring)target);

            activePathIndex = Mathf.Clamp(list.index, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            RebuildNodesList();
            Repaint();
            SceneView.RepaintAll();
        };

        pathsList.elementHeight = 22f;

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

            Color old = GUI.color;
            if (!match)
                GUI.color = new Color(old.r, old.g, old.b, 0.35f);

            Rect bar = new Rect(rect.x, rect.y + 2, 6, rect.height - 4);
            EditorGUI.DrawRect(bar, c);

            Rect content = new Rect(rect.x + 10, rect.y + 1, rect.width - 10, rect.height - 2);

            float btnW = 36;
            float gap = 4;

            Rect delR = new Rect(content.xMax - btnW, content.y, btnW, content.height);
            Rect dupR = new Rect(delR.x - gap - btnW, content.y, btnW, content.height);

            Rect labelR = new Rect(content.x, content.y, content.width - (btnW * 2 + gap * 2), content.height);

            string warn = nulls > 0 ? "  (!)" : "";
            EditorGUI.LabelField(labelR, $"{title}  [{dirs}]  ({nonNull}/{total}){warn}");

            GUI.color = old;

            if (GUI.Button(dupR, "dup"))
            {
                DuplicatePath((RoadAuthoring)target, index);
                ApplyAndExitGUI();
            }

            if (DangerButtonRect("del", delR))
            {
                if (EditorUtility.DisplayDialog(
                    "delete path?",
                    "this removes the path entry (it will not delete node gameobjects).",
                    "delete",
                    "cancel"))
                {
                    DeletePath((RoadAuthoring)target, index);
                    ApplyAndExitGUI();
                }
            }
        };

        if (pathsList.index < 0 && movePathsProp.arraySize > 0)
            pathsList.index = 0;
    }

    // anchor: nodes-list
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

        nodesList.onReorderCallback = list =>
        {
            selectedNode[activePathIndex] = Mathf.Clamp(list.index, 0, Mathf.Max(0, nodesProp.arraySize - 1));
            MarkDirty((RoadAuthoring)target);
            Repaint();
            SceneView.RepaintAll();
        };

        nodesList.elementHeight = 20f;

        nodesList.drawElementCallback = (rect, index, isActive, isFocused) =>
        {
            SerializedProperty elem = nodesProp.GetArrayElementAtIndex(index);
            Transform t = elem.objectReferenceValue as Transform;

            Rect r = new Rect(rect.x, rect.y + 1, rect.width, rect.height - 2);

            float pingW = 44;
            float delW = 44;
            float plusW = 34;
            float gap = 4;

            Rect delR = new Rect(r.xMax - delW, r.y, delW, r.height);
            Rect pingR = new Rect(delR.x - gap - pingW, r.y, pingW, r.height);
            Rect plusR = new Rect(pingR.x - gap - plusW, r.y, plusW, r.height);
            Rect objR = new Rect(r.x, r.y, plusR.x - r.x - gap, r.height);

            int refCount = (t != null) ? CountTransformRefs(t) : 0;
            string label = (refCount > 1) ? $"[{index}] (refs:{refCount})" : $"[{index}]";

            EditorGUI.PropertyField(objR, elem, new GUIContent(label));

            EditorGUI.BeginDisabledGroup(t == null);

            if (GUI.Button(plusR, "+"))
            {
                SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
                AppendNewNodeAt((RoadAuthoring)target, activePathIndex, nameProp.stringValue, nodesProp, index);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }

            if (GUI.Button(pingR, "ping"))
                FocusTransform(t);

            EditorGUI.EndDisabledGroup();

            if (DangerButtonRect("del", delR))
            {
                Undo.RecordObject((RoadAuthoring)target, "delete move node ref");
                RemoveArrayElementAt(nodesProp, index);

                int curSel = selectedNode[activePathIndex];
                if (curSel == index) selectedNode[activePathIndex] = -1;
                else if (curSel > index) selectedNode[activePathIndex] = curSel - 1;

                MarkDirty((RoadAuthoring)target);
                RebuildNodesList();
                SceneView.RepaintAll();
                ApplyAndExitGUI();
            }
        };

        if (nodesList.index < 0 && nodesProp.arraySize > 0)
            nodesList.index = 0;
    }

    // anchor: scene-gui
    private void DuringSceneGUI(SceneView sv)
    {
        if (!sceneToolsEnabled)
            return;

        serializedObject.UpdateIfRequiredOrScript();

        RoadAuthoring road = (RoadAuthoring)target;
        if (road == null || movePathsProp == null)
            return;

        int pathCount = movePathsProp.arraySize;
        if (pathCount == 0)
            return;

        if (drawGizmosProp != null && !drawGizmosProp.boolValue)
            return;

        int start = sceneDrawAllPaths ? 0 : Mathf.Clamp(activePathIndex, 0, pathCount - 1);
        int end = sceneDrawAllPaths ? pathCount : start + 1;

        float alpha = (gizmoAlphaProp != null) ? gizmoAlphaProp.floatValue : 0.6f;
        float tickLen = (gizmoForwardTickLengthProp != null) ? gizmoForwardTickLengthProp.floatValue : 0.75f;
        float worldNodeRadius = (gizmoNodeSphereRadiusProp != null) ? gizmoNodeSphereRadiusProp.floatValue : 0.25f;

        Event e = Event.current;

        if (sceneClickableNodes && e.type == EventType.Layout)
            HandleUtility.AddDefaultControl(GUIUtility.GetControlID(FocusType.Passive));

        bool wantClick = sceneClickableNodes && e.type == EventType.MouseDown && e.button == 0 && !e.alt;

        float bestDist = 999999f;
        int bestPath = -1;
        int bestNode = -1;

        for (int p = start; p < end; p++)
        {
            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(p);
            SerializedProperty useColorProp = pathProp.FindPropertyRelative("useCustomColor");
            SerializedProperty colorProp = pathProp.FindPropertyRelative("gizmoColor");
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

            Color c = (useColorProp != null && useColorProp.boolValue && colorProp != null) ? colorProp.colorValue : RoadAuthoring.ColorFromIndex(p);
            c.a = Mathf.Clamp01(alpha);

            Vector3 prevPos = Vector3.zero;
            bool hasPrev = false;

            for (int i = 0; i < nodesProp.arraySize; i++)
            {
                Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
                if (t == null)
                    continue;

                Vector3 pos = t.position;
                float size = HandleUtility.GetHandleSize(pos);
                float radius = Mathf.Max(0.02f, worldNodeRadius) * size;

                bool isSelected = (p == activePathIndex && i == GetSelectedNodeIndex(activePathIndex, nodesProp.arraySize));
                Color drawC = isSelected ? Color.white : c;

                Handles.color = drawC;
                Handles.SphereHandleCap(0, pos, Quaternion.identity, radius, EventType.Repaint);

                Handles.color = c;
                Handles.DrawLine(pos, pos + (t.forward * tickLen));

                if (hasPrev)
                    Handles.DrawLine(prevPos, pos);

                if (sceneLabels)
                {
                    Handles.color = new Color(1f, 1f, 1f, 0.9f);
                    Handles.Label(pos + Vector3.up * (radius * 1.2f), $"{p}:{i}");
                }

                if (wantClick)
                {
                    float d = HandleUtility.DistanceToCircle(pos, radius);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestPath = p;
                        bestNode = i;
                    }
                }

                prevPos = pos;
                hasPrev = true;
            }
        }

        if (wantClick && bestPath >= 0 && bestNode >= 0 && bestDist < 12f)
        {
            activePathIndex = bestPath;
            if (pathsList != null) pathsList.index = activePathIndex;

            EnsureStateSize(movePathsProp.arraySize);

            selectedNode[activePathIndex] = bestNode;
            RebuildNodesList();

            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(activePathIndex);
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");
            Transform t = GetNodeAt(nodesProp, bestNode);

            if (t != null)
            {
                Selection.activeObject = t.gameObject;
                EditorGUIUtility.PingObject(t.gameObject);
            }

            e.Use();
            Repaint();
        }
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

        activePathIndex = idx;
        if (pathsList != null) pathsList.index = activePathIndex;

        MarkDirty(road);

        RebuildNodesList();
        SceneView.RepaintAll();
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

        activePathIndex = newIndex;
        if (pathsList != null) pathsList.index = activePathIndex;

        MarkDirty(road);

        RebuildNodesList();
        SceneView.RepaintAll();
    }

    private void DeletePath(RoadAuthoring road, int index)
    {
        Undo.RecordObject(road, "delete move path");
        movePathsProp.DeleteArrayElementAtIndex(index);

        if (index >= 0 && index < selectedNode.Count) selectedNode.RemoveAt(index);
        if (index >= 0 && index < moveTargetChoice.Count) moveTargetChoice.RemoveAt(index);

        activePathIndex = Mathf.Clamp(activePathIndex, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
        if (pathsList != null) pathsList.index = activePathIndex;

        MarkDirty(road);

        RebuildNodesList();
        SceneView.RepaintAll();
    }

    // anchor: node-ops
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
        Undo.SetTransformParent(t, toContainer, "move move node to path");

        RemoveArrayElementAt(fromNodes, sel);
        InsertObjectRef(toNodes, toNodes.arraySize, t);

        selectedNode[fromPathIndex] = -1;
        selectedNode[toPathIndex] = toNodes.arraySize - 1;

        activePathIndex = toPathIndex;
        if (pathsList != null) pathsList.index = activePathIndex;

        MarkDirty(road);

        RebuildNodesList();
        SceneView.RepaintAll();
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

        activePathIndex = toPathIndex;
        if (pathsList != null) pathsList.index = activePathIndex;

        MarkDirty(road);

        RebuildNodesList();
        SceneView.RepaintAll();
        Selection.activeGameObject = nodeGo;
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

    private static void RemoveLastNode(RoadAuthoring road, SerializedProperty nodesProp)
    {
        Undo.RecordObject(road, "remove last move node ref");

        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue != null)
            {
                RemoveArrayElementAt(nodesProp, i);
                MarkDirty(road);
                return;
            }
        }
    }

    private static void AutoOrientNodesAlongPath(RoadAuthoring road, SerializedProperty nodesProp)
    {
        Undo.RecordObject(road, "auto orient move nodes");

        Transform prev = null;
        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            Undo.RecordObject(t, "auto orient move nodes");

            Transform next = null;
            for (int j = i + 1; j < nodesProp.arraySize; j++)
            {
                next = nodesProp.GetArrayElementAtIndex(j).objectReferenceValue as Transform;
                if (next != null) break;
            }

            Vector3 fwd;
            if (next != null)
                fwd = (next.position - t.position);
            else if (prev != null)
                fwd = (t.position - prev.position);
            else
                fwd = road.transform.forward;

            if (fwd.sqrMagnitude > 1e-8f)
                t.rotation = Quaternion.LookRotation(fwd.normalized, road.transform.up);

            prev = t;
        }

        MarkDirty(road);
    }

    private static void RenameNodes(RoadAuthoring road, int pathIndex, SerializedProperty nodesProp)
    {
        Undo.RecordObject(road, "rename move nodes");

        int k = 0;
        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null) continue;

            Undo.RecordObject(t, "rename move nodes");
            t.name = $"MoveNode_{pathIndex}_{k}";
            k++;
        }

        MarkDirty(road);
    }

    private void TryDeleteSelectedNodeGameObject(RoadAuthoring road, SerializedProperty nodesProp, int index)
    {
        Transform t = GetNodeAt(nodesProp, index);
        if (t == null)
            return;

        if (!EditorUtility.DisplayDialog(
            "delete node gameobject?",
            "this will remove references to this node from all paths, then delete the gameobject.",
            "delete",
            "cancel"))
            return;

        Undo.RecordObject(road, "delete move node gameobject");

        RemoveTransformReferencesFromAllPaths(t);

        Undo.DestroyObjectImmediate(t.gameObject);

        selectedNode[activePathIndex] = -1;
        MarkDirty(road);
        RebuildNodesList();
    }

    private void RemoveTransformReferencesFromAllPaths(Transform t)
    {
        for (int p = 0; p < movePathsProp.arraySize; p++)
        {
            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(p);
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

            for (int i = nodesProp.arraySize - 1; i >= 0; i--)
            {
                Transform cur = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
                if (cur == t)
                    RemoveArrayElementAt(nodesProp, i);
            }
        }
    }

    // anchor: mirror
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

        activePathIndex = newPathIndex;
        if (pathsList != null) pathsList.index = activePathIndex;

        selectedNode[activePathIndex] = (created > 0) ? 0 : -1;
        moveTargetChoice[activePathIndex] = 0;

        MarkDirty(road);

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

    // anchor: container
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
        if (nodesProp == null || !nodesProp.isArray)
            return null;

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null)
                continue;

            Transform cur = t;
            while (cur != null && cur.parent != null)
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
        safeName = SanitizeName(safeName);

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

    private static string SanitizeName(string s)
    {
        s = s.Replace("/", "_").Replace("\\", "_").Replace(":", "_").Replace("*", "_").Replace("?", "_").Replace("\"", "_").Replace("<", "_").Replace(">", "_").Replace("|", "_");
        return s;
    }

    // anchor: focus
    private static void FocusTransform(Transform t)
    {
        if (t == null) return;
        Selection.activeObject = t.gameObject;
        EditorGUIUtility.PingObject(t.gameObject);
        SceneView.lastActiveSceneView?.FrameSelected();
    }

    private void FocusPathNodes(SerializedProperty nodesProp)
    {
        if (nodesProp == null || nodesProp.arraySize == 0)
        {
            Selection.activeObject = ((RoadAuthoring)target).gameObject;
            SceneView.lastActiveSceneView?.FrameSelected();
            return;
        }

        Transform last = GetLastNonNull(nodesProp);
        if (last != null)
            FocusTransform(last);
        else
        {
            Selection.activeObject = ((RoadAuthoring)target).gameObject;
            SceneView.lastActiveSceneView?.FrameSelected();
        }
    }

    // anchor: search
    private bool MatchesSearch(string title, string dirs)
    {
        if (string.IsNullOrEmpty(pathSearch))
            return true;

        string s = pathSearch.Trim();
        if (string.IsNullOrEmpty(s))
            return true;

        s = s.ToLowerInvariant();

        if (title != null && title.ToLowerInvariant().Contains(s))
            return true;

        if (dirs != null && dirs.ToLowerInvariant().Contains(s))
            return true;

        return false;
    }

    // anchor: misc
    private static bool DangerButtonRect(string label, Rect rect)
    {
        Color old = GUI.backgroundColor;
        GUI.backgroundColor = new Color(1f, 0.45f, 0.45f, 1f);
        bool pressed = GUI.Button(rect, label);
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

    // anchor: array-delete (final, version-proof)
    private static void RemoveArrayElementAt(SerializedProperty arrayProp, int index)
    {
        if (!arrayProp.isArray) return;
        if (index < 0 || index >= arrayProp.arraySize) return;

        int oldSize = arrayProp.arraySize;
        arrayProp.DeleteArrayElementAtIndex(index);

        if (arrayProp.arraySize == oldSize && index < arrayProp.arraySize)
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
        if (t == null || movePathsProp == null) return 0;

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

    private void EnsureStateSize(int pathCount)
    {
        while (selectedNode.Count < pathCount) selectedNode.Add(-1);
        while (moveTargetChoice.Count < pathCount) moveTargetChoice.Add(0);

        while (selectedNode.Count > pathCount) selectedNode.RemoveAt(selectedNode.Count - 1);
        while (moveTargetChoice.Count > pathCount) moveTargetChoice.RemoveAt(moveTargetChoice.Count - 1);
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

    private void ApplyAndExitGUI()
    {
        serializedObject.ApplyModifiedProperties();
        GUIUtility.ExitGUI();
    }
}
#endif
