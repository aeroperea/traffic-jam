// this was changed
// RoadAuthoringEditor.cs (put this in an Editor/ folder)
#if UNITY_EDITOR
using System.Collections.Generic;
using UnityEditor;
using UnityEditorInternal;
using UnityEditor.SceneManagement;
using UnityEngine;

[CustomEditor(typeof(RoadAuthoring))]
public class RoadAuthoringEditor : Editor
{
    private const string dragKey = "road_authoring_move_node_drag";

    private enum MirrorAxis { LocalX, LocalY, LocalZ }

    private class MoveNodeDragPayload
    {
        public RoadAuthoring road;
        public int fromPathIndex;
        public int fromNodeIndex;
        public Transform node;
    }

    private SerializedProperty roadTypeProp;
    private SerializedProperty speedLimitProp;
    private SerializedProperty appendSpacingProp;
    private SerializedProperty movePathsProp;

    private ReorderableList pathList;
    private ReorderableList nodeList;

    private int selectedPathIndex = 0;
    private int selectedNodeIndex = -1;

    private string search = "";
    private int appendCount = 1;

    private bool forceStackedLayout = false;
    private const float autoStackThreshold = 900f;

    private readonly Dictionary<Transform, int> refCounts = new Dictionary<Transform, int>(256);

    private GUIStyle subtleLabel;

    private static readonly Color dangerBg = new Color(0.45f, 0.15f, 0.15f, 1f);

    private void OnEnable()
    {
        roadTypeProp = serializedObject.FindProperty("roadType");
        speedLimitProp = serializedObject.FindProperty("speedLimit");
        appendSpacingProp = serializedObject.FindProperty("appendSpacing");
        movePathsProp = serializedObject.FindProperty("movePaths");

        BuildPathList();
        ClampSelection();
        BuildNodeListForSelectedPath();
    }

    public override void OnInspectorGUI()
    {
        EnsureStyles();

        serializedObject.Update();

        ClampSelection();
        RebuildRefCounts();

        DrawTop();
        EditorGUILayout.Space(6);
        DrawLayoutToggle();
        EditorGUILayout.Space(6);

        bool stacked = forceStackedLayout || EditorGUIUtility.currentViewWidth < autoStackThreshold;

        if (stacked)
        {
            DrawPathsSection();
            EditorGUILayout.Space(8);
            DrawSelectedPathSection();
        }
        else
        {
            EditorGUILayout.BeginHorizontal();

            EditorGUILayout.BeginVertical(GUILayout.MinWidth(320));
            DrawPathsSection();
            EditorGUILayout.EndVertical();

            EditorGUILayout.Space(8);

            EditorGUILayout.BeginVertical();
            DrawSelectedPathSection();
            EditorGUILayout.EndVertical();

            EditorGUILayout.EndHorizontal();
        }

        serializedObject.ApplyModifiedProperties();
    }

    // anchor: top
    private void DrawTop()
    {
        EditorGUILayout.LabelField("road", EditorStyles.boldLabel);

        if (roadTypeProp != null) EditorGUILayout.PropertyField(roadTypeProp, new GUIContent("road type"));
        if (speedLimitProp != null) EditorGUILayout.PropertyField(speedLimitProp, new GUIContent("speed limit (km/h)"));
        EditorGUILayout.PropertyField(serializedObject.FindProperty(nameof(RoadAuthoring.closedDirection)));
        if (appendSpacingProp != null) EditorGUILayout.PropertyField(appendSpacingProp, new GUIContent("append spacing"));
    }

    // anchor: layout-toggle
    private void DrawLayoutToggle()
    {
        EditorGUILayout.BeginVertical("box");
        forceStackedLayout = EditorGUILayout.ToggleLeft("force stacked layout", forceStackedLayout);
        EditorGUILayout.LabelField($"auto stacks < {autoStackThreshold:0}px", subtleLabel);
        EditorGUILayout.LabelField("tip: stacked layout keeps everything reachable on smaller inspector widths.", subtleLabel);
        EditorGUILayout.EndVertical();
    }

    // anchor: paths-section
    private void DrawPathsSection()
    {
        if (movePathsProp == null)
        {
            EditorGUILayout.HelpBox("missing serialized field: movePaths", MessageType.Error);
            return;
        }

        EditorGUILayout.BeginVertical("box");

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.LabelField("paths", EditorStyles.boldLabel);
        GUILayout.FlexibleSpace();

        if (GUILayout.Button("add", GUILayout.Width(64)))
            AddPath();

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(4);

        EditorGUILayout.BeginHorizontal();
        search = EditorGUILayout.TextField(search);
        if (GUILayout.Button("x", GUILayout.Width(24)))
            search = "";
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.LabelField("tip: drag ≡ from nodes onto a path row to move; ctrl/cmd to copy.", subtleLabel);
        EditorGUILayout.LabelField("tip: search dims non-matches (reorder stays stable).", subtleLabel);

        EditorGUILayout.Space(6);

        if (pathList == null)
            BuildPathList();

        pathList.DoLayoutList();

        EditorGUILayout.EndVertical();
    }

    // anchor: selected-path-section
    private void DrawSelectedPathSection()
    {
        if (movePathsProp == null || movePathsProp.arraySize == 0)
        {
            EditorGUILayout.HelpBox("no paths yet. click add.", MessageType.Info);
            return;
        }

        selectedPathIndex = Mathf.Clamp(selectedPathIndex, 0, movePathsProp.arraySize - 1);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(selectedPathIndex);
        SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
        SerializedProperty fromProp = pathProp.FindPropertyRelative("directionFrom");
        SerializedProperty toProp = pathProp.FindPropertyRelative("directionTo");
        SerializedProperty useColorProp = pathProp.FindPropertyRelative("useCustomColor");
        SerializedProperty colorProp = pathProp.FindPropertyRelative("gizmoColor");
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

        Color previewColor = GetPathColor(selectedPathIndex, useColorProp, colorProp);
        string title = GetPathTitle(selectedPathIndex, nameProp, fromProp, toProp, nodesProp);

        EditorGUILayout.BeginVertical("box");

        DrawPathHeader(title, previewColor);

        EditorGUILayout.Space(6);

        EditorGUILayout.LabelField("path settings", EditorStyles.boldLabel);
        EditorGUILayout.HelpBox("From and to are local edge sides. North is +Z and east is +X. A path driving forward goes from south to north.", MessageType.None);
        EditorGUILayout.PropertyField(nameProp, new GUIContent("name"));
        EditorGUILayout.PropertyField(fromProp, new GUIContent("from"));
        EditorGUILayout.PropertyField(toProp, new GUIContent("to"));

        EditorGUILayout.BeginHorizontal();
        EditorGUILayout.PropertyField(useColorProp, new GUIContent("custom color"), GUILayout.Width(120));
        if (useColorProp.boolValue)
            EditorGUILayout.PropertyField(colorProp, GUIContent.none);
        else
            EditorGUILayout.LabelField("(auto)", subtleLabel, GUILayout.Width(48));
        EditorGUILayout.EndHorizontal();

        DrawColorBar(previewColor);

        EditorGUILayout.Space(10);

        EditorGUILayout.LabelField("node actions", EditorStyles.boldLabel);

        appendCount = Mathf.Max(1, EditorGUILayout.IntField("append count", appendCount));

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("append", GUILayout.Height(24)))
            AppendNodes(nodesProp, afterIndex: -1, count: appendCount);

        bool hasSelectedNode =
            selectedNodeIndex >= 0 &&
            selectedNodeIndex < nodesProp.arraySize &&
            GetNodeAt(nodesProp, selectedNodeIndex) != null;

        EditorGUI.BeginDisabledGroup(!hasSelectedNode);
        if (GUILayout.Button("insert after", GUILayout.Height(24)))
            AppendNodes(nodesProp, afterIndex: selectedNodeIndex, count: appendCount);
        EditorGUI.EndDisabledGroup();
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(4);

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("auto orient", GUILayout.Height(22)))
            AutoOrient(nodesProp);
        if (GUILayout.Button("rename nodes", GUILayout.Height(22)))
            RenameNodes(nodesProp);
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("clear nulls", GUILayout.Height(22)))
            ClearNulls(nodesProp);
        if (GUILayout.Button("reverse", GUILayout.Height(22)))
            Reverse(nodesProp);
        if (GUILayout.Button("remove last", GUILayout.Height(22)))
            RemoveLast(nodesProp);
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(4);

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("make nodes unique", GUILayout.Height(22)))
            MakeNodesUnique(nodesProp);
        if (GUILayout.Button("mirror local x", GUILayout.Height(22)))
            MirrorSelectedPath(MirrorAxis.LocalX);
        if (GUILayout.Button("mirror local y", GUILayout.Height(22)))
            MirrorSelectedPath(MirrorAxis.LocalY);
        if (GUILayout.Button("mirror local z", GUILayout.Height(22)))
            MirrorSelectedPath(MirrorAxis.LocalZ);
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(6);

        EditorGUI.BeginDisabledGroup(!hasSelectedNode);
        if (GUILayout.Button("focus selected", GUILayout.Height(22)))
            FocusTransform(GetNodeAt(nodesProp, selectedNodeIndex));
        EditorGUI.EndDisabledGroup();

        EditorGUILayout.Space(4);

        EditorGUILayout.BeginHorizontal();
        EditorGUI.BeginDisabledGroup(!hasSelectedNode);

        if (DangerButton("del ref", GUILayout.Height(22)))
            DeleteSelectedRef(nodesProp);

        if (DangerButton("del go", GUILayout.Height(22)))
            DeleteSelectedGameObject(nodesProp);

        EditorGUI.EndDisabledGroup();
        EditorGUILayout.EndHorizontal();

        EditorGUILayout.Space(10);

        EditorGUILayout.LabelField($"nodes ({CountNonNull(nodesProp)}/{nodesProp.arraySize})", EditorStyles.boldLabel);
        if (nodeList == null)
            BuildNodeListForSelectedPath();
        nodeList.DoLayoutList();

        EditorGUILayout.Space(10);

        EditorGUILayout.BeginHorizontal();
        if (GUILayout.Button("focus path", GUILayout.Height(22)))
            FocusPath(nodesProp);

        if (DangerButton("delete path", GUILayout.Height(22)))
            DeletePath(selectedPathIndex);

        EditorGUILayout.EndHorizontal();

        EditorGUILayout.EndVertical();
    }

    // anchor: path-header
    private void DrawPathHeader(string title, Color c)
    {
        Rect r = EditorGUILayout.GetControlRect(false, 20);
        Rect bar = new Rect(r.x, r.y, 6, r.height);
        EditorGUI.DrawRect(bar, c);
        r.xMin += 10;
        EditorGUI.LabelField(r, title, EditorStyles.boldLabel);
    }

    private void DrawColorBar(Color c)
    {
        Rect r = EditorGUILayout.GetControlRect(false, 6);
        EditorGUI.DrawRect(r, c);
    }

    private bool DangerButton(string label, params GUILayoutOption[] options)
    {
        Color prev = GUI.backgroundColor;
        GUI.backgroundColor = dangerBg;
        bool pressed = GUILayout.Button(label, options);
        GUI.backgroundColor = prev;
        return pressed;
    }

    // anchor: build-path-list
    private void BuildPathList()
    {
        if (movePathsProp == null)
            return;

        pathList = new ReorderableList(serializedObject, movePathsProp, draggable: true, displayHeader: true, displayAddButton: false, displayRemoveButton: false);

        pathList.drawHeaderCallback = (Rect rect) =>
        {
            EditorGUI.LabelField(rect, "path list (drag to reorder)");
        };

        pathList.elementHeight = EditorGUIUtility.singleLineHeight + 6;

        pathList.onSelectCallback = (ReorderableList list) =>
        {
            selectedPathIndex = Mathf.Clamp(list.index, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            selectedNodeIndex = -1;
            BuildNodeListForSelectedPath();
            Repaint();
        };

        pathList.onReorderCallback = (ReorderableList list) =>
        {
            selectedPathIndex = Mathf.Clamp(list.index, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
            selectedNodeIndex = -1;
            BuildNodeListForSelectedPath();
            MarkDirty();
            Repaint();
        };

        pathList.drawElementCallback = (Rect rect, int index, bool isActive, bool isFocused) =>
        {
            SerializedProperty p = movePathsProp.GetArrayElementAtIndex(index);
            SerializedProperty nameProp = p.FindPropertyRelative("pathName");
            SerializedProperty fromProp = p.FindPropertyRelative("directionFrom");
            SerializedProperty toProp = p.FindPropertyRelative("directionTo");
            SerializedProperty useColorProp = p.FindPropertyRelative("useCustomColor");
            SerializedProperty colorProp = p.FindPropertyRelative("gizmoColor");
            SerializedProperty nodesProp = p.FindPropertyRelative("moveNodeTransforms");

            Color c = GetPathColor(index, useColorProp, colorProp);
            string label = GetPathTitle(index, nameProp, fromProp, toProp, nodesProp);

            bool match = string.IsNullOrEmpty(search) || label.ToLower().Contains(search.ToLower());
            float dim = match ? 1f : 0.2f;

            rect.y += 2;
            rect.height = EditorGUIUtility.singleLineHeight;

            Rect bar = new Rect(rect.x, rect.y, 6, rect.height);
            c.a = 1f;
            EditorGUI.DrawRect(bar, new Color(c.r, c.g, c.b, dim));

            Rect content = new Rect(rect.x + 10, rect.y, rect.width - 10, rect.height);

            float btnW = 38;
            Rect dupR = new Rect(content.xMax - (btnW * 2 + 4), content.y, btnW, content.height);
            Rect delR = new Rect(content.xMax - (btnW), content.y, btnW, content.height);
            Rect textR = new Rect(content.x, content.y, content.width - (btnW * 2 + 8), content.height);

            Color prevGui = GUI.color;
            GUI.color = new Color(prevGui.r, prevGui.g, prevGui.b, dim);
            EditorGUI.LabelField(textR, label);
            GUI.color = prevGui;

            bool copyRefs = Event.current.control || Event.current.command;

            if (GUI.Button(dupR, "dup"))
                DuplicatePath(index, copyRefs);

            {
                Color prev = GUI.backgroundColor;
                GUI.backgroundColor = dangerBg;
                if (GUI.Button(delR, "del"))
                    DeletePath(index);
                GUI.backgroundColor = prev;
            }

            HandleDropOntoPathRow(rect, index);
        };
    }

    // anchor: build-node-list
    private void BuildNodeListForSelectedPath()
    {
        nodeList = null;

        if (movePathsProp == null || movePathsProp.arraySize == 0)
            return;

        selectedPathIndex = Mathf.Clamp(selectedPathIndex, 0, movePathsProp.arraySize - 1);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(selectedPathIndex);
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");
        if (nodesProp == null)
            return;

        nodeList = new ReorderableList(serializedObject, nodesProp, draggable: true, displayHeader: true, displayAddButton: false, displayRemoveButton: false);

        nodeList.drawHeaderCallback = (Rect rect) =>
        {
            EditorGUI.LabelField(rect, "node refs (drag to reorder)");
        };

        nodeList.elementHeight = EditorGUIUtility.singleLineHeight + 6;

        nodeList.onSelectCallback = (ReorderableList list) =>
        {
            selectedNodeIndex = Mathf.Clamp(list.index, -1, Mathf.Max(-1, nodesProp.arraySize - 1));
            Repaint();
        };

        nodeList.onReorderCallback = (ReorderableList list) =>
        {
            selectedNodeIndex = Mathf.Clamp(list.index, -1, Mathf.Max(-1, nodesProp.arraySize - 1));
            MarkDirty();
            Repaint();
        };

        nodeList.drawElementCallback = (Rect rect, int index, bool isActive, bool isFocused) =>
        {
            rect.y += 2;
            rect.height = EditorGUIUtility.singleLineHeight;

            Transform t = GetNodeAt(nodesProp, index);
            int refs = (t != null && refCounts.TryGetValue(t, out int r)) ? r : 0;

            Rect handleR = new Rect(rect.x, rect.y, 18, rect.height);
            Rect labelR = new Rect(rect.x + 20, rect.y, 78, rect.height);
            Rect objR = new Rect(rect.x + 100, rect.y, rect.width - 100 - 118, rect.height);

            Rect addR = new Rect(rect.xMax - 114, rect.y, 26, rect.height);
            Rect pingR = new Rect(rect.xMax - 84, rect.y, 42, rect.height);
            Rect delR = new Rect(rect.xMax - 38, rect.y, 38, rect.height);

            GUI.Label(handleR, "≡");

            if (Event.current.type == EventType.MouseDown && handleR.Contains(Event.current.mousePosition))
            {
                StartNodeDrag(t, selectedPathIndex, index);
                Event.current.Use();
            }

            EditorGUI.LabelField(labelR, $"[{index}] (refs:{refs})");

            EditorGUI.BeginChangeCheck();
            Object newObj = EditorGUI.ObjectField(objR, t, typeof(Transform), true);
            if (EditorGUI.EndChangeCheck())
            {
                Undo.RecordObject(target, "edit move node ref");
                nodesProp.GetArrayElementAtIndex(index).objectReferenceValue = newObj;
                MarkDirty();
            }

            if (GUI.Button(addR, "+"))
                AppendNodes(nodesProp, afterIndex: index, count: 1);

            using (new EditorGUI.DisabledScope(t == null))
            {
                if (GUI.Button(pingR, "ping"))
                    FocusTransform(t);
            }

            {
                Color prev = GUI.backgroundColor;
                GUI.backgroundColor = dangerBg;
                if (GUI.Button(delR, "del"))
                {
                    Undo.RecordObject(target, "delete move node ref");
                    RemoveArrayElementAt(nodesProp, index);
                    if (selectedNodeIndex == index) selectedNodeIndex = -1;
                    else if (selectedNodeIndex > index) selectedNodeIndex--;
                    MarkDirty();
                }
                GUI.backgroundColor = prev;
            }

            HandleDropOntoNodesList(rect, nodesProp, index);
        };

        nodeList.drawFooterCallback = (Rect rect) =>
        {
            Rect dropR = new Rect(rect.x, rect.y + 2, rect.width, rect.height + 10);
            HandleDropOntoNodesList(dropR, nodesProp, insertIndex: nodesProp.arraySize);
        };
    }

    // anchor: drag-start
    private void StartNodeDrag(Transform node, int fromPathIndex, int fromNodeIndex)
    {
        if (node == null)
            return;

        RoadAuthoring road = (RoadAuthoring)target;

        DragAndDrop.PrepareStartDrag();
        DragAndDrop.objectReferences = new Object[] { node };
        DragAndDrop.SetGenericData(dragKey, new MoveNodeDragPayload
        {
            road = road,
            fromPathIndex = fromPathIndex,
            fromNodeIndex = fromNodeIndex,
            node = node
        });

        DragAndDrop.StartDrag("move node");
    }

    // anchor: drag-drop-path-row
    private void HandleDropOntoPathRow(Rect rect, int toPathIndex)
    {
        Event e = Event.current;
        if (e.type != EventType.DragUpdated && e.type != EventType.DragPerform)
            return;

        if (!rect.Contains(e.mousePosition))
            return;

        bool copy = e.control || e.command;

        if (!TryGetDraggedNode(out MoveNodeDragPayload payload, out Transform dragged))
        {
            dragged = GetFirstDraggedTransform();
            payload = null;
        }

        if (dragged == null)
            return;

        DragAndDrop.visualMode = copy ? DragAndDropVisualMode.Copy : DragAndDropVisualMode.Move;

        if (e.type == EventType.DragPerform)
        {
            DragAndDrop.AcceptDrag();

            SerializedProperty toPathProp = movePathsProp.GetArrayElementAtIndex(toPathIndex);
            SerializedProperty toNodes = toPathProp.FindPropertyRelative("moveNodeTransforms");

            if (payload != null && payload.road == (RoadAuthoring)target)
            {
                MoveOrCopyDraggedNode(payload, toPathIndex, toNodes, copy);
            }
            else
            {
                Undo.RecordObject(target, "add move node ref");
                InsertObjectRef(toNodes, toNodes.arraySize, dragged);
                MarkDirty();
            }

            e.Use();
            RebuildRefCounts();
            Repaint();
        }
        else
        {
            e.Use();
        }
    }

    // anchor: drag-drop-nodes-list
    private void HandleDropOntoNodesList(Rect rect, SerializedProperty toNodes, int insertIndex)
    {
        Event e = Event.current;
        if (e.type != EventType.DragUpdated && e.type != EventType.DragPerform)
            return;

        if (!rect.Contains(e.mousePosition))
            return;

        bool copy = e.control || e.command;

        if (!TryGetDraggedNode(out MoveNodeDragPayload payload, out Transform dragged))
        {
            dragged = GetFirstDraggedTransform();
            payload = null;
        }

        if (dragged == null)
            return;

        DragAndDrop.visualMode = copy ? DragAndDropVisualMode.Copy : DragAndDropVisualMode.Move;

        if (e.type == EventType.DragPerform)
        {
            DragAndDrop.AcceptDrag();

            if (payload != null && payload.road == (RoadAuthoring)target)
            {
                MoveOrCopyDraggedNode(payload, selectedPathIndex, toNodes, copy, insertIndex);
            }
            else
            {
                Undo.RecordObject(target, "add move node ref");
                InsertObjectRef(toNodes, Mathf.Clamp(insertIndex, 0, toNodes.arraySize), dragged);
                MarkDirty();
            }

            e.Use();
            RebuildRefCounts();
            Repaint();
        }
        else
        {
            e.Use();
        }
    }

    private void MoveOrCopyDraggedNode(MoveNodeDragPayload payload, int toPathIndex, SerializedProperty toNodes, bool copy, int insertIndex = -1)
    {
        if (payload == null || payload.node == null)
            return;

        if (!copy && payload.fromPathIndex == toPathIndex)
            return;

        RoadAuthoring road = (RoadAuthoring)target;

        SerializedProperty fromPathProp = movePathsProp.GetArrayElementAtIndex(payload.fromPathIndex);
        SerializedProperty fromNodes = fromPathProp.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(target, copy ? "copy move node to path" : "move move node to path");

        Transform toContainer = EnsurePathContainer(road, toPathIndex);

        if (copy)
        {
            Transform clone = CloneNode(payload.node, toContainer);
            int idx = insertIndex < 0 ? toNodes.arraySize : Mathf.Clamp(insertIndex, 0, toNodes.arraySize);
            InsertObjectRef(toNodes, idx, clone);
            selectedPathIndex = toPathIndex;
            selectedNodeIndex = idx;
        }
        else
        {
            int fromIndex = payload.fromNodeIndex;
            if (fromIndex >= 0 && fromIndex < fromNodes.arraySize && (fromNodes.GetArrayElementAtIndex(fromIndex).objectReferenceValue as Transform) == payload.node)
            {
                RemoveArrayElementAt(fromNodes, fromIndex);
            }
            else
            {
                int found = FindTransformIndex(fromNodes, payload.node);
                if (found >= 0) RemoveArrayElementAt(fromNodes, found);
            }

            Undo.SetTransformParent(payload.node, toContainer, "move node to path");

            int idx = insertIndex < 0 ? toNodes.arraySize : Mathf.Clamp(insertIndex, 0, toNodes.arraySize);
            InsertObjectRef(toNodes, idx, payload.node);

            selectedPathIndex = toPathIndex;
            selectedNodeIndex = idx;
        }

        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    private bool TryGetDraggedNode(out MoveNodeDragPayload payload, out Transform node)
    {
        payload = DragAndDrop.GetGenericData(dragKey) as MoveNodeDragPayload;
        node = payload != null ? payload.node : null;
        return node != null;
    }

    private Transform GetFirstDraggedTransform()
    {
        Object[] refs = DragAndDrop.objectReferences;
        if (refs == null) return null;

        for (int i = 0; i < refs.Length; i++)
        {
            if (refs[i] is Transform t)
                return t;

            if (refs[i] is GameObject go)
                return go.transform;
        }

        return null;
    }

    // anchor: add-path
    private void AddPath()
    {
        RoadAuthoring road = (RoadAuthoring)target;

        Undo.RecordObject(target, "add move path");

        int newIndex = movePathsProp.arraySize;
        movePathsProp.arraySize += 1;

        SerializedProperty p = movePathsProp.GetArrayElementAtIndex(newIndex);
        p.FindPropertyRelative("pathName").stringValue = $"path {newIndex}";
        p.FindPropertyRelative("directionFrom").enumValueIndex = (int)RoadDirection.South;
        p.FindPropertyRelative("directionTo").enumValueIndex = 0;

        SerializedProperty useColor = p.FindPropertyRelative("useCustomColor");
        SerializedProperty color = p.FindPropertyRelative("gizmoColor");
        useColor.boolValue = false;
        color.colorValue = RoadAuthoring.ColorFromIndex(newIndex);

        SerializedProperty nodes = p.FindPropertyRelative("moveNodeTransforms");
        nodes.arraySize = 0;

        selectedPathIndex = newIndex;
        selectedNodeIndex = -1;

        EnsurePathContainer(road, newIndex);

        BuildPathList();
        BuildNodeListForSelectedPath();

        MarkDirty();
    }

    // anchor: duplicate-path
    private void DuplicatePath(int srcIndex, bool copyRefs)
    {
        RoadAuthoring road = (RoadAuthoring)target;

        SerializedProperty src = movePathsProp.GetArrayElementAtIndex(srcIndex);
        SerializedProperty srcName = src.FindPropertyRelative("pathName");
        SerializedProperty srcFrom = src.FindPropertyRelative("directionFrom");
        SerializedProperty srcTo = src.FindPropertyRelative("directionTo");
        SerializedProperty srcUseColor = src.FindPropertyRelative("useCustomColor");
        SerializedProperty srcColor = src.FindPropertyRelative("gizmoColor");
        SerializedProperty srcNodes = src.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(target, copyRefs ? "duplicate path (refs)" : "duplicate path (cloned nodes)");

        int newIndex = movePathsProp.arraySize;
        movePathsProp.arraySize += 1;

        SerializedProperty dst = movePathsProp.GetArrayElementAtIndex(newIndex);
        SerializedProperty dstName = dst.FindPropertyRelative("pathName");
        SerializedProperty dstFrom = dst.FindPropertyRelative("directionFrom");
        SerializedProperty dstTo = dst.FindPropertyRelative("directionTo");
        SerializedProperty dstUseColor = dst.FindPropertyRelative("useCustomColor");
        SerializedProperty dstColor = dst.FindPropertyRelative("gizmoColor");
        SerializedProperty dstNodes = dst.FindPropertyRelative("moveNodeTransforms");

        string baseName = string.IsNullOrEmpty(srcName.stringValue) ? $"path {srcIndex}" : srcName.stringValue;
        dstName.stringValue = copyRefs ? (baseName + " copy (refs)") : (baseName + " copy");
        dstFrom.enumValueIndex = srcFrom.enumValueIndex;
        dstTo.enumValueIndex = srcTo.enumValueIndex;
        dstUseColor.boolValue = srcUseColor.boolValue;
        dstColor.colorValue = srcColor.colorValue;

        dstNodes.arraySize = 0;

        Transform dstContainer = EnsurePathContainer(road, newIndex);

        for (int i = 0; i < srcNodes.arraySize; i++)
        {
            Transform t = srcNodes.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t == null) continue;

            if (copyRefs)
            {
                InsertObjectRef(dstNodes, dstNodes.arraySize, t);
            }
            else
            {
                Transform clone = CloneNode(t, dstContainer);
                InsertObjectRef(dstNodes, dstNodes.arraySize, clone);
            }
        }

        selectedPathIndex = newIndex;
        selectedNodeIndex = -1;

        BuildPathList();
        BuildNodeListForSelectedPath();

        MarkDirty();
    }

    // anchor: delete-path
    private void DeletePath(int index)
    {
        if (movePathsProp == null || movePathsProp.arraySize == 0)
            return;

        if (index < 0 || index >= movePathsProp.arraySize)
            return;

        if (!EditorUtility.DisplayDialog("delete path", "delete this path from the road?", "delete", "cancel"))
            return;

        Undo.RecordObject(target, "delete move path");
        movePathsProp.DeleteArrayElementAtIndex(index);

        selectedPathIndex = Mathf.Clamp(selectedPathIndex, 0, Mathf.Max(0, movePathsProp.arraySize - 1));
        selectedNodeIndex = -1;

        BuildPathList();
        BuildNodeListForSelectedPath();

        MarkDirty();
    }

    // anchor: append-nodes
    private void AppendNodes(SerializedProperty nodesProp, int afterIndex, int count)
    {
        RoadAuthoring road = (RoadAuthoring)target;

        Undo.RecordObject(target, "append move node");

        Transform container = EnsurePathContainer(road, selectedPathIndex);

        Transform baseT = null;
        int insertIndex;

        if (afterIndex >= 0 && afterIndex < nodesProp.arraySize)
        {
            baseT = GetNodeAt(nodesProp, afterIndex);
            insertIndex = afterIndex + 1;
        }
        else
        {
            baseT = GetLastNonNull(nodesProp);
            insertIndex = nodesProp.arraySize;
        }

        float spacing = appendSpacingProp != null ? appendSpacingProp.floatValue : 5f;

        for (int i = 0; i < count; i++)
        {
            GameObject nodeGo = new GameObject($"MoveNode_{selectedPathIndex}_{nodesProp.arraySize}");
            Undo.RegisterCreatedObjectUndo(nodeGo, "create move node");
            Undo.SetTransformParent(nodeGo.transform, container, "parent move node");

            if (baseT != null)
            {
                nodeGo.transform.position = baseT.position + baseT.forward * spacing;
                nodeGo.transform.rotation = baseT.rotation;
            }
            else
            {
                nodeGo.transform.position = road.transform.position;
                nodeGo.transform.rotation = road.transform.rotation;
            }

            InsertObjectRef(nodesProp, insertIndex, nodeGo.transform);

            baseT = nodeGo.transform;
            insertIndex++;
        }

        selectedNodeIndex = Mathf.Clamp(insertIndex - 1, 0, nodesProp.arraySize - 1);

        BuildNodeListForSelectedPath();
        MarkDirty();

        if (selectedNodeIndex >= 0)
        {
            Transform t = GetNodeAt(nodesProp, selectedNodeIndex);
            if (t != null)
            {
                Selection.activeObject = t.gameObject;
                SceneView.lastActiveSceneView?.FrameSelected();
            }
        }
    }

    // anchor: auto-orient
    private void AutoOrient(SerializedProperty nodesProp)
    {
        Undo.RecordObject(target, "auto orient move nodes");

        for (int i = 0; i < nodesProp.arraySize - 1; i++)
        {
            Transform a = GetNodeAt(nodesProp, i);
            Transform b = GetNodeAt(nodesProp, i + 1);
            if (a == null || b == null) continue;

            Vector3 d = b.position - a.position;
            if (d.sqrMagnitude < 1e-8f) continue;

            Undo.RecordObject(a, "auto orient node");
            a.rotation = Quaternion.LookRotation(d.normalized, Vector3.up);
        }

        MarkDirty();
    }

    // anchor: rename-nodes
    private void RenameNodes(SerializedProperty nodesProp)
    {
        Undo.RecordObject(target, "rename move nodes");

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = GetNodeAt(nodesProp, i);
            if (t == null) continue;

            Undo.RecordObject(t.gameObject, "rename move node");
            t.gameObject.name = $"MoveNode_{selectedPathIndex}_{i}";
        }

        MarkDirty();
    }

    // anchor: clear-nulls
    private void ClearNulls(SerializedProperty nodesProp)
    {
        Undo.RecordObject(target, "clear null move nodes");

        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue == null)
                RemoveArrayElementAt(nodesProp, i);
        }

        selectedNodeIndex = -1;
        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    // anchor: reverse
    private void Reverse(SerializedProperty nodesProp)
    {
        Undo.RecordObject(target, "reverse move nodes");
        var path = movePathsProp.GetArrayElementAtIndex(selectedPathIndex);
        var from = path.FindPropertyRelative("directionFrom");
        var to = path.FindPropertyRelative("directionTo");
        (from.enumValueIndex, to.enumValueIndex) = (to.enumValueIndex, from.enumValueIndex);

        int n = nodesProp.arraySize;
        for (int i = 0; i < n / 2; i++)
        {
            int j = n - 1 - i;
            Object a = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue;
            Object b = nodesProp.GetArrayElementAtIndex(j).objectReferenceValue;
            nodesProp.GetArrayElementAtIndex(i).objectReferenceValue = b;
            nodesProp.GetArrayElementAtIndex(j).objectReferenceValue = a;
        }

        selectedNodeIndex = -1;
        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    // anchor: remove-last
    private void RemoveLast(SerializedProperty nodesProp)
    {
        Undo.RecordObject(target, "remove last move node");

        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue != null)
            {
                RemoveArrayElementAt(nodesProp, i);
                break;
            }
        }

        selectedNodeIndex = -1;
        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    // anchor: make-unique
    private void MakeNodesUnique(SerializedProperty nodesProp)
    {
        RoadAuthoring road = (RoadAuthoring)target;
        Transform container = EnsurePathContainer(road, selectedPathIndex);

        Undo.RecordObject(target, "make nodes unique");

        bool changed = false;

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            Transform t = GetNodeAt(nodesProp, i);
            if (t == null) continue;

            if (!refCounts.TryGetValue(t, out int refs) || refs <= 1)
                continue;

            Transform clone = CloneNode(t, container);
            nodesProp.GetArrayElementAtIndex(i).objectReferenceValue = clone;
            changed = true;
        }

        if (changed)
        {
            RebuildRefCounts();
            MarkDirty();
        }
    }

    // anchor: mirror-selected
    private void MirrorSelectedPath(MirrorAxis axis)
    {
        RoadAuthoring road = (RoadAuthoring)target;

        if (movePathsProp == null || movePathsProp.arraySize == 0)
            return;

        SerializedProperty src = movePathsProp.GetArrayElementAtIndex(selectedPathIndex);
        SerializedProperty srcName = src.FindPropertyRelative("pathName");
        SerializedProperty srcFrom = src.FindPropertyRelative("directionFrom");
        SerializedProperty srcTo = src.FindPropertyRelative("directionTo");
        SerializedProperty srcUseColor = src.FindPropertyRelative("useCustomColor");
        SerializedProperty srcColor = src.FindPropertyRelative("gizmoColor");
        SerializedProperty srcNodes = src.FindPropertyRelative("moveNodeTransforms");

        Undo.RecordObject(target, "mirror move path");

        int newIndex = movePathsProp.arraySize;
        movePathsProp.arraySize += 1;

        SerializedProperty dst = movePathsProp.GetArrayElementAtIndex(newIndex);
        SerializedProperty dstName = dst.FindPropertyRelative("pathName");
        SerializedProperty dstFrom = dst.FindPropertyRelative("directionFrom");
        SerializedProperty dstTo = dst.FindPropertyRelative("directionTo");
        SerializedProperty dstUseColor = dst.FindPropertyRelative("useCustomColor");
        SerializedProperty dstColor = dst.FindPropertyRelative("gizmoColor");
        SerializedProperty dstNodes = dst.FindPropertyRelative("moveNodeTransforms");

        string baseName = string.IsNullOrEmpty(srcName.stringValue) ? $"path {selectedPathIndex}" : srcName.stringValue;
        dstName.stringValue = $"{baseName} mirror {AxisLabel(axis)}";

        dstFrom.enumValueIndex = MirrorSide(srcFrom.enumValueIndex, axis);
        dstTo.enumValueIndex = MirrorSide(srcTo.enumValueIndex, axis);

        dstUseColor.boolValue = srcUseColor.boolValue;
        dstColor.colorValue = srcColor.colorValue;

        dstNodes.arraySize = 0;

        Transform dstContainer = EnsurePathContainer(road, newIndex);

        Transform roadT = road.transform;
        Vector3 origin = roadT.position;
        Quaternion inv = Quaternion.Inverse(roadT.rotation);

        for (int i = 0; i < srcNodes.arraySize; i++)
        {
            Transform s = srcNodes.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (s == null) continue;

            Vector3 localPos = inv * (s.position - origin);
            Vector3 localF = inv * (s.rotation * Vector3.forward);
            Vector3 localU = inv * (s.rotation * Vector3.up);

            ReflectAxis(ref localPos, axis);
            ReflectAxis(ref localF, axis);
            ReflectAxis(ref localU, axis);

            Vector3 worldPos = origin + (roadT.rotation * localPos);
            Vector3 worldF = roadT.rotation * localF;
            Vector3 worldU = roadT.rotation * localU;

            Quaternion worldRot = SafeLookRotation(worldF, worldU, s.rotation);

            GameObject go = new GameObject($"MoveNode_{newIndex}_{dstNodes.arraySize}");
            Undo.RegisterCreatedObjectUndo(go, "create mirrored move node");
            Undo.SetTransformParent(go.transform, dstContainer, "parent mirrored move node");
            go.transform.position = worldPos;
            go.transform.rotation = worldRot;

            InsertObjectRef(dstNodes, dstNodes.arraySize, go.transform);
        }

        selectedPathIndex = newIndex;
        selectedNodeIndex = -1;

        BuildPathList();
        BuildNodeListForSelectedPath();

        MarkDirty();
    }

    private static int MirrorSide(int side, MirrorAxis axis)
    {
        bool eastWest = side == (int)RoadDirection.East || side == (int)RoadDirection.West;
        if ((axis == MirrorAxis.LocalX && eastWest) || (axis == MirrorAxis.LocalZ && !eastWest))
            return (side + 2) % 4;
        return side;
    }

    private static string AxisLabel(MirrorAxis axis)
    {
        switch (axis)
        {
            case MirrorAxis.LocalX: return "local x";
            case MirrorAxis.LocalY: return "local y";
            case MirrorAxis.LocalZ: return "local z";
            default: return "local";
        }
    }

    private static void ReflectAxis(ref Vector3 v, MirrorAxis axis)
    {
        switch (axis)
        {
            case MirrorAxis.LocalX: v.x = -v.x; break;
            case MirrorAxis.LocalY: v.y = -v.y; break;
            case MirrorAxis.LocalZ: v.z = -v.z; break;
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

    // anchor: delete-selected
    private void DeleteSelectedRef(SerializedProperty nodesProp)
    {
        if (selectedNodeIndex < 0 || selectedNodeIndex >= nodesProp.arraySize)
            return;

        Undo.RecordObject(target, "delete move node ref");
        RemoveArrayElementAt(nodesProp, selectedNodeIndex);
        selectedNodeIndex = -1;

        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    private void DeleteSelectedGameObject(SerializedProperty nodesProp)
    {
        if (selectedNodeIndex < 0 || selectedNodeIndex >= nodesProp.arraySize)
            return;

        Transform t = GetNodeAt(nodesProp, selectedNodeIndex);
        if (t == null)
            return;

        if (!EditorUtility.DisplayDialog("delete node", "delete the node gameobject too?", "delete", "cancel"))
            return;

        Undo.RecordObject(target, "delete move node go");
        RemoveArrayElementAt(nodesProp, selectedNodeIndex);
        Undo.DestroyObjectImmediate(t.gameObject);

        selectedNodeIndex = -1;

        BuildNodeListForSelectedPath();
        MarkDirty();
    }

    // anchor: focus
    private void FocusTransform(Transform t)
    {
        if (t == null) return;
        Selection.activeObject = t.gameObject;
        EditorGUIUtility.PingObject(t.gameObject);
        SceneView.lastActiveSceneView?.FrameSelected();
    }

    private void FocusPath(SerializedProperty nodesProp)
    {
        Transform last = GetLastNonNull(nodesProp);
        if (last != null)
            FocusTransform(last);
    }

    // anchor: helpers
    private void ClampSelection()
    {
        if (movePathsProp == null || movePathsProp.arraySize == 0)
        {
            selectedPathIndex = 0;
            selectedNodeIndex = -1;
            return;
        }

        selectedPathIndex = Mathf.Clamp(selectedPathIndex, 0, movePathsProp.arraySize - 1);
    }

    private void RebuildRefCounts()
    {
        refCounts.Clear();

        if (movePathsProp == null)
            return;

        for (int p = 0; p < movePathsProp.arraySize; p++)
        {
            SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(p);
            SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");
            if (nodesProp == null) continue;

            for (int i = 0; i < nodesProp.arraySize; i++)
            {
                Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
                if (t == null) continue;

                if (refCounts.TryGetValue(t, out int c)) refCounts[t] = c + 1;
                else refCounts[t] = 1;
            }
        }
    }

    private static int FindTransformIndex(SerializedProperty nodesProp, Transform t)
    {
        if (nodesProp == null || t == null) return -1;

        for (int i = 0; i < nodesProp.arraySize; i++)
        {
            if ((nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform) == t)
                return i;
        }

        return -1;
    }

    private static int CountNonNull(SerializedProperty nodesProp)
    {
        int c = 0;
        for (int i = 0; i < nodesProp.arraySize; i++)
            if (nodesProp.GetArrayElementAtIndex(i).objectReferenceValue != null) c++;
        return c;
    }

    private static Transform GetNodeAt(SerializedProperty nodesProp, int index)
    {
        if (nodesProp == null) return null;
        if (index < 0 || index >= nodesProp.arraySize) return null;
        return nodesProp.GetArrayElementAtIndex(index).objectReferenceValue as Transform;
    }

    private static Transform GetLastNonNull(SerializedProperty nodesProp)
    {
        if (nodesProp == null) return null;

        for (int i = nodesProp.arraySize - 1; i >= 0; i--)
        {
            Transform t = nodesProp.GetArrayElementAtIndex(i).objectReferenceValue as Transform;
            if (t != null) return t;
        }

        return null;
    }

    private static void InsertObjectRef(SerializedProperty arrayProp, int index, Object obj)
    {
        arrayProp.InsertArrayElementAtIndex(index);
        arrayProp.GetArrayElementAtIndex(index).objectReferenceValue = obj;
    }

    private static void RemoveArrayElementAt(SerializedProperty arrayProp, int index)
    {
        if (arrayProp == null || !arrayProp.isArray) return;
        if (index < 0 || index >= arrayProp.arraySize) return;

        SerializedProperty elem = arrayProp.GetArrayElementAtIndex(index);

        if (elem.propertyType == SerializedPropertyType.ObjectReference && elem.objectReferenceValue != null)
        {
            elem.objectReferenceValue = null;
            arrayProp.DeleteArrayElementAtIndex(index);
        }

        arrayProp.DeleteArrayElementAtIndex(index);
    }

    private Color GetPathColor(int index, SerializedProperty useColorProp, SerializedProperty colorProp)
    {
        Color c = (useColorProp != null && useColorProp.boolValue) ? colorProp.colorValue : RoadAuthoring.ColorFromIndex(index);
        c.a = 1f;
        return c;
    }

    private string GetPathTitle(int index, SerializedProperty nameProp, SerializedProperty fromProp, SerializedProperty toProp, SerializedProperty nodesProp)
    {
        string n = nameProp != null ? nameProp.stringValue : "";
        if (string.IsNullOrEmpty(n)) n = $"path {index}";

        string from = fromProp != null ? fromProp.enumDisplayNames[fromProp.enumValueIndex] : "?";
        string to = toProp != null ? toProp.enumDisplayNames[toProp.enumValueIndex] : "?";

        int nn = nodesProp != null ? CountNonNull(nodesProp) : 0;
        int total = nodesProp != null ? nodesProp.arraySize : 0;

        return $"{n}  [{from}->{to}]  ({nn}/{total})";
    }

    private Transform EnsurePathContainer(RoadAuthoring road, int pathIndex)
    {
        Transform root = EnsureMoveNodesRoot(road);

        SerializedProperty pathProp = movePathsProp.GetArrayElementAtIndex(pathIndex);
        SerializedProperty nameProp = pathProp.FindPropertyRelative("pathName");
        SerializedProperty nodesProp = pathProp.FindPropertyRelative("moveNodeTransforms");

        Transform existing = TryGetExistingContainerFromNodes(root, nodesProp);
        if (existing != null)
            return existing;

        string pathName = nameProp != null ? nameProp.stringValue : "";
        if (string.IsNullOrEmpty(pathName)) pathName = $"path_{pathIndex}";

        string safeName = pathName.Replace("/", "_").Replace("\\", "_").Replace(":", "_");
        string childName = $"Path_{pathIndex}_{safeName}";

        Transform child = root.Find(childName);
        if (child != null)
            return child;

        GameObject childGo = new GameObject(childName);
        Undo.RegisterCreatedObjectUndo(childGo, "create path container");
        Undo.SetTransformParent(childGo.transform, root, "parent path container");
        childGo.transform.localPosition = Vector3.zero;
        childGo.transform.localRotation = Quaternion.identity;
        return childGo.transform;
    }

    private static Transform EnsureMoveNodesRoot(RoadAuthoring road)
    {
        Transform root = road.transform.Find("MoveNodes");
        if (root != null)
            return root;

        GameObject rootGo = new GameObject("MoveNodes");
        Undo.RegisterCreatedObjectUndo(rootGo, "create move nodes root");
        Undo.SetTransformParent(rootGo.transform, road.transform, "parent move nodes root");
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
            if (t == null) continue;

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

    private static Transform CloneNode(Transform src, Transform parent)
    {
        GameObject go = new GameObject(src != null ? src.gameObject.name : "MoveNode");
        Undo.RegisterCreatedObjectUndo(go, "clone move node");
        Undo.SetTransformParent(go.transform, parent, "parent cloned move node");

        go.transform.position = src.position;
        go.transform.rotation = src.rotation;
        go.transform.localScale = src.localScale;

        return go.transform;
    }

    // anchor: dirty
    private void MarkDirty()
    {
        RoadAuthoring road = (RoadAuthoring)target;

        PrefabUtility.RecordPrefabInstancePropertyModifications(road);
        EditorUtility.SetDirty(road);

        if (road.gameObject.scene.IsValid())
            EditorSceneManager.MarkSceneDirty(road.gameObject.scene);
    }

    // anchor: styles
    private void EnsureStyles()
    {
        if (subtleLabel == null)
        {
            subtleLabel = new GUIStyle(EditorStyles.label);
            subtleLabel.fontSize = 10;
            subtleLabel.normal.textColor = new Color(1f, 1f, 1f, 0.55f);
        }
    }
}
#endif
