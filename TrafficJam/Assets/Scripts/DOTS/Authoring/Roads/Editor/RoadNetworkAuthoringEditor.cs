using System;
using System.Collections.Generic;
using System.Linq;
using Unity.Collections;
using UnityEditor;
using UnityEngine;

[CustomEditor(typeof(RoadNetworkAuthoring))]
public sealed class RoadNetworkAuthoringEditor : Editor
{
    readonly List<Vector3[]> paths = new();
    readonly List<Vector3> openStarts = new();
    readonly List<Vector3> openEnds = new();
    string summary;
    string error;
    bool dirty = true;

    void OnEnable() => ObjectChangeEvents.changesPublished += OnChanges;
    void OnDisable() => ObjectChangeEvents.changesPublished -= OnChanges;

    void OnChanges(ref ObjectChangeEventStream changes)
    {
        dirty = true;
        Repaint();
    }

    public override void OnInspectorGUI()
    {
        bool changed = DrawDefaultInspector();
        if (GUILayout.Button("Validate road network") || changed)
        {
            dirty = true;
            SceneView.RepaintAll();
        }

        Refresh();
        if (error != null)
        {
            EditorGUILayout.HelpBox(error, MessageType.Error);
            return;
        }

        EditorGUILayout.HelpBox(summary, MessageType.Info);
        EditorGUILayout.LabelField($"Open entrances (blue)    {openStarts.Count}");
        EditorGUILayout.LabelField($"Open exits (orange)       {openEnds.Count}");
        EditorGUILayout.HelpBox("Open ends are expected at the network boundary. Inside the network check gaps, elevation and the local entry and exit sides.", MessageType.None);
    }

    void Refresh()
    {
        if (!dirty) return;
        dirty = false;
        error = null;
        paths.Clear();
        openStarts.Clear();
        openEnds.Clear();
        var network = (RoadNetworkAuthoring)target;
        var roads = network.GetComponentsInChildren<RoadAuthoring>()
            .Where(r => r.isActiveAndEnabled && r.GetComponentInParent<RoadNetworkAuthoring>() == network);
        try
        {
            using var blob = RoadGraphBuilder.Build(roads, network.connectionTolerance, Allocator.Temp, network);
            ref var graph = ref blob.Value;
            summary = $"{graph.Roads.Length} roads, {graph.Lanes.Length} directed paths, " +
                      $"{graph.Successors.Length} links, {graph.Samples.Length} samples";
            if (graph.ClockwiseLoop.Length != 0)
                summary += $"\nClockwise loop through {graph.ClockwiseLoop.Length} lanes";
            var incoming = new bool[graph.Lanes.Length];
            for (int i = 0; i < graph.Successors.Length; ++i)
                incoming[graph.Successors[i]] = true;

            for (int i = 0; i < graph.Lanes.Length; ++i)
            {
                var lane = graph.Lanes[i];
                var points = new Vector3[lane.SampleCount];
                for (int j = 0; j < points.Length; ++j)
                    points[j] = graph.Samples[lane.FirstSample + j].Position;
                paths.Add(points);
                if (!incoming[i]) openStarts.Add(points[0]);
                if (lane.SuccessorCount == 0) openEnds.Add(points[points.Length - 1]);
            }
        }
        catch (InvalidOperationException ex)
        {
            error = ex.Message;
        }
    }

    void OnSceneGUI()
    {
        if (Event.current.type != EventType.Repaint) return;
        Refresh();
        using (new Handles.DrawingScope(new Color(0.1f, 0.95f, 0.68f)))
        {
            foreach (var line in paths)
            {
                Handles.DrawAAPolyLine(3f, line);
                int mid = line.Length / 2;
                var direction = line[mid] - line[mid - 1];
                Handles.ConeHandleCap(0, line[mid] - direction * 0.5f, Quaternion.LookRotation(direction), 0.9f, EventType.Repaint);
            }
            Handles.color = new Color(0.2f, 0.65f, 1f);
            foreach (var p in openStarts) Handles.DrawSolidDisc(p, Vector3.up, 0.7f);
            Handles.color = new Color(1f, 0.5f, 0.1f);
            foreach (var p in openEnds) Handles.DrawSolidDisc(p, Vector3.up, 0.7f);
        }
    }
}
