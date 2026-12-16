using System.Collections.Generic;
using Unity.Entities;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>Render the streamed straight roads and their legal approach markings as one stationary mesh.</summary>
[DisallowMultipleComponent]
public sealed class TrafficStreetSurface : MonoBehaviour
{
    [SerializeField] Shader streetShader;
    [Tooltip("Standard straight meshes only. Special tiles keep their own entrances and sidewalks.")]
    [SerializeField] MeshRenderer[] straightTiles;
    readonly List<MeshRenderer> replaced = new();
    World world;
    EntityQuery networks, signals;
    Mesh arrow;
    Material arrowGreen;
    Entity owner;
    BlobAssetReference<RoadGraph> drawn;
    GameObject surface;
    Mesh mesh;
    Material[] materials;

    void LateUpdate()
    {
        var current = World.DefaultGameObjectInjectionWorld;
        if (current != world || (world != null && !world.IsCreated))
        {
            Disconnect();
            if (current == null || !current.IsCreated) return;
            world = current;
            networks = world.EntityManager.CreateEntityQuery(ComponentType.ReadOnly<RoadNetwork>());
            signals = world.EntityManager.CreateEntityQuery(ComponentType.ReadOnly<JunctionSignal>());
        }
        if (world == null) return;
        if (!networks.TryGetSingleton<RoadNetwork>(out var network) || !network.Graph.IsCreated)
        {
            if (drawn.IsCreated) ClearSurface();
            return;
        }
        var entity = networks.GetSingletonEntity();
        if (owner == entity && drawn == network.Graph)
        {
            if (arrow) DrawAdvances();
            return;
        }
        ClearSurface();
        owner = entity;
        drawn = network.Graph;
        ref var graph = ref drawn.Value;
        if (!graph.FiveLane && graph.TurnBranches.Length == 0) return;
        if (!streetShader) streetShader = Shader.Find("Universal Render Pipeline/Unlit");
        if (!streetShader) return;

        // Rebuild only when the streamed graph changes. The original raised
        // curb would otherwise hide the flare and protrude through parked cars.
        var tiles = new Dictionary<Vector2Int, MeshRenderer>();
        if (straightTiles != null)
            foreach (var tile in straightTiles)
                if (tile && tile.enabled && !tile.forceRenderingOff && tile.gameObject.activeInHierarchy)
                    tiles[Key(tile.bounds.center)] = tile;
        var geometry = new Geometry();
        for (int i = 0; i < graph.Roads.Length; ++i)
        {
            var tile = graph.Roads[i];
            if (tile.Type != RoadAuthoring.RoadType.Straight || tile.LaneCount < 2) continue;
            tiles.TryGetValue(Key(tile.Center), out var original);
            if (geometry.Straight(ref graph, tile, original) && original) replaced.Add(original);
        }
        mesh = geometry.Build();
        if (!mesh) return;
        materials = new[]
        {
            Finish("Asphalt", new Color32(85, 85, 85, 255)),
            Finish("Centre lines", new Color32(255, 198, 66, 255)),
            Finish("Lane markings", new Color32(244, 246, 240, 255)),
            Finish("Sidewalk", new Color32(205, 204, 203, 255))
        };
        surface = new GameObject("Traffic Street Surface", typeof(MeshFilter), typeof(MeshRenderer));
        surface.GetComponent<MeshFilter>().sharedMesh = mesh;
        var renderer = surface.GetComponent<MeshRenderer>();
        renderer.sharedMaterials = materials;
        renderer.shadowCastingMode = ShadowCastingMode.Off;
        renderer.receiveShadows = false;
        renderer.lightProbeUsage = LightProbeUsage.Off;
        renderer.reflectionProbeUsage = ReflectionProbeUsage.Off;
        foreach (var tile in replaced) tile.forceRenderingOff = true;
        if (graph.FiveLane)
        {
            arrowGreen = Finish("Protected left", new Color(0.01f, 1f, 0.28f));
            arrow = new Mesh { name = "Advance arrow" };
            arrow.vertices = new[]
            {
                new Vector3(-1.5f,0,0), new Vector3(-0.3f,0,1), new Vector3(-0.3f,0,-1),
                new Vector3(-0.3f,0,0.32f), new Vector3(1.2f,0,0.32f),
                new Vector3(1.2f,0,-0.32f), new Vector3(-0.3f,0,-0.32f)
            };
            arrow.triangles = new[] { 0,1,2, 3,4,5, 3,5,6 };
            DrawAdvances();
        }
    }

    void DrawAdvances()
    {
        var render = new RenderParams(arrowGreen) { shadowCastingMode = ShadowCastingMode.Off };
        using var lights = signals.ToComponentDataArray<JunctionSignal>(Unity.Collections.Allocator.Temp);
        foreach (var light in lights)
        {
            if (light.LeftArms == 0 || (uint)light.RoadIndex >= drawn.Value.Roads.Length) continue;
            Vector3 center = drawn.Value.Roads[light.RoadIndex].Center;
            for (int side = 0; side < 4; side++)
            {
                if ((light.LeftArms & (1 << side)) == 0) continue;
                var facing = Quaternion.Euler(0, 180 + side * 90, 0);
                var point = center + facing * new Vector3(0, 0.12f, -9.5f);
                Graphics.RenderMesh(render, arrow, 0, Matrix4x4.TRS(point, facing, Vector3.one));
            }
        }
    }

    static Vector2Int Key(Vector3 centre) =>
        new Vector2Int(Mathf.RoundToInt(centre.x * 100), Mathf.RoundToInt(centre.z * 100));

    Material Finish(string title, Color color)
    {
        var material = new Material(streetShader) { name = title };
        material.SetColor("_BaseColor", color);
        return material;
    }

    void OnDisable() => Disconnect();

    void Disconnect()
    {
        if (world != null && world.IsCreated)
        {
            networks.Dispose();
            signals.Dispose();
        }
        world = null;
        ClearSurface();
    }

    void ClearSurface()
    {
        foreach (var tile in replaced)
            if (tile) tile.forceRenderingOff = false;
        replaced.Clear();
        owner = Entity.Null;
        drawn = default;
        if (surface)
        {
            surface.SetActive(false);
            Destroy(surface);
        }
        if (mesh) Destroy(mesh);
        if (arrow) Destroy(arrow);
        if (arrowGreen) Destroy(arrowGreen);
        arrow = null;
        arrowGreen = null;
        if (materials != null)
            foreach (var material in materials) Destroy(material);
        surface = null;
        mesh = null;
        materials = null;
    }

    sealed class Geometry
    {
        const float PavementHeight = 0.042f, PaintHeight = 0.009f;
        const float Midblock = 7.1f, Junction = 7.58f;
        const float StripeHalf = 0.07f, StripeOffset = 0.135f;
        const int Left = 1, Through = 2, Right = 4;
        readonly List<Vector3> vertices = new();
        readonly List<int> asphalt = new(), yellow = new(), white = new(), sidewalk = new();

        static Vector3 Exit(ref RoadGraph graph, int id)
        {
            var lane = graph.Lanes[id];
            return graph.Samples[lane.FirstSample + lane.SampleCount - 1].Position;
        }

        static int Movements(ref RoadGraph graph, int id)
        {
            if (id < 0) return 0;
            var lane = graph.Lanes[id];
            int moves = 0;
            for (int i = 0; i < lane.SuccessorCount; ++i)
            {
                var next = graph.Lanes[graph.Successors[lane.FirstSuccessor + i]];
                if (graph.Roads[next.RoadIndex].Type != RoadAuthoring.RoadType.Intersection ||
                    !DirectionByteCodec.TryUnpack(next.DirectionKey, out var to, out var from)) continue;
                // The encoded entry side faces backwards relative to travel.
                int turn = ((int)to - (int)from + 4) % 4;
                moves |= turn == 1 ? Left : turn == 2 ? Through : turn == 3 ? Right : 0;
            }
            return moves;
        }

        public bool Straight(ref RoadGraph graph, RoadTile tile, bool rebuildCurb)
        {
            int a = tile.FirstLane, b = a + 1;
            var lane = graph.Lanes[a];
            Vector3 forward = Exit(ref graph, a) - (Vector3)graph.Samples[lane.FirstSample].Position;
            forward.y = 0f;
            float length = forward.magnitude;
            if (length < 0.01f) return false;
            forward /= length;
            var across = Vector3.Cross(Vector3.up, forward);
            Vector3 centre = tile.Center;
            var origin = centre + Vector3.up * PavementHeight - forward * (length * 0.5f);
            if (graph.FiveLane)
            {
                if (tile.LaneCount < 4) return false;
                FiveLaneStreet(ref graph, tile, origin, forward, across, length, rebuildCurb);
                return true;
            }

            int pocketA = graph.Sibling(a), pocketB = graph.Sibling(b);
            int turnsA = Movements(ref graph, a), turnsB = Movements(ref graph, b);
            float laneA = Vector3.Dot(Exit(ref graph, a) - centre, across);
            float laneB = Vector3.Dot(Exit(ref graph, b) - centre, across);
            float leftA = pocketA < 0 ? laneA : Vector3.Dot(Exit(ref graph, pocketA) - centre, across);
            float leftB = pocketB < 0 ? laneB : Vector3.Dot(Exit(ref graph, pocketB) - centre, across);

            // The centre divider follows the midpoint of the two innermost
            // opposing paths. A one-tile block without a pocket stays centred.
            int cuts = (turnsA | turnsB) == 0 ? (rebuildCurb ? 4 : 1) : 20;
            var last = origin;
            var lastLine = origin;
            var lastSide = Vector3.zero;
            for (int i = 0; i <= cuts; ++i)
            {
                float t = i / (float)cuts;
                var point = origin + forward * (length * t);
                float flareA = turnsA == 0 ? 0f : Mathf.SmoothStep(0, 1, 2 * t - 1);
                float flareB = turnsB == 0 ? 0f : Mathf.SmoothStep(0, 1, 1 - 2 * t);
                // Match the imported 7 m curb at the crosswalk and keep
                // lamp bases on the sidewalk at the midpoint of the block.
                float width = Mathf.Lerp(Midblock, Junction, Mathf.Max(flareA, flareB));
                float seam = Mathf.Min(t, 1f - t) * length;
                if (rebuildCurb) width = Mathf.SmoothStep(7f, width, seam * 0.5f);
                var side = across * width;
                float innerA = Mathf.SmoothStep(laneA, leftA, 2 * t);
                float innerB = Mathf.SmoothStep(laneB, leftB, 2 * (1 - t));
                var line = point + across * (0.5f * (innerA + innerB)) + Vector3.up * PaintHeight;
                if (i > 0)
                {
                    Quad(asphalt, last - lastSide, point - side, point + side, last + lastSide);
                    if (rebuildCurb)
                    {
                        Curb(last, point, lastSide, side, across);
                        Curb(point, last, -side, -lastSide, -across);
                    }
                    var offset = across * StripeOffset;
                    Stroke(yellow, lastLine - offset, line - offset, across * StripeHalf);
                    Stroke(yellow, lastLine + offset, line + offset, across * StripeHalf);
                }
                last = point;
                lastLine = line;
                lastSide = side;
            }

            origin += Vector3.up * PaintHeight;
            Approach(origin + forward * length, forward, across, laneA, leftA, turnsA, Movements(ref graph, pocketA));
            Approach(origin, -forward, -across, -laneB, -leftB, turnsB, Movements(ref graph, pocketB));
            return true;
        }

        // A terminal T can turn the inner lane itself into a pocket. Only
        // draw a second arrow beside it when a through path actually exists.
        readonly struct TurnArrows
        {
            public readonly int Outer, Inner, Pocket;
            public bool AtJunction => (Outer | Inner | Pocket) != 0;

            public TurnArrows(ref RoadGraph graph, int outer)
            {
                int inner = outer + 2;
                int pocket = graph.IsPocket(inner) ? inner : graph.Sibling(inner);
                Outer = Movements(ref graph, outer);
                Pocket = Movements(ref graph, pocket);
                Inner = inner == pocket ? 0 : Movements(ref graph, inner) & ~Pocket;
            }
        }

        const float LaneWidth = FiveLaneBaker.Spacing;

        void FiveLaneStreet(ref RoadGraph graph, RoadTile tile, Vector3 start, Vector3 forward,
            Vector3 right, float length, bool rebuildCurb)
        {
            var side = right * 10.5f;
            var end = start + forward * length;
            Quad(asphalt, start - side, end - side, end + side, start + side);
            if (rebuildCurb)
            {
                Curb(start, end, side, side, right, 15f);
                Curb(end, start, -side, -side, -right, 15f);
            }

            var a = new TurnArrows(ref graph, tile.FirstLane);
            var b = new TurnArrows(ref graph, tile.FirstLane + 1);
            bool shortBlock = a.AtJunction && b.AtJunction;
            float pocketLength = FiveLaneBaker.PocketLength(shortBlock);
            float taper = FiveLaneBaker.TaperLength(shortBlock);
            start += Vector3.up * PaintHeight;
            end += Vector3.up * PaintHeight;
            FiveLaneApproach(end, forward, right, length, a, pocketLength, taper);
            FiveLaneApproach(start, -forward, -right, length, b, pocketLength, taper);

            // The first part of the entry taper is still within the inner
            // travel lane. Leave the remainder of each turn path unhatched.
            float reserved = pocketLength - taper * 0.3f;
            float from = b.Pocket != 0 ? reserved : 0f;
            float to = length - (a.Pocket != 0 ? reserved : 0f);
            int count = Mathf.RoundToInt((to - from) / 5f);
            var diagonal = (forward - right) * 1.3f;
            var half = (forward + right) * 0.085f;
            for (int i = 0; i < count; ++i)
            {
                var centre = start + forward * Mathf.Lerp(from, to, (i + 0.5f) / count);
                Stroke(yellow, centre - diagonal, centre + diagonal, half);
            }
        }

        void FiveLaneApproach(Vector3 stop, Vector3 forward, Vector3 right, float length,
            TurnArrows moves, float pocketLength, float taper)
        {
            var arrow = stop - forward * 5.5f;
            Arrow(arrow + right * (2f * LaneWidth), forward, right, moves.Outer);
            Arrow(arrow + right * LaneWidth, forward, right, moves.Inner);
            Arrow(arrow, forward, right, moves.Pocket);

            var half = right * 0.105f;
            var divider = stop + right * (1.5f * LaneWidth);
            Dashes(divider - forward * length, forward, half, length, 6f);

            // Each direction owns its near edge of the centre strip. The
            // opposing edge stays yellow throughout an active turn pocket.
            var edge = stop + right * (0.5f * LaneWidth);
            var entry = edge - forward * (moves.Pocket != 0 ? pocketLength : 0f);
            if (moves.Pocket == 0 || pocketLength < length)
                Stroke(yellow, edge - forward * length, entry, half);
            if (moves.Pocket == 0) return;
            Dashes(entry, forward, half, taper, 3f);
            Stroke(white, entry + forward * taper, edge - forward * 0.2f, half);
        }

        void Dashes(Vector3 start, Vector3 forward, Vector3 half, float length, float period)
        {
            for (float d = period * 0.25f; d < length; d += period)
                Stroke(white, start + forward * d, start + forward * Mathf.Min(length, d + period * 0.5f), half);
        }

        void Curb(Vector3 a, Vector3 b, Vector3 edgeA, Vector3 edgeB, Vector3 outward, float halfWidth = 10f)
        {
            var rise = Vector3.up * (0.2f - PavementHeight);
            var outer = outward * halfWidth + rise;
            Quad(sidewalk, a + edgeA, b + edgeB, b + edgeB + rise, a + edgeA + rise);
            Quad(sidewalk, a + edgeA + rise, b + edgeB + rise, b + outer, a + outer);
        }

        void Approach(Vector3 stop, Vector3 forward, Vector3 right, float lane, float pocket, int turns, int branch)
        {
            if ((turns | branch) == 0) return;
            var middle = stop - forward * 5.5f;
            Arrow(middle + right * lane, forward, right, turns & ~branch);
            if (branch == 0) return;
            Arrow(middle + right * pocket, forward, right, branch);
            var split = stop + right * ((lane + pocket) * 0.5f);
            var half = right * 0.09f;
            // Broken line during the merge, solid for the parallel approach.
            for (int d = 18; d >= 12; d -= 3)
                Stroke(white, split - forward * d, split - forward * (d - 1.5f), half);
            Stroke(white, split - forward * 9.5f, split - forward * 0.2f, half);
        }

        void Arrow(Vector3 centre, Vector3 forward, Vector3 right, int moves)
        {
            if (moves == 0) return;
            bool straight = (moves & Through) != 0;
            float bend = straight ? -0.95f : 0.34f;
            var shoulder = centre + forward * bend;
            Stroke(white, centre - forward * 2.1f, straight ? centre + forward : shoulder, right * 0.19f);
            if (straight) Head(centre + forward, forward, 1.35f, 0.77f);
            for (int sign = -1; sign <= 1; sign += 2)
            {
                if ((moves & (sign < 0 ? Left : Right)) == 0) continue;
                var outward = right * sign;
                // Leave a gap between the arrow tip and the nearest centre stripe.
                const float radius = 0.5f;
                var axle = shoulder + outward * radius;
                var previous = shoulder;
                var side = right * 0.19f;
                for (int i = 1; i <= 6; ++i)
                {
                    float angle = Mathf.PI * i / 12f;
                    var radial = outward * Mathf.Cos(angle) - forward * Mathf.Sin(angle);
                    var point = axle - radial * radius;
                    var nextSide = radial * (0.19f * sign);
                    Quad(white, previous - side, point - nextSide, point + nextSide, previous + side);
                    previous = point;
                    side = nextSide;
                }
                Head(previous, outward, 0.77f, 0.77f);
            }
        }

        void Head(Vector3 start, Vector3 direction, float length, float radius)
        {
            var side = Vector3.Cross(Vector3.up, direction) * radius;
            int i = vertices.Count;
            vertices.Add(start - side);
            vertices.Add(start + direction * length);
            vertices.Add(start + side);
            white.Add(i); white.Add(i + 1); white.Add(i + 2);
        }

        void Stroke(List<int> indices, Vector3 start, Vector3 end, Vector3 half) =>
            Quad(indices, start - half, end - half, end + half, start + half);

        void Quad(List<int> indices, Vector3 a, Vector3 b, Vector3 c, Vector3 d)
        {
            int i = vertices.Count;
            vertices.Add(a); vertices.Add(b); vertices.Add(c); vertices.Add(d);
            indices.Add(i); indices.Add(i + 1); indices.Add(i + 2);
            indices.Add(i); indices.Add(i + 2); indices.Add(i + 3);
        }

        public Mesh Build()
        {
            if (vertices.Count == 0) return null;
            var result = new Mesh { name = "Street pavement and markings" };
            if (vertices.Count > ushort.MaxValue) result.indexFormat = IndexFormat.UInt32;
            result.SetVertices(vertices);
            result.subMeshCount = 4;
            result.SetTriangles(asphalt, 0, false);
            result.SetTriangles(yellow, 1, false);
            result.SetTriangles(white, 2, false);
            result.SetTriangles(sidewalk, 3, false);
            result.RecalculateBounds();
            result.RecalculateNormals();
            result.UploadMeshData(true);
            return result;
        }
    }
}
