

//23-07-26
//UPDATED - RESTRICTED


using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using Unity.Mathematics;
using UnityEngine;
using CesiumForUnity;
using System.Linq;
using System;

public class OctreeGridGenerator : MonoBehaviour
{
    [Header("CSV & Cesium Environment Setup")]
    public TextAsset csvFile;

    public CesiumGeoreference georeference;
    public Cesium3DTileset cesiumTerrainTileset;
    public LayerMask terrainLayer;


    [Header("Octree Structure Settings")]
    public int maxPointsPerNode = 20;
    public int maxDepth = 6;
    public float minNodeSize = 80f;
    public float gridHeightFeet = 500f;
    public float groundLevel = 0f;


    [Header("Visualization Master Controls")]
    public bool useDefaultLeafColor = true;
    public bool showRedRestricted = true;
    public bool showBlueCaution = true;
    public bool showGreenBuildings = true;
    public bool showDefaultColor = true;


    [Header("Category Colors (RGBA)")]
    public Color restrictedColor = new Color(1f, 0f, 0f, 0.35f);
    public Color cautionColor = new Color(0f, 0f, 1f, 0.35f);
    public Color buildingColor = new Color(0f, 1f, 0f, 0.35f);
    public Color unknownColor = new Color(1f, 1f, 1f, 0.35f);

    [Header("Visualization Settings")]
    public bool drawLeafNodes = true;
    public bool drawAllNodes = false;
    public bool colorByType = true;
    public bool colorByDepth = true;

    public Color defaultLeafColor = new Color(0f, 1f, 0f, 0.15f);
    public Color defaultInteriorColor = new Color(0f, 0.5f, 1f, 0.08f);
    public float transparency = 0.35f;

    // Stores raw parsed building data including transformed world position, height, and tags.
    private List<BuildingInfo> buildingPoints = new List<BuildingInfo>();

    private OctreeNode rootNode;

    // Keeps track of spawned GameObject cube primitives used for visual debugging in the scene.
    private List<GameObject> debugNodes = new List<GameObject>();

    // List of 3D Bounding Boxes representing restricted airspaces passed to pathfinding algorithms.
    private List<Bounds> restrictedAreaBounds = new List<Bounds>();

    public List<Bounds> GetRestrictedAreas()
    {
        return restrictedAreaBounds;
    }

    public bool IsReady { get; private set; } = false;

    class BuildingInfo
    {
        public Vector3 worldPos;
        public string type;
        public float height;
    }

    class OctreeNode
    {
        public Bounds bounds;
        public List<BuildingInfo> points = new List<BuildingInfo>();
        public OctreeNode[] children;
        public int depth;

        public OctreeNode parent;   // <-- Add

        public bool IsLeaf => children == null;
    }

    void Start()
    {
        // Delay generation by 2 seconds to allow Cesium 3D tiles & physics colliders to load
        StartCoroutine(WaitForTerrainAndGenerate());
    }

    IEnumerator WaitForTerrainAndGenerate()
    {
        Debug.Log("Waiting for Cesium terrain colliders to stream in...");

        // Wait 2 seconds for Cesium async mesh streaming
        yield return new WaitForSeconds(1.0f);

        if (LoadCSV())
        {
            BuildOctree();
            RenderOctree();
        }
    }

    float GetBuildingHeight(string[] parts, Dictionary<string, int> column)
    {
        if (column.ContainsKey("height"))
        {
            float h = GetFloat(parts, column["height"]);
            if (h > 0) return h;
        }

        if (column.ContainsKey("building:levels"))
        {
            float levels = GetFloat(parts, column["building:levels"]);
            if (levels > 0) return levels * 35f;
        }

       

        return 240f; // Default height safety fallback
    }

    // ============================================================
    // BI-DIRECTIONAL RAYCAST: Guarantees snapping above terrain
    // ============================================================
    float GetTerrainSurfaceY(float x, float z, float rawY)
    {
        // 1. Raycast Downwards from High Sky
        Ray rayDown = new Ray(new Vector3(x, rawY + 5000f, z), Vector3.down);
        if (Physics.Raycast(rayDown, out RaycastHit hitDown, 10000f, terrainLayer))
        {
            return hitDown.point.y;
        }

        // 2. Raycast Upwards from Deep Underground (if rawY is below surface)
        Ray rayUp = new Ray(new Vector3(x, rawY - 2000f, z), Vector3.up);
        if (Physics.Raycast(rayUp, out RaycastHit hitUp, 10000f, terrainLayer))
        {
            return hitUp.point.y;
        }

        // Fallback: If colliders aren't ready, elevate raw altitude directly
        return rawY + 50f;
    }

    bool LoadCSV()
    {
        buildingPoints.Clear();

        if (georeference == null || csvFile == null)
        {
            Debug.LogError("Assign Georeference and CSV File in Inspector.");
            return false;
        }

        string[] lines = csvFile.text.Split(
            new[] { '\r', '\n' },
            System.StringSplitOptions.RemoveEmptyEntries
        );

        if (lines.Length < 2) return false;

        string[] headers = lines[0].Split(',');
        Dictionary<string, int> column = new Dictionary<string, int>();

        for (int i = 0; i < headers.Length; i++)
        {
            string name = headers[i].Trim().Trim('"').ToLower();
            if (!column.ContainsKey(name))
                column.Add(name, i);
        }

        int xIndex = column.ContainsKey("x") ? column["x"] : -1;
        int yIndex = column.ContainsKey("y") ? column["y"] : -1;
        int zIndex = column.ContainsKey("z") ? column["z"] : -1;

        int buildingIndex = column.ContainsKey("building") ? column["building"] : -1;
        int amenityIndex = column.ContainsKey("amenity_1") ? column["amenity_1"] : -1;
        int landuseIndex = column.ContainsKey("landuse") ? column["landuse"] : -1;

        for (int i = 1; i < lines.Length; i++)
        {
            string[] parts = lines[i].Split(',');

            try
            {
                float x = GetFloat(parts, xIndex);
                float y = GetFloat(parts, yIndex);
                float z = GetFloat(parts, zIndex);

                float height = GetBuildingHeight(parts, column);

                string type = "";
                if (buildingIndex >= 0) type += " building:" + parts[buildingIndex];
                if (amenityIndex >= 0) type += " amenity:" + parts[amenityIndex];
                if (landuseIndex >= 0) type += " landuse:" + parts[landuseIndex];

                double3 geo = new double3(x, y, z);

                // Convert GPS to raw Unity coordinates
                double3 unityPos = georeference.TransformEarthCenteredEarthFixedPositionToUnity(
                    CesiumWgs84Ellipsoid.LongitudeLatitudeHeightToEarthCenteredEarthFixed(geo)
                );

                Vector3 rawPos = new Vector3((float)unityPos.x, (float)unityPos.y, (float)unityPos.z);

                // Find true terrain height surface
                float groundY = GetTerrainSurfaceY(rawPos.x, rawPos.z, rawPos.y);

                // Force position strictly ABOVE ground
                buildingPoints.Add(new BuildingInfo
                {
                    worldPos = new Vector3(
                        rawPos.x,
                        groundY + (height / 2f), // Bottom sits directly on groundY
                        rawPos.z
                    ),
                    type = type.ToLower(),
                    height = height
                });
            }
            catch
            {
                Debug.LogWarning("Skipping row " + i);
            }
        }

        Debug.Log($"Loaded {buildingPoints.Count} objects snapped strictly above terrain.");
        return buildingPoints.Count > 0;
    }

    float GetFloat(string[] row, int index)
    {
        if (index < 0 || index >= row.Length) return 0;
        float value;
        float.TryParse(
            row[index].Trim('"'),
            NumberStyles.Float,
            CultureInfo.InvariantCulture,
            out value
        );
        return value;
    }

    void BuildOctree()
    {
        if (buildingPoints.Count == 0) return;

        Bounds bounds = new Bounds(buildingPoints[0].worldPos, Vector3.zero);

        foreach (var info in buildingPoints)
        {
            Vector3 bottom = new Vector3(info.worldPos.x, info.worldPos.y - (info.height / 2f), info.worldPos.z);
            Vector3 top = new Vector3(info.worldPos.x, info.worldPos.y + (info.height / 2f), info.worldPos.z);

            bounds.Encapsulate(bottom);
            bounds.Encapsulate(top);
        }

        bounds.Expand(20f);

        Vector3 newSize = bounds.size;
        newSize.x = Mathf.Max(newSize.x, minNodeSize);
        newSize.z = Mathf.Max(newSize.z, minNodeSize);
        bounds.size = newSize;

        rootNode = new OctreeNode
        {
            bounds = bounds,
            depth = 0,
            points = new List<BuildingInfo>(buildingPoints)
        };

        SubdivideNode(rootNode);
    }

    void SubdivideNode(OctreeNode node)
    {
        if (node.depth >= maxDepth || node.points.Count <= maxPointsPerNode)
            return;

        if (node.bounds.size.x <= minNodeSize &&
            node.bounds.size.y <= minNodeSize &&
            node.bounds.size.z <= minNodeSize)
            return;

        node.children = new OctreeNode[8];

        Vector3 childSize = node.bounds.size * 0.5f;
        Vector3 center = node.bounds.center;

        for (int i = 0; i < 8; i++)
        {
            float x = ((i & 1) == 0) ? -0.25f : 0.25f;
            float y = ((i & 2) == 0) ? -0.25f : 0.25f;
            float z = ((i & 4) == 0) ? -0.25f : 0.25f;

            Vector3 offset = new Vector3(
                x * node.bounds.size.x,
                y * node.bounds.size.y,
                z * node.bounds.size.z
            );

            node.children[i] = new OctreeNode
            {
                bounds = new Bounds(center + offset, childSize),
                depth = node.depth + 1,

                parent = node,              // <-- parent

                points = new List<BuildingInfo>()
            };
        }

        foreach (var point in node.points)
        {
            foreach (var child in node.children)
            {
                if (Contains(child.bounds, point.worldPos))
                {
                    child.points.Add(point);
                    break;
                }
            }
        }

        node.points = null;
        bool anyChildHasPoints = false;

        foreach (var child in node.children)
        {
            if (child.points.Count > 0)
            {
                anyChildHasPoints = true;
                SubdivideNode(child);
            }
        }

        if (!anyChildHasPoints)
        {
            node.children = null;
            node.points = new List<BuildingInfo>();
        }
    }

    bool Contains(Bounds bounds, Vector3 point)
    {
        return point.x >= bounds.min.x && point.x <= bounds.max.x &&
               point.y >= bounds.min.y && point.y <= bounds.max.y &&
               point.z >= bounds.min.z && point.z <= bounds.max.z;
    }

    void RenderOctree()
    {
        ClearDebugNodes();
        restrictedAreaBounds.Clear();

        RenderNode(rootNode);

        Debug.Log("Restricted Area Structures stored: " + restrictedAreaBounds.Count);
        IsReady = true;
    }

    void RenderNode(OctreeNode node)
    {
        if (!drawAllNodes && !node.IsLeaf)
        {
            foreach (var child in node.children)
            {
                if (child != null) RenderNode(child);
            }
            return;
        }

        if (!drawLeafNodes && node.IsLeaf)
            return;

        Color nodeColor = Color.clear;
        bool shouldRender = false;

        if (!node.IsLeaf && drawAllNodes)
        {
            nodeColor = defaultInteriorColor;
            shouldRender = true;
        }

        if (node.IsLeaf)
        {
            if (node.points == null || node.points.Count == 0)
                return;

            nodeColor = GetTypeColor(node.points);
            shouldRender = nodeColor.a > 0.01f;

            if (IsRestricted(node.points))
            {
                if (node.parent != null)
                {
                    if (!restrictedAreaBounds.Contains(node.parent.bounds))
                    {
                        restrictedAreaBounds.Add(node.parent.bounds);
                    }
                }
                else
                {
                    // Root node has no parent
                    restrictedAreaBounds.Add(node.bounds);
                }

                /*
                foreach (var p in node.points)
                {
                    if (IsSingleBuildingRestricted(p.type))
                    {
                        Bounds bBounds = new Bounds(
                            p.worldPos,
                            new Vector3(240f, p.height, 240f)
                        );
                        restrictedAreaBounds.Add(bBounds);
                    }
                }*/
            }
        }

        if (colorByDepth && shouldRender)
        {
            float depthRatio = maxDepth > 0 ? node.depth / (float)maxDepth : 0f;
            nodeColor = Color.Lerp(Color.green, Color.red, depthRatio);
            nodeColor.a = transparency;
        }

        if (shouldRender)
        {
            CreateDebugBox(
                node.bounds,
                nodeColor,
                node.depth,
                node.points?.Count ?? 0
            );
        }

        if (node.children != null)
        {
            foreach (var child in node.children)
            {
                if (child != null) RenderNode(child);
            }
        }
    }

    Color GetTypeColor(List<BuildingInfo> list)
    {
        foreach (var item in list)
        {
            if (IsSingleBuildingRestricted(item.type))
            {
                if (showRedRestricted)
                {
                    Color c = restrictedColor;
                    c.a = transparency;
                    return c;
                }
                return Color.clear;
            }

            string t = item.type.ToLower();
            if (t.Contains("commercial") || t.Contains("retail") ||
                t.Contains("market") || t.Contains("parking") ||
                t.Contains("office") || t.Contains("train_station"))
            {
                if (showBlueCaution)
                {
                    Color c = cautionColor;
                    c.a = transparency;
                    return c;
                }
                return Color.clear;
            }

            if (t.Contains("residential") || t.Contains("house") ||
                t.Contains("apartments") || t.Contains("clubhouse") ||
                t.Contains("construction"))
            {
                if (showGreenBuildings)
                {
                    Color c = buildingColor;
                    c.a = transparency;
                    return c;
                }
                return Color.clear;
            }
        }

        if (showDefaultColor)
        {
            Color c = unknownColor;
            c.a = transparency;
            return c;
        }

        return Color.clear;
    }

    bool IsRestricted(List<BuildingInfo> list)
    {
        foreach (var item in list)
        {
            if (IsSingleBuildingRestricted(item.type)) return true;
        }
        return false;
    }

    bool IsSingleBuildingRestricted(string type)
    {
        string t = type.ToLower();
        return t.Contains("industrial") || t.Contains("airport") ||
               t.Contains("military") || t.Contains("power") ||
               t.Contains("prison") || t.Contains("school") ||
               t.Contains("hospital");
    }

    void CreateDebugBox(Bounds bounds, Color color, int depth, int count)
    {
        if (color.a <= 0.01f) return;

        GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = $"Octree_Node_d{depth}_c{count}";
        box.transform.position = bounds.center;
        box.transform.localScale = bounds.size;

        Renderer renderer = box.GetComponent<Renderer>();
        renderer.material = CreateTransparentMaterial(color);
        renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        renderer.receiveShadows = false;

        Destroy(box.GetComponent<Collider>());
        debugNodes.Add(box);
    }

    Material CreateTransparentMaterial(Color color)
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit")
            ?? Shader.Find("Universal Render Pipeline/Lit")
            ?? Shader.Find("Unlit/Color")
            ?? Shader.Find("Sprites/Default")
            ?? Shader.Find("Standard");

        if (shader == null)
        {
            shader = Shader.Find("Hidden/InternalErrorShader");
        }

        Material mat = new Material(shader);
        mat.SetOverrideTag("RenderType", "Transparent");
        mat.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;

        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", color);
        if (mat.HasProperty("_Color")) mat.SetColor("_Color", color);
        mat.color = color;

        mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
        mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
        mat.SetInt("_ZWrite", 0);
        mat.EnableKeyword("_ALPHABLEND_ON");
        return mat;
    }

    void ClearDebugNodes()
    {
        for (int i = debugNodes.Count - 1; i >= 0; i--)
        {
            if (debugNodes[i] != null) Destroy(debugNodes[i]);
        }
        debugNodes.Clear();
    }

    [ContextMenu("Refresh Octree Colors")]
    public void RefreshOctreeColors()
    {
        StopAllCoroutines();
        StartCoroutine(WaitForTerrainAndGenerate());
    }
}