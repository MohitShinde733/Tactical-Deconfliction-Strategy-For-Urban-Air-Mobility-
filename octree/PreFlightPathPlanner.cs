//Mohit
// Combined Octree + Restricted Cluster Path Planner
// Replaces both Octree3DGridGenerator and ClusterFormation.
//Flow:
// 1. Load restricted buildings from CSV and convert them to Unity coordinates.
// 2. Form one or more static X-Z geofences from restricted buildings.
// 3. Build an adaptive octree for the actual flight-planning corridor.
// 4. Mark geofence-intersecting cells as occupied/mixed.
// 5. Run 3-D Theta*.
// 6. Apply smoothing only when the complete segment is clear of geofences,
//    buildings, and terrain.
// 7. Validate the final path before rendering it.
//
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;
using CesiumForUnity;
using Unity.Mathematics;

public class PreFlightPathPlanner : MonoBehaviour
{
    //[Header("Cesium / CSV")]
    //public TextAsset csvFile;
    public CesiumGeoreference georeference;
   // public Cesium3DTileset cesiumTerrainTileset;
    public LayerMask terrainLayer;
    public LayerMask buildingLayer;

    [Header("Startup")]
    [Min(0f)] public float startupDelay = 5f;
   // [Min(0.25f)] public float terrainWaitInterval = 2f;
   // public int maximumTerrainWaitCycles = 30;

    [Serializable]
    public class GPSWaypoint
    {
        public double latitude;
        public double longitude;
        public double height;
    }

    [Header("GPS Waypoints")]
    public List<GPSWaypoint> gpsWaypoints = new List<GPSWaypoint>();

    [Header("Pathfinding Corridor")]
    public float corridorWidth = 150f;
    public float corridorHeight = 150f;
    public float flightCorridorWidth = 15f;
    public float flightCorridorHeight = 15f;

    [Header("Obstacle Clearance")]
    public float obstacleClearance = 2f;
    public float buildingClearance = 10f;

    [Header("Planning Octree")]
    [SerializeField] private int maxOctreeDepth = 7;
    [SerializeField] private int mixedNodeDepth = 7;
    [Min(1f)] public float minimumNodeSize = 5f;

 [Header("Restricted Area Clustering")]
    [Tooltip("Maximum horizontal distance between buildings that can belong to the same cluster.")]
    [Min(1f)] public float restrictedClusterDistance = 200f;
    [Tooltip("Maximum area of one restricted cluster in square metres.")]
    [Min(1f)] public float maximumRestrictedClusterArea = 250000f; // 0.25 km²
    [Tooltip("Maximum X dimension of one restricted cluster.")]
    [Min(1f)] public float maximumRestrictedClusterWidth = 500f;
    [Tooltip("Maximum Z dimension of one restricted cluster.")]
    [Min(1f)] public float maximumRestrictedClusterDepth = 500f;
    [Min(0f)] public float restrictedGeofencePadding = 30f;
    [Min(1f)] public float staticGeofenceHeight = 500f;
    //[Header("Restricted Building Clustering")]
    //[Tooltip("If true, all restricted records in the CSV become one geofence.")]
    //public bool mergeAllRestrictedBuildingsIntoOneGeofence = true;
    //[Min(1f)] public float restrictedClusterDistance = 250f;
    [Min(25f)] public float geofenceTerrainSampleSpacing = 100f;
    [Tooltip("Additional horizontal clearance around the geofence for the planning path.")]
    [Min(0f)] public float restrictedFlightClearance = 10f;
    public bool drawStaticGeofences = true;

    [Header("Restricted Categories")]
    public bool restrictIndustrial = true;
    public bool restrictAirport = true;
    public bool restrictMilitary = true;
    public bool restrictPower = true;
    public bool restrictPrison = true;
    public bool restrictSchool = true;
    public bool restrictHospital = true;

    [Header("Visualization")]
    public bool visualizePath = true;
    public bool showGridCells = false;
    public bool showFlightCorridor = true;
    public bool showStartEndMarkers = true;
    public Color pathColor = Color.red;
    public Color corridorColor = new Color(0f, 0.8f, 1f, 0.3f);
    public Color blockedCorridorColor = new Color(1f, 0f, 0f, 0.45f);
    public Color restrictedColor = new Color(1f, 0f, 0f, 0.35f);
    public Color emptyGridColor = new Color(0f, 1f, 0f, 0.05f);
    public Color occupiedGridColor = new Color(1f, 0f, 0f, 0.45f);
    public Color mixedGridColor = new Color(1f, 1f, 0f, 0.25f);
    public float pathLineWidth = 2f;

    [Header("Terrain")]
    public bool useTerrainCollision = false;
    //public float flatGroundHeight = 0f;

    // ============================================================
    // THETA* DISTANCE POINTS
    // ============================================================

    [Header("Theta* Distance Points")]
    [SerializeField]
    private float distancePointSpacing = 100f;   // 1 km
    [SerializeField]
    private float distancePointRadius = 10f;
    [SerializeField]
    private Color distancePointColor = Color.yellow;
    // Points generated every 1 km along the FINAL validated Theta* path
    private readonly List<Vector3> thetaDistancePoints = new List<Vector3>();
    public IReadOnlyList<Vector3> ThetaDistancePoints => thetaDistancePoints;
    public float DistancePointSpacing =>
    distancePointSpacing;


    private class BuildingInfo
    {
        public Vector3 worldPos;
        public string type;
        public float height;
    }

    private readonly List<BuildingInfo> buildingPoints = new List<BuildingInfo>();
    // These are the actual geofences used by the path planner.
    private readonly List<Bounds> restrictedAreaBounds = new List<Bounds>();
    public IReadOnlyList<Bounds> RestrictedAreas => restrictedAreaBounds;
    private enum NodeState
    {
        Empty,
        Occupied,
        Mixed
    }

    private class OctreeNode
    {
        public Bounds bounds;
        public NodeState state;
        public bool isLeaf = true;
        public readonly List<OctreeNode> children =
        new List<OctreeNode>();
        public float g = float.MaxValue;
        public float h = 0f;
        public OctreeNode parent;
        public float F => g + h;
    }

    private OctreeNode rootNode;
    private readonly List<OctreeNode> octreeNodes = new List<OctreeNode>();
    private readonly List<OctreeNode> leafNodes = new List<OctreeNode>();
    private readonly List<Vector3> unityWaypoints = new List<Vector3>();
    public IReadOnlyList<Vector3> UnityWaypoints => unityWaypoints;//10-08-26
    // in PreFlightPathPlanner
    public IReadOnlyList<Vector3> PlannedPath => pathPositions;//10-08-26 ->//18-08-26 (Mohit)

    private List<Vector3> pathPositions = new List<Vector3>();
    private readonly List<GameObject> debugObjects = new List<GameObject>();

    private GameObject debugRoot;
    private GameObject pathRoot;
    private LineRenderer lineRenderer;

    private Vector3 startPoint;
    private Vector3 endPoint;

    private int segmentID;
    private int expandedNodeCount;

    private float segmentLength;
    
    private float totalRouteLength;

    public float TotalRouteLength => totalRouteLength;

    private float accumulatedRouteLength;

    public bool IsReady { get; private set; }

    private IEnumerator Start()
    {
        IsReady = false;
        if (georeference == null)
        {
            Debug.LogError("Octree3DGridGenerator: Cesium Georeference is not assigned.");
            yield break;
        }
        /*
        if (csvFile == null)
        {
            Debug.LogError("Octree3DGridGenerator: CSV file is not assigned.");
            yield break;
        }*/

        yield return new WaitForSeconds(startupDelay);
        /*
        if (!LoadCSV())
            yield break;*/
        BuildStaticGeofenceClusters();
        RenderStaticGeofences();
        Debug.Log("Generated " + restrictedAreaBounds.Count + " restricted geofence(s).");

        for (int i = 0; i < restrictedAreaBounds.Count; i++)
        {
            Bounds b = restrictedAreaBounds[i];
            Debug.Log("[GEOFENCE " + i + "] Center=" + b.center + " Size=" + b.size + " Min=" + b.min + " Max=" + b.max);
        }
        if (gpsWaypoints == null || gpsWaypoints.Count < 2)
        {
            Debug.LogError("At least two GPS waypoints are required.");
            yield break;
        }
        unityWaypoints.Clear();
        foreach (GPSWaypoint gps in gpsWaypoints)
        {
            unityWaypoints.Add(GPSToUnity(gps.latitude,gps.longitude,gps.height));
        }


        List<Vector3> finalPath = new List<Vector3>();
        accumulatedRouteLength = 0f;

        for (int i = 0; i < unityWaypoints.Count - 1; i++)
        {
            segmentID = i;
            startPoint = unityWaypoints[i];
            endPoint = unityWaypoints[i + 1];
            Debug.Log("Planning segment " + i + " Start=" + startPoint + " End=" + endPoint);

            BuildOctree();
            if (pathPositions != null && pathPositions.Count > 0)
            {
                segmentLength = CalculatePathLength(pathPositions);
                accumulatedRouteLength += segmentLength;

                if (finalPath.Count > 0 && pathPositions.Count > 0)
                    pathPositions.RemoveAt(0);

                finalPath.AddRange(pathPositions);
            }
        }

        pathPositions = finalPath;
        totalRouteLength = CalculatePathLength(pathPositions);

        Debug.Log("FINAL PATH POINTS = " + pathPositions.Count + " TOTAL LENGTH = " + totalRouteLength);

        GenerateThetaDistancePoints();

        if (pathPositions.Count > 1)
        {
            RenderPath();
            RenderFlightCorridor();
            if (showStartEndMarkers)
                CreateStartEndMarkers();
            RenderThetaDistancePoints();
            SaveRunData();
        }

        IsReady = true;
    }

    private Vector3 GPSToUnity(double latitude, double longitude, double height)
    {
        double3 ecef = CesiumWgs84Ellipsoid.LongitudeLatitudeHeightToEarthCenteredEarthFixed(new double3(longitude, latitude, height));
        double3 unity = georeference.TransformEarthCenteredEarthFixedPositionToUnity(ecef);
        return new Vector3((float)unity.x, (float)unity.y, (float)unity.z);
    }
    /*
    private bool LoadCSV()
    {
        buildingPoints.Clear();
        string[] lines = csvFile.text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
        if (lines.Length < 2)
        {
            Debug.LogError("CSV contains no usable data.");
            return false;
        }
        string[] headers = lines[0].Split(',');
        Dictionary<string, int> column = new Dictionary<string, int>();

        for (int i = 0; i < headers.Length; i++)
        {
            string name = headers[i].Trim().Trim('"').ToLowerInvariant();
            if (!column.ContainsKey(name))
                column.Add(name, i);
        }

        int xIndex = column.ContainsKey("x") ? column["x"] : column.ContainsKey("longitude") ? column["longitude"] : -1;

        int yIndex = column.ContainsKey("y") ? column["y"] : column.ContainsKey("latitude") ? column["latitude"] : -1;

        int zIndex = column.ContainsKey("z") ? column["z"] : column.ContainsKey("height") ? column["height"] :
                                                             column.ContainsKey("altitude") ? column["altitude"] : -1;

        int buildingIndex = column.ContainsKey("building") ? column["building"] : -1;

        int amenityIndex = column.ContainsKey("amenity_1") ? column["amenity_1"] : -1;

        int landuseIndex = column.ContainsKey("landuse") ? column["landuse"] : -1;

        int typeIndex = column.ContainsKey("type") ? column["type"] : column.ContainsKey("category") ? column["category"] :
                                                                      column.ContainsKey("restriction") ? column["restriction"] : -1;

        int firstDataRow = 1;
        // longitude,latitude,height,category
        if (xIndex < 0 || yIndex < 0 || zIndex < 0)
        {
            string[] first = lines[0].Split(',');
            float dummy;

            bool headerless = first.Length >= 4 && float.TryParse(first[0].Trim('"'),NumberStyles.Float,CultureInfo.InvariantCulture,out dummy) &&
                float.TryParse(first[1].Trim('"'), NumberStyles.Float, CultureInfo.InvariantCulture, out dummy) &&
                float.TryParse(first[2].Trim('"'), NumberStyles.Float,CultureInfo.InvariantCulture,out dummy);

            if (headerless)
            {
                xIndex = 0;
                yIndex = 1;
                zIndex = 2;
                typeIndex = 3;
                firstDataRow = 0;
            }
        }

        for (int i = firstDataRow; i < lines.Length; i++)
        {
            string[] parts = lines[i].Split(',');
            try
            {
                float x = GetFloat(parts, xIndex);
                float y = GetFloat(parts, yIndex);
                float z = GetFloat(parts, zIndex);

                float height = GetBuildingHeight(parts, column);

                string type = "";

                if (buildingIndex >= 0)
                    type += " building:" + parts[buildingIndex];

                if (amenityIndex >= 0)
                    type += " amenity:" + parts[amenityIndex];

                if (landuseIndex >= 0)
                    type += " landuse:" + parts[landuseIndex];

                if (typeIndex >= 0)
                    type += " type:" + parts[typeIndex];

                double3 geo = new double3(x, y, z);

                double3 unity = georeference.TransformEarthCenteredEarthFixedPositionToUnity(CesiumWgs84Ellipsoid
                                             .LongitudeLatitudeHeightToEarthCenteredEarthFixed(geo));

                Vector3 raw = new Vector3((float)unity.x,(float)unity.y,(float)unity.z);
                float groundY = raw.y;
                if (IsSingleBuildingRestricted(type))
                {
                    float sampled = GetTerrainSurfaceY(raw.x,raw.z,raw.y);
                    if (!float.IsNaN(sampled))
                        groundY = sampled;
                }
                buildingPoints.Add(new BuildingInfo
                { 
                    worldPos = new Vector3(raw.x,groundY + height * 0.5f,raw.z),
                    type = type.ToLowerInvariant(),
                    height = height
                });
            }
            catch (Exception e)
            {
                Debug.LogWarning("Skipping CSV row " + i + ": " + e.Message);
            }
        }

        Debug.Log("Loaded " + buildingPoints.Count + " CSV records.");
        return buildingPoints.Count > 0;
    }*/

    private float GetFloat(string[] row, int index)
    {
        if (index < 0 || index >= row.Length)
            return 0f;

        float value;

        float.TryParse(row[index].Trim('"'),NumberStyles.Float,CultureInfo.InvariantCulture,out value);
        return value;
    }

    private float GetBuildingHeight(string[] parts,Dictionary<string, int> column)
    {
        if (column.ContainsKey("height"))
        {
            float h = GetFloat(parts, column["height"]);
            if (h > 0f)
                return h;
        }

        if (column.ContainsKey("building:levels"))
        {
            float levels = GetFloat(parts, column["building:levels"]);
            if (levels > 0f)
                return levels * 35f;
        }
        return 240f;
    }

    private float GetTerrainSurfaceY(float x,float z,float rawY)
    {
        Ray ray = new Ray(new Vector3(x, rawY + 10000f, z),Vector3.down);

       /* RaycastHit[] hits = Physics.RaycastAll(ray,20000f, Physics.DefaultRaycastLayers);*/
        RaycastHit[] hits = Physics.RaycastAll( ray, 20000f, terrainLayer, QueryTriggerInteraction.Ignore);
        float highest = float.NaN;
        foreach (RaycastHit hit in hits)
        {
            if (hit.collider == null)
                continue;
            if (debugRoot != null &&
                hit.collider.transform.IsChildOf(debugRoot.transform))
                continue;
            highest = float.IsNaN(highest) ? hit.point.y : Mathf.Max(highest, hit.point.y);
        }
        if (!float.IsNaN(highest))
            return highest;
        if (Physics.Raycast(ray,out RaycastHit terrainHit,20000f,terrainLayer))
        {
            return terrainHit.point.y;
        }
        return float.NaN;
    }

    private float SampleTerrainHeight(float x, float z)
    {
        float h = GetTerrainSurfaceY(x, z, 1000f);
        return float.IsNaN(h) ? 0f : h;
    }

    // ============================================================
    // RESTRICTED CLUSTER FORMATION
    // ============================================================

    private bool IsSingleBuildingRestricted(string type)
    {
        string t = (type ?? "").ToLowerInvariant();

        if (restrictIndustrial && t.Contains("industrial")) return true;
        if (restrictAirport && t.Contains("airport")) return true;
        if (restrictMilitary && t.Contains("military")) return true;
        if (restrictPower && t.Contains("power")) return true;
        if (restrictPrison && t.Contains("prison")) return true;
        if (restrictSchool && t.Contains("school")) return true;
        if (restrictHospital && t.Contains("hospital")) return true;
        return false;
    }

    /*private void BuildStaticGeofenceClusters()
    {
        restrictedAreaBounds.Clear();

        List<BuildingInfo> restrictedBuildings = buildingPoints.Where(p => IsSingleBuildingRestricted(p.type)).ToList();

        Debug.Log("Restricted CSV records = " + restrictedBuildings.Count);
        if (restrictedBuildings.Count == 0)
            return;

        bool[] visited = new bool[restrictedBuildings.Count];

        float linkDistanceSqr = mergeAllRestrictedBuildingsIntoOneGeofence ? float.MaxValue : restrictedClusterDistance * restrictedClusterDistance;

        for (int seed = 0;seed < restrictedBuildings.Count; seed++)
        {
            if (visited[seed])
                continue;

            List<BuildingInfo> cluster = new List<BuildingInfo>();
            Queue<int> queue =  new Queue<int>();
            visited[seed] = true;
            queue.Enqueue(seed);
            while (queue.Count > 0)
            {
                int current = queue.Dequeue();
                cluster.Add(restrictedBuildings[current]);

                for (int i = 0;
                     i < restrictedBuildings.Count;
                     i++)
                {
                    if (visited[i])
                        continue;

                    Vector3 d = restrictedBuildings[i].worldPos - restrictedBuildings[current].worldPos;
                    d.y = 0f;
                    if (d.sqrMagnitude <= linkDistanceSqr)
                    {
                        visited[i] = true;
                        queue.Enqueue(i);
                    }
                }
            }
            CreateGeofenceFromCluster(cluster);
        }
    }*/
    private void BuildStaticGeofenceClusters()
    {
        restrictedAreaBounds.Clear();
        List<BuildingInfo> restrictedBuildings = buildingPoints.Where(p => IsSingleBuildingRestricted(p.type)).ToList();
        Debug.Log("Restricted CSV records = " + restrictedBuildings.Count);
        if (restrictedBuildings.Count == 0)
            return;
        bool[] assigned = new bool[restrictedBuildings.Count];
        for (int seed = 0;seed < restrictedBuildings.Count;seed++)
        {
            if (assigned[seed])
                continue;
            List<BuildingInfo> cluster = new List<BuildingInfo>();
            Queue<int> queue = new Queue<int>();
            assigned[seed] = true;
            queue.Enqueue(seed);
            while (queue.Count > 0)
            {
                int current = queue.Dequeue();
                BuildingInfo currentBuilding = restrictedBuildings[current];
                // Try to add every nearby building
                for (int i = 0;i < restrictedBuildings.Count;i++)
                {
                    if (assigned[i])
                        continue;
                    BuildingInfo candidate = restrictedBuildings[i];
                    float distance = HorizontalDistance(currentBuilding.worldPos, candidate.worldPos);
                // ------------------------------------------------
                // CONDITION 1: BUILDINGS MUST BE NEARBY
                // ------------------------------------------------
                    if (distance > restrictedClusterDistance)
                    {
                        continue;
                    }
                // ------------------------------------------------
                // CONDITION 2:
                // Check whether adding candidate keeps the
                // resulting cluster within the user-defined area.
                // ------------------------------------------------
                    List<BuildingInfo> testCluster = new List<BuildingInfo>(cluster);
                    testCluster.Add(candidate);
                    if (!ClusterFitsLimits(testCluster))
                    {
                        continue;
                    }
                    assigned[i] = true;
                    queue.Enqueue(i);
                }
                if (!cluster.Contains(currentBuilding))
                    cluster.Add(currentBuilding);
            }
            if (cluster.Count > 0)
            {
                CreateGeofenceFromCluster(cluster);
            }
        }
        Debug.Log("Generated " + restrictedAreaBounds.Count + " restricted geofences.");
    }
    
    private float HorizontalDistance(Vector3 a,Vector3 b)
    {
        float dx = a.x - b.x;
        float dz = a.z - b.z;
        return Mathf.Sqrt(dx * dx + dz * dz);
    }
    private bool ClusterFitsLimits(List<BuildingInfo> cluster)
    {
        if (cluster == null ||
            cluster.Count == 0)
        {
            return true;
        }
        float minX = float.MaxValue;
        float maxX = float.MinValue;
        float minZ = float.MaxValue;
        float maxZ = float.MinValue;
        foreach (BuildingInfo building in cluster)
        {
            minX = Mathf.Min(minX,building.worldPos.x);
            maxX = Mathf.Max(maxX,building.worldPos.x);
            minZ = Mathf.Min(minZ,building.worldPos.z);
            maxZ = Mathf.Max(maxZ,building.worldPos.z);
    }
    // Include the padding that will eventually be applied
    minX -= restrictedGeofencePadding;
    maxX += restrictedGeofencePadding;
    minZ -= restrictedGeofencePadding;
    maxZ += restrictedGeofencePadding;
    float width = maxX - minX;
    float depth = maxZ - minZ;
    float area = width * depth;
    // Maximum dimensions
    if (width > maximumRestrictedClusterWidth)
    {
        return false;
    }
    if (depth > maximumRestrictedClusterDepth)
    {
        return false;
    }
    // Maximum area
    if (area > maximumRestrictedClusterArea)
    {
        return false;
    }
    return true;
}


    private void CreateGeofenceFromCluster(List<BuildingInfo> cluster)
    {
        if (cluster == null || cluster.Count == 0)
            return;

        float minX = float.MaxValue;
        float maxX = float.MinValue;
        float minZ = float.MaxValue;
        float maxZ = float.MinValue;
        float fallbackGround = float.MinValue;

        foreach (BuildingInfo b in cluster)
        {
            minX = Mathf.Min(minX, b.worldPos.x);
            maxX = Mathf.Max(maxX, b.worldPos.x);
            minZ = Mathf.Min(minZ, b.worldPos.z);
            maxZ = Mathf.Max(maxZ, b.worldPos.z);

            float ground = b.worldPos.y - b.height * 0.5f;
            fallbackGround = Mathf.Max(fallbackGround, ground);
        }
        minX -= restrictedGeofencePadding;
        maxX += restrictedGeofencePadding;
        minZ -= restrictedGeofencePadding;
        maxZ += restrictedGeofencePadding;

        float groundY = GetHighestTerrainInFootprint( minX, maxX, minZ, maxZ,fallbackGround);

        if (float.IsNaN(groundY))
            groundY = fallbackGround;
        Bounds geofence = new Bounds();
        geofence.SetMinMax(new Vector3(minX, groundY, minZ),
                          new Vector3(maxX,groundY + staticGeofenceHeight,maxZ));
        restrictedAreaBounds.Add(geofence);

        Debug.Log("[GEOFENCE CREATED] Buildings=" + cluster.Count + " Center=" + geofence.center + " Size=" + geofence.size);
    }

    private float GetHighestTerrainInFootprint(float minX,float maxX,float minZ,float maxZ,float fallback)
    {
        float highest = fallback;
        for (float x = minX;x <= maxX;x += geofenceTerrainSampleSpacing)
        {
            for (float z = minZ;z <= maxZ;z += geofenceTerrainSampleSpacing)
            {
                float h = GetTerrainSurfaceY(x, z, fallback);

                if (!float.IsNaN(h))
                    highest = Mathf.Max(highest, h);
            }
        }

        Vector2[] samples = {new Vector2(minX, minZ), new Vector2(minX, maxZ),new Vector2(maxX, minZ), new Vector2(maxX, maxZ),
                             new Vector2((minX + maxX) * 0.5f,(minZ + maxZ) * 0.5f)};
        foreach (Vector2 s in samples)
        {
            float h = GetTerrainSurfaceY(s.x,s.y,fallback);

            if (!float.IsNaN(h))
                highest = Mathf.Max(highest, h);
        }

        return highest;
    }

    // ============================================================
    // RESTRICTED-AREA GEOMETRY
    // ============================================================

    private Bounds GetPlanningRestrictedBounds(Bounds source)
    {
        Bounds b = source;
        // X/Z only. The geofence is a no-fly footprint at every altitude.
        float expansion = restrictedFlightClearance + flightCorridorWidth * 0.5f;
        b.Expand(new Vector3(expansion * 2f,0f,expansion * 2f));
        return b;
    }

    private bool SegmentIntersectsRestrictedArea(Vector3 start,Vector3 end)
    {
        if (restrictedAreaBounds.Count == 0)
            return false;

        Vector2 a = new Vector2(start.x, start.z);
        Vector2 b = new Vector2(end.x, end.z);

        foreach (Bounds source in restrictedAreaBounds)
        {
            Bounds r = GetPlanningRestrictedBounds(source);

            if (PointInsideXZ(a, r) || PointInsideXZ(b, r))
            {
                return true;
            }

            if (SegmentIntersectsRectXZ(a, b, r))
                return true;
        }
        return false;
    }

    private bool PointInsideXZ(Vector2 p, Bounds b)
    {
        return
            p.x >= b.min.x &&
            p.x <= b.max.x &&
            p.y >= b.min.z &&
            p.y <= b.max.z;
    }

    private bool SegmentIntersectsRectXZ( Vector2 a,Vector2 b, Bounds r)
    {
        float tMin = 0f;
        float tMax = 1f;
        Vector2 d = b - a;

        if (!ClipSegment(-d.x,a.x - r.min.x,ref tMin,ref tMax))
            return false;

        if (!ClipSegment(d.x,r.max.x - a.x,ref tMin,ref tMax))
            return false;

        if (!ClipSegment(-d.y,a.y - r.min.z,ref tMin,ref tMax))
            return false;

        if (!ClipSegment(d.y,r.max.z - a.y,ref tMin,ref tMax))
            return false;
        return tMin <= tMax;
    }

    private bool ClipSegment(float p,float q,ref float tMin,ref float tMax)
    {
        if (Mathf.Abs(p) < 1e-6f)
            return q >= 0f;

        float t = q / p;

        if (p < 0f)
        {
            if (t > tMax)
                return false;

            if (t > tMin)
                tMin = t;
        }
        else
        {
            if (t < tMin)
                return false;

            if (t < tMax)
                tMax = t;
        }

        return true;
    }

    // ============================================================
    // PLANNING CORRIDOR
    // ============================================================

    private Bounds GetCorridorBounds()
    {
        Vector3 min = Vector3.Min(startPoint, endPoint);
        Vector3 max = Vector3.Max(startPoint, endPoint);

        min.x -= corridorWidth;
        min.z -= corridorWidth;
        max.x += corridorWidth;
        max.z += corridorWidth;

        // Include every restricted footprint in the planning domain.
        foreach (Bounds source in restrictedAreaBounds)
        {
            Bounds r = GetPlanningRestrictedBounds(source);

            min.x = Mathf.Min(min.x, r.min.x);
            max.x = Mathf.Max(max.x, r.max.x);
            min.z = Mathf.Min(min.z, r.min.z);
            max.z = Mathf.Max(max.z, r.max.z);
        }
        min.y = Mathf.Min(startPoint.y,endPoint.y) - corridorHeight;
        max.y = Mathf.Max(startPoint.y,endPoint.y) + corridorHeight;
        foreach (Bounds source in restrictedAreaBounds)
        {
            Bounds r = GetPlanningRestrictedBounds(source);
            min.y = Mathf.Min(min.y, r.min.y);
            max.y = Mathf.Max(max.y, r.max.y);
        }
        Vector3 finalSize = max - min;
        // Prevent zero/negative dimensions
        finalSize.x = Mathf.Max(finalSize.x, minimumNodeSize);
        finalSize.y = Mathf.Max(finalSize.y, minimumNodeSize);
        finalSize.z = Mathf.Max(finalSize.z, minimumNodeSize);
        Bounds result = new Bounds((min + max) * 0.5f,finalSize);
        result.Encapsulate(startPoint);
        result.Encapsulate(endPoint);

        Debug.Log(
        "[PLANNING BOUNDS]" +
        "\nCenter = " + result.center +
        "\nSize = " + result.size +
        "\nMin = " + result.min +
        "\nMax = " + result.max +
        "\nStart inside = " +
        result.Contains(startPoint) +
        "\nEnd inside = " +
        result.Contains(endPoint));
        return result;
    /*
        float lowestTerrain = float.MaxValue;

        for (float x = min.x;
             x <= max.x;
             x += 25f)
        {
            for (float z = min.z;
                 z <= max.z;
                 z += 25f)
            {
                lowestTerrain =
                    Mathf.Min(
                        lowestTerrain,
                        SampleTerrainHeight(x, z)
                    );
            }
        }

        if (float.IsInfinity(lowestTerrain))
            lowestTerrain = 0f;

        min.y = lowestTerrain - 20f;

        max.y =
            Mathf.Max(
                startPoint.y,
                endPoint.y
            ) + corridorHeight;

        return new Bounds(
            (min + max) * 0.5f,
            max - min
        );*/
    }

    // ============================================================
    // PLANNING OCTREE
    // ============================================================

    private void BuildOctree()
    {
        octreeNodes.Clear();
        leafNodes.Clear();
        pathPositions.Clear();

        Bounds corridorBounds = GetCorridorBounds();

        rootNode = new OctreeNode
        {
            bounds = corridorBounds
        };

        BuildAdaptiveOctree(rootNode, 0);
        CollectOctreeNodes(rootNode);

        OctreeNode startNode = GetContainingLeafNode(startPoint);
        OctreeNode endNode = GetContainingLeafNode(endPoint);

        if (startNode == null)
        {
            Debug.LogError(
            "[OCTREE ERROR] START POINT NOT CONTAINED" +
            "\nStart = " + startPoint +
            "\nRoot Min = " + rootNode.bounds.min +
            "\nRoot Max = " + rootNode.bounds.max
            );
            return;
        }
        if (endNode == null)
        {
            Debug.LogError(
            "[OCTREE ERROR] END POINT NOT CONTAINED" +
            "\nEnd = " + endPoint +
            "\nRoot Min = " + rootNode.bounds.min +
            "\nRoot Max = " + rootNode.bounds.max    );
            return;
        }
        if (startNode.state == NodeState.Occupied)
            startNode = GetClosestFreeLeaf(startPoint);

        if (endNode.state == NodeState.Occupied)
            endNode = GetClosestFreeLeaf(endPoint);

        if (startNode == null || endNode == null)
        {
            Debug.LogError(
                "Unable to find free start/end octree nodes."
            );
            return;
        }

        expandedNodeCount = 0;

        bool found = RunOctreeThetaStar(startNode, endNode, out pathPositions);

        Debug.Log(
            "Segment " + segmentID +
            " PathFound=" + found +
            " Nodes=" + expandedNodeCount +
            " PathPoints=" + pathPositions.Count
        );

        if (!found)
        {
            pathPositions.Clear();
            return;
        }

        if (!IsCompletePathValid(pathPositions))
        {
            Debug.LogError("Theta* generated an invalid path. " + "The path will NOT be rendered.");

            pathPositions.Clear();
        }
    }

    private void BuildAdaptiveOctree(OctreeNode node,int depth)
    {
        node.state = EvaluateNode(node.bounds);
        node.isLeaf = true;

        if (depth >= maxOctreeDepth ||  node.bounds.size.x <= minimumNodeSize)
        {
            if (node.state == NodeState.Mixed)
                node.state = NodeState.Occupied;

            return;
        }

        if (node.state == NodeState.Mixed)
        {
            if (depth < mixedNodeDepth &&
                node.bounds.size.x > minimumNodeSize)
            {
                SubdivideNode(node, depth);
            }
            else
            {
                node.state = NodeState.Occupied;
            }
        }
    }

    private NodeState EvaluateNode(Bounds bounds)
    {
        // 1. RESTRICTED GEOFENCE
        foreach (Bounds source in restrictedAreaBounds)
        {
            Bounds restricted = GetPlanningRestrictedBounds(source);

            bool xOverlap = bounds.max.x >= restricted.min.x &&
                bounds.min.x <= restricted.max.x;

            bool zOverlap = bounds.max.z >= restricted.min.z &&
                bounds.min.z <= restricted.max.z;

            if (!xOverlap || !zOverlap)
                continue;

            bool fullyInside = bounds.min.x >= restricted.min.x &&
                bounds.max.x <= restricted.max.x &&
                bounds.min.z >= restricted.min.z &&
                bounds.max.z <= restricted.max.z;

            if (fullyInside)
                return NodeState.Occupied;

            return NodeState.Mixed;
        }

       /* // 2. TERRAIN
        float terrainHeight =
            SampleTerrainHeight(
                bounds.center.x,
                bounds.center.z
            );

        float terrainLimit =
            terrainHeight + obstacleClearance;

        if (bounds.max.y < terrainLimit)
            return NodeState.Occupied;

        if (bounds.min.y < terrainLimit &&
            bounds.max.y > terrainLimit)
            return NodeState.Mixed;
*/
    // 2. TERRAIN
    if (useTerrainCollision)
    {
        float terrainHeight = SampleTerrainHeight(bounds.center.x,bounds.center.z);
        float terrainLimit = terrainHeight + obstacleClearance;
        if (bounds.max.y < terrainLimit)
        return NodeState.Occupied;

        if (bounds.min.y < terrainLimit &&
        bounds.max.y > terrainLimit)
        return NodeState.Mixed;
    }
        // 3. BUILDINGS
        float buildingHeight = SampleBuildingHeight(bounds.center.x,bounds.center.z);

        float buildingLimit = buildingHeight + buildingClearance + flightCorridorHeight * 0.5f;

        if (bounds.max.y < buildingLimit)
            return NodeState.Occupied;

        Collider[] hits = Physics.OverlapBox(bounds.center,bounds.extents,Quaternion.identity,buildingLayer);

        if (hits.Length > 0)
            return NodeState.Mixed;

        return NodeState.Empty;
    }

    private void SubdivideNode(OctreeNode node,int depth)
    {
        node.isLeaf = false;

        Vector3 childSize = node.bounds.size * 0.5f;
        Vector3 childExtent = childSize * 0.5f;
        Vector3 center = node.bounds.center;

        for (int x = -1; x <= 1; x += 2)
        {
            for (int y = -1; y <= 1; y += 2)
            {
                for (int z = -1; z <= 1; z += 2)
                {
                    Vector3 offset = new Vector3(x * childExtent.x,y * childExtent.y,z * childExtent.z);

                    OctreeNode child = new OctreeNode
                    {
                        bounds = new Bounds(center + offset, childSize)
                    };

                    node.children.Add(child);
                    BuildAdaptiveOctree(child,depth + 1);
                }
            }
        }
    }

    private void CollectOctreeNodes(OctreeNode node)
    {
        octreeNodes.Add(node);

        if (node.isLeaf)
        {
            leafNodes.Add(node);
            return;
        }

        foreach (OctreeNode child in node.children)
            CollectOctreeNodes(child);
    }

    private OctreeNode GetContainingLeafNode(Vector3 position)
    {
        foreach (OctreeNode node in leafNodes)
        {
            if (node.bounds.Contains(position))
                return node;
        }

        return null;
    }

    private OctreeNode GetClosestFreeLeaf(Vector3 position)
    {
        OctreeNode best = null;
        float bestDistance = float.MaxValue;

        foreach (OctreeNode node in leafNodes)
        {
            if (node.state == NodeState.Occupied)
                continue;

            float d = Vector3.Distance(node.bounds.center,position);

            if (d < bestDistance)
            {
                bestDistance = d;
                best = node;
            }
        }

        return best;
    }

    // ============================================================
    // NEIGHBORS
    // ============================================================

    private List<OctreeNode> GetOctreeNeighbors(
        OctreeNode current)
    {
        List<OctreeNode> neighbors = new List<OctreeNode>();

        Bounds expanded = current.bounds;
        expanded.Expand(0.1f);

        foreach (OctreeNode node in leafNodes)
        {
            if (node == current)
                continue;

            if (node.state == NodeState.Occupied)
                continue;

            if (expanded.Intersects(node.bounds))
                neighbors.Add(node);
        }

        return neighbors;
    }

    // ============================================================
    // THETA*
    // ============================================================

    private bool RunOctreeThetaStar(OctreeNode startNode,OctreeNode endNode,out List<Vector3> result)
    {
        result = new List<Vector3>();
        foreach (OctreeNode node in leafNodes)
        {
            node.g = float.MaxValue;
            node.h = 0f;
            node.parent = null;
        }

        startNode.g = 0f;
        startNode.h = Vector3.Distance(startNode.bounds.center,endNode.bounds.center);

        List<OctreeNode> open = new List<OctreeNode>();

        HashSet<OctreeNode> closed = new HashSet<OctreeNode>();
        open.Add(startNode);
        while (open.Count > 0)
        {
            OctreeNode current = open.OrderBy(n => n.F).First();

            expandedNodeCount++;
            open.Remove(current);

            if (current == endNode)
            {
                ReconstructOctreePath(current,result);
                result = SmoothPath(result);
                result.Insert(0, startPoint);
                result.Add(endPoint);

                if (!IsCompletePathValid(result))
                {
                    Debug.LogError("FINAL PATH VALIDATION FAILED.");
                    result.Clear();
                    return false;
                }
                return true;
            }

            closed.Add(current);

            List<OctreeNode> neighbors = GetOctreeNeighbors(current);

            foreach (OctreeNode neighbor in neighbors)
            {
                if (neighbor.state == NodeState.Occupied)
                    continue;

                if (closed.Contains(neighbor))
                    continue;

                OctreeNode parent = current.parent;

                if (parent != null && HasLineOfSightOctree(parent,neighbor))
                {
                    float newG = parent.g + Vector3.Distance(parent.bounds.center,neighbor.bounds.center);

                    if (newG < neighbor.g)
                    {
                        neighbor.g = newG;
                        neighbor.parent = parent;

                        neighbor.h = Vector3.Distance(neighbor.bounds.center,endNode.bounds.center);

                        if (!open.Contains(neighbor))
                            open.Add(neighbor);
                    }
                }
                else
                {
                    float newG = current.g +Vector3.Distance(current.bounds.center,neighbor.bounds.center);

                    if (newG < neighbor.g)
                    {
                        neighbor.g = newG;
                        neighbor.parent = current;

                        neighbor.h = Vector3.Distance(neighbor.bounds.center,endNode.bounds.center);

                        if (!open.Contains(neighbor))
                            open.Add(neighbor);
                    }
                }
            }
        }

        return false;
    }

    // ============================================================
    // LINE OF SIGHT
    // ============================================================

    private bool HasLineOfSightOctree(OctreeNode a,OctreeNode b)
    {
        return HasLineOfSightPosition(a.bounds.center,b.bounds.center);
    }

    private bool HasLineOfSightPosition(Vector3 start,Vector3 end)
    {
        // HARD restricted-area check.
        if (SegmentIntersectsRestrictedArea(start, end))
            return false;

        if (Physics.Linecast(start,end,out RaycastHit hit,buildingLayer))
        {
            return false;
        }
        if (useTerrainCollision)
        {
        float distance = Vector3.Distance(start, end);
        int samples = Mathf.Max(10,Mathf.CeilToInt(distance / 10f));
        for (int i = 0; i <= samples; i++)
        {
            float t = i / (float)samples;
            Vector3 p = Vector3.Lerp(start, end, t);
            float terrain = SampleTerrainHeight(p.x, p.z);
            if (p.y < terrain + obstacleClearance)
                return false;
        }
        }
        return true;
    }

    // ============================================================
    // RECONSTRUCTION / SMOOTHING
    // ============================================================

    private void ReconstructOctreePath(OctreeNode node,List<Vector3> path)
    {
        while (node != null)
        {
            path.Add(node.bounds.center);
            node = node.parent;
        }
        path.Reverse();
    }

    private List<Vector3> SmoothPath(List<Vector3> path)
    {
        if (path == null || path.Count < 3)
            return path;

        List<Vector3> smooth = new List<Vector3>();

        int current = 0;
        smooth.Add(path[0]);
        while (current < path.Count - 1)
        {
            int furthest = current + 1;

            for (int i = path.Count - 1;i > current;i--)
            {
                if (HasLineOfSightPosition(path[current],path[i]))
                {
                    furthest = i;
                    break;
                }
            }

            smooth.Add(path[furthest]);
            current = furthest;
        }
        return smooth;
    }

    // ============================================================
    // FINAL HARD VALIDATION
    // ============================================================

    private bool IsCompletePathValid(List<Vector3> path)
    {
        if (path == null || path.Count < 2)
            return false;

        for (int i = 0; i < path.Count - 1; i++)
        {
            Vector3 a = path[i];
            Vector3 b = path[i + 1];

            if (SegmentIntersectsRestrictedArea(a, b))
            {
                Debug.LogError("[INVALID PATH] Segment " + i + " intersects restricted geofence.");
                return false;
            }

            if (Physics.Linecast(a, b, buildingLayer))
            {
                Debug.LogError("[INVALID PATH] Segment " + i + " intersects building.");
                return false;
            }
            if (useTerrainCollision)
            {
            float distance = Vector3.Distance(a, b);

            int samples = Mathf.Max(10,Mathf.CeilToInt(distance / 10f));
            for (int j = 0; j <= samples; j++)
            {
                float t = j / (float)samples;
                Vector3 p = Vector3.Lerp(a, b, t);
                float terrain = SampleTerrainHeight(p.x, p.z);
                if (p.y < terrain + obstacleClearance)
                {
                    Debug.LogError("[INVALID PATH] Segment " + i + " intersects terrain.");
                    return false;
                }
            }
            }
        }

        return true;
    }

    // ============================================================
    // BUILDING HEIGHT
    // ============================================================

    private float SampleBuildingHeight(float x,float z)
    {
        Ray ray = new Ray(new Vector3(x, 10000f, z), Vector3.down);

        if (Physics.Raycast(ray,out RaycastHit hit,20000f,buildingLayer))
        {
            return hit.point.y;
        }
        return 0f;
    }

    // ============================================================
    // VISUALIZATION
    // ============================================================

    private void RenderStaticGeofences()
    {
        if (!drawStaticGeofences)
            return;

        EnsureDebugRoot();

        foreach (Bounds b in restrictedAreaBounds)
        {
            CreateDebugBox(b,restrictedColor,"Restricted_Geofence");
        }
    }

    private void CreateDebugBox(Bounds bounds,Color color,string objectName)
    {
        GameObject box =GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = objectName;
        box.transform.position = bounds.center;
        box.transform.localScale = bounds.size;

        box.transform.SetParent(debugRoot.transform,true);

        Collider c = box.GetComponent<Collider>();

        if (c != null)
            Destroy(c);

        Renderer r = box.GetComponent<Renderer>();

        if (r != null)
        {
            Shader shader = Shader.Find("Sprites/Default");
            if (shader != null)
            {
                Material m = new Material(shader);

                m.color = color;
                r.material = m;
            }
        }

        debugObjects.Add(box);
    }

    private void RenderPath()
    {
        if (!visualizePath || pathPositions == null || pathPositions.Count == 0)
            return;

        if (pathRoot != null)
            Destroy(pathRoot);

        pathRoot = new GameObject("ThetaStarPath");

        lineRenderer = pathRoot.AddComponent<LineRenderer>();

        Shader shader = Shader.Find("Sprites/Default");

        if (shader != null)
            lineRenderer.material = new Material(shader);

        lineRenderer.useWorldSpace = true;
        lineRenderer.positionCount = pathPositions.Count;
        lineRenderer.startWidth = pathLineWidth;
        lineRenderer.endWidth = pathLineWidth;
        lineRenderer.startColor = pathColor;
        lineRenderer.endColor = pathColor;

        lineRenderer.SetPositions( pathPositions.ToArray());
    }

    private void CreateStartEndMarkers()
    {
        GameObject start = GameObject.CreatePrimitive(PrimitiveType.Sphere);

        start.name = "START GPS";
        start.transform.position = unityWaypoints[0];
        start.transform.localScale = Vector3.one * 20f;
        Destroy(start.GetComponent<Collider>());
        GameObject end =GameObject.CreatePrimitive(PrimitiveType.Sphere);

        end.name = "END GPS";
        end.transform.position = unityWaypoints[unityWaypoints.Count - 1];
        end.transform.localScale = Vector3.one * 20f;
        Destroy(end.GetComponent<Collider>());
    }
    private void RenderThetaDistancePoints()
    {
        if (thetaDistancePoints == null ||
            thetaDistancePoints.Count == 0)
        {
            Debug.Log("[DISTANCE POINTS] No points to render.");
            return;
        }

        EnsureDebugRoot();

        // Remove old distance-point objects
        for (int i = debugObjects.Count - 1; i >= 0; i--)
        {
            GameObject obj = debugObjects[i];

            if (obj != null &&
                obj.name.StartsWith("ThetaDistancePoint_"))
            {
                Destroy(obj);
                debugObjects.RemoveAt(i);
            }
        }

        for (int i = 0; i < thetaDistancePoints.Count; i++)
        {
            GameObject point = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            point.name = "ThetaDistancePoint_" + (i + 1);
            point.transform.position = thetaDistancePoints[i];
            point.transform.localScale = Vector3.one * distancePointRadius;
            point.transform.SetParent(
                debugRoot.transform,
                true
            );
            Collider collider = point.GetComponent<Collider>();

            if (collider != null)
                Destroy(collider);

            Renderer renderer = point.GetComponent<Renderer>();

            if (renderer != null)
            {
                Shader shader = Shader.Find("Sprites/Default");

                if (shader != null)
                {
                    Material material = new Material(shader);
                    material.color = distancePointColor;
                    renderer.material = material;
                }
            }

            debugObjects.Add(point);

            Debug.Log(
                "[DISTANCE POINT] " +
                (i + 1) +
                " = " +
                thetaDistancePoints[i]
            );
        }
    }

    private void EnsureDebugRoot()
    {
        if (debugRoot != null)
            return;

        debugRoot = new GameObject("Combined_Octree_Debug");

        if (georeference != null)
        {
            debugRoot.transform.SetParent(georeference.transform,true);
        }
    }

private void RenderFlightCorridor()
{
    if (!showFlightCorridor)
        return;

    if (pathPositions == null || pathPositions.Count < 2)
        return;

    GameObject corridorRoot = GameObject.Find("FlightCorridor");

    if (corridorRoot != null)
        Destroy(corridorRoot);

    corridorRoot = new GameObject("FlightCorridor");

    for (int i = 0;i < pathPositions.Count - 1;i++)
    {
        Vector3 start = pathPositions[i];

        Vector3 end = pathPositions[i + 1];

        Vector3 direction = end - start;

        float length = direction.magnitude;

        if (length < 0.01f)
            continue;

        Vector3 center = (start + end) * 0.5f;

        GameObject segment = GameObject.CreatePrimitive(PrimitiveType.Cube);

        segment.name = "CorridorSegment_" + i;

        segment.transform.position = center;

        segment.transform.rotation = Quaternion.LookRotation(direction.normalized);

        segment.transform.localScale = new Vector3(flightCorridorWidth,flightCorridorHeight,length);

        segment.transform.SetParent(corridorRoot.transform,true);

        Collider collider = segment.GetComponent<Collider>();

        if (collider != null)
            Destroy(collider);

        Renderer renderer = segment.GetComponent<Renderer>();

        if (renderer != null)
        {
            Shader shader = Shader.Find("Sprites/Default");

            if (shader != null)
            {
                Material material = new Material(shader);
                material.color = corridorColor;
                renderer.material = material;
            }
        }
    }
}
    private void OnDrawGizmos()
    {
        if (showGridCells && leafNodes != null)
        {
            foreach (OctreeNode node in leafNodes)
            {
                switch (node.state)
                {
                    case NodeState.Empty:
                        Gizmos.color = emptyGridColor;
                        break;

                    case NodeState.Occupied:
                        Gizmos.color = occupiedGridColor;
                        break;

                    case NodeState.Mixed:
                        Gizmos.color = mixedGridColor;
                        break;
                }

                Gizmos.DrawWireCube(node.bounds.center,node.bounds.size);
            }
        }

        if (pathPositions != null && pathPositions.Count > 1)
        {
            Gizmos.color = pathColor;

            for (int i = 0;i < pathPositions.Count - 1;i++)
            {
                Gizmos.DrawLine(pathPositions[i],pathPositions[i + 1]);
            }
        }
        // Draw 1 km Theta* distance points
        if (thetaDistancePoints != null)
        {
            Gizmos.color = distancePointColor;

            foreach (Vector3 point in thetaDistancePoints)
            {
                Gizmos.DrawSphere(point, distancePointRadius);
            }
        }
        if (drawStaticGeofences)
        {
            Gizmos.color = restrictedColor;
            foreach (Bounds b in restrictedAreaBounds)
            {
                Gizmos.DrawWireCube(b.center,b.size);
            }
        }
    }

    // ============================================================
    // DEBUG
    // ============================================================

    [ContextMenu("Debug Restricted Areas")]
    public void DebugRestrictedAreas()
    {
        Debug.Log( "===== COMBINED RESTRICTED AREAS =====");

        Debug.Log("Count = " + restrictedAreaBounds.Count);

        foreach (Bounds b in restrictedAreaBounds)
        {
            Debug.Log("Center=" + b.center +" Size=" + b.size +" Min=" + b.min +" Max=" + b.max);
        }
    }

    [ContextMenu("Validate Current Path")]
    public void ValidateCurrentPath()
    {
        bool valid =IsCompletePathValid(pathPositions);

        Debug.Log("CURRENT PATH VALID = " + valid);
    }

    private float CalculatePathLength(List<Vector3> path)
    {
        if (path == null || path.Count < 2)
            return 0f;

        float length = 0f;

        for (int i = 0; i < path.Count - 1; i++)
        {
            length += Vector3.Distance(path[i],path[i + 1]);
        }
        return length;
    }
    // ============================================================
    // GENERATE 1 KM POINTS ALONG FINAL THETA* PATH
    // ============================================================

    private void GenerateThetaDistancePoints()
    {
        thetaDistancePoints.Clear();

        if (pathPositions == null || pathPositions.Count < 2)
        {
            Debug.LogWarning("[DISTANCE POINTS] No valid Theta* path available.");
            return;
        }

        float totalDistance = CalculatePathLength(pathPositions);

        Debug.Log("[DISTANCE POINTS] Total Theta* path distance = "
            + totalDistance + " metres");

        float nextPointDistance = distancePointSpacing;//1000m

        float accumulatedDistance = 0f;

        for (int i = 0; i < pathPositions.Count - 1; i++)
        {
            Vector3 segmentStart = pathPositions[i];
            Vector3 segmentEnd = pathPositions[i + 1];

            float segmentLength = Vector3.Distance(segmentStart, segmentEnd);

            if (segmentLength <= 0.001f)
                continue;

            while (accumulatedDistance + segmentLength >= nextPointDistance)
            {
                float distanceIntoSegment = nextPointDistance - accumulatedDistance;

                float t = distanceIntoSegment / segmentLength;

                //calculates a position between two Unity coordinates
                Vector3 point = Vector3.Lerp(segmentStart, segmentEnd, t);

                thetaDistancePoints.Add(point);
                Debug.Log(
                    "[DISTANCE POINT] Point " +
                    thetaDistancePoints.Count +
                    " at " +
                    nextPointDistance +
                    " metres"
                );

                nextPointDistance += distancePointSpacing;
            }

            accumulatedDistance += segmentLength;
        }

        Debug.Log(
            "[DISTANCE POINTS] Generated " +
            thetaDistancePoints.Count +
            " points every " +
            distancePointSpacing +
            " metres."
        );
    }
    void SaveRunData()
    {
        string filePath = Application.dataPath + "/Points.csv";
        bool fileExists = File.Exists(filePath);

        using (StreamWriter writer = new StreamWriter(filePath, true))
        {
            if (!fileExists)
            {
                writer.WriteLine(
                    "Points," +
                    "Distance," +
                    "Unity X," +
                    "Unity Y," +
                    "Unity Z"
                );
            }

            for (int i = 0; i < thetaDistancePoints.Count; i++)
            {
                Vector3 point = thetaDistancePoints[i];

                float distance = (i + 1) * distancePointSpacing;

                writer.WriteLine(
                    (i + 1) + "," +
                    distance + "," +
                    point.x + "," +
                    point.y + "," +
                    point.z
                );
            }
        }
        Debug.Log("CSV SAVED -> " + filePath);
    }
}
