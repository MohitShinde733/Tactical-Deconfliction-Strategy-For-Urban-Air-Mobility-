//UPDATED
//DES Octree without cluster
//07-08-2026

using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using CesiumForUnity;
using System.Collections;
using System.IO;

public class DESOctree : MonoBehaviour
{
    [Header("Cesium")]
    public CesiumGeoreference georeference;

    [Header("Pathfinding")]
    [HideInInspector]
    public Vector3 startPoint = new Vector3(-300, 20, 800);

    [HideInInspector]
    public Vector3 endPoint = new Vector3(-550, 50, 1500);

    public float pathCellSize = 5f;


    public float corridorWidth = 150f;
    public float corridorHeight = 150f;

    //[Header("Game Object")]
    ///private GameObject corridorRoot;

    [Header("Layers")]
    public LayerMask buildingLayer;
    public LayerMask terrainLayer;

    [Header("Obstacle Settings")]
    public float obstacleClearance = 2f;

    public float buildingClearance = 10f;

    [Header("Visualization")]
    public bool visualizePath = true;
    public Color pathColor = Color.red;
    public float pathLineWidth = 2f;
    public bool visualizeGrid = true;

    private float startCenterX;
    private float startCenterY;
    private float startCenterZ;
    private Vector3 startCenter;

    private Vector3 endCenter;
    private float endCenterX;
    private float endCenterY;
    private float endCenterZ;
    private float centerDistance;


    private int segmentID = 0;
    private float totalRouteLength = 0f;
    private float accumulatedRouteLength = 0f;

    private Vector3 segmentStart;
    private Vector3 segmentEnd;
    private float segmentLength;

    private float total;
    private float endOffset;
    private float startOffset;

    // =====================================================
    // INTERNAL
    // ===================================================== 
    private List<OctreeNode> octreeNodes = new List<OctreeNode>();
    private List<OctreeNode> leafNodes = new List<OctreeNode>();
    //private List<Vector3> pathPositions = new List<Vector3>();

    //DES 
    public List<Vector3> pathPositions = new List<Vector3>();

    private List<OctreeNode> allOctreeNodes = new List<OctreeNode>();//added
    private List<Vector3> unityWaypoints = new List<Vector3>();//added
    private List<float> segmentPathLengths = new List<float>();//added

    private GameObject pathRoot;
    private LineRenderer lineRenderer;
    private OctreeNode rootNode;

    [SerializeField]
    private int maxOctreeDepth = 5;
    private int mixedNodeDepth = 10;

    int expandedNodeCount;

    enum NodeState
    {
        Empty,
        Occupied,
        Mixed
    }

    class OctreeNode
    {
        public Bounds bounds;
        public NodeState state;
        public bool isLeaf = true;
        public List<OctreeNode> children = new List<OctreeNode>();

        // =========================
        // THETA* DATA
        // =========================

        public float g = float.MaxValue;
        public float h = 0f;
        public OctreeNode parent;
        public float F => g + h;
    }

    [Header("Flight Corridor")]
    public float flightCorridorWidth = 15f;
    public float flightCorridorHeight = 15f;
    public bool drawFlightCorridor = true;

    /*
    [Header("GPS Coordinates")]
    public double startLatitude;
    public double startLongitude;
    public double startHeight = 1120;
    public double endLatitude;
    public double endLongitude;
    public double endHeight = 1120;*/

    [Header("GPS Waypoints")]
    public List<GPSWaypoint> gpsWaypoints = new List<GPSWaypoint>();


    [SerializeField]
    public float minimumNodeSize = 5f;

    [Header("Debug")]
    public bool showStartEndMarkers = true;

    [Header("Debug")]
    public bool showCorridorBounds = true;


    [Header("Visualization")]
    public bool showGridCells = false;
    public bool showFlightCorridor = true;
    public bool showPath = true;
    public Color corridorColor = new Color(0f, 0.8f, 1f, 0.5f);

    //added
    [System.Serializable]
    public class GPSWaypoint
    {
        public double latitude;
        public double longitude;
        public double height;
    }
    // =====================================================
    // START
    // =====================================================

    IEnumerator Start()
    {
        if (georeference == null)
        {
            Debug.LogError("Cesium Georeference not assigned!");

            yield break;
        }
        yield return new WaitForSeconds(50f);

        // ====================================
        // GPS -> UNITY CONVERSION
        // ====================================



        /*
        startPoint = GPSToUnity(startLatitude,startLongitude,startHeight);

        endPoint = GPSToUnity(endLatitude,endLongitude,endHeight);*/

        //added and commemted above

        unityWaypoints.Clear();

        foreach (GPSWaypoint gps in gpsWaypoints)
        {
            Vector3 point = GPSToUnity(
            gps.latitude,
            gps.longitude,
            gps.height
        );

            unityWaypoints.Add(point);
        }


        if (gpsWaypoints.Count < 2)
        {
            Debug.LogError("Need at least two GPS waypoints.");
            yield break;
        }
        segmentPathLengths.Clear();

        List<Vector3> finalPath = new List<Vector3>();

        for (int i = 0; i < gpsWaypoints.Count - 1; i++)
        {

            segmentID = i;
            // Current segment start and end

            startPoint = unityWaypoints[i];

            endPoint = unityWaypoints[i + 1];

            segmentStart = startPoint;
            segmentEnd = endPoint;

            Debug.Log(
            "Planning Segment : "
            + i
            + "  Start="
            + startPoint
            + " End="
            + endPoint
        );

            Debug.Log("==============================");
            Debug.Log("SEGMENT " + (i + 1));

            Debug.Log(
        "Start GPS : " +
        gpsWaypoints[i].latitude + "," +
        gpsWaypoints[i].longitude + "," +
        gpsWaypoints[i].height
    );


            Debug.Log(
                "End GPS : " +
                gpsWaypoints[i + 1].latitude + "," +
                gpsWaypoints[i + 1].longitude + "," +
                gpsWaypoints[i + 1].height
            );
            BuildOctree();

            if (pathPositions != null && pathPositions.Count > 0)
            {
                segmentLength =
            CalculatePathLength(pathPositions);


                segmentPathLengths.Add(segmentLength);


                Debug.Log(
                    "Segment Path Length = "
                    + segmentLength
                    + " meters"
                );
                // Remove duplicate waypoint
                if (finalPath.Count > 0)
                    pathPositions.RemoveAt(0);

                finalPath.AddRange(pathPositions);
            }
        }

        pathPositions = finalPath;

        totalRouteLength =
    CalculatePathLength(pathPositions);


        Debug.Log("==============================");
        Debug.Log("TOTAL ROUTE");

        Debug.Log(
            "Start GPS : "
            + gpsWaypoints[0].latitude + ","
            + gpsWaypoints[0].longitude + ","
            + gpsWaypoints[0].height
        );


        int last =
            gpsWaypoints.Count - 1;


        Debug.Log(
            "End GPS : "
            + gpsWaypoints[last].latitude + ","
            + gpsWaypoints[last].longitude + ","
            + gpsWaypoints[last].height
        );


        Debug.Log(
            "TOTAL PATH LENGTH = "
            + totalRouteLength
            + " meters"
        );

        // OVERALL START AND END AGAIN
        startPoint = unityWaypoints[0];

        endPoint = unityWaypoints[unityWaypoints.Count - 1];
        Debug.Log(
        "FINAL PATH POINT COUNT = "
        + pathPositions.Count
    );
        if (pathPositions.Count > 0)
        {
            RenderPath();
        }

        //==================================================


        //Debug.Log("Start Point = " +startPoint);

        //Debug.Log("End Point = " +endPoint);

        float startTerrain = SampleTerrainHeight(startPoint.x, startPoint.z);

        //Debug.Log("Start Terrain Height = " +startTerrain);

        float endTerrain = SampleTerrainHeight(endPoint.x, endPoint.z);

        //Debug.Log("End Terrain Height = " +endTerrain);

        // ====================================
        // TERRAIN CHECK
        // ====================================

        float terrainAtStart = SampleTerrainHeight(startPoint.x, startPoint.z);

        float terrainAtEnd = SampleTerrainHeight(endPoint.x, endPoint.z);

        //Debug.Log("Terrain At Start = " +terrainAtStart);

        Debug.Log("Start Above Terrain = " + (startPoint.y - terrainAtStart));

        //Debug.Log("Terrain At End = " +terrainAtEnd);

        Debug.Log("End Above Terrain = " + (endPoint.y - terrainAtEnd));



        // ====================================
        // BUILD OCTREE + FIND PATH
        // ====================================

        //BuildOctree(); commented

        // ====================================
        // RENDER PATH
        // ====================================
        //commented
        /*
        if (
            pathPositions != null &&
            pathPositions.Count > 0
        )
        {
            RenderPath();
            //CreateFlightCorridor();
        }*/
        //=========================================




        // ====================================
        // DEBUG
        // ====================================

        MeshCollider[] colliders = FindObjectsOfType<MeshCollider>();

        /*Debug.Log("Colliders = " +colliders.Length);

        Debug.Log("Start Unity = " +startPoint);
        Debug.Log("End Unity = " +endPoint);

        Debug.Log($"Start GPS = {startLatitude}, {startLongitude}");
        Debug.Log($"End GPS = {endLatitude}, {endLongitude}");
        */
        Bounds corridor = GetCorridorBounds();
        /*
        Debug.Log("Corridor Center = " +corridor.center);
        Debug.Log("Corridor Size = " +corridor.size);

        Debug.Log(rootNode.bounds);
        Debug.Log(rootNode.bounds.Contains(startPoint));
        Debug.Log(rootNode.bounds.Contains(endPoint));
        */



        // Start marker
        GameObject startMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        startMarker.transform.position = unityWaypoints[0];
        startMarker.transform.localScale = Vector3.one * 20f;
        startMarker.name = "START GPS";

        // End marker
        GameObject endMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        endMarker.transform.position =
    unityWaypoints[unityWaypoints.Count - 1];
        endMarker.transform.localScale = Vector3.one * 20f;
        endMarker.name = "END GPS";

        /*
        //Start Marker
        GameObject startMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);

        startMarker.transform.position = startPoint;

        startMarker.transform.localScale = Vector3.one * 20f;

        startMarker.name ="START GPS";

        //End Marker
        GameObject endMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);

        endMarker.transform.position = endPoint;

        endMarker.transform.localScale = Vector3.one * 20f;

        endMarker.name = "END GPS";*/

    }

    //Function of GPS -> Unity
    Vector3 GPSToUnity(double latitude, double longitude, double height)
    {
        Debug.Log($"Converting GPS: {latitude}, {longitude}, {height}");
        Unity.Mathematics.double3 ecef = CesiumWgs84Ellipsoid
                .LongitudeLatitudeHeightToEarthCenteredEarthFixed(
                    new Unity.Mathematics.double3(longitude, latitude, height));

        Unity.Mathematics.double3 unityPos =
            georeference.TransformEarthCenteredEarthFixedPositionToUnity(ecef);

        Debug.Log($"Unity Result: {unityPos}");
        //return new Vector3(unityPos.x, unityPos.y, unityPos.z);
        return new Vector3((float)unityPos.x, (float)unityPos.y, (float)unityPos.z);

    }

    // =====================================================
    // BUILD GRID
    // =====================================================

    void BuildOctree()
    {
        octreeNodes.Clear();
        leafNodes.Clear();

        Bounds corridorBounds = GetCorridorBounds();

        //Checking whether it is inside the corridor
        //Debug.Log("Start In Corridor = " +corridorBounds.Contains(startPoint));
        // Debug.Log("End In Corridor = " +corridorBounds.Contains(endPoint));


        rootNode = new OctreeNode
        {
            bounds = corridorBounds
        };

        BuildAdaptiveOctree(rootNode, 0);//change
        CollectOctreeNodes(rootNode);
        CollectLeaves(rootNode);

        //added
        allOctreeNodes.AddRange(octreeNodes);

        //Total number of leaf nodes in entire octree
        //Debug.Log("Leaf count of entire octree = " +leafNodes.Count);

        //Show me all nearby leaf nodes within 500m
        foreach (var leaf in leafNodes)
        {
            if (Vector3.Distance(leaf.bounds.center, startPoint) < 500f)
            {
                //  Debug.Log("Near Start Leaf: " + leaf.bounds.center + " Size=" + leaf.bounds.size +
                //      " State=" + leaf.state);
            }
        }

        //number of leaf nodes from start point within 500m
        //Debug.Log("Leaf count = " +leafNodes.Count);

        int empty = 0;
        int occupied = 0;
        int mixed = 0;

        foreach (OctreeNode node in leafNodes)
        {
            if (node.state == NodeState.Empty)
            {
                empty++;
            }

            if (node.state == NodeState.Occupied)
            {
                occupied++;
            }

            if (node.state == NodeState.Mixed)
            {
                mixed++;
            }
        }

        //Node states
        Debug.Log("Empty = " + empty);
        Debug.Log("Occupied = " + occupied);
        Debug.Log("Mixed = " + mixed);

        // Debug.Log("2.Leaf Nodes = " +leafNodes.Count);

        OctreeNode startNode = GetContainingLeafNode(startPoint);
        OctreeNode endNode = GetContainingLeafNode(endPoint);

        startCenterX = startNode.bounds.center.x;
        startCenterY = startNode.bounds.center.y;
        startCenterZ = startNode.bounds.center.z;
        startCenter = startNode.bounds.center;

        endCenter = endNode.bounds.center;
        endCenterX = endNode.bounds.center.x;
        endCenterY = endNode.bounds.center.y;
        endCenterZ = endNode.bounds.center.z;

        centerDistance = Vector3.Distance(
    new Vector3(startCenterX, startCenterY, startCenterZ),
    new Vector3(endCenterX, endCenterY, endCenterZ)
);

        startOffset = Vector3.Distance(startPoint, startNode.bounds.center);
        // Debug.Log("startOffset:" + startOffset);

        endOffset = Vector3.Distance(endNode.bounds.center, endPoint);
        //Debug.Log("endOffset:" + endOffset);

        total = startOffset + CalculatePathLength(pathPositions) + endOffset;

        /* Debug.Log("Start Center = " +startNode.bounds.center);
          Debug.Log("End Center = " +endNode.bounds.center);

          Debug.Log("Start Neighbors = " +GetOctreeNeighbors(startNode).Count);
          Debug.Log("End Neighbors = " +GetOctreeNeighbors(endNode).Count);
        */
        if (startNode == null || endNode == null)
        {
            Debug.LogError("Start or End node is NULL");
            return;
        }

        //Checking the node which is present in the state mixed,occupied or empty.
        Debug.Log("Start Node State = " + startNode.state);
        Debug.Log("End Node State = " + endNode.state);

        /* foreach (var n in GetOctreeNeighbors(startNode))
         {
             Debug.Log("Start Neighbor = " +n.bounds.center +" State = " +n.state);
         }
        */
        expandedNodeCount = 0;

        System.Diagnostics.Stopwatch sw = new System.Diagnostics.Stopwatch();

        sw.Start();
        bool found = RunOctreeThetaStar(startNode, endNode, out pathPositions);
        sw.Stop();
        /*
        if (found)
        {
            pathPositions.Insert(0, startPoint); // Add the real start point
            pathPositions.Add(endPoint);         // Add the real end point
        }*/

        double timeMs = sw.Elapsed.TotalMilliseconds;
        SaveRunData(found, pathPositions, timeMs);


        Debug.Log("Path Found = " + found);

        Debug.Log("Path Count = " + pathPositions.Count);

        Debug.Log("Adaptive Octree Nodes = " + octreeNodes.Count);

        int emptyCount = 0;
        int occupiedCount = 0;

        foreach (var node in leafNodes)
        {
            if (node.state == NodeState.Empty)
            {
                emptyCount++;
            }
            else if (node.state == NodeState.Occupied)
            {
                occupiedCount++;
            }
        }

        Debug.Log("Empty = " + emptyCount);

        Debug.Log("Occupied = " + occupiedCount);
    }
    void CollectLeaves(OctreeNode node)
    {
        if (node == null)
        {
            Debug.LogError("CollectLeaves received NULL node");
            return;
        }

        if (node.isLeaf)
        {
            leafNodes.Add(node);
            return;
        }

        foreach (OctreeNode child in node.children)
        {
            CollectLeaves(child);
        }
    }
    OctreeNode GetContainingLeafNode(Vector3 position)
    {
        float closest = float.MaxValue;

        foreach (OctreeNode node in leafNodes)
        {
            float d = Vector3.Distance(node.bounds.center, position);

            if (d < closest)
            {
                closest = d;
            }

            if (node.bounds.Contains(position))
            {
                Debug.Log("FOUND NODE");

                return node;
            }
        }

        Debug.LogError("No containing node found. Closest leaf center distance = " + closest);

        return null;
    }


    // =====================================================
    // CLOSEST NODE
    // =====================================================

    OctreeNode GetClosestLeafNode(Vector3 position)
    {
        OctreeNode best = null;

        float bestDistance = float.MaxValue;

        foreach (OctreeNode node in leafNodes)
        {
            if (node.state == NodeState.Occupied)
                continue;

            float dist = Vector3.Distance(node.bounds.center, position);

            if (dist < bestDistance)
            {
                bestDistance = dist;
                best = node;
            }
        }

        return best;
    }

    List<OctreeNode> GetOctreeNeighbors(OctreeNode current)
    {
        List<OctreeNode> neighbors = new List<OctreeNode>();

        foreach (OctreeNode node in leafNodes)
        {
            if (node == current)
                continue;

            if (node.state == NodeState.Occupied)
                continue;

            Bounds expanded = current.bounds;

            expanded.Expand(0.1f);

            if (expanded.Intersects(node.bounds))
            {
                neighbors.Add(node);
            }
        }
        //Debug.Log("Neighbors Found = " +neighbors.Count);
        return neighbors;
    }

    void BuildAdaptiveOctree(OctreeNode node, int depth)
    {
        node.state = EvaluateNode(node.bounds);

        node.isLeaf = true;

        if (depth >= maxOctreeDepth || node.bounds.size.x <= minimumNodeSize)
        {
            if (node.state == NodeState.Mixed)
            {
                node.state = NodeState.Occupied;
            }
            return;
        }

        if (node.state == NodeState.Mixed)
        {
            if (depth < mixedNodeDepth && node.bounds.size.x > minimumNodeSize)
            {
                SubdivideNode(node, depth);
            }
            else
            {
                node.state = NodeState.Occupied;
            }
        }
    }

    NodeState EvaluateNode(Bounds bounds)
    {
        float terrainHeight = SampleTerrainHeight(bounds.center.x, bounds.center.z);
        float terrainLimit = terrainHeight + obstacleClearance;

        // =========================
        // BELOW TERRAIN
        // =========================

        if (bounds.max.y < terrainLimit)
        {
            return NodeState.Occupied;
        }

        // =========================
        // INTERSECTS TERRAIN
        // =========================

        if (bounds.min.y < terrainLimit && bounds.max.y > terrainLimit)
        {
            return NodeState.Mixed;
        }

        // =========================
        // BUILDING CHECK
        // =========================

        float buildingHeight = SampleBuildingHeight(bounds.center.x, bounds.center.z);

        float buildingLimit = buildingHeight + buildingClearance + (flightCorridorHeight * 0.5f);


        if (bounds.max.y < buildingLimit)
        {
            return NodeState.Occupied;
        }

        // =========================
        // BUILDING width CHECK
        // =========================
        Vector3 extents = bounds.extents;

        // Add required corridor clearance in X and Z
        extents.x += buildingClearance + (flightCorridorWidth * 0.5f);
        extents.z += buildingClearance + (flightCorridorWidth * 0.5f);

        Collider[] hits = Physics.OverlapBox(bounds.center, bounds.extents, Quaternion.identity,
        buildingLayer);

        if (hits.Length > 0)
        {
            return NodeState.Mixed;
            /*
            foreach (Collider col in hits)
            {
                col.bounds.Expand(new Vector3((buildingClearance * 2f) + flightCorridorWidth * 2f,
                                                                    0, 
                                                                    (buildingClearance * 2f) + flightCorridorWidth * 2f));
                return NodeState.Mixed;
                Bounds safeBuilding = BuildingBounds(col.bounds.center.x, col.bounds.center.z);
                if (col.bounds.Intersects(safeBuilding))
                {
                    Debug.Log("Bounds intersect");
                    return NodeState.Occupied;
                }
                Debug.Log($"Node: {col.bounds.center}, Buildings Found = {hits.Length}");
            }*/

        }
        return NodeState.Empty;


        //Debug.Log($"Node: {bounds.center}, Buildings Found = {hits.Length}");
        /*
        if (hits.Length > 0)
        {
            return NodeState.Mixed;
            /*
            foreach (Collider col in hits) 
            {
               
                Vector3 size = col.bounds.size;
                float bwXL = col.bounds.size.x + buildingClearance;
                float bwXR = col.bounds.size.x - buildingClearance;
                float bwZL = col.bounds.size.z + buildingClearance;
                float bwZR = col.bounds.size.z - buildingClearance;
                float bwY = col.bounds.size.y + buildingClearance;
                
                if (col.bounds.size.x < bwXL || col.bounds.size.x > bwXR)
                {

                    //if (col.bounds.size.z < bwZL || col.bounds.size.z > bwZR)
                    //{ 
                            Debug.Log("Size = " + size + "bwXL=" + bwXL + "bwXR=" + bwXR);
                            return NodeState.Occupied;
                    //}
                }              
            }
            // return NodeState.Mixed;
           /*
            foreach (Collider col in hits)
            {
                Vector3 center = col.bounds.center;
                Vector3 size = col.bounds.size;

                Debug.Log("BUILDING FOUND");
                Debug.Log("Center: " + center);
                Debug.Log("Size (X,Y,Z): " + size);

                float bw = col.bounds.size.x;
                Debug.Log("bw"+bw);
                float bwl = bw + buildingClearance;
                if (bw < bwl)
                {
                    return NodeState.Occupied;
                }

            }
        }*/





        // =========================
        // ABOVE TERRAIN
        // =========================


    }


    void SubdivideNode(OctreeNode node, int depth)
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
                    Vector3 offset = new Vector3(x * childExtent.x, y * childExtent.y, z * childExtent.z);

                    Bounds childBounds = new Bounds(center + offset, childSize);

                    OctreeNode child = new OctreeNode
                    {
                        bounds = childBounds
                    };

                    node.children.Add(child);

                    BuildAdaptiveOctree(child, depth + 1);
                }
            }
        }
    }

    void CollectOctreeNodes(OctreeNode node)
    {
        octreeNodes.Add(node);

        if (node.isLeaf)
        {
            leafNodes.Add(node);
        }

        foreach (OctreeNode child in node.children)
        {
            CollectOctreeNodes(child);
        }
    }


    // =====================================================
    // CORRIDOR
    // =====================================================

    Bounds GetCorridorBounds()
    {
        Vector3 min = Vector3.Min(startPoint, endPoint);

        Vector3 max = Vector3.Max(startPoint, endPoint);

        min.x -= corridorWidth;
        min.z -= corridorWidth;

        max.x += corridorWidth;
        max.z += corridorWidth;

        float lowestTerrain = float.MaxValue;

        for (float x = min.x; x <= max.x; x += 25f)
        {
            for (float z = min.z; z <= max.z; z += 25f)
            {
                float h = SampleTerrainHeight(x, z);

                if (h < lowestTerrain)
                {
                    lowestTerrain = h;
                }
            }
        }

        min.y = lowestTerrain - 20f;

        max.y = Mathf.Max(startPoint.y, endPoint.y) + corridorHeight;

        /* Debug.Log("MinY = " + min.y);

         Debug.Log("MaxY = " + max.y);

         Debug.Log("Start Point Y = " +startPoint.y);

         Debug.Log( "End Point Y = " +endPoint.y);
         Debug.Log("Start Inside = " +(startPoint.y >= min.y && startPoint.y <= max.y));

         Debug.Log("End Inside = " +(endPoint.y >= min.y && endPoint.y <= max.y));
        */
        return new Bounds((min + max) * 0.5f, max - min);

    }
    // =====================================================
    // THETA STAR
    // =====================================================

    bool RunOctreeThetaStar(OctreeNode startNode, OctreeNode endNode, out List<Vector3> result)
    {
        result = new List<Vector3>();

        foreach (OctreeNode node in leafNodes)
        {
            node.g = float.MaxValue;
            node.h = 0f;
            node.parent = null;
        }

        startNode.g = 0f;

        startNode.h = Vector3.Distance(startNode.bounds.center, endNode.bounds.center);

        List<OctreeNode> open = new List<OctreeNode>();

        HashSet<OctreeNode> closed = new HashSet<OctreeNode>();

        open.Add(startNode);

        // Debug.Log( "Start Neighbors = " +GetOctreeNeighbors(startNode).Count);

        // Debug.Log("End Neighbors = " +GetOctreeNeighbors(endNode).Count);

        while (open.Count > 0)
        {
            OctreeNode current = open.OrderBy(n => n.F).First(); expandedNodeCount++;
            open.Remove(current);

            if (current == endNode)
            {
                Debug.Log("REACHED END NODE");
                ReconstructOctreePath(current, result);

                result = SmoothPath(result);
                // Add real start and end after smoothing
                result.Insert(0, startPoint);
                result.Add(endPoint);
                pathPositions = result;   // VERY IMPORTANT

                CreatePathPointObjects();

                int finalPathCount = pathPositions.Count;
                Debug.Log("Final Path Count = " + finalPathCount);
                //CreateFlightCorridor();
                return true;
            }

            closed.Add(current);

            List<OctreeNode> neighbors = GetOctreeNeighbors(current);

            //   Debug.Log("Current Neighbors = " + neighbors.Count);

            foreach (OctreeNode neighbor in neighbors)
            {
                if (neighbor.state == NodeState.Occupied)
                {
                    continue;
                }

                if (closed.Contains(neighbor))
                {
                    continue;
                }

                OctreeNode parent = current.parent;

                // =====================================
                // THETA* SHORTCUT
                // =====================================

                if (parent != null && HasLineOfSightOctree(parent, neighbor))
                {
                    float newG = parent.g + Vector3.Distance(parent.bounds.center,
                            neighbor.bounds.center);

                    if (newG < neighbor.g)
                    {
                        neighbor.g = newG;

                        neighbor.parent = parent;

                        neighbor.h = Vector3.Distance(neighbor.bounds.center, endNode.bounds.center);

                        if (!open.Contains(neighbor))
                        {
                            open.Add(neighbor);
                        }
                    }
                }


                // =====================================
                // NORMAL A*
                // =====================================
                else
                {
                    float newG = current.g + Vector3.Distance(current.bounds.center, neighbor.bounds.center);

                    if (newG < neighbor.g)
                    {
                        neighbor.g = newG;

                        neighbor.parent = current;

                        neighbor.h = Vector3.Distance(neighbor.bounds.center, endNode.bounds.center);

                        if (!open.Contains(neighbor))
                        {
                            open.Add(neighbor);
                        }
                    }
                }
            }

            // Debug.Log("Open Count = " +open.Count);
        }

        return false;
    }

    // =====================================================
    // LOS CHECK
    // =====================================================

    bool HasLineOfSightOctree(OctreeNode a, OctreeNode b)
    {
        Vector3 start = a.bounds.center;

        Vector3 end = b.bounds.center;

        // =====================================
        // BUILDING CHECK
        // =====================================

        if (Physics.Linecast(start, end, out RaycastHit hit, buildingLayer))
        {
            Debug.Log("LOS BLOCKED BY BUILDING: " + hit.collider.name);

            return false;
        }

        // =====================================
        // TERRAIN CHECK
        // =====================================

        int samples = 10;

        for (int i = 0; i <= samples; i++)
        {
            float t = i / (float)samples;

            Vector3 p = Vector3.Lerp(start, end, t);

            float terrain = SampleTerrainHeight(p.x, p.z);

            if (p.y < terrain + obstacleClearance)
            {
                Debug.Log("LOS BLOCKED BY TERRAIN");

                Debug.Log("Point Y = " + p.y + " Terrain = " + terrain);

                return false;
            }
        }

        return true;
    }

    void ReconstructOctreePath(OctreeNode node, List<Vector3> path)
    {

        while (node != null)
        {
            path.Add(
                node.bounds.center
            );

            node =
                node.parent;
        }

        path.Reverse();
        /*
        result.Insert(0, startPoint);
        result.Add(endPoint);*/
    }


    List<Vector3> SmoothPath(
        List<Vector3> path
    )
    {
        if (path.Count < 3)
            return path;

        List<Vector3> smooth =
            new List<Vector3>();

        int current = 0;

        smooth.Add(path[0]);

        while (
            current < path.Count - 1
        )
        {
            int furthest =
                current + 1;

            for (
                int i = path.Count - 1;
                i > current;
                i--
            )
            {
                if (
                    HasLineOfSightPosition(
                        path[current],
                        path[i]
                    )
                )
                {
                    furthest = i;
                    break;
                }
            }

            smooth.Add(
                path[furthest]
            );

            current = furthest;
        }

        return smooth;
    }
    bool HasLineOfSightPosition(
        Vector3 start,
        Vector3 end
    )
    {
        if (
            Physics.Linecast(
                start,
                end,
                buildingLayer
            )
        )
        {
            return false;
        }

        float distance =
            Vector3.Distance(
                start,
                end
            );

        int samples =
            Mathf.Max(
                10,
                Mathf.CeilToInt(
                    distance / 25f
                )
            );

        for (
            int i = 0;
            i <= samples;
            i++
        )
        {
            float t =
                i /
                (float)samples;

            Vector3 p =
                Vector3.Lerp(
                    start,
                    end,
                    t
                );

            float terrain =
                SampleTerrainHeight(
                    p.x,
                    p.z
                );

            if (
                p.y <
                terrain +
                obstacleClearance
            )
            {
                return false;
            }
        }

        return true;
    }

    // =====================================================
    // TERRAIN HEIGHT
    // =====================================================
    float SampleTerrainHeight(
    float x,
    float z
)
    {
        Ray ray =
            new Ray(
                new Vector3(x, 10000f, z),
                Vector3.down
            );

        if (
            Physics.Raycast(
                ray,
                out RaycastHit hit,
                20000f,
                terrainLayer
            )
        )
        {
            return hit.point.y;
        }

        return 0f;
    }
    // =====================================================
    // BUILDING HEIGHT
    // =====================================================
    float SampleBuildingHeight(float x, float z)
    {
        Ray ray1 = new Ray(new Vector3(x, 10000f, z), Vector3.down);

        if (Physics.Raycast(ray1, out RaycastHit hit, 20000f, buildingLayer))
        {
            return hit.point.y;
        }

        return 0f;
    }
    // =====================================================
    // BUILDING width
    // =====================================================

    Bounds BuildingBounds(float x, float z)
    {
        Ray ray = new Ray(new Vector3(x, 10000f, z), Vector3.down);

        if (Physics.Raycast(ray, out RaycastHit hit, 20000f, buildingLayer))
        {
            Collider col = hit.collider;

            if (col != null)
            {
                Bounds b = col.bounds;

                // Expand left/right and front/back clearance
                b.Expand(new Vector3(
                    (buildingClearance * 2) + flightCorridorWidth * 2f,
                    0,
                    (buildingClearance * 2) + flightCorridorWidth * 2f
                ));

                return b;
            }
        }
        Debug.Log(buildingClearance * 2 + flightCorridorWidth * 2f);
        return new Bounds(Vector3.zero, Vector3.zero);
    }



    float GetSafeCorridorHeight(Vector3 p)
    {
        float terrain = SampleTerrainHeight(p.x, p.z);
        float building = SampleBuildingHeight(p.x, p.z);

        return Mathf.Max(
            terrain + obstacleClearance,
            building + buildingClearance + (flightCorridorHeight * 0.5f)
        );
    }


    // =====================================================
    // RENDER PATH
    // =====================================================
    void RenderPath()
    {
        if (!visualizePath || pathPositions.Count == 0)
            return;

        pathRoot = new GameObject("ThetaStarPath");

        pathRoot.transform.SetParent(null);

        lineRenderer =
            pathRoot.AddComponent<LineRenderer>();

        lineRenderer.material =
            new Material(
                Shader.Find("Sprites/Default")
            );

        lineRenderer.positionCount =
            pathPositions.Count;

        lineRenderer.startWidth =
            pathLineWidth;

        lineRenderer.endWidth =
            pathLineWidth;

        lineRenderer.startColor =
            pathColor;

        lineRenderer.endColor =
            pathColor;

        // IMPORTANT
        lineRenderer.useWorldSpace = true;
        lineRenderer.SetPositions(pathPositions.ToArray());

        Vector3[] localPositions =
            new Vector3[pathPositions.Count];

        for (int i = 0; i < pathPositions.Count; i++)
        {
            localPositions[i] =
                pathRoot.transform.InverseTransformPoint(
                    pathPositions[i]
                );
        }

        lineRenderer.SetPositions(
            localPositions
        );
    }

    void CreatePathPointObjects()
    {
        for (int i = 0; i < pathPositions.Count; i++)
        {
            GameObject point = GameObject.CreatePrimitive(PrimitiveType.Sphere);

            point.name = "ThetaStar_Path_Point_" + i;

            point.transform.position = pathPositions[i];

            point.transform.localScale = Vector3.one * 5f;

            // Optional: remove collider so it does not affect physics
            Destroy(point.GetComponent<Collider>());

            // Color
            Renderer r = point.GetComponent<Renderer>();

            if (i == 0)
            {
                r.material.color = Color.green;   // Start
            }
            else if (i == pathPositions.Count - 1)
            {
                r.material.color = Color.red;     // End
            }
            else
            {
                r.material.color = Color.yellow;  // Waypoints
            }
        }
    }
    float CalculatePathLength(List<Vector3> path)
    {
        float length = 0f;

        for (int i = 0; i < path.Count - 1; i++)
        {
            length += Vector3.Distance(path[i], path[i + 1]);
        }

        return length;
    }

    float CalculateFullPathLength(List<Vector3> path)
    {
        float length = 0f;

        if (path == null || path.Count == 0)
            return 0f;
        Debug.Log("path Inside CalculateFullPathLength" + path);
        // START → first node
        length += Vector3.Distance(startPoint, path[0]);

        // node → node
        for (int i = 0; i < path.Count - 1; i++)
        {
            length += Vector3.Distance(path[i], path[i + 1]);
        }

        // last node → END
        length += Vector3.Distance(path[path.Count - 1], endPoint);

        return length;
    }

    // =====================================================
    // DEBUG
    // =====================================================

    /* 
    //--------------
    void OnDrawGizmos()
    {
        if (octreeNodes == null)
            return;

        foreach (
            OctreeNode node
            in octreeNodes
        )
        {
            if (!node.isLeaf)
                continue;

            switch (node.state)
            {
                case NodeState.Empty:

                    Gizmos.color =
                        new Color(
                            0,
                            1,
                            0,
                            0.05f
                        );
                    break;

                case NodeState.Occupied:

                    Gizmos.color =
                        new Color(
                            1,
                            0,
                            0,
                            0.5f
                        );
                    break;

                default:

                    Gizmos.color =
                        new Color(
                            1,
                            1,
                            0,
                            0.25f
                        );
                    break;
            }

            Gizmos.DrawWireCube(
                node.bounds.center,
                node.bounds.size
            );
        }
    //------------
    */

    void DrawCorridorSegment(Vector3 start, Vector3 end)
    {
        Vector3 center = (start + end) * 0.5f;

        float length = Vector3.Distance(start, end);

        //Debug.Log("Length=" + length);

        Quaternion rotation = Quaternion.LookRotation(end - start);

        Matrix4x4 oldMatrix = Gizmos.matrix;

        Gizmos.matrix = Matrix4x4.TRS(center, rotation, Vector3.one);

        Gizmos.color = corridorColor;

        Gizmos.DrawCube(Vector3.zero, new Vector3(flightCorridorWidth, flightCorridorHeight, length));

        Gizmos.matrix = oldMatrix;
    }
    bool IsCorridorClear(Vector3 start, Vector3 end)
    {
        Vector3 center = (start + end) * 0.5f;

        float length = Vector3.Distance(start, end);

        Quaternion rotation =
            Quaternion.LookRotation(
                end - start
            );

        Vector3 halfExtents =
            new Vector3(
                //flightCorridorWidth * 0.5f,
                (flightCorridorWidth * 0.5f) + buildingClearance,
                flightCorridorHeight * 0.5f,
                length * 0.5f
            );

        Collider[] hits =
            Physics.OverlapBox(
                center,
                halfExtents,
                rotation,
                buildingLayer
            );

        return hits.Length == 0;
    }
    void OnDrawGizmos()
    {
        if (showGridCells)
        {
            if (octreeNodes == null)
                return;

            //foreach (OctreeNode node in octreeNodes) changed
            foreach (OctreeNode node in allOctreeNodes)

            {
                if (!node.isLeaf)
                    continue;

                switch (node.state)
                {
                    case NodeState.Empty:

                        Gizmos.color =
                            new Color(
                                0,
                                1,
                                0,
                                0.05f
                            );
                        break;

                    case NodeState.Occupied:

                        Gizmos.color =
                            new Color(
                                1,
                                0,
                                0,
                                0.5f
                            );
                        break;

                    default:

                        Gizmos.color =
                            new Color(
                                1,
                                1,
                                0,
                                0.25f
                            );
                        break;
                }

                Gizmos.DrawWireCube(
                    node.bounds.center,
                    node.bounds.size
                );
            }
            /*    //FOR GRID VISUALIZATION
                if (octreeNodes == null)
                    return;

                foreach (
                    OctreeNode node
                    in octreeNodes
                )
                {
                    if (!node.isLeaf)
                        continue;

                    switch (node.state)
                    {
                        case NodeState.Empty:

                            Gizmos.color =
                                new Color(
                                    0,
                                    1,
                                    0,
                                    0.05f
                                );
                            break;

                        case NodeState.Occupied:

                            Gizmos.color =
                                new Color(
                                    1,
                                    0,
                                    0,
                                    0.5f
                                );
                            break;

                        default:

                            Gizmos.color =
                                new Color(
                                    1,
                                    1,
                                    0,
                                    0.25f
                                );
                            break;
                    }

                    Gizmos.DrawWireCube(
                        node.bounds.center,
                        node.bounds.size
                    );
                }*/
            //------------

        }



        // ======================
        // DRAW PATH
        // ======================

        if (pathPositions != null && pathPositions.Count > 1)
        {
            Gizmos.color = pathColor;

            for (int i = 0; i < pathPositions.Count - 1; i++)
            {

                Gizmos.DrawLine(
                    pathPositions[i],
                    //startPoint,
                    pathPositions[i + 1]
                //endPoint
                );


                Gizmos.DrawSphere(pathPositions[i], 2f);
            }
        }



        Gizmos.color = Color.blue;

        Gizmos.DrawSphere(
            startPoint,
            30f
        );

        Gizmos.color = Color.orange;

        Gizmos.DrawSphere(
            endPoint,
            30f
        );


        if (!drawFlightCorridor || pathPositions == null || pathPositions.Count < 2)
            return;

        Gizmos.color =
            new Color(
                0,
                1,
                1,
                0.3f
            );

        for (int i = 1; i < pathPositions.Count; i++)
        {
            Vector3 start = pathPositions[i - 1];

            Vector3 end = pathPositions[i];

            // sample building + terrain height under both points
            float h1 = GetSafeCorridorHeight(start);
            float h2 = GetSafeCorridorHeight(end);

            // raise corridor ABOVE obstacles
            start.y = Mathf.Max(start.y, h1);
            end.y = Mathf.Max(end.y, h2);

            if (IsCorridorClear(start, end))
            {
                DrawCorridorSegment(start, end);
            }
            else
            {
                Debug.Log("Corridor blocked by building.");
            }

        }
    }

    void DrawOctree(OctreeNode node)
    {
        if (node.isLeaf)
        {
            Gizmos.color =
                node.state == NodeState.Occupied
                ? Color.red
                : Color.white;

            Gizmos.DrawWireCube(
                node.bounds.center,
                node.bounds.size
            );
        }

        foreach (var child in node.children)
        {
            DrawOctree(child);
        }
    }


    void SaveRunData(bool found, List<Vector3> path, double timeMs)
    {
        //string filePath = Application.dataPath + "/2ThetaWithBuildings.csv";
        //string filePath = Application.dataPath +"/ThetaWithoutBuildings.csv";
        //string filePath = Application.dataPath + "/WithBuildings.csv";
        //string filePath = Application.dataPath + "/outWithBuildings.csv";

        string filePath = Application.dataPath + "/OctreeBuildings.csv";

        bool fileExists = File.Exists(filePath);

        using (StreamWriter writer = new StreamWriter(filePath, true))
        {
            if (!fileExists)
            {
                writer.WriteLine(
                    "StartX," +
                    "StartY," +
                    "StartZ," +
                    "EndX," +
                    "EndY," +
                    "EndZ," +

                    "SegmentID," +
                    "StartLatitude," +
                    "StartLongitude," +
                    "StartHeight," +
                    "EndLatitude," +
                    "EndLongitude," +
                    "EndHeight," +
                    "SegmentPathLength," +
                    "TotalRouteLength," +


                    "startCenterX," +
                    "startCenterY," +
                    "startCenterZ," +
                    "endCenterX," +
                    "endCenterY," +
                    "endCenterZ," +


                    "centerDistance," +
                    "PathLengthMeters," +
                    //"total," +
                    "ExpandedNodes," +
                    "PathPoints," +
                    "AdaptiveOctreeNodes," +
                    "RuntimeMs," +
                    "PathFound," +

                    "MaxOctreeDepth," +
                    "MinimumNodeSize," +

                    "flightCorridorWidth," +
                    "flightCorridorHeight," +

                    "CorridorHeight," +
                    "CorridorWidth," +
                    "CorridorVolume," +
                    "CorridorClear"

                );
            }

            float pathLength = CalculatePathLength(path);
            //float pathLength = CalculateFullPathLength(path);


            // Calculate current segment length again
            segmentLength = pathLength;


            // Add current segment to total
            accumulatedRouteLength += segmentLength;


            // Total route length
            totalRouteLength = accumulatedRouteLength;

            int pathPoints = path.Count;

            int adaptiveOctreeNodes = leafNodes.Count;

            float corridorRadius = corridorWidth * 0.5f;

            float corridorVolume = Mathf.PI * corridorRadius * corridorRadius * pathLength;

            //bool corridorClear = IsCorridorClear(startPoint,endPoint);  // Straight line between GPS start and GPS end
            bool corridorClear = true;

            for (int i = 0; i < path.Count - 1; i++)
            {
                if (!IsCorridorClear(path[i], path[i + 1])) //Your generated Theta* path , every segment
                {
                    corridorClear = false;
                    break;
                }
            }
            //bool corridorClear = IsCorridorClear(startCenter, endCenter);



            writer.WriteLine(
                startPoint.x + "," +
                startPoint.y + "," +
                startPoint.z + "," +

                endPoint.x + "," +
                endPoint.y + "," +
                endPoint.z + "," +
                /*
                startLatitude + "," +
                startLongitude + "," +
                startHeight + "," +
                endLatitude + "," + 
                endLongitude + "," +
                endHeight + "," +*/

                segmentID + "," +

                gpsWaypoints[segmentID].latitude + "," +
                gpsWaypoints[segmentID].longitude + "," +
                gpsWaypoints[segmentID].height + "," +

                gpsWaypoints[segmentID + 1].latitude + "," +
                gpsWaypoints[segmentID + 1].longitude + "," +
                gpsWaypoints[segmentID + 1].height + "," +

                segmentLength + "," +

                totalRouteLength + "," +




                startCenterX + "," +
                startCenterY + "," +
                startCenterZ + "," +
                endCenterX + "," +
                endCenterY + "," +
                endCenterZ + "," +

                centerDistance + "," +


                pathLength + "," +

                //total + "," +

                expandedNodeCount + "," +

                pathPoints + "," +

                adaptiveOctreeNodes + "," +

                timeMs + "," +

                found + "," +

                maxOctreeDepth + "," +

                minimumNodeSize + "," +

                flightCorridorWidth + "," +

                flightCorridorHeight + "," +

                corridorHeight + "," +

                corridorWidth + "," +

                corridorVolume + "," +

                corridorClear

            );
        }

        Debug.Log(
            "CSV SAVED -> " +
            filePath +
            "\nPath Length = " +
            CalculatePathLength(path) +
            "\nExpanded Nodes = " +
            expandedNodeCount +
            "\nPath Points = " +
            path.Count +
            "\nAdaptive Octree Nodes = " +
            leafNodes.Count +
            "\nRuntime = " +
            timeMs +
            " ms"
        );
    }
}