// Import required libraries
using System.Collections.Generic;
using UnityEngine;

// Main class for handling the 3D grid environment
public class GridManager : MonoBehaviour
{
    // Size of each voxel/grid cell
    public float cellSize = 10f;

    [Header("Grid Size (LOCAL SPACE)")]
    // Grid dimensions
    public int width = 200;
    public int height = 50;
    public int depth = 200;

    [Header("Objects")]
    // Start and target coordinates
    public string startName = "triai_startPoint";//"Building1";
    public string goalName = "triai_endPoint";//"Building3";

    public Vector3 startWorld;
    public Vector3 goalWorld;

    public Vector3 originOffset; // KEY FIX

    public Vector3Int startCell;
    public Vector3Int goalCell;
    //public Vector3 t;
    public LayerMask buildingLayer;

    // Occupancy grid storing blocked cells
    public HashSet<Vector3Int> blockedCells = new HashSet<Vector3Int>();

    // Awake runs before path planning starts
    void Awake()
    {
        
     

        GameObject startObj = GameObject.Find(startName);
        GameObject goalObj = GameObject.Find(goalName);

        if (startObj == null || goalObj == null)
        {
            Debug.LogError("Buildings not found");
            return;
        }
        /*
        GameObject TEMP = GameObject.Find("Road1");
        t = TEMP.transform.position;
        Debug.Log("Roads" + t);*/

        //startWorld = startObj.transform.position;
        //goalWorld = goalObj.transform.position;

        startWorld = startObj.transform.position  ;
        goalWorld = goalObj.transform.position ;

        // Center grid around start position
        //originOffset = startWorld;
        originOffset = new Vector3(startWorld.x, 60f + 1.6f, startWorld.z);

        startCell = WorldToCell(startWorld);
        goalCell = WorldToCell(goalWorld);

        Debug.Log("START WORLD: " + startWorld);
        Debug.Log("GOAL WORLD: " + goalWorld);

        Debug.Log("START CELL: " + startCell);
        Debug.Log("GOAL CELL: " + goalCell);

        Debug.Log("START VALID: " + IsInsideGrid(startCell));
        Debug.Log("GOAL VALID: " + IsInsideGrid(goalCell));


        // Generate environment obstacles
        GenerateObstacles();

        // Create green start marker
        CreateMarker(startWorld, Color.green, "START");
        // Create red goal marker
        CreateMarker(goalWorld, Color.red, "GOAL");

        
        //GenerateObstaclesFromScene();
        blockedCells.Remove(startCell);
        blockedCells.Remove(goalCell);

        Debug.Log("Start Walkable = " + IsWalkable(startCell));
        Debug.Log("Goal Walkable = " + IsWalkable(goalCell));

    }
    // Collect all buildings from scene and convert them into obstacle cells
    void GenerateObstacles()
    {
        // Clear old obstacle data
        blockedCells.Clear();

        // Find every object in scene
        GameObject[] allObjects = FindObjectsOfType<GameObject>();

        foreach (GameObject obj in allObjects)
        {
            // Skip objects not on Building layer
            if (obj.layer !=
                LayerMask.NameToLayer("Building"))
                continue;

            // Get building collider
            Collider col = obj.GetComponent<Collider>();
            // Skip if no collider exists
            if (col == null)
                continue;
            Bounds b = col.bounds;

            // START POSITION (bottom-left corner of building footprint)
            int startX = Mathf.FloorToInt(b.min.x / cellSize);
            int startZ = Mathf.FloorToInt(b.min.z / cellSize);

            // SIZE OF BUILDING
            int width = Mathf.CeilToInt(b.size.x / cellSize);
            int height = Mathf.CeilToInt(b.size.y / cellSize);
            int depth = Mathf.CeilToInt(b.size.z / cellSize);

            Debug.Log($"CreateBoxBuilding({obj.name},{startX}, {startZ}, {width}, {height}, {depth});");
            

            // Convert building volume
            // into blocked grid cells
            AddBuildingBoundsToGrid(col.bounds);
            
        }

        // Debug information
        Debug.Log("Blocked Cells = "+ blockedCells.Count);
    }
    // Converts a building's bounds into blocked grid cells and inflates the obstacle for UAV safety clearance
    void AddBuildingBoundsToGrid(Bounds bounds)
    {
        // Convert world-space building bounds into grid coordinates
        Vector3Int minCell = WorldToCell(bounds.min);

        Vector3Int maxCell = WorldToCell(bounds.max);

        // Safety margin around building (1 cells = 10 meters if cellSize = 10)
        int inflationRadius = 1;

        // Expand building volume in all directions
        for (int x = minCell.x - inflationRadius;
             x <= maxCell.x + inflationRadius;
             x++)
        {
            for (int y = minCell.y - inflationRadius;
                 y <= maxCell.y + inflationRadius;
                 y++)
            {
                for (int z = minCell.z - inflationRadius;
                     z <= maxCell.z + inflationRadius;
                     z++)
                {
                    // Current inflated grid cell
                    Vector3Int cell = new Vector3Int(x, y, z);

                    // Ignore cells outside grid
                    if (!IsInsideGrid(cell))
                        continue;
                    // Skip duplicates
                    if (blockedCells.Contains(cell))
                        continue;

                    // Add obstacle cell to occupancy map
                    blockedCells.Add(cell);
                }
            }
        }
    }
    /*
    void GenerateObstaclesFromScene()
    {
        blockedCells.Clear();

        Collider[] colliders = Physics.OverlapBox(originOffset,new Vector3(width * cellSize * 0.5f,
             height * cellSize * 0.5f,
                   depth * cellSize * 0.5f),
                    Quaternion.identity,
                buildingLayer
         );
        Debug.Log("Colliders detected: " + colliders.Length);

        foreach (Collider col in colliders)
        {
            Debug.Log("Detected: " + col.name);
            Bounds b = col.bounds;

            Vector3 min = b.min;
            Vector3 max = b.max;

            Vector3Int minCell = WorldToCell(min);
            Vector3Int maxCell = WorldToCell(max);

            Debug.Log("MinCell: " + minCell + " MaxCell: " + maxCell);

            for (int x = minCell.x; x <= maxCell.x; x++)
            {
                for (int y = minCell.y; y <= maxCell.y; y++)
                {
                    for (int z = minCell.z; z <= maxCell.z; z++)
                    {
                        Vector3Int cell = new Vector3Int(x, y, z);

                        if (IsInsideGrid(cell))
                            blockedCells.Add(cell);
                    }
                }
            }
        }
        Debug.Log("TOTAL BLOCKED CELLS: " + blockedCells.Count);
        //Debug.Log("Buildings converted to blocked cells: " + blockedCells.Count);
    }
    /*
     * |||||||||||||||||||||||||||||||||||||||||||
     * 
     * 
    // Generate all buildings and obstacles
    void GenerateObstacles()
    {
        // Clear old obstacle data
        blockedCells.Clear();

        // Rectangular buildings
        CreateBoxBuilding(15, 15, 12, 30, 10);
        CreateBoxBuilding(35, 20, 15, 45, 12);
        CreateBoxBuilding(60, 30, 10, 35, 15);
        CreateBoxBuilding(75, 70, 20, 55, 14);
        CreateBoxBuilding(50, 50, 20, 30, 10);
        CreateBoxBuilding(40, 90, 30, 60, 10);
        CreateBoxBuilding(20, 40, 20, 50, 15);

        // Cylindrical buildings
        CreateCylinderBuilding(25, 60, 8, 40);
        CreateCylinderBuilding(55, 55, 10, 35);
        CreateCylinderBuilding(80, 25, 6, 30);
        CreateCylinderBuilding(60, 30, 5, 50);
        CreateCylinderBuilding(30, 80, 6, 60);
        CreateCylinderBuilding(40, 30, 5, 20);
    }

    // Creates cuboid buildings
    void CreateBoxBuilding(
        int startX,
        int startZ,
        int width,
        int height,
        int depth)
    {
        // Loop through X direction
        for (int x = startX;
             x < startX + width;
             x++)
        {
            // Loop through height
            for (int y = 1;
                 y < height;
                 y++)
            {
                // Loop through depth
                for (int z = startZ;
                     z < startZ + depth;
                     z++)
                {
                    // Add obstacle cell
                    AddObstacle(
                        new Vector3Int(x, y, z),
                        false
                    );
                }
            }
        }
    }

    // Creates cylindrical towers
    void CreateCylinderBuilding(
        int centerX,
        int centerZ,
        int radius,
        int height)
    {
        // Loop through circular area
        for (int x = -radius;
             x <= radius;
             x++)
        {
            for (int z = -radius;
                 z <= radius;
                 z++)
            {
                // Circle equation
                if (x * x + z * z
                    <= radius * radius)
                {
                    // Create vertical cylinder
                    for (int y = 1;
                         y < height;
                         y++)
                    {
                        AddObstacle(
                            new Vector3Int(
                                centerX + x,
                                y,
                                centerZ + z
                            ),
                            true
                        );
                    }
                }
            }
        }
    }

    // Adds obstacle geometry and occupancy data
    void AddObstacle(
        Vector3Int cell,
        bool cylinder)
    {
        // Inflate obstacles for UAV safety
        int inflationRadius = 2;

        // Inflate in all 3 dimensions
        for (int ix = -inflationRadius;
             ix <= inflationRadius;
             ix++)
        {
            for (int iy = -inflationRadius;
                 iy <= inflationRadius;
                 iy++)
            {
                for (int iz = -inflationRadius;
                     iz <= inflationRadius;
                     iz++)
                {
                    // Inflated obstacle cell
                    Vector3Int inflatedCell =
                        new Vector3Int(
                            cell.x + ix,
                            cell.y + iy,
                            cell.z + iz
                        );

                    // Skip outside grid
                    if (!IsInsideGrid(inflatedCell))
                        continue;

                    // Skip duplicates
                    if (blockedCells.Contains(inflatedCell))
                        continue;

                    // Add to occupancy map
                    blockedCells.Add(inflatedCell);

                    // Create obstacle object
                    GameObject obstacle =
                        GameObject.CreatePrimitive(
                            cylinder
                            ? PrimitiveType.Cylinder
                            : PrimitiveType.Cube
                        );

                    // Assign obstacle name
                    obstacle.name = "Obstacle";

                    // Set world position
                    obstacle.transform.position =
                        CellToWorld(inflatedCell);

                    // Set obstacle size
                    obstacle.transform.localScale =
                        Vector3.one * cellSize;

                    // Assign obstacle color
                    obstacle.GetComponent<Renderer>()
                        .material.color =
                        cylinder
                        ? new Color(
                            0.45f,
                            0.45f,
                            0.55f
                          )
                        : new Color(
                            0.35f,
                            0.35f,
                            0.35f
                          );
                }
            }
        }
    }
    |||||||||||||||||||||||||||||||||||||||||||||||||
    */

    // Creates start and goal markers
    void CreateMarker(Vector3 pos, Color col, string name)
    {
        // Create sphere marker
        GameObject m = GameObject.CreatePrimitive(PrimitiveType.Cube);
        // Assign marker name
        m.name = name;
        // Set marker position
        m.transform.position = pos;
        // Set marker scale
        m.transform.localScale = Vector3.one * 20f;
        // Set marker color
        m.GetComponent<Renderer>().material.color = col;
    }

    // Convert voxel coordinates to Unity world coordinates
    public Vector3 CellToWorld(Vector3Int cell)
    {
        return originOffset + new Vector3(
            cell.x * cellSize,
            cell.y * cellSize,
            cell.z * cellSize
        );
    }

    // Convert Unity world coordinates back to grid coordinates
    public Vector3Int WorldToCell(Vector3 world)
    {
        Vector3 local = world - originOffset;

        return new Vector3Int(
            Mathf.RoundToInt(local.x / cellSize),
            Mathf.RoundToInt(local.y / cellSize),
            Mathf.RoundToInt(local.z / cellSize)
        );
    }

    // Check if cell lies inside grid boundaries
    public bool IsInsideGrid(Vector3Int c)
    {
        return
            c.x >= -width && c.x <= width &&
            c.y >= -height && c.y <= height &&
            c.z >= -depth && c.z <= depth;
    }

    // Check whether a cell is free for traversal
    public bool IsWalkable(Vector3Int c)
    {
        return IsInsideGrid(c) && !blockedCells.Contains(c) ;
    }

    // Draw cyan grid lines in Scene View
    void OnDrawGizmos()
    {
        if (Application.isPlaying == false)
            return;

        Gizmos.color = Color.gray;
        
        float y = originOffset.y; // grid height
        Debug.Log("Y=" + y);

        // Draw X-direction lines
        for (int x = -width; x <= width; x++)
        {
            Vector3 start = new Vector3(
                originOffset.x + x * cellSize,
                y,
                originOffset.z - depth * cellSize
            );

            Vector3 end = new Vector3(
                originOffset.x + x * cellSize,
                y,
                originOffset.z + depth * cellSize
            );

            Gizmos.DrawLine(start, end);
        }
        // Draw Z-direction lines
        for (int z = -depth; z <= depth; z++)
        {
            Vector3 start = new Vector3(
                originOffset.x - width * cellSize,
                y,
                originOffset.z + z * cellSize
            );

            Vector3 end = new Vector3(
                originOffset.x + width * cellSize,
                y,
                originOffset.z + z * cellSize
            );

            Gizmos.DrawLine(start, end);
        }
    }
}