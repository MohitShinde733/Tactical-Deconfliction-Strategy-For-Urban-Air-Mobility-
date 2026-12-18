// Required libraries
using System.Collections.Generic;
using UnityEngine;

using System.Collections;

using System.Diagnostics;
using System.IO;
using System.Text;

// Main comparison class for A*,NOT( Theta*, and RRT)
public class PathPlanningComparison : MonoBehaviour
{
    // Reference to grid/environment
    public GridManager grid;

    /*
    // RRT parameters
    public int rrtMaxIterations = 50000;
    public int rrtStepSize = 8;
    public float rrtGoalBias = 0.40f;*/

    // Node class used by all algorithms (Right now only A*)
    // Node class used by all algorithms
    class Node
    {
        public Vector3Int cell;
        public Node parent;

        public float gCost;
        public float hCost;

        public float fCost => gCost + hCost;

        public Node(Vector3Int c)
        {
            cell = c;
            gCost = Mathf.Infinity;
        }
    }

    
    // Stores result metrics for each algorithm
    class Result
    {
        public string algorithm;
        public List<Vector3> path;
        public float timeMs;
        public int nodesUsed;
    }

    // Delays path planning until grid obstacles are ready
    // Delays path planning until grid obstacles are ready
    IEnumerator Start()
    {
        if (grid == null)
            grid = FindFirstObjectByType<GridManager>();

        yield return new WaitForSeconds(0.2f);

        RunComparison();
    }

   
    // Runs all three algorithms and draws paths
    void RunComparison()
    {
        Result aStar = RunAStar(false, "A*");
        Result thetaStar = RunAStar(true, "Theta*");
        //Result rrt = RunRRT();

        //UnityEngine.Debug.Log("RRT path count: " + rrt.path.Count);
        UnityEngine.Debug.Log("theta path count: " + thetaStar.path.Count);
        UnityEngine.Debug.Log("A path count: " + aStar.path.Count);

        DrawPath(aStar.path, Color.yellow, "A* Path");
        DrawPath(thetaStar.path, Color.green, "Theta* Path");
        // DrawPath(rrt.path, Color.red, "RRT Path");

        SaveCSV(aStar, thetaStar);
    }

    // Runs A*
    Result RunAStar(bool useThetaStar, string name)
    {
        Stopwatch sw = Stopwatch.StartNew();

        Dictionary<Vector3Int, Node> nodes = new Dictionary<Vector3Int, Node>();
        List<Node> openSet = new List<Node>();
        HashSet<Vector3Int> closedSet = new HashSet<Vector3Int>();

        Node start = GetNode(grid.startCell, nodes);
        Node goal = GetNode(grid.goalCell, nodes);

        start.gCost = 0;
        start.hCost = Heuristic(grid.startCell, grid.goalCell);
        start.parent = start;

        openSet.Add(start);

        int expandedNodes = 0;

        while (openSet.Count > 0)
        {
            Node current = GetLowestFCost(openSet);

            if (current.cell == grid.goalCell)
            {
                sw.Stop();
                
                return new Result
                {
                    algorithm = name,
                    path = ReconstructPath(current),
                    timeMs = (float)sw.Elapsed.TotalMilliseconds,
                    nodesUsed = expandedNodes
                };
            }

            openSet.Remove(current);
            closedSet.Add(current.cell);
            expandedNodes++;

            foreach (Vector3Int neighborCell in GetNeighbors(current.cell))
            {
                if (!grid.IsWalkable(neighborCell))
                    UnityEngine.Debug.Log("False");
                if (!grid.IsWalkable(neighborCell) || closedSet.Contains(neighborCell))
                    continue;

                Node neighbor = GetNode(neighborCell, nodes);

                if (!openSet.Contains(neighbor))
                    openSet.Add(neighbor);

                if (useThetaStar &&
                    current.parent != null &&
                    Vector3.Distance(current.parent.cell, neighbor.cell) < 8f &&
                    LineOfSight(current.parent.cell, neighbor.cell))
                {
                    float newG = current.parent.gCost +
                                 Vector3.Distance(current.parent.cell, neighbor.cell);

                    if (newG < neighbor.gCost)
                    {
                        neighbor.gCost = newG;
                        neighbor.parent = current.parent;
                        neighbor.hCost = Heuristic(neighbor.cell, grid.goalCell);
                    }
                }
                else
                {
                    float newG = current.gCost + Vector3.Distance(current.cell, neighbor.cell);

                    if (newG < neighbor.gCost)
                    {
                        neighbor.gCost = newG;
                        neighbor.parent = current;
                        neighbor.hCost = Heuristic(neighbor.cell, grid.goalCell);
                    }
                }
            
            }
        }

        sw.Stop();

        UnityEngine.Debug.LogWarning(name + " found no path.");

        return new Result
        {
            algorithm = name,
            path = new List<Vector3>(),
            timeMs = (float)sw.Elapsed.TotalMilliseconds,
            nodesUsed = expandedNodes
        };
    }

    /*
    // Runs RRT path planning
    Result RunRRT()
    {
        Stopwatch sw = Stopwatch.StartNew();

        List<Node> tree = new List<Node>();

        Node start = new Node(grid.startCell);
        start.parent = start;
        tree.Add(start);

        int validNodes = 1;

        for (int i = 0; i < rrtMaxIterations; i++)
        {
            Vector3Int sample;

            if (Random.value < rrtGoalBias)
            {
                sample = grid.goalCell;
            }
            else
            {
                sample = new Vector3Int(
                    Random.Range(0, grid.width),
                    Random.Range(1, grid.height),
                    Random.Range(0, grid.depth)
                );
            }

            if (!grid.IsWalkable(sample))
                continue;

            Node nearest = GetNearestNode(tree, sample);

            Vector3Int newCell = StepToward(nearest.cell, sample, rrtStepSize);

            if (!grid.IsWalkable(newCell))
                continue;

            if (!GridLineOfSight(nearest.cell, newCell))
                continue;

            Node newNode = new Node(newCell);
            newNode.parent = nearest;

            tree.Add(newNode);
            validNodes++;

            if (Vector3.Distance(newCell, grid.goalCell) < 12f &&
                GridLineOfSight(newCell, grid.goalCell))
            {
                Node goal = new Node(grid.goalCell);
                goal.parent = newNode;
                tree.Add(goal);

                sw.Stop();

                UnityEngine.Debug.Log("RRT FOUND path. Nodes: " + validNodes);

                return new Result
                {
                    algorithm = "RRT",
                    path = ReconstructPath(goal),
                    timeMs = (float)sw.Elapsed.TotalMilliseconds,
                    nodesUsed = validNodes
                };
            }
        }

        sw.Stop();

        UnityEngine.Debug.LogWarning("RRT failed. Nodes generated: " + validNodes);

        return new Result
        {
            algorithm = "RRT",
            path = new List<Vector3>(),
            timeMs = (float)sw.Elapsed.TotalMilliseconds,
            nodesUsed = validNodes
        };
    }*/

    
    // Neighbor expansion for A* and Theta*
    /*
    List<Vector3Int> GetNeighbors(Vector3Int cell)
    {
        List<Vector3Int> neighbors = new List<Vector3Int>();

        Vector3Int[] directions =
        {
            new Vector3Int(1,0,0),
            new Vector3Int(-1,0,0),
            new Vector3Int(0,1,0),
            new Vector3Int(0,-1,0),
            new Vector3Int(0,0,1),
            new Vector3Int(0,0,-1)
        };

        foreach (Vector3Int dir in directions)
        {
            Vector3Int n = cell + dir;

            if (grid.IsWalkable(n))
                neighbors.Add(n);
        }

        return neighbors;
    }*/
    // Neighbor expansion for A* and Theta*
    List<Vector3Int> GetNeighbors(Vector3Int cell)
    {
        
        List<Vector3Int> neighbors = new List<Vector3Int>();

        Vector3Int[] directions =
        {
            new Vector3Int(1,0,0),
            new Vector3Int(-1,0,0),
            new Vector3Int(0,1,0),
            new Vector3Int(0,-1,0),
            new Vector3Int(0,0,1),
            new Vector3Int(0,0,-1)
        };

        foreach (Vector3Int dir in directions)
        {
            Vector3Int n = cell + dir;

            if (grid.IsWalkable(n))
            {
                neighbors.Add(n);
            }
            else
            {
                UnityEngine.Debug.Log(
                    $"OBSTACLE DETECTED = Current: {cell}, Blocked Neighbor: {n}"
                );
            }
        }

        return neighbors;
    }


// Strong physics-based line-of-sight check for Theta*
bool LineOfSight(Vector3Int start, Vector3Int end)
{
    Vector3 a = grid.CellToWorld(start);
    Vector3 b = grid.CellToWorld(end);

    Vector3 direction = b - a;
    float distance = direction.magnitude;

    if (distance < 0.01f)
        return true;

    direction.Normalize();

    float stepSize = 0.2f;
    int steps = Mathf.CeilToInt(distance / stepSize);

    for (int i = 0; i <= steps; i++)
    {
        Vector3 point = a + direction * i * stepSize;

        Collider[] hits = Physics.OverlapSphere(point, 1.2f);

        foreach (Collider c in hits)
        {
            if (c.gameObject.name.Contains("Obstacle"))
                return false;
        }
    }

    return true;
}
/*
// Grid-based line-of-sight check for RRT
bool GridLineOfSight(Vector3Int start, Vector3Int end)
{
    Vector3 a = grid.CellToWorld(start);
    Vector3 b = grid.CellToWorld(end);

    float distance = Vector3.Distance(a, b);

    if (distance < 0.01f)
        return true;

    int steps = Mathf.CeilToInt(distance / 0.5f);

    for (int i = 0; i <= steps; i++)
    {
        float t = i / (float)steps;
        Vector3 point = Vector3.Lerp(a, b, t);
        Vector3Int cell = grid.WorldToCell(point);

        if (!grid.IsWalkable(cell))
            return false;
    }

    return true;
}*/

// Returns or creates node for a grid cell
    Node GetNode(Vector3Int cell, Dictionary<Vector3Int, Node> nodes)
    {
        if (!nodes.ContainsKey(cell))
            nodes[cell] = new Node(cell);

        return nodes[cell];
    }

    // Finds node with lowest f-cost
    Node GetLowestFCost(List<Node> openSet)
    {
        Node best = openSet[0];

        foreach (Node node in openSet)
        {
            if (node.fCost < best.fCost)
                best = node;
        }

        return best;
    }

    // Euclidean heuristic
    float Heuristic(Vector3Int a, Vector3Int b)
    {
        return Vector3Int.Distance(a, b);
    }

    /*
    // Finds nearest RRT node
    Node GetNearestNode(List<Node> tree, Vector3Int sample)
    {
        Node nearest = tree[0];
        float bestDistance = Vector3.Distance(nearest.cell, sample);

        foreach (Node node in tree)
        {
            float d = Vector3.Distance(node.cell, sample);

            if (d < bestDistance)
            {
                bestDistance = d;
                nearest = node;
            }
        }

        return nearest;
    }
    */
    // Moves from one cell toward sample by fixed step
    Vector3Int StepToward(Vector3Int from, Vector3Int to, int stepSize)
    {
        Vector3 direction = ((Vector3)(to - from)).normalized;
        Vector3 stepped = (Vector3)from + direction * stepSize;

        return new Vector3Int(
            Mathf.RoundToInt(stepped.x),
            Mathf.RoundToInt(stepped.y),
            Mathf.RoundToInt(stepped.z)
        );
    }
    // Builds final path from goal to start
    List<Vector3> ReconstructPath(Node goalNode)
    {
        List<Vector3> path = new List<Vector3>();

        Node current = goalNode;

        while (current.parent != current)
        {
            path.Add(grid.CellToWorld(current.cell));
            current = current.parent;
        }

        path.Add(grid.CellToWorld(current.cell));
        path.Reverse();

        return path;
    }

    // Draws path using LineRenderer
    void DrawPath(List<Vector3> path, Color color, string name)
    {
        if (path == null || path.Count < 2)
        {
            UnityEngine.Debug.LogWarning("Path too short");
            return;
        }

        GameObject go = new GameObject(name);
        LineRenderer lr = go.AddComponent<LineRenderer>();

        lr.positionCount = path.Count;
        lr.startWidth = 1.0f;
        lr.endWidth = 1.0f;

        lr.material = new Material(Shader.Find("Sprites/Default"));
        lr.startColor = color;
        lr.endColor = color;

        lr.useWorldSpace = true;
        lr.SetPositions(path.ToArray());

        UnityEngine.Debug.Log("LINE PATH DRAWN");
    }

    
    // Calculates path length
    float PathLength(List<Vector3> path)
    {
        if (path == null || path.Count < 2)
            return 0f;

        float length = 0f;

        for (int i = 0; i < path.Count - 1; i++)
        {
            length += Vector3.Distance(path[i], path[i + 1]);
        }

        return length;
    }

    // Calculates Manhattan distance
    float ManhattanDistance(Vector3Int a, Vector3Int b)
    {
        return Mathf.Abs(a.x - b.x) +
               Mathf.Abs(a.y - b.y) +
               Mathf.Abs(a.z - b.z);
    }

    // Saves comparison metrics into CSV
    void SaveCSV(params Result[] results)
    {
        string csvPath = Application.dataPath + "/AlgorithmComparison.csv";

        bool fileExists = File.Exists(csvPath);

        StringBuilder sb = new StringBuilder();

        if (!fileExists)
        {
            sb.AppendLine(
                "Algorithm," +
                "StartX,StartY,StartZ," +
                "TargetX,TargetY,TargetZ," +
                "StraightLineEuclideanDistance," +
                "ManhattanDistance," +
                "ActualPathDistance," +
                "TimeToPlot_ms," +
                "NodesUsed"
            );
        }

        string runID = System.DateTime.Now.ToString("yyyyMMdd_HHmmss");

        float euclidean = Vector3.Distance(grid.startCell, grid.goalCell);
        float manhattan = ManhattanDistance(grid.startCell, grid.goalCell);

        foreach (Result r in results)
        {
            sb.AppendLine(
                r.algorithm + "," +
                grid.startCell.x + "," +
                grid.startCell.y + "," +
                grid.startCell.z + "," +
                grid.goalCell.x + "," +
                grid.goalCell.y + "," +
                grid.goalCell.z + "," +
                euclidean.ToString("F2") + "," +
                manhattan.ToString("F2") + "," +
                PathLength(r.path).ToString("F2") + "," +
                r.timeMs.ToString("F4") + "," +
                r.nodesUsed
            );
        }

        File.AppendAllText(csvPath, sb.ToString());

        UnityEngine.Debug.Log("CSV appended at: " + csvPath);
    }
}
