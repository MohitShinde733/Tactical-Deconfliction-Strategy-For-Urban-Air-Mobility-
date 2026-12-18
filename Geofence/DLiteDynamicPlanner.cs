using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace UAM.DynamicGeofencing
{
    /// <summary>
    /// D* Lite dynamic path planner with Cesium 3D Tiles collision detection
    /// Works with Cesium terrain and buildings without requiring Unity layers
    /// </summary>
    public class DLiteDynamicPlanner : MonoBehaviour
    {
        [Header("Planning Parameters")]
        public float gridResolution = 5f;           // Meters between grid points
        public float planningHeight = 135f;          // Default flight altitude
        public float maxPlanTime = 2f;             // Max seconds per planning cycle
        public int maxExpansionsPerCycle = 5000;      // Max nodes to expand per cycle

        [Header("Cost Factors")]
        public float baseTravelCost = 1.0f;          // Cost per meter
        public float geofencePenalty = 1000f;        // Penalty for entering geofence
        public float obstaclePenalty = 5000f;        // Penalty for obstacles
        public float windCostFactor = 0.3f;          // Headwind cost multiplier

        [Header("Safety Clearances")]
        public float minimumTerrainClearance = 10f;   // Meters above ground
        public float minimumBuildingClearance = 20f;  // Meters from buildings
        public float collisionCheckRadius = 20f;       // Radius for collision checks
        [Min(0f)] public float dynamicGeofenceClearanceMeters = 30f;

        [Header("Safe Path Smoothing")]
        [Tooltip("Rounds dynamic-detour corners after line-of-sight simplification. Unsafe curve sections stay straight.")]
        public bool enableSafePathSmoothing = true;
        [Range(2, 16)] public int smoothingSamplesPerSegment = 6;

        [Header("Integration References")]
        public WindProfile windSystem;
        public CesiumForUnity.CesiumGeoreference cesiumGeoreference;
        public CesiumForUnity.Cesium3DTileset cesiumTileset;

        [Header("Collision Detection")]
        public bool enableTerrainCollision = true;
        public bool enableBuildingCollision = true;
        public bool usePhysicsRaycast = true;         // Use Physics.Raycast for collision
        public LayerMask collisionMask = -1;    // Check all layers by default
        
        public LayerMask terrainLayerMask;       // NEW: restrict terrain height sampling to Terrain only

        [Header("Visualization")]
        public bool showGrid = false;
        public bool showPath = true;
        public bool showCollisionChecks = false;
        public Color freeNodeColor = new Color(0, 1, 0, 0.1f);
        public Color blockedNodeColor = new Color(1, 0, 0, 0.3f);
        public Color pathColor = Color.cyan;
        public Color geofenceColor = new Color(1, 0, 0, 0.2f);
        public Color collisionCheckColor = Color.yellow;

        // D* Lite node structure
        public class DLiteNode
        {
            public Vector3 position;
            public Vector3Int gridKey;
            public float g = float.MaxValue;
            public float rhs = float.MaxValue;
            public float h = 0;
            public DLiteNode parent = null;
            public NodeState state = NodeState.Empty;
            public float terrainHeight = 0f;

            public float Key1 => Mathf.Min(g, rhs) + h;
            public float Key2 => Mathf.Min(g, rhs);

            public bool IsConsistent => Mathf.Abs(g - rhs) < 0.001f;
            public bool IsOverconsistent => g > rhs;
            public bool IsUnderconsistent => g < rhs;

            public DLiteNode(Vector3 pos, Vector3Int key)
            {
                position = pos;
                gridKey = key;
            }

            public void Reset()
            {
                g = float.MaxValue;
                rhs = float.MaxValue;
                h = 0;
                parent = null;
            }
        }

        public enum NodeState
        {
            Empty,
            Occupied,
            Mixed
        }

        // Planning state
        private Dictionary<Vector3Int, DLiteNode> nodeGrid = new Dictionary<Vector3Int, DLiteNode>();
        private PriorityQueue<DLiteNode> openList = new PriorityQueue<DLiteNode>();
        private List<Vector3> currentPath = new List<Vector3>();
        private Bounds planningBounds;

        // Dynamic geofences
        private List<DynamicGeofence> activeGeofences = new List<DynamicGeofence>();
        private Dictionary<DynamicGeofence, List<Vector3Int>> geofenceNodeMap = new Dictionary<DynamicGeofence, List<Vector3Int>>();

        // Current planning task
        private Vector3 currentStart;
        private Vector3 currentGoal;
        private DLiteNode startNode;
        private DLiteNode goalNode;
        private bool isPlanning = false;
        private bool hasValidPath = false;

        // Performance tracking
        private float lastPlanTime = 0f;
        private int totalNodesExpanded = 0;
        private int totalReplans = 0;
        private int totalCollisionChecks = 0;

        // Collision check cache
        private Dictionary<Vector3Int, bool> collisionCache = new Dictionary<Vector3Int, bool>();
        private List<Vector3> lastCollisionPoints = new List<Vector3>();

        #region Public API

        public void Initialize(Bounds bounds)
        {
            planningBounds = bounds;

            // Try to find Cesium components if not assigned
            if (cesiumGeoreference == null)
            {
                cesiumGeoreference = FindObjectOfType<CesiumForUnity.CesiumGeoreference>();
            }

            if (cesiumTileset == null)
            {
                cesiumTileset = FindObjectOfType<CesiumForUnity.Cesium3DTileset>();
            }

            CreateGrid();

            Debug.Log($"DLite planner initialized. Bounds: {bounds}, Grid nodes: {nodeGrid.Count}");
            Debug.Log($"Cesium collision: Terrain={enableTerrainCollision}, Buildings={enableBuildingCollision}");
        }

        public bool PlanPath(Vector3 start, Vector3 goal)
        {
            Debug.Log("DLite planner build: A* route search enabled (2026-08-24).");

            if (isPlanning)
            {
                Debug.Log("DLite: PlanPath stopped because another plan is still in progress.");
                return false;
            }

            currentStart = start;
            currentGoal = goal;

            startNode = GetOrCreateNode(start);
            goalNode = GetOrCreateNode(goal);

            if (startNode == null || goalNode == null)
            {
                Debug.Log($"DLite: PlanPath stopped because start or goal is outside the route grid. " +
                          $"Start node={(startNode != null)}, Goal node={(goalNode != null)}. " +
                          $"Start: {start}, Goal: {goal}, Bounds: {planningBounds}");
                return false;
            }

            // Clear collision cache for new planning
            collisionCache.Clear();
            totalCollisionChecks = 0;

            isPlanning = true;
            float startTime = Time.realtimeSinceStartup;
            bool pathFound = FindPathWithAStar();

            lastPlanTime = Time.realtimeSinceStartup - startTime;
            isPlanning = false;

            hasValidPath = pathFound && currentPath.Count > 1;

            if (hasValidPath)
            {
                Debug.Log($"DLite: Path found! Points: {currentPath.Count}, Time: {lastPlanTime:F3}s, " +
                         $"Expansions: {totalNodesExpanded}, Collision checks: {totalCollisionChecks}");
            }
            else
            {
                Debug.Log("DLite: No valid path found");
            }

            return hasValidPath;
        }

        public bool ReplanPath()
        {
            if (!hasValidPath || isPlanning) return false;

            UpdateChangedNodes();

            isPlanning = true;
            float startTime = Time.realtimeSinceStartup;

            ComputeShortestPath();

            lastPlanTime = Time.realtimeSinceStartup - startTime;
            isPlanning = false;
            totalReplans++;

            hasValidPath = currentPath.Count > 1;

            if (hasValidPath)
            {
                Debug.Log($"DLite: Replanned! Points: {currentPath.Count}, Time: {lastPlanTime:F3}s, " +
                         $"Total replans: {totalReplans}");
            }

            return hasValidPath;
        }

        public void AddGeofence(DynamicGeofence geofence)
        {
            if (!activeGeofences.Contains(geofence))
            {
                activeGeofences.Add(geofence);
                UpdateNodesForGeofence(geofence, true);

                Debug.Log($"DLite: Added geofence '{geofence.Name}'. Active: {activeGeofences.Count}");

                if (hasValidPath && PathIntersectsGeofence(currentPath, geofence))
                {
                    Debug.Log("DLite: Current path intersects new geofence, replanning...");
                    ReplanPath();
                }
            }
        }

        public void RemoveGeofence(DynamicGeofence geofence)
        {
            if (activeGeofences.Remove(geofence))
            {
                UpdateNodesForGeofence(geofence, false);
                Debug.Log($"DLite: Removed geofence '{geofence.Name}'. Active: {activeGeofences.Count}");
                ReplanPath();
            }
        }

        public List<Vector3> GetCurrentPath()
        {
            return new List<Vector3>(currentPath);
        }

        public bool IsCurrentPathValid()
        {
            if (currentPath.Count < 2) return false;

            foreach (var geofence in activeGeofences)
            {
                if (PathIntersectsGeofence(currentPath, geofence))
                    return false;
            }

            return true;
        }

        public Vector3 GetNextWaypoint(Vector3 currentPosition, float lookahead = 10f)
        {
            if (currentPath.Count == 0) return currentGoal;

            float minDistance = float.MaxValue;
            int closestIndex = 0;

            for (int i = 0; i < currentPath.Count; i++)
            {
                float dist = Vector3.Distance(currentPosition, currentPath[i]);
                if (dist < minDistance)
                {
                    minDistance = dist;
                    closestIndex = i;
                }
            }

            float accumulated = 0f;
            for (int i = closestIndex; i < currentPath.Count - 1; i++)
            {
                float segment = Vector3.Distance(currentPath[i], currentPath[i + 1]);
                accumulated += segment;

                if (accumulated >= lookahead)
                {
                    return currentPath[i + 1];
                }
            }

            return currentGoal;
        }

        public PlanningStats GetStats()
        {
            return new PlanningStats
            {
                totalNodes = nodeGrid.Count,
                totalExpansions = totalNodesExpanded,
                totalReplans = totalReplans,
                avgPlanTime = lastPlanTime,
                hasValidPath = hasValidPath,
                pathLength = currentPath.Count,
                activeGeofences = activeGeofences.Count,
                totalCollisionChecks = totalCollisionChecks
            };
        }

        #endregion

        #region Collision Detection

        /// <summary>
        /// Check if a position collides with terrain or buildings
        /// </summary>
        private bool CheckCollision(Vector3 position)
        {
            // Check cache first
            Vector3Int cacheKey = Vector3Int.RoundToInt(position / collisionCheckRadius);
            if (collisionCache.TryGetValue(cacheKey, out bool cached))
            {
                return cached;
            }

            totalCollisionChecks++;
            bool hasCollision = false;

            // Check terrain collision
            if (enableTerrainCollision)
            {
                float terrainHeight = GetTerrainHeight(position);
                if (position.y < terrainHeight + minimumTerrainClearance)
                {
                    hasCollision = true;
                }
            }

            // Check building collision
            if (enableBuildingCollision && !hasCollision)
            {
                hasCollision = CheckBuildingCollision(position);
            }

            // Cache result
            collisionCache[cacheKey] = hasCollision;

            if (showCollisionChecks && hasCollision)
            {
                lastCollisionPoints.Add(position);
            }

            return hasCollision;
        }

        /// <summary>
        /// Get terrain height at position using raycast
        /// </summary>
        private float GetTerrainHeight(Vector3 position)
        {
            if (!usePhysicsRaycast)
            {
                return 0f;
            }

            LayerMask maskToUse = terrainLayerMask.value != 0 ? terrainLayerMask : collisionMask;

            Vector3 rayStart = new Vector3(position.x, position.y + 1000f, position.z);
            Ray ray = new Ray(rayStart, Vector3.down);

            if (Physics.Raycast(ray, out RaycastHit hit, 2000f, maskToUse, QueryTriggerInteraction.Ignore))
            {
                return hit.point.y;
            }

            rayStart = new Vector3(position.x, 1000f, position.z);
            ray = new Ray(rayStart, Vector3.down);

            if (Physics.Raycast(ray, out hit, 2000f, maskToUse, QueryTriggerInteraction.Ignore))
            {
                return hit.point.y;
            }

            return 0f;
        }

        /// <summary>
        /// Check for building collision using sphere overlap
        /// </summary>
        private bool CheckBuildingCollision(Vector3 position)
        {
            if (!usePhysicsRaycast)
            {
                return false;
            }

            // Check for colliders near this position
            float checkRadius = Mathf.Max(collisionCheckRadius, minimumBuildingClearance);
            Collider[] colliders = Physics.OverlapSphere(
                position,
                checkRadius,
                collisionMask,
                QueryTriggerInteraction.Ignore
            );
            foreach (Collider col in colliders)
            {
                // Ignore triggers and certain object types
                if (col.isTrigger) continue;

                // Check if this is likely a building (heuristic: vertical extent)
                Bounds bounds = col.bounds;
                float height = bounds.size.y;

                // If object is tall (> 5m), consider it a building
                if (height > 5f)
                {
                    // Check distance to building
                    // Cesium building tiles commonly use non-convex mesh
                    // colliders. Collider.ClosestPoint is unsupported for
                    // those, so use their world-space bounds as a safe,
                    // conservative clearance check instead.
                    Vector3 closest = col is MeshCollider meshCollider && !meshCollider.convex
                        ? bounds.ClosestPoint(position)
                        : col.ClosestPoint(position);
                    float distance = Vector3.Distance(position, closest);

                    if (distance < minimumBuildingClearance)
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        /// <summary>
        /// Check if line segment collides with terrain or buildings
        /// </summary>
        private bool CheckLineCollision(Vector3 start, Vector3 end)
        {
            if (!usePhysicsRaycast)
            {
                return false;
            }

            Vector3 direction = end - start;
            float distance = direction.magnitude;

            if (distance < 0.01f) return false;

            // Linecast for obstacles
            if (Physics.Linecast(start, end, out RaycastHit hit, collisionMask, QueryTriggerInteraction.Ignore))
            {
                // Hit something - check if it's significant
                if (!hit.collider.isTrigger)
                {
                    return true;
                }
            }

            // Sample points along the line
            int samples = Mathf.CeilToInt(distance / (collisionCheckRadius * 2f));
            samples = Mathf.Max(3, samples); // At least 3 samples

            for (int i = 0; i <= samples; i++)
            {
                float t = i / (float)samples;
                Vector3 samplePoint = Vector3.Lerp(start, end, t);

                if (CheckCollision(samplePoint))
                {
                    return true;
                }
            }

            return false;
        }

        #endregion

        #region D* Lite Core Algorithm

        private void InitializeDLite()
        {
            foreach (var node in nodeGrid.Values)
            {
                node.Reset();
                node.h = CalculateHeuristic(node.position, currentGoal);
            }

            goalNode.rhs = 0;
            goalNode.h = CalculateHeuristic(goalNode.position, currentStart);

            openList.Clear();
            openList.Enqueue(goalNode, goalNode.Key1, goalNode.Key2);

            totalNodesExpanded = 0;
        }

        private void ComputeShortestPath()
        {
            float startTime = Time.realtimeSinceStartup;
            int expansions = 0;

            while (openList.Count > 0 &&
                   (openList.Peek().Key1 < CalculateKey(startNode) ||
                    !startNode.IsConsistent) &&
                   expansions < maxExpansionsPerCycle &&
                   Time.realtimeSinceStartup - startTime < maxPlanTime)
            {
                expansions++;
                totalNodesExpanded++;

                var node = openList.Dequeue();

                if (node.IsOverconsistent)
                {
                    node.g = node.rhs;
                    foreach (var pred in GetPredecessors(node))
                    {
                        UpdateVertex(pred);
                    }
                }
                else
                {
                    node.g = float.MaxValue;
                    UpdateVertex(node);
                    foreach (var pred in GetPredecessors(node))
                    {
                        UpdateVertex(pred);
                    }
                }
            }

            ReconstructPath();
        }

        /// <summary>
        /// Finds the first route after a dynamic geofence is introduced. The
        /// graph, collision tests, and geofence states are shared with D* Lite;
        /// using A* here gives a deterministic initial detour on a large,
        /// streamed Cesium grid.
        /// </summary>
        private bool FindPathWithAStar()
        {
            currentPath.Clear();
            totalNodesExpanded = 0;

            var open = new PriorityQueue<DLiteNode>();
            var closed = new HashSet<DLiteNode>();
            var costFromStart = new Dictionary<DLiteNode, float>();

            startNode.parent = null;
            costFromStart[startNode] = 0f;
            open.Enqueue(startNode, CalculateHeuristic(startNode.position, goalNode.position), 0f);

            float startTime = Time.realtimeSinceStartup;
            while (open.Count > 0 &&
                   totalNodesExpanded < maxExpansionsPerCycle &&
                   Time.realtimeSinceStartup - startTime < maxPlanTime)
            {
                DLiteNode current = open.Dequeue();
                if (current == null || !closed.Add(current))
                    continue;

                totalNodesExpanded++;
                if (current == goalNode)
                {
                    var reversePath = new List<Vector3>();
                    for (DLiteNode node = goalNode; node != null; node = node.parent)
                    {
                        reversePath.Add(node.position);
                    }

                    reversePath.Reverse();
                    // Keep every grid step for this geofence test. It prevents
                    // a smoothing shortcut from visually collapsing a valid
                    // detour back to a straight two-point line.
                    currentPath = reversePath;
                    Debug.Log($"DLite: A* found a path with {currentPath.Count} raw detour points after " +
                              $"{totalNodesExpanded} expansions.");
                    return currentPath.Count > 1;
                }

                float currentCost = costFromStart[current];
                foreach (DLiteNode neighbor in GetSuccessors(current))
                {
                    if (closed.Contains(neighbor))
                        continue;

                    float tentativeCost = currentCost + CalculateEdgeCost(current, neighbor);
                    if (!costFromStart.TryGetValue(neighbor, out float knownCost) || tentativeCost < knownCost)
                    {
                        neighbor.parent = current;
                        costFromStart[neighbor] = tentativeCost;
                        float priority = tentativeCost + CalculateHeuristic(neighbor.position, goalNode.position);
                        open.Enqueue(neighbor, priority, tentativeCost);
                    }
                }
            }

            Debug.Log($"DLite: A* did not find a path. Expansions: {totalNodesExpanded}, " +
                      $"Open nodes remaining: {open.Count}, Time limit: {maxPlanTime:F1}s.");
            return false;
        }

        private void UpdateVertex(DLiteNode node)
        {
            if (node != goalNode)
            {
                node.rhs = float.MaxValue;
                foreach (var succ in GetSuccessors(node))
                {
                    float newCost = succ.g + CalculateEdgeCost(node, succ);
                    if (newCost < node.rhs)
                    {
                        node.rhs = newCost;
                        node.parent = succ;
                    }
                }
            }

            if (openList.Contains(node))
            {
                openList.Remove(node);
            }

            if (!node.IsConsistent)
            {
                openList.Enqueue(node, node.Key1, node.Key2);
            }
        }

        private float CalculateKey(DLiteNode node)
        {
            return Mathf.Min(node.g, node.rhs) + node.h;
        }

        private void ReconstructPath()
        {
            currentPath.Clear();

            DLiteNode current = startNode;
            int maxIterations = nodeGrid.Count;
            int iterations = 0;

            while (current != null && current != goalNode && iterations < maxIterations)
            {
                currentPath.Add(current.position);

                if (current.parent == null)
                {
                    currentPath.Clear();
                    break;
                }

                current = current.parent;
                iterations++;
            }

            if (current == goalNode)
            {
                currentPath.Add(goalNode.position);
            }

            if (currentPath.Count > 2)
            {
                currentPath = SmoothPath(currentPath);
            }
        }

        #endregion

        #region Grid Management

        private void CreateGrid()
        {
            nodeGrid.Clear();

            int gridX = Mathf.CeilToInt(planningBounds.size.x / gridResolution);
            int gridZ = Mathf.CeilToInt(planningBounds.size.z / gridResolution);

            Vector3 gridStart = new Vector3(
                planningBounds.min.x + gridResolution * 0.5f,
                planningHeight,
                planningBounds.min.z + gridResolution * 0.5f
            );
            
            int blockedCount = 0;

            for (int x = 0; x < gridX; x++)
            {
                for (int z = 0; z < gridZ; z++)
                {
                    Vector3 position = gridStart + new Vector3(
                        x * gridResolution,
                        0,
                        z * gridResolution
                    );

                    Vector3Int key = new Vector3Int(x, 0, z);
                    var node = new DLiteNode(position, key);
                    node.state = EvaluateNodeState(position);
                    node.terrainHeight = GetTerrainHeight(position);

                    if (node.state == NodeState.Occupied)
                    {
                        blockedCount++;
                    }

                    nodeGrid[key] = node;
                }
            }

            Debug.Log($"DLite: Created {nodeGrid.Count} grid nodes ({blockedCount} blocked by obstacles)");
        }

        private DLiteNode GetOrCreateNode(Vector3 position)
        {
            Vector3 localPos = position - planningBounds.min;
            // Grid nodes are created at the center of each cell. Floor the
            // position's cell index instead of rounding it; rounding shifted
            // positions near cell centers into neighboring nodes and could
            // leave the A* start node with no usable route edges.
            int gridX = Mathf.CeilToInt(planningBounds.size.x / gridResolution);
            int gridZ = Mathf.CeilToInt(planningBounds.size.z / gridResolution);
            Vector3Int key = new Vector3Int(
                Mathf.Clamp(Mathf.FloorToInt(localPos.x / gridResolution), 0, gridX - 1),
                0,
                Mathf.Clamp(Mathf.FloorToInt(localPos.z / gridResolution), 0, gridZ - 1)
            );

            if (nodeGrid.TryGetValue(key, out var node))
            {
                return node;
            }

            if (planningBounds.Contains(position))
            {
                node = new DLiteNode(position, key);
                node.state = EvaluateNodeState(position);
                node.terrainHeight = GetTerrainHeight(position);
                nodeGrid[key] = node;
                return node;
            }

            return null;
        }

        private NodeState EvaluateNodeState(Vector3 position)
        {
            // Check geofences first
            foreach (var geofence in activeGeofences)
            {
                if (geofence.Contains(position, dynamicGeofenceClearanceMeters))
                {
                    return NodeState.Occupied;
                }
            }

            // Check collision with terrain and buildings
            if (CheckCollision(position))
            {
                return NodeState.Occupied;
            }

            return NodeState.Empty;
        }

        private void UpdateChangedNodes()
        {
            foreach (var geofence in activeGeofences)
            {
                if (geofenceNodeMap.TryGetValue(geofence, out var nodes))
                {
                    foreach (var nodeKey in nodes)
                    {
                        if (nodeGrid.TryGetValue(nodeKey, out var node))
                        {
                            node.state = EvaluateNodeState(node.position);
                            UpdateVertex(node);
                        }
                    }
                }
            }
        }

        private void UpdateNodesForGeofence(DynamicGeofence geofence, bool add)
        {
            List<Vector3Int> affectedNodes = new List<Vector3Int>();

            foreach (var kvp in nodeGrid)
            {
                if (geofence.Contains(kvp.Value.position, dynamicGeofenceClearanceMeters))
                {
                    if (add)
                    {
                        kvp.Value.state = NodeState.Occupied;
                    }
                    else
                    {
                        kvp.Value.state = EvaluateNodeState(kvp.Value.position);
                    }

                    affectedNodes.Add(kvp.Key);
                    UpdateVertex(kvp.Value);
                }
            }

            if (add)
            {
                geofenceNodeMap[geofence] = affectedNodes;
            }
            else
            {
                geofenceNodeMap.Remove(geofence);
            }

            Debug.Log($"DLite: Updated {affectedNodes.Count} nodes for geofence '{geofence.Name}'");
        }

        #endregion

        #region Graph Operations

        private List<DLiteNode> GetSuccessors(DLiteNode node)
        {
            List<DLiteNode> successors = new List<DLiteNode>();

            for (int dx = -1; dx <= 1; dx++)
            {
                for (int dz = -1; dz <= 1; dz++)
                {
                    if (dx == 0 && dz == 0) continue;

                    Vector3Int neighborKey = node.gridKey + new Vector3Int(dx, 0, dz);
                    if (nodeGrid.TryGetValue(neighborKey, out var neighbor))
                    {
                        if (neighbor.state != NodeState.Occupied)
                        {
                            bool intersectsGeofence = false;
                            foreach (DynamicGeofence geofence in activeGeofences)
                            {
                                if (geofence != null && geofence.IntersectsLine(
                                    node.position, neighbor.position, dynamicGeofenceClearanceMeters))
                                {
                                    intersectsGeofence = true;
                                    break;
                                }
                            }

                            // Reject edges through geofences as well as blocked nodes. This prevents
                            // diagonal steps from cutting through a corner of a blocked grid cell.
                            if (!intersectsGeofence && !CheckLineCollision(node.position, neighbor.position))
                            {
                                successors.Add(neighbor);
                            }
                        }
                    }
                }
            }

            return successors;
        }

        private List<DLiteNode> GetPredecessors(DLiteNode node)
        {
            return GetSuccessors(node);
        }

        private float CalculateEdgeCost(DLiteNode from, DLiteNode to)
        {
            float distance = Vector3.Distance(from.position, to.position);
            float cost = distance * baseTravelCost;

            // Geofence penalty
            foreach (var geofence in activeGeofences)
            {
                if (geofence.IntersectsLine(from.position, to.position, dynamicGeofenceClearanceMeters))
                {
                    cost += geofencePenalty * geofence.SeverityMultiplier;
                }
            }

            // Collision penalty (if edge goes through obstacle)
            if (CheckLineCollision(from.position, to.position))
            {
                cost += obstaclePenalty;
            }

            // Wind cost
            if (windSystem != null)
            {
                Vector3 midpoint = (from.position + to.position) * 0.5f;
                Vector3 wind = windSystem.GetWind(midpoint, 0f);
                Vector3 direction = (to.position - from.position).normalized;

                float headwind = Mathf.Max(0, Vector3.Dot(direction, wind.normalized));
                cost *= (1 + headwind * windCostFactor);
            }

            return cost;
        }

        private float CalculateHeuristic(Vector3 from, Vector3 to)
        {
            return Vector3.Distance(from, to);
        }

        #endregion

        #region Path Processing

        private List<Vector3> SmoothPath(List<Vector3> path)
        {
            if (path.Count < 3) return path;

            List<Vector3> smoothed = new List<Vector3>();
            smoothed.Add(path[0]);

            int current = 0;
            while (current < path.Count - 1)
            {
                int furthest = current + 1;

                for (int i = path.Count - 1; i > current; i--)
                {
                    // Check if direct line is clear
                    if (!LineIntersectsGeofences(path[current], path[i]) &&
                        !CheckLineCollision(path[current], path[i]))
                    {
                        furthest = i;
                        break;
                    }
                }

                smoothed.Add(path[furthest]);
                current = furthest;
            }

            if (!enableSafePathSmoothing || smoothed.Count < 3)
                return smoothed;

            List<Vector3> rounded = SafePathSmoother.RoundCorners(
                smoothed,
                IsSmoothingSegmentSafe,
                smoothingSamplesPerSegment);

            Debug.Log($"DLite: Safely smoothed dynamic detour from {smoothed.Count} " +
                      $"turn points to {rounded.Count} flight points.");
            return rounded;
        }

        private bool IsSmoothingSegmentSafe(Vector3 start, Vector3 end)
        {
            return !LineIntersectsGeofences(start, end) &&
                   !CheckLineCollision(start, end);
        }

        private bool LineIntersectsGeofences(Vector3 start, Vector3 end)
        {
            foreach (var geofence in activeGeofences)
            {
                if (geofence.IntersectsLine(start, end, dynamicGeofenceClearanceMeters))
                {
                    return true;
                }
            }
            return false;
        }

        private bool PathIntersectsGeofence(List<Vector3> path, DynamicGeofence geofence)
        {
            if (path.Count < 2) return false;

            for (int i = 0; i < path.Count - 1; i++)
            {
                if (geofence.IntersectsLine(
                    path[i], path[i + 1], dynamicGeofenceClearanceMeters))
                {
                    return true;
                }
            }

            return false;
        }

        #endregion

        #region Visualization

        private void OnDrawGizmosSelected()
        {
            if (!showGrid && !showPath && !showCollisionChecks) return;

            // Draw grid nodes
            if (showGrid && nodeGrid != null)
            {
                foreach (var node in nodeGrid.Values)
                {
                    Gizmos.color = node.state == NodeState.Empty ? freeNodeColor : blockedNodeColor;
                    Gizmos.DrawCube(node.position, Vector3.one * gridResolution * 0.8f);
                }
            }

            // Draw current path
            if (showPath && currentPath.Count > 1)
            {
                Gizmos.color = pathColor;
                for (int i = 0; i < currentPath.Count - 1; i++)
                {
                    Gizmos.DrawLine(currentPath[i], currentPath[i + 1]);
                    Gizmos.DrawSphere(currentPath[i], gridResolution * 0.2f);
                }
                Gizmos.DrawSphere(currentPath[currentPath.Count - 1], gridResolution * 0.2f);
            }

            // Draw collision check points
            if (showCollisionChecks && lastCollisionPoints.Count > 0)
            {
                Gizmos.color = collisionCheckColor;
                foreach (var point in lastCollisionPoints)
                {
                    Gizmos.DrawWireSphere(point, collisionCheckRadius);
                }
            }

            // Draw active geofences
            if (activeGeofences != null)
            {
                Gizmos.color = geofenceColor;
                foreach (var geofence in activeGeofences)
                {
                    if (geofence != null)
                    {
                        Gizmos.DrawCube(geofence.Bounds.center, geofence.Bounds.size);
                    }
                }
            }
        }

        #endregion

        #region Utility Classes

        public class PriorityQueue<T> where T : class
        {
            private class QueueItem
            {
                public T Item;
                public float PrimaryKey;
                public float SecondaryKey;

                public QueueItem(T item, float primary, float secondary)
                {
                    Item = item;
                    PrimaryKey = primary;
                    SecondaryKey = secondary;
                }
            }

            private List<QueueItem> items = new List<QueueItem>();

            public int Count => items.Count;

            public void Enqueue(T item, float primaryKey, float secondaryKey)
            {
                items.Add(new QueueItem(item, primaryKey, secondaryKey));
                items.Sort((a, b) =>
                {
                    int cmp = a.PrimaryKey.CompareTo(b.PrimaryKey);
                    return cmp != 0 ? cmp : a.SecondaryKey.CompareTo(b.SecondaryKey);
                });
            }

            public T Dequeue()
            {
                if (items.Count == 0) return null;

                var item = items[0];
                items.RemoveAt(0);
                return item.Item;
            }

            public T Peek()
            {
                return items.Count > 0 ? items[0].Item : null;
            }

            public bool Contains(T item)
            {
                return items.Any(i => i.Item == item);
            }

            public void Remove(T item)
            {
                items.RemoveAll(i => i.Item == item);
            }

            public void Clear()
            {
                items.Clear();
            }
        }

        public struct PlanningStats
        {
            public int totalNodes;
            public int totalExpansions;
            public int totalReplans;
            public float avgPlanTime;
            public bool hasValidPath;
            public int pathLength;
            public int activeGeofences;
            public int totalCollisionChecks;

            public override string ToString()
            {
                return $"Nodes: {totalNodes}, Expansions: {totalExpansions}, " +
                       $"Replans: {totalReplans}, Time: {avgPlanTime:F3}s, " +
                       $"Path: {pathLength} pts, Geofences: {activeGeofences}, " +
                       $"Collision checks: {totalCollisionChecks}, Valid: {hasValidPath}";
            }
        }

        #endregion
    }
}
