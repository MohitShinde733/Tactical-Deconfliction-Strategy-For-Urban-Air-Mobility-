using System.Collections.Generic;
using UnityEngine;
using System.Collections;

namespace UAM.DynamicGeofencing
{
    /// <summary>
    /// Main manager for dynamic geofencing system
    /// Integrates D* Lite with DES and drone controllers
    /// </summary>
    public class GeofenceManager : MonoBehaviour
    {
        public static GeofenceManager Instance { get; private set; }

        [Header("System Configuration")]
        public bool enableDynamicGeofencing = true;
        public float geofenceCheckInterval = 1.0f;
        public float plannerGridResolution = 5f;

        [Header("Component References")]
        public DLiteDynamicPlanner dlitePlanner;
        public DESManager desManager;
        public WindProfile windSystem;

        [Header("Geofence Management")]
        public List<DynamicGeofence> scheduledGeofences = new List<DynamicGeofence>();
        public List<DynamicGeofence> activeGeofences = new List<DynamicGeofence>();
        public List<DynamicGeofence> predefinedGeofences = new List<DynamicGeofence>();

        [Header("Manual Route Geofence")]
        [Tooltip("Press this key during Play mode to activate a geofence ahead of the active drone.")]
        public bool enableRouteGeofenceHotkey = true;
        public KeyCode routeGeofenceHotkey = KeyCode.G;
        [Min(0f)]
        [Tooltip("Distance from the drone to the near edge of the geofence, measured forward along its planned route, in meters.")]
        public float manualGeofenceDistanceAheadMeters = 200f;
        [Tooltip("Size of the geofence activated by the route hotkey, in meters.")]
        public Vector3 manualGeofenceSize = new Vector3(100f, 250f, 100f);
        [Min(0f)]
        [Tooltip("Clear route distance between successive manually deployed geofences, in meters.")]
        public float manualGeofenceSpacingMeters = 100f;
        [Min(0f)]
        [Tooltip("How many seconds the manually activated geofence remains active.")]
        public float manualGeofenceDurationSeconds = 60f;

        [Header("Automatic Drone-ID Route Geofences")]
        [Tooltip("Drone N receives geofences 1 through N. Drone 0 is the baseline.")]
        public bool enableDroneIdRouteGeofences = true;
        [Min(0f)] public float automaticGeofenceTriggerDistanceMeters = 100f;
        [Min(1f)] public float automaticGeofenceDurationSeconds = 3600f;
        [Tooltip("Minimum planned clearance from each active dynamic geofence boundary, in meters.")]
        [Min(0f)] public float dynamicGeofenceClearanceMeters = 30f;

        [System.Serializable]
        public class RouteGeofencePlan
        {
            public string label;
            public Vector3 center;
            public Vector3 size;
            [Min(0f)] public float routeDistanceFromStartMeters;
        }

        // Route positions selected from mission_20261125_143101_835/drone_0.csv.
        // They follow the baseline corridor at approximately 900 m spacing.
        public List<RouteGeofencePlan> automaticRouteGeofencePlans = new List<RouteGeofencePlan>
        {
            new RouteGeofencePlan { label = "Geofence 1", center = new Vector3(15450.8f, 129.9391f, 2272.791f), size = new Vector3(100f, 200f, 100f), routeDistanceFromStartMeters = 700f },
            new RouteGeofencePlan { label = "Geofence 2", center = new Vector3(15440.13f, 119.27f, 3172.664f), size = new Vector3(120f, 220f, 120f), routeDistanceFromStartMeters = 1600f },
            new RouteGeofencePlan { label = "Geofence 3", center = new Vector3(15429.47f, 108.601f, 4072.538f), size = new Vector3(140f, 240f, 140f), routeDistanceFromStartMeters = 2500f },
            new RouteGeofencePlan { label = "Geofence 4", center = new Vector3(15418.8f, 97.9319f, 4972.411f), size = new Vector3(160f, 260f, 160f), routeDistanceFromStartMeters = 3400f }
        };

        [Header("Statistics")]
        public int totalGeofencesActivated = 0;
        public int totalGeofencesDeactivated = 0;
        public int totalPathReplans = 0;
        public int totalGeofenceViolations = 0;
        public float totalViolationTime = 0f;

        // Internal state
        private float lastGeofenceCheckTime = 0f;
        private Bounds defaultPlanningBounds;
        private Bounds routePlanningBounds;
        private bool isInitialized = false;
        private bool hasRoutePlanningBounds = false;

        // Drone tracking
        private Dictionary<int, List<Vector3>> dronePaths = new Dictionary<int, List<Vector3>>();
        private Dictionary<int, List<Vector3>> baselineDronePaths = new Dictionary<int, List<Vector3>>();
        private Dictionary<int, Vector3> dronePositions = new Dictionary<int, Vector3>();
        private Dictionary<int, float> droneViolationTimes = new Dictionary<int, float>();
        private Dictionary<int, List<DynamicGeofence>> manuallyDeployedGeofences =
            new Dictionary<int, List<DynamicGeofence>>();
        private Dictionary<int, int> nextAutomaticGeofenceByDrone = new Dictionary<int, int>();
        private Dictionary<int, float> maxAutomaticRouteProgressByDrone = new Dictionary<int, float>();

        #region Unity Methods

        private void Awake()
        {
            if (Instance != null && Instance != this)
            {
                Destroy(gameObject);
                return;
            }
            Instance = this;
        }

        private void Start()
        {
            // InitializeSystem();
            StartCoroutine(WaitForCorridorThenInit());
        }

        private IEnumerator WaitForCorridorThenInit()
        {
            if (desManager == null) desManager = FindObjectOfType<DESManager>();
            yield return new WaitUntil(() => desManager != null && desManager.IsCorridorReady);
            InitializeSystem();
        }

        private void Update()
        {
            if (!enableDynamicGeofencing || !isInitialized) return;

            if (enableRouteGeofenceHotkey && Input.GetKeyDown(routeGeofenceHotkey))
            {
                DeployGeofenceAheadOfDrone();
            }

            if (enableDroneIdRouteGeofences)
            {
                UpdateAutomaticRouteGeofences();
            }

            float currentTime = Time.time;

            // Periodic geofence updates
            if (currentTime - lastGeofenceCheckTime >= geofenceCheckInterval)
            {
                UpdateGeofenceStates(currentTime);
                CheckDroneViolations();
                lastGeofenceCheckTime = currentTime;
            }

            
        }

        private void OnGUI()
        {
            if (!enableDynamicGeofencing) return;

            GUILayout.BeginArea(new Rect(Screen.width - 320, 10, 310, 250));

            GUILayout.Label("<color=yellow><b>DYNAMIC GEOFENCING SYSTEM</b></color>");
            GUILayout.Label($"<color=white>Status: </color><color=cyan>{(isInitialized ? "ACTIVE" : "INACTIVE")}</color>");
            GUILayout.Label($"<color=white>Active Geofences: </color><color=cyan>{activeGeofences.Count}</color>");
            GUILayout.Label($"<color=white>Scheduled: </color><color=cyan>{scheduledGeofences.Count}</color>");
            GUILayout.Label($"<color=white>Total Activated: </color><color=cyan>{totalGeofencesActivated}</color>");
            GUILayout.Label($"<color=white>Total Replans: </color><color=cyan>{totalPathReplans}</color>");
            GUILayout.Label($"<color=white>Violations: </color><color=cyan>{totalGeofenceViolations}</color>");

            if (activeGeofences.Count > 0)
            {
                GUILayout.Label("<color=yellow>Active Geofences:</color>");
                foreach (var geofence in activeGeofences)
                {
                    GUILayout.Label($"  <color=white>{geofence.Name}</color> <color=orange>({geofence.Type})</color>");
                }
            }

            GUILayout.EndArea();
        }

        private void OnDrawGizmosSelected()
        {
            if (!enableDynamicGeofencing) return;

            // Draw planning bounds
            Gizmos.color = new Color(0, 1, 1, 0.1f);
            Gizmos.DrawWireCube(defaultPlanningBounds.center, defaultPlanningBounds.size);

            // Draw active geofences
            foreach (var geofence in activeGeofences)
            {
                if (geofence != null)
                {
                    Gizmos.color = geofence.IsActive ?
                        new Color(1, 0, 0, 0.3f) :
                        new Color(0.5f, 0.5f, 0.5f, 0.1f);
                    Gizmos.DrawCube(geofence.Bounds.center, geofence.Bounds.size);
                    Gizmos.color = Color.red;
                    Gizmos.DrawWireCube(geofence.Bounds.center, geofence.Bounds.size);
                }
            }
        }

        #endregion

        #region Initialization

        private void InitializeSystem()
        {
            if (!enableDynamicGeofencing)
            {
                Debug.Log("Dynamic geofencing is disabled");
                return;
            }

            // Find required components
            if (desManager == null)
            {
                desManager = FindObjectOfType<DESManager>();
                if (desManager == null)
                {
                    Debug.LogError("GeofenceManager: Could not find DESManager");
                    enableDynamicGeofencing = false;
                    return;
                }
            }

            if (windSystem == null)
            {
                windSystem = FindObjectOfType<WindProfile>();
            }

            // Create D* Lite planner if not assigned
            if (dlitePlanner == null)
            {
                GameObject plannerObj = new GameObject("DLiteDynamicPlanner");
                plannerObj.transform.SetParent(transform);
                dlitePlanner = plannerObj.AddComponent<DLiteDynamicPlanner>();
            }

            // Configure planner
            dlitePlanner.gridResolution = plannerGridResolution;
            dlitePlanner.windSystem = windSystem;
            dlitePlanner.dynamicGeofenceClearanceMeters = dynamicGeofenceClearanceMeters;

            // Set up default planning bounds (adjust based on your scene)
            defaultPlanningBounds = CalculateDefaultBounds();
            dlitePlanner.Initialize(defaultPlanningBounds);

            // Schedule predefined geofences
            foreach (var geofence in predefinedGeofences)
            {
                if (geofence != null)
                {
                    ScheduleGeofence(geofence);
                }
            }

            isInitialized = true;

            // Process geofences that were scheduled before this manager finished initialization.
            UpdateGeofenceStates(Time.time);

            Debug.Log($"GeofenceManager initialized. Planning bounds: {defaultPlanningBounds}, " +
                     $"Predefined geofences: {predefinedGeofences.Count}");

        }


        // In GeofenceManager.cs, add this method anywhere in the class (e.g., after InitializeSystem)

        
        private Bounds CalculateDefaultBounds()
    {
        Bounds bounds = new Bounds(Vector3.zero, new Vector3(1000, 300, 1000));

        Debug.Log($"[BOUNDS DEBUG] desManager={desManager}, corridorStart={(desManager != null ? desManager.corridorStart : null)}, corridorEnd={(desManager != null ? desManager.corridorEnd : null)}");

        if (desManager != null && desManager.corridorStart != null && desManager.corridorEnd != null)
        {
            Vector3 center = (desManager.corridorStart.position + desManager.corridorEnd.position) * 0.5f;
            Vector3 size = new Vector3(
                Mathf.Abs(desManager.corridorEnd.position.x - desManager.corridorStart.position.x) + 2000f,
                1000f,
                Mathf.Abs(desManager.corridorEnd.position.z - desManager.corridorStart.position.z) + 2000f
            );
            bounds = new Bounds(center, size);
            Debug.Log($"[BOUNDS DEBUG] Using corridor-based bounds: center={center}, size={size}");
        }
        else
        {
            Debug.Log($"[BOUNDS DEBUG] Using FALLBACK bounds: center={bounds.center}, size={bounds.size}");
        }

        return bounds;
    }

        #endregion

        #region Geofence Management

        /// <summary>
        /// Schedule a geofence for future activation
        /// </summary>
        public void ScheduleGeofence(DynamicGeofence geofence)
        {
            if (geofence == null) return;

            if (!scheduledGeofences.Contains(geofence))
            {
                scheduledGeofences.Add(geofence);
                geofence.transform.SetParent(transform);

                Debug.Log($"Scheduled geofence: {geofence.Name} for activation at {geofence.ActivationTime:F1}s");
            }
        }

        /// <summary>
        /// Activate a geofence immediately
        /// </summary>
        public void ActivateGeofence(DynamicGeofence geofence)
        {
            if (geofence == null || activeGeofences.Contains(geofence)) return;

            geofence.Activate(Time.time);
            activeGeofences.Add(geofence);

            if (dlitePlanner != null)
            {
                dlitePlanner.AddGeofence(geofence);
            }

            totalGeofencesActivated++;
            Debug.Log($"Activated geofence: {geofence.Name}, Active: {activeGeofences.Count}");

            // Check if any drone paths need replanning
            CheckAllDronePaths();
        }

        /// <summary>
        /// Deactivate a geofence
        /// </summary>
        public void DeactivateGeofence(DynamicGeofence geofence)
        {
            if (geofence == null || !activeGeofences.Contains(geofence)) return;

            geofence.Deactivate(Time.time);
            activeGeofences.Remove(geofence);

            if (dlitePlanner != null)
            {
                dlitePlanner.RemoveGeofence(geofence);
            }

            totalGeofencesDeactivated++;
            Debug.Log($"Deactivated geofence: {geofence.Name}, Active: {activeGeofences.Count}");

            // Check if any drone paths can be optimized
            CheckAllDronePaths();
        }

        
        /// <summary>
        /// Create and activate a temporary geofence
        /// </summary>
        public DynamicGeofence CreateTemporaryGeofence(Vector3 center, Vector3 size,
            GeofenceType type = GeofenceType.TemporaryRestriction,
            float duration = 60f)
        {
            GameObject geofenceObj = new GameObject($"TempGeofence_{System.Guid.NewGuid().ToString().Substring(0, 8)}");
            geofenceObj.transform.SetParent(transform);

            var geofence = geofenceObj.AddComponent<DynamicGeofence>();
            geofence.Initialize(center, size, type);
            geofence.ActivationTime = Time.time;
            geofence.DeactivationTime = Time.time + duration;

            ActivateGeofence(geofence);
            return geofence;
        }

        /// <summary>
        /// Update geofence states based on time
        /// </summary>
        private void UpdateGeofenceStates(float currentTime)
        {
            List<DynamicGeofence> toActivate = new List<DynamicGeofence>();
            List<DynamicGeofence> toDeactivate = new List<DynamicGeofence>();

            // Check scheduled geofences
            foreach (var geofence in scheduledGeofences)
            {
                if (geofence.ShouldBeActive(currentTime) && !geofence.IsActive)
                {
                    toActivate.Add(geofence);
                }
                else if (!geofence.ShouldBeActive(currentTime) && geofence.IsActive)
                {
                    toDeactivate.Add(geofence);
                }
            }

            // Process changes
            foreach (var geofence in toActivate)
            {
                ActivateGeofence(geofence);
            }

            foreach (var geofence in toDeactivate)
            {
                DeactivateGeofence(geofence);
            }
        }

        /// <summary>
        /// Get all geofences affecting a specific area
        /// </summary>
        public List<DynamicGeofence> GetGeofencesInArea(Vector3 position, float radius)
        {
            List<DynamicGeofence> result = new List<DynamicGeofence>();

            foreach (var geofence in activeGeofences)
            {
                if (geofence.DistanceTo(position) <= radius)
                {
                    result.Add(geofence);
                }
            }

            return result;
        }

        /// <summary>
        /// Check if a path segment intersects any active geofence
        /// </summary>
        public bool PathSegmentIntersectsGeofence(Vector3 start, Vector3 end)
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

        #endregion

        #region Drone Integration

        /// <summary>
        /// Register a drone with the geofencing system
        /// </summary>
        public void RegisterDrone(int droneId, List<Vector3> initialPath)
        {
            if (dronePaths.ContainsKey(droneId))
            {
                dronePaths[droneId] = new List<Vector3>(initialPath);
            }
            else
            {
                dronePaths.Add(droneId, new List<Vector3>(initialPath));
                droneViolationTimes.Add(droneId, 0f);
            }

            if (!baselineDronePaths.ContainsKey(droneId))
                baselineDronePaths.Add(droneId, new List<Vector3>(initialPath));


        }

        /// <summary>
        /// Update a drone's current path
        /// </summary>
        public void UpdateDronePath(int droneId, List<Vector3> newPath)
        {
            if (dronePaths.ContainsKey(droneId))
            {
                dronePaths[droneId] = new List<Vector3>(newPath);
            }
        }

        /// <summary>
        /// Receives the physical drone position so keyboard geofences can be
        /// placed only on route segments that lie ahead of the aircraft.
        /// </summary>
        public void UpdateDronePosition(int droneId, Vector3 position)
        {
            dronePositions[droneId] = position;
        }

        /// <summary>
        /// Unregister a drone (when it completes its mission)
        /// </summary>
        public void UnregisterDrone(int droneId)
        {
            dronePaths.Remove(droneId);
            baselineDronePaths.Remove(droneId);
            dronePositions.Remove(droneId);
            droneViolationTimes.Remove(droneId);
            manuallyDeployedGeofences.Remove(droneId);
            nextAutomaticGeofenceByDrone.Remove(droneId);
            maxAutomaticRouteProgressByDrone.Remove(droneId);
        }

        /// <summary>
        /// Check if a drone's current path is valid
        /// </summary>
        public bool IsDronePathValid(int droneId)
        {
            if (!dronePaths.ContainsKey(droneId) || dronePaths[droneId].Count < 2)
                return false;

            var path = dronePaths[droneId];
            for (int i = 0; i < path.Count - 1; i++)
            {
                if (PathSegmentIntersectsGeofence(path[i], path[i + 1]))
                {
                    return false;
                }
            }

            return true;
        }

        /// <summary>
        /// Request path replanning for a drone
        /// </summary>
        public List<Vector3> ReplanDronePath(int droneId, Vector3 currentPosition, Vector3 goal)
        {
            Debug.Log($"Replan requested for Drone {droneId}. Planner assigned={(dlitePlanner != null)}, " +
                      $"enabled={(dlitePlanner != null && dlitePlanner.enabled)}, " +
                      $"active geofences={activeGeofences.Count}.");

            if (dlitePlanner == null || !dlitePlanner.enabled)
            {
                Debug.LogWarning($"Cannot replan for drone {droneId}: D* Lite planner not available");
                return new List<Vector3> { currentPosition, goal };
            }

            dlitePlanner.dynamicGeofenceClearanceMeters = dynamicGeofenceClearanceMeters;

            totalPathReplans++;

            // The original scene-wide bounds create millions of cells. Build one
            // smaller grid around the active flight route, leaving room to detour
            // around a dynamic geofence. Reuse it on retry attempts.
            if (!hasRoutePlanningBounds ||
                !routePlanningBounds.Contains(currentPosition) ||
                !routePlanningBounds.Contains(goal))
            {
                // This route spans many kilometres. A 100 m grid keeps the
                // initial geofence detour search small enough to complete in
                // real time while still blocking the 80–120 m test volume.
                dlitePlanner.gridResolution = Mathf.Max(plannerGridResolution, 100f);
                dlitePlanner.maxPlanTime = Mathf.Max(dlitePlanner.maxPlanTime, 10f);
                dlitePlanner.maxExpansionsPerCycle = Mathf.Max(dlitePlanner.maxExpansionsPerCycle, 250000);

                const float detourMargin = 400f;
                float minX = Mathf.Min(currentPosition.x, goal.x) - detourMargin;
                float maxX = Mathf.Max(currentPosition.x, goal.x) + detourMargin;
                float minZ = Mathf.Min(currentPosition.z, goal.z) - detourMargin;
                float maxZ = Mathf.Max(currentPosition.z, goal.z) + detourMargin;

                Vector3 center = new Vector3(
                    (minX + maxX) * 0.5f,
                    dlitePlanner.planningHeight,
                    (minZ + maxZ) * 0.5f);
                Vector3 size = new Vector3(
                    Mathf.Max(800f, maxX - minX),
                    1000f,
                    Mathf.Max(800f, maxZ - minZ));

                routePlanningBounds = new Bounds(center, size);
                hasRoutePlanningBounds = true;
                dlitePlanner.Initialize(routePlanningBounds);
                Debug.Log($"D* Lite rebuilt a route-sized grid at {dlitePlanner.gridResolution:F0} m resolution " +
                          $"with {dlitePlanner.maxPlanTime:F1}s / {dlitePlanner.maxExpansionsPerCycle} search budget: " +
                          $"{routePlanningBounds}.");
            }

            // Plan new path
            bool success = dlitePlanner.PlanPath(currentPosition, goal);
            Debug.Log($"D* Lite PlanPath result for Drone {droneId}: {success}, " +
                      $"points={dlitePlanner.GetCurrentPath().Count}.");

            if (success)
            {
                var newPath = dlitePlanner.GetCurrentPath();

                // Update drone's path
                UpdateDronePath(droneId, newPath);

                Debug.Log($"Replanned path for drone {droneId}. New path has {newPath.Count} waypoints");
                return newPath;
            }
            else
            {
                Debug.LogWarning($"Failed to replan path for drone {droneId}");
                return new List<Vector3> { currentPosition, goal };
            }
        }

        /// <summary>
        /// Check all registered drone paths for violations
        /// </summary>
        private void CheckAllDronePaths()
        {
            List<int> dronesNeedingReplan = new List<int>();

            foreach (var kvp in dronePaths)
            {
                if (!IsDronePathValid(kvp.Key))
                {
                    dronesNeedingReplan.Add(kvp.Key);
                }
            }

            // In a real implementation, you would trigger replanning for these drones
            // For now, just log
            if (dronesNeedingReplan.Count > 0)
            {
                Debug.Log($"{dronesNeedingReplan.Count} drones need path replanning due to geofence changes");
            }
        }

        /// <summary>
        /// Check for drone violations
        /// </summary>
        private void CheckDroneViolations()
        {
            // This would check actual drone positions against geofences
            // For now, it's a placeholder for the violation checking logic
        }

        /// <summary>
        /// Record a geofence violation by a drone
        /// </summary>
        public void RecordViolation(int droneId, DynamicGeofence geofence)
        {
            totalGeofenceViolations++;

            if (geofence != null)
            {
                geofence.RecordViolation(Time.time);
            }

            if (droneViolationTimes.ContainsKey(droneId))
            {
                droneViolationTimes[droneId] += Time.deltaTime;
                totalViolationTime += Time.deltaTime;
            }

            Debug.LogWarning($"Geofence violation: Drone {droneId} entered {geofence?.Name ?? "unknown geofence"}");
        }

        #endregion

        #region Manual Route Geofence

        /// <summary>
        /// Deploy the next fixed route geofence when each non-baseline drone is
        /// 100 m from its boundary. Drone N receives plans 1 through N.
        /// </summary>
        private void UpdateAutomaticRouteGeofences()
        {
            if (automaticRouteGeofencePlans == null || automaticRouteGeofencePlans.Count == 0)
                return;

            foreach (var entry in dronePositions)
            {
                int droneId = entry.Key;
                if (droneId <= 0 || droneId > automaticRouteGeofencePlans.Count)
                    continue;

                int planIndex;
                if (!nextAutomaticGeofenceByDrone.TryGetValue(droneId, out planIndex))
                    planIndex = 0;
                if (planIndex >= droneId)
                    continue;

                if (!baselineDronePaths.TryGetValue(droneId, out List<Vector3> baselinePath))
                    continue;

                float routeProgress = GetDistanceAlongRoute(baselinePath, entry.Value);
                if (maxAutomaticRouteProgressByDrone.TryGetValue(droneId, out float previousProgress))
                    routeProgress = Mathf.Max(routeProgress, previousProgress);
                maxAutomaticRouteProgressByDrone[droneId] = routeProgress;
                while (planIndex < droneId && planIndex < automaticRouteGeofencePlans.Count)
                {
                    RouteGeofencePlan plan = automaticRouteGeofencePlans[planIndex];
                    float routeTriggerProgress = Mathf.Max(
                        0f,
                        plan.routeDistanceFromStartMeters - plan.size.z * 0.5f -
                        automaticGeofenceTriggerDistanceMeters);
                    if (routeProgress < routeTriggerProgress)
                        break;

                    Vector3 center = plan.center;
                    if (dlitePlanner != null)
                        center.y = dlitePlanner.planningHeight;

                    DynamicGeofence geofence = CreateTemporaryGeofence(
                        center, plan.size, GeofenceType.TemporaryRestriction,
                        automaticGeofenceDurationSeconds);
                    geofence.Name = plan.label + " (Drone " + droneId + ")";
                    planIndex++;
                    nextAutomaticGeofenceByDrone[droneId] = planIndex;
                    Debug.Log("Automatic route geofence " + plan.label + " deployed for Drone " +
                        droneId + " at " + center + " after original-route progress " +
                        routeProgress.ToString("F1") + " m (trigger " +
                        routeTriggerProgress.ToString("F1") + " m).");
                }
            }
        }

        private float GetDistanceAlongRoute(List<Vector3> path, Vector3 position)
        {
            if (path == null || path.Count < 2)
                return 0f;

            float distanceBeforeSegment = 0f;
            float bestDistanceSquared = float.MaxValue;
            float bestRouteDistance = 0f;
            for (int i = 0; i < path.Count - 1; i++)
            {
                Vector3 segment = path[i + 1] - path[i];
                float segmentLength = segment.magnitude;
                float t = segmentLength > 0.001f
                    ? Mathf.Clamp01(Vector3.Dot(position - path[i], segment) / segment.sqrMagnitude)
                    : 0f;
                Vector3 closestPoint = path[i] + segment * t;
                float distanceSquared = (position - closestPoint).sqrMagnitude;
                if (distanceSquared < bestDistanceSquared)
                {
                    bestDistanceSquared = distanceSquared;
                    bestRouteDistance = distanceBeforeSegment + segmentLength * t;
                }
                distanceBeforeSegment += segmentLength;
            }

            return bestRouteDistance;
        }

        /// <summary>
        /// Creates one temporary geofence a configured distance ahead of the
        /// active drone along its current planned route.
        /// </summary>
        public void DeployGeofenceAheadOfDrone()
        {
            if (!isInitialized)
            {
                Debug.LogWarning("G-key geofence ignored: GeofenceManager is not initialized yet.");
                return;
            }

            foreach (var entry in dronePaths)
            {
                if (entry.Value == null || entry.Value.Count < 2)
                    continue;

                if (!dronePositions.TryGetValue(entry.Key, out Vector3 dronePosition))
                {
                    continue;
                }

                float horizontalHalfDiagonal = Mathf.Sqrt(
                    manualGeofenceSize.x * manualGeofenceSize.x +
                    manualGeofenceSize.z * manualGeofenceSize.z) * 0.5f;
                int activeManualGeofenceCount = 0;
                if (manuallyDeployedGeofences.TryGetValue(entry.Key, out List<DynamicGeofence> previousGeofences))
                {
                    for (int i = previousGeofences.Count - 1; i >= 0; i--)
                    {
                        if (previousGeofences[i] == null || !previousGeofences[i].IsActive)
                        {
                            previousGeofences.RemoveAt(i);
                        }
                        else
                        {
                            activeManualGeofenceCount++;
                        }
                    }
                }

                float distanceToGeofenceCenter =
                    manualGeofenceDistanceAheadMeters +
                    horizontalHalfDiagonal +
                    activeManualGeofenceCount * (horizontalHalfDiagonal * 2f + manualGeofenceSpacingMeters);

                Vector3 geofenceCenter;
                if (!TryGetPointAlongRoute(
                    entry.Value,
                    dronePosition,
                    distanceToGeofenceCenter,
                    out geofenceCenter))
                {
                    Debug.LogWarning(
                        "G-key geofence ignored for Drone " + entry.Key +
                        ": the route does not have " + distanceToGeofenceCenter +
                        " meters remaining ahead.");
                    return;
                }

                if (dlitePlanner != null)
                {
                    geofenceCenter.y = dlitePlanner.planningHeight;
                }

                DynamicGeofence geofence = CreateTemporaryGeofence(
                    geofenceCenter,
                    manualGeofenceSize,
                    GeofenceType.TemporaryRestriction,
                    manualGeofenceDurationSeconds);

                if (previousGeofences == null)
                {
                    previousGeofences = new List<DynamicGeofence>();
                    manuallyDeployedGeofences[entry.Key] = previousGeofences;
                }

                previousGeofences.Add(geofence);

                Debug.Log(
                    "G pressed: activated geofence " + geofence.Name +
                    " for Drone " + entry.Key + ". Its near edge is " +
                    manualGeofenceDistanceAheadMeters + " meters ahead along the route. " +
                    "This is manual geofence " + (activeManualGeofenceCount + 1) + ".");
                return;
            }

            Debug.LogWarning("G-key geofence ignored: no active drone with a registered position and route was found.");
        }

        private bool TryGetPointAlongRoute(
            List<Vector3> path,
            Vector3 dronePosition,
            float distanceAheadMeters,
            out Vector3 pointAhead)
        {
            pointAhead = Vector3.zero;
            if (path == null || path.Count < 2)
            {
                return false;
            }

            int closestSegment = -1;
            float closestSegmentParameter = 0f;
            float closestDistanceSqr = float.MaxValue;

            for (int i = 0; i < path.Count - 1; i++)
            {
                Vector3 segment = path[i + 1] - path[i];
                float segmentLengthSqr = segment.sqrMagnitude;
                float segmentParameter = 0f;
                if (segmentLengthSqr > 0.001f)
                {
                    segmentParameter = Mathf.Clamp01(
                        Vector3.Dot(dronePosition - path[i], segment) / segmentLengthSqr);
                }
                Vector3 closestPoint = path[i] + segment * segmentParameter;
                float distanceSqr = (dronePosition - closestPoint).sqrMagnitude;

                if (distanceSqr < closestDistanceSqr)
                {
                    closestDistanceSqr = distanceSqr;
                    closestSegment = i;
                    closestSegmentParameter = segmentParameter;
                }
            }

            if (closestSegment < 0)
            {
                return false;
            }

            float distanceAlongRoute = 0f;
            for (int i = 0; i < closestSegment; i++)
            {
                distanceAlongRoute += Vector3.Distance(path[i], path[i + 1]);
            }

            float closestSegmentLength = Vector3.Distance(path[closestSegment], path[closestSegment + 1]);
            distanceAlongRoute += closestSegmentLength * closestSegmentParameter;
            float targetDistanceAlongRoute = distanceAlongRoute + Mathf.Max(0f, distanceAheadMeters);

            float traversedDistance = 0f;
            for (int i = 0; i < path.Count - 1; i++)
            {
                float segmentLength = Vector3.Distance(path[i], path[i + 1]);
                if (targetDistanceAlongRoute <= traversedDistance + segmentLength)
                {
                    float distanceOnSegment = targetDistanceAlongRoute - traversedDistance;
                    float interpolation = 0f;
                    if (segmentLength > 0.001f)
                    {
                        interpolation = Mathf.Clamp01(distanceOnSegment / segmentLength);
                    }
                    pointAhead = Vector3.Lerp(path[i], path[i + 1], interpolation);
                    return true;
                }

                traversedDistance += segmentLength;
            }

            return false;
        }

        #endregion

        #region Utility Methods

        /// <summary>
        /// Get system statistics
        /// </summary>
        public SystemStats GetStatistics()
        {
            return new SystemStats
            {
                isEnabled = enableDynamicGeofencing,
                isInitialized = isInitialized,
                activeGeofences = activeGeofences.Count,
                scheduledGeofences = scheduledGeofences.Count,
                totalActivated = totalGeofencesActivated,
                totalDeactivated = totalGeofencesDeactivated,
                totalReplans = totalPathReplans,
                totalViolations = totalGeofenceViolations,
                totalViolationTime = totalViolationTime,
                registeredDrones = dronePaths.Count
            };
        }

        /// <summary>
        /// Save geofence data to CSV
        /// </summary>
        public void SaveGeofenceData(string filePath)
        {
            // Implementation would save to CSV file
            // Similar to your existing DES logging system
            Debug.Log($"Geofence data save requested to: {filePath}");
        }

        /// <summary>
        /// Load geofence data from CSV
        /// </summary>
        public void LoadGeofenceData(string filePath)
        {
            // Implementation would load from CSV file
            Debug.Log($"Geofence data load requested from: {filePath}");
        }

        #endregion

        #region Data Structures

        /// <summary>
        /// System statistics
        /// </summary>
        public struct SystemStats
        {
            public bool isEnabled;
            public bool isInitialized;
            public int activeGeofences;
            public int scheduledGeofences;
            public int totalActivated;
            public int totalDeactivated;
            public int totalReplans;
            public int totalViolations;
            public float totalViolationTime;
            public int registeredDrones;

            public override string ToString()
            {
                return $"Geofence System: {(isEnabled ? "Enabled" : "Disabled")}, " +
                       $"Active: {activeGeofences}, Scheduled: {scheduledGeofences}, " +
                       $"Activated: {totalActivated}, Deactivated: {totalDeactivated}, " +
                       $"Replans: {totalReplans}, Violations: {totalViolations}, " +
                       $"Violation Time: {totalViolationTime:F1}s, Drones: {registeredDrones}";
            }
        }

        #endregion
    }
}
