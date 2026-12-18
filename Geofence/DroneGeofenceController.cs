using System.Collections.Generic;
using UnityEngine;

namespace UAM.DynamicGeofencing
{
    /// <summary>
    /// Adds dynamic geofencing capabilities to existing drone controllers
    /// Can be added to DroneController or DESDroneController
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public class DroneGeofenceController : MonoBehaviour
    {
        [Header("Geofencing Configuration")]
        public bool enableGeofenceAvoidance = true;
        public float geofenceCheckInterval = 0.5f;
        public float lookaheadDistance = 20f;
        public float replanningThreshold = 5f;
        public float avoidanceForce = 10f;
        public float maxAvoidanceSpeed = 5f;

        [Header("Visual Feedback")]
        public bool showWarnings = true;
        public Color warningColor = Color.yellow;
        public Color violationColor = Color.red;
        public GameObject warningIndicatorPrefab;
        public float warningDisplayDuration = 2f;

        [Header("Integration")]
        public GeofenceManager geofenceManager;
        public DLiteDynamicPlanner pathPlanner;

        // Component references
        private Rigidbody droneRigidbody;
        private DroneEntity droneEntity;
        private DESDroneController desController;
        private DroneController baseController;

        // Path management
        private List<Vector3> currentPath = new List<Vector3>();
        private Vector3 currentTarget;
        private int currentPathIndex = 0;
        private bool hasValidPath = false;
        private bool isReplanning = false;

        // Geofence monitoring
        private float lastGeofenceCheckTime = 0f;
        private DynamicGeofence currentViolation = null;
        private float violationStartTime = 0f;
        private bool isInViolation = false;
        private Vector3 avoidanceDirection = Vector3.zero;

        // Statistics
        public int GeofenceViolations { get; private set; }
        public float TotalViolationTime { get; private set; }
        public int PathReplans { get; private set; }
        public float TotalReplanningDelay { get; private set; }

        // Visual feedback
        private GameObject warningIndicator;
        private float warningDisplayTime = 0f;

        #region Unity Methods

        private void Awake()
        {
            droneRigidbody = GetComponent<Rigidbody>();

            // Try to get drone entity from different controller types
            desController = GetComponent<DESDroneController>();
            baseController = GetComponent<DroneController>();

            if (desController != null)
            {
                droneEntity = desController.DroneData;
            }
            else if (baseController != null)
            {
                // Try to get drone ID from base controller if possible
                // This depends on your DroneController implementation
            }
        }

        private void Start()
        {
            // Find managers if not assigned
            if (geofenceManager == null)
            {
                geofenceManager = GeofenceManager.Instance;
                if (geofenceManager == null)
                {
                    geofenceManager = FindObjectOfType<GeofenceManager>();
                }
            }

            if (pathPlanner == null && geofenceManager != null)
            {
                pathPlanner = geofenceManager.dlitePlanner;
            }

            if (geofenceManager == null)
            {
                Debug.LogWarning($"{gameObject.name}: No GeofenceManager found. Geofence avoidance disabled.");
                enableGeofenceAvoidance = false;
                return;
            }

            // Create warning indicator
            if (showWarnings && warningIndicatorPrefab != null)
            {
                warningIndicator = Instantiate(warningIndicatorPrefab, transform);
                warningIndicator.SetActive(false);
            }

            Debug.Log($"{gameObject.name}: Geofence controller initialized. Drone ID: {(droneEntity != null ? droneEntity.Id.ToString() : "unknown")}");
        }

        private void Update()
        {
            if (!enableGeofenceAvoidance || geofenceManager == null) return;

            // Update current target from controller
            UpdateCurrentTarget();

            // Periodic geofence checks
            if (Time.time - lastGeofenceCheckTime >= geofenceCheckInterval)
            {
                CheckGeofenceViolations();
                CheckPathValidity();
                lastGeofenceCheckTime = Time.time;
            }

            // Handle violation state
            if (isInViolation)
            {
                HandleViolation();
            }

            // Update visual feedback
            UpdateWarningIndicator();
        }

        private void FixedUpdate()
        {
            if (!enableGeofenceAvoidance) return;

            // Apply avoidance forces if needed
            if (isInViolation && currentViolation != null)
            {
                ApplyAvoidanceForces();
            }
        }

        private void OnDestroy()
        {
            if (warningIndicator != null)
            {
                Destroy(warningIndicator);
            }

            // Unregister from geofence manager
            if (geofenceManager != null && droneEntity != null)
            {
                geofenceManager.UnregisterDrone(droneEntity.Id);
            }
        }

        #endregion

        #region Path Management

        /// <summary>
        /// Initialize with a path
        /// </summary>
        public void InitializeWithPath(List<Vector3> path)
        {
            if (path == null || path.Count == 0)
            {
                Debug.LogError($"{gameObject.name}: Cannot initialize with empty path");
                return;
            }

            currentPath = new List<Vector3>(path);
            currentPathIndex = 0;
            currentTarget = currentPath[0];
            hasValidPath = true;

            // Register with geofence manager
            if (geofenceManager != null && droneEntity != null)
            {
                geofenceManager.RegisterDrone(droneEntity.Id, currentPath);
            }

            Debug.Log($"{gameObject.name}: Initialized with {path.Count} waypoint path");
        }

        /// <summary>
        /// Initialize with corridor (for DES integration)
        /// </summary>
        public void InitializeWithCorridor(CorridorSegment corridor)
        {
            if (corridor == null)
            {
                Debug.LogError($"{gameObject.name}: Cannot initialize with null corridor");
                return;
            }

            // Build path from corridor waypoints
            currentPath.Clear();

            // Start point
            if (corridor.StartPoint != null)
            {
                currentPath.Add(corridor.StartPoint.position);
            }

            // Waypoints
            if (corridor.WayPoints != null)
            {
                foreach (var waypoint in corridor.WayPoints)
                {
                    if (waypoint != null)
                    {
                        currentPath.Add(waypoint.position);
                    }
                }
            }

            // End point
            if (corridor.EndPoint != null)
            {
                currentPath.Add(corridor.EndPoint.position);
            }

            if (currentPath.Count > 0)
            {
                currentPathIndex = 0;
                currentTarget = currentPath[0];
                hasValidPath = true;

                // Register with geofence manager
                if (geofenceManager != null && droneEntity != null)
                {
                    geofenceManager.RegisterDrone(droneEntity.Id, currentPath);
                }

                Debug.Log($"{gameObject.name}: Initialized with corridor path ({currentPath.Count} waypoints)");
            }
            else
            {
                Debug.LogError($"{gameObject.name}: Failed to build path from corridor");
            }
        }

        private void UpdateCurrentTarget()
        {
            if (!hasValidPath || currentPath.Count == 0 || currentPathIndex >= currentPath.Count)
                return;

            // Get current target from whichever controller is active
            if (desController != null)
            {
                // DESDroneController uses TargetPosition property
                currentTarget = desController.TargetPosition;
            }
            else if (baseController != null)
            {
                // Base DroneController might use different targeting
                // This would need to be adapted based on your implementation
                currentTarget = transform.position + transform.forward * 10f;
            }

            // Check if we've reached the current waypoint
            float distanceToTarget = Vector3.Distance(transform.position, currentTarget);
            if (distanceToTarget < replanningThreshold && currentPathIndex < currentPath.Count - 1)
            {
                currentPathIndex++;
                if (currentPathIndex < currentPath.Count)
                {
                    currentTarget = currentPath[currentPathIndex];
                    Debug.Log($"{gameObject.name}: Moving to waypoint {currentPathIndex}/{currentPath.Count}");
                }
            }
        }

        #endregion

        #region Geofence Monitoring

        private void CheckGeofenceViolations()
        {
            if (geofenceManager == null) return;

            Vector3 currentPosition = transform.position;

            // Check against all active geofences
            foreach (var geofence in geofenceManager.activeGeofences)
            {
                if (geofence.Contains(currentPosition))
                {
                    // Entering a geofence
                    if (!isInViolation || currentViolation != geofence)
                    {
                        EnterGeofenceViolation(geofence);
                    }
                    return;
                }
            }

            // Exiting a geofence
            if (isInViolation)
            {
                ExitGeofenceViolation();
            }
        }

        private void CheckPathValidity()
        {
            if (!hasValidPath || isReplanning || geofenceManager == null) return;

            // Check upcoming path segments
            int segmentsToCheck = Mathf.Min(3, currentPath.Count - currentPathIndex - 1);

            for (int i = 0; i < segmentsToCheck; i++)
            {
                int startIdx = currentPathIndex + i;
                int endIdx = startIdx + 1;

                if (endIdx < currentPath.Count)
                {
                    if (geofenceManager.PathSegmentIntersectsGeofence(
                        currentPath[startIdx], currentPath[endIdx]))
                    {
                        // Path will intersect a geofence
                        Debug.LogWarning($"{gameObject.name}: Upcoming path intersects geofence");

                        if (!isReplanning)
                        {
                            RequestPathReplanning();
                        }
                        return;
                    }
                }
            }

            // Check current trajectory
            if (geofenceManager.PathSegmentIntersectsGeofence(transform.position, currentTarget))
            {
                Debug.LogWarning($"{gameObject.name}: Current trajectory intersects geofence");

                if (!isReplanning)
                {
                    RequestPathReplanning();
                }
            }
        }

        private void EnterGeofenceViolation(DynamicGeofence geofence)
        {
            isInViolation = true;
            currentViolation = geofence;
            violationStartTime = Time.time;
            GeofenceViolations++;

            // Calculate avoidance direction (away from geofence center)
            Vector3 toCenter = geofence.Bounds.center - transform.position;
            avoidanceDirection = -toCenter.normalized;

            // Record violation
            geofence.RecordViolation(Time.time);

            // Notify geofence manager
            if (geofenceManager != null && droneEntity != null)
            {
                geofenceManager.RecordViolation(droneEntity.Id, geofence);
            }

            // Show warning
            ShowWarning($"ENTERED GEOFENCE: {geofence.Name}", violationColor);

            Debug.LogWarning($"{gameObject.name}: Entered geofence {geofence.Name} ({geofence.Type})");

            // Emergency stop
            ApplyEmergencyStop();
        }

        private void ExitGeofenceViolation()
        {
            if (currentViolation != null)
            {
                float violationDuration = Time.time - violationStartTime;
                TotalViolationTime += violationDuration;

                Debug.Log($"{gameObject.name}: Exited geofence {currentViolation.Name} after {violationDuration:F1}s");
            }

            isInViolation = false;
            currentViolation = null;
            avoidanceDirection = Vector3.zero;

            // Clear warning
            HideWarning();
        }

        private void HandleViolation()
        {
            if (!isInViolation) return;

            // Update violation time
            TotalViolationTime += Time.deltaTime;

            // Check if we've exited the geofence
            if (currentViolation != null && !currentViolation.Contains(transform.position))
            {
                ExitGeofenceViolation();
                return;
            }

            // If still in violation, try to replan
            if (!isReplanning && Time.time - violationStartTime > 2f)
            {
                RequestPathReplanning();
            }
        }

        private void ApplyEmergencyStop()
        {
            if (droneRigidbody != null)
            {
                // Apply braking force
                Vector3 brakingForce = -droneRigidbody.linearVelocity * droneRigidbody.mass * 0.5f;
                droneRigidbody.AddForce(brakingForce, ForceMode.Impulse);
            }
        }

        private void ApplyAvoidanceForces()
        {
            if (!isInViolation || currentViolation == null || droneRigidbody == null)
                return;

            // Apply force away from geofence center
            float distanceToCenter = Vector3.Distance(transform.position, currentViolation.Bounds.center);
            float geofenceRadius = currentViolation.Bounds.extents.magnitude;
            float normalizedDistance = Mathf.Clamp01(distanceToCenter / geofenceRadius);

            // Stronger force when closer to center
            float forceMultiplier = 1f - normalizedDistance;
            float severityMultiplier = (float)currentViolation.Severity * 0.2f;

            Vector3 force = avoidanceDirection * avoidanceForce * forceMultiplier * severityMultiplier;
            droneRigidbody.AddForce(force, ForceMode.Acceleration);

            // Limit speed during avoidance
            if (droneRigidbody.linearVelocity.magnitude > maxAvoidanceSpeed)
            {
                droneRigidbody.linearVelocity = droneRigidbody.linearVelocity.normalized * maxAvoidanceSpeed;
            }
        }

        #endregion

        #region Path Replanning

        private void RequestPathReplanning()
        {
            if (isReplanning || pathPlanner == null || !hasValidPath)
                return;

            isReplanning = true;
            PathReplans++;

            Vector3 startPosition = transform.position;
            Vector3 goalPosition = currentPath.Count > 0 ? currentPath[currentPath.Count - 1] : transform.position;

            Debug.Log($"{gameObject.name}: Requesting path replanning from {startPosition} to {goalPosition}");

            // Use D* Lite to replan
            bool success = pathPlanner.PlanPath(startPosition, goalPosition);

            if (success)
            {
                List<Vector3> newPath = pathPlanner.GetCurrentPath();

                if (newPath.Count > 1)
                {
                    // Update current path
                    currentPath = newPath;
                    currentPathIndex = 0;
                    currentTarget = currentPath[0];
                    hasValidPath = true;

                    // Update geofence manager
                    if (geofenceManager != null && droneEntity != null)
                    {
                        geofenceManager.UpdateDronePath(droneEntity.Id, newPath);
                    }

                    Debug.Log($"{gameObject.name}: Path replanned successfully. New path: {newPath.Count} waypoints");
                    ShowWarning("PATH REPLANNED", warningColor);
                }
                else
                {
                    Debug.LogWarning($"{gameObject.name}: Replanning failed - no valid path found");
                    ShowWarning("NO VALID PATH", violationColor);
                }
            }
            else
            {
                Debug.LogWarning($"{gameObject.name}: Replanning failed - planner error");
                ShowWarning("REPLANNING FAILED", violationColor);
            }

            isReplanning = false;
            TotalReplanningDelay += Time.time - violationStartTime;
        }

        /// <summary>
        /// External trigger for replanning (e.g., from GeofenceManager)
        /// </summary>
        public void TriggerReplanning()
        {
            if (!isReplanning)
            {
                RequestPathReplanning();
            }
        }

        /// <summary>
        /// Check if the drone can proceed to a target safely
        /// </summary>
        public bool CanProceedTo(Vector3 target)
        {
            if (geofenceManager == null) return true;

            return !geofenceManager.PathSegmentIntersectsGeofence(transform.position, target);
        }

        #endregion

        #region Visual Feedback

        private void ShowWarning(string message, Color color)
        {
            if (!showWarnings) return;

            warningDisplayTime = Time.time;

            if (warningIndicator != null)
            {
                warningIndicator.SetActive(true);

                // Update indicator appearance
                Renderer renderer = warningIndicator.GetComponent<Renderer>();
                if (renderer != null)
                {
                    renderer.material.color = color;
                }

                // Add text if available
                TextMesh textMesh = warningIndicator.GetComponentInChildren<TextMesh>();
                if (textMesh != null)
                {
                    textMesh.text = message;
                    textMesh.color = color;
                }
            }

            // Also show in console
            Debug.Log($"<color=#{ColorUtility.ToHtmlStringRGB(color)}>{gameObject.name}: {message}</color>");
        }

        private void HideWarning()
        {
            if (warningIndicator != null)
            {
                warningIndicator.SetActive(false);
            }
        }

        private void UpdateWarningIndicator()
        {
            if (!showWarnings || warningIndicator == null) return;

            if (warningIndicator.activeSelf && Time.time - warningDisplayTime > warningDisplayDuration)
            {
                HideWarning();
            }

            // Update indicator position
            if (warningIndicator.activeSelf)
            {
                warningIndicator.transform.position = transform.position + Vector3.up * 3f;
            }
        }

        private void OnDrawGizmosSelected()
        {
            if (!enableGeofenceAvoidance) return;

            // Draw current path
            if (currentPath.Count > 1)
            {
                Gizmos.color = hasValidPath ? Color.green : Color.red;
                for (int i = 0; i < currentPath.Count - 1; i++)
                {
                    Gizmos.DrawLine(currentPath[i], currentPath[i + 1]);
                }

                // Draw waypoints
                Gizmos.color = Color.cyan;
                foreach (var point in currentPath)
                {
                    Gizmos.DrawSphere(point, 0.5f);
                }

                // Draw current target
                Gizmos.color = Color.yellow;
                Gizmos.DrawWireSphere(currentTarget, 1f);
                Gizmos.DrawLine(transform.position, currentTarget);
            }

            // Draw violation state
            if (isInViolation)
            {
                Gizmos.color = new Color(1, 0, 0, 0.3f);
                Gizmos.DrawSphere(transform.position, 2f);

                // Draw avoidance direction
                if (avoidanceDirection != Vector3.zero)
                {
                    Gizmos.color = Color.red;
                    Gizmos.DrawRay(transform.position, avoidanceDirection * 5f);
                }
            }
        }

        #endregion

        #region Public API

        /// <summary>
        /// Get current path
        /// </summary>
        public List<Vector3> GetCurrentPath()
        {
            return new List<Vector3>(currentPath);
        }

        /// <summary>
        /// Get current target
        /// </summary>
        public Vector3 GetCurrentTarget()
        {
            return currentTarget;
        }

        /// <summary>
        /// Get geofencing statistics
        /// </summary>
        public DroneGeofenceStats GetStatistics()
        {
            return new DroneGeofenceStats
            {
                droneId = droneEntity != null ? droneEntity.Id : -1,
                violations = GeofenceViolations,
                violationTime = TotalViolationTime,
                pathReplans = PathReplans,
                replanningDelay = TotalReplanningDelay,
                isInViolation = isInViolation,
                currentGeofence = currentViolation != null ? currentViolation.Name : "None",
                hasValidPath = hasValidPath,
                pathLength = currentPath.Count
            };
        }

        /// <summary>
        /// Check if drone is currently violating a geofence
        /// </summary>
        public bool IsViolatingGeofence()
        {
            return isInViolation;
        }

        /// <summary>
        /// Get the geofence currently being violated
        /// </summary>
        public DynamicGeofence GetCurrentViolation()
        {
            return currentViolation;
        }

        /// <summary>
        /// Get recommended avoidance direction
        /// </summary>
        public Vector3 GetAvoidanceDirection()
        {
            return avoidanceDirection;
        }

        #endregion

        #region Data Structures

        /// <summary>
        /// Drone geofencing statistics
        /// </summary>
        public struct DroneGeofenceStats
        {
            public int droneId;
            public int violations;
            public float violationTime;
            public int pathReplans;
            public float replanningDelay;
            public bool isInViolation;
            public string currentGeofence;
            public bool hasValidPath;
            public int pathLength;

            public override string ToString()
            {
                return $"Drone {droneId}: Violations: {violations} ({violationTime:F1}s), " +
                       $"Replans: {pathReplans} ({replanningDelay:F1}s delay), " +
                       $"In violation: {isInViolation} ({currentGeofence}), " +
                       $"Path: {pathLength} pts, Valid: {hasValidPath}";
            }
        }

        #endregion
    }
}