using UnityEngine;
using System;
using UnityEngine.Events;

namespace UAM.DynamicGeofencing
{
    /// <summary>
    /// Types of dynamic geofences for UAM operations
    /// </summary>
    public enum GeofenceType
    {
        TemporaryRestriction,      // Short-term no-fly zone
        EmergencyRestriction,      // Immediate danger area
        WeatherAvoidance,          // Storm, high winds, etc.
        InfrastructureWork,        // Construction, maintenance
        SpecialEvent,              // Sports, concerts, etc.
        SecurityZone,              // VIP movement, sensitive areas
        TrafficManagement,         // Air traffic flow restriction
        EnvironmentalProtection,   // Wildlife, noise restrictions
        CommunicationBlackout      // GPS/communication issues
    }

    /// <summary>
    /// Severity levels for geofence violations
    /// </summary>
    public enum GeofenceSeverity
    {
        Advisory = 1,      // Warning only, flight permitted
        Caution = 2,       // Increased risk, avoid if possible
        Restriction = 3,   // Flight restrictions apply
        Prohibition = 4,   // No flight permitted
        Emergency = 5      // Immediate danger, avoid at all costs
    }

    /// <summary>
    /// Dynamic geofence that can appear, change, or disappear during simulation
    /// </summary>
    [System.Serializable]
    public class DynamicGeofence : MonoBehaviour
    {
        [Header("Identification")]
        public string Name = "Dynamic Geofence";
        public string ID;
        public GeofenceType Type = GeofenceType.TemporaryRestriction;

        [Header("Geometry")]
        public Bounds Bounds;
        public float BaseHeight = 150f;
        public float Padding = 10f;

        [Header("Timing")]
        public float ActivationTime = 20f;
        public float DeactivationTime = 90f;
        public bool IsActive = false;

        [Header("Severity & Effects")]
        public GeofenceSeverity Severity = GeofenceSeverity.Restriction;
        [Range(0f, 1f)] public float SeverityMultiplier = 1.0f;
        public float PathPenaltyMultiplier = 1000f;

        [Header("Visualization")]
        public Color ActiveColor = new Color(1f, 0f, 0f, 0.3f);
        public Color InactiveColor = new Color(0.5f, 0.5f, 0.5f, 0.2f);
        public bool ShowInEditor = true;

        [Header("Events")]
        public UnityEvent OnActivated;
        public UnityEvent OnDeactivated;
        public UnityEvent OnBoundsChanged;

        // Internal state
        private MeshRenderer visualRenderer;
        private GameObject visualObject;

        // Statistics
        [HideInInspector] public int DronesViolated = 0;
        [HideInInspector] public float TotalViolationTime = 0f;
        [HideInInspector] public float LastViolationTime = 0f;

        #region Unity Methods

        private void Awake()
        {
            if (string.IsNullOrEmpty(ID))
            {
                ID = "GEO_" + Guid.NewGuid().ToString().Substring(0, 8);
            }
        }

        private void Start()
        {
            CreateVisualization();
            
            
            // Initialize with proper bounds if not set
            if (Bounds.size == Vector3.zero)
            {
                // Set default size if bounds are zero
                Vector3 defaultSize = new Vector3(80f, 80f, 80f);
                Bounds = new Bounds(transform.position, defaultSize);
                Debug.LogWarning($"Geofence {Name} had zero bounds, set to default size: {defaultSize}");
            }
            
            UpdateVisualization();

            // Auto-activate if start time is 0 or in the past
            if (ActivationTime <= 0 && !IsActive)
            {
                Activate(0);
            }
            
            // Register with GeofenceManager
            if (GeofenceManager.Instance != null)
            {
                GeofenceManager.Instance.ScheduleGeofence(this);
                Debug.Log($"Geofence {Name} registered with GeofenceManager");
            }else
            {
                Debug.LogWarning($"Geofence {Name}: GeofenceManager not found!");
            }
        }

        private void Update()
        {
            // Update visualization if needed
            UpdateVisualization();
        }

        private void OnDestroy()
        {
            if (visualObject != null)
            {
                Destroy(visualObject);
            }
        }

        private void OnDrawGizmos()
        {
            if (!ShowInEditor) return;

            Gizmos.color = IsActive ? ActiveColor : InactiveColor;
            Gizmos.DrawWireCube(Bounds.center, Bounds.size);

            // Draw a semi-transparent fill
            Color fillColor = IsActive ? ActiveColor : InactiveColor;
            fillColor.a *= 0.3f;
            Gizmos.color = fillColor;
            Gizmos.DrawCube(Bounds.center, Bounds.size);
        }

        #endregion

        #region Public API

        /// <summary>
        /// Initialize geofence with bounds
        /// </summary>
        public void Initialize(Vector3 center, Vector3 size, GeofenceType type = GeofenceType.TemporaryRestriction)
        {
            Bounds = new Bounds(center, size);
            Type = type;
            UpdateVisualization();
        }

        /// <summary>
        /// Activate the geofence
        /// </summary>
        public void Activate(float simulationTime)
        {
            if (!IsActive)
            {
                IsActive = true;
                ActivationTime = simulationTime;
                UpdateVisualization();

                Debug.Log($"Geofence activated: {Name} ({ID}) at time {simulationTime:F1}s");
                OnActivated?.Invoke();
            }
        }

        /// <summary>
        /// Deactivate the geofence
        /// </summary>
        public void Deactivate(float simulationTime)
        {
            if (IsActive)
            {
                IsActive = false;
                DeactivationTime = simulationTime;
                UpdateVisualization();

                Debug.Log($"Geofence deactivated: {Name} ({ID}) at time {simulationTime:F1}s");
                OnDeactivated?.Invoke();
            }
        }

        /// <summary>
        /// Update bounds (for moving or resizing geofences)
        /// </summary>
        public void UpdateBounds(Vector3 newCenter, Vector3 newSize)
        {
            Bounds.center = newCenter;
            Bounds.size = newSize;
            UpdateVisualization();

            OnBoundsChanged?.Invoke();
            Debug.Log($"Geofence bounds updated: {Name}, Center: {newCenter}, Size: {newSize}");
        }

        /// <summary>
        /// Check if a point is inside the geofence
        /// </summary>
        public bool Contains(Vector3 point, float clearanceMeters = 0f)
        {
            return GetBoundsWithClearance(clearanceMeters).Contains(point);
        }

        /// <summary>
        /// Check if a line segment intersects the geofence
        /// </summary>
        public bool IntersectsLine(Vector3 start, Vector3 end, float clearanceMeters = 0f)
        {
            Vector3 dir = end - start;
            float length = dir.magnitude;
            if (length < 0.001f) return Contains(start, clearanceMeters);

            Ray ray = new Ray(start, dir.normalized);
            Bounds clearanceBounds = GetBoundsWithClearance(clearanceMeters);
            return clearanceBounds.IntersectRay(ray, out float distance) && distance <= length;
        }

        /// <summary>
        /// Calculate the shortest distance from a point to the geofence
        /// </summary>
        public float DistanceTo(Vector3 point, float clearanceMeters = 0f)
        {
            return Mathf.Sqrt(GetBoundsWithClearance(clearanceMeters).SqrDistance(point));
        }

        private Bounds GetBoundsWithClearance(float clearanceMeters)
        {
            Bounds bounds = Bounds;
            float clearance = Mathf.Max(0f, clearanceMeters);
            if (clearance > 0f)
                bounds.Expand(Vector3.one * (clearance * 2f));
            return bounds;
        }

        /// <summary>
        /// Record a drone violation
        /// </summary>
        public void RecordViolation(float simulationTime)
        {
            DronesViolated++;
            LastViolationTime = simulationTime;
            Debug.Log($"Geofence violation: {Name}, Time: {simulationTime:F1}s");
        }

        /// <summary>
        /// Get activation status based on simulation time
        /// </summary>
        public bool ShouldBeActive(float simulationTime)
        {
            if (DeactivationTime <= 0) return true; // Indefinite
            return simulationTime >= ActivationTime && simulationTime <= DeactivationTime;
        }

        /// <summary>
        /// Get time until activation/deactivation
        /// </summary>
        public float GetTimeUntilNextChange(float simulationTime)
        {
            if (!IsActive && simulationTime < ActivationTime)
            {
                return ActivationTime - simulationTime;
            }
            else if (IsActive && DeactivationTime > 0 && simulationTime < DeactivationTime)
            {
                return DeactivationTime - simulationTime;
            }
            return float.MaxValue;
        }

        /// <summary>
        /// Get CSV representation for logging
        /// </summary>
        public string ToCSV()
        {
            return $"{ID},{Name},{Type},{Severity},{Bounds.center.x:F2},{Bounds.center.y:F2},{Bounds.center.z:F2}," +
                   $"{Bounds.size.x:F2},{Bounds.size.y:F2},{Bounds.size.z:F2},{ActivationTime:F2},{DeactivationTime:F2}," +
                   $"{IsActive},{DronesViolated},{TotalViolationTime:F2}";
        }

        #endregion

        #region Visualization

        private void CreateVisualization()
        {
            if (visualObject != null) return;

            visualObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            visualObject.name = $"{Name}_Visual";
            visualObject.transform.SetParent(transform);

            // Remove collider to avoid interference
            Collider collider = visualObject.GetComponent<Collider>();
            if (collider != null) Destroy(collider);

            visualRenderer = visualObject.GetComponent<MeshRenderer>();
        }

        private void UpdateVisualization()
        {
            if (visualObject == null) CreateVisualization();

            visualObject.transform.position = Bounds.center;
            visualObject.transform.localScale = Bounds.size;

            if (visualRenderer != null)
            {
                visualRenderer.material = new Material(Shader.Find("Sprites/Default"));
                visualRenderer.material.color = IsActive ? ActiveColor : InactiveColor;
            }
        }

        #endregion

        #region Static Factory Methods

        /// <summary>
        /// Create a geofence from a building or obstacle
        /// </summary>
        public static DynamicGeofence CreateFromObstacle(GameObject obstacle, GeofenceType type, float padding = 20f)
        {
            Renderer renderer = obstacle.GetComponent<Renderer>();
            if (renderer == null) return null;

            Bounds obstacleBounds = renderer.bounds;
            obstacleBounds.Expand(padding);

            GameObject geofenceObj = new GameObject($"Geofence_{obstacle.name}");
            var geofence = geofenceObj.AddComponent<DynamicGeofence>();
            geofence.Initialize(obstacleBounds.center, obstacleBounds.size, type);
            geofence.Padding = padding;

            return geofence;
        }

        /// <summary>
        /// Create a cylindrical geofence
        /// </summary>
        public static DynamicGeofence CreateCylindrical(Vector3 center, float radius, float height, GeofenceType type)
        {
            Vector3 size = new Vector3(radius * 2f, height, radius * 2f);

            GameObject geofenceObj = new GameObject($"CylindricalGeofence_{Guid.NewGuid().ToString().Substring(0, 8)}");
            var geofence = geofenceObj.AddComponent<DynamicGeofence>();
            geofence.Initialize(center, size, type);

            return geofence;
        }

        /// <summary>
        /// Create a corridor geofence
        /// </summary>
        public static DynamicGeofence CreateCorridor(Vector3 start, Vector3 end, float width, float height, GeofenceType type)
        {
            Vector3 center = (start + end) * 0.5f;
            float length = Vector3.Distance(start, end);
            Vector3 size = new Vector3(width, height, length);

            GameObject geofenceObj = new GameObject($"CorridorGeofence_{Guid.NewGuid().ToString().Substring(0, 8)}");
            var geofence = geofenceObj.AddComponent<DynamicGeofence>();
            geofence.Initialize(center, size, type);

            // Rotate to align with corridor
            Vector3 direction = (end - start).normalized;
            geofenceObj.transform.rotation = Quaternion.LookRotation(direction);

            return geofence;
        }

        #endregion
    }
}
