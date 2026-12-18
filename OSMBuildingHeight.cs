using UnityEngine;
using CesiumForUnity;
using UnityEngine.Events;
using System.Collections.Generic; 

public class OSMBuildingHeight : MonoBehaviour
{
    
    public int latitudeSegments = 24;
    public int longitudeSegments = 24;
  
    [Header("Drone Setup")]
    public Transform rayOrigin;        // Drone nose/camera position
    public float rayDistance = 1000f;  // Max check distance
   
     [System.Serializable]
    public class GeofenceZone
    {
        public string zoneName;
        public Vector3 center; // World position or lat/lon converted
        public float radius;
        public float maxHeightAllowed;
        public bool isActive = true;
    }
    public bool ShowGeofence = true;
    [Space]
    [Header("Geofence Zones")]
    public List<GeofenceZone> geofenceZones = new List<GeofenceZone>();   
    public float breachTolerance = 0.1f; // 10cm tolerance
    public LayerMask cesiumLayerMask = -1;
    [Header("Breach Events")]
    public UnityEvent OnHeightBreachDetected;
    [Space]
    [Header("Custom Buildings")]
    public LayerMask CustomBuildingLayer;
    void Start()
    {   
        
    }
    void Update()
    {
        Transform origin = rayOrigin != null ? rayOrigin : transform;
        Vector3 direction = origin.TransformDirection(Vector3.left);//origin.forward;
        Vector3 startPos = origin.position;
        RaycastHit hit2;

         Vector3 direction2 = Quaternion.Euler(20f, 0f, 0f) * (-origin.right);
         if (ShowGeofence)
         {
            foreach (var drawzone in geofenceZones)
            {
                GenerateHemisphere(drawzone.radius,drawzone.center.x,drawzone.center.z);          
            }
         }     
       
     //  if (Input.GetMouseButtonDown(0))
         {
            //Ray ray = Camera.main.ScreenPointToRay(Input.mousePosition);
            //if (Physics.Raycast(ray, out RaycastHit hit, Mathf.Infinity, cesiumLayerMask))
            if (Physics.Raycast(startPos, direction2, out RaycastHit hit, rayDistance, cesiumLayerMask))
            {                               
                Cesium3DTileset tileset = hit.collider.GetComponentInParent<Cesium3DTileset>();// Find ANY Cesium component in hierarchy
                if (tileset != null)
                {            
                   CheckBuildingGeofence(hit.collider.transform, hit.point);                   
                }
                else
                {
                    GameObject hitObject = hit.collider.gameObject;
                    if(hitObject.transform.parent !=null)
                    {
                        GameObject parentObj = hitObject.transform.parent.gameObject; 
                        int parentLayerIndex = parentObj.layer;
                        string parentlayername = LayerMask.LayerToName(parentLayerIndex);                      
                        Transform parentTransform;                    
                        parentTransform = hit.transform.parent;
                        if(parentlayername == "Ground")
                        {
                            parentTransform = hit.transform.parent;
                            float height = hit.collider.bounds.size.y;
                            //Vector3 lspace = parentTransform.InverseTransformPoint(hit.point);                           
                            CheckCustomBuildingGeofence(height, hit.point,hit.collider.transform); 
                        }                                
                    }                      
                }
                // Debug ray visualization
                Debug.DrawRay(startPos, direction2 * hit.distance, Color.black, 0.5f);
               // GetBuildingData(8.0f, Vector3 dronePos);
            }
        }       
    }
   /* Collider[] GetBuildingData(float buildingCheckRadius, Vector3 dronePos )
    {
        Collider[] hits = Physics.OverlapSphere(pos, buildingCheckRadius, cesiumLayerMask);       
    }
    */
void CheckCustomBuildingGeofence(float buildingheight, Vector3 hitPoint, Transform buildingTransform)
    {
        List<GeofenceZone> affectingZones = new List<GeofenceZone>();      
        foreach (var zone in geofenceZones)
        {
            if (!zone.isActive) continue;
            
            float distance = Vector3.Distance(hitPoint, zone.center);
         //   Debug.Log("GeofenceBuilding");
           // Debug.Log(distance);
            if (distance <= zone.radius)
            {
                //Debug.Log(zone.zoneName);
                affectingZones.Add(zone);
                //GenerateHemisphere(zone.radius,zone.center.x,zone.center.z);
            }
        }
        // Check height compliance
        foreach (var zone in affectingZones)
        {
            bool isBreach = buildingheight > (zone.maxHeightAllowed + breachTolerance);
            
            string status = isBreach ? "🚨 BREACH" : "✅ Compliant";
            Debug.Log($"{zone.zoneName} - Building: {buildingheight:F1}m > Max: {zone.maxHeightAllowed}m = {status}");
            
            if (isBreach)
            {
                OnHeightBreachDetected?.Invoke();
                HighlightBreach(buildingTransform, Color.red);
            }
            else
            {
                HighlightBreach(buildingTransform, Color.green);
            }
        }
    }
    
    void CheckBuildingGeofence(Transform buildingTransform, Vector3 hitPoint)
    {
        Bounds bounds = GetRendererBounds(buildingTransform);
        float buildingHeight = bounds.size.y;
        
        // Find active geofence zones affecting this building
        List<GeofenceZone> affectingZones = new List<GeofenceZone>();
       // Debug.Log(buildingHeight);
        foreach (var zone in geofenceZones)
        {
            if (!zone.isActive) continue;
            
            float distance = Vector3.Distance(hitPoint, zone.center);
           // Debug.Log("GeofenceBuilding-Cesium");
           // Debug.Log(distance);
            if (distance <= zone.radius)
            {
                affectingZones.Add(zone);                
            }
        }
        // Check height compliance
        foreach (var zone in affectingZones)
        {
            bool isBreach = buildingHeight > (zone.maxHeightAllowed + breachTolerance);
            
            string status = isBreach ? "🚨 BREACH" : "✅ Compliant";
            Debug.Log($"{zone.zoneName} - Building: {buildingHeight:F1}m > Max: {zone.maxHeightAllowed}m = {status}");
            
            if (isBreach)
            {
                OnHeightBreachDetected?.Invoke();
                HighlightBreach(buildingTransform, Color.red);
            }
            else
            {
                HighlightBreach(buildingTransform, Color.green);
            }
        }
    }
    
    void HighlightBreach(Transform building, Color color)
    {
        // Visual feedback
        Renderer renderer = GetRenderer(building);
        if (renderer != null)
        {
            renderer.material.color = color;
            // Reset after 2 seconds
            StartCoroutine(ResetMaterialColor(renderer));
        }
    }

    System.Collections.IEnumerator ResetMaterialColor(Renderer renderer)
    {
        yield return new WaitForSeconds(2f);
        renderer.material.color = Color.white;
    }

    Bounds GetRendererBounds(Transform transform)
    {
        Renderer renderer = GetRenderer(transform);
        //Debug.Log(transform);
        return renderer != null ? renderer.bounds : new Bounds();
    }
    
    Renderer GetRenderer(Transform transform)
    {
        Renderer renderer = transform.GetComponent<Renderer>();
        while (renderer == null && transform != null)
        {
            transform = transform.parent;
            renderer = transform?.GetComponent<Renderer>();
        }
        return renderer;
    }
    // Draw a hemisphere for all the zones
  
    void GenerateHemisphere(float radius,float Xposition,float Yposition)
    {
        Mesh mesh = new Mesh();
        List<Vector3> vertices = new List<Vector3>();
        List<int> triangles = new List<int>();
                
        for (int lat = 0; lat <= latitudeSegments / 2; lat++)
        {
            float a1 = Mathf.PI * lat / latitudeSegments;
            float sin1 = Mathf.Sin(a1);
            float cos1 = Mathf.Cos(a1);

            for (int lon = 0; lon <= longitudeSegments; lon++)
            {
                float a2 = 2 * Mathf.PI * lon / longitudeSegments;
                vertices.Add(new Vector3(radius * sin1 * Mathf.Cos(a2),radius * cos1,radius * sin1 * Mathf.Sin(a2)));
           }
           
        }
        int vertsPerRow = longitudeSegments + 1;
        for (int lat = 0; lat < latitudeSegments / 2; lat++)
        {
            for (int lon = 0; lon < longitudeSegments; lon++)
            {
                int current = lat * vertsPerRow + lon;
                int next = current + vertsPerRow;

                triangles.Add(current);
                triangles.Add(next);
                triangles.Add(current + 1);

                triangles.Add(current + 1);
                triangles.Add(next);
                triangles.Add(next + 1);
            }
        }
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        mesh.RecalculateNormals();

        GetComponent<MeshFilter>().mesh = mesh;
    }
}