////////////////////////
// Name: OSMGeofenceGenerator
// Author: Archana
// Date: 30 / 12 / 2025
////////////////////////
using UnityEngine;
using CesiumForUnity;
using System.Collections.Generic;
//using Unity.Mathematics;


/// Convert OSM lat/lon points to Unity world positions using CesiumForUnity.
/// //Attach this to the buildings prefabs.
public class OSMGeofenceGenerator : MonoBehaviour
{    
    public float extraNoFlyHeight = 20f; // meters above roof

    void Start()
    {
        var renderer = GetComponent<MeshRenderer>();
        if (renderer == null) return;

        float buildingTopY = renderer.bounds.max.y;
        CreateNoFlyZone(buildingTopY);
    }

    void CreateNoFlyZone(float roofY)
    {
        GameObject zone = new GameObject("NoFlyZone");
        zone.transform.position = new Vector3(
            transform.position.x,
            roofY + extraNoFlyHeight / 2f,
            transform.position.z
        );

        BoxCollider collider = zone.AddComponent<BoxCollider>();
        collider.isTrigger = true;

        Vector3 size = GetComponent<MeshRenderer>().bounds.size;
        collider.size = new Vector3(size.x, extraNoFlyHeight, size.z);
    }
}
/*
public class OSMGeofenceGenerator : MonoBehaviour
{
    [Header("Input OSM Polygon")]
    [Tooltip("List of points in [latitude, longitude] format.")]
    public List<double[]> osmPolygonLatLon = new List<double[]>();
    
    [Header("Output Unity World Vertices")]
    [Tooltip("Converted Unity world positions.")]
    public List<Vector3> worldVertices = new List<Vector3>();
    
    public CesiumGeoreference georef;
       
    void Start()
    {

        georef = FindObjectOfType<CesiumGeoreference>();
        if (georef == null)
        {
            Debug.LogError("CesiumGeoreference not found in the scene!");
            return;
        }
        ConvertToWorldCoordinates();        
    }
    
    // Convert lat/lon to Unity world positions.    
    public void ConvertToWorldCoordinates()
    {
        worldVertices.Clear();
        foreach (var point in osmPolygonLatLon)
        {
            if (point.Length < 2)
            {
                Debug.LogWarning("Invalid point, skipping: " + string.Join(",", point));
                continue;
            }
            // Cesium expects [longitude, latitude, height]
            double lon = point[1];
            double lat = point[0];
            double height = 0; // meters above ellipsoid
                               
            // Convert to ECEF coordinates (double3)
            double3 ecef = CesiumWgs84Ellipsoid.LongitudeLatitudeHeightToEarthCenteredEarthFixed(
                new double3(lon, lat, height));

            // Convert ECEF to Unity world coordinates (Vector3)
            double3 ecefunityPos = georef.TransformEarthCenteredEarthFixedPositionToUnity(ecef);
            //Explicit cast to Vector3 (float)
            Vector3 unityPos = new Vector3(
            (float)ecefunityPos.x,
            (float)ecefunityPos.y,
            (float)ecefunityPos.z);
            worldVertices.Add(unityPos);
        }

        Debug.Log("Converted " + worldVertices.Count + " vertices to Unity world positions.");
    }
   // Update is called once per frame
    void Update()
    {
        
    }
}*/
