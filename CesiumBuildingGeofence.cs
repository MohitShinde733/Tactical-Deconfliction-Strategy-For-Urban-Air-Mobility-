////////////////////////
// Name: CesiumBuildingGeofence
// Author: Archana
// Date: 30 / 12 / 2025
////////////////////////
using UnityEngine;
using CesiumForUnity;
using System.Collections;

public class CesiumBuildingGeofence : MonoBehaviour
{
    public Cesium3DTileset osmTileset;
    public float geofenceHeight = 100f;
    private bool geofencesAdded = false; // Prevent duplicates

    void Start()
    {
        StartCoroutine(InitializeGeofences());
    }

    IEnumerator InitializeGeofences()
    {
        yield return new WaitForSeconds(3f); // Wait for tiles to load

        if (osmTileset == null)
        {
            Debug.LogError("Assign Cesium3DTileset in Inspector!");
            yield break;
        }

        MeshRenderer[] renderers = osmTileset.GetComponentsInChildren<MeshRenderer>(true);
        Debug.Log($"Found {renderers.Length} MeshRenderers");

        int buildingCount = 0;
        foreach (MeshRenderer mr in renderers)
        {
            // Filter for actual buildings (reasonable height, not giant tiles)
            Bounds b = mr.bounds;
            //Debug.Log(b.size);
           // if (b.size.y > 2f && b.size.y < 100f && b.size.x < 200f && b.size.z < 200f)
            {
                AddGeofence(mr.gameObject);
                buildingCount++;
            }
        }
        Debug.Log($"Added {buildingCount} building geofences");
        geofencesAdded = true;
    }

    void AddGeofence(GameObject building)
    {
        if (building.GetComponent<BoxCollider>() != null)
        {           
            Debug.Log("building component exists");
            return;
        }

        MeshRenderer mr = building.GetComponent<MeshRenderer>();
        if (mr == null)
        {
            Debug.Log("No meshrenderer");
            return;
        }

        Bounds b = mr.bounds;
        
        BoxCollider bc = building.AddComponent<BoxCollider>();
        bc.isTrigger = true;

        // Tight collider matching building footprint + custom height
        bc.center = building.transform.InverseTransformPoint(
            new Vector3(b.center.x, b.min.y + geofenceHeight / 2f, b.center.z));

        // Shrink horizontally slightly for better fit, use custom height
        float shrink = 1f;// 0.9f;
        bc.size = new Vector3(b.size.x * shrink, geofenceHeight, b.size.z * shrink);

        Debug.Log($"Building {building.name}: {b.size} -> Collider {bc.size}");

        //newly added-Archana
        // Add visual wireframe cube
        // Add wireframe visualizer
        //BuildingWireframe wireframe = building.AddComponent<BuildingWireframe>();
        //wireframe.Initialize(bc);

    }
    void Update()
    {
        if (Input.GetKeyDown(KeyCode.G))
        {
            foreach (BuildingWireframe wf in FindObjectsOfType<BuildingWireframe>())
            {
                wf.visible = !wf.visible;
            }
        }
    }
}