using UnityEngine;

public class BuildingWireframe : MonoBehaviour
{
    private LineRenderer lr;
    private BoxCollider targetCollider;
    public bool visible = true;
    public Color wireColor = Color.red;

    public void Initialize(BoxCollider collider)
    {
        targetCollider = collider;
        SetupWireframe();
    }

    void SetupWireframe()
    {
        lr = gameObject.AddComponent<LineRenderer>();
        lr.material = new Material(Shader.Find("Sprites/Default"));
        lr.startColor = wireColor; 
        lr.endColor = wireColor;
        lr.startWidth = 0.5f;
        lr.endWidth = 0.5f;
        lr.useWorldSpace = true;
        lr.positionCount = 24;
        UpdateWireframe();
    }

    void LateUpdate()
    {
        if (!visible || targetCollider == null)
        {
            lr.enabled = false;
            return;
        }
        lr.enabled = true;
        UpdateWireframe();
    }

    void UpdateWireframe()
    {

        Bounds b = targetCollider.bounds;
        Debug.Log(b);
        Vector3[] points = {
            // Bottom square
            b.min, new Vector3(b.max.x, b.min.y, b.min.z),
            new Vector3(b.max.x, b.min.y, b.min.z), new Vector3(b.max.x, b.min.y, b.max.z),
            new Vector3(b.max.x, b.min.y, b.max.z), new Vector3(b.min.x, b.min.y, b.max.z),
            new Vector3(b.min.x, b.min.y, b.max.z), b.min,
            // Top square  
            new Vector3(b.min.x, b.max.y, b.min.z), new Vector3(b.max.x, b.max.y, b.min.z),
            new Vector3(b.max.x, b.max.y, b.min.z), new Vector3(b.max.x, b.max.y, b.max.z),
            new Vector3(b.max.x, b.max.y, b.max.z), new Vector3(b.min.x, b.max.y, b.max.z),
            new Vector3(b.min.x, b.max.y, b.max.z), new Vector3(b.min.x, b.max.y, b.min.z),
            new Vector3(b.min.x, b.max.y, b.min.z), new Vector3(b.min.x, b.min.y, b.min.z),
            // Vertical lines
            new Vector3(b.max.x, b.min.y, b.min.z), new Vector3(b.max.x, b.max.y, b.min.z),
            new Vector3(b.max.x, b.min.y, b.max.z), new Vector3(b.max.x, b.max.y, b.max.z),
            new Vector3(b.min.x, b.min.y, b.max.z), new Vector3(b.min.x, b.max.y, b.max.z)
        };
        lr.SetPositions(points);
        lr.transform.localScale = new Vector3(1f, 0.5f, 1f);
    }
}

/*GameObject visual = GameObject.CreatePrimitive(PrimitiveType.Cube);
visual.name = "GeofenceVisual";
visual.transform.SetParent(building.transform);
Vector3 offset = new Vector3(0.0f, 0.0f, 1100.0f);
visual.transform.localPosition = Vector3.up * (geofenceHeight * 0.5f) + offset;
Debug.Log(visual.transform.localPosition);
visual.transform.localScale = new Vector3(1f, 1f, 1f);
//visual.transform.localScale = new Vector3(10f, geofenceHeight, 10f);

// Transparent wireframe material
Material wireMat = new Material(Shader.Find("Standard"));
wireMat.color = new Color(1, 0, 0, 0.3f); // Red semi-transparent Transparency: 0.3f (30% opaque, 70% transparent) 
visual.GetComponent<Renderer>().material = wireMat;*/