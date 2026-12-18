using UnityEngine;

//using CesiumForUnity;

public class WindProfile : MonoBehaviour
{
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    [Header("Wind Settings: Wind Speed in m/s")]
    //[Header("                      CrossWind     UpWind     TailWind")]
    //public Vector3 refWind;// = new Vector3(0.0f, 0.0f, 1.0f);
    
    public bool Wind_East;  public bool Wind_West;
    public bool UpWind;         public bool DownWind;
    public bool Wind_North;       public bool Wind_South;
    public float BaseWindVelMagnitudeFactor = 1;
    // public float referenceHeight = 50f;
    public float roughnessLength = 1.5f;
    //////////// Roughness Length  
    /// 	0.0002m:   Smooth (water, ice)
    ///   0.01-0.1m: Plain terrain (grass, open land)
    ///   0.1-0.5m:  Suburban / villages
    ///   1-3m:      City with buildings
    public float frictionVelocity = 1.0f;   // friction velocity
    //////////// Friction velocity: u_star
    //    0.1 to 0.4 m/s with smooth plain terrain
    //    0.5 to1.5 m/s in urban terrain
    //    more obstacles, more friction, higher u_star

    [Header("Turbulence")]    
    public bool mild=false;
    public bool moderate=false;
    public bool High=false;
    //public float turbulenceScale = 0.02f;
    //public bool isTurbActive = true;
    [Header("Gust")]
    //public float gustStrength = 5f;    
    public float PeakGustVelocity = 10f;
    public float gustLength = 100f;
    public bool StartGust = false;
    private float distanceTravelled = 0f;
    private bool isGustActive = false;
    [Header("Gust Direction")]
    public bool X=false;
    public bool Y=true;
    public bool Z=false;
    [Header("Buildings")]
    public LayerMask buildingLayer;
    [HideInInspector]
    public float buildingDistance = 0f;
    private float wakeReduction = 0.6f;
    public float buildingCheckRadius = 50.0f;
    private float lastWakeStrength = 0f;
    private Vector3 currentGust = Vector3.zero;  
    private float gustTimer = 0f;
    private Vector3 targetGust = Vector3.zero;
    private bool wasActiveLastFrame = false;
    private float timer;
    WriteToFile logger_w = new WriteToFile();
   // bool isFirstTime;
    private Vector3 windDir;   
    private Vector3 BWake;
    private string colliderName;
    private float aircraftSpeed;
    void Start()
    {        
     //   windDir = refWind.normalized;       
    }
    public Vector3 MeanWindDirection()
    {
        float cw=0f, uw=0f, tw=0f;
        if(!Wind_East && !Wind_West)
        {
            cw=0f;
        }
        else
        {
            if(Wind_East)
                cw = 1f;
            if(Wind_West)
                cw = -1f;
        }
        if(!UpWind && !DownWind)
            uw=0f;
        else
        {
            if(UpWind)
                uw = 1f;
            if(DownWind)
                uw = -1f;
        }
        if(!Wind_North && !Wind_South)
            tw = 0f;
        else
        {
            if(Wind_North)
                tw = 1f;
            if(Wind_South)
                tw = -1f;
        }
        windDir = new Vector3(cw,uw,tw);
        return windDir;
    }
    void FixedUpdate()
    {        
        windDir = MeanWindDirection();
    }
    public Vector3 GetWind(Vector3 worldPos, float v)
    {
        Vector3 temp = Vector3.zero;
        lastWakeStrength = 0f;
        Vector3 wind = ComputeBaseWind(worldPos);
        //Debug.Log("wind"+wind+"worldPos"+worldPos);
        //// Add turbulence
       wind += ComputeTurbulence(worldPos);
        ////Add gust (computed once per frame effectively)
        wind += ComputeGust();
        //// Apply building wake      
        BWake = ApplyBuildingEffects(worldPos, wind);
        Vector3 tempt = wind - BWake;
        if (tempt.magnitude > 0.5f)
        {
            wind += BWake;
        }
        aircraftSpeed = v;
        return wind;
    }

    //  BASE WIND Speed m/s
    float ComputeLogWind(float height)
    {
        float kappa = 0.4f;
        height = Mathf.Max(height, 1f);
        return (frictionVelocity / kappa) * Mathf.Log(height / roughnessLength);
    }
    Vector3 ComputeBaseWind(Vector3 pos)
    {      
        float baseWind = ComputeLogWind(pos.y);       
        float variation = Mathf.Sin(pos.x * 0.01f) * Mathf.Cos(pos.z * 0.01f);
        //windDir = refWind.normalized;       
        windDir = MeanWindDirection();       
        return (windDir) * (baseWind + variation)*BaseWindVelMagnitudeFactor;
    }
    float CalculateOneCosineGust(float d)
    {
        if(d<0f ||d>gustLength)
            return 0f;
        return 0.5f*PeakGustVelocity*(1f - Mathf.Cos(Mathf.PI*d/gustLength));
    }
    //Gust m/s
    Vector3 ComputeGust() //One cosine gust model
    {
        float GustVelocity = 0f;
        float XG = 0f, YG = 0f, ZG = 0f;
        if(StartGust && !isGustActive)
        {
            isGustActive = true;
            distanceTravelled = 0f;
            StartGust = false;
        }        
        if(isGustActive)
        {
            //Debug.Log("aircraftSpeed = "+aircraftSpeed);
            distanceTravelled += aircraftSpeed*Time.deltaTime;
            GustVelocity = CalculateOneCosineGust(distanceTravelled);
            if(distanceTravelled>gustLength)
                isGustActive = false;
        }       
        if(X)
            XG = GustVelocity;
        if(Y)
            YG = GustVelocity;
        if(Z)
            ZG = GustVelocity;
        return new Vector3(XG,YG,ZG);    
    /*    if(isGustActive)
        {            
            {
                //targetGust = new Vector3(Random.Range(-1.0f, 1.0f),
                //                         Random.Range(-1.0f,1.0f), 
                //                         Random.Range(-0.3f, 0.3f)) * gustStrength;
                targetGust = new Vector3(0f,
                                         Random.Range(-5.0f,5.0f), 
                                         0f) * gustStrength;
            }          
            currentGust = targetGust;//Vector3.Lerp(currentGust, targetGust, Time.fixedDeltaTime * 1f);
        }
        else
        {
            currentGust = Vector3.zero;
        }
        return currentGust;
    */ 
    }
    public Vector3 GetGust()
    {
        return ComputeGust();
    }
//  TURBULENCE 
 Vector3 ComputeTurbulence(Vector3 pos)
 {
        float turbulenceStrength;
        // Light turbulence: ±0.5 to 1.5 m / s. Force should be 0.2 – 1.0 N
        // Moderate turbulence: ±2 to 5 m / s. Force can be 1-3 N
        // Severe Turbulence: ±5 to 10 m/s. Force can be 3-8 N
        //////////////////////////////////////////////////////////////////////////
        //float t = Time.time * 0.5f;
        // float nx = pos.x * turbulenceScale + t;
        // float ny = pos.y * turbulenceScale + t;
        // float tx = Mathf.PerlinNoise(nx + 10f, ny) - 0.5f;//x direction
        // float ty = Mathf.PerlinNoise(nx, ny) - 0.5f;//y directrion
        // float tz = Mathf.PerlinNoise(nx, ny + 20f) - 0.5f;//z directiopn
        float tx, ty, tz;
        tx = Mathf.PerlinNoise(Time.time * 1.0f,0f)*200f-100f;//x direction
        ty = Mathf.PerlinNoise(0f, Time.time * 1.0f)*200f-100f;//y directrion
        tz = Mathf.PerlinNoise(Time.time * 2.0f, Time.time * 2.0f)*200f-100f;//z direction
    
        turbulenceStrength = 0.0f;
        if(mild)
            turbulenceStrength = 0.5f;
        if(moderate)
            turbulenceStrength = 1.0f;
        if(High)
            turbulenceStrength = 2.0f;
        return new Vector3(tx, ty, tz) * (turbulenceStrength);
    }
    public Vector3 GetTurbulence(Vector3 pos)
    {
        return ComputeTurbulence(pos);
    }
    public Vector3 GetBWake(Vector3 worldPos, Vector3 bwind)
    {
        return ApplyBuildingEffects(worldPos, bwind);
    }
  
    Vector3 ApplyBuildingEffects(Vector3 dronePos, Vector3 wind)
    {
        Vector3 BWake_CesiumB =  Vector3.zero;
        Vector3 BWake_CustomB = Vector3.zero;
        //Vector3.up-(0,1,0)  Vector3.down-(0,-1,0)  Vector3.left-(-1,0,0)  Vector3.right-(1,0,0)  Vector3.forward-(0,0,1)  Vector3.back-(0,0,-1)
       
        float buildingHeight;
        float dist, dist1;
    /*  Cesium3DTileset tileset = null;
        
        if (Physics.Raycast(dronePos, Vector3.forward, out RaycastHit hit1, 500f))
        {            
            tileset = hit1.collider.GetComponentInParent<Cesium3DTileset>();// Find ANY Cesium component in hierarchy
            if (tileset != null)
            {
                colliderName = hit1.collider.gameObject.name;
                Renderer renderer = GetRenderer(hit1.collider.transform);        
                Bounds bounds = renderer != null ? renderer.bounds : new Bounds();  
                buildingHeight = bounds.size.y;
                dist = Vector3.Distance(dronePos,hit1.point);
                //Debug.Log(buildingHeight);  
                // Debug.Log(colliderName);        
                BWake_CesiumB = ComputeBuildingWake(dronePos,wind.normalized,hit1.point,buildingHeight);
                BWake_CesiumB += ComputeEdgeGust(dronePos,bounds,wind.normalized);                 
            }       
            //Debug.DrawRay(dronePos, Vector3.forward * hit1.distance, Color.red, 1f);*
        } 
    */     
       // if (tileset == null)
        {
            Collider[] hits = Physics.OverlapSphere(dronePos, buildingCheckRadius, buildingLayer);
            if (hits.Length == 0) return wind;
            // int count=0;
            foreach (Collider hit in hits)
            {               
                if ((hit.transform.position - dronePos).sqrMagnitude > 200f * 200f)
                    return wind;
                //compute building height
                //building.height, building.bounds
                GameObject hitObject = hit.gameObject;
                {
                    colliderName = hit.GetComponent<Collider>().gameObject.name;
                    string layername = LayerMask.LayerToName(hitObject.layer);
                    Transform parentTransform = hit.transform;
                    buildingHeight = hit.bounds.size.y;
                   // if (hit.name == "Building1")
                    {
                        dist = Vector3.Distance(dronePos, hit.bounds.ClosestPoint(dronePos)); 
                    }
                    buildingDistance = dist;                 
                    BWake_CustomB = ComputeBuildingWake(dronePos, windDir, hit.bounds.ClosestPoint(dronePos), buildingHeight);
                    BWake_CustomB += ComputeEdgeGust(dronePos, hit.bounds, windDir);                 
                }           
            }         
        }
        BWake = BWake_CesiumB + BWake_CustomB;     
        return BWake;
    }
    Vector3 ComputeBuildingWake(Vector3 worldPos, Vector3 windDir, Vector3 buildingPos, float buildingHeight,float intensity = 6.0f)
    {
        //Create a decaying turbulent zone downstream of each building.It's effect is seen behind the building. Decays with distance. Adds swirling random turbulence.
        Vector3 toPoint = worldPos - buildingPos;

        float downwind = Vector3.Dot(toPoint, windDir.normalized);
        if (downwind < 0f)
            return Vector3.zero; // not in wake region

        float lateralDist = Vector3.Distance(worldPos,buildingPos + windDir.normalized * downwind);
        float wakeLength = buildingHeight * 70f;   
        float wakeWidth  = buildingHeight * 30f;
        float decay = Mathf.Exp(-downwind / wakeLength);//exponential decay
        float spread = Mathf.Exp(-(lateralDist * lateralDist) / (wakeWidth * wakeWidth)); //exponential spread
        //float noise = (Mathf.PerlinNoise(worldPos.x * 0.1f, worldPos.z * 0.1f) - 0.5f) * 2f;
        float noise = Mathf.PerlinNoise(worldPos.x * 0.2f, worldPos.z * 0.2f);
        Vector3 swirl = Vector3.Cross(windDir.normalized, Vector3.up) * noise;       
        return swirl * decay * spread * intensity;
    }
    public static Vector3 ComputeEdgeGust(Vector3 worldPos,Bounds buildingBounds, Vector3 windDir,float strength = 6.0f)
    {
        //Edge gusts at building corners. Wind accelerates, becomes chaotic near: sharp edges,corners,roof lines
        //Perpendicular to wind & surface
        Vector3 closest = buildingBounds.ClosestPoint(worldPos);
        float dist = Vector3.Distance(worldPos, closest);
        float influenceRadius = 5.0f; // meters 
        if (dist > influenceRadius)
            return Vector3.zero;

        float t = 1f - (dist / influenceRadius);
        float intensity = t * t; // sharper falloff
       
        Vector3 centerToPoint = (worldPos - buildingBounds.center).normalized; // direction from center to point        
        Vector3 gustDir = Vector3.Cross(centerToPoint, windDir.normalized); // perpendicular to building surface and wind direction
        gustDir += Vector3.up * 0.3f;// Add upward instability
        gustDir.Normalize();
        float noise = Mathf.PerlinNoise(worldPos.x * 0.2f, worldPos.z * 0.2f);
        return gustDir * intensity * strength * (0.5f + noise);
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
}
        