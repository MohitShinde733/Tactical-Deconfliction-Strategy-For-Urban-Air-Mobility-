////////////////////////
// Name: DroneController
// MTOW: 95Kg, 
// Drone dimensions: L X W X H: 2.800x3.085x0.947 m
// max Cruise speed: 15m/s; ascent rate: 5m/s, descent rate: 3m/s
// safe takeoff altitude with full payload: 3000m
// allowed wind speed:12m/s
// Onboard sensors FOV: 90 deg H and 106 deg V
// Author: Archana
// Date: 30 / 12 / 2025

//Compute Drag force
//Air density = 1.225 kg/m3 // at sea level; 1.218kg/m3 at around 60m MSL; 1.11 kg/m3 at Bengaluru ground level.
//A = 1.2m2,
//Cd = 1.1; //range:0.8-1.2 //
//Building for drone take-off: Height: 43.22m
//ALL UNITY DIMENSIONS ARE IN meters.

/////////////////////////////////////////////////////
//Unity Coordinate system
//x
//y
//x
//psi
//theta
//phi
//p = rb.angularvelocity.x   //q = rb.angularvelocity.z   //r = rb.angularvelocity.y
// u= Forward Velocity (m/s) is rb.linearVelocity.z  // v= Lateral Velocity (m/s) is rb.linearVelocity.x  // w = vertical speed (m/s) is rb.linearVelocity.y
// Translational: Force [Fx Fy Fz] = ma: [X Y Z]-m[qw-rv ru-pw pv-qu] = mass*([udot vdot wdot])            [X Y Z]:forces, second term: rotational coupling
// Rotational (Moments): [L M N]T = I*omegadot  +omega*(I*omega)             I: inertia tensor, omega = [p q r]T, 
////////////////////////
using UnityEngine;
using DG.Tweening;
using UnityEngine.Events;
using System.IO;
using System.Collections.Generic;

public class DroneController : MonoBehaviour
{
    [Header("Vehicle")]
    public float mass = 95f;
    [Header("Performance Limits")]
    public float maxCruiseSpeed = 15f;
    public float maxClimbRate = 5f;
    public float maxDescentRate = 3f;

    [Header("Control Authority")]
    public float maxThrust   = 3000f; //932N for hovering. ~2 times of this thrust is taken 
       
    [Header("Aerodynamic Drag")]
    public float dragCoefficientX = 1.1f;
    public float dragCoefficientY = 0.9f;
    public float dragCoefficientZ = 0.8f;
    public float ClBeta  = -0.006f;
    public float CmAlpha = -0.0011f;
    public float CnBeta  =  0.004f;

    //DRONE DIMENSIONS: L X W X H: 2.800x3.085x0.947 m
    public float areaX = 2.65f; //M2 //lateral side projected area
    public float areaY = 8.638f; //top/bottom projected area
    public float areaZ = 2.92f; //frontal/rear projected area
    private float totalThrust;
  
////////////////////////////////////////////
    float timeStamp;
    private bool quitting;
    string logFilePath;
    const float rho = 1.11f; //kg/m3 - For Bengaluru
    public float engineStartSpeed;
    public UnityEvent OnTakeOff;
    public UnityEvent OnLanding;
    public WindProfile windSystem;
    bool isFirstTime;
    Rigidbody vehicleRigid;
    public BladeController Rotor11;
    public BladeController Rotor12;
    public BladeController Rotor13;
    public BladeController Rotor21;
    public BladeController Rotor22;
    public BladeController Rotor23;
    public BladeController Rotor31;
    public BladeController Rotor32;
    public BladeController Rotor33;
    public BladeController Rotor41;
    public BladeController Rotor42;
    public BladeController Rotor43;
    private float enginePower;
    //public float effectiveHeight = 150;
    //public float EngineLift = 0.075f;
    //public float ForwardForce = 5;
    //public float BackwardForce = 5;
    private float pitchInp, throttle, rollInp,yawInp;
    private Vector3 gust = Vector3.zero;
    private Vector3 BuildingwakeData = Vector3.zero;
    private Vector3 turbulence = Vector3.zero;
    public LayerMask groundLayer;
    private float DistanceToGround;
    public bool isOnGround = true;
    private float TurnForce = 2;
    private float TurnForcHelper = 1.5f;
    private float turning = 0f;
    //float allowedClearance = 15f; // meters above roof
    WriteToFile logger = new WriteToFile();
    private Vector3 dragForce;
   // public float strength =1.0f;
    private Vector3 appliedFwdForce = Vector3.zero;
    private Vector3 wind = Vector3.zero;    
    private float airspeed;
    public static float NormalizeAngle(float angle) //convert 0-360deg to -180 to+ 180 deg
    {
        angle %= 360f;
        if(angle>180f)
            angle-=360f;
        if(angle<-180f)
            angle+=360f;
            return angle;
    }
    public float EnginePower
    {
        get
        {
            return enginePower;
        }
        set
        {
            Rotor11.BladeSpeed = value * 300;
            Rotor12.BladeSpeed = value * 300;
            Rotor13.BladeSpeed = value * 300;
            Rotor21.BladeSpeed = value * 300;
            Rotor22.BladeSpeed = value * 300;
            Rotor23.BladeSpeed = value * 300;
            Rotor31.BladeSpeed = value * 300;
            Rotor32.BladeSpeed = value * 300;
            Rotor33.BladeSpeed = value * 300;
            Rotor41.BladeSpeed = value * 300;
            Rotor42.BladeSpeed = value * 300;
            Rotor43.BladeSpeed = value * 300;
            enginePower = value;
        }
    }
    float Deadband(float value, float deadband)
    {
        return Mathf.Abs(value) < deadband ? 0f : value;
    }
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        quitting = false;
        vehicleRigid = GetComponent<Rigidbody>();
        vehicleRigid.mass = mass;
        vehicleRigid.linearDamping = 1.0f;
        vehicleRigid.angularDamping = 5f;      
        vehicleRigid.centerOfMass = Vector3.zero;
        //Ix=Iy=mL2/12; m=95kg, L=1.68m; So Ix = Iy = 22kg.m2
        //Iz = 40kg.m2
        vehicleRigid.inertiaTensor = new Vector3(22, 22 ,40f); //Ix, Iy, Iz
        vehicleRigid.inertiaTensorRotation = Quaternion.identity;

        string folderPath = @"C:\Archana\UnityProjects\CityScene_ver1.0\CityScene_ver1.0\Assets\LogData";
       //string folderPath = @"D:\Archana\UAM\CityScene_ver1.0\CityScene_ver1.0\Assets\LogData";

        // Create folder if not exists
        if (!Directory.Exists(folderPath))
        {
            Directory.CreateDirectory(folderPath);
        }

        // Generate unique file name using timestamp
        string timeStampFile = System.DateTime.Now.ToString("yyyyMMdd_HHmmss");

        logFilePath = Path.Combine(folderPath, "DroneLog_" + timeStampFile + ".csv");
        Debug.Log("New Log File Created: " + logFilePath);
        isFirstTime = false;
        yawInp = Deadband(Input.GetAxis("Yaw"),0.1f);
        //yawInp -=90f;       
        logger.StartLogging(logFilePath);
    }   
    // Update is called once per frame
    void Update()
    {         
      //  if(Input.GetKeyDown(KeyCode.Joystick1Button0))
        {            
            HandleGroundCheck();
            HandleInputs();
            HandleEngine();
            HandleInvokes();      
        }
    }
    void FixedUpdate()
    {       
        float Windspeed = 0f;
        float WindDirection = 0f;
        if(quitting)
        {           
            return;
        }                   
       // Hover();        
        VehicleMovement();
        
        ResolveBuildingPenetration();       
        if (windSystem != null)
        {
            wind = windSystem.GetWind(transform.position,vehicleRigid.linearVelocity.magnitude);         
            gust = windSystem.GetGust();
            turbulence = windSystem.GetTurbulence(transform.position);
            BuildingwakeData = windSystem.GetBWake(transform.position,wind);  
            WindDirection = Mathf.Atan2(wind.x,wind.z) * Mathf.Rad2Deg;//0: North; 90: East; 180: South; 270: west
            if(WindDirection < 0)
                WindDirection += 360f;
            //float from = (toward+180f) % 360f;
            Windspeed = Mathf.Sqrt(wind.x * wind.x + wind.y * wind.y + wind.z * wind.z);
        }
        Vector3 airvelocity = vehicleRigid.linearVelocity - wind;
        //wind = transform.InverseTransformDirection(wind);
        airspeed = airvelocity.magnitude;   
        //  MODULAR DATA (ADD ANYTHING HERE)
        ResolveBuildingPenetration();
        timeStamp  += Time.deltaTime;
        Vector3 pos = vehicleRigid.transform.position;  
        float theta = NormalizeAngle(transform.eulerAngles.x);        
        float phi   = NormalizeAngle(transform.eulerAngles.z);
        float psi   = NormalizeAngle(transform.eulerAngles.y);      
          
        float horizontalVelocity = vehicleRigid.linearVelocity.x;
        float verticalSpeed = vehicleRigid.linearVelocity.y;
        float forwardVelocity = vehicleRigid.linearVelocity.z;
        float groundspeed = vehicleRigid.linearVelocity.magnitude;
       // Vector3 vel = vehicleRigid.linearVelocity;      
        Vector3 omega = vehicleRigid.angularVelocity;//transform.InverseTransformDirection(vehicleRigid.angularVelocity);
        Vector3 Forces = vehicleRigid.GetAccumulatedForce();        
        //  MODULAR DATA (ADD ANYTHING HERE)
        var data = new Dictionary<string, float>()
        {
            {"Time", timeStamp},
            //Operator Inputs
            {"PitchInp", pitchInp},
            {"RollInp", rollInp},
            {"YawInp", yawInp},
            {"ThrottleInp", throttle},
            // Position
            {"Lateral Position (m)", pos.x},        
            {"Forward Position (m)", pos.z},
            {"Altitude (m)", pos.y},
            // Orientation
            {"Phi (deg)", phi},
            {"Theta (deg)", theta},
            {"Psi (deg)", psi},
            //p q r
            {"Roll rate (deg/s)", omega.x*Mathf.Rad2Deg},
            {"Pitch rate (deg/s)", omega.z*Mathf.Rad2Deg},
            {"Yaw Rate deg/s)", omega.y*Mathf.Rad2Deg},
            // Velocity
            {"Forward Velocity (m/s)", forwardVelocity},
            {"verticalSpeed (m/s)", verticalSpeed},
            {"Lateral Velocity (m/s)",  horizontalVelocity},
            {"GroundSpeed (m/s)",  groundspeed},
            {"Airspeed (m/s)", airspeed},
            {"Thrust (N)", totalThrust},
            //Forces
            {"Forward Force (N)", Forces.z},
            {"Upward Force (N)", Forces.y},
            {"Lateral Force (N)",  Forces.x},
            // Environment
            {"GroundDistance", DistanceToGround},
            // Wind  [Header("CrossWind  UpWind  HeadWind")]
            {"CrossWind (m/s)", wind.x},
            {"UpWind (m/s)", wind.y},
            {"TailWind (m/s)", wind.z},
            {"Distance from building", windSystem.buildingDistance},
            {"WindSpeed (m/s)", Windspeed},
            {"WindDirection (degrees)",WindDirection},
            //gust
            {"Gust-Lateral (m/s)", gust.x},
            {"Gust-Vertical (m/s)", gust.y},
            {"Gust-Forward (m/s)", gust.z},
            //turbulence
            {"Turb-Lateral (m/s)", turbulence.x},
            {"Turb-Upward (m/s)", turbulence.y},
            {"Turb-Forward (m/s)", turbulence.z},
            //wake
            {"Bwake-Lateral (m/s)", BuildingwakeData.x},
            {"Bwake-Upward (m/s)", BuildingwakeData.y},
            {"Bwake-Forward (m/s)", BuildingwakeData.z}
            //distance       
        };
        // ONE CLEAN CALL
        logger.LogData(data);
    }
    public float CrossTrackError(Vector3 start, Vector3 end, Vector3 dronePos)
    {
        Vector3 path = end-start;
        Vector3 drone = dronePos-start;
        float t = Vector3.Dot(drone,path)/path.sqrMagnitude;
        t = Mathf.Clamp01(t);
        Vector3 closestPoint = start +t*path;
        return Vector3.Distance(dronePos,closestPoint);
    }
    void HandleEngine()
    {     
       if(Input.GetKeyDown(KeyCode.X) || (Input.GetKeyDown(KeyCode.Joystick1Button0)))
        {
            StartEngine();
        }
        else if ((Input.GetKeyDown(KeyCode.Y)|| (Input.GetKeyUp(KeyCode.Joystick1Button0)) && isOnGround))
        {    
            StopEngine(); 
        }
    }
    public void StartEngine()
    {
        DOTween.To(Starting, 0, 10, engineStartSpeed); //(getter, setter, to, float duration)
        DOTween.To(Starting, 0, 10, engineStartSpeed);
    }
    void Starting(float value)
    {
        EnginePower = value;
    }
    
    public void StopEngine()
    {
        DOTween.To(Stopping, EnginePower, 0, engineStartSpeed);
        DOTween.To(Stopping, EnginePower, 0, engineStartSpeed);
    }
    void Stopping(float value)
    {
        EnginePower = value;
    }
    void HandleGroundCheck()
    {
        RaycastHit hit;
        Vector3 direction = transform.TransformDirection(Vector3.down);       
        Ray ray = new Ray(transform.position, direction);
         if(Physics.Raycast(transform.position, transform.TransformDirection(Vector3.down), out hit,Mathf.Infinity,groundLayer))
             Debug.DrawRay(transform.position,transform.TransformDirection(Vector3.down)*hit.distance,Color.red);
         else
            Debug.DrawRay(transform.position, transform.TransformDirection(Vector3.down) * 5000,Color.black);
 
        if (Physics.Raycast(ray, out hit, 30000, groundLayer))
        {
           // Debug.DrawRay(new Vector3(transform.position.x, transform.position.y - 0.2f, transform.position.z + 1.5f), -transform.up * 1000f, Color.red);
            DistanceToGround = hit.distance;         
            if (DistanceToGround < 2.0)
            {
                isOnGround = true;
            }
            else
            {
                isOnGround = false;
            }
        }  
    }

    void ResolveBuildingPenetration()
    {
        Collider[] hits = Physics.OverlapSphere(transform.position, 2f, groundLayer | windSystem.buildingLayer);

        foreach (Collider hit in hits)
        {
            Vector3 closestPoint = hit.ClosestPoint(transform.position);
            Vector3 pushDir = transform.position - closestPoint;

            float distance = pushDir.magnitude;

            if (distance < 0.5f) // too close
            {
                Vector3 correction = pushDir.normalized * (0.5f - distance);

                vehicleRigid.MovePosition(vehicleRigid.position + correction);
            }
        }
    }
    void HandleInvokes()
    {
        if (!isOnGround && isFirstTime)
        {
            OnTakeOff.Invoke();
            isFirstTime = false;
        }
        else
        {
            if (isOnGround && !isFirstTime)
            {
                OnLanding.Invoke();
                isFirstTime = true;
                isOnGround = false;
            }
        }
    }
    
    void HandleInputs()
    {
        rollInp  = Deadband(Input.GetAxis("Horizontal"),0.05f);
        pitchInp = -Deadband(Input.GetAxis("Vertical"),0.05f);    
        //pitchInp = 1f;
        yawInp   = Deadband(Input.GetAxis("Yaw"),0.12f);       
        throttle = Deadband(Input.GetAxis("Throttle"),0.05f);        
        throttle = (throttle+1)/2;  
        //throttle = 1.0f;
        Debug.Log("Thr:"+throttle+"pitchInp"+pitchInp);    
    }
    void Hover()
    {
        totalThrust   = throttle * maxThrust; //hoverThrust = 95*9.8=932N. So hover occurs at 0.47 throttle (932/2000)
        EnginePower = Mathf.Lerp(EnginePower,totalThrust,Time.deltaTime);
        vehicleRigid.AddRelativeForce(Vector3.up * EnginePower);       
    }   
    void ApplyAerodynamicDrag()
    {
        if (windSystem != null)
        {
           wind = windSystem.GetWind(transform.position,vehicleRigid.linearVelocity.magnitude); //wind velocity
        }
       // Vector3 velocityLocal = transform.InverseTransformDirection(vehicleRigid.linearVelocity);
       // Vector3 WindLocal =  transform.InverseTransformDirection(wind);        //
        Vector3 relativeSpeed = vehicleRigid.linearVelocity - transform.InverseTransformDirection(wind);//velocityLocal - WindLocal;        //        
        // Vector3 localVelocity = transform.InverseTransformDirection(vehicleRigid.linearVelocity) - transform.InverseTransformDirection(wind);        
        // Vector3 temp =  transform.InverseTransformDirection(vehicleRigid.linearVelocity);       
        float dragX = ComputeDrag(relativeSpeed.x,dragCoefficientX,areaX);
        float dragY = ComputeDrag(relativeSpeed.y,dragCoefficientY,areaY);// /3.5f;
        float dragZ = ComputeDrag(relativeSpeed.z,dragCoefficientZ,areaZ);// /3f;
        Vector3 dragForce = new Vector3(dragX,dragY,dragZ);
        //Vector3 dragForceWorld = transform.TransformDirection(dragForceLocal);
      //  Debug.Log("Localvelocity"+velocityLocal+"local wind"+WindLocal+"DragForce"+dragForceWorld);
        vehicleRigid.AddForce(dragForce,ForceMode.Force);      
        //Debug.Log("EnginePower: "+EnginePower);
        //Debug.Log("DragForce World: "+dragForceWorld+"Local"+dragForceLocal);
    }

    float ComputeDrag(float velocity,float cd,float area)
    {
        return
            -0.5f * rho * cd * area * Mathf.Abs(velocity) * velocity; //in Newton
    }
    void ApplyMomentsDueToWind()
    {
        float droneWidth = 1.5f, droneLength = 1.5f; //m       
        float beta = 0.0f, alpha = 0.0f;
        
        if (windSystem != null)
        {
            wind = windSystem.GetWind(transform.position,vehicleRigid.linearVelocity.magnitude); //wind velocity    
            //wind = transform.InverseTransformDirection(wind);
            Vector3 airvelocity = vehicleRigid.linearVelocity - wind;
            airspeed = airvelocity.magnitude;//vehicleRigid.linearVelocity.magnitude;//airvelocity.magnitude; 
             
            if (airspeed > 0.001f)
            {
                beta = wind.x / airspeed;
                alpha = wind.y / airspeed;
            }
            else
            {
                beta = 0f;
                alpha = 0f;
            }
        }
         float dynamicPressure = 0.5f * rho * airspeed * airspeed;     
        float Wrollmoment = dynamicPressure * areaZ * droneWidth * ClBeta * beta * 12.0f;
        float Wpitchmoment = dynamicPressure * areaX * droneLength * CmAlpha * alpha* 10.0f;
        float Wyawmoment = dynamicPressure * areaY * droneWidth * CnBeta * beta * 15.0f;
        if (float.IsNaN(Wrollmoment))
            Wrollmoment = 0.0f;
        if (float.IsNaN(Wpitchmoment))
            Wpitchmoment = 0.0f;
        if (float.IsNaN(Wyawmoment))
            Wyawmoment = 0.0f;
        vehicleRigid.AddRelativeTorque(transform.right * Wpitchmoment + transform.forward * (Wrollmoment) + transform.up * Wyawmoment, ForceMode.Force);
    }

    void ApplyFlightEnvelopeLimits()
    {
        //----------------------------------
        // Horizontal Speed Limit
        //----------------------------------
        if(wind.x < 10f && wind.z < 10f )
        {
            Vector3 horizontalVelocity = new Vector3(vehicleRigid.linearVelocity.x,0,vehicleRigid.linearVelocity.z);

            if (horizontalVelocity.magnitude > maxCruiseSpeed)
            {
                Vector3 limitedHorizontal = horizontalVelocity.normalized * maxCruiseSpeed;

                vehicleRigid.linearVelocity = new Vector3(limitedHorizontal.x,vehicleRigid.linearVelocity.y, limitedHorizontal.z);
            }
            Debug.Log("Horz velocity"+horizontalVelocity.magnitude);
        }
        
        //----------------------------------
        // Vertical Rate Limits
        //----------------------------------
        if(wind.y > 10f)
            return;
        float verticalSpeed = vehicleRigid.linearVelocity.y;
        if (verticalSpeed > maxClimbRate)
        {
            vehicleRigid.linearVelocity = new Vector3(vehicleRigid.linearVelocity.x,maxClimbRate,vehicleRigid.linearVelocity.z);
        }
        if (verticalSpeed < -maxDescentRate)
        {
            vehicleRigid.linearVelocity = new Vector3(vehicleRigid.linearVelocity.x,-maxDescentRate,vehicleRigid.linearVelocity.z);
        }
    }

    void VehicleMovement()
    {   
        totalThrust   = throttle * maxThrust; //hoverThrust = 95*9.8=932N. So hover occurs at 0.47 throttle (932/2000)
        EnginePower = Mathf.Lerp(EnginePower,totalThrust,Time.deltaTime);
        vehicleRigid.AddRelativeForce(Vector3.up * EnginePower);          
        //Debug.Log("PitchInp:"+pitchInp+"RollInp: "+rollInp+"EnginePower"+EnginePower);
        Vector3 bodyRates  = transform.InverseTransformDirection(vehicleRigid.angularVelocity)*Mathf.Rad2Deg; //transfer to body coordinates        
        float desiredPitch = pitchInp * 60f;
        float desiredRoll  =  rollInp * 40f;
        float desiredYaw   = yawInp * 20f;
        float Kp, Kd;
        //current attitudes
        //z-roll      x-pitch
        float pitchAngle = NormalizeAngle(transform.eulerAngles.x);        
        float rollAngle =  NormalizeAngle(transform.eulerAngles.z);
        float yawAngle =  NormalizeAngle(transform.eulerAngles.y);      
        //Error
        //float pitchError = Mathf.DeltaAngle(desiredPitch,pitchAngle);
        float pitchError = desiredPitch - pitchAngle;
        float rollError = desiredRoll - rollAngle;
        float yawError = desiredYaw - yawAngle;
        //Controller
        Kp = 6.0f; Kd = 10.0f;
        float pitchMoment = (Kp*pitchError - Kd*bodyRates.x);// * vehicleRigid.inertiaTensor.z;
        //Kp = 5.0f; Kd = 4.0f;
        Kp = 7.0f; Kd = 4.0f;
        float rollMoment  = (Kp*rollError - Kd*bodyRates.z);//  * vehicleRigid.inertiaTensor.x;
        Kp = 5.0f; Kd = 4.0f;
        float yawMoment   = (Kp*yawError - Kd*bodyRates.y);//   * vehicleRigid.inertiaTensor.y;        
        vehicleRigid.AddRelativeTorque(transform.right * pitchMoment+ transform.forward* (rollMoment) + transform.up * yawMoment,ForceMode.Force);
        //vehicleRigid.AddRelativeTorque(transform.forward * pitchMoment +  transform.right* (-rollMoment) + transform.up * yawMoment/500);
        //  vehicleRigid.AddRelativeTorque(0f, 0f, 1f);       
        //--------------------------------------
        ApplyAerodynamicDrag();
        //--------------------------------------
        // LIMITS
        //--------------------------------------
        ApplyFlightEnvelopeLimits();        
        ApplyMomentsDueToWind();        
    }
    void OnApplicationQuit()
    {
        quitting = true;
        
        Debug.Log("Drone logging stopped.");

         if (!string.IsNullOrEmpty(logFilePath))
         {
             File.AppendAllText(logFilePath, "Simulation End\n");
         }
        logger.StopLogging();        
    }    
}