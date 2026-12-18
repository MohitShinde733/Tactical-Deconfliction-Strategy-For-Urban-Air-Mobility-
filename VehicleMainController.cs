using UnityEngine;
using DG.Tweening;
using UnityEngine.Events;
public class VehicleMainController : MonoBehaviour
{
    public float engineStartSpeed;
    public UnityEvent OnTakeOff;
    public UnityEvent OnLanding;
    bool isFirstTime;
    Rigidbody vehicleRigid;
    public BladeController MainBlade;
    public BladeController SubBlade1;
    public BladeController SubBlade2;
    public BladeController SubBlade3;
    public BladeController SubBlade4;
    public BladeController SubBlade5;
    public BladeController SubBlade6;
    public BladeController SubBlade7;
    public BladeController SubBlade8;
    private float enginePower;
    public float effectiveHeight;
    public float EngineLift = 0.0075f;
    public float ForwardForce;
    public float BackwardForce;
    private Vector2 movement = Vector2.zero;
    private Vector2 tilting = Vector2.zero;
    public float ForwardTiltForce;
    public float TurntiltForce;

    public LayerMask groundLayer;
    private float DistanceToGround;
    public bool isOnGround = true;
    public float TurnForce;
    private float TurnForcHelper=1.5f;
    private float turning = 0f;
    public float EnginePower
    {
        get
        {
            return enginePower;            
        }
        set
        {
            MainBlade.BladeSpeed = value * 250;
            SubBlade1.BladeSpeed = value * 300;
            SubBlade2.BladeSpeed = value * 300;
            SubBlade3.BladeSpeed = value * 300;
            SubBlade4.BladeSpeed = value * 300;
            SubBlade5.BladeSpeed = value * 300;
            SubBlade6.BladeSpeed = value * 300;
            SubBlade7.BladeSpeed = value * 300;
            SubBlade8.BladeSpeed = value * 300;
            enginePower = value;
        }
    }
    
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        vehicleRigid = GetComponent<Rigidbody>();
    }
    void Update()
    {        
    //    Debug.Log(isOnGround);       
        HandleGroundCheck();
        HandleInputs();
        HandleEngine();
        HandleInvokes();
    }
    // Update is called once per frame
    void FixedUpdate()
    {        
        Hover();
        VehicleMovement();
        VehicleTilting();
        //Debug.Log("H");
    }
   void HandleEngine()
    {
        if (Input.GetKeyDown(KeyCode.X))
        {
            StartEngine();
        }else if(Input.GetKeyDown(KeyCode.Y) && isOnGround) { StopEngine(); }
    }
    public void StartEngine()
    {
        DOTween.To(Starting, 0, 8, engineStartSpeed);
        DOTween.To(Starting, 0, 8, engineStartSpeed);
    }
    void Starting(float value)
    {
        EnginePower = value;
    }
    public void StopEngine()
    {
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
      //  Debug.Log(transform.left);
        Ray ray = new Ray(transform.position,direction);
       // if(Physics.Raycast(transform.position, transform.TransformDirection(Vector3.down), out hit,Mathf.Infinity,groundLayer))
       //     Debug.DrawRay(transform.position,transform.TransformDirection(Vector3.down)*hit.distance,Color.yellow);
       // else
       //     Debug.DrawRay(transform.position, transform.TransformDirection(Vector3.down) * 5000,Color.blue);
       
        if(Physics.Raycast(ray,out hit,3000,groundLayer))
        {
            Debug.DrawRay(new Vector3(transform.position.x, transform.position.y-0.2f, transform.position.z+1.5f),-transform.up*1000f,Color.red);        
            DistanceToGround = hit.distance;
        //    Debug.Log(DistanceToGround);
            if(DistanceToGround<2.0)
            {
                isOnGround = true;                
            }        
            else
            {
                isOnGround = false;
            }
        }
    }
    void HandleInvokes()
    {
        if(!isOnGround && isFirstTime) 
        {
            OnTakeOff.Invoke();
            isFirstTime = false;
        }
        else
        {
            if(isOnGround && !isFirstTime)
            {
                OnLanding.Invoke();
                isFirstTime = true;
            }
        }
    }
    void HandleInputs()
    {
        if (!isOnGround)
        {
            movement.x = Input.GetAxis("Horizontal");
            movement.y = Input.GetAxis("Vertical");          
            //   else
            if (Input.GetKey(KeyCode.R))
            {
                EnginePower -= EngineLift;
                if (EnginePower < 0)
                {
                    EnginePower = 0;
                }
            }
        }
        //Debug.Log(movement);
        if (Input.GetAxis("Throttle") > 0)
        {
            EnginePower += EngineLift;
        }
        else if(Input.GetAxis("Vertical")>0 && !isOnGround)
        {
            EnginePower = Mathf.Lerp(EnginePower, 17.5f,0.003f);
        }
        else if(Input.GetAxis("Throttle")<0.5f && !isOnGround)
        {
            EnginePower = Mathf.Lerp(EnginePower, 10f, 0.003f);
        }
          //Debug.Log(Input.GetAxis("Throttle"));
    }
    void Hover()
    {
        float upForce = 1 - Mathf.Clamp(vehicleRigid.transform.position.y / effectiveHeight, 0, 1);
        upForce = Mathf.Lerp(0, EnginePower, upForce) * vehicleRigid.mass;
        //Regidbody mass=100,drag=4,angular drag = 1 and use gravity
        vehicleRigid.AddRelativeForce(Vector3.up * upForce);
        Debug.Log(upForce); 
    }
    void VehicleTilting()
    {
        tilting.x = Mathf.Lerp(tilting.x, movement.x * TurntiltForce, Time.deltaTime);
        tilting.y = Mathf.Lerp(tilting.y, movement.y * ForwardTiltForce, Time.deltaTime);
        vehicleRigid.transform.rotation = Quaternion.Euler(tilting.y, vehicleRigid.transform.localEulerAngles.y, -tilting.x);
    }
    void VehicleMovement()
    {
        if (Input.GetAxis("Vertical") > 0)
        {
            vehicleRigid.AddRelativeForce(Vector3.left * Mathf.Max(0f, movement.y * ForwardForce * vehicleRigid.mass));
        }
        else
        {
            if (Input.GetAxis("Vertical") < 0)
            {
                vehicleRigid.AddRelativeForce(Vector3.right * Mathf.Max(0f, -movement.y * BackwardForce * vehicleRigid.mass));
            }
        }
        float turn = TurnForce * Mathf.Lerp(movement.x, movement.x * (TurnForcHelper - Mathf.Abs(movement.y)), Mathf.Max(0f, movement.y));
        turning = Mathf.Lerp(turning, turn, Time.fixedDeltaTime * TurnForce);
        vehicleRigid.AddRelativeTorque(0f, turning/20 * vehicleRigid.mass,0f);
      //  Debug.Log(turning * vehicleRigid.mass);
    }
}
