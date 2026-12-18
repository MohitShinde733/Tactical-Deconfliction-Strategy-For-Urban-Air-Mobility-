using UnityEngine;

public class UATController : MonoBehaviour
{
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        
    }

    // Update is called once per frame
    void Update()
    {
        float z=Input.GetAxis("Horizontal")*Time.deltaTime*5;
        float x=Input.GetAxis("Vertical")*Time.deltaTime*5;      
        float y=Input.GetAxis("Throttle")*Time.deltaTime*5;
        transform.Translate(x,y,z);
        float roll = Input.GetAxis("Yaw")*Time.deltaTime*5;
        transform.Rotate(0,roll,0);
        Debug.Log(x); 
    }
}
