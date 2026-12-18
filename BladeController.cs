////////////////////////
// Name: BladeController
// Author: Archana
// Date: 30 / 12 / 2025
////////////////////////

using UnityEngine;
using System.Collections;
using System.Collections.Generic;
//Attach this script to the Rotor blades

public class BladeController : MonoBehaviour
{
    
    public enum Axis { x,y,z}
    public Axis rotationAxis;
    private float bladeSpeed;
     public bool inverseRotation = false;
    private Vector3 Rotation;
    float rotateDegree;
    public float BladeSpeed
    {
        get
        {
            return bladeSpeed;
        }
        set
        {
            bladeSpeed = Mathf.Clamp(value, 0, 3000);
           // Debug.Log(bladeSpeed);
        }
    }
   
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {        
        Rotation = transform.localEulerAngles;                
    }

    // Update is called once per frame
    void Update()
    {
        //bladeSpeed = 150;
       // Debug.Log(bladeSpeed);
        if (inverseRotation)
            rotateDegree -= bladeSpeed * Time.deltaTime;
        else
            rotateDegree += bladeSpeed * Time.deltaTime;
        //rotateDegree = rotateDegree%360;
    //    Debug.Log(rotateDegree);
        switch(rotationAxis)
        {
            //Debug.Log(rotationAxis);
            case Axis.y:
                transform.localRotation = Quaternion.Euler(Rotation.x, rotateDegree, Rotation.z);
                break;
            case Axis.z:
                transform.localRotation = Quaternion.Euler(Rotation.x, Rotation.y,rotateDegree);
                break;
            default:
                transform.localRotation = Quaternion.Euler(rotateDegree,Rotation.y,Rotation.z);
                break;
        }        
    }
}
