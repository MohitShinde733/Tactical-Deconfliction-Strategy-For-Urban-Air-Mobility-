////////////////////////
// Name: BrownianMotionController
// Author: Archana
// Date: 30 / 12 / 2025
////////////////////////
using UnityEngine;
using Klak.Motion;
using DG.Tweening;
public class BrownianMotionController : MonoBehaviour
{
    private BrownianMotion motionController;
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        motionController = GetComponent<BrownianMotion>();
        motionController.positionFrequency = 0;
        motionController.rotationFrequency = 0;
    }

    // Update is called once per frame
    void Update()
    {
        
    }
    public void StartMotion()
    {
        DOTween.To(Starting, 0, 0.1f, 3);
    }
    void Starting(float value)
    {
        motionController.positionFrequency = value;
        motionController.rotationFrequency = value;
       // Debug.Log(motionController.positionFrequency);
    }
    public void StopMotion()
    {
        DOTween.To(Stopping,motionController.positionFrequency,0, 1);
        
    }
    void Stopping(float value)
    {
        motionController.positionFrequency = value;
        motionController.rotationFrequency = value;
    }
}
