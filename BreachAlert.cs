using UnityEngine;

public class BreachAlert : MonoBehaviour
{
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    public void PlayBreachSound()
    {
        Debug.Log("🚨 BREACH ALARM!");
        // AudioSource.PlayClipAtPoint(alarmClip, transform.position);
    }
    
    public void ShowBreachUI()
    {
        Debug.Log("📱 Showing breach notification");
    }
}