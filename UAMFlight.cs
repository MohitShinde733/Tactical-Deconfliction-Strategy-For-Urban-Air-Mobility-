using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class UAMFlight : MonoBehaviour
{
    //For drone movement
    public float speed = 5f;

    public void BeginFlight(List<Transform> waypoints)
    {
        StartCoroutine(FlyPath(waypoints));
    }

    IEnumerator FlyPath(List<Transform> waypoints)
    {
        foreach (var wp in waypoints)
        {
            while (Vector3.Distance(transform.position, wp.position) > 0.5f)
            {
                transform.position = Vector3.MoveTowards(
                    transform.position,
                    wp.position,
                    speed * Time.deltaTime);

                yield return null;
            }
        }
    }
    //Use Unity's NAVMeshAgent
}
//FUTURE EXTENSIONS
//Dynamic airspace reservation
//Add temporary no-fly zones.
//4D trajectory conflicts
//Check conflicts along the entire path, not only start positions.
//Velocity smoothing
//Ensure drones don’t exceed acceleration limits.
//Conflict graph coloring
//Use graph coloring algorithms to improve scheduling.