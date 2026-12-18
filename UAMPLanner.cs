//Zhu–Wei style pre-departure planning algorithm
//Discretize time
//Detect potential conflicts
//Build a conflict graph
//Assign departure times (conflict-free scheduling)
//Output trajectory start times for drones

using UnityEngine;
using System;
using System.Collections.Generic;



public class UAMPLanner : MonoBehaviour
{ 
    
    public List<UAMPredeparturePlanner> flights;

    public float safeDistance = 20f;

    public int maxSlots = 500;

    public float secondsPerSlot = 1f;

    void Start()
    {
        foreach (var f in flights)
            f.assignedSlot = -1;

        var graph = BuildConflictGraph(flights, safeDistance);

        AssignSlots(flights, graph, maxSlots);

        StartFlights();
    }

    void StartFlights()
    {
        foreach (var flight in flights)
        {
            float startTime = flight.assignedSlot * secondsPerSlot;
            StartCoroutine(StartDroneFlight(flight, startTime));
        }
    }

    System.Collections.IEnumerator StartDroneFlight(UAMPredeparturePlanner flight, float delay)
    {
        yield return new WaitForSeconds(delay);

        Debug.Log("Flight " + flight.id + " starting at slot " + flight.assignedSlot);

        UAMFlight drone = flight.drone.GetComponent<UAMFlight>();
        drone.BeginFlight(flight.pathWaypoints);
    }

    bool SpatialConflict(UAMPredeparturePlanner a, UAMPredeparturePlanner b, float safeDistance)
{
    float dist = Vector3.Distance(a.StartPos, b.StartPos);
    return dist < safeDistance;
}


bool TimeOverlap(int t1, int d1, int t2, int d2)
{
    return !(t1 + d1 <= t2 || t2 + d2 <= t1);
}
//graph of flights that cannot depart simultaneously
Dictionary<int, List<int>> BuildConflictGraph(List<UAMPredeparturePlanner> flights, float safeDistance)
{
    Dictionary<int, List<int>> graph = new Dictionary<int, List<int>>();

    foreach (var f in flights)
        graph[f.id] = new List<int>();

    for (int i = 0; i < flights.Count; i++)
    {
        for (int j = i + 1; j < flights.Count; j++)
        {
            if (SpatialConflict(flights[i], flights[j], safeDistance))
            {
                graph[flights[i].id].Add(flights[j].id);
                graph[flights[j].id].Add(flights[i].id);
            }
        }
    }
    return graph;
}

//Greedy conflict resolution: Flights are processed in requested departure order. If conflict occurs, shift time forward.
void AssignSlots(List<UAMPredeparturePlanner> flights,
                 Dictionary<int,List<int>> graph,
                 int maxSlots)
{
    flights.Sort((a,b)=>a.requestedSlot.CompareTo(b.requestedSlot));

    foreach (var flight in flights)
    {
        int slot = flight.requestedSlot;

        bool conflict;

        do
        {
            conflict = false;

            foreach (var other in flights)
            {
                if (other.id == flight.id) continue;
                if (other.assignedSlot < 0) continue;

                if (graph[flight.id].Contains(other.id))
                {
                    if (TimeOverlap(slot, flight.duration,
                                    other.assignedSlot, other.duration))
                    {
                        conflict = true;
                        slot++;
                        break;
                    }
                }
            }

        } while (conflict && slot < maxSlots);

        flight.assignedSlot = slot;
    }
}   

}
    