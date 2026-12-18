using System;
using System.Collections.Generic;
using UnityEngine;

//Two flights conflict if: Their time intervals overlap  or Their distance < safety threshold

[Serializable]
public class UAMPredeparturePlanner
{
   public int id;

    public int requestedSlot;
    public int assignedSlot;

    public int duration;

    public GameObject drone;   // Reference to drone object

    public Transform startWaypoint;
    public Transform endWaypoint;

    public List<Transform> pathWaypoints;

    public Vector3 StartPos => startWaypoint.position;
    public Vector3 EndPos => endWaypoint.position;
}
