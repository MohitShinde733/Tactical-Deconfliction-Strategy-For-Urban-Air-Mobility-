using System;
using System.Collections.Generic;
using UnityEngine;

namespace UAM.DynamicGeofencing
{
    /// <summary>
    /// Rounds a line-of-sight-safe waypoint path without changing its endpoints.
    /// Every generated curve segment must pass the supplied safety test. If a
    /// curve bulges into a building, terrain, or active geofence, the original
    /// straight segment is retained instead.
    /// </summary>
    public static class SafePathSmoother
    {
        private const float CentripetalAlpha = 0.5f;

        public static List<Vector3> RoundCorners(
            IReadOnlyList<Vector3> waypoints,
            Func<Vector3, Vector3, bool> isSegmentSafe,
            int samplesPerSegment)
        {
            if (waypoints == null || waypoints.Count < 3 || isSegmentSafe == null)
                return waypoints == null ? new List<Vector3>() : new List<Vector3>(waypoints);

            samplesPerSegment = Mathf.Max(2, samplesPerSegment);
            List<Vector3> result = new List<Vector3> { waypoints[0] };

            Vector3 startPad = waypoints[0] + (waypoints[0] - waypoints[1]);
            Vector3 endPad = waypoints[waypoints.Count - 1] +
                             (waypoints[waypoints.Count - 1] - waypoints[waypoints.Count - 2]);

            for (int i = 0; i < waypoints.Count - 1; i++)
            {
                Vector3 p0 = i == 0 ? startPad : waypoints[i - 1];
                Vector3 p1 = waypoints[i];
                Vector3 p2 = waypoints[i + 1];
                Vector3 p3 = i + 2 < waypoints.Count ? waypoints[i + 2] : endPad;

                List<Vector3> curve = CreateCentripetalSegment(p0, p1, p2, p3, samplesPerSegment);
                if (!IsSafePolyline(curve, isSegmentSafe))
                {
                    // The simplifier has already proved this direct segment safe.
                    curve = CreateStraightSegment(p1, p2, samplesPerSegment);
                }

                for (int sample = 1; sample < curve.Count; sample++)
                    result.Add(curve[sample]);
            }

            return result;
        }

        private static List<Vector3> CreateCentripetalSegment(
            Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3, int samples)
        {
            float t0 = 0f;
            float t1 = t0 + KnotDelta(p0, p1);
            float t2 = t1 + KnotDelta(p1, p2);
            float t3 = t2 + KnotDelta(p2, p3);
            List<Vector3> result = new List<Vector3>(samples + 1);

            for (int sample = 0; sample <= samples; sample++)
            {
                float t = Mathf.Lerp(t1, t2, sample / (float)samples);
                Vector3 a1 = Interpolate(p0, p1, t0, t1, t);
                Vector3 a2 = Interpolate(p1, p2, t1, t2, t);
                Vector3 a3 = Interpolate(p2, p3, t2, t3, t);
                Vector3 b1 = Interpolate(a1, a2, t0, t2, t);
                Vector3 b2 = Interpolate(a2, a3, t1, t3, t);
                result.Add(Interpolate(b1, b2, t1, t2, t));
            }

            return result;
        }

        private static Vector3 Interpolate(Vector3 a, Vector3 b, float start, float end, float t)
        {
            float denominator = end - start;
            if (Mathf.Abs(denominator) < 0.0001f)
                return a;

            return ((end - t) / denominator) * a + ((t - start) / denominator) * b;
        }

        private static float KnotDelta(Vector3 a, Vector3 b)
        {
            return Mathf.Max(Mathf.Pow(Vector3.Distance(a, b), CentripetalAlpha), 0.0001f);
        }

        private static List<Vector3> CreateStraightSegment(Vector3 start, Vector3 end, int samples)
        {
            List<Vector3> result = new List<Vector3>(samples + 1);
            for (int sample = 0; sample <= samples; sample++)
                result.Add(Vector3.Lerp(start, end, sample / (float)samples));
            return result;
        }

        private static bool IsSafePolyline(IReadOnlyList<Vector3> points, Func<Vector3, Vector3, bool> isSegmentSafe)
        {
            for (int i = 0; i < points.Count - 1; i++)
            {
                if (!isSegmentSafe(points[i], points[i + 1]))
                    return false;
            }

            return true;
        }
    }
}
