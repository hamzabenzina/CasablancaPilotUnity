// Casablanca 1:1 pilot - test-car driver.
// The car body is a Rigidbody (mass 1200 kg) with a BoxCollider sized from the extracted game
// prefab "Corolla_traffic" (2.05692 m wide x 1.2372 m high x 4.6428 m long).
// Each FixedUpdate the Rigidbody velocity is pointed at the current route waypoint (next graph
// node) at the configured cruise speed, and the body is rotated towards the travel direction.
// Constraints (set by PilotSceneBuilder): freeze position Y and rotations X/Z so the car stays
// glued to the flat road datum y = 0; gravity is off for the same reason.
using System.Collections.Generic;
using UnityEngine;

namespace CasablancaPilot
{
    public class PilotCarDriver : MonoBehaviour
    {
        public Rigidbody body;
        public float cruiseSpeedMps = 8f;
        public float waypointRadiusM = 0.35f;
        public float turnRateDegPerSec = 720f;

        [System.NonSerialized] public bool driving;
        [System.NonSerialized] public bool reachedEnd;
        [System.NonSerialized] public int targetIndex;
        [System.NonSerialized] public float distanceTravelledM;
        [System.NonSerialized] public float maxSpeedMps;
        [System.NonSerialized] public int fixedSteps;

        private readonly List<Vector3> _waypoints = new List<Vector3>();
        private Vector3 _lastPosition;

        public int WaypointCount { get { return _waypoints.Count; } }

        public void Begin(List<Vector3> waypoints, float speedMps)
        {
            _waypoints.Clear();
            if (waypoints != null) _waypoints.AddRange(waypoints);
            cruiseSpeedMps = speedMps;
            targetIndex = 1;
            distanceTravelledM = 0f;
            maxSpeedMps = 0f;
            fixedSteps = 0;
            reachedEnd = false;
            driving = false;
            if (body == null || _waypoints.Count < 2) return;

            Vector3 p0 = _waypoints[0];
            Vector3 dir = _waypoints[1] - p0;
            dir.y = 0f;
            if (dir.sqrMagnitude < 1e-8f) dir = Vector3.forward;
            Quaternion rot = Quaternion.LookRotation(dir.normalized, Vector3.up);

            body.velocity = Vector3.zero;
            body.angularVelocity = Vector3.zero;
            body.position = p0;
            body.rotation = rot;
            transform.position = p0;
            transform.rotation = rot;
            _lastPosition = p0;
            Physics.SyncTransforms();
            driving = true;
        }

        public void Stop()
        {
            driving = false;
            if (body != null)
            {
                body.velocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }
        }

        public static float HorizontalDistance(Vector3 a, Vector3 b)
        {
            float dx = a.x - b.x;
            float dz = a.z - b.z;
            return Mathf.Sqrt(dx * dx + dz * dz);
        }

        private void FixedUpdate()
        {
            if (!driving || body == null) return;

            fixedSteps++;
            Vector3 pos = body.position;
            distanceTravelledM += HorizontalDistance(pos, _lastPosition);
            _lastPosition = pos;

            // Advance over every waypoint already inside the arrival radius.
            while (targetIndex < _waypoints.Count &&
                   HorizontalDistance(pos, _waypoints[targetIndex]) <= waypointRadiusM)
            {
                targetIndex++;
            }
            if (targetIndex >= _waypoints.Count)
            {
                reachedEnd = true;
                driving = false;
                body.velocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
                return;
            }

            Vector3 to = _waypoints[targetIndex] - pos;
            to.y = 0f;
            if (to.sqrMagnitude < 1e-8f) return;
            Vector3 dir = to.normalized;

            body.velocity = dir * cruiseSpeedMps;
            Quaternion want = Quaternion.LookRotation(dir, Vector3.up);
            body.MoveRotation(Quaternion.RotateTowards(body.rotation, want, turnRateDegPerSec * Time.fixedDeltaTime));
            float sp = body.velocity.magnitude;
            if (sp > maxSpeedMps) maxSpeedMps = sp;
        }
    }
}
