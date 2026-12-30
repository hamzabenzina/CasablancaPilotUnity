// Casablanca 1:1 pilot - chase camera (rigid follow, no smoothing, uses unscaled-friendly transform reads).
using UnityEngine;

namespace CasablancaPilot
{
    public class PilotCameraFollow : MonoBehaviour
    {
        public Transform target;
        public Vector3 offset = new Vector3(0f, 6f, -11f);       // in the car's local space (+Z = car forward)
        public Vector3 lookOffset = new Vector3(0f, 1.1f, 2.5f);  // look slightly ahead of the car

        private void LateUpdate()
        {
            if (target == null) return;
            transform.position = target.position + target.rotation * offset;
            Vector3 lookAt = target.position + target.rotation * lookOffset;
            Vector3 dir = lookAt - transform.position;
            if (dir.sqrMagnitude > 1e-6f)
            {
                transform.rotation = Quaternion.LookRotation(dir, Vector3.up);
            }
        }

        public void Snap()
        {
            if (target == null) return;
            transform.position = target.position + target.rotation * offset;
            Vector3 lookAt = target.position + target.rotation * lookOffset;
            Vector3 dir = lookAt - transform.position;
            if (dir.sqrMagnitude > 1e-6f) transform.rotation = Quaternion.LookRotation(dir, Vector3.up);
        }
    }
}
