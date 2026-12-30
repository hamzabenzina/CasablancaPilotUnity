// Casablanca 1:1 pilot - automated Unity play-mode test runner (Unity 2022.3.62f2, built-in render pipeline compatible).
//
// Runs automatically when the generated scene Assets/Pilot/Scenes/PilotTest.unity enters Play mode:
//   setup    : references, layer indices (0/8/13/21 only, no layer names assumed), road mask 13|21, colliders, ground
//   geometry : imported mesh bounds (also detects/corrects OBJ X-mirroring in the editor), measured lane-width gate
//   raycasts : dense downward rays on the carriageway (centreline + lane offsets), off-road rays (no road hit,
//              sidewalk top at +0.247 m), ground rays under the sidewalk
//   graph    : node count, nextPoints/gpsPoints references (nextPoints priority, never both lists for a pair),
//              edge lengths <= 15 m, node height = road datum, JSON consistency (confirmed TrafficPoint fields only)
//   A*       : forward 0 -> goal and backward goal -> 0 over nextPoints + gpsPoints, cross-checked against Dijkstra
//   drive    : Rigidbody test car (extracted Corolla_traffic BoxCollider 2.05692 x 1.2372 x 4.6428 m, 1200 kg)
//              follows the A* path at 8 m/s (timeScale 8) in both directions, sampled every FixedUpdate:
//              downward ray from the car, |hit.y - road datum| <= 0.03 m, lateral clearance >= 0.10 m
// Result: [PILOT-TEST] log lines + persistentDataPath/PilotTest/pilot_test_result.json + OnGUI overlay.
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace CasablancaPilot
{
    public class PilotTestRunner : MonoBehaviour
    {
        // ---- references wired by PilotSceneBuilder (never relies on layer names or unknown runtime fields) ----
        public PilotNetwork network;
        public PilotCarDriver carDriver;
        public PilotCameraFollow cameraFollow;
        public GameObject groundObject;
        public GameObject carriagewayObject;
        public GameObject sidewalkObject;
        public GameObject curbObject;
        public GameObject markingsObject;

        // ---- JSON copies embedded by PilotSceneBuilder from Assets/Pilot/Data ----
        public string configJson;
        public string roadJson;
        public string carJson;
        public string meshesJson;
        public string nodesJson;

        public bool autoStart = true;
        public bool showGui = true;
        public string outputSubfolder = "PilotTest";

        private PilotTestConfigDto _config;
        private PilotUnityRoadDto _road;
        private PilotUnityCarDto _carDto;
        private PilotUnityMeshesDto _meshes;
        private TpDocDto _tpDoc;
        private PilotTestResultDto _result;
        private PilotPathResult _fwdPath;
        private PilotPathResult _bwdPath;

        private float _mpu = 1f;
        private float _startedAtRealtime;
        private string _status = "IDLE";
        private string _phase = "";
        private bool _statusIsFail;
        private readonly List<Vector2> _centrelineM = new List<Vector2>();

        public PilotTestResultDto Result { get { return _result; } }
        public string Status { get { return _status; } }

        // ------------------------------------------------------------------ lifecycle
        private void Start()
        {
            if (autoStart) StartCoroutine(RunAll());
        }

        private IEnumerator RunAll()
        {
            _result = new PilotTestResultDto();
            _result.started_utc = DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ssZ");
            _result.unity_version = Application.unityVersion;
            _result.platform = Application.platform.ToString();
            _result.scene_name = SceneManager.GetActiveScene().name;
            _result.data_persistent_path = Application.persistentDataPath;
            _result.check_count = 0;
            _result.check_failed = 0;
            _startedAtRealtime = Time.realtimeSinceStartup;
            _status = "RUNNING";
            _statusIsFail = false;
            _phase = "loading inputs";

            try
            {
                LoadInputs();
            }
            catch (Exception ex)
            {
                Check("setup", "inputs_loaded", false, ex.Message);
                Finish();
                yield break;
            }
            Check("setup", "inputs_loaded", true,
                "config, road, car, meshes and TrafficPoint JSON parsed; Unity " + Application.unityVersion +
                " on " + Application.platform + "; scene '" + _result.scene_name + "'");

            float previousScale = Time.timeScale;
            Time.timeScale = _config.time_scale;
            _result.time_scale = _config.time_scale;

            // The test car is hidden for the static ray sweeps so it can never block a ground ray.
            bool carWasActive = carDriver != null && carDriver.gameObject.activeSelf;
            if (carDriver != null) carDriver.gameObject.SetActive(false);
            Physics.SyncTransforms();

            _phase = "static checks";
            bool staticOk = false;
            try
            {
                staticOk = RunStaticChecks();
            }
            catch (Exception ex)
            {
                staticOk = false;
                Check("static", "exception", false, ex.Message + " | " + FirstLine(ex.StackTrace));
            }

            float simStart = Time.time;
            if (staticOk)
            {
                if (carDriver != null) carDriver.gameObject.SetActive(carWasActive);
                _phase = "physics settle";
                yield return new WaitForFixedUpdate();
                yield return new WaitForFixedUpdate();
                Physics.SyncTransforms();
                _phase = "drive tests";
                yield return RunDriveChecks();
            }
            else
            {
                if (carDriver != null) carDriver.gameObject.SetActive(carWasActive);
                _result.drive_forward = SkippedDrive("drive_forward_0_to_goal");
                _result.drive_backward = SkippedDrive("drive_backward_goal_to_0");
                Check("drive", "skipped", false, "drive tests were not run because the static checks failed");
            }
            _result.total_simulated_seconds = Time.time - simStart;
            Time.timeScale = previousScale;
            Finish();
        }

        private void LoadInputs()
        {
            if (string.IsNullOrEmpty(configJson)) throw new Exception("configJson is empty (scene was not built by Tools/Casablanca Pilot/Create Test Scene)");
            if (string.IsNullOrEmpty(roadJson)) throw new Exception("roadJson is empty");
            if (string.IsNullOrEmpty(carJson)) throw new Exception("carJson is empty");
            if (string.IsNullOrEmpty(meshesJson)) throw new Exception("meshesJson is empty");
            if (string.IsNullOrEmpty(nodesJson)) throw new Exception("nodesJson is empty");
            _config = JsonUtility.FromJson<PilotTestConfigDto>(configJson);
            _road = JsonUtility.FromJson<PilotUnityRoadDto>(roadJson);
            _carDto = JsonUtility.FromJson<PilotUnityCarDto>(carJson);
            _meshes = JsonUtility.FromJson<PilotUnityMeshesDto>(meshesJson);
            _tpDoc = JsonUtility.FromJson<TpDocDto>(nodesJson);
            if (_config == null || _config.lanes <= 0 || _config.expected_node_count <= 0) throw new Exception("pilot_test_config.json did not parse");
            if (_config.metres_per_unit <= 0f) throw new Exception("metres_per_unit must be > 0");
            _mpu = _config.metres_per_unit;
            if (_road == null || _road.centreline_m == null || _road.centreline_m.Count < 2) throw new Exception("pilot_unity_road.json did not parse");
            if (_carDto == null || _carDto.width_m <= 0f || _carDto.length_m <= 0f) throw new Exception("pilot_unity_car.json did not parse");
            if (_meshes == null || _meshes.meshes == null || _meshes.meshes.Count != 4) throw new Exception("pilot_unity_meshes.json did not parse");
            if (_tpDoc == null || _tpDoc.nodes == null || _tpDoc.nodes.Count == 0) throw new Exception("pilot_traffic_points.json did not parse");
            _centrelineM.Clear();
            for (int i = 0; i < _road.centreline_m.Count; i++)
            {
                _centrelineM.Add(new Vector2(_road.centreline_m[i].x, _road.centreline_m[i].z));
            }
        }

        private void Finish()
        {
            int failed = 0;
            if (_result.checks != null)
            {
                for (int i = 0; i < _result.checks.Count; i++) if (!_result.checks[i].pass) failed++;
            }
            _result.check_count = _result.checks != null ? _result.checks.Count : 0;
            _result.check_failed = failed;
            bool astarOk = _result.astar_forward != null && _result.astar_forward.pass &&
                           _result.astar_backward != null && _result.astar_backward.pass;
            bool geomOk = _result.geometry != null && _result.geometry.pass;
            bool driveOk = _result.drive_forward != null && _result.drive_forward.pass &&
                           _result.drive_backward != null && _result.drive_backward.pass;
            bool ok = failed == 0 && astarOk && geomOk && driveOk;
            _result.pass = ok;
            _result.status = ok ? "PASS" : "FAIL";
            _result.finished_utc = DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ssZ");
            _result.total_realtime_seconds = Time.realtimeSinceStartup - _startedAtRealtime;
            _result.summary = string.Format(
                "checks {0}/{1} passed; A* forward {2} m ({3} iters), backward {4} m ({5} iters); drive forward {6}, backward {7}; geometry rays {8} failures",
                _result.check_count - failed, _result.check_count,
                _result.astar_forward != null && _result.astar_forward.found ? _result.astar_forward.cost_m.ToString("F4") : "n/a",
                _result.astar_forward != null ? _result.astar_forward.iterations : -1,
                _result.astar_backward != null && _result.astar_backward.found ? _result.astar_backward.cost_m.ToString("F4") : "n/a",
                _result.astar_backward != null ? _result.astar_backward.iterations : -1,
                _result.drive_forward != null && _result.drive_forward.pass ? "PASS" : "FAIL",
                _result.drive_backward != null && _result.drive_backward.pass ? "PASS" : "FAIL",
                _result.geometry != null ? _result.geometry.geometry_ray_failures : -1);
            _status = _result.status;
            _statusIsFail = !ok;
            _phase = "done";
            try
            {
                string dir = Path.Combine(Application.persistentDataPath, string.IsNullOrEmpty(outputSubfolder) ? "PilotTest" : outputSubfolder);
                Directory.CreateDirectory(dir);
                string path = Path.Combine(dir, "pilot_test_result.json");
                _result.result_file = path;
                File.WriteAllText(path, JsonUtility.ToJson(_result, true), new UTF8Encoding(false));
            }
            catch (Exception ex)
            {
                _status = "FAIL";
                _statusIsFail = true;
                _result.pass = false;
                _result.status = "FAIL";
                _result.summary = "result file could not be written: " + ex.Message + " | " + _result.summary;
                Debug.LogError("[PILOT-TEST] RESULT FAIL - could not write result file: " + ex);
                return;
            }
            if (_result.pass)
            {
                Debug.Log("[PILOT-TEST] RESULT PASS - " + _result.summary + " - file: " + _result.result_file);
            }
            else
            {
                Debug.LogError("[PILOT-TEST] RESULT FAIL - " + _result.summary + " - file: " + _result.result_file);
            }
        }

        private PilotDriveDto SkippedDrive(string name)
        {
            PilotDriveDto d = new PilotDriveDto();
            d.name = name;
            d.pass = false;
            d.detail = "skipped (static checks failed)";
            return d;
        }

        private static string FirstLine(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            int i = s.IndexOf('\n');
            return i < 0 ? s : s.Substring(0, i);
        }

        // ------------------------------------------------------------------ helpers
        private float Units(double metres) { return (float)(metres / _mpu); }
        private double Metres(double units) { return units * (double)_mpu; }

        private bool Check(string group, string name, bool pass, string detail)
        {
            PilotCheckDto c = new PilotCheckDto();
            c.group = group;
            c.name = name;
            c.pass = pass;
            c.detail = detail ?? "";
            if (_result.checks == null) _result.checks = new List<PilotCheckDto>();
            _result.checks.Add(c);
            if (pass) Debug.Log("[PILOT-TEST] PASS " + group + "/" + name + ": " + c.detail);
            else Debug.LogError("[PILOT-TEST] FAIL " + group + "/" + name + ": " + c.detail);
            return pass;
        }

        private static GameObject FindObject(string name)
        {
            GameObject go = GameObject.Find(name);
            return go;
        }

        private PilotMeshMetaDto FindMeshMeta(string key)
        {
            if (_meshes == null || _meshes.meshes == null) return null;
            for (int i = 0; i < _meshes.meshes.Count; i++)
            {
                if (_meshes.meshes[i] != null && _meshes.meshes[i].key == key) return _meshes.meshes[i];
            }
            return null;
        }

        private static bool AllRenderersOnLayer(GameObject go, int layer)
        {
            if (go == null || go.layer != layer) return false;
            Renderer[] rs = go.GetComponentsInChildren<Renderer>(true);
            for (int i = 0; i < rs.Length; i++) if (rs[i].gameObject.layer != layer) return false;
            return true;
        }

        private bool RayDownM(float xMetres, float zMetres, int mask, out RaycastHit hit)
        {
            float y0 = (float)(_config.road_surface_y_m / _mpu);
            Vector3 origin = new Vector3((float)(xMetres / _mpu), y0 + (float)(_config.ray_start_above_m / _mpu), (float)(zMetres / _mpu));
            return Physics.Raycast(origin, Vector3.down, out hit, (float)(_config.ray_max_dist_m / _mpu), mask, QueryTriggerInteraction.Ignore);
        }

        private static float PolylineLength(List<Vector2> pts)
        {
            float t = 0f;
            for (int i = 0; i < pts.Count - 1; i++) t += Vector2.Distance(pts[i], pts[i + 1]);
            return t;
        }

        private static void PointAndTangentAt(List<Vector2> pts, float s, out Vector2 pos, out Vector2 tan)
        {
            float cum = 0f;
            pos = pts[0];
            tan = Vector2.right;
            for (int i = 0; i < pts.Count - 1; i++)
            {
                Vector2 a = pts[i];
                Vector2 b = pts[i + 1];
                float len = Vector2.Distance(a, b);
                if (s <= cum + len || i == pts.Count - 2)
                {
                    float t = len > 1e-6f ? Mathf.Clamp01((s - cum) / len) : 0f;
                    pos = a + (b - a) * t;
                    if (len > 1e-6f) tan = (b - a) / len;
                    return;
                }
                cum += len;
            }
        }

        private static float ClosestDistanceToPolyline(List<Vector2> pts, Vector2 p)
        {
            float best = float.MaxValue;
            for (int i = 0; i < pts.Count - 1; i++)
            {
                Vector2 a = pts[i];
                Vector2 b = pts[i + 1];
                Vector2 ab = b - a;
                float l2 = ab.sqrMagnitude;
                float t = l2 > 1e-12f ? Mathf.Clamp01(Vector2.Dot(p - a, ab) / l2) : 0f;
                Vector2 q = a + ab * t;
                float d = Vector2.Distance(p, q);
                if (d < best) best = d;
            }
            return best;
        }

        // ------------------------------------------------------------------ static checks (orchestrator)
        private bool RunStaticChecks()
        {
            bool ok = true;
            ok = CheckSceneSetupAndLayers() && ok;
            ok = CheckGraph() && ok;
            ok = CheckAStar() && ok;
            ok = CheckGeometryAndRays() && ok;
            ok = CheckCarFit() && ok;
            return ok;
        }

        // ------------------------------------------------------------------ setup: references, layers, mask, colliders, ground, meshes
        private bool CheckSceneSetupAndLayers()
        {
            bool ok = true;
            if (network == null)
            {
                GameObject ngo = FindObject("CityLifeSystem");
                if (ngo != null) network = ngo.GetComponent<PilotNetwork>();
            }
            if (carDriver == null)
            {
                GameObject cgo = FindObject("TestCar");
                if (cgo != null) carDriver = cgo.GetComponent<PilotCarDriver>();
            }
            if (carriagewayObject == null) carriagewayObject = FindObject("Road_Carriageway");
            if (sidewalkObject == null) sidewalkObject = FindObject("Road_Sidewalk");
            if (curbObject == null) curbObject = FindObject("Road_Curb");
            if (markingsObject == null) markingsObject = FindObject("Road_Markings");
            if (groundObject == null) groundObject = FindObject("Ground");

            ok = Check("setup", "references_present",
                network != null && carDriver != null && carriagewayObject != null && sidewalkObject != null &&
                curbObject != null && markingsObject != null && groundObject != null,
                "network, car driver, carriageway, sidewalk, curb, markings and ground objects resolved") && ok;
            if (!ok && (network == null || carDriver == null || carriagewayObject == null || sidewalkObject == null ||
                        curbObject == null || markingsObject == null || groundObject == null))
            {
                return false;
            }

            // layer indices only (names are unknown / runtime-only and never referenced)
            bool layersOk = AllRenderersOnLayer(carriagewayObject, _config.layer_road) &&
                            AllRenderersOnLayer(sidewalkObject, _config.layer_sidewalk) &&
                            AllRenderersOnLayer(curbObject, _config.layer_sidewalk) &&
                            AllRenderersOnLayer(markingsObject, _config.layer_ground) &&
                            AllRenderersOnLayer(groundObject, _config.layer_ground) &&
                            carDriver.gameObject.layer == _config.layer_ground;
            ok = Check("setup", "layers_indices", layersOk && _config.layer_road == 13 && _config.layer_sidewalk == 8 &&
                _config.layer_ground == 0 && _config.layer_bridge == 21 && _config.layer_reserved_unused == 10,
                string.Format("carriageway layer {0} (expect 13), sidewalk {1} / curb {2} (expect 8), markings {3} / ground {4} / car {5} (expect 0)",
                    carriagewayObject.layer, sidewalkObject.layer, curbObject.layer, markingsObject.layer, groundObject.layer, carDriver.gameObject.layer)) && ok;

            int computedMask = (1 << _config.layer_road) | (1 << _config.layer_bridge);
            bool maskOk = computedMask == _config.road_mask && _config.road_mask == 2105344 &&
                          (_config.road_mask & (1 << _config.layer_ground)) == 0 &&
                          _config.original_route_road_mask_incl_ground == _config.road_mask &&
                          (_config.original_route_road_mask_incl_ground & (1 << _config.layer_ground)) != 0;
            ok = Check("setup", "road_mask_13_or_21", maskOk,
                string.Format("computed (1<<13)|(1<<21) = {0}; config road_mask {1}; ground bit absent; original route mask incl. layer 0 = {2} (not used for raycasts)",
                    computedMask, _config.road_mask, _config.original_route_road_mask_incl_ground)) && ok;

            // colliders: MeshCollider on carriageway/sidewalk/curb, none on markings, BoxCollider on ground
            Collider[] cwCols = carriagewayObject.GetComponentsInChildren<Collider>(true);
            Collider[] swCols = sidewalkObject.GetComponentsInChildren<Collider>(true);
            Collider[] cbCols = curbObject.GetComponentsInChildren<Collider>(true);
            Collider[] mkCols = markingsObject.GetComponentsInChildren<Collider>(true);
            Collider[] grCols = groundObject.GetComponentsInChildren<Collider>(true);
            bool cwOk = cwCols.Length == 1 && cwCols[0] is MeshCollider && cwCols[0].enabled && !cwCols[0].isTrigger &&
                        ((MeshCollider)cwCols[0]).sharedMesh != null && !((MeshCollider)cwCols[0]).convex;
            bool swOk = swCols.Length == 1 && swCols[0] is MeshCollider && swCols[0].enabled && ((MeshCollider)swCols[0]).sharedMesh != null;
            bool cbOk = cbCols.Length == 1 && cbCols[0] is MeshCollider && cbCols[0].enabled && ((MeshCollider)cbCols[0]).sharedMesh != null;
            bool mkOk = mkCols.Length == 0;
            bool grOk = grCols.Length >= 1 && grCols[0].enabled;
            ok = Check("setup", "colliders", cwOk && swOk && cbOk && mkOk && grOk,
                string.Format("colliders: carriageway {0} (MeshCollider non-convex), sidewalk {1}, curb {2}, markings {3} (must be 0), ground {4}",
                    cwCols.Length, swCols.Length, cbCols.Length, mkCols.Length, grCols.Length)) && ok;

            // ground: 5550 x 3200 m window, top surface at ground_top_y_m (-0.02 m)
            Renderer grRend = groundObject.GetComponentInChildren<Renderer>(true);
            bool groundOk = false;
            string groundDetail = "ground renderer missing";
            if (grRend != null)
            {
                Bounds gb = grRend.bounds;
                double topM = Metres(gb.max.y);
                double sizeX = Metres(gb.size.x);
                double sizeZ = Metres(gb.size.z);
                double cx = Metres(gb.center.x);
                double cz = Metres(gb.center.z);
                double expCx = (_config.world_x0_m + _config.world_x1_m) * 0.5;
                double expCz = (_config.world_z0_m + _config.world_z1_m) * 0.5;
                groundOk = Math.Abs(topM - _config.ground_top_y_m) <= 0.005 &&
                           Math.Abs(sizeX - (_config.world_x1_m - _config.world_x0_m)) <= 0.05 &&
                           Math.Abs(sizeZ - (_config.world_z1_m - _config.world_z0_m)) <= 0.05 &&
                           Math.Abs(cx - expCx) <= 0.05 && Math.Abs(cz - expCz) <= 0.05;
                groundDetail = string.Format("ground top y {0:F3} m (expect {1:F3}), size {2:F1} x {3:F1} m, centre ({4:F1}, {5:F1}) m",
                    topM, _config.ground_top_y_m, sizeX, sizeZ, cx, cz);
            }
            ok = Check("setup", "ground_plane_window", groundOk, groundDetail) && ok;

            // imported meshes: bounds orientation (catches OBJ X-mirroring), triangles, area, layer, collider
            ok = CheckSceneMesh("carriageway", carriagewayObject) && ok;
            ok = CheckSceneMesh("markings", markingsObject) && ok;
            ok = CheckSceneMesh("sidewalk", sidewalkObject) && ok;
            ok = CheckSceneMesh("curb", curbObject) && ok;
            return ok;
        }

        // Sum of |cross.y| / 2 over all triangles of a readable mesh (horizontal projected area in units^2).
        private static double MeshAreaUp(Mesh mesh, out double maxAbsY)
        {
            maxAbsY = 0.0;
            if (mesh == null) return 0.0;
            Vector3[] v = mesh.vertices;
            int[] t = mesh.triangles;
            double area = 0.0;
            for (int i = 0; i + 2 < t.Length; i += 3)
            {
                Vector3 a = v[t[i]];
                Vector3 b = v[t[i + 1]];
                Vector3 c = v[t[i + 2]];
                Vector3 cr = Vector3.Cross(b - a, c - a);
                area += Math.Abs(cr.y) * 0.5;
                double ay = Math.Abs(a.y);
                double by = Math.Abs(b.y);
                double cy = Math.Abs(c.y);
                if (ay > maxAbsY) maxAbsY = ay;
                if (by > maxAbsY) maxAbsY = by;
                if (cy > maxAbsY) maxAbsY = cy;
            }
            return area;
        }


        private static double MeshSurfaceArea(Mesh mesh)
        {
            if (mesh == null) return 0.0;
            Vector3[] vertices = mesh.vertices;
            int[] triangles = mesh.triangles;
            double area = 0.0;

            for (int i = 0; i + 2 < triangles.Length; i += 3)
        {
            Vector3 a = vertices[triangles[i]];
            Vector3 b = vertices[triangles[i + 1]];
            Vector3 c = vertices[triangles[i + 2]];
            area += Vector3.Cross(b - a, c - a).magnitude * 0.5;
        }

            return area;
        }

        

        private bool CheckSceneMesh(string key, GameObject go)
        {
            PilotMeshMetaDto meta = FindMeshMeta(key);
            if (meta == null) return Check("geometry", "mesh_" + key, false, "mesh metadata missing for '" + key + "'");
            MeshFilter mf = go.GetComponentInChildren<MeshFilter>(true);
            Renderer rend = go.GetComponentInChildren<Renderer>(true);
            Mesh mesh = mf != null ? mf.sharedMesh : null;
            if (mesh == null || rend == null)
            {
                return Check("geometry", "mesh_" + key, false, "MeshFilter / MeshRenderer / Mesh missing on " + go.name);
            }
            if (meta.bounds_min_m == null || meta.bounds_max_m == null || meta.bounds_min_m.Length != 3 || meta.bounds_max_m.Length != 3)
            {
                return Check("geometry", "mesh_" + key, false, "mesh metadata bounds malformed for '" + key + "'");
            }
            int tris = mesh.triangles.Length / 3;
            Bounds wb = rend.bounds;
            double dxMin = Metres(wb.min.x) - meta.bounds_min_m[0];
            double dxMax = Metres(wb.max.x) - meta.bounds_max_m[0];
            double dyMin = Metres(wb.min.y) - meta.bounds_min_m[1];
            double dymax = Metres(wb.max.y) - meta.bounds_max_m[1];
            double dzMin = Metres(wb.min.z) - meta.bounds_min_m[2];
            double dzMax = Metres(wb.max.z) - meta.bounds_max_m[2];
            bool boundsOk = Math.Abs(dxMin) <= 0.01 && Math.Abs(dxMax) <= 0.01 && Math.Abs(dyMin) <= 0.01 &&
                            Math.Abs(dymax) <= 0.01 && Math.Abs(dzMin) <= 0.01 && Math.Abs(dzMax) <= 0.01;
            double maxAbsY;
            double areaUnits = MeshSurfaceArea(mesh);
            
            double areaM2 = areaUnits * (double)_mpu * (double)_mpu;
            bool areaOk = meta.area_m2 > 0.0 && Math.Abs(areaM2 - meta.area_m2) / meta.area_m2 <= 0.005;
            bool trisOk = tris == meta.triangles;
            bool layerOk = AllRenderersOnLayer(go, meta.layer_index);
            Collider[] cols = go.GetComponentsInChildren<Collider>(true);
            bool colOk = meta.mesh_collider ? (cols.Length == 1 && cols[0] is MeshCollider) : (cols.Length == 0);
            bool pass = boundsOk && areaOk && trisOk && layerOk && colOk;
            string detail = string.Format(
                "{0}: bounds [{1:F4},{2:F4},{3:F4}]..[{4:F4},{5:F4},{6:F4}] m vs expected [{7:F4},{8:F4},{9:F4}]..[{10:F4},{11:F4},{12:F4}] (delta min x {13:F4}, max x {14:F4}); triangles {15}/{16}; area {17:F3} vs {18:F3} m2; layer {19}/{20}; collider {21}/{22}",
                key, Metres(wb.min.x), Metres(wb.min.y), Metres(wb.min.z), Metres(wb.max.x), Metres(wb.max.y), Metres(wb.max.z),
                meta.bounds_min_m[0], meta.bounds_min_m[1], meta.bounds_min_m[2], meta.bounds_max_m[0], meta.bounds_max_m[1], meta.bounds_max_m[2],
                dxMin, dxMax, tris, meta.triangles, areaM2, meta.area_m2, go.layer, meta.layer_index, cols.Length, meta.mesh_collider ? 1 : 0);
            return Check("geometry", "mesh_" + key, pass, detail);
        }

        // ------------------------------------------------------------------ graph checks (confirmed TrafficPoint fields only)
        private bool CheckGraph()
        {
            bool ok = true;
            int n = network.nodes != null ? network.nodes.Count : 0;
            ok = Check("graph", "node_count", n == _config.expected_node_count && n == _tpDoc.nodes.Count,
                string.Format("scene network nodes {0}; expected {1}; JSON nodes {2}", n, _config.expected_node_count, _tpDoc.nodes.Count)) && ok;
            if (n == 0 || n != _tpDoc.nodes.Count) return false;
            for (int i = 0; i < n; i++)
            {
                if (network.nodes[i] == null)
                {
                    return Check("graph", "nodes_present", false, "network.nodes[" + i + "] is null") && false;
                }
            }

            int nextRefs = 0, gpsRefs = 0, nullRefs = 0, unresolved = 0, selfLoops = 0, dupInList = 0, multiEdges = 0;
            int chainMissing = 0, reverseMissing = 0, lookupMismatch = 0, fieldMismatch = 0;
            double maxEdge = 0.0, minEdge = double.MaxValue, sumEdges = 0.0, chainSum = 0.0;
            double maxYDelta = 0.0, maxPosDelta = 0.0;
            HashSet<long> seenNext = new HashSet<long>();
            HashSet<long> seenGps = new HashSet<long>();
            HashSet<long> allPairs = new HashSet<long>();

            for (int u = 0; u < n; u++)
            {
                TrafficPoint a = network.nodes[u];
                TpNodeDto dto = _tpDoc.nodes[u];
                Vector3 pa = a.transform.position;

                if (network.IndexOf(a) != u) lookupMismatch++;
                double yDelta = Math.Abs(Metres(pa.y) - _config.road_surface_y_m);
                if (yDelta > maxYDelta) maxYDelta = yDelta;

                if (dto == null || dto.world_position == null)
                {
                    fieldMismatch++;
                }
                else
                {
                    double dx = Math.Abs(Metres(pa.x) - dto.world_position.x);
                    double dy = Math.Abs(Metres(pa.y) - dto.world_position.y);
                    double dz = Math.Abs(Metres(pa.z) - dto.world_position.z);
                    double d = Math.Max(dx, Math.Max(dy, dz));
                    if (d > maxPosDelta) maxPosDelta = d;
                    if (a.isGpsOnly != dto.is_gps_only) fieldMismatch++;
                    if ((a.IsCrosswalk ? 1 : 0) != dto.IsCrosswalk) fieldMismatch++;
                    if ((a.IsCurrentCrosswalkPhase ? 1 : 0) != dto.IsCurrentCrosswalkPhase) fieldMismatch++;
                }

                for (int list = 0; list < 2; list++)
                {
                    List<TrafficPoint> refs = list == 0 ? a.nextPoints : a.gpsPoints;
                    if (refs == null) continue;
                    HashSet<int> seenInList = new HashSet<int>();
                    for (int k = 0; k < refs.Count; k++)
                    {
                        TrafficPoint target = refs[k];
                        if (list == 0) nextRefs++; else gpsRefs++;
                        if (target == null) { nullRefs++; continue; }
                        int v = network.IndexOf(target);
                        if (v < 0) { unresolved++; continue; }
                        if (v == u) { selfLoops++; continue; }
                        if (!seenInList.Add(v)) dupInList++;
                        long key = (long)u * 100000L + (long)v;
                        if (!allPairs.Add(key)) multiEdges++;
                        if (list == 0) seenNext.Add(key); else seenGps.Add(key);
                        double len = (double)Vector3.Distance(pa, network.nodes[v].transform.position);
                        if (len > maxEdge) maxEdge = len;
                        if (len < minEdge) minEdge = len;
                        sumEdges += len;
                    }
                }
            }

            int bothLists = 0;
            foreach (long key in seenNext)
            {
                if (seenGps.Contains(key)) bothLists++;
            }
            for (int i = 0; i < n - 1; i++)
            {
                long fwd = (long)i * 100000L + (long)(i + 1);
                long rev = (long)(i + 1) * 100000L + (long)i;
                if (!seenNext.Contains(fwd)) chainMissing++;
                if (!seenNext.Contains(rev)) reverseMissing++;
                chainSum += (double)Vector3.Distance(network.nodes[i].transform.position, network.nodes[i + 1].transform.position);
            }

            ok = Check("graph", "refs_next_gps_counts",
                nextRefs == _config.expected_next_refs && gpsRefs == _config.expected_gps_refs &&
                nextRefs + gpsRefs == _config.expected_edge_count,
                string.Format("nextPoints refs {0} (expected {1}), gpsPoints refs {2} (expected {3}), total {4} (expected {5})",
                    nextRefs, _config.expected_next_refs, gpsRefs, _config.expected_gps_refs, nextRefs + gpsRefs, _config.expected_edge_count)) && ok;

            ok = Check("graph", "refs_resolved",
                nullRefs == 0 && unresolved == 0 && lookupMismatch == 0,
                string.Format("null refs {0}, unresolved refs {1}, network index mismatches {2}", nullRefs, unresolved, lookupMismatch)) && ok;

            ok = Check("graph", "never_both_lists_and_no_duplicates",
                bothLists == 0 && multiEdges == 0 && dupInList == 0 && selfLoops == 0,
                string.Format("ordered pairs in both nextPoints and gpsPoints {0} (must be 0; nextPoints priority), parallel edges {1}, duplicates inside a list {2}, self loops {3}",
                    bothLists, multiEdges, dupInList, selfLoops)) && ok;

            ok = Check("graph", "edge_length_cap_15m",
                maxEdge <= (double)_config.max_edge_length_m + 1e-4 && minEdge > 0.0 && !double.IsInfinity(minEdge),
                string.Format("edge length min {0:F6} m, max {1:F6} m, cap {2:F2} m", minEdge, maxEdge, _config.max_edge_length_m)) && ok;

            ok = Check("graph", "node_height_road_datum", maxYDelta <= 1e-3,
                string.Format("max |node.y - road surface y| = {0:F6} m (datum {1:F3} m)", maxYDelta, _config.road_surface_y_m)) && ok;

            ok = Check("graph", "node_positions_match_json", maxPosDelta <= 0.002,
                string.Format("max |scene position - JSON world_position| = {0:F6} m over {1} nodes", maxPosDelta, n)) && ok;

            ok = Check("graph", "confirmed_fields_match_json", fieldMismatch == 0,
                string.Format("isGpsOnly / IsCrosswalk / IsCurrentCrosswalkPhase mismatches vs JSON: {0}", fieldMismatch)) && ok;

            ok = Check("graph", "chain_connectivity_and_length",
                chainMissing == 0 && reverseMissing == 0 && Math.Abs(chainSum - (double)_config.expected_route_cost_forward_m) <= 0.05,
                string.Format("i->i+1 nextPoints links present for all {0} pairs (missing {1}), reverse links missing {2}; chain length {3:F4} m vs expected {4:F4} m; referenced edge sum {5:F4} m",
                    n - 1, chainMissing, reverseMissing, chainSum, _config.expected_route_cost_forward_m, sumEdges)) && ok;
            return ok;
        }

        // ------------------------------------------------------------------ A* forward/backward + Dijkstra cross-check
        private PilotAStarDto BuildAStar(string name, PilotPathResult r, double dijkstra, double expectedCost, int expectedIterations, int startNode, int goalNode)
        {
            PilotAStarDto d = new PilotAStarDto();
            d.name = name;
            d.found = r != null && r.found;
            d.cost_m = r != null && r.found ? r.cost : double.NaN;
            d.expected_cost_m = expectedCost;
            d.dijkstra_cost_m = dijkstra;
            d.dijkstra_delta_m = (r != null && r.found && !double.IsInfinity(dijkstra)) ? Math.Abs(r.cost - dijkstra) : double.NaN;
            d.iterations = r != null ? r.iterations : 0;
            d.expected_iterations_python = expectedIterations;
            d.edges = r != null && r.path != null ? r.path.Count - 1 : 0;
            d.next_edges = r != null ? r.nextEdges : 0;
            d.gps_edges = r != null ? r.gpsEdges : 0;
            d.path_contiguous = r != null && r.found && PilotPathfinderAStar.PathIsContiguous(network, r.path);
            bool endsOk = r != null && r.found && r.path != null && r.path.Count >= 2 &&
                          r.path[0] == startNode && r.path[r.path.Count - 1] == goalNode;
            bool simple = r != null && r.path != null && r.path.Count > 0;
            if (simple)
            {
                HashSet<int> seen = new HashSet<int>();
                for (int i = 0; i < r.path.Count; i++)
                {
                    if (!seen.Add(r.path[i])) { simple = false; break; }
                }
            }
            bool costOk = d.found && Math.Abs(d.cost_m - expectedCost) <= 0.05;
            bool dijkOk = d.found && !double.IsNaN(d.dijkstra_delta_m) && d.dijkstra_delta_m <= 1e-3;
            bool edgesOk = d.edges == _config.expected_route_edges_forward && d.next_edges == _config.expected_route_edges_forward && d.gps_edges == 0;
            bool iterOk = d.iterations == expectedIterations;
            d.pass = d.found && costOk && dijkOk && edgesOk && iterOk && d.path_contiguous && endsOk && simple;
            d.detail = string.Format(
                "{0}: cost {1:F4} m (expected {2:F4} m, Dijkstra {3:F4} m, |delta| {4:F6} m); {5} nodes / {6} edges ({7} next, {8} gps), contiguous {9}, simple {10}, ends {11}; iterations {12} (Python mirror {13}) -> {14}",
                name, d.cost_m, expectedCost, dijkstra, d.dijkstra_delta_m, r != null && r.path != null ? r.path.Count : 0, d.edges,
                d.next_edges, d.gps_edges, d.path_contiguous, simple, endsOk, d.iterations, expectedIterations, d.pass ? "PASS" : "FAIL");
            return d;
        }

        private bool CheckAStar()
        {
            bool ok = true;
            int n = network.nodes.Count;
            int goal = n - 1;
            _fwdPath = PilotPathfinderAStar.Search(network, 0, goal, true);
            _bwdPath = PilotPathfinderAStar.Search(network, goal, 0, true);
            double dfw = PilotPathfinderAStar.DijkstraCost(network, 0, goal);
            double dbw = PilotPathfinderAStar.DijkstraCost(network, goal, 0);

            _result.astar_forward = BuildAStar("astar_forward_0_to_goal", _fwdPath, dfw,
                _config.expected_route_cost_forward_m, _config.expected_route_astar_iterations_python, 0, goal);
            _result.astar_backward = BuildAStar("astar_backward_goal_to_0", _bwdPath, dbw,
                _config.expected_route_cost_backward_m, _config.expected_route_astar_iterations_python, goal, 0);

            ok = Check("astar", "forward_found_cost", _result.astar_forward.pass, _result.astar_forward.detail) && ok;
            ok = Check("astar", "backward_found_cost", _result.astar_backward.pass, _result.astar_backward.detail) && ok;
            bool agree = _result.astar_forward.found && _result.astar_backward.found &&
                         !double.IsNaN(_result.astar_forward.dijkstra_delta_m) && !double.IsNaN(_result.astar_backward.dijkstra_delta_m) &&
                         Math.Abs(_result.astar_forward.cost_m - _result.astar_backward.cost_m) <= 1e-3 &&
                         _result.astar_forward.dijkstra_delta_m <= 1e-3 && _result.astar_backward.dijkstra_delta_m <= 1e-3;
            ok = Check("astar", "dijkstra_agreement", agree,
                string.Format("A* fwd {0:F4} m = bwd {1:F4} m; |A* - Dijkstra| fwd {2:E2} m, bwd {3:E2} m",
                    _result.astar_forward.cost_m, _result.astar_backward.cost_m,
                    _result.astar_forward.dijkstra_delta_m, _result.astar_backward.dijkstra_delta_m)) && ok;
            bool iterOk = _result.astar_forward.pass && _result.astar_backward.pass &&
                          _result.astar_forward.iterations == _config.expected_route_astar_iterations_python &&
                          _result.astar_backward.iterations == _config.expected_route_astar_iterations_python;
            ok = Check("astar", "path_edges_and_iterations", iterOk,
                string.Format("forward {0} edges / {1} iterations (Python mirror {2}); backward {3} edges / {4} iterations",
                    _result.astar_forward.edges, _result.astar_forward.iterations, _config.expected_route_astar_iterations_python,
                    _result.astar_backward.edges, _result.astar_backward.iterations)) && ok;
            return ok;
        }

        // ------------------------------------------------------------------ geometry: lane gate + ray sweeps
        private bool CheckGeometryAndRays()
        {
            bool ok = true;
            PilotGeometryStatsDto g = new PilotGeometryStatsDto();
            _result.geometry = g;

            // measured carriageway width from the imported Unity mesh (in-engine lane-width gate)
            MeshFilter cwMf = carriagewayObject.GetComponentInChildren<MeshFilter>(true);
            double tmpY;
            double areaUnits = MeshAreaUp(cwMf != null ? cwMf.sharedMesh : null, out tmpY);
            double areaM2 = areaUnits * (double)_mpu * (double)_mpu;
            double roadLenM = _config.road_length_m;
            double measuredWidth = roadLenM > 0.0 ? areaM2 / roadLenM : 0.0;
            double measuredLane = _config.lanes > 0 ? measuredWidth / _config.lanes : 0.0;
            g.measured_carriageway_area_m2 = areaM2;
            g.measured_carriageway_width_m = measuredWidth;
            g.measured_lane_width_m = measuredLane;
            g.min_lane_width_required_m = _config.min_lane_width_m;
            bool laneGate = _config.lanes > 0 && measuredLane >= (double)_config.min_lane_width_m - 1e-6 &&
                            (double)_config.lane_width_m >= (double)_config.min_lane_width_m - 1e-6 &&
                            measuredWidth >= _config.lanes * (double)_config.min_lane_width_m - 1e-4;
            g.lane_width_gate_pass = laneGate;
            ok = Check("geometry", "lane_width_gate_min_3m", laneGate, string.Format(
                "measured carriageway area {0:F3} m2 / road length {1:F4} m = {2:F4} m wide; / {3} lanes = {4:F4} m per lane; hard minimum {5:F2} m -> {6}",
                areaM2, roadLenM, measuredWidth, _config.lanes, measuredLane, _config.min_lane_width_m,
                laneGate ? "PASS" : "FAIL (lane width < 3 m)")) && ok;
            bool widthMatch = Math.Abs(measuredWidth - _config.carriageway_width_m) <= 0.01 &&
                              Math.Abs(measuredLane - _config.lane_width_m) <= 0.005;
            ok = Check("geometry", "lane_width_matches_config", widthMatch, string.Format(
                "measured carriageway width {0:F4} m vs config {1:F4} m; measured lane width {2:F4} m vs config {3:F4} m",
                measuredWidth, _config.carriageway_width_m, measuredLane, _config.lane_width_m)) && ok;

            float totalLen = PolylineLength(_centrelineM);
            int roadMask = _config.road_mask;
            int sidewalkMask = 1 << _config.layer_sidewalk;
            int allMask = ~0;
            float surfaceY = _config.road_surface_y_m;
            float tol = _config.ray_surface_tol_m;
            float halfCw = _config.carriageway_width_m * 0.5f;
            float laneW = _config.lane_width_m;
            int nSeg = _centrelineM.Count - 1;

            // ---- centreline sweep: 0.25 m spacing along the OSM centreline (segment interiors) ----
            int cSamples = 0, cFail = 0;
            double cMaxDy = 0.0;
            string cFirstFail = "";
            const float cStep = 0.25f;
            for (int i = 0; i < nSeg; i++)
            {
                Vector2 a = _centrelineM[i];
                Vector2 b = _centrelineM[i + 1];
                float len = Vector2.Distance(a, b);
                int steps = Mathf.Max(1, Mathf.CeilToInt(len / cStep));
                for (int k = 1; k < steps; k++)
                {
                    Vector2 p = Vector2.Lerp(a, b, (float)k / steps);
                    RaycastHit hit;
                    cSamples++;
                    bool pass = RayDownM(p.x, p.y, roadMask, out hit) && hit.collider.gameObject.layer == _config.layer_road &&
                                Math.Abs(Metres(hit.point.y) - surfaceY) <= tol;
                    if (pass)
                    {
                        double dy = Math.Abs(Metres(hit.point.y) - surfaceY);
                        if (dy > cMaxDy) cMaxDy = dy;
                    }
                    else
                    {
                        cFail++;
                        if (cFirstFail.Length == 0) cFirstFail = string.Format("({0:F3}, {1:F3}) m", p.x, p.y);
                    }
                }
            }
            // interior graph nodes on the centreline as well
            for (int i = 1; i < network.nodes.Count - 1; i++)
            {
                Vector3 np = network.nodes[i].transform.position;
                float nx = (float)(np.x * _mpu);
                float nz = (float)(np.z * _mpu);
                RaycastHit hit;
                cSamples++;
                bool pass = RayDownM(nx, nz, roadMask, out hit) && hit.collider.gameObject.layer == _config.layer_road &&
                            Math.Abs(Metres(hit.point.y) - surfaceY) <= tol;
                if (pass)
                {
                    double dy = Math.Abs(Metres(hit.point.y) - surfaceY);
                    if (dy > cMaxDy) cMaxDy = dy;
                }
                else
                {
                    cFail++;
                    if (cFirstFail.Length == 0) cFirstFail = string.Format("node {0} ({1:F3}, {2:F3}) m", i, nx, nz);
                }
            }
            g.centreline_ray_samples = cSamples;
            g.centreline_ray_failures = cFail;
            ok = Check("geometry", "ray_centreline_on_road", cFail == 0 && cSamples > 1000, string.Format(
                "downward rays with mask {0} (layers 13|21) from y = {1:F2} m, max distance {2:F2} m: {3} samples, {4} failures, max |hit.y - {5:F3}| = {6:F5} m (tolerance {7:F2} m){8}",
                roadMask, surfaceY + _config.ray_start_above_m, _config.ray_max_dist_m, cSamples, cFail, surfaceY, cMaxDy, tol,
                cFirstFail.Length > 0 ? "; first failure at " + cFirstFail : "")) && ok;

            // ---- lane sweeps: lane centres +/- lane/2 and 0.10 m inside each carriageway edge (0.5 m spacing) ----
            float edgeInset = 0.10f;
            float[] offsets = new float[] { -laneW * 0.5f, laneW * 0.5f, -(halfCw - edgeInset), halfCw - edgeInset };
            int lSamples = 0, lFail = 0;
            double lMaxDy = 0.0;
            string lFirstFail = "";
            for (int i = 0; i < nSeg; i++)
            {
                Vector2 a = _centrelineM[i];
                Vector2 b = _centrelineM[i + 1];
                float len = Vector2.Distance(a, b);
                if (len < 1e-6f) continue;
                Vector2 dir = (b - a) / len;
                Vector2 perp = new Vector2(-dir.y, dir.x);
                int steps = Mathf.Max(1, Mathf.FloorToInt(len / 0.5f));
                for (int k = 1; k < steps; k++)
                {
                    Vector2 basePt = Vector2.Lerp(a, b, (float)k / steps);
                    for (int o = 0; o < offsets.Length; o++)
                    {
                        Vector2 p = basePt + perp * offsets[o];
                        RaycastHit hit;
                        lSamples++;
                        bool pass = RayDownM(p.x, p.y, roadMask, out hit) && hit.collider.gameObject.layer == _config.layer_road &&
                                    Math.Abs(Metres(hit.point.y) - surfaceY) <= tol;
                        if (pass)
                        {
                            double dy = Math.Abs(Metres(hit.point.y) - surfaceY);
                            if (dy > lMaxDy) lMaxDy = dy;
                        }
                        else
                        {
                            lFail++;
                            if (lFirstFail.Length == 0) lFirstFail = string.Format("({0:F3}, {1:F3}) m offset {2:F3} m", p.x, p.y, offsets[o]);
                        }
                    }
                }
            }
            g.lane_ray_samples = lSamples;
            g.lane_ray_failures = lFail;
            ok = Check("geometry", "ray_lane_offsets_on_road", lFail == 0 && lSamples > 2000, string.Format(
                "lateral offsets +/-{0:F3} m (lane centres) and +/-{1:F3} m (0.10 m inside carriageway edge): {2} samples, {3} failures, max |hit.y - {4:F3}| = {5:F5} m{6}",
                laneW * 0.5f, halfCw - edgeInset, lSamples, lFail, surfaceY, lMaxDy,
                lFirstFail.Length > 0 ? "; first failure at " + lFirstFail : "")) && ok;

            // ---- off-road sweep: rays with the road mask must NOT hit; sidewalk-layer rays hit the 0.247 m top ----
            float offA = halfCw + 0.075f;                             // middle of the 0.15 m curb top strip
            float offB = halfCw + _config.curb_top_width_m + 1.0f;    // 1 m into the sidewalk slab
            float sideTopM = _config.sidewalk_top_y_m;
            int offSamples = 0, offFail = 0, sideSamples = 0, sideFail = 0;
            double sideMaxDy = 0.0;
            string offFirstFail = "";
            float offStep = 5f;
            for (float s = offStep; s <= totalLen - offStep; s += offStep)
            {
                Vector2 pos;
                Vector2 tan;
                PointAndTangentAt(_centrelineM, s, out pos, out tan);
                Vector2 perp = new Vector2(-tan.y, tan.x);
                float[] lat = new float[] { -offB, -offA, offA, offB };
                for (int j = 0; j < lat.Length; j++)
                {
                    Vector2 p = pos + perp * lat[j];
                    RaycastHit hit;
                    offSamples++;
                    if (RayDownM(p.x, p.y, roadMask, out hit))
                    {
                        offFail++;
                        if (offFirstFail.Length == 0) offFirstFail = string.Format("({0:F3}, {1:F3}) m offset {2:F3} m hit layer {3}", p.x, p.y, lat[j], hit.collider.gameObject.layer);
                    }
                    sideSamples++;
                    bool sideOk = RayDownM(p.x, p.y, sidewalkMask, out hit) && hit.collider.gameObject.layer == _config.layer_sidewalk &&
                                  Math.Abs(Metres(hit.point.y) - sideTopM) <= 0.01;
                    if (sideOk)
                    {
                        double dy = Math.Abs(Metres(hit.point.y) - sideTopM);
                        if (dy > sideMaxDy) sideMaxDy = dy;
                    }
                    else
                    {
                        sideFail++;
                    }
                }
            }
            g.offroad_ray_samples = offSamples;
            g.offroad_ray_failures = offFail;
            g.sidewalk_ray_samples = sideSamples;
            g.sidewalk_ray_failures = sideFail;
            g.sidewalk_top_y_m = sideTopM;
            ok = Check("geometry", "ray_offroad_no_road_hit", offFail == 0 && offSamples > 200, string.Format(
                "road-mask rays at lateral +/-{0:F3} m (curb strip) and +/-{1:F3} m (sidewalk): {2} samples, {3} road hits (must be 0){4}",
                offA, offB, offSamples, offFail, offFirstFail.Length > 0 ? "; first bad sample " + offFirstFail : "")) && ok;
            ok = Check("geometry", "ray_sidewalk_top", sideFail == 0 && sideSamples > 200, string.Format(
                "layer {0} rays at the same off-road samples hit y = {1:F3} m (expected {2:F3} m): {3} samples, {4} failures, max |delta| {5:F5} m",
                _config.layer_sidewalk, sideTopM, sideTopM, sideSamples, sideFail, sideMaxDy)) && ok;

            // ---- ground rays outside the corridor: lateral beyond the sidewalk (mid-span) and 3 m beyond both road ends ----
            int groundSamples = 0, groundFail = 0;
            double groundMeasured = double.NaN;
            Vector2 midPos;
            Vector2 midTan;
            PointAndTangentAt(_centrelineM, totalLen * 0.5f, out midPos, out midTan);
            Vector2 midPerp = new Vector2(-midTan.y, midTan.x);
            float groundOff = halfCw + _config.sidewalk_width_m + 1.0f;
            Vector2 fdir = (_centrelineM[1] - _centrelineM[0]).normalized;
            Vector2 ldir = (_centrelineM[nSeg] - _centrelineM[nSeg - 1]).normalized;
            Vector2[] groundPts = new Vector2[]
            {
                midPos + midPerp * groundOff,
                midPos - midPerp * groundOff,
                _centrelineM[0] - fdir * 3.0f,
                _centrelineM[nSeg] + ldir * 3.0f
            };
            for (int j = 0; j < groundPts.Length; j++)
            {
                Vector2 p = groundPts[j];
                RaycastHit hit;
                groundSamples++;
                bool hitAny = RayDownM(p.x, p.y, allMask, out hit);
                double yM = hitAny ? Metres(hit.point.y) : double.NaN;
                bool pass = hitAny && Math.Abs(yM - _config.ground_top_y_m) <= 0.01;
                if (pass)
                {
                    if (double.IsNaN(groundMeasured)) groundMeasured = yM;
                }
                else
                {
                    groundFail++;
                }
            }
            g.ground_top_y_m = double.IsNaN(groundMeasured) ? -999.0 : groundMeasured;
            ok = Check("geometry", "ray_ground_outside_corridor", groundFail == 0 && groundSamples == 4, string.Format(
                "ground rays beyond the sidewalk and beyond both road ends: nearest hit y = {0:F4} m (expected {1:F3} m), {2} samples, {3} failures",
                groundMeasured, _config.ground_top_y_m, groundSamples, groundFail)) && ok;

            g.geometry_ray_total = cSamples + lSamples + offSamples + sideSamples + groundSamples;
            g.geometry_ray_failures = cFail + lFail + offFail + sideFail + groundFail;
            g.pass = ok && laneGate && widthMatch && g.geometry_ray_failures == 0;
            g.detail = string.Format(
                "lane gate {0} (measured lane {1:F4} m >= {2:F2} m); rays total {3}, failures {4}; mesh area {5:F3} m2 -> width {6:F4} m",
                laneGate ? "PASS" : "FAIL", measuredLane, _config.min_lane_width_m, g.geometry_ray_total, g.geometry_ray_failures, areaM2, measuredWidth);
            return ok;
        }

        // ------------------------------------------------------------------ test car collider + lane fit
        private bool CheckCarFit()
        {
            bool ok = true;
            if (carDriver == null)
            {
                return Check("car", "collider_matches_extraction", false, "car driver missing");
            }
            BoxCollider box = carDriver.GetComponent<BoxCollider>();
            Rigidbody rb = carDriver.body != null ? carDriver.body : carDriver.GetComponent<Rigidbody>();
            float[] exp = _config.car_size_m_xyz_width_height_length;
            if (exp == null || exp.Length != 3)
            {
                return Check("car", "collider_matches_extraction", false, "config car size array malformed");
            }
            double bx = box != null ? Metres(box.size.x) : -1.0;
            double by = box != null ? Metres(box.size.y) : -1.0;
            double bz = box != null ? Metres(box.size.z) : -1.0;
            double cy = box != null ? Metres(box.center.y) : -1.0;
            bool boxOk = box != null &&
                         Math.Abs(bx - exp[0]) <= 1e-4 && Math.Abs(by - exp[1]) <= 1e-4 && Math.Abs(bz - exp[2]) <= 1e-4 &&
                         Math.Abs(box.center.x) <= 1e-4 && Math.Abs(cy - exp[1] * 0.5) <= 1e-3 && Math.Abs(box.center.z) <= 1e-4;
            bool rbOk = rb != null && Math.Abs(rb.mass - _config.car_mass_kg) <= 0.01f && !rb.isKinematic;
            bool prefabOk = !string.IsNullOrEmpty(_carDto.prefab) && !string.IsNullOrEmpty(_config.car_prefab) &&
                            _carDto.prefab.IndexOf(_config.car_prefab, StringComparison.Ordinal) >= 0;
            bool nameOk = carDriver.gameObject.name.IndexOf(_config.car_prefab, StringComparison.Ordinal) >= 0;
            ok = Check("car", "collider_matches_extraction", boxOk && rbOk && prefabOk && nameOk, string.Format(
                "prefab {0}: BoxCollider size ({1:F5}, {2:F5}, {3:F5}) m vs extracted ({4:F5}, {5:F5}, {6:F5}) m; centre y {7:F5} m (half height {8:F5} m); Rigidbody mass {9:F1} kg (extracted {10:F1} kg), kinematic {11}",
                _config.car_prefab, bx, by, bz, exp[0], exp[1], exp[2], cy, exp[1] * 0.5,
                rb != null ? rb.mass : -1f, _config.car_mass_kg, rb != null && rb.isKinematic)) && ok;

            double laneClearance = ((double)_config.lane_width_m - exp[0]) * 0.5;
            double cwClearance = ((double)_config.carriageway_width_m - exp[0]) * 0.5;
            bool fit = laneClearance >= (double)_config.lateral_clearance_min_m - 1e-6 &&
                       cwClearance >= (double)_config.lateral_clearance_min_m - 1e-6 &&
                       Math.Abs(_config.carriageway_width_m - _config.lanes * _config.lane_width_m) <= 0.002f;
            ok = Check("car", "car_fits_lane_with_clearance", fit, string.Format(
                "car width {0:F5} m; lane width {1:F4} m -> clearance each side {2:F4} m; carriageway {3:F4} m -> clearance each side {4:F4} m; required >= {5:F2} m; car sits on road surface y = {6:F3} m with wheel radius {7:F3} m extracted from game assets",
                exp[0], _config.lane_width_m, laneClearance, _config.carriageway_width_m, cwClearance,
                _config.lateral_clearance_min_m, _config.road_surface_y_m, _config.car_wheel_radius_m)) && ok;
            return ok;
        }

        // ------------------------------------------------------------------ drive tests (Rigidbody on the road, sampled every FixedUpdate)
        private IEnumerator RunDriveChecks()
        {
            if (carDriver == null || carDriver.body == null)
            {
                _result.drive_forward = SkippedDrive("drive_forward_0_to_goal");
                _result.drive_backward = SkippedDrive("drive_backward_goal_to_0");
                Check("drive", "car_present", false, "PilotCarDriver / Rigidbody missing");
                yield break;
            }
            int goal = network.nodes.Count - 1;

            _result.drive_forward = new PilotDriveDto();
            _result.drive_forward.name = "drive_forward_0_to_goal";
            yield return RunOneDrive(_result.drive_forward, _fwdPath, 0, goal, _config.expected_route_cost_forward_m);

            _result.drive_backward = new PilotDriveDto();
            _result.drive_backward.name = "drive_backward_goal_to_0";
            yield return RunOneDrive(_result.drive_backward, _bwdPath, goal, 0, _config.expected_route_cost_backward_m);
            carDriver.Stop();
        }

        private IEnumerator RunOneDrive(PilotDriveDto dto, PilotPathResult path, int startIdx, int goalIdx, double expectedLen)
        {
            string prefix = dto.name + "/";
            bool allOk = true;
            if (path == null || !path.found || path.path == null || path.path.Count < 2 ||
                path.path[0] != startIdx || path.path[path.path.Count - 1] != goalIdx)
            {
                dto.pass = false;
                dto.detail = "no A* path to drive for " + dto.name;
                Check("drive", prefix + "path", false, dto.detail);
                yield break;
            }

            List<Vector3> wps = new List<Vector3>();
            for (int i = 0; i < path.path.Count; i++)
            {
                Vector3 wp = network.nodes[path.path[i]].transform.position;
                wp.y = Units(_config.road_surface_y_m);
                wps.Add(wp);
            }
            Vector3 goalPos = wps[wps.Count - 1];
            dto.waypoints = wps.Count;
            dto.expected_path_length_m = expectedLen;
            dto.required_lateral_clearance_m = _config.lateral_clearance_min_m;

            Physics.SyncTransforms();
            carDriver.Begin(wps, _config.drive_speed_mps);
            if (!carDriver.driving)
            {
                dto.pass = false;
                dto.detail = "car driver failed to start";
                Check("drive", prefix + "start", false, dto.detail);
                yield break;
            }
            if (cameraFollow != null) cameraFollow.Snap();

            float tReal0 = Time.realtimeSinceStartup;
            float tSim0 = Time.time;
            double carWidth = _config.car_size_m_xyz_width_height_length[0];
            double halfCw = _config.carriageway_width_m * 0.5;
            double surfaceY = _config.road_surface_y_m;
            float rayOriginY = (float)((surfaceY + _config.ray_start_above_m) / _mpu);
            float rayMaxDist = (float)(_config.ray_max_dist_m / _mpu);
            double maxLat = 0.0;
            double minClear = double.MaxValue;
            double maxHitDy = 0.0;
            double maxCarDy = 0.0;
            int samples = 0;
            int failures = 0;
            int clearanceFails = 0;
            int heightFails = 0;
            string firstFail = "";
            bool timedOut = false;

            while (carDriver.driving && !carDriver.reachedEnd)
            {
                Vector3 p = carDriver.body.position;
                // Skip the exact start-node pose (it lies on the road end edge); sample every step after it.
                if (PilotCarDriver.HorizontalDistance(p, wps[0]) > 0.05f)
                {
                    double absY = Math.Abs(Metres(p.y) - surfaceY);
                    if (absY > maxCarDy) maxCarDy = absY;

                    samples++;
                    RaycastHit hit;
                    bool hitOk = Physics.Raycast(new Vector3(p.x, rayOriginY, p.z), Vector3.down, out hit, rayMaxDist,
                                     _config.road_mask, QueryTriggerInteraction.Ignore) &&
                                 hit.collider != null &&
                                 (hit.collider.gameObject.layer == _config.layer_road || hit.collider.gameObject.layer == _config.layer_bridge) &&
                                 Math.Abs(Metres(hit.point.y) - surfaceY) <= _config.ray_surface_tol_m;
                    if (hitOk)
                    {
                        double dy = Math.Abs(Metres(hit.point.y) - surfaceY);
                        if (dy > maxHitDy) maxHitDy = dy;
                    }
                    else
                    {
                        failures++;
                        if (firstFail.Length == 0) firstFail = string.Format("ray miss at ({0:F3}, {1:F3}, {2:F3})", p.x, p.y, p.z);
                    }
                    if (absY > _config.ray_surface_tol_m) heightFails++;

                    float lat = ClosestDistanceToPolyline(_centrelineM, new Vector2((float)Metres(p.x), (float)Metres(p.z)));
                    double clearance = halfCw - ((double)lat + carWidth * 0.5);
                    if (lat > maxLat) maxLat = lat;
                    if (clearance < minClear) minClear = clearance;
                    if (clearance < (double)_config.lateral_clearance_min_m - 1e-6) clearanceFails++;
                }

                if (Time.realtimeSinceStartup - _startedAtRealtime > _config.timeout_realtime_s)
                {
                    timedOut = true;
                    if (firstFail.Length == 0) firstFail = "timeout";
                    break;
                }
                yield return new WaitForFixedUpdate();
            }

            float tSim1 = Time.time;
            float tReal1 = Time.realtimeSinceStartup;
            bool reached = carDriver.reachedEnd;
            carDriver.Stop();
            Vector3 finalPos = carDriver.body.position;
            float finalDist = PilotCarDriver.HorizontalDistance(finalPos, goalPos);

            dto.simulated_seconds = tSim1 - tSim0;
            dto.realtime_seconds = tReal1 - tReal0;
            dto.fixed_steps = carDriver.fixedSteps;
            dto.distance_travelled_m = carDriver.distanceTravelledM;
            dto.max_speed_mps = carDriver.maxSpeedMps;
            dto.ray_samples = samples;
            dto.ray_failures = failures;
            dto.max_abs_hit_y_delta_m = maxHitDy;
            dto.max_abs_car_y_delta_m = maxCarDy;
            dto.max_lateral_offset_m = maxLat;
            dto.carriageway_half_width_m = halfCw;
            dto.max_car_outer_edge_m = maxLat + carWidth * 0.5;
            dto.min_lateral_clearance_m = minClear == double.MaxValue ? -1.0 : minClear;
            dto.final_distance_to_goal_m = finalDist;
            dto.reached_end = reached;

            bool goalOk = reached && !timedOut && finalDist <= 0.75f;
            allOk = Check("drive", prefix + "reached_goal", goalOk, string.Format(
                "goal node {0}: reached {1}, timeout {2}, final horizontal distance {3:F4} m (arrival radius {4:F2} m), waypoints {5}, simulated {6:F2} s, real {7:F2} s at timeScale {8:F1}",
                goalIdx, reached, timedOut, finalDist, carDriver.waypointRadiusM, wps.Count, dto.simulated_seconds, dto.realtime_seconds, _config.time_scale)) && allOk;

            bool rayOk = samples >= 30 && failures == 0 && maxHitDy <= (double)_config.ray_surface_tol_m;
            allOk = Check("drive", prefix + "raycast_on_road", rayOk, string.Format(
                "downward ray from the moving car every FixedUpdate (mask {0}, max distance {1:F2} m): {2} samples, {3} failures, max |hit.y - {4:F3}| = {5:F5} m (tolerance {6:F2} m){7}",
                _config.road_mask, _config.ray_max_dist_m, samples, failures, surfaceY, maxHitDy, _config.ray_surface_tol_m,
                firstFail.Length > 0 ? "; first: " + firstFail : "")) && allOk;

            bool clearOk = samples >= 30 && clearanceFails == 0 && minClear >= (double)_config.lateral_clearance_min_m - 1e-6;
            allOk = Check("drive", prefix + "lateral_clearance", clearOk, string.Format(
                "max lateral offset of car centre from the road centreline {0:F4} m; car half width {1:F5} m; max outer edge {2:F4} m vs carriageway half width {3:F4} m; min clearance {4:F4} m (required >= {5:F2} m)",
                maxLat, carWidth * 0.5, dto.max_car_outer_edge_m, halfCw, dto.min_lateral_clearance_m, _config.lateral_clearance_min_m)) && allOk;

            bool heightOk = samples >= 30 && heightFails == 0 && maxCarDy <= (double)_config.ray_surface_tol_m;
            allOk = Check("drive", prefix + "car_height_on_road", heightOk, string.Format(
                "max |car y - road surface y| = {0:F5} m (tolerance {1:F2} m), {2} violations over {3} samples",
                maxCarDy, _config.ray_surface_tol_m, heightFails, samples)) && allOk;

            bool distOk = carDriver.distanceTravelledM >= (float)(expectedLen - 1.0) &&
                          carDriver.maxSpeedMps >= _config.drive_speed_mps * 0.99f &&
                          carDriver.maxSpeedMps <= _config.drive_speed_mps * 1.01f;
            allOk = Check("drive", prefix + "distance_and_speed", distOk, string.Format(
                "physics distance travelled {0:F3} m vs A* path {1:F4} m (tolerance 1 m); max speed {2:F3} m/s vs cruise {3:F2} m/s; fixed steps {4}",
                carDriver.distanceTravelledM, expectedLen, carDriver.maxSpeedMps, _config.drive_speed_mps, carDriver.fixedSteps)) && allOk;

            dto.pass = allOk;
            dto.detail = string.Format(
                "reached {0}; samples {1} (ray failures {2}, clearance failures {3}, height failures {4}); max |hit.y| {5:F5} m; min lateral clearance {6:F4} m; distance {7:F3} m; final distance {8:F4} m",
                reached, samples, failures, clearanceFails, heightFails, maxHitDy, dto.min_lateral_clearance_m, carDriver.distanceTravelledM, finalDist);
        }

        // ------------------------------------------------------------------ IMGUI overlay
        private void OnGUI()
        {
            if (!showGui) return;
            int w = Mathf.Min(Screen.width - 20, 980);
            int lineH = 18;
            int maxLines = 15;
            int count = _result != null && _result.checks != null ? _result.checks.Count : 0;
            int shown = Mathf.Min(maxLines, count);
            int h = 96 + shown * lineH;
            Rect box = new Rect(10f, 10f, w, h);
            GUI.Box(box, "");

            GUIStyle head = new GUIStyle(GUI.skin.label);
            head.fontSize = 16;
            head.fontStyle = FontStyle.Bold;
            if (_status == "RUNNING") head.normal.textColor = new Color(1f, 0.9f, 0.35f);
            else if (_statusIsFail) head.normal.textColor = new Color(1f, 0.4f, 0.35f);
            else if (_status == "PASS") head.normal.textColor = new Color(0.45f, 1f, 0.5f);
            else head.normal.textColor = Color.white;
            GUI.Label(new Rect(box.x + 10f, box.y + 6f, box.width - 20f, 24f),
                "Casablanca 1:1 pilot - Unity test: " + _status + (_phase.Length > 0 ? "  [" + _phase + "]" : ""), head);

            GUIStyle small = new GUIStyle(GUI.skin.label);
            small.fontSize = 12;
            small.clipping = TextClipping.Clip;
            small.wordWrap = false;
            if (_result != null && _result.checks != null)
            {
                int start = Mathf.Max(0, count - maxLines);
                for (int i = start; i < count; i++)
                {
                    PilotCheckDto c = _result.checks[i];
                    small.normal.textColor = c.pass ? new Color(0.78f, 1f, 0.78f) : new Color(1f, 0.6f, 0.55f);
                    GUI.Label(new Rect(box.x + 10f, box.y + 34f + (i - start) * lineH, box.width - 20f, lineH),
                        (c.pass ? "PASS " : "FAIL ") + c.group + "/" + c.name + ": " + c.detail, small);
                }
            }
            if (_result != null && _status != "RUNNING" && _status != "IDLE")
            {
                small.normal.textColor = Color.white;
                GUI.Label(new Rect(box.x + 10f, box.y + 34f + shown * lineH + 4f, box.width - 20f, lineH),
                    "RESULT " + _result.status + ": " + _result.summary, small);
                GUI.Label(new Rect(box.x + 10f, box.y + 34f + shown * lineH + 24f, box.width - 20f, lineH),
                    "file: " + _result.result_file, small);
            }
        }
    }
}
