// Casablanca 1:1 pilot - generates the play-mode test scene Assets/Pilot/Scenes/PilotTest.unity (Unity 2022.3.62f2).
//
// Menu: Tools/Casablanca Pilot/Create Test Scene
// Everything is built from Assets/Pilot/Data/*.json and Assets/Pilot/Models/*.obj (1 world unit = 1 metre,
// metres / M_PER_UNIT via the embedded pilot_test_config.json). Only confirmed layer indices 0 / 8 / 13 / 21 are used;
// layer names are never referenced. No original game asset, bundle or APK file is read or modified here.
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using CasablancaPilot;

namespace CasablancaPilot.EditorTools
{
    public static class PilotSceneBuilder
    {
        [MenuItem("Tools/Casablanca Pilot/Create Test Scene")]
        public static void CreateTestScene()
        {
            try
            {
                Build(true);
            }
            catch (Exception ex)
            {
                Debug.LogError("[PILOT] scene build failed: " + ex);
                if (!Application.isBatchMode)
                    EditorUtility.DisplayDialog("Casablanca Pilot", "Scene build failed:\n" + ex.Message + "\n\nSee the Console for the full stack trace.", "OK");
            }
        }

        // Non-interactive entry point used by CI tests; exceptions propagate to the test runner.
        public static void CreateTestSceneForCi()
        {
            Build(false);
        }

        private static string ReadDataText(string fileName)
        {
            string path = PilotEditorUtil.DataDir + "/" + fileName;
            TextAsset ta = AssetDatabase.LoadAssetAtPath<TextAsset>(path);
            if (ta == null) throw new FileNotFoundException("Missing pilot data file in the Unity project: " + path);
            return ta.text;
        }

        private static PilotMeshMetaDto MetaOf(PilotUnityMeshesDto meshes, string key)
        {
            for (int i = 0; i < meshes.meshes.Count; i++)
            {
                if (meshes.meshes[i] != null && meshes.meshes[i].key == key) return meshes.meshes[i];
            }
            throw new Exception("pilot_unity_meshes.json has no entry for key '" + key + "'");
        }

        private static void Build(bool interactive)
        {
            // ---- 1. load and validate the pilot data ------------------------------------------------------
            PilotTestConfigDto cfg = PilotEditorUtil.LoadData<PilotTestConfigDto>("pilot_test_config.json");
            PilotUnityRoadDto road = PilotEditorUtil.LoadData<PilotUnityRoadDto>("pilot_unity_road.json");
            PilotUnityCarDto carDto = PilotEditorUtil.LoadData<PilotUnityCarDto>("pilot_unity_car.json");
            PilotUnityMeshesDto meshes = PilotEditorUtil.LoadData<PilotUnityMeshesDto>("pilot_unity_meshes.json");
            TpDocDto tp = PilotEditorUtil.LoadData<TpDocDto>("pilot_traffic_points.json");
            if (cfg == null || cfg.metres_per_unit <= 0f) throw new Exception("pilot_test_config.json invalid");
            if (carDto == null || carDto.width_m <= 0f || carDto.length_m <= 0f) throw new Exception("pilot_unity_car.json invalid");
            if (cfg.car_size_m_xyz_width_height_length == null || cfg.car_size_m_xyz_width_height_length.Length != 3)
                throw new Exception("pilot_test_config.json: car_size_m_xyz_width_height_length missing");
            if (meshes == null || meshes.meshes == null || meshes.meshes.Count != 4) throw new Exception("pilot_unity_meshes.json invalid");
            if (tp == null || tp.nodes == null || tp.nodes.Count != cfg.expected_node_count || tp.nodes.Count < 2)
                throw new Exception("pilot_traffic_points.json node count does not match expected_node_count " + cfg.expected_node_count);
            if (road == null || road.centreline_m == null || road.centreline_m.Count < 2) throw new Exception("pilot_unity_road.json invalid");
            if (cfg.lanes <= 0 || cfg.lane_width_m < cfg.min_lane_width_m - 1e-5f)
                throw new Exception("lane-width gate: lane width " + cfg.lane_width_m + " m is below " + cfg.min_lane_width_m + " m");

            float mpu = cfg.metres_per_unit;   // metres per world unit (1.0 in this pilot); world units = metres / mpu

            if (interactive && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;

            PilotEditorUtil.EnsureDir(PilotEditorUtil.GeneratedDir);
            PilotEditorUtil.EnsureDir(PilotEditorUtil.ScenesDir);

            // ---- 2. force a synchronous reimport so the postprocessor rules are applied before instancing ----
            AssetDatabase.Refresh();
            for (int i = 0; i < meshes.meshes.Count; i++)
            {
                string mpath = PilotEditorUtil.ModelsDir + "/" + meshes.meshes[i].file;
                AssetDatabase.ImportAsset(mpath, ImportAssetOptions.ForceUpdate | ImportAssetOptions.ForceSynchronousImport);
            }
            AssetDatabase.SaveAssets();

            // ---- 3. new empty scene + deterministic lighting -----------------------------------------------
            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.58f, 0.6f, 0.63f, 1f);
            RenderSettings.fog = false;

            StringBuilder log = new StringBuilder();
            log.AppendLine("[PILOT] building " + scene.name + " from Assets/Pilot/Data (M_PER_UNIT = " + mpu.ToString("R") + ")");

            // ---- 4. ground block: 5550 x 3200 m window, top surface at y = ground_top_y_m (-0.02 m), layer 0 ----
            double x0 = cfg.world_x0_m / mpu;
            double x1 = cfg.world_x1_m / mpu;
            double z0 = cfg.world_z0_m / mpu;
            double z1 = cfg.world_z1_m / mpu;
            double gtop = cfg.ground_top_y_m / mpu;
            float gthick = 1f;   // 1 unit thick block under the window
            GameObject ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
            ground.name = "Ground";
            ground.transform.position = new Vector3((float)((x0 + x1) * 0.5), (float)(gtop - gthick * 0.5), (float)((z0 + z1) * 0.5));
            ground.transform.rotation = Quaternion.identity;
            ground.transform.localScale = new Vector3((float)(x1 - x0), gthick, (float)(z1 - z0));
            ground.layer = cfg.layer_ground;
            MeshRenderer groundRend = ground.GetComponent<MeshRenderer>();
            if (groundRend != null) groundRend.sharedMaterial = PilotEditorUtil.GroundMaterial();
            BoxCollider groundBox = ground.GetComponent<BoxCollider>();
            if (groundBox == null) groundBox = ground.AddComponent<BoxCollider>();
            groundBox.enabled = true;
            log.AppendLine("  ground: top y = " + gtop.ToString("F3") + " m, size " + (x1 - x0).ToString("F1") + " x " + (z1 - z0).ToString("F1") + " m, layer " + ground.layer);

            // ---- 5. road meshes: carriageway (13), curb + sidewalk (8), markings (0, no collider) ------------------
            GameObject roadRoot = new GameObject("PilotRoad");
            roadRoot.transform.position = Vector3.zero;
            GameObject carriageway = AddModel(MetaOf(meshes, "carriageway"), roadRoot.transform, "Road_Carriageway", mpu, log);
            GameObject sidewalk = AddModel(MetaOf(meshes, "sidewalk"), roadRoot.transform, "Road_Sidewalk", mpu, log);
            GameObject curb = AddModel(MetaOf(meshes, "curb"), roadRoot.transform, "Road_Curb", mpu, log);
            GameObject markings = AddModel(MetaOf(meshes, "markings"), roadRoot.transform, "Road_Markings", mpu, log);

            // ---- 6. test car: extracted Corolla_traffic BoxCollider + Rigidbody 1200 kg -------------------------
            float[] exp = cfg.car_size_m_xyz_width_height_length;
            float cw = exp[0] / mpu;
            float ch = exp[1] / mpu;
            float cl = exp[2] / mpu;
            float surfY = cfg.road_surface_y_m / mpu;
            TpNodeDto first = tp.nodes[0];
            TpNodeDto second = tp.nodes[1];
            Vector3 startPos = new Vector3((float)(first.world_position.x / mpu), surfY, (float)(first.world_position.z / mpu));
            Vector3 dirStart = new Vector3((float)((second.world_position.x - first.world_position.x) / mpu), 0f, (float)((second.world_position.z - first.world_position.z) / mpu));
            if (dirStart.sqrMagnitude < 1e-8f) dirStart = Vector3.forward;

            GameObject car = new GameObject("TestCar_" + cfg.car_prefab);
            car.layer = cfg.layer_ground;
            car.transform.position = startPos;
            car.transform.rotation = Quaternion.LookRotation(dirStart.normalized, Vector3.up);
            BoxCollider carBox = car.AddComponent<BoxCollider>();
            carBox.size = new Vector3(cw, ch, cl);
            carBox.center = new Vector3(0f, ch * 0.5f, 0f);
            carBox.isTrigger = false;
            Rigidbody rb = car.AddComponent<Rigidbody>();
            rb.mass = cfg.car_mass_kg;
            rb.useGravity = false;
            rb.isKinematic = false;
            rb.constraints = RigidbodyConstraints.FreezePositionY | RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
            rb.interpolation = RigidbodyInterpolation.None;
            rb.collisionDetectionMode = CollisionDetectionMode.Discrete;
            rb.velocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
            PilotCarDriver driver = car.AddComponent<PilotCarDriver>();
            driver.body = rb;
            driver.cruiseSpeedMps = cfg.drive_speed_mps;
            driver.waypointRadiusM = 0.35f;
            driver.turnRateDegPerSec = 720f;

            // stand-in visual: a box of exactly the extracted collider dimensions (the OBB mesh is NOT extracted here)
            GameObject visual = GameObject.CreatePrimitive(PrimitiveType.Cube);
            visual.name = "Visual";
            Collider vc = visual.GetComponent<Collider>();
            if (vc != null) UnityEngine.Object.DestroyImmediate(vc);
            visual.transform.SetParent(car.transform, false);
            visual.transform.localPosition = new Vector3(0f, ch * 0.5f + 0.01f, 0f);
            visual.transform.localRotation = Quaternion.identity;
            visual.transform.localScale = new Vector3(cw, ch, cl);
            visual.layer = cfg.layer_ground;
            MeshRenderer vr = visual.GetComponent<MeshRenderer>();
            if (vr != null) vr.sharedMaterial = PilotEditorUtil.CarMaterial();
            log.AppendLine("  test car: " + car.name + " BoxCollider " + cw.ToString("F5") + " x " + ch.ToString("F5") + " x " + cl.ToString("F5") + " m, mass " + rb.mass.ToString("F1") + " kg, start " + startPos.ToString("F3"));

            // ---- 7. TrafficPoint hierarchy: CityLifeSystem / Traffic road / NewCity / Traffic point x N ----------
            GameObject clRoot = new GameObject("CityLifeSystem");
            GameObject roadGroup = new GameObject("Traffic road");
            roadGroup.transform.SetParent(clRoot.transform, false);
            GameObject newCity = new GameObject("NewCity");
            newCity.transform.SetParent(roadGroup.transform, false);
            PilotNetwork network = clRoot.AddComponent<PilotNetwork>();
            List<TrafficPoint> tps = new List<TrafficPoint>();
            for (int i = 0; i < tp.nodes.Count; i++)
            {
                TpNodeDto d = tp.nodes[i];
                GameObject ngo = new GameObject("Traffic point");
                ngo.transform.SetParent(newCity.transform, false);
                ngo.transform.position = new Vector3((float)(d.world_position.x / mpu), (float)(d.world_position.y / mpu), (float)(d.world_position.z / mpu));
                ngo.transform.rotation = Quaternion.identity;
                ngo.transform.localScale = Vector3.one;
                TrafficPoint t = ngo.AddComponent<TrafficPoint>();
                // confirmed fields only
                t.isGpsOnly = d.is_gps_only;
                t.IsCrosswalk = d.IsCrosswalk != 0;
                t.IsCurrentCrosswalkPhase = d.IsCurrentCrosswalkPhase != 0;
                tps.Add(t);
            }
            for (int i = 0; i < tp.nodes.Count; i++)
            {
                TpNodeDto d = tp.nodes[i];
                if (d.nextPoints != null)
                {
                    for (int k = 0; k < d.nextPoints.Count; k++)
                    {
                        int target = d.nextPoints[k].target_index;
                        if (target < 0 || target >= tps.Count) throw new Exception("nextPoints target index out of range at node " + i);
                        tps[i].nextPoints.Add(tps[target]);
                    }
                }
                if (d.gpsPoints != null)
                {
                    for (int k = 0; k < d.gpsPoints.Count; k++)
                    {
                        int target = d.gpsPoints[k].target_index;
                        if (target < 0 || target >= tps.Count) throw new Exception("gpsPoints target index out of range at node " + i);
                        tps[i].gpsPoints.Add(tps[target]);
                    }
                }
            }
            network.nodes = tps;
            network.BuildLookup();
            log.AppendLine("  TrafficPoint network: " + tps.Count + " nodes, nextPoints wired from JSON target_index, gpsPoints wired from JSON target_index");

            // ---- 8. chase camera + directional light -------------------------------------------------------------
            GameObject camGo = new GameObject("Main Camera");
            camGo.tag = "MainCamera";
            Camera cam = camGo.AddComponent<Camera>();
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0.55f, 0.68f, 0.82f, 1f);
            cam.fieldOfView = 60f;
            cam.nearClipPlane = 0.3f;
            cam.farClipPlane = 4000f;
            PilotCameraFollow follow = camGo.AddComponent<PilotCameraFollow>();
            follow.target = car.transform;
            follow.offset = new Vector3(0f, 6f, -11f);
            follow.lookOffset = new Vector3(0f, 1.1f, 2.5f);
            follow.Snap();

            GameObject lightGo = new GameObject("Directional Light");
            Light light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            light.color = new Color(1f, 0.96f, 0.88f, 1f);
            light.intensity = 1.15f;
            light.shadows = LightShadows.Soft;
            lightGo.transform.rotation = Quaternion.Euler(52f, -35f, 0f);

            // ---- 9. runner with embedded JSON copies -----------------------------------------------------------------
            GameObject runnerGo = new GameObject("PilotTestRunner");
            PilotTestRunner runner = runnerGo.AddComponent<PilotTestRunner>();
            runner.network = network;
            runner.carDriver = driver;
            runner.cameraFollow = follow;
            runner.groundObject = ground;
            runner.carriagewayObject = carriageway;
            runner.sidewalkObject = sidewalk;
            runner.curbObject = curb;
            runner.markingsObject = markings;
            runner.configJson = ReadDataText("pilot_test_config.json");
            runner.roadJson = ReadDataText("pilot_unity_road.json");
            runner.carJson = ReadDataText("pilot_unity_car.json");
            runner.meshesJson = ReadDataText("pilot_unity_meshes.json");
            runner.nodesJson = ReadDataText("pilot_traffic_points.json");
            runner.autoStart = true;
            runner.showGui = true;
            runner.outputSubfolder = "PilotTest";

            // ---- 10. save the scene + register it in Build Settings ---------------------------------------------------
            Physics.SyncTransforms();
            string scenePath = PilotEditorUtil.ScenesDir + "/PilotTest.unity";
            bool saved = EditorSceneManager.SaveScene(scene, scenePath);
            if (!saved) throw new Exception("EditorSceneManager.SaveScene failed for " + scenePath);
            AssetDatabase.SaveAssets();
            AssetDatabase.Refresh();

            List<EditorBuildSettingsScene> scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
            bool present = false;
            for (int i = 0; i < scenes.Count; i++) if (scenes[i].path == scenePath) present = true;
            if (!present)
            {
                scenes.Add(new EditorBuildSettingsScene(scenePath, true));
                EditorBuildSettings.scenes = scenes.ToArray();
            }
            Selection.activeGameObject = runnerGo;

            log.AppendLine("  scene saved: " + scenePath);
            Debug.Log(log.ToString());
            Debug.Log("[PILOT] scene created: " + scenePath + " - open it and press Play. Result: persistentDataPath/PilotTest/pilot_test_result.json, log prefix [PILOT-TEST].");
            if (interactive && !Application.isBatchMode)
            {
                EditorUtility.DisplayDialog("Casablanca Pilot",
                    "PilotTest.unity created at Assets/Pilot/Scenes/PilotTest.unity.\n\n" +
                    "Press Play in the open scene (PilotTestRunner starts automatically).\n" +
                    "The test takes about 25 s of real time at timeScale 8, logs lines prefixed [PILOT-TEST] and " +
                    "writes persistentDataPath/PilotTest/pilot_test_result.json.", "OK");
            }
        }

        // Instantiate an imported OBJ model, apply layer/material/collider rules from the metadata and make sure the
        // mesh sits at the intended world coordinates (corrects Unity's OBJ X-mirroring when detected).
        private static GameObject AddModel(PilotMeshMetaDto meta, Transform parent, string objectName, float mpu, StringBuilder log)
        {
            string path = PilotEditorUtil.ModelsDir + "/" + meta.file;
            GameObject model = AssetDatabase.LoadAssetAtPath<GameObject>(path);
            if (model == null) throw new Exception("model was not imported: " + path);
            GameObject inst = UnityEngine.Object.Instantiate(model);
            inst.name = objectName;
            inst.transform.SetParent(parent, false);
            inst.transform.localPosition = Vector3.zero;
            inst.transform.localRotation = Quaternion.identity;
            inst.transform.localScale = Vector3.one;

            PilotEditorUtil.ApplyToModel(inst, Path.GetFileNameWithoutExtension(path));

            bool corrected = EnsureWorldOrientedMesh(inst, meta, mpu);
            MeshRenderer rend = inst.GetComponentInChildren<MeshRenderer>(true);
            Bounds wb = rend != null ? rend.bounds : new Bounds();
            log.AppendLine("  " + objectName + " (" + meta.file + "): layer " + inst.layer + ", collider " + meta.mesh_collider +
                           ", mesh " + (corrected ? "X-mirror corrected" : "as imported") +
                           ", world bounds min (" + (wb.min.x * mpu).ToString("F3") + ", " + (wb.min.y * mpu).ToString("F3") + ", " + (wb.min.z * mpu).ToString("F3") +
                           ") max (" + (wb.max.x * mpu).ToString("F3") + ", " + (wb.max.y * mpu).ToString("F3") + ", " + (wb.max.z * mpu).ToString("F3") + ") m");
            return inst;
        }

        // Unity mirrors OBJ X on import. When the imported mesh bounds are the X-mirror of the expected bounds, make a
        // corrected mesh asset: X negated, normals X negated, triangle winding reversed. Returns true when corrected.
        private static bool EnsureWorldOrientedMesh(GameObject inst, PilotMeshMetaDto meta, float mpu)
        {
            MeshFilter mf = inst.GetComponentInChildren<MeshFilter>(true);
            MeshCollider mc = inst.GetComponentInChildren<MeshCollider>(true);
            if (mf == null || mf.sharedMesh == null) throw new Exception("imported model has no mesh: " + meta.file);
            Mesh mesh = mf.sharedMesh;
            Bounds b = mesh.bounds;
            double minX = b.min.x * (double)mpu;
            double maxX = b.max.x * (double)mpu;
            double minY = b.min.y * (double)mpu;
            double maxY = b.max.y * (double)mpu;
            double minZ = b.min.z * (double)mpu;
            double maxZ = b.max.z * (double)mpu;
            bool xOk = Math.Abs(minX - meta.bounds_min_m[0]) <= 0.01 && Math.Abs(maxX - meta.bounds_max_m[0]) <= 0.01;
            bool yOk = Math.Abs(minY - meta.bounds_min_m[1]) <= 0.01 && Math.Abs(maxY - meta.bounds_max_m[1]) <= 0.01;
            bool zOk = Math.Abs(minZ - meta.bounds_min_m[2]) <= 0.01 && Math.Abs(maxZ - meta.bounds_max_m[2]) <= 0.01;
            if (xOk && yOk && zOk) return false;

            bool mirrored = Math.Abs(minX + meta.bounds_max_m[0]) <= 0.01 && Math.Abs(maxX + meta.bounds_min_m[0]) <= 0.01;
            if (!mirrored || !yOk || !zOk)
            {
                throw new Exception("imported mesh " + meta.file + " has unexpected bounds [" + minX.ToString("F4") + ", " + minY.ToString("F4") + ", " + minZ.ToString("F4") +
                    "]..[" + maxX.ToString("F4") + ", " + maxY.ToString("F4") + ", " + maxZ.ToString("F4") + "] m; expected [" +
                    meta.bounds_min_m[0].ToString("F4") + ", " + meta.bounds_min_m[1].ToString("F4") + ", " + meta.bounds_min_m[2].ToString("F4") + "]..[" +
                    meta.bounds_max_m[0].ToString("F4") + ", " + meta.bounds_max_m[1].ToString("F4") + ", " + meta.bounds_max_m[2].ToString("F4") + "] m");
            }

            Vector3[] verts = mesh.vertices;
            Vector3[] normals = mesh.normals;
            Vector2[] uv = mesh.uv;
            int[] tris = mesh.triangles;
            for (int i = 0; i < verts.Length; i++) verts[i].x = -verts[i].x;
            for (int i = 0; i < normals.Length; i++) normals[i].x = -normals[i].x;
            for (int i = 0; i + 2 < tris.Length; i += 3)
            {
                int t = tris[i + 1];
                tris[i + 1] = tris[i + 2];
                tris[i + 2] = t;
            }
            Mesh fixedMesh = new Mesh();
            fixedMesh.name = mesh.name + "_PilotWorld";
            fixedMesh.indexFormat = mesh.indexFormat;
            fixedMesh.vertices = verts;
            if (normals.Length == verts.Length) fixedMesh.normals = normals;
            if (uv.Length == verts.Length) fixedMesh.uv = uv;
            fixedMesh.triangles = tris;
            fixedMesh.RecalculateBounds();

            PilotEditorUtil.EnsureDir(PilotEditorUtil.GeneratedDir);
            string assetPath = PilotEditorUtil.GeneratedDir + "/" + Path.GetFileNameWithoutExtension(meta.file) + "_world.asset";
            AssetDatabase.DeleteAsset(assetPath);
            AssetDatabase.CreateAsset(fixedMesh, assetPath);
            mf.sharedMesh = fixedMesh;
            if (mc != null) mc.sharedMesh = fixedMesh;
            Debug.Log("[PILOT] " + meta.file + ": Unity mirrored X on OBJ import; wrote corrected mesh " + assetPath);
            return true;
        }
    }
}
