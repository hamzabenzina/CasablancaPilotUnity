// Casablanca 1:1 pilot - editor helpers + model import postprocessor (Unity 2022.3.62f2).
//
// Every pilot model (Assets/Pilot/Models/pilot_road_*.obj) is imported with:
//   globalScale = 1, no axis conversion, normals imported, readable mesh (needed to measure the lane width in-engine)
//   MeshCollider on carriageway / sidewalk / curb, NO collider on markings
//   layer = 13 (carriageway), 8 (sidewalk + curb), 0 (markings) - indices only, layer names are never referenced
//   one generated material per mesh in Assets/Pilot/Materials (Standard for Built-in, URP/Lit for URP projects)
using System;
using System.IO;
using UnityEditor;
using UnityEngine;
using CasablancaPilot;

namespace CasablancaPilot.EditorTools
{
    public static class PilotEditorUtil
    {
        public const string Root = "Assets/Pilot";
        public const string ModelsDir = "Assets/Pilot/Models";
        public const string DataDir = "Assets/Pilot/Data";
        public const string MaterialsDir = "Assets/Pilot/Materials";
        public const string GeneratedDir = "Assets/Pilot/Generated";
        public const string ScenesDir = "Assets/Pilot/Scenes";

        public static void EnsureDir(string dir)
        {
            dir = dir.Replace('\\', '/').TrimEnd('/');
            if (dir.Length == 0 || AssetDatabase.IsValidFolder(dir)) return;
            string parent = Path.GetDirectoryName(dir).Replace('\\', '/');
            string leaf = Path.GetFileName(dir);
            if (!AssetDatabase.IsValidFolder(parent)) EnsureDir(parent);
            AssetDatabase.CreateFolder(parent, leaf);
        }

        public static T LoadData<T>(string fileName) where T : class
        {
            string path = DataDir + "/" + fileName;
            TextAsset ta = AssetDatabase.LoadAssetAtPath<TextAsset>(path);
            if (ta == null)
            {
                throw new FileNotFoundException("Pilot data file not found in the Unity project: " + path +
                    " (copy casablanca_pilot_1to1/unity/PilotTest/Assets/Pilot/Data into the project first)");
            }
            return JsonUtility.FromJson<T>(ta.text);
        }

        public static bool TryGetMeshMeta(string baseName, out PilotMeshMetaDto meta)
        {
            meta = null;
            try
            {
                PilotUnityMeshesDto all = LoadData<PilotUnityMeshesDto>("pilot_unity_meshes.json");
                if (all == null || all.meshes == null) return false;
                for (int i = 0; i < all.meshes.Count; i++)
                {
                    PilotMeshMetaDto m = all.meshes[i];
                    if (m != null && m.file == baseName + ".obj")
                    {
                        meta = m;
                        return true;
                    }
                }
            }
            catch (Exception)
            {
                // data not imported yet - callers fall back to the fixed defaults below and the scene builder re-applies everything
            }
            return false;
        }

        public static Shader PickLitShader()
        {
            bool srp = UnityEngine.Rendering.GraphicsSettings.currentRenderPipeline != null;
            string[] names = srp
                ? new string[] { "Universal Render Pipeline/Lit", "HDRP/Lit", "Standard", "Sprites/Default" }
                : new string[] { "Standard", "Universal Render Pipeline/Lit", "Sprites/Default" };
            for (int i = 0; i < names.Length; i++)
            {
                Shader s = Shader.Find(names[i]);
                if (s != null) return s;
            }
            return Shader.Find("Sprites/Default");
        }

        public static Material EnsureMaterial(string name, Color color, float smoothness, float metallic)
        {
            EnsureDir(MaterialsDir);
            string path = MaterialsDir + "/" + name + ".mat";
            Shader shader = PickLitShader();
            Material mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(shader);
                mat.name = name;
                AssetDatabase.CreateAsset(mat, path);
            }
            else if (shader != null && mat.shader != shader)
            {
                mat.shader = shader;
            }
            if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", color);
            if (mat.HasProperty("_Color")) mat.SetColor("_Color", color);
            if (mat.HasProperty("_Smoothness")) mat.SetFloat("_Smoothness", smoothness);
            if (mat.HasProperty("_Glossiness")) mat.SetFloat("_Glossiness", smoothness);
            if (mat.HasProperty("_Metallic")) mat.SetFloat("_Metallic", metallic);
            EditorUtility.SetDirty(mat);
            return mat;
        }

        public static Material CarMaterial()
        {
            return EnsureMaterial("Pilot_TestCar_mat", new Color(0.82f, 0.22f, 0.18f, 1f), 0.35f, 0.1f);
        }

        public static Material GroundMaterial()
        {
            return EnsureMaterial("Pilot_Ground_mat", new Color(0.36f, 0.38f, 0.33f, 1f), 0.05f, 0f);
        }

        // Apply layer / material / collider rules to a model instance (or the imported model asset).
        // Layer indices: carriageway 13, sidewalk + curb 8, markings 0 - names are never used.
        public static void ApplyToModel(GameObject go, string baseName)
        {
            if (go == null) return;
            PilotMeshMetaDto meta;
            bool hasMeta = TryGetMeshMeta(baseName, out meta);
            int layer = hasMeta ? meta.layer_index : (baseName == "pilot_road_carriageway" ? 13 : (baseName == "pilot_road_markings" ? 0 : 8));
            bool wantCollider = hasMeta ? meta.mesh_collider : baseName != "pilot_road_markings";
            Color col = new Color(0.6f, 0.6f, 0.6f, 1f);
            if (hasMeta && meta.color_rgb != null && meta.color_rgb.Length == 3)
            {
                col = new Color(meta.color_rgb[0], meta.color_rgb[1], meta.color_rgb[2], 1f);
            }
            string matName = "Pilot_" + baseName.Replace("pilot_road_", "") + "_mat";
            float smooth = baseName == "pilot_road_markings" ? 0.05f : 0.18f;
            Material mat = EnsureMaterial(matName, col, smooth, 0f);

            Transform[] ts = go.GetComponentsInChildren<Transform>(true);
            for (int i = 0; i < ts.Length; i++) ts[i].gameObject.layer = layer;

            MeshRenderer[] rends = go.GetComponentsInChildren<MeshRenderer>(true);
            for (int i = 0; i < rends.Length; i++)
            {
                rends[i].sharedMaterial = mat;
                rends[i].shadowCastingMode = baseName == "pilot_road_markings"
                    ? UnityEngine.Rendering.ShadowCastingMode.Off
                    : UnityEngine.Rendering.ShadowCastingMode.On;
            }

            MeshFilter[] filters = go.GetComponentsInChildren<MeshFilter>(true);
            for (int i = 0; i < filters.Length; i++)
            {
                MeshFilter mf = filters[i];
                MeshCollider mc = mf.GetComponent<MeshCollider>();
                if (wantCollider)
                {
                    if (mc == null) mc = mf.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = mf.sharedMesh;
                    mc.convex = false;
                    mc.isTrigger = false;
                    mc.enabled = true;
                }
                else if (mc != null)
                {
                    UnityEngine.Object.DestroyImmediate(mc, true);
                }
            }
        }
    }

    public class PilotAssetPostprocessor : AssetPostprocessor
    {
        public override uint GetVersion()
        {
            return 4;
        }

        private static bool IsPilotModel(string path)
        {
            string p = path.Replace('\\', '/');
            return p.StartsWith(PilotEditorUtil.ModelsDir + "/") && p.EndsWith(".obj");
        }

        private void OnPreprocessModel()
        {
            if (!IsPilotModel(assetPath)) return;
            string baseName = Path.GetFileNameWithoutExtension(assetPath);
            if (!baseName.StartsWith("pilot_road_")) return;

            ModelImporter mi = (ModelImporter)assetImporter;
            mi.globalScale = 1f;
            mi.useFileScale = false;
            mi.fileScale = 1f;
            mi.importNormals = ModelImporterNormals.Import;
            mi.importTangents = ModelImporterTangents.CalculateMikk;
            mi.materialImportMode = ModelImporterMaterialImportMode.None;
            mi.isReadable = true;
            mi.meshCompression = ModelImporterMeshCompression.Off;
            mi.addCollider = baseName != "pilot_road_markings";
            mi.importAnimation = false;
            mi.animationType = ModelImporterAnimationType.None;
            mi.importCameras = false;
            mi.importLights = false;
            mi.importBlendShapes = false;
        }

        private void OnPostprocessModel(GameObject g)
        {
            if (!IsPilotModel(assetPath)) return;
            string baseName = Path.GetFileNameWithoutExtension(assetPath);
            if (!baseName.StartsWith("pilot_road_")) return;
            PilotEditorUtil.ApplyToModel(g, baseName);
        }
    }

    public static class PilotModelMenu
    {
        [MenuItem("Tools/Casablanca Pilot/Reimport Pilot Models")]
        public static void ReimportModels()
        {
            PilotUnityMeshesDto meshes = PilotEditorUtil.LoadData<PilotUnityMeshesDto>("pilot_unity_meshes.json");
            if (meshes == null || meshes.meshes == null)
            {
                Debug.LogError("[PILOT] pilot_unity_meshes.json missing or invalid under Assets/Pilot/Data");
                return;
            }
            for (int i = 0; i < meshes.meshes.Count; i++)
            {
                string path = PilotEditorUtil.ModelsDir + "/" + meshes.meshes[i].file;
                AssetDatabase.ImportAsset(path, ImportAssetOptions.ForceUpdate | ImportAssetOptions.ForceSynchronousImport);
                Debug.Log("[PILOT] reimported " + path);
            }
            AssetDatabase.SaveAssets();
            Debug.Log("[PILOT] pilot models reimported (" + meshes.meshes.Count + " OBJ files)");
        }
    }
}
