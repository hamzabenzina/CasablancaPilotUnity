// Casablanca 1:1 pilot - data contracts shared by runtime and editor scripts.
// Shapes mirror casablanca_pilot_1to1/data/*.json (all lengths in METRES; world units = metres / M_PER_UNIT).
using System;
using System.Collections.Generic;
using UnityEngine;

namespace CasablancaPilot
{
    // ------------------------------------------------------------------ JSON DTOs
    [Serializable]
    public class Vec3Dto
    {
        public float x;
        public float y;
        public float z;
    }

    [Serializable]
    public class XZDto
    {
        public float x;
        public float z;
    }

    [Serializable]
    public class TpRefDto
    {
        public int target_index;
        public string target_node_id;
    }

    [Serializable]
    public class TpNodeDto
    {
        public int index;
        public string node_id;
        public string name;
        public Vec3Dto world_position;
        public Vec3Dto local_position;
        public bool is_gps_only;
        public int IsCrosswalk;
        public int IsCurrentCrosswalkPhase;
        public List<TpRefDto> nextPoints;
        public List<TpRefDto> gpsPoints;
        public double longitude;
        public double latitude;
    }

    [Serializable]
    public class TpDocDto
    {
        public List<TpNodeDto> nodes;
    }

    [Serializable]
    public class PilotEmbeddedFilesDto
    {
        public string nodes;
        public string road;
        public string car;
        public PilotObjsDto objs;
    }

    [Serializable]
    public class PilotObjsDto
    {
        public string carriageway;
        public string markings;
        public string sidewalk;
        public string curb;
    }

    [Serializable]
    public class PilotTestConfigDto
    {
        public float metres_per_unit;
        public int lanes;
        public float lane_width_m;
        public float carriageway_width_m;
        public float sidewalk_width_m;
        public string oneway_mode;
        public float road_length_m;
        public float world_x0_m;
        public float world_x1_m;
        public float world_z0_m;
        public float world_z1_m;
        public int layer_ground;
        public int layer_sidewalk;
        public int layer_reserved_unused;
        public int layer_road;
        public int layer_bridge;
        public int[] road_mask_layers;
        public int road_mask;
        public int original_route_road_mask_incl_ground;
        public float max_edge_length_m;
        public float edge_target_spacing_m;
        public float min_lane_width_m;
        public float road_surface_y_m;
        public float marking_y_m;
        public float sidewalk_top_y_m;
        public float ground_top_y_m;
        public float curb_top_width_m;
        public float drive_speed_mps;
        public float time_scale;
        public float timeout_realtime_s;
        public float ray_start_above_m;
        public float ray_max_dist_m;
        public float ray_surface_tol_m;
        public float lateral_clearance_min_m;
        public int expected_node_count;
        public int expected_edge_count;
        public int expected_next_refs;
        public int expected_gps_refs;
        public float expected_route_cost_forward_m;
        public float expected_route_cost_backward_m;
        public int expected_route_edges_forward;
        public int expected_route_astar_iterations_python;
        public string car_prefab;
        public float[] car_size_m_xyz_width_height_length;
        public float car_mass_kg;
        public float car_wheel_radius_m;
        public PilotEmbeddedFilesDto files;
    }

    [Serializable]
    public class PilotUnityRoadDto
    {
        public string name;
        public string name_fr;
        public string name_ar;
        public string osm_id;
        public string highway;
        public string oneway_mode;
        public string edge_kind;
        public int lanes;
        public float lane_width_m;
        public float carriageway_width_m;
        public float sidewalk_width_m;
        public float length_m;
        public List<XZDto> centreline_m;
        public List<XZDto> centreline_units;
    }

    [Serializable]
    public class PilotUnityCarPrefabDto
    {
        public string name;
        public float width_m;
        public float height_m;
        public float length_m;
    }

    [Serializable]
    public class PilotUnityCarDto
    {
        public string prefab;
        public string bundle;
        public string bundle_sha256;
        public float width_m;
        public float height_m;
        public float length_m;
        public float mass_kg;
        public float wheel_radius_m;
        public List<PilotUnityCarPrefabDto> all_prefabs;
    }

    [Serializable]
    public class PilotMeshMetaDto
    {
        public string key;
        public string file;
        public string object_name;
        public int layer_index;
        public bool mesh_collider;
        public int triangles;
        public int vertices;
        public float[] bounds_min_m;
        public float[] bounds_max_m;
        public float area_m2;
        public float[] color_rgb;
    }

    [Serializable]
    public class PilotUnityMeshesDto
    {
        public float metres_per_unit;
        public List<PilotMeshMetaDto> meshes;
    }

    // ------------------------------------------------------------------ TrafficPoint component
    // ONLY the confirmed TrafficPoint : CityLifePoint (TypeDefIndex 2607) fields are declared:
    //   nextPoints List<TrafficPoint>, gpsPoints List<TrafficPoint>, isGpsOnly bool,
    //   IsCrosswalk bool, IsCurrentCrosswalkPhase bool.
    // No other (unknown) runtime field name is assumed. A node's graph index is its position
    // in PilotNetwork.nodes; its world position is the Transform position of this GameObject.
    public class TrafficPoint : MonoBehaviour
    {
        public List<TrafficPoint> nextPoints = new List<TrafficPoint>();
        public List<TrafficPoint> gpsPoints = new List<TrafficPoint>();
        public bool isGpsOnly;
        public bool IsCrosswalk;
        public bool IsCurrentCrosswalkPhase;
    }

    // Root of the generated TrafficPoint hierarchy ("CityLifeSystem" object in the pilot scene).
    public class PilotNetwork : MonoBehaviour
    {
        public List<TrafficPoint> nodes = new List<TrafficPoint>();

        private Dictionary<TrafficPoint, int> _lookup;

        public void BuildLookup()
        {
            _lookup = new Dictionary<TrafficPoint, int>();
            if (nodes == null) return;
            for (int i = 0; i < nodes.Count; i++)
            {
                if (nodes[i] != null && !_lookup.ContainsKey(nodes[i])) _lookup.Add(nodes[i], i);
            }
        }

        public int IndexOf(TrafficPoint tp)
        {
            if (tp == null) return -1;
            if (_lookup == null || _lookup.Count != nodes.Count) BuildLookup();
            int idx;
            if (_lookup.TryGetValue(tp, out idx)) return idx;
            // value may be valid even if lookup is stale after an editor rebuild
            BuildLookup();
            return _lookup.TryGetValue(tp, out idx) ? idx : -1;
        }
    }

    // ------------------------------------------------------------------ test result document (persisted as JSON)
    [Serializable]
    public class PilotCheckDto
    {
        public string group;
        public string name;
        public bool pass;
        public string detail;
    }

    [Serializable]
    public class PilotAStarDto
    {
        public string name;
        public bool pass;
        public bool found;
        public double cost_m;
        public double expected_cost_m;
        public double dijkstra_cost_m;
        public double dijkstra_delta_m;
        public int iterations;
        public int expected_iterations_python;
        public int edges;
        public int next_edges;
        public int gps_edges;
        public bool path_contiguous;
        public string detail;
    }

    [Serializable]
    public class PilotDriveDto
    {
        public string name;
        public bool pass;
        public int waypoints;
        public double expected_path_length_m;
        public double distance_travelled_m;
        public float simulated_seconds;
        public float realtime_seconds;
        public int fixed_steps;
        public int ray_samples;
        public int ray_failures;
        public double max_abs_hit_y_delta_m;
        public double max_abs_car_y_delta_m;
        public double max_speed_mps;
        public double max_lateral_offset_m;
        public double max_car_outer_edge_m;
        public double carriageway_half_width_m;
        public double min_lateral_clearance_m;
        public double required_lateral_clearance_m;
        public double final_distance_to_goal_m;
        public bool reached_end;
        public string fired_log;
        public string detail;
    }

    [Serializable]
    public class PilotGeometryStatsDto
    {
        public bool pass;
        public double measured_carriageway_area_m2;
        public double measured_carriageway_width_m;
        public double measured_lane_width_m;
        public double min_lane_width_required_m;
        public bool lane_width_gate_pass;
        public int centreline_ray_samples;
        public int centreline_ray_failures;
        public int lane_ray_samples;
        public int lane_ray_failures;
        public int offroad_ray_samples;
        public int offroad_ray_failures;
        public int sidewalk_ray_samples;
        public int sidewalk_ray_failures;
        public double sidewalk_top_y_m;
        public double ground_top_y_m;
        public int geometry_ray_total;
        public int geometry_ray_failures;
        public string detail;
    }

    [Serializable]
    public class PilotTestResultDto
    {
        public bool pass;
        public string status;
        public string summary;
        public string started_utc;
        public string finished_utc;
        public string unity_version;
        public string platform;
        public string scene_name;
        public string data_persistent_path;
        public string result_file;
        public float time_scale;
        public float total_realtime_seconds;
        public float total_simulated_seconds;
        public int check_count;
        public int check_failed;
        public List<PilotCheckDto> checks = new List<PilotCheckDto>();
        public PilotAStarDto astar_forward;
        public PilotAStarDto astar_backward;
        public PilotGeometryStatsDto geometry;
        public PilotDriveDto drive_forward;
        public PilotDriveDto drive_backward;
    }
}
