// Active IsaacSim integration settings.
// This profile contains the knobs operators normally edit. The rest of the
// config tree derives ROS topics, scene defaults, and static prop definitions
// from these values.
{
  // Terrain anchor in WGS84. Used only to place the terrain AOI and to convert
  // GPS fallback positions when use_gps_positions is true.
  lat: 47.836262,
  lon: 11.614310,

  // Square area-of-interest edge length in metres.
  aoi_size_m: 250,

  // Treat [0, 0, 0] as the terrain centre instead of a corner. This keeps the
  // local ROS/KNOW frame centred on the Isaac scene.
  terrain_origin_is_center: true,

  // false means positions below are local [x, y, z] metres. true makes fallback
  // lat/lon/alt positions active for props that do not define init_pos.
  use_gps_positions: false,

  // Spawn placement controls. false uses explicit positions; true lets the
  // forest section choose a nearby glade.
  drone_spawn_in_glade: false,
  carter_spawn_in_glade: false,

  // Forest feature toggles. Glades clear spawn areas; ponds are off for the
  // integration scene to avoid blocking navigation.
  forest_glades_enabled: true,
  forest_ponds_enabled: false,

  // Terrain source. false uses flat/generated terrain; true enables heightmap
  // terrain in terrain.libsonnet.
  use_heightmap: false,

  // Drone RGB camera rate and resolution for all generated drone cameras.
  camera_fps: 1,
  camera_width: 400,
  camera_height: 300,

  // Carter asset and ROS control mode. null uses the extension default USD;
  // "ros" leaves movement to external ROS/Nav2, while "waypoint" lets the
  // extension's SimpleCarterController publish cmd_vel internally.
  carter_usd_path: null,
  carter_use_ros_carter: true,
  carter_control_mode: "ros",
  carter_drive_backend: "cmd_vel",
  carter_cmd_vel_timeout_s: 0.5,
  carter_disable_native_cmd_vel: false,

  // Carter sensors. Cameras stay disabled for the current integration path;
  // lidar remains enabled for ROS consumers.
  carter_remove_front_cameras: true,
  carter_enable_cameras: false,
  carter_enable_lidars: true,
  carter_lidar_far_range_m: 12.5,
  carter_lidar_full_scan: false,
  carter_publish_lidar_static_tf: true,
  carter_lidar_frame_id: "front_3d_lidar",
  carter_lidar_parent_frame_id: "base_link",
  carter_lidar_translation: [0.43, 0.0, 0.10],
  carter_lidar_rotation_rpy: [0.0, 0.0, 0.0],

  // Simulator rates and RTX quality. Lower render quality keeps the extension
  // usable while ROS, PX4, and KNOW are running.
  physics_hz: 100,
  render_hz: 30,
  render_quality: "low",

  // Static entity counts produced by the config sections.
  num_drones: 1,
  num_people: 0,
  num_carters: 1,

  // Conservative forest density: visible canopy with hard instance caps and no
  // grass/shrubs, keeping the UAV/Carter launch and navigation area clear.
  canopy_density_per_m2: 0.001,
  canopy_max_instances: 60,
  forest_canopy_collision_enabled: false,
  grass_max_instances: 0,
  shrubs_max_instances: 0,
  forest_spawn_clearings_enabled: true,
  forest_spawn_clearance_radius_m: 5.0,
  forest_glade_grass_ring_width_m: 0.0,

  // Spawn all configured static agents/props when Isaac starts playing.
  spawn_on_play: true,

  // AUSPEX-AERO launch policy for UAV bridge processes.
  // "disabled" never launches AERO. "manual" leaves launch to an external
  // operator/script. "auto_spawn" tries once when a drone spawns. "auto_retry"
  // keeps retrying if the Docker container is not ready at spawn time.
  aero_launch_mode: "disabled",
  world_manager_aero_enabled: false,
  scene_cache_enabled: false,

  // true checks that the VASA/AERO Docker container is running before launch.
  // Keep this true for auto_retry so the manager can wait cleanly for VASA.
  aero_require_container: true,

  // Retry cadence for auto_retry. 0.0 timeout means keep retrying until launch,
  // the drone is removed, or Isaac shuts down.
  aero_retry_interval_s: 2.0,
  aero_retry_timeout_s: 0.0,

  // ROS namespace and Webots-compatible agent names used by the facade nodes,
  // topics, and AUSPEX-KNOW documents.
  team_namespace: "chipgt",
  drone_agent_names: ["mini1"],
  carter_agent_names: ["irobot2"],

  // Explicit local spawn positions in metres. Drone clearance is intentionally
  // small but nonzero to avoid initial physics contact with the terrain.
  drone_positions: [[0.0, 0.0, 0.0]],
  drone_min_clearance_m: 0.5,
  drone_publish_pose_ros: false,
  carter_positions: [[20.0, 0.0, 0.0]],

  // Static trap/objective prop positions. The ROS objective manager mirrors
  // these into AUSPEX-KNOW as fixed area_objectives.
  object_positions: {
    bear_trap_1: [-20.5, -7.5, 0.0],
    bear_trap_2: [50.0, 25, 0.0],
    bear_trap_3: [30, 50, 0.0],
  },

  // false avoids publishing prop pose topics; KNOW/static objective state is
  // still handled by the ROS objective manager.
  object_publish_pose_ros: false,

  // Optional animal prop positions. Disabled for integration runs. If set true, these positions are used. 
  animal_positions: {
    Elephant_1: [-12.0, 10.0, 0.0],
    Zebra_1: [14.0, -9.0, 0.0],
  },

  // PX4 MAVLink vehicle ID assigned to the first UAV. Additional UAVs increment
  // from this base.
  uav_vehicle_id_base: 1,

  // PX4 checkout used by the Isaac/Pegasus backend. Keep this aligned with the
  // real local SITL build; the old Desktop path is not the active checkout here.
  px4_dir: "/home/qnc/PX4-Autopilot",

  // Static prop toggles.
  static_animals_enabled: false,
  static_objects_enabled: false,
}
