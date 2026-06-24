// config.jsonnet

local terrainSection = import 'sections/terrain.libsonnet';
local droneSection = import 'sections/drones.libsonnet';
local characterSection = import 'sections/characters.libsonnet';
local forestSection = import 'sections/forest.libsonnet';


//  DEMO SETTINGS — 

local demo_config = "integration_config";


local configs = {
  // 
  config1: {
    lat: 47.836262,
    lon: 11.614310,
    aoi_size_m: 200,
    use_heightmap: false,
    camera_fps: 10,
    camera_width: 800,
    camera_height: 600,
    physics_hz: 100,
    render_hz: 30,
    render_quality: "high",
    num_drones: 1,
    num_people: 1,
    num_carters: 0,
    canopy_density_per_m2: 0.05,
    canopy_max_instances: 50,
    grass_max_instances: 300,
    shrubs_max_instances: 50,
  },

  // Webots Equivalent parity scene for WORLD=isaac:
  // one UAV ranger (mini1) and one UGV ranger (irobot2) in the backend local
  // frame. The Isaac extension owns the static spawn; ape_e2e starts ROS
  // managers after /world_manager/ready.
  integration_config: {
    lat: 47.836262,
    lon: 11.614310,
    aoi_size_m: 250,
    terrain_origin_is_center: true,
    use_gps_positions: false,
    drone_spawn_in_glade: false,
    carter_spawn_in_glade: false,
    forest_glades_enabled: true,
    forest_ponds_enabled: false,
    use_heightmap: false,
    camera_fps: 1,
    camera_width: 640, // 640x480
    camera_height: 480,
    carter_usd_path: null,
    carter_use_ros_carter: true,
    // Use "ros" for external ROS/Nav2 control. "waypoint" enables the
    // extension's SimpleCarterController and it will publish cmd_vel itself.
    carter_control_mode: "ros",
    carter_drive_backend: "cmd_vel",
    carter_cmd_vel_timeout_s: 0.5,
    carter_disable_native_cmd_vel: false,
    carter_remove_front_cameras: true,
    carter_enable_cameras: false,
    carter_enable_lidars: true,
    carter_lidar_far_range_m: 12.5,
    carter_lidar_full_scan: true,
    carter_publish_lidar_static_tf: true,
    carter_lidar_frame_id: "front_3d_lidar",
    carter_lidar_parent_frame_id: "base_link",
    carter_lidar_translation: [0.43, 0.0, 0.10],
    carter_lidar_rotation_rpy: [0.0, 0.0, 0.0],
    physics_hz: 90,
    render_hz: 30,
    render_quality: "low",
    num_drones: 1,
    num_people: 0,
    num_carters: 1,
    // Conservative forest preset: a small visible canopy with hard instance
    // caps, while keeping the UAV/Carter launch area clear.
    canopy_density_per_m2: 0.001,
    canopy_max_instances: 60,
    grass_max_instances: 0,
    shrubs_max_instances: 0,
    forest_spawn_clearings_enabled: true,
    forest_spawn_clearance_radius_m: 5.0,
    forest_glade_grass_ring_width_m: 0.0,
    spawn_on_play: true,
    team_namespace: "chipgt",
    drone_agent_names: ["mini1"],
    carter_agent_names: ["irobot2"],

    
    // Leave enough clearance for the Iris body and landing
    // gear; too-low spawn clearance can let physics settle the vehicle upside
    // down before takeoff.
    drone_positions: [[0.0, 1.0, 0.0]],
    drone_min_clearance_m: 0.1,
    carter_positions: [[0.0, 0.0, 0.0]],

    // IRL environment manager writes into AUSPEX KNOW as fixed objectives.
    object_positions: {
      bear_trap_1: [-20.5, -7.5, 0.0],
      bear_trap_2: [50.0, 25, 0.0],
      bear_trap_3: [30, 50, 0.0],
    },
    object_publish_pose_ros: false,
    animal_positions: {
      Elephant_1: [-12.0, 10.0, 0.0],
      Zebra_1: [14.0, -9.0, 0.0],
    },
    uav_vehicle_id_base: 4,
    demo_animals_enabled: false,
    demo_objects_enabled: true,
  },
};

local demo = configs[demo_config];

local optional(name, fallback) =
  if std.objectHas(demo, name) then demo[name] else fallback;

local settings = {
  // Global counts and runtime basics.
  num_drones: demo.num_drones,
  num_people: demo.num_people,
  num_carters: demo.num_carters,
  base_port: 5555,
  base_log_port: 6000,
  physics_hz: demo.physics_hz,
  render_hz: demo.render_hz,
  render_quality: demo.render_quality,
  cache_root: "cache",
  px4_dir: "/home/qnc/Desktop/PX4-Autopilot",
  default_publish_mode: "ros",

  // Area of interest location + size — drives terrain.libsonnet mesh + placement.
  aoi_lat: demo.lat,
  aoi_lon: demo.lon,
  aoi_length_m: demo.aoi_size_m,
  aoi_width_m: demo.aoi_size_m,

  // Forest / vegetation scale — consumed by forest.libsonnet.
  forest_canopy_density_per_m2: demo.canopy_density_per_m2,
  forest_canopy_max_instances: demo.canopy_max_instances,
  forest_grass_max_instances: demo.grass_max_instances,
  forest_shrubs_max_instances: demo.shrubs_max_instances,

  // Drone camera resolution / rate — see demo.camera_* above. Applies to ALL
  // drone cameras (RGB follow/front + stereo-depth).
  drone_camera_fps: demo.camera_fps,
  drone_camera_width: demo.camera_width,
  drone_camera_height: demo.camera_height,
  drone_depth_layers: 1,
  carter_lidar_far_range_m: optional("carter_lidar_far_range_m", 2.5),
  carter_lidar_full_scan: optional("carter_lidar_full_scan", false),
  carter_usd_path: optional("carter_usd_path", null),
  carter_use_ros_carter: optional("carter_use_ros_carter", true),
  carter_control_mode: optional("carter_control_mode", "ros"),
  carter_drive_backend: optional("carter_drive_backend", "cmd_vel"),
  carter_cmd_vel_timeout_s: optional("carter_cmd_vel_timeout_s", 0.5),
  carter_disable_native_cmd_vel: optional("carter_disable_native_cmd_vel", false),
  carter_remove_front_cameras: optional("carter_remove_front_cameras", false),
  carter_enable_lidars: optional("carter_enable_lidars", true),
  carter_publish_lidar_static_tf: optional("carter_publish_lidar_static_tf", true),
  carter_lidar_frame_id: optional("carter_lidar_frame_id", "front_3d_lidar"),
  carter_lidar_parent_frame_id: optional("carter_lidar_parent_frame_id", "base_link"),
  carter_lidar_translation: optional("carter_lidar_translation", [0.43, 0.0, 0.10]),
  carter_lidar_rotation_rpy: optional("carter_lidar_rotation_rpy", [0.0, 0.0, 0.0]),
  carter_enable_cameras: optional("carter_enable_cameras", true),
  enable_motion_bvh: true,

  // Common boolean toggles. Keep the user-facing on/off switches here.
  // Runtime-spawn mode: build the world shell on play, but do not spawn any
  // configured agents/props until the world-manager ROS service receives a
  // request.
  performance_monitor_enabled: optional("performance_monitor_enabled", true),
  performance_monitor_log_period_s: optional("performance_monitor_log_period_s", 5.0),
  ros_clock_publisher_enabled: optional("ros_clock_publisher_enabled", true),
  spawn_on_play: optional("spawn_on_play", false),
  team_namespace: optional("team_namespace", "chipgt"),
  drone_agent_names: optional("drone_agent_names", []),
  carter_agent_names: optional("carter_agent_names", []),
  uav_vehicle_id_base: optional("uav_vehicle_id_base", 1),
  drone_min_clearance_m: optional("drone_min_clearance_m", 1.0),
  demo_animals_enabled: optional("demo_animals_enabled", true),
  demo_objects_enabled: optional("demo_objects_enabled", true),
  object_publish_pose_ros: optional("object_publish_pose_ros", false),
  enable_follow_cameras: false,
  use_gps_positions: optional("use_gps_positions", true),
  gps_clamp_to_aoi: optional("gps_clamp_to_aoi", true),
  terrain_origin_is_center: optional("terrain_origin_is_center", false),
  searchlight_enable_color_temperature: true,
  searchlight_beam_enabled: false,
  front_camera_zmq_publisher: false,
  terrain_use_utm: true,
  terrain_ignore_heightmap: !demo.use_heightmap,  // see demo.use_heightmap above
  terrain_use_masks: true,
  terrain_mask_randomize_uv: false,
  terrain_write_displacement_volume: false,
  search_area_visible: false, // whether to spawn a visual marker for the search area defined in terrain.libsonnet
  px4_autolaunch: true,
  px4_enable_lockstep: false,
  drone_publish_pose_ros: true,
  animal_publish_pose_ros: true,
  drone_spawn_in_glade: optional("drone_spawn_in_glade", true),
  people_spawn_in_glade: true,
  carter_spawn_in_glade: optional("carter_spawn_in_glade", true),
  people_loop_targets: true,
  carter_loop_targets: false,
  forest_canopy_random_yaw: true,
  forest_glades_enabled: optional("forest_glades_enabled", true),
  forest_ponds_enabled: optional("forest_ponds_enabled", true),
  forest_spawn_clearings_enabled: optional("forest_spawn_clearings_enabled", false),
  forest_spawn_clearance_radius_m: optional("forest_spawn_clearance_radius_m", 6.0),
  forest_glade_grass_ring_width_m: optional("forest_glade_grass_ring_width_m", 1.5),
  forest_glade_grass_random_yaw: true,
  forest_glade_use_discs: false,
  forest_glades_visible: false,
  forest_disc_z_offset_m: 0.01,
  forest_pond_use_discs: false,
  forest_ponds_visible: false,
  forest_pond_grass_random_yaw: true,
  forest_grass_random_yaw: true,
  forest_grass_remove_collision: true,
  forest_shrubs_random_yaw: true,
  forest_debris_random_yaw: true,
  startup_view_focus_on_play: true,
  default_scene_sky_enabled: true,
  default_scene_sky_cumulus_enabled: true,
  default_scene_disable_env_sun_light: true,
  default_scene_stop_sunstudy: true,
  distant_light_enable_color_temperature: true,
  distant_light_normalize: false,
  distant_light_visible_in_primary_ray: true,
  distant_light_disable_fog_interaction: false,
  dome_light_enabled: false,
  scene_cache_enabled: true,
  drone_positions: optional("drone_positions", null),
  carter_positions: optional("carter_positions", null),
  object_positions: optional("object_positions", {}),
  animal_positions: optional("animal_positions", {}),
};

local terrain = terrainSection(settings);
local droneConfigRaw = droneSection(settings, terrain);
local characterConfigRaw = characterSection(settings, terrain);
local forestConfig = forestSection(settings, terrain);

local agent_name(names, i, fallback) =
  if std.length(names) >= i then names[i - 1] else fallback;

local agent_ns(name) = settings.team_namespace + "/" + name;

local indexed_or_null(values, i) =
  if values != null && std.length(values) >= i then values[i - 1] else null;

local field_if(name, value) =
  if value == null then {} else { [name]: value };

local topic(ns, suffix) = "/" + ns + "/" + suffix;

local entity_topics(ns) = {
  pose: topic(ns, "pose"),
  set_target: topic(ns, "set_target"),
  odometry: topic(ns, "odometry"),
  odom: topic(ns, "odom"),
  is_flying: topic(ns, "is_flying"),
  cmd_vel: topic(ns, "cmd_vel"),
  front_camera_image_raw: topic(ns, "front_camera/image_raw"),
};

local object_pose_topic(identifier) = "/" + identifier + "/pose";

local object_position_fields(name, fallback) =
  if std.objectHas(settings.object_positions, name) then
    { init_pos: settings.object_positions[name] }
  else
    fallback;

local animal_position_fields(name, fallback) =
  if std.objectHas(settings.animal_positions, name) then
    { init_pos: settings.animal_positions[name] }
  else
    fallback;

local front_camera(agent, ns, i) = {
  local topics = entity_topics(ns),
  [agent + "_frontCamera"]: {
    type: "camera",
    X: 0.15,
    Y: 0.0,
    Z: 0.0,
    Roll: 0,
    Pitch: -90,
    Yaw: 0,
    fov: 90,
    resolution: [settings.drone_camera_width, settings.drone_camera_height],
    publish_rate: settings.drone_camera_fps,
    publisher: settings.default_publish_mode,
    zmq_port: settings.base_port + (i - 1) * 3 + 1,
    ros2_topic: topics.front_camera_image_raw,
    name: agent + "_frontCamera",
  },
};

local droneConfig = droneConfigRaw {
  drones: [
    local agent = agent_name(settings.drone_agent_names, i, "drone_" + std.toString(i));
    local ns = agent_ns(agent);
    local topics = entity_topics(ns);
    local spawn_position = indexed_or_null(settings.drone_positions, i);
    droneConfigRaw.drones[i - 1] + {
      ros_topic_identifier: ns,
      pose_topic: topics.pose,
      odometry_topic: topics.odometry,
      odom_topic: topics.odom,
      is_flying_topic: topics.is_flying,
      aero_platform_id: settings.team_namespace + "_" + agent,
      px4_mavlink_backend: droneConfigRaw.drones[i - 1].px4_mavlink_backend + {
        vehicle_id: settings.uav_vehicle_id_base + i - 1,
      },
      min_clearance_m: settings.drone_min_clearance_m,
      sensors: {
        publish_mode: settings.default_publish_mode,
        zmq_base_port: settings.base_port,
        cameras: [front_camera(agent, ns, i)],
      },
    } + field_if("position", spawn_position)
    for i in std.range(1, std.length(droneConfigRaw.drones))
  ],
};

local characterConfig = characterConfigRaw {
  people: [
    local base = characterConfigRaw.people[i - 1];
    local ns = std.asciiLower(base.stage_prefix);
    local topics = entity_topics(ns);
    base + {
      ros_topic_identifier: ns,
      pose_topic: topics.pose,
      set_target_topic: topics.set_target,
    }
    for i in std.range(1, std.length(characterConfigRaw.people))
  ],
  carters: [
    local agent = agent_name(settings.carter_agent_names, i, "irobot" + std.toString(i));
    local ns = agent_ns(agent);
    local topics = entity_topics(ns);
    local spawn_position = indexed_or_null(settings.carter_positions, i);
    characterConfigRaw.carters[i - 1] + {
      ros_namespace: ns,
      ros_topic_identifier: ns,
      cmd_vel_topic: topics.cmd_vel,
      pose_topic: topics.pose,
      odom_topic: topics.odom,
      odometry_topic: topics.odometry,
      odom_matcher_topic: topic(ns, "odom_matcher"),
      set_target_topic: topics.set_target,
      navigate_to_pose_topic: topic(ns, "navigate_to_pose"),
      use_ros_carter: settings.carter_use_ros_carter,
      control_mode: settings.carter_control_mode,
      usd_path: settings.carter_usd_path,
      drive_backend: settings.carter_drive_backend,
      cmd_vel_timeout_s: settings.carter_cmd_vel_timeout_s,
      disable_native_cmd_vel: settings.carter_disable_native_cmd_vel,
      remove_front_cameras: settings.carter_remove_front_cameras,
      enable_lidars: settings.carter_enable_lidars,
      publish_lidar_static_tf: settings.carter_publish_lidar_static_tf,
      lidar_frame_id: settings.carter_lidar_frame_id,
      lidar_parent_frame_id: settings.carter_lidar_parent_frame_id,
      lidar_translation: settings.carter_lidar_translation,
      lidar_rotation_rpy: settings.carter_lidar_rotation_rpy,
      enable_cameras: settings.carter_enable_cameras,
      targets: null,
      targets_gps: null,
      loop: false,
    } + field_if("init_pos", spawn_position)
    for i in std.range(1, std.length(characterConfigRaw.carters))
  ],
};

{
  spawn_objects: { on_play: settings.spawn_on_play },
  world_manager: {
    enabled: true,
    node_name: "world_manager",
    add_service: "/world_manager/add",
    remove_service: "/world_manager/remove",
    spawn_service: "/world_manager/spawn",
    spawn_topic: "/world_manager/spawn_string",
    aero: {
      enabled: true,
      container: "vas_primum",
      log_level: "info",
      enable_rtsp: false,
      host_log_dir: "/tmp/auspex_aero",
      container_home_root: "/tmp/world_manager_aero",
    },
  },

  // Active viewport behavior after agents are spawned.
  startup_view: {
    focus_on_play: settings.startup_view_focus_on_play,
    target_prim_path: "/World/Drones/Drone_1",
    target_name: null,
    perspective_camera_path: "/OmniverseKit_Persp",
  },

  // Global physics rate (Hz). Used by spawner to configure both Pegasus
  // world (physics_dt = 1/physics_hz) and the PhysX scene timestep.
  physics_hz: settings.physics_hz,

  // Render rate (Hz), decoupled from physics. Lower = less GPU work per second.
  // Consumed by the world setup in spawner.py / ui_builder.py (rendering_dt).
  render_hz: settings.render_hz,

  // RTX visual quality: "low" | "medium" | "high". Applied as carb /rtx/*
  // settings at extension startup (see extension.py _apply_render_quality).
  render_quality: settings.render_quality,
  enable_motion_bvh: settings.enable_motion_bvh,
  performance_monitor: {
    enabled: settings.performance_monitor_enabled,
    log_period_s: settings.performance_monitor_log_period_s,
    log_when_paused: true,
  },
  ros_clock_publisher: {
    enabled: settings.ros_clock_publisher_enabled,
    topic: "/clock",
    node_name: "auspex_isaac_clock",
    log_time_resets: true,
  },

  camera_defaults: droneConfig.camera_defaults,

  "default_scene.sky": {
    enabled: settings.default_scene_sky_enabled,
    sky_url: "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/CloudySky.usd",
    cloud_coverage: 0.5,
    // Global haze to make light beams visible
    haze: 0.6,
    cumulus_enabled: settings.default_scene_sky_cumulus_enabled,
    current_date: "2025-01-20",
    current_time_h: 15.0,
    latitude: 5.1650,
    longitude: 102.8400,
    north_orientation_deg: 0.0,
    disable_env_sun_light: settings.default_scene_disable_env_sun_light,
    stop_sunstudy: settings.default_scene_stop_sunstudy,
    // tame the sky-imported dome light so it doesn't wash out the scene
    tame_dome_intensity: 0.35,
    tame_dome_exposure: -1.5,
  },

  "default_scene.distant_light": {
    path: "/World/Lights/Sun",
    translate: [0.0, 0.0, 0.0],
    rotate_xyz_deg: [-55.0, 30.0, 0.0],
    scale: [1.0, 1.0, 1.0],
    color: [1.0, 0.92, 0.82],
    enable_color_temperature: settings.distant_light_enable_color_temperature,
    color_temperature: 5500.0,
    intensity: 1.0,
    exposure: 10.0,
    normalize: settings.distant_light_normalize,
    angle: 0.53,
    diffuse: 1.0,
    specular: 1.0,
    visible_in_primary_ray: settings.distant_light_visible_in_primary_ray,
    disable_fog_interaction: settings.distant_light_disable_fog_interaction,
  },

  "default_scene.dome_light": {
    enabled: settings.dome_light_enabled,
    path: "/World/Lights/Dome",
    intensity: 3000.0,
    exposure: 0.0,
    color: [1.0, 1.0, 1.0],
    texture_file: null,
  },

  scene_cache: {
    enabled: settings.scene_cache_enabled,
    dir: settings.cache_root,
  },

  objects: {
    drones: droneConfig.drones,
    people: characterConfig.people,
    carters: characterConfig.carters,
    // Static animal props. Each entry references a USD/USDZ file and a coordinate.
    //  - Position: init_pos ([x, y, z] terrain-local metres) OR, when
    //    settings.use_gps_positions is true, lat/lon/alt.
    //  - usd_path: absolute local path, http(s)/omniverse URL, or asset-root-relative.
    //  - Scale to real-world size: set target_height_m (shoulder/standing height)
    //    or target_length_m. The model's bbox is measured and uniformly scaled to
    //    match, so animals match people/Carter metres regardless of how the asset
    //    was authored. Leave both unset to use the raw model size * scale.
    //  - source_up_axis: "Y" for typical .usdz (ARKit/SketchFab), "Z" if authored Z-up.
    //  - snap_to_terrain grounds the feet onto the terrain surface.
    animals: if settings.demo_animals_enabled then [
      {
        stage_prefix: "Elephant_1",
        usd_path: "/home/qnc/Desktop/3dModels/Elephant.usdz",
      } + animal_position_fields("Elephant_1", {
        lat: demo.lat + 0.001,
        lon: demo.lon,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "elephant_1",
        pose_topic: object_pose_topic("elephant_1"),
        init_yaw: 0.0,
        target_height_m: 1.85,
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.animal_publish_pose_ros,
        pose_publish_hz: 10.0,
      },
      {
        stage_prefix: "Zebra_1",
        usd_path: "/home/qnc/Desktop/3dModels/Zebra.usdz",
      } + animal_position_fields("Zebra_1", {
        lat: demo.lat - 0.001,
        lon: demo.lon,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "zebra_1",
        pose_topic: object_pose_topic("zebra_1"),
        init_yaw: 1.5708,
        target_height_m: 1.4,  // zebra shoulder height
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.animal_publish_pose_ros,
        pose_publish_hz: 10.0,
      },
    ] else [],
    // Generic static props. Type-agnostic: reference ANY USD/USDZ file and a
    // coordinate. Same options as `animals` above:
    //  - Position: init_pos ([x, y, z] terrain-local metres) OR, when
    //    settings.use_gps_positions is true, lat/lon/alt.
    //  - usd_path: absolute local path, http(s)/omniverse URL, or asset-root-relative.
    //  - Scale: set target_height_m or target_length_m to scale to a real-world
    //    size, or leave both unset to use the raw model size * scale.
    //  - source_up_axis: "Y" for typical .usdz (ARKit/SketchFab), "Z" if Z-up.
    //  - snap_to_terrain grounds the prop's base onto the terrain surface.
    // Props land under /World/Objects/<stage_prefix>.
    objects: if settings.demo_objects_enabled then [
      // Bear traps: jaw span around 40-50 cm.
      {
        stage_prefix: "bear_trap_1",
        usd_path: "/home/qnc/Desktop/3dModels/bear_trap.usdz",
      } + object_position_fields("bear_trap_1", {
        lat: demo.lat + 0.000020,
        lon: demo.lon + 0.000015,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "bear_trap_1",
        pose_topic: object_pose_topic("bear_trap_1"),
        init_yaw: 0.0,
        target_length_m: 0.45,
        scale: 0.90,
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.object_publish_pose_ros,
        pose_publish_hz: 10.0,
      },
      {
        stage_prefix: "bear_trap_2",
        usd_path: "/home/qnc/Desktop/3dModels/bear_trap.usdz",
      } + object_position_fields("bear_trap_2", {
        lat: demo.lat - 0.000020,
        lon: demo.lon + 0.000015,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "bear_trap_2",
        pose_topic: object_pose_topic("bear_trap_2"),
        init_yaw: 0.8,
        target_length_m: 0.45,
        scale: 1.00,
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.object_publish_pose_ros,
        pose_publish_hz: 10.0,
      },

      {
        stage_prefix: "bear_trap_3",
        usd_path: "/home/qnc/Desktop/3dModels/bear_trap.usdz",
      } + object_position_fields("bear_trap_3", {
        lat: demo.lat + 0.000030,
        lon: demo.lon,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "bear_trap_3",
        pose_topic: object_pose_topic("bear_trap_3"),
        init_yaw: 0.35,
        target_length_m: 0.45,
        scale: 0.90,
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.object_publish_pose_ros,
        pose_publish_hz: 10.0,
      },
    ] else [],
    forest: forestConfig,
    terrain_config: terrain.terrain_config,
  },
}
