function(integration_config)
  local optional(name, fallback) =
    if std.objectHas(integration_config, name) then integration_config[name] else fallback;
  local teams = integration_config.teams;
  local drone_agent_names =
    std.flattenArrays([team.drone_agent_names for team in teams]);
  local carter_agent_names =
    std.flattenArrays([team.carter_agent_names for team in teams]);
  local drone_team_names =
    std.flattenArrays([
      [team.name for agent in team.drone_agent_names]
      for team in teams
    ]);
  local carter_team_names =
    std.flattenArrays([
      [team.name for agent in team.carter_agent_names]
      for team in teams
    ]);
  local drone_positions =
    std.flattenArrays([team.drone_positions for team in teams]);
  local carter_positions =
    std.flattenArrays([team.carter_positions for team in teams]);

  {
    // Global counts and runtime basics.
    num_drones: std.length(drone_agent_names),
    num_people: integration_config.num_people,
    num_carters: std.length(carter_agent_names),
    physics_hz: integration_config.physics_hz,
    render_hz: integration_config.render_hz,
    render_quality: integration_config.render_quality,
    cache_root: "cache",
    px4_dir: optional("px4_dir", "/home/qnc/PX4-Autopilot"),

    // Area of interest location + size - drives terrain.libsonnet mesh + placement.
    aoi_lat: integration_config.lat,
    aoi_lon: integration_config.lon,
    aoi_length_m: integration_config.aoi_size_m,
    aoi_width_m: integration_config.aoi_size_m,

    // Forest / vegetation scale - consumed by forest.libsonnet.
    forest_canopy_density_per_m2: integration_config.canopy_density_per_m2,
    forest_canopy_max_instances: integration_config.canopy_max_instances,
    forest_canopy_collision_enabled: optional("forest_canopy_collision_enabled", true),
    forest_grass_max_instances: integration_config.grass_max_instances,
    forest_shrubs_max_instances: integration_config.shrubs_max_instances,

    // Drone camera resolution / rate from integration_config.camera_*.
    drone_camera_fps: integration_config.camera_fps,
    drone_camera_width: integration_config.camera_width,
    drone_camera_height: integration_config.camera_height,
    drone_depth_layers: 1,

    carter_lidar_far_range_m: optional("carter_lidar_far_range_m", 2.5),
    carter_lidar_full_scan: optional("carter_lidar_full_scan", false),
    carter_usd_path: optional("carter_usd_path", null),
    carter_remove_front_cameras: optional("carter_remove_front_cameras", false),
    carter_enable_lidars: optional("carter_enable_lidars", true),
    carter_publish_lidar_static_tf: optional("carter_publish_lidar_static_tf", true),
    carter_lidar_frame_id: optional("carter_lidar_frame_id", "front_3d_lidar"),
    carter_lidar_parent_frame_id: optional("carter_lidar_parent_frame_id", "base_link"),
    carter_lidar_translation: optional("carter_lidar_translation", [0.43, 0.0, 0.10]),
    carter_lidar_rotation_rpy: optional("carter_lidar_rotation_rpy", [0.0, 0.0, 0.0]),
    carter_enable_cameras: optional("carter_enable_cameras", true),
    enable_motion_bvh: true,

    performance_monitor_enabled: optional("performance_monitor_enabled", true),
    performance_monitor_log_period_s: optional("performance_monitor_log_period_s", 5.0),
    ros_clock_enabled: optional("ros_clock_enabled", true),
    ros_clock_reset_on_stop: optional("ros_clock_reset_on_stop", false),
    world_manager_enabled: optional("world_manager_enabled", true),
    world_manager_aero_enabled: optional("world_manager_aero_enabled", true),
    spawn_on_play: optional("spawn_on_play", false),
    aero_launch_mode: optional("aero_launch_mode", "auto_spawn"),
    aero_require_container: optional("aero_require_container", true),
    aero_retry_interval_s: optional("aero_retry_interval_s", 2.0),
    aero_retry_timeout_s: optional("aero_retry_timeout_s", 0.0),
    teams: teams,
    drone_team_names: drone_team_names,
    carter_team_names: carter_team_names,
    drone_agent_names: drone_agent_names,
    carter_agent_names: carter_agent_names,
    uav_vehicle_id_base: optional("uav_vehicle_id_base", 1),
    drone_min_clearance_m: optional("drone_min_clearance_m", 1.0),
    static_animals_enabled: optional("static_animals_enabled", true),
    static_objects_enabled: optional("static_objects_enabled", true),
    object_publish_pose_ros: optional("object_publish_pose_ros", false),
    enable_follow_cameras: false,
    use_gps_positions: optional("use_gps_positions", true),
    gps_clamp_to_aoi: optional("gps_clamp_to_aoi", true),
    terrain_origin_is_center: optional("terrain_origin_is_center", false),
    terrain_use_utm: true,
    terrain_ignore_heightmap: !integration_config.use_heightmap,
    terrain_use_masks: true,
    terrain_mask_randomize_uv: false,
    terrain_write_displacement_volume: false,
    search_area_visible: false,
    px4_autolaunch: true,
    px4_enable_lockstep: true,
    drone_publish_pose_ros: optional("drone_publish_pose_ros", true),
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
    scene_cache_enabled: optional("scene_cache_enabled", true),
    drone_positions: drone_positions,
    carter_positions: carter_positions,
    object_positions: optional("object_positions", {}),
    animal_positions: optional("animal_positions", {}),
  }
