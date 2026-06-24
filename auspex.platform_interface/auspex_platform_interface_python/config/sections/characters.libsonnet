function(settings, terrain)
  local placement = terrain.placement;

  local gps_item(list, i) =
    if list != null && std.length(list) >= i then list[i - 1] else null;

  local person_base(stage_prefix, gps, targets) =
    {
      stage_prefix: stage_prefix,
      character_name: "male_adult_police_04",
      lat: gps.lat,
      lon: gps.lon,
      alt: gps.alt,
      spawn_in_glade: settings.people_spawn_in_glade,
      targets_gps: targets,
      loop: settings.people_loop_targets,
      speed: 1.0,
    };

  local person(i) =
    local gps = gps_item(placement.people_gps, i);
    local targets =
      if std.length(placement.people_targets_gps) >= i then placement.people_targets_gps[i - 1] else null;
    person_base("Person_" + std.toString(i), gps, targets);

  local carter(i) =
    local gps = gps_item(placement.carter_gps, i);
    local targets =
      if std.length(placement.carter_targets_gps) >= i then placement.carter_targets_gps[i - 1] else null;
    {
      stage_prefix: "Carter_" + std.toString(i),
      lat: gps.lat,
      lon: gps.lon,
      alt: gps.alt,
      spawn_in_glade: settings.carter_spawn_in_glade,
      init_yaw: 0.0,
      usd_path: null,
      use_ros_carter: settings.carter_use_ros_carter,
      control_mode: settings.carter_control_mode,
      drive_backend: settings.carter_drive_backend,
      cmd_vel_timeout_s: settings.carter_cmd_vel_timeout_s,
      disable_native_cmd_vel: settings.carter_disable_native_cmd_vel,
      remove_front_cameras: settings.carter_remove_front_cameras,
      targets_gps: targets,
      loop: settings.carter_loop_targets,
      speed: 1.0,
      lidar_far_range_m: settings.carter_lidar_far_range_m,
      lidar_full_scan: settings.carter_lidar_full_scan,
      enable_lidars: settings.carter_enable_lidars,
      publish_lidar_static_tf: settings.carter_publish_lidar_static_tf,
      lidar_frame_id: settings.carter_lidar_frame_id,
      lidar_parent_frame_id: settings.carter_lidar_parent_frame_id,
      lidar_translation: settings.carter_lidar_translation,
      lidar_rotation_rpy: settings.carter_lidar_rotation_rpy,
      enable_cameras: settings.carter_enable_cameras,
      min_clearance_m: 1.0,
      startup_settle_time_s: 1.0,
    };

  local missing_person = 
    local gps = placement.missing_person_gps;
    person_base("MissingPerson_1", gps, placement.missing_person_targets_gps);

  

  {
    people: [person(i) for i in std.range(1, settings.num_people)] + [],
    carters: [carter(i) for i in std.range(1, settings.num_carters)],
  }
