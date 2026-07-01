function(settings, placement)
  local gps_item(list, i) =
    if list != null && std.length(list) >= i then list[i - 1] else null;

  local indexed_or_null(values, i) =
    if values != null && std.length(values) >= i then values[i - 1] else null;

  local field_if(name, value) =
    if value == null then {} else { [name]: value };

  local carter(i) =
    local gps = gps_item(placement.carter_gps, i);
    local spawn_position = indexed_or_null(settings.carter_positions, i);
    {
      stage_prefix: "Carter_" + std.toString(i),
      lat: gps.lat,
      lon: gps.lon,
      alt: gps.alt,
      spawn_in_glade: settings.carter_spawn_in_glade,
      init_yaw: 0.0,
      usd_path: settings.carter_usd_path,
      remove_front_cameras: settings.carter_remove_front_cameras,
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
    } + field_if("init_pos", spawn_position);

  {
    carters: [carter(i) for i in std.range(1, settings.num_carters)],
  }
