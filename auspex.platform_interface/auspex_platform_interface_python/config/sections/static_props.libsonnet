function(settings, integration_config)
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

  {
    // Static animal props. Each entry references a USD/USDZ file and a coordinate.
    // Position uses init_pos ([x, y, z] terrain-local metres), or lat/lon/alt
    // when settings.use_gps_positions is true and no init_pos override exists.
    animals: if settings.static_animals_enabled then [
      {
        stage_prefix: "Elephant_1",
        usd_path: "/home/qnc/Desktop/3dModels/Elephant.usdz",
      } + animal_position_fields("Elephant_1", {
        lat: integration_config.lat + 0.001,
        lon: integration_config.lon,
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
        lat: integration_config.lat - 0.001,
        lon: integration_config.lon,
        alt: 0.0,
      }) + {
        ros_topic_identifier: "zebra_1",
        pose_topic: object_pose_topic("zebra_1"),
        init_yaw: 1.5708,
        target_height_m: 1.4,
        source_up_axis: "Y",
        snap_to_terrain: true,
        z_offset_m: 0.0,
        spawn_in_glade: false,
        publish_pose_ros: settings.animal_publish_pose_ros,
        pose_publish_hz: 10.0,
      },
    ] else [],

    // Generic static props. Props land under /World/Objects/<stage_prefix>.
    objects: if settings.static_objects_enabled then [
      {
        stage_prefix: "bear_trap_1",
        usd_path: "/home/qnc/Desktop/3dModels/bear_trap.usdz",
      } + object_position_fields("bear_trap_1", {
        lat: integration_config.lat + 0.000020,
        lon: integration_config.lon + 0.000015,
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
        lat: integration_config.lat - 0.000020,
        lon: integration_config.lon + 0.000015,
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
        lat: integration_config.lat + 0.000030,
        lon: integration_config.lon,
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
  }
