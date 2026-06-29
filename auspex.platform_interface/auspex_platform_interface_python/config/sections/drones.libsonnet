function(settings, placement)
  local indexed_or_null(values, i) =
    if values != null && std.length(values) >= i then values[i - 1] else null;

  local field_if(name, value) =
    if value == null then {} else { [name]: value };

  local agent_name(names, i, fallback) =
    if std.length(names) >= i then names[i - 1] else fallback;

  local camera_defaults = {
    DepthLayers: settings.drone_depth_layers,
    capture_settings: [
      {
        image_type: 0,
        name: "rgb",
        width: 620,
        height: 480,
        fov_degrees: 60,
        auto_exposure_speed: 100,
        auto_exposure_bias: 0,
        auto_exposure_max_brightness: 0.64,
        auto_exposure_min_brightness: 0.03,
        motion_blur_amount: 0,
        target_gamma: 1.3,
        projection_mode: "",
        ortho_width: 5.12,
      },
    ],
  };

  local searchlight = {
    servo_channel: 9,
    pwm_threshold: 1500,
    light_actuator_index: 5,
    light_actuator_threshold: 0.5,
    intensity: 600000.0,
    exposure: 0.0,
    width: 5.0,
    height: 5.0,
    enable_color_temperature: settings.searchlight_enable_color_temperature,
    color_temperature: 6500.0,
    color: [1.0, 0.98, 0.95],
    offset: [0.0, 0.0, 0.2],
    beam_enabled: settings.searchlight_beam_enabled,
    beam_length: 4.0,
    beam_radius: 0.25,
    beam_opacity: 0.22,
  };

  local gps_item(list, i) =
    if list != null && std.length(list) >= i then list[i - 1] else null;

  local drone_pose(i) =
    local gps = gps_item(placement.drone_gps, i);
    {
      lat: gps.lat,
      lon: gps.lon,
      alt: gps.alt,
    };

  local drone(i) =
    local droneName = "Drone_" + std.toString(i);
    local agent = agent_name(settings.drone_agent_names, i, "drone_" + std.toString(i));
    local spawn_position = indexed_or_null(settings.drone_positions, i);
    {
      name: droneName,
      publish_pose_ros: settings.drone_publish_pose_ros,
    }
    + drone_pose(i)
    + {
      spawn_in_glade: settings.drone_spawn_in_glade,
      px4_log_zmq_port: settings.base_log_port + i,
      px4_mavlink_backend: {
        vehicle_id: settings.uav_vehicle_id_base + i - 1,
        px4_autolaunch: settings.px4_autolaunch,
        px4_dir: settings.px4_dir,
        enable_lockstep: settings.px4_enable_lockstep,
        num_rotors: 4,
        input_offset: [0, 0, 0, 0],
        input_scaling: [1000.0, 1000.0, 1000.0, 1000.0],
        zero_position_armed: [100.0, 100.0, 100.0, 100.0],
        update_rate: settings.physics_hz,
      },
      // Drone camera resolution / rate is tuned in ONE place: the `settings`
      // block in config.jsonnet (drone_camera_*). Applies to every drone
      // camera (RGB + stereo-depth).
      camera_defaults: {
        FPS: settings.drone_camera_fps,
        Width: settings.drone_camera_width,
        Height: settings.drone_camera_height,
        DepthLayers: settings.drone_depth_layers,
      },
      aero_platform_id: settings.team_namespace + "_" + agent,
      min_clearance_m: settings.drone_min_clearance_m,
      [if i == 1 then "light"]: searchlight,
    } + field_if("position", spawn_position);

  {
    camera_defaults: camera_defaults,
    drones: [drone(i) for i in std.range(1, settings.num_drones)],
  }
