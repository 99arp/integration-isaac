function(settings, terrain)
  local placement = terrain.placement;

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

  local follow_me_camera(droneName, zmq_port, ros2_topic, publisher) = {
    [droneName + "_followCamera"]: {
      type: "camera",
      X: -2.0,
      Y: 0.0,
      Z: -0.5,
      Roll: 0,
      Pitch: -10,
      Yaw: 0,
      fov: 90,
      resolution: [640, 480],
      publish_rate: 30,
      publisher: publisher,
      zmq_port: zmq_port,
      ros2_topic: ros2_topic,
      name: droneName + "_followCamera",
    },
  };

  local named_front_camera(droneName, zmq_port, ros2_topic, publisher) = {
    [droneName + "_frontCamera"]: {
      type: "camera",
      X: 0.15,
      Y: 0.0,
      Z: 0.0,
      Roll: 0,
      Pitch: -90,
      Yaw: 0,
      fov: 90,
      resolution: [640, 480],
      publish_rate: 30,
      publisher: publisher,
      zmq_port: zmq_port,
      ros2_topic: ros2_topic,
      name: droneName + "_frontCamera",
    },
  };

  local stereo_depth_camera(droneName, ros2_topic_rgb, ros2_topic_depth) = {
    [droneName + "_stereoDepth"]: {
      type: "stereo_depth",
      X: 0.15,
      Y: 0.0,
      Z: 0.0,
      Roll: 0,
      Pitch: 0,
      Yaw: 0,
      fov: 90,
      resolution: [640, 480],
      publish_rate: 30,
      publisher: "ros",
      baseline_mm: 55.0,
      depth_layers: settings.drone_depth_layers,
      ros2_topic_rgb: ros2_topic_rgb,
      ros2_topic_depth: ros2_topic_depth,
      name: droneName + "_stereoDepth",
    },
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
    local topicPrefix = "/drone_" + std.toString(i);
    local follow_cam =
      if settings.enable_follow_cameras then [
        follow_me_camera(
          droneName,
          settings.base_port + (i - 1) * 3,
          topicPrefix + "/follow_camera/image_raw",
          settings.default_publish_mode
        ),
      ]
      else [];
    local front_cams =
      if i >= 2 && i <= 5 then [
        named_front_camera(
          droneName,
          settings.base_port + (i - 1) * 3 + 1,
          topicPrefix + "/front_camera/image_raw",
          settings.default_publish_mode
        ),
      ]
      else [];
    local stereo_cams =
      if i == 1 then [
        // stereo_depth_camera(
        //   droneName,
        //   topicPrefix + "/stereo_depth/rgb",
        //   topicPrefix + "/stereo_depth/depth"
        // ),
        named_front_camera(
          droneName,
          settings.base_port + (i - 1) * 3 + 1,
          topicPrefix + "/front_camera/image_raw",
          settings.default_publish_mode
        ),
      ]
      else [];
    {
      name: droneName,
      ros_topic_identifier: "drone_" + std.toString(i),
      publish_pose_ros: settings.drone_publish_pose_ros,
    }
    + drone_pose(i)
    + {
      spawn_in_glade: settings.drone_spawn_in_glade,
      px4_log_zmq_port: settings.base_log_port + i,
      px4_mavlink_backend: {
        vehicle_id: i,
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
      [if i == 1 then "light"]: searchlight,
      sensors: {
        publish_mode: settings.default_publish_mode,
        zmq_base_port: settings.base_port,
        cameras: follow_cam + front_cams + stereo_cams,
      },
    };

  {
    camera_defaults: camera_defaults,
    drones: [drone(i) for i in std.range(1, settings.num_drones)],
  }
