function(settings, droneConfigRaw, peopleRaw, cartersRaw)
  local agent_name(names, i, fallback) =
    if std.length(names) >= i then names[i - 1] else fallback;

  local agent_ns(name) = settings.team_namespace + "/" + name;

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

  {
    drones: [
      local agent = agent_name(settings.drone_agent_names, i, "drone_" + std.toString(i));
      local ns = agent_ns(agent);
      local topics = entity_topics(ns);
      droneConfigRaw.drones[i - 1] + {
        ros_topic_identifier: ns,
        pose_topic: topics.pose,
        odometry_topic: topics.odometry,
        odom_topic: topics.odom,
        is_flying_topic: topics.is_flying,
        sensors: {
          publish_mode: settings.default_publish_mode,
          zmq_base_port: settings.base_port,
          cameras: [front_camera(agent, ns, i)],
        },
      }
      for i in std.range(1, std.length(droneConfigRaw.drones))
    ],

    people: [
      local base = peopleRaw.people[i - 1];
      local ns = std.asciiLower(base.stage_prefix);
      local topics = entity_topics(ns);
      base + {
        ros_topic_identifier: ns,
        pose_topic: topics.pose,
        set_target_topic: topics.set_target,
      }
      for i in std.range(1, std.length(peopleRaw.people))
    ],

    carters: [
      local agent = agent_name(settings.carter_agent_names, i, "irobot" + std.toString(i));
      local ns = agent_ns(agent);
      local topics = entity_topics(ns);
      cartersRaw.carters[i - 1] + {
        ros_namespace: ns,
        ros_topic_identifier: ns,
        cmd_vel_topic: topics.cmd_vel,
        pose_topic: topics.pose,
        odom_topic: topics.odom,
        odometry_topic: topics.odometry,
        odom_matcher_topic: topic(ns, "odom_matcher"),
        set_target_topic: topics.set_target,
        navigate_to_pose_topic: topic(ns, "navigate_to_pose"),
      }
      for i in std.range(1, std.length(cartersRaw.carters))
    ],
  }
