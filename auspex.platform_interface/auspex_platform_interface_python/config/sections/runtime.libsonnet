function(settings)
  {
    spawn_objects: { on_play: settings.spawn_on_play },
    world_manager: {
      enabled: settings.world_manager_enabled,
      node_name: "world_manager",
      add_service: "/world_manager/add",
      remove_service: "/world_manager/remove",
      spawn_service: "/world_manager/spawn",
      spawn_topic: "/world_manager/spawn_string",
      aero: {
        enabled: settings.world_manager_aero_enabled,
        launch_mode: settings.aero_launch_mode,
        require_container: settings.aero_require_container,
        retry_interval_s: settings.aero_retry_interval_s,
        retry_timeout_s: settings.aero_retry_timeout_s,
        container: "vas_primum",
        log_level: "info",
        enable_rtsp: false,
        host_log_dir: "/tmp/auspex_aero",
        container_home_root: "/tmp/world_manager_aero",
      },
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
    ros_clock: {
      enabled: settings.ros_clock_enabled,
      graph_path: "/Graph/ROS_Clock",
      topic: "/clock",
      reset_on_stop: settings.ros_clock_reset_on_stop,
    },
  }
