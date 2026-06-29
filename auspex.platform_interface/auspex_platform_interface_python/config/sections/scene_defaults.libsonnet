function(settings, camera_defaults)
  {
    // Active viewport behavior after agents are spawned.
    startup_view: {
      focus_on_play: settings.startup_view_focus_on_play,
      target_prim_path: "/World/Drones/Drone_1",
      target_name: null,
      perspective_camera_path: "/OmniverseKit_Persp",
    },

    camera_defaults: camera_defaults,

    "default_scene.sky": {
      enabled: settings.default_scene_sky_enabled,
      sky_url: "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/CloudySky.usd",
      cloud_coverage: 0.5,
      // Global haze to make light beams visible.
      haze: 0.6,
      cumulus_enabled: settings.default_scene_sky_cumulus_enabled,
      current_date: "2025-01-20",
      current_time_h: 15.0,
      latitude: 5.1650,
      longitude: 102.8400,
      north_orientation_deg: 0.0,
      disable_env_sun_light: settings.default_scene_disable_env_sun_light,
      stop_sunstudy: settings.default_scene_stop_sunstudy,
      // Tame the sky-imported dome light so it does not wash out the scene.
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
  }
