// config.jsonnet

local terrainSection = import 'sections/terrain.libsonnet';
local droneSection = import 'sections/drones.libsonnet';
local characterSection = import 'sections/characters.libsonnet';
local forestSection = import 'sections/forest.libsonnet';

local settings = {
  // Global counts and runtime basics.
  num_drones: 2,
  num_people: 2,
  num_carters: 2,
  base_port: 5555,
  base_log_port: 6000,
  physics_hz: 30,
  cache_root: "cache",
  px4_dir: "/home/qnc/PX4-Autopilot",
  default_publish_mode: "ros",

  // Common boolean toggles. Keep the user-facing on/off switches here.
  spawn_on_play: true,
  enable_follow_cameras: false,
  use_gps_positions: true,
  gps_clamp_to_aoi: true,
  searchlight_enable_color_temperature: true,
  searchlight_beam_enabled: false,
  front_camera_zmq_publisher: false,
  terrain_use_utm: true,
  terrain_ignore_heightmap: true,
  terrain_use_masks: true,
  terrain_mask_randomize_uv: false,
  terrain_write_displacement_volume: false,
  search_area_visible: false, // whether to spawn a visual marker for the search area defined in terrain.libsonnet
  px4_autolaunch: true,
  px4_enable_lockstep: false,
  drone_publish_pose_ros: false,
  drone_spawn_in_glade: true,
  people_spawn_in_glade: true,
  carter_spawn_in_glade: true,
  people_loop_targets: true,
  carter_loop_targets: false,
  forest_canopy_random_yaw: true,
  forest_glades_enabled: true,
  forest_ponds_enabled: true,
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
};

local terrain = terrainSection(settings);
local droneConfig = droneSection(settings, terrain);
local characterConfig = characterSection(settings, terrain);
local forestConfig = forestSection(settings, terrain);

{
  spawn_objects: { on_play: settings.spawn_on_play },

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
    forest: forestConfig,
    terrain_config: terrain.terrain_config,
  },
}
