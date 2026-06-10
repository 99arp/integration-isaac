// config.jsonnet

local terrainSection = import 'sections/terrain.libsonnet';
local droneSection = import 'sections/drones.libsonnet';
local characterSection = import 'sections/characters.libsonnet';
local forestSection = import 'sections/forest.libsonnet';

// ══════════════════════════════════════════════════════════════════════════
//  DEMO SETTINGS — edit these for a demo / limited-hardware run.
//  This is the ONE place to change scale & performance. Everything here
//  feeds into `settings` and the section files below; you should not need to
//  touch terrain.libsonnet / drones.libsonnet / forest.libsonnet directly.
//
//  Pick which preset is active by changing `demo_config` below. Each preset
//  (config1 / config2 / config3) is a different demo site: different GPS
//  location, AOI size, agent counts, etc. Because every agent and search area
//  is placed relative to the AOI origin (see terrain.libsonnet), changing a
//  preset's lat/lon automatically moves drones, people, carters and search
//  areas with it — nothing else to touch.
// ══════════════════════════════════════════════════════════════════════════

// >>> Choose the active preset here: "config1" | "config2" | "config3" <<<
local demo_config = "config3";

// Field reference (every preset must define all of these):
//   lat / lon                AOI south-west corner (GPS). Agents & search
//                            areas are placed relative to it, so changing this
//                            relocates the whole scene. No perf impact.
//   aoi_size_m               AOI square edge (metres). Scales terrain mesh +
//                            agent/search-area placement.
//   use_heightmap            false = flat fast ground; true = real DEM (slower,
//                            needs network).
//   camera_fps/width/height  Drone cameras — biggest GPU cost. LOWER = FASTER.
//   physics_hz               Sim rate (30 reclaims CPU headroom if CPU-bound).
//   num_drones/people/carters Agent counts.
//   canopy_* / grass_* /     Forest / vegetation density (GPU). LOWER = faster.
//     shrubs_*
local configs = {
  // ── config1: small, flat, light — limited-hardware demo. ────────────────
  config1: {
    lat: 47.836262,
    lon: 11.614310,
    aoi_size_m: 100,
    use_heightmap: false,
    camera_fps: 10,
    camera_width: 320,
    camera_height: 240,
    physics_hz: 60,
    num_drones: 2,
    num_people: 2,
    num_carters: 2,
    canopy_density_per_m2: 0.05,
    canopy_max_instances: 500,
    grass_max_instances: 3000,
    shrubs_max_instances: 500,
  },

  // ── config2: larger site, more people & carters, real terrain. ──────────
  config2: {
    lat: 48.137154,
    lon: 11.576124,
    aoi_size_m: 250,
    use_heightmap: true,
    camera_fps: 10,
    camera_width: 320,
    camera_height: 240,
    physics_hz: 60,
    num_drones: 2,
    num_people: 4,
    num_carters: 3,
    canopy_density_per_m2: 0.08,
    canopy_max_instances: 800,
    grass_max_instances: 5000,
    shrubs_max_instances: 800,
  },

  // ── config3: large, dense, full-scale — strong hardware only. ───────────
  //    Sited on the Po Valley plain (near Cremona, IT) — large but very flat,
  //    so the real DEM stays on without robots tumbling down slopes. If any
  //    residual slope still causes fall-off, set use_heightmap: false here.
  config3: {
    lat: 45.137090,
    lon: 10.022370,
    aoi_size_m: 250,
    use_heightmap: true,
    camera_fps: 15,
    camera_width: 320,
    camera_height: 240,
    physics_hz: 60,
    num_drones: 1,
    num_people: 5,
    num_carters: 4,
    canopy_density_per_m2: 0.12,
    canopy_max_instances: 1500,
    grass_max_instances: 8000,
    shrubs_max_instances: 1500,
  },
};

local demo = configs[demo_config];

local settings = {
  // Global counts and runtime basics.
  num_drones: demo.num_drones,
  num_people: demo.num_people,
  num_carters: demo.num_carters,
  base_port: 5555,
  base_log_port: 6000,
  physics_hz: demo.physics_hz,
  cache_root: "cache",
  px4_dir: "/home/qnc/Desktop/PX4-Autopilot",
  default_publish_mode: "ros",

  // Area of interest location + size — drives terrain.libsonnet mesh + placement.
  aoi_lat: demo.lat,
  aoi_lon: demo.lon,
  aoi_length_m: demo.aoi_size_m,
  aoi_width_m: demo.aoi_size_m,

  // Forest / vegetation scale — consumed by forest.libsonnet.
  forest_canopy_density_per_m2: demo.canopy_density_per_m2,
  forest_canopy_max_instances: demo.canopy_max_instances,
  forest_grass_max_instances: demo.grass_max_instances,
  forest_shrubs_max_instances: demo.shrubs_max_instances,

  // Drone camera resolution / rate — see demo.camera_* above. Applies to ALL
  // drone cameras (RGB follow/front + stereo-depth).
  drone_camera_fps: demo.camera_fps,
  drone_camera_width: demo.camera_width,
  drone_camera_height: demo.camera_height,

  // Common boolean toggles. Keep the user-facing on/off switches here.
  spawn_on_play: true,
  enable_follow_cameras: false,
  use_gps_positions: true,
  gps_clamp_to_aoi: true,
  searchlight_enable_color_temperature: true,
  searchlight_beam_enabled: false,
  front_camera_zmq_publisher: false,
  terrain_use_utm: true,
  terrain_ignore_heightmap: !demo.use_heightmap,  // see demo.use_heightmap above
  terrain_use_masks: true,
  terrain_mask_randomize_uv: false,
  terrain_write_displacement_volume: false,
  search_area_visible: false, // whether to spawn a visual marker for the search area defined in terrain.libsonnet
  px4_autolaunch: true,
  px4_enable_lockstep: false,
  drone_publish_pose_ros: true,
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
