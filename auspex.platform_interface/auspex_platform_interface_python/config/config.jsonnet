// config.jsonnet

local num_drones = 2;     // Number of drones to spawn
local num_people = 2;    // Number of people to spawn
local num_carters = 2;   // Number of Carter robots to spawn
local base_port = 5555;    // Drone_1 camera -> 5555, Drone_2 camera -> 5556, ...
local base_log_port = 6000; // Per-drone PX4 log ZMQ base port (Drone_1 -> 6001, etc.)
local spacing   = 2.0;     // meters between drones
local cols      = 2;       // grid columns (2 gives: (0,0), (2,0), (0,2), (2,2), ...)
local z_height  = 1.0;
local physics_hz = 60;    // Physics steps per second (PX4 default is 250, lower to ease CPU load)
local carter_rect_w = 2.5;
local carter_rect_h = 1.5;
local people_rect_w = 2.0;
local people_rect_h = 1.5;
local cache_root = "cache";

// Common boolean toggles. Keep the user-facing on/off switches here.
local spawn_on_play = true;
local enable_follow_cameras = false;
local use_gps_positions = true;
local gps_clamp_to_aoi = true;
local searchlight_enable_color_temperature = true;
local searchlight_beam_enabled = false;
local front_camera_zmq_publisher = false;
local terrain_origin_is_center = false;
local terrain_use_utm = true;
local terrain_ignore_heightmap = true;
local terrain_use_masks = true;
local terrain_mask_randomize_uv = false;
local terrain_write_displacement_volume = false;
local search_area_visible = true;
local px4_autolaunch = true;
local px4_enable_lockstep = false;
local drone_publish_pose_ros = false;
local drone_spawn_in_glade = true;
local people_spawn_in_glade = true;
local carter_spawn_in_glade = true;
local people_loop_targets = false;
local carter_loop_targets = false;
local forest_canopy_random_yaw = true;
local forest_glades_enabled = true;
local forest_ponds_enabled = true;
local forest_glade_grass_random_yaw = true;
local forest_glade_use_discs = false;
local forest_glades_visible = false;
local forest_disc_z_offset_m = 0.01;
local forest_pond_use_discs = false;
local forest_ponds_visible = false;
local forest_pond_grass_random_yaw = true;
local forest_grass_random_yaw = true;
local forest_grass_remove_collision = true;
local forest_shrubs_random_yaw = true;
local forest_debris_random_yaw = true;
local startup_view_focus_on_play = true;
local default_scene_sky_enabled = true;
local default_scene_sky_cumulus_enabled = true;
local default_scene_disable_env_sun_light = true;
local default_scene_stop_sunstudy = true;
local distant_light_enable_color_temperature = true;
local distant_light_normalize = false;
local distant_light_visible_in_primary_ray = true;
local distant_light_disable_fog_interaction = false;
local dome_light_enabled = false;
local scene_cache_enabled = true;

// Search area of 50m x 50 m 

local rect_targets(origin, w, h, z) = [
  [origin[0], origin[1], z],
  [origin[0] + w, origin[1], z],
  [origin[0] + w, origin[1] + h, z],
  [origin[0], origin[1] + h, z],
];

// Defaults (replaces YAML anchors)
local camera_defaults = {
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

local front_camera(zmq_port, ros2_topic) = {
  front_camera: {
    type: "camera",
    fov: 90,
    resolution: [640, 480],
    publish_rate: 30,
    name: "front_camera",
    zmq_publisher: front_camera_zmq_publisher,
    zmq_port: zmq_port,
    ros2_topic: ros2_topic,
    camera_settings: camera_defaults,
  },
};

// Default publish mode for all cameras: "zmq", "ros", or "both"
local default_publish_mode = "ros";

// Follow-me camera: positioned 2 m behind and 0.5 m above the drone,
// pitched down slightly to keep the drone in frame.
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

// Front camera for drones 1-4
local named_front_camera(droneName, zmq_port, ros2_topic, publisher) = {
  [droneName + "_frontCamera"]: {
    type: "camera",
    X: 0.15,
    Y: 0.0,
    Z: 0.0,
    Roll: 0,
    Pitch: 0,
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

// Back camera for drones 1-4
local named_back_camera(droneName, zmq_port, ros2_topic, publisher) = {
  [droneName + "_backCamera"]: {
    type: "camera",
    X: -0.15,
    Y: 0.0,
    Z: 0.0,
    Roll: 0,
    Pitch: 0,
    Yaw: 180,
    fov: 90,
    resolution: [640, 480],
    publish_rate: 30,
    publisher: publisher,
    zmq_port: zmq_port,
    ros2_topic: ros2_topic,
    name: droneName + "_backCamera",
  },
};

// Stereoscopic depth camera (drone 4 only, always ROS)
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
    // Optional: set to a RealSense USD asset path to use asset-based depth
    // asset_path: "...",
    ros2_topic_rgb: ros2_topic_rgb,
    ros2_topic_depth: ros2_topic_depth,
    name: droneName + "_stereoDepth",
  },
};

// Searchlight defaults (drone-attached rect light)
local searchlight = {
  servo_channel: 9,        // param1 of DO_SET_SERVO
  pwm_threshold: 1500,     // PWM >= 1500 → ON
  // HIL_ACTUATOR_CONTROLS index (controls[5] == PWM_MAIN_FUNC6).
  light_actuator_index: 5,
  light_actuator_threshold: 0.5,
  // Rect light (searchlight style)
  intensity: 600000.0,
  exposure: 0.0,
  width: 5.0,
  height: 5.0,
  enable_color_temperature: searchlight_enable_color_temperature,
  color_temperature: 6500.0,
  color: [1.0, 0.98, 0.95],
  offset: [0.0, 0.0, 0.2], // raised by ~1m (clamped below body)
  // Visible beam mesh (optional). Turn off to rely on haze only.
  beam_enabled: searchlight_beam_enabled,
  beam_length: 4.0,
  beam_radius: 0.25,
  beam_opacity: 0.22,
};

local terrain_config = {
  lat: 47.836262,
  lon: 11.614310,
  origin_alt: 0.0,     // altitude of the GPS origin in metres AMSL
  // If true, lat/lon is the AOI center. If false, lat/lon is the SW corner.
  origin_is_center: terrain_origin_is_center,
  yaw_deg: 0.0,        // rotation of terrain axes relative to ENU (0 = +X=East, +Y=North)
  use_utm: terrain_use_utm,       // use UTM for GPS <-> terrain conversion
  use_gps_positions: use_gps_positions,
  pixel_size_m: 1.0,
  // Revert AOI size and add edge falloff to hide boundary artifacts.
  aoi_length_m: 1000,
  aoi_width_m: 1000,
  river_width_m: 10.0,
  carve_depth_m: 5.0,
  bank_softness_m: 10.0,
  // Edge falloff disabled by default to avoid edge "skirt-like" deformation.
  edge_falloff_m: 0.0,
  edge_falloff_power: 1.6,
  // Smooth DEM steps that can appear as concentric contour artifacts.
  terrain_smooth_sigma_px: 1.6,
  // If true, skip DEM/heightmap generation and create a flat terrain mesh.
  ignore_heightmap: terrain_ignore_heightmap,
  // edge_falloff_elevation_m: 0.0, // optional override (defaults to min elevation)
  dem_type: "COP30",
  ot_api_key: "68cf219537c227f22ffb6b94b9ba34f4",
  temp_output_dir: cache_root,
  prim_path: "/World/Terrain",
  material_path: "/World/Looks/TerrainMaterial",
  // meters per texture repeat for terrain UV primvar generation
  ground_uv_tile_size_m: 10.0,
  // Material catalog for terrain blending. Define each MDL once here.
  ground_materials: [
    {
      name: "GroundAggExposed",
      path: "/World/Looks/GroundAggExposed",
      mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
      sub_id: "Ground_Aggregate_Exposed",
    },
    {
      name: "GroundAggSlightMoss",
      path: "/World/Looks/GroundAggSlightMoss",
      mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
      sub_id: "Ground_Aggregate_Slightly_Mossy",
    },
    {
      name: "SoilRocky",
      path: "/World/Looks/SoilRocky",
      mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/Base/Natural/Soil_Rocky.mdl",
      sub_id: "Soil_Rocky",
    },
    {
      name: "GroundAggHeavyMoss",
      path: "/World/Looks/GroundAggHeavyMoss",
      mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
      sub_id: "Ground_Aggregate_Heavy_Moss",
    },
  ],
  ground_blend: {
    // Blend recipe references material names from ground_materials above.
    // Terrain masks come from height/slope/river in objects/terrain.py.
    use_terrain_masks: terrain_use_masks,
    mask_uv_primvar: "terrain_mask_uv",
    mask_randomize_uv: terrain_mask_randomize_uv,
    masks_dir: "terrain_blend_masks",
    name_prefix: "terrain",
    layers: [
      "GroundAggExposed",
      "GroundAggSlightMoss",
      "SoilRocky",
      "GroundAggHeavyMoss",
    ],
    uv_primvar: "st",
    mask_res: 1024,
    base_freq: 3,
    octaves: 5,
    softness: 0.12,
    // per-mask coverage for layers 1..N-1:
    // [GroundAggSlightMoss, SoilRocky, GroundAggHeavyMoss]
    coverages: [0.26, 0.26, 0.12],
    seed: 117,
    mask_macro_scale: 1.0,
    layer_scales: [1.0, 1.2, 1.4, 1.8],
    write_displacement_volume: terrain_write_displacement_volume,
  },
};

// The terrain mesh has (0,0) at the SW corner.  The GPS lat/lon corresponds
// to the *centre* of the AOI, so all object positions must be offset by half
// the AOI dimensions so they end up in the middle of the terrain.
local cx = terrain_config.aoi_length_m / 2.0;
local cy = terrain_config.aoi_width_m  / 2.0;

// GPS origin used for local <-> global conversion.
local origin_lat = terrain_config.lat;
local origin_lon = terrain_config.lon;
local origin_alt = terrain_config.origin_alt;
local gps_origin_is_center =
  if std.objectHas(terrain_config, "origin_is_center")
  then terrain_config.origin_is_center
  else true;
local gps_origin_offset = [
  if gps_origin_is_center then cx else 0.0,
  if gps_origin_is_center then cy else 0.0,
  0.0,
];

// Approximate metre offset -> lat/lon delta for the config origin
local meters_per_deg_lat = 111320.0;
local meters_per_deg_lon = 111320.0 * std.cos(origin_lat * 3.141592653589793 / 180.0);

// GPS helpers (flat-earth approximation around origin).
// alt is optional; if omitted we use origin_alt and rely on runtime snap_to_terrain.
local gps_to_local(lat, lon, alt=null) =
  local dx = (lon - origin_lon) * meters_per_deg_lon;
  local dy = (lat - origin_lat) * meters_per_deg_lat;
  local z = if alt != null then alt - origin_alt else 0.0;
  [gps_origin_offset[0] + dx, gps_origin_offset[1] + dy, z];

local offset_to_gps(dx_m, dy_m, alt=null) = {
  lat: origin_lat + dy_m / meters_per_deg_lat,
  lon: origin_lon + dx_m / meters_per_deg_lon,
  alt: if alt != null then alt else origin_alt,
};

local clamp(v, lo, hi) = std.max(lo, std.min(hi, v));

local clamp_to_aoi(p) = [
  clamp(p[0], 0.0, terrain_config.aoi_length_m),
  clamp(p[1], 0.0, terrain_config.aoi_width_m),
  p[2],
];

local clamp_rect_origin(origin, w, h) = [
  clamp(origin[0], 0.0, terrain_config.aoi_length_m - w),
  clamp(origin[1], 0.0, terrain_config.aoi_width_m - h),
  origin[2],
];

local gps_to_local_checked(lat, lon, alt=null) =
  local p = gps_to_local(lat, lon, alt);
  if use_gps_positions && gps_clamp_to_aoi then clamp_to_aoi(p) else p;

// Glades/ponds are shared across forest + spawn placement.
// GPS-only setup: centres are defined directly in GPS (lat/lon degrees),
// radii are in meters. No mesh-local glades/ponds are used.


// Centres are defined directly in GPS (lat/lon degrees).
local glades_gps = [
  { lat: origin_lat + 0.00005, lon: origin_lon + 0.00005, radius_m: 4.0 },
  { lat: origin_lat + 0.00010, lon: origin_lon + 0.00010, radius_m: 4.0 },
];

local ponds_gps = [
  { lat: origin_lat + 0.00015, lon: origin_lon + 0.00015, radius_m: 3.0 },
  { lat: origin_lat + 0.00020, lon: origin_lon + 0.00020, radius_m: 3.0 },
];

// Rectangular search areas (GPS). These create visible "patch" rectangles on the terrain.
// How to create a patch:
// 1) Add an entry to search_areas_gps (GPS) or search_areas (local meters).
// 2) For GPS, provide either:
//    - center + length_m/width_m, or
//    - center + corners (4 points).
// 3) Set visible: true to show the patch. (Rendered by Forest in make_projected_rectangle_patches.)
// Assumes origin_lat, origin_lon, origin_alt are defined above.
local pi = std.acos(-1);
local deg2rad(x) = x * pi / 180.0;

// Rough meters->degrees conversions.
// Lat is ~constant; Lon depends on latitude via cos(lat).
local m2degLat(m) = m / 111320.0;
local m2degLon(m, lat_deg) = m / (111320.0 * std.cos(deg2rad(lat_deg)));

local alt = origin_alt + 25.0;

// TUNE THESE:
// To change rectangle size, update size_w_m/size_h_m (meters).
local spacing_x_m = 250.0;   // east/west distance between origin and each area center (meters)
local spacing_y_m = 250.0;   // north/south distance between origin and each area center (meters)
local size_w_m  = 50.0;    // rectangle width (meters)
local size_h_m  = 50.0;    // rectangle height (meters)

// Convert to degrees at your origin latitude
local dlat = m2degLat(spacing_y_m);
local dlon = m2degLon(spacing_x_m, origin_lat);

local hlat = m2degLat(size_h_m / 2.0);
local hlon = m2degLon(size_w_m / 2.0, origin_lat);

local area(clat, clon) = {
  center: { lat: clat, lon: clon, alt: alt },
  corners: [
    { lat: clat - hlat, lon: clon - hlon, alt: alt },
    { lat: clat - hlat, lon: clon + hlon, alt: alt },
    { lat: clat + hlat, lon: clon + hlon, alt: alt },
    { lat: clat + hlat, lon: clon - hlon, alt: alt },
  ],
  visible: search_area_visible,
};

local search_areas_gps = [
  area(origin_lat + dlat, origin_lon + dlon), // NE
  area(origin_lat + dlat, origin_lon - dlon), // NW
  area(origin_lat - dlat, origin_lon + dlon), // SE
  area(origin_lat - dlat, origin_lon - dlon), // SW
];

// GPS-only: keep local lists empty so fallback logic can still run if needed.
local glades = [];
local ponds = [];
local search_areas = [];

// Explicit GPS lists (lat/lon/alt). These must be provided when use_gps_positions=true.
// NOTE: Offsets like +0.00012 are DEGREES, not meters.
// Rough scale: 0.0001° latitude ≈ 11.1 m; longitude scale ≈ 11.1 m * cos(latitude).
local drone_gps = [
  { lat: origin_lat + 0.00005, lon: origin_lon + 0.00005, alt: origin_alt + z_height },
  { lat: origin_lat + 0.00010, lon: origin_lon + 0.00010, alt: origin_alt + z_height },
];

local people_gps = [
  { lat: origin_lat + 0.00012, lon: origin_lon + 0.00008, alt: origin_alt + 0.1 },
  { lat: origin_lat + 0.00014, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
  { lat: origin_lat + 0.00016, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
  { lat: origin_lat + 0.00018, lon: origin_lon + 0.00011, alt: origin_alt + 0.1 },
  { lat: origin_lat + 0.00020, lon: origin_lon + 0.00012, alt: origin_alt + 0.1 },
];

local carter_gps = [
  { lat: origin_lat + 0.00007, lon: origin_lon + 0.00002, alt: origin_alt },
  { lat: origin_lat + 0.00009, lon: origin_lon + 0.00003, alt: origin_alt },
];

// Optional GPS targets for people/carters (list per agent).
// These offsets are also DEGREES (see note above).
local people_targets_gps = [
  [
    { lat: origin_lat + 0.00012, lon: origin_lon + 0.00008, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00013, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00012, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00011, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
  ],
  [
    { lat: origin_lat + 0.00014, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00015, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00014, lon: origin_lon + 0.00011, alt: origin_alt + 0.1 },
    { lat: origin_lat + 0.00013, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
  ],
];

// Note for future: if these GPS are not inside the glade, then we have  a problem drones or carter falling through. this has to be fixed
local carter_targets_gps = [
  [
    { lat: origin_lat + 0.00007, lon: origin_lon + 0.00002, alt: origin_alt },
    { lat: origin_lat + 0.00008, lon: origin_lon + 0.00003, alt: origin_alt },
    { lat: origin_lat + 0.00007, lon: origin_lon + 0.00004, alt: origin_alt },
    { lat: origin_lat + 0.00006, lon: origin_lon + 0.00003, alt: origin_alt },
  ],
];


local gps_item(list, i) =
  if list != null && std.length(list) >= i then list[i - 1] else null;

// Fallback placement (meters) when no GPS list is provided.
local fallback_people_stride_m = 2.0;
local fallback_people_row_m = 2.0;
local fallback_carter_stride_m = 4.0;
local fallback_carter_row_m = 3.0;

local glade_center(i, fallback) =
  if std.length(glades) > 0
  then glades[(i - 1) % std.length(glades)].center
  else fallback;

local glade_for(i, fallback) =
  if std.length(glades) > 0
  then glades[(i - 1) % std.length(glades)]
  else { center: fallback, radius: 0.0 };

local glade_offset(i, g) =
  local k = i - 1;
  local angle = k * 2.399963229728653; // golden angle
  local ring = (std.mod(k, 5) + 1) / 6.0;
  local r = ring * g.radius * 0.9;
  [r * std.cos(angle), r * std.sin(angle)];

local glade_pos(i, z, fallback) =
  local g = glade_for(i, fallback);
  local o = glade_offset(i, g);
  local p = [g.center[0] + o[0], g.center[1] + o[1], z];
  if use_gps_positions && gps_clamp_to_aoi then clamp_to_aoi(p) else p;

local glade_rect_origin(i, w, h, fallback_origin) =
  local g = glade_for(i, fallback_origin);
  local o = glade_offset(i, g);
  local p = [g.center[0] + o[0] - w / 2.0, g.center[1] + o[1] - h / 2.0, 0.0];
  if use_gps_positions && gps_clamp_to_aoi then clamp_rect_origin(p, w, h) else p;

// Base carter position (shared with drones)
local carter_pos(i) =
  local gps = gps_item(carter_gps, i);
  if gps != null
  then gps_to_local_checked(gps.lat, gps.lon, gps.alt)
  else glade_pos(
    i + num_people,
    0.0,
    [gps_origin_offset[0] + i * fallback_carter_stride_m, gps_origin_offset[1] + fallback_carter_row_m]
  );

local people_pos(i) =
  local gps = gps_item(people_gps, i);
  if gps != null
  then gps_to_local_checked(gps.lat, gps.lon, gps.alt)
  else glade_pos(
    i,
    0.1,
    [gps_origin_offset[0] + i * fallback_people_stride_m, gps_origin_offset[1] + fallback_people_row_m]
  );

// Drone positions: distributed around carters
local drone_offset(i) =
  local k = i - 1;
  local angle = k * 2.399963229728653; // golden angle
  local r = 1.5;
  [r * std.cos(angle), r * std.sin(angle), 0.0];

local drone_pose(i) =
  local gps = gps_item(drone_gps, i);
  {
    // GPS coordinates provided explicitly
    lat: gps.lat,
    lon: gps.lon,
    alt: gps.alt,
  };

local drone(i) =
  local droneName = "Drone_" + std.toString(i);
  local topicPrefix = "/drone_" + std.toString(i);

  // --- Camera list for this drone ---
  // Toggle follow cameras globally with enable_follow_cameras above.
  local follow_cam =
    if enable_follow_cameras then [
      follow_me_camera(
        droneName,
        base_port + (i - 1) * 3,
        topicPrefix + "/follow_camera/image_raw",
        default_publish_mode
      ),
    ]
    else [];

  // Drones 1-4 get a front camera.
  local front_cams =
    if i >= 2 && i <= 5 then [
      named_front_camera(droneName, base_port + (i - 1) * 3 + 1, topicPrefix + "/front_camera/image_raw", default_publish_mode),
    ]
    else [];

  // Drone 4 additionally gets a stereoscopic depth camera (always ROS).
  local stereo_cams =
    if i == 1 then [
      stereo_depth_camera(droneName, topicPrefix + "/stereo_depth/rgb", topicPrefix + "/stereo_depth/depth"),
    ]
    else [];

  {
    name: droneName,
    ros_topic_identifier: droneName,
    publish_pose_ros: drone_publish_pose_ros,
  }
  + drone_pose(i)
  + {
    spawn_in_glade: drone_spawn_in_glade,
    // Per-drone PX4 log ZMQ port used by the LogPublisher
    px4_log_zmq_port: base_log_port + i,
    px4_mavlink_backend: {
      vehicle_id: i,
      px4_autolaunch: px4_autolaunch,
      px4_dir: "/home/qnc/PX4-Autopilot",
      enable_lockstep: px4_enable_lockstep, // needs to be true
      num_rotors: 4,
      input_offset: [0, 0, 0, 0],
      input_scaling: [1000.0, 1000.0, 1000.0, 1000.0],
      zero_position_armed: [100.0, 100.0, 100.0, 100.0],
      update_rate: physics_hz,
    },
    // Pass camera defaults so drone.py can use them
    camera_defaults: {
      FPS: 10,
      Width: 640,
      Height: 480,
    },
    // Spotlight – only present when the block is included.
    // Controlled via a separate UDP command port on the backend:
    //   port = 15540 + vehicle_id
    // Example: Drone_2 (vehicle_id=2) -> udpout:localhost:15542
    // Send MAV_CMD_DO_SET_SERVO (param1=servo_channel, param2=PWM).
    [if i == 1 then 'light']: searchlight,
    sensors: {
      publish_mode: default_publish_mode,
      zmq_base_port: base_port,
      cameras: follow_cam + front_cams + stereo_cams,
    },
  };

local people(i) = {
  local gps = gps_item(people_gps, i),
  local targets = if std.length(people_targets_gps) >= i then people_targets_gps[i - 1] else null,
  stage_prefix: "Person_" + std.toString(i),
  character_name: "male_adult_police_04",
  lat: gps.lat,
  lon: gps.lon,
  alt: gps.alt,
  spawn_in_glade: people_spawn_in_glade,
  targets_gps: targets,
  loop: people_loop_targets,
  speed: 1.0,
};

local carter(i) = {
  local gps = gps_item(carter_gps, i),
  local targets = if std.length(carter_targets_gps) >= i then carter_targets_gps[i - 1] else null,
  stage_prefix: "Carter_" + std.toString(i),
  lat: gps.lat,
  lon: gps.lon,
  alt: gps.alt,
  spawn_in_glade: carter_spawn_in_glade,
  init_yaw: 0.0,
  usd_path: null,
  targets_gps: targets,
  loop: carter_loop_targets,
  speed: 1.0,
  min_clearance_m: 1.0,
  startup_settle_time_s: 1.0,
};

// forest.jsonnet
local forest () = {
  type: "forest",
  terrain_path: "/World/Terrain",
  root_path: "/World/Terrain/Forest",

  // terrain_path: "/World/GroundPlane/geom",
  // root_path: "/World/Forest",

  max_slope_deg: 30,
  tile_target_count: 100,
  oversample_factor: 1.6,

  canopy_density_per_m2: 0.5, // higher = denser
  canopy_max_instances: 50000, // hard cap on spawned canopy trees
  canopy_min_spacing_m: 2.0, // lower = more clumping
  canopy_random_yaw: forest_canopy_random_yaw,
  canopy_jitter_range_m: [0.3, 1.15],
  canopy_height_range_m: [10, 30],

  area_size: [20, 20],

  river_path: "/World/River",
  river_exclusion_dist: 10.0,
  prototype_root: "Prototypes",
  instancer_path: "Instancer",


  glades_gps: glades_gps,
  ponds_gps: ponds_gps,
  glades_enabled: forest_glades_enabled,
  ponds_enabled: forest_ponds_enabled,
  search_areas_gps: search_areas_gps,
  search_areas: search_areas,
  search_area_z_offset_m: 0.5,

  glade_grass_ring_width_m: 1.5,
  glade_grass_density_per_m2: 0.4,
  glade_grass_min_spacing_m: 0.4,
  glade_grass_random_yaw: forest_glade_grass_random_yaw,
  glade_grass_jitter_range_m: [0.7, 1.2],
  glade_grass_max_instances: 5000,
  glade_grass_prototype_root: "GladeGrassPrototypes",
  glade_grass_instancer_path: "GladeGrassInstancer",
  glade_grass_scale_multiplier: 1.0,
  glade_material_mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl",
  glade_material_sub_id: "Mulch_Wet",
  glade_material_path: "/World/Looks/GladeMulchWet",
  glade_use_discs: forest_glade_use_discs,
  glades_visible: forest_glades_visible,
  glade_disc_height_m: 0.03,
  disc_z_offset_m: forest_disc_z_offset_m,
  pond_material_path: "/World/Looks/PondWater",
  pond_material_mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/vMaterials_2/Liquids/Water_Murky_Perlinwaves.mdl",
  pond_material_sub_id: "Water_Murky_Perlinwaves_Green_Pond",
  pond_material_color: [0.1, 0.35, 0.6],
  pond_material_opacity: 0.6,
  pond_material_roughness: 0.05,
  pond_material_ior: 1.33,

  pond_grass_ring_width_m: 1.5,
  pond_grass_density_per_m2: 0.4,
  pond_grass_ring_count: 10,
  pond_use_discs: forest_pond_use_discs,
  ponds_visible: forest_ponds_visible,
  pond_disc_height_m: 0.3,
  pond_grass_min_spacing_m: 0.4,
  pond_grass_random_yaw: forest_pond_grass_random_yaw,
  pond_grass_jitter_range_m: [0.7, 1.2],
  pond_grass_max_instances: 5000,
  pond_grass_prototype_root: "PondGrassPrototypes",
  pond_grass_instancer_path: "PondGrassInstancer",
  pond_grass_scale_multiplier: 1.0,

  grass_density_per_m2: 0.18,
  grass_min_spacing_m: 0.5,
  grass_random_yaw: forest_grass_random_yaw,
  grass_jitter_range_m: [0.7, 1.2],
  grass_max_instances: 12000,
  grass_prototype_root: "GrassPrototypes",
  grass_instancer_path: "GrassInstancer",
  grass_scale_multiplier: 0.01,

  tree_models: [
    // "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Eastern_Hemlock.usd",
    // "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Plant_Tropical/Cuban_Royal_Palm.usd",
   "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Gray_Birch.usd",
   "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Gray_Birch_fall.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Largetooth_Aspen.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Golden_Chain.usd",
    // "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Red_Ash.usd",
  ],
  // If true, strip collision APIs from all grass-family prototypes after they load.
  grass_remove_collision: forest_grass_remove_collision,

  grass_models: [
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Grass_Short_A.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Grass_Short_B.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Grass_Trimmed_A.usd"
  ],
  shrubs_density_per_m2: 0.035,
  shrubs_min_spacing_m: 1.5,
  shrubs_random_yaw: forest_shrubs_random_yaw,
  shrubs_jitter_range_m: [0.8, 1.3],
  shrubs_max_instances: 4000,
  shrubs_prototype_root: "ShrubPrototypes",
  shrubs_instancer_path: "ShrubInstancer",
  shrubs_scale_multiplier: 1.0,
  debris_models: [],
  debris_cluster_density_per_m2: 0.0006,
  debris_cluster_radius_m: 2.0,
  debris_cluster_size_range: [3, 8],
  debris_min_spacing_m: 0.25,
  debris_random_yaw: forest_debris_random_yaw,
  debris_jitter_range_m: [0.8, 1.2],
  debris_max_clusters: 500,
  debris_max_instances: 3000,
  debris_prototype_root: "DebrisPrototypes",
  debris_instancer_path: "DebrisInstancer",
  shrubs_model: [
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Meadowlark.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Privet.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Prairie_Dropseed.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Pampas_Grass.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Switchgrass.usd"
  ]
};


{
  spawn_objects: { on_play: spawn_on_play },

  // Active viewport behavior after agents are spawned.
  startup_view: {
    // If true, focuses the startup viewport on the configured target on PLAY.
    focus_on_play: startup_view_focus_on_play,
    // Optional explicit prim path to frame (highest priority), e.g. "/World/Drones/Drone_1".
    target_prim_path: "/World/Drones/Drone_1",
    // Optional object name under /World/*, e.g. "Drone_1". If null, falls back to first spawned drone.
    target_name: null,
    // Optional override of the perspective camera prim path.
    perspective_camera_path: "/OmniverseKit_Persp",
  },

  // Global physics rate (Hz). Used by spawner to configure both Pegasus
  // world (physics_dt = 1/physics_hz) and the PhysX scene timestep.
  physics_hz: physics_hz,

  camera_defaults: camera_defaults,

  "default_scene.sky": {
    enabled: default_scene_sky_enabled,
    sky_url: "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/CloudySky.usd",
    cloud_coverage: 0.5,
    // Global haze to make light beams visible
    haze: 0.6,
    cumulus_enabled: default_scene_sky_cumulus_enabled,
    current_date: "2025-01-20",
    current_time_h: 15.0,
    latitude: 5.1650,
    longitude: 102.8400,
    north_orientation_deg: 0.0,
    disable_env_sun_light: default_scene_disable_env_sun_light,
    stop_sunstudy: default_scene_stop_sunstudy,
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
    enable_color_temperature: distant_light_enable_color_temperature,
    color_temperature: 5500.0,
    intensity: 1.0,
    exposure: 10.0,
    normalize: distant_light_normalize,
    angle: 0.53,
    diffuse: 1.0,
    specular: 1.0,
    visible_in_primary_ray: distant_light_visible_in_primary_ray,
    disable_fog_interaction: distant_light_disable_fog_interaction,
  },

  "default_scene.dome_light": {
    enabled: dome_light_enabled,
    path: "/World/Lights/Dome",
    intensity: 3000.0,
    exposure: 0.0,
    color: [1.0, 1.0, 1.0],
    texture_file: null,
  },

  scene_cache: {
    enabled: scene_cache_enabled,
    dir: cache_root,
  },

  objects: {
    drones: [drone(i) for i in std.range(1, num_drones)],
    people: [people(i) for i in std.range(1, num_people)],
    carters: [carter(i) for i in std.range(1, num_carters)],
    forest: forest(),
    terrain_config: terrain_config,
  },
}
