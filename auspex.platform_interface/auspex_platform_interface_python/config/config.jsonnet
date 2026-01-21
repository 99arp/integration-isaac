// config.jsonnet

local num_drones = 5;     // Number of drones to spawn
local num_people = 5;    // Number of people to spawn
local num_carters = 2;   // Number of Carter robots to spawn
local base_port = 5555;    // Drone_1 camera -> 5555, Drone_2 camera -> 5556, ...
local base_log_port = 6000; // Per-drone PX4 log ZMQ base port (Drone_1 -> 6001, etc.)
local spacing   = 2.0;     // meters between drones
local cols      = 2;       // grid columns (2 gives: (0,0), (2,0), (0,2), (2,2), ...)
local z_height  = 1.0;
local carter_rect_w = 2.5;
local carter_rect_h = 1.5;
local people_rect_w = 2.0;
local people_rect_h = 1.5;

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
    zmq_publisher: false,
    zmq_port: zmq_port,
    ros2_topic: ros2_topic,
    camera_settings: camera_defaults,
  },
};

// Position function: row-major grid
local drone_pos(i) =
  local idx = i - 1;
  local col = idx % cols;
  local row = std.floor(idx / cols);
  [col * spacing, row * spacing, z_height];

local drone(i) =
  local droneName = "Drone_" + std.toString(i);
  local topicPrefix = "/drone_" + std.toString(i);
  
  {
    name: droneName,
    position: drone_pos(i),
    // Per-drone PX4 log ZMQ port used by the LogPublisher
    px4_log_zmq_port: base_log_port + i,
    px4_mavlink_backend: {
      vehicle_id: i,
      px4_autolaunch: false,
      px4_dir: "/home/qnc/PX4-Autopilot",
      enable_lockstep: true,
      num_rotors: 4,
      input_offset: [0, 0, 0, 0],
      input_scaling: [1000.0, 1000.0, 1000.0, 1000.0],
      zero_position_armed: [100.0, 100.0, 100.0, 100.0],
      update_rate: 100

    },
    sensors: {
      cameras: [
        front_camera(base_port + i, topicPrefix + "/front_camera/image_raw"),
      ],
    },
  };

local people(i) = {
  stage_prefix: "Person_" + std.toString(i),
  character_name: "male_adult_police_04",
  init_pos: [i * 1.0, 1.0, 0.1],
  targets: rect_targets([i * 1.0, 1.0], people_rect_w, people_rect_h, 0.1),
  loop: false,
  speed: 1.0,
};

local carter(i) = {
  stage_prefix: "Carter_" + std.toString(i),
  init_pos: [i * 2.0, 3.0, 0.0],
  init_yaw: 0.0,
  usd_path: null,
  targets: rect_targets([i * 2.0, 3.0], carter_rect_w, carter_rect_h, 0.0),
  loop: false,
  speed: 1.0,
};

// forest.jsonnet
local forest () = {
  type: "forest",
  // terrain_path: "/World/Terrain",
  // root_path: "/World/Terrain/Forest",

  terrain_path: "/World/GroundPlane/geom",
  root_path: "/World/Forest",

  max_slope_deg: 30,
  tile_target_count: 100,
  oversample_factor: 1.6,

  canopy_density_per_m2: 0.02,
  canopy_min_spacing_m: 4.0,
  canopy_random_yaw: false,
  canopy_jitter_range_m: [0.85, 1.15],
  canopy_height_range_m: [10, 30],

  area_size: [20, 20],

  river_path: "/World/River",
  river_exclusion_dist: 10.0,
  prototype_root: "Prototypes",
  instancer_path: "Instancer",


  glades: [
    { center: [5, 5], radius: 3 },
    { center: [15, 15], radius: 2 },
  ],

  tree_models: [
    // "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Eastern_Hemlock.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Honey_Locust.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Largetooth_Aspen.usd",
    // "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Red_Ash.usd",
  ],
};
local terrain_config = {
  lat: 37.7749,
  lon: -122.4194,
  pixel_size_m: 1.0,
  aoi_length_m: 500,
  aoi_width_m: 500,
  river_width_m: 10.0,
  carve_depth_m: 5.0,
  bank_softness_m: 10.0,
  dem_type: "COP30",
  ot_api_key: "68cf219537c227f22ffb6b94b9ba34f4",
  temp_output_dir: "/tmp/auspex_terrain",
  prim_path: "/World/Terrain",
};




{
  spawn_objects: { on_play: true },

  camera_defaults: camera_defaults,

  objects: {
    drones: [drone(i) for i in std.range(1, num_drones)],
    people: [people(i) for i in std.range(1, num_people)],
    carters: [carter(i) for i in std.range(1, num_carters)],
    forest: forest(),
    terrain_config: terrain_config,
  },
}
