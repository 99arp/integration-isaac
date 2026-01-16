// config.jsonnet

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

{
  // Spawned Objects on Play
  spawn_objects: {
    on_play: true,
  },

  camera_defaults: camera_defaults,
  px4_dir: "/home/qnc/PX4-Autopilot",

  objects: {
    drones: [
      {
        name: "Drone_1",
        position: [0.0, 0.0, 1.0],
        sensors: {
          cameras: [
            front_camera(5555, "/drone_1/front_camera/image_raw"),
          ],
        },
      },
      {
        name: "Drone_2",
        position: [2.0, 0.0, 1.0],
        sensors: {
          cameras: [
            front_camera(5556, "/drone_2/front_camera/image_raw"),
          ],
        },
      },
      {
        name: "Drone_3",
        position: [0.0, 2.0, 1.0],
        sensors: {
          cameras: [
            front_camera(5557, "/drone_3/front_camera/image_raw"),
          ],
        },
      },
    ],
  },
}
