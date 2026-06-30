import asyncio
import math
from pathlib import Path
from typing import Any, Dict, List
import re
from pegasus.simulator.logic.backends.px4_mavlink_backend import (
	PX4MavlinkBackendConfig,
)
from .auspex_px4_backend import AuspexPX4Backend
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.params import ROBOTS
from scipy.spatial.transform import Rotation

import carb
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from pegasus.simulator.logic.vehicle_manager import VehicleManager
from .sensors.camera import CameraSensor
from .sensors.stereo_depth_camera import StereoDepthCameraSensor
from .sensors.sensor import Sensor 
from .drone_light import DroneLight
from .drone_controller import DroneController
from ..utils.px4_launcher_tool_mux import PX4LaunchToolMuxed
from ..utils.log_publisher import LogPublisher


def _resolve_px4_dir(raw_px4_dir: Any) -> str:
    px4_dir = Path(str(raw_px4_dir or "")).expanduser()
    candidates = [px4_dir]
    fallback = Path("/home/qnc/PX4-Autopilot")
    if fallback not in candidates:
        candidates.append(fallback)

    for candidate in candidates:
        binary = candidate / "build" / "px4_sitl_default" / "bin" / "px4"
        rc_script = candidate / "ROMFS" / "px4fmu_common" / "init.d-posix" / "rcS"
        if binary.is_file() and rc_script.is_file():
            if candidate != px4_dir:
                carb.log_warn(
                    f"[Drone] configured PX4 dir {px4_dir} is invalid; "
                    f"using detected PX4 checkout {candidate}"
                )
            return str(candidate)

    attempted = ", ".join(str(path) for path in candidates)
    raise FileNotFoundError(
        "PX4 SITL checkout not found. Expected "
        "build/px4_sitl_default/bin/px4 and ROMFS/px4fmu_common/init.d-posix/rcS under: "
        f"{attempted}"
    )


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + (float(stamp.nanosec) * 1e-9)


class Drone:
    def __init__(
        self,
        pegasus_interface,
        px4_dir: Path,
        drone_config: Dict[str, Any] = {}
        
    ) -> None:
        self._pegasus = pegasus_interface
        self._px4_dir = px4_dir
        self._drone_config = drone_config
        self._drone_name = drone_config.get("name")
        self.ros_topic_identifier = drone_config.get("ros_topic_identifier") or self._drone_name
        self._publish_pose_ros = bool(drone_config.get("publish_pose_ros", False))
        self._pose_topic = drone_config.get("pose_topic")
        self._odometry_topic = drone_config.get("odometry_topic")
        self._odom_topic = drone_config.get("odom_topic")
        self._is_flying_topic = drone_config.get("is_flying_topic")
        self._pose_frame_id = str(drone_config.get("pose_frame_id", "world"))

        # Resource tracking for cleanup()
        self._drone_prim = f"/World/Drones/{self._drone_name}"
        self._sensors: List[Sensor] = []
        self._camera_publishers: List[Any] = []
        self._camera_objects: Dict[str, Any] = {}
        self._ports_in_use: set[int] = set()
        self._cleaned_up = False
        # initialized in load_drone
        self.px4_launch_tool = None
        self._px4_launch_pending = False
        self._drone_backend = None
        self._log_publisher = None
        self._controller: DroneController | None = None
        self._quad: Multirotor | None = None
        self._node = None
        self.pose_publisher = None
        self.odom_publishers: List[Any] = []
        self.is_flying_publisher = None
        self._pose_callback_name = None
        self._previous_odom_sample = None
        self._ground_reference_z = None
        self._is_flying_altitude_threshold_m = float(
            drone_config.get("is_flying_altitude_threshold_m", 0.2)
        )
        self.spawn()

    def spawn(self):
        self._quad = self.load_drone(self._drone_config)
        if self._quad is not None:
            self._drone_prim = self._quad._stage_prefix
            if not self.ros_topic_identifier:
                self.ros_topic_identifier = self._drone_prim.split("/")[-1]
        topic_prefix = f"/{str(self.ros_topic_identifier).strip('/')}"
        self._pose_topic = str(self._pose_topic or f"{topic_prefix}/pose")
        self._odometry_topic = str(self._odometry_topic or f"{topic_prefix}/odometry")
        self._odom_topic = str(self._odom_topic or f"{topic_prefix}/odom")
        self._is_flying_topic = str(self._is_flying_topic or f"{topic_prefix}/is_flying")
        carb.log_warn(
            f"[Drone] {self._drone_name}: publish_pose_ros={self._publish_pose_ros} "
            f"topic={self._pose_topic}"
        )
        if self._publish_pose_ros:
            self._initialize_pose_publisher()
            self._register_pose_callback()
        self._build_sensors()
        # NOTE: attach_sensors is NOT called here.
        # The spawner must call  await drone.attach_sensors_async()
        # AFTER world.reset_async() so that the render pipeline is ready.

        # Only attach a light if the config includes a "light" block
        light_cfg = self._drone_config.get("light")
        if light_cfg:
            light = DroneLight(
                drone_prim_path=self._drone_prim,
                intensity=float(light_cfg.get("intensity", 50000.0)),
                exposure=float(light_cfg.get("exposure", 0.0)),
                width=float(light_cfg.get("width", 1.0)),
                height=float(light_cfg.get("height", 1.0)),
                enable_color_temperature=bool(light_cfg.get("enable_color_temperature", False)),
                color_temperature=float(light_cfg.get("color_temperature", 6500.0)),
                color=tuple(light_cfg.get("color", [1.0, 1.0, 1.0])),
                offset=tuple(light_cfg.get("offset", [0.0, 0.0, -0.15])),
                beam_enabled=bool(light_cfg.get("beam_enabled", True)),
                beam_length=float(light_cfg.get("beam_length", 8.0)),
                beam_radius=float(light_cfg.get("beam_radius", 0.35)),
                beam_opacity=float(light_cfg.get("beam_opacity", 0.12)),
                beam_color=(
                    tuple(light_cfg.get("beam_color"))
                    if light_cfg.get("beam_color") is not None
                    else None
                ),
            )
            self._controller = DroneController(light=light)

        print(f"spawn drone {self._drone_name}")

        # drone_prim = f"/World/Drones/{drone_name}"

        # cfg = MultirotorConfig()
        # backends = []
        # if self._px4_dir and self._px4_dir.is_dir():
        #     try:
        #         px4_config = PX4MavlinkBackendConfig({
        #             "vehicle_id": vehicle_id,
        #             "px4_autolaunch": True,
        #             "px4_dir": str(self._px4_dir),
        #             "px4_vehicle_model": self._pegasus.px4_default_airframe,
        #             "enable_lockstep": True,
        #             "num_rotors": 4,
        #             "input_offset": [0.0, 0.0, 0.0, 0.0],
        #             "input_scaling": [1000.0, 1000.0, 1000.0, 1000.0],
        #             "zero_position_armed": [100.0, 100.0, 100.0, 100.0],
        #             "update_rate": 250.0,
        #         })
        #         px4_backend = PX4MavlinkBackend(
        #             pegasus_interface=self._pegasus,
        #             config=px4_config,
        #         )
        #         backends.append(px4_backend)
        #     except Exception as e:
        #         carb.log_error(f"Failed to create PX4 backend for drone {drone_name}: {e}")

        # vehicle_type = vehicle_config.get("type", "iris")
        # if vehicle_type in ROBOTS:
        #     cfg = ROBOTS[vehicle_type]()
        # else:
        #     carb.log_warn(f"Unknown vehicle type '{vehicle_type}' for drone {drone_name}, using default iris configuration.")

        # await self._pegasus.spawn_vehicle(
        #     vehicle_type=Multirotor,
        #     name=drone_name,
        #     prim_path=drone_prim,
        #     position=drone_position,
        #     config=cfg,
        #     backends=backends,
        # )

    async def attach_sensors_async(self):
        """Attach every sensor built by _build_sensors to the stage.

        Must be awaited **after** ``world.reset_async()`` so that the
        render pipeline and USD stage are fully initialised.
        """
        print(f"attach sensors for drone {self._drone_name}")
        if not self._sensors:
            carb.log_warn(f"No sensors to attach for {self._drone_name}")

        for sensor in self._sensors:
            try:
                await sensor.attach()
            except Exception as e:
                carb.log_error(
                    f"Failed to attach sensor {sensor.__class__.__name__} "
                    f"for {self._drone_name}: {e}"
                )
                import traceback
                traceback.print_exc()

        # Initialise the drone controller (creates light prim on stage) and
        # wire it into the PX4 backend so MAVLink light commands take effect.
        if self._controller is not None:
            try:
                self._controller.initialize(
                    self._pegasus.world.stage,
                    backend=self._drone_backend,
                )
            except Exception as e:
                carb.log_error(
                    f"Failed to initialise DroneController for {self._drone_name}: {e}"
                )
                import traceback
                traceback.print_exc()

    def attach_sensors(self):
        """Synchronous wrapper — schedules attach_sensors_async.

        Prefer calling ``await attach_sensors_async()`` directly from
        an async context for reliable operation.
        """
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            loop = None

        if loop and loop.is_running():
            asyncio.ensure_future(self.attach_sensors_async())
        else:
            asyncio.run(self.attach_sensors_async())


    def _build_sensors(self):
        """Build camera sensors from the drone config.

        The ``sensors.cameras`` list in config may contain entries with a
        ``type`` field:
          * ``"camera"``        – standard RGB camera (default)
          * ``"stereo_depth"``  – stereoscopic depth camera (SingleViewDepthSensor)

        Each entry's ``publisher`` field controls output transport:
          * ``"zmq"``  – ZMQ publisher (default)
          * ``"ros"``  – ROS 2 publisher
        """

        print(f"build sensors for drone {self._drone_name}")
        sensors: List[Sensor] = []
        sensors_config = self._drone_config.get("sensors", {}) or {}
        cameras_list = sensors_config.get("cameras", []) or []

        # Global defaults coming from the top-level config
        camera_defaults = self._drone_config.get("camera_defaults", {})
        if not camera_defaults:
            # Fallback reasonable defaults
            camera_defaults = {"FPS": 30, "Width": 640, "Height": 480}
        # Normalise keys so downstream code can use FPS / Width / Height
        camera_defaults.setdefault("FPS", 30)
        camera_defaults.setdefault("Width", 640)
        camera_defaults.setdefault("Height", 480)

        # Global publish mode ("zmq" or "ros"); per-camera can override.
        global_publish_mode = sensors_config.get("publish_mode", "zmq")
        enable_zmq = global_publish_mode == "zmq"
        enable_ros = global_publish_mode == "ros"

        zmq_base_port = sensors_config.get("zmq_base_port", 5555)

        for camera_entry in cameras_list:
            if not isinstance(camera_entry, dict) or not camera_entry:
                continue

            # Each entry is  { "<camera_name>": { <settings> } }
            camera_name, camera_settings = next(iter(camera_entry.items()))
            if not isinstance(camera_settings, dict):
                camera_settings = {}
            camera_settings = {"name": camera_name, **camera_settings}

            cam_type = camera_settings.get("type", "camera")
            publisher = camera_settings.get("publisher", global_publish_mode)

            # Normalise publisher to a set for the "both" / list support
            if isinstance(publisher, list):
                pub_modes = set(publisher)
            elif publisher == "both":
                pub_modes = {"zmq", "ros"}
            else:
                pub_modes = {publisher}

            if cam_type == "stereo_depth":
                # ── Stereoscopic depth camera (always publishes over ROS) ──
                sensors.append(
                    StereoDepthCameraSensor(
                        drone_prim=self._drone_prim,
                        camera_name=camera_name,
                        camera_settings=camera_settings,
                        camera_defaults=camera_defaults,
                        camera_objects=self._camera_objects,
                        baseline_mm=camera_settings.get("baseline_mm", 55.0),
                    )
                )
            else:
                # ── Standard RGB camera ───────────────────────────────────
                sensors.append(
                    CameraSensor(
                        drone_prim=self._drone_prim,
                        camera_name=camera_name,
                        camera_settings=camera_settings,
                        camera_defaults=camera_defaults,
                        enable_zmq_cameras="zmq" in pub_modes,
                        enable_ros_publisher="ros" in pub_modes,
                        zmq_base_port=zmq_base_port,
                        camera_publishers=self._camera_publishers,
                        camera_objects=self._camera_objects,
                    )
                )

        self._sensors = sensors
        return sensors
    
    def load_drone(self, drone_config: Dict[str, Any]):
        carb.log_warn(f"Loading drone configuration for {self._drone_name}")
        drone_prim = self._drone_prim
        px4_config_def = drone_config.get("px4_mavlink_backend", {})
        px4_autolaunch = bool(px4_config_def.get("px4_autolaunch", True))
        vehicle_id = int(px4_config_def.get("vehicle_id", 1))
        # Per-drone PX4 log ZMQ port from config.jsonnet (px4_log_zmq_port)
        log_port = drone_config.get("px4_log_zmq_port")
        if log_port is None:
            carb.log_warn(
                f"No px4_log_zmq_port configured for {self._drone_name}; PX4 logs will not be published over ZMQ."
            )

        cfg = MultirotorConfig()

        # Initialize per-drone LogPublisher if not provided by caller
        if self._log_publisher is None and log_port is not None:
            self._log_publisher = LogPublisher(port=log_port)

        # Use configured PX4 dir; fall back to the instance-level px4_dir.
        launch_px4_dir = _resolve_px4_dir(px4_config_def.get("px4_dir") or self._px4_dir)

        backend_px4_autolaunch = px4_autolaunch
        if px4_autolaunch:
            carb.log_warn(
                f"[Drone] {self._drone_name}: preparing PX4 launch after Pegasus reset "
                f"(vehicle_id={vehicle_id}, px4_dir={launch_px4_dir})"
            )
            self.px4_launch_tool = PX4LaunchToolMuxed(
                px4_dir=launch_px4_dir,
                vehicle_id=vehicle_id,
                px4_model=self._pegasus.px4_default_airframe,
                log_publisher=self._log_publisher,
                stream=self._drone_name,
            )
            self._px4_launch_pending = True
            # PX4 is already owned by PX4LaunchToolMuxed; keep Pegasus from
            # spawning a duplicate when the backend starts.
            backend_px4_autolaunch = False
        else:
            self.px4_launch_tool = None
            self._px4_launch_pending = False

        px4_config = PX4MavlinkBackendConfig({
            "vehicle_id": vehicle_id,
            "px4_autolaunch": backend_px4_autolaunch,
            "px4_dir": launch_px4_dir,
            "px4_vehicle_model": self._pegasus.px4_default_airframe,
            "enable_lockstep": px4_config_def.get("enable_lockstep", True),
            "num_rotors": px4_config_def.get("num_rotors", 4),
            "input_offset": px4_config_def.get("input_offset", [0.0, 0.0, 0.0, 0.0]),
            "input_scaling": px4_config_def.get("input_scaling", [1000.0, 1000.0, 1000.0, 1000.0]),
            "zero_position_armed": px4_config_def.get("zero_position_armed", [100.0, 100.0, 100.0, 100.0]),
            "update_rate": px4_config_def.get("update_rate", 60.0),
        })

        print(px4_config, "for drone", self._drone_name)

        # Use the Auspex-extended backend so we can intercept light commands
        light_cfg = drone_config.get("light")
        backend_kwargs = {}
        if light_cfg:
            backend_kwargs["light_servo_channel"] = int(light_cfg.get("servo_channel", 9))
            backend_kwargs["light_pwm_threshold"] = float(light_cfg.get("pwm_threshold", 1500.0))
            if light_cfg.get("light_actuator_index") is not None:
                backend_kwargs["light_actuator_index"] = int(light_cfg["light_actuator_index"])
            if light_cfg.get("light_actuator_threshold") is not None:
                backend_kwargs["light_actuator_threshold"] = float(light_cfg["light_actuator_threshold"])
        px4_backend = AuspexPX4Backend(px4_config, **backend_kwargs)
        backends = [px4_backend]
        self._drone_backend = px4_backend
        cfg.backends = backends
        
        quad = Multirotor(
            stage_prefix=drone_prim,
            usd_file = ROBOTS["Iris"],
            vehicle_id = vehicle_id,
            init_pos = drone_config.get("position", [0.0, 0.0, 0.0]),
            init_orientation= Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
            config = cfg,)

        return quad

    def start_px4(self) -> bool:
        """Launch deferred PX4 after Pegasus has finished its reset."""
        if not self._px4_launch_pending:
            return False
        if self.px4_launch_tool is None:
            carb.log_warn(f"[Drone] {self._drone_name}: PX4 launch requested but launch tool is missing")
            self._px4_launch_pending = False
            return False
        carb.log_warn(f"[Drone] {self._drone_name}: launching PX4 after Pegasus reset")
        self.px4_launch_tool.launch_px4()
        self._px4_launch_pending = False
        return True

    def _initialize_pose_publisher(self) -> None:
        if not self._publish_pose_ros or self._node is not None or not self.ros_topic_identifier:
            return
        node_name = re.sub(r"[^0-9A-Za-z_]", "_", f"drone_pose_publisher_{self.ros_topic_identifier}")
        self._node = rclpy.create_node(node_name)
        carb.log_warn(f"[Drone] Creating ROS pose publisher: {self._pose_topic}")
        self.pose_publisher = self._node.create_publisher(
            PoseStamped,
            self._pose_topic,
            10,
        )
        self.odom_publishers = [
            self._node.create_publisher(Odometry, self._odometry_topic, 10),
            self._node.create_publisher(Odometry, self._odom_topic, 10),
        ]
        self.is_flying_publisher = self._node.create_publisher(
            Bool,
            self._is_flying_topic,
            10,
        )

    def _register_pose_callback(self) -> None:
        if not self._publish_pose_ros or self._quad is None:
            return
        self._pose_callback_name = self._drone_prim + "/ros_pose"
        try:
            self._pegasus.world.remove_physics_callback(self._pose_callback_name)
        except Exception:
            pass
        self._pegasus.world.add_physics_callback(
            self._pose_callback_name,
            self._publish_pose_step,
        )

    def _remove_pose_callback(self) -> None:
        if not self._pose_callback_name:
            return
        try:
            self._pegasus.world.remove_physics_callback(self._pose_callback_name)
        except Exception:
            pass
        self._pose_callback_name = None

    def _publish_pose_step(self, dt: float) -> None:
        if self._quad is None or self._node is None or self.pose_publisher is None:
            return

        try:
            rclpy.spin_once(self._node, timeout_sec=0.0)

            state = self._quad.state
            pos = state.position
            quat = state.attitude

            msg = PoseStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._pose_frame_id
            msg.pose.position.x = float(pos[0])
            msg.pose.position.y = float(pos[1])
            msg.pose.position.z = float(pos[2])
            msg.pose.orientation.x = float(quat[0])
            msg.pose.orientation.y = float(quat[1])
            msg.pose.orientation.z = float(quat[2])
            msg.pose.orientation.w = float(quat[3])
            self.pose_publisher.publish(msg)

            odom = Odometry()
            odom.header = msg.header
            odom.child_frame_id = str(self.ros_topic_identifier).strip("/").split("/")[-1] or self._drone_name
            odom.pose.pose = msg.pose

            position = (
                float(pos[0]),
                float(pos[1]),
                float(pos[2]),
            )
            stamp_sec = _stamp_seconds(msg.header.stamp)
            previous = self._previous_odom_sample
            if previous is not None:
                previous_stamp, previous_position = previous
                dt = stamp_sec - previous_stamp
                if math.isfinite(dt) and dt > 1e-6:
                    odom.twist.twist.linear.x = (position[0] - previous_position[0]) / dt
                    odom.twist.twist.linear.y = (position[1] - previous_position[1]) / dt
                    odom.twist.twist.linear.z = (position[2] - previous_position[2]) / dt
            self._previous_odom_sample = (stamp_sec, position)

            for publisher in self.odom_publishers:
                publisher.publish(odom)

            if self._ground_reference_z is None:
                self._ground_reference_z = position[2]
            is_flying = Bool()
            is_flying.data = (
                position[2] - float(self._ground_reference_z)
            ) > self._is_flying_altitude_threshold_m
            self.is_flying_publisher.publish(is_flying)
        except Exception as e:
            carb.log_warn(f"Failed to publish pose for {self._drone_name}: {e}")
    

    def destroy(self) -> None:
        """Best-effort synchronous destroy for callers that aren't async-aware.

        Spawner.shutdown() currently calls this method.
        """
        # Ensure PX4 SITL is terminated even if the asyncio cleanup coroutine
        # never gets a chance to run (for example during extension shutdown).
        if self.px4_launch_tool is not None:
            try:
                self.px4_launch_tool.kill_px4()
            except Exception as e:
                carb.log_warn(f"Failed to synchronously kill PX4 for {self._drone_name}: {e}")

        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            loop = None

        if loop and loop.is_running():
            asyncio.ensure_future(self.cleanup())
        else:
            asyncio.run(self.cleanup())


    async def cleanup(self, remove_from_stage: bool = False):
        if self._cleaned_up:
            carb.log_warn(f"cleanup() already called for {self._drone_name}")
            return
        # prevent double cleanup even if something below fails
        self._cleaned_up = True

        self._remove_pose_callback()

        # Stop all ZMQ camera publishers and release their ports
        for pub in self._camera_publishers:
            try:
                pub.stop()
            except Exception as e:
                carb.log_warn(f"Failed to stop ZMQ publisher for {self._drone_name}: {e}")
        self._camera_publishers.clear()

        try:
            if self._drone_backend is not None:
                try:
                    self._drone_backend.stop()
                except Exception as e:
                    carb.log_warn(f"Failed to stop PX4 backend for {self._drone_name}: {e}")

            try:
                self._pegasus.world.RemovePrim(self._drone_prim)
            except Exception as e:
                carb.log_warn(f"Failed to remove prim {self._drone_prim} for {self._drone_name}: {e}")

            if self._log_publisher is not None:
                try:
                    self._log_publisher.close()
                except Exception as e:
                    carb.log_warn(f"Failed to close LogPublisher for {self._drone_name}: {e}")
                finally:
                    self._log_publisher = None

            try:
                vm = VehicleManager.get_vehicle_manager()
                vehicle = vm.get_vehicle(self._drone_prim)
                if vehicle:
                    vm.remove_vehicle(self._drone_prim)
            except Exception:
                pass
        finally:
            # Always try to terminate the PX4 process even if the backend/world
            # shutdown above failed, since lingering PX4 instances block restart.
            if self.px4_launch_tool is not None:
                try:
                    # PX4LaunchToolMuxed exposes an explicit async shutdown.
                    await self.px4_launch_tool.shutdown()
                except Exception as e:
                    carb.log_warn(f"Failed to shutdown PX4LaunchTool for {self._drone_name}: {e}")
                finally:
                    self.px4_launch_tool = None

            if self._controller is not None:
                try:
                    self._controller.destroy()
                except Exception as e:
                    carb.log_warn(f"Failed to destroy DroneController for {self._drone_name}: {e}")
                finally:
                    self._controller = None

            if self._node is not None:
                try:
                    self._node.destroy_node()
                except Exception as e:
                    carb.log_warn(f"Failed to destroy ROS node for {self._drone_name}: {e}")
                finally:
                    self._node = None
                    self.pose_publisher = None
                    self.odom_publishers = []
                    self.is_flying_publisher = None
                    self._previous_odom_sample = None
                    self._ground_reference_z = None

            self._sensors = []
            self._drone_backend = None
            self._quad = None
