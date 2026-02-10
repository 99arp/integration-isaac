import asyncio
from pathlib import Path
from typing import Any, Dict, List, Optional
import json
import time
import numpy as np
from pegasus.simulator.logic.backends.px4_mavlink_backend import (
	PX4MavlinkBackend,
	PX4MavlinkBackendConfig,
)
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.params import ROBOTS
from scipy.spatial.transform import Rotation

import carb
import rclpy
from geometry_msgs.msg import PoseStamped
from pegasus.simulator.logic.vehicle_manager import VehicleManager
from .sensors.camera import CameraSensor
from .sensors.sensor import Sensor 
from ..utils.px4_launcher_tool_mux import PX4LaunchToolMuxed
from ..utils.log_publisher import LogPublisher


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
        self._drone_name = drone_config.get("name")#

        # Resource tracking for cleanup()
        self._drone_prim = f"/World/Drones/{self._drone_name}"
        self._sensors: List[Sensor] = []
        self._camera_publishers: List[Any] = []
        self._camera_objects: Dict[str, Any] = {}
        self._ports_in_use: set[int] = set()
        self._cleaned_up = False
        # initialized in load_drone
        self.px4_launch_tool = None
        self._drone_backend = None
        self._log_publisher = None
        # self._publish_pose = asyncio.create_task(self._publish_drone_pose())
        self.spawn()
        """ We publish the drone's pose using ros topic here. This is because controller is external. This is just a simple way. """
        # self._node = rclpy.create_node(f"carter_controller_{self._robot.ros_topic_identifier}")
        # self.pose_publisher = self._node.create_publisher(PoseStamped, f"/{self._robot.ros_topic_identifier}/pose", 10)
        # # Reiterate this later
        # rclpy.spin_once(self._node, timeout_sec=0.0)

    def spawn(self):
        self.load_drone(self._drone_config)
        self._build_sensors()
        self.attach_sensors()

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

    def attach_sensors(self):
        print(f"attach sensors for drone {self._drone_name}")


    def _build_sensors(self):

        print(f"build sensors for drone {self._drone_name}")
        sensors: List[Sensor] = []
        sensors_config = self._drone_config.get("sensors", {}) or {}
        cameras_list = sensors_config.get("cameras", []) or []

        # for camera_entry in cameras_list:
        #     if not isinstance(camera_entry, dict) or not camera_entry:
        #         continue
        #     camera_name, camera_settings = next(iter(camera_entry.items()))
        #     if not isinstance(camera_settings, dict):
        #         camera_settings = {}
        #     camera_settings = {"name": camera_name, **camera_settings}
        #     sensors.append(
        #         CameraSensor(
        #             drone_prim=
        #             camera_name=camera_name,
        #             camera_settings=camera_settings,
        #             camera_defaults=self._camera_defaults,
        #             enable_zmq_cameras=self._enable_zmq_cameras,
        #             enable_ros_publisher=self._enable_ros_publisher,
        #             zmq_base_port=self._zmq_base_port,
        #             camera_publishers=self._camera_publishers,
        #             camera_objects=self._camera_objects,
        #         )
        #     )
        self._sensors = sensors
        return sensors
    
    def load_drone(self, drone_config: Dict[str, Any]):
        carb.log_warn(f"Loading drone configuration for {self._drone_name}")
        drone_prim = self._drone_prim
        px4_config_def = drone_config.get("px4_mavlink_backend", {})
        px4_autolaunch = px4_config_def.get("px4_autolaunch", True)
        # Per-drone PX4 log ZMQ port from config.jsonnet (px4_log_zmq_port)
        log_port = drone_config.get("px4_log_zmq_port")
        if log_port is None:
            carb.log_warn(
                f"No px4_log_zmq_port configured for {self._drone_name}; PX4 logs will not be published over ZMQ."
            )

        cfg = MultirotorConfig()
        px4_config = PX4MavlinkBackendConfig({
            "vehicle_id": px4_config_def.get("vehicle_id", 1),
            "px4_autolaunch": px4_autolaunch,
            "px4_dir": px4_config_def.get("px4_dir", str(self._px4_dir)),
            "px4_vehicle_model": self._pegasus.px4_default_airframe,
            "enable_lockstep": px4_config_def.get("enable_lockstep", True),
            "num_rotors": px4_config_def.get("num_rotors", 4),
            "input_offset": px4_config_def.get("input_offset", [0.0, 0.0, 0.0, 0.0]),
            "input_scaling": px4_config_def.get("input_scaling", [1000.0, 1000.0, 1000.0, 1000.0]),
            "zero_position_armed": px4_config_def.get("zero_position_armed", [100.0, 100.0, 100.0, 100.0]),
            "update_rate": px4_config_def.get("update_rate", 250.0),
        })

        



        print(px4_config, "for drone", self._drone_name)

        # Initialize per-drone LogPublisher if not provided by caller
        if self._log_publisher is None and log_port is not None:
            self._log_publisher = LogPublisher(port=log_port)

        # Use configured PX4 dir; fall back to the instance-level px4_dir
        launch_px4_dir = px4_config_def.get("px4_dir") or str(self._px4_dir)

        if not px4_autolaunch:
            self.px4_launch_tool = PX4LaunchToolMuxed(
                px4_dir=launch_px4_dir,
                vehicle_id=px4_config_def.get("vehicle_id", 1),
                px4_model=self._pegasus.px4_default_airframe,
                log_publisher=self._log_publisher,
                stream=self._drone_name,
            )
            self.px4_launch_tool.launch_px4()
        else:
            self.px4_launch_tool = None

        px4_backend = PX4MavlinkBackend(px4_config)
        backends = [px4_backend]
        self._drone_backend = px4_backend
        cfg.backends = backends
        
        quad = Multirotor(
            stage_prefix=drone_prim,
            usd_file = ROBOTS["Iris"],
            vehicle_id = px4_config_def["vehicle_id"],
            init_pos = drone_config.get("position", [0.0, 0.0, 0.0]),
            init_orientation= Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
            config = cfg,)
        
        return quad

    async def _publish_drone_pose(self):
        """Periodically publish the drone's pose."""
        while True:
            try:
                # Fetch and publish the drone's pose here
                pos = self._pegasus.world.GetPrimTransform(self._drone_prim).GetTranslation()
                quat = self._pegasus.world.GetPrimTransform(self._drone_prim).GetOrientation()
                if self._log_publisher:
                    self._log_publisher.write(
                        stream=f"{self._drone_name}_pose",
                        text=json.dumps({"pos": pos, "quat": quat, "t": time.time()}),
                        level="INFO",
                        vehicle_id=self._drone_config.get("px4_mavlink_backend", {}).get("vehicle_id"),
                    )
                # Publish via ROS topic
                # Check if this works later
                msg = PoseStamped()
                msg.header.stamp = self._node.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.pose.position.x = float(pos[0])
                msg.pose.position.y = float(pos[1])
                msg.pose.position.z = float(pos[2])
                msg.pose.orientation.x = float(quat[0])
                msg.pose.orientation.y = float(quat[1])
                msg.pose.orientation.z = float(quat[2])
                msg.pose.orientation.w = float(quat[3])
                self.pose_publisher.publish(msg)
            except Exception as e:
                carb.log_warn(f"Failed to publish pose for {self._drone_name}: {e}")
                break
            await asyncio.sleep(0.1)  # Adjust the sleep duration as needed
    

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

        # remove zmqs and ros in future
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

            self._sensors = []
            self._drone_backend = None
