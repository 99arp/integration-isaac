
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
from pegasus.simulator.logic.backends.px4_mavlink_backend import (
	PX4MavlinkBackend,
	PX4MavlinkBackendConfig,
)
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.params import ROBOTS
from scipy.spatial.transform import Rotation

import carb

from .sensors.camera import CameraSensor
from .sensors.sensor import Sensor 


class Drone:
    def __init__(
        self,
        pegasus_interface,
        px4_dir: Path,
        drone_config: Dict[str, Any] = {},
    ) -> None:
        self._pegasus = pegasus_interface
        self._px4_dir = px4_dir
        self._drone_config = drone_config
        self._drone_name = drone_config.get("name")#
        self._drone_backend = self.configure_drone(self._drone_config)

        self.spawn()




    def spawn(self):
        self.configure_drone(self._drone_config)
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
        # return sensors
    
    def configure_drone(self, drone_config: Dict[str, Any]):
        carb.log_warn(f"Loading drone configuration for {self._drone_name}")
        drone_prim = f"/World/Drones/{self._drone_name}"
        px4_config_def = drone_config.get("px4_mavlink_backend", {})
        cfg = MultirotorConfig()
        px4_config = PX4MavlinkBackendConfig({
            "vehicle_id": px4_config_def.get("vehicle_id", 1),
            "px4_autolaunch": px4_config_def.get("px4_autolaunch", True),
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

        px4_config = PX4MavlinkBackendConfig()

        px4_backend = PX4MavlinkBackend(
            config=px4_config,
        )
        backends = [px4_backend]
        cfg.backends = backends
        
        quad = Multirotor(
            stage_prefix=drone_prim,
            usd_file = ROBOTS["Iris"],
            vehicle_id = px4_config_def["vehicle_id"],
            init_pos = drone_config.get("position", [0.0, 0.0, 0.0]),
            init_orientation= Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
            config = cfg,)

        
        return quad


    async def cleanup(self):
        carb.log_warn(f"Cleaning up drone resources for {self._drone_name}")