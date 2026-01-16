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


class DroneWithCamera:
	"""Spawn a multirotor drone and attach sensors (camera is one sensor type)."""

	def __init__(
		self,
		pegasus_interface,
		px4_dir: Optional[Path],
		camera_defaults: Dict[str, Any],
		enable_zmq_cameras: bool,
		zmq_base_port: int,
		camera_publishers: List[Any],
		camera_objects: Dict[str, Any],
		enable_ros_publisher: bool = False,
	) -> None:
		self._pegasus = pegasus_interface
		self._px4_dir = px4_dir
		self._camera_defaults = camera_defaults
		self._enable_zmq_cameras = enable_zmq_cameras
		self._enable_ros_publisher = enable_ros_publisher
		self._zmq_base_port = zmq_base_port
		self._camera_publishers = camera_publishers
		self._camera_objects = camera_objects

	async def spawn(self, drone_name: str, drone_position: np.ndarray, vehicle_id: int, vehicle_config: Dict[str, Any]):
		drone_prim = f"/World/Drones/{drone_name}"

		cfg = MultirotorConfig()
		backends = []
		if self._px4_dir and self._px4_dir.is_dir():
			try:
				px4_config = PX4MavlinkBackendConfig({
					"vehicle_id": vehicle_id,
					"px4_autolaunch": True,
					"px4_dir": str(self._px4_dir),
					"px4_vehicle_model": self._pegasus.px4_default_airframe,
					"enable_lockstep": True,
					"num_rotors": 4,
					"input_offset": [0.0, 0.0, 0.0, 0.0],
					"input_scaling": [1000.0, 1000.0, 1000.0, 1000.0],
					"zero_position_armed": [100.0, 100.0, 100.0, 100.0],
					"update_rate": 250.0,
				})

				backends.append(PX4MavlinkBackend(px4_config))
				print(f"PX4 backend configured for {drone_name} with vehicle_id {vehicle_id}")
			except Exception as e:
				print(f"Failed to configure PX4 backend for {drone_name}: {e}")
				print("Drone will spawn without PX4 backend")
		else:
			print(f"PX4 directory not configured or invalid, spawning {drone_name} without PX4 backend")

		cfg.backends = backends

		Multirotor(
			drone_prim,
			ROBOTS["Iris"],
			0,
			drone_position,
			Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
			config=cfg,
		)

		sensors = self._build_sensors(drone_prim, vehicle_config)
		for sensor in sensors:
			await sensor.attach()

		return drone_prim

	def _build_sensors(self, drone_prim: str, vehicle_config: Dict[str, Any]) -> List[Sensor]:
		sensors: List[Sensor] = []
		sensors_config = vehicle_config.get("sensors", {}) or {}
		cameras_list = sensors_config.get("cameras", []) or []

		for camera_entry in cameras_list:
			if not isinstance(camera_entry, dict) or not camera_entry:
				continue
			camera_name, camera_settings = next(iter(camera_entry.items()))
			if not isinstance(camera_settings, dict):
				camera_settings = {}
			camera_settings = {"name": camera_name, **camera_settings}
			sensors.append(
				CameraSensor(
					drone_prim=drone_prim,
					camera_name=camera_name,
					camera_settings=camera_settings,
					camera_defaults=self._camera_defaults,
					enable_zmq_cameras=self._enable_zmq_cameras,
					enable_ros_publisher=self._enable_ros_publisher,
					zmq_base_port=self._zmq_base_port,
					camera_publishers=self._camera_publishers,
					camera_objects=self._camera_objects,
				)
			)
		return sensors

	async def cleanup(self) -> None:
		carb.log_info("Cleaning up DroneWithCamera resources...")
