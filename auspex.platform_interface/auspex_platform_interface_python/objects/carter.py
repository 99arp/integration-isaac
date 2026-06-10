"""Nova Carter robot wrapper using Isaac Sim WheeledRobot + DifferentialController."""

from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np
from scipy.spatial.transform import Rotation

from ..utils.terminal_logger import info, warn
import omni.client
import omni.usd
from pxr import Gf, UsdGeom
from isaacsim.storage.native import get_assets_root_path
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.robot.wheeled_robots.controllers import DifferentialController
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.prims import define_prim

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface


DEFAULT_CARTER_USD = "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd"
DEFAULT_CARTER_URL_ROOT = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Robots/NVIDIA/NovaCarter"
DEFAULT_CARTER_CANDIDATES = [
"nova_carter.usd",
]

# Nova Carter wheel parameters (meters)
NOVA_CARTER_WHEEL_RADIUS = 0.125
NOVA_CARTER_WHEEL_BASE = 0.413
NOVA_CARTER_WHEEL_DOF_NAMES = ["joint_wheel_left", "joint_wheel_right"]


class CarterRobot:
	"""Nova Carter with go-to waypoint support via DifferentialController."""

	def __init__(
		self,
		stage_prefix: str,
		*,
		init_pos: Sequence[float] = (0.0, 0.0, 0.0),
		init_yaw: float = 0.0,
		usd_path: Optional[str] = None,
		controller=None,
		max_linear_speed: float = 1.0,
		max_angular_speed: float = 2.0,
		max_linear_accel: float = 1.5,
		max_angular_accel: float = 3.0,
		arrival_tolerance: float = 0.2,
		heading_tolerance: float = 0.1,
		startup_settle_time_s: float = 1.0,
	) -> None:
		self._world = PegasusInterface().world

		prefix = stage_prefix or "Carter"
		# The articulation root inside the USD is "nova_carter"
		self._prim_path = f"/World/Carter/{prefix}/nova_carter"

		resolved_usd = self._select_usd_path(usd_path)
		warn(f"[CarterRobot] Spawning at {self._prim_path} using {resolved_usd}")

		# Manually load the USD reference first
		stage = omni.usd.get_context().get_stage()
		root_prim = define_prim(self._prim_path, "Xform")
		root_prim.GetReferences().AddReference(resolved_usd)
		# vs = root_prim.GetVariantSets()

		# def set_variant(name: str, value: str):
		# 	if not vs.HasVariantSet(name):
		# 		warn(f"[CarterRobot] Variant set '{name}' not found on {self._prim_path}")
		# 		return
		# 	vset = vs.GetVariantSet(name)
		# 	options = vset.GetVariantNames()
		# 	if value not in options:
		# 		warn(f"[CarterRobot] Variant '{name}={value}' not in {options} (keeping {vset.GetVariantSelection()})")
		# 		return
		# 	vset.SetVariantSelection(value)
		# 	warn(f"[CarterRobot] Set variant {name}={value}")

		# set_variant("Sensors", "None")            # <-- big one
		# set_variant("Configuration", "Full_Merged")  # fastest “full robot”
		# set_variant("Physics", "Physics_Base")    # fine
		# Set initial position and orientation on the container
		xformable = UsdGeom.Xformable(root_prim)
		xformable.ClearXformOpOrder()
		xformable.AddTranslateOp().Set(Gf.Vec3d(float(init_pos[0]), float(init_pos[1]), float(init_pos[2])))
		orientation = Rotation.from_euler("z", float(init_yaw), degrees=False).as_quat()
		# USD expects [w, x, y, z]
		xformable.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
			Gf.Quatd(float(orientation[3]), float(orientation[0]), float(orientation[1]), float(orientation[2])),
		)

		# Now wrap the existing articulation with WheeledRobot (create_robot=False)
		self._robot = WheeledRobot(
			prim_path=self._prim_path,
			name=prefix,
			wheel_dof_names=NOVA_CARTER_WHEEL_DOF_NAMES,
			create_robot=False,  # Already loaded above
		)

		# DifferentialController for velocity commands
		self._diff_controller = DifferentialController(
			name=f"{prefix}_diff_ctrl",
			wheel_radius=NOVA_CARTER_WHEEL_RADIUS,
			wheel_base=NOVA_CARTER_WHEEL_BASE,
			max_linear_speed=max_linear_speed,
			max_angular_speed=max_angular_speed,
		)

		self._target_position: Optional[np.ndarray] = None
		self._target_speed = 0.0
		self._max_linear_speed = float(max_linear_speed)
		self._max_angular_speed = float(max_angular_speed)
		self._max_linear_accel = float(max_linear_accel)
		self._max_angular_accel = float(max_angular_accel)
		self._arrival_tolerance = float(arrival_tolerance)
		self._heading_tolerance = float(heading_tolerance)
		self._startup_settle_time_s = max(0.0, float(startup_settle_time_s))
		self._startup_settle_elapsed_s = 0.0
		self._initialized = False
		self._current_linear = 0.0
		self._current_angular = 0.0
		self.ros_topic_identifier = prefix.split("/")[-1].lower()
		# External waypoint controller (e.g., SimpleCarterController)
		self._waypoint_controller = controller
		if self._waypoint_controller:
			self._waypoint_controller.initialize(self)

		self._world.add_physics_callback(self._prim_path + "/update", self._physics_step)

	def _resolve_usd_path(self, usd_path: str) -> str:
		if usd_path and (
			usd_path.startswith("omniverse://")
			or usd_path.startswith("http://")
			or usd_path.startswith("https://")
		):
			return usd_path
		assets_root = get_assets_root_path()
		if not assets_root:
			return usd_path or DEFAULT_CARTER_USD
		root = assets_root.rstrip("/")
		rel = (usd_path or DEFAULT_CARTER_USD).lstrip("/")
		return f"{root}/{rel}"

	def _exists(self, path: str) -> bool:
		result, _ = omni.client.stat(path)
		return result == omni.client.Result.OK

	def _select_usd_path(self, usd_path: Optional[str]) -> str:
		if usd_path:
			return self._resolve_usd_path(usd_path)

		# Prefer cloud URLs first
		for name in DEFAULT_CARTER_CANDIDATES:
			candidate = f"{DEFAULT_CARTER_URL_ROOT}/{name}"
			return candidate  # Always use first cloud candidate

		return self._resolve_usd_path(DEFAULT_CARTER_USD)

	def get_position(self) -> np.ndarray:
		"""Get current world position [x, y, z]."""
		pos, _ = self._robot.get_world_pose()
		return np.array(pos, dtype=float)

	def get_yaw(self) -> float:
		"""Get current heading in radians."""
		_, quat_wxyz = self._robot.get_world_pose()
		# Convert [w, x, y, z] to scipy [x, y, z, w]
		quat_xyzw = [quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]]
		rot = Rotation.from_quat(quat_xyzw)
		return rot.as_euler("zyx")[0]

	def set_target_position(self, position: Sequence[float], speed: float = 1.0) -> None:
		"""Set a target position to navigate to."""
		self._target_position = np.array(position, dtype=float)
		self._target_speed = min(float(speed), self._max_linear_speed)

	def _physics_step(self, dt: float) -> None:
		"""Called each physics step to drive toward target."""
		#pass
		#Initialize robot articulation on first step
		if not self._initialized:
			self._robot.initialize()
			self._robot.post_reset()
			self._initialized = True
			return

		# Let external waypoint controller update target
		if self._waypoint_controller:
			self._waypoint_controller.update(dt)

		# Give the articulation a short window to settle on the terrain before
		# applying any drive command. Carter_1 often has an immediate target while
		# Carter_2 stays idle, which made them diverge right after spawn.
		if self._startup_settle_elapsed_s < self._startup_settle_time_s:
			self._startup_settle_elapsed_s += max(0.0, float(dt))
			self._apply_velocity(0.0, 0.0, dt)
			return

		# No target = stop
		if self._target_position is None:
			self._apply_velocity(0.0, 0.0, dt)
			return

		current_pos = self.get_position()
		current_yaw = self.get_yaw()

		delta = self._target_position - current_pos
		delta[2] = 0.0  # Ignore Z
		dist = float(np.linalg.norm(delta[:2]))

		# Arrived?
		if dist < self._arrival_tolerance:
			self._apply_velocity(0.0, 0.0, dt)
			return

		# Compute desired heading
		desired_yaw = math.atan2(delta[1], delta[0])
		yaw_error = self._normalize_angle(desired_yaw - current_yaw)

		# Proportional angular velocity
		angular_vel = np.clip(yaw_error * 2.0, -self._max_angular_speed, self._max_angular_speed)

		# Reduce forward speed if not aligned
		if abs(yaw_error) > self._heading_tolerance:
			linear_vel = 0.0
		else:
			linear_vel = self._target_speed * max(0.0, math.cos(yaw_error))

		# Reduce angular speed when moving faster to prevent tipping
		speed_ratio = min(1.0, abs(linear_vel) / max(self._max_linear_speed, 1e-6))
		angular_limit = self._max_angular_speed * (1.0 - 0.7 * speed_ratio)
		angular_vel = np.clip(angular_vel, -angular_limit, angular_limit)

		self._apply_velocity(linear_vel, angular_vel, dt)

	def _apply_velocity(self, linear: float, angular: float, dt: float) -> None:
		"""Send velocity command to wheels via DifferentialController with slew limiting."""
		if dt > 0.0:
			max_dv = self._max_linear_accel * dt
			max_dw = self._max_angular_accel * dt
			self._current_linear += float(np.clip(linear - self._current_linear, -max_dv, max_dv))
			self._current_angular += float(np.clip(angular - self._current_angular, -max_dw, max_dw))
		else:
			self._current_linear = float(linear)
			self._current_angular = float(angular)
		action = self._diff_controller.forward(np.array([self._current_linear, self._current_angular]))
		self._robot.apply_wheel_actions(action)

	@staticmethod
	def _normalize_angle(angle: float) -> float:
		while angle > math.pi:
			angle -= 2 * math.pi
		while angle < -math.pi:
			angle += 2 * math.pi
		return angle
