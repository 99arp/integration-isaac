"""Simple controller to move Carter through target waypoints."""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np
import rclpy 
from geometry_msgs.msg import PoseStamped

from std_msgs.msg import Float32MultiArray
from ..core.agent_registry import route_avoiding, update_agent
from ..utils.terminal_logger import warn


class SimpleCarterController:
	"""Minimal waypoint controller for a Carter-like robot."""

	# Throttle ROS spin/pose publishing to this period instead of running it every
	# physics step (was 60 Hz per agent, a measured main-thread cost).
	_ROS_PUBLISH_PERIOD_S: float = 1.0 / 10.0
	# Re-route the current leg this often so detours track agents that have moved.
	_REROUTE_PERIOD_S: float = 0.5

	def __init__(
		self,
		default_speed: float = 1.0,
		clearance_m: float = 0.7,
		agent_radius_m: float = 0.5,
	) -> None:
		self._robot = None
		self._ros_accum: float = 0.0
		self._reroute_accum: float = 0.0
		self._default_speed = float(default_speed)
		self._clearance_m = float(clearance_m)
		self._agent_radius_m = float(agent_radius_m)
		self._agent_name: str = ""
		# High-level goals plus a cursor over them; the queue holds the routed
		# low-level waypoints (tree/agent detours + goal) for the current leg.
		self._goals: list[np.ndarray] = []
		self._goal_idx: int = 0
		self._active_goal: Optional[np.ndarray] = None
		self._loop_enabled: bool = False
		self._speed: float = self._default_speed
		self._queue: list[tuple[np.ndarray, float]] = []

	def initialize(self, robot) -> None:
		self._robot = robot
		self._agent_name = self._robot.ros_topic_identifier
		self._node = rclpy.create_node(f"carter_controller_{self._robot.ros_topic_identifier}")
		self.pose_publisher = self._node.create_publisher(PoseStamped, f"/{self._robot.ros_topic_identifier}/pose", 10)
		self.target_subscriber = self._node.create_subscription(Float32MultiArray, f"/{self._robot.ros_topic_identifier}/set_target", self.target_callback, 10)
		warn(
			f"[SimpleCarterController] {self._robot.ros_topic_identifier}: "
			f"publishing /{self._robot.ros_topic_identifier}/pose, "
			f"subscribing /{self._robot.ros_topic_identifier}/set_target"
		)

	def set_target(self, position: Sequence[float], speed: Optional[float] = None) -> None:
		"""Send the robot to a single goal (routed around trees)."""
		self.set_targets([position], loop=False, speed=speed)

	def set_targets(
		self,
		positions: Iterable[Sequence[float]],
		*,
		loop: bool = False,
		speed: Optional[float] = None,
	) -> None:
		self.clear_targets()
		self._speed = self._default_speed if speed is None else float(speed)
		self._goals = [np.array(pos, dtype=float) for pos in positions]
		self._loop_enabled = bool(loop)
		self._goal_idx = 0

	def enqueue_targets(
		self,
		positions: Iterable[Sequence[float]],
		speed: Optional[float] = None,
	) -> None:
		if speed is not None:
			self._speed = float(speed)
		for pos in positions:
			self._goals.append(np.array(pos, dtype=float))

	def clear_targets(self) -> None:
		self._queue.clear()
		self._goals = []
		self._goal_idx = 0
		self._active_goal = None
		self._reroute_accum = 0.0
		self._loop_enabled = False
		self._speed = self._default_speed

	def _next_goal(self) -> Optional[np.ndarray]:
		if self._goal_idx >= len(self._goals):
			if self._loop_enabled and self._goals:
				self._goal_idx = 0
			else:
				return None
		goal = self._goals[self._goal_idx]
		self._goal_idx += 1
		return goal

	def _refill_queue(self) -> bool:
		"""Advance to the next high-level goal and route the leg to it."""
		goal = self._next_goal()
		if goal is None:
			self._active_goal = None
			return False
		self._active_goal = goal
		return self._route_active()

	def _route_active(self) -> bool:
		"""(Re)route the current active goal around trees and other agents."""
		if self._active_goal is None:
			return False
		current = self._robot.get_position()
		points = route_avoiding(
			self._agent_name, current, self._active_goal, clearance=self._clearance_m
		)
		self._queue = [(np.array(p, dtype=float), self._speed) for p in points]
		self._reroute_accum = 0.0
		return bool(self._queue)

	def update(self, dt: float) -> None:
		if self._robot is None:
			return
		# Throttle ROS spin + pose publish; waypoint logic below still runs every step.
		self._ros_accum += dt
		if self._ros_accum >= self._ROS_PUBLISH_PERIOD_S:
			self._ros_accum = 0.0
			rclpy.spin_once(self._node, timeout_sec=0.0)
			pos = self._robot.get_position()   # returns np.array([x,y,z])
			# Publish our live position so other agents route around us.
			update_agent(self._agent_name, float(pos[0]), float(pos[1]), self._agent_radius_m)
			yaw = self._robot.get_yaw()
			msg = PoseStamped()
			msg.header.stamp = self._node.get_clock().now().to_msg()
			msg.header.frame_id = "world"
			msg.pose.position.x = float(pos[0])
			msg.pose.position.y = float(pos[1])
			msg.pose.position.z = float(pos[2])
			msg.pose.orientation.w = 1.0  # no yaw yet
			self.pose_publisher.publish(msg)

		if not self._queue and not self._refill_queue():
			return

		# Re-route the active leg periodically so detours follow agents that moved.
		self._reroute_accum += dt
		if self._reroute_accum >= self._REROUTE_PERIOD_S:
			self._route_active()
			if not self._queue:
				return

		current = self._robot.get_position()
		target, speed = self._queue[0]
		if np.linalg.norm(target - current) < 0.2:
			self._queue.pop(0)
			if not self._queue and not self._refill_queue():
				return
			target, speed = self._queue[0]

		self._robot.set_target_position(target.tolist(), speed=speed)

	def target_callback(self, msg: Float32MultiArray) -> None:
		data = list(msg.data)
		if len(data) < 3:
			warn(f"Received invalid target message with {len(data)} elements")
			return
		# Accept one or more XYZ points: a single goal or a pre-planned path.
		count = len(data) // 3
		points = [data[i * 3 : i * 3 + 3] for i in range(count)]
		warn(f"Received {count} target point(s) for carter {self._robot.ros_topic_identifier}")
		# External ROS targets override the scripted patrol; each leg still routes.
		self.set_targets(points, loop=False)
