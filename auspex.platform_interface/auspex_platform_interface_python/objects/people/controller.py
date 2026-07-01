"""Simple people controller for directing a person to target positions."""

from __future__ import annotations

import re
from typing import Iterable, Optional, Sequence

import numpy as np
import rclpy 
from geometry_msgs.msg import PoseStamped

from std_msgs.msg import Float32MultiArray

from pegasus.simulator.logic.people.person_controller import PersonController

from ...core.agent_registry import remove_agent, route_avoiding, update_agent
from ...utils.terminal_logger import warn

class SimplePeopleController(PersonController):
	"""Minimal controller that sends a person to target positions."""

	# Throttle ROS spin/pose publishing to this period instead of running it every
	# physics step (was 60 Hz per agent, a measured main-thread cost).
	_ROS_PUBLISH_PERIOD_S: float = 1.0 / 10.0
	# Re-route the current leg this often so detours track agents that have moved.
	_REROUTE_PERIOD_S: float = 0.5

	def __init__(
		self,
		default_speed: float = 1.0,
		clearance_m: float = 0.5,
		agent_radius_m: float = 0.35,
	) -> None:
		super().__init__()
		self._person = None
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
		


  
    
	def initialize(self, person) -> None:
		self._person = person
		self._agent_name = self._person.ros_topic_identifier
		node_suffix = re.sub(r"[^0-9A-Za-z_]", "_", self._person.ros_topic_identifier)
		self._node = rclpy.create_node(f"people_controller_{node_suffix}")
		pose_topic = getattr(self._person, "pose_topic", f"/{self._person.ros_topic_identifier}/pose")
		set_target_topic = getattr(self._person, "set_target_topic", f"/{self._person.ros_topic_identifier}/set_target")
		self.pose_publisher = self._node.create_publisher(PoseStamped, pose_topic, 10)
		self.target_subscriber = self._node.create_subscription(Float32MultiArray, set_target_topic, self.target_callback, 10)
		warn(
			f"[SimplePeopleController] {self._person.ros_topic_identifier}: "
			f"publishing {pose_topic}, "
			f"subscribing {set_target_topic}"
		)

	def start(self) -> None:
		return

	def stop(self) -> None:
		if self._agent_name:
			remove_agent(self._agent_name)
		return

	def set_target(self, position: Sequence[float], speed: Optional[float] = None) -> None:
		"""Send the person to a single goal (routed around trees)."""
		self.set_targets([position], loop=False, speed=speed)

	def enqueue_targets(
		self,
		positions: Iterable[Sequence[float]],
		speed: Optional[float] = None,
	) -> None:
		"""Append goals to visit in order (each leg routed around trees)."""
		if speed is not None:
			self._speed = float(speed)
		for pos in positions:
			self._goals.append(np.array(pos, dtype=float))

	def set_targets(
		self,
		positions: Iterable[Sequence[float]],
		*,
		loop: bool = False,
		speed: Optional[float] = None,
	) -> None:
		"""Set a new list of goals; optionally loop them forever."""
		self.clear_targets()
		self._speed = self._default_speed if speed is None else float(speed)
		self._goals = [np.array(pos, dtype=float) for pos in positions]
		self._loop_enabled = bool(loop)
		self._goal_idx = 0

	def clear_targets(self) -> None:
		"""Clear all goals and the routed queue."""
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
		current = self._person.state.position
		points = route_avoiding(
			self._agent_name, current, self._active_goal, clearance=self._clearance_m
		)
		self._queue = [(np.array(p, dtype=float), self._speed) for p in points]
		self._reroute_accum = 0.0
		return bool(self._queue)

	def update(self, dt: float) -> None:
		if self._person is None:
			return
		# Throttle ROS spin + pose publish; movement logic below still runs every step.
		self._ros_accum += dt
		if self._ros_accum >= self._ROS_PUBLISH_PERIOD_S:
			self._ros_accum = 0.0
			rclpy.spin_once(self._node, timeout_sec=0.0)
			pos = self._person.state.position
			# Publish our live position so other agents route around us.
			update_agent(self._agent_name, float(pos[0]), float(pos[1]), self._agent_radius_m)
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

		current = self._person.state.position
		target, speed = self._queue[0]
		if np.linalg.norm(target - current) < 0.15:
			self._queue.pop(0)
			if not self._queue and not self._refill_queue():
				return
			target, speed = self._queue[0]

		self._person.update_target_position(target.tolist(), walk_speed=speed)

	def update_state(self, state) -> None:
		return

	def target_callback(self, msg: Float32MultiArray) -> None:
		data = list(msg.data)
		if len(data) < 3:
			warn(f"Received invalid target message with {len(data)} elements")
			return
		# Accept one or more XYZ points: a single goal or a pre-planned path.
		count = len(data) // 3
		points = [data[i * 3 : i * 3 + 3] for i in range(count)]
		warn(f"Received {count} target point(s) for person {self._person.ros_topic_identifier}")
		# External ROS targets override the scripted patrol; each leg still routes.
		self.set_targets(points, loop=False)
