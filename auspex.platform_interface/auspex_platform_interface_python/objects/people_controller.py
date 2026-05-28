"""Simple people controller for directing a person to target positions."""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np
import rclpy 
from geometry_msgs.msg import PoseStamped

from std_msgs.msg import Float32MultiArray

from pegasus.simulator.logic.people.person_controller import PersonController

from ..core.tree_avoidance import tree_field
from ..utils.terminal_logger import warn

class SimplePeopleController(PersonController):
	"""Minimal controller that sends a person to target positions."""

	# Throttle ROS spin/pose publishing to this period instead of running it every
	# physics step (was 60 Hz per agent, a measured main-thread cost).
	_ROS_PUBLISH_PERIOD_S: float = 1.0 / 10.0

	def __init__(self, default_speed: float = 1.0, clearance_m: float = 0.5) -> None:
		super().__init__()
		self._person = None
		self._ros_accum: float = 0.0
		self._default_speed = float(default_speed)
		self._clearance_m = float(clearance_m)
		# High-level goals plus a cursor over them; the queue holds the routed
		# low-level waypoints (tree detours + goal) for the current leg.
		self._goals: list[np.ndarray] = []
		self._goal_idx: int = 0
		self._loop_enabled: bool = False
		self._speed: float = self._default_speed
		self._queue: list[tuple[np.ndarray, float]] = []
		


  
    
	def initialize(self, person) -> None:
		self._person = person
		self._node = rclpy.create_node(f"people_controller_{self._person.ros_topic_identifier}")
		self.pose_publisher = self._node.create_publisher(PoseStamped, f"/{self._person.ros_topic_identifier}/pose", 10)
		self.target_subscriber = self._node.create_subscription(Float32MultiArray, f"/{self._person.ros_topic_identifier}/set_target", self.target_callback, 10)
  
	def start(self) -> None:
		return

	def stop(self) -> None:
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
		"""Route the next leg from the current position into the waypoint queue."""
		goal = self._next_goal()
		if goal is None:
			return False
		current = self._person.state.position
		field = tree_field()
		if field is not None and field.count:
			points = field.route(current, goal, clearance=self._clearance_m)
		else:
			points = [[float(goal[0]), float(goal[1]), float(goal[2])]]
		self._queue = [(np.array(p, dtype=float), self._speed) for p in points]
		return bool(self._queue)

	def update(self, dt: float) -> None:
		if self._person is None:
			return
		# Throttle ROS spin + pose publish; movement logic below still runs every step.
		self._ros_accum += dt
		if self._ros_accum >= self._ROS_PUBLISH_PERIOD_S:
			self._ros_accum = 0.0
			rclpy.spin_once(self._node, timeout_sec=0.0)
			msg = PoseStamped()
			msg.header.stamp = self._node.get_clock().now().to_msg()
			msg.header.frame_id = "world"
			msg.pose.position.x = float(self._person.state.position[0])
			msg.pose.position.y = float(self._person.state.position[1])
			msg.pose.position.z = float(self._person.state.position[2])
			msg.pose.orientation.w = 1.0  # no yaw yet
			self.pose_publisher.publish(msg)

		if not self._queue and not self._refill_queue():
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
