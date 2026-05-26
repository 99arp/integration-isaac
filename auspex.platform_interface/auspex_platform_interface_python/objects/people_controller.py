"""Simple people controller for directing a person to target positions."""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np
import rclpy 
from geometry_msgs.msg import PoseStamped

from std_msgs.msg import Float32MultiArray

from pegasus.simulator.logic.people.person_controller import PersonController

from ..utils.terminal_logger import warn

class SimplePeopleController(PersonController):
	"""Minimal controller that sends a person to target positions."""

	# Throttle ROS spin/pose publishing to this period instead of running it every
	# physics step (was 60 Hz per agent, a measured main-thread cost).
	_ROS_PUBLISH_PERIOD_S: float = 1.0 / 10.0

	def __init__(self, default_speed: float = 1.0) -> None:
		super().__init__()
		self._person = None
		self._ros_accum: float = 0.0
		self._default_speed = float(default_speed)
		self._pending_target: Optional[tuple[np.ndarray, float]] = None
		self._queue: list[tuple[np.ndarray, float]] = []
		self._loop_positions: list[np.ndarray] = []
		self._loop_enabled: bool = False
		self._loop_speed: float = self._default_speed
		


  
    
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
		"""Send the person to a single target position immediately."""
		spd = self._default_speed if speed is None else float(speed)
		self._pending_target = (np.array(position, dtype=float), spd)

	def enqueue_targets(
		self,
		positions: Iterable[Sequence[float]],
		speed: Optional[float] = None,
	) -> None:
		"""Queue multiple target positions to visit in order."""
		spd = self._default_speed if speed is None else float(speed)
		for pos in positions:
			self._queue.append((np.array(pos, dtype=float), spd))

	def set_targets(
		self,
		positions: Iterable[Sequence[float]],
		*,
		loop: bool = False,
		speed: Optional[float] = None,
	) -> None:
		"""Set a new list of targets; optionally loop them forever."""
		self.clear_targets()
		spd = self._default_speed if speed is None else float(speed)
		self._loop_positions = [np.array(pos, dtype=float) for pos in positions]
		self._loop_enabled = bool(loop)
		self._loop_speed = spd
		for pos in self._loop_positions:
			self._queue.append((pos, spd))

	def clear_targets(self) -> None:
		"""Clear any pending or queued targets."""
		self._pending_target = None
		self._queue.clear()
		self._loop_positions = []
		self._loop_enabled = False
		self._loop_speed = self._default_speed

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
  
		if self._pending_target is not None:
			target, speed = self._pending_target
			self._person.update_target_position(target.tolist(), walk_speed=speed)
			self._pending_target = None
			return

		if not self._queue:
			if self._loop_enabled and self._loop_positions:
				for pos in self._loop_positions:
					self._queue.append((pos, self._loop_speed))
			else:
				return

		if not self._queue:
			return

		current = self._person.state.position
		target, speed = self._queue[0]
		if np.linalg.norm(target - current) < 0.15:
			self._queue.pop(0)
			if not self._queue:
				if self._loop_enabled and self._loop_positions:
					for pos in self._loop_positions:
						self._queue.append((pos, self._loop_speed))
					if not self._queue:
						return
				else:
					return
			target, speed = self._queue[0]

		self._person.update_target_position(target.tolist(), walk_speed=speed)

	def update_state(self, state) -> None:
		return

	def target_callback(self, msg: Float32MultiArray) -> None:
		if len(msg.data) < 3:
			warn(f"Received invalid target message with {len(msg.data)} elements")
			return
		warn(f"Received new target for person {self._person.ros_topic_identifier}: {msg.data[0:3]}")
		position = msg.data[0:3]
		# External ROS targets should override the scripted patrol queue immediately.
		self.clear_targets()
		self.enqueue_targets([position])
