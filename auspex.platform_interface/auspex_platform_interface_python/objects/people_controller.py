"""Simple people controller for directing a person to target positions."""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np

from pegasus.simulator.logic.people.person_controller import PersonController


class SimplePeopleController(PersonController):
	"""Minimal controller that sends a person to target positions."""

	def __init__(self, default_speed: float = 1.0) -> None:
		super().__init__()
		self._person = None
		self._default_speed = float(default_speed)
		self._pending_target: Optional[tuple[np.ndarray, float]] = None
		self._queue: list[tuple[np.ndarray, float]] = []
		self._loop_positions: list[np.ndarray] = []
		self._loop_enabled: bool = False
		self._loop_speed: float = self._default_speed

	def initialize(self, person) -> None:
		self._person = person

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
