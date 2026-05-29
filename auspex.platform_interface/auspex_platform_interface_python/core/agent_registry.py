"""Shared live positions of mobile ground agents, for mutual avoidance.

The dynamic analogue of :class:`TreeField`: a single process-wide registry that
every carter/person controller writes its own XY + body radius into each tick.
When routing a leg, a controller treats *all other* agents as moving obstacle
discs (alongside the static trees) via :func:`route_avoiding`, and re-routes
periodically because those discs move. Naive both-avoid: each agent plans around
the others, so no agent ever plans a path straight through another.
"""

from __future__ import annotations

import threading
from typing import Sequence

import numpy as np

from .tree_avoidance import route_around, tree_field


class AgentRegistry:
    """Thread-safe map of agent name -> (x, y, body_radius) in stage-local metres."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._agents: dict[str, tuple[float, float, float]] = {}

    def update_agent(self, name: str, x: float, y: float, radius: float) -> None:
        with self._lock:
            self._agents[name] = (float(x), float(y), float(radius))

    def remove_agent(self, name: str) -> None:
        with self._lock:
            self._agents.pop(name, None)

    def clear(self) -> None:
        with self._lock:
            self._agents.clear()

    def others(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(centers Nx2, radii N)`` for every agent except ``name``."""
        with self._lock:
            items = [value for key, value in self._agents.items() if key != name]
        if not items:
            return np.zeros((0, 2), dtype=float), np.zeros((0,), dtype=float)
        arr = np.asarray(items, dtype=float)
        return arr[:, :2], arr[:, 2]


_REGISTRY = AgentRegistry()


def agent_registry() -> AgentRegistry:
    return _REGISTRY


def update_agent(name: str, x: float, y: float, radius: float) -> None:
    _REGISTRY.update_agent(name, x, y, radius)


def remove_agent(name: str) -> None:
    _REGISTRY.remove_agent(name)


def clear_agent_registry() -> None:
    _REGISTRY.clear()


def route_avoiding(
    name: str,
    start: Sequence[float],
    goal: Sequence[float],
    *,
    clearance: float,
    margin: float = 0.1,
) -> list[list[float]]:
    """Route ``start``->``goal`` around both the trees and the other live agents.

    ``clearance`` (the routing agent's own half-width + buffer) is added to every
    disc radius by :func:`route_around`, so an obstacle disc of body radius ``r``
    is cleared by ``r + clearance`` — the sum of both bodies plus buffer.
    """
    centers_list: list[np.ndarray] = []
    radii_list: list[np.ndarray] = []

    field = tree_field()
    if field is not None and field.count:
        centers_list.append(field.centers)
        radii_list.append(field.radii)

    other_centers, other_radii = _REGISTRY.others(name)
    if len(other_centers):
        centers_list.append(other_centers)
        radii_list.append(other_radii)

    gz = float(goal[2]) if len(goal) > 2 else 0.0
    if not centers_list:
        return [[float(goal[0]), float(goal[1]), gz]]

    centers = np.vstack(centers_list)
    radii = np.concatenate(radii_list)
    return route_around(start, goal, centers, radii, clearance=clearance, margin=margin)
