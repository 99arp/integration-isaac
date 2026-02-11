"""Drone controller – coordinates accessories attached to a drone.

Currently manages a single :class:`DroneLight` and wires it to the
:class:`AuspexPX4Backend` so that MAVLink ``DO_SET_SERVO`` commands
control the spotlight.
"""

from __future__ import annotations

import carb
from .drone_light import DroneLight


class DroneController:
    """Thin coordinator that owns drone accessories (light, …)."""

    def __init__(self, light: DroneLight | None = None) -> None:
        self._light = light

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self, stage, backend=None) -> None:
        """Create USD prims and wire callbacks.

        Parameters
        ----------
        stage : Usd.Stage
            The active USD stage (drone prim must already exist).
        backend : AuspexPX4Backend | None
            If supplied the light callback is registered automatically.
        """
        if self._light is not None:
            self._light.create(stage)
            if backend is not None and hasattr(backend, "set_light_callback"):
                backend.set_light_callback(self._light.set)
                carb.log_info("[DroneController] Light wired to PX4 backend")

    def destroy(self) -> None:
        if self._light is not None:
            self._light.destroy()
            self._light = None

    # ------------------------------------------------------------------
    # Convenience accessors
    # ------------------------------------------------------------------

    @property
    def light(self) -> DroneLight | None:
        return self._light
