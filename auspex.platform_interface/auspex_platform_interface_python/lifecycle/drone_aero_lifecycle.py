from __future__ import annotations

from typing import Callable

import omni.kit.app

from ..aero import DroneAeroManager


class DroneAeroLifecycle:
    """Owns AUSPEX-AERO process lifecycle for spawned drones."""

    def __init__(
        self,
        config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._warn = warn
        self._manager = DroneAeroManager(config, warn, info)
        self._update_sub = None

    def start(self) -> None:
        try:
            update_stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_sub = update_stream.create_subscription_to_pop(
                self._on_update,
                name="AuspexSpawnerAeroLifecycle",
            )
        except Exception as exc:
            self._warn(f"[Spawner] Failed to start AERO retry tick: {exc}")
            self._update_sub = None

    def shutdown(self) -> None:
        if self._update_sub is not None:
            try:
                self._update_sub.unsubscribe()
            except Exception:
                pass
            self._update_sub = None
        self._manager.shutdown()

    def launch_for_drones(self, drone_configs) -> None:
        for drone_config in drone_configs or []:
            if not isinstance(drone_config, dict):
                self._warn(
                    "[Spawner] AERO launch skipped for invalid drone config: "
                    f"{type(drone_config).__name__}"
                )
                continue
            try:
                self._manager.launch_for_drone(drone_config)
            except Exception as exc:
                name = (
                    drone_config.get("aero_platform_id")
                    or drone_config.get("ros_topic_identifier")
                    or drone_config.get("name")
                    or "unknown"
                )
                self._warn(f"[Spawner] AERO launch failed for {name}: {exc}")

    def stop_for_entity(self, entity: str) -> None:
        self._manager.stop_for_entity(entity)

    def _on_update(self, _event) -> None:
        try:
            self._manager.tick()
        except Exception as exc:
            self._warn(f"[Spawner] AERO retry tick failed: {exc}")
