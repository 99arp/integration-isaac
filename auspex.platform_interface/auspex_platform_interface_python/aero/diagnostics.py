from __future__ import annotations

from typing import Callable


def warn_if_camera_port_will_not_match(
    spawn_config: dict,
    platform_id: str,
    warn: Callable[[str], None],
) -> None:
    sensors = spawn_config.get("sensors") or {}
    if not isinstance(sensors, dict):
        return
    try:
        zmq_base_port = int(sensors.get("zmq_base_port", 5555))
    except Exception:
        return
    if zmq_base_port != 5555:
        warn(
            "[WorldManager] AUSPEX-AERO was launched without modifying AERO; "
            f"{platform_id} SIM_IS camera will still listen on ZMQ 5555, "
            f"but the spawned drone uses zmq_base_port={zmq_base_port}"
        )
