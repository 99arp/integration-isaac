from __future__ import annotations

import os
import re
from dataclasses import dataclass


@dataclass(frozen=True)
class AeroLaunchConfig:
    platform_id: str
    vehicle_id: int
    fc_address: str
    log_level: str
    container: str
    fastdds_builtin_transports: str
    ros_domain_id: str
    rmw_implementation: str
    enable_rtsp: bool
    host_log_dir: str
    container_home_root: str
    safe_id: str
    log_path: str
    container_home: str


def merged_aero_config(config: dict | None, spawn_config: dict) -> dict:
    configured = config if isinstance(config, dict) else {}
    per_spawn = spawn_config.get("aero") or {}
    if not isinstance(per_spawn, dict):
        per_spawn = {}
    merged = dict(configured)
    merged.update(per_spawn)
    return merged


def build_launch_config(config: dict | None, spawn_config: dict) -> AeroLaunchConfig:
    aero_config = merged_aero_config(config, spawn_config)
    platform_id = aero_platform_id(spawn_config, aero_config)
    vehicle_id = aero_vehicle_id(spawn_config)
    fc_address = str(
        aero_config.get("flight_controller_address")
        or spawn_config.get("aero_fc_address")
        or f"udpin://127.0.0.1:{14540 + vehicle_id}"
    )
    log_level = str(
        aero_config.get("log_level")
        or spawn_config.get("aero_log_level")
        or "info"
    )
    container = str(aero_config.get("container") or "vas_primum")
    fastdds = str(
        aero_config.get("fastdds_builtin_transports")
        or os.environ.get("FASTDDS_BUILTIN_TRANSPORTS")
        or "UDPv4"
    )
    ros_domain_id = str(
        aero_config.get("ros_domain_id")
        or os.environ.get("ROS_DOMAIN_ID")
        or "0"
    )
    rmw_implementation = str(
        aero_config.get("rmw_implementation")
        or os.environ.get("RMW_IMPLEMENTATION")
        or "rmw_fastrtps_cpp"
    )
    enable_rtsp = truthy(aero_config.get("enable_rtsp", False))
    host_log_dir = str(aero_config.get("host_log_dir") or "/tmp/auspex_aero")
    container_home_root = str(aero_config.get("container_home_root") or "/tmp/world_manager_aero")
    safe_id = aero_key(platform_id)
    log_path = os.path.join(host_log_dir, f"{safe_id}.log")
    container_home = f"{container_home_root}/{safe_id}"

    return AeroLaunchConfig(
        platform_id=platform_id,
        vehicle_id=vehicle_id,
        fc_address=fc_address,
        log_level=log_level,
        container=container,
        fastdds_builtin_transports=fastdds,
        ros_domain_id=ros_domain_id,
        rmw_implementation=rmw_implementation,
        enable_rtsp=enable_rtsp,
        host_log_dir=host_log_dir,
        container_home_root=container_home_root,
        safe_id=safe_id,
        log_path=log_path,
        container_home=container_home,
    )


def aero_platform_id(spawn_config: dict, aero_config: dict) -> str:
    raw = (
        aero_config.get("platform_id")
        or spawn_config.get("aero_platform_id")
        or spawn_config.get("ros_topic_identifier")
        or spawn_config.get("ros_namespace")
        or spawn_config.get("entity_namespace")
        or spawn_config.get("name")
    )
    platform_id = safe_ros_name(raw)
    if not platform_id:
        raise ValueError("drone spawn config does not provide a usable AERO platform id")
    return platform_id


def aero_vehicle_id(spawn_config: dict) -> int:
    backend = spawn_config.get("px4_mavlink_backend") or {}
    if not isinstance(backend, dict):
        raise ValueError("drone px4_mavlink_backend must be an object")
    vehicle_id = int(backend.get("vehicle_id", 1))
    if vehicle_id < 0:
        raise ValueError(f"vehicle_id must be non-negative: {vehicle_id}")
    return vehicle_id


def aliases_for_spawn(spawn_config: dict, platform_id: str) -> set[str]:
    aliases = {platform_id}
    for field in ("name", "ros_topic_identifier", "ros_namespace", "entity_namespace"):
        value = spawn_config.get(field)
        if value:
            aliases.add(str(value))
    name = spawn_config.get("name")
    if name:
        aliases.add(f"/World/Drones/{name}")
    return aliases


def safe_ros_name(value) -> str:
    text = str(value or "").strip().strip("/")
    text = re.sub(r"[^0-9A-Za-z_]+", "_", text)
    text = re.sub(r"_+", "_", text).strip("_")
    if text and text[0].isdigit():
        text = f"n_{text}"
    return text


def aero_key(value) -> str:
    key = re.sub(r"[^0-9A-Za-z_]+", "_", str(value or "").strip().strip("/").lower())
    return re.sub(r"_+", "_", key).strip("_")


def truthy(value) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return False
    if isinstance(value, (int, float)):
        return value != 0
    return str(value).strip().lower() not in {"", "0", "false", "no", "off"}
