from __future__ import annotations

import asyncio
import json
from copy import deepcopy
from pathlib import Path


class RuntimeSpawner:
    """Spawn configured entities after the normal scene has been initialized."""

    _SUPPORTED_TYPES = {
        "drone": "drones",
        "person": "people",
        "carter": "carters",
        "animal": "animals",
        "object": "objects",
    }
    _USD_MODEL_ROOT = Path("/home/qnc/Desktop/3dModels")
    _USD_MODEL_REGISTRY = {
        "animal": {
            "elephant": _USD_MODEL_ROOT / "Elephant.usdz",
            "rhino": _USD_MODEL_ROOT / "Rhino.usdz",
            "zebra": _USD_MODEL_ROOT / "Zebra.usdz",
        },
        "object": {
            "axe": _USD_MODEL_ROOT / "axe.usdz",
            "bear_trap": _USD_MODEL_ROOT / "bear_trap.usdz",
        },
    }
    _REQUEST_RESERVED_KEYS = {
        "type",
        "config",
    }

    def __init__(self, scene_spawner) -> None:
        self._scene_spawner = scene_spawner
        self._runtime_spawn_lock = asyncio.Lock()

    def prepare_runtime_spawn_requests(self, raw_request) -> list[tuple[str, dict]]:
        """Parse a world-manager request into validated spawn configs.

        Request payload is JSON. It can be either one object or a list of
        objects. Each object must include "type" and can either put the existing
        per-object config under "config" or put those config fields directly
        beside "type".
        """
        if isinstance(raw_request, str):
            text = raw_request.strip()
            if not text:
                raise ValueError("request data must be a non-empty JSON string")
            try:
                payload = json.loads(text)
            except Exception as exc:
                raise ValueError(f"request data is not valid JSON: {exc}") from exc
        else:
            payload = raw_request

        items = payload if isinstance(payload, list) else [payload]
        if not items:
            raise ValueError("request list is empty")

        requests = []
        for item in items:
            requests.append(self._prepare_runtime_spawn_item(item))
        return requests

    async def spawn_runtime_config(self, spawn_type: str, spawn_config: dict) -> None:
        canonical_type = self._canonical_or_public_spawn_type(spawn_type)
        async with self._runtime_spawn_lock:
            await self._scene_spawner.ensure_scene_ready()
            ctx = self._scene_spawner.runtime_spawn_context()
            spawner, config_attr = self._runtime_spawner_entry(canonical_type)
            original_configs = getattr(spawner, config_attr)
            label = spawn_config.get("name") or spawn_config.get("stage_prefix") or "unnamed"
            self._scene_spawner.info(f"[RuntimeSpawner] Spawn: {canonical_type} {label}")
            try:
                setattr(spawner, config_attr, [spawn_config])
                await spawner.spawn(ctx)
                if canonical_type == "drones":
                    self._scene_spawner.spawned_drones = self._scene_spawner._drone_spawner.spawned
            finally:
                setattr(spawner, config_attr, original_configs)

    def _prepare_runtime_spawn_item(self, item) -> tuple[str, dict]:
        if not isinstance(item, dict):
            raise ValueError(f"spawn request item must be an object, got {type(item).__name__}")

        raw_type = item.get("type")
        canonical_type = self._canonical_spawn_type(raw_type)

        if "config" in item:
            config = item.get("config")
            if config is None:
                config = {}
            if not isinstance(config, dict):
                raise ValueError("'config' must be an object when provided")
            spawn_config = dict(config)
            for key, value in item.items():
                if key not in self._REQUEST_RESERVED_KEYS:
                    spawn_config[key] = value
        else:
            spawn_config = {
                key: value
                for key, value in item.items()
                if key not in self._REQUEST_RESERVED_KEYS
            }

        public_type = self._public_spawn_type(canonical_type)
        self._resolve_usd_model(public_type, spawn_config)
        self._apply_runtime_defaults(canonical_type, spawn_config)
        self._validate_runtime_config(canonical_type, spawn_config)
        return canonical_type, spawn_config

    def _canonical_spawn_type(self, raw_type) -> str:
        if raw_type is None:
            raise ValueError("spawn request must include 'type'")
        key = str(raw_type).strip().lower()
        canonical = self._SUPPORTED_TYPES.get(key)

        if canonical is None:
            supported = ", ".join(sorted(self._SUPPORTED_TYPES))
            raise ValueError(f"unsupported spawn type {raw_type!r}; supported: {supported}")
        return canonical

    def _canonical_or_public_spawn_type(self, raw_type) -> str:
        key = str(raw_type).strip().lower()
        if key in self._SUPPORTED_TYPES.values():
            return key
        return self._canonical_spawn_type(raw_type)

    def _public_spawn_type(self, canonical_type: str) -> str:
        for public_type, mapped_type in self._SUPPORTED_TYPES.items():
            if mapped_type == canonical_type:
                return public_type
        raise ValueError(f"unsupported canonical spawn type {canonical_type!r}")

    def _resolve_usd_model(self, public_type: str, cfg: dict) -> None:
        if cfg.get("usd_path"):
            return

        registry = self._USD_MODEL_REGISTRY.get(public_type)
        if not registry:
            return

        model_name = cfg.get("model") or cfg.get("name")
        if not model_name:
            return

        key = str(model_name).strip().lower()
        usd_path = registry.get(key)
        if usd_path is None:
            available = ", ".join(sorted(registry))
            raise ValueError(
                f"unknown {public_type} model {model_name!r}; available: {available}"
            )
        if not usd_path.exists():
            raise ValueError(f"{public_type} model {model_name!r} not found at {usd_path}")
        cfg["usd_path"] = str(usd_path)

    def _runtime_spawner_entry(self, canonical_type: str):
        scene = self._scene_spawner
        if canonical_type == "drones":
            return scene._drone_spawner, "_drone_configs"
        if canonical_type == "people":
            return scene._people_spawner, "_people_configs"
        if canonical_type == "carters":
            return scene._carter_spawner, "_carter_configs"
        if canonical_type == "animals":
            return scene._animal_spawner, "_animal_configs"
        if canonical_type == "objects":
            return scene._object_spawner, "_object_configs"
        raise ValueError(f"unsupported canonical spawn type {canonical_type!r}")

    def _next_runtime_index(self, canonical_type: str) -> int:
        spawner, _ = self._runtime_spawner_entry(canonical_type)
        return len(getattr(spawner, "spawned", []) or []) + 1

    def _first_config_value(self, canonical_type: str, key: str, default=None):
        _, config_attr = self._runtime_spawner_entry(canonical_type)
        configs = getattr(self._scene_spawner, config_attr, []) or []
        if configs and isinstance(configs[0], dict) and key in configs[0]:
            return deepcopy(configs[0][key])
        return deepcopy(default)

    def _apply_runtime_defaults(self, canonical_type: str, cfg: dict) -> None:
        scene = self._scene_spawner
        idx = self._next_runtime_index(canonical_type)
        if canonical_type == "drones":
            name = str(cfg.get("name") or f"Drone_{idx}")
            cfg["name"] = name
            cfg.setdefault("ros_topic_identifier", name.lower())
            cfg.setdefault("publish_pose_ros", bool(self._first_config_value("drones", "publish_pose_ros", False)))
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault(
                "camera_defaults",
                self._first_config_value("drones", "camera_defaults", {"FPS": 30, "Width": 640, "Height": 480}),
            )
            cfg.setdefault("sensors", {"publish_mode": "ros", "zmq_base_port": 5555, "cameras": []})
            backend = cfg.get("px4_mavlink_backend") or {}
            if not isinstance(backend, dict):
                raise ValueError("drone px4_mavlink_backend must be an object")
            backend.setdefault("vehicle_id", idx)
            backend.setdefault("px4_autolaunch", True)
            if scene._px4_dir is not None:
                backend.setdefault("px4_dir", str(scene._px4_dir))
            backend.setdefault("enable_lockstep", False)
            backend.setdefault("num_rotors", 4)
            backend.setdefault("input_offset", [0.0, 0.0, 0.0, 0.0])
            backend.setdefault("input_scaling", [1000.0, 1000.0, 1000.0, 1000.0])
            backend.setdefault("zero_position_armed", [100.0, 100.0, 100.0, 100.0])
            backend.setdefault("update_rate", float(scene.config.get("physics_hz", 60)))
            cfg["px4_mavlink_backend"] = backend
            return

        if "stage_prefix" not in cfg and cfg.get("name"):
            cfg["stage_prefix"] = str(cfg["name"])

        if canonical_type == "people":
            cfg.setdefault("stage_prefix", f"Person_{idx}")
            cfg.setdefault("character_name", "male_adult_police_04")
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault("loop", True)
            cfg.setdefault("speed", 1.0)
            return

        if canonical_type == "carters":
            cfg.setdefault("stage_prefix", f"Carter_{idx}")
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault("init_yaw", 0.0)
            cfg.setdefault("usd_path", None)
            cfg.setdefault("loop", False)
            cfg.setdefault("speed", 1.0)
            cfg.setdefault("min_clearance_m", 1.0)
            cfg.setdefault("startup_settle_time_s", 1.0)
            return

        if canonical_type == "animals":
            cfg.setdefault("stage_prefix", f"Animal_{idx}")
            cfg.setdefault("init_yaw", 0.0)
            cfg.setdefault("scale", 1.0)
            cfg.setdefault("source_up_axis", "Y")
            cfg.setdefault("snap_to_terrain", True)
            cfg.setdefault("z_offset_m", 0.0)
            cfg.setdefault("spawn_in_glade", False)
            cfg.setdefault("publish_pose_ros", False)
            return

        if canonical_type == "objects":
            cfg.setdefault("stage_prefix", f"Object_{idx}")
            cfg.setdefault("init_yaw", 0.0)
            cfg.setdefault("scale", 1.0)
            cfg.setdefault("source_up_axis", "Y")
            cfg.setdefault("snap_to_terrain", True)
            cfg.setdefault("z_offset_m", 0.0)
            cfg.setdefault("spawn_in_glade", False)
            cfg.setdefault("publish_pose_ros", False)

    def _validate_runtime_config(self, canonical_type: str, cfg: dict) -> None:
        if canonical_type in {"animals", "objects"} and not cfg.get("usd_path"):
            public_type = self._public_spawn_type(canonical_type)
            raise ValueError(
                f"{public_type} runtime spawn requires 'model' or 'usd_path'"
            )
