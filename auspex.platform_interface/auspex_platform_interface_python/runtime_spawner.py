from __future__ import annotations

import asyncio
import json
import re
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import omni.kit.app
import omni.usd
from pxr import Sdf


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
            ctx = replace(self._scene_spawner.runtime_spawn_context(), runtime=True)
            spawner, config_attr = self._runtime_spawner_entry(canonical_type)
            if self._duplicate_is_idempotent(canonical_type, spawn_config, spawner):
                return
            await self._remove_stale_duplicate_stage_paths(ctx, canonical_type, spawn_config, spawner)
            self._ensure_unique_runtime_name(canonical_type, spawn_config)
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

    async def remove_runtime_entity(self, entity: str) -> None:
        label = str(entity or "").strip()
        if not label:
            raise ValueError("delete request must include a non-empty entity")

        async with self._runtime_spawn_lock:
            await self._scene_spawner.ensure_scene_ready()
            ctx = replace(self._scene_spawner.runtime_spawn_context(), runtime=True)
            for canonical_type in ("drones", "people", "carters", "animals", "objects"):
                spawner, _ = self._runtime_spawner_entry(canonical_type)
                for spawned in list(getattr(spawner, "spawned", []) or []):
                    if not self._matches_spawned_entity(spawned, label):
                        continue
                    await self._remove_spawned_object(ctx, canonical_type, spawner, spawned)
                    await self._wait_for_stage_paths_absent(
                        self._expected_stage_paths(
                            canonical_type,
                            self._stage_label_from_entity_query(canonical_type, label),
                        )
                    )
                    self._save_current_spawned_paths(spawner)
                    if canonical_type == "drones":
                        self._scene_spawner.spawned_drones = self._scene_spawner._drone_spawner.spawned
                    self._scene_spawner.info(f"[RuntimeSpawner] Removed: {label}")
                    return

            if label.startswith("/") and self._remove_stage_prim(ctx, label):
                self._scene_spawner.info(f"[RuntimeSpawner] Removed stage prim: {label}")
                return

        raise ValueError(f"no runtime entity matches {label!r}")

    def has_runtime_entity(self, entity: str) -> bool:
        label = str(entity or "").strip()
        if not label:
            return False
        for canonical_type in ("drones", "people", "carters", "animals", "objects"):
            spawner, _ = self._runtime_spawner_entry(canonical_type)
            for spawned in getattr(spawner, "spawned", []) or []:
                if self._matches_spawned_entity(spawned, label):
                    return True
        if label.startswith("/"):
            stage = omni.usd.get_context().get_stage()
            if stage is not None:
                try:
                    prim = stage.GetPrimAtPath(label)
                    return bool(prim and prim.IsValid())
                except Exception:
                    return False
        return False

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

        ros_namespace_explicit = any(
            key in spawn_config
            for key in ("ros_topic_identifier", "ros_namespace", "entity_namespace")
        )
        cmd_vel_topic_explicit = "cmd_vel_topic" in spawn_config
        public_type = self._public_spawn_type(canonical_type)
        self._resolve_usd_model(public_type, spawn_config)
        self._apply_runtime_defaults(
            canonical_type,
            spawn_config,
            ros_namespace_explicit=ros_namespace_explicit,
            cmd_vel_topic_explicit=cmd_vel_topic_explicit,
        )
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

    def _apply_ros_namespace_default(
        self,
        cfg: dict,
        default_namespace,
        explicit_namespace: bool,
    ) -> str:
        if explicit_namespace:
            namespace_source = (
                cfg.get("ros_topic_identifier")
                or cfg.get("ros_namespace")
                or cfg.get("entity_namespace")
            )
        else:
            namespace_source = default_namespace
        namespace = self._normalize_ros_namespace(namespace_source)
        if not namespace:
            namespace = self._normalize_ros_namespace(default_namespace) or "entity"
        cfg["ros_topic_identifier"] = namespace
        cfg["ros_namespace"] = namespace
        return namespace

    def _ensure_unique_runtime_name(self, canonical_type: str, cfg: dict) -> None:
        key, label = self._stage_identity(canonical_type, cfg)
        if not key or not label:
            return

        if not self._any_stage_path_exists(self._expected_stage_paths(canonical_type, label)):
            return

        if not self._truthy(cfg.get("allow_renaming", False)):
            path_hint = ", ".join(self._expected_stage_paths(canonical_type, label))
            raise ValueError(
                f"{self._public_spawn_type(canonical_type)} stage name {label!r} already exists "
                f"({path_hint}); use a different name/stage_prefix or set allow_renaming=true"
            )

        old_namespace = self._normalize_ros_namespace(
            cfg.get("ros_topic_identifier") or cfg.get("ros_namespace") or label
        )
        default_old_namespace = self._normalize_ros_namespace(label)
        base = str(label).strip() or self._public_spawn_type(canonical_type)
        for idx in range(2, 10000):
            candidate = f"{base}_{idx}"
            if self._any_stage_path_exists(self._expected_stage_paths(canonical_type, candidate)):
                continue
            cfg[key] = candidate
            if old_namespace == default_old_namespace:
                namespace = self._normalize_ros_namespace(candidate)
                cfg["ros_topic_identifier"] = namespace
                cfg["ros_namespace"] = namespace
                if (
                    canonical_type == "carters"
                    and str(cfg.get("cmd_vel_topic", "")) == f"/{default_old_namespace}/cmd_vel"
                ):
                    cfg["cmd_vel_topic"] = f"/{namespace}/cmd_vel"
            self._scene_spawner.info(
                f"[RuntimeSpawner] Renamed duplicate {self._public_spawn_type(canonical_type)} "
                f"{label!r} -> {candidate!r}"
            )
            return

        raise ValueError(f"could not find a free stage name for {label!r}")

    def _duplicate_is_idempotent(self, canonical_type: str, cfg: dict, spawner=None) -> bool:
        key, label = self._stage_identity(canonical_type, cfg)
        if not key or not label:
            return False
        if self._truthy(cfg.get("allow_renaming", False)):
            return False
        paths = self._expected_stage_paths(canonical_type, label)
        if not self._any_stage_path_exists(paths):
            return False
        if spawner is not None and not self._tracked_spawn_exists(spawner, label):
            return False
        path_hint = ", ".join(paths)
        self._scene_spawner.info(
            f"[RuntimeSpawner] Spawn already exists: {self._public_spawn_type(canonical_type)} "
            f"{label!r} ({path_hint}); treating duplicate request as no-op"
        )
        return True

    async def _remove_stale_duplicate_stage_paths(self, ctx, canonical_type: str, cfg: dict, spawner) -> None:
        key, label = self._stage_identity(canonical_type, cfg)
        if not key or not label:
            return
        paths = self._expected_stage_paths(canonical_type, label)
        if not paths or not self._any_stage_path_exists(paths):
            return
        if self._tracked_spawn_exists(spawner, label):
            return

        removed = []
        for path in sorted(paths, key=lambda item: item.count("/"), reverse=True):
            if self._remove_stage_prim(ctx, path):
                removed.append(path)
        if not removed:
            return

        self._scene_spawner.warn(
            f"[RuntimeSpawner] Removed stale untracked {self._public_spawn_type(canonical_type)} "
            f"stage path(s) before respawn: {', '.join(removed)}"
        )
        if not await self._wait_for_stage_paths_absent(paths):
            still_present = [path for path in paths if self._any_stage_path_exists([path])]
            self._scene_spawner.warn(
                f"[RuntimeSpawner] Stale {self._public_spawn_type(canonical_type)} stage path(s) "
                f"still present after removal wait: {', '.join(still_present)}"
            )

    def _tracked_spawn_exists(self, spawner, label: str) -> bool:
        normalized = self._normalize_entity_query(label)
        for spawned in getattr(spawner, "spawned", []) or []:
            for candidate in self._spawned_entity_identifiers(spawned):
                if self._normalize_entity_query(candidate) == normalized:
                    return True
        return False

    def _stage_identity(self, canonical_type: str, cfg: dict) -> tuple[str | None, str | None]:
        if canonical_type == "drones":
            return "name", str(cfg.get("name") or "").strip()
        if canonical_type in {"people", "carters", "animals", "objects"}:
            return "stage_prefix", str(cfg.get("stage_prefix") or "").strip()
        return None, None

    def _expected_stage_paths(self, canonical_type: str, label: str) -> list[str]:
        if canonical_type == "drones":
            return [f"/World/Drones/{label}"]
        if canonical_type == "people":
            return [f"/World/Characters/{label}"]
        if canonical_type == "carters":
            return [f"/World/Carter/{label}", f"/World/Carter/{label}/nova_carter"]
        if canonical_type == "animals":
            return [f"/World/Animals/{label}"]
        if canonical_type == "objects":
            return [f"/World/Objects/{label}"]
        return []

    def _stage_label_from_entity_query(self, canonical_type: str, label: str) -> str:
        text = str(label or "").strip().strip("/")
        parts = [part for part in text.split("/") if part]
        if not parts:
            return text
        if canonical_type == "carters" and parts[-1] == "nova_carter" and len(parts) >= 2:
            return parts[-2]
        return parts[-1]

    async def _wait_for_stage_paths_absent(self, paths: list[str], max_updates: int = 60) -> bool:
        if not paths:
            return True
        for _ in range(max(1, int(max_updates))):
            if not self._any_stage_path_exists(paths):
                return True
            await omni.kit.app.get_app().next_update_async()
        return not self._any_stage_path_exists(paths)

    def _next_free_stage_label(self, canonical_type: str, base: str, start_index: int) -> str:
        for idx in range(max(1, int(start_index)), 10000):
            label = f"{base}_{idx}"
            if not self._any_stage_path_exists(self._expected_stage_paths(canonical_type, label)):
                return label
        raise ValueError(f"could not find a free generated stage name for {base!r}")

    def _any_stage_path_exists(self, paths: list[str]) -> bool:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False
        for path in paths:
            try:
                prim = stage.GetPrimAtPath(path)
                if prim and prim.IsValid():
                    return True
            except Exception:
                continue
        return False

    def _matches_spawned_entity(self, spawned, query: str) -> bool:
        normalized_query = self._normalize_entity_query(query)
        for candidate in self._spawned_entity_identifiers(spawned):
            if self._normalize_entity_query(candidate) == normalized_query:
                return True
        return False

    def _spawned_entity_identifiers(self, spawned) -> set[str]:
        identifiers = set()
        for attr_name in ("_prim_path", "_drone_prim", "_stage_prefix"):
            value = getattr(spawned, attr_name, None)
            if value:
                self._add_path_identifiers(identifiers, str(value))

        for attr_name in ("_drone_name", "ros_topic_identifier"):
            value = getattr(spawned, attr_name, None)
            if value:
                identifiers.add(str(value))

        return identifiers

    def _add_path_identifiers(self, identifiers: set[str], path: str) -> None:
        identifiers.add(path)
        clean = path.strip("/")
        if clean:
            identifiers.add(clean)
        parts = [part for part in clean.split("/") if part]
        if parts:
            identifiers.add(parts[-1])
        if len(parts) >= 2:
            identifiers.add(parts[-2])
        if clean.endswith("/nova_carter") and len(parts) >= 2:
            parent = "/" + "/".join(parts[:-1])
            identifiers.add(parent)
            identifiers.add(parent.strip("/"))

    @staticmethod
    def _normalize_entity_query(value: str) -> str:
        return str(value or "").strip().strip("/").lower()

    async def _remove_spawned_object(self, ctx, canonical_type: str, spawner, spawned) -> None:
        if canonical_type == "drones":
            cleanup = getattr(spawned, "cleanup", None)
            if callable(cleanup):
                result = cleanup()
                if hasattr(result, "__await__"):
                    await result
            else:
                destroy = getattr(spawned, "destroy", None)
                if callable(destroy):
                    destroy()
            spawner.spawned.remove(spawned)
            return

        if canonical_type == "people":
            self._remove_person(ctx, spawned)
            spawner.spawned.remove(spawned)
            return

        if canonical_type == "carters":
            self._remove_carter(ctx, spawned)
            spawner.spawned.remove(spawned)
            return

        cleanup = getattr(spawned, "cleanup", None)
        if callable(cleanup):
            cleanup()
        prim_path = getattr(spawned, "_prim_path", None)
        if prim_path:
            self._remove_stage_prim(ctx, str(prim_path))
        spawner.spawned.remove(spawned)

    def _remove_person(self, ctx, person) -> None:
        try:
            person.stop()
        except Exception:
            pass

        stage_prefix = getattr(person, "_stage_prefix", None)
        if not stage_prefix:
            return

        try:
            for callback in (f"{stage_prefix}/state", f"{stage_prefix}/update"):
                if ctx.world.physics_callback_exists(callback):
                    ctx.world.remove_physics_callback(callback)
            timeline_callback = f"{stage_prefix}/start_stop_sim"
            if ctx.world.timeline_callback_exists(timeline_callback):
                ctx.world.remove_timeline_callback(timeline_callback)
        except Exception:
            pass

        self._remove_stage_prim(ctx, str(stage_prefix))

    def _remove_carter(self, ctx, robot) -> None:
        prim_path = getattr(robot, "_prim_path", None)
        try:
            robot.shutdown()
        except Exception:
            pass
        if prim_path:
            try:
                callback = f"{prim_path}/update"
                if ctx.world.physics_callback_exists(callback):
                    ctx.world.remove_physics_callback(callback)
            except Exception:
                pass

            parent_path = "/".join(str(prim_path).split("/")[:-1])
            remove_path = parent_path if parent_path.startswith("/World/Carter/") else str(prim_path)
            self._remove_stage_prim(ctx, remove_path)

    def _remove_stage_prim(self, ctx, path: str) -> bool:
        try:
            prim = ctx.stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                return False
            ctx.stage.RemovePrim(Sdf.Path(path))
            return True
        except Exception:
            return False

    def _save_current_spawned_paths(self, spawner) -> None:
        paths = []
        for spawned in getattr(spawner, "spawned", []) or []:
            primary = self._primary_spawned_path(spawned)
            if primary:
                paths.append(primary)
        if paths:
            spawner._save_spawned_paths(paths)
        else:
            spawner._clear_spawned_paths()

    @staticmethod
    def _primary_spawned_path(spawned) -> str | None:
        for attr_name in ("_prim_path", "_drone_prim", "_stage_prefix"):
            value = getattr(spawned, attr_name, None)
            if value:
                return str(value)
        return None

    @staticmethod
    def _truthy(value) -> bool:
        if isinstance(value, bool):
            return value
        return str(value or "").strip().lower() in {"1", "true", "yes", "on"}

    @staticmethod
    def _normalize_ros_namespace(value) -> str:
        text = str(value or "").strip().strip("/")
        if not text:
            return ""
        segments = []
        for segment in re.sub(r"/+", "/", text).split("/"):
            safe = re.sub(r"[^0-9A-Za-z_]+", "_", segment).strip("_").lower()
            if not safe:
                continue
            if safe[0].isdigit():
                safe = f"n_{safe}"
            segments.append(safe)
        return "/".join(segments)

    def _apply_runtime_defaults(
        self,
        canonical_type: str,
        cfg: dict,
        *,
        ros_namespace_explicit: bool = False,
        cmd_vel_topic_explicit: bool = False,
    ) -> None:
        scene = self._scene_spawner
        idx = self._next_runtime_index(canonical_type)
        if canonical_type == "drones":
            name = str(cfg.get("name") or self._next_free_stage_label("drones", "Drone", idx))
            cfg["name"] = name
            self._apply_ros_namespace_default(cfg, name, ros_namespace_explicit)
            cfg.setdefault("publish_pose_ros", bool(self._first_config_value("drones", "publish_pose_ros", False)))
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault(
                "camera_defaults",
                self._first_config_value(
                    "drones",
                    "camera_defaults",
                    {"FPS": 30, "Width": 640, "Height": 480, "DepthLayers": 1},
                ),
            )
            if isinstance(cfg.get("camera_defaults"), dict):
                cfg["camera_defaults"].setdefault("DepthLayers", 1)
            cfg.setdefault("sensors", {"publish_mode": "ros", "zmq_base_port": 5555, "cameras": []})
            backend = cfg.get("px4_mavlink_backend") or {}
            if not isinstance(backend, dict):
                raise ValueError("drone px4_mavlink_backend must be an object")
            default_backend = self._first_config_value("drones", "px4_mavlink_backend", {}) or {}
            backend.setdefault("vehicle_id", idx)
            backend.setdefault("px4_autolaunch", True)
            if scene._px4_dir is not None:
                backend.setdefault("px4_dir", str(scene._px4_dir))
            elif isinstance(default_backend, dict) and default_backend.get("px4_dir"):
                backend.setdefault("px4_dir", str(default_backend["px4_dir"]))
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
            if not cfg.get("stage_prefix"):
                cfg["stage_prefix"] = self._next_free_stage_label("people", "Person", idx)
            self._apply_ros_namespace_default(cfg, cfg["stage_prefix"], ros_namespace_explicit)
            cfg.setdefault("character_name", "male_adult_police_04")
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault("loop", True)
            cfg.setdefault("speed", 1.0)
            return

        if canonical_type == "carters":
            if not cfg.get("stage_prefix"):
                cfg["stage_prefix"] = self._next_free_stage_label("carters", "Carter", idx)
            namespace = self._apply_ros_namespace_default(
                cfg, cfg["stage_prefix"], ros_namespace_explicit
            )
            if not ros_namespace_explicit:
                cfg.pop("ros_namespace", None)
            cfg.setdefault("spawn_in_glade", True)
            cfg.setdefault("init_yaw", 0.0)
            cfg.setdefault(
                "usd_path",
                self._first_config_value(
                    "carters",
                    "usd_path",
                    "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
                ),
            )
            cfg.setdefault(
                "control_mode",
                self._first_config_value("carters", "control_mode", "waypoint"),
            )
            cfg.setdefault("loop", False)
            cfg.setdefault("speed", 1.0)
            cfg.setdefault(
                "lidar_far_range_m",
                self._first_config_value("carters", "lidar_far_range_m", 5.0),
            )
            cfg.setdefault(
                "lidar_full_scan",
                self._first_config_value("carters", "lidar_full_scan", True),
            )
            cfg.setdefault(
                "enable_lidars",
                self._first_config_value("carters", "enable_lidars", True),
            )
            cfg.setdefault(
                "enable_cameras",
                self._first_config_value("carters", "enable_cameras", True),
            )
            cfg.setdefault("min_clearance_m", 1.0)
            cfg.setdefault("startup_settle_time_s", 1.0)
            cfg.setdefault(
                "drive_backend",
                self._first_config_value("carters", "drive_backend", "wheels"),
            )
            cfg.setdefault(
                "cmd_vel_timeout_s",
                self._first_config_value("carters", "cmd_vel_timeout_s", 0.5),
            )
            cfg.setdefault(
                "disable_native_cmd_vel",
                self._first_config_value("carters", "disable_native_cmd_vel", True),
            )
            if not cmd_vel_topic_explicit:
                cfg["cmd_vel_topic"] = f"/{namespace}/cmd_vel" if ros_namespace_explicit else "/cmd_vel"
            return

        if canonical_type == "animals":
            if not cfg.get("stage_prefix"):
                cfg["stage_prefix"] = self._next_free_stage_label("animals", "Animal", idx)
            self._apply_ros_namespace_default(cfg, cfg["stage_prefix"], ros_namespace_explicit)
            cfg.setdefault("init_yaw", 0.0)
            cfg.setdefault("scale", 1.0)
            cfg.setdefault("source_up_axis", "Y")
            cfg.setdefault("snap_to_terrain", True)
            cfg.setdefault("z_offset_m", 0.0)
            cfg.setdefault("spawn_in_glade", False)
            cfg.setdefault("publish_pose_ros", False)
            return

        if canonical_type == "objects":
            if not cfg.get("stage_prefix"):
                cfg["stage_prefix"] = self._next_free_stage_label("objects", "Object", idx)
            self._apply_ros_namespace_default(cfg, cfg["stage_prefix"], ros_namespace_explicit)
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
