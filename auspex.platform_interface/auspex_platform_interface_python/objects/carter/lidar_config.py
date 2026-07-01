"""RTX/Omniverse lidar profile and range configuration for Nova Carter."""

from __future__ import annotations

import json
import re
from copy import deepcopy
from pathlib import Path
from typing import Optional

import carb
from pxr import Sdf

from ...utils.terminal_logger import warn


OMNI_LIDAR_CORE_API = "OmniSensorGenericLidarCoreAPI"
RTX_LIDAR_PLUGIN_NAME = "omni.sensors.nv.lidar.lidar_core.plugin"
LIDAR_MODEL_CONFIG_ATTRS = ("sensorModelConfig", "rtxsensor:modelConfig")
LIDAR_FAR_RANGE_ATTRS = (
    "omni:sensor:Core:farRangeM",
    "farRangeM",
    "inputs:farRangeM",
)
LIDAR_PROFILE_SETTING = "/app/sensors/nv/lidar/profileBaseFolder"


class CarterLidarConfigMixin:
    def _lidar_model_config_name(self, prim) -> Optional[str]:
        for attr_name in LIDAR_MODEL_CONFIG_ATTRS:
            value = self._attr_value(prim, attr_name)
            if value:
                return str(value)
        return None

    def _set_lidar_model_config_name(self, prim, config_name: str) -> None:
        changed = False
        for attr_name in LIDAR_MODEL_CONFIG_ATTRS:
            attr = prim.GetAttribute(attr_name)
            if attr and attr.IsValid():
                attr.Set(config_name)
                changed = True
        if not changed:
            prim.CreateAttribute("sensorModelConfig", Sdf.ValueTypeNames.String, False).Set(config_name)
            prim.CreateAttribute("rtxsensor:modelConfig", Sdf.ValueTypeNames.Token, False).Set(config_name)

    def _write_lidar_range_profile(self, config_name: str, far_range_m: float) -> tuple[Optional[str], str]:
        source_path = self._find_lidar_profile(config_name)
        if source_path is None:
            warn(f"[CarterRobot] Lidar profile {config_name!r} not found; falling back to authored attrs")
            return None, "source profile missing"
        try:
            source_profile = json.loads(source_path.read_text(encoding="utf-8"))
        except Exception as exc:
            warn(f"[CarterRobot] Failed to read lidar profile {source_path}: {exc}")
            return None, "source profile unreadable"

        ranged = deepcopy(source_profile)
        changed, summary = self._set_lidar_profile_far_range(ranged, far_range_m)
        if not changed:
            return None, summary

        profile_dir = self._generated_lidar_profile_dir()
        profile_dir.mkdir(parents=True, exist_ok=True)
        ranged_name = self._range_lidar_profile_name(config_name, far_range_m)
        out_path = profile_dir / f"{ranged_name}.json"
        out_path.write_text(json.dumps(ranged, indent=2) + "\n", encoding="utf-8")
        self._register_lidar_profile_folder(profile_dir)
        return ranged_name, summary

    def _set_lidar_profile_far_range(self, profile_data: dict, far_range_m: float) -> tuple[bool, str]:
        body = profile_data.get("profile", profile_data)
        if not isinstance(body, dict):
            return False, "profile body is not an object"

        far_range_m = self._positive_float(far_range_m, 5.0)
        old_far_range = body.get("farRangeM")
        body["farRangeM"] = far_range_m
        range_changes = 0
        ranges = body.get("ranges")
        if isinstance(ranges, list):
            for range_cfg in ranges:
                if not isinstance(range_cfg, dict) or "max" not in range_cfg:
                    continue
                old_max = self._float_or_none(range_cfg.get("max"))
                new_max = far_range_m if old_max is None else min(old_max, far_range_m)
                if old_max is None or abs(old_max - new_max) > 1e-6:
                    range_cfg["max"] = new_max
                    range_changes += 1

        summary = f"farRangeM {self._format_number(old_far_range)}->{self._format_number(far_range_m)}"
        if range_changes:
            summary += f", capped {range_changes} per-emitter range max value(s)"
        return True, summary

    def _find_lidar_profile(self, config_name: str) -> Optional[Path]:
        expected = f"{config_name}.json"
        for folder in self._lidar_profile_search_dirs():
            path = folder / expected
            if path.exists():
                return path
        for folder in self._lidar_profile_search_dirs():
            try:
                for path in folder.glob("*.json"):
                    if path.stem == config_name:
                        return path
            except Exception:
                continue
        return None

    def _lidar_profile_search_dirs(self) -> list[Path]:
        dirs = []
        settings = carb.settings.get_settings()
        try:
            configured = settings.get(LIDAR_PROFILE_SETTING) or []
        except Exception:
            configured = []
        if isinstance(configured, str):
            configured = [configured]
        for item in configured:
            path = Path(str(item))
            if path.exists():
                dirs.append(path)

        for parent in Path(__file__).resolve().parents:
            rtx_root = parent / "exts" / "isaacsim.sensors.rtx" / "data" / "lidar_configs"
            if rtx_root.exists():
                dirs.extend([p for p in rtx_root.rglob("*") if p.is_dir()])
            common_root = parent / "extscache"
            if common_root.exists():
                dirs.extend([p for p in common_root.glob("omni.sensors.nv.common*/data/lidar") if p.is_dir()])

        dirs.append(self._generated_lidar_profile_dir())
        unique = []
        seen = set()
        for path in dirs:
            key = str(path)
            if key not in seen:
                unique.append(path)
                seen.add(key)
        return unique

    def _generated_lidar_profile_dir(self) -> Path:
        return Path(__file__).resolve().parents[3] / "cache" / "lidar_profiles"

    def _register_lidar_profile_folder(self, folder: Path) -> None:
        settings = carb.settings.get_settings()
        folder_text = str(folder)
        try:
            current = settings.get(LIDAR_PROFILE_SETTING) or []
        except Exception:
            current = []
        if isinstance(current, str):
            current = [current]
        current = [str(item) for item in current]
        if folder_text not in current:
            settings.set(LIDAR_PROFILE_SETTING, current + [folder_text])

    def _range_lidar_profile_name(self, config_name: str, far_range_m: float) -> str:
        safe_config = re.sub(r"[^A-Za-z0-9_]+", "_", str(config_name)).strip("_") or "lidar"
        range_text = f"{self._positive_float(far_range_m, 5.0):.3f}".rstrip("0").rstrip(".").replace(".", "p")
        return f"Auspex_{safe_config}_far_{range_text}m"

    def _rtx_lidar_implementation(self, prim) -> Optional[str]:
        if prim.GetTypeName() == "OmniLidar":
            return "OmniverseLidar(OmniLidar)"
        plugin_name = self._attr_value(prim, "sensorModelPluginName")
        if str(plugin_name or "") == RTX_LIDAR_PLUGIN_NAME:
            return "RTX/OmniverseLidar(sensorModelPluginName)"
        camera_sensor_type = self._attr_value(prim, "cameraSensorType")
        if str(camera_sensor_type or "") == "lidar" and self._lidar_model_config_name(prim):
            return "RTX/OmniverseLidar(cameraSensorType)"
        path_or_type = f"{prim.GetPath()} {prim.GetTypeName()}".lower()
        if self._lidar_model_config_name(prim) and "lidar" in path_or_type:
            return "RTX/OmniverseLidar(modelConfig)"
        try:
            if prim.HasAPI(OMNI_LIDAR_CORE_API):
                return "OmniverseLidar(CoreAPI)"
        except Exception:
            pass
        return None

    def _legacy_lidar_implementation(self, prim) -> Optional[str]:
        node_type = str(self._attr_value(prim, "node:type", "") or "")
        if "range_sensor" in node_type or "IsaacReadLidarBeams" in node_type:
            return "legacy_range_sensor_graph"
        type_name = str(prim.GetTypeName() or "")
        path_text = str(prim.GetPath()).lower()
        if "lidar" not in path_text and "lidar" not in type_name.lower():
            return None
        legacy_attrs = (
            "minRange",
            "maxRange",
            "horizontalFov",
            "horizontalResolution",
            "verticalFov",
            "verticalResolution",
            "rotationRate",
            "drawLines",
        )
        if any(prim.HasAttribute(attr_name) for attr_name in legacy_attrs):
            return "legacy_physx_or_range_lidar"
        return None

    def _set_authored_lidar_far_range(self, prim, far_range_m: float) -> Optional[str]:
        updates = []
        for attr_name in LIDAR_FAR_RANGE_ATTRS:
            attr = prim.GetAttribute(attr_name)
            if not attr or not attr.IsValid():
                continue
            old_value = attr.Get()
            try:
                attr.Set(float(far_range_m))
            except Exception as exc:
                warn(f"[CarterRobot] Failed to set {attr.GetPath()} to farRangeM={far_range_m:.2f}: {exc}")
                continue
            updates.append(f"{attr_name} {self._format_number(old_value)}->{self._format_number(far_range_m)}")
        return ", ".join(updates) if updates else None

    def _configure_lidar_helper_publish_mode(self, prim, full_scan: bool) -> Optional[str]:
        sensor_type = str(self._attr_value(prim, "inputs:type", "") or "").strip()
        topic = str(self._attr_value(prim, "inputs:topicName", "") or "").lower()
        path_text = str(prim.GetPath()).lower()
        looks_like_point_cloud = sensor_type == "point_cloud" or any(
            token in f"{topic} {path_text}"
            for token in ("point_cloud", "pointcloud", "points", "pcl")
        )
        if not looks_like_point_cloud:
            return None

        attr = prim.GetAttribute("inputs:fullScan")
        old_value = attr.Get() if attr and attr.IsValid() else None
        if not attr or not attr.IsValid():
            attr = prim.CreateAttribute("inputs:fullScan", Sdf.ValueTypeNames.Bool, False)
        try:
            attr.Set(bool(full_scan))
        except Exception as exc:
            warn(f"[CarterRobot] Failed to set {attr.GetPath()} fullScan={bool(full_scan)}: {exc}")
            return None
        if old_value == bool(full_scan):
            return None
        return f"{prim.GetPath()}:fullScan {old_value}->{bool(full_scan)}"
