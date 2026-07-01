"""Camera and lidar enable/disable helpers for Nova Carter."""

from __future__ import annotations

from pxr import Usd

from ...utils.terminal_logger import warn


CARTER_CAMERA_CONTAINERS = {
    "front_hawk",
    "left_hawk",
    "right_hawk",
    "back_hawk",
    "front_owl",
    "left_owl",
    "right_owl",
    "back_owl",
}
CARTER_LIDAR_CONTAINERS = {
    "front_rplidar",
    "rear_rplidar",
    "rplidar",
    "xt_32",
    "pandarxt_32_10hz",
    "pandarxt",
    "pandar",
}
CAMERA_ENABLE_ATTRS = (
    "inputs:enabled",
    "inputs:enable",
    "inputs:execIn",
    "enabled",
)
LIDAR_ENABLE_ATTRS = CAMERA_ENABLE_ATTRS


class CarterSensorControlMixin:
    def _disable_lidars(self, stage, root_prim, *, log_empty: bool = True) -> int:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(root_prim.GetPath())
        except Exception:
            pass

        lidar_prims = [
            prim
            for prim in Usd.PrimRange(root_prim)
            if prim and prim.IsValid() and prim.IsActive() and self._is_lidar_related_prim(prim)
        ]
        changes = self._disable_and_deactivate_prims(
            stage,
            lidar_prims,
            self._disable_lidar_execution,
            "disable Carter lidar prim",
        )
        if changes:
            self._log_sensor_changes("disabled Carter lidars/helpers", changes)
        elif log_empty:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: enable_lidars=false but no lidar prims found")
        return len(changes)

    def _remove_front_camera_prims(self, stage, root_prim, *, log_empty: bool = True) -> int:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(root_prim.GetPath())
        except Exception:
            pass

        front_camera_prims = [
            prim
            for prim in Usd.PrimRange(root_prim)
            if prim and prim.IsValid() and prim.IsActive() and self._is_front_camera_related_prim(prim)
        ]
        changes = self._disable_and_deactivate_prims(
            stage,
            front_camera_prims,
            self._disable_camera_execution,
            "remove Carter front-camera prim",
        )
        if changes:
            self._log_sensor_changes("removed Carter front cameras/helpers", changes)
        elif log_empty:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: remove_front_cameras=true but no front camera prims found")
        return len(changes)

    def _configure_cameras(self, stage, root_prim, enable_cameras: bool, *, log_empty: bool = True) -> int:
        if enable_cameras or stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(root_prim.GetPath())
        except Exception:
            pass

        camera_prims = [
            prim
            for prim in Usd.PrimRange(root_prim)
            if prim and prim.IsValid() and prim.IsActive() and self._is_camera_related_prim(prim)
        ]
        changes = self._disable_and_deactivate_prims(
            stage,
            camera_prims,
            self._disable_camera_execution,
            "disable Carter camera prim",
        )
        if changes:
            self._log_sensor_changes("disabled Carter cameras/helpers", changes)
        elif log_empty:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: enable_cameras=false but no camera prims found")
        return len(changes)

    def _disable_and_deactivate_prims(self, stage, prims, attr_disabler, failure_label: str) -> list[str]:
        attr_changes = []
        for prim in prims:
            attr_changes.extend(attr_disabler(prim))

        disabled = []
        paths = sorted({prim.GetPath() for prim in prims}, key=lambda path: len(str(path).split("/")))
        for path in paths:
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid() or not prim.IsActive():
                continue
            try:
                prim.SetActive(False)
                disabled.append(str(path))
            except Exception as exc:
                warn(f"[CarterRobot] Failed to {failure_label} {path}: {exc}")
        return disabled + attr_changes

    def _log_sensor_changes(self, label: str, changes: list[str]) -> None:
        summary = "; ".join(changes[:12])
        if len(changes) > 12:
            summary += f"; +{len(changes) - 12} more"
        warn(f"[CarterRobot] {self.ros_topic_identifier}: {label}: {summary}")

    def _disable_camera_execution(self, prim) -> list[str]:
        return self._set_bool_attrs_false(prim, CAMERA_ENABLE_ATTRS, "camera")

    def _disable_lidar_execution(self, prim) -> list[str]:
        return self._set_bool_attrs_false(prim, LIDAR_ENABLE_ATTRS, "lidar")

    def _set_bool_attrs_false(self, prim, attr_names: tuple[str, ...], label: str) -> list[str]:
        changes = []
        for attr_name in attr_names:
            attr = prim.GetAttribute(attr_name)
            if not attr or not attr.IsValid():
                continue
            old_value = attr.Get()
            if not isinstance(old_value, bool):
                continue
            try:
                attr.Set(False)
                if old_value is not False:
                    changes.append(f"{prim.GetPath()}:{attr_name} {old_value!r}->False")
            except Exception as exc:
                warn(f"[CarterRobot] Failed to disable Carter {label} attr {attr.GetPath()}: {exc}")
        return changes

    def _is_front_camera_related_prim(self, prim) -> bool:
        path_text = str(prim.GetPath()).lower()
        path_parts = {part for part in path_text.split("/") if part}
        if path_parts.intersection({"front_hawk", "front_owl"}):
            return True
        if not self._is_camera_related_prim(prim):
            return False
        return any(
            token in path_text
            for token in (
                "front_hawk",
                "front_owl",
                "front_camera",
                "frontcamera",
                "/front/",
            )
        )

    def _is_camera_related_prim(self, prim) -> bool:
        path_text = str(prim.GetPath()).lower()
        type_name = str(prim.GetTypeName() or "")
        node_type = str(self._attr_value(prim, "node:type", "") or "").lower()
        sensor_type = str(self._attr_value(prim, "cameraSensorType", "") or "").lower()
        path_parts = {part for part in path_text.split("/") if part}

        if "lidar" in path_text or sensor_type == "lidar" or "rtxlidarhelper" in node_type:
            return False
        if path_parts.intersection(CARTER_CAMERA_CONTAINERS):
            return True
        if type_name == "Camera":
            return True
        if "ros2camerahelper" in node_type or "ros2camerainfohelper" in node_type:
            return True
        return any(
            token in path_text
            for token in (
                "camera_publish",
                "publish_image",
                "camera_info",
                "stereo_camera",
                "left_camera",
                "right_camera",
                "/camera",
                "_camera",
            )
        )

    def _is_lidar_related_prim(self, prim) -> bool:
        path_text = str(prim.GetPath()).lower()
        type_name = str(prim.GetTypeName() or "").lower()
        node_type = str(self._attr_value(prim, "node:type", "") or "").lower()
        sensor_type = str(self._attr_value(prim, "cameraSensorType", "") or "").lower()
        input_sensor_type = str(self._attr_value(prim, "inputs:type", "") or "").lower()
        path_parts = {part for part in path_text.split("/") if part}

        if path_parts.intersection(CARTER_LIDAR_CONTAINERS):
            return True
        if sensor_type == "lidar" or input_sensor_type == "lidar":
            return True
        if "lidar" in path_text or "pandar" in path_text or "pandar" in type_name:
            return True
        if "lidar" in node_type or "rtxlidarhelper" in node_type:
            return True
        if self._rtx_lidar_implementation(prim) or self._legacy_lidar_implementation(prim):
            return True
        return False
