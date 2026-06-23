"""ROS2-enabled Nova Carter wrapper using WheeledRobot + DifferentialController."""

from __future__ import annotations

import json
import math
import re
import time
from copy import deepcopy
from pathlib import Path
from typing import Optional, Sequence

import numpy as np
from scipy.spatial.transform import Rotation

from ..utils.terminal_logger import info, warn
import carb
import omni.client
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom
from isaacsim.storage.native import get_assets_root_path
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.robot.wheeled_robots.controllers import DifferentialController
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.prims import define_prim

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

try:
    import rclpy
    from geometry_msgs.msg import Twist
except Exception:  # pragma: no cover - depends on ROS runtime
    rclpy = None
    Twist = None


DEFAULT_CARTER_USD = "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd"
DEFAULT_CARTER_FALLBACK_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1"
    f"{DEFAULT_CARTER_USD}"
)

# Nova Carter wheel parameters (meters)
NOVA_CARTER_WHEEL_RADIUS = 0.125
NOVA_CARTER_WHEEL_BASE = 0.413
NOVA_CARTER_WHEEL_DOF_NAMES = ["joint_wheel_left", "joint_wheel_right"]
DRIVE_BACKEND_CMD_VEL = "cmd_vel"
DRIVE_BACKEND_WHEELS = "wheels"
OMNI_LIDAR_CORE_API = "OmniSensorGenericLidarCoreAPI"
RTX_LIDAR_PLUGIN_NAME = "omni.sensors.nv.lidar.lidar_core.plugin"
LIDAR_MODEL_CONFIG_ATTRS = ("sensorModelConfig", "rtxsensor:modelConfig")
LIDAR_FAR_RANGE_ATTRS = (
    "omni:sensor:Core:farRangeM",
    "farRangeM",
    "inputs:farRangeM",
)
LIDAR_PROFILE_SETTING = "/app/sensors/nv/lidar/profileBaseFolder"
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


class CarterRobot:
    """Nova Carter with go-to waypoint support via DifferentialController."""

    def __init__(
        self,
        stage_prefix: str,
        *,
        init_pos: Sequence[float] = (0.0, 0.0, 0.0),
        init_yaw: float = 0.0,
        usd_path: Optional[str] = None,
        controller=None,
        max_linear_speed: float = 1.0,
        max_angular_speed: float = 2.0,
        max_linear_accel: float = 1.5,
        max_angular_accel: float = 3.0,
        arrival_tolerance: float = 0.2,
        heading_tolerance: float = 0.1,
        startup_settle_time_s: float = 1.0,
        enable_local_control: bool = True,
        drive_backend: str = DRIVE_BACKEND_WHEELS,
        cmd_vel_topic: str = "/cmd_vel",
        cmd_vel_direct_control: bool = False,
        cmd_vel_timeout_s: float = 0.5,
        disable_native_cmd_vel: bool = True,
        ros_namespace: Optional[str] = None,
        ros_topic_identifier: Optional[str] = None,
        lidar_far_range_m: float = 5.0,
        lidar_full_scan: bool = True,
        enable_lidars: bool = True,
        enable_cameras: bool = True,
    ) -> None:
        self._world = PegasusInterface().world

        prefix = stage_prefix or "Carter"
        # Keep the existing stage path stable while composing the ROS2-enabled asset.
        self._prim_path = f"/World/Carter/{prefix}/nova_carter"
        self.ros_topic_identifier = self._normalize_ros_namespace(
            ros_topic_identifier or ros_namespace or prefix.split("/")[-1]
        )
        self._cmd_vel_topic = str(cmd_vel_topic or "/cmd_vel")
        self._cmd_vel_node = None
        self._cmd_vel_publisher = None
        self._cmd_vel_subscription = None
        self._cmd_vel_direct_control = bool(cmd_vel_direct_control)
        self._cmd_vel_timeout_s = max(0.0, float(cmd_vel_timeout_s))
        self._cmd_vel_disable_native = bool(disable_native_cmd_vel)
        self._last_cmd_vel = np.array([0.0, 0.0], dtype=float)
        self._last_cmd_vel_monotonic: Optional[float] = None

        resolved_usd = self._select_usd_path(usd_path)
        warn(f"[CarterRobot] Spawning at {self._prim_path} using {resolved_usd}")

        # Manually load the USD reference first
        stage = omni.usd.get_context().get_stage()
        root_prim = define_prim(self._prim_path, "Xform")
        root_prim.GetReferences().AddReference(resolved_usd)
        if ros_namespace:
            self._configure_ros_namespace(stage, root_prim, ros_namespace)
        if not self._cmd_vel_direct_control:
            self._configure_native_cmd_vel_topic(stage, root_prim, self._cmd_vel_topic)
        self._lidar_far_range_m = self._positive_float(lidar_far_range_m, 5.0)
        self._lidar_full_scan = bool(lidar_full_scan)
        self._enable_lidars = bool(enable_lidars)
        self._enable_cameras = bool(enable_cameras)
        self._camera_disable_callback_name = None
        self._camera_disable_passes_remaining = 0
        self._lidar_disable_callback_name = None
        self._lidar_disable_passes_remaining = 0
        self._configure_cameras(stage, root_prim, self._enable_cameras)
        if self._enable_lidars:
            self._configure_lidar(stage, root_prim, self._lidar_far_range_m, self._lidar_full_scan)
        else:
            self._disable_lidars(stage, root_prim)
        # vs = root_prim.GetVariantSets()

        # def set_variant(name: str, value: str):
        #     if not vs.HasVariantSet(name):
        #         warn(f"[CarterRobot] Variant set '{name}' not found on {self._prim_path}")
        #         return
        #     vset = vs.GetVariantSet(name)
        #     options = vset.GetVariantNames()
        #     if value not in options:
        #         warn(f"[CarterRobot] Variant '{name}={value}' not in {options} (keeping {vset.GetVariantSelection()})")
        #         return
        #     vset.SetVariantSelection(value)
        #     warn(f"[CarterRobot] Set variant {name}={value}")

        # set_variant("Sensors", "None")            # <-- big one
        # set_variant("Configuration", "Full_Merged")  # fastest “full robot”
        # set_variant("Physics", "Physics_Base")    # fine
        # Set initial position and orientation on the container
        xformable = UsdGeom.Xformable(root_prim)
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(Gf.Vec3d(float(init_pos[0]), float(init_pos[1]), float(init_pos[2])))
        orientation = Rotation.from_euler("z", float(init_yaw), degrees=False).as_quat()
        # USD expects [w, x, y, z]
        xformable.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Quatd(float(orientation[3]), float(orientation[0]), float(orientation[1]), float(orientation[2])),
        )

        # Now wrap the existing articulation with WheeledRobot (create_robot=False)
        self._robot = WheeledRobot(
            prim_path=self._prim_path,
            name=prefix,
            wheel_dof_names=NOVA_CARTER_WHEEL_DOF_NAMES,
            create_robot=False,  # Already loaded above
        )

        self._enable_local_control = bool(enable_local_control)
        self._drive_backend = str(drive_backend or DRIVE_BACKEND_WHEELS).strip().lower()
        if self._drive_backend not in {DRIVE_BACKEND_CMD_VEL, DRIVE_BACKEND_WHEELS}:
            warn(
                f"[CarterRobot] Unknown drive_backend={drive_backend!r}; "
                f"falling back to {DRIVE_BACKEND_WHEELS}"
            )
            self._drive_backend = DRIVE_BACKEND_WHEELS
        if self._cmd_vel_direct_control:
            self._drive_backend = DRIVE_BACKEND_WHEELS
        if self._enable_local_control and self._drive_backend == DRIVE_BACKEND_CMD_VEL and (rclpy is None or Twist is None):
            warn("[CarterRobot] ROS Twist publisher unavailable; falling back to direct wheel control")
            self._drive_backend = DRIVE_BACKEND_WHEELS

            # DifferentialController for velocity commands
        self._diff_controller = (
            DifferentialController(
                name=f"{prefix}_diff_ctrl",
                wheel_radius=NOVA_CARTER_WHEEL_RADIUS,
                wheel_base=NOVA_CARTER_WHEEL_BASE,
                max_linear_speed=max_linear_speed,
                max_angular_speed=max_angular_speed,
            )
            if (self._enable_local_control or self._cmd_vel_direct_control) and self._drive_backend == DRIVE_BACKEND_WHEELS
            else None
        )
        node_suffix = re.sub(r"[^0-9A-Za-z_]", "_", self.ros_topic_identifier)
        if self._cmd_vel_direct_control:
            if rclpy is None or Twist is None:
                warn(
                    f"[CarterRobot] {self.ros_topic_identifier}: rclpy/Twist unavailable; "
                    "cannot subscribe to cmd_vel for direct wheel control"
                )
                self._cmd_vel_direct_control = False
            else:
                try:
                    self._cmd_vel_node = rclpy.create_node(f"carter_cmd_vel_direct_{node_suffix}")
                    self._cmd_vel_subscription = self._cmd_vel_node.create_subscription(
                        Twist,
                        self._cmd_vel_topic,
                        self._on_cmd_vel,
                        10,
                    )
                    if self._cmd_vel_disable_native:
                        self._disable_native_cmd_vel_drive(stage, root_prim)
                    warn(
                        f"[CarterRobot] {self.ros_topic_identifier}: direct wheel control subscribes "
                        f"{self._cmd_vel_topic} (geometry_msgs/Twist); native Carter cmd_vel graph disabled="
                        f"{self._cmd_vel_disable_native}"
                    )
                except Exception as exc:
                    warn(f"[CarterRobot] {self.ros_topic_identifier}: failed to subscribe to {self._cmd_vel_topic}: {exc}")
                    self._cmd_vel_direct_control = False
                    self._cmd_vel_node = None
                    self._cmd_vel_subscription = None
                    if self._drive_backend == DRIVE_BACKEND_CMD_VEL:
                        self._configure_native_cmd_vel_topic(stage, root_prim, self._cmd_vel_topic)

        if (
            not self._cmd_vel_direct_control
            and self._enable_local_control
            and self._drive_backend == DRIVE_BACKEND_CMD_VEL
        ):
            self._cmd_vel_node = rclpy.create_node(f"carter_cmd_vel_{node_suffix}")
            self._cmd_vel_publisher = self._cmd_vel_node.create_publisher(Twist, self._cmd_vel_topic, 10)
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: waypoint drive uses "
                f"{self._cmd_vel_topic} (geometry_msgs/Twist)"
            )

        self._target_position: Optional[np.ndarray] = None
        self._target_speed = 0.0
        self._max_linear_speed = float(max_linear_speed)
        self._max_angular_speed = float(max_angular_speed)
        self._max_linear_accel = float(max_linear_accel)
        self._max_angular_accel = float(max_angular_accel)
        self._arrival_tolerance = float(arrival_tolerance)
        self._heading_tolerance = float(heading_tolerance)
        self._startup_settle_time_s = max(0.0, float(startup_settle_time_s))
        self._startup_settle_elapsed_s = 0.0
        self._initialized = False
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._drive_log_accum = 0.0
        self._drive_log_period_s = 1.0
        # External waypoint controller (e.g., SimpleCarterController)
        self._waypoint_controller = controller
        if self._waypoint_controller:
            self._waypoint_controller.initialize(self)

        if not self._enable_cameras:
            self._camera_disable_passes_remaining = 30
            self._camera_disable_callback_name = self._prim_path + "/disable_cameras"
            try:
                self._world.add_physics_callback(self._camera_disable_callback_name, self._camera_disable_step)
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter camera disable callback: {exc}")

        if not self._enable_lidars:
            self._lidar_disable_passes_remaining = 30
            self._lidar_disable_callback_name = self._prim_path + "/disable_lidars"
            try:
                self._world.add_physics_callback(self._lidar_disable_callback_name, self._lidar_disable_step)
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter lidar disable callback: {exc}")

        if self._enable_local_control:
            self._world.add_physics_callback(self._prim_path + "/update", self._physics_step)
        else:
            try:
                carb.settings.get_settings().set_bool(
                    "/exts/isaacsim.ros2.bridge/publish_without_verification",
                    True,
                )
            except Exception:
                pass
            warn(
                "[CarterRobot] Native ROS2 Carter control enabled; "
                "not registering Auspex waypoint/wheel controller. "
                "Use /cmd_vel and /chassis/odom from the Carter USD graph."
            )

    def _resolve_usd_path(self, usd_path: Optional[str]) -> str:
        if usd_path and (
            usd_path.startswith("omniverse://")
            or usd_path.startswith("http://")
            or usd_path.startswith("https://")
            or (usd_path.startswith("/") and not usd_path.startswith("/Isaac/"))
        ):
            return usd_path
        assets_root = get_assets_root_path()
        if not assets_root:
            return usd_path or DEFAULT_CARTER_FALLBACK_URL
        root = assets_root.rstrip("/")
        rel = (usd_path or DEFAULT_CARTER_USD).lstrip("/")
        return f"{root}/{rel}"

    def _exists(self, path: str) -> bool:
        result, _ = omni.client.stat(path)
        return result == omni.client.Result.OK

    def _select_usd_path(self, usd_path: Optional[str]) -> str:
        if usd_path:
            return self._resolve_usd_path(usd_path)

        return self._resolve_usd_path(None)

    def _configure_ros_namespace(self, stage, root_prim, namespace: str) -> None:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return
        try:
            stage.Load(Sdf.Path(self._prim_path))
        except Exception:
            pass

        namespace = self._normalize_ros_namespace(namespace)
        if not namespace:
            return

        namespace_changes = []
        topic_changes = []
        for prim in Usd.PrimRange(root_prim):
            ns_attr = prim.GetAttribute("inputs:nodeNamespace")
            if ns_attr and ns_attr.IsValid():
                old_namespace = ns_attr.Get()
                try:
                    ns_attr.Set(namespace)
                    if old_namespace != namespace:
                        namespace_changes.append(f"{prim.GetPath()}:nodeNamespace {old_namespace!r}->{namespace!r}")
                except Exception as exc:
                    warn(f"[CarterRobot] Failed to set {ns_attr.GetPath()} namespace={namespace!r}: {exc}")

            topic_attr = prim.GetAttribute("inputs:topicName")
            if topic_attr and topic_attr.IsValid():
                old_topic = topic_attr.Get()
                new_topic = self._namespace_topic_name(old_topic, namespace)
                if new_topic != old_topic:
                    try:
                        topic_attr.Set(new_topic)
                        topic_changes.append(f"{prim.GetPath()}:topicName {old_topic!r}->{new_topic!r}")
                    except Exception as exc:
                        warn(f"[CarterRobot] Failed to set {topic_attr.GetPath()} topicName={new_topic!r}: {exc}")

        if namespace_changes or topic_changes:
            summary = "; ".join((namespace_changes + topic_changes)[:12])
            total = len(namespace_changes) + len(topic_changes)
            if total > 12:
                summary += f"; +{total - 12} more"
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: configured Carter ROS namespace "
                f"{namespace!r}: {summary}"
            )

    def _configure_native_cmd_vel_topic(self, stage, root_prim, cmd_vel_topic: str) -> None:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return
        topic = str(cmd_vel_topic or "").strip()
        if not topic:
            return
        if not topic.startswith("/"):
            topic = "/" + topic.strip("/")

        changes = []
        for prim in Usd.PrimRange(root_prim):
            topic_attr = prim.GetAttribute("inputs:topicName")
            if not topic_attr or not topic_attr.IsValid():
                continue
            old_topic = topic_attr.Get()
            if str(old_topic or "").strip().strip("/") != "cmd_vel":
                continue
            try:
                topic_attr.Set(topic)
                ns_attr = prim.GetAttribute("inputs:nodeNamespace")
                if ns_attr and ns_attr.IsValid():
                    ns_attr.Set("")
                changes.append(f"{prim.GetPath()}:topicName {old_topic!r}->{topic!r}")
            except Exception as exc:
                warn(f"[CarterRobot] Failed to set native cmd_vel topic {topic!r}: {exc}")

        if changes:
            summary = "; ".join(changes[:6])
            if len(changes) > 6:
                summary += f"; +{len(changes) - 6} more"
            warn(f"[CarterRobot] {self.ros_topic_identifier}: configured native cmd_vel topic: {summary}")

    def _disable_native_cmd_vel_drive(self, stage, root_prim, *, log_no_changes: bool = True) -> int:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(Sdf.Path(self._prim_path))
        except Exception:
            pass

        disabled_topic = f"/_auspex_disabled/{self.ros_topic_identifier.replace('/', '_')}/cmd_vel"
        changes = []
        for prim in Usd.PrimRange(root_prim):
            topic_attr = prim.GetAttribute("inputs:topicName")
            if not topic_attr or not topic_attr.IsValid():
                continue
            old_topic = topic_attr.Get()
            base_topic = str(old_topic or "").strip().strip("/")
            if not base_topic.endswith("cmd_vel"):
                continue
            try:
                topic_attr.Set(disabled_topic)
                if old_topic != disabled_topic:
                    changes.append(f"{prim.GetPath()}:topicName {old_topic!r}->{disabled_topic!r}")
            except Exception as exc:
                warn(f"[CarterRobot] Failed to disable native cmd_vel attr {topic_attr.GetPath()}: {exc}")

        if changes:
            summary = "; ".join(changes[:8])
            if len(changes) > 8:
                summary += f"; +{len(changes) - 8} more"
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: disabled native Carter cmd_vel graph: "
                f"{summary}"
            )
        elif log_no_changes:
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: no native Carter cmd_vel graph topic attrs found to disable"
            )
        return len(changes)

    def _configure_lidar(self, stage, root_prim, far_range_m: float, full_scan: bool) -> None:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return
        try:
            stage.Load(Sdf.Path(self._prim_path))
        except Exception:
            pass

        far_range_m = self._positive_float(far_range_m, 5.0)
        profile_changes = []
        attr_changes = []
        rtx_lidars = []
        legacy_lidars = []
        helper_changes = []
        helper_count = 0
        for prim in Usd.PrimRange(root_prim):
            node_type = self._attr_value(prim, "node:type")
            if str(node_type).endswith(".ROS2RtxLidarHelper"):
                helper_count += 1
                helper_summary = self._configure_lidar_helper_publish_mode(prim, full_scan)
                if helper_summary:
                    helper_changes.append(helper_summary)

            implementation = self._rtx_lidar_implementation(prim)
            if implementation:
                rtx_lidars.append(f"{prim.GetPath()}={implementation}")
            else:
                legacy_implementation = self._legacy_lidar_implementation(prim)
                if legacy_implementation:
                    legacy_lidars.append(f"{prim.GetPath()}={legacy_implementation}")
                continue

            config_name = self._lidar_model_config_name(prim)
            if config_name:
                ranged_name, summary = self._write_lidar_range_profile(config_name, far_range_m)
                if ranged_name:
                    self._set_lidar_model_config_name(prim, ranged_name)
                    profile_changes.append(
                        f"{prim.GetPath()}:{implementation}:{config_name}->{ranged_name} ({summary})"
                    )
                    continue

            summary = self._set_authored_lidar_far_range(prim, far_range_m)
            if summary:
                attr_changes.append(f"{prim.GetPath()}:{implementation}:{summary}")

        detected = "; ".join(rtx_lidars[:6])
        if len(rtx_lidars) > 6:
            detected += f"; +{len(rtx_lidars) - 6} more"
        legacy = "; ".join(legacy_lidars[:6])
        if len(legacy_lidars) > 6:
            legacy += f"; +{len(legacy_lidars) - 6} more"

        if profile_changes:
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: lidar_far_range_m={far_range_m:.2f} "
                f"wrote RTX/Omniverse lidar profile(s), ros2_lidar_helpers={helper_count}: "
                + "; ".join(profile_changes)
            )
        elif attr_changes:
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: lidar_far_range_m={far_range_m:.2f} "
                f"set authored RTX/Omniverse lidar far range attr(s), "
                f"ros2_lidar_helpers={helper_count}: "
                + "; ".join(attr_changes)
            )
        else:
            detail = f"rtx_lidars=[{detected or 'none'}]"
            if legacy_lidars:
                detail += f", ignored_legacy_lidars=[{legacy}]"
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: lidar_far_range_m={far_range_m:.2f} "
                f"found no writable Carter RTX/Omniverse lidar profile/modelConfig or farRangeM attr; "
                f"ros2_lidar_helpers={helper_count}, {detail}"
            )

        if helper_changes:
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: lidar_full_scan={bool(full_scan)} "
                f"configured RTX point-cloud helper(s): "
                + "; ".join(helper_changes)
            )

    def _disable_lidars(self, stage, root_prim, *, log_empty: bool = True) -> int:
        if stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(Sdf.Path(self._prim_path))
        except Exception:
            pass

        lidar_prims = []
        for prim in Usd.PrimRange(root_prim):
            if prim and prim.IsValid() and prim.IsActive() and self._is_lidar_related_prim(prim):
                lidar_prims.append(prim)

        attr_changes = []
        for prim in lidar_prims:
            attr_changes.extend(self._disable_lidar_execution(prim))

        disabled = []
        paths = sorted({prim.GetPath() for prim in lidar_prims}, key=lambda path: len(str(path).split("/")))
        for path in paths:
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid() or not prim.IsActive():
                continue
            try:
                prim.SetActive(False)
                disabled.append(str(path))
            except Exception as exc:
                warn(f"[CarterRobot] Failed to disable Carter lidar prim {path}: {exc}")

        changes = disabled + attr_changes
        if changes:
            summary = "; ".join(changes[:12])
            if len(changes) > 12:
                summary += f"; +{len(changes) - 12} more"
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: disabled Carter lidars/helpers: "
                f"{summary}"
            )
        elif log_empty:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: enable_lidars=false but no lidar prims found")
        return len(changes)

    def _configure_cameras(self, stage, root_prim, enable_cameras: bool, *, log_empty: bool = True) -> int:
        if enable_cameras or stage is None or root_prim is None or not root_prim.IsValid():
            return 0
        try:
            stage.Load(Sdf.Path(self._prim_path))
        except Exception:
            pass

        camera_prims = []
        for prim in Usd.PrimRange(root_prim):
            if prim and prim.IsValid() and prim.IsActive() and self._is_camera_related_prim(prim):
                camera_prims.append(prim)

        attr_changes = []
        for prim in camera_prims:
            attr_changes.extend(self._disable_camera_execution(prim))

        disabled = []
        paths = sorted({prim.GetPath() for prim in camera_prims}, key=lambda path: len(str(path).split("/")))
        for path in paths:
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid() or not prim.IsActive():
                continue
            try:
                prim.SetActive(False)
                disabled.append(str(path))
            except Exception as exc:
                warn(f"[CarterRobot] Failed to disable Carter camera prim {path}: {exc}")

        changes = disabled + attr_changes
        if changes:
            summary = "; ".join(changes[:12])
            if len(changes) > 12:
                summary += f"; +{len(changes) - 12} more"
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: disabled Carter cameras/helpers: "
                f"{summary}"
            )
        elif log_empty:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: enable_cameras=false but no camera prims found")
        return len(changes)

    def _camera_disable_step(self, dt: float) -> None:
        if self._enable_cameras:
            self._remove_camera_disable_callback()
            return
        if self._camera_disable_passes_remaining <= 0:
            self._remove_camera_disable_callback()
            return

        self._camera_disable_passes_remaining -= 1
        stage = omni.usd.get_context().get_stage()
        root_prim = stage.GetPrimAtPath(self._prim_path) if stage else None
        changed = self._configure_cameras(stage, root_prim, False, log_empty=False)
        if changed == 0 and self._camera_disable_passes_remaining <= 0:
            self._remove_camera_disable_callback()

    def _remove_camera_disable_callback(self) -> None:
        if not self._camera_disable_callback_name:
            return
        try:
            self._world.remove_physics_callback(self._camera_disable_callback_name)
        except Exception:
            pass
        self._camera_disable_callback_name = None

    def _lidar_disable_step(self, dt: float) -> None:
        if self._enable_lidars:
            self._remove_lidar_disable_callback()
            return
        if self._lidar_disable_passes_remaining <= 0:
            self._remove_lidar_disable_callback()
            return

        self._lidar_disable_passes_remaining -= 1
        stage = omni.usd.get_context().get_stage()
        root_prim = stage.GetPrimAtPath(self._prim_path) if stage else None
        changed = self._disable_lidars(stage, root_prim, log_empty=False)
        if changed == 0 and self._lidar_disable_passes_remaining <= 0:
            self._remove_lidar_disable_callback()

    def _remove_lidar_disable_callback(self) -> None:
        if not self._lidar_disable_callback_name:
            return
        try:
            self._world.remove_physics_callback(self._lidar_disable_callback_name)
        except Exception:
            pass
        self._lidar_disable_callback_name = None

    def _disable_camera_execution(self, prim) -> list[str]:
        changes = []
        for attr_name in CAMERA_ENABLE_ATTRS:
            attr = prim.GetAttribute(attr_name)
            if not attr or not attr.IsValid():
                continue
            old_value = attr.Get()
            if isinstance(old_value, bool):
                try:
                    attr.Set(False)
                    if old_value is not False:
                        changes.append(f"{prim.GetPath()}:{attr_name} {old_value!r}->False")
                except Exception as exc:
                    warn(f"[CarterRobot] Failed to disable Carter camera attr {attr.GetPath()}: {exc}")
        return changes

    def _disable_lidar_execution(self, prim) -> list[str]:
        changes = []
        for attr_name in LIDAR_ENABLE_ATTRS:
            attr = prim.GetAttribute(attr_name)
            if not attr or not attr.IsValid():
                continue
            old_value = attr.Get()
            if isinstance(old_value, bool):
                try:
                    attr.Set(False)
                    if old_value is not False:
                        changes.append(f"{prim.GetPath()}:{attr_name} {old_value!r}->False")
                except Exception as exc:
                    warn(f"[CarterRobot] Failed to disable Carter lidar attr {attr.GetPath()}: {exc}")
        return changes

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
        return Path(__file__).resolve().parents[2] / "cache" / "lidar_profiles"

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

    @classmethod
    def _namespace_topic_name(cls, topic_name, namespace: str):
        if topic_name is None:
            return topic_name
        text = str(topic_name).strip()
        if not text or not text.startswith("/"):
            return topic_name
        namespace = cls._normalize_ros_namespace(namespace)
        if not namespace:
            return topic_name
        base_topic = text.strip("/")
        if not base_topic or base_topic == namespace or base_topic.startswith(f"{namespace}/"):
            return f"/{base_topic}" if base_topic else topic_name
        return f"/{namespace}/{base_topic}"

    @staticmethod
    def _normalize_ros_namespace(value: Optional[str]) -> str:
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

    @staticmethod
    def _attr_value(prim, attr_name: str, default=None):
        attr = prim.GetAttribute(attr_name)
        if not attr or not attr.IsValid():
            return default
        value = attr.Get()
        return default if value is None else value

    @staticmethod
    def _float_or_none(value) -> Optional[float]:
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            return None
        return parsed if math.isfinite(parsed) else None

    @staticmethod
    def _positive_float(value, default: float = 1.0) -> float:
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            parsed = float(default)
        if not math.isfinite(parsed) or parsed <= 0.0:
            parsed = float(default)
        return max(0.001, parsed)

    @staticmethod
    def _format_number(value) -> str:
        if value is None:
            return "missing"
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            return str(value)
        if not math.isfinite(parsed):
            return str(value)
        return f"{parsed:.3f}".rstrip("0").rstrip(".")

    def get_position(self) -> np.ndarray:
        """Get current world position [x, y, z]."""
        pos, _ = self._robot.get_world_pose()
        return np.array(pos, dtype=float)

    def get_yaw(self) -> float:
        """Get current heading in radians."""
        _, quat_wxyz = self._robot.get_world_pose()
        # Convert [w, x, y, z] to scipy [x, y, z, w]
        quat_xyzw = [quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]]
        rot = Rotation.from_quat(quat_xyzw)
        return rot.as_euler("zyx")[0]

    def set_target_position(self, position: Sequence[float], speed: float = 1.0) -> None:
        """Set a target position to navigate to."""
        self._target_position = np.array(position, dtype=float)
        self._target_speed = min(float(speed), self._max_linear_speed)

    def clear_target_position(self, *, stop: bool = True) -> None:
        """Clear waypoint ownership of the drivetrain.

        For cmd_vel mode this publishes one zero Twist only when we were actively
        commanding motion, then stays quiet so manual cmd_vel can drive the robot.
        """
        was_active = self._target_position is not None or abs(self._current_linear) > 1e-4 or abs(self._current_angular) > 1e-4
        self._target_position = None
        self._target_speed = 0.0
        if stop and was_active:
            self._apply_velocity(0.0, 0.0, 0.0)

    def shutdown(self) -> None:
        self.clear_target_position(stop=True)
        self._remove_camera_disable_callback()
        self._remove_lidar_disable_callback()
        if self._cmd_vel_node is not None:
            try:
                self._cmd_vel_node.destroy_node()
            except Exception:
                pass
            self._cmd_vel_node = None
            self._cmd_vel_publisher = None
            self._cmd_vel_subscription = None

    def _on_cmd_vel(self, msg) -> None:
        self._last_cmd_vel = np.array([float(msg.linear.x), float(msg.angular.z)], dtype=float)
        self._last_cmd_vel_monotonic = time.monotonic()

    def _spin_cmd_vel_subscription(self) -> None:
        if not self._cmd_vel_direct_control or self._cmd_vel_node is None or rclpy is None:
            return
        try:
            rclpy.spin_once(self._cmd_vel_node, timeout_sec=0.0)
        except Exception as exc:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: cmd_vel spin failed: {exc}")
            self._cmd_vel_direct_control = False

    def _direct_cmd_vel_command(self) -> tuple[float, float, Optional[float]]:
        if self._last_cmd_vel_monotonic is None:
            return 0.0, 0.0, None
        age = time.monotonic() - self._last_cmd_vel_monotonic
        if self._cmd_vel_timeout_s > 0.0 and age > self._cmd_vel_timeout_s:
            return 0.0, 0.0, age
        return float(self._last_cmd_vel[0]), float(self._last_cmd_vel[1]), age

    def _physics_step(self, dt: float) -> None:
        """Called each physics step to drive toward target."""
        if not self._enable_local_control and not self._cmd_vel_direct_control:
            return
        #pass
        #Initialize robot articulation on first step
        if not self._initialized:
            self._robot.initialize()
            self._robot.post_reset()
            self._initialized = True
            return

        if self._cmd_vel_direct_control:
            self._spin_cmd_vel_subscription()
            if self._startup_settle_elapsed_s < self._startup_settle_time_s:
                self._startup_settle_elapsed_s += max(0.0, float(dt))
                applied = self._apply_velocity(0.0, 0.0, dt)
                self._log_cmd_vel_direct(0.0, 0.0, None, applied, dt, settling=True)
                return
            linear, angular, age = self._direct_cmd_vel_command()
            applied = self._apply_velocity(linear, angular, dt)
            self._log_cmd_vel_direct(linear, angular, age, applied, dt, settling=False)
            return

        if not self._enable_local_control:
            return

        # Let external waypoint controller update target
        if self._waypoint_controller:
            self._waypoint_controller.update(dt)

        # Give the articulation a short window to settle on the terrain before
        # applying any drive command. Carter_1 often has an immediate target while
        # Carter_2 stays idle, which made them diverge right after spawn.
        if self._startup_settle_elapsed_s < self._startup_settle_time_s:
            self._startup_settle_elapsed_s += max(0.0, float(dt))
            if self._target_position is not None:
                self._apply_velocity(0.0, 0.0, dt)
            return

        # No target = stop
        if self._target_position is None:
            if self._drive_backend == DRIVE_BACKEND_WHEELS:
                self._apply_velocity(0.0, 0.0, dt)
            return

        current_pos = self.get_position()
        current_yaw = self.get_yaw()

        delta = self._target_position - current_pos
        delta[2] = 0.0  # Ignore Z
        dist = float(np.linalg.norm(delta[:2]))

        # Arrived?
        if dist < self._arrival_tolerance:
            self.clear_target_position(stop=True)
            return

        # Compute desired heading
        desired_yaw = math.atan2(delta[1], delta[0])
        yaw_error = self._normalize_angle(desired_yaw - current_yaw)

        # Proportional angular velocity
        angular_vel = np.clip(yaw_error * 2.0, -self._max_angular_speed, self._max_angular_speed)

        # Reduce forward speed if not aligned
        if abs(yaw_error) > self._heading_tolerance:
            linear_vel = 0.0
        else:
            linear_vel = self._target_speed * max(0.0, math.cos(yaw_error))

        # Reduce angular speed when moving faster to prevent tipping
        speed_ratio = min(1.0, abs(linear_vel) / max(self._max_linear_speed, 1e-6))
        angular_limit = self._max_angular_speed * (1.0 - 0.7 * speed_ratio)
        angular_vel = np.clip(angular_vel, -angular_limit, angular_limit)

        applied = self._apply_velocity(linear_vel, angular_vel, dt)
        self._log_drive(current_pos, dist, desired_yaw, current_yaw, yaw_error, linear_vel, angular_vel, applied, dt)

    def _apply_velocity(self, linear: float, angular: float, dt: float) -> None:
        """Send velocity command to wheels via DifferentialController with slew limiting."""
        if dt > 0.0:
            max_dv = self._max_linear_accel * dt
            max_dw = self._max_angular_accel * dt
            self._current_linear += float(np.clip(linear - self._current_linear, -max_dv, max_dv))
            self._current_angular += float(np.clip(angular - self._current_angular, -max_dw, max_dw))
        else:
            self._current_linear = float(linear)
            self._current_angular = float(angular)
        if self._drive_backend == DRIVE_BACKEND_CMD_VEL:
            self._publish_cmd_vel(self._current_linear, self._current_angular)
            return np.array([self._current_linear, self._current_angular], dtype=float)
        if self._diff_controller is None:
            return None
        action = self._diff_controller.forward(np.array([self._current_linear, self._current_angular]))
        self._robot.apply_wheel_actions(action)
        return action.joint_velocities

    def _publish_cmd_vel(self, linear: float, angular: float) -> None:
        if self._cmd_vel_publisher is None or Twist is None:
            return
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd_vel_publisher.publish(msg)

    def _log_drive(
        self,
        current_pos: np.ndarray,
        dist: float,
        desired_yaw: float,
        current_yaw: float,
        yaw_error: float,
        linear_vel: float,
        angular_vel: float,
        applied,
        dt: float,
    ) -> None:
        self._drive_log_accum += max(0.0, float(dt))
        if self._drive_log_accum < self._drive_log_period_s:
            return
        self._drive_log_accum = 0.0
        if applied is None:
            applied_text = "none"
        elif self._drive_backend == DRIVE_BACKEND_CMD_VEL:
            applied_text = f"twist=({float(applied[0]):.2f}, {float(applied[1]):.2f}) topic={self._cmd_vel_topic}"
        else:
            applied_text = f"wheel_vel=({float(applied[0]):.2f}, {float(applied[1]):.2f})"
        warn(
            f"[CarterRobot] {self.ros_topic_identifier}: drive "
            f"dist={dist:.2f} pos=({current_pos[0]:.2f}, {current_pos[1]:.2f}) "
            f"yaw={current_yaw:.2f} desired_yaw={desired_yaw:.2f} yaw_error={yaw_error:.2f} "
            f"cmd=({linear_vel:.2f}, {angular_vel:.2f}) "
            f"slewed=({self._current_linear:.2f}, {self._current_angular:.2f}) "
            f"backend={self._drive_backend} {applied_text}"
        )

    def _log_cmd_vel_direct(self, linear: float, angular: float, age: Optional[float], applied, dt: float, *, settling: bool) -> None:
        self._drive_log_accum += max(0.0, float(dt))
        if self._drive_log_accum < self._drive_log_period_s:
            return
        self._drive_log_accum = 0.0
        if applied is None:
            applied_text = "wheel_vel=none"
        else:
            applied_text = f"wheel_vel=({float(applied[0]):.2f}, {float(applied[1]):.2f})"
        age_text = "none" if age is None else f"{age:.2f}s"
        state = "settling" if settling else "active"
        warn(
            f"[CarterRobot] {self.ros_topic_identifier}: direct cmd_vel drive {state} "
            f"topic={self._cmd_vel_topic} age={age_text} cmd=({linear:.2f}, {angular:.2f}) "
            f"slewed=({self._current_linear:.2f}, {self._current_angular:.2f}) {applied_text}"
        )

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
