"""ROS2-only Nova Carter wrapper."""

from __future__ import annotations

import math
import re
from typing import Optional, Sequence

from scipy.spatial.transform import Rotation

from ...utils.terminal_logger import warn
from .lidar_config import CarterLidarConfigMixin
from .sensor_control import CarterSensorControlMixin
import carb
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.utils.prims import define_prim

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

try:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage
except Exception:  # pragma: no cover - depends on ROS runtime
    rclpy = None
    TransformStamped = None
    TFMessage = None


DEFAULT_CARTER_ROS_USD = "/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
DEFAULT_CARTER_FALLBACK_URL_BASE = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1"
)

class CarterRobot(CarterSensorControlMixin, CarterLidarConfigMixin):
    """Nova Carter spawned from the ROS2 USD graph.

    Isaac-side local wheel, waypoint, and kinematic controllers are deliberately
    absent. Runtime control must come from ROS topics wired into the USD graph.
    """

    def __init__(
        self,
        stage_prefix: str,
        *,
        init_pos: Sequence[float] = (0.0, 0.0, 0.0),
        init_yaw: float = 0.0,
        usd_path: Optional[str] = None,
        ros_topic_identifier: Optional[str] = None,
        lidar_far_range_m: float = 5.0,
        lidar_full_scan: bool = True,
        enable_lidars: bool = True,
        publish_lidar_static_tf: bool = True,
        lidar_frame_id: str = "front_3d_lidar",
        lidar_parent_frame_id: str = "base_link",
        lidar_translation: Optional[Sequence[float]] = None,
        lidar_rotation_rpy: Optional[Sequence[float]] = None,
        enable_cameras: bool = True,
        remove_front_cameras: bool = False,
    ) -> None:
        self._world = PegasusInterface().world

        prefix = stage_prefix or "Carter"
        # Keep the existing stage path stable while composing the ROS2-enabled asset.
        self._prim_path = f"/World/Carter/{prefix}/nova_carter"
        self.ros_topic_identifier = self._normalize_ros_namespace(
            ros_topic_identifier or prefix.split("/")[-1]
        )
        self._default_usd_path = DEFAULT_CARTER_ROS_USD

        resolved_usd = self._select_usd_path(usd_path)
        warn(f"[CarterRobot] Spawning at {self._prim_path} using {resolved_usd}")

        # Manually load the USD reference first
        stage = omni.usd.get_context().get_stage()
        root_prim = define_prim(self._prim_path, "Xform")
        root_prim.GetReferences().AddReference(resolved_usd)
        self._set_isaac_namespace(root_prim)
        self._lidar_far_range_m = self._positive_float(lidar_far_range_m, 5.0)
        self._lidar_full_scan = bool(lidar_full_scan)
        self._enable_lidars = bool(enable_lidars)
        self._publish_lidar_static_tf = bool(publish_lidar_static_tf)
        self._lidar_frame_id = str(lidar_frame_id or "front_3d_lidar").strip().strip("/")
        self._lidar_parent_frame_id = str(lidar_parent_frame_id or "base_link").strip().strip("/")
        self._lidar_translation = self._vec3(lidar_translation, (0.43, 0.0, 0.10))
        self._lidar_rotation_rpy = self._vec3(lidar_rotation_rpy, (0.0, 0.0, 0.0))
        self._enable_cameras = bool(enable_cameras)
        self._remove_front_cameras = bool(remove_front_cameras)
        self._camera_disable_callback_name = None
        self._camera_disable_passes_remaining = 0
        self._front_camera_disable_callback_name = None
        self._front_camera_disable_passes_remaining = 0
        self._lidar_disable_callback_name = None
        self._lidar_disable_passes_remaining = 0
        self._lidar_static_tf_node = None
        self._lidar_static_tf_publisher = None
        self._lidar_static_tf_callback_name = None
        self._lidar_static_tf_passes_remaining = 0
        self._configure_cameras(stage, root_prim, self._enable_cameras)
        if self._enable_cameras and self._remove_front_cameras:
            self._remove_front_camera_prims(stage, root_prim)
        if self._enable_lidars:
            self._configure_lidar(stage, root_prim, self._lidar_far_range_m, self._lidar_full_scan)
        else:
            self._disable_lidars(stage, root_prim)
        # Set initial position and orientation on the container
        xformable = UsdGeom.Xformable(root_prim)
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(Gf.Vec3d(float(init_pos[0]), float(init_pos[1]), float(init_pos[2])))
        orientation = Rotation.from_euler("z", float(init_yaw), degrees=False).as_quat()
        # USD expects [w, x, y, z]
        xformable.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Quatd(float(orientation[3]), float(orientation[0]), float(orientation[1]), float(orientation[2])),
        )

        self._register_runtime_callbacks()

    def _replace_physics_callback(self, callback_name: str, callback) -> None:
        try:
            if self._world.physics_callback_exists(callback_name):
                self._world.remove_physics_callback(callback_name)
        except Exception:
            pass
        self._world.add_physics_callback(callback_name, callback)

    def _register_runtime_callbacks(self) -> None:
        if self._enable_lidars and self._publish_lidar_static_tf:
            self._lidar_static_tf_passes_remaining = max(self._lidar_static_tf_passes_remaining, 90)
            self._lidar_static_tf_callback_name = self._prim_path + "/publish_lidar_static_tf"
            try:
                self._replace_physics_callback(
                    self._lidar_static_tf_callback_name,
                    self._lidar_static_tf_step,
                )
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter lidar static TF callback: {exc}")

        if not self._enable_cameras:
            self._camera_disable_passes_remaining = 30
            self._camera_disable_callback_name = self._prim_path + "/disable_cameras"
            try:
                self._replace_physics_callback(self._camera_disable_callback_name, self._camera_disable_step)
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter camera disable callback: {exc}")
        elif self._remove_front_cameras:
            self._front_camera_disable_passes_remaining = 30
            self._front_camera_disable_callback_name = self._prim_path + "/disable_front_cameras"
            try:
                self._replace_physics_callback(self._front_camera_disable_callback_name, self._front_camera_disable_step)
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter front-camera disable callback: {exc}")

        if not self._enable_lidars:
            self._lidar_disable_passes_remaining = 30
            self._lidar_disable_callback_name = self._prim_path + "/disable_lidars"
            try:
                self._replace_physics_callback(self._lidar_disable_callback_name, self._lidar_disable_step)
            except Exception as exc:
                warn(f"[CarterRobot] Failed to register Carter lidar disable callback: {exc}")

        try:
            carb.settings.get_settings().set_bool(
                "/exts/isaacsim.ros2.bridge/publish_without_verification",
                True,
            )
        except Exception:
            pass

    def refresh_after_reset(self) -> None:
        """Re-register runtime callbacks that Isaac/Pegasus reset can drop."""
        self._lidar_static_tf_passes_remaining = 90
        self._register_runtime_callbacks()

    def _lidar_static_tf_step(self, step: float) -> None:
        if self._lidar_static_tf_passes_remaining <= 0:
            self._remove_lidar_static_tf_callback()
            return
        self._lidar_static_tf_passes_remaining -= 1
        self._publish_lidar_static_tf_once()
        if self._lidar_static_tf_passes_remaining <= 0:
            self._remove_lidar_static_tf_callback()

    def _resolve_usd_path(self, usd_path: Optional[str]) -> str:
        usd_path = usd_path or self._default_usd_path
        if usd_path and (
            usd_path.startswith("omniverse://")
            or usd_path.startswith("http://")
            or usd_path.startswith("https://")
            or (usd_path.startswith("/") and not usd_path.startswith("/Isaac/"))
        ):
            return usd_path
        assets_root = get_assets_root_path()
        if not assets_root:
            rel = (usd_path or self._default_usd_path).lstrip("/")
            return f"{DEFAULT_CARTER_FALLBACK_URL_BASE}/{rel}"
        root = assets_root.rstrip("/")
        rel = (usd_path or self._default_usd_path).lstrip("/")
        return f"{root}/{rel}"

    def _select_usd_path(self, usd_path: Optional[str]) -> str:
        selected = self._resolve_usd_path(usd_path or self._default_usd_path)
        warn(f"[CarterRobot] {self.ros_topic_identifier}: selected ROS Carter asset")
        return selected

    def _set_isaac_namespace(self, root_prim) -> None:
        namespace = str(self.ros_topic_identifier or "").strip().strip("/")
        if not namespace or root_prim is None or not root_prim.IsValid():
            return
        try:
            attr = root_prim.GetAttribute("isaac:namespace")
            if not attr or not attr.IsValid():
                attr = root_prim.CreateAttribute("isaac:namespace", Sdf.ValueTypeNames.String, True)
            old_namespace = attr.Get()
            attr.Set(namespace)
            if old_namespace != namespace:
                warn(f"[CarterRobot] {namespace}: set {root_prim.GetPath()}.isaac:namespace")
        except Exception as exc:
            warn(f"[CarterRobot] {namespace}: failed to set isaac:namespace: {exc}")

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

    def _front_camera_disable_step(self, dt: float) -> None:
        if not self._remove_front_cameras or not self._enable_cameras:
            self._remove_front_camera_disable_callback()
            return
        if self._front_camera_disable_passes_remaining <= 0:
            self._remove_front_camera_disable_callback()
            return

        self._front_camera_disable_passes_remaining -= 1
        stage = omni.usd.get_context().get_stage()
        root_prim = stage.GetPrimAtPath(self._prim_path) if stage else None
        changed = self._remove_front_camera_prims(stage, root_prim, log_empty=False)
        if changed == 0 and self._front_camera_disable_passes_remaining <= 0:
            self._remove_front_camera_disable_callback()

    def _remove_front_camera_disable_callback(self) -> None:
        if not self._front_camera_disable_callback_name:
            return
        try:
            self._world.remove_physics_callback(self._front_camera_disable_callback_name)
        except Exception:
            pass
        self._front_camera_disable_callback_name = None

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

    def _remove_lidar_static_tf_callback(self) -> None:
        if not self._lidar_static_tf_callback_name:
            return
        try:
            self._world.remove_physics_callback(self._lidar_static_tf_callback_name)
        except Exception:
            pass
        self._lidar_static_tf_callback_name = None

    def _ensure_lidar_static_tf_publisher(self) -> bool:
        if self._lidar_static_tf_publisher is not None:
            return True
        if rclpy is None or TransformStamped is None or TFMessage is None:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: cannot publish lidar static TF; ROS tf messages unavailable")
            return False
        try:
            if not rclpy.ok():
                rclpy.init()
        except Exception:
            pass
        try:
            node_suffix = re.sub(r"[^0-9A-Za-z_]", "_", self.ros_topic_identifier)
            self._lidar_static_tf_node = rclpy.create_node(f"carter_lidar_static_tf_{node_suffix}")
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._lidar_static_tf_publisher = self._lidar_static_tf_node.create_publisher(
                TFMessage,
                "/tf_static",
                qos,
            )
            warn(
                f"[CarterRobot] {self.ros_topic_identifier}: publishing static lidar TF "
                f"{self._lidar_parent_frame_id}->{self._lidar_frame_id} on /tf_static"
            )
            return True
        except Exception as exc:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: failed to create lidar static TF publisher: {exc}")
            self._lidar_static_tf_node = None
            self._lidar_static_tf_publisher = None
            return False

    def _publish_lidar_static_tf_once(self) -> None:
        if not self._lidar_frame_id or not self._lidar_parent_frame_id:
            return
        if not self._ensure_lidar_static_tf_publisher():
            return

        transform = TransformStamped()
        transform.header.stamp.sec = 0
        transform.header.stamp.nanosec = 0
        transform.header.frame_id = self._lidar_parent_frame_id
        transform.child_frame_id = self._lidar_frame_id
        transform.transform.translation.x = float(self._lidar_translation[0])
        transform.transform.translation.y = float(self._lidar_translation[1])
        transform.transform.translation.z = float(self._lidar_translation[2])
        quat = Rotation.from_euler("xyz", self._lidar_rotation_rpy, degrees=False).as_quat()
        transform.transform.rotation.x = float(quat[0])
        transform.transform.rotation.y = float(quat[1])
        transform.transform.rotation.z = float(quat[2])
        transform.transform.rotation.w = float(quat[3])

        msg = TFMessage()
        msg.transforms.append(transform)
        try:
            self._lidar_static_tf_publisher.publish(msg)
        except Exception as exc:
            warn(f"[CarterRobot] {self.ros_topic_identifier}: failed to publish lidar static TF: {exc}")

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
    def _vec3(value, default: Sequence[float]) -> tuple[float, float, float]:
        if value is None:
            value = default
        try:
            values = list(value)
        except TypeError:
            values = list(default)
        parsed = []
        for idx in range(3):
            try:
                item = float(values[idx])
            except (IndexError, TypeError, ValueError):
                item = float(default[idx])
            if not math.isfinite(item):
                item = float(default[idx])
            parsed.append(item)
        return (parsed[0], parsed[1], parsed[2])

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

    def shutdown(self) -> None:
        self._remove_front_camera_disable_callback()
        self._remove_camera_disable_callback()
        self._remove_lidar_disable_callback()
        self._remove_lidar_static_tf_callback()
        if self._lidar_static_tf_node is not None:
            try:
                self._lidar_static_tf_node.destroy_node()
            except Exception:
                pass
            self._lidar_static_tf_node = None
            self._lidar_static_tf_publisher = None
