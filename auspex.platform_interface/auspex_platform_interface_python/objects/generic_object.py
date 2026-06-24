"""Generic static prop loaded from any USD file and placed at a coordinate.

This is the type-agnostic sibling of :class:`Animal`: point it at any USD/USDZ
(a barrel, tent, vehicle, building, debris, ...) and it is placed at a pose with
the same corrections Animal applies:

  * up-axis: rotates the source up-axis (default Y) onto the stage up-axis (Z),
  * scale:   optionally measures the model's bounding box and scales it to a
             real-world target size (target_height_m / target_length_m); leave
             both unset to use the raw model size * ``scale``,
  * ground:  pivots about the bbox bottom-centre so the prop sits on the given
             coordinate (which the spawner snaps to the terrain surface).

Props land under ``/World/Objects/<stage_prefix>``.
"""

from __future__ import annotations

import re
from typing import Optional, Sequence

import omni.client
import rclpy
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation
from pxr import Gf, Usd, UsdGeom
from isaacsim.core.utils.prims import define_prim
from isaacsim.storage.native import get_assets_root_path

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from ..utils.terminal_logger import info, warn

_AXIS_INDEX = {"X": 0, "Y": 1, "Z": 2}


class GenericObject:
    """A static USD prop placed at a fixed, optionally real-world-scaled pose."""

    def __init__(
        self,
        stage_prefix: str,
        *,
        usd_path: str,
        init_pos: Sequence[float] = (0.0, 0.0, 0.0),
        init_yaw: float = 0.0,
        scale: float = 1.0,
        target_height_m: Optional[float] = None,
        target_length_m: Optional[float] = None,
        source_up_axis: str = "Y",
        publish_pose_ros: bool = False,
        ros_topic_identifier: Optional[str] = None,
        pose_topic: Optional[str] = None,
        pose_frame_id: str = "world",
        pose_publish_hz: float = 10.0,
    ) -> None:
        prefix = stage_prefix or "Object"
        self._prim_path = f"/World/Objects/{prefix}"

        resolved_usd = self._resolve_usd_path(usd_path)
        if resolved_usd is None:
            raise RuntimeError(
                f"[Object] No USD found for '{stage_prefix}' (usd_path={usd_path!r})"
            )
        info(f"[Object] Spawning {self._prim_path} using {resolved_usd}")

        root_prim = define_prim(self._prim_path, "Xform")
        root_prim.GetReferences().AddReference(resolved_usd)

        stage = root_prim.GetStage()
        units_per_meter = self._units_per_meter(stage)
        src_up = source_up_axis.upper() if source_up_axis else "Y"
        up_index = _AXIS_INDEX.get(src_up, 1)

        # Measure the referenced geometry in its own (unscaled, unrotated) space.
        mn, mx = self._model_bounds(root_prim)

        # Derive the uniform scale that hits the requested real-world size.
        auto_scale = self._auto_scale(
            mn, mx, up_index, units_per_meter, target_height_m, target_length_m, prefix
        )
        s = float(auto_scale) * float(scale)

        # Pivot = bbox bottom (along source-up) + horizontal centre, in model units.
        # Placing it at the origin before rotation makes the base land on init_pos.
        pivot = self._bottom_center_pivot(mn, mx, up_index)
        pivot_scaled = Gf.Vec3d(pivot[0] * s, pivot[1] * s, pivot[2] * s)

        # Compose orientation: up-axis correction first, then yaw about stage up.
        orient = self._orientation(stage, src_up, float(init_yaw))

        # Op order [translate, orient, translate:pivot, scale] applies right-to-left:
        # scale -> recentre to bottom/centre -> orient -> move to init_pos.
        xformable = UsdGeom.Xformable(root_prim)
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(
            Gf.Vec3d(float(init_pos[0]), float(init_pos[1]), float(init_pos[2]))
        )
        xformable.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(orient)
        xformable.AddTranslateOp(
            UsdGeom.XformOp.PrecisionDouble, "pivot"
        ).Set(-pivot_scaled)
        xformable.AddScaleOp().Set(Gf.Vec3d(s, s, s))

        info(
            f"[Object] {prefix} placed at "
            f"({init_pos[0]:.2f}, {init_pos[1]:.2f}, {init_pos[2]:.2f}) "
            f"yaw={init_yaw:.2f} scale={s:.4f}"
        )

        # World pose to publish. Parents (/World, /World/Objects) are identity
        # Xforms, so the prim's local translate/orient is already its world pose.
        self._world_position = (
            float(init_pos[0]), float(init_pos[1]), float(init_pos[2])
        )
        imag = orient.GetImaginary()
        self._world_orientation = (
            float(imag[0]), float(imag[1]), float(imag[2]), float(orient.GetReal())
        )

        # ROS pose publisher (static prop -> republished at a low fixed rate so
        # late-joining subscribers still receive the pose). Mirrors Animal.
        identifier = ros_topic_identifier or prefix
        self.ros_topic_identifier = str(identifier).strip("/").lower()
        self._pose_topic = str(pose_topic or f"/{self.ros_topic_identifier}/pose")
        self._publish_pose_ros = bool(publish_pose_ros)
        self._pose_frame_id = pose_frame_id
        self._pose_publish_period = 1.0 / max(float(pose_publish_hz), 1e-3)
        self._pose_accum = 0.0
        self._node = None
        self.pose_publisher = None
        self._pose_callback_name = None
        if self._publish_pose_ros:
            self._init_pose_publisher()
            self._register_pose_callback()

    # -- ROS pose publishing --------------------------------------------------

    def _init_pose_publisher(self) -> None:
        if self._node is not None or not self.ros_topic_identifier:
            return
        node_name = re.sub(r"[^0-9A-Za-z_]", "_", f"object_pose_publisher_{self.ros_topic_identifier}")
        self._node = rclpy.create_node(node_name)
        info(f"[Object] Creating ROS pose publisher: {self._pose_topic}")
        self.pose_publisher = self._node.create_publisher(
            PoseStamped, self._pose_topic, 10
        )

    def _register_pose_callback(self) -> None:
        world = PegasusInterface().world
        self._pose_callback_name = self._prim_path + "/ros_pose"
        try:
            if world.physics_callback_exists(self._pose_callback_name):
                world.remove_physics_callback(self._pose_callback_name)
        except Exception:
            pass
        world.add_physics_callback(self._pose_callback_name, self._publish_pose_step)

    def _publish_pose_step(self, dt: float) -> None:
        if self._node is None or self.pose_publisher is None:
            return
        # Throttle: the pose is static, so republish at pose_publish_hz only.
        self._pose_accum += float(dt)
        if self._pose_accum < self._pose_publish_period:
            return
        self._pose_accum = 0.0
        try:
            rclpy.spin_once(self._node, timeout_sec=0.0)
            px, py, pz = self._world_position
            qx, qy, qz, qw = self._world_orientation
            msg = PoseStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._pose_frame_id
            msg.pose.position.x = px
            msg.pose.position.y = py
            msg.pose.position.z = pz
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            self.pose_publisher.publish(msg)
        except Exception as e:
            warn(f"[Object] Failed to publish pose for {self.ros_topic_identifier}: {e}")

    def cleanup(self) -> None:
        if self._pose_callback_name:
            try:
                PegasusInterface().world.remove_physics_callback(self._pose_callback_name)
            except Exception:
                pass
            self._pose_callback_name = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self.pose_publisher = None

    # -- geometry / scaling helpers ------------------------------------------

    @staticmethod
    def _units_per_meter(stage) -> float:
        try:
            mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
        except Exception:
            mpu = 1.0
        return 1.0 / max(mpu, 1e-9)

    @staticmethod
    def _model_bounds(prim):
        """Axis-aligned bounds of the referenced geometry in model-local units."""
        cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
            useExtentsHint=True,
        )
        rng = cache.ComputeUntransformedBound(prim).ComputeAlignedRange()
        if rng.IsEmpty():
            return Gf.Vec3d(0, 0, 0), Gf.Vec3d(0, 0, 0)
        return rng.GetMin(), rng.GetMax()

    def _auto_scale(
        self, mn, mx, up_index, units_per_meter, target_height_m, target_length_m, label
    ) -> float:
        up_extent = float(mx[up_index] - mn[up_index])
        horiz = [mx[i] - mn[i] for i in range(3) if i != up_index]
        length_extent = float(max(horiz)) if horiz else 0.0

        if target_height_m and up_extent > 1e-9:
            return (float(target_height_m) * units_per_meter) / up_extent
        if target_length_m and length_extent > 1e-9:
            return (float(target_length_m) * units_per_meter) / length_extent
        if (target_height_m or target_length_m):
            warn(f"[Object] {label}: degenerate bbox; cannot auto-scale, using scale only")
        return 1.0

    @staticmethod
    def _bottom_center_pivot(mn, mx, up_index) -> Gf.Vec3d:
        comps = []
        for i in range(3):
            if i == up_index:
                comps.append(float(mn[i]))            # bottom along the up axis
            else:
                comps.append(0.5 * float(mn[i] + mx[i]))  # centre horizontally
        return Gf.Vec3d(comps[0], comps[1], comps[2])

    @staticmethod
    def _orientation(stage, src_up: str, yaw: float) -> Gf.Quatd:
        try:
            stage_up = UsdGeom.GetStageUpAxis(stage)
        except Exception:
            stage_up = UsdGeom.Tokens.z
        stage_up = "Z" if stage_up == UsdGeom.Tokens.z else "Y"

        # Up-axis correction: rotate source up onto stage up.
        if src_up == "Y" and stage_up == "Z":
            r_up = Rotation.from_euler("x", 90.0, degrees=True)   # Y -> Z
        elif src_up == "Z" and stage_up == "Y":
            r_up = Rotation.from_euler("x", -90.0, degrees=True)  # Z -> Y
        else:
            r_up = Rotation.identity()

        # Yaw about the stage up axis, applied after the up correction.
        yaw_axis = "z" if stage_up == "Z" else "y"
        r_total = Rotation.from_euler(yaw_axis, yaw, degrees=False) * r_up
        q = r_total.as_quat()  # [x, y, z, w]
        return Gf.Quatd(float(q[3]), float(q[0]), float(q[1]), float(q[2]))

    # -- path resolution ------------------------------------------------------

    @staticmethod
    def _exists(path: str) -> bool:
        result, _ = omni.client.stat(path)
        return result == omni.client.Result.OK

    def _resolve_usd_path(self, usd_path: Optional[str]) -> Optional[str]:
        """Accept absolute URLs, absolute local paths, or asset-root-relative paths."""
        if not usd_path:
            return None
        # Absolute local path or fully-qualified URL: use as-is.
        if usd_path.startswith(("omniverse://", "http://", "https://", "/")):
            return usd_path
        # Otherwise treat as relative to the Isaac assets root.
        assets_root = get_assets_root_path()
        if assets_root:
            return f"{assets_root.rstrip('/')}/{usd_path.lstrip('/')}"
        return usd_path
