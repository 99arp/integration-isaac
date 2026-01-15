# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

from typing import Optional, List
import carb
from isaacsim.core.api.objects import GroundPlane
from isaacsim.core.utils.stage import get_current_stage
from pxr import UsdGeom, Gf


DEFAULT_GROUND_PLANE_SIZE = 400.0
DEFAULT_GROUND_PLANE_COLOR = [0.1, 0.4, 0.8]


def create_default_ground_plane(
    prim_path: str = "/World/GroundPlane",
    size: Optional[float] = None,
    color: Optional[List[float]] = None,
    config_loader=None,
) -> GroundPlane:
    """Create a default ground plane with a distinguishable color.

    Args:
        prim_path: USD prim path for the ground plane.
        size: Plane size (single value). Defaults to 400.0.
        color: RGB color list in 0-1 range. Defaults to blue tone.
        config_loader: Optional config loader for overrides.

    Returns:
        GroundPlane instance.
    """
    try:
        resolved_size = size if size is not None else DEFAULT_GROUND_PLANE_SIZE
        resolved_color = color if color is not None else DEFAULT_GROUND_PLANE_COLOR

        if config_loader:
            resolved_size = config_loader.get("default_scene.ground_plane_size", resolved_size)
            resolved_color = config_loader.get("default_scene.ground_plane_color", resolved_color)

        if isinstance(resolved_size, (list, tuple)):
            resolved_size = float(resolved_size[0]) if resolved_size else DEFAULT_GROUND_PLANE_SIZE

        # GroundPlane expects a single size value
        plane = GroundPlane(
            prim_path=prim_path,
            size=resolved_size,
        )

        # Apply display color to make it distinguishable
        stage = get_current_stage()
        prim = stage.GetPrimAtPath(prim_path)
        if prim and prim.IsValid():
            gprim = UsdGeom.Gprim(prim)
            gprim.CreateDisplayColorAttr([Gf.Vec3f(*resolved_color)])

        carb.log_info(
            f"Ground plane created at {prim_path} with size {resolved_size} and color {resolved_color}"
        )
        return plane

    except Exception as e:
        carb.log_error(f"Failed to create ground plane: {e}")
        raise
