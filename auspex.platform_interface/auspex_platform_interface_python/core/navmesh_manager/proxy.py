"""Simple tree proxy geometry for navigation avoidance."""

from __future__ import annotations

from typing import Optional

from pxr import Gf, Sdf, Usd, UsdGeom

from ...utils.terminal_logger import warn
from .constants import NAVMESH_PROXY_PATH


def build_tree_proxy_mesh(
    stage: Usd.Stage,
    forest_path: str,
    forest_config: dict,
    cfg: Optional[dict] = None,
) -> Optional[str]:
    """Create one simple cylinder blocker for each tree instance.

    Tree positions come from the forest PointInstancer. The blocker dimensions
    are configured in meters and converted to the stage's units.
    """
    if not stage:
        return None

    cfg = dict(cfg or {})
    instancer_path = _tree_point_instancer_path(forest_path, forest_config)
    centers = _point_instancer_positions(stage, instancer_path)
    if not centers:
        warn(f"[NavMeshProxy] No tree positions found at {instancer_path}; proxy not created.")
        return None

    max_blockers = int(cfg.get("proxy_tree_max_blockers", cfg.get("max_blockers", 0)) or 0)
    if max_blockers > 0 and len(centers) > max_blockers:
        step = max(1, len(centers) // max_blockers)
        centers = centers[::step][:max_blockers]
        warn(f"[NavMeshProxy] Capped tree proxy blockers to {len(centers)} using step={step}.")

    upm = _stage_units_per_meter(stage)
    radius_u = max(0.001, float(cfg.get("proxy_tree_blocker_radius_m", cfg.get("radius_m", 0.45))) * upm)
    height_u = max(0.001, float(cfg.get("proxy_tree_blocker_height_m", cfg.get("height_m", 3.0))) * upm)
    proxy_path = str(cfg.get("proxy_path") or NAVMESH_PROXY_PATH)

    if stage.GetPrimAtPath(proxy_path).IsValid():
        stage.RemovePrim(Sdf.Path(proxy_path))

    root = stage.DefinePrim(proxy_path, "Xform")
    _apply_navmesh_area(stage, proxy_path)

    blockers_root_path = f"{proxy_path}/TreeBlockers"
    stage.DefinePrim(blockers_root_path, "Xform")

    for index, center in enumerate(centers):
        cyl_path = f"{blockers_root_path}/Tree_{index:05d}"
        cyl = UsdGeom.Cylinder.Define(stage, Sdf.Path(cyl_path))
        cyl.CreateRadiusAttr().Set(float(radius_u))
        cyl.CreateHeightAttr().Set(float(height_u))
        cyl.CreateAxisAttr().Set("Z")
        cyl.CreateDoubleSidedAttr().Set(True)

        xform = UsdGeom.XformCommonAPI(cyl.GetPrim())
        xform.SetTranslate(
            Gf.Vec3d(
                float(center[0]),
                float(center[1]),
                float(center[2]) + 0.5 * height_u,
            )
        )

    warn(
        f"[NavMeshProxy] Created {len(centers)} tree blocker cylinders at {proxy_path} "
        f"(radius={radius_u / upm:.2f}m height={height_u / upm:.2f}m)."
    )
    return proxy_path if root and root.IsValid() else None


def build_navmesh_proxy(
    stage: Usd.Stage,
    terrain_path: str,
    forest_path: str,
    forest_config: dict,
    cfg: Optional[dict] = None,
) -> Optional[str]:
    """Compatibility wrapper for older call sites.

    ``terrain_path`` is intentionally ignored; this module only authors tree
    blocker cylinders.
    """
    return build_tree_proxy_mesh(stage, forest_path, forest_config, cfg)


def _tree_point_instancer_path(forest_path: str, forest_config: dict) -> str:
    instancer_name = forest_config.get("instancer_path") or "Instancer"
    return f"{forest_path.rstrip('/')}/{instancer_name}"


def _point_instancer_positions(stage: Usd.Stage, instancer_path: str) -> list[Gf.Vec3d]:
    prim = stage.GetPrimAtPath(instancer_path)
    if not prim or not prim.IsValid() or prim.GetTypeName() != "PointInstancer":
        return []

    positions = UsdGeom.PointInstancer(prim).GetPositionsAttr().Get() or []
    xform = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    return [
        xform.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
        for p in positions
    ]


def _stage_units_per_meter(stage: Usd.Stage) -> float:
    try:
        meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage) or 0.01)
    except Exception:
        meters_per_unit = 0.01
    return 1.0 / max(meters_per_unit, 1e-9)


def _apply_navmesh_area(stage: Usd.Stage, prim_path: str) -> None:
    try:
        import omni.kit.commands
        import NavSchema
    except Exception:
        return

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return

    try:
        omni.kit.commands.execute("ApplyNavMeshAPICommand", prim_path=prim_path, api=NavSchema.NavMeshAreaAPI)
    except Exception:
        try:
            prim.ApplyAPI(NavSchema.NavMeshAreaAPI)
        except Exception as exc:
            warn(f"[NavMeshProxy] Failed to apply NavMeshAreaAPI to {prim_path}: {exc}")
