from __future__ import annotations

import time
from typing import Callable

import omni.kit.app
import omni.usd
from pxr import Sdf, Usd, UsdGeom

from ..objects.vegetation import find_broken_pointinstancers


class WorldReadyBarrier:
    """Waits until terrain/forest USD assets are loaded and stable."""

    def __init__(
        self,
        *,
        config: dict | None,
        terrain_config: dict | None,
        forest_config: dict | None,
        active_stage_has_terrain: Callable[[str], bool],
        info: Callable[[str], None],
    ) -> None:
        self._config = config or {}
        self._terrain_config = terrain_config or {}
        self._forest_config = forest_config or {}
        self._active_stage_has_terrain = active_stage_has_terrain
        self._info = info

    async def wait(self) -> None:
        timeout_s = float(self._config.get("timeout_s", self._config.get("timeout_sec", 300.0)))
        quiet_frames = max(1, int(self._config.get("quiet_frames", 12)))
        terrain_path = self._terrain_config.get(
            "prim_path",
            self._terrain_config.get("terrain_path", "/World/Terrain"),
        )

        self._request_scene_load(terrain_path)
        self._request_scene_load(self._forest_root_path())

        app = omni.kit.app.get_app()
        deadline = time.monotonic() + timeout_s
        quiet = 0
        last_reason = ""
        self._info(
            f"[Spawner] Waiting for world-ready barrier: terrain={terrain_path}, "
            f"forest={self._forest_root_path() or 'disabled'}, quiet_frames={quiet_frames}"
        )
        while time.monotonic() < deadline:
            reason = self._blocker(terrain_path)
            if not reason:
                quiet += 1
                if quiet >= quiet_frames:
                    self._info("[Spawner] World-ready barrier passed: terrain/forest assets are loaded and stable")
                    return
            else:
                quiet = 0
                if reason != last_reason:
                    self._info(f"[Spawner] World-ready barrier waiting: {reason}")
                    last_reason = reason
            await app.next_update_async()

        raise RuntimeError(
            f"world-ready barrier timed out after {timeout_s:.0f}s: {last_reason or 'unknown blocker'}"
        )

    def _request_scene_load(self, prim_path: str | None) -> None:
        if not prim_path:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        try:
            stage.Load(Sdf.Path(str(prim_path)))
        except Exception:
            pass

    def _stage_pending_loads(self) -> int:
        try:
            status = omni.usd.get_context().get_stage_loading_status()
            return max(0, int(status[2]))
        except Exception:
            return 0

    def _forest_root_path(self) -> str | None:
        if self._forest_config.get("type") != "forest":
            return None
        root_path = str(self._forest_config.get("root_path") or "").strip()
        return root_path.rstrip("/") if root_path else None

    def _forest_canopy_required(self) -> bool:
        try:
            return (
                bool(self._forest_config.get("tree_models"))
                and float(self._forest_config.get("canopy_density_per_m2", 0.02)) > 0.0
                and int(self._forest_config.get("canopy_max_instances", 10_000)) > 0
            )
        except Exception:
            return False

    def _forest_canopy_instancer_path(self, forest_root: str) -> str:
        instancer_path = str(self._forest_config.get("instancer_path", "Instancer") or "Instancer")
        return f"{forest_root.rstrip('/')}/{instancer_path.strip('/')}"

    def _blocker(self, terrain_path: str) -> str:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return "USD stage missing"
        if not self._active_stage_has_terrain(terrain_path):
            return f"terrain prim missing or inactive: {terrain_path}"

        pending = self._stage_pending_loads()
        if pending > 0:
            return f"USD assets still loading ({pending} pending)"

        forest_root = self._forest_root_path()
        if forest_root:
            reason = self._forest_ready_blocker(stage, forest_root)
            if reason:
                return reason

        return ""

    def _forest_ready_blocker(self, stage, forest_root: str) -> str:
        root = stage.GetPrimAtPath(forest_root)
        if not root or not root.IsValid() or not root.IsActive():
            if self._forest_canopy_required():
                return f"forest root missing or inactive: {forest_root}"
            return ""

        broken = find_broken_pointinstancers(stage, prefix=forest_root)
        if broken:
            return f"forest point instancers have no prototypes: {broken[:3]}"

        instancers = []
        for prim in Usd.PrimRange(root):
            if prim.IsA(UsdGeom.PointInstancer):
                instancers.append(prim)

        if self._forest_canopy_required():
            canopy_path = self._forest_canopy_instancer_path(forest_root)
            canopy = stage.GetPrimAtPath(canopy_path)
            if not canopy or not canopy.IsValid() or not canopy.IsA(UsdGeom.PointInstancer):
                return f"canopy tree instancer missing: {canopy_path}"

        for prim in instancers:
            reason = self._point_instancer_blocker(prim)
            if reason:
                return reason

        if self._forest_canopy_required() and not instancers:
            return f"forest has no point instancers under {forest_root}"
        return ""

    def _usd_attr_values(self, attr) -> list:
        try:
            value = attr.Get()
        except Exception:
            return []
        if value is None:
            return []
        return list(value)

    def _point_instancer_blocker(self, prim) -> str:
        pi = UsdGeom.PointInstancer(prim)
        targets = list(pi.GetPrototypesRel().GetTargets() or [])
        indices = self._usd_attr_values(pi.GetProtoIndicesAttr())
        positions = self._usd_attr_values(pi.GetPositionsAttr())

        if positions and not targets:
            return f"{prim.GetPath()} has instances but no prototypes"
        if indices and not targets:
            return f"{prim.GetPath()} has proto indices but no prototypes"
        if indices and max(int(i) for i in indices) >= len(targets):
            return f"{prim.GetPath()} has proto index outside prototype list"

        for target in targets:
            proto = prim.GetStage().GetPrimAtPath(target)
            if not proto or not proto.IsValid() or not proto.IsActive():
                return f"{prim.GetPath()} prototype target not active: {target}"
        return ""
