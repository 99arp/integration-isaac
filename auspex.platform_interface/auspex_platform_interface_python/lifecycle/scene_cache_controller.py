from __future__ import annotations

from pathlib import Path
from typing import Callable

import omni.kit.app
import omni.usd
from pxr import Usd

from ..utils.scene_cache import SceneCache, compute_scene_cache_key, resolve_cache_dir


class SceneCacheController:
    """Loads, validates, and saves the terrain/forest scene cache."""

    def __init__(
        self,
        *,
        root_dir: Path,
        scene_cache_config: dict | None,
        terrain_config: dict | None,
        forest_config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._terrain_config = terrain_config or {}
        self._forest_config = forest_config or {}
        self._warn = warn
        self._info = info
        self._force_rebuild = False

        scene_cache_cfg = scene_cache_config or {}
        scene_cache_dir = scene_cache_cfg.get("dir")
        if not scene_cache_dir:
            temp_output_dir = self._terrain_config.get("temp_output_dir")
            if temp_output_dir:
                scene_cache_dir = str(Path(temp_output_dir) / "scene_cache")
        cache_dir = resolve_cache_dir(root_dir, scene_cache_dir)
        cache_key = compute_scene_cache_key(self._terrain_config, self._forest_config)
        self._scene_cache = SceneCache(
            cache_dir=cache_dir,
            key=cache_key,
            enabled=bool(scene_cache_cfg.get("enabled", False)),
        )

    def clear_all(self) -> int:
        removed = 0
        try:
            removed = self._scene_cache.clear_all()
        except Exception:
            removed = 0
        self._force_rebuild = True
        self._info(f"[Spawner] Scene cache cleared ({removed} file(s)). Rebuild forced on next play.")
        return removed

    async def load_scene(self, default_scene_manager) -> bool:
        used_cache = False
        terrain_path = self.terrain_path()
        if self._scene_cache.enabled and not self._force_rebuild and self._scene_cache.exists():
            try:
                if self._is_valid():
                    self._info(f"[Spawner] Loading cached scene: {self._scene_cache.usd_path}")
                    default_scene_manager.load_cached_scene(str(self._scene_cache.usd_path))
                    await self.wait_for_active_terrain(terrain_path)
                    used_cache = True
            except Exception as exc:
                self._warn(f"[Spawner] Failed to load cached scene: {exc}")
                try:
                    self._scene_cache.clear()
                except Exception:
                    pass

        if not used_cache:
            default_scene_manager.load_gps_scene(config=self._terrain_config)
            self._force_rebuild = False
            await self.wait_for_active_terrain(terrain_path)

        await omni.kit.app.get_app().next_update_async()
        return used_cache

    def save_if_needed(self, used_cache: bool, default_scene_manager) -> None:
        if used_cache or not self._scene_cache.enabled:
            return
        try:
            terrain_path = self.terrain_path()
            if not self.active_stage_has_terrain(terrain_path):
                self._warn(
                    f"[Spawner] Scene cache save skipped: active stage missing terrain prim {terrain_path}"
                )
                return
            self._scene_cache.ensure_dir()
            default_scene_manager.save_stage_flattened(str(self._scene_cache.usd_path))
            self._info(f"[Spawner] Saved scene cache: {self._scene_cache.usd_path}")
        except Exception as exc:
            self._warn(f"[Spawner] Scene cache save failed: {exc}")

    def terrain_path(self) -> str:
        return self._terrain_config.get(
            "prim_path",
            self._terrain_config.get("terrain_path", "/World/Terrain"),
        )

    def active_stage_has_terrain(self, terrain_path: str) -> bool:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False
        prim = stage.GetPrimAtPath(terrain_path)
        return bool(prim and prim.IsValid() and prim.IsActive())

    async def wait_for_active_terrain(self, terrain_path: str, frames: int = 60) -> None:
        app = omni.kit.app.get_app()
        for _ in range(max(1, int(frames))):
            if self.active_stage_has_terrain(terrain_path):
                return
            await app.next_update_async()
        raise RuntimeError(f"active stage missing terrain prim after scene load: {terrain_path}")

    def _dem_cache_path(self):
        try:
            from ..objects.terrain import make_aoi_polygons, compute_dem_cache_key
            from ..core.geo_ref import utm_epsg_from_lonlat
        except Exception as exc:
            self._warn(f"[Spawner] DEM cache check unavailable: {exc}")
            return None

        temp_output_dir = self._terrain_config.get("temp_output_dir")
        if not temp_output_dir:
            return None

        try:
            lon = float(self._terrain_config["lon"])
            lat = float(self._terrain_config["lat"])
            aoi_length_m = float(self._terrain_config.get("aoi_length_m", 1000.0))
            aoi_width_m = float(self._terrain_config.get("aoi_width_m", 1000.0))
            dem_type = str(self._terrain_config.get("dem_type", "COP30"))
            utm_epsg = utm_epsg_from_lonlat(lon, lat)
            _, aoi_wgs = make_aoi_polygons(lon, lat, aoi_length_m, aoi_width_m, utm_epsg)
            key_hash, _ = compute_dem_cache_key(aoi_wgs, dem_type)
        except Exception as exc:
            self._warn(f"[Spawner] DEM cache check failed: {exc}")
            return None

        return Path(temp_output_dir) / f"dem_{dem_type}_{key_hash}.tif"

    def _is_valid(self) -> bool:
        try:
            if not self._scene_cache.exists():
                return False
            terrain_path = self._terrain_config.get("prim_path", "/World/Terrain")
            if not self._cached_stage_has_terrain(terrain_path):
                self._info(f"[Spawner] Scene cache ignored: missing terrain prim {terrain_path}.")
                return False
            if bool(self._terrain_config.get("ignore_heightmap", False)):
                return True
            dem_path = self._dem_cache_path()
            if dem_path is None:
                self._info("[Spawner] Scene cache ignored: DEM cache path unknown.")
                return False
            if not dem_path.exists():
                self._info("[Spawner] Scene cache ignored: DEM cache missing.")
                return False
            scene_mtime = self._scene_cache.usd_path.stat().st_mtime
            dem_mtime = dem_path.stat().st_mtime
            if dem_mtime > scene_mtime:
                self._info("[Spawner] Scene cache ignored: DEM cache newer than scene.")
                return False
        except Exception as exc:
            self._warn(f"[Spawner] Scene cache validation failed: {exc}")
            return False
        return True

    def _cached_stage_has_terrain(self, terrain_path: str) -> bool:
        stage = Usd.Stage.Open(str(self._scene_cache.usd_path))
        if stage is None:
            return False
        prim = stage.GetPrimAtPath(terrain_path)
        return bool(prim and prim.IsValid() and prim.IsActive())
