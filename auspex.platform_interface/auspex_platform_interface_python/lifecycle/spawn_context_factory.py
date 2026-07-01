from __future__ import annotations

from typing import Callable

import omni.usd

from ..core.geo_ref import GeoRefConfig, TerrainGeoConverter
from ..objects.vegetation.forest_config import forest_config_from_dict
from ..spawners.context import SpawnContext


class SpawnContextFactory:
    """Builds per-scene spawn context and terrain geo conversion."""

    def __init__(
        self,
        *,
        terrain_config: dict | None,
        forest_config: dict | None,
        pegasus_interface,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._terrain_config = terrain_config or {}
        self._forest_config = forest_config or {}
        self._pegasus_interface = pegasus_interface
        self._warn = warn
        self._info = info

    def build(self) -> SpawnContext:
        geo_converter = self.build_geo_converter()
        glades = ()
        try:
            forest_cfg = forest_config_from_dict(self._forest_config, geo_converter=geo_converter)
            glades = tuple(forest_cfg.glades or ())
        except Exception as exc:
            self._warn(f"[Spawner] Failed to read forest glades for spawn placement: {exc}")

        return SpawnContext(
            pegasus_interface=self._pegasus_interface,
            terrain_config=self._terrain_config,
            warn=self._warn,
            info=self._info,
            geo_converter=geo_converter,
            glades=glades,
        )

    def build_geo_converter(self):
        geo_converter = None
        try:
            tc = self._terrain_config
            stage = omni.usd.get_context().get_stage()
            terrain_path = tc.get("prim_path", "/World/Terrain")
            geo_cfg = GeoRefConfig(
                origin_lat=float(tc["lat"]),
                origin_lon=float(tc["lon"]),
                origin_alt=float(tc.get("origin_alt", 0.0)),
                yaw_deg=float(tc.get("yaw_deg", 0.0)),
                use_utm=bool(tc.get("use_utm", True)),
            )
            origin_is_center = bool(tc.get("origin_is_center", False))
            terrain_xy_offset_m = (
                0.0,
                0.0,
                0.0,
            ) if origin_is_center else (
                float(tc["aoi_length_m"]) / 2.0,
                float(tc["aoi_width_m"]) / 2.0,
                0.0,
            )
            geo_converter = TerrainGeoConverter(
                stage=stage,
                terrain_prim_path=terrain_path,
                cfg=geo_cfg,
                # Config lat/lon are the AOI centre. Terrain-local (0,0) is the
                # south-west mesh corner unless origin_is_center says otherwise.
                terrain_xy_offset_m=terrain_xy_offset_m,
            )
            if geo_converter.utm_error:
                self._warn(f"[Spawner] GeoRef UTM unavailable; falling back to spherical: {geo_converter.utm_error}")
            elif geo_converter.uses_utm and geo_converter.utm_epsg:
                self._info(f"[Spawner] GeoRef using {geo_converter.utm_epsg}")
            self._info(f"[Spawner] GeoRef origin: ({geo_cfg.origin_lat}, {geo_cfg.origin_lon})")
        except Exception as exc:
            self._warn(f"[Spawner] Failed to build TerrainGeoConverter: {exc}")
        return geo_converter
