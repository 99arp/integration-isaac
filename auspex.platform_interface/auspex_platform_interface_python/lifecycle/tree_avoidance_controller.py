from __future__ import annotations

from typing import Callable

import omni.usd

from ..core.tree_avoidance import (
    build_tree_field_from_instancer,
    clear_tree_field,
    dump_tree_field,
    set_tree_field,
    tree_field_dump_path,
)
from ..objects.vegetation.forest_config import forest_config_from_dict


class TreeAvoidanceController:
    """Publishes the shared tree obstacle field used by agent controllers."""

    def __init__(
        self,
        *,
        avoidance_config: dict | None,
        forest_config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._avoidance_config = avoidance_config or {}
        self._forest_config = forest_config or {}
        self._warn = warn
        self._info = info

    def clear(self) -> None:
        clear_tree_field()

    def setup(self, ctx) -> None:
        av_cfg = dict(self._avoidance_config)
        if not av_cfg.get("enabled", True):
            self.clear()
            return

        stage = omni.usd.get_context().get_stage()
        try:
            fcfg = forest_config_from_dict(self._forest_config, geo_converter=ctx.geo_converter)
            instancer_path = f"{fcfg.root_path.rstrip('/')}/{fcfg.instancer_path}"
            field = build_tree_field_from_instancer(
                stage,
                instancer_path,
                trunk_radius_m=float(av_cfg.get("trunk_radius_m", 0.45)),
            )
        except Exception as exc:
            self._warn(f"[Spawner] Tree avoidance setup failed; agents use straight paths: {exc}")
            self.clear()
            return

        if field is None or field.count == 0:
            self._info("[Spawner] Tree avoidance: no trees found; agents use straight paths.")
            self.clear()
            return

        set_tree_field(field)
        self._info(f"[Spawner] Tree avoidance active around {field.count} trees.")

        try:
            canopy_range = self._forest_config.get("canopy_height_range_m") or [10.0, 30.0]
            canopy_top = float(canopy_range[-1])
            dump_path = tree_field_dump_path()
            dump_tree_field(
                field,
                dump_path,
                canopy_top_m=canopy_top,
                clearance_m=float(av_cfg.get("drone_clearance_m", 1.5)),
                margin_m=float(av_cfg.get("margin_m", 0.1)),
            )
            self._info(f"[Spawner] Tree field dumped for drone avoidance -> {dump_path}")
        except Exception as exc:
            self._warn(f"[Spawner] Tree field dump failed; drones use straight paths: {exc}")
