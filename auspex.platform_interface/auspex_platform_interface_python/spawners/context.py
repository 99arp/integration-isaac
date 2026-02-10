from dataclasses import dataclass, field
from typing import Callable, Dict, Optional

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from ..core.geo_ref import TerrainGeoConverter


@dataclass
class SpawnContext:
    pegasus_interface: PegasusInterface
    terrain_config: Dict
    warn: Callable[[str], None]
    info: Callable[[str], None]
    geo_converter: Optional[TerrainGeoConverter] = field(default=None)

    @property
    def world(self):
        return self.pegasus_interface.world

    @property
    def stage(self):
        return self.pegasus_interface.world.stage

    def gps_to_local(self, lat: float, lon: float, alt: float = 0.0) -> list[float]:
        """Convert GPS (lat, lon, alt) to terrain-local [x, y, z].

        Returns [x, y, z] in terrain-local metres.  Falls back to [0, 0, alt]
        if no geo_converter is available.
        """
        if self.geo_converter is None:
            self.warn("[SpawnContext] No geo_converter; returning raw alt as z")
            return [0.0, 0.0, alt]
        p = self.geo_converter.gps_to_terrain(lat, lon, alt)
        return [float(p[0]), float(p[1]), float(p[2])]

    def local_to_gps(self, x: float, y: float, z: float = 0.0) -> tuple[float, float, float]:
        """Convert terrain-local [x, y, z] back to GPS (lat, lon, alt)."""
        if self.geo_converter is None:
            self.warn("[SpawnContext] No geo_converter; returning origin")
            cfg = self.terrain_config or {}
            return (cfg.get("lat", 0.0), cfg.get("lon", 0.0), z)
        return self.geo_converter.terrain_to_gps(x, y, z)
