from dataclasses import dataclass, field
import math
from typing import Any, Callable, Dict, Optional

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

    def _require_finite(self, value: Any, label: str) -> float:
        try:
            f = float(value)
        except Exception as exc:
            raise ValueError(f"[SpawnContext] {label} must be numeric, got {value!r}") from exc
        if not math.isfinite(f):
            raise ValueError(f"[SpawnContext] {label} must be finite, got {f!r}")
        return f

    def gps_to_local(self, lat: float, lon: float, alt: float = 0.0) -> list[float]:
        """Convert GPS (lat, lon, alt) to terrain-local [x, y, z].

        Returns [x, y, z] in terrain-local metres.  Falls back to [0, 0, alt]
        if no geo_converter is available.
        """
        lat = self._require_finite(lat, "lat")
        lon = self._require_finite(lon, "lon")
        alt = self._require_finite(alt, "alt")
        if self.geo_converter is None:
            self.warn("[SpawnContext] No geo_converter; returning raw alt as z")
            return [0.0, 0.0, alt]
        p = self.geo_converter.gps_to_terrain(lat, lon, alt)
        try:
            x = float(p[0])
            y = float(p[1])
            z = float(p[2])
        except Exception as exc:
            raise ValueError(f"[SpawnContext] gps_to_terrain returned invalid data: {p!r}") from exc
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise ValueError(
                "[SpawnContext] gps_to_terrain produced non-finite coordinates: "
                f"({x!r}, {y!r}, {z!r})"
            )
        return [x, y, z]

    def gps_entry_to_local(
        self,
        entry: Any,
        default_alt: float = 0.0,
        label: Optional[str] = None,
    ) -> list[float]:
        """Convert a GPS entry (dict or list) into terrain-local [x, y, z]."""
        if isinstance(entry, dict):
            lat = entry.get("lat")
            lon = entry.get("lon")
            alt = entry.get("alt", default_alt)
        else:
            lat = entry[0]
            lon = entry[1]
            alt = entry[2] if len(entry) > 2 else default_alt
        lat_f = self._require_finite(lat, f"{label} lat" if label else "lat")
        lon_f = self._require_finite(lon, f"{label} lon" if label else "lon")
        alt_f = self._require_finite(alt, f"{label} alt" if label else "alt")
        position = self.gps_to_local(lat_f, lon_f, alt_f)
        if label:
            self.info(
                f"[SpawnContext] {label}: GPS ({lat_f:.6f}, {lon_f:.6f}, {alt_f:.2f}) "
                f"-> terrain ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
        return position

    def local_to_gps(self, x: float, y: float, z: float = 0.0) -> tuple[float, float, float]:
        """Convert terrain-local [x, y, z] back to GPS (lat, lon, alt)."""
        if self.geo_converter is None:
            self.warn("[SpawnContext] No geo_converter; returning origin")
            cfg = self.terrain_config or {}
            return (cfg.get("lat", 0.0), cfg.get("lon", 0.0), z)
        return self.geo_converter.terrain_to_gps(x, y, z)
