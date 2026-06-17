from dataclasses import dataclass, field
import math
from typing import Any, Callable, Dict, Optional

from pxr import UsdGeom

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from ..utils.position_helper import snap_to_terrain as _snap_to_terrain
from ..core.geo_ref import TerrainGeoConverter


@dataclass
class SpawnContext:
    pegasus_interface: PegasusInterface
    terrain_config: Dict
    warn: Callable[[str], None]
    info: Callable[[str], None]
    geo_converter: Optional[TerrainGeoConverter] = field(default=None)
    glades: tuple[Any, ...] = field(default_factory=tuple)
    runtime: bool = False
    _glade_spawn_counts: Dict[int, int] = field(default_factory=dict)
    _next_glade_index: int = 0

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

    def _stage_units_per_meter(self) -> float:
        try:
            meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(self.stage) or 0.01)
        except Exception:
            meters_per_unit = 0.01
        return 1.0 / max(meters_per_unit, 1e-9)

    def gps_to_local(self, lat: float, lon: float, alt: float = 0.0) -> list[float]:
        """Convert GPS (lat, lon, alt) to terrain-local stage coordinates [x, y, z].

        Returns [x, y, z] in terrain-local stage units. Falls back to [0, 0, alt]
        if no geo_converter is available.
        """
        lat = self._require_finite(lat, 'lat')
        lon = self._require_finite(lon, 'lon')
        alt = self._require_finite(alt, 'alt')
        if self.geo_converter is None:
            self.warn('[SpawnContext] No geo_converter; returning raw alt as z')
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
                '[SpawnContext] gps_to_terrain produced non-finite coordinates: '
                f'({x!r}, {y!r}, {z!r})'
            )
        return [x, y, z]

    def gps_entry_to_local(
        self,
        entry: Any,
        default_alt: float = 0.0,
        label: Optional[str] = None,
    ) -> list[float]:
        """Convert a GPS entry (dict or list) into terrain-local stage coordinates [x, y, z]."""
        if isinstance(entry, dict):
            lat = entry.get('lat')
            lon = entry.get('lon')
            alt = entry.get('alt', default_alt)
        else:
            lat = entry[0]
            lon = entry[1]
            alt = entry[2] if len(entry) > 2 else default_alt
        lat_f = self._require_finite(lat, f"{label} lat" if label else 'lat')
        lon_f = self._require_finite(lon, f"{label} lon" if label else 'lon')
        alt_f = self._require_finite(alt, f"{label} alt" if label else 'alt')
        position = self.gps_to_local(lat_f, lon_f, alt_f)
        if label:
            self.info(
                f"[SpawnContext] {label}: GPS ({lat_f:.6f}, {lon_f:.6f}, {alt_f:.2f}) "
                f"-> terrain ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
        return position

    def use_gps_positions(self) -> bool:
        return bool(self.terrain_config.get('use_gps_positions', False))

    def resolve_position(
        self,
        cfg: Dict[str, Any],
        *,
        default_key: str,
        default_pos: Optional[list[float]] = None,
        default_alt: float = 0.0,
        label: Optional[str] = None,
    ) -> list[float]:
        """Resolve a config position, preferring GPS when enabled and available."""
        if default_pos is None:
            default_pos = [0.0, 0.0, 0.0]
        position = list(cfg.get(default_key, default_pos))
        has_gps = 'lat' in cfg and 'lon' in cfg
        if self.use_gps_positions() and has_gps and self.geo_converter is not None:
            if label is None:
                label = cfg.get('stage_prefix') or cfg.get('name') or default_key
            alt_fallback = position[2] if len(position) > 2 else default_alt
            return self.gps_entry_to_local(cfg, default_alt=alt_fallback, label=label)
        return position

    def gps_targets_to_local(self, targets_gps: list[Any], *, label_prefix: str) -> list[list[float]]:
        """Convert a list of GPS target entries to terrain-local positions."""
        targets = []
        for idx, target in enumerate(targets_gps):
            label = f"{label_prefix} target[{idx}]"
            targets.append(self.gps_entry_to_local(target, label=label))
        return targets

    def place_in_glade(
        self,
        position: list[float],
        *,
        enabled: bool = True,
        label: Optional[str] = None,
    ) -> list[float]:
        """Move a spawn position into a shared glade slot to avoid vegetation.

        Spawns are distributed across glades round-robin, and each glade uses a
        simple ring layout so drones/people/carters do not stack on each other.
        """
        if not enabled or not self.glades:
            return list(position)

        z = float(position[2]) if len(position) > 2 else 0.0
        glade_idx = self._next_glade_index % len(self.glades)
        self._next_glade_index += 1

        glade = self.glades[glade_idx]
        cx = float(glade.center_xy_m[0])
        cy = float(glade.center_xy_m[1])
        radius = float(glade.radius_m)
        slot = self._glade_spawn_counts.get(glade_idx, 0)
        self._glade_spawn_counts[glade_idx] = slot + 1

        usable_radius = max(0.5, radius - 0.9)
        ring_index = 0
        slot_in_ring = slot
        slots_this_ring = 6
        while slot_in_ring >= slots_this_ring:
            slot_in_ring -= slots_this_ring
            ring_index += 1
            slots_this_ring = 6 + ring_index * 4

        ring_fraction = min(0.85, 0.4 + 0.2 * ring_index)
        r = max(0.75, usable_radius * ring_fraction)
        theta = (2.0 * math.pi * slot_in_ring / max(1, slots_this_ring)) + (glade_idx * 0.35)
        nx = cx + r * math.cos(theta)
        ny = cy + r * math.sin(theta)

        if label:
            self.info(
                f"[SpawnContext] {label}: moved spawn into glade[{glade_idx}] "
                f"center=({cx:.2f}, {cy:.2f}) radius={radius:.2f} "
                f"slot={slot} -> ({nx:.2f}, {ny:.2f}, {z:.2f})"
            )
        return [nx, ny, z]

    def snap_to_terrain(
        self,
        position: list[float],
        *,
        terrain_path: Optional[str] = None,
        z_offset: float = 0.0,
        min_clearance: Optional[float] = None,
    ) -> tuple[list[float], Any]:
        if terrain_path is None:
            terrain_path = self.terrain_config.get('prim_path', self.terrain_config.get('terrain_path', '/World/Terrain'))
        pos, normal = _snap_to_terrain(self.stage, terrain_path, position, z_offset=z_offset)
        if min_clearance is not None:
            clearance_u = float(min_clearance) * self._stage_units_per_meter()
            pos = [
                float(position[0]),
                float(position[1]),
                max(float(position[2]), float(pos[2]) + clearance_u),
            ]
        return pos, normal

    def local_to_gps(self, x: float, y: float, z: float = 0.0) -> tuple[float, float, float]:
        """Convert terrain-local stage coordinates [x, y, z] back to GPS (lat, lon, alt)."""
        if self.geo_converter is None:
            self.warn('[SpawnContext] No geo_converter; returning origin')
            cfg = self.terrain_config or {}
            return (cfg.get('lat', 0.0), cfg.get('lon', 0.0), z)
        return self.geo_converter.terrain_to_gps(x, y, z)
