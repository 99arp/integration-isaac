import math
from dataclasses import dataclass

from pxr import Gf, UsdGeom


def utm_epsg_from_lonlat(lon: float, lat: float) -> str:
    zone = int((float(lon) + 180.0) // 6) + 1
    return f"EPSG:{326 if float(lat) >= 0 else 327}{zone:02d}"


@dataclass
class GeoRefConfig:
    # GPS anchor used by the terrain conversion model.
    # In this codebase, this is the AOI centre; terrain-local (0,0)
    # may be elsewhere depending on terrain_xy_offset_m.
    origin_lat: float
    origin_lon: float
    origin_alt: float = 0.0

    # yaw_deg defines how terrain axes relate to ENU
    # yaw_deg = 0 => terrain +X = East, +Y = North
    yaw_deg: float = 0.0

    # small-area conversion is fine for your 500m AOI
    earth_radius_m: float = 6378137.0  # WGS84-ish
    # Prefer UTM-based conversion when available (matches terrain generation).
    use_utm: bool = False


class TerrainGeoConverter:
    """
    Converts GPS <-> terrain-local stage coordinates.

    Definitions:
      - ENU: East, North, Up (meters)
      - terrain-local: terrain coordinates in the current stage's units
      - terrain_xy_offset_m: terrain-local coordinates, in meters, of the
        GPS anchor defined by GeoRefConfig.origin_lat/origin_lon/origin_alt

    yaw convention (important):
      ENU = Rz(yaw) * TERRAIN
      => TERRAIN = Rz(-yaw) * ENU
    So yaw_deg=0 means terrain axes already match ENU.
    """

    def __init__(self, stage, terrain_prim_path: str, cfg: GeoRefConfig, terrain_xy_offset_m=(0.0, 0.0, 0.0)):
        self._stage = stage
        self._terrain_path = terrain_prim_path
        self._cfg = cfg
        self._offset = Gf.Vec3d(*terrain_xy_offset_m)

        self._lat0 = float(cfg.origin_lat)
        self._lon0 = float(cfg.origin_lon)
        self._alt0 = float(cfg.origin_alt)

        self._yaw = math.radians(float(cfg.yaw_deg))
        c = math.cos(self._yaw)
        s = math.sin(self._yaw)

        # Rz(yaw)
        self._R_terrain_to_enu = (
            (c, -s, 0.0),
            (s, c, 0.0),
            (0.0, 0.0, 1.0),
        )
        # Rz(-yaw) = transpose for pure rotation
        self._R_enu_to_terrain = (
            (c, s, 0.0),
            (-s, c, 0.0),
            (0.0, 0.0, 1.0),
        )

        self._use_utm = False
        self._utm_error = None
        self._utm_fwd = None
        self._utm_inv = None
        self._utm_origin = None
        self._utm_epsg = None
        if bool(getattr(cfg, 'use_utm', False)):
            try:
                from pyproj import CRS, Transformer

                self._utm_epsg = utm_epsg_from_lonlat(self._lon0, self._lat0)
                wgs84 = CRS.from_epsg(4326)
                utm = CRS.from_string(self._utm_epsg)
                self._utm_fwd = Transformer.from_crs(wgs84, utm, always_xy=True)
                self._utm_inv = Transformer.from_crs(utm, wgs84, always_xy=True)
                self._utm_origin = self._utm_fwd.transform(self._lon0, self._lat0)
                self._use_utm = True
            except Exception as e:
                self._utm_error = str(e)

        self._xform_cache = UsdGeom.XformCache()

    def _matvec(self, R, v: Gf.Vec3d) -> Gf.Vec3d:
        return Gf.Vec3d(
            R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
        )

    def _meters_per_unit(self) -> float:
        try:
            return float(UsdGeom.GetStageMetersPerUnit(self._stage) or 0.01)
        except Exception:
            return 0.01

    def _units_per_meter(self) -> float:
        return 1.0 / max(self._meters_per_unit(), 1e-9)

    def _meters_to_stage(self, p_meters: Gf.Vec3d) -> Gf.Vec3d:
        scale = self._units_per_meter()
        return Gf.Vec3d(p_meters[0] * scale, p_meters[1] * scale, p_meters[2] * scale)

    def _stage_to_meters(self, p_stage: Gf.Vec3d) -> Gf.Vec3d:
        scale = self._meters_per_unit()
        return Gf.Vec3d(p_stage[0] * scale, p_stage[1] * scale, p_stage[2] * scale)

    # -------- GPS <-> ENU meters (relative to origin) --------
    def gps_to_enu(self, lat: float, lon: float, alt: float | None = None) -> Gf.Vec3d:
        if alt is None:
            alt = self._alt0

        if self._use_utm and self._utm_fwd is not None and self._utm_origin is not None:
            x, y = self._utm_fwd.transform(float(lon), float(lat))
            east = x - self._utm_origin[0]
            north = y - self._utm_origin[1]
            up = float(alt) - self._alt0
            return Gf.Vec3d(east, north, up)

        dlat = math.radians(float(lat) - self._lat0)
        dlon = math.radians(float(lon) - self._lon0)
        lat0r = math.radians(self._lat0)

        north = dlat * self._cfg.earth_radius_m
        east = dlon * self._cfg.earth_radius_m * math.cos(lat0r)
        up = float(alt) - self._alt0
        return Gf.Vec3d(east, north, up)

    def enu_to_gps(self, e: float, n: float, u: float = 0.0) -> tuple[float, float, float]:
        if self._use_utm and self._utm_inv is not None and self._utm_origin is not None:
            x = self._utm_origin[0] + float(e)
            y = self._utm_origin[1] + float(n)
            lon, lat = self._utm_inv.transform(x, y)
            alt = self._alt0 + float(u)
            return (float(lat), float(lon), float(alt))

        lat0r = math.radians(self._lat0)
        lat = self._lat0 + math.degrees(float(n) / self._cfg.earth_radius_m)
        lon = self._lon0 + math.degrees(float(e) / (self._cfg.earth_radius_m * math.cos(lat0r)))
        alt = self._alt0 + float(u)
        return (lat, lon, alt)

    @property
    def uses_utm(self) -> bool:
        return bool(self._use_utm)

    @property
    def utm_error(self) -> str | None:
        return self._utm_error

    @property
    def utm_epsg(self) -> str | None:
        return self._utm_epsg

    # -------- ENU meters <-> TERRAIN stage coordinates --------
    def gps_to_terrain(self, lat: float, lon: float, alt: float | None = None) -> Gf.Vec3d:
        enu = self.gps_to_enu(lat, lon, alt)
        terrain_m = self._matvec(self._R_enu_to_terrain, enu) + self._offset
        return self._meters_to_stage(terrain_m)

    def terrain_to_gps(self, x: float, y: float, z: float = 0.0) -> tuple[float, float, float]:
        terrain_m = self._stage_to_meters(Gf.Vec3d(float(x), float(y), float(z))) - self._offset
        enu = self._matvec(self._R_terrain_to_enu, terrain_m)
        return self.enu_to_gps(enu[0], enu[1], enu[2])

    # -------- TERRAIN <-> WORLD using the terrain prim transform --------
    def terrain_to_world(self, p_terrain: Gf.Vec3d) -> Gf.Vec3d:
        prim = self._stage.GetPrimAtPath(self._terrain_path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"Invalid terrain prim: {self._terrain_path}")

        M = self._xform_cache.GetLocalToWorldTransform(prim)
        return M.Transform(p_terrain)

    def world_to_terrain(self, p_world: Gf.Vec3d) -> Gf.Vec3d:
        prim = self._stage.GetPrimAtPath(self._terrain_path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"Invalid terrain prim: {self._terrain_path}")

        M = self._xform_cache.GetLocalToWorldTransform(prim)
        Minv = M.GetInverse()
        return Minv.Transform(p_world)

    def gps_to_world(self, lat: float, lon: float, alt: float | None = None) -> Gf.Vec3d:
        p_terrain = self.gps_to_terrain(lat, lon, alt)
        return self.terrain_to_world(p_terrain)

    def world_to_gps(self, xw: float, yw: float, zw: float = 0.0) -> tuple[float, float, float]:
        p_terrain = self.world_to_terrain(Gf.Vec3d(xw, yw, zw))
        return self.terrain_to_gps(p_terrain[0], p_terrain[1], p_terrain[2])
