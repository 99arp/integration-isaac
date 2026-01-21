import math
from dataclasses import dataclass
from pxr import UsdGeom, Gf

@dataclass
class GeoRefConfig:
    # GPS anchor for terrain-local (0,0,0)
    origin_lat: float
    origin_lon: float
    origin_alt: float = 0.0

    # yaw_deg defines how terrain axes relate to ENU
    # yaw_deg = 0 => terrain +X = East, +Y = North
    yaw_deg: float = 0.0

    # small-area conversion is fine for your 500m AOI
    earth_radius_m: float = 6378137.0  # WGS84-ish

class TerrainGeoConverter:
    """
    Converts GPS <-> terrain-local meters.
    Optionally converts to world meters using the terrain prim transform.

    Definitions:
      - ENU: East, North, Up (meters)
      - terrain-local: your desired "terrain coordinates"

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
            (s,  c, 0.0),
            (0.0, 0.0, 1.0),
        )
        # Rz(-yaw) = transpose for pure rotation
        self._R_enu_to_terrain = (
            (c,  s, 0.0),
            (-s, c, 0.0),
            (0.0, 0.0, 1.0),
        )

        self._xform_cache = UsdGeom.XformCache()

    def _matvec(self, R, v: Gf.Vec3d) -> Gf.Vec3d:
        return Gf.Vec3d(
            R[0][0]*v[0] + R[0][1]*v[1] + R[0][2]*v[2],
            R[1][0]*v[0] + R[1][1]*v[1] + R[1][2]*v[2],
            R[2][0]*v[0] + R[2][1]*v[1] + R[2][2]*v[2],
        )

    # -------- GPS <-> ENU meters (relative to origin) --------
    def gps_to_enu(self, lat: float, lon: float, alt: float | None = None) -> Gf.Vec3d:
        if alt is None:
            alt = self._alt0

        dlat = math.radians(float(lat) - self._lat0)
        dlon = math.radians(float(lon) - self._lon0)
        lat0r = math.radians(self._lat0)

        north = dlat * self._cfg.earth_radius_m
        east  = dlon * self._cfg.earth_radius_m * math.cos(lat0r)
        up    = float(alt) - self._alt0
        return Gf.Vec3d(east, north, up)

    def enu_to_gps(self, e: float, n: float, u: float = 0.0) -> tuple[float, float, float]:
        lat0r = math.radians(self._lat0)
        lat = self._lat0 + math.degrees(float(n) / self._cfg.earth_radius_m)
        lon = self._lon0 + math.degrees(float(e) / (self._cfg.earth_radius_m * math.cos(lat0r)))
        alt = self._alt0 + float(u)
        return (lat, lon, alt)

    # -------- ENU <-> TERRAIN (your coordinates) --------
    def gps_to_terrain(self, lat: float, lon: float, alt: float | None = None) -> Gf.Vec3d:
        enu = self.gps_to_enu(lat, lon, alt)
        terrain = self._matvec(self._R_enu_to_terrain, enu)
        return terrain + self._offset

    def terrain_to_gps(self, x: float, y: float, z: float = 0.0) -> tuple[float, float, float]:
        terrain = Gf.Vec3d(float(x), float(y), float(z)) - self._offset
        enu = self._matvec(self._R_terrain_to_enu, terrain)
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
