from .base import BaseSpawner
from ..objects.drone import Drone
from ..utils.position_helper import snap_to_terrain


class DroneSpawner(BaseSpawner):
    def __init__(self, drone_configs, px4_dir, terrain_config=None):
        self._drone_configs = drone_configs or []
        self._px4_dir = px4_dir
        self._terrain_config = terrain_config or {}
        self.spawned = []

    def _resolve_position(self, cfg, ctx):
        """Resolve the drone's spawn position.

        Priority:
          1. If ``lat`` / ``lon`` keys are present **and** a geo_converter is
             available, convert GPS -> terrain-local XYZ.
          2. Otherwise fall back to the raw ``position`` list.
        """
        has_gps = "lat" in cfg and "lon" in cfg
        if has_gps and ctx.geo_converter is not None:
            lat = float(cfg["lat"])
            lon = float(cfg["lon"])
            alt = float(cfg.get("alt", 0.0))
            position = ctx.gps_to_local(lat, lon, alt)
            ctx.info(
                f"[DroneSpawner] {cfg.get('name','?')}: GPS ({lat:.6f}, {lon:.6f}) "
                f"-> terrain ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
        else:
            position = list(cfg.get("position", [0.0, 0.0, 0.0]))
        return position

    async def spawn(self, ctx):
        if not self._drone_configs:
            return

        ctx.warn(f"Spawning {len(self._drone_configs)} drones")
        for drone_cfg in self._drone_configs:
            cfg = dict(drone_cfg or {})
            position = self._resolve_position(cfg, ctx)
            try:
                terrain_path = self._terrain_config.get("terrain_path", "/World/Terrain")
                min_clearance = float(cfg.get("min_clearance_m", 1.0))
                terrain_pos, _ = snap_to_terrain(ctx.stage, terrain_path, position, z_offset=0.0)
                if terrain_pos is not None:
                    position = [
                        float(position[0]),
                        float(position[1]),
                        max(float(position[2]), float(terrain_pos[2]) + min_clearance),
                    ]
            except Exception:
                pass

            cfg["position"] = position

            # Attach resolved GPS coordinates for PX4 home position
            if ctx.geo_converter is not None:
                gps = ctx.local_to_gps(position[0], position[1], position[2])
                cfg["home_lat"] = gps[0]
                cfg["home_lon"] = gps[1]
                cfg["home_alt"] = gps[2]

            drone = Drone(
                pegasus_interface=ctx.pegasus_interface,
                px4_dir=self._px4_dir,
                drone_config=cfg,
            )
            self.spawned.append(drone)
        self._save_spawned_paths([d._drone_prim for d in self.spawned])
        await ctx.world.reset_async()

        # Attach sensors AFTER world reset so render products are ready
        for drone in self.spawned:
            try:
                await drone.attach_sensors_async()
            except Exception as e:
                ctx.warn(f"Failed to attach sensors for {drone._drone_name}: {e}")


    async def cleanup(self, ctx):
        for drone in self.spawned:
            try:
                if hasattr(drone, "destroy"):
                    drone.destroy()
                    continue
                cleanup = getattr(drone, "cleanup", None)
                if callable(cleanup):
                    result = cleanup()
                    if hasattr(result, "__await__"):
                        await result
            except Exception:
                pass
        self.spawned = []

    def clear(self, ctx):
        for drone in self.spawned:
            try:
                if hasattr(drone, "destroy"):
                    drone.destroy()
                    continue
                cleanup = getattr(drone, "cleanup", None)
                if callable(cleanup):
                    cleanup()
            except Exception:
                pass
        self.spawned = []
        self._clear_spawned_paths()
