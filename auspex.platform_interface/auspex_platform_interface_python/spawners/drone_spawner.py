from .base import BaseSpawner
from ..objects.drone import Drone
from ..utils.position_helper import snap_to_terrain


class DroneSpawner(BaseSpawner):
    def __init__(self, drone_configs, px4_dir, terrain_config=None):
        self._drone_configs = drone_configs or []
        self._px4_dir = px4_dir
        self._terrain_config = terrain_config or {}
        self.spawned = []

    async def spawn(self, ctx):
        if not self._drone_configs:
            return

        ctx.warn(f"Spawning {len(self._drone_configs)} drones")
        for drone_cfg in self._drone_configs:
            cfg = dict(drone_cfg or {})
            position = cfg.get("position", [0.0, 0.0, 0.0])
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
                    cfg["position"] = position
            except Exception:
                pass
            drone = Drone(
                pegasus_interface=ctx.pegasus_interface,
                px4_dir=self._px4_dir,
                drone_config=cfg,
            )
            self.spawned.append(drone)
        self._save_spawned_paths([d._drone_prim for d in self.spawned])
        await ctx.world.reset_async()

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
