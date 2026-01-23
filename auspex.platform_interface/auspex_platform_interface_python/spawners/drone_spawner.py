from .base import BaseSpawner
from ..objects.drone import Drone


class DroneSpawner(BaseSpawner):
    def __init__(self, drone_configs, px4_dir):
        self._drone_configs = drone_configs or []
        self._px4_dir = px4_dir
        self.spawned = []

    async def spawn(self, ctx):
        if not self._drone_configs:
            return

        ctx.warn(f"Spawning {len(self._drone_configs)} drones")
        for drone_cfg in self._drone_configs:
            drone = Drone(
                pegasus_interface=ctx.pegasus_interface,
                px4_dir=self._px4_dir,
                drone_config=drone_cfg,
            )
            self.spawned.append(drone)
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
