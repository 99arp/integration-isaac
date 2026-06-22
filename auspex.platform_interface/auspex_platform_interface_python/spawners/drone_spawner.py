from .base import BaseSpawner
from ..objects.drone import Drone

import omni.kit.app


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
        label = f"DroneSpawner {cfg.get('name','?')}"
        return ctx.resolve_position(
            cfg,
            default_key="position",
            default_pos=[0.0, 0.0, 0.0],
            default_alt=0.0,
            label=label,
        )

    async def spawn(self, ctx):
        if not self._drone_configs:
            return

        ctx.warn(f"Spawning {len(self._drone_configs)} drones")
        new_drones = []
        for drone_cfg in self._drone_configs:
            cfg = dict(drone_cfg or {})
            position = self._resolve_position(cfg, ctx)
            position = ctx.place_in_glade(
                position,
                enabled=bool(cfg.get("spawn_in_glade", True)),
                label=f"DroneSpawner {cfg.get('name', '?')}",
            )
            try:
                min_clearance = float(cfg.get("min_clearance_m", 1.0))
                position, _ = ctx.snap_to_terrain(position, min_clearance=min_clearance)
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
            new_drones.append(drone)
        self._save_spawned_paths([d._drone_prim for d in self.spawned])
        # Keep static startup on the same path as /world_manager spawn:
        # the scene was already reset before agent spawning, and resetting
        # again after adding the vehicle can break the Pegasus/PX4 handshake.
        await omni.kit.app.get_app().next_update_async()

        px4_started = False
        for drone in new_drones:
            try:
                start_px4 = getattr(drone, "start_px4", None)
                if callable(start_px4):
                    px4_started = bool(start_px4()) or px4_started
            except Exception as e:
                ctx.warn(f"Failed to launch PX4 for {drone._drone_name}: {e}")
        if px4_started:
            await omni.kit.app.get_app().next_update_async()

        # Attach sensors after reset/next update so render products are ready.
        for drone in new_drones:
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
