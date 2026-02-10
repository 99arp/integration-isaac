from pxr import Sdf

from .base import BaseSpawner
from ..objects.carter import CarterRobot
from ..objects.carter_controller import SimpleCarterController
from ..utils.position_helper import snap_to_terrain


class CarterSpawner(BaseSpawner):
    def __init__(self, carter_configs, terrain_config):
        self._carter_configs = carter_configs or []
        self._terrain_config = terrain_config or {}
        self.spawned = []

    async def spawn(self, ctx):
        if not self._carter_configs:
            return

        ctx.warn(f"Spawning {len(self._carter_configs)} carters")
        for carter_cfg in self._carter_configs:
            stage_prefix = carter_cfg.get("stage_prefix")
            position = carter_cfg.get("init_pos", [0.0, 0.0, 0.0])

            # TODO: snap does not work yet. Right now, we offset by 1m to avoid collision.
            position, normal = snap_to_terrain(
                ctx.stage,
                self._terrain_config.get("terrain_path", "/World/Terrain"),
                position,
                z_offset=0.2,
            )
            yaw = carter_cfg.get("init_yaw", 0.0)
            usd_path = carter_cfg.get("usd_path")

            controller = SimpleCarterController(default_speed=carter_cfg.get("speed", 1.0))
            robot = CarterRobot(
                stage_prefix=stage_prefix,
                init_pos=position,
                init_yaw=yaw,
                usd_path=usd_path,
                controller=controller,
                max_linear_speed=carter_cfg.get("max_linear_speed", 1.0),
                max_angular_speed=carter_cfg.get("max_angular_speed", 2.0),
                arrival_tolerance=carter_cfg.get("arrival_tolerance", 0.2),
            )
            self.spawned.append(robot)

            targets = carter_cfg.get("targets")
            if targets:
                loop = bool(carter_cfg.get("loop", True))
                speed = carter_cfg.get("speed", 1.0)
                controller.set_targets(targets, loop=loop, speed=speed)

        self._save_spawned_paths([getattr(r, "_prim_path", "") for r in self.spawned if getattr(r, "_prim_path", None)])
        await ctx.world.reset_async()

    def clear(self, ctx):
        for robot in self.spawned:
            prim_path = getattr(robot, "_prim_path", None)
            if prim_path:
                try:
                    cb_update = f"{prim_path}/update"
                    if ctx.world.physics_callback_exists(cb_update):
                        ctx.world.remove_physics_callback(cb_update)
                except Exception:
                    pass
                try:
                    ctx.stage.RemovePrim(Sdf.Path(prim_path))
                except Exception:
                    pass
        self.spawned = []
        self._clear_spawned_paths()
