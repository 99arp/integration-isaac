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

    def _resolve_position(self, cfg, ctx):
        position = list(cfg.get("init_pos", [0.0, 0.0, 0.0]))
        use_gps = bool(self._terrain_config.get("use_gps_positions", False))
        has_gps = "lat" in cfg and "lon" in cfg
        if use_gps and has_gps and ctx.geo_converter is not None:
            lat = float(cfg["lat"])
            lon = float(cfg["lon"])
            alt = float(cfg.get("alt", position[2] if len(position) > 2 else 0.0))
            position = ctx.gps_to_local(lat, lon, alt)
            ctx.info(
                f"[CarterSpawner] {cfg.get('stage_prefix','?')}: GPS ({lat:.6f}, {lon:.6f}) "
                f"-> terrain ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
        return position

    async def spawn(self, ctx):
        if not self._carter_configs:
            return

        ctx.warn(f"Spawning {len(self._carter_configs)} carters")
        for carter_cfg in self._carter_configs:
            stage_prefix = carter_cfg.get("stage_prefix")
            position = self._resolve_position(carter_cfg, ctx)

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
            targets_gps = carter_cfg.get("targets_gps")
            if targets_gps and ctx.geo_converter is not None:
                try:
                    targets = []
                    for idx, target in enumerate(targets_gps):
                        label = f"CarterSpawner {stage_prefix or '?'} target[{idx}]"
                        targets.append(ctx.gps_entry_to_local(target, label=label))
                except Exception as e:
                    ctx.warn(f"[CarterSpawner] Failed to convert targets_gps: {e}")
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
