from pxr import Sdf

from .base import BaseSpawner
from ..objects.people import Person
from ..objects.people_controller import SimplePeopleController
from ..utils.position_helper import snap_to_terrain


class PeopleSpawner(BaseSpawner):
    def __init__(self, people_configs, terrain_config):
        self._people_configs = people_configs or []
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
                f"[PeopleSpawner] {cfg.get('stage_prefix','?')}: GPS ({lat:.6f}, {lon:.6f}) "
                f"-> terrain ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
        return position

    async def spawn(self, ctx):
        ctx.warn(f"Spawning {len(self._people_configs)} people")
        for person_cfg in self._people_configs:
            stage_prefix = person_cfg.get("stage_prefix")
            position = self._resolve_position(person_cfg, ctx)

            position, normal = snap_to_terrain(
                ctx.stage,
                self._terrain_config.get("terrain_path", "/World/Terrain"),
                position,
            )

            character_name = person_cfg.get("character_name", None)
            controller = SimplePeopleController()
            person = Person(
                stage_prefix=stage_prefix,
                character_name=character_name,
                init_pos=position,
                controller=controller,
            )
            self.spawned.append(person)

            targets = person_cfg.get("targets")
            targets_gps = person_cfg.get("targets_gps")
            if targets_gps and ctx.geo_converter is not None:
                try:
                    targets = []
                    for idx, target in enumerate(targets_gps):
                        label = f"PeopleSpawner {stage_prefix or '?'} target[{idx}]"
                        targets.append(ctx.gps_entry_to_local(target, label=label))
                except Exception as e:
                    ctx.warn(f"[PeopleSpawner] Failed to convert targets_gps: {e}")
            if targets:
                loop = bool(person_cfg.get("loop", True))
                speed = person_cfg.get("speed", 1.0)
                controller.set_targets(targets, loop=loop, speed=speed)

        self._save_spawned_paths([getattr(p, "_stage_prefix", "") for p in self.spawned if getattr(p, "_stage_prefix", None)])
        await ctx.world.reset_async()

    def clear(self, ctx):
        for person in self.spawned:
            try:
                person.stop()
            except Exception:
                pass

            stage_prefix = getattr(person, "_stage_prefix", None)
            if stage_prefix:
                try:
                    cb_state = f"{stage_prefix}/state"
                    cb_update = f"{stage_prefix}/update"
                    cb_timeline = f"{stage_prefix}/start_stop_sim"
                    if ctx.world.physics_callback_exists(cb_state):
                        ctx.world.remove_physics_callback(cb_state)
                    if ctx.world.physics_callback_exists(cb_update):
                        ctx.world.remove_physics_callback(cb_update)
                    if ctx.world.timeline_callback_exists(cb_timeline):
                        ctx.world.remove_timeline_callback(cb_timeline)
                except Exception:
                    pass
                try:
                    ctx.stage.RemovePrim(Sdf.Path(stage_prefix))
                except Exception:
                    pass

        self.spawned = []
        self._clear_spawned_paths()
