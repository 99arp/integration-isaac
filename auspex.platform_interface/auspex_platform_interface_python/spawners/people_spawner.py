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

    async def spawn(self, ctx):
        ctx.warn(f"Spawning {len(self._people_configs)} people")
        for person_cfg in self._people_configs:
            stage_prefix = person_cfg.get("stage_prefix")
            position = person_cfg.get("init_pos", [0.0, 0.0, 0.0])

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
