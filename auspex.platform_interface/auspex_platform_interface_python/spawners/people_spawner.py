from pxr import Sdf

import omni.kit.app

from .base import BaseSpawner
from ..objects.people import Person
from ..objects.people_controller import SimplePeopleController


class PeopleSpawner(BaseSpawner):
    def __init__(self, people_configs, terrain_config):
        self._people_configs = people_configs or []
        self._terrain_config = terrain_config or {}
        self.spawned = []

    def _resolve_position(self, cfg, ctx):
        label = f"PeopleSpawner {cfg.get('stage_prefix','?')}"
        return ctx.resolve_position(
            cfg,
            default_key="init_pos",
            default_pos=[0.0, 0.0, 0.0],
            default_alt=0.0,
            label=label,
        )

    async def spawn(self, ctx):
        ctx.warn(f"Spawning {len(self._people_configs)} people")
        for person_cfg in self._people_configs:
            stage_prefix = person_cfg.get("stage_prefix")
            position = self._resolve_position(person_cfg, ctx)
            position = ctx.place_in_glade(
                position,
                enabled=bool(person_cfg.get("spawn_in_glade", True)),
                label=f"PeopleSpawner {stage_prefix or '?'}",
            )

            position, _ = ctx.snap_to_terrain(position)

            character_name = person_cfg.get("character_name", None)
            controller = SimplePeopleController(
                clearance_m=float(person_cfg.get("clearance_m", 0.5)),
                agent_radius_m=float(person_cfg.get("agent_radius_m", 0.35)),
            )
            person = Person(
                stage_prefix=stage_prefix,
                character_name=character_name,
                init_pos=position,
                init_yaw=person_cfg.get("init_yaw", 0.0),
                controller=controller,
                ros_topic_identifier=person_cfg.get("ros_topic_identifier"),
                pose_topic=person_cfg.get("pose_topic"),
                set_target_topic=person_cfg.get("set_target_topic"),
            )
            self.spawned.append(person)

            targets = person_cfg.get("targets")
            targets_gps = person_cfg.get("targets_gps")
            if targets_gps and ctx.geo_converter is not None:
                try:
                    targets = ctx.gps_targets_to_local(
                        targets_gps,
                        label_prefix=f"PeopleSpawner {stage_prefix or '?'}",
                    )
                except Exception as e:
                    ctx.warn(f"[PeopleSpawner] Failed to convert targets_gps: {e}")
            if targets:
                loop = bool(person_cfg.get("loop", True))
                speed = person_cfg.get("speed", 1.0)
                controller.set_targets(targets, loop=loop, speed=speed)

        self._save_spawned_paths([getattr(p, "_stage_prefix", "") for p in self.spawned if getattr(p, "_stage_prefix", None)])
        if getattr(ctx, "runtime", False):
            await omni.kit.app.get_app().next_update_async()
        else:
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
