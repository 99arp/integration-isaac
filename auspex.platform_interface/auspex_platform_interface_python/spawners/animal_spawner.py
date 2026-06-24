from pxr import Sdf

from .base import BaseSpawner
from ..objects.animal import Animal


class AnimalSpawner(BaseSpawner):
    """Places static animal USD props at configured coordinates.

    Each config entry needs at minimum a ``stage_prefix`` and a ``usd_path``.
    Position comes from ``init_pos`` ([x, y, z] in terrain-local meters) or,
    when GPS positioning is enabled, from ``lat``/``lon``/``alt``.
    """

    def __init__(self, animal_configs, terrain_config):
        self._animal_configs = animal_configs or []
        self._terrain_config = terrain_config or {}
        self.spawned = []

    def _resolve_position(self, cfg, ctx):
        label = f"AnimalSpawner {cfg.get('stage_prefix', '?')}"
        return ctx.resolve_position(
            cfg,
            default_key="init_pos",
            default_pos=[0.0, 0.0, 0.0],
            default_alt=0.0,
            label=label,
        )

    async def spawn(self, ctx):
        if not self._animal_configs:
            return

        ctx.warn(f"Spawning {len(self._animal_configs)} animals")
        for cfg in self._animal_configs:
            stage_prefix = cfg.get("stage_prefix")
            usd_path = cfg.get("usd_path")
            if not usd_path:
                ctx.warn(f"[AnimalSpawner] {stage_prefix}: no usd_path, skipping")
                continue

            position = self._resolve_position(cfg, ctx)
            position = ctx.place_in_glade(
                position,
                enabled=bool(cfg.get("spawn_in_glade", False)),
                label=f"AnimalSpawner {stage_prefix or '?'}",
            )

            # Drop the animal's feet onto the terrain surface.
            if bool(cfg.get("snap_to_terrain", True)):
                position, _ = ctx.snap_to_terrain(
                    position, z_offset=float(cfg.get("z_offset_m", 0.0))
                )
            ctx.info(
                f"[AnimalSpawner] {stage_prefix}: spawn position "
                f"({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )

            animal = Animal(
                stage_prefix=stage_prefix,
                usd_path=usd_path,
                init_pos=position,
                init_yaw=float(cfg.get("init_yaw", 0.0)),
                scale=float(cfg.get("scale", 1.0)),
                target_height_m=cfg.get("target_height_m"),
                target_length_m=cfg.get("target_length_m"),
                source_up_axis=cfg.get("source_up_axis", "Y"),
                publish_pose_ros=bool(cfg.get("publish_pose_ros", False)),
                ros_topic_identifier=cfg.get("ros_topic_identifier"),
                pose_topic=cfg.get("pose_topic"),
                pose_frame_id=cfg.get("pose_frame_id", "world"),
                pose_publish_hz=float(cfg.get("pose_publish_hz", 10.0)),
            )
            self.spawned.append(animal)

        self._save_spawned_paths(
            [getattr(a, "_prim_path", "") for a in self.spawned if getattr(a, "_prim_path", None)]
        )

    def clear(self, ctx):
        for animal in self.spawned:
            try:
                animal.cleanup()
            except Exception:
                pass
            prim_path = getattr(animal, "_prim_path", None)
            if prim_path:
                try:
                    ctx.stage.RemovePrim(Sdf.Path(prim_path))
                except Exception:
                    pass
        self.spawned = []
        self._clear_spawned_paths()
