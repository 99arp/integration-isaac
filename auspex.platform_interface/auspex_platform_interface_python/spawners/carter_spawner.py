from pxr import Sdf

import omni.kit.app

from .base import BaseSpawner
from ..objects.carter import CarterRobot


class CarterSpawner(BaseSpawner):
    def __init__(self, carter_configs, terrain_config):
        self._carter_configs = carter_configs or []
        self._terrain_config = terrain_config or {}
        self.spawned = []

    def _resolve_position(self, cfg, ctx):
        label = f"CarterSpawner {cfg.get('stage_prefix','?')}"
        return ctx.resolve_position(
            cfg,
            default_key='init_pos',
            default_pos=[0.0, 0.0, 0.0],
            default_alt=0.0,
            label=label,
        )

    async def spawn(self, ctx):
        if not self._carter_configs:
            return

        ctx.warn(f"Spawning {len(self._carter_configs)} carters")
        for carter_cfg in self._carter_configs:
            stage_prefix = carter_cfg.get('stage_prefix')
            position = self._resolve_position(carter_cfg, ctx)
            position = ctx.place_in_glade(
                position,
                enabled=bool(carter_cfg.get("spawn_in_glade", True)),
                label=f"CarterSpawner {stage_prefix or '?'}",
            )

            # Spawn with terrain-relative clearance so the articulation is not born intersecting the mesh.
            min_clearance = float(carter_cfg.get('min_clearance_m', 1.0))
            position, _ = ctx.snap_to_terrain(position, min_clearance=min_clearance)
            ctx.info(
                f"[CarterSpawner] {stage_prefix}: spawn position "
                f"({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
            )
            yaw = carter_cfg.get('init_yaw', 0.0)
            usd_path = carter_cfg.get('usd_path')
            robot = CarterRobot(
                stage_prefix=stage_prefix,
                init_pos=position,
                init_yaw=yaw,
                usd_path=usd_path,
                cmd_vel_topic=carter_cfg.get('cmd_vel_topic', '/cmd_vel'),
                pose_topic=carter_cfg.get('pose_topic'),
                odom_topic=carter_cfg.get('odom_topic'),
                odometry_topic=carter_cfg.get('odometry_topic'),
                odom_matcher_topic=carter_cfg.get('odom_matcher_topic'),
                set_target_topic=carter_cfg.get('set_target_topic'),
                navigate_to_pose_topic=carter_cfg.get('navigate_to_pose_topic'),
                ros_namespace=carter_cfg.get('ros_namespace'),
                ros_topic_identifier=carter_cfg.get('ros_topic_identifier'),
                lidar_far_range_m=carter_cfg.get(
                    'lidar_far_range_m',
                    carter_cfg.get(
                        'carter_lidar_far_range_m',
                        carter_cfg.get('LidarFarRangeM', carter_cfg.get('far_range_m', 5.0)),
                    ),
                ),
                lidar_full_scan=carter_cfg.get('lidar_full_scan', True),
                enable_lidars=bool(
                    carter_cfg.get(
                        'enable_lidars',
                        carter_cfg.get('carter_enable_lidars', True),
                    )
                ),
                publish_lidar_static_tf=bool(carter_cfg.get('publish_lidar_static_tf', True)),
                lidar_frame_id=carter_cfg.get('lidar_frame_id', 'front_3d_lidar'),
                lidar_parent_frame_id=carter_cfg.get('lidar_parent_frame_id', 'base_link'),
                lidar_translation=carter_cfg.get('lidar_translation', [0.43, 0.0, 0.10]),
                lidar_rotation_rpy=carter_cfg.get('lidar_rotation_rpy', [0.0, 0.0, 0.0]),
                lidar_points_topic=carter_cfg.get('lidar_points_topic'),
                imu_topic=carter_cfg.get('imu_topic'),
                enable_cameras=bool(carter_cfg.get('enable_cameras', True)),
                remove_front_cameras=bool(carter_cfg.get('remove_front_cameras', False)),
            )
            self.spawned.append(robot)

        self._save_spawned_paths([getattr(r, '_prim_path', '') for r in self.spawned if getattr(r, '_prim_path', None)])
        if getattr(ctx, "runtime", False):
            await omni.kit.app.get_app().next_update_async()
        else:
            await ctx.world.reset_async()
            for robot in self.spawned:
                try:
                    robot.refresh_after_reset()
                except Exception as exc:
                    ctx.warn(f"[CarterSpawner] Failed to refresh Carter callbacks after reset: {exc}")

    def clear(self, ctx):
        for robot in self.spawned:
            prim_path = getattr(robot, '_prim_path', None)
            if prim_path:
                try:
                    robot.shutdown()
                except Exception:
                    pass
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
