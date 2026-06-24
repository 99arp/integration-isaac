from pxr import Sdf

import omni.kit.app

from .base import BaseSpawner
from ..objects.carter import CarterRobot, DRIVE_BACKEND_CMD_VEL, DRIVE_BACKEND_WHEELS
from ..objects.carter_controller import SimpleCarterController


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
            targets = carter_cfg.get('targets')
            targets_gps = carter_cfg.get('targets_gps')
            control_mode = str(carter_cfg.get('control_mode', 'waypoint')).strip().lower()
            native_ros_modes = {'ros', 'ros2', 'native_ros', 'ros_native', 'ros2_native', 'native'}
            direct_cmd_vel_modes = {'cmd_vel', 'external', 'direct_cmd_vel', 'direct'}
            use_native_ros_carter = control_mode in native_ros_modes
            use_waypoint_controller = control_mode in {'waypoint', 'simple', 'local', 'internal'}
            use_cmd_vel_direct_control = control_mode in direct_cmd_vel_modes
            drive_backend = str(carter_cfg.get('drive_backend', '') or '').strip().lower()
            if use_native_ros_carter and (targets or targets_gps):
                ctx.warn(
                    f"[CarterSpawner] {stage_prefix}: targets were provided with "
                    f"control_mode={control_mode}; switching to waypoint cmd_vel on the ROS Carter asset"
                )
                use_native_ros_carter = False
                use_waypoint_controller = True
                drive_backend = drive_backend or DRIVE_BACKEND_CMD_VEL
            if use_native_ros_carter:
                drive_backend = drive_backend or DRIVE_BACKEND_CMD_VEL
            else:
                drive_backend = drive_backend or str(carter_cfg.get('drive_backend', DRIVE_BACKEND_WHEELS)).strip().lower()
            use_ros_carter = bool(carter_cfg.get(
                'use_ros_carter',
                carter_cfg.get('ros_carter', use_native_ros_carter or (use_waypoint_controller and drive_backend == DRIVE_BACKEND_CMD_VEL)),
            ))

            controller = (
                SimpleCarterController(
                    default_speed=carter_cfg.get('speed', 1.0),
                    clearance_m=float(carter_cfg.get('clearance_m', 0.7)),
                    agent_radius_m=float(carter_cfg.get('agent_radius_m', 0.5)),
                )
                if use_waypoint_controller
                else None
            )
            robot = CarterRobot(
                stage_prefix=stage_prefix,
                init_pos=position,
                init_yaw=yaw,
                usd_path=usd_path,
                controller=controller,
                max_linear_speed=carter_cfg.get('max_linear_speed', 1.0),
                max_angular_speed=carter_cfg.get('max_angular_speed', 2.0),
                arrival_tolerance=carter_cfg.get('arrival_tolerance', 0.2),
                startup_settle_time_s=carter_cfg.get('startup_settle_time_s', 1.0),
                enable_local_control=(not use_native_ros_carter) and (use_waypoint_controller or use_cmd_vel_direct_control),
                drive_backend=drive_backend,
                cmd_vel_topic=carter_cfg.get('cmd_vel_topic', '/cmd_vel'),
                pose_topic=carter_cfg.get('pose_topic'),
                odom_topic=carter_cfg.get('odom_topic'),
                odometry_topic=carter_cfg.get('odometry_topic'),
                odom_matcher_topic=carter_cfg.get('odom_matcher_topic'),
                set_target_topic=carter_cfg.get('set_target_topic'),
                navigate_to_pose_topic=carter_cfg.get('navigate_to_pose_topic'),
                cmd_vel_direct_control=(not use_native_ros_carter) and use_cmd_vel_direct_control,
                cmd_vel_timeout_s=float(carter_cfg.get('cmd_vel_timeout_s', 0.5)),
                disable_native_cmd_vel=bool(carter_cfg.get('disable_native_cmd_vel', not use_native_ros_carter)),
                use_ros_carter=use_ros_carter,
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
                enable_cameras=bool(carter_cfg.get('enable_cameras', True)),
                remove_front_cameras=bool(carter_cfg.get('remove_front_cameras', False)),
            )
            self.spawned.append(robot)

            if targets_gps and ctx.geo_converter is not None:
                try:
                    targets = ctx.gps_targets_to_local(
                        targets_gps,
                        label_prefix=f"CarterSpawner {stage_prefix or '?'}",
                    )
                except Exception as e:
                    ctx.warn(f"[CarterSpawner] Failed to convert targets_gps: {e}")
            if targets:
                loop = bool(carter_cfg.get('loop', True))
                speed = carter_cfg.get('speed', 1.0)
                if controller is not None:
                    controller.set_targets(targets, loop=loop, speed=speed)
                else:
                    ctx.warn(
                        f"[CarterSpawner] {stage_prefix}: ignoring targets because "
                        f"control_mode={control_mode!r} does not use the waypoint controller"
                    )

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
