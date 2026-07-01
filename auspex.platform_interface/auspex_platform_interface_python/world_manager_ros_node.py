from __future__ import annotations

import asyncio
import json
import math
from typing import Callable

import omni.kit.app

from .aero import DroneAeroManager

try:
    import rclpy
except Exception: 
    rclpy = None

try:
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
except Exception: 
    QoSDurabilityPolicy = None
    QoSProfile = None
    QoSReliabilityPolicy = None

try:
    from simulation_interfaces.msg import Result as SimulationResult
except Exception:  
    SimulationResult = None

try:
    from simulation_interfaces.srv import SpawnEntity
except Exception:  
    SpawnEntity = None

try:
    from simulation_interfaces.srv import DeleteEntity
except Exception: 
    DeleteEntity = None

try:
    from std_msgs.msg import Bool as RosBool
    from std_msgs.msg import String as RosString
except Exception:  
    RosBool = None
    RosString = None


class WorldManagerRosNode:
    """ROS facade for runtime spawning.

    The ROS callbacks only validate the request and schedule the actual
    USD/Pegasus mutation on Kit's asyncio loop. That keeps scene operations on
    Isaac's main thread while still exposing ROS entrypoints.
    """

    def __init__(
        self,
        runtime_entity_spawner,
        config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._runtime_entity_spawner = runtime_entity_spawner
        self._config = config or {}
        self._warn = warn
        self._info = info
        self._node = None
        self._add_service = None
        self._legacy_spawn_service = None
        self._remove_service = None
        self._spawn_string_sub = None
        self._ready_publisher = None
        self._ready_topic_name = str(self._config.get("ready_topic", "/world_manager/ready"))
        self._ready_advertised = False
        self._update_sub = None
        self._tasks: set[asyncio.Task] = set()
        self._drone_aero_manager = DroneAeroManager(self._config.get("aero"), warn, info)
        self._spin_failed = False

    def start(self) -> None:
        if not bool(self._config.get("enabled", True)):
            self._info("[WorldManager] ROS service disabled")
            return

        if rclpy is None:
            self._warn("[WorldManager] rclpy is unavailable; runtime spawn ROS entrypoints disabled")
            return

        add_service_name = str(self._config.get("add_service", "/world_manager/add"))
        legacy_spawn_service_name = str(self._config.get("spawn_service", "/world_manager/spawn"))
        remove_service_name = str(self._config.get("remove_service", "/world_manager/remove"))
        topic_name = str(self._config.get("spawn_topic", "/world_manager/spawn_string"))
        ready_topic_name = str(self._config.get("ready_topic", self._ready_topic_name))
        node_name = str(self._config.get("node_name", "world_manager"))
        try:
            self._node = rclpy.create_node(node_name)
            self._ready_topic_name = ready_topic_name
            started = []
            if SpawnEntity is not None:
                self._add_service = self._node.create_service(
                    SpawnEntity,
                    add_service_name,
                    self._handle_spawn_entity,
                )
                started.append(f"{add_service_name} (simulation_interfaces/srv/SpawnEntity add)")
                if legacy_spawn_service_name and legacy_spawn_service_name != add_service_name:
                    self._legacy_spawn_service = self._node.create_service(
                        SpawnEntity,
                        legacy_spawn_service_name,
                        self._handle_spawn_entity,
                    )
                    started.append(
                        f"{legacy_spawn_service_name} (simulation_interfaces/srv/SpawnEntity add alias)"
                    )
            else:
                self._warn(
                    "[WorldManager] simulation_interfaces/srv/SpawnEntity is unavailable; "
                    "add service disabled"
                )

            if DeleteEntity is not None:
                self._remove_service = self._node.create_service(
                    DeleteEntity,
                    remove_service_name,
                    self._handle_delete_entity,
                )
                started.append(f"{remove_service_name} (simulation_interfaces/srv/DeleteEntity remove)")
            else:
                self._warn(
                    "[WorldManager] simulation_interfaces/srv/DeleteEntity is unavailable; "
                    "remove service disabled"
                )

            if RosString is not None:
                self._spawn_string_sub = self._node.create_subscription(
                    RosString,
                    topic_name,
                    self._handle_spawn_string,
                    10,
                )
                started.append(f"{topic_name} (std_msgs/msg/String)")
            else:
                self._warn("[WorldManager] std_msgs/msg/String is unavailable; spawn topic disabled")

            if not started:
                self._warn("[WorldManager] No runtime spawn ROS interfaces could be started")
                self.shutdown()
                return

            if RosBool is not None:
                self._ready_publisher = self._node.create_publisher(
                    RosBool,
                    self._ready_topic_name,
                    self._ready_qos_profile(),
                )
                started.append(f"{self._ready_topic_name} (std_msgs/msg/Bool readiness publisher)")
            else:
                self._warn("[WorldManager] std_msgs/msg/Bool is unavailable; ready topic disabled")

            update_stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_sub = update_stream.create_subscription_to_pop(
                self._on_update,
                name="AuspexWorldManagerRosNode",
            )
            self._info(f"[WorldManager] ROS world-manager entrypoints started: {', '.join(started)}")
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to start ROS world-manager entrypoints: {exc}")
            self.shutdown()

    def shutdown(self) -> None:
        for task in tuple(self._tasks):
            try:
                task.cancel()
            except Exception:
                pass
        self._tasks.clear()
        self._drone_aero_manager.shutdown()

        if self._update_sub is not None:
            try:
                self._update_sub.unsubscribe()
            except Exception:
                pass
            self._update_sub = None

        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._add_service = None
            self._legacy_spawn_service = None
            self._remove_service = None
            self._spawn_string_sub = None
            self._ready_publisher = None
            self._ready_advertised = False

    def advertise_ready(self) -> None:
        """Publish the late, latched world-ready signal after scene construction."""
        if self._ready_advertised:
            return
        if self._ready_publisher is None or RosBool is None:
            self._warn("[WorldManager] Cannot advertise world ready; ready publisher unavailable")
            return

        msg = RosBool()
        msg.data = True
        try:
            self._ready_publisher.publish(msg)
            self._ready_advertised = True
            self._info(f"[WorldManager] World ready advertised on {self._ready_topic_name}")
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to publish world ready: {exc}")

    def launch_aero_for_drones(self, drone_configs) -> None:
        """Launch AUSPEX-AERO for drones created by the static scene path."""
        for drone_config in drone_configs or []:
            if not isinstance(drone_config, dict):
                self._warn(f"[WorldManager] Static AERO launch skipped for invalid drone config: {type(drone_config).__name__}")
                continue
            try:
                self._drone_aero_manager.launch_for_drone(drone_config)
            except Exception as exc:
                name = (
                    drone_config.get("aero_platform_id")
                    or drone_config.get("ros_topic_identifier")
                    or drone_config.get("name")
                    or "unknown"
                )
                self._warn(f"[WorldManager] Static AERO launch failed for {name}: {exc}")

    def _ready_qos_profile(self):
        if QoSProfile is None or QoSDurabilityPolicy is None:
            return 1

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        if QoSReliabilityPolicy is not None:
            qos.reliability = QoSReliabilityPolicy.RELIABLE
        return qos

    def _on_update(self, _event) -> None:
        try:
            self._drone_aero_manager.tick()
        except Exception as exc:
            self._warn(f"[WorldManager] AERO retry tick failed: {exc}")

        if self._node is None or rclpy is None or self._spin_failed:
            return
        try:
            rclpy.spin_once(self._node, timeout_sec=0.0)
        except Exception as exc:
            self._spin_failed = True
            self._warn(f"[WorldManager] ROS spin failed; service disabled: {exc}")

    def _handle_spawn_entity(self, request, response):
        try:
            payload = self._spawn_entity_payload(request)
            spawn_requests = self._runtime_entity_spawner.prepare_runtime_spawn_requests(
                payload
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Rejected spawn request: {exc}")
            return self._set_spawn_entity_response(response, False, str(exc))

        if not spawn_requests:
            self._warn("[WorldManager] Rejected empty spawn request")
            return self._set_spawn_entity_response(response, False, "empty spawn request")

        try:
            self._schedule_spawn(spawn_requests)
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to schedule spawn request: {exc}")
            return self._set_spawn_entity_response(response, False, str(exc))

        return self._set_spawn_entity_response(
            response,
            True,
            entity_name=str(getattr(request, "name", "") or ""),
        )

    def _handle_spawn_string(self, message) -> None:
        try:
            spawn_requests = self._runtime_entity_spawner.prepare_runtime_spawn_requests(
                getattr(message, "data", "")
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Rejected spawn string: {exc}")
            return

        if not spawn_requests:
            self._warn("[WorldManager] Rejected empty spawn string")
            return

        try:
            self._schedule_spawn(spawn_requests)
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to schedule spawn string: {exc}")

    def _handle_delete_entity(self, request, response):
        entity = str(getattr(request, "entity", "") or "").strip()
        if not entity:
            self._warn("[WorldManager] Rejected empty delete request")
            return self._set_delete_entity_response(
                response, False, "delete request must include entity"
            )
        if not self._runtime_entity_spawner.has_runtime_entity(entity):
            self._warn(f"[WorldManager] Rejected delete request; no entity matches {entity!r}")
            return self._set_delete_entity_response(
                response, False, f"no runtime entity matches {entity!r}"
            )

        try:
            self._schedule_remove(entity)
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to schedule delete request: {exc}")
            return self._set_delete_entity_response(response, False, str(exc))

        return self._set_delete_entity_response(response, True)

    def _spawn_entity_payload(self, request):
        raw_resource = str(getattr(request, "resource_string", "") or "").strip()
        if raw_resource:
            try:
                payload = json.loads(raw_resource)
            except Exception as exc:
                raise ValueError(f"resource_string is not valid JSON: {exc}") from exc
        else:
            payload = {}

        request_type = str(getattr(request, "uri", "") or "").strip()
        request_name = str(getattr(request, "name", "") or "").strip()
        entity_namespace = str(getattr(request, "entity_namespace", "") or "").strip()
        allow_renaming = bool(getattr(request, "allow_renaming", False))
        pose_position, pose_yaw = self._initial_pose_fields(
            getattr(request, "initial_pose", None)
        )

        def with_spawn_entity_defaults(item):
            if not isinstance(item, dict):
                raise ValueError(f"resource_string item must be an object, got {type(item).__name__}")
            merged = dict(item)
            if request_type and "type" not in merged:
                merged["type"] = request_type
            if request_name and "name" not in merged and "stage_prefix" not in merged:
                merged["name"] = request_name
            if entity_namespace:
                merged.setdefault("entity_namespace", entity_namespace)
                if "ros_namespace" not in merged and "ros_topic_identifier" not in merged:
                    merged["ros_namespace"] = entity_namespace
            if allow_renaming:
                merged["allow_renaming"] = True
            if pose_position is not None:
                merged.setdefault("init_pos", pose_position)
                merged.setdefault("position", pose_position)
            if pose_yaw is not None:
                merged.setdefault("init_yaw", pose_yaw)
            return merged

        if isinstance(payload, list):
            return [with_spawn_entity_defaults(item) for item in payload]
        return with_spawn_entity_defaults(payload)

    def _initial_pose_fields(self, pose_stamped):
        if pose_stamped is None:
            return None, None
        pose = getattr(pose_stamped, "pose", None)
        if pose is None:
            return None, None

        position = getattr(pose, "position", None)
        orientation = getattr(pose, "orientation", None)
        xyz = None
        if position is not None:
            xyz = [
                float(getattr(position, "x", 0.0)),
                float(getattr(position, "y", 0.0)),
                float(getattr(position, "z", 0.0)),
            ]

        yaw = None
        if orientation is not None:
            qx = float(getattr(orientation, "x", 0.0))
            qy = float(getattr(orientation, "y", 0.0))
            qz = float(getattr(orientation, "z", 0.0))
            qw = float(getattr(orientation, "w", 1.0))
            norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
            if norm > 1e-9:
                qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
                yaw = math.atan2(
                    2.0 * (qw * qz + qx * qy),
                    1.0 - 2.0 * (qy * qy + qz * qz),
                )
        return xyz, yaw

    def _set_spawn_entity_response(
        self,
        response,
        success: bool,
        error_message: str = "",
        entity_name: str = "",
    ):
        response.entity_name = entity_name
        response.result.result = (
            SimulationResult.RESULT_OK
            if success
            else SimulationResult.RESULT_OPERATION_FAILED
        )
        response.result.error_message = "" if success else error_message
        return response

    def _set_delete_entity_response(
        self,
        response,
        success: bool,
        error_message: str = "",
    ):
        response.result.result = (
            SimulationResult.RESULT_OK
            if success
            else SimulationResult.RESULT_OPERATION_FAILED
        )
        response.result.error_message = "" if success else error_message
        return response

    def _schedule_spawn(self, spawn_requests: list[tuple[str, dict]]) -> None:
        task = asyncio.ensure_future(self._spawn_many(spawn_requests))
        self._tasks.add(task)
        task.add_done_callback(self._on_task_done)

    def _schedule_remove(self, entity: str) -> None:
        task = asyncio.ensure_future(self._remove_one(entity))
        self._tasks.add(task)
        task.add_done_callback(self._on_task_done)

    async def _spawn_many(self, spawn_requests: list[tuple[str, dict]]) -> None:
        for spawn_type, spawn_config in spawn_requests:
            await self._runtime_entity_spawner.spawn_runtime_config(spawn_type, spawn_config)
            if spawn_type == "drones":
                self.launch_aero_for_drones([spawn_config])

    async def spawn_many(self, spawn_requests: list[tuple[str, dict]]) -> None:
        await self._spawn_many(spawn_requests)

    async def _remove_one(self, entity: str) -> None:
        await self._runtime_entity_spawner.remove_runtime_entity(entity)
        self._drone_aero_manager.stop_for_entity(entity)

    def _on_task_done(self, task: asyncio.Task) -> None:
        self._tasks.discard(task)
        if task.cancelled():
            return
        try:
            task.result()
        except Exception as exc:
            self._warn(f"[WorldManager] Runtime task failed: {exc}")
