from __future__ import annotations

import asyncio
import json
from typing import Callable

import omni.kit.app

try:
    import rclpy
except Exception:  # pragma: no cover - depends on Isaac/ROS runtime
    rclpy = None

try:
    from simulation_interfaces.msg import Result as SimulationResult
    from simulation_interfaces.srv import SpawnEntity
except Exception:  # pragma: no cover - optional Isaac ROS interface package
    SimulationResult = None
    SpawnEntity = None

try:
    from std_msgs.msg import String as RosString
except Exception:  # pragma: no cover - optional ROS interface package
    RosString = None


class WorldManagerRosNode:
    """ROS facade for runtime spawning.

    The ROS callbacks only validate the request and schedule the actual
    USD/Pegasus mutation on Kit's asyncio loop. That keeps scene operations on
    Isaac's main thread while still exposing ROS entrypoints.
    """

    def __init__(
        self,
        runtime_spawner,
        config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._runtime_spawner = runtime_spawner
        self._config = config or {}
        self._warn = warn
        self._info = info
        self._node = None
        self._spawn_service = None
        self._spawn_string_sub = None
        self._update_sub = None
        self._tasks: set[asyncio.Task] = set()
        self._spin_failed = False

    def start(self) -> None:
        if not bool(self._config.get("enabled", True)):
            self._info("[WorldManager] ROS service disabled")
            return

        if rclpy is None:
            self._warn("[WorldManager] rclpy is unavailable; runtime spawn ROS entrypoints disabled")
            return

        service_name = str(self._config.get("spawn_service", "/world_manager/spawn"))
        topic_name = str(self._config.get("spawn_topic", "/world_manager/spawn_string"))
        node_name = str(self._config.get("node_name", "world_manager"))
        try:
            self._node = rclpy.create_node(node_name)
            started = []
            if SpawnEntity is not None:
                self._spawn_service = self._node.create_service(
                    SpawnEntity,
                    service_name,
                    self._handle_spawn_entity,
                )
                started.append(f"{service_name} (simulation_interfaces/srv/SpawnEntity)")
            else:
                self._warn(
                    "[WorldManager] simulation_interfaces/srv/SpawnEntity is unavailable; "
                    "spawn service disabled"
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

            update_stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_sub = update_stream.create_subscription_to_pop(
                self._on_update,
                name="AuspexWorldManagerRosNode",
            )
            self._info(f"[WorldManager] ROS spawn ready: {', '.join(started)}")
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to start ROS spawn entrypoints: {exc}")
            self.shutdown()

    def shutdown(self) -> None:
        for task in tuple(self._tasks):
            try:
                task.cancel()
            except Exception:
                pass
        self._tasks.clear()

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
            self._spawn_service = None
            self._spawn_string_sub = None

    def _on_update(self, _event) -> None:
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
            spawn_requests = self._runtime_spawner.prepare_runtime_spawn_requests(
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
            spawn_requests = self._runtime_spawner.prepare_runtime_spawn_requests(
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

        def with_spawn_entity_defaults(item):
            if not isinstance(item, dict):
                raise ValueError(f"resource_string item must be an object, got {type(item).__name__}")
            merged = dict(item)
            if request_type and "type" not in merged:
                merged["type"] = request_type
            if request_name and "name" not in merged and "stage_prefix" not in merged:
                merged["name"] = request_name
            return merged

        if isinstance(payload, list):
            return [with_spawn_entity_defaults(item) for item in payload]
        return with_spawn_entity_defaults(payload)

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

    def _schedule_spawn(self, spawn_requests: list[tuple[str, dict]]) -> None:
        task = asyncio.ensure_future(self._spawn_many(spawn_requests))
        self._tasks.add(task)
        task.add_done_callback(self._on_task_done)

    async def _spawn_many(self, spawn_requests: list[tuple[str, dict]]) -> None:
        for spawn_type, spawn_config in spawn_requests:
            await self._runtime_spawner.spawn_runtime_config(spawn_type, spawn_config)

    def _on_task_done(self, task: asyncio.Task) -> None:
        self._tasks.discard(task)
        if task.cancelled():
            return
        try:
            task.result()
        except Exception as exc:
            self._warn(f"[WorldManager] Runtime spawn failed: {exc}")
