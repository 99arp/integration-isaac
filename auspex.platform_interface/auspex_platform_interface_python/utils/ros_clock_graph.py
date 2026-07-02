from __future__ import annotations

from typing import Any

import carb
import omni.graph.core as og
import omni.usd


class IsaacRosClockGraph:
    """Create Isaac Sim's native ROS2 /clock OmniGraph."""

    _EXPECTED_NODE_TYPES = {
        "omni.graph.action.OnPlaybackTick",
        "isaacsim.core.nodes.IsaacReadSimulationTime",
        "isaacsim.ros2.bridge.ROS2PublishClock",
        "isaacsim.ros2.bridge.ROS2Context",
    }

    def __init__(self, config: Any) -> None:
        clock_cfg = config.get("ros_clock", {}) if config else {}
        clock_cfg = clock_cfg or {}

        self.enabled = bool(clock_cfg.get("enabled", True))
        self.graph_path = str(clock_cfg.get("graph_path", "/Graph/ROS_Clock") or "/Graph/ROS_Clock")
        self.topic = str(clock_cfg.get("topic", "/clock") or "/clock")
        self.reset_on_stop = bool(clock_cfg.get("reset_on_stop", False))

        self._started = False
        self._stage_id: int | None = None
        self._warned_no_stage = False
        self._logged_existing = False

    def _has_complete_graph(self) -> bool:
        graph = og.get_graph_by_path(self.graph_path)
        if graph is None:
            return False

        node_types = {node.get_type_name() for node in graph.get_nodes()}
        return self._EXPECTED_NODE_TYPES.issubset(node_types)

    def start(self) -> None:
        if not self.enabled:
            return

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            self._started = False
            self._stage_id = None
            if not self._warned_no_stage:
                carb.log_warn("[ROSClock] stage unavailable; native ROS clock graph not created yet")
                self._warned_no_stage = True
            return

        stage_id = id(stage)
        graph_prim = stage.GetPrimAtPath(self.graph_path)
        if graph_prim.IsValid():
            if not self._has_complete_graph():
                carb.log_warn(f"[ROSClock] incomplete native Isaac ROS clock graph at {self.graph_path}; rebuilding")
                try:
                    stage.RemovePrim(self.graph_path)
                except Exception as exc:
                    carb.log_warn(f"[ROSClock] failed to remove incomplete clock graph {self.graph_path}: {exc}")
                    self._started = False
                    self._stage_id = None
                    return
                graph_prim = stage.GetPrimAtPath(self.graph_path)

        if graph_prim.IsValid():
            if self._started and self._stage_id == stage_id:
                return
            self._started = True
            self._stage_id = stage_id
            if not self._logged_existing:
                carb.log_info(f"[ROSClock] using existing native Isaac ROS clock graph at {self.graph_path}")
                self._logged_existing = True
            return

        topic_name = self.topic[1:] if self.topic.startswith("/") else self.topic
        keys = og.Controller.Keys
        try:
            og.Controller.edit(
                {"graph_path": self.graph_path, "evaluator_name": "execution"},
                {
                    keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ],
                    keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                        ("Context.outputs:context", "PublishClock.inputs:context"),
                        ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                    ],
                    keys.SET_VALUES: [
                        ("ReadSimTime.inputs:resetOnStop", self.reset_on_stop),
                        ("PublishClock.inputs:topicName", topic_name),
                    ],
                },
            )
        except Exception as exc:
            self._started = False
            self._stage_id = None
            carb.log_warn(f"[ROSClock] failed to create native Isaac ROS clock graph: {exc}")
            return

        self._started = True
        self._stage_id = stage_id
        self._logged_existing = False
        carb.log_info(f"[ROSClock] native Isaac ROS clock graph created at {self.graph_path} for {self.topic}")

    def stop(self) -> None:
        # The graph is part of the USD stage; leave it in place so extension
        # reloads do not delete an operator-created or menu-created clock graph.
        self._started = False
        self._stage_id = None

    def on_timeline_event(self, _event) -> None:
        self.start()

    def on_stage_event(self, _event) -> None:
        self._started = False
        self._stage_id = None
        self.start()

    def on_physics_step(self, _step: float) -> None:
        self.start()
