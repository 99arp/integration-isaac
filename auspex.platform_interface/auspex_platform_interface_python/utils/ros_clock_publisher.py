from __future__ import annotations

from typing import Any, Optional

import carb
import omni.timeline

try:
    import rclpy
    from rosgraph_msgs.msg import Clock
except Exception:  # pragma: no cover - Isaac/ROS runtime dependent
    rclpy = None
    Clock = None


class IsaacRosClockPublisher:
    """Publish Isaac timeline time to ROS /clock from the physics callback."""

    def __init__(self, config: Any) -> None:
        clock_cfg = config.get("ros_clock_publisher", {}) if config else {}
        clock_cfg = clock_cfg or {}
        self.enabled = bool(clock_cfg.get("enabled", True))
        self.topic = str(clock_cfg.get("topic", "/clock") or "/clock")
        self.node_name = str(clock_cfg.get("node_name", "auspex_isaac_clock") or "auspex_isaac_clock")
        self.log_time_resets = bool(clock_cfg.get("log_time_resets", True))

        self._timeline = None
        self._node = None
        self._publisher = None
        self._accumulated_time_s = 0.0
        self._last_published_time_s: Optional[float] = None
        self._warned_unavailable = False

    def start(self) -> None:
        if not self.enabled or self._publisher is not None:
            return
        if rclpy is None or Clock is None:
            if not self._warned_unavailable:
                carb.log_warn("[ROSClock] rclpy/rosgraph_msgs unavailable; /clock publisher disabled")
                self._warned_unavailable = True
            return
        try:
            if not rclpy.ok():
                rclpy.init()
        except Exception:
            pass
        try:
            self._timeline = omni.timeline.get_timeline_interface()
            self._node = rclpy.create_node(self.node_name)
            self._publisher = self._node.create_publisher(Clock, self.topic, 10)
            carb.log_info(f"[ROSClock] publishing Isaac timeline clock on {self.topic}")
        except Exception as exc:
            carb.log_warn(f"[ROSClock] failed to start /clock publisher: {exc}")
            self.stop()

    def stop(self) -> None:
        self._publisher = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        self._node = None
        self._last_published_time_s = None

    def on_timeline_event(self, event) -> None:
        try:
            event_type = int(event.type)
            if event_type == int(omni.timeline.TimelineEventType.STOP):
                self._accumulated_time_s = 0.0
                self._last_published_time_s = None
        except Exception:
            pass

    def on_physics_step(self, step: float) -> None:
        if not self.enabled:
            return
        if self._publisher is None:
            self.start()
        if self._publisher is None:
            return

        time_s = self._timeline_time_s()
        if time_s is None:
            self._accumulated_time_s += max(0.0, float(step or 0.0))
            time_s = self._accumulated_time_s

        if (
            self.log_time_resets
            and self._last_published_time_s is not None
            and time_s + 1e-6 < self._last_published_time_s
        ):
            carb.log_warn(
                "[ROSClock] Isaac simulation time moved backwards "
                f"({self._last_published_time_s:.6f}s -> {time_s:.6f}s). "
                "Restart ROS nodes with TF buffers after timeline resets."
            )
        self._last_published_time_s = time_s

        msg = Clock()
        sec = int(time_s)
        msg.clock.sec = sec
        msg.clock.nanosec = int((time_s - sec) * 1_000_000_000)
        try:
            self._publisher.publish(msg)
        except Exception as exc:
            carb.log_warn(f"[ROSClock] failed to publish {self.topic}: {exc}")

    def _timeline_time_s(self) -> Optional[float]:
        if self._timeline is None:
            return None
        for attr_name in ("get_current_time", "get_current_time_seconds"):
            getter = getattr(self._timeline, attr_name, None)
            if getter is None:
                continue
            try:
                value = float(getter())
                if value >= 0.0:
                    return value
            except Exception:
                continue
        return None
