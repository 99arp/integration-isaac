"""Simple controller to move Carter through target waypoints."""

from __future__ import annotations

import math
import re
import threading
import time
from typing import Iterable, Optional, Sequence

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float32MultiArray

from ..core.agent_registry import route_avoiding, update_agent
from ..utils.terminal_logger import warn


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + (float(stamp.nanosec) * 1e-9)


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


class SimpleCarterController:
    """Minimal waypoint controller for a Carter-like robot."""

    # Throttle pose/odom publishing to this period instead of running it every
    # physics step (was 60 Hz per agent, a measured main-thread cost).
    _ROS_PUBLISH_PERIOD_S: float = 1.0 / 10.0
    # Re-route the current leg this often so detours track agents that have moved.
    _REROUTE_PERIOD_S: float = 0.5
    _PROGRESS_LOG_PERIOD_S: float = 1.0
    _NAV_FEEDBACK_PERIOD_S: float = 0.2
    _NAV_RESULT_TIMEOUT_S: float = 180.0
    _NAV_ARRIVAL_TOLERANCE_M: float = 1.0

    def __init__(
        self,
        default_speed: float = 1.0,
        clearance_m: float = 0.7,
        agent_radius_m: float = 0.5,
    ) -> None:
        self._robot = None
        self._ros_accum: float = 0.0
        self._reroute_accum: float = 0.0
        self._default_speed = float(default_speed)
        self._clearance_m = float(clearance_m)
        self._agent_radius_m = float(agent_radius_m)
        self._agent_name: str = ""
        # High-level goals plus a cursor over them; the queue holds the routed
        # low-level waypoints (tree/agent detours + goal) for the current leg.
        self._goals: list[np.ndarray] = []
        self._goal_idx: int = 0
        self._active_goal: Optional[np.ndarray] = None
        self._goal_start: Optional[np.ndarray] = None
        self._goal_total_distance: float = 0.0
        self._progress_log_accum: float = 0.0
        self._loop_enabled: bool = False
        self._speed: float = self._default_speed
        self._queue: list[tuple[np.ndarray, float]] = []
        self._nav_goal_lock = threading.Lock()
        self._nav_goal_active = False
        self._last_pose_msg: Optional[PoseStamped] = None
        self._last_position: Optional[np.ndarray] = None
        self._last_odom_sample: Optional[tuple[float, np.ndarray, float]] = None
        self.odom_publishers = []
        self.pose_publisher = None
        self.target_subscriber = None
        self.navigate_to_pose_server = None
        self._node = None
        self._executor = None
        self._spin_thread = None
        self._spin_error: Optional[str] = None
        self._shutdown = False

    def initialize(self, robot) -> None:
        self._robot = robot
        self._shutdown = False
        self._agent_name = self._robot.ros_topic_identifier
        node_suffix = re.sub(r"[^0-9A-Za-z_]", "_", self._robot.ros_topic_identifier)
        self._node = rclpy.create_node(f"carter_controller_{node_suffix}")
        self.pose_publisher = self._node.create_publisher(
            PoseStamped,
            f"/{self._robot.ros_topic_identifier}/pose",
            10,
        )
        self.odom_publishers = [
            self._node.create_publisher(Odometry, f"/{self._robot.ros_topic_identifier}/odom", 10),
            self._node.create_publisher(Odometry, f"/{self._robot.ros_topic_identifier}/odometry", 10),
            self._node.create_publisher(Odometry, f"/{self._robot.ros_topic_identifier}/odom_matcher", 10),
        ]
        self.target_subscriber = self._node.create_subscription(
            Float32MultiArray,
            f"/{self._robot.ros_topic_identifier}/set_target",
            self.target_callback,
            10,
        )
        self.navigate_to_pose_server = ActionServer(
            self._node,
            NavigateToPose,
            f"/{self._robot.ros_topic_identifier}/navigate_to_pose",
            execute_callback=self.navigate_to_pose_callback,
            goal_callback=self.navigate_goal_callback,
            cancel_callback=self.navigate_cancel_callback,
            handle_accepted_callback=self.navigate_goal_accepted_callback,
        )
        warn(
            f"[SimpleCarterController] {self._robot.ros_topic_identifier}: "
            f"publishing /{self._robot.ros_topic_identifier}/pose, "
            f"/{self._robot.ros_topic_identifier}/odom, "
            f"subscribing /{self._robot.ros_topic_identifier}/set_target, "
            f"serving /{self._robot.ros_topic_identifier}/navigate_to_pose"
        )
        self._start_ros_executor()

    def _start_ros_executor(self) -> None:
        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin_ros, daemon=True)
        self._spin_thread.start()

    def _spin_ros(self) -> None:
        while not self._shutdown and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.1)
                self._spin_error = None
            except Exception as exc:
                if self._shutdown:
                    return
                message = f"{type(exc).__name__}: {exc}"
                if message != self._spin_error:
                    warn(f"[SimpleCarterController] {self._agent_name}: ROS executor failed: {message}")
                    self._spin_error = message
                time.sleep(0.1)

    def navigate_goal_callback(self, goal_request: NavigateToPose.Goal) -> GoalResponse:
        position = goal_request.pose.pose.position
        if not all(math.isfinite(float(value)) for value in (position.x, position.y, position.z)):
            warn(f"[SimpleCarterController] {self._agent_name}: rejecting non-finite NavigateToPose goal")
            return GoalResponse.REJECT
        with self._nav_goal_lock:
            if self._nav_goal_active:
                warn(f"[SimpleCarterController] {self._agent_name}: rejecting NavigateToPose goal while busy")
                return GoalResponse.REJECT
            self._nav_goal_active = True
        return GoalResponse.ACCEPT

    def navigate_cancel_callback(self, goal_handle) -> CancelResponse:
        warn(f"[SimpleCarterController] {self._agent_name}: cancel requested for NavigateToPose")
        return CancelResponse.ACCEPT

    def navigate_goal_accepted_callback(self, goal_handle) -> None:
        threading.Thread(target=goal_handle.execute, daemon=True).start()

    def navigate_to_pose_callback(self, goal_handle) -> NavigateToPose.Result:
        request: NavigateToPose.Goal = goal_handle.request
        position = request.pose.pose.position
        target = [float(position.x), float(position.y), float(position.z)]
        warn(
            f"[SimpleCarterController] {self._agent_name}: NavigateToPose target="
            f"({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f})"
        )
        self.set_targets([target], loop=False)

        start_time = time.monotonic()
        last_feedback_time = 0.0
        try:
            while True:
                if self._shutdown:
                    goal_handle.abort()
                    return NavigateToPose.Result()

                if goal_handle.is_cancel_requested:
                    self.clear_targets()
                    goal_handle.canceled()
                    return NavigateToPose.Result()

                current = self._last_position
                if current is not None:
                    distance = float(np.linalg.norm((np.array(target, dtype=float) - current)[:2]))
                    now = time.monotonic()
                    if now - last_feedback_time >= self._NAV_FEEDBACK_PERIOD_S:
                        last_feedback_time = now
                        feedback = NavigateToPose.Feedback()
                        if self._last_pose_msg is not None:
                            feedback.current_pose = self._last_pose_msg
                        feedback.distance_remaining = distance
                        goal_handle.publish_feedback(feedback)
                    if distance <= self._NAV_ARRIVAL_TOLERANCE_M:
                        goal_handle.succeed()
                        return NavigateToPose.Result()

                if time.monotonic() - start_time > self._NAV_RESULT_TIMEOUT_S:
                    warn(f"[SimpleCarterController] {self._agent_name}: NavigateToPose timed out")
                    goal_handle.abort()
                    return NavigateToPose.Result()

                time.sleep(self._NAV_FEEDBACK_PERIOD_S)
        finally:
            with self._nav_goal_lock:
                self._nav_goal_active = False

    def set_target(self, position: Sequence[float], speed: Optional[float] = None) -> None:
        """Send the robot to a single goal (routed around trees)."""
        self.set_targets([position], loop=False, speed=speed)

    def set_targets(
        self,
        positions: Iterable[Sequence[float]],
        *,
        loop: bool = False,
        speed: Optional[float] = None,
    ) -> None:
        if self._shutdown:
            return
        self.clear_targets(stop_robot=False)
        self._speed = self._default_speed if speed is None else float(speed)
        self._goals = [np.array(pos, dtype=float) for pos in positions]
        self._loop_enabled = bool(loop)
        self._goal_idx = 0
        warn(
            f"[SimpleCarterController] {self._agent_name}: "
            f"set {len(self._goals)} goal(s), speed={self._speed:.2f}"
        )

    def enqueue_targets(
        self,
        positions: Iterable[Sequence[float]],
        speed: Optional[float] = None,
    ) -> None:
        if speed is not None:
            self._speed = float(speed)
        for pos in positions:
            self._goals.append(np.array(pos, dtype=float))

    def clear_targets(self, *, stop_robot: bool = True) -> None:
        self._queue.clear()
        self._goals = []
        self._goal_idx = 0
        self._active_goal = None
        self._goal_start = None
        self._goal_total_distance = 0.0
        self._progress_log_accum = 0.0
        self._reroute_accum = 0.0
        self._loop_enabled = False
        self._speed = self._default_speed
        if stop_robot and self._robot is not None:
            self._robot.clear_target_position(stop=True)

    def _next_goal(self) -> Optional[np.ndarray]:
        if self._goal_idx >= len(self._goals):
            if self._loop_enabled and self._goals:
                self._goal_idx = 0
            else:
                return None
        goal = self._goals[self._goal_idx]
        self._goal_idx += 1
        return goal

    def _refill_queue(self) -> bool:
        """Advance to the next high-level goal and route the leg to it."""
        goal = self._next_goal()
        if goal is None:
            self._active_goal = None
            self._goal_start = None
            self._goal_total_distance = 0.0
            return False
        current = self._robot.get_position()
        self._active_goal = goal
        self._goal_start = current
        self._goal_total_distance = float(np.linalg.norm((goal - current)[:2]))
        self._progress_log_accum = self._PROGRESS_LOG_PERIOD_S
        warn(
            f"[SimpleCarterController] {self._agent_name}: "
            f"active goal {self._goal_idx}/{len(self._goals)} "
            f"from=({current[0]:.2f}, {current[1]:.2f}, {current[2]:.2f}) "
            f"to=({goal[0]:.2f}, {goal[1]:.2f}, {goal[2]:.2f}) "
            f"distance={self._goal_total_distance:.2f}"
        )
        return self._route_active(log_route=True)

    def _route_active(self, *, log_route: bool = False) -> bool:
        """(Re)route the current active goal around trees and other agents."""
        if self._active_goal is None:
            return False
        current = self._robot.get_position()
        points = route_avoiding(
            self._agent_name,
            current,
            self._active_goal,
            clearance=self._clearance_m,
        )
        self._queue = [(np.array(p, dtype=float), self._speed) for p in points]
        self._reroute_accum = 0.0
        if log_route and self._queue:
            warn(
                f"[SimpleCarterController] {self._agent_name}: "
                f"route has {len(self._queue)} waypoint(s); "
                f"next=({self._queue[0][0][0]:.2f}, {self._queue[0][0][1]:.2f}, {self._queue[0][0][2]:.2f})"
            )
        return bool(self._queue)

    def _log_progress(self, current: np.ndarray, target: np.ndarray, speed: float, dt: float) -> None:
        if self._active_goal is None:
            return
        self._progress_log_accum += max(0.0, float(dt))
        if self._progress_log_accum < self._PROGRESS_LOG_PERIOD_S:
            return
        self._progress_log_accum = 0.0

        remaining = float(np.linalg.norm((self._active_goal - current)[:2]))
        total = max(self._goal_total_distance, 1e-6)
        progress = float(np.clip((1.0 - remaining / total) * 100.0, 0.0, 100.0))
        traveled = max(0.0, self._goal_total_distance - remaining)
        next_remaining = float(np.linalg.norm((target - current)[:2]))
        warn(
            f"[SimpleCarterController] {self._agent_name}: "
            f"progress={progress:.1f}% traveled={traveled:.2f}/{self._goal_total_distance:.2f} "
            f"remaining={remaining:.2f} current=({current[0]:.2f}, {current[1]:.2f}) "
            f"goal=({self._active_goal[0]:.2f}, {self._active_goal[1]:.2f}) "
            f"next=({target[0]:.2f}, {target[1]:.2f}) "
            f"next_remaining={next_remaining:.2f} queue={len(self._queue)} speed={speed:.2f}"
        )

    def update(self, dt: float) -> None:
        if self._shutdown or self._robot is None:
            return

        # Throttle pose publishing; waypoint logic below still runs every step.
        self._ros_accum += dt
        if self._ros_accum >= self._ROS_PUBLISH_PERIOD_S:
            self._ros_accum = 0.0
            pos = self._robot.get_position()
            update_agent(self._agent_name, float(pos[0]), float(pos[1]), self._agent_radius_m)
            yaw = self._robot.get_yaw()
            msg = PoseStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = "world"
            msg.pose.position.x = float(pos[0])
            msg.pose.position.y = float(pos[1])
            msg.pose.position.z = float(pos[2])
            msg.pose.orientation.z = math.sin(yaw * 0.5)
            msg.pose.orientation.w = math.cos(yaw * 0.5)
            self._last_position = pos
            self._last_pose_msg = msg
            self.pose_publisher.publish(msg)

            odom = Odometry()
            odom.header = msg.header
            odom.child_frame_id = self._agent_name.strip("/").split("/")[-1] or "base_link"
            odom.pose.pose = msg.pose
            stamp_sec = _stamp_seconds(msg.header.stamp)
            previous = self._last_odom_sample
            if previous is not None:
                previous_stamp, previous_position, previous_yaw = previous
                odom_dt = stamp_sec - previous_stamp
                if math.isfinite(odom_dt) and odom_dt > 1e-6:
                    odom.twist.twist.linear.x = float(pos[0] - previous_position[0]) / odom_dt
                    odom.twist.twist.linear.y = float(pos[1] - previous_position[1]) / odom_dt
                    odom.twist.twist.linear.z = float(pos[2] - previous_position[2]) / odom_dt
                    odom.twist.twist.angular.z = _normalize_angle(yaw - previous_yaw) / odom_dt
            self._last_odom_sample = (stamp_sec, np.array(pos, dtype=float), float(yaw))
            for publisher in self.odom_publishers:
                publisher.publish(odom)

        if not self._queue and not self._refill_queue():
            self._robot.clear_target_position(stop=True)
            return

        # Re-route the active leg periodically so detours follow agents that moved.
        self._reroute_accum += dt
        if self._reroute_accum >= self._REROUTE_PERIOD_S:
            self._route_active()
            if not self._queue:
                return

        current = self._robot.get_position()
        target, speed = self._queue[0]
        if np.linalg.norm(target - current) < 0.2:
            self._queue.pop(0)
            if not self._queue and not self._refill_queue():
                self._robot.clear_target_position(stop=True)
                return
            target, speed = self._queue[0]

        self._log_progress(current, target, speed, dt)
        self._robot.set_target_position(target.tolist(), speed=speed)

    def target_callback(self, msg: Float32MultiArray) -> None:
        if self._shutdown:
            return
        data = list(msg.data)
        if len(data) < 3:
            warn(f"Received invalid target message with {len(data)} elements")
            return
        # Accept one or more XYZ points: a single goal or a pre-planned path.
        count = len(data) // 3
        points = [data[i * 3 : i * 3 + 3] for i in range(count)]
        warn(
            f"Received {count} target point(s) for carter {self._robot.ros_topic_identifier}: "
            f"{points}"
        )
        self.set_targets(points, loop=False)

    def shutdown(self) -> None:
        self._shutdown = True
        self.clear_targets()
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
            self._executor = None
        if self._spin_thread is not None and self._spin_thread.is_alive():
            try:
                self._spin_thread.join(timeout=1.0)
            except Exception:
                pass
            self._spin_thread = None
        if self.navigate_to_pose_server is not None:
            try:
                self.navigate_to_pose_server.destroy()
            except Exception:
                pass
            self.navigate_to_pose_server = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
        self.pose_publisher = None
        self.odom_publishers = []
        self.target_subscriber = None
        self._robot = None
        self._last_pose_msg = None
        self._last_position = None
        self._last_odom_sample = None
