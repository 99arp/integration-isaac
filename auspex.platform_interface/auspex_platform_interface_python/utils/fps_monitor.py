from __future__ import annotations

import time
from typing import Any

import carb
import omni.kit.app
import omni.timeline


class HeadlessFpsMonitor:
    """Log Isaac Sim update and physics rates from headless-safe callbacks."""

    def __init__(self, config: Any) -> None:
        self._config = config
        monitor_cfg = config.get("performance_monitor", {}) if config else {}
        monitor_cfg = monitor_cfg or {}

        self.enabled = bool(monitor_cfg.get("enabled", True))
        self.log_period_s = max(1.0, float(monitor_cfg.get("log_period_s", 5.0)))
        self.log_when_paused = bool(monitor_cfg.get("log_when_paused", True))
        self.target_physics_hz = self._float_config("physics_hz", 0.0)
        self.target_render_hz = self._float_config("render_hz", 0.0)

        self._timeline = None
        self._update_sub = None
        self._window_start = time.perf_counter()
        self._last_update_time = None
        self._last_physics_time = None
        self._update_frames = 0
        self._physics_steps = 0
        self._update_dt_sum = 0.0
        self._physics_dt_sum = 0.0
        self._update_dt_max = 0.0
        self._physics_dt_max = 0.0

    def start(self) -> None:
        if not self.enabled or self._update_sub is not None:
            return
        try:
            self._timeline = omni.timeline.get_timeline_interface()
            stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_sub = stream.create_subscription_to_pop(self._on_update)
            carb.log_info(
                "[Perf] FPS monitor enabled "
                f"(period={self.log_period_s:.1f}s, "
                f"target_physics_hz={self._fmt_hz(self.target_physics_hz)}, "
                f"target_render_hz={self._fmt_hz(self.target_render_hz)})"
            )
        except Exception as exc:
            carb.log_warn(f"[Perf] Failed to start FPS monitor: {exc}")
            self._update_sub = None

    def stop(self) -> None:
        if self._update_sub is not None:
            try:
                self._update_sub.unsubscribe()
            except Exception:
                pass
        self._update_sub = None

    def on_physics_step(self, step: float) -> None:
        if not self.enabled:
            return
        now = time.perf_counter()
        if self._last_physics_time is not None:
            dt = max(0.0, now - self._last_physics_time)
            self._physics_dt_sum += dt
            self._physics_dt_max = max(self._physics_dt_max, dt)
        self._last_physics_time = now
        self._physics_steps += 1

    def _on_update(self, event) -> None:
        if not self.enabled:
            return
        now = time.perf_counter()
        if self._last_update_time is not None:
            dt = max(0.0, now - self._last_update_time)
            self._update_dt_sum += dt
            self._update_dt_max = max(self._update_dt_max, dt)
        self._last_update_time = now
        self._update_frames += 1

        if now - self._window_start < self.log_period_s:
            return
        if not self.log_when_paused and not self._is_playing():
            self._reset_window(now)
            return
        self._log_window(now)
        self._reset_window(now)

    def _log_window(self, now: float) -> None:
        elapsed = max(1e-6, now - self._window_start)
        update_fps = self._update_frames / elapsed
        physics_fps = self._physics_steps / elapsed
        update_avg_ms = (self._update_dt_sum / max(1, self._update_frames - 1)) * 1000.0
        physics_avg_ms = (self._physics_dt_sum / max(1, self._physics_steps - 1)) * 1000.0
        state = self._timeline_state()
        carb.log_info(
            "[Perf] "
            f"state={state} "
            f"kit_update_fps={update_fps:.1f} "
            f"physics_fps={physics_fps:.1f} "
            f"frames={self._update_frames} "
            f"physics_steps={self._physics_steps} "
            f"update_dt_avg_ms={update_avg_ms:.2f} "
            f"update_dt_max_ms={self._update_dt_max * 1000.0:.2f} "
            f"physics_dt_avg_ms={physics_avg_ms:.2f} "
            f"physics_dt_max_ms={self._physics_dt_max * 1000.0:.2f} "
            f"target_render_hz={self._fmt_hz(self.target_render_hz)} "
            f"target_physics_hz={self._fmt_hz(self.target_physics_hz)}"
        )

    def _reset_window(self, now: float) -> None:
        self._window_start = now
        self._update_frames = 0
        self._physics_steps = 0
        self._update_dt_sum = 0.0
        self._physics_dt_sum = 0.0
        self._update_dt_max = 0.0
        self._physics_dt_max = 0.0

    def _timeline_state(self) -> str:
        try:
            if self._timeline is None:
                return "unknown"
            if self._timeline.is_playing():
                return "playing"
            if self._timeline.is_stopped():
                return "stopped"
            return "paused"
        except Exception:
            return "unknown"

    def _is_playing(self) -> bool:
        try:
            return bool(self._timeline and self._timeline.is_playing())
        except Exception:
            return False

    def _float_config(self, key: str, default: float) -> float:
        try:
            return float(self._config.get(key, default))
        except Exception:
            return float(default)

    @staticmethod
    def _fmt_hz(value: float) -> str:
        if value <= 0.0:
            return "unknown"
        return f"{value:.1f}"
