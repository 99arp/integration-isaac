from __future__ import annotations

import os
import subprocess
import time
from dataclasses import dataclass
from typing import Callable

from .config import (
    AeroLaunchConfig,
    aero_key,
    aliases_for_spawn,
    build_launch_config,
    merged_aero_config,
)
from .diagnostics import warn_if_camera_port_will_not_match
from .docker_client import AeroDockerClient
from .policy import AeroLaunchPolicy, build_launch_policy
from .process_registry import AeroLaunch, AeroProcessRegistry
from .scripts import launch_command


@dataclass
class PendingAeroLaunch:
    spawn_config: dict
    config: AeroLaunchConfig
    policy: AeroLaunchPolicy
    first_attempt_time: float
    next_attempt_time: float


class DroneAeroManager:
    """Launch and stop per-drone AUSPEX-AERO processes."""

    def __init__(
        self,
        config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._config = config or {}
        self._warn = warn
        self._info = info
        self._docker = AeroDockerClient(warn)
        self._registry = AeroProcessRegistry()
        self._pending: dict[str, PendingAeroLaunch] = {}
        self._pending_aliases: dict[str, str] = {}

    def launch_for_drone(self, spawn_config: dict) -> None:
        aero_config = merged_aero_config(self._config, spawn_config)
        try:
            policy = build_launch_policy(aero_config)
        except Exception as exc:
            self._warn(f"[WorldManager] Invalid AERO launch policy: {exc}")
            return

        if policy.launch_mode == "disabled":
            return

        if policy.launch_mode == "manual":
            self._info("[WorldManager] AUSPEX-AERO launch skipped; launch_mode=manual")
            return

        try:
            config = build_launch_config(self._config, spawn_config)
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to build AERO launch config: {exc}")
            return

        self._attempt_launch(spawn_config, config, policy)

    def tick(self) -> None:
        if not self._pending:
            return

        now = time.monotonic()
        for key, pending in list(self._pending.items()):
            if pending.policy.retry_timeout_s > 0.0:
                age = now - pending.first_attempt_time
                if age >= pending.policy.retry_timeout_s:
                    self._warn(
                        "[WorldManager] AUSPEX-AERO retry expired for "
                        f"{pending.config.platform_id} after {age:.1f}s"
                    )
                    self._drop_pending(key)
                    continue

            if now < pending.next_attempt_time:
                continue

            pending.next_attempt_time = now + pending.policy.retry_interval_s
            self._attempt_launch(pending.spawn_config, pending.config, pending.policy)

    def _attempt_launch(
        self,
        spawn_config: dict,
        config: AeroLaunchConfig,
        policy: AeroLaunchPolicy,
    ) -> bool:
        existing = self._registry.running(config.platform_id)
        if existing is not None:
            self._info(f"[WorldManager] AUSPEX-AERO already running for {config.platform_id}")
            self._drop_pending(config.platform_id)
            return True

        if policy.require_container and not self._docker.container_running(config.container):
            if policy.should_retry:
                self._queue_pending(spawn_config, config, policy)
                return False
            self._warn(
                "[WorldManager] AUSPEX-AERO not launched for "
                f"{config.platform_id}: Docker container {config.container!r} is not running. "
                "Start VASA/vas_primum, then remove and respawn the runtime drone."
            )
            return False

        command = launch_command(config)
        try:
            os.makedirs(os.path.dirname(config.log_path), exist_ok=True)
            log_file = open(config.log_path, "ab", buffering=0)
            try:
                process = subprocess.Popen(
                    command,
                    stdout=log_file,
                    stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
            finally:
                log_file.close()
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to launch AUSPEX-AERO for {config.platform_id}: {exc}")
            return False

        self._registry.register(
            config.platform_id,
            AeroLaunch(
                process=process,
                container=config.container,
                container_home=config.container_home,
            ),
            aliases_for_spawn(spawn_config, config.platform_id),
        )
        warn_if_camera_port_will_not_match(spawn_config, config.platform_id, self._warn)
        self._info(
            "[WorldManager] AUSPEX-AERO launched for "
            f"{config.platform_id}: fc={config.fc_address}, log={config.log_path}"
        )
        self._drop_pending(config.platform_id)
        return True

    def _queue_pending(
        self,
        spawn_config: dict,
        config: AeroLaunchConfig,
        policy: AeroLaunchPolicy,
    ) -> None:
        key = aero_key(config.platform_id)
        now = time.monotonic()
        pending = self._pending.get(key)
        if pending is None:
            pending = PendingAeroLaunch(
                spawn_config=dict(spawn_config),
                config=config,
                policy=policy,
                first_attempt_time=now,
                next_attempt_time=now + policy.retry_interval_s,
            )
            self._pending[key] = pending
            for alias in aliases_for_spawn(spawn_config, config.platform_id):
                self._pending_aliases[aero_key(alias)] = key
            timeout = (
                "without timeout"
                if policy.retry_timeout_s == 0.0
                else f"for up to {policy.retry_timeout_s:.1f}s"
            )
            self._warn(
                "[WorldManager] AUSPEX-AERO launch queued for "
                f"{config.platform_id}: Docker container {config.container!r} is not running. "
                f"Retrying every {policy.retry_interval_s:.1f}s {timeout}."
            )
            return

        pending.spawn_config = dict(spawn_config)
        pending.config = config
        pending.policy = policy
        pending.next_attempt_time = now + policy.retry_interval_s

    def _drop_pending(self, entity: str) -> None:
        key = self._pending_aliases.get(aero_key(entity), aero_key(entity))
        if self._pending.pop(key, None) is None:
            return
        self._pending_aliases = {
            alias: target for alias, target in self._pending_aliases.items() if target != key
        }

    def stop_for_entity(self, entity: str) -> None:
        self._drop_pending(entity)
        _key, launch = self._registry.pop(entity)
        if launch is None:
            return
        self._docker.stop_container_launch(launch.container, launch.container_home)
        process = launch.process
        if process.poll() is not None:
            return
        try:
            process.terminate()
            process.wait(timeout=5.0)
        except Exception:
            try:
                process.kill()
            except Exception:
                pass

    def shutdown(self) -> None:
        self._pending.clear()
        self._pending_aliases.clear()
        for key in self._registry.keys():
            self.stop_for_entity(key)
