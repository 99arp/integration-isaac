from __future__ import annotations

import subprocess
from typing import Callable

from .scripts import stop_command


class AeroDockerClient:
    def __init__(self, warn: Callable[[str], None]) -> None:
        self._warn = warn

    def container_running(self, container: str) -> bool:
        try:
            result = subprocess.run(
                ["docker", "inspect", "-f", "{{.State.Running}}", container],
                capture_output=True,
                text=True,
                timeout=3.0,
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Could not inspect Docker container {container!r}: {exc}")
            return False
        return result.returncode == 0 and result.stdout.strip().lower() == "true"

    def stop_container_launch(self, container: str, container_home: str) -> None:
        if not container or not container_home:
            return
        if not self.container_running(container):
            return

        try:
            subprocess.run(
                stop_command(container, container_home),
                capture_output=True,
                text=True,
                timeout=5.0,
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to stop AUSPEX-AERO in {container!r}: {exc}")
