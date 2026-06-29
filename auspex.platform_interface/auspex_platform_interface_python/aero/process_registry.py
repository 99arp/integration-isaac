from __future__ import annotations

import subprocess
from dataclasses import dataclass

from .config import aero_key


@dataclass
class AeroLaunch:
    process: subprocess.Popen
    container: str
    container_home: str


class AeroProcessRegistry:
    def __init__(self) -> None:
        self._processes: dict[str, AeroLaunch] = {}
        self._aliases: dict[str, str] = {}

    def running(self, platform_id: str) -> AeroLaunch | None:
        launch = self._processes.get(aero_key(platform_id))
        if launch is not None and launch.process.poll() is None:
            return launch
        return None

    def register(self, platform_id: str, launch: AeroLaunch, aliases: set[str]) -> None:
        key = aero_key(platform_id)
        self._processes[key] = launch
        for alias in aliases:
            self._aliases[aero_key(alias)] = key

    def pop(self, entity: str) -> tuple[str, AeroLaunch] | tuple[None, None]:
        key = self._aliases.get(aero_key(entity), aero_key(entity))
        launch = self._processes.pop(key, None)
        if launch is None:
            return None, None
        self._aliases = {
            alias: target for alias, target in self._aliases.items() if target != key
        }
        return key, launch

    def keys(self) -> list[str]:
        return list(self._processes)
