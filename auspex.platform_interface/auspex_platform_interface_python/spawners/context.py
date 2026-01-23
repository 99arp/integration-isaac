from dataclasses import dataclass
from typing import Callable, Dict

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface


@dataclass
class SpawnContext:
    pegasus_interface: PegasusInterface
    terrain_config: Dict
    warn: Callable[[str], None]
    info: Callable[[str], None]

    @property
    def world(self):
        return self.pegasus_interface.world

    @property
    def stage(self):
        return self.pegasus_interface.world.stage
