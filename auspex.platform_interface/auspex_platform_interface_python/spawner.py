import asyncio

import carb
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from .objects.drone import Drone
from .objects.sensors.camera import CameraSensor


class Spawner:

    def __init__(self, config):
        carb.log_warn("Spawner initialized")
        self.config = config
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._pegasus_ready = False
        self._play_task = None
        self._drone_configs = self.config.get("objects", {}).get("drones", [])
        self._px4_dir = self.config.get("px4_dir", None)

    async def _ensure_pegasus_ready(self) -> None:
        if self._pegasus_ready:
            return

        # Pegasus requires its world/simulation context to be initialized before
        # vehicles are created (otherwise world/stage can be None).
        self.pegasus_interface.initialize_world()
        await self.pegasus_interface.world.initialize_simulation_context_async()
        self._pegasus_ready = True

    async def _on_play_async(self) -> None:
        try:
            await self._ensure_pegasus_ready()
            self.spawn_drones(self._drone_configs)
        except Exception as e:
            carb.log_error(f"Spawner PLAY failed: {e}")

    def on_play(self):
        if self._pegasus_ready:
            self.spawn_drones(self._drone_configs)
            return

        # Isaac Sim uses an asyncio loop; initialize Pegasus asynchronously.
        if self._play_task is None or self._play_task.done():
            self._play_task = asyncio.ensure_future(self._on_play_async())
    def on_stop(self):
        carb.log_warn("Stop event received")

    def on_pause(self):
        carb.log_warn("Pause event received")
    
    def shutdown(self):
        carb.log_warn("Spawner shutdown")
    

    def spawn_drones(self, drone_configs):
        carb.log_warn(f"Spawning {len(drone_configs)} drones")
        for drone_cfg in drone_configs:
            name = drone_cfg.get("name")
            position = drone_cfg.get("position", [0.0, 0.0, 0.0])
            px4_dir = self._px4_dir
            drone = Drone(
                pegasus_interface=self.pegasus_interface,
                px4_dir=px4_dir,
                drone_config=drone_cfg,
            )


