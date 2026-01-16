import asyncio

import carb
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from .objects.drone import Drone
from .objects.sensors.camera import CameraSensor
from .core.default_scene_manager import DefaultSceneManager


class Spawner:

    def __init__(self, config):
        carb.log_warn("Spawner initialized")
        self.config = config
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._pegasus_ready = False
        self._play_task = None
        self._spawn_task = None
        self._spawn_started = False
        self._spawn_complete = False
        objects_cfg = self.config.get("objects", {}) or {}
        self._drone_configs = objects_cfg.get("drones", []) or []
        self._max_drones = objects_cfg.get("max_drones", len(self._drone_configs))
        self._px4_dir = self.config.get("px4_dir", None)
        self._default_scene_manager = DefaultSceneManager(config_loader=self.config)
        self._spawned_drones = []
  
  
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
            await self.spawn_drones(self._drone_configs)
        except Exception as e:
            carb.log_error(f"Spawner PLAY failed: {e}")

    def on_play(self):
        # NOTE: PLAY can be triggered twice (UI callback + timeline event).
        # Also, some reset operations can cause repeated PLAY-like callbacks.
        # Make spawning idempotent: only spawn once per run.
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        if self._spawn_complete:
            return

        # Isaac Sim uses an asyncio loop; schedule asynchronously.
        if self._play_task is None or self._play_task.done():
            self._play_task = asyncio.ensure_future(self._on_play_async())

    def on_stop(self):
        carb.log_warn("Stop event received")
        # Allow spawning again after STOP.
        self._spawn_started = False
        self._spawn_complete = False

    def on_pause(self):
        carb.log_warn("Pause event received")
    
    def shutdown(self):
        carb.log_warn("Spawner shutdown")
    

    async def spawn_drones(self, drone_configs):
        if self._spawn_complete:
            return
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return

        self._spawn_started = True
        self._spawn_task = asyncio.current_task()

        # Enforce a cap as a safety net (config-driven).
        try:
            max_drones = int(self._max_drones) if self._max_drones is not None else None
        except Exception:
            max_drones = None
        if max_drones is not None and max_drones >= 0:
            drone_configs = list(drone_configs or [])[:max_drones]
        else:
            drone_configs = list(drone_configs or [])

        carb.log_warn(f"Spawning {len(drone_configs)} drones")

        # Reset the simulation ONCE before spawning, not per-drone.
        try:
            if getattr(self.pegasus_interface, "world", None) is not None:
                await self.pegasus_interface.world.reset_async()
        except Exception as e:
            carb.log_warn(f"World reset before spawning failed (continuing): {e}")

        for drone_cfg in drone_configs:
            px4_dir = self._px4_dir
            drone = Drone(
                pegasus_interface=self.pegasus_interface,
                px4_dir=px4_dir,
                drone_config=drone_cfg,
            )
            self._spawned_drones.append(drone)

        self._spawn_complete = True


