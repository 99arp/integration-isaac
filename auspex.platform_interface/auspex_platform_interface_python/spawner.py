import asyncio
from .utils.terminal_logger import warn, info
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from isaacsim.core.api.world import World

from .spawners.drone_spawner import DroneSpawner
from .spawners.carter_spawner import CarterSpawner
from .spawners.people_spawner import PeopleSpawner
from .spawners.context import SpawnContext
from .utils.log_viewer import LogViewer
from .objects.vegetation import Forest
from .core.default_scene_manager import DefaultSceneManager
from .objects.vegetation.forest_config import forest_config_from_dict
from .utils.physics import setup_physics
from .utils.position_helper import ensure_terrain_collider

import rclpy
import omni.kit.app
class Spawner:

    def __init__(self, config):
        warn("Spawner initialized")
        self.config = config
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._pegasus_ready = False
        self._play_task = None
        self._spawn_task = None
        self._spawn_started = False
        self._spawn_complete = False
        self._drone_configs = self.config.get("objects", {}).get("drones", [])
        self._people_configs = self.config.get("objects", {}).get("people", [])
        self._carter_configs = self.config.get("objects", {}).get("carters", [])
        self._forest_config = self.config.get("objects", {}).get("forest", {})
        self._terrain_config = self.config.get("objects", {}).get("terrain_config", {})
        self._px4_dir = self.config.get("px4_dir", None)
        self._people_spawner = PeopleSpawner(self._people_configs, self._terrain_config)
        self._carter_spawner = CarterSpawner(self._carter_configs, self._terrain_config)
        self._drone_spawner = DroneSpawner(self._drone_configs, self._px4_dir)
        self._default_scene_manager = DefaultSceneManager(config_loader=self.config)
        self.spawned_drones = self._drone_spawner.spawned
        self._ctx = None
        try:
            rclpy.init()
        except Exception:
            warn("RCLPY already initialized")
        # Log viewer subprocess management
        self._log_viewer = LogViewer(self._drone_configs, warn, info)
        # self._log_viewer.start()

    async def _ensure_pegasus_ready(self) -> None:
        if self._pegasus_ready:
            return

        # Pegasus requires its world/simulation context to be initialized before
        # vehicles are created (otherwise world/stage can be None).
        if getattr(self.pegasus_interface, "world", None) is not None and not hasattr(self.pegasus_interface.world, "_scene"):
            warn("[Spawner] World missing _scene; clearing World singleton before init")
            World.clear_instance()
        self.pegasus_interface.initialize_world()
        if not hasattr(self.pegasus_interface.world, "_scene"):
            warn("[Spawner] World still missing _scene after init; retrying")
            World.clear_instance()
            self.pegasus_interface.initialize_world()
        await self.pegasus_interface.world.initialize_simulation_context_async()
        self._pegasus_ready = True

    async def _on_play_async(self) -> None:
        try:
            #TODO : Move phyics to default secene manager and make input configurable via config file
            # setup_physics(hz=60) 
            #self._default_scene_manager.load_gps_scene(self._terrain_config)
            # ensure_terrain_collider()
            self._default_scene_manager.load_gps_scene(config=self._terrain_config)
            await omni.kit.app.get_app().next_update_async()
            await self._ensure_pegasus_ready()
            await self.spawn_forest(self._forest_config)
            terrain_path = self._terrain_config.get("terrain_path", "/World/Terrain")
            try:
                ensure_terrain_collider(terrain_path=terrain_path)
            except Exception as e:
                warn(f"[Spawner] terrain collider setup failed: {e}")
            await omni.kit.app.get_app().next_update_async()
            # cook colliders 
            await self.pegasus_interface.world.reset_async()
            await omni.kit.app.get_app().next_update_async() 
            
            #await self.spawn_drones(self._drone_configs)
            self._ctx = self._build_ctx()
            ctx = self._ctx
            # await self._drone_spawner.spawn(ctx)
            await self._people_spawner.spawn(ctx)
            await self._carter_spawner.spawn(ctx)

            # setup_physics(hz=60) # defaults to 60 Hz and /World/PhysicsScene
        except Exception as e:
            warn(f"Spawner PLAY failed: {e}")

    def on_play(self):
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        if self._spawn_complete:
            return
        

        # Isaac Sim uses an asyncio loop; initialize Pegasus asynchronously.
        if self._play_task is None or self._play_task.done():
            self._play_task = asyncio.ensure_future(self._on_play_async())
    def on_stop(self):
        warn("Stop event received")

    def on_pause(self):
        warn("Pause event received")
    
    def shutdown(self):
        # Stop the log viewer first
        self._log_viewer.stop()

        ctx = self._ctx or self._build_ctx()
        self._drone_spawner.clear(ctx)
        self._people_spawner.clear(ctx)
        self._carter_spawner.clear(ctx)

        self.pegasus_interface.world.clear_all_callbacks()
        self._default_scene_manager.cleanup()


    async def spawn_drones(self, drone_configs):
        if self._spawn_complete:
            return
        
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        self._spawn_task = asyncio.current_task()
        self._spawn_started = True

        ctx = self._ctx or self._build_ctx()
        self._drone_spawner = DroneSpawner(drone_configs, self._px4_dir)
        self.spawned_drones = self._drone_spawner.spawned
        await self._drone_spawner.spawn(ctx)
        self._spawn_complete = True

    async def spawn_people(self, person_configs):
        ctx = self._ctx or self._build_ctx()
        spawner = PeopleSpawner(person_configs, self._terrain_config)
        await spawner.spawn(ctx)

    async def spawn_carters(self, carter_configs):
        ctx = self._ctx or self._build_ctx()
        spawner = CarterSpawner(carter_configs, self._terrain_config)
        await spawner.spawn(ctx)

    async def spawn_forest(self, forest_config):
        warn("Spawning forest")
        forest_config = forest_config_from_dict(forest_config)
        forest = Forest(forest_config=forest_config)

    def _build_ctx(self):
        return SpawnContext(
            pegasus_interface=self.pegasus_interface,
            terrain_config=self._terrain_config,
            warn=warn,
            info=info,
        )
        
