import asyncio
import time
from pathlib import Path
from .utils.terminal_logger import warn, info
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from isaacsim.core.api.world import World

from .spawners.drone_spawner import DroneSpawner
from .spawners.carter_spawner import CarterSpawner
from .spawners.people_spawner import PeopleSpawner
from .spawners.animal_spawner import AnimalSpawner
from .spawners.generic_object_spawner import GenericObjectSpawner
from .spawners.context import SpawnContext
from .objects.vegetation import Forest
from .core.default_scene_manager import DefaultSceneManager
from .core.agent_registry import clear_agent_registry
from .objects.vegetation.forest_config import forest_config_from_dict
from .utils.physics import setup_physics
from .utils.position_helper import ensure_terrain_collider
from .utils.startup_view import focus_startup_view_on_target
from .lifecycle import (
    DroneAeroLifecycle,
    RuntimeEntitySpawner,
    SceneCacheController,
    SpawnContextFactory,
    TreeAvoidanceController,
    WorldManagerRosNode,
    WorldReadyBarrier,
)

import rclpy
import omni.kit.app
import omni.timeline
import omni.usd


class NormalSpawner:
    def __init__(self, config):
        warn("NormalSpawner initialized")
        self.config = config
        self.warn = warn
        self.info = info
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._pegasus_ready = False
        self._scene_ready = False
        self._play_task = None
        self._spawn_task = None
        self._spawn_started = False
        self._spawn_complete = False
        self._drone_configs = self.config.get("objects", {}).get("drones", [])
        self._people_configs = self.config.get("objects", {}).get("people", [])
        self._carter_configs = self.config.get("objects", {}).get("carters", [])
        self._animal_configs = self.config.get("objects", {}).get("animals", [])
        self._object_configs = self.config.get("objects", {}).get("objects", [])
        self._forest_config = self.config.get("objects", {}).get("forest", {})
        self._terrain_config = self.config.get("objects", {}).get("terrain_config", {})
        self._px4_dir = self.config.get("px4_dir", None)
        self._people_spawner = PeopleSpawner(self._people_configs, self._terrain_config)
        self._carter_spawner = CarterSpawner(self._carter_configs, self._terrain_config)
        self._animal_spawner = AnimalSpawner(self._animal_configs, self._terrain_config)
        self._object_spawner = GenericObjectSpawner(self._object_configs, self._terrain_config)
        self._drone_spawner = DroneSpawner(self._drone_configs, self._px4_dir, self._terrain_config)
        self._default_scene_manager = DefaultSceneManager(config_loader=self.config)
        self._scene_cache_controller = SceneCacheController(
            root_dir=Path(__file__).resolve().parent,
            scene_cache_config=self.config.get("scene_cache", {}) or {},
            terrain_config=self._terrain_config,
            forest_config=self._forest_config,
            warn=warn,
            info=info,
        )
        self._world_ready_barrier = WorldReadyBarrier(
            config=self.config.get("world_ready", {}) or {},
            terrain_config=self._terrain_config,
            forest_config=self._forest_config,
            active_stage_has_terrain=self._scene_cache_controller.active_stage_has_terrain,
            info=info,
        )
        self.spawned_drones = self._drone_spawner.spawned
        self._startup_view_cfg = self.config.get("startup_view", {}) or {}
        self._avoidance_config = self.config.get("avoidance", {}) or {}
        self._spawn_context_factory = SpawnContextFactory(
            terrain_config=self._terrain_config,
            forest_config=self._forest_config,
            pegasus_interface=self.pegasus_interface,
            warn=warn,
            info=info,
        )
        self._tree_avoidance_controller = TreeAvoidanceController(
            avoidance_config=self._avoidance_config,
            forest_config=self._forest_config,
            warn=warn,
            info=info,
        )
        self._ctx = None
        world_manager_config = self.config.get("world_manager", {}) or {}
        self._drone_aero_lifecycle = DroneAeroLifecycle(
            world_manager_config.get("aero"),
            warn,
            info,
        )
        try:
            rclpy.init()
        except Exception:
            warn("RCLPY already initialized")
        self._runtime_entity_spawner = RuntimeEntitySpawner(self)
        self._world_manager = WorldManagerRosNode(
            self._runtime_entity_spawner,
            world_manager_config,
            warn,
            info,
        )
        self._drone_aero_lifecycle.start()
        self._world_manager.start()
    def on_play(self):
        if self._play_task is not None and not self._play_task.done():
            return
        if self._scene_ready:
            return
        

        # Isaac Sim uses an asyncio loop; initialize Pegasus asynchronously.
        self._play_task = asyncio.ensure_future(self._on_play_async())
    def on_stop(self):
        warn("Stop event received")

    def on_pause(self):
        warn("Pause event received")
    
    def shutdown(self):
        if self._world_manager is not None:
            self._world_manager.shutdown()
            self._world_manager = None
        self._drone_aero_lifecycle.shutdown()

        self._tree_avoidance_controller.clear()
        clear_agent_registry()
        ctx = self._ctx or self._build_ctx()
        self._drone_spawner.clear(ctx)
        self._people_spawner.clear(ctx)
        self._carter_spawner.clear(ctx)
        self._animal_spawner.clear(ctx)
        self._object_spawner.clear(ctx)

        self.pegasus_interface.world.clear_all_callbacks()
        self._default_scene_manager.cleanup()

    def clear_scene_cache(self) -> int:
        return self._scene_cache_controller.clear_all()

    async def ensure_scene_ready(self, timeout_s: float = 180.0) -> None:
        if self._scene_ready:
            return

        # Runtime spawn requests (e.g. /world_manager/add) can arrive before the
        # auto-play scene build has finished. Failing the batch once here silently
        # drops drones/carters (and skips launch_for_drone) with no retry, so
        # instead wait for the scene to become ready: share an in-flight build if
        # there is one, otherwise drive a build ourselves and let concurrent
        # callers await the same task.
        deadline = time.monotonic() + timeout_s
        waited = False
        while not self._scene_ready:
            task = self._play_task
            if task is not None and task is not asyncio.current_task() and not task.done():
                try:
                    await task
                except Exception:
                    pass
            else:
                self._play_task = asyncio.ensure_future(self._on_play_async())
                try:
                    await self._play_task
                except Exception:
                    pass

            if self._scene_ready:
                return
            if time.monotonic() >= deadline:
                raise RuntimeError("scene did not become ready for runtime spawning")
            if not waited:
                warn("[Spawner] scene not ready yet; runtime spawn waiting for scene build...")
                waited = True
            await asyncio.sleep(0.5)

    def runtime_spawn_context(self) -> SpawnContext:
        ctx = self._ctx or self._build_ctx()
        self._ctx = ctx
        return ctx

    def _spawn_on_play_enabled(self) -> bool:
        spawn_cfg = self.config.get("spawn_objects", {}) or {}
        return bool(spawn_cfg.get("on_play", True))


    async def spawn_drones(self, ctx: SpawnContext):
        if self._spawn_complete:
            return

        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        self._spawn_task = asyncio.current_task()
        self._spawn_started = True

        await self._drone_spawner.spawn(ctx)
        self.spawned_drones = self._drone_spawner.spawned
        self.launch_aero_for_drones(self._drone_configs)
        self._spawn_complete = True

    def launch_aero_for_drones(self, drone_configs) -> None:
        self._drone_aero_lifecycle.launch_for_drones(drone_configs)

    def stop_aero_for_entity(self, entity: str) -> None:
        self._drone_aero_lifecycle.stop_for_entity(entity)

    async def spawn_people(self, ctx: SpawnContext):
        await self._people_spawner.spawn(ctx)

    async def spawn_carters(self, ctx: SpawnContext):
        await self._carter_spawner.spawn(ctx)

    async def spawn_animals(self, ctx: SpawnContext):
        await self._animal_spawner.spawn(ctx)

    async def spawn_objects(self, ctx: SpawnContext):
        await self._object_spawner.spawn(ctx)

    async def spawn_forest(self, forest_config):
        warn("Spawning forest")
        geo_converter = self._spawn_context_factory.build_geo_converter()
        forest_config = forest_config_from_dict(forest_config, geo_converter=geo_converter)
        forest = Forest(forest_config=forest_config)

    async def _on_play_async(self) -> None:
        try:
            await self._wait_for_stage_ready()
            self._apply_physics_settings()
            used_cache = await self._scene_cache_controller.load_scene(self._default_scene_manager)
            await self._ensure_pegasus_ready()
            self._set_global_gps_origin()
            self._clear_spawned_agents()
            await self._spawn_scene_objects(used_cache)
            await self._world_ready_barrier.wait()
            self._scene_ready = True
            await self._ensure_timeline_playing()
            if self._world_manager is not None:
                self._world_manager.advertise_ready()

        except Exception as e:
            warn(f"Spawner PLAY failed: {e}")

    async def _ensure_timeline_playing(self) -> None:
        """World resets during scene build stop physics; resume before ready."""
        world = getattr(self.pegasus_interface, "world", None)
        if world is not None:
            try:
                if not world.is_playing():
                    warn("[Spawner] World stopped after scene build; resuming before world-ready")
                    await world.play_async()
                    await omni.kit.app.get_app().next_update_async()
                    if world.is_playing():
                        info("[Spawner] World playback resumed before world-ready")
                        return
                    warn("[Spawner] World still not playing after play_async request")
            except Exception as exc:
                warn(f"[Spawner] Failed to resume world playback before ready: {exc}")

        try:
            timeline = omni.timeline.get_timeline_interface()
        except Exception as exc:
            warn(f"[Spawner] Failed to acquire timeline before ready: {exc}")
            return

        if timeline.is_playing():
            return

        warn("[Spawner] Timeline stopped after scene build; resuming before world-ready")
        try:
            timeline.play()
        except Exception as exc:
            warn(f"[Spawner] Failed to resume timeline before ready: {exc}")
            return

        app = omni.kit.app.get_app()
        for _ in range(5):
            await app.next_update_async()
            if timeline.is_playing():
                info("[Spawner] Timeline playback resumed before world-ready")
                return

        warn("[Spawner] Timeline still not playing after resume request")

    async def _ensure_pegasus_ready(self) -> None:
        if self._pegasus_ready:
            return

        # Pegasus requires its world/simulation context to be initialized before
        # vehicles are created (otherwise world/stage can be None).
        if getattr(self.pegasus_interface, "world", None) is not None and not hasattr(self.pegasus_interface.world, "_scene"):
            warn("[Spawner] World missing _scene; clearing World singleton before init")
            World.clear_instance()

        # Override the default Pegasus physics_dt (1/250) with our configured rate.
        physics_hz = float(self.config.get("physics_hz", 60))
        physics_dt = 1.0 / physics_hz
        # Render rate is decoupled from physics. Lowering it (e.g. 30 Hz) roughly
        # halves GPU work without affecting flight dynamics. See render_hz.
        render_hz = float(self.config.get("render_hz", 60))
        rendering_dt = 1.0 / render_hz
        self.pegasus_interface.set_world_settings(
            physics_dt=physics_dt,
            rendering_dt=rendering_dt,
        )
        info(f"[Spawner] Pegasus world settings: physics_dt={physics_dt:.6f} ({physics_hz} Hz), rendering_dt={rendering_dt:.6f} ({render_hz} Hz)")

        self.pegasus_interface.initialize_world()
        if not hasattr(self.pegasus_interface.world, "_scene"):
            warn("[Spawner] World still missing _scene after init; retrying")
            World.clear_instance()
            self.pegasus_interface.initialize_world()
        await self.pegasus_interface.world.initialize_simulation_context_async()
        self._pegasus_ready = True

    async def _wait_for_stage_ready(self) -> None:
        # Wait until the USD stage is actually available.
        app = omni.kit.app.get_app()
        for _ in range(20):
            stage = omni.usd.get_context().get_stage()
            if stage and stage.GetRootLayer():
                return
            await app.next_update_async()
        warn("[Spawner] Stage not ready after 20 frames; proceeding anyway")

    def _apply_physics_settings(self) -> None:
        # Apply physics timestep to the PhysX scene (matches Pegasus world physics_dt)
        physics_hz = float(self.config.get("physics_hz", 60))
        setup_physics(hz=physics_hz)

    def _set_global_gps_origin(self) -> None:
        # Set the Pegasus global GPS origin to the canonical AOI centre anchor.
        try:
            tc = self._terrain_config
            self.pegasus_interface.set_global_coordinates(
                latitude=float(tc["lat"]),
                longitude=float(tc["lon"]),
                altitude=float(tc.get("origin_alt", 0.0)),
            )
            info(f"[Spawner] Pegasus GPS origin set to ({tc['lat']}, {tc['lon']})")
        except Exception as e:
            warn(f"[Spawner] Failed to set Pegasus GPS origin: {e}")

    async def _spawn_scene_objects(self, used_cache: bool) -> None:
        if not used_cache:
            await self.spawn_forest(self._forest_config)
        terrain_path = self._scene_cache_controller.terrain_path()
        try:
            ensure_terrain_collider(terrain_path=terrain_path)
        except Exception as e:
            raise RuntimeError(f"terrain collider setup failed: {e}") from e
        await omni.kit.app.get_app().next_update_async()
        # cook colliders
        await self.pegasus_interface.world.reset_async()
        await omni.kit.app.get_app().next_update_async()

        # Save cache BEFORE spawning agents so drones/people/carters
        # are not persisted in the cached USD.
        self._scene_cache_controller.save_if_needed(used_cache, self._default_scene_manager)

        # Use one shared spawn context per scene build so glade slot
        # reservations are shared across drones, people, and carters.
        ctx = self._build_ctx()
        self._ctx = ctx
        if self._spawn_on_play_enabled():
            await self.spawn_drones(ctx)
            await omni.kit.app.get_app().next_update_async()
            focus_startup_view_on_target(
                spawned_drones=self.spawned_drones,
                startup_view_cfg=self._startup_view_cfg,
                warn_fn=warn,
                info_fn=info,
            )
            await self.spawn_people(ctx)
            await self.spawn_carters(ctx)
            await self.spawn_animals(ctx)
            await self.spawn_objects(ctx)
        else:
            info("[Spawner] spawn_objects.on_play=false; skipping initial drones/people/carters/animals/objects")
        self._tree_avoidance_controller.setup(ctx)

    def _clear_spawned_agents(self) -> None:
        self._tree_avoidance_controller.clear()
        clear_agent_registry()
        ctx = self._ctx or self._build_ctx()
        for spawner in (self._people_spawner, self._carter_spawner, self._animal_spawner, self._object_spawner, self._drone_spawner):
            try:
                spawner.clear_stale_prims()
            except Exception:
                pass
            try:
                spawner.clear(ctx)
            except Exception:
                pass
        self._ctx = None

    def _build_ctx(self):
        return self._spawn_context_factory.build()


# Backwards-compatible public name used by extension.py.
Spawner = NormalSpawner
