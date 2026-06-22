import asyncio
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
from .utils.log_viewer import LogViewer
from .objects.vegetation import Forest
from .core.default_scene_manager import DefaultSceneManager
from .core.geo_ref import GeoRefConfig, TerrainGeoConverter
from .core.agent_registry import clear_agent_registry
from .core.tree_avoidance import (
    build_tree_field_from_instancer,
    clear_tree_field,
    dump_tree_field,
    set_tree_field,
    tree_field_dump_path,
)
from .objects.vegetation.forest_config import forest_config_from_dict
from .utils.physics import setup_physics
from .utils.position_helper import ensure_terrain_collider
from .utils.scene_cache import SceneCache, compute_scene_cache_key, resolve_cache_dir
from .utils.startup_view import focus_startup_view_on_target
from .runtime_spawner import RuntimeSpawner
from .world_manager import WorldManagerRosNode

import rclpy
import omni.kit.app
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
        scene_cache_cfg = self.config.get("scene_cache", {}) or {}
        cache_enabled = bool(scene_cache_cfg.get("enabled", True))
        scene_cache_dir = scene_cache_cfg.get("dir")
        if not scene_cache_dir:
            temp_output_dir = self._terrain_config.get("temp_output_dir")
            if temp_output_dir:
                scene_cache_dir = str(Path(temp_output_dir) / "scene_cache")
        cache_dir = resolve_cache_dir(Path(__file__).resolve().parent, scene_cache_dir)
        cache_key = compute_scene_cache_key(self._terrain_config, self._forest_config)
        self._scene_cache = SceneCache(cache_dir=cache_dir, key=cache_key, enabled=cache_enabled)
        self._force_rebuild = False
        self.spawned_drones = self._drone_spawner.spawned
        self._startup_view_cfg = self.config.get("startup_view", {}) or {}
        self._avoidance_config = self.config.get("avoidance", {}) or {}
        self._ctx = None
        try:
            rclpy.init()
        except Exception:
            warn("RCLPY already initialized")
        self._runtime_spawner = RuntimeSpawner(self)
        self._world_manager = WorldManagerRosNode(
            self._runtime_spawner,
            self.config.get("world_manager", {}) or {},
            warn,
            info,
        )
        self._world_manager.start()
        # Log viewer subprocess management
        self._log_viewer = LogViewer(self._drone_configs, warn, info)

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

        # Stop the log viewer first
        #self._log_viewer.stop()

        clear_tree_field()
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
        removed = 0
        try:
            removed = self._scene_cache.clear_all()
        except Exception:
            removed = 0
        self._force_rebuild = True
        info(f"[Spawner] Scene cache cleared ({removed} file(s)). Rebuild forced on next play.")
        return removed

    async def ensure_scene_ready(self) -> None:
        if self._scene_ready:
            return

        if self._play_task is not None and not self._play_task.done():
            await self._play_task
            if self._scene_ready:
                return

        self._play_task = asyncio.current_task()
        await self._on_play_async()
        if not self._scene_ready:
            raise RuntimeError("scene did not become ready for runtime spawning")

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
        self._spawn_complete = True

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
        geo_converter = self._build_geo_converter()
        forest_config = forest_config_from_dict(forest_config, geo_converter=geo_converter)
        forest = Forest(forest_config=forest_config)

    async def _on_play_async(self) -> None:
        try:
            await self._wait_for_stage_ready()
            self._apply_physics_settings()
            used_cache = await self._load_scene_with_cache()
            await self._ensure_pegasus_ready()
            self._set_global_gps_origin()
            self._clear_spawned_agents()
            await self._spawn_scene_objects(used_cache)
            self._scene_ready = True

        except Exception as e:
            warn(f"Spawner PLAY failed: {e}")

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
        # halves GPU work without affecting flight dynamics. See demo.render_hz.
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
        terrain_path = self._terrain_config.get("prim_path", self._terrain_config.get("terrain_path", "/World/Terrain"))
        try:
            ensure_terrain_collider(terrain_path=terrain_path)
        except Exception as e:
            warn(f"[Spawner] terrain collider setup failed: {e}")
        await omni.kit.app.get_app().next_update_async()
        # cook colliders
        await self.pegasus_interface.world.reset_async()
        await omni.kit.app.get_app().next_update_async()

        # Save cache BEFORE spawning agents so drones/people/carters
        # are not persisted in the cached USD.
        self._save_scene_cache_if_needed(used_cache)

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
        self._setup_tree_avoidance(ctx)

    def _setup_tree_avoidance(self, ctx) -> None:
        """Publish the tree obstacle field so controllers route legs around trunks."""
        av_cfg = dict(self._avoidance_config)
        if not av_cfg.get("enabled", True):
            clear_tree_field()
            return

        stage = omni.usd.get_context().get_stage()
        try:
            fcfg = forest_config_from_dict(self._forest_config, geo_converter=ctx.geo_converter)
            instancer_path = f"{fcfg.root_path.rstrip('/')}/{fcfg.instancer_path}"
            field = build_tree_field_from_instancer(
                stage,
                instancer_path,
                trunk_radius_m=float(av_cfg.get("trunk_radius_m", 0.45)),
            )
        except Exception as e:
            warn(f"[Spawner] Tree avoidance setup failed; agents use straight paths: {e}")
            clear_tree_field()
            return

        if field is None or field.count == 0:
            info("[Spawner] Tree avoidance: no trees found; agents use straight paths.")
            clear_tree_field()
            return

        set_tree_field(field)
        info(f"[Spawner] Tree avoidance active around {field.count} trees.")

        try:
            canopy_range = self._forest_config.get("canopy_height_range_m") or [10.0, 30.0]
            canopy_top = float(canopy_range[-1])
            dump_path = tree_field_dump_path()
            dump_tree_field(
                field,
                dump_path,
                canopy_top_m=canopy_top,
                clearance_m=float(av_cfg.get("drone_clearance_m", 1.5)),
                margin_m=float(av_cfg.get("margin_m", 0.1)),
            )
            info(f"[Spawner] Tree field dumped for drone avoidance -> {dump_path}")
        except Exception as e:
            warn(f"[Spawner] Tree field dump failed; drones use straight paths: {e}")

    async def _load_scene_with_cache(self) -> bool:
        used_cache = False
        if self._scene_cache.enabled and not self._force_rebuild and self._scene_cache.exists():
            try:
                if self._scene_cache_is_valid():
                    info(f"[Spawner] Loading cached scene: {self._scene_cache.usd_path}")
                    self._default_scene_manager.load_cached_scene(str(self._scene_cache.usd_path))
                    used_cache = True
            except Exception as e:
                warn(f"[Spawner] Failed to load cached scene: {e}")
        if not used_cache:
            self._default_scene_manager.load_gps_scene(config=self._terrain_config)
            self._force_rebuild = False
        await omni.kit.app.get_app().next_update_async()
        return used_cache

    def _save_scene_cache_if_needed(self, used_cache: bool) -> None:
        if used_cache or not self._scene_cache.enabled:
            return
        try:
            self._scene_cache.ensure_dir()
            self._default_scene_manager.save_stage_flattened(
                str(self._scene_cache.usd_path)
            )
            info(f"[Spawner] Saved scene cache: {self._scene_cache.usd_path}")
        except Exception as e:
            warn(f"[Spawner] Scene cache save failed: {e}")

    def _clear_spawned_agents(self) -> None:
        clear_tree_field()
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

    def _dem_cache_path(self):
        try:
            from .objects.terrain import make_aoi_polygons, compute_dem_cache_key
            from .core.geo_ref import utm_epsg_from_lonlat
        except Exception as exc:
            warn(f"[Spawner] DEM cache check unavailable: {exc}")
            return None
        tc = self._terrain_config or {}
        temp_output_dir = tc.get("temp_output_dir")
        if not temp_output_dir:
            return None
        try:
            lon = float(tc["lon"])
            lat = float(tc["lat"])
            aoi_length_m = float(tc.get("aoi_length_m", 1000.0))
            aoi_width_m = float(tc.get("aoi_width_m", 1000.0))
            dem_type = str(tc.get("dem_type", "COP30"))
            utm_epsg = utm_epsg_from_lonlat(lon, lat)
            _, aoi_wgs = make_aoi_polygons(lon, lat, aoi_length_m, aoi_width_m, utm_epsg)
            key_hash, _ = compute_dem_cache_key(aoi_wgs, dem_type)
        except Exception as exc:
            warn(f"[Spawner] DEM cache check failed: {exc}")
            return None
        return Path(temp_output_dir) / f"dem_{dem_type}_{key_hash}.tif"

    def _scene_cache_is_valid(self) -> bool:
        try:
            if not self._scene_cache.exists():
                return False
            if bool((self._terrain_config or {}).get("ignore_heightmap", False)):
                return True
            dem_path = self._dem_cache_path()
            if dem_path is None:
                info("[Spawner] Scene cache ignored: DEM cache path unknown.")
                return False
            if not dem_path.exists():
                info("[Spawner] Scene cache ignored: DEM cache missing.")
                return False
            scene_mtime = self._scene_cache.usd_path.stat().st_mtime
            dem_mtime = dem_path.stat().st_mtime
            if dem_mtime > scene_mtime:
                info("[Spawner] Scene cache ignored: DEM cache newer than scene.")
                return False
        except Exception as exc:
            warn(f"[Spawner] Scene cache validation failed: {exc}")
            return False
        return True

    def _build_ctx(self):
        geo_converter = self._build_geo_converter()
        glades = ()
        try:
            forest_cfg = forest_config_from_dict(self._forest_config, geo_converter=geo_converter)
            glades = tuple(forest_cfg.glades or ())
        except Exception as exc:
            warn(f"[Spawner] Failed to read forest glades for spawn placement: {exc}")

        return SpawnContext(
            pegasus_interface=self.pegasus_interface,
            terrain_config=self._terrain_config,
            warn=warn,
            info=info,
            geo_converter=geo_converter,
            glades=glades,
        )

    def _build_geo_converter(self):
        geo_converter = None
        try:
            tc = self._terrain_config
            stage = omni.usd.get_context().get_stage()
            terrain_path = tc.get("prim_path", "/World/Terrain")
            geo_cfg = GeoRefConfig(
                origin_lat=float(tc["lat"]),
                origin_lon=float(tc["lon"]),
                origin_alt=float(tc.get("origin_alt", 0.0)),
                yaw_deg=float(tc.get("yaw_deg", 0.0)),
                use_utm=bool(tc.get("use_utm", True)),
            )
            geo_converter = TerrainGeoConverter(
                stage=stage,
                terrain_prim_path=terrain_path,
                cfg=geo_cfg,
                # Canonical convention:
                # - config lat/lon are the AOI centre
                # - terrain-local (0,0) is the south-west corner of the mesh
                # Therefore the AOI-centre GPS anchor sits at half-AOI in terrain-local meters.
                terrain_xy_offset_m=(
                    float(tc["aoi_length_m"]) / 2.0,
                    float(tc["aoi_width_m"]) / 2.0,
                    0.0,
                ),
            )
            if geo_converter.utm_error:
                warn(f"[Spawner] GeoRef UTM unavailable; falling back to spherical: {geo_converter.utm_error}")
            elif geo_converter.uses_utm and geo_converter.utm_epsg:
                info(f"[Spawner] GeoRef using {geo_converter.utm_epsg}")
            info(f"[Spawner] GeoRef origin: ({geo_cfg.origin_lat}, {geo_cfg.origin_lon})")
        except Exception as e:
            warn(f"[Spawner] Failed to build TerrainGeoConverter: {e}")
        return geo_converter


# Backwards-compatible public name used by extension.py.
Spawner = NormalSpawner
