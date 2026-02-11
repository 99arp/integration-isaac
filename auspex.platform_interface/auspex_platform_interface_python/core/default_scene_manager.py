# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import asyncio
from pathlib import Path
from typing import List

import carb
from pxr import Usd, UsdShade

from ..utils.terminal_logger import info, warn

from .gps_scene_builder import GPSSceneBuilder
from .ground_plane_manager import GroundPlaneManager
from .lights_manager import LightsManager
from .physics_manager import PhysicsManager
from .sky_manager import SkyManager
from .stage_manager import StageManager

class DefaultSceneManager:
    """Manages loading and setup of the default scene with ground plane and lighting."""
    
    def __init__(self, config_loader=None):
        """Initialize the default scene manager.
        
        Args:
            config_loader: Configuration loader instance for scene settings
        """
        self._config_loader = config_loader
        self._stage_manager = StageManager()
        self._ground_plane = None
        self._ground_plane_manager = GroundPlaneManager(config_loader=self._config_loader, log=warn)
        self._light = None
        self._lights = LightsManager(config_loader=self._config_loader)
        self._loaded_objects = []
        self._stage = None
        self._sky = SkyManager(log=warn)
        self._physics_manager = PhysicsManager(log=info)
        self._gps_scene_builder = GPSSceneBuilder(log=warn)
    
        
        
    def load_default_scene(self) -> List:
        """Load the default scene with ground plane and lighting.
        
        Returns:
            List of loaded objects that should be added to the World
        """
        info("Loading default scene...")
        
        # Clear any existing stage
        self._stage = self._stage_manager.new_stage()
        
        # Reset loaded objects
        self._loaded_objects = []
        self._schedule_sky_setup()
    
        # Load ground plane
        self.load_ground_plane()
        
        physics_hz = float(self._config_loader.get("physics_hz", 60)) if self._config_loader else 60.0
        self._physics_manager.setup(hz=physics_hz, stage=self._stage)
        info(f"Default scene loaded with {len(self._loaded_objects)} objects")
        return self._loaded_objects

    def load_gps_scene(self, config:dict) -> List:
        """Load a GPS scene defined by the configuration"""
        
        self._stage = self._stage_manager.new_stage()
        self._loaded_objects = []
        self._schedule_sky_setup()

        self._gps_scene_builder.build(self._stage, config)
        physics_hz = float(self._config_loader.get("physics_hz", 60)) if self._config_loader else 60.0
        self._physics_manager.setup(hz=physics_hz, stage=self._stage)
        self._lights.add_distant_light(self._stage)
        return self._loaded_objects

    def load_cached_scene(self, stage_path: str) -> List:
        """Load a cached USD stage from disk."""
        self._stage = self._stage_manager.open_stage(stage_path)
        self._loaded_objects = []
        env = self._stage.GetPrimAtPath("/Environment") if self._stage else None
        if env and env.IsValid():
            self._stage_manager.remove_prim_if_exists("/Environment")
        self._schedule_sky_setup()
        physics_hz = float(self._config_loader.get("physics_hz", 60)) if self._config_loader else 60.0
        self._physics_manager.setup(hz=physics_hz, stage=self._stage)
        self._lights.add_distant_light(self._stage)
        return self._loaded_objects

    def load_ground_plane(self):
        """Load and configure the ground plane."""
        ground = self._ground_plane_manager.create()
        if ground is None:
            return
        self._ground_plane = ground
        self._loaded_objects.append(ground)

    def _get_config(self, key: str, default=None):
        if self._config_loader is None:
            return default if default is not None else {}
        return self._config_loader.get(key, default if default is not None else {})

    def _schedule_sky_setup(self) -> None:
        sky_cfg = self._get_config("default_scene.sky", {}) or {}
        if not sky_cfg.get("enabled", True):
            return
        allowed_keys = {
            "sky_url",
            "cloud_coverage",
            "haze",
            "cumulus_enabled",
            "current_date",
            "current_time_h",
            "latitude",
            "longitude",
            "north_orientation_deg",
            "disable_env_sun_light",
            "stop_sunstudy",
            "tame_dome_intensity",
            "tame_dome_exposure",
        }
        kwargs = {k: sky_cfg[k] for k in allowed_keys if k in sky_cfg}
        t = asyncio.ensure_future(self._sky.setup_dynamic_sky(**kwargs))
        t.add_done_callback(lambda tt: warn(f"[SkyTask] exception: {tt.exception()}") if tt.exception() else None)

    def _create_dome_light_from_config(self) -> None:
        dome_cfg = self._get_config("default_scene.dome_light", {}) or {}
        if not dome_cfg.get("enabled", True):
            return
        self._lights.create_or_update_dome_light(
            self._stage,
            path=dome_cfg.get("path", "/World/Lights/Dome"),
            intensity=float(dome_cfg.get("intensity", 3000.0)),
            exposure=float(dome_cfg.get("exposure", 0.0)),
            color=dome_cfg.get("color", (1.0, 1.0, 1.0)),
            texture_file=dome_cfg.get("texture_file"),
        )

    

    def cleanup(self):
        """Clean up resources."""
        self._ground_plane = None
        self._light = None
        self._loaded_objects = []
        self._stage = None
        self._stage_manager.cleanup()
        carb.log_info("Default scene manager cleaned up")

    def save_stage_flattened(self, stage_path: str) -> None:
        stage = self._stage or self._stage_manager.get_stage()
        if not stage:
            raise RuntimeError("No USD stage open")

        target = Path(stage_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        layer = stage.Flatten()
        layer.Export(str(target))

    def get_loaded_objects(self) -> List:
        """Get the list of loaded objects.
        
        Returns:
            List of objects that were loaded in the scene
        """
        return self._loaded_objects.copy()
    
    def remove_prim_if_exists(self, path: str):
        self._stage_manager.remove_prim_if_exists(path)
            
    def find_shader_under_material(self, mat_prim):
        for p in Usd.PrimRange(mat_prim):
            if p.IsA(UsdShade.Shader):
                return UsdShade.Shader(p)
        return None
    def set_input(self, shader: UsdShade.Shader, name: str, type_name, value):
        inp = shader.GetInput(name)
        if not inp:
            inp = shader.CreateInput(name, type_name)
        inp.Set(value)
        
    
