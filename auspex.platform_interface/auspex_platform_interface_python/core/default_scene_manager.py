# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

from typing import List
from isaacsim.core.api.world import World
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import create_new_stage, get_current_stage
from pxr import Sdf, UsdLux, UsdPhysics
import carb
from isaacsim.core.utils.stage import create_new_stage

from ..utils.ground_plane import create_default_ground_plane


class DefaultSceneManager:
    """Manages loading and setup of the default scene with ground plane and lighting."""
    
    def __init__(self, config_loader=None):
        """Initialize the default scene manager.
        
        Args:
            config_loader: Configuration loader instance for scene settings
        """
        self._config_loader = config_loader
        self._ground_plane = None
        self._light = None
        self._loaded_objects = []
        
    def load_default_scene(self) -> List:
        """Load the default scene with ground plane and lighting.
        
        Returns:
            List of loaded objects that should be added to the World
        """
        carb.log_info("Loading default scene...")
        
        # Clear any existing stage
        create_new_stage()
        
        # Reset loaded objects
        self._loaded_objects = []
        
        # Load ground plane
        self._load_ground_plane()
        
        # Add lighting
        self._add_light_to_stage()
        
        # Enable physics if configured
        if self._config_loader and self._config_loader.get('default_scene.physics_enabled', True):
            self._setup_physics()
        
        carb.log_info(f"Default scene loaded with {len(self._loaded_objects)} objects")
        return self._loaded_objects
    
    def _load_ground_plane(self):
        """Load and configure the ground plane."""
        try:
            self._ground_plane = create_default_ground_plane(
                prim_path="/World/GroundPlane",
                config_loader=self._config_loader,
            )

            self._loaded_objects.append(self._ground_plane)

        except Exception as e:
            carb.log_error(f"Failed to create ground plane: {e}")
    
    def _add_light_to_stage(self):
        """Add default lights to the stage (dome)."""
        try:
            # Get lighting configuration
            intensity = 100000
            radius = 2
            position = [6.5, 0, 12]
            dome_intensity = 500.0
            dome_texture = None
            dome_color = [1.0, 1.0, 1.0]
            
            if self._config_loader:
                lighting_config = self._config_loader.get('default_scene.lighting', {})
                intensity = lighting_config.get('intensity', intensity)
                radius = lighting_config.get('radius', radius)
                position = lighting_config.get('position', position)
                dome_intensity = lighting_config.get('dome_intensity', dome_intensity)
                dome_texture = lighting_config.get('dome_texture', dome_texture)
                dome_color = lighting_config.get('dome_color', dome_color)
            


            # Create dome light
            dome_light = UsdLux.DomeLight.Define(get_current_stage(), Sdf.Path("/World/DomeLight"))
            dome_light.CreateIntensityAttr(dome_intensity)
            dome_light.CreateColorAttr(tuple(dome_color))
            if dome_texture:
                dome_light.CreateTextureFileAttr(dome_texture)
            carb.log_info("Dome light created with intensity {0}".format(dome_intensity))
            
        except Exception as e:
            carb.log_error(f"Failed to create lighting: {e}")
    
    def _setup_physics(self):
        """Setup physics scene settings."""
        try:
            stage = get_current_stage()
            
            # Create physics scene if it doesn't exist
            physics_scene_path = "/physicsScene"
            if not stage.GetPrimAtPath(physics_scene_path):
                physics_scene = UsdPhysics.Scene.Define(stage, physics_scene_path)
                # Set gravity
                physics_scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
                physics_scene.CreateGravityMagnitudeAttr().Set(9.81)
                
                carb.log_info("Physics scene created with gravity enabled")
            
        except Exception as e:
            carb.log_error(f"Failed to setup physics: {e}")
    
    def cleanup(self):
        """Clean up resources."""
        self._ground_plane = None
        self._light = None
        self._loaded_objects = []
        carb.log_info("Default scene manager cleaned up")
        create_new_stage()
    def get_loaded_objects(self) -> List:
        """Get the list of loaded objects.
        
        Returns:
            List of objects that were loaded in the scene
        """
        return self._loaded_objects.copy()