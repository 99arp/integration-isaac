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
from pxr import Sdf, UsdLux, UsdPhysics, Gf, Sdf, UsdGeom, UsdShade, Usd
import carb
from isaacsim.core.utils.stage import create_new_stage
import math
import omni.usd
from ..utils.ground_plane import create_default_ground_plane
from dataclasses import dataclass
from ..utils.terminal_logger import warn
import omni.kit.commands

from .materials import (
    FloorMaterialConfig,
    bind_material_to_prim,
    clear_material_bindings_in_session,
    create_preview_surface_material,
    ensure_world_planar_st,
)

@dataclass 
class FloorMaterialProperties:
    diffuse_texture = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_diff_4k.jpg"
    roughness_texture = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_rough_4k.jpg"
    normal_texture = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_nor_dx_4k.png"
    tiling = (1.0, 1.0)
    material_path = "/World/Looks/ForestFloor_OmniPBR"




class DefaultSceneManager:
    """Manages loading and setup of the default scene with ground plane and lighting."""
    
    def __init__(self, config_loader=None):
        """Initialize the default scene manager.
        
        Args:
            config_loader: Configuration loader instance for scene settings
        """
        self._config_loader = config_loader
        self._ground_plane = None
        self._floor_material_properties = FloorMaterialProperties()
        self._light = None
        self._loaded_objects = []
        self._stage = None
        
        
    def load_default_scene(self) -> List:
        """Load the default scene with ground plane and lighting.
        
        Returns:
            List of loaded objects that should be added to the World
        """
        carb.log_info("Loading default scene...")
        
        # Clear any existing stage
        create_new_stage()
        self._stage = stage = omni.usd.get_context().get_stage()
        
        # Reset loaded objects
        self._loaded_objects = []
        
        # Load ground plane
        self._load_ground_plane()
        self.create_and_bind_material()
        
        # Add lighting
        self._add_light_to_stage()
        
        # Setup sun light
        self._setup_sun()
        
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
    
    def _setup_sun(self,path="/World/Lights/Sun",
               intensity=45000.0, angle_deg=1.2, color=(1.0, 0.82, 0.62),
               az_deg=110.0, el_deg=7.0):
        """
        az_deg: spin around Z (0=+X, 90=+Y)
        el_deg: elevation above horizon (0=horizon, 90=overhead)
        """
        self._stage.DefinePrim("/World/Lights", "Xform")
        sun = UsdLux.DistantLight.Define(self._stage, path)
        prim = sun.GetPrim()

        # shadow softness: 0.53 is real sun; higher = hazier/softer :contentReference[oaicite:6]{index=6}
        sun.CreateAngleAttr(float(angle_deg))
        sun.CreateIntensityAttr(float(intensity))
        sun.CreateColorAttr(Gf.Vec3f(float(color[0]), float(color[1]), float(color[2])))

        # Aim it: DistantLight emits along local -Z
        az = math.radians(az_deg)
        el = math.radians(el_deg)
        d = Gf.Vec3d(
            -math.cos(el) * math.cos(az),
            -math.cos(el) * math.sin(az),
            -math.sin(el),
        )
        d.Normalize()
        rot = Gf.Rotation(Gf.Vec3d(0, 0, -1), d)
        q = rot.GetQuat()

        xform = UsdGeom.Xformable(prim)
        # remove old orient ops so reruns are deterministic
        for op in xform.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeOrient:
                xform.RemoveXformOp(op)
        xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q)

        return sun




    def create_and_bind_material(self):
        """Create+bind a floor material.

        Scene-manager responsibility: resolve stage + prims.
        Core responsibility: UV authoring + material graph + binding.
        """

        stage = self._stage
        if not stage:
            raise RuntimeError("No USD stage open")

        props = self._floor_material_properties

        ground_root = stage.GetPrimAtPath("/World/GroundPlane")
        if not ground_root or not ground_root.IsValid():
            warn("GroundPlane root prim not found at /World/GroundPlane")
            return

        # Prefer the render mesh path (as shown in your stage tree)
        mesh_prim = stage.GetPrimAtPath("/World/GroundPlane/geom")
        if not mesh_prim or not mesh_prim.IsValid():
            # Fallback: first visible mesh under the root
            mesh_prim = None
            for p in Usd.PrimRange(ground_root):
                if p.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible:
                    mesh_prim = p
                    break
        if mesh_prim is None:
            warn("No visible mesh found under /World/GroundPlane")
            return

        warn(f"[Floor] mesh = {mesh_prim.GetPath()}")

        # Remove any default bindings authored by GroundPlane() so our binding wins.
        self._clean_ground_plane_material_bindings(ground_root)

        cfg = FloorMaterialConfig(
            diffuse_texture=props.diffuse_texture,
            roughness_texture=props.roughness_texture,
            normal_texture=getattr(props, "normal_texture", None),
            tiling=(float(props.tiling[0]), float(props.tiling[1])),
            material_path=getattr(props, "material_path", "/World/Looks/FloorMaterial"),
        )

        # Author UVs (optional) and bind a preview-surface material in session layer.
        if cfg.write_world_planar_uvs:
            ensure_world_planar_st(
                stage,
                mesh_prim,
                tiling=cfg.tiling,
                tile_size_m=cfg.uv_tile_size_m,
                primvar_name=cfg.uv_primvar_name,
                log=warn,
            )

        material = self._create_floor_material(stage, cfg)
        self._bind_floor_material(stage, mesh_prim, material)

    def _clean_ground_plane_material_bindings(self, ground_root: Usd.Prim) -> None:
        clear_material_bindings_in_session(self._stage, ground_root)

    def _create_floor_material(self, stage: Usd.Stage, cfg: FloorMaterialConfig) -> UsdShade.Material:
        return create_preview_surface_material(
            stage,
            cfg,
            clear_existing_material=True,
            edit_in_session_layer=True,
        )

    def _bind_floor_material(self, stage: Usd.Stage, mesh_prim: Usd.Prim, material: UsdShade.Material) -> None:
        bind_material_to_prim(
            stage,
            mesh_prim,
            material,
            binding_strength=UsdShade.Tokens.strongerThanDescendants,
            edit_in_session_layer=True,
            log=warn,
        )

    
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
    
    def remove_prim_if_exists(self, path: str):
        prim = self._stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            self._stage.RemovePrim(Sdf.Path(path))
            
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