# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import asyncio
from typing import List
from isaacsim.core.api.world import World
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import create_new_stage, get_current_stage
from pxr import Sdf, UsdLux, UsdPhysics, PhysxSchema, Gf, Sdf, UsdGeom, UsdShade, Usd
from ..utils.terminal_logger import info, warn
from isaacsim.core.utils.stage import create_new_stage
import math
import omni.usd
from ..utils.ground_plane import create_default_ground_plane
from dataclasses import dataclass
from ..utils.terminal_logger import warn
from ..objects.terrain import generate_terrain
import omni.kit.commands
import carb

from omni.kit.environment.core import import_environment, SkyType, SkyHelper, EnvironmentProperties, get_sunstudy_player

from .materials import (
    FloorMaterialConfig,
    bind_material_to_prim,
    clear_material_bindings_in_session,
    create_preview_surface_material,
    ensure_world_planar_st,
    create_mdl_material,
    bind_mdl_material,
    apply_patchy_material_mix,
)
from .blended_material import LayeredGroundBlender
@dataclass 
class FloorMaterialProperties:
    diff  = "/home/qnc/Downloads/forest_floor_4k/textures/forest_floor_diff_4k.png"
    rough = "/home/qnc/Downloads/forest_floor_4k/textures/forest_floor_rough_4k.png"
    norm  = "/home/qnc/Downloads/forest_floor_4k/textures/forest_floor_nor_dx_4k.png"
    tiling = (2.0, 2.0)
    material_path = "/World/Looks/ForestFloorUSDPreviewSurface"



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
        info("Loading default scene...")
        
        # Clear any existing stage
        create_new_stage()
        self._stage =  omni.usd.get_context().get_stage()
        
        # Reset loaded objects
        self._loaded_objects = []
        t = asyncio.ensure_future(self._setup_sky_and_light())
        t.add_done_callback(lambda tt: warn(f"[SkyTask] exception: {tt.exception()}") if tt.exception() else None)
    
        # Load ground plane
        self.load_ground_plane()
        self.create_and_bind_material()
        
        # Add lighting
        # self._add_light_to_stage()
        
        # Setup sun light
        #self._setup_sun(angle_deg=1.2, intensity=4000.0, az_deg=11.0, el_deg=45.0)
        
        # Setup dynamic sky


        self._setup_physics(hz= 60.0)
        info(f"Default scene loaded with {len(self._loaded_objects)} objects")
        return self._loaded_objects

    def load_gps_scene(self, config:dict) -> List:
        """Load a GPS scene defined by the configuration"""
        
        create_new_stage()
        self._stage =  omni.usd.get_context().get_stage()
        self._loaded_objects = []
        self._terrain_prim_path = config.get("prim_path", "/World/Terrain")
        self._material_path = config.get("material_path", "/World/Looks/TerrainMaterial")
        t = asyncio.ensure_future(self._setup_sky_and_light())
        t.add_done_callback(lambda tt: warn(f"[SkyTask] exception: {tt.exception()}") if tt.exception() else None)
        self.create_or_update_dome_light(self._stage)

        warn("Generating terrain...")
        generate_terrain(config)
        warn(f"Loaded GPS scene with latitude: {config.get('latitude')}, longitude: {config.get('longitude')}")


        mulch_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"
        leaves_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl"

        mats = [
            create_mdl_material(self._stage, "/World/Looks/MulchDry", mulch_mdl, "Mulch_Dry"),
            create_mdl_material(self._stage, "/World/Looks/MulchWet", mulch_mdl, "Mulch_Wet"),
            create_mdl_material(self._stage, "/World/Looks/MulchSun",  mulch_mdl,  "Mulch_Sun"),
            create_mdl_material(self._stage, "/World/Looks/Leaves",  leaves_mdl,  "ground_leaves_green"),
            ]

        blender = LayeredGroundBlender(self._stage)
        blender.bind(
            terrain_prim_path= self._terrain_prim_path,
            material_path= self._material_path,
            layers=  [
                (leaves_mdl, "Ground_Aggregate_Heavy_Moss"),
                (mulch_mdl, "Mulch_Dry"),
                (leaves_mdl, "Ground_Aggregate_Slightly_Mossy"),
                (leaves_mdl, "Ground_Aggregate_Exposed"),
            ],
            uv_primvar="st",
            mask_res=1024,
            base_freq=6,
            octaves=5,
            softness=0.08,
            coverages=[0.28, 0.12, 0.12],
            seed=42,
                
        )
        self._setup_physics(hz= 60.0)
        self._add_distant_light_to_stage()
        return self._loaded_objects

    def load_ground_plane(self):
        """Load and configure the ground plane."""
        try:
            self._ground_plane = create_default_ground_plane(
                prim_path="/World/GroundPlane",
                config_loader=self._config_loader,
            )

            self._loaded_objects.append(self._ground_plane)

        except Exception as e:
            warn(f"Failed to create ground plane: {e}")
            

    

    def _add_distant_light_to_stage(self):
        """Create a DistantLight with the same parameters as the screenshot."""
        try:
            # Defaults from your UI screenshot
            light_path = "/World/DistantLight"

            translate = (0.0, 0.0, 0.0)
            rotate_xyz_deg = (0.0, 45.0, 90.0)  # X, Y, Z
            scale = (1.0, 1.0, 1.0)

            color = (1.0, 1.0, 1.0)
            enable_color_temperature = False
            color_temperature = 7250.0

            intensity = 1.0
            exposure = 0.0
            normalize = False

            angle = 2.5
            diffuse = 1.0
            specular = 1.0

            visible_in_primary_ray = True
            disable_fog_interaction = False

            # Optional: override from config if you want
            if getattr(self, "_config_loader", None):
                lighting_cfg = self._config_loader.get("default_scene.distant_light", {})
                translate = tuple(lighting_cfg.get("translate", translate))
                rotate_xyz_deg = tuple(lighting_cfg.get("rotate_xyz_deg", rotate_xyz_deg))
                scale = tuple(lighting_cfg.get("scale", scale))

                color = tuple(lighting_cfg.get("color", color))
                enable_color_temperature = bool(lighting_cfg.get("enable_color_temperature", enable_color_temperature))
                color_temperature = float(lighting_cfg.get("color_temperature", color_temperature))

                intensity = float(lighting_cfg.get("intensity", intensity))
                exposure = float(lighting_cfg.get("exposure", exposure))
                normalize = bool(lighting_cfg.get("normalize", normalize))

                angle = float(lighting_cfg.get("angle", angle))
                diffuse = float(lighting_cfg.get("diffuse", diffuse))
                specular = float(lighting_cfg.get("specular", specular))

                visible_in_primary_ray = bool(lighting_cfg.get("visible_in_primary_ray", visible_in_primary_ray))
                disable_fog_interaction = bool(lighting_cfg.get("disable_fog_interaction", disable_fog_interaction))

            stage = get_current_stage()

            # Create the DistantLight
            distant = UsdLux.DistantLight.Define(stage, Sdf.Path(light_path))
            prim = distant.GetPrim()

            # Transform (note: position doesn't really matter for distant lights; rotation does)
            xform = UsdGeom.XformCommonAPI(prim)
            xform.SetTranslate(Gf.Vec3d(*translate))
            xform.SetRotate(Gf.Vec3f(*rotate_xyz_deg), UsdGeom.XformCommonAPI.RotationOrderXYZ)
            xform.SetScale(Gf.Vec3f(*scale))

            # Light params
            distant.CreateColorAttr(Gf.Vec3f(*color))
            distant.CreateEnableColorTemperatureAttr(enable_color_temperature)
            distant.CreateColorTemperatureAttr(color_temperature)

            distant.CreateIntensityAttr(intensity)
            distant.CreateExposureAttr(exposure)
            distant.CreateNormalizeAttr(normalize)

            distant.CreateAngleAttr(angle)
            distant.CreateDiffuseAttr(diffuse)
            distant.CreateSpecularAttr(specular)

            # These two are renderer/Omniverse-specific “inputs:*” on the prim.
            # If your Isaac Sim build uses slightly different tokens, check the prim’s Raw USD Properties.
            prim.CreateAttribute("inputs:visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(visible_in_primary_ray)
            prim.CreateAttribute("inputs:disableFogInteraction", Sdf.ValueTypeNames.Bool).Set(disable_fog_interaction)

            carb.log_info(
                f"DistantLight created at {light_path} | rot={rotate_xyz_deg} intensity={intensity} exposure={exposure} angle={angle}"
            )

        except Exception as e:
            carb.log_warn(f"Failed to create distant light: {e}")

    def _setup_physics(self, hz: float = 30.0, scene_path: str = "/World/PhysicsScene"):
        """
        Global physics rate. This changes how often physics steps, so *all* physics callbacks run less often.
        hz=60 is typical default
        hz=30 halves physics workload
        hz=20/15 can be okay if you don't care about contact realism
        """

        stage = omni.usd.get_context().get_stage()

        # Correct existence check
        prim = stage.GetPrimAtPath(scene_path)
        if not prim.IsValid():
            scene = UsdPhysics.Scene.Define(stage, scene_path)
            scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
            scene.CreateGravityMagnitudeAttr().Set(9.81)
            prim = scene.GetPrim()
            info(f"Created PhysicsScene at {scene_path}")
        else:
            info(f"PhysicsScene already exists at {scene_path}")

        # PhysX settings live on PhysxSceneAPI
        physx = PhysxSchema.PhysxSceneAPI.Apply(prim)

        # This is the knob you want: fewer steps/sec => physics callback runs less often
        physx.CreateTimeStepsPerSecondAttr().Set(float(hz))

        info(f"Physics steps/sec set to {hz}")
    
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




    def create_and_bind_material(self, path: str = "/World/GroundPlane") -> None:
        """Create+bind a floor material.

        Scene-manager responsibility: resolve stage + prims.
        Core responsibility: UV authoring + material graph + binding.
        """

        stage = self._stage
        if not stage:
            raise RuntimeError("No USD stage open")

        props = self._floor_material_properties

        ground_root = stage.GetPrimAtPath(path)
        if not ground_root or not ground_root.IsValid():
            warn(f"GroundPlane root prim not found at {path}")
            return

        # Prefer the render mesh path (as shown in your stage tree)
        mesh_prim = stage.GetPrimAtPath(f"{path}/geom")
        if not mesh_prim or not mesh_prim.IsValid():
            # Fallback: first visible mesh under the root
            mesh_prim = None
            for p in Usd.PrimRange(ground_root):
                if p.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible:
                    mesh_prim = p
                    break
        if mesh_prim is None:
            warn(f"No visible mesh found under {path}")
            return

        warn(f"[Floor] mesh = {mesh_prim.GetPath()}")

        # Remove any default bindings authored by GroundPlane() so our binding wins.
        self._clean_ground_plane_material_bindings(ground_root)

        cfg = FloorMaterialConfig(
            diffuse_texture=props.diff,
            roughness_texture=props.rough,
            normal_texture=getattr(props, "norm", None),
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
        
    
    async def setup_dynamic_sky(
        self,
        sky_url: str = "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/ClearSky.usd",

        # weather look
        cloud_coverage: float = 0.4,    # 0..1
        haze: float = 0.8,              # ~0..1
        cumulus_enabled: bool = False,

        # optional sunstudy params (these affect the procedural sky)
        current_date: str | None = None,     # "YYYY-MM-DD"
        current_time_h: float | None = 9.0, # hours 0..24
        latitude: float | None = None,
        longitude: float | None = None,
        north_orientation_deg: float | None = None,

        # keep YOUR sun, kill environment’s sun light
        disable_env_sun_light: bool = True,

        # stop sunstudy playback so it doesn't keep changing things
        stop_sunstudy: bool = True,
    ):
        usd_context = omni.usd.get_context()
        stage = usd_context.get_stage()

        # (optional) check url exists
        result, _ = omni.client.stat(sky_url)
        if result != omni.client.Result.OK:
            warn(f"[Env] File not reachable: {sky_url}")
            return False

        file_type = SkyHelper.get_env_file_type(sky_url)
        import_environment(file_type, sky_url)

        # IMPORTANT: wait a frame so /Environment exists
        await omni.kit.app.get_app().next_update_async()

        stage = usd_context.get_stage()

        # Apply weather controls (these paths are defined by EnvironmentProperties)
        self._set_env_attr(stage, EnvironmentProperties.CLOUD_COVERAGE, float(cloud_coverage), Sdf.ValueTypeNames.Float)
        self._set_env_attr(stage, EnvironmentProperties.HAZE, float(haze), Sdf.ValueTypeNames.Float)
        self._set_env_attr(stage, EnvironmentProperties.CUMULUS_ENABLED, bool(cumulus_enabled), Sdf.ValueTypeNames.Bool)

        # Apply date/time/location either via SunstudyPlayer (nice) or direct USD props (fallback)
        player = get_sunstudy_player()
        if stop_sunstudy and player:
            player.stop()

        if player:
            # SunstudyPlayer documents: current_date is "year-month-day", current_time is "hours" :contentReference
            if current_date is not None:
                player.current_date = str(current_date)
            if current_time_h is not None:
                player.current_time = float(current_time_h)
            if latitude is not None:
                player.latitude = float(latitude)
            if longitude is not None:
                player.longitude = float(longitude)
            if north_orientation_deg is not None:
                player.north_orientation = float(north_orientation_deg)
        else:
            # Fallback to writing USD properties directly
            if current_date is not None:
                self._set_env_attr(stage, EnvironmentProperties.DATE, str(current_date), Sdf.ValueTypeNames.String)
            if current_time_h is not None:
                self._set_env_attr(stage, EnvironmentProperties.TIME_CURRENT, float(current_time_h), Sdf.ValueTypeNames.Float)
            if latitude is not None:
                self._set_env_attr(stage, EnvironmentProperties.LATITUDE, float(latitude), Sdf.ValueTypeNames.Float)
            if longitude is not None:
                self._set_env_attr(stage, EnvironmentProperties.LONGITUDE, float(longitude), Sdf.ValueTypeNames.Float)
            if north_orientation_deg is not None:
                self._set_env_attr(stage, EnvironmentProperties.NORTH_ORIENTATION, float(north_orientation_deg), Sdf.ValueTypeNames.Float)

        # Kill any DistantLight that the imported environment put under /Environment
        if disable_env_sun_light:
            for prim in stage.Traverse():
                p = prim.GetPath().pathString
                if p.startswith("/Environment") and prim.GetTypeName() == "DistantLight":
                    UsdLux.DistantLight(prim).GetIntensityAttr().Set(0.0)
                    UsdGeom.Imageable(prim).MakeInvisible()

        return True
                

    def _set_env_attr(self,stage, prop_path: str, value, value_type):
        """
        prop_path examples from EnvironmentProperties:
        "/Environment.weather:cloud_coverage"
        "/Environment.weather:haze"
        "/Environment.location:latitude"
        """
        prim_path, attr_name = prop_path.split(".", 1)   # "/Environment", "weather:cloud_coverage"
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            prim = stage.DefinePrim(prim_path, "Xform")

        attr = prim.GetAttribute(attr_name)
        if not attr:
            attr = prim.CreateAttribute(attr_name, value_type)
        attr.Set(value)
    
    def tame_environment_lights(self, stage, dome_intensity=0.4, dome_exposure=-1.0, kill_env_distant=True):
        for prim in stage.Traverse():
            p = prim.GetPath().pathString
            if not p.startswith("/Environment"):
                continue

            t = prim.GetTypeName()

            if t == "DomeLight":
                light = UsdLux.LightAPI(prim)
                light.GetIntensityAttr().Set(float(dome_intensity))
                light.GetExposureAttr().Set(float(dome_exposure))

            if kill_env_distant and t == "DistantLight":
                light = UsdLux.LightAPI(prim)
                light.GetIntensityAttr().Set(0.0)
    
    async def _setup_sky_and_light(self):
        """Setup dynamic sky and lighting asynchronously."""
        await omni.kit.app.get_app().next_update_async()
        ok = await self.setup_dynamic_sky(
            sky_url="http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/CloudySky.usd",
            cloud_coverage=0.5,
            haze=0.15,
            cumulus_enabled=True,
            current_date="2025-01-20",
            current_time_h=16.5,
            latitude=37.7749,
            longitude=-122.4194,
            north_orientation_deg=0.0,
            disable_env_sun_light=False,
            stop_sunstudy=True,
        )
        if ok:
            warn("Dynamic sky and lighting setup complete.")
            # self.tame_environment_lights(self._stage, dome_intensity=1, dome_exposure=-1.0)
        else:
            warn("Failed to setup dynamic sky and lighting.")
    
    def create_or_update_dome_light(self,
        stage,
        path="/World/Lights/Dome",
        intensity=3000.0,
        exposure=0.0,
        color=(1.0, 1.0, 1.0),
        texture_file=None,  # optional HDRI; usually leave None if you already have dynamic sky background
    ):
        stage.DefinePrim("/World/Lights", "Xform")
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path(path))
        dome.CreateIntensityAttr(float(intensity))
        dome.CreateExposureAttr(float(exposure))
        dome.CreateColorAttr(Gf.Vec3f(*map(float, color)))
        if texture_file:
            dome.CreateTextureFileAttr(texture_file)
        UsdGeom.Imageable(dome.GetPrim()).MakeVisible()
        return dome