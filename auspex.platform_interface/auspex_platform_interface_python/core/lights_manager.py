import math

import carb
from pxr import Gf, Sdf, UsdGeom, UsdLux


class LightsManager:
    """Creates and configures stage lighting."""

    def __init__(self, config_loader=None):
        self._config_loader = config_loader

    def add_distant_light(self, stage, light_path: str = "/Environment/Lights/DistantLight") -> None:
        """Create a DistantLight with configurable parameters."""
        if not stage:
            raise RuntimeError("No USD stage open")

        try:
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

            if self._config_loader:
                lighting_cfg = self._config_loader.get("default_scene.distant_light", {})
                light_path = lighting_cfg.get("path", light_path)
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

            distant = UsdLux.DistantLight.Define(stage, Sdf.Path(light_path))
            prim = distant.GetPrim()

            xform = UsdGeom.XformCommonAPI(prim)
            xform.SetTranslate(Gf.Vec3d(*translate))
            xform.SetRotate(Gf.Vec3f(*rotate_xyz_deg), UsdGeom.XformCommonAPI.RotationOrderXYZ)
            xform.SetScale(Gf.Vec3f(*scale))

            distant.CreateColorAttr(Gf.Vec3f(*color))
            distant.CreateEnableColorTemperatureAttr(enable_color_temperature)
            distant.CreateColorTemperatureAttr(color_temperature)

            distant.CreateIntensityAttr(intensity)
            distant.CreateExposureAttr(exposure)
            distant.CreateNormalizeAttr(normalize)

            distant.CreateAngleAttr(angle)
            distant.CreateDiffuseAttr(diffuse)
            distant.CreateSpecularAttr(specular)

            prim.CreateAttribute("inputs:visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(visible_in_primary_ray)
            prim.CreateAttribute("inputs:disableFogInteraction", Sdf.ValueTypeNames.Bool).Set(disable_fog_interaction)

            carb.log_info(
                f"DistantLight created at {light_path} | rot={rotate_xyz_deg} intensity={intensity} exposure={exposure} angle={angle}"
            )
        except Exception as e:
            carb.log_warn(f"Failed to create distant light: {e}")

    def setup_sun(
        self,
        stage,
        path: str = "/World/Lights/Sun",
        *,
        intensity: float = 45000.0,
        angle_deg: float = 1.2,
        color=(1.0, 0.82, 0.62),
        az_deg: float = 110.0,
        el_deg: float = 7.0,
    ):
        """Create a DistantLight oriented as a sun."""
        if not stage:
            raise RuntimeError("No USD stage open")

        stage.DefinePrim("/World/Lights", "Xform")
        sun = UsdLux.DistantLight.Define(stage, path)
        prim = sun.GetPrim()

        sun.CreateAngleAttr(float(angle_deg))
        sun.CreateIntensityAttr(float(intensity))
        sun.CreateColorAttr(Gf.Vec3f(float(color[0]), float(color[1]), float(color[2])))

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
        for op in xform.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeOrient:
                xform.RemoveXformOp(op)
        xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q)

        return sun

    def create_or_update_dome_light(
        self,
        stage,
        path: str = "/World/Lights/Dome",
        intensity: float = 3000.0,
        exposure: float = 0.0,
        color=(1.0, 1.0, 1.0),
        texture_file=None,
    ):
        if not stage:
            raise RuntimeError("No USD stage open")

        stage.DefinePrim("/World/Lights", "Xform")
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path(path))
        dome.CreateIntensityAttr(float(intensity))
        dome.CreateExposureAttr(float(exposure))
        dome.CreateColorAttr(Gf.Vec3f(*map(float, color)))
        if texture_file:
            dome.CreateTextureFileAttr(texture_file)
        UsdGeom.Imageable(dome.GetPrim()).MakeVisible()
        return dome
