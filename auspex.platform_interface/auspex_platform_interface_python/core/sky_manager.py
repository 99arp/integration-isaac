import omni.client
import omni.kit.app
import omni.usd
from pxr import Sdf, UsdGeom, UsdLux

from omni.kit.environment.core import EnvironmentProperties, SkyHelper, get_sunstudy_player, import_environment

from ..utils.terminal_logger import warn


class SkyManager:
    """Encapsulates dynamic sky and environment lighting setup."""

    def __init__(self, log=warn):
        self._log = log

    async def setup_dynamic_sky(
        self,
        sky_url: str = "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Skies/Dynamic/ClearSky.usd",
        *,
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
        # keep YOUR sun, kill environment's sun light
        disable_env_sun_light: bool = True,
        # stop sunstudy playback so it doesn't keep changing things
        stop_sunstudy: bool = True,
        # tame environment dome light to prevent wash-out
        tame_dome_intensity: float | None = None,
        tame_dome_exposure: float | None = None,
    ) -> bool:
        usd_context = omni.usd.get_context()
        stage = usd_context.get_stage()

        # (optional) check url exists
        result, _ = omni.client.stat(sky_url)
        if result != omni.client.Result.OK:
            self._log(f"[Env] File not reachable: {sky_url}")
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
            # SunstudyPlayer documents: current_date is "year-month-day", current_time is "hours"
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

        # Tame the environment dome light so the sky doesn't wash out the scene
        if tame_dome_intensity is not None or tame_dome_exposure is not None:
            dome_int = tame_dome_intensity if tame_dome_intensity is not None else 0.35
            dome_exp = tame_dome_exposure if tame_dome_exposure is not None else -1.5
            self.tame_environment_lights(
                stage,
                dome_intensity=dome_int,
                dome_exposure=dome_exp,
                kill_env_distant=disable_env_sun_light,
            )

        return True

    def tame_environment_lights(self, stage, dome_intensity=0.4, dome_exposure=-1.0, kill_env_distant=True) -> None:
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

    def _set_env_attr(self, stage, prop_path: str, value, value_type) -> None:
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
