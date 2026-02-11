"""USD rect light attached to a drone prim.

This is a pure scene-object – it knows how to create and mutate a
``UsdLux.RectLight`` to produce a searchlight-style illumination aimed
straight down. Driving it (MAVLink, ROS 2, UI button, …) is the caller's
responsibility.

If a visible beam is required, a separate emissive cone mesh can be
enabled (fake volumetric beam).
"""

from __future__ import annotations

import carb
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade


class DroneLight:
    """A toggleable rect light attached to a drone prim."""

    def __init__(
        self,
        drone_prim_path: str,
        *,
        intensity: float = 50_000.0,
        exposure: float = 0.0,
        width: float = 1.0,
        height: float = 1.0,
        enable_color_temperature: bool = False,
        color_temperature: float = 6500.0,
        color: tuple[float, float, float] = (1.0, 1.0, 1.0),
        offset: tuple[float, float, float] = (0.0, 0.0, -1.0),
        beam_enabled: bool = True,
        beam_length: float = 8.0,
        beam_radius: float = 0.35,
        beam_opacity: float = 0.12,
        beam_color: tuple[float, float, float] | None = None,
    ) -> None:
        self._drone_prim_path = drone_prim_path
        self._intensity = intensity
        self._exposure = exposure
        self._width = width
        self._height = height
        self._enable_color_temperature = enable_color_temperature
        self._color_temperature = color_temperature
        self._color = color
        self._offset = offset
        self._beam_enabled = beam_enabled
        self._beam_length = beam_length
        self._beam_radius = beam_radius
        self._beam_opacity = beam_opacity
        self._beam_color = beam_color if beam_color is not None else color

        self._light_prim = None
        self._beam_prim = None
        self._beam_material = None
        self._on: bool = False

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def create(self, stage) -> None:
        """Define a RectLight on *stage* (initially OFF).

        Must be called after the parent drone prim exists.
        """
        # Parent under /body — that's the rigid body prim that actually
        # moves during simulation.  The top-level drone prim is a static
        # Xform that stays at the spawn position.
        body_path = f"{self._drone_prim_path}/body"
        parent_path = body_path
        if not stage.GetPrimAtPath(body_path).IsValid():
            parent_path = self._drone_prim_path
            carb.log_warn(
                f"[DroneLight] Body prim missing at {body_path}; "
                f"attaching light to {parent_path}"
            )

        light_path = f"{parent_path}/DroneLight"
        rect_light = UsdLux.RectLight.Define(stage, Sdf.Path(light_path))
        prim = rect_light.GetPrim()

        # Position below the drone body so it's outside the mesh.
        offset = self._offset
        try:
            parent_prim = stage.GetPrimAtPath(parent_path)
            bbox_cache = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(), ["default"], useExtentsHint=True
            )
            bound = bbox_cache.ComputeLocalBound(parent_prim).ComputeAlignedBox()
            if not bound.IsEmpty():
                min_z = bound.GetMin()[2]
                clearance = 0.05
                safe_z = min(offset[2], min_z - clearance)
                if safe_z != offset[2]:
                    offset = (offset[0], offset[1], safe_z)
                    carb.log_warn(
                        f"[DroneLight] Adjusted Z offset to {safe_z:.3f} "
                        f"to keep light below drone (min_z={min_z:.3f}, "
                        f"clearance={clearance:.3f})"
                    )
        except Exception as exc:
            carb.log_warn(f"[DroneLight] Offset safety check failed: {exc}")

        xform = UsdGeom.XformCommonAPI(prim)
        xform.SetTranslate(Gf.Vec3d(*offset))

        # Core light attributes
        rect_light.CreateWidthAttr(float(self._width))
        rect_light.CreateHeightAttr(float(self._height))
        # Start OFF by default; intensity will be set when enabled.
        rect_light.CreateIntensityAttr(0.0)
        rect_light.CreateExposureAttr(self._exposure)
        rect_light.CreateColorAttr(Gf.Vec3f(*self._color))
        rect_light.CreateEnableColorTemperatureAttr(bool(self._enable_color_temperature))
        rect_light.CreateColorTemperatureAttr(float(self._color_temperature))

        self._light_prim = rect_light
        self._on = False

        if self._beam_enabled:
            beam_path = f"{parent_path}/DroneLightBeam"
            beam = UsdGeom.Cone.Define(stage, Sdf.Path(beam_path))
            beam.CreateHeightAttr(float(self._beam_length))
            beam.CreateRadiusAttr(float(self._beam_radius))
            beam.CreateAxisAttr(UsdGeom.Tokens.z)
            beam_prim = beam.GetPrim()

            # Place the cone so the apex starts at the light and extends down.
            beam_xform = UsdGeom.XformCommonAPI(beam_prim)
            beam_xform.SetTranslate(
                Gf.Vec3d(
                    offset[0],
                    offset[1],
                    offset[2] - (self._beam_length * 0.5),
                )
            )

            mat_path = f"{parent_path}/DroneLightBeamMaterial"
            material = UsdShade.Material.Define(stage, Sdf.Path(mat_path))
            shader = UsdShade.Shader.Define(
                stage, Sdf.Path(mat_path).AppendPath("PreviewSurface")
            )
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
                Gf.Vec3f(0.0, 0.0, 0.0)
            )
            shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
                Gf.Vec3f(*self._beam_color)
            )
            shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(
                float(self._beam_opacity)
            )
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.0)
            shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
            shader.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)
            material.CreateSurfaceOutput().ConnectToSource(shader, "surface")

            UsdShade.MaterialBindingAPI(beam_prim).Bind(material)
            self._beam_prim = beam_prim
            self._beam_material = material

        # Ensure the light (and optional beam) start OFF.
        self.set(False)

        carb.log_warn(
            f"[DroneLight] Created rect light at {light_path} (OFF) | "
            f"intensity={self._intensity} exposure={self._exposure} "
            f"size=({self._width} x {self._height}) "
            f"ct={self._color_temperature}K "
            f"offset={offset}"
        )

    def destroy(self) -> None:
        """Release the reference (prim is removed with the drone)."""
        self._light_prim = None
        self._beam_prim = None
        self._beam_material = None

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------

    def set(self, on: bool) -> None:
        """Turn the light *on* (``True``) or *off* (``False``)."""
        if self._light_prim is None:
            carb.log_warn(
                f"[DroneLight] set({on}) called but light prim is None "
                f"(drone: {self._drone_prim_path})"
            )
            return
        intensity = self._intensity if on else 0.0
        self._light_prim.GetIntensityAttr().Set(intensity)
        if self._beam_prim is not None:
            imageable = UsdGeom.Imageable(self._beam_prim)
            if on:
                imageable.MakeVisible()
            else:
                imageable.MakeInvisible()
        self._on = on
        carb.log_warn(
            f"[DroneLight] {self._drone_prim_path} → "
            f"{'ON' if on else 'OFF'} (intensity={intensity}) "
            f"[size={self._width}x{self._height}]"
        )

    def toggle(self) -> None:
        self.set(not self._on)

    @property
    def is_on(self) -> bool:
        return self._on
