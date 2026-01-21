from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional, Tuple

from cv2 import norm
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
import omni.kit

LogFn = Callable[[str], None]


@dataclass(frozen=True)
class FloorMaterialConfig:
    """Configuration for a floor material.

    This config is intentionally renderer-agnostic, but the helpers in this module
    currently build a UsdPreviewSurface-based material for maximum compatibility.
    """

    diffuse_texture: str
    roughness_texture: Optional[str] = None
    normal_texture: Optional[str] = None

    tiling: Tuple[float, float] = (1.0, 1.0)
    material_path: str = "/World/Looks/FloorMaterial"

    # World-planar UV generation parameters
    write_world_planar_uvs: bool = True
    uv_primvar_name: str = "st"
    uv_tile_size_m: float = 4.1


def clear_material_bindings_in_session(stage: Usd.Stage, root_prim: Usd.Prim) -> None:
    """Remove material bindings from a prim subtree in the session layer.

    This is useful for prims created by helpers (e.g. Isaac Sim GroundPlane) that
    author a default material binding which may override your later binding.
    """

    session_layer = stage.GetSessionLayer()
    with Usd.EditContext(stage, Usd.EditTarget(session_layer)):
        for prim in Usd.PrimRange(root_prim):
            try:
                UsdShade.MaterialBindingAPI.Apply(prim).UnbindAllBindings()
            except Exception:
                # Fallback: remove common binding relationships
                for rel_name in (
                    "material:binding",
                    "material:binding:collection",
                    "material:binding:preview",
                ):
                    rel = prim.GetRelationship(rel_name)
                    if rel:
                        prim.RemoveProperty(rel_name)


def bind_material_to_prim(
    stage: Usd.Stage,
    prim: Usd.Prim,
    material: UsdShade.Material,
    *,
    binding_strength=UsdShade.Tokens.strongerThanDescendants,
    edit_in_session_layer: bool = True,
    log: Optional[LogFn] = None,
) -> None:
    """Bind a material to a prim, optionally authoring into the session layer."""

    if not stage:
        raise RuntimeError("No USD stage open")
    if not prim or not prim.IsValid():
        raise RuntimeError("Invalid prim")

    edit_layer = stage.GetSessionLayer() if edit_in_session_layer else stage.GetEditTarget().GetLayer()
    with Usd.EditContext(stage, Usd.EditTarget(edit_layer)):
        mba = UsdShade.MaterialBindingAPI.Apply(prim)
        mba.Bind(material, bindingStrength=binding_strength)

        if log:
            bound = mba.ComputeBoundMaterial()[0]
            log(f"[Material] bound material = {bound.GetPath() if bound else None}")


def ensure_world_planar_st(
    stage: Usd.Stage,
    mesh_prim: Usd.Prim,
    *,
    tiling: Tuple[float, float],
    tile_size_m: float,
    primvar_name: str = "st",
    log: Optional[LogFn] = None,
) -> None:
    mesh = UsdGeom.Mesh(mesh_prim)

    mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
    tile_su = float(tile_size_m / mpu)

    pts_local = np.array(mesh.GetPointsAttr().Get(), dtype=np.float64)
    if pts_local.size == 0:
        if log: log(f"[Floor] mesh has no points: {mesh_prim.GetPath()}")
        return

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    M = cache.GetLocalToWorldTransform(mesh_prim)

    pts_world = np.empty_like(pts_local)
    for i, p in enumerate(pts_local):
        w = M.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
        pts_world[i] = (w[0], w[1], w[2])

    u = (pts_world[:, 0] / tile_su) * float(tiling[0])
    v = (pts_world[:, 1] / tile_su) * float(tiling[1])

    pv = UsdGeom.PrimvarsAPI(mesh)

    # If you previously authored a bad "st", rip it out first
    old = pv.GetPrimvar(primvar_name)
    if old:
        pv.RemovePrimvar(primvar_name)

    st = pv.CreatePrimvar(primvar_name, Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(Vt.Vec2fArray([Gf.Vec2f(float(ui), float(vi)) for ui, vi in zip(u, v)]))

    if log:
        log(f"[Floor] wrote WORLD {primvar_name} UVs | tile_size_m={tile_size_m} tiling={tiling} | N={len(u)}")


def create_preview_surface_material(
    stage: Usd.Stage,
    config: FloorMaterialConfig,
    *,
    clear_existing_material: bool = True,
    edit_in_session_layer: bool = True,
) -> UsdShade.Material:
    """Create a UsdPreviewSurface-based material (no binding)."""

    if not stage:
        raise RuntimeError("No USD stage open")

    edit_layer = stage.GetSessionLayer() if edit_in_session_layer else stage.GetEditTarget().GetLayer()
    with Usd.EditContext(stage, Usd.EditTarget(edit_layer)):
        stage.DefinePrim("/World/Looks", "Scope")

        if clear_existing_material:
            existing = stage.GetPrimAtPath(config.material_path)
            if existing and existing.IsValid():
                stage.RemovePrim(Sdf.Path(config.material_path))

        mtl_prim = stage.DefinePrim(config.material_path, "Material")
        material = UsdShade.Material(mtl_prim)

        surf_path = config.material_path + "/PreviewSurface"
        surf = UsdShade.Shader.Define(stage, surf_path)
        surf.CreateIdAttr("UsdPreviewSurface")
        surf.CreateOutput("surface", Sdf.ValueTypeNames.Token)

        st_path = config.material_path + "/stReader"
        st_reader = UsdShade.Shader.Define(stage, st_path)
        st_reader.CreateIdAttr("UsdPrimvarReader_float2")
        st_reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set(config.uv_primvar_name)

        st_reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

        def make_uvtex(name: str, file_path: str, colorspace: str) -> str:
            tex_path = config.material_path + f"/{name}"
            tex = UsdShade.Shader.Define(stage, tex_path)
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(file_path))

            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
                Sdf.Path(st_path + ".outputs:result")
            )

            tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(colorspace)

            tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            tex.CreateOutput("r", Sdf.ValueTypeNames.Float)
            return tex_path

        diff_tex = make_uvtex("DiffuseTex", config.diffuse_texture, "sRGB")
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            Sdf.Path(diff_tex + ".outputs:rgb")
        )

        if config.roughness_texture:
            rough_tex = make_uvtex("RoughTex", config.roughness_texture, "raw")
            surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(
                Sdf.Path(rough_tex + ".outputs:r")
            )

        if config.normal_texture:
            # Normal: decode 0..1 -> -1..1 using UVTexture scale/bias
            # DX normal needs green-channel flip:
            # y' = -(2*y - 1) = -2*y + 1  => scale.y=-2, bias.y=+1

            norm_path = config.material_path + "/NormalTex"
            norm = UsdShade.Shader.Define(stage, norm_path)
            norm.CreateIdAttr("UsdUVTexture")
            norm.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(config.normal_texture))
            norm.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
                Sdf.Path(st_path + ".outputs:result")
            )
            norm.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            norm.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            norm.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")

            # Decode + flip (DX)
            norm.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f( 2.0, -2.0,  2.0, 1.0))
            norm.CreateInput("bias",  Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1.0,  1.0, -1.0, 0.0))


            norm.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)

            # Plug directly into PreviewSurface.normal
            surf.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
                Sdf.Path(norm_path + ".outputs:rgb")
            )

        material.CreateSurfaceOutput().ConnectToSource(Sdf.Path(surf_path + ".outputs:surface"))
        return material


def create_mdl_material(stage, mtl_path: str, mdl_url: str, sub_id: str) -> UsdShade.Material:
    """
    mtl_path: where the Material prim will live (e.g. "/World/Looks/MulchWet")
    mdl_url:  path to the .mdl (can be omniverse://... or local)
    sub_id:   the material name *inside* the mdl (sourceAsset:subIdentifier)
    """
    # Create only if missing
    if not stage.GetPrimAtPath(mtl_path).IsValid():
        ok, _ = omni.kit.commands.execute(
            "CreateMdlMaterialPrimCommand",
            mtl_url=mdl_url,
            mtl_name=sub_id,     # this is sourceAsset:subIdentifier
            mtl_path=mtl_path
        )
        if not ok:
            raise RuntimeError(f"Failed to create MDL material: {sub_id} from {mdl_url}")

    return UsdShade.Material.Get(stage, Sdf.Path(mtl_path))


def bind_mdl_material(prim, material):
    UsdShade.MaterialBindingAPI(prim).Bind(material)
    
    
    
def create_and_bind_preview_surface_material(
    stage: Usd.Stage,
    mesh_prim: Usd.Prim,
    config: FloorMaterialConfig,
    *,
    binding_strength=UsdShade.Tokens.strongerThanDescendants,
    clear_existing_material: bool = True,
    edit_in_session_layer: bool = True,
    log: Optional[LogFn] = None,
) -> UsdShade.Material:
    """Create a UsdPreviewSurface-based material and bind it to a mesh.

    This works in Storm and is useful as a "known-good" fallback even when MDL/RTX
    isn't active.
    """

    if not stage:
        raise RuntimeError("No USD stage open")
    if not mesh_prim or not mesh_prim.IsValid():
        raise RuntimeError("Invalid mesh prim")

    material = create_preview_surface_material(
        stage,
        config,
        clear_existing_material=clear_existing_material,
        edit_in_session_layer=edit_in_session_layer,
    )

    bind_material_to_prim(
        stage,
        mesh_prim,
        material,
        binding_strength=binding_strength,
        edit_in_session_layer=edit_in_session_layer,
        log=log,
    )

    return material