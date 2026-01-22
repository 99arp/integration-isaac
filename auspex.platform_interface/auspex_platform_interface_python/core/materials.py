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



def _get_mesh_prims_under(stage, root_path: str):
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        raise RuntimeError(f"Invalid terrain path: {root_path}")

    meshes = []
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdGeom.Mesh):
            meshes.append(prim)

    # If the root itself is a Mesh, PrimRange includes it, but keep this safe anyway
    if root.IsA(UsdGeom.Mesh) and root not in meshes:
        meshes.append(root)

    if not meshes:
        raise RuntimeError(f"No Mesh prims found under: {root_path}")

    return meshes


def _clear_existing_material_subsets(stage, mesh_prim):
    # remove old GeomSubsets so re-running doesn't stack junk
    for child in list(mesh_prim.GetChildren()):
        if child.GetTypeName() == "GeomSubset":
            stage.RemovePrim(child.GetPath())


def apply_patchy_material_mix(stage,
                             terrain_path: str,
                             materials: list,      # list[UsdShade.Material]
                             probs=None,           # e.g. [0.6, 0.25, 0.15]
                             seed: int = 123,
                             patch_size: float = 2.0):
    """
    Hard-patch mixing across terrain using face subsets.
    patch_size is in stage units (meters if your stage units are meters).
    """

    if not materials or len(materials) < 2:
        raise ValueError("Need at least 2 materials to mix")

    if probs is None:
        probs = np.ones(len(materials), dtype=np.float64) / len(materials)
    else:
        probs = np.asarray(probs, dtype=np.float64)
        probs = probs / probs.sum()

    up = UsdGeom.GetStageUpAxis(stage)
    use_xy = (up == UsdGeom.Tokens.z)  # Z-up => ground plane is X,Y. Y-up => ground plane is X,Z.

    rng = np.random.default_rng(seed)

    for mesh_prim in _get_mesh_prims_under(stage, terrain_path):
        mesh = UsdGeom.Mesh(mesh_prim)

        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        fcounts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int32)
        findices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int32)

        if len(fcounts) == 0:
            continue

        _clear_existing_material_subsets(stage, mesh_prim)

        # Compute face centroids
        n_faces = len(fcounts)
        centroids = np.zeros((n_faces, 3), dtype=np.float64)
        cursor = 0
        for f, c in enumerate(fcounts):
            vids = findices[cursor:cursor + c]
            cursor += c
            centroids[f] = points[vids].mean(axis=0)

        # Pick grid cell on ground plane
        if patch_size <= 0:
            mat_id = rng.choice(len(materials), size=n_faces, p=probs).astype(np.int32)
        else:
            if use_xy:
                a = np.floor(centroids[:, 0] / patch_size).astype(np.int64)  # X
                b = np.floor(centroids[:, 1] / patch_size).astype(np.int64)  # Y
            else:
                a = np.floor(centroids[:, 0] / patch_size).astype(np.int64)  # X
                b = np.floor(centroids[:, 2] / patch_size).astype(np.int64)  # Z

            cell_hash = a * 73856093 ^ b * 19349663
            uniq = np.unique(cell_hash)

            cell_choice = {h: int(rng.choice(len(materials), p=probs)) for h in uniq}
            mat_id = np.array([cell_choice[h] for h in cell_hash], dtype=np.int32)

        # Partition for material binding
        UsdGeom.Subset.SetFamilyType(mesh, "materialBind", UsdGeom.Tokens.partition)

        for i, mat in enumerate(materials):
            face_ids = np.nonzero(mat_id == i)[0].astype(np.int32)
            if face_ids.size == 0:
                continue

            subset = UsdGeom.Subset.CreateGeomSubset(
                mesh,
                subsetName=f"mat_{i}",
                elementType=UsdGeom.Tokens.face,
                indices=Vt.IntArray(face_ids.tolist()),
                familyName="materialBind",
            )

            UsdShade.MaterialBindingAPI(subset.GetPrim()).Bind(mat)


def apply_glade_material_subsets(
    stage: Usd.Stage,
    terrain_path: str,
    glades,
    material: UsdShade.Material,
    *,
    subset_name: str = "GladeMaterial",
    log: Optional[LogFn] = None,
) -> int:
    if not stage:
        raise RuntimeError("No USD stage open")
    if not material:
        raise RuntimeError("Invalid material")
    if not glades:
        return 0

    total_faces = 0
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    for mesh_prim in _get_mesh_prims_under(stage, terrain_path):
        mesh = UsdGeom.Mesh(mesh_prim)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        fcounts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int32)
        findices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int32)

        if len(fcounts) == 0 or len(points) == 0:
            continue

        M = cache.GetLocalToWorldTransform(mesh_prim)
        points_w = np.empty_like(points)
        for i, p in enumerate(points):
            w = M.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
            points_w[i] = (w[0], w[1], w[2])

        # Face centroids in world space
        n_faces = len(fcounts)
        centroids = np.zeros((n_faces, 3), dtype=np.float64)
        cursor = 0
        for f, c in enumerate(fcounts):
            vids = findices[cursor:cursor + c]
            cursor += c
            centroids[f] = points_w[vids].mean(axis=0)

        # Mask faces inside any glade
        mask = np.zeros(n_faces, dtype=bool)
        cx = centroids[:, 0]
        cy = centroids[:, 1]
        for g in glades:
            gx, gy = g.center_xy_m
            r2 = float(g.radius_m) ** 2
            d2 = (cx - gx) ** 2 + (cy - gy) ** 2
            mask |= (d2 <= r2)

        face_ids = np.nonzero(mask)[0].astype(np.int32)
        subset_path = mesh_prim.GetPath().AppendChild(subset_name)
        subset = UsdGeom.Subset.Get(stage, subset_path)

        if face_ids.size == 0:
            if subset and subset.GetPrim().IsValid():
                stage.RemovePrim(subset_path)
            continue

        total_faces += int(face_ids.size)

        if not subset or not subset.GetPrim().IsValid():
            subset = UsdGeom.Subset.CreateGeomSubset(
                mesh,
                subsetName=subset_name,
                elementType=UsdGeom.Tokens.face,
                indices=Vt.IntArray(face_ids.tolist()),
                familyName="materialBind",
            )
        else:
            subset.GetElementTypeAttr().Set(UsdGeom.Tokens.face)
            subset.GetFamilyNameAttr().Set("materialBind")
            subset.GetIndicesAttr().Set(Vt.IntArray(face_ids.tolist()))

        UsdShade.MaterialBindingAPI(subset.GetPrim()).Bind(material)

    if log:
        log(f"[Material] glade subset faces bound: {total_faces}")
    return total_faces
    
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


def create_preview_color_material(
    stage: Usd.Stage,
    material_path: str,
    *,
    color: Tuple[float, float, float] = (0.1, 0.3, 0.6),
    roughness: float = 0.05,
    metallic: float = 0.0,
    opacity: float = 0.6,
    ior: float = 1.33,
    specular: float = 0.5,
    clear_existing_material: bool = True,
    edit_in_session_layer: bool = True,
) -> UsdShade.Material:
    """Create a simple UsdPreviewSurface material with constant inputs (no textures)."""

    if not stage:
        raise RuntimeError("No USD stage open")

    edit_layer = stage.GetSessionLayer() if edit_in_session_layer else stage.GetEditTarget().GetLayer()
    with Usd.EditContext(stage, Usd.EditTarget(edit_layer)):
        stage.DefinePrim("/World/Looks", "Scope")

        if clear_existing_material:
            existing = stage.GetPrimAtPath(material_path)
            if existing and existing.IsValid():
                stage.RemovePrim(Sdf.Path(material_path))

        mtl_prim = stage.DefinePrim(material_path, "Material")
        material = UsdShade.Material(mtl_prim)

        surf_path = material_path + "/PreviewSurface"
        surf = UsdShade.Shader.Define(stage, surf_path)
        surf.CreateIdAttr("UsdPreviewSurface")
        surf.CreateOutput("surface", Sdf.ValueTypeNames.Token)

        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))
        )
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
        surf.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
        surf.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(float(ior))
        surf.CreateInput("specularColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(float(specular), float(specular), float(specular))
        )

        material.CreateSurfaceOutput().ConnectToSource(surf, "surface")

    return material
