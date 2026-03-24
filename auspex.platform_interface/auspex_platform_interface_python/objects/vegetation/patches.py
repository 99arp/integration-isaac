from __future__ import annotations

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

from ...utils.position_helper import snap_to_ground, world_aabb


def _reset_root_prim(stage: Usd.Stage, root_path: str) -> None:
    root_prim = stage.GetPrimAtPath(root_path)
    if root_prim and root_prim.IsValid():
        stage.RemovePrim(Sdf.Path(root_path))
    stage.DefinePrim(root_path, "Xform")


def _build_projection_context(stage: Usd.Stage, terrain_path: str, A, B, C):
    use_tris = (A is not None) and (B is not None) and (C is not None)
    if use_tris:
        centroids_xy = ((A + B + C) / 3.0)[:, :2]
        return {"use_tris": True, "centroids_xy": centroids_xy}

    mn, mx = world_aabb(stage, terrain_path)
    if mn is None or mx is None:
        return None
    max_z = float(mx[2])
    min_z = float(mn[2])
    margin = 10.0
    max_dist = max(1.0, (max_z - min_z) + 2.0 * margin)
    return {"use_tris": False, "max_z": max_z, "margin": margin, "max_dist": max_dist}


def _project_points_tris(pts_xy: np.ndarray, A, B, C, z_offset_m: float) -> list[Gf.Vec3f]:
    v1 = B - A
    v2 = C - A
    n = np.cross(v1, v2)
    a = n[:, 0]
    b = n[:, 1]
    cden = n[:, 2]
    z = A[:, 2] - (a * (pts_xy[:, 0] - A[:, 0]) + b * (pts_xy[:, 1] - A[:, 1])) / np.where(
        np.abs(cden) < 1e-12, 1.0, cden
    )
    flat_mask = np.abs(cden) < 1e-12
    if np.any(flat_mask):
        z[flat_mask] = (A[flat_mask, 2] + B[flat_mask, 2] + C[flat_mask, 2]) / 3.0

    pts = np.stack([pts_xy[:, 0], pts_xy[:, 1], z + float(z_offset_m)], axis=1)
    return [Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts]


def _project_points_snap(
    pts_xy: np.ndarray,
    *,
    max_z: float,
    margin: float,
    max_dist: float,
    z_offset_m: float,
) -> list[Gf.Vec3f]:
    points = []
    for x, y in pts_xy:
        p, _ = snap_to_ground(
            [float(x), float(y), max_z + margin],
            direction=Gf.Vec3f(0.0, 0.0, -1.0),
            max_dist=max_dist,
        )
        z = float(p[2])
        if z >= max_z + margin - 1e-3:
            z = max_z
        points.append(Gf.Vec3f(float(p[0]), float(p[1]), float(z + z_offset_m)))
    return points


def _apply_display(
    prim: Usd.Prim,
    *,
    color=None,
    opacity: float | None = None,
) -> None:
    pv = UsdGeom.PrimvarsAPI(prim)
    if color is not None:
        dc = pv.CreatePrimvar("displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant)
        dc.Set(Vt.Vec3fArray([Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))]))
    if opacity is not None:
        do = pv.CreatePrimvar("displayOpacity", Sdf.ValueTypeNames.FloatArray, UsdGeom.Tokens.constant)
        do.Set(Vt.FloatArray([float(opacity)]))


def _bind_material(prim: Usd.Prim, material: UsdShade.Material | None) -> None:
    if material:
        UsdShade.MaterialBindingAPI(prim).Bind(material)


def _plane_z_from_tri(x, y, A, B, C):
    v1 = B - A
    v2 = C - A
    n = np.cross(v1, v2)
    a, b, c = n[0], n[1], n[2]
    if abs(c) < 1e-12:
        return float((A[2] + B[2] + C[2]) / 3.0)
    return float(A[2] - (a * (x - A[0]) + b * (y - A[1])) / c)


def make_circle_discs(
    stage: Usd.Stage,
    root_path: str,
    centers,
    radii,
    A,
    B,
    C,
    *,
    height_m: float,
    z_offset_m: float,
    color=(0.1, 0.4, 0.8),
    visible: bool = True,
    material: UsdShade.Material | None = None,
) -> int:
    if not stage:
        return 0

    _reset_root_prim(stage, root_path)
    centroids = (A + B + C) / 3.0
    count = 0
    for i, (c, r) in enumerate(zip(centers, radii)):
        cx, cy = float(c[0]), float(c[1])
        dxy = np.linalg.norm(centroids[:, :2] - np.array([[cx, cy]]), axis=1)
        tid = int(np.argmin(dxy))
        z = _plane_z_from_tri(cx, cy, A[tid], B[tid], C[tid])

        cyl_path = f"{root_path}/Disc_{i:02d}"
        cyl = UsdGeom.Cylinder.Define(stage, Sdf.Path(cyl_path))
        cyl.CreateRadiusAttr().Set(float(r))
        cyl.CreateHeightAttr().Set(float(height_m))
        cyl.CreateAxisAttr().Set("Z")
        cyl.CreateDoubleSidedAttr().Set(True)

        prim = stage.GetPrimAtPath(cyl_path)
        xform_api = UsdGeom.XformCommonAPI(prim)
        xform_api.SetTranslate(Gf.Vec3d(float(cx), float(cy), float(z + z_offset_m + 0.5 * height_m)))

        _apply_display(cyl.GetPrim(), color=color, opacity=1.0 if bool(visible) else 0.0)
        _bind_material(cyl.GetPrim(), material)
        if not bool(visible):
            UsdGeom.Imageable(cyl.GetPrim()).MakeInvisible()

        count += 1

    return count


def make_projected_circle_patches(
    stage: Usd.Stage,
    root_path: str,
    centers,
    radii,
    terrain_path: str,
    *,
    A=None,
    B=None,
    C=None,
    z_offset_m: float,
    segments: int = 64,
    visible: bool = True,
    material: UsdShade.Material | None = None,
) -> int:
    if not stage:
        return 0

    _reset_root_prim(stage, root_path)

    ctx = _build_projection_context(stage, terrain_path, A, B, C)
    if ctx is None:
        return 0
    use_tris = ctx["use_tris"]
    if use_tris:
        centroids_xy = ctx["centroids_xy"]
    else:
        max_z = ctx["max_z"]
        ray_margin = ctx["margin"]
        max_dist = ctx["max_dist"]

    count = 0
    segs = max(6, int(segments))
    for i, (c, r) in enumerate(zip(centers, radii)):
        cx, cy = float(c[0]), float(c[1])
        rr = float(r)
        indices = []
        counts = []

        pts_xy = np.zeros((segs + 1, 2), dtype=np.float32)
        pts_xy[0, 0] = cx
        pts_xy[0, 1] = cy
        angles = np.linspace(0.0, 2.0 * np.pi, segs, endpoint=False, dtype=np.float32)
        pts_xy[1:, 0] = cx + rr * np.cos(angles)
        pts_xy[1:, 1] = cy + rr * np.sin(angles)

        if use_tris:
            # Limit triangle search to a local neighborhood to avoid O(N_tris * N_points).
            tri_margin = max(2.0, rr * 0.25)
            r_sel = rr + tri_margin
            d2_center = (centroids_xy[:, 0] - cx) ** 2 + (centroids_xy[:, 1] - cy) ** 2
            tri_mask = d2_center <= (r_sel * r_sel)
            if np.count_nonzero(tri_mask) >= 10:
                local_centroids_xy = centroids_xy[tri_mask]
                local_A = A[tri_mask]
                local_B = B[tri_mask]
                local_C = C[tri_mask]
            else:
                k = int(min(5000, len(d2_center)))
                if k <= 0:
                    continue
                nearest = np.argpartition(d2_center, kth=k - 1)[:k]
                local_centroids_xy = centroids_xy[nearest]
                local_A = A[nearest]
                local_B = B[nearest]
                local_C = C[nearest]

            diff = local_centroids_xy[:, None, :] - pts_xy[None, :, :]
            d2 = (diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2)
            tid = np.argmin(d2, axis=0)

            A_sel = local_A[tid]
            B_sel = local_B[tid]
            C_sel = local_C[tid]
            points = _project_points_tris(pts_xy, A_sel, B_sel, C_sel, z_offset_m)
        else:
            points = _project_points_snap(
                pts_xy,
                max_z=max_z,
                margin=ray_margin,
                max_dist=max_dist,
                z_offset_m=z_offset_m,
            )

        # Triangle fan indices
        for k in range(segs):
            a = 0
            b = k + 1
            cidx = 1 if k == segs - 1 else k + 2
            counts.append(3)
            indices.extend([a, b, cidx])

        patch_path = f"{root_path}/Patch_{i:02d}"
        mesh = UsdGeom.Mesh.Define(stage, Sdf.Path(patch_path))
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(indices)
        mesh.CreateDoubleSidedAttr(True)

        _apply_display(mesh.GetPrim(), color=(0.55, 0.45, 0.25), opacity=1.0 if bool(visible) else 0.0)
        _bind_material(mesh.GetPrim(), material)
        if not bool(visible):
            UsdGeom.Imageable(mesh.GetPrim()).MakeInvisible()

        count += 1

    return count


def make_projected_rectangle_patches(
    stage: Usd.Stage,
    root_path: str,
    centers,
    lengths,
    widths,
    terrain_path: str,
    *,
    A=None,
    B=None,
    C=None,
    z_offset_m: float,
    color=(1.0, 1.0, 0.0),
    opacity: float = 1.0,
    visible: bool = True,
    visibilities=None,
    material: UsdShade.Material | None = None,
) -> int:
    if not stage:
        return 0

    _reset_root_prim(stage, root_path)

    ctx = _build_projection_context(stage, terrain_path, A, B, C)
    if ctx is None:
        return 0
    use_tris = ctx["use_tris"]
    if use_tris:
        centroids_xy = ctx["centroids_xy"]
    else:
        max_z = ctx["max_z"]
        ray_margin = ctx["margin"]
        max_dist = ctx["max_dist"]

    count = 0
    for i, (c, L, W) in enumerate(zip(centers, lengths, widths)):
        if L is None or W is None:
            continue
        L = float(L)
        W = float(W)
        if L <= 0.0 or W <= 0.0:
            continue

        cx, cy = float(c[0]), float(c[1])
        hl = 0.5 * L
        hw = 0.5 * W
        if visibilities is None:
            is_visible = bool(visible)
        elif i < len(visibilities):
            is_visible = bool(visibilities[i])
        else:
            is_visible = bool(visible)

        pts_xy = np.array(
            [
                [cx - hl, cy - hw],
                [cx + hl, cy - hw],
                [cx + hl, cy + hw],
                [cx - hl, cy + hw],
            ],
            dtype=np.float32,
        )

        if use_tris:
            diff = centroids_xy[:, None, :] - pts_xy[None, :, :]
            d2 = (diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2)
            tid = np.argmin(d2, axis=0)

            A_sel = A[tid]
            B_sel = B[tid]
            C_sel = C[tid]
            points = _project_points_tris(pts_xy, A_sel, B_sel, C_sel, z_offset_m)
        else:
            points = _project_points_snap(
                pts_xy,
                max_z=max_z,
                margin=ray_margin,
                max_dist=max_dist,
                z_offset_m=z_offset_m,
            )

        patch_path = f"{root_path}/RectPatch_{i:02d}"
        mesh = UsdGeom.Mesh.Define(stage, Sdf.Path(patch_path))
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([3, 3])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 0, 2, 3])
        mesh.CreateDoubleSidedAttr(True)

        _apply_display(
            mesh.GetPrim(),
            color=color,
            opacity=float(opacity) if is_visible else 0.0,
        )
        _bind_material(mesh.GetPrim(), material)

        if not is_visible:
            UsdGeom.Imageable(mesh.GetPrim()).MakeInvisible()

        count += 1

    return count
