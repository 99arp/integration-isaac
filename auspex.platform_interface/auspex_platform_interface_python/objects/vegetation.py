import json
from scipy.spatial.transform import Rotation
from ..utils.terminal_logger import warn
from .forest_config import ForestConfig
import omni.usd
import numpy as np

from .forest_utils import triangulate, world_points, mask_glades, mask_glade_rings, mask_min_spacing_cell, mesh_tris_world, define_prototypes, TerrainSampler 
from ..core.materials import create_mdl_material, apply_glade_material_subsets, create_preview_color_material
from ..utils.position_helper import world_aabb, snap_to_ground
from pxr import Sdf, UsdGeom, Usd, Vt, Gf, UsdShade
from typing import List, Tuple

import carb 
def _balanced_proto_indices(count: int, num_protos: int) -> np.ndarray:
    if num_protos <= 0 or count <= 0:
        return np.zeros(0, dtype=np.int32)
    if count <= num_protos:
        return np.arange(count, dtype=np.int32) % max(1, num_protos)
    base = np.repeat(np.arange(num_protos, dtype=np.int32), count // num_protos)
    rem = count - len(base)
    if rem > 0:
        extra = np.random.randint(0, num_protos, size=rem, dtype=np.int32)
        base = np.concatenate([base, extra])
    np.random.shuffle(base)
    return base.astype(np.int32, copy=False)

def _mask_near_centers(P: np.ndarray, centers: np.ndarray, radius_m: float) -> np.ndarray:
    if len(P) == 0 or len(centers) == 0 or radius_m <= 0:
        return np.zeros(len(P), dtype=bool)
    r2 = float(radius_m) ** 2
    mask = np.zeros(len(P), dtype=bool)
    for c in centers:
        dx = P[:, 0] - float(c[0])
        dy = P[:, 1] - float(c[1])
        mask |= (dx * dx + dy * dy) <= r2
        if mask.all():
            break
    return mask


def _sample_ring_points(
    sampler: TerrainSampler,
    centroids_xy: np.ndarray,
    A: np.ndarray,
    B: np.ndarray,
    C: np.ndarray,
    areas: np.ndarray,
    ring,
    ring_width_m: float,
    target: int,
    *,
    exclude_glades=None,
    exclude_ponds=None,
    min_spacing_m: float = 0.0,
    candidate_scale: float = 4.0,
    candidate_pad: int = 50,
    cap: int = 20000,
    attempts: int = 3,
    even_angle: bool = False,
):
    if target <= 0:
        return None

    cx, cy = float(ring.center_xy_m[0]), float(ring.center_xy_m[1])
    r = float(ring.radius_m)
    w = float(ring_width_m)
    margin = max(w, float(min_spacing_m), 1.0)
    r_sel = float(r + w + margin)

    d2 = (centroids_xy[:, 0] - cx) ** 2 + (centroids_xy[:, 1] - cy) ** 2
    tri_mask = d2 <= (r_sel * r_sel)
    if np.count_nonzero(tri_mask) >= 10:
        local_sampler = TerrainSampler(A[tri_mask], B[tri_mask], C[tri_mask], areas[tri_mask])
    else:
        local_sampler = sampler

    candidate = max(int(target * candidate_scale), target + int(candidate_pad), 200)
    attempts_done = 0
    ring_points = []

    while attempts_done < attempts and sum(len(x) for x in ring_points) < target:
        n = min(int(cap), int(candidate * (2 ** attempts_done)))
        P_try = local_sampler.sample(n, oversample=1.0)
        keep = mask_glade_rings(P_try, (ring,), ring_width_m)
        if exclude_glades:
            keep &= mask_glades(P_try, exclude_glades)
        if exclude_ponds:
            keep &= mask_glades(P_try, exclude_ponds)
        P_try = P_try[keep]
        if len(P_try) > 0:
            ring_points.append(P_try)
        attempts_done += 1

    if not ring_points:
        return None

    P_ring = np.concatenate(ring_points, axis=0)
    if len(P_ring) > target:
        if even_angle:
            angles = np.arctan2(P_ring[:, 1] - cy, P_ring[:, 0] - cx)
            order = np.argsort(angles)
            pick_idx = np.linspace(0, len(order) - 1, num=target, dtype=int)
            P_ring = P_ring[order[pick_idx]]
        else:
            sel = np.random.choice(len(P_ring), size=target, replace=False)
            P_ring = P_ring[sel]
    return P_ring

def set_orientations(orient_attr, count: int, random_yaw: bool):
    if not random_yaw:
        # identity
        tname = orient_attr.GetTypeName()
        if tname == Sdf.ValueTypeNames.QuathArray:
            orient_attr.Set(Vt.QuathArray([Gf.Quath(1, 0, 0, 0)] * count))
        else:
            orient_attr.Set(Vt.QuatfArray([Gf.Quatf(1, 0, 0, 0)] * count))
        return

    thetas = np.random.uniform(0.0, 2.0 * np.pi, size=count)
    s = np.sin(0.5 * thetas)
    c = np.cos(0.5 * thetas)
    if orient_attr.GetTypeName() == Sdf.ValueTypeNames.QuathArray:
        orient_attr.Set(Vt.QuathArray([Gf.Quath(float(c[i]), 0, 0, float(s[i])) for i in range(count)]))
    else:
        orient_attr.Set(Vt.QuatfArray([Gf.Quatf(float(c[i]), 0, 0, float(s[i])) for i in range(count)]))


def _plane_z_from_tri(x, y, A, B, C):
    v1 = B - A
    v2 = C - A
    n = np.cross(v1, v2)
    a, b, c = n[0], n[1], n[2]
    if abs(c) < 1e-12:
        return float((A[2] + B[2] + C[2]) / 3.0)
    return float(A[2] - (a * (x - A[0]) + b * (y - A[1])) / c)


def _make_circle_discs(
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
    material: UsdShade.Material | None = None,
):
    if not stage:
        return 0

    root_prim = stage.GetPrimAtPath(root_path)
    if root_prim and root_prim.IsValid():
        stage.RemovePrim(Sdf.Path(root_path))

    stage.DefinePrim(root_path, "Xform")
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

        dc = UsdGeom.PrimvarsAPI(cyl.GetPrim()).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        )
        dc.Set(Vt.Vec3fArray([Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))]))

        if material:
            UsdShade.MaterialBindingAPI(cyl.GetPrim()).Bind(material)

        count += 1

    return count


def _make_projected_circle_patches(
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
    material: UsdShade.Material | None = None,
):
    if not stage:
        return 0

    root_prim = stage.GetPrimAtPath(root_path)
    if root_prim and root_prim.IsValid():
        stage.RemovePrim(Sdf.Path(root_path))

    stage.DefinePrim(root_path, "Xform")

    use_tris = (A is not None) and (B is not None) and (C is not None)
    if use_tris:
        centroids = (A + B + C) / 3.0
        centroids_xy = centroids[:, :2]
    else:
        mn, mx = world_aabb(stage, terrain_path)
        if mn is None or mx is None:
            return 0
        max_z = float(mx[2])
        min_z = float(mn[2])
        margin = 10.0
        max_dist = max(1.0, (max_z - min_z) + 2.0 * margin)

    count = 0
    segs = max(6, int(segments))
    for i, (c, r) in enumerate(zip(centers, radii)):
        cx, cy = float(c[0]), float(c[1])
        rr = float(r)
        points = []
        indices = []
        counts = []

        if use_tris:
            pts_xy = np.zeros((segs + 1, 2), dtype=np.float32)
            pts_xy[0, 0] = cx
            pts_xy[0, 1] = cy
            angles = np.linspace(0.0, 2.0 * np.pi, segs, endpoint=False, dtype=np.float32)
            pts_xy[1:, 0] = cx + rr * np.cos(angles)
            pts_xy[1:, 1] = cy + rr * np.sin(angles)

            # Limit triangle search to a local neighborhood to avoid O(N_tris * N_points).
            margin = max(2.0, rr * 0.25)
            r_sel = rr + margin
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
            v1 = B_sel - A_sel
            v2 = C_sel - A_sel
            n = np.cross(v1, v2)
            a = n[:, 0]
            b = n[:, 1]
            cden = n[:, 2]
            z = A_sel[:, 2] - (a * (pts_xy[:, 0] - A_sel[:, 0]) + b * (pts_xy[:, 1] - A_sel[:, 1])) / np.where(
                np.abs(cden) < 1e-12, 1.0, cden
            )
            flat_mask = np.abs(cden) < 1e-12
            if np.any(flat_mask):
                z[flat_mask] = (A_sel[flat_mask, 2] + B_sel[flat_mask, 2] + C_sel[flat_mask, 2]) / 3.0

            pts = np.stack([pts_xy[:, 0], pts_xy[:, 1], z + float(z_offset_m)], axis=1)
            for p in pts:
                points.append(Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])))
        else:
            p_center, _ = snap_to_ground([cx, cy, max_z + margin], direction=Gf.Vec3f(0.0, 0.0, -1.0), max_dist=max_dist)
            px, py = float(p_center[0]), float(p_center[1])
            zc = float(p_center[2])
            if zc >= max_z + margin - 1e-3:
                zc = max_z
            points.append(Gf.Vec3f(float(px), float(py), float(zc + z_offset_m)))
            for k in range(segs):
                ang = float(2.0 * np.pi * k / segs)
                x = cx + rr * float(np.cos(ang))
                y = cy + rr * float(np.sin(ang))
                p, _ = snap_to_ground([x, y, max_z + margin], direction=Gf.Vec3f(0.0, 0.0, -1.0), max_dist=max_dist)
                z = float(p[2])
                if z >= max_z + margin - 1e-3:
                    z = max_z
                points.append(Gf.Vec3f(float(p[0]), float(p[1]), float(z + z_offset_m)))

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

        dc = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        )
        dc.Set(Vt.Vec3fArray([Gf.Vec3f(0.55, 0.45, 0.25)]))
        do = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "displayOpacity", Sdf.ValueTypeNames.FloatArray, UsdGeom.Tokens.constant
        )
        do.Set(Vt.FloatArray([1.0]))

        if material:
            UsdShade.MaterialBindingAPI(mesh.GetPrim()).Bind(material)

        count += 1

    return count



def write_point_instancer(stage: Usd.Stage, path: str, proto_paths: List[str], P: np.ndarray,
                          scale_jitter=(0.85, 1.15), random_yaw=False, proto_indices: np.ndarray | None = None):
    prim = stage.DefinePrim(path, "PointInstancer")
    pi = UsdGeom.PointInstancer(prim)

    pi.CreatePrototypesRel().SetTargets([Sdf.Path(p) for p in proto_paths])

    # scales
    n = len(P)
    j0, j1 = scale_jitter
    s = np.random.uniform(j0, j1, size=n).astype(np.float32)
    S = np.stack([s, s, s], axis=1)

    if proto_indices is not None:
        if len(proto_indices) != n:
            raise ValueError(f"proto_indices length {len(proto_indices)} != positions {n}")
        proto_idx = np.asarray(proto_indices, dtype=np.int32)
    else:
        proto_idx = np.random.randint(0, len(proto_paths), size=n, dtype=np.int32)
    ids = np.arange(n, dtype=np.int64)

    pi.GetPositionsAttr().Set(P)
    pi.GetScalesAttr().Set(S)
    pi.GetProtoIndicesAttr().Set(proto_idx)
    pi.GetIdsAttr().Set(ids)
    set_orientations(pi.GetOrientationsAttr(), n, random_yaw)

def find_broken_pointinstancers(stage, prefix="/"):
    bad = []
    for prim in stage.Traverse():
        if not prim.GetPath().pathString.startswith(prefix):
            continue
        if prim.IsA(UsdGeom.PointInstancer):
            pi = UsdGeom.PointInstancer(prim)
            targets = pi.GetPrototypesRel().GetTargets() or []
            idx = pi.GetProtoIndicesAttr().Get() or []
            if len(idx) and len(targets) == 0:
                bad.append(prim.GetPath().pathString)
    return bad



class Forest:
    
    def __init__(self, forest_config: ForestConfig):
        self.cfg = forest_config
        self.stage = omni.usd.get_context().get_stage()
        
        if not self.stage:
            raise RuntimeError("USD stage is not available.")
        self._spawn_forest()
    
    def _spawn_forest(self):
        cfg = self.cfg
        layer = self.stage.GetSessionLayer()
        warn("begin forest spawn")
        with Usd.EditContext(self.stage, Usd.EditTarget(layer)):
                root = cfg.root_path
                self.stage.DefinePrim(root, "Xform")
                
                terrain = self.stage.GetPrimAtPath(cfg.terrain_path)
                if not terrain or not terrain.IsValid():
                    warn(f"Terrain path {cfg.terrain_path} is invalid.")
                    return
                A, B, C, normals, areas, P = mesh_tris_world(terrain)
                sampler = TerrainSampler(A, B, C, areas)
                area_m2 = sampler.total_area
                target = int(cfg.canopy_density_per_m2 * area_m2)
                
                # change this to max later
                target = min (10000, target)
                warn(f"Sampling {target} trees over area {area_m2:.2f} m^2")

                
                #sample points
                P = sampler.sample(target, oversample=cfg.oversample_factor)
                
                # filters
                
                keep = np.ones(len(P), dtype=bool)
                if cfg.glades:
                    keep &= mask_glades(P, cfg.glades)
                if cfg.ponds:
                    keep &= mask_glades(P, cfg.ponds)
                keep &= mask_min_spacing_cell(P, cfg.canopy_min_spacing_m)
                P = P[keep]
                
                if len(P) == 0:
                    warn("No valid points to place trees after filtering.")
                else:
                    if len(P) > target:
                        sel = np.random.choice(len(P), size=target, replace=False)
                        P = P[sel]
                    
                    proto_root = f"{root}/{cfg.prototype_root}"
                    inst_path = f"{root}/{cfg.instancer_path}"
                    proto_paths = define_prototypes(self.stage, proto_root, cfg.tree_models)
                    write_point_instancer(
                                    self.stage,
                                    inst_path,
                                    proto_paths,
                                    P.astype(np.float32, copy=False),
                                    scale_jitter=cfg.canopy_jitter_range,
                                    random_yaw=cfg.canopy_random_yaw
                                )

                    warn(f"[Forest] spawned {len(P)}/{target} instances at {inst_path}")

                broken = find_broken_pointinstancers(self.stage, prefix=root)
                if broken:
                    warn(f"Broken PointInstancers found: {broken}")

                # Global grass placement
                if cfg.grass_models and cfg.grass_density_per_m2 > 0:
                    target_grass = int(cfg.grass_density_per_m2 * area_m2)
                    target_grass = min(int(cfg.grass_max_instances), max(0, target_grass))

                    if target_grass <= 0:
                        warn("[Forest] grass skipped: target count is zero")
                    else:
                        warn(f"[Forest] grass models={len(cfg.grass_models)} density={cfg.grass_density_per_m2} "
                             f"target={target_grass} area={area_m2:.2f}m2")
                        P_grass = sampler.sample(target_grass, oversample=cfg.oversample_factor)
                        keep_grass = np.ones(len(P_grass), dtype=bool)
                        if cfg.glades:
                            keep_grass &= mask_glades(P_grass, cfg.glades)
                            if cfg.glade_grass_ring_width_m > 0:
                                keep_grass &= ~mask_glade_rings(P_grass, cfg.glades, cfg.glade_grass_ring_width_m)
                        if cfg.ponds:
                            keep_grass &= mask_glades(P_grass, cfg.ponds)
                        keep_grass &= mask_min_spacing_cell(P_grass, cfg.grass_min_spacing_m)
                        P_grass = P_grass[keep_grass]

                        if len(P_grass) > target_grass:
                            sel = np.random.choice(len(P_grass), size=target_grass, replace=False)
                            P_grass = P_grass[sel]

                        if len(P_grass) > 0:
                            grass_proto_root = f"{root}/{cfg.grass_prototype_root}"
                            grass_inst_path = f"{root}/{cfg.grass_instancer_path}"
                            grass_proto_paths = define_prototypes(self.stage, grass_proto_root, cfg.grass_models)
                            proto_idx = _balanced_proto_indices(len(P_grass), len(grass_proto_paths))
                            if len(grass_proto_paths) > 1:
                                uniq, counts = np.unique(proto_idx, return_counts=True)
                                warn(f"[Forest] grass proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")
                            write_point_instancer(
                                self.stage,
                                grass_inst_path,
                                grass_proto_paths,
                                P_grass.astype(np.float32, copy=False),
                                scale_jitter=cfg.grass_jitter_range,
                                random_yaw=cfg.grass_random_yaw,
                                proto_indices=proto_idx,
                            )
                            warn(f"[Forest] spawned {len(P_grass)}/{target_grass} grass instances at {grass_inst_path}")
                        else:
                            warn("[Forest] grass skipped: no valid points after filtering")

                # Shrub placement
                if cfg.shrubs_models and cfg.shrubs_density_per_m2 > 0:
                    target_shrubs = int(cfg.shrubs_density_per_m2 * area_m2)
                    target_shrubs = min(int(cfg.shrubs_max_instances), max(0, target_shrubs))

                    if target_shrubs <= 0:
                        warn("[Forest] shrubs skipped: target count is zero")
                    else:
                        warn(f"[Forest] shrubs models={len(cfg.shrubs_models)} density={cfg.shrubs_density_per_m2} "
                             f"target={target_shrubs} area={area_m2:.2f}m2")
                        P_shrub = sampler.sample(target_shrubs, oversample=cfg.oversample_factor)
                        keep_shrub = np.ones(len(P_shrub), dtype=bool)
                        if cfg.glades:
                            keep_shrub &= mask_glades(P_shrub, cfg.glades)
                            if cfg.glade_grass_ring_width_m > 0:
                                keep_shrub &= ~mask_glade_rings(P_shrub, cfg.glades, cfg.glade_grass_ring_width_m)
                        if cfg.ponds:
                            keep_shrub &= mask_glades(P_shrub, cfg.ponds)
                        keep_shrub &= mask_min_spacing_cell(P_shrub, cfg.shrubs_min_spacing_m)
                        P_shrub = P_shrub[keep_shrub]

                        if len(P_shrub) > target_shrubs:
                            sel = np.random.choice(len(P_shrub), size=target_shrubs, replace=False)
                            P_shrub = P_shrub[sel]

                        if len(P_shrub) > 0:
                            shrub_proto_root = f"{root}/{cfg.shrubs_prototype_root}"
                            shrub_inst_path = f"{root}/{cfg.shrubs_instancer_path}"
                            shrub_proto_paths = define_prototypes(self.stage, shrub_proto_root, cfg.shrubs_models)
                            proto_idx = _balanced_proto_indices(len(P_shrub), len(shrub_proto_paths))
                            if len(shrub_proto_paths) > 1:
                                uniq, counts = np.unique(proto_idx, return_counts=True)
                                warn(f"[Forest] shrubs proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")
                            write_point_instancer(
                                self.stage,
                                shrub_inst_path,
                                shrub_proto_paths,
                                P_shrub.astype(np.float32, copy=False),
                                scale_jitter=cfg.shrubs_jitter_range,
                                random_yaw=cfg.shrubs_random_yaw,
                                proto_indices=proto_idx,
                            )
                            warn(f"[Forest] spawned {len(P_shrub)}/{target_shrubs} shrubs at {shrub_inst_path}")
                        else:
                            warn("[Forest] shrubs skipped: no valid points after filtering")

                # Debris clusters
                if cfg.debris_models and cfg.debris_cluster_density_per_m2 > 0 and cfg.debris_cluster_radius_m > 0:
                    cluster_count = int(cfg.debris_cluster_density_per_m2 * area_m2)
                    cluster_count = min(int(cfg.debris_max_clusters), max(0, cluster_count))
                    if cluster_count <= 0:
                        warn("[Forest] debris skipped: cluster count is zero")
                    else:
                        cmin, cmax = cfg.debris_cluster_size_range
                        cmin = max(1, int(cmin))
                        cmax = max(cmin, int(cmax))
                        sizes = np.random.randint(cmin, cmax + 1, size=cluster_count)
                        target_debris = int(sizes.sum())
                        target_debris = min(int(cfg.debris_max_instances), max(0, target_debris))

                        if target_debris <= 0:
                            warn("[Forest] debris skipped: target count is zero")
                        else:
                            centers = sampler.sample(cluster_count, oversample=cfg.oversample_factor)
                            candidate = max(int(target_debris * 6), target_debris + 1)
                            cap = max(int(cfg.debris_max_instances) * 20, target_debris)
                            if candidate > cap:
                                warn(f"[Forest] debris sample capped: {candidate} -> {cap}")
                                candidate = cap

                            warn(f"[Forest] debris clusters={cluster_count} target={target_debris} sample={candidate}")
                            P_debris = sampler.sample(candidate, oversample=cfg.oversample_factor)
                            keep_debris = _mask_near_centers(P_debris, centers, cfg.debris_cluster_radius_m)
                            if cfg.glades:
                                keep_debris &= mask_glades(P_debris, cfg.glades)
                                if cfg.glade_grass_ring_width_m > 0:
                                    keep_debris &= ~mask_glade_rings(P_debris, cfg.glades, cfg.glade_grass_ring_width_m)
                            if cfg.ponds:
                                keep_debris &= mask_glades(P_debris, cfg.ponds)
                            keep_debris &= mask_min_spacing_cell(P_debris, cfg.debris_min_spacing_m)
                            P_debris = P_debris[keep_debris]

                            if len(P_debris) > target_debris:
                                sel = np.random.choice(len(P_debris), size=target_debris, replace=False)
                                P_debris = P_debris[sel]

                            if len(P_debris) > 0:
                                debris_proto_root = f"{root}/{cfg.debris_prototype_root}"
                                debris_inst_path = f"{root}/{cfg.debris_instancer_path}"
                                debris_proto_paths = define_prototypes(
                                    self.stage,
                                    debris_proto_root,
                                    cfg.debris_models,
                                    scale_multiplier=cfg.debris_scale_multiplier,
                                )
                                proto_idx = _balanced_proto_indices(len(P_debris), len(debris_proto_paths))
                                if len(debris_proto_paths) > 1:
                                    uniq, counts = np.unique(proto_idx, return_counts=True)
                                    warn(f"[Forest] debris proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")
                                write_point_instancer(
                                    self.stage,
                                    debris_inst_path,
                                    debris_proto_paths,
                                    P_debris.astype(np.float32, copy=False),
                                    scale_jitter=cfg.debris_jitter_range,
                                    random_yaw=cfg.debris_random_yaw,
                                    proto_indices=proto_idx,
                                )
                                warn(f"[Forest] spawned {len(P_debris)}/{target_debris} debris at {debris_inst_path}")
                            else:
                                warn("[Forest] debris skipped: no valid points after filtering")

                # Glade grass ring placement (local sampling around each glade)
                if cfg.glades and cfg.grass_models and cfg.glade_grass_ring_width_m > 0:
                    centroids_xy = ((A + B + C) * (1.0 / 3.0))[:, :2]
                    all_glade_points = []
                    total_target = 0

                    for g in cfg.glades:
                        r = float(g.radius_m)
                        w = float(cfg.glade_grass_ring_width_m)
                        ring_area_m2 = float(np.pi) * ((r + w) ** 2 - r ** 2)
                        target = int(cfg.glade_grass_density_per_m2 * ring_area_m2)
                        target = min(int(cfg.glade_grass_max_instances), max(0, target))
                        if ring_area_m2 <= 0 or target <= 0:
                            continue

                        total_target += target
                        P_glade = _sample_ring_points(
                            sampler,
                            centroids_xy,
                            A,
                            B,
                            C,
                            areas,
                            g,
                            cfg.glade_grass_ring_width_m,
                            target,
                            exclude_ponds=cfg.ponds if cfg.ponds else None,
                            min_spacing_m=cfg.glade_grass_min_spacing_m,
                            candidate_scale=4.0,
                            candidate_pad=50,
                            cap=20000,
                            attempts=3,
                            even_angle=False,
                        )
                        if P_glade is not None:
                            all_glade_points.append(P_glade)

                        if all_glade_points:
                            P_grass = np.concatenate(all_glade_points, axis=0)
                            keep_grass = mask_min_spacing_cell(P_grass, cfg.glade_grass_min_spacing_m)
                            P_grass = P_grass[keep_grass]
                        if total_target > 0 and len(P_grass) > total_target:
                            sel = np.random.choice(len(P_grass), size=total_target, replace=False)
                            P_grass = P_grass[sel]

                        if len(P_grass) > 0:
                            grass_proto_root = f"{root}/{cfg.glade_grass_prototype_root}"
                            grass_inst_path = f"{root}/{cfg.glade_grass_instancer_path}"
                            grass_proto_paths = define_prototypes(self.stage, grass_proto_root, cfg.grass_models)
                            proto_idx = _balanced_proto_indices(len(P_grass), len(grass_proto_paths))
                            if len(grass_proto_paths) > 1:
                                uniq, counts = np.unique(proto_idx, return_counts=True)
                                warn(f"[Forest] glade grass proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")
                            write_point_instancer(
                                self.stage,
                                grass_inst_path,
                                grass_proto_paths,
                                P_grass.astype(np.float32, copy=False),
                                scale_jitter=cfg.glade_grass_jitter_range,
                                random_yaw=cfg.glade_grass_random_yaw,
                                proto_indices=proto_idx,
                            )
                            warn(f"[Forest] spawned {len(P_grass)}/{total_target} glade grass instances at {grass_inst_path}")
                        else:
                            warn("[Forest] glade grass skipped: no points landed in ring mask")
                    else:
                        warn("[Forest] glade grass skipped: no glade points generated")

                # Pond ring placement (uses pond_grass_models or falls back to grass_models)
                if cfg.ponds:
                    pond_models = cfg.pond_grass_models if cfg.pond_grass_models else cfg.grass_models
                    if pond_models and cfg.pond_grass_ring_width_m > 0:
                        centroids_xy = ((A + B + C) * (1.0 / 3.0))[:, :2]
                        all_pond_points = []
                        total_target = 0

                        for p in cfg.ponds:
                            r = float(p.radius_m)
                            w = float(cfg.pond_grass_ring_width_m)

                            if cfg.pond_grass_ring_count > 0:
                                target = int(cfg.pond_grass_ring_count)
                            else:
                                ring_area_m2 = float(np.pi) * ((r + w) ** 2 - r ** 2)
                                target = int(cfg.pond_grass_density_per_m2 * ring_area_m2)

                            target = min(int(cfg.pond_grass_max_instances), max(0, target))
                            if target <= 0:
                                continue

                            total_target += target
                            P_pond = _sample_ring_points(
                                sampler,
                                centroids_xy,
                                A,
                                B,
                                C,
                                areas,
                                p,
                                cfg.pond_grass_ring_width_m,
                                target,
                                exclude_glades=cfg.glades if cfg.glades else None,
                                min_spacing_m=cfg.pond_grass_min_spacing_m,
                                candidate_scale=20.0,
                                candidate_pad=0,
                                cap=5000,
                                attempts=2,
                                even_angle=True,
                            )
                            if P_pond is not None:
                                all_pond_points.append(P_pond)

                        if all_pond_points:
                            P_grass = np.concatenate(all_pond_points, axis=0)
                            keep_grass = mask_min_spacing_cell(P_grass, cfg.pond_grass_min_spacing_m)
                            P_grass = P_grass[keep_grass]
                            if total_target > 0 and len(P_grass) > total_target:
                                sel = np.random.choice(len(P_grass), size=total_target, replace=False)
                                P_grass = P_grass[sel]

                            if len(P_grass) > 0:
                                grass_proto_root = f"{root}/{cfg.pond_grass_prototype_root}"
                                grass_inst_path = f"{root}/{cfg.pond_grass_instancer_path}"
                                grass_proto_paths = define_prototypes(self.stage, grass_proto_root, pond_models)
                                proto_idx = _balanced_proto_indices(len(P_grass), len(grass_proto_paths))
                                if len(grass_proto_paths) > 1:
                                    uniq, counts = np.unique(proto_idx, return_counts=True)
                                    warn(f"[Forest] pond grass proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")
                                write_point_instancer(
                                    self.stage,
                                    grass_inst_path,
                                    grass_proto_paths,
                                    P_grass.astype(np.float32, copy=False),
                                    scale_jitter=cfg.pond_grass_jitter_range,
                                    random_yaw=cfg.pond_grass_random_yaw,
                                    proto_indices=proto_idx,
                                )
                                warn(f"[Forest] pond grass spawned {len(P_grass)}/{total_target} instances at {grass_inst_path}")
                            else:
                                warn("[Forest] pond grass skipped: no points landed in ring mask")
                        else:
                            warn("[Forest] pond grass skipped: no pond points generated")

                # Glade material (mulch wet)
                if cfg.glades and cfg.glade_material_mdl_url and cfg.glade_material_sub_id:
                    mtl = create_mdl_material(
                        self.stage,
                        cfg.glade_material_path,
                        cfg.glade_material_mdl_url,
                        cfg.glade_material_sub_id,
                    )
                    if cfg.glade_use_discs:
                        centers = [g.center_xy_m for g in cfg.glades]
                        radii = [float(g.radius_m) for g in cfg.glades]
                        disc_count = _make_circle_discs(
                            self.stage,
                            f"{root}/GladeDiscs",
                            centers,
                            radii,
                            A,
                            B,
                            C,
                            height_m=cfg.glade_disc_height_m,
                            z_offset_m=cfg.disc_z_offset_m,
                            color=(0.55, 0.45, 0.25),
                            material=mtl,
                        )
                        warn(f"[Forest] glade discs created: {disc_count}")
                    else:
                        centers = [g.center_xy_m for g in cfg.glades]
                        radii = [float(g.radius_m) for g in cfg.glades]
                        patch_count = _make_projected_circle_patches(
                            self.stage,
                            f"{root}/GladePatches",
                            centers,
                            radii,
                            cfg.terrain_path,
                            A=A,
                            B=B,
                            C=C,
                            z_offset_m=cfg.disc_z_offset_m,
                            segments=64,
                            material=mtl,
                        )
                        warn(f"[Forest] glade patches created: {patch_count}")

                # Pond water material
                if cfg.ponds:
                    mtl = None
                    if cfg.pond_material_mdl_url and cfg.pond_material_sub_id:
                        mtl = create_mdl_material(
                            self.stage,
                            cfg.pond_material_path,
                            cfg.pond_material_mdl_url,
                            cfg.pond_material_sub_id,
                        )
                    else:
                        mtl = create_preview_color_material(
                            self.stage,
                            cfg.pond_material_path,
                            color=cfg.pond_material_color,
                            roughness=cfg.pond_material_roughness,
                            opacity=cfg.pond_material_opacity,
                            ior=cfg.pond_material_ior,
                        )
                    if mtl:
                        if cfg.pond_use_discs:
                            centers = [p.center_xy_m for p in cfg.ponds]
                            radii = [float(p.radius_m) for p in cfg.ponds]
                            disc_count = _make_circle_discs(
                                self.stage,
                                f"{root}/PondDiscs",
                                centers,
                                radii,
                                A,
                                B,
                                C,
                                height_m=cfg.pond_disc_height_m,
                                z_offset_m=cfg.disc_z_offset_m,
                                color=(0.1, 0.35, 0.6),
                                material=mtl,
                            )
                            warn(f"[Forest] pond discs created: {disc_count}")
                        else:
                            centers = [p.center_xy_m for p in cfg.ponds]
                            radii = [float(p.radius_m) for p in cfg.ponds]
                            patch_count = _make_projected_circle_patches(
                                self.stage,
                                f"{root}/PondPatches",
                                centers,
                                radii,
                                cfg.terrain_path,
                                A=A,
                                B=B,
                                C=C,
                                z_offset_m=cfg.disc_z_offset_m,
                                segments=64,
                                material=mtl,
                            )
                            warn(f"[Forest] pond patches created: {patch_count}")
    
    
    
    
    def exclusion_zones(): 
        pass
    
    
