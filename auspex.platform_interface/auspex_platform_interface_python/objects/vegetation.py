import json
from scipy.spatial.transform import Rotation
from ..utils.terminal_logger import warn
from .forest_config import ForestConfig
import omni.usd
import numpy as np

from .forest_utils import triangulate, world_points, mask_glades, mask_glade_rings, mask_min_spacing_cell, mesh_tris_world, define_prototypes, TerrainSampler 
from ..core.materials import create_mdl_material, apply_glade_material_subsets
from pxr import Sdf, UsdGeom, Usd, Vt, Gf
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
                keep&= mask_glades(P, cfg.glades)
                keep&= mask_min_spacing_cell(P, cfg.canopy_min_spacing_m)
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

                # Glade grass ring placement
                if cfg.glades and cfg.grass_models and cfg.glade_grass_ring_width_m > 0:
                    ring_area_m2 = 0.0
                    for g in cfg.glades:
                        r = float(g.radius_m)
                        w = float(cfg.glade_grass_ring_width_m)
                        ring_area_m2 += np.pi * ((r + w) ** 2 - r ** 2)

                    target_grass = int(cfg.glade_grass_density_per_m2 * ring_area_m2)
                    target_grass = min(int(cfg.glade_grass_max_instances), max(0, target_grass))

                    if ring_area_m2 <= 0 or target_grass <= 0:
                        warn("[Forest] glade grass skipped: zero ring area or target count")
                    else:
                        ring_frac = ring_area_m2 / max(area_m2, 1e-6)
                        sample_target = int(np.ceil(target_grass / max(ring_frac, 1e-6)))
                        sample_target = max(sample_target, target_grass)
                        sample_cap = max(int(cfg.glade_grass_max_instances) * 50, target_grass)
                        if sample_target > sample_cap:
                            warn(f"[Forest] glade grass sample capped: {sample_target} -> {sample_cap}")
                            sample_target = sample_cap

                        warn(f"[Forest] glade grass ring_area={ring_area_m2:.2f}m2 "
                             f"terrain_area={area_m2:.2f}m2 target={target_grass} sample={sample_target}")

                        P_grass = sampler.sample(sample_target, oversample=cfg.oversample_factor)
                        keep_grass = mask_glade_rings(P_grass, cfg.glades, cfg.glade_grass_ring_width_m)
                        keep_grass &= mask_min_spacing_cell(P_grass, cfg.glade_grass_min_spacing_m)
                        P_grass = P_grass[keep_grass]

                        if len(P_grass) > target_grass:
                            sel = np.random.choice(len(P_grass), size=target_grass, replace=False)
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
                            warn(f"[Forest] spawned {len(P_grass)}/{target_grass} glade grass instances at {grass_inst_path}")
                        else:
                            warn("[Forest] glade grass skipped: no points landed in ring mask")

                # Glade material (mulch wet)
                if cfg.glades and cfg.glade_material_mdl_url and cfg.glade_material_sub_id:
                    mtl = create_mdl_material(
                        self.stage,
                        cfg.glade_material_path,
                        cfg.glade_material_mdl_url,
                        cfg.glade_material_sub_id,
                    )
                    apply_glade_material_subsets(
                        self.stage,
                        cfg.terrain_path,
                        cfg.glades,
                        mtl,
                        subset_name="GladeMaterial",
                        log=warn,
                    )
    
    
    
    
    def exclusion_zones(): 
        pass
    
    
