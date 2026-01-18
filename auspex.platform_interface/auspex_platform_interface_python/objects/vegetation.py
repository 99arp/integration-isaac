import json
from scipy.spatial.transform import Rotation
from ..utils.terminal_logger import warn
from .forest_config import ForestConfig
import omni.usd
import numpy as np

from .forest_utils import triangulate, world_points, mask_glades,mask_min_spacing_cell,mesh_tris_world, define_prototypes,TerrainSampler 
from pxr import Sdf, UsdGeom, Usd, Vt, Gf
from typing import List, Tuple

import carb 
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
                          scale_jitter=(0.85, 1.15), random_yaw=False):
    prim = stage.DefinePrim(path, "PointInstancer")
    pi = UsdGeom.PointInstancer(prim)

    pi.CreatePrototypesRel().SetTargets([Sdf.Path(p) for p in proto_paths])

    # scales
    n = len(P)
    j0, j1 = scale_jitter
    s = np.random.uniform(j0, j1, size=n).astype(np.float32)
    S = np.stack([s, s, s], axis=1)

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
                    return
                elif len(P) > target:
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

                carb.log_error(f"[Forest] spawned {len(P)}/{target} instances at {inst_path}")

                broken = find_broken_pointinstancers(self.stage, prefix=root)
                if broken:
                    carb.log_error(f"Broken PointInstancers found: {broken}")

    
    
    
    
    def exclusion_zones(): 
        pass
    
    


            
            
             
    
    
    