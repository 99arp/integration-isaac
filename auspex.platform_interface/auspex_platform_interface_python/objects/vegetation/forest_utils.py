import numpy as np
from pxr import PhysxSchema, UsdGeom, Usd, UsdPhysics, Gf, Sdf
from typing import Tuple, List
from .forest_config import Glade, Pond
from ...utils.terminal_logger import warn

def triangulate(counts, indices) -> np.ndarray:
    tris = []
    cursor = 0
    for n in counts:
        if n >= 3:
            face = indices[cursor:cursor+n]
            for i in range(1, n-1):
                tris.append([face[0], face[i], face[i+1]])
        cursor += n
    return np.asarray(tris, dtype=np.int64)






def world_points(mesh_prim: Usd.Prim, timecode=Usd.TimeCode.Default()) -> np.ndarray:
    mesh = UsdGeom.Mesh(mesh_prim)
    pts = np.asarray(mesh.GetPointsAttr().Get(timecode), dtype=np.float64)
    M = UsdGeom.XformCache(timecode).GetLocalToWorldTransform(mesh_prim)
    out = np.empty((len(pts), 3), dtype=np.float64)
    for i, p in enumerate(pts):
        w = M.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
        out[i] = (w[0], w[1], w[2])
    return out



def stage_mpu(stage: Usd.Stage, default=1.0) -> float:
    try:
        m = float(UsdGeom.GetStageMetersPerUnit(stage))
        return m if m > 0 else float(default)
    except Exception:
        return float(default)

def asset_mpu(asset_path, fallback=0.01):
    try:
        a_stage = Usd.Stage.Open(asset_path)
        if a_stage:
            m = float(UsdGeom.GetStageMetersPerUnit(a_stage))
            if m > 0.0:
                return m
    except Exception as e:
        warn(f"[Forest] note: couldn't read metersPerUnit from {asset_path}: {e}")
    return float(fallback)  

def asset_height_m(asset_url: str, asset_mpu_val: float) -> float | None:
    # Optional: if you want to normalize to a target height range
    try:
        st = Usd.Stage.Open(asset_url)
        if not st:
            return None
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        box = cache.ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedBox()
        h_units = float(box.GetSize()[2])
        if not np.isfinite(h_units) or h_units <= 0:
            return None
        return h_units * float(asset_mpu_val)
    except Exception:
        return None

def compute_proto_scale(stage_mpu_val: float, asset_url: str,
                        height_range_m: tuple[float, float] | None = None) -> float:
    a_mpu = asset_mpu(asset_url)
    units_scale = a_mpu / max(stage_mpu_val, 1e-9)  # authoring -> stage

    if height_range_m is None:
        return float(units_scale)

    h_m = asset_height_m(asset_url, a_mpu)
    if not h_m:
        return float(units_scale)

    h_lo, h_hi = float(height_range_m[0]), float(height_range_m[1])
    h_target = 0.5 * (h_lo + h_hi)
    # corr = h_target / max(h_m, 1e-6)
    corr = float(np.clip(corr, 0.2, 5.0))
    return float(units_scale * corr)


def _remove_collision_apis(prim: Usd.Prim) -> int:
    removed = 0
    for api in (
        UsdPhysics.RigidBodyAPI,
        PhysxSchema.PhysxRigidBodyAPI,
        UsdPhysics.CollisionAPI,
        PhysxSchema.PhysxCollisionAPI,
    ):
        try:
            if prim.HasAPI(api):
                prim.RemoveAPI(api)
                removed += 1
        except Exception:
            pass
    if prim.IsA(UsdGeom.Mesh):
        for api in (
            UsdPhysics.MeshCollisionAPI,
            PhysxSchema.PhysxConvexHullCollisionAPI,
            PhysxSchema.PhysxConvexDecompositionCollisionAPI,
            PhysxSchema.PhysxTriangleMeshSimplificationCollisionAPI,
            PhysxSchema.PhysxTriangleMeshCollisionAPI,
        ):
            try:
                if prim.HasAPI(api):
                    prim.RemoveAPI(api)
                    removed += 1
            except Exception:
                pass
    return removed


def remove_collision_recursive(root_prim: Usd.Prim) -> int:
    """Disable authored physics collision on a composed asset subtree.

    Referenced vegetation assets often bring collision schemas in through their
    payloads. Author a local disabled-collision opinion on every prim so nested
    collision meshes cannot survive through composition or later loading.
    """
    changed = 0
    for prim in Usd.PrimRange(root_prim):
        changed += _remove_collision_apis(prim)
        try:
            prim.CreateAttribute("physics:collisionEnabled", Sdf.ValueTypeNames.Bool, custom=False).Set(False)
            changed += 1
        except Exception:
            pass
    return changed


def remove_instancer_collision(stage: Usd.Stage, instancer_path: str, proto_paths: List[str]) -> int:
    """Remove physics APIs from a PointInstancer and all of its prototypes."""
    changed = 0
    for path in [instancer_path] + list(proto_paths or []):
        if not path:
            continue
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            changed += remove_collision_recursive(prim)
    warn(f"[Forest] disabled collision on instancer/prototypes: {instancer_path} changed={changed}")
    return changed


def define_prototypes(stage: Usd.Stage, root_path: str, assets: Tuple[str, ...],
                      stage_mpu_val: float | None = None,
                      scale_multiplier: float = 1.0,
                      collision_enabled: bool = True) -> List[str]:
    root_prim = stage.OverridePrim(Sdf.Path(root_path))
    root_prim.SetTypeName("Scope")
    proto_paths = []
    if stage_mpu_val is None:
        stage_mpu_val = stage_mpu(stage)
    for i, asset in enumerate(assets):
        p = f"{root_path}/Proto_{i}"
        existing = stage.GetPrimAtPath(p)
        if existing and existing.IsValid():
            stage.RemovePrim(Sdf.Path(p))
        prim = stage.DefinePrim(p, "Xform")

        prim.GetPayloads().AddPayload(asset)   # <-- key change
        prim.Load()                            # <-- ensure it loads now
        s = compute_proto_scale(stage_mpu_val, asset, height_range_m=None) * float(scale_multiplier)
        xformable = UsdGeom.Xformable(prim)
        scale_op = None
        for op in xformable.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeScale:
                scale_op = op
                break
        if scale_op is None:
            scale_op = xformable.AddScaleOp(UsdGeom.XformOp.PrecisionFloat)
        if scale_op.GetPrecision() == UsdGeom.XformOp.PrecisionDouble:
            scale_op.Set(Gf.Vec3d(s, s, s))
        else:
            scale_op.Set(Gf.Vec3f(s, s, s))
        proto_paths.append(p)

    stage.Load(Sdf.Path(root_path))            # belt + suspenders
    if not collision_enabled:
        disabled_count = 0
        for p in proto_paths:
            prim = stage.GetPrimAtPath(p)
            if prim and prim.IsValid():
                disabled_count += remove_collision_recursive(prim)
        warn(f"[Forest] disabled collision on {disabled_count} prototype prims under {root_path}")
    return proto_paths



def mesh_tris_world(mesh_prim: Usd.Prim):
    """
    
 Convert a mesh into triangle list in world coordinates and return per triangle data
    """
    mesh = UsdGeom.Mesh(mesh_prim)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    tris = triangulate(counts, indices)
    P = world_points(mesh_prim)
    if len(tris) == 0:
        raise RuntimeError(f"Mesh {mesh_prim.GetPath()} has no triangles")

    A = P[tris[:, 0]]
    B = P[tris[:, 1]]
    C = P[tris[:, 2]]

    normals = np.cross(B - A, C - A)
    areas = 0.5 * np.linalg.norm(normals, axis=1)
    nn = np.linalg.norm(normals, axis=1, keepdims=True)
    nn[nn == 0.0] = 1.0
    normals = normals / nn
    return A, B, C, normals, areas, P


def mask_glades(P: np.ndarray, glades: Tuple[Glade | Pond, ...]) -> np.ndarray:
    if not glades:
        return np.ones(len(P), dtype=bool)
    keep = np.ones(len(P), dtype=bool)
    xy = P[:, :2].astype(np.float64)
    for g in glades:
        cx, cy = g.center_xy_m
        r2 = float(g.radius_m) ** 2
        d2 = (xy[:, 0] - cx) ** 2 + (xy[:, 1] - cy) ** 2
        keep &= (d2 > r2)
    return keep

def mask_glade_rings(P: np.ndarray, glades: Tuple[Glade | Pond, ...],
                     ring_width_m: float, inner_offset_m: float = 0.0) -> np.ndarray:
    if not glades or ring_width_m <= 0:
        return np.zeros(len(P), dtype=bool)
    keep = np.zeros(len(P), dtype=bool)
    xy = P[:, :2].astype(np.float64)
    for g in glades:
        r_in = max(0.0, float(g.radius_m) + float(inner_offset_m))
        r_out = r_in + float(ring_width_m)
        r_in2 = r_in ** 2
        r_out2 = r_out ** 2
        d2 = (xy[:, 0] - g.center_xy_m[0]) ** 2 + (xy[:, 1] - g.center_xy_m[1]) ** 2
        keep |= (d2 >= r_in2) & (d2 <= r_out2)
    return keep

def mask_min_spacing_cell(P: np.ndarray, cell_size: float) -> np.ndarray:
    """Cheap 'one per cell' spacing. Not true Poisson disk, but fast and decent."""
    if cell_size <= 0:
        return np.ones(len(P), dtype=bool)
    ix = np.floor(P[:, 0] / cell_size).astype(np.int32)
    iy = np.floor(P[:, 1] / cell_size).astype(np.int32)
    keys = (ix.astype(np.int64) << 32) ^ (iy.astype(np.int64) & 0xffffffff)
    _, keep_idx = np.unique(keys, return_index=True)
    keep = np.zeros(len(P), dtype=bool)
    keep[keep_idx] = True
    return keep
