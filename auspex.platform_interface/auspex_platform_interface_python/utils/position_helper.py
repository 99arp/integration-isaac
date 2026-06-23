import carb
import omni.physx
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from omni.physx.scripts import utils as physx_utils

from .terminal_logger import info, warn


def _stage_units_per_meter(stage) -> float:
    try:
        meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage) or 0.01)
    except Exception:
        meters_per_unit = 0.01
    return 1.0 / max(meters_per_unit, 1e-9)


def _is_under_path(root_path: str, hit_path: str, *, allow_descendants: bool = True) -> bool:
    root = str(root_path or '').rstrip('/')
    hit = str(hit_path or '').rstrip('/')
    if not root:
        return False
    if hit == root:
        return True
    return bool(allow_descendants and hit.startswith(root + '/'))


def _to_float3(vec) -> list[float]:
    return [float(vec[0]), float(vec[1]), float(vec[2])]


def _raycast_hit_path(hit) -> str:
    if hit is None:
        return ''
    for attr in ('rigid_body', 'collision'):
        value = getattr(hit, attr, '')
        if value:
            return str(value)
    return ''


def _terrain_hit_mode(stage, terrain_path: str) -> bool:
    prim = stage.GetPrimAtPath(terrain_path)
    if prim and prim.IsValid() and prim.IsA(UsdGeom.Mesh):
        return False
    return True


def snap_to_terrain(stage, terrain_path, pos_xyz, z_offset=0.0, height_margin=10.0):
    mn, mx = world_aabb(stage, terrain_path)
    if mn is None or mx is None:
        warn(f"[snap_to_terrain] invalid terrain AABB for {terrain_path}")
        return [pos_xyz[0], pos_xyz[1], pos_xyz[2]], (0.0, 0.0, 1.0)

    units_per_meter = _stage_units_per_meter(stage)
    z_offset_u = float(z_offset) * units_per_meter
    height_margin_u = float(height_margin) * units_per_meter

    # Cast from above the terrain AABB downward to find the top surface.
    max_z = float(mx[2])
    min_z = float(mn[2])
    origin = [float(pos_xyz[0]), float(pos_xyz[1]), max_z + height_margin_u]
    max_dist = max(1.0, (max_z - min_z) + 2.0 * height_margin_u)
    allow_descendants = _terrain_hit_mode(stage, terrain_path)
    p, n = snap_to_ground(
        origin,
        direction=Gf.Vec3f(0.0, 0.0, -1.0),
        max_dist=max_dist,
        target_path=terrain_path,
        target_allow_descendants=allow_descendants,
    )
    if p == origin:
        # Fallback: try upward from the requested position in case the terrain hit is below.
        origin2 = [float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])]
        p, n = snap_to_ground(
            origin2,
            direction=Gf.Vec3f(0.0, 0.0, 1.0),
            max_dist=5000.0 * units_per_meter,
            target_path=terrain_path,
            target_allow_descendants=allow_descendants,
        )
    p[2] = p[2] + z_offset_u
    return p, n


def snap_to_ground(pos, direction, max_dist=10000.0, target_path=None, target_allow_descendants=True):
    origin = carb.Float3(float(pos[0]), float(pos[1]), float(pos[2]))
    ray_dir = carb.Float3(float(direction[0]), float(direction[1]), float(direction[2]))
    sq = omni.physx.get_physx_scene_query_interface()

    if target_path:
        best_hit = {'distance': float('inf'), 'position': None, 'normal': None, 'path': ''}

        def _report(hit):
            hit_path = _raycast_hit_path(hit)
            if _is_under_path(target_path, hit_path, allow_descendants=target_allow_descendants):
                distance = float(getattr(hit, 'distance', float('inf')))
                if distance < best_hit['distance']:
                    best_hit['distance'] = distance
                    best_hit['position'] = _to_float3(hit.position)
                    best_hit['normal'] = _to_float3(hit.normal)
                    best_hit['path'] = hit_path
            return True

        try:
            sq.raycast_all(origin, ray_dir, float(max_dist), _report, True)
        except Exception as exc:
            warn(f"[snap_to_ground] terrain-only raycast failed for {target_path}: {exc}")
        if best_hit['position'] is not None:
            return best_hit['position'], best_hit['normal']

        closest = sq.raycast_closest(origin, ray_dir, float(max_dist), True)
        closest_path = ''
        if closest and closest.get('hit', False):
            closest_path = str(closest.get('rigidBody') or closest.get('collision') or '')
        warn(
            f"[snap_to_ground] MISS terrain={target_path} "
            f"origin=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}) "
            f"dir=({direction[0]:.1f},{direction[1]:.1f},{direction[2]:.1f}) "
            f"max_dist={max_dist} closest={closest_path or 'none'}"
        )
        return pos, (0.0, 0.0, 1.0)

    hit = sq.raycast_closest(origin, ray_dir, float(max_dist), True)

    if not hit or not hit.get('hit', False):
        warn(
            f"[snap_to_ground] MISS origin=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}) "
            f"dir=({direction[0]:.1f},{direction[1]:.1f},{direction[2]:.1f}) max_dist={max_dist}"
        )
        return pos, (0.0, 0.0, 1.0)

    return _to_float3(hit.get('position', pos)), _to_float3(hit.get('normal', (0.0, 0.0, 1.0)))



def ensure_terrain_collider(terrain_path='/World/Terrain', approximation='none'):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(terrain_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Terrain prim invalid: {terrain_path}")
    # Use PhysX utilities to apply the correct collision schemas for meshes.
    physx_utils.setStaticCollider(prim, approximationShape=approximation)

    meshes = []
    if prim.IsA(UsdGeom.Mesh):
        meshes = [prim]
    else:
        for p in Usd.PrimRange(prim):
            if p.IsA(UsdGeom.Mesh):
                meshes.append(p)
    if not meshes:
        raise RuntimeError(f"No mesh prims found under: {terrain_path}")

    for mesh_prim in meshes:
        mc = UsdPhysics.MeshCollisionAPI(mesh_prim)
        approx = mc.GetApproximationAttr().Get() if mc else None
        warn(f"[terrain] collider={mesh_prim.GetPath()} approx={approx}")



def world_aabb(stage, prim_path: str):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        warn(f"[AABB] invalid prim {prim_path}")
        return None, None
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    mn, mx = rng.GetMin(), rng.GetMax()
    info(f"[AABB] {prim_path} min={mn} max={mx}")
    return mn, mx
