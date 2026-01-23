from pxr import Gf
import omni.physx
import omni.usd
from pxr import UsdPhysics, UsdGeom, Usd, Gf
from .terminal_logger import warn
from omni.physx.scripts import utils as physx_utils




def snap_to_terrain(stage, terrain_path, pos_xyz, z_offset=0.0, height_margin=10.0):
    mn, mx = world_aabb(stage, terrain_path)
    if mn is None or mx is None:
        warn(f"[snap_to_terrain] invalid terrain AABB for {terrain_path}")
        return [pos_xyz[0], pos_xyz[1], pos_xyz[2]], (0.0, 0.0, 1.0)

    # Cast from above the terrain AABB downward to find the top surface.
    max_z = float(mx[2])
    min_z = float(mn[2])
    origin = [float(pos_xyz[0]), float(pos_xyz[1]), max_z + float(height_margin)]
    max_dist = max(1.0, (max_z - min_z) + 2.0 * float(height_margin))
    p, n = snap_to_ground(origin, direction=Gf.Vec3f(0.0, 0.0, -1.0), max_dist=max_dist)
    if p == origin:
        # Fallback: try upward from the requested position in case collider is below.
        origin2 = [float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])]
        p, n = snap_to_ground(origin2, direction=Gf.Vec3f(0.0, 0.0, 1.0), max_dist=5000)
    p[2]  = p[2]+ z_offset
    return p, n


def snap_to_ground(pos, direction, max_dist=10000.0):
    origin = Gf.Vec3f(pos[0], pos[1], pos[2])
    sq = omni.physx.get_physx_scene_query_interface()
    hit = sq.raycast_closest(origin, direction, float(max_dist))

    if not hit or not hit.get("hit", False):
        warn(f"[snap_to_ground] MISS origin=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}) "
             f"dir=({direction[0]:.1f},{direction[1]:.1f},{direction[2]:.1f}) max_dist={max_dist}")
        return pos, (0.0, 0.0, 1.0)

    return hit.get("position", pos), hit.get("normal", (0.0, 0.0, 1.0))

    

def ensure_terrain_collider(terrain_path="/World/Terrain", approximation="none"):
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
        return None
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    mn, mx = rng.GetMin(), rng.GetMax()
    warn(f"[AABB] {prim_path} min={mn} max={mx}")
    return mn, mx
