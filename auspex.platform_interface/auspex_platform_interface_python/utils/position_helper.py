from pxr import Gf
import omni.physx
import omni.usd
from pxr import UsdPhysics, UsdGeom, Usd, Gf
from .terminal_logger import warn




def snap_to_terrain(stage, terrain_path, pos_xyz, z_offset=0.0):
    mn, mx = world_aabb(stage, terrain_path)
    if mn is None or mx is None:
        warn(f"[snap_to_terrain] invalid terrain AABB for {terrain_path}")
        return [pos_xyz[0], pos_xyz[1], pos_xyz[2]], (0.0, 0.0, 1.0)



    origin = [float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])]
    p, n = snap_to_ground(origin, direction=Gf.Vec3f(0.0, 0.0, 1.0), max_dist=5000)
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

    

def ensure_terrain_collider(terrain_path="/World/Terrain", approximation="meshSimplification"):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(terrain_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Terrain prim invalid: {terrain_path}")

    # Enable collision
    col = UsdPhysics.CollisionAPI.Apply(prim)
    col.CreateCollisionEnabledAttr(True)  # physics:collisionEnabled :contentReference[oaicite:1]{index=1}

    # Tell PhysX how to build a collider for the mesh
    mc = UsdPhysics.MeshCollisionAPI.Apply(prim)
    mc.CreateApproximationAttr().Set(approximation)  # "none", "meshSimplification", ... :contentReference[oaicite:2]{index=2}

    warn(f"[terrain] collisionEnabled={col.GetCollisionEnabledAttr().Get()} approx={mc.GetApproximationAttr().Get()}")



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