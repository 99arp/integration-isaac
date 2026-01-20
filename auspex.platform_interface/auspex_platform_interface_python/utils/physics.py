
from typing import Optional

import carb
import omni.usd
from pxr import UsdPhysics, PhysxSchema
from .terminal_logger import warn

def _find_physics_scene(stage, preferred_path: str = "/World/PhysicsScene"):
    prim = stage.GetPrimAtPath(preferred_path)
    if prim and prim.IsValid() and prim.IsA(UsdPhysics.Scene):
        return prim

    for p in stage.Traverse():
        if p.IsA(UsdPhysics.Scene):
            warn(f"[physics] Using discovered physics scene: {p.GetPath()}")
            return p

    return None


def setup_physics(hz: float = 60.0, scene_path: str = "/World/PhysicsScene"):
    """
    Global physics rate. This changes how often physics steps, so *all* physics callbacks run less often.
    hz=60 is typical default
    hz=30 halves physics workload
    hz=20/15 can be okay if you don't care about contact realism
    """

    stage = omni.usd.get_context().get_stage()

    # Correct existence check
    prim = stage.GetPrimAtPath(scene_path)
    if not prim.IsValid():
        scene = UsdPhysics.Scene.Define(stage, scene_path)
        scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(9.81)
        prim = scene.GetPrim()
        carb.log_info(f"Created PhysicsScene at {scene_path}")
    else:
        carb.log_info(f"PhysicsScene already exists at {scene_path}")

    # PhysX settings live on PhysxSceneAPI
    physx = PhysxSchema.PhysxSceneAPI.Apply(prim)

    # This is the knob you want: fewer steps/sec => physics callback runs less often
    physx.CreateTimeStepsPerSecondAttr().Set(float(hz))

    carb.log_info(f"Physics steps/sec set to {hz}")