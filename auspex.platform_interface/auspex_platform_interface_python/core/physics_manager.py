import omni.usd
from pxr import PhysxSchema, UsdPhysics

from ..utils.terminal_logger import info


class PhysicsManager:
    """Owns global physics settings for the stage."""

    def __init__(self, log=info):
        self._log = log

    def setup(self, hz: float = 30.0, scene_path: str = "/World/PhysicsScene", stage=None) -> None:
        """
        Global physics rate. This changes how often physics steps, so all physics callbacks run less often.
        hz=60 is typical default
        hz=30 halves physics workload
        hz=20/15 can be okay if you don't care about contact realism
        """

        if stage is None:
            stage = omni.usd.get_context().get_stage()
        if not stage:
            raise RuntimeError("No USD stage open")

        prim = stage.GetPrimAtPath(scene_path)
        if not prim.IsValid():
            scene = UsdPhysics.Scene.Define(stage, scene_path)
            scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
            scene.CreateGravityMagnitudeAttr().Set(9.81)
            prim = scene.GetPrim()
            self._log(f"Created PhysicsScene at {scene_path}")
        else:
            self._log(f"PhysicsScene already exists at {scene_path}")

        physx = PhysxSchema.PhysxSceneAPI.Apply(prim)
        physx.CreateTimeStepsPerSecondAttr().Set(float(hz))

        self._log(f"Physics steps/sec set to {hz}")
