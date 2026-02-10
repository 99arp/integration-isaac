import omni.usd
from isaacsim.core.utils.stage import create_new_stage
from pxr import Sdf


class StageManager:
    """Owns the USD stage lifecycle for the app."""

    def __init__(self):
        self._stage = None

    def new_stage(self):
        create_new_stage()
        self._stage = omni.usd.get_context().get_stage()
        return self._stage

    def open_stage(self, path: str):
        omni.usd.get_context().open_stage(path)
        self._stage = omni.usd.get_context().get_stage()
        return self._stage

    def get_stage(self):
        if self._stage is None:
            self._stage = omni.usd.get_context().get_stage()
        return self._stage

    def remove_prim_if_exists(self, path: str) -> None:
        stage = self.get_stage()
        if not stage:
            return
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            stage.RemovePrim(Sdf.Path(path))

    def cleanup(self) -> None:
        self._stage = None
        create_new_stage()
