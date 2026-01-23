from ..utils.ground_plane import create_default_ground_plane
from ..utils.terminal_logger import warn


class GroundPlaneManager:
    """Creates and configures the default ground plane."""

    def __init__(self, config_loader=None, log=warn):
        self._config_loader = config_loader
        self._log = log

    def create(self, prim_path: str = "/World/GroundPlane"):
        try:
            return create_default_ground_plane(
                prim_path=prim_path,
                config_loader=self._config_loader,
            )
        except Exception as e:
            self._log(f"Failed to create ground plane: {e}")
            return None
