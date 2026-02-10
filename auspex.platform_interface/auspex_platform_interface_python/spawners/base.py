import carb.settings
import omni.usd
from pxr import Sdf


class BaseSpawner:
    """Base interface for object spawners."""

    SETTINGS_PREFIX = "/exts/auspex.platform_interface/spawned_prims"

    async def spawn(self, ctx):
        raise NotImplementedError

    async def cleanup(self, ctx):
        return self.clear(ctx)

    def clear(self, ctx):
        return None

    # -- Hot-reload prim persistence via carb.settings --

    def _settings_key(self) -> str:
        return f"{self.SETTINGS_PREFIX}/{type(self).__name__}"

    def _save_spawned_paths(self, paths: list[str]):
        carb.settings.get_settings().set(self._settings_key(), paths)

    def _load_spawned_paths(self) -> list[str]:
        return carb.settings.get_settings().get(self._settings_key()) or []

    def _clear_spawned_paths(self):
        try:
            carb.settings.get_settings().destroy_item(self._settings_key())
        except Exception:
            pass

    def clear_stale_prims(self) -> int:
        """Remove prims persisted from a previous session (hot-reload fallback).

        This is called before the normal clear() so that prims orphaned by a
        hard restart or incomplete shutdown are still cleaned up.
        """
        paths = self._load_spawned_paths()
        if not paths:
            return 0

        stage = omni.usd.get_context().get_stage()
        if not stage:
            return 0

        removed = 0
        for p in paths:
            prim = stage.GetPrimAtPath(p)
            if prim and prim.IsValid():
                try:
                    stage.RemovePrim(Sdf.Path(p))
                    removed += 1
                except Exception:
                    pass

        self._clear_spawned_paths()
        return removed
