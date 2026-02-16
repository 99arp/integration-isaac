from __future__ import annotations

import omni.usd
from omni.kit.viewport.utility import get_active_viewport, frame_viewport_prims


def focus_viewport_on_prim(prim_path: str, perspective_camera_path: str | None = None) -> bool:
    """Frame a prim in the active viewport (same behavior as pressing F)."""
    try:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return False
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            return False

        viewport = get_active_viewport()
        if not viewport:
            return False

        # Keep the perspective viewport camera active before framing.
        if perspective_camera_path:
            persp_prim = stage.GetPrimAtPath(str(perspective_camera_path))
            if persp_prim and persp_prim.IsValid():
                try:
                    viewport.camera_path = str(perspective_camera_path)
                except Exception:
                    viewport.set_active_camera(str(perspective_camera_path))

        # Emulate "F on selected object" by selecting, then framing that prim.
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths([prim_path], True)
        frame_viewport_prims(viewport_api=viewport, prims=[prim_path])
        return True
    except Exception:
        return False
