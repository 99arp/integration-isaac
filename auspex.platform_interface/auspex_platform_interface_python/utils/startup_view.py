from __future__ import annotations

from typing import Any, Callable

import omni.usd

from .viewport_helper import focus_viewport_on_prim


def focus_startup_view_on_target(
    spawned_drones,
    startup_view_cfg: dict[str, Any] | None,
    warn_fn: Callable[[str], None],
    info_fn: Callable[[str], None],
) -> None:
    cfg = startup_view_cfg or {}
    if not bool(cfg.get("focus_on_play", cfg.get("focus_on_drone_on_play", True))):
        return

    target_prim = _resolve_focus_target_prim(cfg, spawned_drones, warn_fn)
    if not target_prim:
        return

    perspective_path = str(cfg.get("perspective_camera_path", "/OmniverseKit_Persp"))
    if focus_viewport_on_prim(target_prim, perspective_camera_path=perspective_path):
        info_fn(f"[Spawner] Viewport framed on prim {target_prim}")
    else:
        warn_fn(f"[Spawner] Failed to frame viewport on prim {target_prim}")


def _resolve_focus_target_prim(
    cfg: dict[str, Any],
    spawned_drones,
    warn_fn: Callable[[str], None],
) -> str | None:
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return None

    target_prim_path = cfg.get("target_prim_path")
    if target_prim_path:
        path = str(target_prim_path)
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            return path
        warn_fn(f"[Spawner] startup_view.target_prim_path='{path}' was not found")

    target_name = cfg.get("target_name")
    legacy_drone_name = cfg.get("drone_name")
    if not target_name and legacy_drone_name:
        target_name = legacy_drone_name
        warn_fn("[Spawner] startup_view.drone_name is deprecated; use startup_view.target_name")

    if target_name:
        name = str(target_name)
        if name.startswith("/"):
            prim = stage.GetPrimAtPath(name)
            if prim and prim.IsValid():
                return name
            warn_fn(f"[Spawner] startup_view.target_name='{name}' (as prim path) was not found")
            return None

        for base in ("/World/Drones", "/World/People", "/World/Carters", "/World"):
            path = f"{base}/{name}"
            prim = stage.GetPrimAtPath(path)
            if prim and prim.IsValid():
                return path

        warn_fn(f"[Spawner] startup_view.target_name='{name}' was not found in /World")
        return None

    return _get_first_spawned_drone_prim(spawned_drones)


def _get_first_spawned_drone_prim(spawned_drones) -> str | None:
    drones = spawned_drones or []
    if not drones:
        return None
    return getattr(drones[0], "_drone_prim", None)
