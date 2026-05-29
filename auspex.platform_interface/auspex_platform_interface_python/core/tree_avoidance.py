"""Geometric tree avoidance: detour a straight path around known trunk discs.

Trees are vertical cylinders whose XY centers and radii we already know, so a
path planner is unnecessary. Given a straight leg ``start -> goal`` this skirts
any trunk the segment passes too close to by inserting a waypoint just outside
the trunk on the side the path already leans, then re-checks the new sub-legs.

A single shared :class:`TreeField` is registered at spawn time; the people and
carter controllers route each patrol/goto leg against it.
"""

from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from typing import Optional, Sequence

import numpy as np


def route_around(
    start: Sequence[float],
    goal: Sequence[float],
    centers: np.ndarray,
    radii: np.ndarray,
    *,
    clearance: float = 0.5,
    margin: float = 0.1,
    max_waypoints: int = 24,
) -> list[list[float]]:
    """Waypoints from ``start`` (exclusive) to ``goal`` (inclusive) skirting trunks.

    ``centers`` is an (N, 2) array of trunk XY centers, ``radii`` an (N,) array of
    trunk radii. ``clearance`` is added to every radius (agent half-width + buffer)
    and ``margin`` is extra slack so the detour clears the disc. Z is taken from
    ``goal``. With no obstacles the result is just ``[goal]``.
    """
    gz = float(goal[2]) if len(goal) > 2 else (float(start[2]) if len(start) > 2 else 0.0)
    a = np.array([float(start[0]), float(start[1])], dtype=float)
    goal2 = np.array([float(goal[0]), float(goal[1])], dtype=float)

    if centers is None or len(centers) == 0:
        return [[float(goal2[0]), float(goal2[1]), gz]]
    centers = np.asarray(centers, dtype=float).reshape(-1, 2)
    eff = np.asarray(radii, dtype=float).reshape(-1) + float(clearance)

    # Best effort: a goal that sits inside a trunk's clearance disc is unreachable,
    # so aim for the nearest point just outside instead of stalling against the trunk.
    goal2 = _nearest_free_point(goal2, a, centers, eff, float(margin))

    result: list[list[float]] = []
    targets = [goal2]  # stack of sub-targets; the top is the immediate one
    guard = 0
    while targets and guard < max_waypoints:
        guard += 1
        b = targets[-1]
        blocker = _first_blocking(a, b, centers, eff)
        if blocker is None:
            result.append([float(b[0]), float(b[1]), gz])
            a = b
            targets.pop()
        else:
            center, r = blocker
            targets.append(_detour_point(a, b, center, r, margin))

    if guard >= max_waypoints:
        # Could not fully resolve (dense thicket); fall back to the straight goal.
        result = [[float(goal2[0]), float(goal2[1]), gz]]
    return result


def _nearest_free_point(
    p: np.ndarray,
    a: np.ndarray,
    centers: np.ndarray,
    eff: np.ndarray,
    margin: float,
    max_iter: int = 8,
) -> np.ndarray:
    """Push ``p`` just outside any trunk disc it lies inside, toward open space.

    Iterates because the boundary of one trunk can fall inside an overlapping
    neighbour; each step escapes the disc ``p`` penetrates deepest. Returns the
    nearest reachable point so an unreachable goal becomes a best-effort target.
    """
    p = np.asarray(p, dtype=float).copy()
    for _ in range(max_iter):
        dist = np.linalg.norm(centers - p, axis=1)
        inside = dist < eff
        if not inside.any():
            return p
        idx = np.flatnonzero(inside)
        k = int(idx[np.argmin((dist - eff)[idx])])  # deepest penetration first
        c = centers[k]
        v = p - c
        n = float(np.linalg.norm(v))
        if n < 1e-9:
            # p is at the trunk center: step out toward the approach side.
            v = a - c
            n = float(np.linalg.norm(v))
            if n < 1e-9:
                v = np.array([1.0, 0.0])
                n = 1.0
        p = c + (v / n) * (float(eff[k]) + margin)
    return p


def _first_blocking(a: np.ndarray, b: np.ndarray, centers: np.ndarray, eff: np.ndarray):
    """The blocking trunk nearest ``a`` along segment a->b, or None."""
    d = b - a
    dd = float(d @ d)
    if dd < 1e-12:
        return None
    t = np.clip(((centers - a) @ d) / dd, 0.0, 1.0)
    proj = a + t[:, None] * d
    dist = np.linalg.norm(centers - proj, axis=1)
    blocked = dist < eff
    if not blocked.any():
        return None
    idx = np.flatnonzero(blocked)
    nearest = idx[np.argmin(t[idx])]
    return centers[nearest], float(eff[nearest])


def _detour_point(a: np.ndarray, b: np.ndarray, c: np.ndarray, r: float, margin: float) -> np.ndarray:
    """A waypoint that clears trunk ``c`` (radius ``r``) for the leg a->b.

    Placed at ``c + (closest_point - c) * (r + margin)``, i.e. just past the trunk
    on the opposite side of the line from ``c`` so both a->w and w->b clear it.
    """
    d = b - a
    dd = float(d @ d)
    t = np.clip(float((c - a) @ d) / dd, 0.0, 1.0) if dd > 1e-12 else 0.0
    p = a + t * d
    to_line = p - c
    n = float(np.linalg.norm(to_line))
    if n < 1e-9:
        # Path aims through the center: step off perpendicular to the segment.
        perp = np.array([-d[1], d[0]], dtype=float)
        pn = float(np.linalg.norm(perp))
        side = perp / pn if pn > 1e-9 else np.array([1.0, 0.0])
    else:
        side = to_line / n
    return c + side * (r + margin)


class TreeField:
    """Immutable set of trunk XY centers + radii shared by all ground agents."""

    def __init__(self, centers_xy: np.ndarray, radii: np.ndarray) -> None:
        self.centers = np.asarray(centers_xy, dtype=float).reshape(-1, 2)
        self.radii = np.asarray(radii, dtype=float).reshape(-1)

    @property
    def count(self) -> int:
        return int(len(self.radii))

    def route(
        self,
        start: Sequence[float],
        goal: Sequence[float],
        *,
        clearance: float = 0.5,
        margin: float = 0.1,
    ) -> list[list[float]]:
        return route_around(
            start, goal, self.centers, self.radii, clearance=clearance, margin=margin
        )


def build_tree_field_from_instancer(
    stage,
    instancer_path: str,
    *,
    trunk_radius_m: float = 0.45,
) -> Optional[TreeField]:
    """Build a :class:`TreeField` from a tree PointInstancer's world positions.

    Per-instance XY scale (if authored) scales the trunk radius. Returns None when
    the instancer is missing or empty.
    """
    from pxr import Gf, Usd, UsdGeom

    prim = stage.GetPrimAtPath(instancer_path)
    if not prim or not prim.IsValid() or prim.GetTypeName() != "PointInstancer":
        return None

    instancer = UsdGeom.PointInstancer(prim)
    positions = instancer.GetPositionsAttr().Get() or []
    if len(positions) == 0:
        return None

    xform = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    centers = np.array(
        [
            [float(w[0]), float(w[1])]
            for p in positions
            for w in (xform.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2]))),)
        ],
        dtype=float,
    )

    scales = instancer.GetScalesAttr().Get()
    if scales and len(scales) == len(positions):
        radii = np.array(
            [trunk_radius_m * 0.5 * (abs(float(s[0])) + abs(float(s[1]))) for s in scales],
            dtype=float,
        )
    else:
        radii = np.full(len(centers), float(trunk_radius_m), dtype=float)

    return TreeField(centers, radii)


def tree_field_dump_path() -> Path:
    """Path the drone control adapter reads trunk obstacles from.

    Must agree with ``generate_isaacsim_mission_config.py`` on the tactical-map
    side: the env override wins, otherwise it is ``<package>/config/runtime_tree_field.json``.
    """
    override = os.environ.get("TACTICAL_MAP_TREE_FIELD_PATH")
    if override:
        return Path(override).expanduser()
    # this file is <package>/core/tree_avoidance.py
    return Path(__file__).resolve().parent.parent / "config" / "runtime_tree_field.json"


def dump_tree_field(
    field: TreeField,
    path: Path,
    *,
    canopy_top_m: float,
    clearance_m: float,
    margin_m: float,
) -> None:
    """Serialize ``field`` so the PX4 control adapter can skirt the same trunks.

    The drone routes in stage-local meters (same frame as these centers) and adds
    ``clearance_m`` to each radius itself, so raw trunk radii are written here.
    ``canopy_top_m`` lets the adapter skip avoidance when flying above the trees.
    Written atomically so a reader never sees a half-written file.
    """
    payload = {
        "frame": "isaacsim_local_terrain",
        "centers": [[float(c[0]), float(c[1])] for c in field.centers],
        "radii": [float(r) for r in field.radii],
        "canopyTopM": float(canopy_top_m),
        "clearanceM": float(clearance_m),
        "marginM": float(margin_m),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as handle:
            json.dump(payload, handle)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


_TREE_FIELD: Optional[TreeField] = None


def set_tree_field(field: Optional[TreeField]) -> None:
    global _TREE_FIELD
    _TREE_FIELD = field


def clear_tree_field() -> None:
    set_tree_field(None)


def tree_field() -> Optional[TreeField]:
    return _TREE_FIELD
