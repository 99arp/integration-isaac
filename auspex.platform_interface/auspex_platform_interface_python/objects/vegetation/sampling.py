from __future__ import annotations

import numpy as np

from .forest_utils import mask_glade_rings, mask_glades
from .terrain_sampler import TerrainSampler


def balanced_proto_indices(count: int, num_protos: int) -> np.ndarray:
    if num_protos <= 0 or count <= 0:
        return np.zeros(0, dtype=np.int32)
    if count <= num_protos:
        return np.arange(count, dtype=np.int32) % max(1, num_protos)
    base = np.repeat(np.arange(num_protos, dtype=np.int32), count // num_protos)
    rem = count - len(base)
    if rem > 0:
        extra = np.random.randint(0, num_protos, size=rem, dtype=np.int32)
        base = np.concatenate([base, extra])
    np.random.shuffle(base)
    return base.astype(np.int32, copy=False)


def mask_near_centers(P: np.ndarray, centers: np.ndarray, radius_m: float) -> np.ndarray:
    if len(P) == 0 or len(centers) == 0 or radius_m <= 0:
        return np.zeros(len(P), dtype=bool)
    r2 = float(radius_m) ** 2
    mask = np.zeros(len(P), dtype=bool)
    for c in centers:
        dx = P[:, 0] - float(c[0])
        dy = P[:, 1] - float(c[1])
        mask |= (dx * dx + dy * dy) <= r2
        if mask.all():
            break
    return mask


def sample_ring_points(
    sampler: TerrainSampler,
    centroids_xy: np.ndarray,
    A: np.ndarray,
    B: np.ndarray,
    C: np.ndarray,
    areas: np.ndarray,
    ring,
    ring_width_m: float,
    target: int,
    *,
    exclude_glades=None,
    exclude_ponds=None,
    min_spacing_m: float = 0.0,
    candidate_scale: float = 4.0,
    candidate_pad: int = 50,
    cap: int = 20000,
    attempts: int = 3,
    even_angle: bool = False,
):
    if target <= 0:
        return None

    cx, cy = float(ring.center_xy_m[0]), float(ring.center_xy_m[1])
    r = float(ring.radius_m)
    w = float(ring_width_m)
    margin = max(w, float(min_spacing_m), 1.0)
    r_sel = float(r + w + margin)

    d2 = (centroids_xy[:, 0] - cx) ** 2 + (centroids_xy[:, 1] - cy) ** 2
    tri_mask = d2 <= (r_sel * r_sel)
    if np.count_nonzero(tri_mask) >= 10:
        local_sampler = TerrainSampler(A[tri_mask], B[tri_mask], C[tri_mask], areas[tri_mask])
    else:
        local_sampler = sampler

    candidate = max(int(target * candidate_scale), target + int(candidate_pad), 200)
    attempts_done = 0
    ring_points = []

    while attempts_done < attempts and sum(len(x) for x in ring_points) < target:
        n = min(int(cap), int(candidate * (2 ** attempts_done)))
        P_try = local_sampler.sample(n, oversample=1.0)
        keep = mask_glade_rings(P_try, (ring,), ring_width_m)
        if exclude_glades:
            keep &= mask_glades(P_try, exclude_glades)
        if exclude_ponds:
            keep &= mask_glades(P_try, exclude_ponds)
        P_try = P_try[keep]
        if len(P_try) > 0:
            ring_points.append(P_try)
        attempts_done += 1

    if not ring_points:
        return None

    P_ring = np.concatenate(ring_points, axis=0)
    if len(P_ring) > target:
        if even_angle:
            angles = np.arctan2(P_ring[:, 1] - cy, P_ring[:, 0] - cx)
            order = np.argsort(angles)
            pick_idx = np.linspace(0, len(order) - 1, num=target, dtype=int)
            P_ring = P_ring[order[pick_idx]]
        else:
            sel = np.random.choice(len(P_ring), size=target, replace=False)
            P_ring = P_ring[sel]
    return P_ring
