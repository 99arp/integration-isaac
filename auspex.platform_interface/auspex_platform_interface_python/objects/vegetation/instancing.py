from __future__ import annotations

from typing import List

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, Vt


def set_orientations(orient_attr, count: int, random_yaw: bool) -> None:
    if not random_yaw:
        # identity
        tname = orient_attr.GetTypeName()
        if tname == Sdf.ValueTypeNames.QuathArray:
            orient_attr.Set(Vt.QuathArray([Gf.Quath(1, 0, 0, 0)] * count))
        else:
            orient_attr.Set(Vt.QuatfArray([Gf.Quatf(1, 0, 0, 0)] * count))
        return

    thetas = np.random.uniform(0.0, 2.0 * np.pi, size=count)
    s = np.sin(0.5 * thetas)
    c = np.cos(0.5 * thetas)
    if orient_attr.GetTypeName() == Sdf.ValueTypeNames.QuathArray:
        orient_attr.Set(Vt.QuathArray([Gf.Quath(float(c[i]), 0, 0, float(s[i])) for i in range(count)]))
    else:
        orient_attr.Set(Vt.QuatfArray([Gf.Quatf(float(c[i]), 0, 0, float(s[i])) for i in range(count)]))


def write_point_instancer(
    stage: Usd.Stage,
    path: str,
    proto_paths: List[str],
    P: np.ndarray,
    scale_jitter=(0.85, 1.15),
    random_yaw: bool = False,
    proto_indices: np.ndarray | None = None,
) -> None:
    prim = stage.DefinePrim(path, "PointInstancer")
    pi = UsdGeom.PointInstancer(prim)

    pi.CreatePrototypesRel().SetTargets([Sdf.Path(p) for p in proto_paths])

    # scales
    n = len(P)
    j0, j1 = scale_jitter
    s = np.random.uniform(j0, j1, size=n).astype(np.float32)
    S = np.stack([s, s, s], axis=1)

    if proto_indices is not None:
        if len(proto_indices) != n:
            raise ValueError(f"proto_indices length {len(proto_indices)} != positions {n}")
        proto_idx = np.asarray(proto_indices, dtype=np.int32)
    else:
        proto_idx = np.random.randint(0, len(proto_paths), size=n, dtype=np.int32)
    ids = np.arange(n, dtype=np.int64)

    pi.GetPositionsAttr().Set(P)
    pi.GetScalesAttr().Set(S)
    pi.GetProtoIndicesAttr().Set(proto_idx)
    pi.GetIdsAttr().Set(ids)
    set_orientations(pi.GetOrientationsAttr(), n, random_yaw)


def find_broken_pointinstancers(stage: Usd.Stage, prefix: str = "/") -> list[str]:
    bad = []
    for prim in stage.Traverse():
        if not prim.GetPath().pathString.startswith(prefix):
            continue
        if prim.IsA(UsdGeom.PointInstancer):
            pi = UsdGeom.PointInstancer(prim)
            targets = pi.GetPrototypesRel().GetTargets() or []
            idx = pi.GetProtoIndicesAttr().Get() or []
            if len(idx) and len(targets) == 0:
                bad.append(prim.GetPath().pathString)
    return bad
