# First version (v0): river debug curves. TODO: revisit and update once river data pipeline stabilizes.

import numpy as np
from pxr import Gf, Sdf, UsdGeom, Vt


def _sample_dem_bilinear(z_grid, x_m, y_m, cell_x, cell_y):
    if z_grid is None:
        return None
    H, W = z_grid.shape
    if H == 0 or W == 0:
        return None
    col_f = float(x_m) / float(cell_x)
    row_f = float(H - 1) - (float(y_m) / float(cell_y))
    if col_f < 0.0 or row_f < 0.0 or col_f > (W - 1) or row_f > (H - 1):
        return None
    c0 = int(np.floor(col_f))
    r0 = int(np.floor(row_f))
    c1 = min(c0 + 1, W - 1)
    r1 = min(r0 + 1, H - 1)
    fx = col_f - c0
    fy = row_f - r0
    z00 = float(z_grid[r0, c0])
    z10 = float(z_grid[r0, c1])
    z01 = float(z_grid[r1, c0])
    z11 = float(z_grid[r1, c1])
    z0 = z00 * (1.0 - fx) + z10 * fx
    z1 = z01 * (1.0 - fx) + z11 * fx
    z = z0 * (1.0 - fy) + z1 * fy
    if not np.isfinite(z):
        z = float(z00)
    return z


def add_river_curves(
    stage,
    rivers_utm_gdf,
    *,
    root_path="/World/River",
    min_x=0.0,
    min_y=0.0,
    cell_x=1.0,
    cell_y=1.0,
    z_grid=None,
    units_per_meter=1.0,
    width_m=5.0,
    color=(0.1, 0.3, 0.8),
    z_offset_m=0.05,
    source_geojson=None,
):
    if stage is None or rivers_utm_gdf is None or rivers_utm_gdf.empty:
        return 0

    root_prim = stage.GetPrimAtPath(root_path)
    if root_prim and root_prim.IsValid():
        stage.RemovePrim(Sdf.Path(root_path))

    root_prim = stage.DefinePrim(root_path, "Xform")
    if source_geojson:
        try:
            root_prim.SetCustomDataByKey("source_geojson", str(source_geojson))
        except Exception:
            pass

    curve_count = 0
    width_su = float(width_m) * float(units_per_meter)
    color_vec = Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))

    for geom in rivers_utm_gdf.geometry:
        if geom is None:
            continue
        if geom.geom_type == "LineString":
            lines = [geom]
        elif geom.geom_type == "MultiLineString":
            lines = list(geom.geoms)
        else:
            continue

        for line in lines:
            coords = np.asarray(line.coords, dtype=np.float64)
            if coords.shape[0] < 2:
                continue
            xs = coords[:, 0] - float(min_x)
            ys = coords[:, 1] - float(min_y)

            pts = []
            for x_m, y_m in zip(xs, ys):
                z_m = _sample_dem_bilinear(z_grid, x_m, y_m, cell_x, cell_y)
                if z_m is None:
                    continue
                pts.append((
                    float(x_m) * float(units_per_meter),
                    float(y_m) * float(units_per_meter),
                    float(z_m + z_offset_m) * float(units_per_meter),
                ))

            if len(pts) < 2:
                continue

            curve_path = f"{root_path}/RiverCurve_{curve_count:03d}"
            curves = UsdGeom.BasisCurves.Define(stage, Sdf.Path(curve_path))
            curves.CreateTypeAttr().Set("linear")
            curves.CreateCurveVertexCountsAttr().Set([len(pts)])
            curves.CreatePointsAttr().Set(
                Vt.Vec3fArray([Gf.Vec3f(p[0], p[1], p[2]) for p in pts])
            )
            curves.CreateWidthsAttr().Set(Vt.FloatArray([width_su] * len(pts)))

            dc = UsdGeom.PrimvarsAPI(curves.GetPrim()).CreatePrimvar(
                "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
            )
            dc.Set(Vt.Vec3fArray([color_vec]))

            curve_count += 1

    if curve_count == 0:
        stage.RemovePrim(Sdf.Path(root_path))
    return curve_count
