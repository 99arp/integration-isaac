from pxr import Usd, UsdGeom, Gf, Sdf, Vt
import omni.usd
import numpy as np
import math, random, time, sys

# =========================
# CONFIG — CANOPY ONLY
# =========================
FORM_GROUP_PATH = "/FormGroup"
FOREST_NAME     = "MalaysianForest_CanopyOnly"

# Terrain: the default Omniverse ground plane
TERRAIN_PATH    = "/World/GroundPlane/CollisionMesh"

# Circular clearings (“glades”) in meters (world XY; Z solved on plane)
# These will be CLAMPED to lie fully inside the groundPlane bounds.
GLADES = [
    {'center': Gf.Vec2f(  0.0,   150.0), 'radius': 50.0},
    {'center': Gf.Vec2f(336, -118.0), 'radius': 50.0},
]
GLADE_CENTER_IS_METERS = True
GLADE_DISC_HEIGHT_M    = 0.02   # visual disc height (meters)
GLADE_VIZ_COLOR        = (0.85, 0.75, 0.45)  # dry grass-ish

# Canopy assets (your originals)
CANOPY_PROTOS = [
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Eastern_Hemlock.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Honey_Locust.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Largetooth_Aspen.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Red_Ash.usd",
]

# Scatter controls
SEED              = 42
MAX_SLOPE_DEG     = 89.9          # accept almost-flat plane
TILE_TARGET_COUNT = 1_000_000
OVERSAMPLE_FACTOR = 1.6

# Canopy layer config (ONLY layer)
CANOPY_HEIGHT_RANGE_M = (15.0, 35.0)
CANOPY_JITTER_RANGE    = (0.85, 1.15)
CANOPY_MIN_SPACING_M   = 4
CANOPY_DENSITY_PER_HA  = 100
CANOPY_RANDOM_YAW      = False  # keep upright, random yaw optional

#River 
RIVER_PATH = "/World/River"

EXCLUSION_DIST = 10.0
EXCLUSION_DILATE_CELLS = 1
EXCLUSION_SAMPLE_FACTOR = 3

# =========================
# Logging
# =========================
def progress(msg):
    print(f"[canopy] {msg}")
    sys.stdout.flush()

def tnow():
    return time.perf_counter()

# =========================
# USD helpers
# =========================


def build_exclusion_keys(stage, prim_paths, cell_su, dilate_cells=0, sample_factor=3):
    if cell_su <= 0.0:
        return None, None
    all_samples = []
    for path in prim_paths:
        if not path:
            continue
        try:
            prim = resolve_mesh_prim(stage, path)
            tris, normals, areas, P = mesh_tris_world(prim)
            if len(tris) == 0:
                continue
            A = P[tris[:,0]]; B = P[tris[:,1]]; C = P[tris[:,2]]
            tri_areas = areas.astype(np.float64)
            n_per_tri = np.ceil((tri_areas / (cell_su * cell_su)) * max(1, float(sample_factor))).astype(np.int64)
            n_per_tri[n_per_tri < 1] = 1
            n_per_tri = np.minimum(n_per_tri, 2000)
            for i, n in enumerate(n_per_tri):
                r1 = np.random.rand(int(n)); r2 = np.random.rand(int(n))
                s  = np.sqrt(r1); u = 1.0 - s; v = s * (1.0 - r2); w = s * r2
                Pi = (A[i] * u[:,None]) + (B[i] * v[:,None]) + (C[i] * w[:,None])
                all_samples.append(Pi)
        except Exception as e:
            progress(f"[excl] warn: could not process {path}: {e}")

    if not all_samples:
        return None, None

    samples = np.concatenate(all_samples, axis=0)
    pix = np.floor(samples[:,0] / cell_su).astype(np.int32)
    piy = np.floor(samples[:,1] / cell_su).astype(np.int32)
    base_keys = _int_keys(pix, piy)

    if dilate_cells and base_keys.size > 0:
        rng = range(-dilate_cells, dilate_cells+1)
        ix_stack = [pix]; iy_stack = [piy]
        for dx in rng:
            for dy in rng:
                if dx == 0 and dy == 0: continue
                ix_stack.append(pix + dx); iy_stack.append(piy + dy)
        ix_all = np.concatenate(ix_stack).astype(np.int32)
        iy_all = np.concatenate(iy_stack).astype(np.int32)
        keys = np.unique(_int_keys(ix_all, iy_all))
    else:
        keys = np.unique(base_keys)
    return samples, keys



def pick_writable_layer(stage):
    lyr = stage.GetEditTarget().GetLayer()
    if lyr and getattr(lyr, "permissionToEdit", True):
        progress(f"Using current edit target layer: {lyr.identifier}")
        return lyr
    lyr = stage.GetSessionLayer()
    if lyr and getattr(lyr, "permissionToEdit", True):
        progress(f"Using session layer: {lyr.identifier}")
        return lyr
    for lyr in stage.GetLayerStack():
        if getattr(lyr, "permissionToEdit", True):
            progress(f"Using writable layer from stack: {lyr.identifier}")
            return lyr
    anon = Sdf.Layer.CreateAnonymous("ForestLayer.usda")
    stage.GetRootLayer().subLayerPaths.append(anon.identifier)
    progress(f"Created anonymous sublayer: {anon.identifier}")
    return anon

def with_edit_target(stage, layer):
    return Usd.EditContext(stage, Usd.EditTarget(layer))

def ensure_prim_in_layer(layer, path_str, typeName="Xform", instanceable=False):
    p = Sdf.Path(path_str)
    for pref in p.GetPrefixes()[:-1]:
        if pref == Sdf.Path.absoluteRootPath:
            continue
        ps = layer.GetPrimAtPath(pref)
        if ps is None:
            ps = Sdf.CreatePrimInLayer(layer, pref.pathString)
            ps.specifier = Sdf.SpecifierDef
            ps.typeName  = "Xform"
        else:
            if ps.specifier != Sdf.SpecifierDef:
                ps.specifier = Sdf.SpecifierDef
            if not ps.typeName:
                ps.typeName = "Xform"
        ps.instanceable = False
    ps = layer.GetPrimAtPath(p)
    if ps is None:
        ps = Sdf.CreatePrimInLayer(layer, p.pathString)
    ps.specifier = Sdf.SpecifierDef
    ps.typeName  = typeName
    ps.instanceable = bool(instanceable)
    return omni.usd.get_context().get_stage().GetPrimAtPath(p)

# =========================
# Units & scaling
# =========================
def _stage_meters_per_unit(stage, default=1.0):
    try:
        m = float(UsdGeom.GetStageMetersPerUnit(stage))
        if m > 0.0:
            return m
    except Exception:
        pass
    return float(default)

def _asset_meters_per_unit(asset_path, fallback=0.01):
    try:
        a_stage = Usd.Stage.Open(asset_path)
        if a_stage:
            m = float(UsdGeom.GetStageMetersPerUnit(a_stage))
            if m > 0.0:
                return m
    except Exception as e:
        progress(f"note: couldn't read metersPerUnit from {asset_path}: {e}")
    return float(fallback)  # assume centimeters

def _gather_asset_mesh_points_world(a_stage):
    pts = []
    cache = UsdGeom.XformCache()
    for prim in Usd.PrimRange(a_stage.GetPseudoRoot()):
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            P = mesh.GetPointsAttr().Get()
            if not P:
                continue
            M = cache.GetLocalToWorldTransform(prim)
            for p in P:
                w = M.Transform(Gf.Vec3d(p[0], p[1], p[2]))
                pts.append([w[0], w[1], w[2]])
    if not pts:
        return None
    return np.asarray(pts, dtype=np.float64)

def _approx_asset_height_m(asset_path, asset_mpu):
    try:
        a_stage = Usd.Stage.Open(asset_path)
        if not a_stage:
            return None
        pts = _gather_asset_mesh_points_world(a_stage)
        if pts is None or pts.size == 0:
            return None
        zmin = float(np.min(pts[:,2])); zmax = float(np.max(pts[:,2]))
        height_units = max(0.0, zmax - zmin)
        return height_units * float(asset_mpu)  # authoring units -> meters
    except Exception as e:
        progress(f"note: height probe failed for {asset_path}: {e}")
        return None

def _compute_base_scale(asset_path, stage_mpu, height_range_m=None):
    asset_mpu = _asset_meters_per_unit(asset_path)
    units_scale = asset_mpu / stage_mpu  # authoring -> stage
    if height_range_m is None:
        return units_scale
    h_m = _approx_asset_height_m(asset_path, asset_mpu)
    if not h_m or not math.isfinite(h_m) or h_m <= 0.0:
        return units_scale
    h_lo, h_hi = height_range_m
    h_target = 0.5 * (float(h_lo) + float(h_hi))
    correction = h_target / max(h_m, 1e-6)
    correction = float(np.clip(correction, 0.2, 5.0))
    return units_scale * correction

# =========================
# Terrain mesh helpers
# =========================
def resolve_mesh_prim(stage, path: str):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Prim not found: {path}")
    if prim.IsA(UsdGeom.Mesh):
        return prim
    for p in Usd.PrimRange(prim):
        if p.IsA(UsdGeom.Mesh):
            return p
    raise RuntimeError(f"No UsdGeom.Mesh at/under {path}")

def triangulate(counts, indices):
    tris, cursor = [], 0
    for n in counts:
        if n >= 3:
            verts = indices[cursor:cursor+n]
            for i in range(1, n-1):
                tris.append([verts[0], verts[i], verts[i+1]])
        cursor += n
    return np.asarray(tris, dtype=np.int64)

def world_points(prim, timecode=Usd.TimeCode.Default()):
    mesh = UsdGeom.Mesh(prim)
    pts = np.array(mesh.GetPointsAttr().Get(timecode), dtype=np.float64)
    M = UsdGeom.XformCache(timecode).GetLocalToWorldTransform(prim)
    def xf(p):
        w = M.Transform(Gf.Vec3d(p[0], p[1], p[2]))
        return [w[0], w[1], w[2]]
    return np.array([xf(p) for p in pts], dtype=np.float64)

def mesh_tris_world(prim):
    mesh = UsdGeom.Mesh(prim)
    counts  = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    if counts is None or indices is None:
        raise RuntimeError(f"Mesh {prim.GetPath()} has no topology")
    counts  = np.array(counts,  dtype=np.int64)
    indices = np.array(indices, dtype=np.int64)
    tris = triangulate(counts, indices)
    P    = world_points(prim)
    if len(tris) == 0:
        return np.empty((0,3), np.int64), np.empty((0,3)), np.empty((0,)), P
    A = P[tris[:,0]]; B = P[tris[:,1]]; C = P[tris[:,2]]
    AB = B - A; AC = C - A
    normals = np.cross(AB, AC)
    areas   = 0.5 * np.linalg.norm(normals, axis=1)
    nn = np.linalg.norm(normals, axis=1, keepdims=True); nn[nn == 0.0] = 1.0
    normals = normals / nn
    return tris, normals, areas, P

# =========================
# Scatter helpers
# =========================
def _int_keys(ix, iy):
    return (ix.astype(np.int64) << 32) ^ (iy.astype(np.int64) & 0xffffffff)

def fast_scatter_positions(
    target_count,
    A, B, C, cdf, total_area,
    min_spacing_su=0.0,
    glades_su=None,
    oversample=1.6,
    exclusion_su=0.0,
    exclusion_keys=None,
):
    N = int(max(target_count * oversample, target_count + 1))
    r = np.random.rand(N) * total_area
    tri_idx = np.searchsorted(cdf, r, side='right')
    tri_idx[tri_idx == len(cdf)] = len(cdf) - 1

    r1 = np.random.rand(N); r2 = np.random.rand(N)
    s  = np.sqrt(r1)
    u  = 1.0 - s; v = s * (1.0 - r2); w = s * r2
    Pa = A[tri_idx]; Pb = B[tri_idx]; Pc = C[tri_idx]
    P  = (Pa * u[:,None]) + (Pb * v[:,None]) + (Pc * w[:,None])

    # Exclude within buffer cells around river
    if exclusion_su > 0.0 and exclusion_keys is not None and len(exclusion_keys) > 0 and len(P) > 0:
        cell = max(exclusion_su, 1e-6)
        pix = np.floor(P[:,0] / cell).astype(np.int32)
        piy = np.floor(P[:,1] / cell).astype(np.int32)
        pkeys = _int_keys(pix, piy)
        mask = np.isin(pkeys, exclusion_keys, assume_unique=False, invert=True)
        P = P[mask]; tri_idx = tri_idx[mask]

    # Apply circular glades (remove points inside)
    if glades_su and len(P) > 0:
        P_xy = P[:, :2]
        keep_mask = np.ones(len(P), dtype=bool)
        for gl in glades_su:
            cx, cy = gl['center']
            r2 = gl['radius_su'] ** 2
            d2 = (P_xy[:,0]-cx)**2 + (P_xy[:,1]-cy)**2
            keep_mask &= (d2 > r2)
        P = P[keep_mask]; tri_idx = tri_idx[keep_mask]

    # Cheap cell spacing
    if min_spacing_su > 0.0 and len(P) > 0:
        cell = max(min_spacing_su, 1e-6)
        ix = np.floor(P[:,0] / cell).astype(np.int32)
        iy = np.floor(P[:,1] / cell).astype(np.int32)
        keys = _int_keys(ix, iy)
        _, keep_idx = np.unique(keys, return_index=True)
        P = P[keep_idx]; tri_idx = tri_idx[keep_idx]

    if len(P) > target_count:
        sel = np.random.choice(len(P), target_count, replace=False)
        P = P[sel]; tri_idx = tri_idx[sel]

    return P.astype(np.float32, copy=False), tri_idx.astype(np.int64, copy=False)

def set_identity_orientations(orient_attr, count: int):
    tname = orient_attr.GetTypeName()
    if tname == Sdf.ValueTypeNames.QuathArray:
        orient_attr.Set(Vt.QuathArray([Gf.Quath(1.0, 0.0, 0.0, 0.0)] * count))
    else:
        orient_attr.Set(Vt.QuatfArray([Gf.Quatf(1.0, 0.0, 0.0, 0.0)] * count))

def set_random_yaw_orientations(orient_attr, count: int):
    thetas = np.random.uniform(0.0, 2.0 * math.pi, size=count)
    s = np.sin(0.5 * thetas); c = np.cos(0.5 * thetas)
    if orient_attr.GetTypeName() == Sdf.ValueTypeNames.QuathArray:
        arr = Vt.QuathArray([Gf.Quath(float(c[i]), 0.0, 0.0, float(s[i])) for i in range(count)])
        orient_attr.Set(arr)
    else:
        arr = Vt.QuatfArray([Gf.Quatf(float(c[i]), 0.0, 0.0, float(s[i])) for i in range(count)])
        orient_attr.Set(arr)

def safe_set_vec3f_array(attr, np_arr, label=""):
    try:
        attr.Set(np_arr)
        return
    except Exception as e:
        progress(f"[warn] fast Set failed for {label} ({e}); falling back...")
    CHUNK = 200_000
    n = len(np_arr)
    out = []
    for i in range(0, n, CHUNK):
        part = np_arr[i:i+CHUNK]
        out.extend([Gf.Vec3f(float(x), float(y), float(z)) for x, y, z in part])
        if i + CHUNK >= n:
            attr.Set(Vt.Vec3fArray(out))
            out = []
    if out:
        attr.Set(Vt.Vec3fArray(out))

def define_prototypes_once(stage, layer, prototypes_root, asset_paths, stage_mpu,
                           height_range_m, jitter_range,
                           depot_offset_su=None):
    ensure_prim_in_layer(layer, prototypes_root, "Xform", instanceable=False)
    proto_paths = []
    for i, asset in enumerate(asset_paths):
        xform_path = f"{prototypes_root}/Proto_{i}"
        ensure_prim_in_layer(layer, xform_path, "Xform", instanceable=False)
        xf_prim = stage.GetPrimAtPath(xform_path)

        # scale to target height
        base_scale = _compute_base_scale(asset, stage_mpu, height_range_m=height_range_m)
        UsdGeom.XformCommonAPI(UsdGeom.Xform(xf_prim)).SetScale(Gf.Vec3f(base_scale, base_scale, base_scale))

        # reference the asset
        xf_prim.GetReferences().AddReference(asset)
        UsdGeom.Imageable(xf_prim).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
        img = UsdGeom.Imageable(xf_prim)
        

        # move prototype to depot (so it doesn't clutter origin)
        if depot_offset_su is not None:
            UsdGeom.XformCommonAPI(UsdGeom.Xform(xf_prim)).SetTranslate(
                Gf.Vec3d(float(depot_offset_su[0]), float(depot_offset_su[1]), float(depot_offset_su[2]))
            )

        
        proto_paths.append(xform_path)
        progress(f"[scale] proto[{i}] '{asset}' -> base={base_scale:.4f}")

    return proto_paths, jitter_range


# =========================
# Glade helpers (groundPlane-safe)
# =========================
def _plane_z_from_tri(x, y, A, B, C):
    v1 = B - A; v2 = C - A
    n = np.cross(v1, v2)
    a, b, c = n[0], n[1], n[2]
    if abs(c) < 1e-12:
        return float((A[2] + B[2] + C[2]) / 3.0)
    return float(A[2] - (a*(x - A[0]) + b*(y - A[1])) / c)

def _clamp_glades_to_mesh_xy_bounds(pts_world_np, glades_su):
    # Clamp centers so each disc lies fully inside [xmin,xmax]x[ymin,ymax]
    xmin, ymin = np.min(pts_world_np[:,0]), np.min(pts_world_np[:,1])
    xmax, ymax = np.max(pts_world_np[:,0]), np.max(pts_world_np[:,1])
    out = []
    for g in glades_su:
        cx, cy = g['center']
        r      = g['radius_su']
        cx = float(np.clip(cx, xmin + r, xmax - r))
        cy = float(np.clip(cy, ymin + r, ymax - r))
        out.append({'center': (cx, cy), 'radius_su': r})
    return out, (xmin, xmax, ymin, ymax)

def _make_glade_discs(stage, root_path, glades_su, A, B, C, color=(0.85,0.75,0.45), height_su=0.01):
    ensure_prim_in_layer(stage.GetEditTarget().GetLayer(), root_path, "Xform", instanceable=False)
    centroids = (A + B + C) / 3.0
    for i, gl in enumerate(glades_su):
        cx, cy = gl['center']; r_su = gl['radius_su']
        # nearest tri by centroid distance in XY
        dxy = np.linalg.norm(centroids[:, :2] - np.array([[cx, cy]]), axis=1)
        tid = int(np.argmin(dxy))
        z   = _plane_z_from_tri(cx, cy, A[tid], B[tid], C[tid])

        cyl_path = f"{root_path}/Glade_{i:02d}"
        cyl = UsdGeom.Cylinder.Define(stage, Sdf.Path(cyl_path))
        cyl.CreateRadiusAttr().Set(float(r_su))
        cyl.CreateHeightAttr().Set(float(height_su))
        cyl.CreateAxisAttr().Set("Z")

        # >>> FIX: use Vec3d for translate
        prim = stage.GetPrimAtPath(cyl_path)
        xform_api = UsdGeom.XformCommonAPI(prim)
        xform_api.SetTranslate(Gf.Vec3d(float(cx), float(cy), float(z + 0.5 * height_su)))

        # Color (constant primvar)
        dc = UsdGeom.PrimvarsAPI(cyl.GetPrim()).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        )
        dc.Set(Vt.Vec3fArray([Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))]))


# =========================
# Main (CANOPY ONLY)
# =========================
def main():
    random.seed(SEED); np.random.seed(SEED)

    stage = omni.usd.get_context().get_stage()
    if not stage:
        raise RuntimeError("No USD stage open.")

    layer = pick_writable_layer(stage)
    with with_edit_target(stage, layer):
        stage_mpu = _stage_meters_per_unit(stage, default=1.0)
        progress(f"stage metersPerUnit = {stage_mpu} (1 SU = {stage_mpu} m) | edit layer = {layer.identifier}")

        # Roots
        ensure_prim_in_layer(layer, FORM_GROUP_PATH, "Xform", instanceable=False)
        forest_root = f"{FORM_GROUP_PATH}/{FOREST_NAME}"
        ensure_prim_in_layer(layer, forest_root, "Xform", instanceable=False)

        # Terrain = groundPlane
        t0 = tnow()
        terrain = resolve_mesh_prim(stage, TERRAIN_PATH)
        t_tris, t_normals, t_areas, t_P = mesh_tris_world(terrain)
        if len(t_tris) == 0 or float(np.sum(t_areas)) <= 0:
            raise RuntimeError("Terrain has zero triangles/area")

        cos_thresh = math.cos(math.radians(MAX_SLOPE_DEG))
        dot_up = (t_normals * np.array([0.0,0.0,1.0], dtype=np.float64)).sum(axis=1)
        keep = np.abs(dot_up) >= cos_thresh  # accept flat-ish (up or down)
        t_normals = np.where(dot_up[:,None] >= 0.0, t_normals, -t_normals)

        t_tris = t_tris[keep]; t_normals = t_normals[keep]; t_areas = t_areas[keep]
        if len(t_tris) == 0:
            raise RuntimeError("No usable terrain triangles after slope filtering.")

        A = t_P[t_tris[:,0]]; B = t_P[t_tris[:,1]]; C = t_P[t_tris[:,2]]
        cdf = np.cumsum(t_areas)
        total_area = float(cdf[-1])  # stage-units^2
        progress(f"Terrain prep: {len(t_tris)} usable triangles in {tnow()-t0:.2f}s")

        # River buffer keys
        exclusion_keys = None
        if RIVER_PATH:
            exclusion_cell_su = float(EXCLUSION_DIST / stage_mpu)
            _, exclusion_keys = build_exclusion_keys(
                stage,
                [RIVER_PATH],
                exclusion_cell_su,
                dilate_cells=EXCLUSION_DILATE_CELLS,
                sample_factor=EXCLUSION_SAMPLE_FACTOR
            )
            progress(f"River buffer ready: {0 if exclusion_keys is None else len(exclusion_keys)} cells")

        
        # Process glades -> stage units, clamp inside groundPlane bounds
        glades_su = []
        if GLADES:
            for g in GLADES:
                cx, cy = float(g['center'][0]), float(g['center'][1])
                if GLADE_CENTER_IS_METERS:
                    cx = float(cx / stage_mpu)
                    cy = float(cy / stage_mpu)
                glades_su.append({
                    'center': (cx, cy),
                    'radius_su': float(g['radius'] / stage_mpu)
                })
            glades_su, bounds = _clamp_glades_to_mesh_xy_bounds(t_P, glades_su)
            progress(f"Glades clamped to groundPlane bounds {bounds}")

        # Visualize glades as thin discs on the plane (optional but handy)
        if glades_su:
            _make_glade_discs(
                stage, f"{forest_root}/Glades", glades_su,
                A, B, C,
                color=GLADE_VIZ_COLOR,
                height_su=float(GLADE_DISC_HEIGHT_M / stage_mpu)
            )
            progress(f"Glade discs created: {len(glades_su)}")

        # Compute canopy target count from density_per_ha
        area_m2 = float(total_area) * (stage_mpu ** 2)
        canopy_target = max(0, int(round(CANOPY_DENSITY_PER_HA * (area_m2 / 10_000.0))))
        progress(f"Canopy instances target = {canopy_target} (area {area_m2:.1f} m²)")

        # Authoring roots
        layer_root_path = f"{forest_root}/Canopy"
        ensure_prim_in_layer(layer, layer_root_path, "Xform", instanceable=False)
        tiles_root = f"{layer_root_path}/Tiles"
        ensure_prim_in_layer(layer, tiles_root, "Xform", instanceable=False)

        # Prototypes (scaled to height range)
        prototypes_root = f"{layer_root_path}/Prototypes"
        proto_paths, jitter = define_prototypes_once(
            stage, layer, prototypes_root, CANOPY_PROTOS, stage_mpu,
            height_range_m=CANOPY_HEIGHT_RANGE_M, jitter_range=CANOPY_JITTER_RANGE
        )

        # Scatter in tiles
        remaining = canopy_target
        n_tiles = int(math.ceil(max(canopy_target, 1) / TILE_TARGET_COUNT))
        placed_total = 0
        t_all = tnow()

        min_spacing_su = float(CANOPY_MIN_SPACING_M / stage_mpu)

        for ti in range(n_tiles):
            want = min(TILE_TARGET_COUNT, remaining)
            t_tile = tnow()
            progress(f"  [Canopy] Tile {ti+1}/{n_tiles}: target {want} (remaining {remaining})")

            P_np, tri_idx = fast_scatter_positions(
                target_count=want,
                A=A, B=B, C=C, cdf=cdf, total_area=total_area,
                min_spacing_su=min_spacing_su,
                glades_su=glades_su,
                oversample=OVERSAMPLE_FACTOR,
                exclusion_su=float(EXCLUSION_DIST / stage_mpu),
                exclusion_keys=exclusion_keys,
            )

            got = len(P_np)
            if got == 0:
                progress("    -> no candidates kept (filters too strict?)")
                break

            j0, j1 = jitter
            srand = np.random.uniform(j0, j1, size=got).astype(np.float32)
            scales_np = np.stack([srand, srand, srand], axis=1)
            proto_np  = np.random.randint(0, len(proto_paths), size=got, dtype=np.int32)
            ids_np    = np.arange(placed_total, placed_total + got, dtype=np.int64)

            tile_path = f"{tiles_root}/Tile_{ti:03d}"
            ensure_prim_in_layer(layer, tile_path, "PointInstancer", instanceable=False)
            pi = UsdGeom.PointInstancer(stage.GetPrimAtPath(tile_path))

            pi.CreatePrototypesRel().SetTargets([Sdf.Path(p) for p in proto_paths])
            safe_set_vec3f_array(pi.GetPositionsAttr(), P_np, label="positions")
            safe_set_vec3f_array(pi.GetScalesAttr(),    scales_np, label="scales")
            pi.GetProtoIndicesAttr().Set(proto_np)
            pi.GetIdsAttr().Set(ids_np)

            if CANOPY_RANDOM_YAW:
                set_random_yaw_orientations(pi.GetOrientationsAttr(), got)
            else:
                set_identity_orientations(pi.GetOrientationsAttr(), got)

            placed_total += got
            remaining -= got
            dt = tnow() - t_tile
            pct = 100.0 * placed_total / max(canopy_target, 1)
            progress(f"    placed {got} (tile {dt:.2f}s) -> total {placed_total}/{canopy_target} ({pct:.1f}%)")

            if remaining <= 0:
                break

        progress(f"CANOPY DONE: placed {placed_total}/{canopy_target} in {tnow()-t_all:.2f}s")
        progress("Done.")

# Run
main()