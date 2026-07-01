from dataclasses import dataclass
from pathlib import Path
import os, math,  io, requests,json, hashlib
import numpy as np
import osmnx as ox
import rasterio
from rasterio.transform import from_origin
from rasterio.warp import reproject, Resampling
from rasterio.features import rasterize

import imageio.v2 as imageio
import geopandas as gpd
from shapely.geometry import  Polygon,box
from shapely.ops import unary_union
from pyproj import CRS, Transformer
from scipy.ndimage import gaussian_filter, distance_transform_edt


from pxr import UsdGeom, Usd, Vt, Gf, Sdf, UsdPhysics, PhysxSchema
import omni.usd


from ..utils.terminal_logger import info, warn
from ..core.geo_ref import utm_epsg_from_lonlat
from .river_debug import add_river_curves

def make_aoi_polygons(lon, lat, length_m, width_m, utm_epsg):
    half_L = length_m / 2.0
    half_W = width_m  / 2.0

    wgs84 = CRS.from_epsg(4326)
    utm   = CRS.from_string(utm_epsg)

    fwd = Transformer.from_crs(wgs84, utm, always_xy=True)
    bwd = Transformer.from_crs(utm, wgs84, always_xy=True)

    x, y = fwd.transform(lon, lat)

    # axis-aligned rectangle in UTM (length in x-direction, width in y-direction)
    rect_utm = Polygon([
        (x - half_L, y - half_W),
        (x + half_L, y - half_W),
        (x + half_L, y + half_W),
        (x - half_L, y + half_W),
    ])

    # back to WGS84 for OSM + OpenTopography request
    rect_wgs_coords = [bwd.transform(xx, yy) for (xx, yy) in rect_utm.exterior.coords]
    rect_wgs = Polygon(rect_wgs_coords)

    return rect_utm, rect_wgs

def compute_dem_cache_key(bbox_wgs, dem_type="COP30"):
    minx, miny, maxx, maxy = bbox_wgs.bounds  # lon/lat
    key_obj = {
        "demtype": str(dem_type),
        "west": round(float(minx), 6),
        "south": round(float(miny), 6),
        "east": round(float(maxx), 6),
        "north": round(float(maxy), 6),
        "outputFormat": "GTiff",
    }
    key_str = json.dumps(key_obj, sort_keys=True, separators=(",", ":"))
    key_hash = hashlib.sha1(key_str.encode("utf-8")).hexdigest()[:16]
    return key_hash, key_obj


def download_dem_opentopo(
    bbox_wgs,
    dem_type="COP30",
    api_key="",
    cache_dir=None,
    use_cache=True,
    force_redownload=False,
):
    minx, miny, maxx, maxy = bbox_wgs.bounds  # lon/lat
    # Make the cache key stable across tiny float noise
    key_hash, key_obj = compute_dem_cache_key(bbox_wgs, dem_type)

    cache_path = None
    meta_path = None

    if cache_dir and use_cache:
        os.makedirs(cache_dir, exist_ok=True)
        cache_path = os.path.join(cache_dir, f"dem_{dem_type}_{key_hash}.tif")
        meta_path = os.path.join(cache_dir, f"dem_{dem_type}_{key_hash}.json")

        if (not force_redownload) and os.path.isfile(cache_path) and os.path.getsize(cache_path) > 0:
            warn(f"DEM cache hit: {cache_path}")
            with open(cache_path, "rb") as f:
                return io.BytesIO(f.read())

    params = {
        "demtype": dem_type,
        "west": float(minx), "south": float(miny),
        "east": float(maxx), "north": float(maxy),
        "outputFormat": "GTiff",
        "API_Key": api_key,  # required by API
    }

    url = "https://portal.opentopography.org/API/globaldem"
    r = requests.get(
        url,
        params=params,
        timeout=120,
        headers={"User-Agent": "IsaacSimTerrain/1.0"},
    )

    if r.status_code != 200:
        ct = (r.headers.get("Content-Type") or "").lower()
        body = (r.text or "").strip()
        body_snip = body[:1000]
        raise RuntimeError(
            f"OpenTopography /globaldem failed: HTTP {r.status_code}\n"
            f"Content-Type: {ct}\n"
            f"URL: {r.url}\n"
            f"Body: {body_snip}"
        )

    # Optional: basic sanity check on content type (some errors return HTML with 200)
    ct = (r.headers.get("Content-Type") or "").lower()
    if ("tif" not in ct) and ("tiff" not in ct) and ("geotiff" not in ct) and ("application/octet-stream" not in ct):
        body_snip = (r.text or "")[:300]
        raise RuntimeError(f"OpenTopography returned unexpected Content-Type={ct}. Body starts: {body_snip}")

    # Write cache atomically (prevents half-written files being treated as valid)
    if cache_path:
        tmp_path = cache_path + ".tmp"
        with open(tmp_path, "wb") as f:
            f.write(r.content)
        os.replace(tmp_path, cache_path)

        if meta_path:
            meta = dict(key_obj)
            meta.update({"url": r.url, "content_type": ct, "bytes": len(r.content)})
            with open(meta_path, "w", encoding="utf-8") as f:
                json.dump(meta, f, indent=2)

        warn(f"DEM cached: {cache_path}")

    return io.BytesIO(r.content)


def reproject_clip_to_utm_grid(src_tif_bytes, target_crs, aoi_utm_poly, pixel_size_m):
    # open source (likely EPSG:4326) from bytes
    with rasterio.MemoryFile(src_tif_bytes) as mem:
        with mem.open() as src:
            src_crs = src.crs
            src_transform = src.transform
            src_arr = src.read(1, masked=True).astype(np.float32)
            src_arr = src_arr.filled(np.nan)
            src_nodata = src.nodata

    if src_nodata is not None:
        src_arr = np.where(src_arr == src_nodata, np.nan, src_arr)

    # target grid from AOI polygon bounds in UTM
    minx, miny, maxx, maxy = aoi_utm_poly.bounds
    width  = int(math.ceil((maxx - minx) / pixel_size_m))
    height = int(math.ceil((maxy - miny) / pixel_size_m))
    transform = from_origin(minx, maxy, pixel_size_m, pixel_size_m)

    # Initialize to NaN so out-of-coverage cells stay invalid.
    dst_arr = np.full((height, width), np.nan, dtype=np.float32)
    reproject(
        source=src_arr,
        destination=dst_arr,
        src_transform=src_transform,
        src_crs=src_crs,
        dst_transform=transform,
        dst_crs=target_crs,
        src_nodata=np.nan,
        dst_nodata=np.nan,
        resampling=Resampling.cubic,
        num_threads=4,
        init_dest_nodata=True,
    )
    #dst_arr = np.nan_to_num(dst_arr, nan=np.nanmin(dst_arr))
    return dst_arr, transform


def create_flat_utm_grid(aoi_utm_poly, pixel_size_m, elevation_m=0.0):
    minx, miny, maxx, maxy = aoi_utm_poly.bounds
    width = int(math.ceil((maxx - minx) / pixel_size_m))
    height = int(math.ceil((maxy - miny) / pixel_size_m))
    transform = from_origin(minx, maxy, pixel_size_m, pixel_size_m)
    dem = np.full((height, width), float(elevation_m), dtype=np.float32)
    return dem, transform

def fetch_osm_rivers(aoi_wgs_poly):
    tags = {"waterway": ["river", "stream", "canal"]}

    try:
        if hasattr(ox, "features"):
            gdf = ox.features.features_from_polygon(aoi_wgs_poly, tags=tags)
        else:
            gdf = ox.geometries_from_polygon(aoi_wgs_poly, tags=tags)
    except Exception as e:
        # OSMnx commonly throws "InsufficientResponseError: No matching features"
        warn(f"OSM rivers: no matches (or query failed): {e}. Proceeding with no rivers.")
        return gpd.GeoDataFrame(geometry=[], crs="EPSG:4326")

    if gdf is None or len(gdf) == 0:
        return gpd.GeoDataFrame(geometry=[], crs="EPSG:4326")

    return gdf[gdf.geometry.type.isin(["LineString","MultiLineString"])]


def rivers_to_mask(gdf_wgs, target_epsg, transform, out_shape, river_width_m, all_touched=True):
    if gdf_wgs.empty:
        return np.zeros(out_shape, dtype=np.float32)
    gdf = gdf_wgs.to_crs(target_epsg)
    half = river_width_m * 0.5
    buffered = gdf.geometry.buffer(half)
    merged = unary_union(buffered)
    mask = rasterize(
        [(merged, 1)],
        out_shape=out_shape,
        transform=transform,
        fill=0,
        all_touched=all_touched,
        dtype=np.uint8
    ).astype(np.float32)
    return mask


def soften(mask, softness_m, pixel_size_m):
    if softness_m <= 0:
        return mask
    sigma = max(0.0, float(softness_m) / float(pixel_size_m))
    if gaussian_filter is not None:
        return gaussian_filter(mask, sigma=sigma).astype(np.float32)
    # simple multi-pass box blur fallback
    out = mask.copy()
    k = max(1, int(round(sigma)))
    for _ in range(k):
        out_pad = np.pad(out, 1, mode="edge")
        out = (
            out_pad[:-2,:-2] + out_pad[:-2,1:-1] + out_pad[:-2,2:] +
            out_pad[1:-1,:-2] + out_pad[1:-1,1:-1] + out_pad[1:-1,2:] +
            out_pad[2:,:-2] + out_pad[2:,1:-1] + out_pad[2:,2:]
        ) / 9.0
    return out.astype(np.float32)

def carve(z, mask_soft, depth_m):
    carved = z - depth_m * mask_soft
    return np.maximum(carved, 0.0).astype(np.float32)

def hillshade(z, cellsize, azimuth=315.0, altitude=45.0):
    # simple lambertian hillshade
    x, y = np.gradient(z, cellsize, cellsize)
    slope = np.pi/2.0 - np.arctan(np.hypot(x, y))
    aspect = np.arctan2(-x, y)
    az = np.deg2rad(azimuth)
    alt = np.deg2rad(altitude)
    shaded = (np.sin(alt)*np.sin(slope) +
              np.cos(alt)*np.cos(slope)*np.cos(az - aspect))
    shaded = (shaded - shaded.min()) / max(1e-6, (shaded.max()-shaded.min()))
    return shaded

def save_geotiff_float32(path, arr, crs_epsg, transform):
    profile = {
        "driver": "GTiff", "height": arr.shape[0], "width": arr.shape[1],
        "count": 1, "dtype": "float32",
        "crs": CRS.from_string(crs_epsg),
        "transform": transform,
        "compress": "LZW", "tiled": True, "BIGTIFF": "IF_SAFER"
    }
    with rasterio.open(path, "w", **profile) as dst:
        dst.write(arr, 1)


def save_heightmap_u16_png(path, dem_m, flip_y=False):
    # Replace NaNs and compute min/max in meters
    z = np.nan_to_num(dem_m, nan=np.nanmin(dem_m)).astype(np.float32)
    zmin, zmax = float(z.min()), float(z.max())
    denom = max(1e-6, zmax - zmin)
    # Scale to 0..65535 for Isaac Sim
    z16 = np.clip(((z - zmin) / denom) * 65535.0, 0, 65535).round().astype(np.uint16)
    if flip_y:
        z16 = np.flipud(z16)
    imageio.imwrite(path, z16)
    return zmin, zmax

def save_mask_u8_png(path, mask_float, threshold=0.5, flip_y=False):
    # Binarize and save 0/255
    m = (mask_float >= threshold).astype(np.uint8) * 255
    if flip_y:
        m = np.flipud(m)
    imageio.imwrite(path, m)


def _normalize01(arr: np.ndarray) -> np.ndarray:
    a = np.asarray(arr, dtype=np.float32)
    if a.size == 0:
        return a
    finite = np.isfinite(a)
    if not finite.any():
        return np.zeros_like(a, dtype=np.float32)
    mn = float(np.min(a[finite]))
    mx = float(np.max(a[finite]))
    span = max(mx - mn, 1e-6)
    out = (a - mn) / span
    out = np.where(finite, out, 0.0)
    return np.clip(out, 0.0, 1.0).astype(np.float32)


def _remap01(arr: np.ndarray, lo: float, hi: float, gamma: float = 1.0) -> np.ndarray:
    a = np.asarray(arr, dtype=np.float32)
    x = (a - float(lo)) / max(float(hi) - float(lo), 1e-6)
    x = np.clip(x, 0.0, 1.0)
    if abs(float(gamma) - 1.0) > 1e-6:
        x = np.power(x, float(gamma))
    return x.astype(np.float32)


def _smooth01(mask01: np.ndarray, sigma_px: float) -> np.ndarray:
    m = np.asarray(mask01, dtype=np.float32)
    if sigma_px <= 0.0 or gaussian_filter is None:
        return np.clip(m, 0.0, 1.0).astype(np.float32)
    return np.clip(gaussian_filter(m, sigma=float(sigma_px)), 0.0, 1.0).astype(np.float32)


def _write_grayscale_mask_png(path: str, mask01: np.ndarray, *, flip_y: bool = False) -> None:
    m8 = (np.clip(mask01, 0.0, 1.0) * 255.0).astype(np.uint8)
    if flip_y:
        m8 = np.flipud(m8)
    imageio.imwrite(path, m8)


def _build_terrain_driven_blend_masks(
    *,
    num_masks: int,
    z_m: np.ndarray,
    wetness01: np.ndarray,
    cell_x_m: float,
    cell_y_m: float,
    seed: int = 0,
) -> list[np.ndarray]:
    if num_masks <= 0:
        return []

    z = np.asarray(z_m, dtype=np.float32)
    if z.size == 0:
        return [np.zeros_like(z, dtype=np.float32) for _ in range(num_masks)]

    wet = np.asarray(wetness01, dtype=np.float32)
    if wet.shape != z.shape:
        wet = np.zeros_like(z, dtype=np.float32)
    wet = np.clip(wet, 0.0, 1.0)

    sx = max(float(cell_x_m), 1e-6)
    sy = max(float(cell_y_m), 1e-6)
    dzdy, dzdx = np.gradient(z, sy, sx)
    steep01 = _normalize01(np.hypot(dzdx, dzdy))
    flat01 = 1.0 - steep01
    h01 = _normalize01(z)

    H, W = z.shape
    yy, xx = np.meshgrid(
        np.arange(H, dtype=np.float32),
        np.arange(W, dtype=np.float32),
        indexing="ij",
    )
    xm = xx * sx
    ym = yy * sy
    seedf = float(seed)
    noise_l = np.sin(xm * 0.018 + seedf * 0.71) * np.cos(ym * 0.015 - seedf * 0.37)
    noise_m = np.sin(xm * 0.052 + seedf * 1.17) * np.cos(ym * 0.047 - seedf * 0.91)
    noise_f = np.sin(xm * 0.110 + seedf * 0.43) * np.cos(ym * 0.096 - seedf * 1.29)
    noise_l01 = (noise_l * 0.5 + 0.5).astype(np.float32)
    noise_m01 = (noise_m * 0.5 + 0.5).astype(np.float32)
    noise_f01 = (noise_f * 0.5 + 0.5).astype(np.float32)
    noise01 = np.clip(0.58 * noise_l01 + 0.30 * noise_m01 + 0.12 * noise_f01, 0.0, 1.0)
    noise_alt = np.roll(noise01, shift=max(1, int(round(W * 0.037))), axis=1)
    detail_breakup = np.clip(0.55 + 0.45 * noise_f01, 0.0, 1.0)

    low01 = np.clip((0.55 - h01) / 0.55, 0.0, 1.0)
    high01 = np.clip((h01 - 0.45) / 0.55, 0.0, 1.0)
    mid01 = 1.0 - np.clip(np.abs(h01 - 0.5) * 2.2, 0.0, 1.0)

    masks = []

    # layer0 -> layer1 : wetter lowlands / near-river transition (higher contrast)
    m0 = np.clip(0.82 * wet + 0.18 * (low01 * flat01), 0.0, 1.0)
    m0 *= (0.84 + 0.16 * noise_m01)
    m0 = _remap01(m0, lo=0.18, hi=0.82, gamma=0.92)
    m0 *= (0.82 + 0.18 * detail_breakup)
    masks.append(_smooth01(m0, sigma_px=1.2))

    if num_masks >= 2:
        # layer1 -> layer2 : moderate slope/height breakup
        m1 = np.clip((flat01 ** 1.15) * (0.32 + 0.68 * mid01) * (1.0 - 0.45 * wet), 0.0, 1.0)
        m1 *= (0.72 + 0.28 * (1.0 - noise_m01))
        m1 = _remap01(m1, lo=0.24, hi=0.84, gamma=1.08)
        m1 *= (0.84 + 0.16 * np.roll(detail_breakup, shift=max(1, int(round(H * 0.021))), axis=0))
        masks.append(_smooth01(m1, sigma_px=1.15))

    if num_masks >= 3:
        # layer2 -> layer3 : drier exposed patches (higher + steeper + away from wet areas)
        m2 = np.clip((0.60 * high01 + 0.40 * steep01) * (1.0 - 0.75 * wet), 0.0, 1.0)
        m2 *= (0.70 + 0.30 * noise_alt)
        m2 = _remap01(m2, lo=0.30, hi=0.88, gamma=0.95)
        m2 *= (0.80 + 0.20 * detail_breakup)
        masks.append(_smooth01(m2, sigma_px=1.0))

    for i in range(len(masks), num_masks):
        shift = max(1, 11 * (i + 1))
        axis = i % 2
        mk = np.roll(detail_breakup, shift=shift, axis=axis)
        mk = _remap01(mk, lo=0.24, hi=0.86, gamma=1.0)
        masks.append(_smooth01(mk, sigma_px=0.9 + 0.2 * float(i % 3)))

    return [np.clip(m, 0.0, 1.0).astype(np.float32) for m in masks[:num_masks]]


def _write_terrain_blend_masks(
    masks01: list[np.ndarray],
    out_dir: str,
    *,
    name_prefix: str = "terrain",
    flip_y: bool = True,
) -> list[str]:
    os.makedirs(out_dir, exist_ok=True)
    paths = []
    for i, mask in enumerate(masks01):
        p = os.path.join(out_dir, f"{name_prefix}_mask_{i:02d}.png")
        _write_grayscale_mask_png(p, mask, flip_y=flip_y)
        paths.append(p)
    return paths


def detect_and_clean_nodata_rim(H):
    H = H.astype(np.float32, copy=True)
    if not np.isfinite(H).any():
        return np.zeros_like(H, dtype=np.float32)
    gmin = float(np.nanmin(H))
    p1   = float(np.nanpercentile(H, 1.0))
    def frac_equal_min(v):
        v = v[np.isfinite(v)]
        return 0.0 if v.size == 0 else np.isclose(v, gmin, atol=0, rtol=0).mean()
    edges = [H[0,:], H[-1,:], H[:,0], H[:,-1]]
    edge_nan = any(np.isnan(e).mean() > 0.5 for e in edges)
    edge_min = any(frac_equal_min(e) > 0.5 for e in edges)
    # If edges are NaN, always treat as a nodata rim. Otherwise only treat a min-value rim as nodata
    # when it is clearly below the bulk of the terrain.
    rim_suspect = edge_nan or ((p1 > gmin + 1e-4) and edge_min)
    if rim_suspect:
        H[np.isclose(H, gmin, atol=0, rtol=0)] = np.nan
        r0, r1, c0, c1 = 0, H.shape[0], 0, H.shape[1]
        row_nan = lambda r: np.isnan(H[r,:]).mean()
        col_nan = lambda c: np.isnan(H[:,c]).mean()
        while r0 < r1 and row_nan(r0)   > 0.25: r0 += 1
        while r0 < r1 and row_nan(r1-1) > 0.25: r1 -= 1
        while c0 < c1 and col_nan(c0)   > 0.25: c0 += 1
        while c0 < c1 and col_nan(c1-1) > 0.25: c1 -= 1
        H = H[r0:r1, c0:c1]
        if np.isnan(H).any():
            Hf = H.copy()
            for _ in range(6):
                mask = np.isnan(Hf)
                if not mask.any():
                    break

                # Fill NaNs from 4-neighbour averages without wrap-around.
                acc = np.zeros_like(Hf, dtype=np.float32)
                cnt = np.zeros_like(Hf, dtype=np.int32)
                Hh, Hw = Hf.shape
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    src_r0 = max(0, -dy)
                    src_r1 = Hh - max(0, dy)
                    src_c0 = max(0, -dx)
                    src_c1 = Hw - max(0, dx)
                    dst_r0 = max(0, dy)
                    dst_r1 = Hh - max(0, -dy)
                    dst_c0 = max(0, dx)
                    dst_c1 = Hw - max(0, -dx)

                    src = Hf[src_r0:src_r1, src_c0:src_c1]
                    valid = np.isfinite(src)
                    acc[dst_r0:dst_r1, dst_c0:dst_c1] += np.where(valid, src, 0.0)
                    cnt[dst_r0:dst_r1, dst_c0:dst_c1] += valid.astype(np.int32)

                fillable = mask & (cnt > 0)
                if not fillable.any():
                    break
                Hf[fillable] = (acc[fillable] / cnt[fillable]).astype(np.float32)

            if np.isnan(Hf).any():
                nan_mask = np.isnan(Hf)
                finite_mask = np.isfinite(Hf)
                if finite_mask.any():
                    # Fill unresolved holes from nearest valid elevation to avoid
                    # median plateaus that create artificial corner walls.
                    nearest_idx = distance_transform_edt(
                        nan_mask,
                        return_distances=False,
                        return_indices=True,
                    )
                    Hf[nan_mask] = Hf[tuple(nearest_idx[:, nan_mask])]
                else:
                    Hf[:] = 0.0

            if np.isnan(Hf).any():
                finite = Hf[np.isfinite(Hf)]
                fill = float(np.nanmedian(finite)) if finite.size else 0.0
                Hf = np.nan_to_num(Hf, nan=fill)
            H = Hf
    else:
        if np.isnan(H).any():
            H = np.nan_to_num(H, nan=float(np.nanmedian(H)))
    return H

def clamp_edge_outliers(H, pixel_size_m, pct=99.5, inflate=4.0, min_delta_m=5.0):
    H = H.astype(np.float32, copy=True)
    if H.shape[0] < 3 or H.shape[1] < 3:
        return H
    finite = np.isfinite(H)
    if not finite.any():
        return H
    dx = np.abs(H[:, 1:] - H[:, :-1])
    dy = np.abs(H[1:, :] - H[:-1, :])
    dx = dx[finite[:, 1:] & finite[:, :-1]]
    dy = dy[finite[1:, :] & finite[:-1, :]]
    if dx.size == 0 and dy.size == 0:
        return H
    diffs = np.concatenate([dx.ravel(), dy.ravel()]) if dx.size and dy.size else (dx.ravel() if dx.size else dy.ravel())
    base = float(np.nanpercentile(diffs, pct)) if diffs.size else 0.0
    min_thr = max(float(min_delta_m), 2.0 * float(pixel_size_m))
    thr = max(min_thr, base * float(inflate))
    def clamp_edge(edge, inner):
        mask = ~np.isfinite(edge) | ~np.isfinite(inner) | (np.abs(edge - inner) > thr)
        edge[mask] = inner[mask]
        return edge
    H[0, :] = clamp_edge(H[0, :], H[1, :])
    H[-1, :] = clamp_edge(H[-1, :], H[-2, :])
    H[:, 0] = clamp_edge(H[:, 0], H[:, 1])
    H[:, -1] = clamp_edge(H[:, -1], H[:, -2])
    return H

def apply_edge_falloff(Z, pixel_size_m, falloff_m, power=1.5, edge_elevation_m=None):
    if falloff_m is None or falloff_m <= 0:
        return Z
    H, W = Z.shape
    if H < 2 or W < 2:
        return Z
    dist_x = np.minimum(np.arange(W), np.arange(W)[::-1]).astype(np.float32) * float(pixel_size_m)
    dist_y = np.minimum(np.arange(H), np.arange(H)[::-1]).astype(np.float32) * float(pixel_size_m)
    dist = np.minimum(dist_y[:, None], dist_x[None, :])
    if edge_elevation_m is None:
        edge_elevation_m = float(np.nanmin(Z))
    edge_elevation_m = float(edge_elevation_m)
    t = np.clip(dist / float(falloff_m), 0.0, 1.0)
    if power and power != 1.0:
        t = t ** float(power)
    return edge_elevation_m * (1.0 - t) + Z * t

def tris_estimate_grid(h, w):
    return 2*(h-1)*(w-1)

def auto_stride_for_budget(h, w, base_stride=1, tri_limit=None):
    if not tri_limit or tri_limit <= 0:
        return max(1, int(base_stride))
    cells0 = (h-1)*(w-1)
    k = 2
    s_est = int(np.ceil(np.sqrt(max(1.0, k*cells0 / float(tri_limit)))))
    s = max(1, base_stride, s_est)
    def tris_for_stride(sv):
        hp = (h - 1)//sv + 1
        wp = (w - 1)//sv + 1
        return tris_estimate_grid(hp, wp)
    while tris_for_stride(s) > tri_limit:
        s += 1
    return s

def build_top_mesh_arrays(z_top, cell_x, cell_y, image_top_at_positive_y=True):
    H, W = z_top.shape
    row_idx = np.arange(H-1, -1, -1) if image_top_at_positive_y else np.arange(H)
    points = np.empty((H*W, 3), dtype=np.float32)
    k = 0
    for yi in range(H):
        y = float(yi) * cell_y
        row = z_top[row_idx[yi]]
        xs = np.arange(W, dtype=np.float32) * float(cell_x)
        points[k:k+W, 0] = xs
        points[k:k+W, 1] = y
        points[k:k+W, 2] = row.astype(np.float32)
        k += W
    idx = []
    fcounts = []
    for y in range(H-1):
        r0 = y*W; r1 = (y+1)*W
        for x in range(W-1):
            i0=r0+x; i1=i0+1; i2=r1+x; i3=i2+1
            idx.extend([i0, i1, i2,  i1, i3, i2]); fcounts.extend([3,3])
    return points, np.asarray(idx, np.int32), np.asarray(fcounts, np.int32)


def write_terrain_height_raster(path, z_top, cell_x, cell_y, origin_is_center, aoi_width_m, aoi_length_m):
    """Write the generated terrain surface in mission-local metres for ROS consumers."""
    try:
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        z_local = np.asarray(z_top[::-1, :], dtype=np.float32)
        h, w = z_local.shape
        x = np.arange(w, dtype=np.float32) * float(cell_x)
        y = np.arange(h, dtype=np.float32) * float(cell_y)
        if origin_is_center:
            x -= float(aoi_width_m) / 2.0
            y -= float(aoi_length_m) / 2.0
        np.savez_compressed(out_path, x=x, y=y, z=z_local)
        info(f"Terrain height raster saved: {out_path}")
    except Exception as exc:
        warn(f"Failed to write terrain height raster {path}: {exc}")


def compute_vertex_normals(points, indices):
    tris = indices.reshape(-1, 3)
    pa = points[tris[:,0]]; pb = points[tris[:,1]]; pc = points[tris[:,2]]
    fn = np.cross(pb - pa, pc - pa)
    vn = np.zeros_like(points, dtype=np.float32)
    np.add.at(vn, tris[:,0], fn); np.add.at(vn, tris[:,1], fn); np.add.at(vn, tris[:,2], fn)
    lens = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = np.divide(vn, np.maximum(lens, 1e-12), out=np.zeros_like(vn), where=lens>1e-12)
    return vn.astype(np.float32)

def to_vt_vec3f(a_np):
    a = np.asarray(a_np, dtype=np.float32)
    out = Vt.Vec3fArray(a.shape[0])
    for i in range(a.shape[0]):
        out[i] = Gf.Vec3f(float(a[i,0]), float(a[i,1]), float(a[i,2]))
    return out

def add_layer_weights_primvars(mesh: UsdGeom.Mesh,
                               stage,
                               points_u: np.ndarray,
                               normals: np.ndarray,
                               layers=3,
                               seed=42):
    pts = np.asarray(points_u, dtype=np.float32)
    nrm = np.asarray(normals, dtype=np.float32)

    up = UsdGeom.GetStageUpAxis(stage)
    up_vec = np.array([0,0,1], dtype=np.float32) if up == UsdGeom.Tokens.z else np.array([0,1,0], dtype=np.float32)

    # flatness 0..1
    flat = np.clip((nrm * up_vec[None, :]).sum(axis=1), 0.0, 1.0)
    steep = 1.0 - flat

    # height normalized 0..1 on ground-up axis
    h = pts[:, 2] if up == UsdGeom.Tokens.z else pts[:, 1]
    h01 = (h - h.min()) / max((h.max() - h.min()), 1e-6)

    # cheap noise from position (deterministic, no deps)
    # (good enough for variation)
    x = pts[:, 0] * 0.15
    y = (pts[:, 1] if up == UsdGeom.Tokens.z else pts[:, 2]) * 0.15
    noise = np.sin(x + seed) * np.cos(y - seed * 0.37)
    noise = (noise * 0.5 + 0.5).astype(np.float32)  # 0..1

    # --- weights (edit these rules) ---
    # wet: low areas + not too steep
    w_wet = np.clip((0.55 - h01) / 0.55, 0.0, 1.0) * np.clip(flat, 0.0, 1.0)

    # leaves: prefers flatter areas + noise
    w_leaves = (flat ** 2.5) * (0.3 + 0.7 * noise)

    # dry: the rest
    w_dry = 1.0 - (w_wet + w_leaves)

    W = np.stack([w_dry, w_wet, w_leaves], axis=1)
    W = np.clip(W, 0.0, 1.0)
    W = W / np.maximum(W.sum(axis=1, keepdims=True), 1e-6)

    # write as a float3 primvar called "layerWeights"
    primvars = UsdGeom.PrimvarsAPI(mesh.GetPrim())
    pv = primvars.CreatePrimvar("layerWeights", Sdf.ValueTypeNames.Float3Array, UsdGeom.Tokens.vertex)
    pv.Set(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), float(c)) for a,b,c in W]))



def add_planar_uvs_ground(mesh: UsdGeom.Mesh,
                          points_u: np.ndarray,
                          stage,
                          tile_size_m: float = 2.0,   # meters per texture repeat
                          offset_to_min=True):
    """
    Planar UVs on the *ground plane* based on stage up-axis.
    - Z-up  -> use X,Y
    - Y-up  -> use X,Z
    tile_size_m: smaller => more repeats; larger => bigger tex features
    """

    pts = np.asarray(points_u, dtype=np.float64)
    up = UsdGeom.GetStageUpAxis(stage)
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
    tile_size_u = max(float(tile_size_m) / mpu, 1e-6)

    if up == UsdGeom.Tokens.z:
        u = pts[:, 0] / tile_size_u   # X
        v = pts[:, 1] / tile_size_u   # Y  (ground)
    else:
        u = pts[:, 0] / tile_size_u   # X
        v = pts[:, 2] / tile_size_u   # Z  (ground if Y-up)

    if offset_to_min:
        u -= u.min()
        v -= v.min()

    st = Vt.Vec2fArray([Gf.Vec2f(float(uu), float(vv)) for uu, vv in zip(u, v)])

    primvars = UsdGeom.PrimvarsAPI(mesh.GetPrim())
    pv = primvars.GetPrimvar("st")
    if not pv:
        pv = primvars.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)

    pv.Set(st)


def add_normalized_ground_uvs(
    mesh: UsdGeom.Mesh,
    points_u: np.ndarray,
    stage,
    *,
    primvar_name: str = "terrain_mask_uv",
    offset_to_min: bool = True,
):
    """
    Ground-plane UVs normalized to [0..1] across terrain extents.
    Useful for non-repeating terrain-driven blend masks.
    """

    pts = np.asarray(points_u, dtype=np.float64)
    up = UsdGeom.GetStageUpAxis(stage)

    if up == UsdGeom.Tokens.z:
        u = pts[:, 0]
        v = pts[:, 1]
    else:
        u = pts[:, 0]
        v = pts[:, 2]

    if offset_to_min:
        u = u - u.min()
        v = v - v.min()

    u = u / max(float(np.max(u)), 1e-6)
    v = v / max(float(np.max(v)), 1e-6)

    uv = Vt.Vec2fArray([Gf.Vec2f(float(uu), float(vv)) for uu, vv in zip(u, v)])
    primvars = UsdGeom.PrimvarsAPI(mesh.GetPrim())
    pv = primvars.GetPrimvar(primvar_name)
    if not pv:
        pv = primvars.CreatePrimvar(primvar_name, Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    pv.Set(uv)



def write_mesh(
    prim_path,
    points_u,
    indices,
    fcounts,
    stage,
    normals=None,
    display_rgb=(0.6, 0.7, 0.6),
    collision=True,
    add_uvs=True,
    uv_tile_size_m: float = 3.5,
    mask_uv_primvar_name: str = "terrain_mask_uv",
):
    mesh = UsdGeom.Mesh.Define(stage, Sdf.Path(prim_path))
    mesh.CreateSubdivisionSchemeAttr().Set("none")
    mesh.CreateDoubleSidedAttr().Set(True)
    mesh.CreateOrientationAttr().Set("rightHanded")
    mesh.CreatePointsAttr(to_vt_vec3f(points_u))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(np.asarray(indices, np.int32).tolist()))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray(np.asarray(fcounts, np.int32).tolist()))
    if normals is not None:
        mesh.CreateNormalsAttr(to_vt_vec3f(normals))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    # extent
    mn = points_u.min(axis=0); mx = points_u.max(axis=0)
    ext = Vt.Vec3fArray(2); ext[0] = Gf.Vec3f(*map(float, mn)); ext[1] = Gf.Vec3f(*map(float, mx))
    mesh.CreateExtentAttr().Set(ext)
    # display color (fallback if no material)
    dc = Vt.Vec3fArray(1); dc[0] = Gf.Vec3f(*display_rgb); mesh.CreateDisplayColorAttr(dc)
    # collision
    if collision:
        try:

            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr().Set("meshSimplification")
        except Exception:
            pass
    if add_uvs:
        add_planar_uvs_ground(mesh, points_u, stage, tile_size_m=uv_tile_size_m)
        add_normalized_ground_uvs(mesh, points_u, stage, primvar_name=mask_uv_primvar_name)
    return mesh


@dataclass
class TerrainConfig:
    lat: float
    lon: float
    pixel_size_m: float 
    aoi_length_m: float 
    aoi_width_m: float
    river_width_m: float
    carve_depth_m: float
    bank_softness_m: float 
    dem_type: str 
    ot_api_key: str 
    temp_output_dir: str = "/tmp/auspex_terrain"
    prim_path : str = "/World/Terrain"
    river_path: str = "/World/River"
    river_curve_width_m: float = 5.0
    river_curve_z_offset_m: float = 0.05
    river_curve_color: tuple = (0.1, 0.3, 0.8)
    river_debug_curves: bool = True
    edge_falloff_m: float = 0.0
    edge_falloff_power: float = 1.5
    edge_falloff_elevation_m: float | None = None
    terrain_smooth_sigma_px: float = 1.6
    ground_uv_tile_size_m: float = 3.5
    ignore_heightmap: bool = False
    origin_is_center: bool = False


def create_terrain_config_from_dict(d: dict) -> TerrainConfig:
    color = d.get("river_curve_color", (0.1, 0.3, 0.8))
    if not color:
        color = (0.1, 0.3, 0.8)
    temp_output_dir = d.get("temp_output_dir", "/tmp/auspex_terrain")
    if temp_output_dir:
        temp_output_dir = str(temp_output_dir)
        if not os.path.isabs(temp_output_dir):
            base_dir = Path(__file__).resolve().parent.parent
            temp_output_dir = str((base_dir / temp_output_dir).resolve())

    return TerrainConfig(
        lat=float(d["lat"]),
        lon=float(d["lon"]),
        pixel_size_m=float(d.get("pixel_size_m", 1.0)),
        aoi_length_m=float(d.get("aoi_length_m", 1000.0)),
        aoi_width_m=float(d.get("aoi_width_m", 1000.0)),
        river_width_m=float(d.get("river_width_m", 20.0)),
        carve_depth_m=float(d.get("carve_depth_m", 5.0)),
        bank_softness_m=float(d.get("bank_softness_m", 10.0)),
        dem_type=str(d.get("dem_type", "COP30")),
        ot_api_key=str(d.get("ot_api_key", "")),
        temp_output_dir=temp_output_dir,
        prim_path=str(d.get("prim_path", "/World/Terrain")),
        river_path=str(d.get("river_path", "/World/River")),
        river_curve_width_m=float(d.get("river_curve_width_m", d.get("river_width_m", 20.0))),
        river_curve_z_offset_m=float(d.get("river_curve_z_offset_m", 0.05)),
        river_curve_color=tuple(float(x) for x in color),
        river_debug_curves=bool(d.get("river_debug_curves", True)),
        edge_falloff_m=float(d.get("edge_falloff_m", 0.0)),
        edge_falloff_power=float(d.get("edge_falloff_power", 1.5)),
        edge_falloff_elevation_m=(None if d.get("edge_falloff_elevation_m") is None
                                  else float(d.get("edge_falloff_elevation_m"))),
        terrain_smooth_sigma_px=float(d.get("terrain_smooth_sigma_px", 1.6)),
        ground_uv_tile_size_m=float(d.get("ground_uv_tile_size_m", 3.5)),
        ignore_heightmap=bool(d.get("ignore_heightmap", False)),
        origin_is_center=bool(d.get("origin_is_center", False)),
    )


def generate_terrain(config: dict) -> None:
    raw_config = dict(config or {})
    blend_cfg = raw_config.get("ground_blend", {}) or {}
    config = create_terrain_config_from_dict(raw_config)
    utm_epsg = utm_epsg_from_lonlat(config.lon, config.lat)
    
    aoi_utm, aoi_wgs = make_aoi_polygons(config.lon, config.lat,
                                         config.aoi_length_m, config.aoi_width_m,
                                         utm_epsg)
    out_geojson = None
    rivers_clip = gpd.GeoDataFrame(geometry=[], crs=utm_epsg)
    if config.ignore_heightmap:
        warn("ignore_heightmap=true: generating flat terrain and skipping DEM download.")
        dem_utm, transform = create_flat_utm_grid(aoi_utm, config.pixel_size_m, elevation_m=0.0)
        wetness_mask = np.zeros_like(dem_utm, dtype=np.float32)
        dem_carved = dem_utm
    else:
        warn("Fetching topodata ...")
        dem_bytes = download_dem_opentopo(aoi_wgs, dem_type=config.dem_type, api_key=config.ot_api_key, cache_dir=config.temp_output_dir, use_cache=True, force_redownload=False)
        warn("Topodata fetched, reprojecting and clipping...")

        dem_utm, transform = reproject_clip_to_utm_grid(dem_bytes, utm_epsg, aoi_utm, config.pixel_size_m)

        rivers_wgs = fetch_osm_rivers(aoi_wgs)
        h, w = dem_utm.shape
        min_x = transform.c
        max_y = transform.f
        max_x = min_x + w * config.pixel_size_m
        min_y = max_y - h * config.pixel_size_m

        aoi_utm_gdf = gpd.GeoDataFrame(geometry=[box(min_x, min_y, max_x, max_y)], crs=utm_epsg)

        warn("Processing rivers...")
        if not rivers_wgs.empty:
            rivers_utm = rivers_wgs.to_crs(utm_epsg)
            rivers_utm = rivers_utm[
                rivers_utm.geometry.notnull() &
                rivers_utm.geometry.geom_type.isin(["LineString","MultiLineString"])
            ]

            # Clip to the DEM extent
            rivers_clip = gpd.clip(rivers_utm, aoi_utm_gdf)

            # Optional: drop tiny slivers after clipping
            if not rivers_clip.empty:
                rivers_clip["len_m"] = rivers_clip.length
                rivers_clip = rivers_clip[rivers_clip["len_m"] > max(3 * config.pixel_size_m, 3.0)]

            if not rivers_clip.empty:
                out_geojson = os.path.join(config.temp_output_dir, "rivers_clipped.geojson")
                rivers_clip[["geometry"]].to_file(out_geojson, driver="GeoJSON")
                warn(f"saved: {out_geojson}")
            else:
                warn("No river lines inside AOI after clip.")
        else:
            warn("No rivers returned by OSM.")
        wetness_mask = np.zeros_like(dem_utm, dtype=np.float32)
        if out_geojson and not rivers_clip.empty:
            warn("Rasterizing river mask...")
            # Use the clipped lines for the mask
            mask = rivers_to_mask(rivers_clip, utm_epsg, transform, dem_utm.shape, config.river_width_m)
            mask_soft = soften(mask, config.bank_softness_m, config.pixel_size_m)
            wetness_mask = np.clip(mask_soft, 0.0, 1.0).astype(np.float32)

            # Carve the DEM
            info("Carving...")
            dem_carved = carve(dem_utm, mask_soft, config.carve_depth_m)
        else:
            warn("Skipping river mask rasterization: no rivers to process.")
            dem_carved = dem_utm

    cell_x = float(transform.a)
    cell_y = abs(float(transform.e))
    
    Z = dem_carved  # Using carved, could also use original dem_utm if desired
    
    Z = detect_and_clean_nodata_rim(Z)
    Z = clamp_edge_outliers(Z, config.pixel_size_m)
    Z = apply_edge_falloff(
        Z,
        config.pixel_size_m,
        config.edge_falloff_m,
        power=config.edge_falloff_power,
        edge_elevation_m=config.edge_falloff_elevation_m,
    )
    if config.terrain_smooth_sigma_px > 0.0 and gaussian_filter is not None:
        # Smooth quantized DEM steps that appear as contour-like rings.
        Z = gaussian_filter(Z.astype(np.float32), sigma=float(config.terrain_smooth_sigma_px)).astype(np.float32)
    
    H_0, W_0 = Z.shape
    info(f"Final DEM size: {W_0} x {H_0} pixels")
    
    stride = auto_stride_for_budget(H_0, W_0, base_stride=1, tri_limit=None)
    if stride > 1:
        Z = Z[::stride, ::stride]
        wetness_mask = wetness_mask[::stride, ::stride]
        cell_x *= stride
        cell_y *= stride

    terrain_mask_uv_primvar = str(blend_cfg.get("mask_uv_primvar", "terrain_mask_uv"))

    if bool(blend_cfg.get("use_terrain_masks", False)):
        num_masks = max(0, len(blend_cfg.get("layers", []) or []) - 1)
        if num_masks > 0:
            masks_dir = blend_cfg.get("masks_dir")
            if masks_dir:
                masks_dir = str(masks_dir)
                if not os.path.isabs(masks_dir):
                    masks_dir = str((Path(config.temp_output_dir) / masks_dir).resolve())
            else:
                masks_dir = str((Path(config.temp_output_dir) / "terrain_blend_masks").resolve())

            name_prefix = str(blend_cfg.get("name_prefix", "terrain"))
            mask_seed = int(blend_cfg.get("seed", 0))
            masks01 = _build_terrain_driven_blend_masks(
                num_masks=num_masks,
                z_m=Z,
                wetness01=wetness_mask,
                cell_x_m=cell_x,
                cell_y_m=cell_y,
                seed=mask_seed,
            )
            mask_paths = _write_terrain_blend_masks(
                masks01,
                masks_dir,
                name_prefix=name_prefix,
                flip_y=True,
            )
            warn(f"[TerrainBlend] Terrain-driven masks saved: {len(mask_paths)} in {masks_dir}")
    
    height_raster_path = Path(config.temp_output_dir) / "terrain_height.npz"
    write_terrain_height_raster(
        height_raster_path,
        Z,
        cell_x,
        cell_y,
        config.origin_is_center,
        config.aoi_width_m,
        config.aoi_length_m,
    )

    pts_top_m, idx_top, fcnt_top = build_top_mesh_arrays(Z, cell_x, cell_y, image_top_at_positive_y=True)
    if config.origin_is_center:
        pts_top_m[:, 0] -= float(config.aoi_width_m) / 2.0
        pts_top_m[:, 1] -= float(config.aoi_length_m) / 2.0
    stage = omni.usd.get_context().get_stage()
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage) or 0.01
    units_per_meter = 1.0 / float(meters_per_unit)
    pts_top_u = pts_top_m * units_per_meter
    nrm_top = compute_vertex_normals(pts_top_u, idx_top)
    mesh_top = write_mesh(
        config.prim_path,
        pts_top_u,
        idx_top,
        fcnt_top,
        stage,
        nrm_top,
        collision=True,
        uv_tile_size_m=config.ground_uv_tile_size_m,
        mask_uv_primvar_name=terrain_mask_uv_primvar,
    )
    mesh = add_layer_weights_primvars(mesh_top, stage, pts_top_u, nrm_top, layers=3, seed=42)

    if config.river_debug_curves and config.river_path and not rivers_clip.empty:
        river_count = add_river_curves(
            stage,
            rivers_clip,
            root_path=config.river_path,
            min_x=min_x,
            min_y=min_y,
            cell_x=cell_x,
            cell_y=cell_y,
            z_grid=Z,
            units_per_meter=units_per_meter,
            width_m=config.river_curve_width_m,
            color=config.river_curve_color,
            z_offset_m=config.river_curve_z_offset_m,
            source_geojson=out_geojson,
        )
        warn(f"[River] curves created: {river_count} at {config.river_path}")
    return mesh
