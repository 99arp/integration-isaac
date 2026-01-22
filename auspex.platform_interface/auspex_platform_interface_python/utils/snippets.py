# Paste this into Isaac Sim / Omniverse Kit "Script Editor" and hit Run.
# It will print the list of material subIdentifiers inside Leaves.mdl
# (these are the strings you pass as mtl_name/sub_id to CreateMdlMaterialPrimCommand)

import os
import tempfile
import urllib.request

LEAVES_MDL_URL ="https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate.mdl"


def _try_download(url: str) -> str:
    """Download MDL to a temp file and return local path."""
    tmp_dir = os.path.join(tempfile.gettempdir(), "isaac_mdl_cache")
    os.makedirs(tmp_dir, exist_ok=True)
    local_path = os.path.join(tmp_dir, os.path.basename(url.split("?")[0]) or "module.mdl")
    urllib.request.urlretrieve(url, local_path)
    return local_path


def list_mdl_materials(mdl_url: str):
    """
    Returns a list of material names (subIdentifiers) exported by an MDL module.
    """
    try:
        import omni.mdl.neuraylib as neuraylib
        import omni.mdl.pymdlsdk as pymdlsdk
    except Exception as e:
        print("[ERROR] Could not import omni.mdl.neuraylib / omni.mdl.pymdlsdk.")
        print("Make sure the MDL/neuraylib extensions are enabled in Extension Manager.")
        raise

    ov = neuraylib.get_neuraylib()

    def _load_from_identifier(identifier: str):
        ov_module = ov.createMdlModule(identifier)
        if not ov_module or not ov_module.valid():
            return None

        trans_handle = ov.createReadingTransaction()
        if not trans_handle:
            ov.destroyMdlModule(ov_module)
            raise RuntimeError("createReadingTransaction() failed")

        transaction = pymdlsdk.attach_itransaction(trans_handle)
        try:
            module = transaction.access_as(pymdlsdk.IModule, ov_module.dbName)
            if not module:
                return None

            names = []
            for i in range(module.get_material_count()):
                def_db_name = module.get_material(i)
                definition = transaction.access_as(pymdlsdk.IFunction_definition, def_db_name)
                if definition:
                    # This is the "subIdentifier" you want (e.g. "Leaves_Dry", etc.)
                    names.append(definition.get_mdl_simple_name())
            return names
        finally:
            ov.destroyMdlModule(ov_module)

    # 1) Try loading directly (sometimes works, depending on resolver)
    names = _load_from_identifier(mdl_url)
    if names:
        return sorted(set(names))

    # 2) Download URL -> load local file
    try_urls = [mdl_url]
    # common S3 variant
    if "s3-us-west-2.amazonaws.com" in mdl_url:
        try_urls.append(mdl_url.replace("s3-us-west-2.amazonaws.com", "s3.us-west-2.amazonaws.com"))

    last_err = None
    for u in try_urls:
        try:
            local = _try_download(u)
            names = _load_from_identifier(local)
            if names:
                return sorted(set(names))
        except Exception as e:
            last_err = e

    raise RuntimeError(f"Failed to load MDL and list materials. Last error: {last_err}")


# ---- run ----
print("[MDL] Listing materials inside:", LEAVES_MDL_URL)
sub_ids = list_mdl_materials(LEAVES_MDL_URL)
print(f"[MDL] Found {len(sub_ids)} material(s):")
for i, s in enumerate(sub_ids):
    print(f"  {i:02d}  {s}")

print("\nUse one of those strings as sub_id/mtl_name, e.g.:")
print('  create_mdl_material(stage, "/World/Looks/Leaves", LEAVES_MDL_URL, "<ONE_OF_THE_NAMES_ABOVE>")')


# layered_ground_blend.py
# Paste into Isaac Sim Script Editor and run.

import os
import tempfile
import numpy as np

import omni
from pxr import Sdf, UsdShade, UsdGeom


# ----------------------------
# Fast-ish organic mask generator (value-noise fBm -> thresholded "islands")
# ----------------------------

def _fade(t):
    # Perlin fade curve
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

def _lerp(a, b, t):
    return a + t * (b - a)

def _out(shader: UsdShade.Shader, name: str, type_name):
    o = shader.GetOutput(name)
    if not o:
        o = shader.CreateOutput(name, type_name)
    return o


def _value_noise_2d(res: int, freq: int, rng: np.random.Generator) -> np.ndarray:
    """
    Tileable-ish value noise. Returns [0..1], shape (res,res)
    """
    freq = max(1, int(freq))
    g = rng.random((freq + 1, freq + 1), dtype=np.float32)
    # tile edges
    g[-1, :] = g[0, :]
    g[:, -1] = g[:, 0]

    xs = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)
    ys = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)

    xi = xs.astype(np.int32)
    yi = ys.astype(np.int32)

    xf = xs - xi
    yf = ys - yi

    u = _fade(xf)[None, :]         # (1,res)
    v = _fade(yf)[:, None]         # (res,1)

    x0 = xi
    x1 = (xi + 1)
    y0 = yi
    y1 = (yi + 1)

    # gather 4 corners for each pixel (broadcasted)
    g00 = g[np.ix_(y0, x0)]
    g10 = g[np.ix_(y0, x1)]
    g01 = g[np.ix_(y1, x0)]
    g11 = g[np.ix_(y1, x1)]

    nx0 = _lerp(g00, g10, u)
    nx1 = _lerp(g01, g11, u)
    nxy = _lerp(nx0, nx1, v)
    return nxy

def _fbm(res: int, base_freq: int, octaves: int, seed: int, lacunarity: float = 2.0, gain: float = 0.5) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((res, res), dtype=np.float32)
    amp = 1.0
    amp_sum = 0.0
    freq = float(base_freq)

    for _ in range(int(octaves)):
        out += amp * _value_noise_2d(res, int(freq), rng)
        amp_sum += amp
        amp *= gain
        freq *= lacunarity

    out /= max(1e-8, amp_sum)
    return out

def _make_islands_mask(noise01: np.ndarray, coverage: float, softness: float) -> np.ndarray:
    """
    Convert noise -> "patches": mostly 0 with organic blobs near 1.
    coverage ~ fraction of area that becomes '1-ish'.
    softness controls edge width in noise-space.
    """
    coverage = float(np.clip(coverage, 0.01, 0.99))
    softness = float(max(1e-4, softness))

    thr = np.quantile(noise01, 1.0 - coverage)
    # ramp up around threshold => soft boundaries
    m = (noise01 - thr) / softness
    m = np.clip(m, 0.0, 1.0)
    return m

def _write_grayscale_png(path: str, mask01: np.ndarray):
    """
    Fast write. Uses Pillow if available; falls back to imageio if needed.
    """
    mask8 = (np.clip(mask01, 0.0, 1.0) * 255.0).astype(np.uint8)

    try:
        from PIL import Image
        Image.fromarray(mask8, mode="L").save(path)
    except Exception:
        import imageio.v2 as imageio
        imageio.imwrite(path, mask8)
        
def _get_or_create_output(shader: UsdShade.Shader, name: str, type_name: Sdf.ValueTypeName) -> UsdShade.Output:
    out = shader.GetOutput(name)
    if not out:
        out = shader.CreateOutput(name, type_name)
    return out

def _connect(inp: UsdShade.Input, src_shader: UsdShade.Shader, src_out_name: str, src_out_type: Sdf.ValueTypeName):
    src_out = _get_or_create_output(src_shader, src_out_name, src_out_type)
    inp.ConnectToSource(src_out)

def generate_blend_masks(
    out_dir: str,
    name_prefix: str,
    num_masks: int,
    res: int = 1024,
    base_freq: int = 6,
    octaves: int = 5,
    coverages=None,
    softness: float = 0.08,
    seed: int = 0,
):
    """
    Returns list of file paths (len = num_masks), each a grayscale PNG.
    These are intended to be used as weights for chained blends.
    """
    os.makedirs(out_dir, exist_ok=True)

    if coverages is None:
        # default: first overlays bigger, later overlays smaller
        coverages = []
        c = 0.35
        for _ in range(num_masks):
            coverages.append(c)
            c *= 0.6
    if len(coverages) != num_masks:
        raise ValueError(f"coverages must be len {num_masks}, got {len(coverages)}")

    paths = []
    for i in range(num_masks):
        n = _fbm(res=res, base_freq=base_freq, octaves=octaves, seed=seed + i * 1337)
        m = _make_islands_mask(n, coverage=float(coverages[i]), softness=softness)

        p = os.path.join(out_dir, f"{name_prefix}_mask_{i:02d}.png")
        _write_grayscale_png(p, m)
        paths.append(p)

    return paths


# ----------------------------
# MDL graph builder: Surface Blender chain + mask lookups
# ----------------------------

def _make_mdl_shader(stage, shader_path: Sdf.Path, mdl_url: str, sub_id: str) -> UsdShade.Shader:
    sh = UsdShade.Shader.Define(stage, shader_path)
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset(mdl_url, "mdl")
    sh.SetSourceAssetSubIdentifier(sub_id, "mdl")
    return sh

def create_layered_ground_material_mdl(
    stage,
    material_path: str,
    layers,  # list[(mdl_url, sub_id)]
    mask_paths,  # list[str], length = len(layers)-1
    uv_primvar: str = "st",
) -> UsdShade.Material:
    """
    Build:
      layer0 --\
               blend0(weight=mask0) --\
      layer1 --/                    blend1(weight=mask1) -- ...
      layer2 -----------------------/
    Using:
      Surface Blender: core_definitions::blend (params base, blend, weight) :contentReference[oaicite:3]{index=3}
      Texture Lookup Float: support_definitions::lookup_float (params tex, coord, ...) :contentReference[oaicite:4]{index=4}
    """
    if len(layers) < 2:
        raise ValueError("Need at least 2 layers to blend.")
    if len(mask_paths) != len(layers) - 1:
        raise ValueError("mask_paths must be exactly len(layers)-1")

    mtl_path = Sdf.Path(material_path)
    mtl = UsdShade.Material.Define(stage, mtl_path)

    # Read UVs from primvar "st"
    st_reader = UsdShade.Shader.Define(stage, mtl_path.AppendPath("_stReader"))
    st_reader.CreateIdAttr("UsdPrimvarReader_float2")
    st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set(uv_primvar)
    # output is "result"

    # Create layer shaders (as nodes inside THIS material graph)
    layer_nodes = []
    for i, (mdl_url, sub_id) in enumerate(layers):
        sh = _make_mdl_shader(stage, mtl_path.AppendPath(f"Layer_{i:02d}"), mdl_url, sub_id)
        layer_nodes.append(sh)

    # Chain blends
    prev_material_out = layer_nodes[0]

    for i in range(1, len(layers)):
        # Mask lookup (float)
        lookup = _make_mdl_shader(
            stage,
            mtl_path.AppendPath(f"MaskLookup_{i-1:02d}"),
            "support_definitions.mdl",
            "lookup_float",
        )
        lookup.CreateInput("tex", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(mask_paths[i - 1]))
        lookup.CreateInput("coord", Sdf.ValueTypeNames.Float2).ConnectToSource(st_reader, "result")
        # (wrap/crop left at defaults)

        # Surface Blender
        blend = _make_mdl_shader(
            stage,
            mtl_path.AppendPath(f"Blend_{i-1:02d}"),
            "core_definitions.mdl",
            "blend",
        )
        # base/blend are MDL 'material' types; Token works for connections in practice.
        blend.CreateInput("base", Sdf.ValueTypeNames.Token).ConnectToSource(prev_material_out, "out")
        blend.CreateInput("blend", Sdf.ValueTypeNames.Token).ConnectToSource(layer_nodes[i], "out")
        blend.CreateInput("weight", Sdf.ValueTypeNames.Float).ConnectToSource(lookup, "out")

        prev_material_out = blend

    # Hook final to material outputs (MDL renderContext)
    mtl.CreateSurfaceOutput("mdl").ConnectToSource(prev_material_out, "out")
    # (Optional but common)
    mtl.CreateDisplacementOutput("mdl").ConnectToSource(prev_material_out, "out")
    mtl.CreateVolumeOutput("mdl").ConnectToSource(prev_material_out, "out")

    return mtl


def bind_mdl_material(prim, material: UsdShade.Material):
    UsdShade.MaterialBindingAPI(prim).Bind(material)


# ----------------------------
# One-call helper: takes ANY number of layers and binds
# ----------------------------

def bind_layered_ground_material(
    stage,
    terrain_prim_path: str,
    looks_material_path: str,
    *layer_specs,  # each: (mdl_url, sub_id)
    mask_res: int = 1024,
    base_freq: int = 6,
    octaves: int = 5,
    softness: float = 0.08,
    coverages=None,
    seed: int = 0,
    uv_primvar: str = "st",
):
    """
    Example:
      bind_layered_ground_material(
        stage,
        "/World/Map/Terrain",
        "/World/Looks/TerrainBlend",
        (mulch_mdl, "Mulch_Dry"),
        (mulch_mdl, "Mulch_Wet"),
        (leaves_mdl, "Ground_Leaves"),
        mask_res=1024,
        coverages=[0.25, 0.10],  # len = layers-1
      )
    """
    layers = list(layer_specs)
    if len(layers) < 2:
        raise ValueError("Pass at least 2 layers (mdl_url, sub_id).")

    # Generate N-1 masks
    tmp_dir = os.path.join(tempfile.gettempdir(), "isaac_ground_blend_masks")
    masks = generate_blend_masks(
        out_dir=tmp_dir,
        name_prefix="terrain",
        num_masks=len(layers) - 1,
        res=mask_res,
        base_freq=base_freq,
        octaves=octaves,
        coverages=coverages,
        softness=softness,
        seed=seed,
    )

    mtl = create_layered_ground_material_mdl(
        stage=stage,
        material_path=looks_material_path,
        layers=layers,
        mask_paths=masks,
        uv_primvar=uv_primvar,
    )

    terrain_prim = stage.GetPrimAtPath(terrain_prim_path)
    if not terrain_prim.IsValid():
        raise RuntimeError(f"Invalid prim: {terrain_prim_path}")

    bind_mdl_material(terrain_prim, mtl)
    return mtl



ctx = omni.usd.get_context()
stage = ctx.get_stage()

mulch_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"
leaves_mdl = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Leaves.mdl"

bind_layered_ground_material(
    stage,
    "/World/Map/Terrain",
    "/World/Looks/TerrainBlend",
    (mulch_mdl, "Mulch_Dry"),
    (mulch_mdl, "Mulch_Wet"),
    (leaves_mdl, "Ground_Leaves"),  # <-- if this sub_id is wrong, see note below
    mask_res=1024,
    base_freq=6,        # smaller => bigger patches; bigger => smaller patches
    octaves=5,
    softness=0.08,      # bigger => softer transitions
    coverages=[0.28, 0.12],
    seed=42,
)


# layered_ground_blend.py
# Paste into Isaac Sim Script Editor and run.

import os
import tempfile
import numpy as np

import omni
from pxr import Sdf, UsdShade, UsdGeom


# ----------------------------
# Fast-ish organic mask generator (value-noise fBm -> thresholded "islands")
# ----------------------------

def _fade(t):
    # Perlin fade curve
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

def _lerp(a, b, t):
    return a + t * (b - a)

def _value_noise_2d(res: int, freq: int, rng: np.random.Generator) -> np.ndarray:
    """
    Tileable-ish value noise. Returns [0..1], shape (res,res)
    """
    freq = max(1, int(freq))
    g = rng.random((freq + 1, freq + 1), dtype=np.float32)
    # tile edges
    g[-1, :] = g[0, :]
    g[:, -1] = g[:, 0]

    xs = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)
    ys = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)

    xi = xs.astype(np.int32)
    yi = ys.astype(np.int32)

    xf = xs - xi
    yf = ys - yi

    u = _fade(xf)[None, :]         # (1,res)
    v = _fade(yf)[:, None]         # (res,1)

    x0 = xi
    x1 = (xi + 1)
    y0 = yi
    y1 = (yi + 1)

    # gather 4 corners for each pixel (broadcasted)
    g00 = g[np.ix_(y0, x0)]
    g10 = g[np.ix_(y0, x1)]
    g01 = g[np.ix_(y1, x0)]
    g11 = g[np.ix_(y1, x1)]

    nx0 = _lerp(g00, g10, u)
    nx1 = _lerp(g01, g11, u)
    nxy = _lerp(nx0, nx1, v)
    return nxy

def _fbm(res: int, base_freq: int, octaves: int, seed: int, lacunarity: float = 2.0, gain: float = 0.5) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((res, res), dtype=np.float32)
    amp = 1.0
    amp_sum = 0.0
    freq = float(base_freq)

    for _ in range(int(octaves)):
        out += amp * _value_noise_2d(res, int(freq), rng)
        amp_sum += amp
        amp *= gain
        freq *= lacunarity

    out /= max(1e-8, amp_sum)
    return out

def _make_islands_mask(noise01: np.ndarray, coverage: float, softness: float) -> np.ndarray:
    """
    Convert noise -> "patches": mostly 0 with organic blobs near 1.
    coverage ~ fraction of area that becomes '1-ish'.
    softness controls edge width in noise-space.
    """
    coverage = float(np.clip(coverage, 0.01, 0.99))
    softness = float(max(1e-4, softness))

    thr = np.quantile(noise01, 1.0 - coverage)
    # ramp up around threshold => soft boundaries
    m = (noise01 - thr) / softness
    m = np.clip(m, 0.0, 1.0)
    return m

def _write_grayscale_png(path: str, mask01: np.ndarray):
    """
    Fast write. Uses Pillow if available; falls back to imageio if needed.
    """
    mask8 = (np.clip(mask01, 0.0, 1.0) * 255.0).astype(np.uint8)

    try:
        from PIL import Image
        Image.fromarray(mask8, mode="L").save(path)
    except Exception:
        import imageio.v2 as imageio
        imageio.imwrite(path, mask8)

def generate_blend_masks(
    out_dir: str,
    name_prefix: str,
    num_masks: int,
    res: int = 1024,
    base_freq: int = 6,
    octaves: int = 5,
    coverages=None,
    softness: float = 0.08,
    seed: int = 0,
):
    """
    Returns list of file paths (len = num_masks), each a grayscale PNG.
    These are intended to be used as weights for chained blends.
    """
    os.makedirs(out_dir, exist_ok=True)

    if coverages is None:
        # default: first overlays bigger, later overlays smaller
        coverages = []
        c = 0.35
        for _ in range(num_masks):
            coverages.append(c)
            c *= 0.6
    if len(coverages) != num_masks:
        raise ValueError(f"coverages must be len {num_masks}, got {len(coverages)}")

    paths = []
    for i in range(num_masks):
        n = _fbm(res=res, base_freq=base_freq, octaves=octaves, seed=seed + i * 1337)
        m = _make_islands_mask(n, coverage=float(coverages[i]), softness=softness)

        p = os.path.join(out_dir, f"{name_prefix}_mask_{i:02d}.png")
        _write_grayscale_png(p, m)
        paths.append(p)

    return paths


# ----------------------------
# MDL graph builder: Surface Blender chain + mask lookups
# ----------------------------

def _make_mdl_shader(stage, shader_path: Sdf.Path, mdl_url: str, sub_id: str) -> UsdShade.Shader:
    sh = UsdShade.Shader.Define(stage, shader_path)
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset(mdl_url, "mdl")
    sh.SetSourceAssetSubIdentifier(sub_id, "mdl")
    return sh
def create_layered_ground_material_mdl(stage, material_path, layers, mask_paths, uv_primvar="st") -> UsdShade.Material:
    if len(layers) < 2:
        raise ValueError("Need at least 2 layers to blend.")
    if len(mask_paths) != len(layers) - 1:
        raise ValueError("mask_paths must be exactly len(layers)-1")

    mtl_path = Sdf.Path(material_path)
    mtl = UsdShade.Material.Define(stage, mtl_path)

    # UV reader: output "result" is Float2
    st_reader = UsdShade.Shader.Define(stage, mtl_path.AppendPath("_stReader"))
    st_reader.CreateIdAttr("UsdPrimvarReader_float2")
    st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set(uv_primvar)
    _get_or_create_output(st_reader, "result", Sdf.ValueTypeNames.Float2)

    # Layer nodes: output "out" treated as Token (MDL material handle)
    layer_nodes = []
    for i, (mdl_url, sub_id) in enumerate(layers):
        sh = _make_mdl_shader(stage, mtl_path.AppendPath(f"Layer_{i:02d}"), mdl_url, sub_id)
        _get_or_create_output(sh, "out", Sdf.ValueTypeNames.Token)
        layer_nodes.append(sh)

    prev = layer_nodes[0]

    for i in range(1, len(layers)):
        # Mask lookup: out is Float
        lookup = _make_mdl_shader(
            stage,
            mtl_path.AppendPath(f"MaskLookup_{i-1:02d}"),
            "support_definitions.mdl",
            "lookup_float",
        )
        lookup.CreateInput("tex", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(mask_paths[i - 1]))

        coord_in = lookup.CreateInput("coord", Sdf.ValueTypeNames.Float2)
        _connect(coord_in, st_reader, "result", Sdf.ValueTypeNames.Float2)

        _get_or_create_output(lookup, "out", Sdf.ValueTypeNames.Float)

        # Blend node: out is Token
        blend = _make_mdl_shader(
            stage,
            mtl_path.AppendPath(f"Blend_{i-1:02d}"),
            "core_definitions.mdl",
            "blend",
        )

        base_in  = blend.CreateInput("base",  Sdf.ValueTypeNames.Token)
        blend_in = blend.CreateInput("blend", Sdf.ValueTypeNames.Token)
        w_in     = blend.CreateInput("weight", Sdf.ValueTypeNames.Float)

        _connect(base_in,  prev,          "out", Sdf.ValueTypeNames.Token)
        _connect(blend_in, layer_nodes[i],"out", Sdf.ValueTypeNames.Token)
        _connect(w_in,     lookup,        "out", Sdf.ValueTypeNames.Float)

        _get_or_create_output(blend, "out", Sdf.ValueTypeNames.Token)
        prev = blend

    # Material output is Token in "mdl" renderContext
    surf = mtl.CreateSurfaceOutput("mdl")
    surf.ConnectToSource(_get_or_create_output(prev, "out", Sdf.ValueTypeNames.Token))

    return mtl


def bind_mdl_material(prim, material: UsdShade.Material):
    UsdShade.MaterialBindingAPI(prim).Bind(material)


# ----------------------------
# One-call helper: takes ANY number of layers and binds
# ----------------------------

def bind_layered_ground_material(
    stage,
    terrain_prim_path: str,
    looks_material_path: str,
    *layer_specs,  # each: (mdl_url, sub_id)
    mask_res: int = 1024,
    base_freq: int = 6,
    octaves: int = 5,
    softness: float = 0.08,
    coverages=None,
    seed: int = 0,
    uv_primvar: str = "st",
):
    """
    Example:
      bind_layered_ground_material(
        stage,
        "/World/Map/Terrain",
        "/World/Looks/TerrainBlend",
        (mulch_mdl, "Mulch_Dry"),
        (mulch_mdl, "Mulch_Wet"),
        (leaves_mdl, "Ground_Leaves"),
        mask_res=1024,
        coverages=[0.25, 0.10],  # len = layers-1
      )
    """
    layers = list(layer_specs)
    if len(layers) < 2:
        raise ValueError("Pass at least 2 layers (mdl_url, sub_id).")

    # Generate N-1 masks
    tmp_dir = os.path.join(tempfile.gettempdir(), "isaac_ground_blend_masks")
    masks = generate_blend_masks(
        out_dir=tmp_dir,
        name_prefix="terrain",
        num_masks=len(layers) - 1,
        res=mask_res,
        base_freq=base_freq,
        octaves=octaves,
        coverages=coverages,
        softness=softness,
        seed=seed,
    )

    mtl = create_layered_ground_material_mdl(
        stage=stage,
        material_path=looks_material_path,
        layers=layers,
        mask_paths=masks,
        uv_primvar=uv_primvar,
    )

    terrain_prim = stage.GetPrimAtPath(terrain_prim_path)
    if not terrain_prim.IsValid():
        raise RuntimeError(f"Invalid prim: {terrain_prim_path}")

    bind_mdl_material(terrain_prim, mtl)
    return mtl


# ----------------------------
# QUICK TEST (edit paths + sub_ids)
# ----------------------------
if __name__ == "__main__":
    ctx = omni.usd.get_context()
    stage = ctx.get_stage()

    mulch_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"
    leaves_mdl = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Leaves.mdl"

    bind_layered_ground_material(
        stage,
        "/World/Map/Terrain",
        "/World/Looks/TerrainBlend",
        (mulch_mdl, "Mulch_Dry"),
        (mulch_mdl, "Mulch_Wet"),
        (leaves_mdl, "Ground_Leaves"),  # <-- if this sub_id is wrong, see note below
        mask_res=1024,
        base_freq=6,        # smaller => bigger patches; bigger => smaller patches
        octaves=5,
        softness=0.08,      # bigger => softer transitions
        coverages=[0.28, 0.12],
        seed=42,
    )
