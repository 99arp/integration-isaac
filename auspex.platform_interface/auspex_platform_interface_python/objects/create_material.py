import omni.usd
import omni.kit.commands
import carb
from pxr import Usd, UsdShade, Sdf, UsdGeom, Gf

stage = omni.usd.get_context().get_stage()
if not stage:
    raise RuntimeError("No USD stage open")

MATERIAL_PATH = "/World/Looks/ForestFloor_OmniPBR"
GROUND_MESH   = "/World/GroundPlane/geom"

DIFF  = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_diff_4k.jpg"
ROUGH = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_rough_4k.jpg"
NORM  = "/home/qnc/Downloads/forrest_ground_01_4k.blend/textures/forrest_ground_01_nor_gl_4k.exr"

TILING = (12.0, 12.0)

def remove_prim_if_exists(path: str):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(Sdf.Path(path))

def find_shader_under_material(mat_prim):
    for p in Usd.PrimRange(mat_prim):
        if p.IsA(UsdShade.Shader):
            return UsdShade.Shader(p)
    return None

def set_input(shader: UsdShade.Shader, name: str, type_name, value):
    inp = shader.GetInput(name)
    if not inp:
        inp = shader.CreateInput(name, type_name)
    inp.Set(value)

# Make sure Looks exists
stage.DefinePrim("/World/Looks", "Scope")

# Remove old material if present (prevents weird typed-attr issues)
remove_prim_if_exists(MATERIAL_PATH)

# Create OmniPBR MDL material
ok, _ = omni.kit.commands.execute(
    "CreateMdlMaterialPrimCommand",
    mtl_url="OmniPBR.mdl",
    mtl_name="OmniPBR",
    mtl_path=MATERIAL_PATH,
    stage=stage,
)
if not ok:
    raise RuntimeError("CreateMdlMaterialPrimCommand failed")

mat_prim = stage.GetPrimAtPath(MATERIAL_PATH)
material = UsdShade.Material(mat_prim)
shader = find_shader_under_material(mat_prim)
if not shader:
    raise RuntimeError("Could not find Shader under OmniPBR material")

# Set textures (typed inputs!)
set_input(shader, "diffuse_texture", Sdf.ValueTypeNames.Asset, Sdf.AssetPath(DIFF))
set_input(shader, "reflectionroughness_texture", Sdf.ValueTypeNames.Asset, Sdf.AssetPath(ROUGH))
set_input(shader, "normalmap_texture", Sdf.ValueTypeNames.Asset, Sdf.AssetPath(NORM))

# Make roughness map actually do something (default influence is often 0)
set_input(shader, "reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float, 1.0)

# PolyHaven normal is OpenGL (nor_gl). OmniPBR default is DX-ish. This usually fixes “weird” normals:
set_input(shader, "flip_tangent_v", Sdf.ValueTypeNames.Bool, False)

# Tiling
set_input(shader, "texture_scale", Sdf.ValueTypeNames.Float2, Gf.Vec2f(float(TILING[0]), float(TILING[1])))

# Bind
prim = stage.GetPrimAtPath(GROUND_MESH)
if not prim or not prim.IsValid():
    raise RuntimeError(f"Bad ground mesh path: {GROUND_MESH}")

UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)

carb.log_warn(f"[OK] Bound OmniPBR {MATERIAL_PATH} to {GROUND_MESH}. Switch viewport renderer to RTX Real-Time if you don't see it.")
