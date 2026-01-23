from ..objects.terrain import generate_terrain
from ..utils.terminal_logger import warn
from .blended_material import LayeredGroundBlender
from .materials import create_mdl_material


class GPSSceneBuilder:
    """Builds a GPS-based terrain scene (terrain + blended ground materials)."""

    def __init__(self, log=warn):
        self._log = log

    def build(self, stage, config: dict) -> None:
        if not stage:
            raise RuntimeError("No USD stage open")

        terrain_prim_path = config.get("prim_path", "/World/Terrain")
        material_path = config.get("material_path", "/World/Looks/TerrainMaterial")

        self._log("Generating terrain...")
        generate_terrain(config)
        self._log(f"Loaded GPS scene with latitude: {config.get('latitude')}, longitude: {config.get('longitude')}")

        mulch_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"
        leaves_mdl = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl"

        create_mdl_material(stage, "/World/Looks/MulchDry", mulch_mdl, "Mulch_Dry")
        create_mdl_material(stage, "/World/Looks/MulchWet", mulch_mdl, "Mulch_Wet")
        create_mdl_material(stage, "/World/Looks/MulchSun", mulch_mdl, "Mulch_Sun")
        create_mdl_material(stage, "/World/Looks/Leaves", leaves_mdl, "ground_leaves_green")

        blender = LayeredGroundBlender(stage)
        blender.bind(
            terrain_prim_path=terrain_prim_path,
            material_path=material_path,
            layers=[
                (leaves_mdl, "Ground_Aggregate_Heavy_Moss"),
                (mulch_mdl, "Mulch_Dry"),
                (leaves_mdl, "Ground_Aggregate_Slightly_Mossy"),
                (leaves_mdl, "Ground_Aggregate_Exposed"),
            ],
            uv_primvar="st",
            mask_res=1024,
            base_freq=6,
            octaves=5,
            softness=0.08,
            coverages=[0.28, 0.12, 0.12],
            seed=42,
        )
