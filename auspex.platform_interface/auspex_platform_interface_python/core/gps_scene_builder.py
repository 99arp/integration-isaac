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

        terrain_prim_path = config["prim_path"]
        material_path = config["material_path"]

        self._log("Generating terrain...")
        generate_terrain(config)
        lat = config["lat"]
        lon = config["lon"]
        self._log(f"Loaded GPS scene with latitude: {lat}, longitude: {lon}")

        materials_cfg = config["ground_materials"]

        material_map = {}
        for m in materials_cfg:
            mdl_url = m.get("mdl_url")
            sub_id = m.get("sub_id")
            mtl_path = m.get("path") or m.get("mtl_path") or m.get("material_path")
            name = m.get("name")
            create_mdl_material(stage, mtl_path, mdl_url, sub_id)
            if name:
                material_map[name] = (mdl_url, sub_id)

        blend_cfg = config["ground_blend"]

        layer_entries = blend_cfg["layers"]

        layers = []
        for entry in layer_entries:
            if isinstance(entry, (list, tuple)) and len(entry) >= 2:
                layers.append((entry[0], entry[1]))
                continue
            if isinstance(entry, str) and entry in material_map:
                layers.append(material_map[entry])
                continue
            if isinstance(entry, dict):
                if "material" in entry and entry["material"] in material_map:
                    layers.append(material_map[entry["material"]])
                    continue
                mdl_url = entry.get("mdl_url")
                sub_id = entry.get("sub_id")
                if mdl_url and sub_id:
                    layers.append((mdl_url, sub_id))

        blender = LayeredGroundBlender(stage)
        blender.bind(
            terrain_prim_path=terrain_prim_path,
            material_path=material_path,
            layers=layers,
            uv_primvar=blend_cfg["uv_primvar"],
            mask_res=int(blend_cfg["mask_res"]),
            base_freq=int(blend_cfg["base_freq"]),
            octaves=int(blend_cfg["octaves"]),
            softness=float(blend_cfg["softness"]),
            coverages=blend_cfg.get("coverages"),
            seed=int(blend_cfg["seed"]),
            masks_dir=blend_cfg.get("masks_dir"),
            name_prefix=blend_cfg.get("name_prefix", "terrain"),
            write_displacement_volume=bool(blend_cfg.get("write_displacement_volume", True)),
            mask_macro_scale=float(blend_cfg.get("mask_macro_scale", 0.15)),
            layer_scales=blend_cfg.get("layer_scales"),
        )
