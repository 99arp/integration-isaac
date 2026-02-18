import os
from pathlib import Path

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

        materials_cfg = config.get("ground_materials") or []
        if not materials_cfg:
            raise ValueError("config.ground_materials must contain at least one material entry.")

        material_map: dict[str, tuple[str, str]] = {}
        for i, m in enumerate(materials_cfg):
            if not isinstance(m, dict):
                raise ValueError(f"config.ground_materials[{i}] must be an object.")

            name = str(m.get("name") or "").strip()
            mdl_url = str(m.get("mdl_url") or "").strip()
            sub_id = str(m.get("sub_id") or "").strip()
            mtl_path = str(m.get("path") or m.get("mtl_path") or m.get("material_path") or "").strip()

            if not name or not mdl_url or not sub_id or not mtl_path:
                raise ValueError(
                    f"config.ground_materials[{i}] must define non-empty name/path/mdl_url/sub_id."
                )
            if name in material_map:
                raise ValueError(f"Duplicate ground material name '{name}'.")

            create_mdl_material(stage, mtl_path, mdl_url, sub_id, force_recreate=True)
            material_map[name] = (mdl_url, sub_id)

        blend_cfg = config["ground_blend"]

        layer_entries = blend_cfg.get("layers") or []
        if not layer_entries:
            raise ValueError("config.ground_blend.layers must contain at least one material name.")

        layers = []
        missing = []
        for entry in layer_entries:
            if not isinstance(entry, str):
                raise ValueError(
                    "config.ground_blend.layers must contain material names (strings) only."
                )
            pair = material_map.get(entry)
            if pair is None:
                missing.append(entry)
            else:
                layers.append(pair)

        if missing:
            available = ", ".join(sorted(material_map.keys()))
            missing_list = ", ".join(missing)
            raise ValueError(
                f"Unknown ground_blend layer name(s): {missing_list}. Available ground_materials: {available}"
            )

        provided_mask_paths = None
        num_masks = max(0, len(layers) - 1)
        if bool(blend_cfg.get("use_terrain_masks", False)) and num_masks > 0:
            base_dir = Path(__file__).resolve().parent.parent
            temp_output_dir = config.get("temp_output_dir")
            if temp_output_dir:
                temp_output_dir = str(temp_output_dir)
                if not os.path.isabs(temp_output_dir):
                    temp_output_dir = str((base_dir / temp_output_dir).resolve())

            masks_dir = blend_cfg.get("masks_dir")
            if not masks_dir:
                if temp_output_dir:
                    masks_dir = os.path.join(str(temp_output_dir), "terrain_blend_masks")
            if masks_dir and not os.path.isabs(str(masks_dir)):
                if temp_output_dir:
                    masks_dir = str((Path(temp_output_dir) / str(masks_dir)).resolve())
                else:
                    masks_dir = str((base_dir / str(masks_dir)).resolve())
            if masks_dir:
                name_prefix = str(blend_cfg.get("name_prefix", "terrain"))
                candidate = [
                    os.path.join(str(masks_dir), f"{name_prefix}_mask_{i:02d}.png")
                    for i in range(num_masks)
                ]
                missing = [p for p in candidate if not os.path.isfile(p)]
                if missing:
                    self._log(
                        f"[GroundBlend] Terrain-driven masks requested but {len(missing)} file(s) are missing. "
                        "Falling back to procedural masks."
                    )
                else:
                    provided_mask_paths = candidate
                    self._log(f"[GroundBlend] Using {len(provided_mask_paths)} terrain-driven mask(s).")

        using_provided_masks = provided_mask_paths is not None
        blender = LayeredGroundBlender(stage)
        blender.bind(
            terrain_prim_path=terrain_prim_path,
            material_path=material_path,
            layers=layers,
            uv_primvar=blend_cfg["uv_primvar"],
            mask_uv_primvar=blend_cfg.get("mask_uv_primvar", blend_cfg["uv_primvar"]),
            mask_res=int(blend_cfg["mask_res"]),
            base_freq=int(blend_cfg["base_freq"]),
            octaves=int(blend_cfg["octaves"]),
            softness=float(blend_cfg["softness"]),
            coverages=blend_cfg.get("coverages"),
            seed=int(blend_cfg["seed"]),
            mask_paths=provided_mask_paths,
            masks_dir=blend_cfg.get("masks_dir"),
            name_prefix=blend_cfg.get("name_prefix", "terrain"),
            write_displacement_volume=bool(blend_cfg.get("write_displacement_volume", True)),
            mask_randomize_uv=bool(blend_cfg.get("mask_randomize_uv", not using_provided_masks)),
            mask_macro_scale=float(blend_cfg.get("mask_macro_scale", 1.0 if using_provided_masks else 0.15)),
            layer_scales=blend_cfg.get("layer_scales"),
        )
