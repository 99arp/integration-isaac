import _jsonnet
from dataclasses import dataclass
from typing import List, Optional, Tuple
import json
@dataclass(frozen=True)
class Glade:
    center_xy_m: Tuple[float, float]   # stage units (treated as meters)
    radius_m: float 


@dataclass
class ForestConfig:
    terrain_path: str
    root_path: str
    tree_models: List[str]
    # density per m^2
    canopy_density_per_m2: float = 0.02
    canopy_min_spacing_m: float = 4.0
    canopy_random_yaw: bool = False
    canopy_jitter_range: Tuple[float, float] = (0.85, 1.15)

    max_slope_deg: float = 89.9
    tile_target_count: int = 100_000
    oversample_factor: float = 1.6

    glades: Tuple[Glade, ...] = ()
    river_path: Optional[str] = None
    river_exclusion_dist_m: float = 10.0
    prototype_root: str = "Prototypes"
    instancer_path: str = "Instancer"


def forest_config_from_dict(d: dict) -> ForestConfig:
    if d.get("type") != "forest":
        raise ValueError(f"Expected type='forest', got {d.get('type')}")

    glades = tuple(
        Glade(center_xy_m=(float(g["center"][0]), float(g["center"][1])),
              radius_m=float(g["radius"]))
        for g in d.get("glades", [])
    )

    jitter = d.get("canopy_jitter_range_m", [0.85, 1.15])
    jitter = (float(jitter[0]), float(jitter[1]))

    return ForestConfig(
        terrain_path=d.get("terrain_path", ""),
        root_path=d.get("root_path", ""),
        canopy_density_per_m2=float(d.get("canopy_density_per_m2", 0.02)),
        canopy_min_spacing_m=float(d.get("canopy_min_spacing_m", 4.0)),
        canopy_random_yaw=bool(d.get("canopy_random_yaw", False)),
        canopy_jitter_range=jitter,
        max_slope_deg=float(d.get("max_slope_deg", 89.9)),
        tile_target_count=int(d.get("tile_target_count", 100_000)),
        oversample_factor=float(d.get("oversample_factor", 1.6)),
        river_path=d.get("river_path", None),
        river_exclusion_dist_m=float(d.get("river_exclusion_dist", 10.0)),
        glades=glades,
        tree_models=d.get("tree_models", []),
        prototype_root=d.get("prototype_root", "Prototypes"),
        instancer_path=d.get("instancer_path", "Instancer")
    )
    

def load_forest_config_jsonnet(jsonnet_file: str) -> ForestConfig:
    json_str = _jsonnet.evaluate_file(jsonnet_file)
    data = json.loads(json_str)
    return forest_config_from_dict(data)