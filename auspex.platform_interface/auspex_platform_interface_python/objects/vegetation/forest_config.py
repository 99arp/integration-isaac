import _jsonnet
from dataclasses import dataclass, field
import json
import math
from typing import Any, List, Optional, Tuple
@dataclass(frozen=True)
class Glade:
    center_xy_m: Tuple[float, float]   # stage units (treated as meters)
    radius_m: float 


@dataclass(frozen=True)
class Pond:
    center_xy_m: Tuple[float, float]   # stage units (treated as meters)
    radius_m: float 


@dataclass
class ForestConfig:
    terrain_path: str
    root_path: str
    tree_models: List[str]
    grass_models: List[str] = field(default_factory=list)
    # density per m^2
    canopy_density_per_m2: float = 0.02
    canopy_min_spacing_m: float = 4.0
    canopy_random_yaw: bool = False
    canopy_jitter_range: Tuple[float, float] = (0.85, 1.15)

    max_slope_deg: float = 89.9
    tile_target_count: int = 100_000
    oversample_factor: float = 1.6

    glades: Tuple[Glade, ...] = ()
    ponds: Tuple[Pond, ...] = ()
    river_path: Optional[str] = None
    river_exclusion_dist_m: float = 10.0
    prototype_root: str = "Prototypes"
    instancer_path: str = "Instancer"
    glade_grass_ring_width_m: float = 0.0
    glade_grass_density_per_m2: float = 0.2
    glade_grass_min_spacing_m: float = 0.4
    glade_grass_random_yaw: bool = True
    glade_grass_jitter_range: Tuple[float, float] = (0.7, 1.2)
    glade_grass_max_instances: int = 5000
    glade_grass_prototype_root: str = "GladeGrassPrototypes"
    glade_grass_instancer_path: str = "GladeGrassInstancer"
    glade_material_mdl_url: str = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"
    glade_material_sub_id: str = "Mulch_Wet"
    glade_material_path: str = "/World/Looks/GladeMulchWet"
    glade_use_discs: bool = False
    glade_disc_height_m: float = 0.02
    disc_z_offset_m: float = 0.01
    pond_material_mdl_url: str = ""
    pond_material_sub_id: str = ""
    pond_material_path: str = "/World/Looks/PondWater"
    pond_material_color: Tuple[float, float, float] = (0.1, 0.3, 0.6)
    pond_material_opacity: float = 0.6
    pond_material_roughness: float = 0.05
    pond_material_ior: float = 1.33
    pond_grass_ring_width_m: float = 0.0
    pond_grass_density_per_m2: float = 0.2
    pond_grass_ring_count: int = 0
    pond_use_discs: bool = False
    pond_disc_height_m: float = 0.02
    pond_grass_min_spacing_m: float = 0.4
    pond_grass_random_yaw: bool = True
    pond_grass_jitter_range: Tuple[float, float] = (0.7, 1.2)
    pond_grass_max_instances: int = 5000
    pond_grass_prototype_root: str = "PondGrassPrototypes"
    pond_grass_instancer_path: str = "PondGrassInstancer"
    pond_grass_models: List[str] = field(default_factory=list)
    grass_density_per_m2: float = 0.0
    grass_min_spacing_m: float = 0.5
    grass_random_yaw: bool = True
    grass_jitter_range: Tuple[float, float] = (0.7, 1.2)
    grass_max_instances: int = 12000
    grass_prototype_root: str = "GrassPrototypes"
    grass_instancer_path: str = "GrassInstancer"
    shrubs_models: List[str] = field(default_factory=list)
    shrubs_density_per_m2: float = 0.0
    shrubs_min_spacing_m: float = 1.5
    shrubs_random_yaw: bool = True
    shrubs_jitter_range: Tuple[float, float] = (0.8, 1.3)
    shrubs_max_instances: int = 4000
    shrubs_prototype_root: str = "ShrubPrototypes"
    shrubs_instancer_path: str = "ShrubInstancer"
    debris_models: List[str] = field(default_factory=list)
    debris_cluster_density_per_m2: float = 0.0006
    debris_cluster_radius_m: float = 2.0
    debris_cluster_size_range: Tuple[int, int] = (3, 8)
    debris_min_spacing_m: float = 0.25
    debris_random_yaw: bool = True
    debris_jitter_range: Tuple[float, float] = (0.8, 1.2)
    debris_max_clusters: int = 500
    debris_max_instances: int = 3000
    debris_prototype_root: str = "DebrisPrototypes"
    debris_instancer_path: str = "DebrisInstancer"
    debris_scale_multiplier: float = 1.0


def forest_config_from_dict(d: dict, geo_converter=None) -> ForestConfig:
    if d.get("type") != "forest":
        raise ValueError(f"Expected type='forest', got {d.get('type')}")

    def _require_finite(value: Any, label: str) -> float:
        try:
            f = float(value)
        except Exception as exc:
            raise ValueError(f"[ForestConfig] {label} must be numeric, got {value!r}") from exc
        if not math.isfinite(f):
            raise ValueError(f"[ForestConfig] {label} must be finite, got {f!r}")
        return f

    def _gps_entry_to_local(entry: dict) -> tuple[tuple[float, float], float]:
        if "lat" in entry and "lon" in entry:
            lat = _require_finite(entry["lat"], "glade/pond lat")
            lon = _require_finite(entry["lon"], "glade/pond lon")
        elif "center" in entry:
            center = entry["center"] or {}
            lat = _require_finite(center["lat"], "glade/pond center.lat")
            lon = _require_finite(center["lon"], "glade/pond center.lon")
        else:
            raise ValueError("GPS entry missing lat/lon")
        radius = entry.get("radius_m", entry.get("radius"))
        if radius is None:
            raise ValueError("GPS entry missing radius_m")
        radius = _require_finite(radius, "glade/pond radius_m")
        if geo_converter is None:
            raise ValueError("geo_converter required for GPS glades/ponds")
        p = geo_converter.gps_to_terrain(lat, lon, 0.0)
        try:
            x = float(p[0])
            y = float(p[1])
        except Exception as exc:
            raise ValueError(f"[ForestConfig] gps_to_terrain returned invalid data: {p!r}") from exc
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(
                "[ForestConfig] gps_to_terrain produced non-finite coordinates: "
                f"({x!r}, {y!r})"
            )
        return (x, y), radius

    glades_in = d.get("glades", [])
    ponds_in = d.get("ponds", [])

    if (not glades_in) and d.get("glades_gps"):
        glades_in = []
        for g in d.get("glades_gps", []):
            center_xy, radius = _gps_entry_to_local(g)
            glades_in.append({"center": center_xy, "radius": radius})

    if (not ponds_in) and d.get("ponds_gps"):
        ponds_in = []
        for p in d.get("ponds_gps", []):
            center_xy, radius = _gps_entry_to_local(p)
            ponds_in.append({"center": center_xy, "radius": radius})

    glades = tuple(
        Glade(center_xy_m=(float(g["center"][0]), float(g["center"][1])),
              radius_m=float(g["radius"]))
        for g in glades_in
    )
    ponds = tuple(
        Pond(center_xy_m=(float(p["center"][0]), float(p["center"][1])),
             radius_m=float(p["radius"]))
        for p in ponds_in
    )

    jitter = d.get("canopy_jitter_range_m", [0.85, 1.15])
    jitter = (float(jitter[0]), float(jitter[1]))

    pond_color = d.get("pond_material_color", (0.1, 0.3, 0.6))
    if not pond_color:
        pond_color = (0.1, 0.3, 0.6)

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
        ponds=ponds,
        tree_models=d.get("tree_models", []),
        grass_models=d.get("grass_models", []),
        prototype_root=d.get("prototype_root", "Prototypes"),
        instancer_path=d.get("instancer_path", "Instancer"),
        glade_grass_ring_width_m=float(d.get("glade_grass_ring_width_m", 0.0)),
        glade_grass_density_per_m2=float(d.get("glade_grass_density_per_m2", 0.2)),
        glade_grass_min_spacing_m=float(d.get("glade_grass_min_spacing_m", 0.4)),
        glade_grass_random_yaw=bool(d.get("glade_grass_random_yaw", True)),
        glade_grass_jitter_range=(
            float(d.get("glade_grass_jitter_range_m", [0.7, 1.2])[0]),
            float(d.get("glade_grass_jitter_range_m", [0.7, 1.2])[1]),
        ),
        glade_grass_max_instances=int(d.get("glade_grass_max_instances", 5000)),
        glade_grass_prototype_root=d.get("glade_grass_prototype_root", "GladeGrassPrototypes"),
        glade_grass_instancer_path=d.get("glade_grass_instancer_path", "GladeGrassInstancer"),
        glade_material_mdl_url=d.get("glade_material_mdl_url", "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Mulch.mdl"),
        glade_material_sub_id=d.get("glade_material_sub_id", "Mulch_Wet"),
        glade_material_path=d.get("glade_material_path", "/World/Looks/GladeMulchWet"),
        glade_use_discs=bool(d.get("glade_use_discs", False)),
        glade_disc_height_m=float(d.get("glade_disc_height_m", 0.02)),
        disc_z_offset_m=float(d.get("disc_z_offset_m", 0.01)),
        pond_material_mdl_url=d.get("pond_material_mdl_url", ""),
        pond_material_sub_id=d.get("pond_material_sub_id", ""),
        pond_material_path=d.get("pond_material_path", "/World/Looks/PondWater"),
        pond_material_color=tuple(float(x) for x in pond_color),
        pond_material_opacity=float(d.get("pond_material_opacity", 0.6)),
        pond_material_roughness=float(d.get("pond_material_roughness", 0.05)),
        pond_material_ior=float(d.get("pond_material_ior", 1.33)),
        pond_grass_ring_width_m=float(d.get("pond_grass_ring_width_m", 0.0)),
        pond_grass_density_per_m2=float(d.get("pond_grass_density_per_m2", 0.2)),
        pond_grass_ring_count=int(d.get("pond_grass_ring_count", 0)),
        pond_use_discs=bool(d.get("pond_use_discs", False)),
        pond_disc_height_m=float(d.get("pond_disc_height_m", 0.02)),
        pond_grass_min_spacing_m=float(d.get("pond_grass_min_spacing_m", 0.4)),
        pond_grass_random_yaw=bool(d.get("pond_grass_random_yaw", True)),
        pond_grass_jitter_range=(
            float(d.get("pond_grass_jitter_range_m", [0.7, 1.2])[0]),
            float(d.get("pond_grass_jitter_range_m", [0.7, 1.2])[1]),
        ),
        pond_grass_max_instances=int(d.get("pond_grass_max_instances", 5000)),
        pond_grass_prototype_root=d.get("pond_grass_prototype_root", "PondGrassPrototypes"),
        pond_grass_instancer_path=d.get("pond_grass_instancer_path", "PondGrassInstancer"),
        pond_grass_models=d.get("pond_grass_models", []),
        grass_density_per_m2=float(d.get("grass_density_per_m2", 0.0)),
        grass_min_spacing_m=float(d.get("grass_min_spacing_m", 0.5)),
        grass_random_yaw=bool(d.get("grass_random_yaw", True)),
        grass_jitter_range=(
            float(d.get("grass_jitter_range_m", [0.7, 1.2])[0]),
            float(d.get("grass_jitter_range_m", [0.7, 1.2])[1]),
        ),
        grass_max_instances=int(d.get("grass_max_instances", 12000)),
        grass_prototype_root=d.get("grass_prototype_root", "GrassPrototypes"),
        grass_instancer_path=d.get("grass_instancer_path", "GrassInstancer"),
        shrubs_models=d.get("shrubs_models", d.get("shrubs_model", [])),
        shrubs_density_per_m2=float(d.get("shrubs_density_per_m2", 0.0)),
        shrubs_min_spacing_m=float(d.get("shrubs_min_spacing_m", 1.5)),
        shrubs_random_yaw=bool(d.get("shrubs_random_yaw", True)),
        shrubs_jitter_range=(
            float(d.get("shrubs_jitter_range_m", [0.8, 1.3])[0]),
            float(d.get("shrubs_jitter_range_m", [0.8, 1.3])[1]),
        ),
        shrubs_max_instances=int(d.get("shrubs_max_instances", 4000)),
        shrubs_prototype_root=d.get("shrubs_prototype_root", "ShrubPrototypes"),
        shrubs_instancer_path=d.get("shrubs_instancer_path", "ShrubInstancer"),
        debris_models=d.get("debris_models", []),
        debris_cluster_density_per_m2=float(d.get("debris_cluster_density_per_m2", 0.0006)),
        debris_cluster_radius_m=float(d.get("debris_cluster_radius_m", 2.0)),
        debris_cluster_size_range=(
            int(d.get("debris_cluster_size_range", [3, 8])[0]),
            int(d.get("debris_cluster_size_range", [3, 8])[1]),
        ),
        debris_min_spacing_m=float(d.get("debris_min_spacing_m", 0.25)),
        debris_random_yaw=bool(d.get("debris_random_yaw", True)),
        debris_jitter_range=(
            float(d.get("debris_jitter_range_m", [0.8, 1.2])[0]),
            float(d.get("debris_jitter_range_m", [0.8, 1.2])[1]),
        ),
        debris_max_clusters=int(d.get("debris_max_clusters", 500)),
        debris_max_instances=int(d.get("debris_max_instances", 3000)),
        debris_prototype_root=d.get("debris_prototype_root", "DebrisPrototypes"),
        debris_instancer_path=d.get("debris_instancer_path", "DebrisInstancer"),
        debris_scale_multiplier=float(d.get("debris_scale_multiplier", 1.0)),
    )
    

def load_forest_config_jsonnet(jsonnet_file: str) -> ForestConfig:
    json_str = _jsonnet.evaluate_file(jsonnet_file)
    data = json.loads(json_str)
    return forest_config_from_dict(data)
