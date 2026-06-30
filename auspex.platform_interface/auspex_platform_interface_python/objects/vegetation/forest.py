from __future__ import annotations

import numpy as np
import omni.usd
from pxr import Usd, UsdGeom

from ...core.materials import create_mdl_material, create_preview_color_material
from .forest_config import ForestConfig
from .forest_utils import (
    define_prototypes,
    mask_glade_rings,
    mask_glades,
    mask_min_spacing_cell,
    mesh_tris_world,
    remove_instancer_collision,
    remove_collision_recursive,
)
from ...utils.terminal_logger import warn
from .instancing import find_broken_pointinstancers, write_point_instancer
from .patches import (
    make_circle_discs,
    make_projected_circle_patches,
    make_projected_rectangle_patches,
)
from .sampling import balanced_proto_indices, mask_near_centers, sample_ring_points
from .terrain_sampler import TerrainSampler


def _cap_points(P: np.ndarray, target: int) -> np.ndarray:
    if target > 0 and len(P) > target:
        sel = np.random.choice(len(P), size=target, replace=False)
        return P[sel]
    return P


def _ensure_target_covers_models(label: str, target: int, max_instances: int, models) -> int:
    model_count = len(models) if models else 0
    if model_count <= 0:
        return target
    if int(max_instances) < model_count:
        warn(
            f"[Forest] {label} cannot guarantee all models: "
            f"max_instances={int(max_instances)} < models={model_count}"
        )
        return target
    if target < model_count:
        warn(f"[Forest] {label} target raised from {target} to {model_count} to cover all models")
        return model_count
    return target


def _top_up_points_for_models(
    P: np.ndarray,
    *,
    required: int,
    sampler: TerrainSampler,
    oversample: float,
    glades,
    ponds,
    exclude_glade_rings: bool = False,
    glade_ring_width_m: float = 0.0,
    attempts: int = 3,
) -> np.ndarray:
    if required <= 0 or len(P) >= required:
        return P

    out = P
    for _ in range(max(1, int(attempts))):
        if len(out) >= required:
            break
        need = required - len(out)
        extra_target = max(need * 3, need + 16)
        P_extra = _sample_and_filter_points(
            sampler,
            extra_target,
            max(float(oversample), 2.0),
            glades,
            ponds,
            0.0,  # relaxed spacing so we can place at least one per model
            exclude_glade_rings=exclude_glade_rings,
            glade_ring_width_m=glade_ring_width_m,
        )
        if len(P_extra) == 0:
            continue
        out = P_extra if len(out) == 0 else np.concatenate([out, P_extra], axis=0)

    if len(out) > required:
        out = _cap_points(out, required)
    return out


def _sample_and_filter_points(
    sampler: TerrainSampler,
    target: int,
    oversample: float,
    glades,
    ponds,
    min_spacing_m: float,
    *,
    exclude_glade_rings: bool = False,
    glade_ring_width_m: float = 0.0,
) -> np.ndarray:
    if target <= 0:
        return np.zeros((0, 3), dtype=np.float32)

    P = sampler.sample(target, oversample=oversample)
    if len(P) == 0:
        return P

    keep = np.ones(len(P), dtype=bool)
    if glades:
        keep &= mask_glades(P, glades)
        if exclude_glade_rings and glade_ring_width_m > 0:
            keep &= ~mask_glade_rings(P, glades, glade_ring_width_m)
    if ponds:
        keep &= mask_glades(P, ponds)
    keep &= mask_min_spacing_cell(P, min_spacing_m)
    return P[keep]


def _spawn_with_models(
    stage,
    root: str,
    *,
    prototype_root: str,
    instancer_path: str,
    models,
    positions: np.ndarray,
    jitter_range,
    random_yaw: bool,
    balance_indices: bool = False,
    scale_multiplier: float = 1.0,
    collision_enabled: bool = True,
):
    inst_path = f"{root}/{instancer_path}"
    proto_root = f"{inst_path}/{prototype_root}"
    legacy_proto_root = f"{root}/{prototype_root}"
    if legacy_proto_root != proto_root:
        legacy_proto = stage.GetPrimAtPath(legacy_proto_root)
        if legacy_proto and legacy_proto.IsValid():
            stage.RemovePrim(legacy_proto.GetPath())
            warn(f"[Forest] removed legacy prototype root: {legacy_proto_root}")
    stage.DefinePrim(inst_path, "PointInstancer")
    proto_paths = define_prototypes(
        stage,
        proto_root,
        models,
        scale_multiplier=scale_multiplier,
        collision_enabled=collision_enabled,
    )

    proto_idx = None
    if balance_indices:
        proto_idx = balanced_proto_indices(len(positions), len(proto_paths))

    write_point_instancer(
        stage,
        inst_path,
        proto_paths,
        positions.astype(np.float32, copy=False),
        scale_jitter=jitter_range,
        random_yaw=random_yaw,
        proto_indices=proto_idx,
    )
    if not collision_enabled:
        remove_instancer_collision(stage, inst_path, proto_paths)
    return inst_path, proto_paths, proto_idx


def _log_proto_counts(label: str, proto_idx: np.ndarray, proto_paths) -> None:
    if proto_idx is None or len(proto_paths) <= 1:
        return
    uniq, counts = np.unique(proto_idx, return_counts=True)
    warn(f"[Forest] {label} proto counts: {dict(zip(uniq.tolist(), counts.tolist()))}")


def _collect_ring_points(
    *,
    sampler,
    centroids_xy,
    A,
    B,
    C,
    areas,
    rings,
    ring_width_m: float,
    density_per_m2: float,
    max_instances: int,
    min_spacing_m: float,
    ring_count: int = 0,
    exclude_glades=None,
    exclude_ponds=None,
    candidate_scale: float,
    candidate_pad: int,
    cap: int,
    attempts: int,
    even_angle: bool,
) -> tuple[np.ndarray, int]:
    if not rings:
        return np.zeros((0, 3), dtype=np.float32), 0

    all_points = []
    total_target = 0
    ring_width_m = float(ring_width_m)
    density_per_m2 = float(density_per_m2)
    max_instances = int(max_instances)
    ring_count = int(ring_count)

    for ring in rings:
        r = float(ring.radius_m)
        ring_area_m2 = None

        if ring_count > 0:
            target = ring_count
        else:
            ring_area_m2 = float(np.pi) * ((r + ring_width_m) ** 2 - r**2)
            target = int(density_per_m2 * ring_area_m2)

        target = min(max_instances, max(0, int(target)))
        if target <= 0:
            continue
        if ring_count <= 0 and ring_area_m2 is not None and ring_area_m2 <= 0:
            continue

        total_target += target
        P_ring = sample_ring_points(
            sampler,
            centroids_xy,
            A,
            B,
            C,
            areas,
            ring,
            ring_width_m,
            target,
            exclude_glades=exclude_glades if exclude_glades else None,
            exclude_ponds=exclude_ponds if exclude_ponds else None,
            min_spacing_m=min_spacing_m,
            candidate_scale=candidate_scale,
            candidate_pad=candidate_pad,
            cap=cap,
            attempts=attempts,
            even_angle=even_angle,
        )
        if P_ring is not None:
            all_points.append(P_ring)

    if not all_points:
        return np.zeros((0, 3), dtype=np.float32), total_target

    P_ring = np.concatenate(all_points, axis=0)
    keep_ring = mask_min_spacing_cell(P_ring, min_spacing_m)
    P_ring = P_ring[keep_ring]
    P_ring = _cap_points(P_ring, total_target)
    return P_ring, total_target


def _collect_glade_ring_points(cfg, sampler, centroids_xy, A, B, C, areas) -> tuple[np.ndarray, int]:
    return _collect_ring_points(
        sampler=sampler,
        centroids_xy=centroids_xy,
        A=A,
        B=B,
        C=C,
        areas=areas,
        rings=cfg.glades,
        ring_width_m=cfg.glade_grass_ring_width_m,
        density_per_m2=cfg.glade_grass_density_per_m2,
        max_instances=cfg.glade_grass_max_instances,
        min_spacing_m=cfg.glade_grass_min_spacing_m,
        ring_count=0,
        exclude_ponds=cfg.ponds,
        candidate_scale=4.0,
        candidate_pad=50,
        cap=20000,
        attempts=3,
        even_angle=False,
    )


def _collect_pond_ring_points(cfg, sampler, centroids_xy, A, B, C, areas) -> tuple[np.ndarray, int]:
    return _collect_ring_points(
        sampler=sampler,
        centroids_xy=centroids_xy,
        A=A,
        B=B,
        C=C,
        areas=areas,
        rings=cfg.ponds,
        ring_width_m=cfg.pond_grass_ring_width_m,
        density_per_m2=cfg.pond_grass_density_per_m2,
        max_instances=cfg.pond_grass_max_instances,
        min_spacing_m=cfg.pond_grass_min_spacing_m,
        ring_count=cfg.pond_grass_ring_count,
        exclude_glades=cfg.glades,
        candidate_scale=20.0,
        candidate_pad=0,
        cap=5000,
        attempts=2,
        even_angle=True,
    )


class Forest:
    def __init__(self, forest_config: ForestConfig):
        self.cfg = forest_config
        self.stage = omni.usd.get_context().get_stage()

        if not self.stage:
            raise RuntimeError("USD stage is not available.")
        self._spawn_forest()

    def _spawn_forest(self) -> None:
        cfg = self.cfg
        layer = self.stage.GetSessionLayer()
        warn("begin forest spawn")
        with Usd.EditContext(self.stage, Usd.EditTarget(layer)):
            root = cfg.root_path
            self.stage.DefinePrim(root, "Xform")

            terrain = self.stage.GetPrimAtPath(cfg.terrain_path)
            if not terrain or not terrain.IsValid():
                warn(f"Terrain path {cfg.terrain_path} is invalid.")
                return
            A, B, C, _normals, areas, _P = mesh_tris_world(terrain)
            max_slope = float(cfg.max_slope_deg)
            if max_slope < 89.9:
                up_axis = UsdGeom.GetStageUpAxis(self.stage)
                up = np.array([0.0, 0.0, 1.0], dtype=np.float32)
                if up_axis == UsdGeom.Tokens.y:
                    up = np.array([0.0, 1.0, 0.0], dtype=np.float32)
                dot = np.abs((_normals * up[None, :]).sum(axis=1))
                dot = np.clip(dot, 0.0, 1.0)
                slope_deg = np.degrees(np.arccos(dot))
                mask = (slope_deg <= max_slope) & np.isfinite(areas) & (areas > 0.0)
                if not np.any(mask):
                    warn(f"[Forest] no terrain triangles below max_slope_deg={max_slope}; skipping forest")
                    return
                A = A[mask]
                B = B[mask]
                C = C[mask]
                areas = areas[mask]
            sampler = TerrainSampler(A, B, C, areas)
            area_m2 = sampler.total_area
            target = int(cfg.canopy_density_per_m2 * area_m2)
            target = min(max(0, int(cfg.canopy_max_instances)), target)
            warn(
                f"Sampling {target} trees over area {area_m2:.2f} m^2 "
                f"(canopy_max_instances={int(cfg.canopy_max_instances)})"
            )

            # sample points
            P = _sample_and_filter_points(
                sampler,
                target,
                cfg.oversample_factor,
                cfg.glades,
                cfg.ponds,
                cfg.canopy_min_spacing_m,
            )
            if len(P) == 0:
                warn("No valid points to place trees after filtering.")
            else:
                P = _cap_points(P, target)
                inst_path, _proto_paths, _proto_idx = _spawn_with_models(
                    self.stage,
                    root,
                    prototype_root=cfg.prototype_root,
                    instancer_path=cfg.instancer_path,
                    models=cfg.tree_models,
                    positions=P,
                    jitter_range=cfg.canopy_jitter_range,
                    random_yaw=cfg.canopy_random_yaw,
                    collision_enabled=cfg.canopy_collision_enabled,
                )
                warn(f"[Forest] spawned {len(P)}/{target} instances at {inst_path}")

            broken = find_broken_pointinstancers(self.stage, prefix=root)
            if broken:
                warn(f"Broken PointInstancers found: {broken}")

            # Global grass placement
            if cfg.grass_models and cfg.grass_density_per_m2 > 0:
                target_grass = int(cfg.grass_density_per_m2 * area_m2)
                target_grass = min(int(cfg.grass_max_instances), max(0, target_grass))
                target_grass = _ensure_target_covers_models(
                    "grass", target_grass, int(cfg.grass_max_instances), cfg.grass_models
                )

                if target_grass <= 0:
                    warn("[Forest] grass skipped: target count is zero")
                else:
                    warn(
                        f"[Forest] grass models={len(cfg.grass_models)} density={cfg.grass_density_per_m2} "
                        f"target={target_grass} area={area_m2:.2f}m2"
                    )
                    P_grass = _sample_and_filter_points(
                        sampler,
                        target_grass,
                        cfg.oversample_factor,
                        cfg.glades,
                        cfg.ponds,
                        cfg.grass_min_spacing_m,
                        exclude_glade_rings=True,
                        glade_ring_width_m=cfg.glade_grass_ring_width_m,
                    )
                    P_grass = _cap_points(P_grass, target_grass)
                    required_grass = len(cfg.grass_models)
                    if len(P_grass) < required_grass:
                        P_grass = _top_up_points_for_models(
                            P_grass,
                            required=required_grass,
                            sampler=sampler,
                            oversample=cfg.oversample_factor,
                            glades=cfg.glades,
                            ponds=cfg.ponds,
                            exclude_glade_rings=True,
                            glade_ring_width_m=cfg.glade_grass_ring_width_m,
                        )
                    if len(P_grass) < required_grass:
                        warn(
                            f"[Forest] grass has {len(P_grass)} valid points for {required_grass} models; "
                            "some models may be absent."
                        )

                    if len(P_grass) > 0:
                        inst_path, proto_paths, proto_idx = _spawn_with_models(
                            self.stage,
                            root,
                            prototype_root=cfg.grass_prototype_root,
                            instancer_path=cfg.grass_instancer_path,
                            models=cfg.grass_models,
                            positions=P_grass,
                            jitter_range=cfg.grass_jitter_range,
                            random_yaw=cfg.grass_random_yaw,
                            balance_indices=True,
                            scale_multiplier=cfg.grass_scale_multiplier,
                            collision_enabled=not cfg.grass_remove_collision,
                        )
                        _log_proto_counts("grass", proto_idx, proto_paths)
                        warn(
                            f"[Forest] spawned {len(P_grass)}/{target_grass} grass instances at {inst_path}"
                        )
                    else:
                        warn("[Forest] grass skipped: no valid points after filtering")

            # Shrub placement
            if cfg.shrubs_models and cfg.shrubs_density_per_m2 > 0:
                target_shrubs = int(cfg.shrubs_density_per_m2 * area_m2)
                target_shrubs = min(int(cfg.shrubs_max_instances), max(0, target_shrubs))
                target_shrubs = _ensure_target_covers_models(
                    "shrubs", target_shrubs, int(cfg.shrubs_max_instances), cfg.shrubs_models
                )

                if target_shrubs <= 0:
                    warn("[Forest] shrubs skipped: target count is zero")
                else:
                    warn(
                        f"[Forest] shrubs models={len(cfg.shrubs_models)} density={cfg.shrubs_density_per_m2} "
                        f"target={target_shrubs} area={area_m2:.2f}m2"
                    )
                    P_shrub = _sample_and_filter_points(
                        sampler,
                        target_shrubs,
                        cfg.oversample_factor,
                        cfg.glades,
                        cfg.ponds,
                        cfg.shrubs_min_spacing_m,
                        exclude_glade_rings=True,
                        glade_ring_width_m=cfg.glade_grass_ring_width_m,
                    )
                    P_shrub = _cap_points(P_shrub, target_shrubs)
                    required_shrubs = len(cfg.shrubs_models)
                    if len(P_shrub) < required_shrubs:
                        P_shrub = _top_up_points_for_models(
                            P_shrub,
                            required=required_shrubs,
                            sampler=sampler,
                            oversample=cfg.oversample_factor,
                            glades=cfg.glades,
                            ponds=cfg.ponds,
                            exclude_glade_rings=True,
                            glade_ring_width_m=cfg.glade_grass_ring_width_m,
                        )
                    if len(P_shrub) < required_shrubs:
                        warn(
                            f"[Forest] shrubs has {len(P_shrub)} valid points for {required_shrubs} models; "
                            "some models may be absent."
                        )

                    if len(P_shrub) > 0:
                        inst_path, proto_paths, proto_idx = _spawn_with_models(
                            self.stage,
                            root,
                            prototype_root=cfg.shrubs_prototype_root,
                            instancer_path=cfg.shrubs_instancer_path,
                            models=cfg.shrubs_models,
                            positions=P_shrub,
                            jitter_range=cfg.shrubs_jitter_range,
                            random_yaw=cfg.shrubs_random_yaw,
                            balance_indices=True,
                            scale_multiplier=cfg.shrubs_scale_multiplier,
                            collision_enabled=not cfg.shrubs_remove_collision,
                        )
                        _log_proto_counts("shrubs", proto_idx, proto_paths)
                        warn(f"[Forest] spawned {len(P_shrub)}/{target_shrubs} shrubs at {inst_path}")
                    else:
                        warn("[Forest] shrubs skipped: no valid points after filtering")

            # Debris clusters
            if cfg.debris_models and cfg.debris_cluster_density_per_m2 > 0 and cfg.debris_cluster_radius_m > 0:
                cluster_count = int(cfg.debris_cluster_density_per_m2 * area_m2)
                cluster_count = min(int(cfg.debris_max_clusters), max(0, cluster_count))
                if cluster_count <= 0:
                    warn("[Forest] debris skipped: cluster count is zero")
                else:
                    cmin, cmax = cfg.debris_cluster_size_range
                    cmin = max(1, int(cmin))
                    cmax = max(cmin, int(cmax))
                    sizes = np.random.randint(cmin, cmax + 1, size=cluster_count)
                    target_debris = int(sizes.sum())
                    target_debris = min(int(cfg.debris_max_instances), max(0, target_debris))

                    if target_debris <= 0:
                        warn("[Forest] debris skipped: target count is zero")
                    else:
                        centers = sampler.sample(cluster_count, oversample=cfg.oversample_factor)
                        candidate = max(int(target_debris * 6), target_debris + 1)
                        cap = max(int(cfg.debris_max_instances) * 20, target_debris)
                        if candidate > cap:
                            warn(f"[Forest] debris sample capped: {candidate} -> {cap}")
                            candidate = cap

                        warn(
                            f"[Forest] debris clusters={cluster_count} target={target_debris} sample={candidate}"
                        )
                        P_debris = sampler.sample(candidate, oversample=cfg.oversample_factor)
                        keep_debris = mask_near_centers(P_debris, centers, cfg.debris_cluster_radius_m)
                        if cfg.glades:
                            keep_debris &= mask_glades(P_debris, cfg.glades)
                            if cfg.glade_grass_ring_width_m > 0:
                                keep_debris &= ~mask_glade_rings(
                                    P_debris, cfg.glades, cfg.glade_grass_ring_width_m
                                )
                        if cfg.ponds:
                            keep_debris &= mask_glades(P_debris, cfg.ponds)
                        keep_debris &= mask_min_spacing_cell(P_debris, cfg.debris_min_spacing_m)
                        P_debris = P_debris[keep_debris]
                        P_debris = _cap_points(P_debris, target_debris)

                        if len(P_debris) > 0:
                            inst_path, proto_paths, proto_idx = _spawn_with_models(
                                self.stage,
                                root,
                                prototype_root=cfg.debris_prototype_root,
                                instancer_path=cfg.debris_instancer_path,
                                models=cfg.debris_models,
                                positions=P_debris,
                                jitter_range=cfg.debris_jitter_range,
                                random_yaw=cfg.debris_random_yaw,
                                balance_indices=True,
                                scale_multiplier=cfg.debris_scale_multiplier,
                            )
                            _log_proto_counts("debris", proto_idx, proto_paths)
                            warn(f"[Forest] spawned {len(P_debris)}/{target_debris} debris at {inst_path}")
                        else:
                            warn("[Forest] debris skipped: no valid points after filtering")

            # Glade grass ring placement (local sampling around each glade)
            if cfg.glades and cfg.grass_models and cfg.glade_grass_ring_width_m > 0:
                centroids_xy = ((A + B + C) * (1.0 / 3.0))[:, :2]
                P_ring, total_target = _collect_glade_ring_points(
                    cfg, sampler, centroids_xy, A, B, C, areas
                )

                if total_target <= 0:
                    warn("[Forest] glade grass skipped: target count is zero")
                elif len(P_ring) == 0:
                    warn("[Forest] glade grass skipped: no points landed in ring mask")
                else:
                    inst_path, proto_paths, proto_idx = _spawn_with_models(
                        self.stage,
                        root,
                        prototype_root=cfg.glade_grass_prototype_root,
                        instancer_path=cfg.glade_grass_instancer_path,
                        models=cfg.grass_models,
                        positions=P_ring,
                        jitter_range=cfg.glade_grass_jitter_range,
                        random_yaw=cfg.glade_grass_random_yaw,
                        balance_indices=True,
                        scale_multiplier=cfg.glade_grass_scale_multiplier,
                        collision_enabled=not cfg.grass_remove_collision,
                    )
                    _log_proto_counts("glade grass", proto_idx, proto_paths)
                    warn(
                        f"[Forest] spawned {len(P_ring)}/{total_target} glade grass instances at {inst_path}"
                    )

            # Pond ring placement (uses pond_grass_models or falls back to grass_models)
            if cfg.ponds:
                pond_models = cfg.pond_grass_models if cfg.pond_grass_models else cfg.grass_models
                if pond_models and cfg.pond_grass_ring_width_m > 0:
                    centroids_xy = ((A + B + C) * (1.0 / 3.0))[:, :2]
                    P_ring, total_target = _collect_pond_ring_points(
                        cfg, sampler, centroids_xy, A, B, C, areas
                    )

                    if total_target <= 0:
                        warn("[Forest] pond grass skipped: target count is zero")
                    elif len(P_ring) == 0:
                        warn("[Forest] pond grass skipped: no points landed in ring mask")
                    else:
                        inst_path, proto_paths, proto_idx = _spawn_with_models(
                            self.stage,
                            root,
                            prototype_root=cfg.pond_grass_prototype_root,
                            instancer_path=cfg.pond_grass_instancer_path,
                            models=pond_models,
                            positions=P_ring,
                            jitter_range=cfg.pond_grass_jitter_range,
                            random_yaw=cfg.pond_grass_random_yaw,
                            balance_indices=True,
                            scale_multiplier=cfg.pond_grass_scale_multiplier,
                            collision_enabled=not cfg.grass_remove_collision,
                        )
                        _log_proto_counts("pond grass", proto_idx, proto_paths)
                        warn(
                            f"[Forest] pond grass spawned {len(P_ring)}/{total_target} instances at {inst_path}"
                        )

            # Glade material (mulch wet)
            if cfg.glades and cfg.glade_material_mdl_url and cfg.glade_material_sub_id:
                mtl = create_mdl_material(
                    self.stage,
                    cfg.glade_material_path,
                    cfg.glade_material_mdl_url,
                    cfg.glade_material_sub_id,
                )
                centers = [g.center_xy_m for g in cfg.glades]
                radii = [float(g.radius_m) for g in cfg.glades]
                if cfg.glade_use_discs:
                    glade_root = f"{root}/GladeDiscs"
                    disc_count = make_circle_discs(
                        self.stage,
                        glade_root,
                        centers,
                        radii,
                        A,
                        B,
                        C,
                        height_m=cfg.glade_disc_height_m,
                        z_offset_m=cfg.disc_z_offset_m,
                        color=(0.55, 0.45, 0.25),
                        visible=cfg.glades_visible,
                            material=mtl,
                    )
                    glade_root_prim = self.stage.GetPrimAtPath(glade_root)
                    if glade_root_prim and glade_root_prim.IsValid():
                        remove_collision_recursive(glade_root_prim)
                    warn(f"[Forest] glade discs created: {disc_count}")
                else:
                    glade_root = f"{root}/GladePatches"
                    patch_count = make_projected_circle_patches(
                        self.stage,
                        glade_root,
                        centers,
                        radii,
                        cfg.terrain_path,
                        A=A,
                        B=B,
                        C=C,
                        z_offset_m=cfg.disc_z_offset_m,
                        segments=64,
                        visible=cfg.glades_visible,
                        material=mtl,
                    )
                    glade_root_prim = self.stage.GetPrimAtPath(glade_root)
                    if glade_root_prim and glade_root_prim.IsValid():
                        remove_collision_recursive(glade_root_prim)
                    warn(f"[Forest] glade patches created: {patch_count}")

            # Pond water material
            if cfg.ponds:
                mtl = None
                if cfg.pond_material_mdl_url and cfg.pond_material_sub_id:
                    mtl = create_mdl_material(
                        self.stage,
                        cfg.pond_material_path,
                        cfg.pond_material_mdl_url,
                        cfg.pond_material_sub_id,
                    )
                else:
                    mtl = create_preview_color_material(
                        self.stage,
                        cfg.pond_material_path,
                        color=cfg.pond_material_color,
                        roughness=cfg.pond_material_roughness,
                        opacity=cfg.pond_material_opacity,
                        ior=cfg.pond_material_ior,
                    )
                if mtl:
                    centers = [p.center_xy_m for p in cfg.ponds]
                    radii = [float(p.radius_m) for p in cfg.ponds]
                    if cfg.pond_use_discs:
                        pond_root = f"{root}/PondDiscs"
                        disc_count = make_circle_discs(
                            self.stage,
                            pond_root,
                            centers,
                            radii,
                            A,
                            B,
                            C,
                            height_m=cfg.pond_disc_height_m,
                            z_offset_m=cfg.disc_z_offset_m,
                            color=(0.1, 0.35, 0.6),
                            visible=cfg.ponds_visible,
                            material=mtl,
                        )
                        pond_root_prim = self.stage.GetPrimAtPath(pond_root)
                        if pond_root_prim and pond_root_prim.IsValid():
                            remove_collision_recursive(pond_root_prim)
                        warn(f"[Forest] pond discs created: {disc_count}")
                    else:
                        pond_root = f"{root}/PondPatches"
                        patch_count = make_projected_circle_patches(
                            self.stage,
                            pond_root,
                            centers,
                            radii,
                            cfg.terrain_path,
                            A=A,
                            B=B,
                            C=C,
                            z_offset_m=cfg.disc_z_offset_m,
                            segments=64,
                            visible=cfg.ponds_visible,
                            material=mtl,
                        )
                        pond_root_prim = self.stage.GetPrimAtPath(pond_root)
                        if pond_root_prim and pond_root_prim.IsValid():
                            remove_collision_recursive(pond_root_prim)
                    warn(f"[Forest] pond patches created: {patch_count}")

            # Search area rectangle patches (bright yellow)
            if cfg.search_areas:
                centers = [s.center_xy_m for s in cfg.search_areas]
                lengths = [float(s.length_m) for s in cfg.search_areas]
                widths = [float(s.width_m) for s in cfg.search_areas]
                visibilities = [bool(s.visible) for s in cfg.search_areas]
                patch_count = make_projected_rectangle_patches(
                    self.stage,
                    f"{root}/SearchAreaPatches",
                    centers,
                    lengths,
                    widths,
                    cfg.terrain_path,
                    A=A,
                    B=B,
                    C=C,
                    z_offset_m=cfg.search_area_z_offset_m,
                    color=(1.0, 1.0, 0.0),
                    opacity=1.0,
                    visibilities=visibilities,
                )
                warn(f"[Forest] search area patches created: {patch_count}")
