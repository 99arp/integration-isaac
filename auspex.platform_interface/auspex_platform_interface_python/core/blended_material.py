# layered_ground_blend_clean.py  (DROP-IN REPLACEMENT, less repetitive)
# Paste into Isaac Sim Script Editor and run.
#
# What changed vs your original:
#  1) Masks are sampled with a macro UV transform (scale + random rotate + random offset) -> less “gridy blobs”
#  2) Masks are generated from a mix of 2 FBMs -> less “same recipe” look
#  3) Tries (best-effort) to de-align layer texture tiling by setting common tiling params and/or
#     connecting a transformed UV into any obvious UV input the MDL exposes (if it has one).
#     (This part depends on the specific MDL submaterial exposing UV/tiling inputs.)

import os
import tempfile
import numpy as np

import omni
from pxr import Sdf, UsdShade, Ar

import omni.UsdMdl as UsdMdl


class LayeredGroundBlender:
    """
    Builds an MDL material graph that chains:
      layer0 --blend(mask0)--> layer1 --blend(mask1)--> layer2 ...
    using NVIDIA core/support MDL defs (blend + lookup_float).

    Usage unchanged.
    """

    def __init__(self, stage):
        self.stage = stage
        self.core_mod = None
        self.support_mod = None
        self._ensure_core_support_modules()

    # ----------------------------
    # Public API
    # ----------------------------

    def bind(
        self,
        terrain_prim_path: str,
        material_path: str,
        layers,  # list[(mdl_url, sub_id)]
        *,
        uv_primvar: str = "st",
        mask_uv_primvar: str | None = None,
        mask_res: int = 1024,
        base_freq: int = 6,
        octaves: int = 5,
        softness: float = 0.08,
        coverages=None,  # len = len(layers)-1
        seed: int = 0,
        mask_paths: list[str] | None = None,
        masks_dir: str | None = None,
        name_prefix: str = "terrain",
        write_displacement_volume: bool = True,
        mask_randomize_uv: bool = True,
        mask_macro_scale: float = 0.15,     # smaller -> bigger blobs (less repeats). try 0.05..0.3
        layer_scales=None,                  # e.g. [6.0, 8.0, 4.0] (best-effort, depends on MDL inputs)
    ) -> UsdShade.Material:
        if len(layers) < 2:
            raise ValueError("Need at least 2 layers.")
        num_masks = len(layers) - 1
        if mask_paths is not None:
            if len(mask_paths) != num_masks:
                raise ValueError(f"mask_paths must be len(layers)-1 ({num_masks})")
            mask_paths = [str(p) for p in mask_paths]
        else:
            if coverages is not None and len(coverages) != num_masks:
                raise ValueError("coverages must be len(layers)-1")

            if masks_dir is None:
                masks_dir = os.path.join(tempfile.gettempdir(), "isaac_ground_blend_masks")

            mask_paths = self._generate_blend_masks(
                out_dir=masks_dir,
                name_prefix=name_prefix,
                num_masks=num_masks,
                res=mask_res,
                base_freq=base_freq,
                octaves=octaves,
                coverages=coverages,
                softness=softness,
                seed=seed,
            )

        mtl = self._create_material(
            material_path=material_path,
            layers=layers,
            mask_paths=mask_paths,
            uv_primvar=uv_primvar,
            mask_uv_primvar=(mask_uv_primvar or uv_primvar),
            write_displacement_volume=write_displacement_volume,
            seed=seed,
            mask_randomize_uv=mask_randomize_uv,
            mask_macro_scale=mask_macro_scale,
            layer_scales=layer_scales,
        )

        terrain_prim = self.stage.GetPrimAtPath(terrain_prim_path)
        if not terrain_prim.IsValid():
            raise RuntimeError(f"Invalid prim: {terrain_prim_path}")

        UsdShade.MaterialBindingAPI(terrain_prim).Bind(mtl)
        return mtl

    # ----------------------------
    # MDL module resolution
    # ----------------------------

    @staticmethod
    def _asset_path(path: str) -> Sdf.AssetPath:
        resolved = Ar.GetResolver().Resolve(path)
        return Sdf.AssetPath(path, resolved) if resolved else Sdf.AssetPath(path)

    def _try_register_module(self, candidates):
        last_err = None
        for cand in candidates:
            ap = self._asset_path(cand)
            try:
                if not UsdMdl.RegistryUtils.IsModuleLoaded(ap):
                    UsdMdl.RegistryUtils.AddModuleToRegistry(ap)

                subids = UsdMdl.RegistryUtils.GetSubIdentifiersForAsset(ap) or []
                if len(subids) > 0:
                    return cand
            except Exception as e:
                last_err = e

        if last_err:
            print(f"[MDL] Last registry error: {last_err}")
        return None

    def _ensure_core_support_modules(self):
        core_candidates = [
            "nvidia/core_definitions.mdl",
            "core_definitions.mdl",
            "mdl://nvidia/core_definitions.mdl",
            "mdl://core_definitions.mdl",
        ]
        support_candidates = [
            "nvidia/support_definitions.mdl",
            "support_definitions.mdl",
            "mdl://nvidia/support_definitions.mdl",
            "mdl://support_definitions.mdl",
        ]

        self.core_mod = self._try_register_module(core_candidates)
        self.support_mod = self._try_register_module(support_candidates)

        if not self.core_mod or not self.support_mod:
            raise RuntimeError(
                "Could not locate/register core/support MDL libraries.\n"
                f"core: {core_candidates}\n"
                f"support: {support_candidates}\n"
                "Fix: ensure NVIDIA MDL core libraries are on Kit MDL search path."
            )

    # ----------------------------
    # SDR-driven IO
    # ----------------------------

    def _populate_from_sdr(self, shader: UsdShade.Shader):
        prim = shader.GetPrim()
        sdr = UsdMdl.RegistryUtils.GetShaderNodeForPrim(prim)
        if not sdr:
            return

        shader.SetSdrMetadata(sdr.GetMetadata())

        for name in sdr.GetInputNames():
            prop = sdr.GetInput(name)
            sdf_type = prop.GetTypeAsSdfType()[0]
            if not shader.GetInput(name):
                inp = shader.CreateInput(name, sdf_type)
                dv = prop.GetDefaultValue()
                if dv is not None:
                    try:
                        inp.Set(dv)
                    except Exception:
                        pass

        for name in sdr.GetOutputNames():
            prop = sdr.GetOutput(name)
            sdf_type = prop.GetTypeAsSdfType()[0]
            if not shader.GetOutput(name):
                shader.CreateOutput(name, sdf_type)

    # ----------------------------
    # Type-safe shading connections
    # ----------------------------

    @staticmethod
    def _get_or_create_output(shader: UsdShade.Shader, name: str, fallback_type) -> UsdShade.Output:
        out = shader.GetOutput(name)
        if not out:
            out = shader.CreateOutput(name, fallback_type)
        return out

    @staticmethod
    def _set_if_exists(shader: UsdShade.Shader, names, value) -> bool:
        for n in names:
            inp = shader.GetInput(n)
            if inp:
                try:
                    inp.Set(value)
                    return True
                except Exception:
                    pass
        return False

    @staticmethod
    def _connect_uv_if_present(shader: UsdShade.Shader, uv_out: UsdShade.Output) -> bool:
        # Best-effort: MDLs vary wildly; try the usual suspects.
        candidates = [
            "st", "uv", "UV", "uvcoord", "uv_coord", "texcoord", "texcoord0",
            "coord", "texture_coordinate", "textureCoordinate", "tex_coord",
            "uvw", "uvw0"
        ]
        for name in candidates:
            inp = shader.GetInput(name)
            if inp:
                try:
                    inp.ConnectToSource(uv_out)
                    return True
                except Exception:
                    pass
        return False

    def _make_uv_transform(
        self,
        base_uv_out: UsdShade.Output,
        xf_path: Sdf.Path,
        *,
        scale: tuple[float, float],
        rotation_deg: float,
        translation: tuple[float, float],
    ) -> UsdShade.Output:
        xf = UsdShade.Shader.Define(self.stage, xf_path)
        xf.CreateIdAttr("UsdTransform2d")
        xf.CreateInput("in", Sdf.ValueTypeNames.Float2).ConnectToSource(base_uv_out)
        xf.CreateInput("scale", Sdf.ValueTypeNames.Float2).Set((float(scale[0]), float(scale[1])))
        xf.CreateInput("rotation", Sdf.ValueTypeNames.Float).Set(float(rotation_deg))
        xf.CreateInput("translation", Sdf.ValueTypeNames.Float2).Set((float(translation[0]), float(translation[1])))
        return xf.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    # ----------------------------
    # Mask generation
    # ----------------------------

    @staticmethod
    def _fade(t):
        return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

    @staticmethod
    def _lerp(a, b, t):
        return a + t * (b - a)

    @classmethod
    def _value_noise_2d(cls, res: int, freq: int, rng: np.random.Generator) -> np.ndarray:
        freq = max(1, int(freq))
        g = rng.random((freq + 1, freq + 1), dtype=np.float32)
        g[-1, :] = g[0, :]
        g[:, -1] = g[:, 0]

        xs = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)
        ys = np.linspace(0.0, float(freq), res, endpoint=False, dtype=np.float32)

        xi = xs.astype(np.int32)
        yi = ys.astype(np.int32)

        xf = xs - xi
        yf = ys - yi

        u = cls._fade(xf)[None, :]
        v = cls._fade(yf)[:, None]

        x0 = xi
        x1 = xi + 1
        y0 = yi
        y1 = yi + 1

        g00 = g[np.ix_(y0, x0)]
        g10 = g[np.ix_(y0, x1)]
        g01 = g[np.ix_(y1, x0)]
        g11 = g[np.ix_(y1, x1)]

        nx0 = cls._lerp(g00, g10, u)
        nx1 = cls._lerp(g01, g11, u)
        nxy = cls._lerp(nx0, nx1, v)
        return nxy

    @classmethod
    def _fbm(cls, res: int, base_freq: int, octaves: int, seed: int,
             lacunarity: float = 2.0, gain: float = 0.5) -> np.ndarray:
        rng = np.random.default_rng(seed)
        out = np.zeros((res, res), dtype=np.float32)
        amp = 1.0
        amp_sum = 0.0
        freq = float(base_freq)
        for _ in range(int(octaves)):
            out += amp * cls._value_noise_2d(res, int(freq), rng)
            amp_sum += amp
            amp *= gain
            freq *= lacunarity
        out /= max(1e-8, amp_sum)
        return out

    @staticmethod
    def _make_islands_mask(noise01: np.ndarray, coverage: float, softness: float) -> np.ndarray:
        coverage = float(np.clip(coverage, 0.01, 0.99))
        softness = float(max(1e-4, softness))
        thr = np.quantile(noise01, 1.0 - coverage)
        m = (noise01 - thr) / softness
        return np.clip(m, 0.0, 1.0)

    @staticmethod
    def _write_grayscale_png(path: str, mask01: np.ndarray):
        mask8 = (np.clip(mask01, 0.0, 1.0) * 255.0).astype(np.uint8)
        try:
            from PIL import Image
            Image.fromarray(mask8, mode="L").save(path)
        except Exception:
            import imageio.v2 as imageio
            imageio.imwrite(path, mask8)

    def _generate_blend_masks(
        self,
        out_dir: str,
        name_prefix: str,
        num_masks: int,
        res: int,
        base_freq: int,
        octaves: int,
        coverages,
        softness: float,
        seed: int,
    ):
        os.makedirs(out_dir, exist_ok=True)

        if coverages is None:
            coverages = []
            c = 0.35
            for _ in range(num_masks):
                coverages.append(c)
                c *= 0.6

        paths = []
        for i in range(num_masks):
            seed_i = seed + i * 1337

            # MIX TWO FBMs (big shapes + breakup detail) -> less “same recipe” masks
            n1 = self._fbm(res=res, base_freq=base_freq,     octaves=octaves,              seed=seed_i)
            n2 = self._fbm(res=res, base_freq=base_freq * 3, octaves=max(2, octaves - 2),  seed=seed_i + 99)
            n = (0.75 * n1 + 0.25 * n2).astype(np.float32)

            m = self._make_islands_mask(n, coverage=float(coverages[i]), softness=softness)
            p = os.path.join(out_dir, f"{name_prefix}_mask_{i:02d}.png")
            self._write_grayscale_png(p, m)
            paths.append(p)

        return paths

    # ----------------------------
    # Material graph build
    # ----------------------------

    def _make_mdl_shader(self, shader_path: Sdf.Path, mdl_module_path: str, sub_id: str) -> UsdShade.Shader:
        sh = UsdShade.Shader.Define(self.stage, shader_path)
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.SetSourceAsset(self._asset_path(mdl_module_path), UsdMdl.Tokens.Mdl)
        sh.SetSourceAssetSubIdentifier(sub_id, UsdMdl.Tokens.Mdl)
        self._populate_from_sdr(sh)
        return sh

    def _create_material(
        self,
        material_path: str,
        layers,
        mask_paths,
        uv_primvar: str,
        mask_uv_primvar: str,
        write_displacement_volume: bool,
        *,
        seed: int,
        mask_randomize_uv: bool,
        mask_macro_scale: float,
        layer_scales,
    ) -> UsdShade.Material:
        mtl_path = Sdf.Path(material_path)
        mtl = UsdShade.Material.Define(self.stage, mtl_path)

        rng = np.random.default_rng(seed)

        # UV reader
        st_reader = UsdShade.Shader.Define(self.stage, mtl_path.AppendPath("_stReader"))
        st_reader.CreateIdAttr("UsdPrimvarReader_float2")
        st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set(uv_primvar)
        st_out = self._get_or_create_output(st_reader, "result", Sdf.ValueTypeNames.Float2)

        mask_uv_out = st_out
        if mask_uv_primvar != uv_primvar:
            mask_reader = UsdShade.Shader.Define(self.stage, mtl_path.AppendPath("_maskUvReader"))
            mask_reader.CreateIdAttr("UsdPrimvarReader_float2")
            mask_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set(mask_uv_primvar)
            mask_uv_out = self._get_or_create_output(mask_reader, "result", Sdf.ValueTypeNames.Float2)

        # Layer shaders + per-layer UV transform (best-effort)
        layer_nodes = []
        for i, (mdl_url, sub_id) in enumerate(layers):
            sh = self._make_mdl_shader(mtl_path.AppendPath(f"Layer_{i:02d}"), mdl_url, sub_id)
            self._get_or_create_output(sh, "out", Sdf.ValueTypeNames.Token)

            # Best-effort layer de-tiling:
            #  - set common tiling params if present
            #  - OR connect a transformed UV if the MDL exposes a UV input
            if layer_scales is None:
                # reasonable defaults that de-align layers a bit
                # (feel free to pass your own layer_scales=[...])
                default_scales = [6.0, 8.0, 4.0, 10.0, 5.0]
                s = default_scales[i] if i < len(default_scales) else float(default_scales[-1])
            else:
                s = float(layer_scales[i]) if i < len(layer_scales) else float(layer_scales[-1])

            # try setting common param names (float or float2)
            self._set_if_exists(sh, ["texture_scale", "textureScale", "tiling", "uv_scale", "UV_Scale", "scale"], s)
            self._set_if_exists(sh, ["texture_scale_uv", "uvScale", "uv_scale_xy"], (s, s))
            self._set_if_exists(sh, ["texture_scale_u", "scale_u", "u_scale"], s)
            self._set_if_exists(sh, ["texture_scale_v", "scale_v", "v_scale"], s)

            # build a per-layer UV transform and connect it if possible
            rot = float(rng.uniform(0.0, 360.0))
            off = (float(rng.random()), float(rng.random()))
            uv_layer_out = self._make_uv_transform(
                st_out,
                mtl_path.AppendPath(f"_LayerUV_{i:02d}"),
                scale=(s, s),
                rotation_deg=rot,
                translation=off,
            )
            self._connect_uv_if_present(sh, uv_layer_out)

            layer_nodes.append(sh)

        prev_out = self._get_or_create_output(layer_nodes[0], "out", Sdf.ValueTypeNames.Token)

        for i in range(1, len(layers)):
            # mask lookup
            lookup = self._make_mdl_shader(
                mtl_path.AppendPath(f"MaskLookup_{i-1:02d}"),
                self.support_mod,
                "lookup_float",
            )
            tex_in = lookup.GetInput("tex") or lookup.CreateInput("tex", Sdf.ValueTypeNames.Asset)
            tex_in.Set(Sdf.AssetPath(mask_paths[i - 1]))

            ms = float(mask_macro_scale)
            if mask_randomize_uv:
                # For procedural masks, randomizing macro UV breaks obvious repetition.
                mrng = np.random.default_rng(seed + 9000 + (i - 1) * 17)
                rot = float(mrng.uniform(0.0, 360.0))
                off = (float(mrng.random()), float(mrng.random()))
                uv_mask_out = self._make_uv_transform(
                    mask_uv_out,
                    mtl_path.AppendPath(f"_MaskUV_{i-1:02d}"),
                    scale=(ms, ms),
                    rotation_deg=rot,
                    translation=off,
                )
            elif abs(ms - 1.0) > 1e-6:
                uv_mask_out = self._make_uv_transform(
                    mask_uv_out,
                    mtl_path.AppendPath(f"_MaskUV_{i-1:02d}"),
                    scale=(ms, ms),
                    rotation_deg=0.0,
                    translation=(0.0, 0.0),
                )
            else:
                uv_mask_out = mask_uv_out

            coord_in = lookup.GetInput("coord") or lookup.CreateInput("coord", Sdf.ValueTypeNames.Float2)
            coord_in.ConnectToSource(uv_mask_out)

            lookup_out = self._get_or_create_output(lookup, "out", Sdf.ValueTypeNames.Float)

            # blender
            blend = self._make_mdl_shader(
                mtl_path.AppendPath(f"Blend_{i-1:02d}"),
                self.core_mod,
                "blend",
            )
            base_in = blend.GetInput("base") or blend.CreateInput("base", Sdf.ValueTypeNames.Token)
            blend_in = blend.GetInput("blend") or blend.CreateInput("blend", Sdf.ValueTypeNames.Token)
            w_in = blend.GetInput("weight") or blend.CreateInput("weight", Sdf.ValueTypeNames.Float)

            base_in.ConnectToSource(prev_out)
            blend_in.ConnectToSource(self._get_or_create_output(layer_nodes[i], "out", Sdf.ValueTypeNames.Token))
            w_in.ConnectToSource(lookup_out)

            prev_out = self._get_or_create_output(blend, "out", Sdf.ValueTypeNames.Token)

        # outputs
        mtl.CreateSurfaceOutput("mdl").ConnectToSource(prev_out)
        if write_displacement_volume:
            mtl.CreateDisplacementOutput("mdl").ConnectToSource(prev_out)
            mtl.CreateVolumeOutput("mdl").ConnectToSource(prev_out)

        return mtl

