"""Load the original and the patched mimic-video World2ActionDIT on CPU with pure-PyTorch stand-ins for
TransformerEngine / flash-attn, so the two can be compared numerically without a GPU."""

import importlib.util
import math
import sys
import types
from pathlib import Path

import torch
import torch.nn.functional as F


def _install_stubs() -> None:
    if "transformer_engine" in sys.modules:
        return

    class RMSNorm(torch.nn.Module):
        def __init__(self, dim, eps=1e-6):
            super().__init__()
            self.eps = eps
            self.weight = torch.nn.Parameter(torch.ones(dim))

        def reset_parameters(self):
            torch.nn.init.ones_(self.weight)

        def forward(self, x):
            return (x.float() * torch.rsqrt(x.float().pow(2).mean(-1, keepdim=True) + self.eps)).type_as(x) * self.weight

    def apply_rotary_pos_emb(t, freqs, tensor_format="bshd", fused=True):
        # TE semantics, non-interleaved: freqs [s, 1, 1, d]; t [b, s, h, d]
        assert tensor_format == "bshd"
        f = freqs[:, 0, 0, :].to(torch.float32)  # [s, d]
        cos, sin = f.cos()[None, :, None, :], f.sin()[None, :, None, :]
        x1, x2 = t.float().chunk(2, dim=-1)
        rot = torch.cat((-x2, x1), dim=-1)
        return (t.float() * cos + rot * sin).type_as(t)

    class DotProductAttention(torch.nn.Module):
        def __init__(self, *a, **k):
            super().__init__()

        def forward(self, q, k, v):
            return flash_attn_func(q, k, v)

    def flash_attn_func(q, k, v):
        o = F.scaled_dot_product_attention(q.transpose(1, 2), k.transpose(1, 2), v.transpose(1, 2))
        return o.transpose(1, 2)

    te = types.ModuleType("transformer_engine")
    te_pt = types.ModuleType("transformer_engine.pytorch")
    te_attn = types.ModuleType("transformer_engine.pytorch.attention")
    te_pt.RMSNorm = RMSNorm
    te_attn.DotProductAttention = DotProductAttention
    te_attn.apply_rotary_pos_emb = apply_rotary_pos_emb
    te.pytorch = te_pt
    te_pt.attention = te_attn
    sys.modules.update(
        {"transformer_engine": te, "transformer_engine.pytorch": te_pt, "transformer_engine.pytorch.attention": te_attn}
    )

    fa = types.ModuleType("flash_attn")
    fai = types.ModuleType("flash_attn.flash_attn_interface")
    fai.flash_attn_func = flash_attn_func
    sys.modules.update({"flash_attn": fa, "flash_attn.flash_attn_interface": fai})

    class _Log:
        def __getattr__(self, name):
            return lambda *a, **k: None

    imag = types.ModuleType("imaginaire")
    imag_utils = types.ModuleType("imaginaire.utils")
    imag_utils.log = _Log()
    imag_graph = types.ModuleType("imaginaire.utils.graph")
    imag_graph.create_cuda_graph = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("no CUDA graphs on CPU"))
    sys.modules.update({"imaginaire": imag, "imaginaire.utils": imag_utils, "imaginaire.utils.graph": imag_graph})


def load_module(name: str, path: Path, repo_model: Path):
    _install_stubs()
    if "cosmos_predict2.networks.selective_activation_checkpoint" not in sys.modules:
        for pkg in ("cosmos_predict2", "cosmos_predict2.networks"):
            sys.modules.setdefault(pkg, types.ModuleType(pkg))
        sac_path = repo_model / "cosmos_predict2" / "networks" / "selective_activation_checkpoint.py"
        spec = importlib.util.spec_from_file_location("cosmos_predict2.networks.selective_activation_checkpoint", sac_path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        spec.loader.exec_module(mod)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)

    # The timestep embedding hard-casts to bf16 (the GPU model runs in bf16). The CPU comparison runs in fp32,
    # so drop that cast identically for both versions.
    def _fp32_sinusoid(self, timesteps_B_T):
        fraction = torch.linspace(0.0, 1.0, self._num_channels // 2, dtype=torch.float64)
        freqs = math.tau / (self._min_period * (self._max_period / self._min_period) ** fraction)
        x = timesteps_B_T.double()[..., None] * freqs
        return torch.cat((torch.sin(x), torch.cos(x)), dim=-1).float()

    mod.ContinuousSinusoidalPosEmb.forward = _fp32_sinusoid
    return mod


def make_dit(mod, **overrides):
    sac = sys.modules["cosmos_predict2.networks.selective_activation_checkpoint"]
    cfg = dict(
        max_horizon=61,
        in_channels=10,
        out_channels=10,
        model_channels=256,
        num_blocks=4,
        num_heads=4,
        mlp_ratio=4.0,
        atten_backend="flash_attn_no_cp",
        crossattn_emb_channels=512,
        use_adaln_lora=True,
        adaln_lora_dim=64,
        pair_timestep_feature_rank=256,
        sac_config=sac.SACConfig(mode="none", every_n_blocks=1),
    )
    cfg.update(overrides)
    torch.manual_seed(0)
    dit = mod.World2ActionDIT(**cfg)
    # the released init zeroes the AdaLN output projections (gates == 0 -> blocks are identity at init);
    # randomize every parameter so that the comparison exercises all paths.
    with torch.no_grad():
        for p in dit.parameters():
            p.add_(0.05 * torch.randn_like(p))
    return dit.eval()


def flow_sample(dit, state, ctx, ctx_sigma, steps=10, seed=0, cached=False, thw=None, **kw):
    """Mirror of World2ActionPipeline.__call__ / denoise (without the normalizer)."""
    g = torch.Generator().manual_seed(seed)
    B, HO, _ = state.shape
    HA = dit.max_horizon - HO
    x = torch.randn(B, HA, dit.out_channels, generator=g)
    t = torch.ones(B, HA, 1)
    cross_kv = dit.precompute_cross_kv(ctx, thw) if cached else None
    dt = -1.0 / steps
    for _ in range(steps):
        xin = x / ((1 - t) ** 2 + t**2).sqrt()
        tt = torch.cat((torch.full((B, HO, 1), 1e-3), t), dim=1).squeeze(2)
        if cached:
            v = dit(state, xin, tt, ctx_sigma, None, obs_dropout=0.0, cross_kv=cross_kv, context_thw=thw, **kw)
        else:
            v = dit(state, xin, tt, ctx_sigma, ctx, obs_dropout=0.0, **({"context_thw": thw} if thw else {}), **kw)
        x = (x.double() + dt * v[:, HO:].double()).float()
        t = t + dt
    return x
