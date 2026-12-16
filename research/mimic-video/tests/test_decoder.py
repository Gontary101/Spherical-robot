"""Numerical checks of the patched action decoder against the original (CPU, fp32)."""

import sys
import time
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).parent))
from harness import flow_sample, load_module, make_dit  # noqa: E402

ROOT = Path(sys.argv[1])  # .../mimic-video/model
ORIG = Path(sys.argv[2])  # original world2action_dit.py
torch.set_grad_enabled(False)

orig = load_module("orig_dit", ORIG, ROOT)
new = load_module("new_dit", ROOT / "cosmos_predict2/models/world2action_dit.py", ROOT)

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


# --- 0. checkpoint compatibility: original weights load strictly into the patched model ---
d_orig = make_dit(orig)
d_new = make_dit(new)
missing, unexpected = d_new.load_state_dict(d_orig.state_dict(), strict=True)
check("original state_dict loads strictly into patched model", not missing and not unexpected)

B, T, H, W, Dc = 2, 4, 6, 8, 512
N = T * H * W
torch.manual_seed(1)
ctx = torch.randn(B, N, Dc)
state = torch.randn(B, 1, 10)
ctx_sigma = torch.tensor([[80.0], [3.0]])
xt = torch.randn(B, 60, 10)
tt = torch.rand(B, 61)

# --- 1. one forward: original vs patched (eager) vs patched (precomputed K/V) ---
y0 = d_orig(state, xt, tt, ctx_sigma, ctx, obs_dropout=0.0)
y1 = d_new(state, xt, tt, ctx_sigma, ctx, obs_dropout=0.0)
y2 = d_new(state, xt, tt, ctx_sigma, None, obs_dropout=0.0, cross_kv=d_new.precompute_cross_kv(ctx))
check("forward eager == original", torch.allclose(y0, y1, atol=1e-5), f"max|d|={((y0 - y1).abs().max()):.2e}")
check("forward cached K/V == original", torch.allclose(y0, y2, atol=1e-5), f"max|d|={((y0 - y2).abs().max()):.2e}")

# --- 2. full 10-step action sampling: original loop vs cached-K/V loop ---
a0 = flow_sample(d_orig, state, ctx, ctx_sigma, steps=10)
a1 = flow_sample(d_new, state, ctx, ctx_sigma, steps=10, cached=True)
check("10-step sampler cached == original", torch.allclose(a0, a1, atol=1e-4), f"max|d|={((a0 - a1).abs().max()):.2e}")

# --- 3. permutation invariance of the ORIGINAL decoder w.r.t. the video tokens ---
perm = torch.randperm(N)
y_perm = d_orig(state, xt, tt, ctx_sigma, ctx[:, perm], obs_dropout=0.0)
check(
    "FINDING: original output is invariant to shuffling all video tokens",
    torch.allclose(y0, y_perm, atol=1e-5),
    f"max|d|={((y0 - y_perm).abs().max()):.2e}  (decoder cannot tell where/when a token is)",
)

# --- 4. multi-sample folding (training): K samples per context == repeating the context K times ---
K = 3
torch.set_grad_enabled(True)
d_new.train()
sK = state.repeat_interleave(K, 0)
xK = torch.randn(B * K, 60, 10)
tK = torch.rand(B * K, 61)
cK = ctx_sigma.repeat_interleave(K, 0)
ctx_g = ctx.clone().requires_grad_(True)
yf = d_new(sK, xK, tK, cK, ctx_g, obs_dropout=0.0, num_samples_per_context=K)
yf.square().mean().backward()
g_fold = d_new.blocks[0].cross_attn.k_proj.weight.grad.clone()
g_ctx_fold = ctx_g.grad.clone()
d_new.zero_grad()
ctx_r = ctx.clone().requires_grad_(True)
yr = d_new(sK, xK, tK, cK, ctx_r.repeat_interleave(K, 0), obs_dropout=0.0)
yr.square().mean().backward()
g_rep = d_new.blocks[0].cross_attn.k_proj.weight.grad.clone()
check("multi-sample fold forward == repeated context", torch.allclose(yf, yr, atol=1e-5), f"max|d|={((yf - yr).abs().max()):.2e}")
check("multi-sample fold grads == repeated context", torch.allclose(g_fold, g_rep, atol=1e-5, rtol=1e-4), f"max|d|={((g_fold - g_rep).abs().max()):.2e}")
check("multi-sample fold ctx grads == repeated context", torch.allclose(g_ctx_fold, ctx_r.grad, atol=1e-6, rtol=1e-4))
d_new.zero_grad()
d_new.eval()
torch.set_grad_enabled(False)

# --- 5. context RoPE (opt-in): eager path == cached path; output now depends on token positions ---
d_rope = make_dit(new, context_rope=True)
thw = (T, H, W)
r1 = d_rope(state, xt, tt, ctx_sigma, ctx, obs_dropout=0.0, context_thw=thw)
r2 = d_rope(state, xt, tt, ctx_sigma, None, obs_dropout=0.0, cross_kv=d_rope.precompute_cross_kv(ctx, thw), context_thw=thw)
check("context_rope: eager == cached", torch.allclose(r1, r2, atol=1e-5), f"max|d|={((r1 - r2).abs().max()):.2e}")
r3 = d_rope(state, xt, tt, ctx_sigma, ctx[:, perm], obs_dropout=0.0, context_thw=thw)
check("context_rope: output depends on token positions", not torch.allclose(r1, r3, atol=1e-3), f"max|d|={((r1 - r3).abs().max()):.2e}")
ra = flow_sample(d_rope, state, ctx, ctx_sigma, steps=10, thw=thw)
rb = flow_sample(d_rope, state, ctx, ctx_sigma, steps=10, cached=True, thw=thw)
check("context_rope: 10-step sampler cached == eager", torch.allclose(ra, rb, atol=1e-4))
# checkpoint-compatible parameters (RoPE adds no parameters)
check("context_rope adds no parameters", sum(p.numel() for p in d_rope.parameters()) == sum(p.numel() for p in d_new.parameters()))

# --- 6. FinalLayer width bug: pair_timestep_feature_rank != model_channels ---
try:
    make_dit(orig, pair_timestep_feature_rank=128)(state, xt, tt, ctx_sigma, ctx, obs_dropout=0.0)
    orig_ok = True
except RuntimeError:
    orig_ok = False
new_ok = make_dit(new, pair_timestep_feature_rank=128)(state, xt, tt, ctx_sigma, ctx, obs_dropout=0.0).shape == y0.shape
check("FINDING: original crashes when pair rank != model_channels; patched works", (not orig_ok) and new_ok)

# --- 7. timing at full decoder width/depth (1024 ch, 24 blocks), context reduced to 1/8 (2400 tokens) ---
torch.set_num_threads(4)
cfg = dict(model_channels=1024, num_blocks=24, num_heads=8, crossattn_emb_channels=2048, adaln_lora_dim=128, pair_timestep_feature_rank=1024)
big_o, big_n = make_dit(orig, **cfg), make_dit(new, **cfg)
big_n.load_state_dict(big_o.state_dict())
ctx_b = torch.randn(1, 2400, 2048)
st_b, sg_b = torch.randn(1, 1, 10), torch.tensor([[80.0]])
times = {}
for label, dit, cached in (("original", big_o, False), ("cached K/V", big_n, True)):
    t0 = time.perf_counter()
    out = flow_sample(dit, st_b, ctx_b, sg_b, steps=10, cached=cached)
    times[label] = time.perf_counter() - t0
    if label == "original":
        ref = out
check("full-size 10-step sampler cached == original", torch.allclose(ref, out, atol=1e-3), f"max|d|={((ref - out).abs().max()):.2e}")
print(f"timing (CPU, 24x1024 decoder, 2400 ctx tokens, 10 steps): original {times['original']:.2f}s, "
      f"cached {times['cached K/V']:.2f}s -> {times['original'] / times['cached K/V']:.1f}x")

print(f"\n{sum(results)}/{len(results)} checks passed")
sys.exit(0 if all(results) else 1)
