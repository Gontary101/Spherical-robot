"""Toy test: does a looped (weight-shared) action decoder beat a plain one in a mimic-video-like setting?

Task (inverse dynamics from a "video plan"): an end-effector moves smoothly on a 2D plane over Tv video
frames. The decoder cross-attends to Tv x G x G "video tokens" and must output Ha future velocity actions
at 4x the video rate. Tokens are rendered with a Gaussian bump (sub-cell precision needs soft
interpolation) plus static distractors and noise (like tau_v noise). Some future frames are occluded, so
the decoder has to interpolate across frames, which is a small multi-hop component. Positions are added to
the token features, as in the patched decoder with context RoPE.

The decoder copies World2ActionDIT's structure: AdaLN on flow time, cross-attn -> self-attn -> MLP, and
flow-matching training with Euler sampling.

Variants compare unique blocks x loops at equal compute, plus depth-2 and depth-16 controls and test-time
loop extrapolation.
"""

import argparse
import json
import math
import time

import torch
import torch.nn as nn
import torch.nn.functional as F

G, TV, HA_PER = 6, 6, 4
HA = (TV - 1) * HA_PER  # 20 actions
DC, D, HEADS = 64, 128, 4


# ----------------------------------------------------------------------------- data
def make_data(n, seed, speed=1.0, n_distract=3, p_occ=0.25, sigma_range=(0.05, 0.6)):
    g = torch.Generator().manual_seed(seed)
    app = torch.randn(1 + 4, DC, generator=torch.Generator().manual_seed(1234))  # fixed appearances
    app = app / app.norm(dim=-1, keepdim=True) * 2.0
    # continuous trajectory sampled at action rate: smooth random accel
    steps = HA + 1
    p0 = torch.rand(n, 2, generator=g) * 0.6 + 0.2
    v0 = (torch.rand(n, 2, generator=g) - 0.5) * 0.06 * speed
    acc = (torch.rand(n, steps, 2, generator=g) - 0.5) * 0.02 * speed
    v = v0[:, None] + torch.cumsum(acc, 1)
    p = p0[:, None] + torch.cumsum(v, 1) - v[:, :1]
    p = p.clamp(0.02, 0.98)
    actions = (p[:, 1:] - p[:, :-1]) * 20.0  # [n, HA, 2], scaled to ~unit variance
    frame_pos = p[:, ::HA_PER]  # [n, TV, 2] positions at video frames
    # render
    cells = (torch.arange(G) + 0.5) / G
    cy, cx = torch.meshgrid(cells, cells, indexing="ij")
    grid = torch.stack((cx, cy), -1).reshape(1, 1, G * G, 2)
    d2 = ((grid - frame_pos[:, :, None]) ** 2).sum(-1)  # [n, TV, GG]
    bump = torch.exp(-d2 / (2 * (0.6 / G) ** 2))
    occ = (torch.rand(n, TV, generator=g) < p_occ)
    occ[:, 0] = False  # current frame always visible
    bump = bump * (~occ)[..., None]
    tok = bump[..., None] * app[0]
    for k in range(n_distract):
        dp = torch.rand(n, 1, 1, 2, generator=g)
        db = torch.exp(-((grid - dp) ** 2).sum(-1) / (2 * (0.6 / G) ** 2))  # static
        tok = tok + db[..., None] * app[1 + (k % 4)]
    sig = torch.empty(n, 1, 1, 1).uniform_(*sigma_range, generator=g)
    tok = tok + sig * torch.randn(tok.shape, generator=g)
    # positional features (t, y, x) sinusoids -> emulates positional encoding of the context
    t_idx = torch.arange(TV).float()[:, None].expand(TV, G * G)
    pos = torch.stack((t_idx / TV, grid[0, 0, :, 1].expand(TV, -1), grid[0, 0, :, 0].expand(TV, -1)), -1)
    freqs = torch.tensor([1.0, 2.0, 4.0, 8.0]) * math.pi
    pe = torch.cat([torch.sin(pos[..., None] * freqs), torch.cos(pos[..., None] * freqs)], -1).flatten(-2)  # 24
    tok = torch.cat((tok, pe.expand(n, -1, -1, -1)), -1).reshape(n, TV * G * G, DC + 24)
    state = frame_pos[:, 0]  # proprio: current position
    return tok, state, actions


# ----------------------------------------------------------------------------- model
class AdaBlock(nn.Module):
    def __init__(self):
        super().__init__()
        self.ln1, self.ln2, self.ln3 = (nn.LayerNorm(D, elementwise_affine=False) for _ in range(3))
        self.q, self.kv, self.o1 = nn.Linear(D, D), nn.Linear(D, 2 * D), nn.Linear(D, D)
        self.qkv, self.o2 = nn.Linear(D, 3 * D), nn.Linear(D, D)
        self.mlp = nn.Sequential(nn.Linear(D, 4 * D), nn.GELU(), nn.Linear(4 * D, D))
        self.ada = nn.Linear(D, 9 * D)
        nn.init.zeros_(self.ada.weight)
        nn.init.zeros_(self.ada.bias)

    def forward(self, x, c, kv):
        s1, b1, g1, s2, b2, g2, s3, b3, g3 = self.ada(F.silu(c))[:, None].chunk(9, -1)
        B, S, _ = x.shape
        h = self.ln1(x) * (1 + s1) + b1
        q = self.q(h).view(B, S, HEADS, -1).transpose(1, 2)
        k, v = kv
        x = x + g1 * self.o1(F.scaled_dot_product_attention(q, k, v).transpose(1, 2).reshape(B, S, D))
        h = self.ln2(x) * (1 + s2) + b2
        q2, k2, v2 = self.qkv(h).view(B, S, 3, HEADS, -1).permute(2, 0, 3, 1, 4)
        x = x + g2 * self.o2(F.scaled_dot_product_attention(q2, k2, v2).transpose(1, 2).reshape(B, S, D))
        h = self.ln3(x) * (1 + s3) + b3
        return x + g3 * self.mlp(h)

    def project_kv(self, ctx):
        B, N, _ = ctx.shape
        k, v = self.kv(ctx).view(B, N, 2, HEADS, -1).permute(2, 0, 3, 1, 4)
        return k, v


class Decoder(nn.Module):
    def __init__(self, n_unique, n_loops, loop_emb=True, inject=True):
        super().__init__()
        self.n_unique, self.n_loops, self.loop_emb, self.inject = n_unique, n_loops, loop_emb, inject
        self.ctx_in = nn.Sequential(nn.LayerNorm(DC + 24), nn.Linear(DC + 24, D))
        self.act_in = nn.Linear(2, D)
        self.state_in = nn.Linear(2, D)
        self.pos = nn.Parameter(torch.randn(1, HA + 1, D) * 0.02)
        self.t_mlp = nn.Sequential(nn.Linear(64, D), nn.SiLU(), nn.Linear(D, D))
        self.loop_table = nn.Parameter(torch.zeros(64, D))  # loop index embedding (UT-style)
        self.blocks = nn.ModuleList(AdaBlock() for _ in range(n_unique))
        self.out_ln = nn.LayerNorm(D, elementwise_affine=False)
        self.out = nn.Linear(D, 2)

    def time_emb(self, t):
        f = torch.exp(torch.linspace(0, math.log(1000), 32))
        a = t[:, None] * f[None] * 2 * math.pi
        return self.t_mlp(torch.cat((a.sin(), a.cos()), -1))

    def forward(self, ctx_kv, state, xt, t, n_loops=None):
        n_loops = self.n_loops if n_loops is None else n_loops
        x0 = torch.cat((self.state_in(state)[:, None], self.act_in(xt)), 1) + self.pos
        x = x0
        c = self.time_emb(t)
        for l in range(n_loops):
            cl = c + (self.loop_table[min(l, 63)] if self.loop_emb else 0)
            if self.inject and l > 0:
                x = x + x0  # input injection (Huginn-style) keeps loops anchored to the input
            for i, blk in enumerate(self.blocks):
                x = blk(x, cl, ctx_kv[i])
        return self.out(self.out_ln(x[:, 1:]))

    def encode_ctx(self, tok):
        ctx = self.ctx_in(tok)
        # K/V depend on the block only -> with weight sharing they are computed once per unique block
        return [blk.project_kv(ctx) for blk in self.blocks]


# ----------------------------------------------------------------------------- train / eval
def sample(model, tok, state, steps=10, n_loops=None, seed=0):
    g = torch.Generator().manual_seed(seed)
    x = torch.randn(tok.shape[0], HA, 2, generator=g)
    kv = model.encode_ctx(tok)
    t = torch.ones(tok.shape[0])
    for _ in range(steps):
        v = model(kv, state, x, t, n_loops)
        x = x - v / steps
        t = t - 1 / steps
    return x


def run(cfg, train, tests, iters, bs, seed):
    torch.manual_seed(seed)
    m = Decoder(cfg["unique"], cfg["loops"], cfg.get("loop_emb", True), cfg.get("inject", True))
    opt = torch.optim.AdamW(m.parameters(), lr=1e-3, weight_decay=0.01)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, 1e-3, total_steps=iters, pct_start=0.05)
    tok, st, act = train
    n = tok.shape[0]
    t0 = time.time()
    for it in range(iters):
        idx = torch.randint(0, n, (bs,))
        x0 = act[idx]
        eps = torch.randn_like(x0)
        t = torch.rand(bs)
        xt = (1 - t)[:, None, None] * x0 + t[:, None, None] * eps
        v = m(m.encode_ctx(tok[idx]), st[idx], xt, t)
        loss = F.mse_loss(v, eps - x0)
        opt.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(m.parameters(), 1.0)
        opt.step()
        sched.step()
    m.eval()
    res = {"params_M": sum(p.numel() for p in m.parameters()) / 1e6, "train_s": time.time() - t0}
    with torch.no_grad():
        for name, (tt, ss, aa) in tests.items():
            res[name] = F.mse_loss(sample(m, tt, ss), aa).item()
        if cfg.get("extrapolate"):
            tt, ss, aa = tests["iid"]
            for L in cfg["extrapolate"]:
                res[f"iid@loops{L}"] = F.mse_loss(sample(m, tt, ss, n_loops=L), aa).item()
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--bs", type=int, default=64)
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--ntrain", type=int, nargs="+", default=[1000, 20000])
    ap.add_argument("--out", default="loop_results.json")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--only", nargs="*", default=None)
    a = ap.parse_args()
    torch.set_num_threads(a.threads)

    CFGS = {
        "plain 8x1": dict(unique=8, loops=1),
        "loop 2x4": dict(unique=2, loops=4),
        "loop 1x8": dict(unique=1, loops=8),
        "loop 2x4 (no loop-emb, extrapolate)": dict(unique=2, loops=4, loop_emb=False, extrapolate=[2, 6, 8, 12]),
        "shallow 2x1": dict(unique=2, loops=1),
        "deep 16x1": dict(unique=16, loops=1),
    }
    tests = {
        "iid": make_data(1000, 999),
        "ood_fast": make_data(1000, 998, speed=1.8),
        "ood_clutter_noise": make_data(1000, 997, n_distract=6, sigma_range=(0.4, 0.9)),
        "ood_occlusion": make_data(1000, 996, p_occ=0.5),
    }
    if a.only:
        CFGS = {k: v for k, v in CFGS.items() if k in a.only}
    results = {}
    for ntr in a.ntrain:
        train = make_data(ntr, 0)
        for name, cfg in CFGS.items():
            rs = [run(cfg, train, tests, a.iters, a.bs, s) for s in range(a.seeds)]
            agg = {k: sum(r[k] for r in rs) / len(rs) for k in rs[0]}
            agg["spread_iid"] = max(r["iid"] for r in rs) - min(r["iid"] for r in rs)
            results[f"n={ntr} | {name}"] = agg
            print(f"n={ntr:6d} {name:38s} " + " ".join(f"{k}={v:.4f}" for k, v in agg.items()), flush=True)
            json.dump(results, open(a.out, "w"), indent=1)
