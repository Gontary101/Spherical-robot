"""Analytic FLOP budget per action chunk (batch 1) for the released LIBERO config of mimic-video."""

def video_dit(N, layers=20, d=2048, txt=512):
    lin = 2 * 14 * d * d * N              # self qkvo (4d^2) + cross q,o (2d^2) + MLP (8d^2)
    attn = 4 * N * N * d                  # QK^T + AV
    xattn = 4 * N * txt * d + 2 * 2 * txt * 1024 * d
    return layers * (lin + attn + xattn)

def decoder(N, steps=10, S=61, D=1024, Dc=2048, L=24, cached=False):
    kv = L * 2 * 2 * N * Dc * D           # per-block K and V projections of the context
    per_step = L * (2 * 14 * D * D * S + 4 * S * N * D + 4 * S * S * D)
    return (kv if cached else kv * steps) + steps * per_step

T5 = 2 * 4.7e9 * 512                      # T5-XXL encoder (~4.7B params), 512 tokens, if re-encoded per chunk

lat = lambda T, h=30, w=40: T * h * w
N16 = lat(16)                             # 19,200 tokens: 16 latent frames of 30x40 patches
N6 = lat(6)                               # 2 observation + 4 future latent frames (covers the 3 s action chunk)

rows = [
    ("released (tau_v=1, layer 20, 10 action steps)", T5, video_dit(N16), decoder(N16)),
    ("+ cache cross-attn K/V across flow steps [exact]", T5, video_dit(N16), decoder(N16, cached=True)),
    ("+ cache T5 prompt embedding [exact]", 0, video_dit(N16), decoder(N16, cached=True)),
    ("+ 4 action flow steps", 0, video_dit(N16), decoder(N16, steps=4, cached=True)),
    ("+ video horizon 16 -> 6 latent frames [retrain]", 0, video_dit(N6), decoder(N6, steps=4, cached=True)),
    ("+ decoder reads 2x2-pooled context [retrain]", 0, video_dit(N6), decoder(N6 // 4, steps=4, cached=True)),
]
base = sum(rows[0][1:])
print(f"context tokens: {N16} (released) / {N6} (6 latent frames)")
print(f"{'variant':52s} {'T5':>6s} {'video':>7s} {'decoder':>8s} {'total':>7s} {'speedup':>8s}  (TFLOP)")
for name, t5, v, dcd in rows:
    tot = t5 + v + dcd
    print(f"{name:52s} {t5/1e12:6.1f} {v/1e12:7.1f} {dcd/1e12:8.2f} {tot/1e12:7.1f} {base/tot:7.1f}x")
print(f"\ndecoder alone: {decoder(N16)/1e12:.1f} -> {decoder(N16, cached=True)/1e12:.2f} TFLOP "
      f"({decoder(N16)/decoder(N16, cached=True):.1f}x) with exact K/V caching; "
      f"{decoder(N16)/decoder(N16, steps=4, cached=True):.1f}x with 4 steps")
print(f"K/V share of original decoder FLOPs: {24*2*2*N16*2048*1024*10/decoder(N16):.1%}")
