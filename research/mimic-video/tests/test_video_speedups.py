"""CPU checks for the backbone speedups (shorter scratchpad, fixed deployment noise, feature cache, FP8 selection).

Run:  python test_video_speedups.py <mimic-video>/model
GPU-only libraries are replaced by stubs (autostub.py); the code under test is the real patched code.
"""

import os
import sys
import tempfile
import types
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import autostub  # noqa: E402

MODEL_ROOT = os.path.abspath(sys.argv[1])
sys.path.insert(0, MODEL_ROOT)
autostub.install(["transformer_engine", "megatron"], [MODEL_ROOT])

from cosmos_predict2.conditioner import VideoCondition  # noqa: E402
from cosmos_predict2.models.world2action_model import World2ActionModel  # noqa: E402
from cosmos_predict2.pipelines.video2world import Video2WorldPipeline  # noqa: E402
from cosmos_predict2.utils import video_speedups as vs  # noqa: E402
from imaginaire.utils import misc  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


# ----------------------------------------------------------------------------------------------------------------- #
# 1. Shorter scratchpad in the video pipeline
# ----------------------------------------------------------------------------------------------------------------- #
class FakeTokenizer:
    """Causal stand-in: latent t depends on pixel frames <= 4t (frame 0 for t = 0)."""

    def get_pixel_num_frames(self, n):
        return 1 + 4 * (n - 1)

    def get_latent_num_frames(self, t):
        return 1 + (t - 1) // 4

    def encode(self, x):  # [B,3,T,480,640] -> [B,16,T',60,80]
        B, _, T, _, _ = x.shape
        lat = []
        for t in range(self.get_latent_num_frames(T)):
            frames = x[:, :, : 1 + 4 * t].mean(dim=(1, 2, 3, 4))  # causal summary
            lat.append(frames[:, None, None, None].expand(B, 16, 60, 80))
        return torch.stack(lat, dim=2)


def make_pipe():
    pipe = Video2WorldPipeline.__new__(Video2WorldPipeline)
    torch.nn.Module.__init__(pipe)
    pipe.config = types.SimpleNamespace(state_t=16, min_num_conditional_frames=1, max_num_conditional_frames=2)
    pipe.tokenizer = FakeTokenizer()
    pipe.sigma_data = 1.0
    pipe.tensor_kwargs = {"device": "cpu", "dtype": torch.float32}

    def conditioner(batch):
        return VideoCondition(
            crossattn_emb=batch["obs/language_embedding"], fps=batch["fps"], padding_mask=batch["padding_mask"]
        )

    pipe.conditioner = conditioner
    return pipe


pipe = make_pipe()
torch.manual_seed(0)
obs = torch.rand(2, 3, 5, 480, 640)
act = torch.rand(2, 3, 56, 480, 640)
check("default state_t is config.state_t", pipe.state_t == 16)
check("5-frame encode pads to 16 latents (original behaviour)", pipe.encode(obs).shape == (2, 16, 16, 60, 80))
full = pipe.encode(torch.cat([obs, act], 2))
check("61-frame encode gives 16 latents (original behaviour)", full.shape[2] == 16)

pipe.set_num_latent_frames(6)
check("override state_t", pipe.state_t == 6)
check("5-frame encode pads to 6 latents", pipe.encode(obs).shape == (2, 16, 6, 60, 80))
batch = {
    "obs/workspace_rgb": obs,
    "action/workspace_rgb": act,
    "obs/language_embedding": torch.rand(2, 512, 1024),
}
lat, cond = pipe.get_mimic_data_and_condition(batch)
check(
    "raw-video training path: 6 latents equal the first 6 of the full clip",
    lat.shape[2] == 6 and torch.equal(lat, full[:, :, :6].float()),
)
check("conditioning mask has 2 obs latents and 6 frames", cond.condition_video_input_mask_B_C_T_H_W.shape[2] == 6
      and int(cond.condition_video_input_mask_B_C_T_H_W[0, 0, :, 0, 0].sum()) == 2)
emb_batch = {
    "obs/workspace_rgb_embedding": full.float(),
    "obs/num_conditional_frames": torch.tensor([2, 2]),
    "obs/language_embedding": batch["obs/language_embedding"],
}
lat2, _ = pipe.get_mimic_data_and_condition(emb_batch)
check("precomputed-latent training path is truncated", torch.equal(lat2, full[:, :, :6].float()))
try:
    pipe.set_num_latent_frames(2)
    check("rejects < 3 latent frames", False)
except ValueError:
    check("rejects < 3 latent frames", True)
pipe.set_num_latent_frames(16)
check("setting 16 restores the default", pipe._num_latent_frames is None and pipe.state_t == 16)

# ----------------------------------------------------------------------------------------------------------------- #
# 2. The real VAE is causal: first N latents of a clip == latents of its first 1 + 4 (N - 1) frames
# ----------------------------------------------------------------------------------------------------------------- #
from cosmos_predict2.tokenizers import tokenizer as tok  # noqa: E402

torch.manual_seed(0)
vae = tok.VAE_(
    dim=16, z_dim=16, dim_mult=[1, 2, 4, 4], num_res_blocks=1, attn_scales=[],
    temperal_downsample=[False, True, True], dropout=0.0,
).eval()
x = torch.randn(1, 3, 17, 32, 32)
with torch.no_grad():
    vae.clear_cache()
    z_full = vae.encode(x, scale=[0.0, 1.0])
    errs = []
    for n in (2, 3, 4):
        vae.clear_cache()
        z_n = vae.encode(x[:, :, : 1 + 4 * (n - 1)], scale=[0.0, 1.0])
        errs.append((z_n - z_full[:, :, :n]).abs().max().item())
check("Wan/Cosmos VAE (random weights) is causal over latent frames", max(errs) < 1e-4,
      f"max |diff| = {max(errs):.2e}, full clip -> {z_full.shape[2]} latents")

# ----------------------------------------------------------------------------------------------------------------- #
# 3. Fixed deployment noise + feature cache in World2ActionModel.get_crossattn_emb
# ----------------------------------------------------------------------------------------------------------------- #
B, C, T, H, W, D = 4, 16, 6, 4, 6, 8
LAYER = 20
calls = []


class FakeVideoPipe:
    def __init__(self):
        self.state_t = T
        self.scheduler = types.SimpleNamespace(config=types.SimpleNamespace(sigma_max=80.0))

    def get_mimic_data_and_condition(self, batch):
        lat = batch["lat"]
        cond = VideoCondition(crossattn_emb=batch["text"], fps=torch.full((lat.shape[0], 1), 5),
                              padding_mask=torch.zeros(lat.shape[0], 1, H, W), use_video_condition=torch.tensor(True))
        cond = cond.set_video_condition(gt_frames=lat, random_min_num_conditional_frames=1,
                                        random_max_num_conditional_frames=2, num_conditional_frames=2)
        return lat, cond

    def denoise(self, x, sigma, cond, **kw):
        calls.append(x.shape[0])
        mask = cond.condition_video_input_mask_B_C_T_H_W
        inp = cond.gt_frames * mask + x * (1 - mask)  # frame replace, as the real denoise does
        h = inp.permute(0, 2, 3, 4, 1)[..., :D] + sigma.reshape(-1, 1, 1, 1, 1) * 1e-3
        h = h + cond.crossattn_emb.mean(dim=(1, 2)).reshape(-1, 1, 1, 1, 1)
        return types.SimpleNamespace(hidden_states={LAYER: h})


def make_model(cache_dir=None, fixed=True):
    m = World2ActionModel.__new__(World2ActionModel)
    torch.nn.Module.__init__(m)
    m.config = types.SimpleNamespace(
        video_sigma_deploy_prob=1.0, video_sigma_deploy_value=None, video_deploy_noise_fixed=fixed,
        video_deploy_noise_seed=0,
    )
    m.video2world_pipe = FakeVideoPipe()
    m.pipe = types.SimpleNamespace(config=types.SimpleNamespace(xattn_layer_idx=LAYER))
    m.tensor_kwargs = {"device": "cpu", "dtype": torch.float32}
    m._deploy_noise = {}
    m.feature_cache = None if cache_dir is None else vs.BackboneFeatureCache(cache_dir, signature="test")
    return m


torch.manual_seed(1)
data = {"lat": torch.randn(B, C, T, H, W), "text": torch.randn(B, 7, 5)}
sig_deploy = torch.full((B, 1), 80.0)
sig_mixed = torch.tensor([[80.0], [3.0], [80.0], [0.5]])

ref = make_model()
e_ref, _ = ref.get_crossattn_emb(dict(data), sig_deploy)
noise = misc.arch_invariant_rand((1, C, T, H, W), torch.float32, "cpu", 0)
expected_first = (noise.expand(B, C, T, H, W) * 80.0)
check("fixed deploy noise == deployment's arch_invariant_rand(seed 0) for every sample",
      torch.allclose(e_ref.reshape(B, T, H, W, D)[:, 2:], (expected_first.permute(0, 2, 3, 4, 1)[..., :D]
                     + 80.0 * 1e-3 + data["text"].mean(dim=(1, 2)).reshape(-1, 1, 1, 1, 1))[:, 2:], atol=1e-5))
r1, _ = make_model(fixed=False).get_crossattn_emb(dict(data), sig_deploy)
r2, _ = make_model(fixed=False).get_crossattn_emb(dict(data), sig_deploy)
check("without video_deploy_noise_fixed the noise stays random (original behaviour)", not torch.equal(r1, r2))

with tempfile.TemporaryDirectory() as d:
    m = make_model(d)
    calls.clear()
    e1, _ = m.get_crossattn_emb(dict(data), sig_deploy)
    check("cache, first pass: all samples computed, result == uncached", calls == [B] and torch.equal(e1, e_ref))
    calls.clear()
    e2, _ = m.get_crossattn_emb(dict(data), sig_deploy)
    check("cache, second pass: backbone skipped, identical result", calls == [] and torch.equal(e2, e_ref),
          f"hits={m.feature_cache.hits}")
    calls.clear()
    torch.manual_seed(5)  # non-deployment samples draw fresh noise: same seed for both runs
    e3, _ = m.get_crossattn_emb(dict(data), sig_mixed)
    n3 = list(calls)
    torch.manual_seed(5)
    e3_ref, _ = make_model().get_crossattn_emb(dict(data), sig_mixed)
    check("mixed batch: only non-deployment samples recomputed, result == uncached",
          n3 == [2] and torch.equal(e3, e3_ref))
    data2 = {"lat": data["lat"].clone(), "text": data["text"].clone()}
    data2["text"][1] += 1.0
    calls.clear()
    e4, _ = m.get_crossattn_emb(dict(data2), sig_deploy)
    n4 = list(calls)
    e4_ref, _ = make_model().get_crossattn_emb(dict(data2), sig_deploy)
    check("changed prompt for one sample -> exactly one miss, result == uncached",
          n4 == [1] and torch.equal(e4, e4_ref))
    data3 = {"lat": data["lat"].clone(), "text": data["text"]}
    data3["lat"][:, :, 2:] += 5.0  # future latents: never reach the backbone at the deployment point
    calls.clear()
    e5, _ = m.get_crossattn_emb(dict(data3), sig_deploy)
    check("changing only the (unused) future latents still hits the cache", calls == [] and torch.equal(e5, e_ref))
    data4 = {"lat": data["lat"].clone(), "text": data["text"]}
    data4["lat"][3, :, 0] += 1.0  # a conditioning frame of sample 3
    calls.clear()
    e6, _ = m.get_crossattn_emb(dict(data4), sig_deploy)
    n6 = list(calls)
    e6_ref, _ = make_model().get_crossattn_emb(dict(data4), sig_deploy)
    check("changed observation frame -> miss, result == uncached", n6 == [1] and torch.equal(e6, e6_ref))

# ----------------------------------------------------------------------------------------------------------------- #
# 4. FP8 layer selection and environment overrides
# ----------------------------------------------------------------------------------------------------------------- #
class Attn(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.q_proj, self.k_proj, self.v_proj, self.output_proj = (torch.nn.Linear(64, 64) for _ in range(4))


class Block(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.self_attn, self.cross_attn = Attn(), Attn()
        self.mlp = torch.nn.Module()
        self.mlp.layer1, self.mlp.layer2 = torch.nn.Linear(64, 256), torch.nn.Linear(256, 64)
        self.adaln_modulation_self_attn = torch.nn.Sequential(torch.nn.Linear(64, 16), torch.nn.Linear(16, 192))


class Dit(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.x_embedder = torch.nn.Linear(68, 64)
        self.blocks = torch.nn.ModuleList([Block(), Block()])
        self.final_layer = torch.nn.Linear(64, 64)


dit = Dit()
sel = [n for n, mod in dit.named_modules() if vs.fp8_linear_filter(mod, n)]
check("FP8 selects exactly the attention/MLP linears inside blocks", len(sel) == 2 * 10
      and all(n.startswith("blocks.") for n in sel) and not any("adaln" in n for n in sel), f"{len(sel)} layers")
os.environ["MIMIC_VIDEO_LATENT_FRAMES"] = "6"
os.environ["MIMIC_VIDEO_FP8"] = "0"
check("env overrides config", vs.resolve_video_speedups(None, True) == (6, False))
del os.environ["MIMIC_VIDEO_LATENT_FRAMES"], os.environ["MIMIC_VIDEO_FP8"]
check("no env -> config values", vs.resolve_video_speedups(8, True) == (8, True))
try:
    n = vs.quantize_dit_fp8(dit, check_device=False)
    y = dit.blocks[0].mlp.layer1(torch.randn(8, 64, dtype=torch.bfloat16).to(torch.float32))
    check("torchao quantize_ converts the selected layers", n == 20, "ran on CPU")
except Exception as exc:  # torchao FP8 kernels are CUDA-only in most builds
    print(f"[SKIP] torchao FP8 conversion on CPU: {type(exc).__name__}: {str(exc)[:100]}")

print(f"\n{sum(RESULTS)}/{len(RESULTS)} checks passed")
sys.exit(0 if all(RESULTS) else 1)
