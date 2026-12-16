# mimic-video action decoder: speed & generalization audit

Target: [`mimic-video/mimic-video`](https://github.com/mimic-video/mimic-video) at commit `a38dbfe`
(paper: arXiv 2512.15692). The "action transformer" is `World2ActionDIT`
(`model/cosmos_predict2/models/world2action_dit.py`). It cross-attends to layer-20 hidden states of a frozen
Cosmos-Predict2 2B video DiT.

Files here:

| file | what |
|---|---|
| `mimic-video-perf-generalization.patch` | the full `git am`-able patch against mimic-video `a38dbfe` (3 commits; everything below) |
| `tests/test_decoder.py`, `tests/harness.py` | CPU checks of the patched decoder against the original file (TransformerEngine/flash-attn stubbed with plain PyTorch) |
| `tests/test_video_speedups.py`, `tests/autostub.py` | CPU checks of the video-backbone switches (shorter scratchpad, fixed deployment noise, feature cache, FP8 layer selection) |
| `tests/flops.py`, `tests/vae_flops.py` | analytic FLOP budget per action chunk; measured VAE encode FLOPs |
| `ARCHITECTURE.md` | whole-system architecture, world-model acceleration with ~no retraining, looped decoder study |
| `loop/` | looped-decoder toy experiment (`loop_exp.py`) and raw results |

**What was verified and what was not.** No GPU was available, so I did not measure wall-clock speedups on
GPU and ran no LIBERO or SIMPLER rollouts.
- Verified on CPU in fp32 (14/14 decoder checks and 22/22 backbone-switch checks pass):
  - the exact changes give bit-identical outputs;
  - the original checkpoints load strictly into the patched model;
  - the new training paths match their reference computation, gradients included;
  - the two findings marked "proven" below.
- Not verified: FP8 and 8-bit attention numerics and speed (GPU-only), and anything marked *[retrain]*. Those items are hypotheses with a mechanism behind them. They
  need a training run and a success-rate eval before anyone relies on them.

---

## 1. Where the time goes

One action chunk with the released LIBERO setup costs about 160 TFLOP. That setup is τ_v = 1
(`stop_after_step=0`), video layer 20, 10 action flow steps, 480×640 input, and 16 latent frames, which
gives **19,200 context tokens**. Of those 160 TFLOP, 67% is the video backbone, 25% the action decoder and
5% the VAE encode of the observation frames. (The VAE was added after the first version of this report.)

```
variant                                                VAE     T5   video  decoder   total  speedup  (TFLOP)
released (tau_v=1, layer 20, 10 action steps)          8.3    4.8   107.2    40.24   160.5     1.0x
+ cache cross-attn K/V across flow steps [exact]       8.3    4.8   107.2     5.45   125.7     1.3x
+ cache T5 prompt embedding [exact]                    8.3    0.0   107.2     5.45   120.9     1.3x
+ 4 action flow steps                                  8.3    0.0   107.2     4.50   120.0     1.3x
+ video horizon 16 -> 6 latent frames [retrain]        8.3    0.0    26.1     1.80    36.2     4.4x
+ decoder reads 2x2-pooled context [retrain]           8.3    0.0    26.1     0.58    34.9     4.6x

video backbone split at 19200 tokens: self-attention 57%, linear layers 43%
future (noise) tokens: 87.5% of backbone tokens at tau_v=1

decoder alone: 40.2 -> 5.45 TFLOP (7.4x) with exact K/V caching; 8.9x with 4 steps
K/V share of original decoder FLOPs: 96.1%
```

**Bottom line on "10×".**
- **The action transformer itself:** 7.4× fewer FLOPs, exactly, with no retraining (in the patch). About 9×
  with 4 flow steps (quality needs checking).
- **The whole policy:** the exact fixes give only 1.3×, because the video backbone dominates. 10× per chunk
  needs the *[retrain]* items in §4. The largest is shrinking the generated video from 12.2 s to the ~3 s
  the action chunk actually uses (4.4× in FLOPs once the VAE encode is counted). 8-bit attention, FP8 GEMMs
  and real-time chunking would supply the rest; see [`ARCHITECTURE.md`](ARCHITECTURE.md).

---

## 2. Findings: speed

### S1. Cross-attention K/V of the video context recomputed at every flow step (fixed, exact)
`World2ActionDIT.forward` re-runs `ctx_norm` and all 2×24 K/V projections of the 19,200×2048 context on
every Euler step. Lines (original file):
- `world2action_dit.py:891`: `ctx_norm`
- `:301-302`: `k_proj` / `v_proj` inside every block
- `pipelines/world2action.py:224`: the 10-step loop

The context does not change across the 10 steps. Those projections are **96% of decoder FLOPs**
(3.9 TFLOP per step).

**Patch.**
- `World2ActionDIT.precompute_cross_kv()` projects the context once per chunk. It returns a
  `[L, 2, B, N, H, Dh]` stack, which `World2ActionPipeline.__call__` reuses for all steps.
- The CUDA-graph path needed extra care. The graph helper (`imaginaire/utils/graph.py:create_cuda_graph`)
  allocates a static copy of *every argument for every block*. Passing the 1.9 GB stack would have created
  24 copies. Instead, the decoder binds one static K/V buffer that captured blocks read directly, and passes
  a 1-element placeholder to the graph.
- Bit-identical outputs (test checks 2–4, 14).
- CPU timing at full decoder size with 1/8 context: 3.4–3.7×. At the real 19,200 tokens the ratio rises
  toward 7.4×, because K/V dominates even more.

### S2. T5-11B re-encodes the instruction on every policy query (fixed, exact)
`eval/libero/run.py:174` and `eval/bridge/.../video_action_model.py:191` pass `prompt=` without
`prompt_embedding`. Every chunk therefore runs the T5-11B encoder on 512 padded tokens (~4.8 TFLOP) for a
string that is constant over the episode.

**Patch:** `Video2World2ActionPipeline` caches embeddings per prompt.

### S3. The video DiT clones every intermediate layer (fixed)
`text2image_dit.py` clones 21 layers of hidden states (21 × 79 MB at 19k tokens) when only layer 20 is
used. **Patch:** it now copies only the requested layer and keeps `None` placeholders, so indexing is
unchanged.

### S4. 12.2 s of video is generated to execute 0.25 s of actions *[retrain, biggest lever]*
- **LIBERO:** the video model processes 5 observation frames and 56 future frames at 5 Hz, which is
  16 latent frames × 1,200 tokens. The action chunk is 60 steps at 20 Hz (3 s), so it only depends on
  latent frames ≈2–5. Of those 60 actions, `eval.sh` executes 5.
- **Bridge:** the same 56-frame video serves a 15-action chunk at 5 Hz.

The paper shows τ_v = 1 works best, i.e. the future latents fed to the backbone are pure noise. So the
other ~10 future latent frames are 12,000 tokens of noise. The backbone runs full attention over them (the
O(N²) term is about half of video FLOPs).

**Proposal** (the switch is now in the patch: `video_num_latent_frames=6`):
1. Cheapest first: keep the video model as is and retrain only the decoder at 6 latent frames. RoPE-3D is
   relative, so the backbone runs at any length, and the VAE is causal, so the first 6 latents are exactly
   those of the first 21 pixel frames (test checks this). If action quality drops, LoRA-finetune the video
   model at `state_t = 6` (61 → 21 pixel frames).
2. Retrain the decoder (≈26k–50k steps per the paper's Table IV).
3. Expected: **4.1× fewer video FLOPs** and 3× fewer decoder K/V FLOPs.

Optionally also try 2×2 pooling of the context before the decoder's K/V projection. That gives another
4× on decoder K/V and is a mild regularizer.

### S5. Other speed items (not in patch)
- **Flow steps.** The decoder acts as an inverse-dynamics model given a video plan, so the action posterior
  is narrow. Sweep `num_action_denoising_steps` (new argument) over 10/6/4/2 on the current checkpoint.
  This needs no retraining.
- **FP8 for the video DiT (now in the patch, `video_fp8`).** The DiT's projections are plain `nn.Linear`,
  so TransformerEngine's `fp8_autocast` does *not* apply. The patch uses torchao's inference FP8 with
  per-row scales on the attention and MLP linears of the blocks only. Needs sm_89+ (Ada, Hopper,
  Blackwell). Validate feature drift at layer 20 (see `ARCHITECTURE.md`).
- **Real-time chunking** (Black et al. 2025, async inpainting of the next chunk). The policy currently
  predicts 60 actions, executes 5 and discards 55. Running the next query while the current chunk executes
  removes the stall.

---

## 3. Findings: generalization / quality

### G1. The decoder sees the 19,200 video tokens as an unordered set (proven; fix implemented, opt-in)
- The video backbone uses `pos_emb_cls="rope3d"` with `extra_per_block_abs_pos_emb=False`
  (`configs/config_video2world.py:115,123`). RoPE rotates q/k inside attention but writes no position into
  the residual stream.
- The decoder's cross-attention applies no positional encoding: RoPE is gated on `is_selfattn`
  (`world2action_dit.py:317`), and `rope_emb=None` is passed anyway (`:912`).
- **Test check 5:** shuffling all 19,200 context tokens leaves the original decoder's output unchanged
  (max |Δ| 5e-6, float noise).
- **Consequence:** the inverse-dynamics decoder cannot directly tell *where* in the image or *when* in the
  plan a feature is. Relative end-effector motion over time is exactly what it must decode. It can only
  recover order from content, which is the kind of shortcut that hurts out of distribution (new scenes and
  object layouts).

**Patch:** `context_rope=True`.
- **Keys** get a 3D RoPE: time in video frames relative to the newest observation frame (from the causal
  VAE's 1+4k frame grouping), plus latent row and latent column.
- **Queries** get a time-only RoPE at their own timestamp: obs token at 0, action k at k·video_hz/action_hz.
- Effect: the temporal part of q·k depends on (t_action − t_frame), a built-in bias toward the frames each
  action is aligned with, and every key gets an absolute image position.
- No new parameters. Eager and cached paths match (checks 9–12).
- **Requires training a new decoder.** Config fields: `context_rope_{num_obs_tokens, video_hz, action_hz,
  num_obs_pixel_frames, temporal_compression}`.
  - LIBERO: 5 / 20 / 5 obs frames.
  - Bridge: `action_hz=5`, `num_obs_pixel_frames=5`.

### G2. The deployment operating point is almost absent from training, and training leaks the ground-truth future (fix implemented, opt-in)
- **Deployment.** The released default is τ_v = 1, i.e. σ = σ_max = 80 with `stop_after_step=0`
  (`pipelines/video2world.py:927-934`). The future latents are pure noise there.
- **Training.** `draw_video_sigma` (`world2action_model.py:360`) uses the video-pretraining distribution:
  log-normal σ × √16 with median ≈4, plus 5% log-uniform in [200, 1e5]. σ ≈ 80 is about 3 std out. Well
  under 1% of samples land near the operating point.
- **The bigger issue: the training input is the ground-truth future plus noise.** At the median σ ≈ 4 the
  backbone features carry the true future, so the decoder learns a nearly-GT inverse-dynamics model. At
  deployment there is no GT future, only the backbone's own one-step plan. The paper itself attributes the
  remaining errors to the video plans being imperfect or off-distribution (appendix E). This is
  exposure bias in the decoder's input.

**Patch:**
- `video_sigma_deploy_prob = p`: a fraction p of samples train at exactly σ_max.
- For those samples, the future latents are replaced by **pure noise**, exactly as `generate_video` does.
  Conditioning frames are unaffected, because FRAME_REPLACE re-inserts them.
- The decoder then learns on the backbone's real deployment-time features, including its mistakes.
- Suggested sweep: p ∈ {0.25, 0.5}. A large p trades away robustness at other τ_v, which matters only if
  you tune τ_v per task as the paper does.

### G3. The released action flow-time sampler differs from the paper
The paper says 𝒯_a ∝ √(τ_a − 0.001), the π0-style Beta(1.5, 1) that emphasizes high noise.
`configs/defaults/world2action_pipe.py:53` sets `alpha=1.0, beta=1.0`, which is uniform. Worth one
ablation, especially if steps are cut (S5), since few-step sampling depends on accuracy at high τ_a.

### G4. The loss covers 60 actions; 5 are executed
The MSE is uniform over the 3 s chunk (`world2action_model.py:307`), while closed-loop control uses the
first 0.25 s. Two ablations: down-weight the tail, or train with a shorter horizon. The second also cuts
self-attention and the cost of S4.

### G5. Decoder capacity
24 blocks × 1024 is about 470M parameters, trained from scratch. Some splits have 10% or a single demo
(`libero_*_tenth`, `*_one`). Once positional structure exists (G1), a smaller decoder (12 × 768) is a
cheap ablation that may generalize better and is ~3× cheaper per step.

---

## 4. Training throughput

### T1. One action sample per 2B-backbone forward (fixed, opt-in)
Each training step runs the frozen backbone (20 layers, 19k tokens) for one (τ_a, ε) draw per sample.
**Patch:** `num_action_samples_per_video = K` draws K action noises per video context, as MAR does with
`diffusion_batch_mul`.
- The decoder folds the K samples into the cross-attention query axis (cross-attention is independent per
  query). K/V are projected once per context and are not duplicated.
- Self-attention, MLP and AdaLN stay per-sample.
- Forward and gradients match an explicit repeated-context computation (checks 6–8).
- With K = 4: 4× the action supervision per backbone forward for roughly 10–20% more step time.

Per training example the frozen backbone forward costs ~107 TFLOP and the decoder's forward and backward
for one flow step ~12 TFLOP, so the backbone is ~90% of training compute. Everything that makes training
faster therefore attacks the backbone forward:

| switch | training compute per action sample | notes |
|---|---|---|
| none | ~119 TFLOP | |
| `num_action_samples_per_video=8` | ~15 TFLOP (~7.8× less) | samples share one clip, so gain in steps-to-quality is unmeasured |
| `MIMIC_VIDEO_ATTN=sage` | backbone ~1.2–1.5× faster | frozen backbone only; decoder uses its own attention, gradients untouched |
| `video_fp8=True` | backbone ~1.15–1.3× faster | frozen backbone only; GPU sm_89+ |
| `video_num_latent_frames=6` | backbone 107 → 26 TFLOP, decoder K/V ~2.7× less | decoder must be evaluated at the same N |
| `video_feature_cache_dir` | cached samples: decoder only (~12 TFLOP at 16 frames) | from the 2nd epoch; see T2 |

These multiply: e.g. 6 latent frames with K = 8 is ~4.3 TFLOP per action sample, ~28× less than the original.

### T2. Backbone feature cache (opt-in)
Deployment always uses the same noise tensor (`seed=0`). With `video_deploy_noise_fixed=True` the
deployment-point training samples use that same tensor, so their backbone input is a deterministic function
of the observation frames and the prompt: the ground-truth future never reaches the backbone there.
`video_feature_cache_dir` stores their layer-20 features on disk, keyed by a hash of exactly those inputs
plus a signature of the setup (backbone path, layer, sigma, seed, latent frames, FP8, attention mode,
`video_feature_cache_tag`). A hit returns what the backbone would have computed; checks 14–19 verify hits,
misses and mixed batches against the uncached path.
- Needs `video_sigma_deploy_prob > 0`; with 1.0 every sample is cacheable. That also means training only at
  the deployment point, which is a quality choice to ablate (G2).
- Entry size: 78.6 MB at 16 latent frames, 29.5 MB at 6, in bf16. `video_feature_cache_max_gb` caps the
  directory. Use precomputed VAE latents (`*_videmb` configs) so cached steps skip the VAE as well.
- The first epoch runs at normal speed and fills the cache; later epochs skip the backbone for cached
  samples. Multiple ranks can share the directory (writes are atomic).

---

## 5. Bugs fixed

- **B1. `FinalLayer` input width.** `FinalLayer` built its AdaLN projection as `Linear(hidden_size, …)`,
  but with AdaLN-LoRA it receives the rank-R pair-timestep feature. It only works because R = D in the
  released configs; any other `pair_timestep_feature_rank` crashes (check 13). Now sized by R. Checkpoints
  are unaffected.
- **B2. `dit_ema` never defined when EMA is disabled.** `World2ActionPipeline.dit_ema` is only set when
  EMA is enabled. `apply_fsdp` and the LoRA branch read it unconditionally, so they raise AttributeError
  with FSDP or LoRA and EMA off. It now defaults to `None`.
- **Not changed, worth knowing:** `World2ActionPipeline.from_config` loads the decoder with
  `strict=False`. A renamed or missing key is silently left at its meta/initial value instead of raising.

---

## 6. Suggested experiment order

1. **Apply the patch.** Re-run the released checkpoints with defaults; they are unchanged. Confirm the
   success rate is identical and measure latency (S1 and S2 are exact).
2. **Sweep `num_action_denoising_steps`** over 10/6/4/2 on the released checkpoints (no training).
3. **Retrain the decoder** with `num_action_samples_per_video=4`, `video_sigma_deploy_prob=0.5` and
   `context_rope=True`. Ablate each switch separately. Evaluate on LIBERO plus SIMPLER-Bridge "variant
   aggregation", which is the generalization split.
4. **Shorten the video horizon:** `video_num_latent_frames=6`, retrain the decoder and compare. Only if
   quality drops, add a video LoRA at `state_t=6`. This is the step that makes the end-to-end speedup large.
5. **Speed up training runs:** `num_action_samples_per_video`, `MIMIC_VIDEO_ATTN=sage`, `video_fp8`, and the
   feature cache (T2) once the features pass the validation gate in `ARCHITECTURE.md`.
6. **Optional:** real-time chunking, smaller decoder.

## Applying the patch and the switches

```bash
cd mimic-video && git checkout a38dbfe && git am /path/to/mimic-video-perf-generalization.patch
```

With no switch set, behaviour is unchanged except for the exact fixes (K/V caching, prompt cache, bug
fixes). Everything else is opt-in:

| switch | where | effect | retraining |
|---|---|---|---|
| (always on) | decoder, eval | exact K/V caching across flow steps, T5 prompt cache, layer-copy fix | none, bit-identical |
| `num_action_denoising_steps` | `Video2World2ActionPipeline.__call__` | fewer action flow steps | none; check quality |
| `MIMIC_VIDEO_ATTN=sage` | env, video backbone | 8-bit attention (SageAttention) | none; validate features |
| `video_fp8=True` / `MIMIC_VIDEO_FP8=1` | model config or env | FP8 GEMMs in the video DiT blocks (torchao, sm_89+) | none; validate features |
| `video_num_latent_frames=N` / `MIMIC_VIDEO_LATENT_FRAMES=N` | model config or env | backbone runs on N latent frames instead of 16 (6 → ~4× fewer backbone FLOPs) | decoder (video LoRA optional) |
| `num_action_samples_per_video=K` | model config | K action samples per backbone forward in training | training option |
| `video_sigma_deploy_prob=p` | model config | fraction of training samples at the deployment noise point, pure noise | decoder |
| `video_deploy_noise_fixed=True` | model config | those samples use deployment's exact noise tensor (seed 0) | decoder |
| `video_feature_cache_dir=...` | model config | disk cache of backbone features for those samples | training option |
| `context_rope=True` | decoder config | positions for the video tokens in the decoder | decoder |

The eval loaders (`eval/libero/run.py`, `eval/bridge/.../video_action_model.py`) read `video_num_latent_frames`
and `video_fp8` from the same experiment config, so a decoder trained with a shorter scratchpad is evaluated
with it. The environment variables override the config in both places.

## Reproduce the CPU checks

```bash
git clone https://github.com/mimic-video/mimic-video && cd mimic-video && git checkout a38dbfe
git show HEAD:model/cosmos_predict2/models/world2action_dit.py > /tmp/orig_world2action_dit.py
git am /path/to/research/mimic-video/mimic-video-perf-generalization.patch
pip install torch einops
python -I /path/to/research/mimic-video/tests/test_decoder.py model /tmp/orig_world2action_dit.py
pip install numpy loguru attrs omegaconf termcolor tqdm torchao
python /path/to/research/mimic-video/tests/test_video_speedups.py model
python /path/to/research/mimic-video/tests/flops.py
```
