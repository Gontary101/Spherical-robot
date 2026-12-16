# mimic-video: whole-system architecture, world-model speedups, looped action decoder

This is a follow-up to [`README.md`](README.md), which covers the action decoder. This document covers
three things:
- **§1** what the full system computes at deployment, and the design problems that follow from it;
- **§2–3** how to make the video world model faster and better with little or no retraining;
- **§4** whether a looped (weight-shared, "latent reasoning") action transformer would help.

How each claim was established is marked:
- *(code)*: read in the source at commit `a38dbfe`;
- *(measured)*: computed here on CPU;
- *(toy experiment)*: §4's controlled experiment;
- *(estimate)*: an expectation from published results, not measured on this model.

No GPU or checkpoints were available, so nothing here is a measured GPU latency or a robot success rate.

---

## 1. What the system actually computes per action chunk

```
5 RGB obs frames (5 Hz, 480x640) --> causal video VAE encoder ............ 8.3 TFLOP (measured)
                                     = 2 clean latent frames
14 future latent frames = 80 * eps, eps fixed (seed 0 on every query) ..... (code)
language --> T5-11B encoder, 512 tokens .................................. 4.8 TFLOP (now cached)
        |
        v  patchify 2x2: 16 latent frames x 30x40 = 19,200 tokens x 2048
Cosmos-Predict2 2B DiT, blocks 1..20 of 28 ................................ 107 TFLOP
        |   57% of it self-attention (quadratic in tokens), 43% linear layers
        |   87.5% of tokens are "future" tokens whose input is fixed noise
        v  layer-20 hidden states: 19,200 x 2048, no positional information
Action decoder: 24 blocks x 1024 (~470M params) x 10 Euler steps .......... 40 TFLOP (5.5 with K/V cache)
   queries: 1 proprio token + 60 noisy action tokens
        v
60 actions = 3 s at 20 Hz  -->  execute the first 5 (0.25 s)  -->  query again (robot waits)
```

### Problems with the system as a whole

**A1. At deployment this is not video generation.** *(code)*
- With τ_v = 1 (`stop_after_step=0`) the backbone runs once.
- Its future input is one fixed noise tensor: `generate_video` seeds `arch_invariant_rand` with `seed=0`
  on every query, and neither eval script passes a seed.
- So the "world model" is a video-pretrained encoder. It fills 16,800 *scratchpad tokens* with a one-shot
  guess of the future, and the decoder reads them.

Three consequences follow:
- Every diffusion-sampling accelerator buys nothing, because there is only one step. That rules out step
  distillation, consistency models, and step-to-step feature caching (TeaCache, FORA, PAB, Δ-DiT).
- Speedups must instead cut cost per token (kernels, precision), the number of tokens (horizon,
  resolution), or the number of layers.
- The scratchpad tokens are already the system's latent-reasoning workspace. This matters for §4.

**A2. Compute goes to the wrong places.** *(measured)*
- The backbone uses 67% of compute and the decoder (before caching) 25%.
- Inside the backbone, 87.5% of tokens hold the *future*, which spans 12.2 s of video. The decoder needs
  ~3 s of it and the robot executes 0.25 s.

**A3. The interface between the two models is one layer of 19,200 unordered tokens.** *(code; proven in
README check 5)* Fixed opt-in in the patch (`context_rope`).

**A4. Execution is synchronous.** *(code)* `VAMInference.step` blocks on the full forward every 5
actions. The robot stands still for the whole inference latency, 5 times per 60 predicted actions.

**A5. Only one camera.** *(code)* LIBERO's dataset config declares `wrist_rgb`
(`configs/dataloading/dataset/libero.yaml`), but the policy I/O uses only `workspace_rgb`. The paper
notes that wrist cameras are critical on their real bimanual robot. The decoder can take wrist-camera
tokens without touching the video model.

**A6. The decoder trains on noised ground-truth futures but deploys on pure noise.** *(code)* See README
G2; fixed opt-in.

---

## 2. Speeding up the world model with (close to) no retraining

Ranked by expected payoff. "None" means no weights change; "decoder" means retrain only the action
decoder, with the video model frozen as it already is.

| # | change | retraining | expected effect | status |
|---|---|---|---|---|
| W1 | **8-bit attention** (SageAttention2/3) at the single attention entry point `cosmos_predict2/module/attention.py` | none | self-attention is 57% of the backbone; the authors report 2–3× over FlashAttention-2 at the kernel level, less over FA3 on Hopper → **~1.2–1.5× backbone** *(estimate)* | **in patch**, opt-in `MIMIC_VIDEO_ATTN=sage`; untested on GPU |
| W2 | **FP8 GEMMs** for blocks 1–20 with torchao `quantize_(dit, Float8DynamicActivationFloat8WeightConfig())` (TE `fp8_autocast` would do nothing: the DiT uses `nn.Linear`) | none | linear layers are 43% of the backbone → **~1.15–1.3× backbone** on H100/Blackwell *(estimate)* | **in patch**, opt-in `video_fp8` / `MIMIC_VIDEO_FP8=1`; untested on GPU |
| W3 | **Async execution with real-time chunking** (Black et al. 2025: inference-time inpainting guidance for flow policies) | none | hides latency: compute chunk k+1 while chunk k executes, consistent with the actions already in flight; the robot stops waiting (A4) | recipe only |
| W4 | **VAE encoder**: profile, then `torch.compile` / channels-last / TensorRT | none | 8.3 TFLOP of conv3d per query, which usually runs at low GPU efficiency. It becomes ~25% of the FLOPs once W6 is done | measure first |
| W5 | **Batch across eval environments** | none | `_get_data_batch_input` hard-codes `self.batch_size = 1` for the fps and padding-mask tensors. Fixing it lets the 2-envs-per-GPU eval batch → eval throughput, not latency | small fix |
| W6 | **Shorter future scratchpad** (`state_t` 16 → 6–8 latent frames) with the video model unchanged | decoder | RoPE-3D is relative, so the backbone runs at any length. **4.1× fewer backbone FLOPs** at 6 frames. Whether layer-20 features keep their quality without a video LoRA is the open question; measure with the gate below | **in patch**, opt-in `video_num_latent_frames` / `MIMIC_VIDEO_LATENT_FRAMES`, applied in training and both eval loaders |
| W7 | Training-free sparse attention (Sparse VideoGen, Sliding Tile Attention, radial attention) | none | Low priority. These methods target 75k+ token videos and keep the early, high-noise steps *dense* because attention is most global there. mimic-video runs only the single highest-noise step at 19k tokens, their worst case. Measure attention locality first | not recommended yet |
| W8 | Text cross-attention K/V caching in the video DiT | none | exact but <2% of backbone FLOPs | skip |

**Combined estimate** *(estimate, not measured)*:
- W1 + W2 + W4 + the exact fixes already in the patch: roughly **1.8–2.5×** lower end-to-end latency.
- Adding W6: roughly **5–8×**.
- W3 removes the robot's waiting time altogether, as long as inference is shorter than the executed part of
  the chunk.

### Validation gate for every "no retraining" change
The decoder consumes backbone *features*, so feature drift matters more than visual quality.
1. Dump ~500 observations from held-out demos.
2. Run them through the dense bf16 baseline and through the modified backbone.
3. Report per-token cosine similarity of layer-20 features. Aim for ≥ 0.995; this is a suggested
   threshold, not a validated one.
4. Report action MSE between the two policies, and the MSE of each against the demo actions.
5. Only then run simulation success rates.

If a change fails the gate, retrain only the decoder on the modified features. That is cheap compared with
touching the video model.

---

## 3. Improving the world model's usefulness with (close to) no retraining

- **Q1. Choose the noise (no weight changes).** The deployed policy uses one arbitrary noise tensor
  (seed 0) for all 16,800 future tokens. The decoder was trained over random noise, so quality varies
  with the seed.
  - Score ~32 seeds by offline action MSE on held-out demos (no simulator needed) and deploy the best one.
  - Or optimize the ~1.1M noise values by gradient through the frozen backbone and decoder.
  - Selecting or optimizing initial noise is known to improve diffusion outputs (e.g. "golden noise",
    InitNO). Use a held-out split to avoid overfitting to the demos.
- **Q2. Read more than one layer (decoder retrain only).** Layers 0–20 are already computed, so a learned
  mix of e.g. layers 12, 16 and 20 is free at inference. The paper says the source layer "should ideally
  be learned".
- **Q3. Pick τ_v per task** (as the paper does). It costs extra backbone steps.
- **Q4. Add the wrist camera (decoder retrain only)**, per A5.
- **Q5. Where the real headroom is.** The paper's Fig. 1 shows that with ground-truth future video the
  decoder reaches near-perfect success, so policy quality is bounded by the video model's plan. More robot
  video for the video LoRA is the lever the paper itself points to. It is retraining, but of the cheap,
  video-only kind.

---

## 4. Would a looped action transformer (latent reasoning) help?

**Short answer: not a lot for quality. It is useful for parameters and cost.**
- At equal compute, a looped decoder matches the plain one at best, and loses when looped too hard.
- It gave no generalization gain with little data.
- Extra loops at test time ("thinking longer") gave at most ~4% and saturated.
- What looping does buy here: 4× fewer parameters at the same quality, and cheaper cross-attention K/V.

### Why, structurally *(code)*
- **Looping does not save FLOPs.** It trades parameters for iterations (Universal Transformers; recurrent-
  depth "latent reasoning", Geiping et al. 2025; Saunshi et al. 2025). FLOPs per forward pass equal the
  unrolled depth. It is not a speed technique by itself.
- **The decoder is already looped.** The flow sampler applies the 24-block network 10 times per chunk, 240
  block applications, carrying state in action space. The experiment below shows how much of the needed
  iteration this already covers.
- **The decoder is not the bottleneck.** The paper's Fig. 1 shows near-perfect success when the decoder
  reads features of the *ground-truth* future. Inverse dynamics from a good plan is mostly perception, not
  multi-step reasoning. The remaining errors come from the video plan.
- **The system already has a latent-reasoning workspace.** The 16,800 future "scratchpad" tokens are
  processed by 20 full-attention layers (A1). If you want more thinking, spend it there: a smaller τ_v
  (more video denoising steps) is exactly test-time compute, and the paper tunes it per task.
- **One structural benefit is specific to this decoder.** Cross-attention K/V depend only on the block's
  weights. With U unique blocks looped L times, K/V projection cost and the K/V cache shrink by U/24.
  - Example, 6 unique blocks × 4 loops: ~3.9 → ~1.0 TFLOP per chunk, a 1.9 → 0.5 GB cache, and ~470M →
    ~120M parameters.
  - That is real, but small next to the 107 TFLOP backbone.

### Controlled experiment *(toy experiment; `loop/loop_exp.py`)*
**Setup.**
- A mimic-like decoder: AdaLN on flow time, cross-attention → self-attention → MLP blocks, flow matching
  trained with a velocity target, 10 Euler steps at evaluation.
- It reads 216 positional "video tokens": a rendered end-effector bump on a 6×6 grid × 6 frames, with
  static distractors, random noise levels, and occluded frames that force interpolation across frames.
- It predicts 20 velocity actions at 4× the video rate.

**Variants.** All have 8 block applications per flow step unless noted:
- unique blocks × loops: 8×1, 2×4, 1×8;
- 2×4 trained without a loop embedding, evaluated at 2–12 loops;
- controls: 2×1 (shallow) and 16×1 (deep).

**Training.** 2,000 steps, batch 64, on 1,000 or 20,000 training examples. Two seeds for 1,000, one seed
for 20,000. Reference points: predicting zero gives MSE 0.18, an oracle mean-velocity predictor 0.06.

**Metric.** Action MSE; lower is better.

| train size | variant | params (M) | iid | ood: faster motion | ood: clutter + noise | ood: 50% occlusion | seed spread (iid) |
|---|---|---|---|---|---|---|---|
| 20k | plain 8×1 | 3.35 | 0.0725 | 0.154 | 0.140 | **0.102** | – |
| 20k | loop 2×4 | 0.87 | 0.0712 | 0.151 | 0.134 | 0.103 | – |
| 20k | loop 1×8 | 0.46 | 0.0846 | 0.181 | 0.143 | 0.112 | – |
| 20k | loop 2×4, no loop-emb | 0.87 | 0.0761 | 0.159 | 0.138 | 0.106 | – |
| 20k | shallow 2×1 (2 applications/step) | 0.87 | 0.0771 | 0.159 | 0.142 | 0.107 | – |
| 20k | deep 16×1 (16 applications/step) | 6.65 | **0.0697** | **0.150** | **0.123** | 0.104 | – |
| 1k | plain 8×1 | 3.35 | 0.0927 | **0.195** | **0.155** | **0.116** | 0.0015 |
| 1k | loop 2×4 | 0.87 | 0.0953 | 0.198 | 0.167 | 0.120 | 0.0009 |
| 1k | loop 1×8 | 0.46 | **0.0912** | **0.195** | 0.163 | 0.121 | 0.0011 |
| 1k | loop 2×4, no loop-emb | 0.87 | 0.1004 | 0.210 | 0.172 | 0.124 | 0.0196 |
| 1k | shallow 2×1 | 0.87 | 0.0992 | 0.207 | 0.174 | 0.125 | 0.0074 |

Test-time extra loops (2×4 trained at 4 loops, no loop embedding):

| train size | 2 loops | 4 (trained) | 6 | 8 | 12 |
|---|---|---|---|---|---|
| 20k | 0.1075 | 0.0761 | 0.0735 | 0.0731 | 0.0733 |
| 1k | 0.1334 | 0.1004 | 0.0983 | 0.0987 | 0.1005 |

**What it says:**
1. **Depth barely matters on an inverse-dynamics task once the flow sampler iterates.** Going from 2 to 8
   block applications per step improves in-distribution MSE by only 6–7%, and doubling to 16 by another
   4%. That is little headroom for any depth-like mechanism, looping included.
2. **At equal compute, looping ties or loses.**
   - 2×4 ties 8×1 on in-distribution error (−2% with 20k examples, +3% with 1k).
   - 1×8 loses 17% with 20k examples.
   - On the out-of-distribution sets the plain decoder is never worse than the looped ones with 1k
     examples, and is clearly better under clutter (0.155 vs 0.163–0.167).
   - Weight sharing did *not* act as a useful regularizer with little data.
3. **"Thinking longer" saturates fast.** Extra loops at test time gave −3.4% (20k) and −2% (1k), flat
   after ~6–8 loops and slightly worse at 12. This is not the open-ended test-time scaling seen on
   reasoning tasks.
4. **Unique capacity is what helped out-of-distribution.** The 16-block decoder was best under clutter
   (0.123 vs 0.140).
5. **A loop-index embedding matters.** Without it, training was unstable with little data (seed spread
   0.020 vs ~0.001).
6. **The efficiency side is real.** 2×4 matched 8×1 with 4× fewer parameters and trained 33% faster in
   this toy, because there are 4× fewer context K/V projections.

**Caveats.** This is a toy on CPU: small models, 2,000 steps, 1–2 seeds, synthetic "video". It tests
whether an inverse-dynamics-style decoder gets anything from looping. It cannot rule out gains on real
features or on long-horizon tasks.

### Recommendation
- **Do not invest in a looped decoder for quality or "latent reasoning".**
- **Do run one cheap ablation for efficiency:** 6 unique × 4 loops, with a loop-index embedding and input
  injection, against the 24-block decoder. Train it together with `context_rope` and the deploy-matched
  noise from the patch. Expect similar success rates with ~4× fewer parameters and ~4× cheaper context K/V.
- **If you want latent reasoning, put the compute in the video model's scratchpad.** Lower τ_v (more
  denoising steps) on hard tasks, and improve the video model, which the paper shows bounds policy quality.
