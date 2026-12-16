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
| W2 | **FP8 GEMMs** for blocks 1–20 with torchao `quantize_(dit, Float8DynamicActivationFloat8WeightConfig())` (TE `fp8_autocast` would do nothing: the DiT uses `nn.Linear`) | none | linear layers are 43% of the backbone → **~1.15–1.3× backbone** on H100/Blackwell *(estimate)* | recipe only |
| W3 | **Async execution with real-time chunking** (Black et al. 2025: inference-time inpainting guidance for flow policies) | none | hides latency: compute chunk k+1 while chunk k executes, consistent with the actions already in flight; the robot stops waiting (A4) | recipe only |
| W4 | **VAE encoder**: profile, then `torch.compile` / channels-last / TensorRT | none | 8.3 TFLOP of conv3d per query, which usually runs at low GPU efficiency. It becomes ~25% of the FLOPs once W6 is done | measure first |
| W5 | **Batch across eval environments** | none | `_get_data_batch_input` hard-codes `self.batch_size = 1` for the fps and padding-mask tensors. Fixing it lets the 2-envs-per-GPU eval batch → eval throughput, not latency | small fix |
| W6 | **Shorter future scratchpad** (`state_t` 16 → 6–8 latent frames) with the video model unchanged | decoder | RoPE-3D is relative, so the backbone runs at any length. **4.1× fewer backbone FLOPs** at 6 frames. Whether layer-20 features keep their quality without a video LoRA is the open question; measure with the gate below | recipe only |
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

*(This section is filled from the controlled experiment below.)*
