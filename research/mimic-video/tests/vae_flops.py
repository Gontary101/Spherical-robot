import importlib.util, sys, types
import torch
from torch.utils.flop_counter import FlopCounterMode
root = sys.argv[1]
class _L:
    def __getattr__(self, n): return lambda *a, **k: None
for name in ["imaginaire", "imaginaire.utils", "imaginaire.utils.distributed", "imaginaire.utils.easy_io",
             "cosmos_predict2", "cosmos_predict2.tokenizers", "cosmos_predict2.tokenizers.interface"]:
    sys.modules[name] = types.ModuleType(name)
sys.modules["imaginaire.utils"].log = _L()
for f in ["broadcast", "get_rank", "sync_model_states"]:
    setattr(sys.modules["imaginaire.utils.distributed"], f, lambda *a, **k: 0)
sys.modules["imaginaire.utils.easy_io"].easy_io = None
sys.modules["cosmos_predict2.tokenizers.interface"].VideoTokenizerInterface = object
spec = importlib.util.spec_from_file_location("tok", f"{root}/cosmos_predict2/tokenizers/tokenizer.py")
tok = importlib.util.module_from_spec(spec); spec.loader.exec_module(tok)
with torch.device("meta"):
    vae = tok.VAE_(dim=96, z_dim=16, dim_mult=[1, 2, 4, 4], num_res_blocks=2, attn_scales=[],
                   temperal_downsample=[False, True, True], dropout=0.0)
print("encoder params (M):", sum(p.numel() for p in vae.encoder.parameters()) / 1e6)
for T in (5, 1):
    x = torch.empty(1, 3, T, 480, 640, device="meta")
    vae.clear_cache()
    with FlopCounterMode(display=False) as fc:
        vae.encode(x, scale=[0.0, 1.0])
    print(f"VAE encode of {T} frames at 480x640: {fc.get_total_flops()/1e12:.2f} TFLOP")
