import json, sys
for f in sys.argv[1:]:
    r = json.load(open(f))
    for k, v in r.items():
        extra = " ".join(f"{kk.split('@')[1]}={vv:.4f}" for kk, vv in v.items() if "@" in kk)
        print(f"| {k} | {v['params_M']:.2f} | {v['iid']:.4f} | {v['ood_fast']:.4f} | {v['ood_clutter_noise']:.4f} | "
              f"{v['ood_occlusion']:.4f} | {v['spread_iid']:.4f} | {extra} |")
