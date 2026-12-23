"""Compares the frames of two folders: python tools/two_cards.py folder folder.  Exit 0: no difference that anybody could see; 1: they differ; 3: not compared.
Compared are means over tiles of 16 x 16 pixels, after a curve like the eye's (log): the grain that is left after denoising differs a little by nature, a light, a material or a missing object shows as a whole tile."""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import broke  # noqa: F401  first: no error reads like a verdict
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import filmspec as FS  # noqa: E402

LIMIT = dict(all=.003, tile=.03, worst=.12)                       # stops (1 stop: twice the light): the whole picture; 99 of 100 tiles; every tile. Two neighbouring frames of a film may differ by about .02


def main():
    import finish
    def tiles(p): im = finish.exr(p)[..., :3].astype(float); h, w = (n // 16 * 16 for n in im.shape[:2]); return im[:h, :w].reshape(h // 16, 16, w // 16, 16, 3).mean((1, 3))
    a, b = sys.argv[1:3]; bad = 0; F = sorted(os.path.basename(p) for p in glob.glob(os.path.join(a, "*.exr")) if os.path.exists(os.path.join(b, os.path.basename(p))))
    for f in F:
        x, y = (tiles(os.path.join(d, f)) for d in (a, b)); g = [json.load(open(os.path.join(d, f[:-3] + "json"))).get("gpu") for d in (a, b)]; d = np.abs(np.log2((x + .01) / (y + .01))).max(2); m = abs(float(np.log2(x.mean() / y.mean()))); t, w = float(np.quantile(d, .99)), float(d.max()); at = np.unravel_index(d.argmax(), d.shape)
        ok = m < LIMIT["all"] and t < LIMIT["tile"] and w < LIMIT["worst"]; bad += not ok; print(f"{'same     ' if ok else 'DIFFERENT'} {f} {g[0]} / {g[1]}: whole picture {m:.4f} stops, 99 of 100 tiles under {t:.3f}, worst {w:.3f} at x {16 * at[1]}, y {16 * at[0]}")
    print(f"{len(F)} frames compared, {bad} differ"); sys.exit(1 if bad else 0 if F else "no frame is in both folders")


if __name__ == "__main__": FS.checked(main)
