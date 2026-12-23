"""Finished frames at full size beside each other, cut out round the robot, graded as in the film; and how much what stands still flickers.
    FPY tools/strip.py <shot> [quality] [first:last:step] [size of the cut, 512]     -> out/strip_<shot>_<n>.jpg, six cuts each"""
import glob
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import filmspec as FS  # noqa: E402
import finish as X  # noqa: E402

i, q, cut, z = (sys.argv[1:] + ["", "final", "::", "512"][len(sys.argv) - 1:])[:4]; z = int(z); F = FS.film(); s = FS.shot(F, i); r = FS.shot_rec(s)
have = sorted(int(os.path.basename(f)[1:-4]) for f in glob.glob(os.path.join(FS.OUT, "raw", q, i, "f????.exr"))); K = have[slice(*[int(x) if x else None for x in cut.split(":")])]; tiles, last, flick = [], None, []
for k in K:
    im = (X.grade(X.linear(F, s, k, q), k, exposure=s.get("exposure", 0.0), scene=s["scene"])[..., ::-1] * 255).astype(np.uint8); h, w = im.shape[:2]
    c = FS.camera(F, s, k); p = FS.pose(r["B"]["base"], r["hz"], float(FS.rec_time(F, s, k)))[0]; d = c["R"].T @ (np.asarray(p) - c["pos"]); f = c["lens"] / 36 * w; x, y = w / 2 + f * d[0] / -d[2], h / 2 - f * d[1] / -d[2]
    a, b = int(np.clip(x - z / 2, 0, w - z)), int(np.clip(y - z / 2, 0, h - z)); t = im[b:b + z, a:a + z].copy(); cv2.putText(t, str(k), (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 3); cv2.putText(t, str(k), (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 1); tiles.append(t)
    g = cv2.GaussianBlur(im.astype(np.float32), (0, 0), 1.5)
    if last is not None and last[0] == k - 1: flick.append((k, float(np.median(np.abs(g - last[1]))), float(np.abs(g.mean() - last[1].mean()))))
    last = k, g
for n in range(0, len(tiles), 6):
    t = tiles[n:n + 6]; t += [np.zeros_like(t[0])] * (6 - len(t)); p = os.path.join(FS.OUT, f"strip_{i}_{n // 6}.jpg"); cv2.imwrite(p, np.vstack([np.hstack(t[:3]), np.hstack(t[3:])]), [1, 93]); print(p)
if flick: print(f"{len(K)} frames; from frame to frame, of 255: median change of a point {np.mean([x[1] for x in flick]):.2f} (most {max(flick, key=lambda x: x[1])[1]:.2f} at {max(flick, key=lambda x: x[1])[0]}), of the mean brightness at most {max(x[2] for x in flick):.2f}")
