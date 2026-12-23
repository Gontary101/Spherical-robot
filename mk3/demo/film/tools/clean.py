"""One finished frame as the film shows it, without title, numbers and fade: FPY tools/clean.py <shot> <frame> <out.png or .jpg> [quality]"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import filmspec as FS  # noqa: E402
import finish as X  # noqa: E402

F = FS.film(); s = FS.shot(F, sys.argv[1]); k = int(sys.argv[2]); q = (sys.argv[4:] or ["final"])[0]
im = X.grade(X.linear(F, s, k, q), s["start"] + k, (F["width"], F["height"]), s.get("exposure", 0.0), scene=s["scene"]); cv2.imwrite(sys.argv[3], (im[..., ::-1] * 255 + .5).astype(np.uint8), [1, 95]); print(sys.argv[3])
