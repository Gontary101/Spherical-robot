"""Raw pictures of shots.py graded like the film, side by side:  <film python> grade.py out.jpg <width or 0> a.exr [b.exr ...]   EV=1.8 opens the lens by 1.8 stops"""
import os
import sys

import numpy as np
from PIL import Image

H = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(H, "..", "..", "film"), os.path.join(H, "..")]
import finish as F  # noqa: E402
import layout as L  # noqa: E402

ev, out, w, T = float(os.environ.get("EV", 0)), sys.argv[1], int(sys.argv[2]), []
for p in sys.argv[3:]:
    im = F.exr(p)
    W = w or im.shape[1]
    T.append((F.grade(im, 0, (W, int(round(im.shape[0] * W / im.shape[1]))), ev, L.LOOK, True) * 255).astype(np.uint8))
Image.fromarray(np.concatenate(T, 1)).save(out, quality=94)
