"""Start, middle and end of a rendered shot under one another, graded as in the film:  FPY tools/sheet.py <shot,shot> [quality]  -> out/sheet_<shot>.jpg"""
import glob
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import filmspec as FS  # noqa: E402
import finish as X  # noqa: E402

F = FS.film(); q = sys.argv[2] if len(sys.argv) > 2 else "check"
for s in sys.argv[1].split(","):
    f = sorted(glob.glob(os.path.join(FS.OUT, "raw", q, s, "f????.exr"))); R = []; shot = next(x for x in F["shots"] if x["id"] == s)
    if not f: print(s, "has no frames"); continue
    for i in (0, len(f) // 2, len(f) - 1):
        k = int(os.path.basename(f[i])[1:-4]); im = cv2.resize((X.grade(X.linear(F, shot, k, q), k, exposure=shot.get("exposure", 0.0), scene=shot["scene"])[..., ::-1] * 255).astype(np.uint8), (1280, 720), interpolation=cv2.INTER_AREA)
        cv2.putText(im, f"{s}  frame {k}", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 0), 4); cv2.putText(im, f"{s}  frame {k}", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2); R.append(im)
    p = os.path.join(FS.OUT, f"sheet_{s}.jpg"); cv2.imwrite(p, np.vstack(R), [1, 90]); print(p)
