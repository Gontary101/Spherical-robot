"""<id>.exr of scenes.py -> small files, while the renders go on:  python3 convert.py <dir> [follow]
<id>.jpg logarithmic linear colour (camera.pack), <id>_z.png depth in mm at half size, <id>_i.png object numbers. Needs OpenEXR, OpenCV."""
import glob
import os
import sys
import time

import cv2
import numpy as np
import OpenEXR

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera as C  # noqa: E402


def one(d, i):
    with OpenEXR.File(f"{d}/{i}.exr", separate_channels=True) as f:
        c = {k: v.pixels for q in f.parts for k, v in q.channels.items()}
    g = lambda end: next(v for k, v in c.items() if k.lower().endswith(end))      # noqa: E731
    rgb = np.stack([g("combined." + x) for x in "rgb"], -1).astype(np.float32)
    z = next(v for k, v in c.items() if k.lower().endswith((".z", "depth.v", "depth.z", "depth.x")) and "combined" not in k.lower()).astype(np.float32)
    n = next(v for k, v in c.items() if "index" in k.lower())
    cv2.imwrite(f"{d}/{i}.jpg", C.pack(rgb)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 97, cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444])
    cv2.imwrite(f"{d}/{i}_z.png", (np.clip(z[::2, ::2], 0, 65) * 1000).astype(np.uint16))
    cv2.imwrite(f"{d}/{i}_i.png", np.rint(n).astype(np.uint16))
    os.remove(f"{d}/{i}.exr")


d, follow = sys.argv[1], len(sys.argv) > 2
while True:
    L = [os.path.basename(p)[:-5] for p in glob.glob(d + "/*.done") if os.path.exists(p[:-5] + ".exr")]
    for i in L:
        try:
            one(d, i)
        except Exception as e:
            print(i, repr(e), flush=True)
            raise
    if not L and (not follow or os.path.exists(d + "/END")):
        break
    time.sleep(1)
