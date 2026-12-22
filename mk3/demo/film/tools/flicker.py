"""Does the picture boil? The same frames of a shot at several noise thresholds. Blender's python, on the graphics card (part 1), then the film's python here (part 2):
    FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/flicker.py render <shot> <first> <last> .03,.015,.. <out dir> [seconds]     missing frames only; the thresholds take turns
    FPY tools/flicker.py compare <shot> <dir of the frames> <first> <last> .03,.015,..                                        spread over time, after the camera's motion is taken out
    FILM=tools/film_move.json FPY tools/flicker.py mist t_move <first> <last> <out dir> [quality]     the same frames without and with their mist as n0_, nmist_, for compare with "mist,0"
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
if sys.argv[1] == "render":
    import blender_film as BF
    t0 = time.time(); shot, a, b, N, out = sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5].split(","), sys.argv[6]; limit = float(sys.argv[7]) if len(sys.argv) > 7 else 1050; os.makedirs(out, exist_ok=True)
    F = BF.FS.film(); s = BF.FS.shot(F, shot); S, act = BF.load_shot(F, s, BF.Q["final"], os.cpu_count()); last = 0; print(f"loaded {time.time() - t0:.0f} s, world {act.world}", flush=True)
    for k in range(a, b):
        for n in N:
            f = f"{out}/n{n}_{k:04d}.exr"
            if os.path.exists(f): continue
            if time.time() - t0 + 1.2 * last > limit: print("time is up", flush=True); sys.exit()
            t = time.time(); S.cycles.adaptive_threshold = float(n); act.overlays.update(k); act.goto(S, k); BF.lens(F, s, S, k); S.cycles.seed = k; T = BF.render(f); last = time.time() - t; print(f"{n} frame {k}: {last:.1f} s {T}", flush=True)
elif sys.argv[1] == "mist":
    import filmspec as FS
    import finish as X
    import OpenEXR
    shot, a, b, d, q = sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5], (sys.argv[6:] or ["check"])[0]; F = FS.film(); s = FS.shot(F, shot); os.makedirs(d, exist_ok=True)
    for k in range(a, b):
        f = os.path.join(FS.OUT, "raw", q, shot, f"f{k:04d}"); assert json.load(open(f + ".json")).get("rooms"), "no mist in this view"
        for n, im in (("0", X.exr(f + ".exr")), ("mist", X.linear(F, s, k, q))):
            with OpenEXR.File({"type": OpenEXR.scanlineimage, "compression": OpenEXR.ZIP_COMPRESSION}, {"RGB": OpenEXR.Channel(im.astype("float32"))}) as o: o.write(f"{d}/n{n}_{k:04d}.exr")
else:
    import cv2
    import numpy as np

    import filmspec as FS
    import finish as X
    shot, d, a, b, N = sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), sys.argv[6].split(","); F = FS.film(); s = FS.shot(F, shot); K = range(a, b); W, H = F["width"], F["height"]
    lum = lambda im: im @ np.array([.2126, .7152, .0722], np.float32) * 255
    G = {n: [X.grade(X.exr(f"{d}/n{n}_{k:04d}.exr"), 0, film=False).astype(np.float32) for k in K] for n in N}; Y = {n: [lum(g) for g in G[n]] for n in N}; C = [FS.camera(F, s, k) for k in K]; m = len(K) // 2; best = Y[N[-1]]      # the last threshold is the cleanest
    cam = lambda c: np.array([[c["lens"] / 36 * W, 0, -W / 2], [0, -c["lens"] / 36 * W, -H / 2], [0, 0, -1.0]]) @ np.asarray(c["R"]).T      # direction in the world -> pixel
    xy = np.stack(np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32)), 2); near, far = [], []
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM); u8 = lambda y: np.clip(y, 0, 255).astype(np.uint8)
    for c, y in zip(C, best):
        q = np.concatenate([xy + .5, np.ones((H, W, 1), np.float32)], 2) @ (cam(c) @ np.linalg.inv(cam(C[m]))).T; far.append((q[..., :2] / q[..., 2:] - .5).astype(np.float32)); a = cv2.remap(y, far[-1], None, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        fl = dis.calc(u8(best[m]), u8(a), None); near.append(cv2.remap(far[-1], xy + fl, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE))      # what the picture itself says about things that move
    P = {}
    for a in sys.argv[7:]: name, how, box = a.split(":"); P[name] = how, [int(v) for v in box.split(",")]
    print("spread over time in steps of 255 (graded, without grain): one pixel | patch of 8 | patch of 32;  largest step of a patch of 32 between two frames")
    A = {n: {h: np.array([cv2.remap(y, f, None, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE) for y, f in zip(Y[n], M)]) for h, M in (("far", far), ("near", near))} for n in N}
    for name, (how, (x0, y0, x1, y1)) in P.items():
        for n in N:
            Z = A[n][how][:, y0:y1, x0:x1]; r = []
            for w in (1, 8, 32):
                B = np.array([cv2.blur(z, (w, w)) for z in Z]) if w > 1 else Z; t = np.arange(len(B)) - (len(B) - 1) / 2; B = B - B.mean(0); B = B - np.tensordot(t, B, (0, 0)) / (t @ t) * t[:, None, None]; r.append(float(np.sqrt((B ** 2).sum(0) / (len(B) - 2)).mean()))      # light that changes evenly is no noise
            Z0 = A[N[-1]][how][:, y0:y1, x0:x1]; e = [float(np.std([cv2.blur(z - y, (w, w)) if w > 1 else z - y for z, y in zip(Z, Z0)], axis=0).mean()) for w in (1, 8, 32)]      # what this threshold adds to the cleanest one, over time
            print(f"  {name:10s} {n:5s} {r[0]:.2f} | {r[1]:.2f} | {r[2]:.2f}; {np.abs(np.diff(B, axis=0)).max():.2f}   (brightness {Z.mean():.0f})" + (f"   difference to {N[-1]}, over time: {e[0]:.2f} | {e[1]:.2f} | {e[2]:.2f}" if n != N[-1] else ""))
        o = os.path.join(d, name); rows = [np.repeat(np.repeat(np.array([np.clip(cv2.remap(g, (far if how == "far" else near)[i], None, cv2.INTER_CUBIC)[(y0 + y1) // 2, x0:x1], 0, 1) for i, g in enumerate(G[n])]), 8, 0), 4, 1) for n in N]
        cv2.imwrite(o + "_time.png", (np.concatenate([np.concatenate([r, np.ones((8, *r.shape[1:]))]) for r in rows])[..., ::-1] * 255).astype(np.uint8))      # one line of the picture, time runs down: boiling is a pattern across
        v = cv2.VideoWriter(o + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), 24, (2 * (x1 - x0) * len(N), 2 * (y1 - y0)))
        for _ in range(4):
            for i in range(len(K)): v.write((cv2.resize(np.hstack([np.clip(G[n][i][y0:y1, x0:x1], 0, 1) for n in N]), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)[..., ::-1] * 255).astype(np.uint8))
        v.release()
