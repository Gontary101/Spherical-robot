"""
Line drawings of the CAD for the build guide: orthographic view, flat shading, outlines, by a small depth-buffer rasteriser (no graphics card).

    im, at = view(items, eye, up, size)      items: [(V, F, colour or None for "already there")], at(points) -> pixels
"""
import numba as nb
import numpy as np

COLOUR = {"alu": (.78, .80, .83), "alu_dark": (.42, .46, .56), "steel": (.62, .65, .70), "tyre": (.27, .27, .30), "rubber": (.24, .24, .27), "tpu": (.95, .50, .15), "motor": (.33, .36, .46),
          "motor_black": (.30, .32, .38), "nylon": (.93, .80, .52), "nylon_light": (.96, .90, .74), "pcb": (.25, .60, .40), "foam": (.80, .86, .92), "cap": (.45, .55, .68), "white": (.95, .95, .95),
          "brass": (.85, .68, .30)}


@nb.njit(cache=True)
def _raster(P, C, I, zb, im, ib):
    H, W = zb.shape
    for t in range(P.shape[0]):
        x0, y0, z0 = P[t, 0]
        x1, y1, z1 = P[t, 1]
        x2, y2, z2 = P[t, 2]
        a = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(a) < 1e-12:
            continue
        for j in range(max(0, int(np.ceil(min(y0, y1, y2)))), min(H - 1, int(np.floor(max(y0, y1, y2)))) + 1):
            for i in range(max(0, int(np.ceil(min(x0, x1, x2)))), min(W - 1, int(np.floor(max(x0, x1, x2)))) + 1):
                u = ((i - x0) * (y2 - y0) - (x2 - x0) * (j - y0)) / a
                v = ((x1 - x0) * (j - y0) - (i - x0) * (y1 - y0)) / a
                if u < -1e-9 or v < -1e-9 or u + v > 1 + 1e-9:
                    continue
                z = z0 + u * (z1 - z0) + v * (z2 - z0)
                if z > zb[j, i]:
                    zb[j, i] = z
                    im[j, i] = C[t]
                    ib[j, i] = I[t]


def view(items, eye, up=(0, 0, 1), size=(1500, 1080), ss=2, focus=None):
    """focus: points that must fill the picture (default: everything)"""
    d = np.array(eye, float) / np.linalg.norm(eye)
    r = np.cross(up, d)
    r /= np.linalg.norm(r)
    R = np.array([r, np.cross(d, r), d])
    Q = np.concatenate([V for V, _, _ in items]) if focus is None else np.asarray(focus)
    q = Q @ R.T
    lo, hi = q.min(0), q.max(0)
    k = min(size[0] * .92 / (hi[0] - lo[0]), size[1] * .90 / (hi[1] - lo[1]))
    m = (lo + hi) / 2
    at = lambda p: (np.atleast_2d(p) @ R.T - m)[:, :2] * (k, -k) + np.array(size) / 2
    L = R @ np.array([.35, .45, .82]) if d[2] > .3 else np.array([.3, .45, .84])
    L /= np.linalg.norm(L)
    T, C, I = [], [], []
    for n, (V, F, c) in enumerate(items, 1):
        t = ((V @ R.T) - m)[F]
        N = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        s = np.abs(N @ L)
        C.append((.93 + .05 * s)[:, None] * np.ones(3) if c is None else (.45 + .55 * s)[:, None] * np.array(c))
        T.append(t * (k * ss, -k * ss, 1) + (size[0] * ss / 2, size[1] * ss / 2, 0))
        I.append(np.full(len(t), -n if c is None else n))
    H, W = size[1] * ss, size[0] * ss
    zb, im, ib = np.full((H, W), -1e9), np.ones((H, W, 3)), np.zeros((H, W), np.int64)
    _raster(np.concatenate(T), np.concatenate(C), np.concatenate(I), zb, im, ib)
    e = np.zeros((H, W), bool)
    for ax in (0, 1):
        x = (np.diff(ib, axis=ax) != 0) | (np.abs(np.diff(zb, axis=ax)) > 6 / k)
        e[1:] |= x if ax == 0 else False
        if ax:
            e[:, 1:] |= x
    new = ib > 0
    im[e & new] *= .3
    im[e & ~new] *= .78
    im = im.reshape(size[1], ss, size[0], ss, 3).mean((1, 3))
    return (im * 255).astype(np.uint8), at
