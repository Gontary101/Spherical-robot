"""Does one surface go through another one? For what depth() in touch.py and the points of tools/draw_apart.py cannot see: thin sheets that cross edge on, a lead through a sheet, where no
corner and no point of either lies inside the other. The measure is how far an edge of one comes out behind a face of the other: 0 where they only touch or lie flat on each other.
    python3 pierce.py      known answers"""
import broke  # noqa: F401  first: no error reads like a verdict
import numpy as np
from scipy.spatial import cKDTree

SHARP = .87                                                      # cosine of 30 degrees: a bend that is an edge of the shape and not only of its triangles


class Surface:
    """Triangles (n x 3 x 3, m), their directions, and points every 0.15 mm on the sharp edges."""

    def __init__(self, tri):
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1); k = a > 1e-14; self.tri, self.n = tri[k], n[k] / a[k, None]; self.lo, self.hi = tri.min((0, 1)), tri.max((0, 1)); self._rim = None

    @property
    def rim(self):
        if self._rim is None:
            v, i = np.unique(self.tri.reshape(-1, 3).round(6), axis=0, return_inverse=True); f = i.reshape(-1, 3); e = np.sort(np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1); t = np.tile(np.arange(len(f)), 3)
            o = np.lexsort(e.T); e, t = e[o], t[o]; new = np.r_[True, (e[1:] != e[:-1]).any(1)]; g = np.cumsum(new) - 1; first = np.flatnonzero(new); c = np.ones(len(first)); np.minimum.at(c, g, (self.n[t] * self.n[t[first]][g]).sum(1)); alone = np.bincount(g) == 1
            s = e[first][(c < SHARP) | alone]; a, b = v[s[:, 0]], v[s[:, 1]]; k = np.maximum(1, np.ceil(np.linalg.norm(b - a, axis=1) / .00015)).astype(int); j = np.repeat(np.arange(len(s)), k); u = (np.arange(k.sum()) - np.repeat(np.cumsum(k) - k, k) + .5) / k[j]
            self._rim = cKDTree(a[j] + u[:, None] * (b[j] - a[j])) if len(j) else False
        return self._rim


def out(a, b, i, j, rel=np.zeros(3)):
    """a stands `rel` away; triangles a[i] and b[j] cross: how far the edges of a[i] come out behind b[j], at most, and where (the smaller part counts, and no more than the way round the rim of b)."""
    best, at = 0.0, None
    p, q, n = a.tri[i] + rel, b.tri[j], b.n[j]
    for u, v in ((0, 1), (1, 2), (2, 0)):
        s, e = p[:, u], p[:, v]; d0, d1 = ((s - q[:, 0]) * n).sum(1), ((e - q[:, 0]) * n).sum(1); k = d0 * d1 < 0
        if not k.any(): continue
        x = s[k] + (e[k] - s[k]) * (d0[k] / (d0[k] - d1[k]))[:, None]; m, Q = n[k], q[k]
        within = np.all([(np.cross(Q[:, (h + 1) % 3] - Q[:, h], x - Q[:, h]) * m).sum(1) > -1e-10 for h in range(3)], 0); d = np.minimum(np.abs(d0[k]), np.abs(d1[k]))[within]; x = x[within]; z = d > best
        if not z.any(): continue
        d, x = d[z], x[z]; d = np.minimum(d, b.rim.query(x)[0]) if b.rim else d; w = int(d.argmax())
        if d[w] > best: best, at = float(d[w]), x[w]
    return best, at


def through(a, b, i, j, rel=np.zeros(3)):
    """Both ways: edges of a through b and edges of b through a. i, j: pairs of triangles that cross."""
    x, y = out(a, b, i, j, rel), out(b, a, j, i, -np.asarray(rel)); return x if x[0] >= y[0] else (y[0], y[1] + rel)


def box(lo, hi):
    """The surface of a box with corners lo and hi, 12 triangles that look outwards."""
    c = np.array([[(lo, hi)[k >> a & 1][a] for a in range(3)] for k in range(8)], float); return c[np.array([(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)])]


def rod(d, lo, hi, y=0.0, z=0.0, n=24):
    """A round bar along x."""
    w = np.linspace(0, 2 * np.pi, n + 1); r = np.stack([y + d / 2 * np.cos(w), z + d / 2 * np.sin(w)], 1); f = []
    for a, b in zip(r[:-1], r[1:]): f += [[(lo, *a), (hi, *b), (hi, *a)], [(lo, *a), (lo, *b), (hi, *b)], [(lo, y, z), (lo, *b), (lo, *a)], [(hi, y, z), (hi, *a), (hi, *b)]]
    return np.array(f, float)


def window(t, size, hole):
    """A sheet across x, `size` wide and high, with a closed square window: four bars side by side."""
    s, h = size / 2, hole / 2; return np.concatenate([box((0, -s, -s), (t, s, -h)), box((0, -s, h), (t, s, s)), box((0, -s, -h), (t, -h, h)), box((0, h, -h), (t, s, h))])


CASES = {                                                        # what stands still, what moves, its way (m), has it to be found
    "3 mm lead in a closed window of a 2 mm sheet, sheet goes up": (rod(.003, -.03, .03), window(.002, .04, .012), (0, 0, .03), True),
    "the same lead drawn out along the window": (window(.002, .04, .012), rod(.003, -.03, .03), (.08, 0, 0), False),
    "two 0.5 mm sheets cross edge on": (box((0, -.02, -.02), (.0005, .02, .02)), box((-.02, -.0002, .021), (.02, .0003, .061)), (0, 0, -.03), True),
    "a 0.5 mm sheet passes flat through another": (box((-.02, -.02, 0), (.02, .02, .0005)), box((-.01, -.01, .01), (.01, .01, .0105)), (0, 0, -.02), True),
    "a sheet slides on another, 0.02 mm apart": (box((-.02, -.02, 0), (.02, .02, .0005)), box((-.01, -.01, .00052), (.01, .01, .00102)), (.05, 0, 0), False),
    "a 6 mm pin leaves a hole that fits it": (np.concatenate([rod(.00602, -.01, .01)[:, ::-1]]), rod(.006, -.01, .01), (.03, 0, 0), False),
}


def glide(a, b, way, least=.0002, enough=.00015, stop=False):
    """a moves along `way` (n x 3, straight between the points; b stands still): the deepest place, (m, where, how far along 0 ... 1). It never jumps over anything: as far as the two are apart, so far it goes at once,
    and where they are nearer than that in steps of `least`. stop: the first place deeper than `enough` will do."""
    import fcl
    if not hasattr(a, "fcl"): solid(a)
    if not hasattr(b, "fcl"): solid(b)
    A, B = fcl.CollisionObject(a.fcl), fcl.CollisionObject(b.fcl); d = np.diff(way, axis=0); L = np.linalg.norm(d, axis=1); k = L > 0; P, d, L = np.asarray(way)[:-1][k], d[k], L[k]; end = np.r_[0, np.cumsum(L)]; best = (0.0, None, 0.0); s = 0.0
    ask, much = fcl.CollisionRequest(num_max_contacts=4000, enable_contact=True), fcl.DistanceRequest()
    while s <= end[-1]:
        i = min(int(np.searchsorted(end, s, "right")) - 1, len(L) - 1); rel = P[i] + d[i] * (s - end[i]) / L[i]; g = np.maximum(a.lo + rel - b.hi, b.lo - a.hi - rel).max()
        if g < .002:                                             # their boxes are near: the real distance
            A.setTranslation(rel); g = fcl.distance(A, B, much, fcl.DistanceResult())
            if g <= 1e-6:
                r = fcl.CollisionResult(); fcl.collide(A, B, ask, r)
                if r.contacts:
                    c = np.array([(x.b1, x.b2) if x.o1 is a.fcl or x.o1 == a.fcl else (x.b2, x.b1) for x in r.contacts]); z, at = through(a, b, c[:, 0], c[:, 1], rel)
                    if z > best[0]: best = (z, at, s / end[-1])
                    if stop and z > enough: break
        s += max(least, g * .999)
    return best


def solid(x):
    import fcl
    v, i = np.unique(x.tri.reshape(-1, 3).round(7), axis=0, return_inverse=True); f = i.reshape(-1, 3); m = fcl.BVHModel(); m.beginModel(len(v), len(f)); m.addSubModel(v, f); m.endModel(); x.fcl = m


def test():
    bad = 0
    for name, (b, a, way, there) in CASES.items():
        z, at, u = glide(Surface(a), Surface(b), np.array([(0, 0, 0), way], float)); ok = (z > .00015) == there; bad += not ok; print(f"{'ok   ' if ok else 'WRONG'} {name}: {1e3 * z:.2f} mm{f' at {100 * u:.0f} % of the way' if z else ''}, {'has to be found' if there else 'has to pass'}")
    return bad


if __name__ == "__main__": raise SystemExit(min(test(), 1))
