"""Common pressure footprint for two nonmatching, straight-sided C3D10 surfaces.

Coordinates in mm. Each patch has a single, compressive pressure multiplier.
Its work-conjugate gap is the mean difference of quadratic normal displacements
on the same patch. This enforces unilateral contact in the mean on each patch.
"""
import numpy as np
import shapely as sh


def surface(X, T, y):
    """Flat faces at y, in quadratic order 0,1,2,01,12,20 (Gmsh ordering of T)."""
    on = abs(X[:, 1] - y) < 1e-4
    faces = []
    for order in ((0, 1, 2, 4, 5, 6), (0, 1, 3, 4, 9, 7),
                  (0, 2, 3, 6, 8, 7), (1, 2, 3, 5, 8, 9)):
        f = T[on[T[:, order[:3]]].all(1)][:, order]
        faces.append(f)
    f = np.vstack(faces)
    # Interior triangles have two neighbours in this solid.
    _, i, counts = np.unique(np.sort(f[:, :3], axis=1), axis=0, return_index=True, return_counts=True)
    f = f[i[counts == 1]]
    if not len(f) or not on[f].all():
        raise ValueError(f"missing or nonplanar contact surface at y={y}")
    return f


def _triangles(X, faces, centre, radius):
    p = X[faces[:, :3]][:, :, [0, 2]] - centre
    near = ((p.min(1) < radius) & (p.max(1) > -radius)).all(1)
    return faces[near], p[near], sh.polygons(p[near])


def _average(P, triangles, owners, weights):
    """Integral of six P2 shape functions on each overlap, divided by total area."""
    # The three edge midpoints integrate every polynomial of degree <= 2 exactly.
    q = (triangles + np.roll(triangles, 1, axis=1)) / 2
    A = np.concatenate((P, np.ones((*P.shape[:2], 1))), axis=2)
    L = np.concatenate((q, np.ones((*q.shape[:2], 1))), axis=2) @ np.linalg.inv(A)[owners]
    N = np.concatenate((L * (2 * L - 1), 4 * L * np.roll(L, -1, axis=2)), axis=2)
    out = np.zeros((len(P), 6))
    np.add.at(out, owners, weights[:, None] * N.mean(1))
    return out


def footprint(X, first, second, centre, radius=5.0):
    """Return nodal weights for unit pressure resultant on the common area.

    Both faces share one polygonal disk clipped to material present on BOTH
    sides. Corner basis functions can have negative integrals on a cut face
    even though pressure is everywhere positive.
    """
    a, P, left = _triangles(X, first, centre, radius)
    b, Q, right = _triangles(X, second, centre, radius)
    disk = sh.Point(0, 0).buffer(radius, quad_segs=32)
    i, j = sh.STRtree(right).query(left)
    poly = sh.intersection(sh.intersection(left[i], right[j]), disk)
    keep = sh.area(poly) > 0
    if not keep.any():
        raise ValueError(f"no common material at {centre}")
    # Convex intersection polygons. Fan triangles share the first vertex.
    xy, k = sh.get_coordinates(poly[keep], return_index=True)
    start, count = np.unique(k, return_index=True, return_counts=True)[1:]
    u = np.flatnonzero((np.arange(len(k)) > start[k]) & (np.arange(len(k)) < (start + count - 2)[k]))
    t = xy[np.stack((start[k[u]], u, u + 1), axis=1)]
    e, f = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    areas = abs(e[:, 0] * f[:, 1] - e[:, 1] * f[:, 0]) / 2
    area = areas.sum()
    if not np.isfinite(area) or area <= 0 or not np.isclose(area, sh.area(poly).sum(), rtol=1e-10, atol=1e-10):
        raise ValueError(f"invalid overlap at {centre}")
    w = areas / area
    location = centre + w @ t.mean(1)
    loads = []
    for faces, p, owners in ((a, P, i), (b, Q, j)):
        g = _average(p, t, owners[keep][k[u]], w)
        resultant = np.r_[g.sum(), g.ravel() @ X[faces.ravel()][:, [0, 2]]]
        if not np.allclose(resultant, np.r_[1., location], rtol=0., atol=1e-9):
            raise ValueError(f"unbalanced contact at {centre}")
        loads.append((faces.ravel(), g.ravel()))
    return loads, area, location
